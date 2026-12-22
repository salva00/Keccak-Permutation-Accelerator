// keccak_axi_slave_tb.cpp  -  benchmark version
// Verilator port of the bare-metal benchmark main.c for the Keccak peripheral.
//
// The testbench plays the CPU: every wr32()/rd32() of main.c is a single-beat
// 32-bit AXI4 transaction. Each iteration does what main.c does:
//     write 25 lanes -> START -> poll DONE -> read 25 lanes
// with the state chained (result = next input), so the final checksum
// checks every iteration.
//
// Times are in AXI clock cycles (aclk) seen by an ideal master:
// zero-latency interconnect, no CPU instruction overhead. On the SoC the
// CPU numbers (mcycle) will be higher; these are the lower bound set by
// the peripheral itself.
//
// Output: same CSV/STATS/CHECK lines as main.c on stdout, CSV also written
// to bench.csv.  Plusargs:  +trace  -> dump waves/trace.vcd (large!)

#include <cstdio>
#include <cstdint>
#include <cstring>
#include "Vkeccak_axi_slave.h"
#include "verilated.h"
#include "verilated_vcd_c.h"

// ---------------------------------------------------------------- registers
#define KECCAK_STATE  0x000u
#define KECCAK_CTRL   0x100u
#define KECCAK_STATUS 0x108u
#define KECCAK_INFO   0x110u

#define CTRL_START  (1u << 0)
#define STATUS_BUSY (1u << 0)
#define STATUS_DONE (1u << 1)

#define LANE_LO(i) (KECCAK_STATE + 8u * (i))
#define LANE_HI(i) (KECCAK_STATE + 8u * (i) + 4u)

// ---------------------------------------------------------------- benchmark
#define WARMUP_ITERS 10
#define SAMPLES      100
#define ITERS        100

// Checksum expected after WARMUP_ITERS + SAMPLES*ITERS permutations
// (valid only with the values above)
#define EXP_CHK_HI 0x22F27131u
#define EXP_CHK_LO 0xB64D8C7Bu

// ---------------------------------------------------------------- simulation
static Vkeccak_axi_slave *dut;
static VerilatedVcdC     *tfp = nullptr;
static VerilatedContext  *ctx;
static uint64_t           cycle = 0;              // = mcycle of main.c
static const uint64_t     TIMEOUT = 50000000ull;
static int                axi_errors = 0;

static void tick() {
    dut->aclk = 0; dut->eval(); if (tfp) tfp->dump(ctx->time()); ctx->timeInc(5);
    dut->aclk = 1; dut->eval(); if (tfp) tfp->dump(ctx->time()); ctx->timeInc(5);
    if (++cycle > TIMEOUT) {
        printf("[TB] TIMEOUT after %llu cycles\n", (unsigned long long)cycle);
        if (tfp) tfp->close();
        exit(2);
    }
}

static inline uint64_t cycles() { return cycle; }

// Single-beat AXI write (AW and W presented together)
static void wr32(uint32_t addr, uint32_t data) {
    dut->s_axi_awid = 0; dut->s_axi_awaddr = addr; dut->s_axi_awlen = 0;
    dut->s_axi_awsize = 2; dut->s_axi_awburst = 1; dut->s_axi_awvalid = 1;
    dut->s_axi_wdata = data; dut->s_axi_wstrb = 0xF; dut->s_axi_wlast = 1;
    dut->s_axi_wvalid = 1; dut->s_axi_bready = 1;
    bool aw_done = false, w_done = false;
    while (!(aw_done && w_done)) {
        dut->eval();
        bool aw_hs = dut->s_axi_awvalid && dut->s_axi_awready;
        bool w_hs  = dut->s_axi_wvalid  && dut->s_axi_wready;
        tick();
        if (aw_hs) { aw_done = true; dut->s_axi_awvalid = 0; }
        if (w_hs)  { w_done  = true; dut->s_axi_wvalid  = 0; }
    }
    while (true) {
        dut->eval();
        bool b_hs = dut->s_axi_bvalid && dut->s_axi_bready;
        uint8_t resp = dut->s_axi_bresp;
        tick();
        if (b_hs) {
            if (resp) { printf("[AXI] SLVERR on write 0x%03x\n", addr); axi_errors++; }
            break;
        }
    }
    dut->s_axi_bready = 0;
}

// Single-beat AXI read
static uint32_t rd32(uint32_t addr) {
    dut->s_axi_arid = 0; dut->s_axi_araddr = addr; dut->s_axi_arlen = 0;
    dut->s_axi_arsize = 2; dut->s_axi_arburst = 1; dut->s_axi_arvalid = 1;
    dut->s_axi_rready = 1;
    while (true) {
        dut->eval();
        bool hs = dut->s_axi_arvalid && dut->s_axi_arready;
        tick();
        if (hs) { dut->s_axi_arvalid = 0; break; }
    }
    uint32_t data;
    while (true) {
        dut->eval();
        bool hs = dut->s_axi_rvalid && dut->s_axi_rready;
        data = dut->s_axi_rdata;
        uint8_t resp = dut->s_axi_rresp;
        tick();
        if (hs) {
            if (resp) { printf("[AXI] SLVERR on read 0x%03x\n", addr); axi_errors++; }
            break;
        }
    }
    dut->s_axi_rready = 0;
    return data;
}

// ---------------------------------------------------------------- main.c port
// State kept in software, lane i = x + 5*y
static uint32_t st_lo[25], st_hi[25];

static void write_state() {
    for (int i = 0; i < 25; i++) {
        wr32(LANE_LO(i), st_lo[i]);
        wr32(LANE_HI(i), st_hi[i]);
    }
}

static void run_permutation() {
    wr32(KECCAK_CTRL, CTRL_START);
    while (!(rd32(KECCAK_STATUS) & STATUS_DONE));
}

static void read_state() {
    for (int i = 0; i < 25; i++) {
        st_lo[i] = rd32(LANE_LO(i));
        st_hi[i] = rd32(LANE_HI(i));
    }
}

static int benchmark() {
    FILE *csv = fopen("bench.csv", "w");

    printf("[TEST] Keccak peripheral benchmark (%d samples x %d iterations)\n",
           SAMPLES, ITERS);
    uint32_t info = rd32(KECCAK_INFO);
    printf("[INFO-rd] UNROLL = %u  STAGES = %u  ROUNDS = %u\n",
           info & 0xFF, (info >> 8) & 0xFF, (info >> 16) & 0xFF);

    // Not banal initial state (same as keccak_bench.c: A[x][y] -> lane x + 5*y)
    for (int x = 0; x < 5; x++)
        for (int y = 0; y < 5; y++) {
            uint64_t v = 0x0123456789ABCDEFULL * (uint64_t)(x * 5 + y + 1);
            st_lo[x + 5 * y] = (uint32_t)v;
            st_hi[x + 5 * y] = (uint32_t)(v >> 32);
        }

    // Warm-up
    for (int i = 0; i < WARMUP_ITERS; i++) {
        write_state();
        run_permutation();
        read_state();
    }

    // CSV: average cycles per call in each sample
    const char *hdr = "sample,iterations,write_cyc,compute_cyc,read_cyc,total_cyc\n";
    printf("\n[CSV-BEGIN]\n%s", hdr);
    if (csv) fputs(hdr, csv);

    uint32_t min = 0xFFFFFFFFu, max = 0;
    uint64_t sum = 0;

    for (int s = 0; s < SAMPLES; s++) {
        uint64_t c_wr = 0, c_comp = 0, c_rd = 0;

        for (int i = 0; i < ITERS; i++) {
            uint64_t t0 = cycles();
            write_state();
            uint64_t t1 = cycles();
            run_permutation();
            uint64_t t2 = cycles();
            read_state();
            uint64_t t3 = cycles();

            c_wr   += t1 - t0;
            c_comp += t2 - t1;
            c_rd   += t3 - t2;
        }

        uint32_t wr   = (uint32_t)(c_wr   / ITERS);
        uint32_t comp = (uint32_t)(c_comp / ITERS);
        uint32_t rd   = (uint32_t)(c_rd   / ITERS);
        uint32_t tot  = wr + comp + rd;

        printf("%d,%d,%u,%u,%u,%u\n", s, ITERS, wr, comp, rd, tot);
        if (csv) fprintf(csv, "%d,%d,%u,%u,%u,%u\n", s, ITERS, wr, comp, rd, tot);

        if (tot < min) min = tot;
        if (tot > max) max = tot;
        sum += tot;
    }
    printf("[CSV-END]\n\n");
    if (csv) fclose(csv);

    // Checksum for the correctness of all the iterations
    uint32_t chk_lo = 0, chk_hi = 0;
    for (int i = 0; i < 25; i++) {
        chk_lo ^= st_lo[i];
        chk_hi ^= st_hi[i];
    }

    printf("[STATS] min : %u cycles/call\n", min);
    printf("[STATS] avg : %u cycles/call\n", (uint32_t)(sum / SAMPLES));
    printf("[STATS] max : %u cycles/call\n", max);
    bool ok = (chk_hi == EXP_CHK_HI && chk_lo == EXP_CHK_LO);
    printf("[CHECK] checksum: 0x%08x%08x ", chk_hi, chk_lo);
    if (ok) printf("OK\n");
    else    printf("ERR (exp 0x%08x%08x)\n", EXP_CHK_HI, EXP_CHK_LO);
    return ok ? 0 : 1;
}

int main(int argc, char **argv) {
    ctx = new VerilatedContext;
    ctx->commandArgs(argc, argv);
    dut = new Vkeccak_axi_slave{ctx};

    // Waves are off by default: ~4.5 M cycles would give a multi-GB VCD
    if (ctx->commandArgsPlusMatch("trace")[0]) {
        ctx->traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("waves/trace.vcd");
    }

    // idle master outputs + reset
    dut->s_axi_awvalid = 0; dut->s_axi_wvalid = 0; dut->s_axi_bready = 0;
    dut->s_axi_arvalid = 0; dut->s_axi_rready = 0;
    dut->aresetn = 0;
    for (int i = 0; i < 5; i++) tick();
    dut->aresetn = 1;
    tick();
    cycle = 0;                                   // like mcycle starting at 0

    int err = benchmark();
    if (axi_errors) printf("[AXI] %d unexpected SLVERR responses\n", axi_errors);
    err += axi_errors;

    printf("\n[END TESTS] %s (%llu cycles simulated)\n",
           err ? "FAILED" : "The end of the tests", (unsigned long long)cycle);
    if (tfp) tfp->close();
    dut->final();
    delete dut;
    return err ? 1 : 0;
}

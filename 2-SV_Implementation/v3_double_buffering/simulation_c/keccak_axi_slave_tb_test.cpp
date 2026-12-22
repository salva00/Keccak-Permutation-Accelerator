// keccak_axi_slave_tb.cpp
// Verilator testbench: plays the role of the CPU in main.c.
// Each wr32()/rd32() of main.c becomes a single-beat AXI4 transaction
// (32-bit, INCR, len=0), exactly like a core doing a 32-bit load/store.
//
// Test 1: same as main.c (STATE = lane i, START, poll DONE, compare 25 lanes)
// Test 2: SHA3-256("abc") through the INPUT window + CTRL.ABSORB|INIT

#include <cstdio>
#include <cstdint>
#include <cstring>
#include "Vkeccak_axi_slave.h"
#include "verilated.h"
#include "verilated_vcd_c.h"

// Offsets inside the peripheral (base address is irrelevant here)
#define KECCAK_STATE  0x000u
#define KECCAK_CTRL   0x100u
#define KECCAK_STATUS 0x108u
#define KECCAK_INFO   0x110u
#define KECCAK_INPUT  0x200u
#define CTRL_START  (1u << 0)
#define CTRL_ABSORB (1u << 1)
#define CTRL_INIT   (1u << 2)
#define STATUS_BUSY (1u << 0)
#define STATUS_DONE (1u << 1)
#define LANE_LO(i) (KECCAK_STATE + 8u * (i))
#define LANE_HI(i) (KECCAK_STATE + 8u * (i) + 4u)

static Vkeccak_axi_slave *dut;
static VerilatedVcdC     *tfp;
static VerilatedContext  *ctx;
static uint64_t           cycle = 0;
static const uint64_t     TIMEOUT = 100000;

static void tick() {
    dut->aclk = 0; dut->eval(); if (tfp) tfp->dump(ctx->time()); ctx->timeInc(5);
    dut->aclk = 1; dut->eval(); if (tfp) tfp->dump(ctx->time()); ctx->timeInc(5);
    if (++cycle > TIMEOUT) { printf("[TB] TIMEOUT\n"); if (tfp) tfp->close(); exit(2); }
}

static int axi_errors = 0;

// Single-beat AXI write (AW and W presented together, like most masters)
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

static uint32_t poll_done() {
    uint32_t s;
    do { s = rd32(KECCAK_STATUS); } while (!(s & STATUS_DONE));
    return s;
}

// ------------------------------------------------------------------ test 1
static const uint64_t expected[25] = {
    0x8374B05252ED8115ULL, 0x1DF7A676B6569400ULL, 0xF765194B8A51797DULL,
    0x20477B43D1760545ULL, 0xD15F8BA4F3F6606AULL, 0xA1D7144F7C8DD493ULL,
    0x30D193965138FD3FULL, 0x487E9472951BE3BEULL, 0x0CF3A858CBDA7A5AULL,
    0x2FE54E389BB17F88ULL, 0x0B7338DE0D9F268FULL, 0x55EFDFF58B256D7FULL,
    0xC8353E94EB2C3E6AULL, 0x2E2AF6948C901F11ULL, 0xE873DE0CCA309DA6ULL,
    0xF7AFC26C944D31E2ULL, 0xA0F5EA808CC415D7ULL, 0x53F531437E3ED8CFULL,
    0x777F1F3B43A4D221ULL, 0xFD0CA63CB499E985ULL, 0xD4C055C0C5D12330ULL,
    0xA72FE58AA6E0A7DFULL, 0x421AF5937C9948A3ULL, 0x5E16103071340888ULL,
    0xD153F43A297E4A33ULL
};

static int test_main_c() {
    printf("[TEST] Keccak-f[1600] test (main.c)\n");
    uint32_t info_lo = rd32(KECCAK_INFO), info_hi = rd32(KECCAK_INFO + 4);
    printf("[INFO-rd] 0x%08x %08x  (UNROLL=%u STAGES=%u ROUNDS=%u INPUT=%u)\n",
           info_hi, info_lo, info_lo & 0xFF, (info_lo >> 8) & 0xFF,
           (info_lo >> 16) & 0xFF, info_lo >> 24);

    for (int i = 0; i < 25; i++) {
        uint64_t v = (uint64_t)i;
        wr32(LANE_LO(i), (uint32_t)v);
        wr32(LANE_HI(i), (uint32_t)(v >> 32));
    }
    printf("[STATE-wr] Input matrix written\n");

    uint64_t c0 = cycle;
    wr32(KECCAK_CTRL, CTRL_START);
    uint32_t status = poll_done();
    printf("[STATUS-rd] 0x%x  (%llu cycles from START write to DONE seen)\n",
           status, (unsigned long long)(cycle - c0));

    int errors = 0;
    for (int i = 0; i < 25; i++) {
        uint32_t lo = rd32(LANE_LO(i)), hi = rd32(LANE_HI(i));
        uint32_t elo = (uint32_t)expected[i], ehi = (uint32_t)(expected[i] >> 32);
        bool ok = (lo == elo && hi == ehi);
        printf("[LANE %2d] 0x%08x%08x %s", i, hi, lo, ok ? "OK\n" : "ERR");
        if (!ok) { printf(" (exp 0x%08x%08x)\n", ehi, elo); errors++; }
    }
    wr32(KECCAK_STATUS, STATUS_DONE);   // W1C
    if (rd32(KECCAK_STATUS) & STATUS_DONE) { printf("[ERR] DONE not cleared\n"); errors++; }
    printf("[RESULT] %s\n\n", errors ? "FAIL" : "PASS");
    return errors;
}

// ------------------------------------------------------------------ test 2
// SHA3-256("abc") with the absorb interface (rate = 17 lanes)
static int test_sha3_abc() {
    printf("[TEST] SHA3-256(\"abc\") via INPUT + ABSORB|INIT\n");
    uint8_t blk[136] = {0};
    memcpy(blk, "abc", 3);
    blk[3]   = 0x06;    // SHA3 domain + pad10*1 start
    blk[135] |= 0x80;   // pad end
    for (int w = 0; w < 34; w++) {
        uint32_t v; memcpy(&v, blk + 4 * w, 4);   // little-endian host
        wr32(KECCAK_INPUT + 4 * w, v);
    }
    wr32(KECCAK_CTRL, CTRL_ABSORB | CTRL_INIT);
    poll_done();
    uint8_t dig[32];
    for (int w = 0; w < 8; w++) { uint32_t v = rd32(KECCAK_STATE + 4 * w); memcpy(dig + 4 * w, &v, 4); }
    static const char *exp = "3a985da74fe225b2045c172d6bd390bd855f086e3e9d525b46bfe24511431532";
    char hex[65];
    for (int i = 0; i < 32; i++) sprintf(hex + 2 * i, "%02x", dig[i]);
    bool ok = strcmp(hex, exp) == 0;
    printf("[DIGEST] %s %s\n", hex, ok ? "OK" : "ERR");
    if (!ok) printf("[EXPECT] %s\n", exp);
    wr32(KECCAK_STATUS, STATUS_DONE);
    printf("[RESULT] %s\n\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

int main(int argc, char **argv) {
    ctx = new VerilatedContext;
    ctx->commandArgs(argc, argv);
    dut = new Vkeccak_axi_slave{ctx};

    bool trace = !(argc > 1 && strcmp(argv[1], "+notrace") == 0);
    if (trace) {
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

    int err = test_main_c();
    err += test_sha3_abc();
    if (axi_errors) printf("[AXI] %d unexpected SLVERR responses\n", axi_errors);
    err += axi_errors;

    printf("[END TESTS] %s (%llu cycles)\n", err ? "FAILED" : "ALL PASSED",
           (unsigned long long)cycle);
    if (tfp) tfp->close();
    dut->final();
    delete dut;
    return err ? 1 : 0;
}

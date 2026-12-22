/*
* Benchmark of the Keccak peripheral, interrupt-driven -> CSV printed on UART
* Memory mapping respects the addresses defined in simplyv_conf.h:
*   _peripheral_Keccak_start  0x0000000000040000u
*   _peripheral_Keccak_end    0x0000000000050000u
*
* Hardware: keccak_axi_slave with interrupt (IER at 0x118, irq_o -> PLIC line 7)
*
* The same benchmark runs twice, from the same initial state:
*   1. POLL : write 25 lanes -> START -> poll STATUS.DONE        -> read 25 lanes
*   2. IRQ  : write 25 lanes -> START -> wait for the interrupt  -> read 25 lanes
* The state is chained (the result becomes the next input), so the final
* checksum checks all the iterations; both modes must give the same checksum.
*
* Times are in CPU clock cycles (mcycle). Extra columns in IRQ mode:
*   irq_lat_cyc : from just before the START write to the first instruction
*                 of the ISR (bus write + permutation + irq/PLIC + trap entry)
*   isr_cyc     : time spent inside the ISR (claim, clear DONE, complete)
*/

#include "simplyv.h"
#include "io.h"
#include <stdint.h>

#define KECCAK_STATE  (_peripheral_Keccak_start + 0x000U)
#define KECCAK_CTRL   (_peripheral_Keccak_start + 0x100U)
#define KECCAK_STATUS (_peripheral_Keccak_start + 0x108U)
#define KECCAK_INFO   (_peripheral_Keccak_start + 0x110U)
#define KECCAK_IER    (_peripheral_Keccak_start + 0x118U)

#define CTRL_START  (1U << 0)
#define STATUS_BUSY (1U << 0)
#define STATUS_DONE (1U << 1)
#define IER_DONE    (1U << 0)

// PLIC source line wired in simplyv.sv (plic_int_lines[7])
#ifndef PLIC_KECCAK_INTERRUPT
#define PLIC_KECCAK_INTERRUPT 7
#endif

#define LANE_LO(i) (KECCAK_STATE + 8U*(i))
#define LANE_HI(i) (KECCAK_STATE + 8U*(i) + 4U)

#define WARMUP_ITERS 10
#define SAMPLES      100
#define ITERS        100

// Checksum expected after WARMUP_ITERS + SAMPLES*ITERS permutations
// (valid only with the values above; checked against a reference model)
#define EXP_CHK_HI 0x22F27131U
#define EXP_CHK_LO 0xB64D8C7BU

// 0 (default): spin on a flag while waiting for the interrupt.
// 1: sleep with wfi. NOTE: on CV32E40P wfi gates the core clock, so mcycle
//    stops counting while asleep and compute_cyc is under-reported.
#ifndef USE_WFI
#define USE_WFI 0
#endif

// ---------------------------------------------------------------------------
// Low-level helpers (overridable for host testing)
// ---------------------------------------------------------------------------
#define MSTATUS_MIE (0x8u)
#ifndef CYCLES
// Cycle counter: mcycle (CSR 0xB00), read in M-mode
#define CYCLES() ({ unsigned long c_; __asm__ volatile ("csrr %0, mcycle" : "=r"(c_)); c_; })
// Many cores start with the counters stopped (mcountinhibit.CY = 1)
#define ENABLE_CYCLES()         __asm__ volatile ("csrci 0x320, 1")
#define CSR_MSTATUS_MIE_SET()   __asm__ volatile ("csrs mstatus, %0" :: "r"(MSTATUS_MIE))
#define CSR_MSTATUS_MIE_CLEAR() __asm__ volatile ("csrc mstatus, %0" :: "r"(MSTATUS_MIE))
#define CSR_MIE_MEIE_SET()      __asm__ volatile ("csrs mie, %0"     :: "r"(MIE_MEIE_MASK))
#define WAIT_FOR_INTERRUPT()    __asm__ volatile ("wfi")
#endif
#ifndef IDLE_HOOK
#define IDLE_HOOK()             do {} while (0)   // spin-wait body (empty on HW)
#endif

static inline uint32_t rd32(uintptr_t a)             { return ioread32(a); }
static inline void     wr32(uintptr_t a, uint32_t v) { iowrite32(a, v); }

// ---------------------------------------------------------------------------
// State shared with the ISR
// ---------------------------------------------------------------------------
static volatile uint32_t      done_flag;
static volatile unsigned long t_isr_entry, t_isr_exit;
static volatile uint32_t      irq_count, spurious_count;

// ---------------------------------------------------------------------------
// ISR: machine external interrupt (startup.s vectors mcause 11 here).
// Level-triggered PLIC: clear the source BEFORE plic_complete().
// ---------------------------------------------------------------------------
void _ext_handler(void)
{
    unsigned long t = CYCLES();             // first thing: timestamp
    uint32_t id = plic_claim();

    if (id == PLIC_KECCAK_INTERRUPT) {
        if (rd32(KECCAK_STATUS) & STATUS_DONE) {
            wr32(KECCAK_STATUS, STATUS_DONE);            // W1C -> irq low
            while (rd32(KECCAK_STATUS) & STATUS_DONE);   // clear has landed
            t_isr_entry = t;
            irq_count++;
            done_flag = 1;
        } else {
            spurious_count++;
        }
    }
    // other PLIC sources would be dispatched here

    if (id != 0) plic_complete(id);
    t_isr_exit = CYCLES();
}

// ---------------------------------------------------------------------------
// Accelerator access
// ---------------------------------------------------------------------------
// State kept in software, lane i = x + 5*y
static uint32_t st_lo[25], st_hi[25];

static void init_state(void){
    // Not banal initial state (same as keccak_bench.c: A[x][y] -> lane x + 5*y)
    for (int x = 0; x < 5; x++)
        for (int y = 0; y < 5; y++){
            uint64_t v = 0x0123456789ABCDEFULL * (uint64_t)(x * 5 + y + 1);
            st_lo[x + 5*y] = (uint32_t)v;
            st_hi[x + 5*y] = (uint32_t)(v >> 32);
        }
}

static void write_state(void){
    for (int i = 0; i < 25; i++){
        wr32(LANE_LO(i), st_lo[i]);
        wr32(LANE_HI(i), st_hi[i]);
    }
}

static void read_state(void){
    for (int i = 0; i < 25; i++){
        st_lo[i] = rd32(LANE_LO(i));
        st_hi[i] = rd32(LANE_HI(i));
    }
}

// Polling: START, then poll DONE
static void run_permutation_poll(void){
    wr32(KECCAK_CTRL, CTRL_START);
    while (!(rd32(KECCAK_STATUS) & STATUS_DONE));
}

// Interrupt: START, then wait for the ISR to set the flag
static void run_permutation_irq(void){
    done_flag = 0;
    wr32(KECCAK_CTRL, CTRL_START);
#if USE_WFI
    for (;;) {                      // no lost-wakeup race: MIE off while testing
        CSR_MSTATUS_MIE_CLEAR();
        if (done_flag) { CSR_MSTATUS_MIE_SET(); break; }
        WAIT_FOR_INTERRUPT();
        CSR_MSTATUS_MIE_SET();
    }
#else
    while (!done_flag) IDLE_HOOK();
#endif
}

// ---------------------------------------------------------------------------
// One benchmark pass: prints the CSV rows, fills the summary
// ---------------------------------------------------------------------------
enum { MODE_POLL = 0, MODE_IRQ = 1 };

typedef struct {
    uint32_t min, max, sum, lat_min, lat_max, chk_hi, chk_lo;
    int ok;
} bench_result_t;

static void bench(int mode, bench_result_t *res){
    const char *name = (mode == MODE_IRQ) ? "irq" : "poll";
    void (*run)(void) = (mode == MODE_IRQ) ? run_permutation_irq : run_permutation_poll;

    init_state();

    // Warm-up
    for (int i = 0; i < WARMUP_ITERS; i++){
        write_state();
        run();
        read_state();
    }

    uint32_t min = 0xFFFFFFFFU, max = 0, sum = 0;
    uint32_t lat_min = 0xFFFFFFFFU, lat_max = 0;

    for (int s = 0; s < SAMPLES; s++){
        uint32_t c_wr = 0, c_comp = 0, c_rd = 0, c_lat = 0, c_isr = 0;

        for (int i = 0; i < ITERS; i++){
            unsigned long t0 = CYCLES();
            write_state();
            unsigned long t1 = CYCLES();
            run();
            unsigned long t2 = CYCLES();
            read_state();
            unsigned long t3 = CYCLES();

            c_wr   += (uint32_t)(t1 - t0);
            c_comp += (uint32_t)(t2 - t1);
            c_rd   += (uint32_t)(t3 - t2);
            if (mode == MODE_IRQ){
                uint32_t lat = (uint32_t)(t_isr_entry - t1);
                c_lat += lat;
                c_isr += (uint32_t)(t_isr_exit - t_isr_entry);
                if (lat < lat_min) lat_min = lat;
                if (lat > lat_max) lat_max = lat;
            }
        }

        uint32_t wr   = c_wr   / ITERS;
        uint32_t comp = c_comp / ITERS;
        uint32_t rd   = c_rd   / ITERS;
        uint32_t tot  = wr + comp + rd;

        printf("%s,%d,%d,%u,%u,%u,%u,%u,%u\r\n", name, s, ITERS, wr, comp, rd, tot,
               c_lat / ITERS, c_isr / ITERS);

        if (tot < min) min = tot;
        if (tot > max) max = tot;
        sum += tot;
    }

    // Checksum for the correctness of all the iterations
    uint32_t chk_lo = 0, chk_hi = 0;
    for (int i = 0; i < 25; i++){
        chk_lo ^= st_lo[i];
        chk_hi ^= st_hi[i];
    }
    res->min = min;  res->max = max;  res->sum = sum;
    res->lat_min = lat_min;  res->lat_max = lat_max;
    res->chk_hi = chk_hi;  res->chk_lo = chk_lo;
    res->ok = (chk_hi == EXP_CHK_HI && chk_lo == EXP_CHK_LO);
}

static void print_stats(const char *name, const bench_result_t *r, int with_lat){
    printf("[STATS-%s] min : %u cycles/call\r\n", name, r->min);
    printf("[STATS-%s] avg : %u cycles/call\r\n", name, r->sum / SAMPLES);
    printf("[STATS-%s] max : %u cycles/call\r\n", name, r->max);
    if (with_lat)
        printf("[STATS-%s] irq latency min/max : %u / %u cycles\r\n", name, r->lat_min, r->lat_max);
    printf("[CHECK-%s] checksum: 0x%08x%08x %s\r\n", name, r->chk_hi, r->chk_lo,
           r->ok ? "OK" : "ERR");
}

// ---------------------------------------------------------------------------
int main(){
    // Initialize the UART communication system
    simplyv_init();

    printf("[TEST] Keccak peripheral benchmark, poll vs irq (%d samples x %d iterations)\r\n",
           SAMPLES, ITERS);
    printf("[INFO-rd] UNROLL = %d\r\n", (int)(rd32(KECCAK_INFO) & 0xFF));
    if (rd32(KECCAK_INFO + 4U) != 0x4B454343U){
        printf("[INFO-rd] ERR: no Keccak accelerator at 0x%08x\r\n", (uint32_t)KECCAK_INFO);
        return SIMPLYV_ERROR;
    }

    // Enable and check the cycle counter
    ENABLE_CYCLES();
    unsigned long c0 = CYCLES();
    for (volatile int i = 0; i < 1000; i++);
    unsigned long c1 = CYCLES();
    printf("[CYCLE] mcycle: %u -> %u (delta %u)\r\n",
           (uint32_t)c0, (uint32_t)c1, (uint32_t)(c1 - c0));
    if (c1 == c0){
        printf("[CYCLE] ERR: mcycle is not counting\r\n");
        return SIMPLYV_OK;
    }

    // PLIC: priority 1 and enable for the Keccak line (read-modify-write keeps
    // other enabled sources), then machine external interrupts.
    if (plic_init() != SIMPLYV_OK){
        printf("[PLIC] ERR: init\r\n");
        return SIMPLYV_ERROR;
    }
    plic_configure_set_one(1U, PLIC_KECCAK_INTERRUPT);
    wr32(PLIC_INT_ENABLE_CTX0, rd32(PLIC_INT_ENABLE_CTX0) | (1U << PLIC_KECCAK_INTERRUPT));
    CSR_MIE_MEIE_SET();         // explicit: plic_init() uses an output constraint here
    CSR_MSTATUS_MIE_SET();

    printf("\r\n[CSV-BEGIN]\r\n");
    printf("mode,sample,iterations,write_cyc,compute_cyc,read_cyc,total_cyc,irq_lat_cyc,isr_cyc\r\n");

    // 1. Polling baseline: accelerator interrupt disabled
    wr32(KECCAK_IER, 0U);
    wr32(KECCAK_STATUS, STATUS_DONE);       // drop any stale DONE
    bench_result_t r_poll, r_irq;
    bench(MODE_POLL, &r_poll);

    // 2. Interrupt-driven
    wr32(KECCAK_STATUS, STATUS_DONE);       // stale DONE would fire immediately
    wr32(KECCAK_IER, IER_DONE);
    bench(MODE_IRQ, &r_irq);
    wr32(KECCAK_IER, 0U);

    printf("[CSV-END]\r\n\r\n");
    print_stats("poll", &r_poll, 0);
    print_stats("irq",  &r_irq,  1);
    printf("[IRQ] served: %u (expected %u), spurious: %u\r\n",
           irq_count, (uint32_t)(WARMUP_ITERS + SAMPLES * ITERS), spurious_count);
    printf("[RESULT] %s\r\n", (r_poll.ok && r_irq.ok && spurious_count == 0 &&
           irq_count == (uint32_t)(WARMUP_ITERS + SAMPLES * ITERS)) ? "PASS" : "FAIL");

    printf("\r\n[END TESTS] The end of the tests\r\n");
    return SIMPLYV_OK;
}

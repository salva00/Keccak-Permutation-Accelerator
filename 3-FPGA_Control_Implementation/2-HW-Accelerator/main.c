/*
 * Benchmark of the Keccak peripheral -> CSV printed on UART
 * Memory mapping respect the addresses:
 * #define _peripheral_Keccak_start  0x0000000000040000u
 * #define _peripheral_Keccak_end    0x0000000000050000u
 * defined in the simplyv_conf.h
 *
 * Every iteration does what a real use of the accelerator does:
 *   write 25 lanes -> START -> poll DONE -> read 25 lanes
 * The state is chained (the result becomes the next input), like keccak_f(A)
 * in keccak_bench.c, so the final checksum checks all the iterations.
 * Times are in CPU clock cycles (rdcycle).
 */

#include "simplyv.h"
#include <stdint.h>

#define KECCAK_STATE (_peripheral_Keccak_start + 0x000U)
#define KECCAK_CTRL (_peripheral_Keccak_start + 0x100U)
#define KECCAK_STATUS (_peripheral_Keccak_start + 0x108U)
#define KECCAK_INFO (_peripheral_Keccak_start + 0x110U)

#define CTRL_START (1U << 0)
#define STATUS_BUSY (1U << 0)
#define STATUS_DONE (1U << 1)

#define LANE_LO(i) (KECCAK_STATE + 8U*(i))
#define LANE_HI(i) (KECCAK_STATE + 8U*(i) + 4U)

#define WARMUP_ITERS 10
#define SAMPLES      100
#define ITERS        100

// Checksum expected after WARMUP_ITERS + SAMPLES*ITERS permutations
// (valid only with the values above)
#define EXP_CHK_HI 0x22F27131U
#define EXP_CHK_LO 0xB64D8C7BU


// Utility functions
static inline uint32_t rd32(uintptr_t a){
    return *(volatile uint32_t *)a;
}

static inline void wr32(uintptr_t a, uint32_t v){
    *(volatile uint32_t *)a = v;
}

// Cycle counter: mcycle (CSR 0xB00), read in M-mode
static inline unsigned long cycles(void){
    unsigned long c;
    __asm__ volatile ("csrr %0, mcycle" : "=r"(c));
    return c;
}

// Many cores start with the counters stopped (mcountinhibit.CY = 1):
// clear bit 0 of mcountinhibit (CSR 0x320) to let mcycle count
static inline void enable_cycles(void){
    __asm__ volatile ("csrci 0x320, 1");
}


// State kept in software, lane i = x + 5*y
static uint32_t st_lo[25], st_hi[25];

static void write_state(void){
    for (int i = 0; i < 25; i++){
        wr32(LANE_LO(i), st_lo[i]);
        wr32(LANE_HI(i), st_hi[i]);
    }
}

static void run_permutation(void){
    wr32(KECCAK_CTRL, CTRL_START);
    while (!(rd32(KECCAK_STATUS) & STATUS_DONE));
}

static void read_state(void){
    for (int i = 0; i < 25; i++){
        st_lo[i] = rd32(LANE_LO(i));
        st_hi[i] = rd32(LANE_HI(i));
    }
}


int main(){
    // Initialize the UART comminication system
    simplyv_init();

    printf("[TEST] Keccak peripheral benchmark (%d samples x %d iterations)\n\r",
           SAMPLES, ITERS);

    printf("[INFO-rd] UNROLL = %d\n\r", (int)(rd32(KECCAK_INFO) & 0xFF));

    // Enable and check the cycle counter
    enable_cycles();
    unsigned long c0 = cycles();
    for (volatile int i = 0; i < 1000; i++);
    unsigned long c1 = cycles();
    printf("[CYCLE] mcycle: %u -> %u (delta %u)\n\r",
           (uint32_t)c0, (uint32_t)c1, (uint32_t)(c1 - c0));
    if (c1 == c0){
        printf("[CYCLE] ERR: mcycle is not counting\n\r");
        return SIMPLYV_OK;
    }

    // Not banal initial state (same as keccak_bench.c: A[x][y] -> lane x + 5*y)
    for (int x = 0; x < 5; x++)
        for (int y = 0; y < 5; y++){
            uint64_t v = 0x0123456789ABCDEFULL * (uint64_t)(x * 5 + y + 1);
            st_lo[x + 5*y] = (uint32_t)v;
            st_hi[x + 5*y] = (uint32_t)(v >> 32);
        }

        // Warm-up
        for (int i = 0; i < WARMUP_ITERS; i++){
            write_state();
            run_permutation();
            read_state();
        }

        // CSV: average cycles per call in each sample
        printf("\n[CSV-BEGIN]\n\r");
        printf("sample,iterations,write_cyc,compute_cyc,read_cyc,total_cyc\n\r");

        uint32_t min = 0xFFFFFFFFU, max = 0, sum = 0;

        for (int s = 0; s < SAMPLES; s++){
            uint32_t c_wr = 0, c_comp = 0, c_rd = 0;

            for (int i = 0; i < ITERS; i++){
                unsigned long t0 = cycles();
                write_state();
                unsigned long t1 = cycles();
                run_permutation();
                unsigned long t2 = cycles();
                read_state();
                unsigned long t3 = cycles();

                c_wr   += (uint32_t)(t1 - t0);
                c_comp += (uint32_t)(t2 - t1);
                c_rd   += (uint32_t)(t3 - t2);
            }

            uint32_t wr   = c_wr   / ITERS;
            uint32_t comp = c_comp / ITERS;
            uint32_t rd   = c_rd   / ITERS;
            uint32_t tot  = wr + comp + rd;

            printf("%d,%d,%u,%u,%u,%u\n\r", s, ITERS, wr, comp, rd, tot);

            if (tot < min) min = tot;
            if (tot > max) max = tot;
            sum += tot;
        }
        printf("[CSV-END]\n\n\r");

        // Checksum for the correctness of all the iterations
        uint32_t chk_lo = 0, chk_hi = 0;
        for (int i = 0; i < 25; i++){
            chk_lo ^= st_lo[i];
            chk_hi ^= st_hi[i];
        }

        printf("[STATS] min : %u cycles/call\n\r", min);
        printf("[STATS] avg : %u cycles/call\n\r", sum / SAMPLES);
        printf("[STATS] max : %u cycles/call\n\r", max);
        printf("[CHECK] checksum: 0x%08x%08x ", chk_hi, chk_lo);
        if (chk_hi == EXP_CHK_HI && chk_lo == EXP_CHK_LO) printf("OK\n\r");
        else printf("ERR (exp 0x%08x%08x)\n\r", EXP_CHK_HI, EXP_CHK_LO);

        printf("\n[END TESTS] The end of the tests\n\r");

    return SIMPLYV_OK;
}

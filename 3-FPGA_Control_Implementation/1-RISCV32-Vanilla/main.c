// BARE METAL
// Benchmark of keccak_f[1600] on bare-metal RISC-V.
// The output (CSV + statistics) is printed over UART via printf.
//
// Differences from the Linux version:
//  - no clock_gettime: time is measured in clock cycles using the
//    cycle/instret CSRs (or mcycle/minstret if you compile with -DUSE_MCYCLE);
//  - no file system: the CSV is printed over UART between two markers,
//    so you can copy it from the serial terminal;
//  - no argv: parameters are set with the #defines below
//    (or with -DBENCH_SAMPLES=... etc. at compile time);
//  - no malloc, qsort, sqrt or printf("%f"): static arrays, hand-written
//    sorting and integer square root, fixed-point numbers
//    (2 decimal places), so it also works with newlib-nano without float support.

#include <stddef.h>
#include <stdint.h>
// WATCH the include order: keccak_c_lib.h includes stdio.h and must come BEFORE
// simplyv.h, because tinyIO.h (included by simplyv.h) redefines
// printf/scanf as macros that would conflict with stdio.h.
#include "keccak_c_lib.h"
#include "simplyv.h"

// ---------------- Parameters ----------------
#ifndef BENCH_SAMPLES
#define BENCH_SAMPLES 100   // number of samples
#endif
#ifndef BENCH_ITERS
#define BENCH_ITERS   10    // keccak_f calls per sample
#endif
#ifndef WARMUP_ITERS
#define WARMUP_ITERS  10    // warm-up calls (cache, branch predictor)
#endif
#define RATE_BYTES    72    // SHA3-512 rate

// ---------------- Hardware counters ----------------
// By default the user-level CSRs are used (rdcycle/rdinstret, Zicntr extension).
// If your core only implements the machine-mode counters, compile with -DUSE_MCYCLE.
#ifdef USE_MCYCLE
#  define CSR_CYCLE    "mcycle"
#  define CSR_CYCLEH   "mcycleh"
#  define CSR_INSTRET  "minstret"
#  define CSR_INSTRETH "minstreth"
#else
#  define CSR_CYCLE    "cycle"
#  define CSR_CYCLEH   "cycleh"
#  define CSR_INSTRET  "instret"
#  define CSR_INSTRETH "instreth"
#endif

#define READ_CSR(name) ({ unsigned long v_; \
__asm__ volatile ("csrr %0, " name : "=r"(v_) :: "memory"); v_; })

#if __riscv_xlen == 64
static inline uint64_t read_cycles(void)  { return READ_CSR(CSR_CYCLE); }
static inline uint64_t read_instret(void) { return READ_CSR(CSR_INSTRET); }
#else
// On RV32 the 64-bit counter is split across two CSRs: the high half is read
// again to avoid inconsistent reads while a carry propagates.
static inline uint64_t read_cycles(void) {
    uint32_t hi, lo, hi2;
    do {
        hi  = READ_CSR(CSR_CYCLEH);
        lo  = READ_CSR(CSR_CYCLE);
        hi2 = READ_CSR(CSR_CYCLEH);
    } while (hi != hi2);
    return ((uint64_t)hi << 32) | lo;
}
static inline uint64_t read_instret(void) {
    uint32_t hi, lo, hi2;
    do {
        hi  = READ_CSR(CSR_INSTRETH);
        lo  = READ_CSR(CSR_INSTRET);
        hi2 = READ_CSR(CSR_INSTRETH);
    } while (hi != hi2);
    return ((uint64_t)hi << 32) | lo;
}
#endif

// ---------------- 64-bit division without libgcc ----------------
// On RV32, GCC turns "uint64_t / x" and "uint64_t % x" into calls to
// __udivdi3/__umoddi3 (libgcc), which is not linked here (-nostdlib).
// Binary shift-and-subtract division: slow, but only used outside the measurements.
static uint64_t udivmod64(uint64_t n, uint64_t d, uint64_t *rem) {
    uint64_t q = 0, r = 0;
    for (int i = 63; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1);
        if (r >= d) { r -= d; q |= 1ULL << i; }
    }
    if (rem) *rem = r;
    return q;
}
static inline uint64_t udiv64(uint64_t n, uint64_t d) { return udivmod64(n, d, NULL); }

// ---------------- Printing helpers (no %llu or %f) ----------------
// newlib-nano often does not support %llu and %f: values are converted to strings by hand.
static void print_u64(uint64_t v) {
    char buf[21];
    int i = 20;
    buf[i] = '\0';
    do { uint64_t r; v = udivmod64(v, 10, &r); buf[--i] = (char)('0' + r); } while (v);
    printf("%s", &buf[i]);
}

// Prints a fixed-point value with 2 decimal places (v = value * 100).
// Only "%s": tinyIO's printf may not handle widths like %02u.
static void print_fx2(uint64_t v_x100) {
    char frac[4];
    uint64_t r;
    uint64_t ip = udivmod64(v_x100, 100, &r);
    unsigned f = (unsigned)r;
    frac[0] = '.';
    frac[1] = (char)('0' + f / 10);
    frac[2] = (char)('0' + f % 10);
    frac[3] = '\0';
    print_u64(ip);
    printf("%s", frac);
}

static void print_hex64(uint64_t v) {
    static const char hex[] = "0123456789abcdef";
    char buf[19];
    buf[0] = '0'; buf[1] = 'x';
    for (int i = 0; i < 16; i++)
        buf[2 + i] = hex[(v >> (60 - 4 * i)) & 0xF];
    buf[18] = '\0';
    printf("%s", buf);
}

// ---------------- Numeric helpers ----------------
static uint64_t isqrt64(uint64_t n) {
    uint64_t res = 0, bit = 1ULL << 62;
    while (bit > n) bit >>= 2;
    while (bit) {
        if (n >= res + bit) { n -= res + bit; res = (res >> 1) + bit; }
        else                { res >>= 1; }
        bit >>= 2;
    }
    return res;
}

static void sort_u64(uint64_t *a, size_t n) {   // insertion sort
    for (size_t i = 1; i < n; i++) {
        uint64_t k = a[i];
        size_t j = i;
        while (j > 0 && a[j - 1] > k) { a[j] = a[j - 1]; j--; }
        a[j] = k;
    }
}

// Cycles per call for each sample, in fixed point (x100)
static uint64_t per_call_x100[BENCH_SAMPLES];

int main(void) {
    simplyv_init();   // initialize the UART for printf

    const size_t samples = BENCH_SAMPLES;
    const size_t iters   = BENCH_ITERS;

    // Non-trivial initial state
    for (size_t x = 0; x < 5; x++)
        for (size_t y = 0; y < 5; y++)
            A[x][y] = 0x0123456789ABCDEFULL * (x * 5 + y + 1);

    // Cost of reading the counter alone, to be subtracted from the measurements
    uint64_t overhead = UINT64_MAX;
    for (int i = 0; i < 16; i++) {
        uint64_t a = read_cycles();
        uint64_t b = read_cycles();
        if (b - a < overhead) overhead = b - a;
    }

    // Warm-up
    for (size_t i = 0; i < WARMUP_ITERS; i++) keccak_f(A);

    printf("\r\n---BEGIN CSV---\r\n");
    printf("sample,iterations,total_cycles,instret,cycles_per_call,cycles_per_byte\r\n");

    for (size_t s = 0; s < samples; s++) {
        uint64_t i0 = read_instret();
        uint64_t t0 = read_cycles();
        for (size_t i = 0; i < iters; i++) keccak_f(A);
        uint64_t t1 = read_cycles();
        uint64_t i1 = read_instret();

        uint64_t total = t1 - t0;
        total = (total > overhead) ? total - overhead : 0;
        uint64_t instr = i1 - i0;

        uint64_t cpc_x100 = udiv64(total * 100, iters);
        per_call_x100[s] = cpc_x100;

        print_u64(s);          printf(",");
        print_u64(iters);      printf(",");
        print_u64(total);      printf(",");
        print_u64(instr);      printf(",");
        print_fx2(cpc_x100);   printf(",");
        print_fx2(udiv64(cpc_x100, RATE_BYTES));
        printf("\r\n");
    }
    printf("---END CSV---\r\n\r\n");

    // Statistics (all in x100)
    uint64_t sum = 0;
    for (size_t s = 0; s < samples; s++) sum += per_call_x100[s];
    uint64_t mean = udiv64(sum, samples);

    uint64_t sq = 0;
    for (size_t s = 0; s < samples; s++) {
        int64_t d = (int64_t)per_call_x100[s] - (int64_t)mean;
        sq += (uint64_t)(d * d);
    }
    uint64_t stddev = samples > 1 ? isqrt64(udiv64(sq, samples - 1)) : 0;

    sort_u64(per_call_x100, samples);
    uint64_t median = (samples % 2) ? per_call_x100[samples / 2]
    : (per_call_x100[samples / 2 - 1] + per_call_x100[samples / 2]) >> 1;

    // Checksum to verify the correctness of all iterations
    uint64_t chk = 0;
    for (size_t x = 0; x < 5; x++)
        for (size_t y = 0; y < 5; y++) chk ^= A[x][y];

        printf("keccak-f[1600] benchmark RISC-V (");
    print_u64(samples); printf(" samples x "); print_u64(iters);
    printf(" iterations)\r\n");

    printf("  min     : "); print_fx2(per_call_x100[0]);           printf(" cycles/call\r\n");
    printf("  mediane : "); print_fx2(median);                     printf(" cycles/call\r\n");
    printf("  avg   : "); print_fx2(mean);
    printf(" cycles/call (stddev "); print_fx2(stddev);            printf(")\r\n");
    printf("  max     : "); print_fx2(per_call_x100[samples - 1]); printf(" cycles/call\r\n");
    printf("  cycles/byte (mediana, rate 72 B): "); print_fx2(udiv64(median, RATE_BYTES)); printf("\r\n");
    printf("  overhead lettura contatore: "); print_u64(overhead); printf(" cycles (sottratto)\r\n");
    printf("  checksum: "); print_hex64(chk); printf("\r\n");

    return 0;
}

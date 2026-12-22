// Benchmark of keccak_f -> CSV

#define _POSIX_C_SOURCE 199309L
#include "keccak_c_lib.h"
#include "string.h"
#include "math.h"
#include "time.h"

#define WARMUP_ITERS 10000

static inline uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int cmp_double(const void *a, const void *b) {
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

int main(int argc, char **argv) {
    size_t samples = argc > 1 ? (size_t)strtoull(argv[1], NULL, 10) : 1000;
    size_t iters   = argc > 2 ? (size_t)strtoull(argv[2], NULL, 10) : 1000;
    const char *path = argc > 3 ? argv[3] : "keccak_bench.csv";

    if (samples == 0 || iters == 0) {
        fprintf(stderr, "samples e iters devono essere > 0\n");
        return 1;
    }

    double *per_call = malloc(samples * sizeof(double));
    if (!per_call) { fprintf(stderr, "malloc fallita\n"); return 1; }

    FILE *f = fopen(path, "w");
    if (!f) { perror("fopen"); free(per_call); return 1; }

    // Not banal initial state
     for (size_t x = 0; x < 5; x++)
        for (size_t y = 0; y < 5; y++)
            A[x][y] = 0x0123456789ABCDEFULL * (x * 5 + y + 1);

    // Warm-up: cache, brench prediction, CPU frequency
    for (size_t i = 0; i < WARMUP_ITERS; i++) keccak_f(A);

    fprintf(f, "sample,iterations,total_ns,ns_per_call,cycles_per_byte_at_1GHz\n");

    for (size_t s = 0; s < samples; s++) {
        uint64_t t0 = now_ns();
        for (size_t i = 0; i < iters; i++) keccak_f(A);
        uint64_t t1 = now_ns();

        uint64_t total = t1 - t0;
        double npc = (double)total / (double)iters;
        per_call[s] = npc;

        // ns/byte on the rate of SHA3-512 (72 byte) = cycles/byte at 1 GHz
        fprintf(f, "%zu,%zu,%llu,%.3f,%.3f\n",
                s, iters, (unsigned long long)total, npc, npc / 72.0);
    }
    fclose(f);

    // Stats calculation
    double sum = 0, sq = 0;
    for (size_t s = 0; s < samples; s++) sum += per_call[s];
    double mean = sum / (double)samples;
    for (size_t s = 0; s < samples; s++) sq += (per_call[s] - mean) * (per_call[s] - mean);
    double stddev = samples > 1 ? sqrt(sq / (double)(samples - 1)) : 0.0;

    qsort(per_call, samples, sizeof(double), cmp_double);
    double median = (samples % 2) ? per_call[samples / 2]
                                  : (per_call[samples / 2 - 1] + per_call[samples / 2]) / 2.0;

    // Checksum for the correctness of all the iterations
    uint64_t chk = 0;
    for (size_t x = 0; x < 5; x++)
        for (size_t y = 0; y < 5; y++) chk ^= A[x][y];

    printf("keccak-f[1600] benchmark (%zu samples x %zu iterations)\n", samples, iters);
    printf("  min     : %.2f ns/call\n", per_call[0]);
    printf("  mediane : %.2f ns/call\n", median);
    printf("  avg     : %.2f ns/call (stddev %.2f)\n", mean, stddev);
    printf("  max     : %.2f ns/call\n", per_call[samples - 1]);
    printf("  throughput (mediane): %.2f MB/s on rate 72 B\n", 72.0 / median * 1000.0);
    printf("  checksum: 0x%016llx\n", (unsigned long long)chk);
    printf("CSV written in: %s\n", path);

    free(per_call);
    return 0;
}

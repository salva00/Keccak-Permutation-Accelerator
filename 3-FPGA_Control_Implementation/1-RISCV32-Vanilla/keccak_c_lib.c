#include "keccak_c_lib.h"

uint64_t A[5][5];

uint64_t RC[24]={
0x0000000000000001ULL, 0x0000000000008082ULL,
0x800000000000808AULL, 0x8000000080008000ULL,
0x000000000000808BULL, 0x0000000080000001ULL,
0x8000000080008081ULL, 0x8000000000008009ULL,
0x000000000000008AULL, 0x0000000000000088ULL,
0x0000000080008009ULL, 0x000000008000000AULL,
0x000000008000808BULL, 0x800000000000008BULL,
0x8000000000008089ULL, 0x8000000000008003ULL,
0x8000000000008002ULL, 0x8000000000000080ULL,
0x000000000000800AULL, 0x800000008000000AULL,
0x8000000080008081ULL, 0x8000000000008080ULL,
0x0000000080000001ULL, 0x8000000080008008ULL
};

size_t r[5][5]={
{0, 36, 3, 41, 18},
{1, 44, 10, 45, 2},
{62, 6, 43, 15, 61},
{28, 55, 25, 21, 56},
{27, 20, 39, 8, 14}
};

void keccak_f(uint64_t A[5][5]){
    for (size_t i = 0; i < 24; i++){
        Round(A, RC[i]);
    }
}

void Round(uint64_t A[5][5], uint64_t RC) {
    uint64_t C[5];
    uint64_t D[5];
    uint64_t B[5][5];

    // 1. Theta (θ)
    for (size_t x = 0; x < 5; x++) {
        C[x] = A[x][0] ^ A[x][1] ^ A[x][2] ^ A[x][3] ^ A[x][4];
    }
    for (size_t x = 0; x < 5; x++) {
        D[x] = C[(x + 4) % 5] ^ rot(C[(x + 1) % 5], 1);
    }
    for (size_t x = 0; x < 5; x++) {
        for (size_t y = 0; y < 5; y++) {
            A[x][y] ^= D[x];
        }
    }

    // 2. Rho (ρ) e Pi (π)
    for (size_t x = 0; x < 5; x++) {
        for (size_t y = 0; y < 5; y++) {
            B[y][(2 * x + 3 * y) % 5] = rot(A[x][y], r[x][y]);
        }
    }

    // 3. Chi (χ)
    for (size_t x = 0; x < 5; x++) {
        for (size_t y = 0; y < 5; y++) {
            A[x][y] = B[x][y] ^ ((~B[(x + 1) % 5][y]) & B[(x + 2) % 5][y]);
        }
    }

    // 4. Iota (ι)
    A[0][0] ^= RC;
}

uint64_t rot(uint64_t K, size_t r){
    return r!=0 ? (K << r) | (K >> (64-r)) : K;
}

#include "stdio.h"
#include "stdlib.h"
#include "stdint.h"

// This code follows the structure presented at:
// https://keccak.team/keccak_specs_summary.html

// 1600 bit array for the application of kekkak 1600
// It is the complete permutation state array
extern uint64_t A[5][5];

// Static declaration of the RC structure
extern uint64_t RC[24];

extern size_t r[5][5];

// Layer implementation functions
void keccak_f(uint64_t A[5][5]);
void Round(uint64_t A[5][5], uint64_t RC);
uint64_t rot(uint64_t K, size_t r);

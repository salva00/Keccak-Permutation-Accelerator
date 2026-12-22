// /*
// * Code for the testing of the new peripheral in the architecture
// * Memory mapping respect the addresses:
// * #define _peripheral_Keccak_start  0x0000000000040000u
// * #define _peripheral_Keccak_end    0x0000000000050000u
// * defined in the simplyv_conf.h
// */

// #include "simplyv.h"
// #include <stdint.h>

// #define KECCAK_STATE (_peripheral_Keccak_start + 0x000U)
// #define KECCAK_CTRL (_peripheral_Keccak_start + 0x100U)
// #define KECCAK_STATUS (_peripheral_Keccak_start + 0x108U)
// #define KECCAK_INFO (_peripheral_Keccak_start + 0x110U)

// #define CTRL_START (1ULL << 0)
// #define STATUS_BUSY (1ULL << 0)
// #define STATUS_DONE (1ULL << 1)

// #define REG64(a) (*(volatile uint64_t*)(KECCAK_STATE + (a)))
// #define LANE(i) REG64(KECCAK_STATE + 8U*(i))


// // Utility functions
// static inline uint32_t rd32(uintptr_t a){
//     return *(volatile uint32_t *)a;
// }

// static inline uint32_t wr32(uintptr_t a, uint32_t v){
//     *(volatile uint32_t *)a = v;
// }



// int main(){
//     // Initialize the UART comminication system
//     simplyv_init();

//     printf("[TEST] ACC test\n\r");
    
//     uint32_t info_hi = rd32(KECCAK_INFO);
//     uint32_t info_lw = rd32(KECCAK_INFO + 0x004);
//     uint32_t status = rd32(KECCAK_STATUS);
//     uint32_t ctrl = rd32(KECCAK_CTRL);

//     printf("[INFO-rd] Readed: 0x%x %x\n\r",info_hi, info_lw);
//     printf("[STATUS-rd] Readed: 0x%x\n\r", status);
//     printf("[CTRL-rd] Readed: 0x%x\n\r", ctrl);
    
//     printf("\n[END TESTS] The end of the tests\n\r");

//     return SIMPLYV_OK;
// }

/*
* Code for the testing of the new peripheral in the architecture
* Memory mapping respect the addresses:
* #define _peripheral_Keccak_start  0x0000000000040000u
* #define _peripheral_Keccak_end    0x0000000000050000u
* defined in the simplyv_conf.h
*
* Test: write a 5x5 state matrix (lane i = x + 5*y), run Keccak-f[1600],
* read the result and compare it with the expected values.
* The bus is 32 bit: lane i -> low word at 8*i, high word at 8*i + 4.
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


// Utility functions
static inline uint32_t rd32(uintptr_t a){
    return *(volatile uint32_t *)a;
}

static inline void wr32(uintptr_t a, uint32_t v){
    *(volatile uint32_t *)a = v;
}


// Input matrix: lane i = i  (A[x][y] = x + 5*y)
static const uint64_t input[25] = {
     0,  1,  2,  3,  4,
     5,  6,  7,  8,  9,
    10, 11, 12, 13, 14,
    15, 16, 17, 18, 19,
    20, 21, 22, 23, 24
};

// Expected Keccak-f[1600] output (computed with a reference model)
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


int main(){
    // Initialize the UART comminication system
    simplyv_init();

    printf("[TEST] Keccak-f[1600] test\n\r");

    uint32_t info_lo = rd32(KECCAK_INFO);
    uint32_t info_hi = rd32(KECCAK_INFO + 0x004);
    printf("[INFO-rd] Readed: 0x%x %x\n\r", info_hi, info_lo);

    // 1) Write the input matrix
    for (int i = 0; i < 25; i++){
        wr32(LANE_LO(i), (uint32_t)(input[i]));
        wr32(LANE_HI(i), (uint32_t)(input[i] >> 32));
    }
    printf("[STATE-wr] Input matrix written\n\r");

    // 2) Start the permutation
    wr32(KECCAK_CTRL, CTRL_START);

    // 3) Poll STATUS until DONE
    uint32_t status;
    do {
        status = rd32(KECCAK_STATUS);
    } while (!(status & STATUS_DONE));
    printf("[STATUS-rd] Readed: 0x%x\n\r", status);

    // 4) Read the result and compare
    int errors = 0;
    for (int i = 0; i < 25; i++){
        uint32_t lo = rd32(LANE_LO(i));
        uint32_t hi = rd32(LANE_HI(i));
        uint32_t exp_lo = (uint32_t)(expected[i]);
        uint32_t exp_hi = (uint32_t)(expected[i] >> 32);

        if (lo == exp_lo && hi == exp_hi){
            printf("[LANE %d] 0x%08x%08x OK\n\r", i, hi, lo);
        } else {
            printf("[LANE %d] 0x%08x%08x ERR (exp 0x%08x%08x)\n\r",
                   i, hi, lo, exp_hi, exp_lo);
            errors++;
        }
    }

    // 5) Clear DONE (W1C)
    wr32(KECCAK_STATUS, STATUS_DONE);

    if (errors == 0) printf("[RESULT] PASS\n\r");
    else             printf("[RESULT] FAIL: %d lanes wrong\n\r", errors);

    printf("\n[END TESTS] The end of the tests\n\r");

    return SIMPLYV_OK;
}
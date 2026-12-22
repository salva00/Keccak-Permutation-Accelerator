// Compilation command from the working directory:
//  gcc -std=c99 -Wall keccak_hand.c keccak_c_lib.c -o keccak1600

#include "keccak_c_lib.h"
#include "time.h"

// This code follows the specifications on the webpage:
// https://keccak.team/keccak_specs_summary.html
// Last time visited: 18/08/2026

// For the SHA3-512 we set these values:
size_t r_bitrate = 576;
size_t c_capacity = 1024;
uint64_t Mbits = 0x0000000000000006ULL;

// Sponge function signature updated to receive message and output pointers
void keccak(const uint8_t *Mbytes, size_t mbytes_len, uint8_t *Z, size_t output_len);

int main(){
    uint8_t Mbytes[] = "Test Message";
    size_t mbytes_len = sizeof(Mbytes) - 1;
    size_t output_len = 64;
    uint8_t Z[64];

    clock_t start = clock();
    keccak(Mbytes, mbytes_len, Z, output_len);
    clock_t end = clock();

    // With the clock() function we can only measure processing time
    // without considering the scheduler and system management.
    double processing_time = ((double)(end-start))/CLOCKS_PER_SEC;
    processing_time = processing_time*1000;

    uint8_t expected_output[64] = {
        0x07, 0x31, 0x92, 0xa4, 0xba, 0x72, 0xe0, 0x85,
        0xa6, 0x9e, 0x40, 0xbf, 0x0e, 0x80, 0x3a, 0x2d,
        0x57, 0xaa, 0x5f, 0xf8, 0xe5, 0x49, 0xc0, 0x30,
        0xa8, 0x37, 0x7f, 0x7e, 0xf5, 0x85, 0xdf, 0x69,
        0x5d, 0x44, 0x17, 0x93, 0xcc, 0xd1, 0xc7, 0xf4,
        0x52, 0x5c, 0x08, 0x69, 0x89, 0x43, 0xe5, 0x86,
        0x7b, 0x3c, 0xe2, 0x2c, 0xe4, 0xf4, 0xc3, 0x49,
        0xf5, 0x2b, 0xd7, 0x91, 0xa4, 0xcd, 0xb4, 0x36
    };

    printf("Calculed Digest:\n");
    int has_error = 0;

    for (size_t i = 0; i < output_len; i++) {
        printf("%02x", Z[i]);
        if (Z[i] != expected_output[i]) {
            has_error = 1;
        }
    }
    printf("\n");

    if (has_error) {
        printf("WRONG VALUE [X]!\n");
        for (size_t i = 0; i < output_len; i++) {
            if (Z[i] != expected_output[i]) {
                printf("Mismatch at byte %zu: got 0x%02x, expected 0x%02x\n", i, Z[i], expected_output[i]);
            }
        }
    } else {
        printf("CORRECT VALUE [V]!\n");
    }

    printf("Processing time: %f us\n", processing_time*1000);

    return 0;
}

void keccak(const uint8_t *Mbytes, size_t mbytes_len, uint8_t *Z, size_t output_len) {
    size_t rate_bytes = r_bitrate / 8; // 576 / 8 = 72 byte for block

    // Padding
    size_t total_len = mbytes_len + 1;
    while (total_len % rate_bytes != 0) {
        total_len++;
    }

    uint8_t P[256] = {0};
    if (total_len > sizeof(P)) {
        return; // Control of limits
    }

    // Target element copy
    for (size_t i = 0; i < mbytes_len; i++) {
        P[i] = Mbytes[i];
    }

    // Insert of the final part of the bits string
    P[mbytes_len] = (uint8_t)Mbits;

    // the Xor Phase (Algorithm description)
    P[total_len - 1] ^= 0x80;

    // Initialization of the state permutation matrix
    for (size_t x = 0; x < 5; x++) {
        for (size_t y = 0; y < 5; y++) {
            A[x][y] = 0;
        }
    }

    // Absorbing phase -> from the message to the A state permutation array
    size_t w_count = r_bitrate / 64;
    for (size_t offset = 0; offset < total_len; offset += rate_bytes) {
        for (size_t i = 0; i < w_count; i++) {
            size_t x = i % 5;
            size_t y = i / 5;

            // Insert of the plane and shifted target content in the state structure
            uint64_t Pi_word = 0;
            for (int b = 0; b < 8; b++) {
                Pi_word |= ((uint64_t)P[offset + i * 8 + b]) << (8 * b);
            }

            // Insertion
            A[x][y] ^= Pi_word;
        }
        // Apply N-times (total_len required) of the steps previously described
        keccak_f(A);
    }

    // Squeezing phase
    // "Compression" phase for adapt the output at the lenght described
    size_t z_idx = 0;
    while (z_idx < output_len) {
        for (size_t i = 0; i < w_count && z_idx < output_len; i++) {
            size_t x = i % 5;
            size_t y = i / 5;
            uint64_t val = A[x][y];
            for (int b = 0; b < 8 && z_idx < output_len; b++) {
                Z[z_idx++] = (uint8_t)(val & 0xFF);
                val = val >> 8;
            }
        }
        if (z_idx < output_len) {
            keccak_f(A);
        }
    }
}

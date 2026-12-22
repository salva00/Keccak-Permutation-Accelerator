CC     = gcc
CFLAGS = -O2 -Wall

LIB    = keccak_c_lib.c keccak_c_lib.h

# Default: programma di test SHA3-512 (keccak_hand.c)
all: keccak_hand

keccak_hand: keccak_hand.c $(LIB)
	$(CC) $(CFLAGS) -o $@ keccak_hand.c keccak_c_lib.c

# Benchmark di keccak_f -> CSV
bench: keccak_bench

keccak_bench: keccak_bench.c $(LIB)
	$(CC) $(CFLAGS) -o $@ keccak_bench.c keccak_c_lib.c -lm

clean:
	rm -f keccak_hand keccak_bench keccak_bench.csv

.PHONY: all bench clean

# C Scripts
The C scripts implement and use the Keccak algorithm on the synthesized architecture.
- `0-test`: runs the Keccak algorithm on the dedicated architecture and checks that it works correctly with different inputs

- `1-RISCV32-Vanilla`: does not use the accelerator; the Keccak algorithm runs entirely in software on the RISC-V core

- `2-HW-Accelerator`: uses the new hardware accelerator for the Keccak function, following its interface (written by the same AI)

- `3-HW-Accelerator-irq`: uses the hardware accelerator for the Keccak function in interrupt-driven mode (written by the same AI)

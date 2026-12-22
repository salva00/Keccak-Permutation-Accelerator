# Experiments
This directory contains the following files:
- `bench_compare_bm_acc.py`: Python script that plots the means of the two experiments as histograms.

- `bench_compare.py`: Python script that plots the means of the two experiments as histograms (for the Keccak algorithm run on a standard PC).

- `data_files/`: Contains the data generated for each architecture:
    - `c_data.csv`: Data from a run of the vanilla Keccak algorithm on a general-purpose computer (Intel Core Ultra 5 235U, no dedicated GPU).

    - `c_riscv32.csv`: Data from a run of the vanilla Keccak algorithm on a 32-bit RISC-V processor (CV32E40P).

    - `v1_data.csv`: Data from a run of the Keccak algorithm with hardware accelerator support (first version).

    - `v2_data.csv`: Data from a run of the Keccak algorithm with hardware accelerator support (second version).
    
    - `v1_irq_data.csv`: Data from a run of the Keccak algorithm hardware accelerator interrupt-dreaven support (first version)
    
    - `v2_irq_data.csv`: Data from a run of the Keccak algorithm hardware accelerator interrupt-dreaven support (second version)
    
    - `v2_pipe_data.csv` : Data from a run of the Keccak algorithm hardware accelerator of second pipelined version
    
    - `v3_data.csv` : Data from a run ot the Keccak algorithm hardware accelerator of the third double-buffering, pipelined version

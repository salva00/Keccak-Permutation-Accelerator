import matplotlib.pyplot as plt
import pandas as pd

# board CPU clock frequency in MHz
CLK_MHZ = 20.0

if __name__=="__main__":
        # [DATA READING]

        # Polling driven data for the accelerator based architecture
        v1_data = pd.read_csv("data_files/v1_data.csv")
        v2_data = pd.read_csv("data_files/v2_data.csv")

        # Interrupt driven data for the accelerator based architecture
        v1_irq_data = pd.read_csv("data_files/v1_irq_data.csv") 
        v2_irq_data = pd.read_csv("data_files/v2_irq_data.csv")
        
        v2_pipe_data = pd.read_csv("data_files/v2_pipe.csv")
        v3_data = pd.read_csv("data_files/v3_data.csv")


        # C32E40P data from the board implementation
        riscv_data = pd.read_csv("data_files/c_riscv32.csv")


        # [DATA SEPARATION]
        v1_total = v1_data["total_cyc"]
        v1_write = v1_data["write_cyc"]
        v1_compare = v1_data["compute_cyc"]
        v1_read = v1_data["read_cyc"]
        
        v2_total = v2_data["total_cyc"]
        v2_write = v2_data["write_cyc"]
        v2_compare = v2_data["compute_cyc"]
        v2_read = v2_data["read_cyc"]
        
        v1_irq_total = v1_irq_data["total_cyc"]
        v1_irq_write = v1_irq_data["write_cyc"]
        v1_irq_compare = v1_irq_data["compute_cyc"]
        v1_irq_read = v1_irq_data["read_cyc"]

        v2_irq_total = v2_irq_data["total_cyc"]
        v2_irq_write = v2_irq_data["write_cyc"]
        v2_irq_compare = v2_irq_data["compute_cyc"]
        v2_irq_read = v2_irq_data["read_cyc"]

        v2_pipe_total = v2_pipe_data["total_cyc"]
        v2_pipe_write = v2_pipe_data["write_cyc"]
        v2_pipe_compare = v2_pipe_data["compute_cyc"]
        v2_pipe_read = v2_pipe_data["read_cyc"]

        v3_total = v3_data["total_cyc"]
        v3_write = v3_data["write_cyc"]
        v3_compare = v3_data["compute_cyc"]
        v3_read = v3_data["read_cyc"]

        riscv_total = riscv_data["total_cyc"]


        # Mean Evaluation
        v1_total_mean = v1_total.mean()
        v1_write_mean = v1_write.mean()
        v1_compare_mean = v1_compare.mean()
        v1_read_mean = v1_read.mean()

        v2_total_mean = v2_total.mean()
        v2_write_mean = v2_write.mean()
        v2_compare_mean = v2_compare.mean()
        v2_read_mean = v2_read.mean()

        v1_irq_total_mean = v1_irq_total.mean()
        v1_irq_write_mean = v1_irq_write.mean()
        v1_irq_compare_mean = v1_irq_compare.mean()
        v1_irq_read_mean = v1_irq_read.mean()

        v2_irq_total_mean = v2_irq_total.mean()
        v2_irq_write_mean = v2_irq_write.mean()
        v2_irq_compare_mean = v2_irq_compare.mean()
        v2_irq_read_mean = v2_irq_read.mean()

        v2_pipe_total_mean = v2_pipe_total.mean()
        v2_pipe_write_mean = v2_pipe_write.mean()
        v2_pipe_compare_mean = v2_pipe_compare.mean()
        v2_pipe_read_mean = v2_pipe_read.mean()

        v3_total_mean = v3_total.mean()
        v3_write_mean = v3_write.mean()
        v3_compare_mean = v3_compare.mean()
        v3_read_mean = v3_read.mean()

        riscv_total_mean = riscv_total.mean()


        # [PLOTS]
        
        plt.figure("Comparations", figsize=(13, 7))
        
        # ax1 = plt.subplot(3,2,1)
        # plt.bar("Bare Metal RiscV", riscv_total_mean,
        #         edgecolor='black', linewidth=1.2)
        # plt.yscale("log")
        # plt.ylabel("ns (log scale)")

        ax1 = plt.subplot(2,3,1)
        plt.bar("ACC V1 Polling", v1_total_mean, color="blue",
                edgecolor='black', linewidth=1.2)
        plt.yscale("log")
        plt.ylabel("Cycles")

        plt.subplot(2,3,2,sharey=ax1)
        plt.bar("ACC V2 Polling", v2_total_mean, color="orange",
                edgecolor='black', linewidth=1.2)
        plt.yscale("log")
        plt.ylabel("Cycles)")

        plt.subplot(2,3,4,sharey=ax1)
        plt.bar("ACC V1 irq", v1_irq_total_mean, color="blue",
                edgecolor='black', linewidth=1.2)
        plt.yscale("log")
        plt.ylabel("Cycles")

        plt.subplot(2,3,5,sharey=ax1)
        plt.bar("ACC V2 irq", v2_irq_total_mean, color="orange",
                edgecolor='black', linewidth=1.2)
        plt.yscale("log")
        plt.ylabel("Cycles")

        plt.subplot(2,3,3, sharey=ax1)
        plt.bar("ACC V2 Pipelined", v2_pipe_total_mean, color="yellow",
                edgecolor='black', linewidth=1.2)
        plt.yscale("log")
        plt.ylabel("Cycles")


        plt.subplot(2,3,6, sharey=ax1)
        plt.bar("ACC V3 Polling", v3_total_mean, color="green",
                edgecolor='black', linewidth=1.2)
        plt.yscale("log")
        plt.ylabel("Cycles")

        plt.show()

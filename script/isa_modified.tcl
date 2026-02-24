# Clear the environment
clear -all

# Get the directory where this script is located
set script_dir [file dirname [file normalize [info script]]]
set project_dir [file dirname $script_dir]

# Analyze all biriscv source files (Verilog)
# Use glob to find all .v files recursively within the biriscv directory
analyze -v2k {*}[glob -nocomplain $project_dir/biriscv/*/*.v]

# Analyze the SystemVerilog assertion file
analyze -sv $project_dir/property/isa.sv

# Elaborate the top-level design unit (DUV)
elaborate -top riscv_top

# Setup global clock and reset signals
# riscv_top uses an active-high reset (rst_i)
clock clk_i
reset rst_i

# --- Assumptions ---
# Set simple assumptions for the formal run.
# Complex, design-specific assumptions are avoided for initial setup.

# Assume interrupts are not active during the run
assume {intr_i == 1'b0}

# Assume a default reset vector
assume {reset_vector_i == 32'h80000000}

# --- AXI Assumptions (Simplified Memory Model) ---
# Assume memory is always ready to accept requests from the CPU
assume {axi_i_awready_i == 1'b1}
assume {axi_i_wready_i == 1'b1}
assume {axi_i_arready_i == 1'b1}
assume {axi_d_awready_i == 1'b1}
assume {axi_d_wready_i == 1'b1}
assume {axi_d_arready_i == 1'b1}

# Assume valid responses from memory whenever the CPU makes a valid request
# This models a single-cycle, ideal memory for formal purposes
assume {axi_i_bvalid_i == (axi_i_awvalid_o && axi_i_awready_i)}
assume {axi_i_rvalid_i == (axi_i_arvalid_o && axi_i_arready_i)}
assume {axi_d_bvalid_i == (axi_d_awvalid_o && axi_d_awready_i)}
assume {axi_d_rvalid_i == (axi_d_arvalid_o && axi_d_arready_i)}

# Assume default AXI response values (OKAY, no errors)
assume {axi_i_bresp_i == 2'b00}
assume {axi_i_rresp_i == 2'b00}
assume {axi_d_bresp_i == 2'b00}
assume {axi_d_rresp_i == 2'b00}

# Assume single-beat transfers for simplicity
assume {axi_i_rlast_i == 1'b1}
assume {axi_d_rlast_i == 1'b1}

# --- Proof ---
# Set a time limit for the prover
set_prove_time_limit 500000s

# Run the proof on all properties
prove -all
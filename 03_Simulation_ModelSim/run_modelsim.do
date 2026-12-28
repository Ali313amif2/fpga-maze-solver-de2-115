# =============================================================================
# ModelSim-Altera Simulation Script for FPGA Maze Solver (DE2-115)
# Run from the root submission folder: do 03_Simulation_ModelSim/run_modelsim.do
# =============================================================================
vlib work
vmap work work

vlog -work work 01_RTL_Verilog/maze_rom.v
vlog -work work 01_RTL_Verilog/bfs_maze_solver.v
vlog -work work 01_RTL_Verilog/clock_divider.v
vlog -work work 01_RTL_Verilog/robot_animator.v
vlog -work work 01_RTL_Verilog/vga_controller.v
vlog -work work 01_RTL_Verilog/maze_vga_renderer.v
vlog -work work 01_RTL_Verilog/seven_seg_decoder.v
vlog -work work 01_RTL_Verilog/top_maze_solver_de2_115.v
vlog -work work 03_Simulation_ModelSim/tb_maze_solver.v

vsim -voptargs=+acc work.tb_maze_solver

add wave -divider "Control & Selection"
add wave -radix binary /tb_maze_solver/clk /tb_maze_solver/rst_n /tb_maze_solver/start_solve
add wave -radix unsigned /tb_maze_solver/maze_sel

add wave -divider "BFS FSM & Metrics"
add wave -radix unsigned /tb_maze_solver/fsm_state /tb_maze_solver/visited_count /tb_maze_solver/path_length
add wave -radix binary /tb_maze_solver/solve_done /tb_maze_solver/path_found

add wave -divider "ROM & Reconstructed Path"
add wave -radix hex /tb_maze_solver/rom_addr /tb_maze_solver/path_cell_out

run -all
wave zoom full

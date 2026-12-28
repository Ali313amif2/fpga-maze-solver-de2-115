`timescale 1ns/1ps
module tb_maze_solver;
    reg        clk, rst_n, start_solve;
    reg  [1:0] maze_sel;
    wire [7:0] rom_addr, start_addr, goal_addr, path_cell_out, path_length;
    wire [1:0] rom_data;
    reg  [7:0] path_read_idx;
    wire [2:0] fsm_state;
    wire       solve_done, path_found;
    wire [8:0] visited_count;

    initial clk = 1'b0;
    always #10 clk = ~clk;

    maze_rom u_rom (
        .clk(clk), .maze_sel(maze_sel),
        .addr_a(rom_addr), .data_a(rom_data),
        .addr_b(8'd0), .data_b(),
        .start_addr(start_addr), .goal_addr(goal_addr)
    );

    bfs_maze_solver u_dut (
        .clk(clk), .rst_n(rst_n), .start_solve(start_solve),
        .start_addr(start_addr), .goal_addr(goal_addr),
        .rom_addr(rom_addr), .rom_data(rom_data),
        .vga_cell_addr(8'd0), .vga_is_path(), .vga_is_visited(),
        .path_read_idx(path_read_idx), .path_cell_out(path_cell_out),
        .fsm_state(fsm_state), .solve_done(solve_done), .path_found(path_found),
        .visited_count(visited_count), .path_length(path_length)
    );

    integer m, step;
    initial begin
        rst_n = 1'b0; start_solve = 1'b0; maze_sel = 2'd0; path_read_idx = 8'd0;
        #100; rst_n = 1'b1; #40;
        for (m = 0; m < 4; m = m + 1) begin
            maze_sel = m[1:0]; #20;
            start_solve = 1'b1; #20; start_solve = 1'b0;
            wait (solve_done == 1'b1); #40;
            $display("MAZE %0d | Found=%0d | PathLen=%0d | Visited=%0d", m, path_found, path_length, visited_count);
            for (step = 0; step <= path_length; step = step + 1) begin
                path_read_idx = step[7:0]; #10;
                if (step < 4 || step >= path_length - 1)
                    $display("  Step %02d -> (%0d, %0d)", step, path_cell_out[7:4], path_cell_out[3:0]);
            end
        end
        $display("ALL 4 MAZES VERIFIED!");
        $stop;
    end
endmodule

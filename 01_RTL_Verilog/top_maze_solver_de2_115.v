// =============================================================================
// Module: top_maze_solver_de2_115
// Target: Altera DE2-115 (Cyclone IV EP4CE115F29C7)
// =============================================================================
module top_maze_solver_de2_115 (
    input  wire       CLOCK_50,
    input  wire [3:0] KEY,
    input  wire [4:0] SW,
    output wire       VGA_CLK,
    output wire       VGA_HS,
    output wire       VGA_VS,
    output wire       VGA_BLANK_N,
    output wire       VGA_SYNC_N,
    output wire [7:0] VGA_R,
    output wire [7:0] VGA_G,
    output wire [7:0] VGA_B,
    output wire [6:0] HEX0,
    output wire [6:0] HEX1,
    output wire [6:0] HEX2,
    output wire [6:0] HEX3,
    output wire [6:0] HEX4,
    output wire [6:0] HEX5,
    output wire [7:0] LEDG,
    output wire [7:0] LEDR
);

    wire rst_n = KEY[0];
    wire clk_25m, anim_tick;

    clock_divider u_clk_div (
        .clk_50m(CLOCK_50), .rst_n(rst_n), .speed_sel(SW[3:2]),
        .clk_25m(clk_25m), .anim_tick(anim_tick)
    );
    assign VGA_CLK = clk_25m;

    reg [3:0] key_d1, key_d2;
    reg [1:0] maze_sel_d1;
    reg       init_trigger;

    always @(posedge CLOCK_50 or negedge rst_n) begin
        if (!rst_n) begin
            key_d1 <= 4'b1111; key_d2 <= 4'b1111;
            maze_sel_d1 <= SW[1:0]; init_trigger <= 1'b1;
        end else begin
            key_d1 <= KEY; key_d2 <= key_d1;
            maze_sel_d1 <= SW[1:0]; init_trigger <= 1'b0;
        end
    end

    wire key1_pulse  = key_d2[1] & ~key_d1[1];
    wire key2_pulse  = key_d2[2] & ~key_d1[2];
    wire key3_pulse  = key_d2[3] & ~key_d1[3];
    wire maze_change = (SW[1:0] != maze_sel_d1);
    wire start_solve = init_trigger | key1_pulse | maze_change;

    wire [7:0] rom_addr_solver, rom_addr_vga, start_addr, goal_addr;
    wire [1:0] rom_data_solver, rom_data_vga;

    maze_rom u_maze_rom (
        .clk(CLOCK_50), .maze_sel(SW[1:0]),
        .addr_a(rom_addr_solver), .data_a(rom_data_solver),
        .addr_b(rom_addr_vga),    .data_b(rom_data_vga),
        .start_addr(start_addr),  .goal_addr(goal_addr)
    );

    wire       vga_is_path, vga_is_visited, solve_done, path_found;
    wire [7:0] robot_step_idx, robot_cell, path_length;
    wire [2:0] fsm_state;
    wire [8:0] visited_count;

    bfs_maze_solver u_bfs_solver (
        .clk(CLOCK_50), .rst_n(rst_n), .start_solve(start_solve),
        .start_addr(start_addr), .goal_addr(goal_addr),
        .rom_addr(rom_addr_solver), .rom_data(rom_data_solver),
        .vga_cell_addr(rom_addr_vga), .vga_is_path(vga_is_path), .vga_is_visited(vga_is_visited),
        .path_read_idx(robot_step_idx), .path_cell_out(robot_cell),
        .fsm_state(fsm_state), .solve_done(solve_done), .path_found(path_found),
        .visited_count(visited_count), .path_length(path_length)
    );

    wire robot_reached_goal, anim_paused;

    robot_animator u_animator (
        .clk(CLOCK_50), .rst_n(rst_n), .restart(start_solve),
        .solve_done(solve_done), .path_found(path_found), .path_length(path_length),
        .anim_tick(anim_tick), .pause_toggle(key2_pulse), .single_step(key3_pulse),
        .robot_step_idx(robot_step_idx), .robot_reached_goal(robot_reached_goal), .anim_paused(anim_paused)
    );

    wire [9:0] pixel_x, pixel_y;
    wire       video_on;

    vga_controller u_vga_ctrl (
        .clk_25m(clk_25m), .rst_n(rst_n),
        .vga_hs(VGA_HS), .vga_vs(VGA_VS), .vga_blank_n(VGA_BLANK_N), .vga_sync_n(VGA_SYNC_N),
        .pixel_x(pixel_x), .pixel_y(pixel_y), .video_on(video_on)
    );

    maze_vga_renderer u_renderer (
        .video_on(video_on), .pixel_x(pixel_x), .pixel_y(pixel_y),
        .cell_addr(rom_addr_vga), .cell_type(rom_data_vga),
        .cell_is_path(vga_is_path), .cell_is_visited(vga_is_visited),
        .solve_done(solve_done), .path_color_sel(SW[4]),
        .robot_cell(solve_done ? robot_cell : start_addr),
        .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B)
    );

    wire [3:0] pl_h, pl_t, pl_o, vc_h, vc_t, vc_o;
    bin9_to_bcd u_bcd_path (.bin({1'b0, path_length}), .hundreds(pl_h), .tens(pl_t), .ones(pl_o));
    bin9_to_bcd u_bcd_vis  (.bin(visited_count),       .hundreds(vc_h), .tens(vc_t), .ones(vc_o));

    seven_seg_decoder u_hex0 (.digit(pl_o), .seg(HEX0));
    seven_seg_decoder u_hex1 (.digit(pl_t), .seg(HEX1));
    seven_seg_decoder u_hex2 (.digit(pl_h), .seg(HEX2));
    seven_seg_decoder u_hex3 (.digit(vc_o), .seg(HEX3));
    seven_seg_decoder u_hex4 (.digit(vc_t), .seg(HEX4));
    seven_seg_decoder u_hex5 (.digit(vc_h), .seg(HEX5));

    assign LEDG = {4'b0000, anim_paused, robot_reached_goal, path_found, solve_done};
    assign LEDR = {3'b000, SW[1:0], fsm_state};

endmodule

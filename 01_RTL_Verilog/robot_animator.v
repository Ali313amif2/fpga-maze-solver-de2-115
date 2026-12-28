// =============================================================================
// Module: robot_animator
// Description: Controls step-by-step movement of the robot along the shortest
//              path discovered by the BFS solver, supporting pause/resume and
//              manual single-stepping.
// =============================================================================
module robot_animator (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       restart,
    input  wire       solve_done,
    input  wire       path_found,
    input  wire [7:0] path_length,
    input  wire       anim_tick,
    input  wire       pause_toggle,
    input  wire       single_step,
    output reg  [7:0] robot_step_idx,
    output reg        robot_reached_goal,
    output reg        anim_paused
);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            robot_step_idx     <= 8'd0;
            robot_reached_goal <= 1'b0;
            anim_paused        <= 1'b0;
        end else if (restart) begin
            robot_step_idx     <= 8'd0;
            robot_reached_goal <= 1'b0;
        end else begin
            if (pause_toggle)
                anim_paused <= ~anim_paused;

            if (solve_done && path_found) begin
                if (robot_step_idx < path_length) begin
                    if ((!anim_paused && anim_tick) || (anim_paused && single_step)) begin
                        robot_step_idx <= robot_step_idx + 8'd1;
                        if (robot_step_idx + 8'd1 == path_length)
                            robot_reached_goal <= 1'b1;
                    end
                end else begin
                    robot_reached_goal <= 1'b1;
                end
            end
        end
    end

endmodule

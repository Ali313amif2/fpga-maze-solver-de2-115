// =============================================================================
// Module: bfs_maze_solver
// Description: Pure hardware Breadth-First Search (BFS) shortest-path solver
//              with hardware FIFO Queue, Visited Bitmap, Parent-Direction RAM,
//              and Path Reconstruction FSM for a 16x16 maze.
// =============================================================================
module bfs_maze_solver (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       start_solve,
    input  wire [7:0] start_addr,
    input  wire [7:0] goal_addr,

    output reg  [7:0] rom_addr,
    input  wire [1:0] rom_data,

    input  wire [7:0] vga_cell_addr,
    output wire       vga_is_path,
    output wire       vga_is_visited,

    input  wire [7:0] path_read_idx,
    output wire [7:0] path_cell_out,

    output reg  [2:0] fsm_state,
    output reg        solve_done,
    output reg        path_found,
    output reg  [8:0] visited_count,
    output reg  [7:0] path_length
);

    localparam [2:0]
        S_IDLE        = 3'd0,
        S_CLEAR       = 3'd1,
        S_POP_NODE    = 3'd2,
        S_REQ_NEIGH   = 3'd3,
        S_CHECK_NEIGH = 3'd4,
        S_BACKTRACK   = 3'd5,
        S_DONE        = 3'd6,
        S_NO_PATH     = 3'd7;

    reg [255:0] visited_map;
    reg [255:0] path_map;
    reg [1:0]   parent_dir [0:255];
    reg [7:0]   queue_mem  [0:255];
    reg [7:0]   rev_path   [0:255];

    reg [7:0] q_head;
    reg [7:0] q_tail;
    reg [8:0] q_count;

    reg [7:0] curr_node;
    reg [1:0] dir_idx;
    reg [7:0] neigh_node;
    reg       neigh_valid;

    reg [7:0] bt_node;
    reg [7:0] bt_len;

    assign vga_is_path    = path_map[vga_cell_addr];
    assign vga_is_visited = visited_map[vga_cell_addr];
    wire [7:0] rev_idx    = (path_length >= path_read_idx) ? (path_length - path_read_idx) : 8'd0;
    assign path_cell_out  = rev_path[rev_idx];

    wire [3:0] curr_r = curr_node[7:4];
    wire [3:0] curr_c = curr_node[3:0];

    reg  [3:0] next_r;
    reg  [3:0] next_c;
    reg        in_bounds;

    always @(*) begin
        next_r    = curr_r;
        next_c    = curr_c;
        in_bounds = 1'b0;
        case (dir_idx)
            2'd0: if (curr_r > 4'd0)  begin next_r = curr_r - 4'd1; in_bounds = 1'b1; end
            2'd1: if (curr_c < 4'd15) begin next_c = curr_c + 4'd1; in_bounds = 1'b1; end
            2'd2: if (curr_r < 4'd15) begin next_r = curr_r + 4'd1; in_bounds = 1'b1; end
            2'd3: if (curr_c > 4'd0)  begin next_c = curr_c - 4'd1; in_bounds = 1'b1; end
        endcase
    end

    wire [3:0] bt_r = bt_node[7:4];
    wire [3:0] bt_c = bt_node[3:0];
    wire [1:0] bt_d = parent_dir[bt_node];
    reg  [7:0] prev_node;

    always @(*) begin
        case (bt_d)
            2'd0: prev_node = {bt_r + 4'd1, bt_c};
            2'd1: prev_node = {bt_r, bt_c - 4'd1};
            2'd2: prev_node = {bt_r - 4'd1, bt_c};
            2'd3: prev_node = {bt_r, bt_c + 4'd1};
            default: prev_node = bt_node;
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fsm_state     <= S_IDLE;
            visited_map   <= 256'd0;
            path_map      <= 256'd0;
            q_head        <= 8'd0;
            q_tail        <= 8'd0;
            q_count       <= 9'd0;
            curr_node     <= 8'd0;
            dir_idx       <= 2'd0;
            rom_addr      <= 8'd0;
            neigh_node    <= 8'd0;
            neigh_valid   <= 1'b0;
            bt_node       <= 8'd0;
            bt_len        <= 8'd0;
            solve_done    <= 1'b0;
            path_found    <= 1'b0;
            visited_count <= 9'd0;
            path_length   <= 8'd0;
        end else begin
            if (start_solve) begin
                fsm_state <= S_CLEAR;
            end else begin
                case (fsm_state)
                    S_IDLE: begin end

                    S_CLEAR: begin
                        visited_map             <= 256'd0;
                        visited_map[start_addr] <= 1'b1;
                        path_map                <= 256'd0;
                        queue_mem[8'd0]         <= start_addr;
                        q_head                  <= 8'd0;
                        q_tail                  <= 8'd1;
                        q_count                 <= 9'd1;
                        visited_count           <= 9'd1;
                        path_length             <= 8'd0;
                        solve_done              <= 1'b0;
                        path_found              <= 1'b0;
                        fsm_state               <= S_POP_NODE;
                    end

                    S_POP_NODE: begin
                        if (q_count == 9'd0) begin
                            solve_done <= 1'b1;
                            path_found <= 1'b0;
                            fsm_state  <= S_NO_PATH;
                        end else begin
                            curr_node <= queue_mem[q_head];
                            q_head    <= q_head + 8'd1;
                            q_count   <= q_count - 9'd1;
                            dir_idx   <= 2'd0;
                            if (queue_mem[q_head] == goal_addr) begin
                                bt_node   <= goal_addr;
                                bt_len    <= 8'd0;
                                fsm_state <= S_BACKTRACK;
                            end else begin
                                fsm_state <= S_REQ_NEIGH;
                            end
                        end
                    end

                    S_REQ_NEIGH: begin
                        neigh_node  <= {next_r, next_c};
                        neigh_valid <= in_bounds;
                        rom_addr    <= {next_r, next_c};
                        fsm_state   <= S_CHECK_NEIGH;
                    end

                    S_CHECK_NEIGH: begin
                        if (neigh_valid && (rom_data != 2'd1) && !visited_map[neigh_node]) begin
                            visited_map[neigh_node] <= 1'b1;
                            parent_dir[neigh_node]  <= dir_idx;
                            queue_mem[q_tail]       <= neigh_node;
                            q_tail                  <= q_tail + 8'd1;
                            q_count                 <= q_count + 9'd1;
                            visited_count           <= visited_count + 9'd1;

                            if (neigh_node == goal_addr) begin
                                bt_node   <= goal_addr;
                                bt_len    <= 8'd0;
                                fsm_state <= S_BACKTRACK;
                            end else if (dir_idx == 2'd3) begin
                                fsm_state <= S_POP_NODE;
                            end else begin
                                dir_idx   <= dir_idx + 2'd1;
                                fsm_state <= S_REQ_NEIGH;
                            end
                        end else begin
                            if (dir_idx == 2'd3) begin
                                fsm_state <= S_POP_NODE;
                            end else begin
                                dir_idx   <= dir_idx + 2'd1;
                                fsm_state <= S_REQ_NEIGH;
                            end
                        end
                    end

                    S_BACKTRACK: begin
                        path_map[bt_node] <= 1'b1;
                        rev_path[bt_len]  <= bt_node;
                        if (bt_node == start_addr) begin
                            path_length <= bt_len;
                            solve_done  <= 1'b1;
                            path_found  <= 1'b1;
                            fsm_state   <= S_DONE;
                        end else begin
                            bt_node <= prev_node;
                            bt_len  <= bt_len + 8'd1;
                        end
                    end

                    S_DONE:    begin end
                    S_NO_PATH: begin end
                    default:   fsm_state <= S_IDLE;
                endcase
            end
        end
    end

endmodule

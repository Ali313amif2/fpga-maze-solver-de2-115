// =============================================================================
// Module: maze_vga_renderer
// Description: Renders the 16x16 maze (30x30 px per cell) centered on 640x480.
// =============================================================================
module maze_vga_renderer (
    input  wire       video_on,
    input  wire [9:0] pixel_x,
    input  wire [9:0] pixel_y,
    output wire [7:0] cell_addr,
    input  wire [1:0] cell_type,
    input  wire       cell_is_path,
    input  wire       cell_is_visited,
    input  wire       solve_done,
    input  wire       path_color_sel,
    input  wire [7:0] robot_cell,
    output reg  [7:0] vga_r,
    output reg  [7:0] vga_g,
    output reg  [7:0] vga_b
);

    wire in_maze = (pixel_x >= 10'd80) && (pixel_x < 10'd560) && (pixel_y < 10'd480);
    wire [9:0] rel_x = pixel_x - 10'd80;
    wire [9:0] rel_y = pixel_y;

    reg [3:0] cell_col, cell_row;
    reg [4:0] local_x, local_y;

    always @(*) begin
        if      (rel_x < 10'd30)  begin cell_col = 4'd0;  local_x = rel_x - 10'd0;   end
        else if (rel_x < 10'd60)  begin cell_col = 4'd1;  local_x = rel_x - 10'd30;  end
        else if (rel_x < 10'd90)  begin cell_col = 4'd2;  local_x = rel_x - 10'd60;  end
        else if (rel_x < 10'd120) begin cell_col = 4'd3;  local_x = rel_x - 10'd90;  end
        else if (rel_x < 10'd150) begin cell_col = 4'd4;  local_x = rel_x - 10'd120; end
        else if (rel_x < 10'd180) begin cell_col = 4'd5;  local_x = rel_x - 10'd150; end
        else if (rel_x < 10'd210) begin cell_col = 4'd6;  local_x = rel_x - 10'd180; end
        else if (rel_x < 10'd240) begin cell_col = 4'd7;  local_x = rel_x - 10'd210; end
        else if (rel_x < 10'd270) begin cell_col = 4'd8;  local_x = rel_x - 10'd240; end
        else if (rel_x < 10'd300) begin cell_col = 4'd9;  local_x = rel_x - 10'd270; end
        else if (rel_x < 10'd330) begin cell_col = 4'd10; local_x = rel_x - 10'd300; end
        else if (rel_x < 10'd360) begin cell_col = 4'd11; local_x = rel_x - 10'd330; end
        else if (rel_x < 10'd390) begin cell_col = 4'd12; local_x = rel_x - 10'd360; end
        else if (rel_x < 10'd420) begin cell_col = 4'd13; local_x = rel_x - 10'd390; end
        else if (rel_x < 10'd450) begin cell_col = 4'd14; local_x = rel_x - 10'd420; end
        else                      begin cell_col = 4'd15; local_x = rel_x - 10'd450; end
    end

    always @(*) begin
        if      (rel_y < 10'd30)  begin cell_row = 4'd0;  local_y = rel_y - 10'd0;   end
        else if (rel_y < 10'd60)  begin cell_row = 4'd1;  local_y = rel_y - 10'd30;  end
        else if (rel_y < 10'd90)  begin cell_row = 4'd2;  local_y = rel_y - 10'd60;  end
        else if (rel_y < 10'd120) begin cell_row = 4'd3;  local_y = rel_y - 10'd90;  end
        else if (rel_y < 10'd150) begin cell_row = 4'd4;  local_y = rel_y - 10'd120; end
        else if (rel_y < 10'd180) begin cell_row = 4'd5;  local_y = rel_y - 10'd150; end
        else if (rel_y < 10'd210) begin cell_row = 4'd6;  local_y = rel_y - 10'd180; end
        else if (rel_y < 10'd240) begin cell_row = 4'd7;  local_y = rel_y - 10'd210; end
        else if (rel_y < 10'd270) begin cell_row = 4'd8;  local_y = rel_y - 10'd240; end
        else if (rel_y < 10'd300) begin cell_row = 4'd9;  local_y = rel_y - 10'd270; end
        else if (rel_y < 10'd330) begin cell_row = 4'd10; local_y = rel_y - 10'd300; end
        else if (rel_y < 10'd360) begin cell_row = 4'd11; local_y = rel_y - 10'd330; end
        else if (rel_y < 10'd390) begin cell_row = 4'd12; local_y = rel_y - 10'd360; end
        else if (rel_y < 10'd420) begin cell_row = 4'd13; local_y = rel_y - 10'd390; end
        else if (rel_y < 10'd450) begin cell_row = 4'd14; local_y = rel_y - 10'd420; end
        else                      begin cell_row = 4'd15; local_y = rel_y - 10'd450; end
    end

    assign cell_addr = {cell_row, cell_col};

    wire signed [5:0] dx = $signed({1'b0, local_x}) - 6'sd15;
    wire signed [5:0] dy = $signed({1'b0, local_y}) - 6'sd15;
    wire [11:0] dist_sq  = (dx * dx) + (dy * dy);
    wire is_robot_cell   = (cell_addr == robot_cell);
    wire is_robot_body   = is_robot_cell && (dist_sq <= 12'd81);
    wire is_robot_core   = is_robot_cell && (dist_sq <= 12'd25);
    wire is_grid_line    = (local_x == 5'd0) || (local_y == 5'd0);

    always @(*) begin
        if (!video_on) begin
            vga_r = 8'h00; vga_g = 8'h00; vga_b = 8'h00;
        end else if (!in_maze) begin
            vga_r = 8'h18; vga_g = 8'h20; vga_b = 8'h2C;
        end else if (is_robot_core) begin
            vga_r = 8'hFF; vga_g = 8'hFF; vga_b = 8'hFF;
        end else if (is_robot_body) begin
            vga_r = 8'h1E; vga_g = 8'h3A; vga_b = 8'hD8;
        end else if (cell_type == 2'd1) begin
            vga_r = 8'h00; vga_g = 8'h00; vga_b = 8'h00;
        end else if (is_grid_line) begin
            vga_r = 8'hD8; vga_g = 8'hDE; vga_b = 8'hE8;
        end else if (cell_type == 2'd2) begin
            vga_r = 8'h18; vga_g = 8'hC8; vga_b = 8'h48;
        end else if (cell_type == 2'd3) begin
            vga_r = 8'hE8; vga_g = 8'h28; vga_b = 8'h28;
        end else if (solve_done && cell_is_path) begin
            if (!path_color_sel) begin
                vga_r = 8'hFF; vga_g = 8'hD7; vga_b = 8'h00;
            end else begin
                vga_r = 8'h38; vga_g = 8'hA8; vga_b = 8'hFF;
            end
        end else if (cell_is_visited) begin
            vga_r = 8'hF0; vga_g = 8'hF5; vga_b = 8'hFA;
        end else begin
            vga_r = 8'hFF; vga_g = 8'hFF; vga_b = 8'hFF;
        end
    end

endmodule

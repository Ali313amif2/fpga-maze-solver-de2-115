// =============================================================================
// Module: vga_controller
// Description: Standard 640x480 @ 60 Hz VGA Timing Generator (25 MHz Pixel Clk)
// =============================================================================
module vga_controller (
    input  wire       clk_25m,
    input  wire       rst_n,
    output reg        vga_hs,
    output reg        vga_vs,
    output wire       vga_blank_n,
    output wire       vga_sync_n,
    output reg  [9:0] pixel_x,
    output reg  [9:0] pixel_y,
    output wire       video_on
);

    localparam H_VISIBLE = 640, H_FRONT = 16, H_SYNC = 96, H_BACK = 48, H_TOTAL = 800;
    localparam V_VISIBLE = 480, V_FRONT = 10, V_SYNC = 2,  V_BACK = 33, V_TOTAL = 525;

    always @(posedge clk_25m or negedge rst_n) begin
        if (!rst_n) begin
            pixel_x <= 10'd0;
            pixel_y <= 10'd0;
        end else begin
            if (pixel_x == H_TOTAL - 1) begin
                pixel_x <= 10'd0;
                if (pixel_y == V_TOTAL - 1)
                    pixel_y <= 10'd0;
                else
                    pixel_y <= pixel_y + 10'd1;
            end else begin
                pixel_x <= pixel_x + 10'd1;
            end
        end
    end

    always @(posedge clk_25m or negedge rst_n) begin
        if (!rst_n) begin
            vga_hs <= 1'b1;
            vga_vs <= 1'b1;
        end else begin
            vga_hs <= ~((pixel_x >= (H_VISIBLE + H_FRONT)) && (pixel_x < (H_VISIBLE + H_FRONT + H_SYNC)));
            vga_vs <= ~((pixel_y >= (V_VISIBLE + V_FRONT)) && (pixel_y < (V_VISIBLE + V_FRONT + V_SYNC)));
        end
    end

    assign video_on    = (pixel_x < H_VISIBLE) && (pixel_y < V_VISIBLE);
    assign vga_blank_n = video_on;
    assign vga_sync_n  = 1'b0;

endmodule

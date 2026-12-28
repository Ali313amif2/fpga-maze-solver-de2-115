// =============================================================================
// Module: clock_divider
// Description: Generates 25 MHz VGA pixel clock from 50 MHz DE2-115 CLOCK_50,
//              plus selectable step tick for robot movement animation.
// =============================================================================
module clock_divider (
    input  wire       clk_50m,
    input  wire       rst_n,
    input  wire [1:0] speed_sel,    // SW[3:2]: 00=Slow, 01=Med, 10=Fast, 11=Very Fast
    output reg        clk_25m,
    output reg        anim_tick
);

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n)
            clk_25m <= 1'b0;
        else
            clk_25m <= ~clk_25m;
    end

    reg [25:0] anim_cnt;
    reg [25:0] anim_limit;

    always @(*) begin
        case (speed_sel)
            2'b00: anim_limit = 26'd25_000_000; // 0.50 s per step (2 steps/sec)
            2'b01: anim_limit = 26'd12_500_000; // 0.25 s per step (4 steps/sec)
            2'b10: anim_limit = 26'd6_250_000;  // 0.125 s per step (8 steps/sec)
            2'b11: anim_limit = 26'd2_500_000;  // 0.05 s per step (20 steps/sec)
            default: anim_limit = 26'd12_500_000;
        endcase
    end

    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            anim_cnt  <= 26'd0;
            anim_tick <= 1'b0;
        end else if (anim_cnt >= anim_limit) begin
            anim_cnt  <= 26'd0;
            anim_tick <= 1'b1;
        end else begin
            anim_cnt  <= anim_cnt + 26'd1;
            anim_tick <= 1'b0;
        end
    end

endmodule

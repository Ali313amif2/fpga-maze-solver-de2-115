// =============================================================================
// Module: seven_seg_decoder & bin9_to_bcd
// =============================================================================
module bin9_to_bcd (
    input  wire [8:0] bin,
    output reg  [3:0] hundreds,
    output reg  [3:0] tens,
    output reg  [3:0] ones
);
    integer i;
    always @(*) begin
        hundreds = 4'd0;
        tens     = 4'd0;
        ones     = 4'd0;
        for (i = 8; i >= 0; i = i - 1) begin
            if (hundreds >= 4'd5) hundreds = hundreds + 4'd3;
            if (tens     >= 4'd5) tens     = tens     + 4'd3;
            if (ones     >= 4'd5) ones     = ones     + 4'd3;
            hundreds = {hundreds[2:0], tens[3]};
            tens     = {tens[2:0],     ones[3]};
            ones     = {ones[2:0],     bin[i]};
        end
    end
endmodule

module seven_seg_decoder (
    input  wire [3:0] digit,
    output reg  [6:0] seg
);
    always @(*) begin
        case (digit)
            4'd0: seg = 7'b1000000;
            4'd1: seg = 7'b1111001;
            4'd2: seg = 7'b0100100;
            4'd3: seg = 7'b0110000;
            4'd4: seg = 7'b0011001;
            4'd5: seg = 7'b0010010;
            4'd6: seg = 7'b0000010;
            4'd7: seg = 7'b1111000;
            4'd8: seg = 7'b0000000;
            4'd9: seg = 7'b0010000;
            default: seg = 7'b1111111;
        endcase
    end
endmodule

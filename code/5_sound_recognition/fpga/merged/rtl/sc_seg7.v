`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_seg7  --  shows the classifier's label as text on one 4-digit display
//   clap "CLAP"   water_flow "H2O "   paper_crumble "PAPr"
//   unknown "UnKn"   silence / nothing yet "----"
//   Same conventions as seg7_note.v: active low, digit 3 (AN[3]) is the left
//   digit, SEG[0]=a ... SEG[6]=g, SEG[7]=dp. One digit every 2^14 clocks
//   (12.288 MHz -> 750 Hz per digit).
// -----------------------------------------------------------------------------
module sc_seg7 #(
    parameter ACTIVE_LOW = 1
) (
    input  wire       clk,
    input  wire [2:0] label,           // 0 clap 1 water 2 paper 3 unknown 4 silence 7 none
    output wire [3:0] an,
    output wire [7:0] seg
);
    localparam [6:0] C_ = 7'h39, L_ = 7'h38, A_ = 7'h77, P_ = 7'h73, H_ = 7'h76,
                     TWO = 7'h5B, O_ = 7'h3F, R_ = 7'h50, U_ = 7'h3E, N_ = 7'h54,
                     K_ = 7'h75, DASH = 7'h40, BL = 7'h00;

    function [27:0] word;              // {digit3, digit2, digit1, digit0}
        input [2:0] l;
        case (l)
            3'd0:    word = {C_, L_, A_, P_};
            3'd1:    word = {H_, TWO, O_, BL};
            3'd2:    word = {P_, A_, P_, R_};
            3'd3:    word = {U_, N_, K_, N_};
            default: word = {DASH, DASH, DASH, DASH};
        endcase
    endfunction

    reg [15:0] div = 16'd0;
    always @(posedge clk) div <= div + 1'b1;
    wire [1:0]  sel = div[15:14];
    wire [27:0] w   = word(label);

    reg [7:0] seg_on;
    reg [3:0] an_on;
    always @(posedge clk) begin
        an_on <= 4'b0001 << sel;
        case (sel)
            2'd3: seg_on <= {1'b0, w[27:21]};
            2'd2: seg_on <= {1'b0, w[20:14]};
            2'd1: seg_on <= {1'b0, w[13:7]};
            default: seg_on <= {1'b0, w[6:0]};
        endcase
    end

    assign an  = ACTIVE_LOW ? ~an_on  : an_on;
    assign seg = ACTIVE_LOW ? ~seg_on : seg_on;
endmodule

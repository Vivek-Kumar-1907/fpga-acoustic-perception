// -----------------------------------------------------------------------------
// seg7_note  --  shows the detected note on 7-segment display 0 (4 digits)
//
//   digit 3 (AN[3]) : note letter  C d E F G A b   (decimal point = sharp)
//   digit 2 (AN[2]) : octave 0..9
//   digits 1, 0     : blank
//   e.g.  A4 -> "A4  ",  C#3 -> "C.3  ",  silence -> "----"
//   Display 1 is kept dark.
//
//   Hold: after the last real note the display keeps it for HOLD_FRAMES
//   silent frames (6 x 85 ms ~ 0.5 s), so a quickly decaying piano note can
//   still be read. Then it shows "----".
//
//   Multiplexing: one digit every 2^14 clocks (12.288 MHz -> 750 Hz per
//   digit, 187 Hz full refresh).
//
//   ACTIVE_LOW = 1: anodes and segments are driven low to light (Boolean
//   Board). If everything looks inverted (dark digits lit / lit digits
//   dark), set it to 0.
//   SEG[0]=a, [1]=b, [2]=c, [3]=d, [4]=e, [5]=f, [6]=g, [7]=dp
// -----------------------------------------------------------------------------
module seg7_note #(
    parameter ACTIVE_LOW  = 1,
    parameter HOLD_FRAMES = 6
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       note_valid,
    input  wire       note_ok,
    input  wire [3:0] note_idx,     // 0=C ... 11=B
    input  wire [3:0] note_oct,
    output wire [3:0] d0_an,
    output wire [7:0] d0_seg,
    output wire [3:0] d1_an,
    output wire [7:0] d1_seg
);
    // ---------------- hold logic ----------------
    reg        show;
    reg [3:0]  idx, oct;
    reg [3:0]  miss;
    always @(posedge clk) begin
        if (!rst_n) begin
            show <= 1'b0; idx <= 0; oct <= 0; miss <= 0;
        end else if (note_valid) begin
            if (note_ok) begin
                show <= 1'b1; idx <= note_idx; oct <= note_oct; miss <= 0;
            end else if (miss >= HOLD_FRAMES - 1) begin
                show <= 1'b0;
            end else begin
                miss <= miss + 1'b1;
            end
        end
    end

    // ---------------- patterns (bit0 = a ... bit6 = g, active high) -------
    function [6:0] letter;          // note index -> letter
        input [3:0] n;
        case (n)
            4'd0, 4'd1:  letter = 7'h39;   // C
            4'd2, 4'd3:  letter = 7'h5E;   // d
            4'd4:        letter = 7'h79;   // E
            4'd5, 4'd6:  letter = 7'h71;   // F
            4'd7, 4'd8:  letter = 7'h3D;   // G
            4'd9, 4'd10: letter = 7'h77;   // A
            default:     letter = 7'h7C;   // b
        endcase
    endfunction

    function [6:0] digit;
        input [3:0] d;
        case (d)
            4'd0: digit = 7'h3F; 4'd1: digit = 7'h06; 4'd2: digit = 7'h5B;
            4'd3: digit = 7'h4F; 4'd4: digit = 7'h66; 4'd5: digit = 7'h6D;
            4'd6: digit = 7'h7D; 4'd7: digit = 7'h07; 4'd8: digit = 7'h7F;
            4'd9: digit = 7'h6F; default: digit = 7'h40;
        endcase
    endfunction

    wire sharp = (idx == 4'd1) || (idx == 4'd3) || (idx == 4'd6) ||
                 (idx == 4'd8) || (idx == 4'd10);

    // ---------------- multiplex ----------------
    reg [15:0] div = 16'd0;
    always @(posedge clk) div <= div + 1'b1;
    wire [1:0] sel = div[15:14];

    reg [7:0] seg_on;               // {dp, g..a}, 1 = lit
    reg [3:0] an_on;                // 1 = digit enabled
    always @(posedge clk) begin
        an_on <= 4'b0001 << sel;
        case (sel)
            2'd3:    seg_on <= show ? {sharp, letter(idx)} : 8'h40;
            2'd2:    seg_on <= show ? {1'b0,  digit(oct)}  : 8'h40;
            default: seg_on <= show ? 8'h00                : 8'h40;
        endcase
    end

    assign d0_an  = ACTIVE_LOW ? ~an_on  : an_on;
    assign d0_seg = ACTIVE_LOW ? ~seg_on : seg_on;
    assign d1_an  = ACTIVE_LOW ? 4'hF    : 4'h0;     // display 1 off
    assign d1_seg = ACTIVE_LOW ? 8'hFF   : 8'h00;
endmodule

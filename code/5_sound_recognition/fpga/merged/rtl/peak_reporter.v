// -----------------------------------------------------------------------------
// peak_reporter
//   Turns each peak_valid from power_peak into one ASCII line on the UART:
//
//     "  445.3 Hz  bin   38  pow 00000063A1F2C4E8        \r\n"
//     "   82.0 Hz  bin    7  pow 0000000000123456  SILENT\r\n"
//
//   Frequency = bin * fs / N = bin * 48000 / 4096 = bin * 375 / 32 (exact),
//   printed in tenths of Hz:  f10 = (bin * 3750 + 16) >> 5   (rounded).
//   This is the raw bin centre; parabolic interpolation is not done here.
//
//   Direction results (gcc_dir) give a second line type, 43 characters:
//
//     "DIR lag +03.25 ang +16.8 pk 0.431 OK  sub\r\n"
//     lag in samples (2 decimals), angle in degrees ("----" if invalid),
//     PHAT peak height (0..1), status OK / OUT / INV / AMB / FEW / LOW,
//     mode sub / int.
//   It is sent after the note line of the same frame period (only when the
//   frame was loud enough). A DIR result that arrives while a line is being
//   sent waits; a note peak that arrives while a line is being sent is dropped.
//
//   Sound-classifier results (sc_core) give a third line type, 55 characters,
//   one every 0.256 s, sent when no note / DIR line is waiting:
//
//     "CLS <disp> <raw> <event> <d0> <d1> <d2> <ewin>\r\n"
//     disp/raw: 0 clap 1 water_flow 2 paper_crumble 3 unknown 4 silence,
//     disp '-' = nothing shown yet; event 1 = new clap; d0..d2 = distances
//     (8 hex digits, 1/4096 units); ewin = window energy (16 hex digits).
//   (fpga_classifier_monitor.py decodes it.)
//
//   Line = 52 characters -> ~4.5 ms at 115200 baud, frames come every 85 ms.
//   If a new peak arrives while a line is still being sent it is dropped.
// -----------------------------------------------------------------------------
module peak_reporter #(
    parameter LOG2N        = 12,
    parameter CLKS_PER_BIT = 107
)(
    input  wire             clk,
    input  wire             rst_n,
    input  wire             peak_valid,
    input  wire [LOG2N-1:0] peak_bin,
    input  wire [63:0]      peak_power,
    input  wire             silent,
    // direction result (gcc_dir) -> "DIR ..." line
    input  wire             dir_valid,
    input  wire [2:0]       dir_status,
    input  wire signed [15:0] dir_lag_q8,
    input  wire signed [11:0] dir_ang,
    input  wire [9:0]       dir_pk,
    input  wire             dir_int,
    // sound-classifier decision (sc_core) -> "CLS ..." line
    input  wire             cls_valid,
    input  wire [2:0]       cls_raw,
    input  wire [2:0]       cls_disp,
    input  wire             cls_event,
    input  wire [31:0]      cls_d0,
    input  wire [31:0]      cls_d1,
    input  wire [31:0]      cls_d2,
    input  wire [63:0]      cls_ewin,
    output wire             uart_txd
);
    localparam LINE_LEN = 52;
    localparam DIR_LEN  = 43;
    localparam CLS_LEN  = 55;

    // ---------------- binary -> BCD (double dabble, combinational) --------
    function [23:0] bcd6;                 // up to 999 999
        input [19:0] b;
        integer i, k;
        reg [43:0] s;
        begin
            s = {24'd0, b};
            for (i = 0; i < 20; i = i + 1) begin
                for (k = 0; k < 6; k = k + 1)
                    if (s[20 + 4*k +: 4] >= 4'd5)
                        s[20 + 4*k +: 4] = s[20 + 4*k +: 4] + 4'd3;
                s = s << 1;
            end
            bcd6 = s[43:20];
        end
    endfunction

    function [7:0] hex;
        input [3:0] h;
        hex = (h < 10) ? (8'h30 + h) : (8'h41 + h - 10);
    endfunction

    function [7:0] dig;                   // digit or blank (leading zero)
        input [3:0] d;
        input       blank;
        dig = blank ? 8'h20 : (8'h30 + d);
    endfunction

    // ---------------- state ----------------
    reg [LOG2N-1:0] r_bin;
    reg [63:0]      r_pow;
    reg             r_sil;
    reg [19:0]      f10;
    reg [23:0]      fbcd;                  // 6 digits of f10
    reg [23:0]      bbcd;                  // bin, 4 digits used
    reg [1:0]       calc;                  // pipeline steps before sending
    reg  [1:0]      ltype;                 // 0 = note line, 1 = DIR line, 2 = CLS line
    reg             c_pend;
    reg  [2:0]      c_raw, c_disp;
    reg             c_ev;
    reg  [31:0]     c_d0, c_d1, c_d2;
    reg  [63:0]     c_ew;

    function [7:0] hexc;
        input [3:0] n;
        hexc = (n < 4'd10) ? (8'h30 + n) : (8'h37 + n);
    endfunction

    function [7:0] cls_char;               // "CLS d r e dddddddd dddddddd dddddddd eeeeeeeeeeeeeeee\r\n"
        input [5:0] p;
        begin
            case (p)
                6'd0: cls_char = "C";  6'd1: cls_char = "L";  6'd2: cls_char = "S";
                6'd4: cls_char = (c_disp == 3'd7) ? "-" : (8'h30 + c_disp);
                6'd6: cls_char = 8'h30 + c_raw;
                6'd8: cls_char = c_ev ? "1" : "0";
                6'd3, 6'd5, 6'd7, 6'd9, 6'd18, 6'd27, 6'd36: cls_char = " ";
                6'd53: cls_char = 8'h0D;
                6'd54: cls_char = 8'h0A;
                default:
                    if (p >= 6'd10 && p <= 6'd17)      cls_char = hexc(c_d0 >> (4 * (17 - p)));
                    else if (p >= 6'd19 && p <= 6'd26) cls_char = hexc(c_d1 >> (4 * (26 - p)));
                    else if (p >= 6'd28 && p <= 6'd35) cls_char = hexc(c_d2 >> (4 * (35 - p)));
                    else                                cls_char = hexc(c_ew >> (4 * (52 - p)));
            endcase
        end
    endfunction
    reg             d_pend;
    reg [2:0]       d_st;
    reg signed [15:0] d_lag;
    reg signed [11:0] d_ang;
    reg [9:0]       d_pk;
    reg             d_int;
    reg             d_lneg, d_aneg, d_ainv;
    reg [15:0]      lbcd, abcd, pbcd;      // 4 BCD digits each
    wire [15:0]     d_lag_abs = d_lag[15] ? -d_lag : d_lag;
    wire [11:0]     d_ang_abs = d_ang[11] ? -d_ang : d_ang;
    wire [23:0]     d_hund    = (d_lag_abs * 24'd100 + 24'd128) >> 8;   // lag x100

    reg  [5:0] idx;
    reg        sending;
    wire       tx_busy;
    reg        tx_start;
    reg  [7:0] tx_data;
    wire [24:0]     fprod = r_bin * 25'd3750 + 25'd16;

    // ---------------- line layout ----------------
    // f10 digits: fbcd[23:20]=1e4 Hz ... fbcd[7:4]=1 Hz, fbcd[3:0]=0.1 Hz
    wire bl4 = (fbcd[23:20] == 0);
    wire bl3 = bl4 & (fbcd[19:16] == 0);
    wire bl2 = bl3 & (fbcd[15:12] == 0);
    wire bl1 = bl2 & (fbcd[11:8]  == 0);
    wire bb3 = (bbcd[15:12] == 0);
    wire bb2 = bb3 & (bbcd[11:8] == 0);
    wire bb1 = bb2 & (bbcd[7:4]  == 0);

    function [7:0] char_at;
        input [5:0] i;
        begin
            case (i)
                0:  char_at = dig(fbcd[23:20], bl4);
                1:  char_at = dig(fbcd[19:16], bl3);
                2:  char_at = dig(fbcd[15:12], bl2);
                3:  char_at = dig(fbcd[11:8],  bl1);
                4:  char_at = dig(fbcd[7:4],   1'b0);
                5:  char_at = ".";
                6:  char_at = dig(fbcd[3:0],   1'b0);
                7:  char_at = " ";
                8:  char_at = "H";
                9:  char_at = "z";
                10: char_at = " ";
                11: char_at = " ";
                12: char_at = "b";
                13: char_at = "i";
                14: char_at = "n";
                15: char_at = " ";
                16: char_at = dig(bbcd[15:12], bb3);
                17: char_at = dig(bbcd[11:8],  bb2);
                18: char_at = dig(bbcd[7:4],   bb1);
                19: char_at = dig(bbcd[3:0],   1'b0);
                20: char_at = " ";
                21: char_at = " ";
                22: char_at = "p";
                23: char_at = "o";
                24: char_at = "w";
                25: char_at = " ";
                26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41:
                    char_at = hex(r_pow[(41 - i)*4 +: 4]);
                42: char_at = " ";
                43: char_at = " ";
                44: char_at = r_sil ? "S" : " ";
                45: char_at = r_sil ? "I" : " ";
                46: char_at = r_sil ? "L" : " ";
                47: char_at = r_sil ? "E" : " ";
                48: char_at = r_sil ? "N" : " ";
                49: char_at = r_sil ? "T" : " ";
                50: char_at = 8'h0D;
                default: char_at = 8'h0A;
            endcase
        end
    endfunction

    function [7:0] st_txt;                // status text, 3 characters
        input [2:0] st;
        input [1:0] c;
        reg [23:0] t;
        begin
            case (st)
                3'd1:    t = "OUT";
                3'd2:    t = "INV";
                3'd3:    t = "AMB";
                3'd4:    t = "FEW";
                3'd5:    t = "LOW";
                default: t = "OK ";
            endcase
            st_txt = t[23 - 8*c -: 8];
        end
    endfunction

    function [7:0] dir_char;
        input [5:0] i;
        begin
            case (i)
                0: dir_char = "D";  1: dir_char = "I";  2: dir_char = "R";  3: dir_char = " ";
                4: dir_char = "l";  5: dir_char = "a";  6: dir_char = "g";  7: dir_char = " ";
                8:  dir_char = d_lneg ? "-" : "+";
                9:  dir_char = dig(lbcd[15:12], 1'b0);
                10: dir_char = dig(lbcd[11:8],  1'b0);
                11: dir_char = ".";
                12: dir_char = dig(lbcd[7:4],   1'b0);
                13: dir_char = dig(lbcd[3:0],   1'b0);
                14: dir_char = " "; 15: dir_char = "a"; 16: dir_char = "n"; 17: dir_char = "g";
                18: dir_char = " ";
                19: dir_char = d_ainv ? " " : (d_aneg ? "-" : "+");
                20: dir_char = d_ainv ? "-" : dig(abcd[11:8], 1'b0);
                21: dir_char = d_ainv ? "-" : dig(abcd[7:4],  1'b0);
                22: dir_char = d_ainv ? "-" : ".";
                23: dir_char = d_ainv ? "-" : dig(abcd[3:0],  1'b0);
                24: dir_char = " "; 25: dir_char = "p"; 26: dir_char = "k"; 27: dir_char = " ";
                28: dir_char = dig(pbcd[15:12], 1'b0);
                29: dir_char = ".";
                30: dir_char = dig(pbcd[11:8], 1'b0);
                31: dir_char = dig(pbcd[7:4],  1'b0);
                32: dir_char = dig(pbcd[3:0],  1'b0);
                33: dir_char = " ";
                34: dir_char = st_txt(d_st, 2'd0);
                35: dir_char = st_txt(d_st, 2'd1);
                36: dir_char = st_txt(d_st, 2'd2);
                37: dir_char = " ";
                38: dir_char = d_int ? "i" : "s";
                39: dir_char = d_int ? "n" : "u";
                40: dir_char = d_int ? "t" : "b";
                41: dir_char = 8'h0D;
                default: dir_char = 8'h0A;
            endcase
        end
    endfunction

    // ---------------- latch + compute ----------------

    always @(posedge clk) begin
        if (!rst_n) begin
            calc <= 0; sending <= 1'b0; idx <= 0; tx_start <= 1'b0;
            ltype <= 2'd0; d_pend <= 1'b0; c_pend <= 1'b0;
        end else begin
            tx_start <= 1'b0;

            if (dir_valid) begin                  // keep the latest DIR result
                d_pend <= 1'b1;
                d_st   <= dir_status;
                d_lag  <= dir_lag_q8;
                d_ang  <= dir_ang;
                d_pk   <= dir_pk;
                d_int  <= dir_int;
            end

            if (cls_valid) begin                  // keep the latest classifier result
                c_pend <= 1'b1;
                c_raw  <= cls_raw;
                c_disp <= cls_disp;
                c_ev   <= cls_event;
                c_d0   <= cls_d0;
                c_d1   <= cls_d1;
                c_d2   <= cls_d2;
                c_ew   <= cls_ewin;
            end

            if (peak_valid && !sending && calc == 0) begin
                r_bin <= peak_bin;
                r_pow <= peak_power;
                r_sil <= silent;
                calc  <= 2'd1;
            end else if (calc == 2'd1) begin
                f10  <= fprod[24:5];         // (bin*3750 + 16) >> 5
                calc <= 2'd2;
            end else if (calc == 2'd2) begin
                fbcd    <= bcd6(f10);
                bbcd    <= bcd6({{(20-LOG2N){1'b0}}, r_bin});
                calc    <= 2'd0;
                sending <= 1'b1;
                ltype   <= 2'd0;
                idx     <= 0;
            end else if (calc == 2'd3) begin      // DIR line digits ready
                calc    <= 2'd0;
                sending <= 1'b1;
                ltype   <= 2'd1;
                idx     <= 0;
            end else if (d_pend && !dir_valid && !sending && calc == 0) begin
                d_pend  <= 1'b0;
                d_lneg  <= d_lag[15];
                d_aneg  <= d_ang[11];
                d_ainv  <= (d_ang == 12'sh800);           // -2048 = invalid
                lbcd    <= bcd6({4'd0, d_hund[15:0]});
                abcd    <= bcd6({8'd0, d_ang_abs});
                pbcd    <= bcd6({10'd0, d_pk});
                calc    <= 2'd3;
            end else if (c_pend && !cls_valid && !d_pend && !sending && calc == 0) begin
                c_pend  <= 1'b0;
                sending <= 1'b1;
                ltype   <= 2'd2;
                idx     <= 0;
            end

            if (sending && !tx_busy && !tx_start) begin
                tx_data  <= (ltype == 2'd2) ? cls_char(idx) : (ltype == 2'd1) ? dir_char(idx) : char_at(idx);
                tx_start <= 1'b1;
                if (idx == ((ltype == 2'd2) ? CLS_LEN - 1 : (ltype == 2'd1) ? DIR_LEN - 1 : LINE_LEN - 1))
                    sending <= 1'b0;
                else                                            idx     <= idx + 1'b1;
            end
        end
    end


    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .rst_n(rst_n),
        .data(tx_data), .start(tx_start),
        .busy(tx_busy), .tx(uart_txd)
    );
endmodule

`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_uart_report  --  two text lines per decision (every 0.256 s), 8N1:
//
//   CLS <disp> <raw> <event> <d0> <d1> <d2> <ewin>\r\n
//       disp/raw: 0 clap 1 water_flow 2 paper_crumble 3 unknown 4 silence,
//                 disp '-' = nothing shown yet; event 1 = new clap;
//       d0..d2: distances, 8 hex digits (1/4096 units); ewin: 16 hex digits
//   FEA <f0> <f1> ... <f34>\r\n      35 features, 12 hex digits each (48-bit)
//
//   ~515 characters per decision; at 115200 baud that is 45 ms of 256 ms.
//   A decision that arrives while a report is still being sent is skipped.
//   fpga_classifier_monitor.py decodes the lines.
// -----------------------------------------------------------------------------
module sc_uart_report #(
    parameter integer CLKS_PER_BIT = 107        // 12.288 MHz / 115200
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               feat_valid,
    input  wire [5:0]         feat_idx,
    input  wire signed [47:0] feat_val,
    input  wire               dec_valid,
    input  wire [2:0]         dec_raw,
    input  wire [2:0]         dec_disp,
    input  wire               dec_event,
    input  wire [31:0]        dec_d0,
    input  wire [31:0]        dec_d1,
    input  wire [31:0]        dec_d2,
    input  wire [63:0]        dec_ewin,
    output wire               txd
);
    reg [47:0] feats [0:34];
    always @(posedge clk) if (feat_valid && feat_idx < 6'd35) feats[feat_idx] <= feat_val;

    reg [2:0]  r_raw, r_disp;
    reg        r_ev;
    reg [31:0] r_d0, r_d1, r_d2;
    reg [63:0] r_ew;

    function [7:0] hexc;
        input [3:0] n;
        hexc = (n < 4'd10) ? (8'h30 + n) : (8'h37 + n);     // '0'..'9', 'A'..'F'
    endfunction

    // CLS line: 55 characters
    function [7:0] cls_char;
        input [5:0] p;
        begin
            case (p)
                6'd0: cls_char = "C";  6'd1: cls_char = "L";  6'd2: cls_char = "S";
                6'd4: cls_char = (r_disp == 3'd7) ? "-" : (8'h30 + r_disp);
                6'd6: cls_char = 8'h30 + r_raw;
                6'd8: cls_char = r_ev ? "1" : "0";
                6'd3, 6'd5, 6'd7, 6'd9, 6'd18, 6'd27, 6'd36: cls_char = " ";
                6'd53: cls_char = 8'h0D;
                6'd54: cls_char = 8'h0A;
                default:
                    if (p >= 6'd10 && p <= 6'd17)      cls_char = hexc(r_d0 >> (4 * (17 - p)));
                    else if (p >= 6'd19 && p <= 6'd26) cls_char = hexc(r_d1 >> (4 * (26 - p)));
                    else if (p >= 6'd28 && p <= 6'd35) cls_char = hexc(r_d2 >> (4 * (35 - p)));
                    else                                cls_char = hexc(r_ew >> (4 * (52 - p)));
            endcase
        end
    endfunction

    localparam [2:0] S_IDLE = 3'd0, S_CLS = 3'd1, S_FHDR = 3'd2, S_FEAT = 3'd3, S_END = 3'd4;
    reg [2:0]  st;
    reg [5:0]  pos;          // char position inside CLS line / header / end
    reg [5:0]  fi;           // feature index
    reg [3:0]  fn;           // 0 = space, 1..12 = hex digits
    reg        tx_start;
    reg [7:0]  tx_data;
    wire       tx_busy;
    wire       can_send = !tx_busy && !tx_start;
    wire [47:0] fcur = feats[fi];

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .reset(!rst_n), .start(tx_start), .data(tx_data), .tx(txd), .busy(tx_busy));

    always @(posedge clk) begin
        tx_start <= 1'b0;
        if (!rst_n) begin
            st <= S_IDLE;
        end else begin
            case (st)
                S_IDLE: if (dec_valid) begin
                    r_raw <= dec_raw; r_disp <= dec_disp; r_ev <= dec_event;
                    r_d0 <= dec_d0; r_d1 <= dec_d1; r_d2 <= dec_d2; r_ew <= dec_ewin;
                    pos <= 0;
                    st  <= S_CLS;
                end
                S_CLS: if (can_send) begin
                    tx_data <= cls_char(pos); tx_start <= 1'b1;
                    if (pos == 6'd54) begin pos <= 0; st <= S_FHDR; end
                    else pos <= pos + 1'b1;
                end
                S_FHDR: if (can_send) begin
                    tx_data  <= (pos == 0) ? "F" : (pos == 1) ? "E" : "A";
                    tx_start <= 1'b1;
                    if (pos == 6'd2) begin fi <= 0; fn <= 0; st <= S_FEAT; end
                    else pos <= pos + 1'b1;
                end
                S_FEAT: if (can_send) begin
                    tx_data  <= (fn == 0) ? " " : hexc(fcur >> (4 * (12 - fn)));
                    tx_start <= 1'b1;
                    if (fn == 4'd12) begin
                        fn <= 0;
                        if (fi == 6'd34) begin pos <= 0; st <= S_END; end
                        else fi <= fi + 1'b1;
                    end else fn <= fn + 1'b1;
                end
                S_END: if (can_send) begin
                    tx_data  <= (pos == 0) ? 8'h0D : 8'h0A;
                    tx_start <= 1'b1;
                    if (pos == 6'd1) st <= S_IDLE;
                    else pos <= pos + 1'b1;
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule

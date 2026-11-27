`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_decider  --  clap hold, clap repeat suppression and majority vote,
//                 exactly Decider in fpga_hw_model.py (counted in decisions,
//                 one decision = 0.256 s):
//   clap  : shown at once; it is a NEW clap (event) only if >= REPEAT decisions
//           passed since the last reported one.
//   other : ignored for HOLD decisions after the last clap (its echo/tail);
//           afterwards shown only when it wins 2 of the last 3 decisions.
// -----------------------------------------------------------------------------
module sc_decider #(
    parameter [7:0] HOLD   = 8'd5,     // 1.28 s
    parameter [7:0] REPEAT = 8'd4      // 1.02 s
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       raw_valid,
    input  wire [2:0] raw,
    output reg        out_valid,
    output reg  [2:0] out_raw,
    output reg  [2:0] out_disp,        // 7 = nothing shown yet
    output reg        out_event
);
    reg [7:0] since_clap, since_event;
    reg [2:0] label;
    reg [2:0] h0, h1;                  // h0 = newest previous decision
    reg [1:0] hcnt;

    wire [7:0] sc = (since_clap  == 8'd255) ? 8'd255 : since_clap  + 1'b1;
    wire [7:0] se = (since_event == 8'd255) ? 8'd255 : since_event + 1'b1;

    reg [2:0] nlabel;
    always @(*) begin
        nlabel = label;
        if (raw == 3'd0)
            nlabel = 3'd0;
        else if (sc > HOLD) begin
            if ((hcnt >= 2'd1 && raw == h0) || (hcnt >= 2'd2 && raw == h1)) nlabel = raw;
            else if (hcnt >= 2'd2 && h0 == h1)                              nlabel = h0;
        end
    end

    always @(posedge clk) begin
        out_valid <= 1'b0;
        if (!rst_n) begin
            since_clap <= 8'd255; since_event <= 8'd255;
            label <= 3'd7; hcnt <= 2'd0; h0 <= 3'd7; h1 <= 3'd7;
            out_disp <= 3'd7; out_event <= 1'b0; out_raw <= 3'd4;
        end else if (raw_valid) begin
            out_valid <= 1'b1;
            out_raw   <= raw;
            out_event <= 1'b0;
            label     <= nlabel;
            out_disp  <= nlabel;
            if (raw == 3'd0) begin
                out_event   <= (se >= REPEAT);
                since_event <= (se >= REPEAT) ? 8'd0 : se;
                since_clap  <= 8'd0;
                hcnt        <= 2'd0;
            end else begin
                since_clap  <= sc;
                since_event <= se;
                if (sc > HOLD) begin
                    h1   <= h0;
                    h0   <= raw;
                    hcnt <= (hcnt == 2'd3) ? 2'd3 : hcnt + 1'b1;
                end
            end
        end
    end
endmodule

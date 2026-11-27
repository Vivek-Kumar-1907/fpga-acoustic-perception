`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_framer  --  50%-overlap framing for the standalone classifier.
//
//   Writes every 16-bit sample into a circular buffer (8192 x 16, BRAM).
//   Every 2048 samples, once 4096 exist, the last 4096 samples are sent
//   (oldest first) as one frame on an AXI-Stream to window_stage -> FFT.
//   Frame k = samples k*2048 .. k*2048+4095, as stream() in fpga_hw_model.py.
//
//   A burst takes ~4096 clocks; a new sample arrives every 256 clocks
//   (12.288 MHz / 48 kHz) and a new frame every 524k clocks, so bursts never
//   overlap (overflow would flag it) and writes never reach the frame being read.
// -----------------------------------------------------------------------------
module sc_framer (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               s_valid,
    input  wire signed [15:0] s_data,
    output wire signed [15:0] m_tdata,
    output wire               m_tvalid,
    input  wire               m_tready,
    output reg                overflow
);
    (* ram_style = "block" *) reg [15:0] mem [0:8191];

    reg [12:0] wr;
    reg [10:0] hop;
    reg        seen_one;      // first 2048 samples done
    reg [12:0] rd;
    reg [12:0] remaining;     // samples of the current frame not yet read
    reg        pend;          // a BRAM read was issued last cycle
    reg [15:0] rdata;

    // small output FIFO (4 entries) decouples BRAM latency from tready
    reg [15:0] fq [0:3];
    reg [1:0]  fw, fr;
    reg [2:0]  fcount;

    wire pop   = m_tready && (fcount != 0);
    wire issue = (remaining != 0) && ({1'b0, fcount} + pend - pop < 4'd3);

    always @(posedge clk) begin
        if (s_valid) mem[wr] <= s_data;
        rdata <= mem[rd];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            wr <= 0; hop <= 0; seen_one <= 1'b0;
            rd <= 0; remaining <= 0; pend <= 1'b0;
            fw <= 0; fr <= 0; fcount <= 0;
            overflow <= 1'b0;
        end else begin
            // ---- write side + frame trigger ----
            if (s_valid) begin
                wr  <= wr + 1'b1;
                hop <= hop + 1'b1;
                if (hop == 11'd2047) begin
                    seen_one <= 1'b1;
                    if (seen_one) begin
                        if (remaining != 0 || pend || fcount != 0) overflow <= 1'b1;
                        rd        <= wr - 13'd4095;   // oldest of the last 4096
                        remaining <= 13'd4096;
                    end
                end
            end

            // ---- read side ----
            if (issue && !(s_valid && hop == 11'd2047 && seen_one)) begin
                rd        <= rd + 1'b1;
                remaining <= remaining - 1'b1;
            end
            pend <= issue && !(s_valid && hop == 11'd2047 && seen_one);

            if (pend) begin
                fq[fw] <= rdata;
                fw     <= fw + 1'b1;
            end
            if (pop) fr <= fr + 1'b1;
            fcount <= fcount + (pend ? 3'd1 : 3'd0) - (pop ? 3'd1 : 3'd0);
        end
    end

    assign m_tdata  = fq[fr];
    assign m_tvalid = (fcount != 0);
endmodule

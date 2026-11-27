`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_log2  --  log2 in 1/256 steps with a floor, exactly like log2q8() +
//              max(., L_FLOOR) in fpga_hw_model.py.
//
//   msb = position of the leading one, idx = the 10 bits below it,
//   L   = msb*256 + LUT[idx]   (LUT[i] = round(256*log2(1 + i/1024)))
//   out = max(L, FLOOR); an input of 0 gives FLOOR.
//   4-cycle latency, one input per clock. `tag` travels with the value.
// -----------------------------------------------------------------------------
module sc_log2 #(
    parameter integer W        = 72,          // input width (>= 11)
    parameter integer TW       = 5,           // tag width
    parameter [15:0]  FLOOR    = 16'd6400,    // 25 << 8
    parameter         LUT_FILE = "sc_log2_q8.mem"
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          in_valid,
    input  wire [W-1:0]  in_v,
    input  wire [TW-1:0] in_tag,
    output reg           out_valid,
    output reg  [15:0]   out_l,
    output reg  [TW-1:0] out_tag
);
    reg [8:0] lut [0:1023];
    initial $readmemh(LUT_FILE, lut);

    // stage 1: leading-one position
    reg [6:0] m;
    integer i;
    always @(*) begin
        m = 7'd0;
        for (i = 0; i < W; i = i + 1)
            if (in_v[i]) m = i[6:0];
    end

    reg          v1, nz1;
    reg [W-1:0]  x1;
    reg [6:0]    msb1;
    reg [TW-1:0] t1;
    always @(posedge clk) begin
        v1   <= in_valid & rst_n;
        x1   <= in_v;
        msb1 <= m;
        nz1  <= |in_v;
        t1   <= in_tag;
    end

    // stage 2: normalise so the leading one is at bit W-1, take the next 10 bits
    wire [W-1:0] norm = x1 << (W - 1 - msb1);
    reg          v2, nz2;
    reg [9:0]    idx2;
    reg [6:0]    msb2;
    reg [TW-1:0] t2;
    always @(posedge clk) begin
        v2   <= v1 & rst_n;
        idx2 <= norm[W-2 -: 10];
        msb2 <= msb1;
        nz2  <= nz1;
        t2   <= t1;
    end

    // stage 3: table
    reg          v3, nz3;
    reg [8:0]    f3;
    reg [6:0]    msb3;
    reg [TW-1:0] t3;
    always @(posedge clk) begin
        v3   <= v2 & rst_n;
        f3   <= lut[idx2];
        msb3 <= msb2;
        nz3  <= nz2;
        t3   <= t2;
    end

    // stage 4: combine + floor
    wire [15:0] l = nz3 ? ({1'b0, msb3, 8'd0} + {7'd0, f3}) : 16'd0;
    always @(posedge clk) begin
        out_valid <= v3 & rst_n;
        out_l     <= (l < FLOOR) ? FLOOR : l;
        out_tag   <= t3;
    end
endmodule

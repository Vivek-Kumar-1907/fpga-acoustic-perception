`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_classify  --  nearest-class-mean classifier, exactly classify() in
//                  fpga_hw_model.py:
//     zq_i = (f_i * A_i) >>> SH_i                 (z-score, 1/4096 units)
//     d_c  = sum_i |zq_i - D_ci|                  (L1 distance, 1/4096 units)
//     silence if ewin < GATE_E, else best class if d_best <= TAU_best,
//     else unknown. Ties go to the lower class index.
//   Features arrive one per clock (any order); start clears, feats_done ends.
//   The model constants come from model_params.vh (generated).
// -----------------------------------------------------------------------------
module sc_classify (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               start,
    input  wire               feat_valid,
    input  wire [5:0]         feat_idx,
    input  wire signed [47:0] feat_val,
    input  wire               feats_done,
    input  wire [63:0]        ewin,
    output reg                out_valid,
    output reg  [2:0]         out_raw,
    output reg  [31:0]        out_d0,
    output reg  [31:0]        out_d1,
    output reg  [31:0]        out_d2,
    output reg  [63:0]        out_ewin
);
`include "model_params.vh"

    // stage 1: coefficients
    reg               s1_v, s1_d;
    reg [5:0]         s1_i;
    reg signed [47:0] s1_f;
    reg signed [17:0] s1_a;
    reg [5:0]         s1_sh;
    always @(posedge clk) begin
        s1_v  <= feat_valid & rst_n;
        s1_d  <= feats_done & rst_n;
        s1_i  <= feat_idx;
        s1_f  <= feat_val;
        s1_a  <= coef_a(feat_idx);
        s1_sh <= coef_sh(feat_idx);
    end

    // stage 2: multiply
    reg               s2_v, s2_d;
    reg [5:0]         s2_i, s2_sh;
    reg signed [65:0] s2_p;
    always @(posedge clk) begin
        s2_v  <= s1_v & rst_n;
        s2_d  <= s1_d & rst_n;
        s2_i  <= s1_i;
        s2_sh <= s1_sh;
        s2_p  <= s1_f * s1_a;
    end

    // stage 3: arithmetic shift (floor, like Python >>)
    wire signed [65:0] s2_shifted = s2_p >>> s2_sh;
    reg               s3_v, s3_d;
    reg [5:0]         s3_i;
    reg signed [47:0] s3_z;
    always @(posedge clk) begin
        s3_v <= s2_v & rst_n;
        s3_d <= s2_d & rst_n;
        s3_i <= s2_i;
        s3_z <= s2_shifted[47:0];
    end

    // stage 4: |zq - D| accumulated per class
    function [48:0] absdiff;
        input signed [47:0] z;
        input signed [31:0] d;
        reg signed [48:0] t;
        begin
            t = $signed({z[47], z}) - $signed({{17{d[31]}}, d});
            absdiff = t[48] ? -t : t;
        end
    endfunction

    reg [55:0] acc0, acc1, acc2;
    reg        s4_d;
    always @(posedge clk) begin
        s4_d <= s3_d & rst_n;
        if (!rst_n || start) begin
            acc0 <= 0; acc1 <= 0; acc2 <= 0;
        end else if (s3_v) begin
            acc0 <= acc0 + absdiff(s3_z, coef_d(2'd0, s3_i));
            acc1 <= acc1 + absdiff(s3_z, coef_d(2'd1, s3_i));
            acc2 <= acc2 + absdiff(s3_z, coef_d(2'd2, s3_i));
        end
    end

    // stage 5: decision (accumulators are final one clock after s3_d)
    function [31:0] sat32;
        input [55:0] x;
        sat32 = (|x[55:32]) ? 32'hFFFFFFFF : x[31:0];
    endfunction

    wire [1:0]  best   = (acc0 <= acc1 && acc0 <= acc2) ? 2'd0 :
                         (acc1 <= acc2)                 ? 2'd1 : 2'd2;
    wire [55:0] d_best = (best == 2'd0) ? acc0 : (best == 2'd1) ? acc1 : acc2;
    wire [31:0] t_best = (best == 2'd0) ? TAU_0 : (best == 2'd1) ? TAU_1 : TAU_2;

    always @(posedge clk) begin
        out_valid <= 1'b0;
        if (rst_n && s4_d) begin
            out_valid <= 1'b1;
            out_raw   <= (ewin < GATE_E)               ? 3'd4 :
                         (d_best <= {24'd0, t_best})   ? {1'b0, best} : 3'd3;
            out_d0    <= sat32(acc0);
            out_d1    <= sat32(acc1);
            out_d2    <= sat32(acc2);
            out_ewin  <= ewin;
        end
    end
endmodule

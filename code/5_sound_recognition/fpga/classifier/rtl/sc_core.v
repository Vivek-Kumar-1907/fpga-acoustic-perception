`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_core  --  sound classifier: frame stats + band energies -> features ->
//              nearest-class-mean classifier -> clap hold / vote.
//   Bit-exact with fpga_hw_model.py from the FFT output on (the FFT itself is
//   the Xilinx IP, so band logs can differ from numpy by a few 1/256 octave).
//
//   Inputs (one frame = 4096 samples, frames overlap by 50%):
//     smp_*  the frame's samples BEFORE the window, in order (4096 per frame)
//     fft_*  the FFT output of the same frame (natural order, bin index)
//   Per frame:  L_b (16 band logs), L_e (energy log), zc, energy -> ring of 32.
//   Every 6 frames, once 22 exist: 35 features -> classifier -> decider.
//
//   The model (coefficients, tau, gate) comes from model_params.vh, written by
//   `python fpga_hw_model.py train ...`.
// -----------------------------------------------------------------------------
module sc_core #(
    parameter LOG2_FILE = "sc_log2_q8.mem"
) (
    input  wire               clk,
    input  wire               rst_n,
    // frame samples (pre-window)
    input  wire               smp_valid,
    input  wire signed [15:0] smp_data,
    // FFT output
    input  wire               fft_valid,
    input  wire signed [28:0] fft_re,
    input  wire signed [28:0] fft_im,
    input  wire [11:0]        fft_idx,
    // features, one per clock while a decision is computed
    output reg                feat_valid,
    output reg  [5:0]         feat_idx,
    output reg  signed [47:0] feat_val,
    // decision (one pulse every 0.256 s)
    output wire               dec_valid,
    output wire [2:0]         dec_raw,      // 0 clap 1 water 2 paper 3 unknown 4 silence
    output wire [2:0]         dec_disp,     // displayed label after hold/vote, 7 = none yet
    output wire               dec_event,    // new clap
    output wire [31:0]        dec_d0,
    output wire [31:0]        dec_d1,
    output wire [31:0]        dec_d2,
    output wire [63:0]        dec_ewin,
    // debug (testbench)
    output wire               dbg_log_valid,
    output wire [4:0]         dbg_log_tag,  // 0..15 band, 16 energy
    output wire [15:0]        dbg_log_val,
    output reg                dbg_stat_valid,
    output reg  [11:0]        dbg_zc,
    output reg  [43:0]        dbg_ef
);
    localparam [15:0] L_FLOOR = 16'd6400;     // 25 << 8, as fpga_hw_model.L_FLOOR

    // =========================================================================
    // 1. frame statistics from the samples: energy and zero crossings
    // =========================================================================
    reg [11:0]        scnt;
    reg               prev_sign;
    reg [11:0]        zc_acc;
    reg               a_v, a_first, a_last;
    reg signed [15:0] a_s;
    reg [11:0]        a_zc;
    always @(posedge clk) begin
        if (!rst_n) begin
            scnt <= 0; zc_acc <= 0; prev_sign <= 1'b0;
            a_v <= 1'b0;
        end else begin
            a_v <= smp_valid;
            if (smp_valid) begin
                a_s     <= smp_data;
                a_first <= (scnt == 12'd0);
                a_last  <= (scnt == 12'd4095);
                a_zc    <= zc_acc + ((scnt != 12'd0) && (smp_data[15] != prev_sign));
                zc_acc  <= (scnt == 12'd0) ? 12'd0 : zc_acc + (smp_data[15] != prev_sign);
                prev_sign <= smp_data[15];
                scnt    <= scnt + 1'b1;
            end
        end
    end

    reg        b_v, b_first, b_last;
    reg [30:0] b_sq;                      // (-32768)^2 = 2^30 needs 31 bits
    reg [11:0] b_zc;
    always @(posedge clk) begin
        b_v     <= a_v & rst_n;
        b_first <= a_first;
        b_last  <= a_last;
        b_sq    <= a_s * a_s;
        b_zc    <= a_zc;
    end

    reg [43:0] ef_acc;
    wire [43:0] ef_sum = b_first ? {13'd0, b_sq} : ef_acc + b_sq;
    always @(posedge clk) begin
        dbg_stat_valid <= 1'b0;
        if (!rst_n) begin
            ef_acc <= 0;
        end else if (b_v) begin
            ef_acc <= ef_sum;
            if (b_last) begin
                dbg_stat_valid <= 1'b1;
                dbg_ef         <= ef_sum;
                dbg_zc         <= b_zc;
            end
        end
    end

    // =========================================================================
    // 2. band energies from the FFT output
    // =========================================================================
    function [11:0] band_lo;              // first bin of band b (b = 16: end of band 15)
        input [4:0] b;
        case (b)
            5'd0: band_lo = 12'd2;    5'd1: band_lo = 12'd3;    5'd2: band_lo = 12'd5;
            5'd3: band_lo = 12'd7;    5'd4: band_lo = 12'd10;   5'd5: band_lo = 12'd15;
            5'd6: band_lo = 12'd23;   5'd7: band_lo = 12'd36;   5'd8: band_lo = 12'd54;
            5'd9: band_lo = 12'd84;   5'd10: band_lo = 12'd128; 5'd11: band_lo = 12'd198;
            5'd12: band_lo = 12'd304; 5'd13: band_lo = 12'd468; 5'd14: band_lo = 12'd720;
            5'd15: band_lo = 12'd1109; default: band_lo = 12'd1707;
        endcase
    endfunction

    function [4:0] band_of;               // 16 = not in any band
        input [11:0] k;
        integer bb;
        begin
            band_of = 5'd16;
            for (bb = 0; bb < 16; bb = bb + 1)
                if (k >= band_lo(bb) && k < band_lo(bb + 1)) band_of = bb[4:0];
        end
    endfunction

    reg               p1_v, p2_v, p3_v, p4_v;
    reg signed [28:0] p1_re, p1_im;
    reg [11:0]        p1_k, p2_k, p3_k, p4_k;
    reg [57:0]        p2_rr, p2_ii, p3_rr, p3_ii;
    reg [58:0]        p4_pw;
    always @(posedge clk) begin
        p1_v <= fft_valid & rst_n; p1_re <= fft_re; p1_im <= fft_im; p1_k <= fft_idx;
        p2_v <= p1_v & rst_n; p2_rr <= p1_re * p1_re; p2_ii <= p1_im * p1_im; p2_k <= p1_k;
        p3_v <= p2_v & rst_n; p3_rr <= p2_rr; p3_ii <= p2_ii; p3_k <= p2_k;
        p4_v <= p3_v & rst_n; p4_pw <= p3_rr + p3_ii; p4_k <= p3_k;
    end

    wire [4:0]  p4_band  = band_of(p4_k);
    wire        p4_first = (p4_band != 5'd16) && (p4_k == band_lo(p4_band));
    wire        p4_last  = (p4_band != 5'd16) && (p4_k == band_lo(p4_band + 1'b1) - 1'b1);
    reg  [68:0] bacc;
    wire [68:0] bsum = p4_first ? {10'd0, p4_pw} : bacc + p4_pw;
    reg         be_v;
    reg  [4:0]  be_band;
    reg  [68:0] be_e;
    always @(posedge clk) begin
        be_v <= 1'b0;
        if (!rst_n) begin
            bacc <= 0;
        end else if (p4_v && p4_band != 5'd16) begin
            bacc <= bsum;
            if (p4_last) begin
                be_v    <= 1'b1;
                be_band <= p4_band;
                be_e    <= bsum;
            end
        end
    end

    // =========================================================================
    // 3. log2 of band energies and of frame energies
    // =========================================================================
    wire        bl_v;
    wire [15:0] bl_l;
    wire [4:0]  bl_band;
    sc_log2 #(.W(72), .TW(5), .FLOOR(L_FLOOR), .LUT_FILE(LOG2_FILE)) u_log_band (
        .clk(clk), .rst_n(rst_n), .in_valid(be_v), .in_v({3'd0, be_e}), .in_tag(be_band),
        .out_valid(bl_v), .out_l(bl_l), .out_tag(bl_band));

    wire        el_v;
    wire [15:0] el_l;
    wire [4:0]  el_unused;
    sc_log2 #(.W(48), .TW(5), .FLOOR(L_FLOOR), .LUT_FILE(LOG2_FILE)) u_log_energy (
        .clk(clk), .rst_n(rst_n), .in_valid(dbg_stat_valid), .in_v({4'd0, dbg_ef}), .in_tag(5'd16),
        .out_valid(el_v), .out_l(el_l), .out_tag(el_unused));

    assign dbg_log_valid = bl_v | el_v;
    assign dbg_log_tag   = bl_v ? bl_band : 5'd16;
    assign dbg_log_val   = bl_v ? bl_l : el_l;

    // =========================================================================
    // 4. frame ring (32 slots; only the newest 22 are used)
    // =========================================================================
    reg [15:0] lb_mem [0:511];            // {slot, band}
    reg [15:0] le_mem [0:31];
    reg [11:0] zc_mem [0:31];
    reg [43:0] ef_mem [0:31];
    reg [4:0]  fslot;                      // slot of the frame whose bands are arriving
    reg [4:0]  sslot;                      // slot of the next frame statistics
    reg [4:0]  eslot;                      // slot of the next energy log

    reg        frame_done;
    always @(posedge clk) begin
        frame_done <= 1'b0;
        if (!rst_n) begin
            fslot <= 0; sslot <= 0; eslot <= 0;
        end else begin
            if (bl_v) begin
                lb_mem[{fslot, bl_band[3:0]}] <= bl_l;
                if (bl_band == 5'd15) begin
                    fslot      <= fslot + 1'b1;
                    frame_done <= 1'b1;
                end
            end
            if (dbg_stat_valid) begin
                zc_mem[sslot] <= dbg_zc;
                ef_mem[sslot] <= dbg_ef;
                sslot <= sslot + 1'b1;
            end
            if (el_v) begin
                le_mem[eslot] <= el_l;
                eslot <= eslot + 1'b1;
            end
        end
    end

    // decision trigger: every 6th frame once 22 frames exist
    reg [4:0] nfr;                         // frames done, saturates at 31
    reg [2:0] m6;
    reg       dec_start;
    reg [4:0] base;                        // slot of the oldest frame of the window
    always @(posedge clk) begin
        dec_start <= 1'b0;
        if (!rst_n) begin
            nfr <= 0; m6 <= 0;
        end else if (frame_done) begin
            if (nfr != 5'd31) nfr <= nfr + 1'b1;
            m6 <= (m6 == 3'd5) ? 3'd0 : m6 + 1'b1;
            if (m6 == 3'd5 && nfr >= 5'd21) begin
                dec_start <= 1'b1;
                base      <= fslot - 5'd22;    // fslot already points past the newest frame
            end
        end
    end

    // =========================================================================
    // 5. features (sequential, one ring entry per clock)
    // =========================================================================
    localparam [3:0] D_IDLE = 4'd0, D_ACC = 4'd1, D_SQ = 4'd2, D_V = 4'd3,
                     D_EM1 = 4'd4, D_EM2 = 4'd5, D_ZE = 4'd6, D_ZEM = 4'd7, D_FIN = 4'd8;
    reg [3:0]         dst;
    reg [4:0]         fb;                  // 0..15 band, 16 energy
    reg [4:0]         ft;                  // 0..21 frame in window
    reg [23:0]        s1;
    reg [39:0]        s2;
    reg [15:0]        mx, lprev;
    reg [47:0]        sq;
    reg signed [47:0] vv;
    reg [19:0]        zsum;
    reg [63:0]        esum;
    reg [63:0]        ewin;
    reg               feats_done;

    wire [4:0]  slot = base + ft;
    wire [15:0] lcur = (fb == 5'd16) ? le_mem[slot] : lb_mem[{slot, fb[3:0]}];
    wire [15:0] ldif = (lcur > lprev) ? (lcur - lprev) : (lprev - lcur);

    always @(posedge clk) begin
        feat_valid <= 1'b0;
        feats_done <= 1'b0;
        if (!rst_n) begin
            dst <= D_IDLE;
        end else begin
            case (dst)
                D_IDLE: if (dec_start) begin
                    fb <= 0; ft <= 0; s1 <= 0; s2 <= 0; mx <= 0;
                    dst <= D_ACC;
                end
                D_ACC: begin
                    s1    <= s1 + lcur;
                    s2    <= s2 + lcur * lcur;
                    lprev <= lcur;
                    if (fb == 5'd16 && ft != 0 && ldif > mx) mx <= ldif;
                    if (ft == 5'd21) dst <= D_SQ;
                    else             ft  <= ft + 1'b1;
                end
                D_SQ: begin
                    sq  <= s1 * s1;
                    dst <= D_V;
                end
                D_V: begin
                    vv  <= $signed({8'd0, s2} * 48'd22) - $signed(sq);
                    dst <= D_EM1;
                end
                D_EM1: begin
                    feat_valid <= 1'b1;
                    if (fb == 5'd16) begin feat_idx <= 6'd33; feat_val <= vv; end
                    else begin feat_idx <= {1'b0, fb}; feat_val <= {24'd0, s1}; end
                    dst <= D_EM2;
                end
                D_EM2: begin
                    feat_valid <= 1'b1;
                    if (fb == 5'd16) begin
                        feat_idx <= 6'd34; feat_val <= {32'd0, mx};
                        ft <= 0; zsum <= 0; esum <= 0;
                        dst <= D_ZE;
                    end else begin
                        feat_idx <= 6'd16 + fb; feat_val <= vv;
                        fb <= fb + 1'b1; ft <= 0; s1 <= 0; s2 <= 0;
                        dst <= D_ACC;
                    end
                end
                D_ZE: begin
                    zsum <= zsum + zc_mem[slot];
                    esum <= esum + ef_mem[slot];
                    if (ft == 5'd21) dst <= D_ZEM;
                    else             ft  <= ft + 1'b1;
                end
                D_ZEM: begin
                    feat_valid <= 1'b1;
                    feat_idx   <= 6'd32;
                    feat_val   <= {28'd0, zsum};
                    ewin       <= esum;
                    dst        <= D_FIN;
                end
                D_FIN: begin
                    feats_done <= 1'b1;
                    dst        <= D_IDLE;
                end
                default: dst <= D_IDLE;
            endcase
        end
    end

    // =========================================================================
    // 6. classifier and decider
    // =========================================================================
    wire       raw_valid;
    wire [2:0] raw;
    sc_classify u_cls (
        .clk(clk), .rst_n(rst_n),
        .start(dec_start),
        .feat_valid(feat_valid), .feat_idx(feat_idx), .feat_val(feat_val),
        .feats_done(feats_done), .ewin(ewin),
        .out_valid(raw_valid), .out_raw(raw),
        .out_d0(dec_d0), .out_d1(dec_d1), .out_d2(dec_d2), .out_ewin(dec_ewin));

    sc_decider u_dec (
        .clk(clk), .rst_n(rst_n),
        .raw_valid(raw_valid), .raw(raw),
        .out_valid(dec_valid), .out_raw(dec_raw), .out_disp(dec_disp), .out_event(dec_event));
endmodule

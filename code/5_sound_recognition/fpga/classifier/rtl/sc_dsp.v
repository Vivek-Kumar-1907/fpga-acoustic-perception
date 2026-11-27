`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sc_dsp  --  everything between the 24-bit mic samples and the decision:
//
//   s24 --(top 16 bits, no gain)--> sc_framer (50% overlap, 4096-sample frames)
//       --> window_stage (periodic Hann, same ROM/module as the note design)
//       --> xfft_0 (4096-pt, 16-bit in, unscaled, natural order: same IP config
//           as the note/direction design)
//       --> sc_core (features, classifier, decider)
//   The framer's output samples (before the window) also go to sc_core for the
//   frame energy and zero-crossing count.
//   This is the testbench's device under test (no I2S, no UART, no display).
// -----------------------------------------------------------------------------
module sc_dsp (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               s_valid,
    input  wire signed [23:0] s24,
    // decision + features
    output wire               feat_valid,
    output wire [5:0]         feat_idx,
    output wire signed [47:0] feat_val,
    output wire               dec_valid,
    output wire [2:0]         dec_raw,
    output wire [2:0]         dec_disp,
    output wire               dec_event,
    output wire [31:0]        dec_d0,
    output wire [31:0]        dec_d1,
    output wire [31:0]        dec_d2,
    output wire [63:0]        dec_ewin,
    // status / debug
    output wire               framer_overflow,
    output reg                fft_error,        // sticky tlast_unexpected / tlast_missing
    output wire               dbg_log_valid,
    output wire [4:0]         dbg_log_tag,
    output wire [15:0]        dbg_log_val,
    output wire               dbg_stat_valid,
    output wire [11:0]        dbg_zc,
    output wire [43:0]        dbg_ef
);
    // ---------------- framing ----------------
    wire signed [15:0] fr_data;
    wire               fr_valid, fr_ready;
    sc_framer u_framer (
        .clk(clk), .rst_n(rst_n),
        .s_valid(s_valid), .s_data(s24[23:8]),       // = s24 >>> 8
        .m_tdata(fr_data), .m_tvalid(fr_valid), .m_tready(fr_ready),
        .overflow(framer_overflow));

    // ---------------- window ----------------
    wire signed [15:0] win_tdata;
    wire               win_tvalid, win_tlast, win_tready;
    window_stage #(.INIT_FILE("sc_hann_q15.mem")) u_win (
        .clk(clk), .rst_n(rst_n),
        .s_tdata(fr_data), .s_tvalid(fr_valid), .s_trect(1'b0), .s_tcoef(16'd0),
        .s_tready(fr_ready),
        .m_tdata(win_tdata), .m_tvalid(win_tvalid), .m_tlast(win_tlast), .m_tready(win_tready));

    // ---------------- FFT ----------------
    reg  cfg_done;
    wire cfg_tready;
    wire cfg_tvalid = ~cfg_done & rst_n;
    always @(posedge clk) begin
        if (!rst_n)                        cfg_done <= 1'b0;
        else if (cfg_tvalid && cfg_tready) cfg_done <= 1'b1;
    end

    wire [63:0] m_tdata;
    wire [15:0] m_tuser;
    wire        m_tvalid, m_tlast;
    wire        ev_unexp, ev_missing;
    xfft_0 u_fft (
        .aclk                        (clk),
        .aresetn                     (rst_n),
        .s_axis_config_tdata         (8'h01),          // forward FFT
        .s_axis_config_tvalid        (cfg_tvalid),
        .s_axis_config_tready        (cfg_tready),
        .s_axis_data_tdata           ({16'd0, win_tdata}),
        .s_axis_data_tvalid          (win_tvalid),
        .s_axis_data_tready          (win_tready),
        .s_axis_data_tlast           (win_tlast),
        .m_axis_data_tdata           (m_tdata),
        .m_axis_data_tuser           (m_tuser),
        .m_axis_data_tvalid          (m_tvalid),
        .m_axis_data_tready          (1'b1),
        .m_axis_data_tlast           (m_tlast),
        .event_frame_started         (),
        .event_tlast_unexpected      (ev_unexp),
        .event_tlast_missing         (ev_missing),
        .event_status_channel_halt   (),
        .event_data_in_channel_halt  (),
        .event_data_out_channel_halt ()
    );
    always @(posedge clk) begin
        if (!rst_n)                       fft_error <= 1'b0;
        else if (ev_unexp || ev_missing)  fft_error <= 1'b1;
    end

    // ---------------- classifier ----------------
    sc_core u_core (
        .clk(clk), .rst_n(rst_n),
        .smp_valid(fr_valid & fr_ready), .smp_data(fr_data),
        .fft_valid(m_tvalid), .fft_re(m_tdata[28:0]), .fft_im(m_tdata[60:32]),
        .fft_idx(m_tuser[11:0]),
        .feat_valid(feat_valid), .feat_idx(feat_idx), .feat_val(feat_val),
        .dec_valid(dec_valid), .dec_raw(dec_raw), .dec_disp(dec_disp), .dec_event(dec_event),
        .dec_d0(dec_d0), .dec_d1(dec_d1), .dec_d2(dec_d2), .dec_ewin(dec_ewin),
        .dbg_log_valid(dbg_log_valid), .dbg_log_tag(dbg_log_tag), .dbg_log_val(dbg_log_val),
        .dbg_stat_valid(dbg_stat_valid), .dbg_zc(dbg_zc), .dbg_ef(dbg_ef));
endmodule

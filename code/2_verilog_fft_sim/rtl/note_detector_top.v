// -----------------------------------------------------------------------------
// note_detector_top
//   mic samples (16-bit AXIS) -> window_stage -> xfft_0 (Xilinx FFT IP)
//                             -> power_peak  -> peak bin / power
//
//   xfft_0 configuration (see scripts/create_project.tcl):
//     4096-point, pipelined streaming I/O, fixed point, 16-bit input,
//     16-bit phase factors, UNSCALED (output 16+12+1 = 29 bits),
//     natural order, XK_INDEX on tuser, non-real-time throttle, aresetn.
//
//   AXIS packing used by the IP:
//     s_axis_data_tdata[15:0]  = XN_RE,  [31:16] = XN_IM (0 for real input)
//     m_axis_data_tdata[28:0]  = XK_RE,  [60:32] = XK_IM  (each padded to 32)
//     m_axis_data_tuser[11:0]  = XK_INDEX
//     s_axis_config_tdata[0]   = FWD_INV (1 = forward)
//
//   The FFT output is also brought out on fft_* ports so the testbench can
//   compare every bin against the golden model.
// -----------------------------------------------------------------------------
module note_detector_top #(
    parameter N       = 4096,
    parameter LOG2N   = 12,
    parameter FFT_W   = 29,
    parameter MIN_BIN = 4,
    parameter WIN_FILE = "hann_q15.mem"
)(
    input  wire               clk,
    input  wire               rst_n,

    // microphone sample stream
    input  wire signed [15:0] mic_tdata,
    input  wire               mic_tvalid,
    output wire               mic_tready,

    // debug: windowed samples (input to the FFT)
    output wire signed [15:0] win_tdata,
    output wire               win_tvalid,
    output wire               win_tready,

    // debug: FFT output
    output wire signed [FFT_W-1:0] fft_re,
    output wire signed [FFT_W-1:0] fft_im,
    output wire [LOG2N-1:0]   fft_bin,
    output wire               fft_valid,
    output wire               fft_last,

    // result
    output wire               peak_valid,
    output wire [LOG2N-1:0]   peak_bin,
    output wire [63:0]        peak_power,
    output wire               silent,

    // FFT core error events (should stay 0)
    output wire               ev_tlast_unexpected,
    output wire               ev_tlast_missing
);
    // ---------------- window ----------------
    wire win_tlast;
    window_stage #(.N(N), .LOG2N(LOG2N), .INIT_FILE(WIN_FILE)) u_win (
        .clk(clk), .rst_n(rst_n),
        .s_tdata(mic_tdata), .s_tvalid(mic_tvalid), .s_tready(mic_tready),
        .m_tdata(win_tdata), .m_tvalid(win_tvalid), .m_tlast(win_tlast),
        .m_tready(win_tready)
    );

    // ---------------- FFT config: send FWD once after reset ----------------
    reg  cfg_done;
    wire cfg_tready;
    wire cfg_tvalid = ~cfg_done & rst_n;
    always @(posedge clk) begin
        if (!rst_n)                   cfg_done <= 1'b0;
        else if (cfg_tvalid && cfg_tready) cfg_done <= 1'b1;
    end

    // ---------------- Xilinx FFT IP ----------------
    wire [63:0] m_tdata;
    wire [15:0] m_tuser;
    wire        m_tvalid, m_tlast;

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
        .m_axis_data_tready          (1'b1),            // power_peak never stalls
        .m_axis_data_tlast           (m_tlast),
        .event_frame_started         (),
        .event_tlast_unexpected      (ev_tlast_unexpected),
        .event_tlast_missing         (ev_tlast_missing),
        .event_status_channel_halt   (),
        .event_data_in_channel_halt  (),
        .event_data_out_channel_halt ()
    );

    assign fft_re    = m_tdata[FFT_W-1:0];
    assign fft_im    = m_tdata[32+FFT_W-1:32];
    assign fft_bin   = m_tuser[LOG2N-1:0];
    assign fft_valid = m_tvalid;
    assign fft_last  = m_tlast;

    // ---------------- power + peak search ----------------
    power_peak #(.N(N), .LOG2N(LOG2N), .W(FFT_W), .MIN_BIN(MIN_BIN)) u_peak (
        .clk(clk), .rst_n(rst_n),
        .re(fft_re), .im(fft_im), .bin(fft_bin),
        .valid(m_tvalid), .last(m_tlast),
        .peak_valid(peak_valid), .peak_bin(peak_bin),
        .peak_power(peak_power), .silent(silent)
    );
endmodule

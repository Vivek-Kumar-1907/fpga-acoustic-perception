// -----------------------------------------------------------------------------
// mic_fft_board_top  --  synthesis top for the Boolean Board
//
//   100 MHz ─► inmp441_rx100_dual (SCK 3.072 MHz, WS 48 kHz) ─► CDC ─┐
//   100 MHz ─► clk_wiz_0 ─► 12.288 MHz ─┬─◄──────────────────────────────┘
//                                        │      │ 24-bit samples, mic2 / mic3
//                                        │      ▼
//                                        │   gain + saturate (both mics) ─► 16 bit
//                                        │      ▼
//                                        │   dual_framer: per 4096-sample frame, 5 frames
//                                        │   into the ONE shared FFT: note (SW0 mic, Hann),
//                                        │   mic2 dir, mic3 dir (2400-sample segment),
//                                        │   2 x classifier (SW0 mic, NO gain, Hann, 50% overlap)
//                                        │      ▼
//                                        │   note_detector_top (window ▸ FFT ▸ peak), DUAL=1
//                                        │      ├─► note_finder ─► seg7_note ─► 7-seg display 0
//                                        │      ├─► gcc_dir (GCC-PHAT) ─┐
//                                        │      └─► sc_core (sound classifier) ─► sc_seg7 ─► 7-seg display 1
//                                        └─► peak_reporter ◄────────────┘ ─► UART 115200 8N1
//                                            (note line + "DIR ..." line + "CLS ..." line)
//
//   Everything runs in ONE clock domain (12.288 MHz), so there is no CDC.
//   The FFT needs 3 x 48 k samples/s, so 12.288 MHz is far more than enough.
//
//   Switches:
//     sw[0]    : 0 = mic2 (SD on header pin 4), 1 = mic3 (SD on header pin 7)
//     sw[5:4]  : octave-check strength (sub_ratio): 00 = 0.1 (golden),
//                01 = 0.05, 10 = 0.02, 11 = 0.01. Lower = moves down an
//                octave more readily (fixes "B3 read as B4", but may jump
//                down on noise/hum).
//     sw[6]    : direction mode. 0 = "sub": Hann-tapered segment, masked
//                PHAT (works for notes too), quality checks, sub-sample
//                interpolation. 1 = "int": rectangular segment, all bins,
//                whole-sample lag, no checks (same as real_audio_test._v2.py).
//     sw[3:1]  : gain shift g = 0..7.  out16 = sat(sample24 >>> (8 - g))
//                g = 0 -> top 16 bits of the mic word (quiet: speech ~ -60 dBFS)
//                each step = x2 (+6 dB). Start around g = 4..6 for voice/whistle.
//   btn_rst    : active-high reset button
//   LEDs:
//     led[0] silent   led[1] toggles every frame   led[2] framer overflow (sticky)
//     led[3] FFT tlast error (sticky)               led[4] MMCM locked
// -----------------------------------------------------------------------------
module mic_fft_board_top (
    input  wire       clk_100mhz,
    input  wire       btn_rst,
    input  wire [6:0] sw,
    // INMP441 (shared clocks, two data lines)
    output wire       i2s_sck,       // header pin 1
    output wire       i2s_ws,        // header pin 2
    input  wire       sd_mic2,       // header pin 4
    input  wire       sd_mic3,       // header pin 7
    // USB-UART (FPGA -> PC)
    output wire       uart_txd,
    output wire [4:0] led,
    // seven-segment displays (names as in the Boolean master XDC)
    output wire [3:0] D0_AN,
    output wire [7:0] D0_SEG,
    output wire [3:0] D1_AN,
    output wire [7:0] D1_SEG
);
    // ---------------- clock ----------------
    wire clk, locked;
    clk_wiz_0 u_clk (
        .clk_in1  (clk_100mhz),
        .clk_out1 (clk),            // 12.288 MHz
        .locked   (locked)
    );

    // ---------------- reset: async assert, sync release, stretched -------
    reg [3:0] rst_sync = 4'h0;
    always @(posedge clk or posedge btn_rst or negedge locked) begin
        if (btn_rst || !locked) rst_sync <= 4'h0;
        else                    rst_sync <= {rst_sync[2:0], 1'b1};
    end
    wire rst_n = rst_sync[3];

    // ---------------- switches: 2-FF synchronise ----------------
    reg [6:0] sw_m, sw_s;
    always @(posedge clk) begin
        sw_m <= sw;
        sw_s <= sw_m;
    end
    wire       mic_sel = sw_s[0];
    wire [2:0] gain    = sw_s[3:1];
    wire [1:0] sub_sel = sw_s[5:4];
    wire       dir_int = sw_s[6];

    // ---------------- I2S receiver ----------------
    wire signed [23:0] s_a, s_b;
    wire               s_valid;
    // Mic reader: the 100 MHz receiver the classifier's training data was
    // recorded with (much lower low-frequency noise floor than the 12.288 MHz
    // reader on this board); samples are handed over to the 12.288 MHz domain.
    reg [2:0] rst100_sync = 3'b111;
    always @(posedge clk_100mhz) rst100_sync <= {rst100_sync[1:0], btn_rst};
    inmp441_rx100_dual u_rx (
        .clk100(clk_100mhz), .rst100(rst100_sync[2]),
        .clk(clk), .rst_n(rst_n),
        .i2s_sck(i2s_sck), .i2s_ws(i2s_ws),
        .sd_a(sd_mic2), .sd_b(sd_mic3),
        .sample_a(s_a), .sample_b(s_b), .sample_valid(s_valid)
    );

    // ---------------- gain + saturate to 16 bit (both mics) ----------------
    function signed [15:0] gain16;
        input signed [23:0] x;
        input [2:0]         g;
        reg   signed [31:0] e;
        begin
            e = $signed({{8{x[23]}}, x});                   // sign-extend
            e = e <<< g;
            e = e >>> 8;                                     // arithmetic: floor, like Python >>
            gain16 = (e >  32'sd32767) ? 16'sh7FFF :
                     (e < -32'sd32768) ? 16'sh8000 : e[15:0];
        end
    endfunction
    wire signed [15:0] a16 = gain16(s_a, gain);
    wire signed [15:0] b16 = gain16(s_b, gain);

    // ---------------- shared-FFT framer ----------------
    wire signed [15:0] mic_tdata;
    wire               mic_tvalid, mic_trect, mic_tready;
    wire        [15:0] mic_tcoef;
    wire               overflow;
    wire        [2:0]  mic_tpass;
    dual_framer #(.N(4096), .LOG2N(12), .SEG(2400)) u_frm (
        .clk(clk), .rst_n(rst_n),
        .s_valid(s_valid), .s_a(a16), .s_b(b16),
        .s_ca(s_a[23:8]), .s_cb(s_b[23:8]),          // classifier: top 16 bits, no gain
        .note_sel(mic_sel), .dir_int(dir_int),
        .m_tdata(mic_tdata), .m_trect(mic_trect), .m_tcoef(mic_tcoef), .m_tvalid(mic_tvalid),
        .m_tpass(mic_tpass), .m_tready(mic_tready),
        .seg_start(), .overflow(overflow)
    );

    // ---------------- shared FFT + note chain ----------------
    wire        peak_valid, silent;
    wire [11:0] peak_bin;
    wire [63:0] peak_power;
    wire        ev_unexp, ev_miss;
    wire        note_valid, note_ok;
    wire [3:0]  note_idx, note_oct;

    wire signed [28:0] fft_re, fft_im;
    wire [11:0]        fft_bin;
    wire               fft_valid, fft_last;
    wire [2:0]         fft_frame;

    note_detector_top #(.DUAL(1)) u_det (
        .clk(clk), .rst_n(rst_n),
        .mic_tdata(mic_tdata), .mic_tvalid(mic_tvalid), .mic_tready(mic_tready),
        .mic_trect(mic_trect), .mic_tcoef(mic_tcoef),
        .win_tdata(), .win_tvalid(), .win_tready(),
        .fft_re(fft_re), .fft_im(fft_im), .fft_bin(fft_bin),
        .fft_valid(fft_valid), .fft_last(fft_last), .fft_frame(fft_frame),
        .peak_valid(peak_valid), .peak_bin(peak_bin),
        .peak_power(peak_power), .silent(silent),
        .ev_tlast_unexpected(ev_unexp), .ev_tlast_missing(ev_miss),
        .sub_sel(sub_sel),
        .note_valid(note_valid), .note_ok(note_ok), .note_midi(),
        .note_idx(note_idx), .note_oct(note_oct),
        .note_bin(), .note_pos()
    );

    // ---------------- seven-segment note display ----------------
    seg7_note #(.ACTIVE_LOW(1), .HOLD_FRAMES(6)) u_seg (
        .clk(clk), .rst_n(rst_n),
        .note_valid(note_valid), .note_ok(note_ok),
        .note_idx(note_idx), .note_oct(note_oct),
        .d0_an(D0_AN), .d0_seg(D0_SEG), .d1_an(), .d1_seg()     // display 1: classifier
    );

    // ---------------- sound classifier (FFT frames 3 and 4) ----------------
    wire               cls_valid, cls_event;
    wire [2:0]         cls_raw, cls_disp;
    wire [31:0]        cls_d0, cls_d1, cls_d2;
    wire [63:0]        cls_ewin;
    sc_core u_cls (
        .clk(clk), .rst_n(rst_n),
        .smp_valid(mic_tvalid & mic_tready & (mic_tpass >= 3'd3)), .smp_data(mic_tdata),
        .fft_valid(fft_valid & (fft_frame >= 3'd3)), .fft_re(fft_re), .fft_im(fft_im),
        .fft_idx(fft_bin),
        .feat_valid(), .feat_idx(), .feat_val(),
        .dec_valid(cls_valid), .dec_raw(cls_raw), .dec_disp(cls_disp), .dec_event(cls_event),
        .dec_d0(cls_d0), .dec_d1(cls_d1), .dec_d2(cls_d2), .dec_ewin(cls_ewin),
        .dbg_log_valid(), .dbg_log_tag(), .dbg_log_val(),
        .dbg_stat_valid(), .dbg_zc(), .dbg_ef());

    reg [2:0] cls_show;
    always @(posedge clk) begin
        if (!rst_n)         cls_show <= 3'd7;
        else if (cls_valid) cls_show <= cls_disp;
    end
    sc_seg7 #(.ACTIVE_LOW(1)) u_cls_seg (
        .clk(clk), .label(cls_show), .an(D1_AN), .seg(D1_SEG));

    // ---------------- direction finding (GCC-PHAT) ----------------
    wire               dir_valid, dir_mode;
    wire [2:0]         dir_status;
    wire signed [15:0] dir_lag_q8;
    wire signed [11:0] dir_ang;
    wire [9:0]         dir_pk;
    gcc_dir #(.KMAX(12), .LAGX(96), .MAG_TH(539594)) u_dir (
        .clk(clk), .rst_n(rst_n),
        .fft_re(fft_re), .fft_im(fft_im), .fft_bin(fft_bin),
        .fft_valid(fft_valid), .fft_last(fft_last),
        .fft_frame((fft_frame >= 3'd3) ? 2'd0 : fft_frame[1:0]),   // classifier frames: ignored
        .int_mode(dir_int),
        .dir_valid(dir_valid), .dir_status(dir_status), .dir_lag_q8(dir_lag_q8),
        .dir_ang(dir_ang), .dir_pk(dir_pk), .dir_int(dir_mode), .busy()
    );

    // ---------------- UART report ----------------
    peak_reporter #(.LOG2N(12), .CLKS_PER_BIT(107)) u_rep (
        .clk(clk), .rst_n(rst_n),
        .peak_valid(peak_valid), .peak_bin(peak_bin),
        .peak_power(peak_power), .silent(silent),
        .dir_valid(dir_valid), .dir_status(dir_status), .dir_lag_q8(dir_lag_q8),
        .dir_ang(dir_ang), .dir_pk(dir_pk), .dir_int(dir_mode),
        .cls_valid(cls_valid), .cls_raw(cls_raw), .cls_disp(cls_disp), .cls_event(cls_event),
        .cls_d0(cls_d0), .cls_d1(cls_d1), .cls_d2(cls_d2), .cls_ewin(cls_ewin),
        .uart_txd(uart_txd)
    );

    // ---------------- LEDs ----------------
    reg frame_tgl, fft_err;
    always @(posedge clk) begin
        if (!rst_n) begin
            frame_tgl <= 1'b0; fft_err <= 1'b0;
        end else begin
            if (peak_valid)         frame_tgl <= ~frame_tgl;
            if (ev_unexp | ev_miss) fft_err   <= 1'b1;
        end
    end
    assign led = {locked, fft_err, overflow, frame_tgl, silent};
endmodule

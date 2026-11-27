`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sound_classifier_top  --  standalone on-FPGA sound classifier, Boolean Board
//
//   100 MHz -> clk_wiz_0 -> 12.288 MHz (one clock domain, same as the
//   note/direction design, so the two can be merged later)
//   inmp441_rx (both mics, 24-bit, 48 kHz) -> mic select (SW0)
//   -> sc_dsp: top 16 bits, 50%-overlap frames, Hann, FFT, 35 features,
//      nearest-class-mean classifier (model_params.vh), clap hold + vote
//   -> 7-segment display 1: CLAP / H2O / PAPr / UnKn / ----
//   -> LEDs, and UART 115200 8N1 text (fpga_classifier_monitor.py)
//
//   SW0     : 0 = mic on header pin 4 (sd_mic2), 1 = mic on pin 7 (sd_mic3)
//   btn_rst : reset
//   LED0 clap (lit 1 s per new clap)   LED1 water_flow   LED2 paper_crumble
//   LED3 unknown   LED4 blinks once per decision (0.256 s) = running;
//   LED4 steady on = error (framer overflow or FFT tlast error).
//   Display 0 is kept dark (the note design uses it).
// -----------------------------------------------------------------------------
module sound_classifier_top (
    input  wire       clk_100mhz,
    input  wire       btn_rst,
    input  wire [0:0] sw,
    output wire       i2s_sck,
    output wire       i2s_ws,
    input  wire       sd_mic2,
    input  wire       sd_mic3,
    output wire       uart_txd,
    output reg  [4:0] led,
    output wire [3:0] D0_AN,
    output wire [7:0] D0_SEG,
    output wire [3:0] D1_AN,
    output wire [7:0] D1_SEG
);
    // ---------------- clock + reset (as in mic_fft_board_top) ----------------
    wire clk, locked;
    clk_wiz_0 u_clk (.clk_in1(clk_100mhz), .clk_out1(clk), .locked(locked));

    reg [3:0] rst_sync = 4'h0;
    always @(posedge clk or posedge btn_rst or negedge locked) begin
        if (btn_rst || !locked) rst_sync <= 4'h0;
        else                    rst_sync <= {rst_sync[2:0], 1'b1};
    end
    wire rst_n = rst_sync[3];

    reg sw_m, sw_s;
    always @(posedge clk) begin sw_m <= sw[0]; sw_s <= sw_m; end

    // ---------------- microphones ----------------
    wire signed [23:0] s_a, s_b;
    wire               s_valid;
    inmp441_rx u_rx (
        .clk(clk), .rst_n(rst_n),
        .i2s_sck(i2s_sck), .i2s_ws(i2s_ws),
        .sd_a(sd_mic2), .sd_b(sd_mic3),
        .sample_a(s_a), .sample_b(s_b), .sample_valid(s_valid));
    wire signed [23:0] s24 = sw_s ? s_b : s_a;

    // ---------------- classifier ----------------
    wire               feat_valid, dec_valid, dec_event;
    wire [5:0]         feat_idx;
    wire signed [47:0] feat_val;
    wire [2:0]         dec_raw, dec_disp;
    wire [31:0]        dec_d0, dec_d1, dec_d2;
    wire [63:0]        dec_ewin;
    wire               framer_overflow, fft_error;

    sc_dsp u_dsp (
        .clk(clk), .rst_n(rst_n), .s_valid(s_valid), .s24(s24),
        .feat_valid(feat_valid), .feat_idx(feat_idx), .feat_val(feat_val),
        .dec_valid(dec_valid), .dec_raw(dec_raw), .dec_disp(dec_disp), .dec_event(dec_event),
        .dec_d0(dec_d0), .dec_d1(dec_d1), .dec_d2(dec_d2), .dec_ewin(dec_ewin),
        .framer_overflow(framer_overflow), .fft_error(fft_error),
        .dbg_log_valid(), .dbg_log_tag(), .dbg_log_val(),
        .dbg_stat_valid(), .dbg_zc(), .dbg_ef());

    // ---------------- display + UART ----------------
    reg [2:0] dec_disp_r;                 // label currently shown
    sc_seg7 u_seg (.clk(clk), .label(dec_disp_r), .an(D1_AN), .seg(D1_SEG));
    assign D0_AN  = 4'hF;                 // display 0 dark (active low)
    assign D0_SEG = 8'hFF;

    sc_uart_report #(.CLKS_PER_BIT(107)) u_rep (
        .clk(clk), .rst_n(rst_n),
        .feat_valid(feat_valid), .feat_idx(feat_idx), .feat_val(feat_val),
        .dec_valid(dec_valid), .dec_raw(dec_raw), .dec_disp(dec_disp), .dec_event(dec_event),
        .dec_d0(dec_d0), .dec_d1(dec_d1), .dec_d2(dec_d2), .dec_ewin(dec_ewin),
        .txd(uart_txd));

    // ---------------- LEDs ----------------
    reg [23:0] clap_timer;                // 12.288M clocks = 1 s
    reg        beat;
    always @(posedge clk) begin
        if (!rst_n) begin
            dec_disp_r <= 3'd7; clap_timer <= 0; beat <= 1'b0; led <= 5'b0;
        end else begin
            if (dec_valid) begin
                dec_disp_r <= dec_disp;
                beat       <= ~beat;
                if (dec_event) clap_timer <= 24'd12_288_000;
            end else if (clap_timer != 0) begin
                clap_timer <= clap_timer - 1'b1;
            end
            led[0] <= (clap_timer != 0);
            led[1] <= (dec_disp_r == 3'd1);
            led[2] <= (dec_disp_r == 3'd2);
            led[3] <= (dec_disp_r == 3'd3);
            led[4] <= (framer_overflow | fft_error) ? 1'b1 : beat;
        end
    end
endmodule

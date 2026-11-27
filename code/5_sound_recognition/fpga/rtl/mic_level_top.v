`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// mic_level_top  --  step 1 board test: is the INMP441 alive?
//
//   INMP441 --I2S--> inmp441_i2s_master_rx (100 MHz, SCK 3.072 MHz, 48 kHz)
//           --> peak |sample| over 0.1 s (4800 samples)
//           --> 5-LED bar graph, ~2 x 6 dB per LED
//
//   sw[3]   : 0 = mic on sd_mic2 (header pin 4), 1 = mic on sd_mic3 (pin 7)
//   sw[1:0] : sensitivity, each step lowers all LED thresholds by 12 dB
//   btn_rst : reset
//
//   LED meaning (sw[1:0] = 00):
//     led[i] on when peak >= 2^(15 + 2*i) of 2^23 full scale
//       led0 ~ -48 dBFS (quiet speech nearby) ... led4 ~ -24 dBFS (loud clap)
//   All five LEDs blinking together = every sample was exactly 0 for 0.1 s:
//     no data at all -> check wiring, power, L/R pin, SD pin, which switch.
//
//   uart_txd is held idle-high (UART audio streaming comes later).
// -----------------------------------------------------------------------------
module mic_level_top (
    input  wire       clk_100mhz,
    input  wire       btn_rst,
    input  wire [3:0] sw,
    output wire       i2s_sck,
    output wire       i2s_ws,
    input  wire       sd_mic2,
    input  wire       sd_mic3,
    output wire       uart_txd,
    output reg  [4:0] led
);
    // ---------------- reset / switch synchronisers ----------------
    reg [2:0] rst_sync = 3'b111;
    always @(posedge clk_100mhz) rst_sync <= {rst_sync[1:0], btn_rst};
    wire reset = rst_sync[2];

    reg [3:0] sw_meta = 0, sw_s = 0;
    always @(posedge clk_100mhz) begin
        sw_meta <= sw;
        sw_s    <= sw_meta;
    end

    // ---------------- microphone ----------------
    wire        mic_sd = sw_s[3] ? sd_mic3 : sd_mic2;
    wire [31:0] sample;
    wire        sample_valid;

    inmp441_i2s_master_rx #(
        .CLK_HZ(100_000_000),
        .SAMPLE_RATE(48_000)
    ) u_rx (
        .clk100(clk_100mhz), .reset(reset), .mic_sd(mic_sd),
        .mic_sck(i2s_sck), .mic_ws(i2s_ws),
        .sample_out(sample), .sample_valid(sample_valid));

    // ---------------- peak detector over 4800 samples ----------------
    wire signed [23:0] s24 = sample[23:0];
    wire        [23:0] mag = s24[23] ? (~s24 + 24'd1) : s24;   // |x|, -2^23 -> 2^23 (wraps to 0x800000, still large)

    reg [12:0] count;
    reg [23:0] peak_acc, peak;
    reg        any_nonzero_acc, any_nonzero;
    reg        new_peak;

    always @(posedge clk_100mhz) begin
        new_peak <= 1'b0;
        if (reset) begin
            count           <= 0;
            peak_acc        <= 0;
            peak            <= 0;
            any_nonzero_acc <= 0;
            any_nonzero     <= 1'b1;   // don't blink right after reset
        end else if (sample_valid) begin
            if (count == 13'd4799) begin
                count           <= 0;
                peak            <= (mag > peak_acc) ? mag : peak_acc;
                any_nonzero     <= any_nonzero_acc | (s24 != 0);
                peak_acc        <= 0;
                any_nonzero_acc <= 0;
                new_peak        <= 1'b1;
            end else begin
                count <= count + 1'b1;
                if (mag > peak_acc) peak_acc <= mag;
                if (s24 != 0)       any_nonzero_acc <= 1'b1;
            end
        end
    end

    // ---------------- bit position of the peak (floor log2) ----------------
    reg [4:0] msb;
    integer k;
    always @(*) begin
        msb = 0;
        for (k = 0; k < 24; k = k + 1)
            if (peak[k]) msb = k[4:0];
    end

    // thresholds: base = 15 - 2*sw[1:0]  (15, 13, 11, 9)
    wire [4:0] base = 5'd15 - {2'b00, sw_s[1:0], 1'b0};

    // ---------------- blink timer (~3 Hz) for "no data" ----------------
    reg [24:0] blink_cnt;
    always @(posedge clk_100mhz) blink_cnt <= reset ? 0 : blink_cnt + 1'b1;

    integer j;
    always @(posedge clk_100mhz) begin
        if (reset) begin
            led <= 5'b0;
        end else if (!any_nonzero) begin
            led <= {5{blink_cnt[24]}};
        end else begin
            for (j = 0; j < 5; j = j + 1)
                led[j] <= (peak != 0) && (msb >= base + 2*j);
        end
    end

    assign uart_txd = 1'b1;   // UART idle

    // sd_mic3 is only used through the switch mux above.
endmodule

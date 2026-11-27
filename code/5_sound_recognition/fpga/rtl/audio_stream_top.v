`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// audio_stream_top  --  step 2: stream raw INMP441 audio to the PC over UART.
//
//   INMP441 --I2S--> inmp441_i2s_master_rx (48 kHz, 24-bit)
//           --> sync_fifo (1024 samples, ~21 ms of slack)
//           --> packetiser --> uart_tx (2 Mbaud 8N1) --> USB-UART --> PC
//
//   Packet (387 bytes, one per SAMPLES_PER_PKT = 128 samples, 375 packets/s):
//     0xA5 0x5A seq  then 128 x {lo, mid, hi}   (24-bit signed, little endian)
//   seq increments by 1 per packet (mod 256) so the PC can detect drops.
//   Link load: 375 * 387 * 10 bits = 1.45 Mbit/s of 2 Mbit/s.
//
//   Same ports as mic_level_top, so it uses the same XDC.
//   sw[3]   : 0 = mic on sd_mic2 (header pin 4), 1 = mic on sd_mic3 (pin 7)
//   btn_rst : reset
//   led[0]  : heartbeat, toggles every 128 packets (~1.5 Hz) -> streaming
//   led[1]  : sticky FIFO overflow (samples lost on the FPGA side)
//   led[4:2]: coarse peak level over 0.1 s (~ -48, -36, -24 dBFS)
// -----------------------------------------------------------------------------
module audio_stream_top #(
    parameter integer CLKS_PER_BIT    = 50,    // 100 MHz / 2 Mbaud
    parameter integer SAMPLES_PER_PKT = 128
) (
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

    // ---------------- sample FIFO ----------------
    wire [23:0] fifo_dout;
    wire        fifo_empty, fifo_full, fifo_overflow;
    reg         fifo_pop;

    sync_fifo #(.WIDTH(24), .DEPTH_LOG2(10)) u_fifo (
        .clk(clk_100mhz), .reset(reset),
        .wr_en(sample_valid), .wr_data(sample[23:0]),
        .rd_en(fifo_pop), .rd_data(fifo_dout),
        .empty(fifo_empty), .full(fifo_full), .overflow(fifo_overflow));

    // ---------------- packetiser ----------------
    localparam [2:0] ST_H0 = 3'd0, ST_H1 = 3'd1, ST_SEQ = 3'd2,
                     ST_B0 = 3'd3, ST_B1 = 3'd4, ST_B2 = 3'd5;

    reg  [2:0] state;
    reg  [7:0] seq;
    reg  [7:0] smp_cnt;
    reg        tx_start;
    reg  [7:0] tx_data;
    wire       tx_busy;

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk_100mhz), .reset(reset),
        .start(tx_start), .data(tx_data),
        .tx(uart_txd), .busy(tx_busy));

    // A byte can be issued when the UART is idle and no start is in flight.
    wire can_send = !tx_busy && !tx_start;

    always @(posedge clk_100mhz) begin
        tx_start <= 1'b0;
        fifo_pop <= 1'b0;
        if (reset) begin
            state   <= ST_H0;
            seq     <= 0;
            smp_cnt <= 0;
            tx_data <= 8'h00;
        end else if (can_send && !fifo_pop) begin
            case (state)
                ST_H0:  begin tx_data <= 8'hA5; tx_start <= 1'b1; state <= ST_H1;  end
                ST_H1:  begin tx_data <= 8'h5A; tx_start <= 1'b1; state <= ST_SEQ; end
                ST_SEQ: begin tx_data <= seq;   tx_start <= 1'b1; state <= ST_B0;  end
                ST_B0:  if (!fifo_empty) begin
                            tx_data <= fifo_dout[7:0];   tx_start <= 1'b1; state <= ST_B1;
                        end
                ST_B1:  begin tx_data <= fifo_dout[15:8];  tx_start <= 1'b1; state <= ST_B2; end
                ST_B2:  begin
                            tx_data  <= fifo_dout[23:16];
                            tx_start <= 1'b1;
                            fifo_pop <= 1'b1;
                            if (smp_cnt == SAMPLES_PER_PKT - 1) begin
                                smp_cnt <= 0;
                                seq     <= seq + 1'b1;
                                state   <= ST_H0;
                            end else begin
                                smp_cnt <= smp_cnt + 1'b1;
                                state   <= ST_B0;
                            end
                        end
                default: state <= ST_H0;
            endcase
        end
    end

    // ---------------- coarse level meter (peak over 4800 samples) ----------------
    wire signed [23:0] s24 = sample[23:0];
    wire        [23:0] mag = s24[23] ? (~s24 + 24'd1) : s24;

    reg [12:0] lvl_cnt;
    reg [23:0] peak_acc, peak;
    always @(posedge clk_100mhz) begin
        if (reset) begin
            lvl_cnt  <= 0;
            peak_acc <= 0;
            peak     <= 0;
        end else if (sample_valid) begin
            if (lvl_cnt == 13'd4799) begin
                lvl_cnt  <= 0;
                peak     <= (mag > peak_acc) ? mag : peak_acc;
                peak_acc <= 0;
            end else begin
                lvl_cnt <= lvl_cnt + 1'b1;
                if (mag > peak_acc) peak_acc <= mag;
            end
        end
    end

    always @(posedge clk_100mhz) begin
        if (reset) begin
            led <= 5'b0;
        end else begin
            led[0] <= seq[7];
            led[1] <= fifo_overflow;
            led[2] <= |peak[23:15];   // >= 2^15  (~ -48 dBFS)
            led[3] <= |peak[23:17];   // >= 2^17  (~ -36 dBFS)
            led[4] <= |peak[23:19];   // >= 2^19  (~ -24 dBFS)
        end
    end
endmodule

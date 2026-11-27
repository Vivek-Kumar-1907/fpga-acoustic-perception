`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// inmp441_rx100_dual  --  the I2S receiver the classifier's training data was
//   recorded with (inmp441_i2s_master_rx, audio_stream_top), extended to two
//   SD lines (both mics L/R = GND, shared SCK/WS), plus a clock-domain crossing
//   that hands each sample pair to the 12.288 MHz design.
//
//   100 MHz domain: phase accumulator makes SCK = 64 * 48 kHz = 3.072 MHz
//   (half periods alternate 16/17 clocks) and WS = 48 kHz; on rising SCK the
//   left-channel bits 1..24 are shifted in (MSB one SCK after WS falls).
//   Measured on the board: this receiver gives a much quieter low-frequency
//   floor than the 12.288 MHz reader, matching the training recordings.
//
//   CDC: the pair is held in a register and a toggle flag is synchronised into
//   clk (12.288 MHz) with 3 flops; the data is stable for a whole sample period
//   (20.8 us) around the capture, so no further handshake is needed.
//   Outputs in the clk domain: sample_a/b and a 1-clk sample_valid pulse.
// -----------------------------------------------------------------------------
module inmp441_rx100_dual (
    input  wire               clk100,
    input  wire               rst100,       // active high, clk100 domain
    input  wire               clk,          // 12.288 MHz design clock
    input  wire               rst_n,        // clk domain
    output reg                i2s_sck,
    output reg                i2s_ws,
    input  wire               sd_a,         // mic2 (header pin 4)
    input  wire               sd_b,         // mic3 (header pin 7)
    output reg  signed [23:0] sample_a,
    output reg  signed [23:0] sample_b,
    output reg                sample_valid
);
    localparam [31:0] PHASE_INC = (64'd2 * 64'd64 * 64'd48000 * 64'd4294967296) / 64'd100000000;

    // ---------------- 100 MHz: I2S master ----------------
    reg  [31:0] phase;
    wire [32:0] phase_sum = {1'b0, phase} + {1'b0, PHASE_INC};
    (* ASYNC_REG = "TRUE" *) reg a_meta, a_sync, b_meta, b_sync;
    reg  [5:0]  bit_count;
    reg  [23:0] sh_a, sh_b;
    reg  [47:0] pair100;
    reg         tog100;

    always @(posedge clk100) begin
        if (rst100) begin
            phase <= 0; i2s_sck <= 1'b0; i2s_ws <= 1'b0; bit_count <= 0;
            sh_a <= 0; sh_b <= 0; pair100 <= 0; tog100 <= 1'b0;
            a_meta <= 1'b0; a_sync <= 1'b0; b_meta <= 1'b0; b_sync <= 1'b0;
        end else begin
            a_meta <= sd_a; a_sync <= a_meta;
            b_meta <= sd_b; b_sync <= b_meta;
            phase  <= phase_sum[31:0];
            if (phase_sum[32]) begin
                i2s_sck <= ~i2s_sck;
                if (!i2s_sck) begin
                    // rising SCK: left word, bits 1..24
                    if (!i2s_ws && bit_count >= 1 && bit_count <= 24) begin
                        sh_a <= {sh_a[22:0], a_sync};
                        sh_b <= {sh_b[22:0], b_sync};
                        if (bit_count == 24) begin
                            pair100 <= {sh_b[22:0], b_sync, sh_a[22:0], a_sync};
                            tog100  <= ~tog100;
                        end
                    end
                end else begin
                    // falling SCK: next slot, WS changes here
                    if (bit_count == 63) begin
                        bit_count <= 0;
                        i2s_ws    <= 1'b0;
                    end else begin
                        bit_count <= bit_count + 1'b1;
                        if (bit_count == 31) i2s_ws <= 1'b1;
                    end
                end
            end
        end
    end

    // ---------------- 12.288 MHz: receive the pair ----------------
    (* ASYNC_REG = "TRUE" *) reg t1, t2;
    reg t3;
    always @(posedge clk) begin
        t1 <= tog100;
        t2 <= t1;
        t3 <= t2;
        sample_valid <= 1'b0;
        if (!rst_n) begin
            sample_a <= 24'sd0; sample_b <= 24'sd0;
        end else if (t2 != t3) begin
            sample_a     <= pair100[23:0];
            sample_b     <= pair100[47:24];
            sample_valid <= 1'b1;
        end
    end
endmodule

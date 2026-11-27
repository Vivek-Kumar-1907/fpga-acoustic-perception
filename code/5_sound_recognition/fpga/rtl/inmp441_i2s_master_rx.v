`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// inmp441_i2s_master_rx
//   I2S master receiver for one INMP441 microphone (L/R pin tied LOW = left).
//   Generates SCK = 64 * SAMPLE_RATE (3.072 MHz at 48 kHz) and WS = SAMPLE_RATE
//   from a 100 MHz clock with a phase accumulator, captures the 24-bit signed
//   left-channel word, and outputs it sign-extended to 32 bits with a
//   one-cycle sample_valid pulse.
//
//   Note: SCK half-periods alternate between 16 and 17 clk100 cycles
//   (phase-accumulator jitter, ~10 ns); the average rate is exact.
//   The INMP441 needs ~2^18 SCK cycles (~85 ms) after power-up before its
//   output is valid, so ignore the first ~0.1 s of samples.
// -----------------------------------------------------------------------------
module inmp441_i2s_master_rx #(
    parameter integer CLK_HZ = 100_000_000,
    parameter integer SAMPLE_RATE = 48_000
) (
    input  wire        clk100,
    input  wire        reset,
    input  wire        mic_sd,

    output reg         mic_sck,
    output reg         mic_ws,
    output reg  [31:0] sample_out,
    output reg         sample_valid
);

    // I2S requires 64 SCK cycles per stereo frame.
    // The phase accumulator creates 2*SAMPLE_RATE*64 SCK edges per second.
    // (Fixed: the original formula omitted the *64, giving SCK = SAMPLE_RATE,
    //  i.e. 48 kHz SCK / 750 Hz WS, which puts the INMP441 into sleep mode.)
    localparam [31:0] PHASE_INC =
        (64'd2 * 64'd64 * SAMPLE_RATE * 64'd4294967296) / CLK_HZ;

    reg [31:0] phase;
    wire [32:0] phase_sum = {1'b0, phase} + {1'b0, PHASE_INC};

    // Synchronize the microphone data into the FPGA clock domain.
    reg sd_meta;
    reg sd_sync;

    reg [5:0] bit_count;
    reg [23:0] shift_reg;

    always @(posedge clk100) begin
        if (reset) begin
            phase        <= 0;
            mic_sck      <= 0;
            mic_ws       <= 0;
            bit_count    <= 0;
            shift_reg    <= 0;
            sample_out   <= 0;
            sample_valid <= 0;
            sd_meta      <= 0;
            sd_sync      <= 0;
        end else begin
            sd_meta      <= mic_sd;
            sd_sync      <= sd_meta;
            sample_valid <= 0;

            phase <= phase_sum[31:0];

            if (phase_sum[32]) begin
                mic_sck <= ~mic_sck;

                if (!mic_sck) begin
                    // Rising SCK edge: receive the left-channel word.
                    // I2S places the MSB one clock after WS changes.
                    if ((mic_ws == 1'b0) &&
                        (bit_count >= 1) &&
                        (bit_count <= 24)) begin

                        shift_reg <= {shift_reg[22:0], sd_sync};

                        if (bit_count == 24) begin
                            sample_out <= {
                                {8{shift_reg[22]}},
                                shift_reg[22:0],
                                sd_sync
                            };
                            sample_valid <= 1;
                        end
                    end
                end else begin
                    // Falling SCK edge: advance the slot and change WS safely.
                    if (bit_count == 63) begin
                        bit_count <= 0;
                        mic_ws    <= 0;
                    end else begin
                        bit_count <= bit_count + 1'b1;
                        if (bit_count == 31)
                            mic_ws <= 1;
                    end
                end
            end
        end
    end

endmodule

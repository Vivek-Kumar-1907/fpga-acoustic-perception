// -----------------------------------------------------------------------------
// power_peak
//   For each FFT output bin: p = re^2 + im^2   (no sqrt, like power_spectrum())
//   Tracks the strongest bin in MIN_BIN .. N/2-2 (same range as max_freq():
//   argmax over half[min_bin : N//2 - 1]). Strict '>' keeps the FIRST maximum,
//   matching np.argmax.
//
//   At the end of each frame it pulses peak_valid with:
//     peak_bin    bin index j
//     peak_power  re^2+im^2 at j (integer units of the unscaled FFT)
//     silent      1 if peak_power < SILENCE_THRESH
//
//   Integer scale vs the float golden model: the hardware works on samples
//   x_int = x_float * 32767, so power_int = power_float * 32767^2.
//   Golden silence_thresh = 100  ->  100 * 32767^2 = 107_367_628_900.
//
//   Always ready: accepts one bin per clock. 3-cycle pipeline.
//   Octave guard + interpolation + note lookup: see note_finder.v, which
//   stores the pow_* stream.
// -----------------------------------------------------------------------------
module power_peak #(
    parameter N              = 4096,
    parameter LOG2N          = 12,
    parameter W              = 29,                 // FFT output width per part
    parameter MIN_BIN        = 4,
    parameter [63:0] SILENCE_THRESH = 64'd107367628900
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire signed [W-1:0]  re,
    input  wire signed [W-1:0]  im,
    input  wire [LOG2N-1:0]     bin,
    input  wire                 valid,
    input  wire                 last,
    output reg                  peak_valid,
    output reg  [LOG2N-1:0]     peak_bin,
    output reg  [63:0]          peak_power,
    output reg                  silent,
    // every bin's power, one per clock (for note_finder's spectrum RAM)
    output wire                 pow_valid,
    output wire [LOG2N-1:0]     pow_bin,
    output wire [2*W:0]         pow_value
);
    localparam PW = 2*W + 1;   // width of re^2 + im^2

    // Stage A: squares
    reg              a_valid, a_last;
    reg [LOG2N-1:0]  a_bin;
    reg [2*W-1:0]    a_re2, a_im2;
    always @(posedge clk) begin
        if (!rst_n) begin
            a_valid <= 1'b0; a_last <= 1'b0;
        end else begin
            a_valid <= valid;
            a_last  <= valid & last;
            a_bin   <= bin;
            a_re2   <= re * re;
            a_im2   <= im * im;
        end
    end

    // Stage B: sum
    reg              b_valid, b_last;
    reg [LOG2N-1:0]  b_bin;
    reg [PW-1:0]     b_pow;
    always @(posedge clk) begin
        if (!rst_n) begin
            b_valid <= 1'b0; b_last <= 1'b0;
        end else begin
            b_valid <= a_valid;
            b_last  <= a_last;
            b_bin   <= a_bin;
            b_pow   <= a_re2 + a_im2;
        end
    end

    assign pow_valid = b_valid;
    assign pow_bin   = b_bin;
    assign pow_value = b_pow;

    // Stage C: running max over the search range
    wire in_range = (b_bin >= MIN_BIN) && (b_bin <= N/2 - 2);

    reg              have_max;
    reg [LOG2N-1:0]  max_bin;
    reg [PW-1:0]     max_pow;

    // value this cycle's bin would leave behind (needed when the last bin
    // and the update happen in the same cycle)
    wire             take    = b_valid && in_range && (!have_max || b_pow > max_pow);
    wire [LOG2N-1:0] nxt_bin = take ? b_bin : max_bin;
    wire [PW-1:0]    nxt_pow = take ? b_pow : max_pow;

    always @(posedge clk) begin
        if (!rst_n) begin
            have_max   <= 1'b0;
            max_bin    <= 0;
            max_pow    <= 0;
            peak_valid <= 1'b0;
            peak_bin   <= 0;
            peak_power <= 0;
            silent     <= 1'b1;
        end else begin
            peak_valid <= 1'b0;
            if (b_valid) begin
                if (b_last) begin
                    peak_valid <= 1'b1;
                    peak_bin   <= nxt_bin;
                    peak_power <= nxt_pow;
                    silent     <= (nxt_pow < SILENCE_THRESH);
                    have_max   <= 1'b0;          // start fresh next frame
                end else begin
                    have_max   <= have_max | take;
                    max_bin    <= nxt_bin;
                    max_pow    <= nxt_pow;
                end
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// inmp441_rx
//   I2S master for INMP441 microphones that share SCK/WS (both L/R = GND, so
//   both talk in the LEFT slot, WS low) and have separate SD lines.
//
//   clk must be 12.288 MHz (from clk_wiz_0):
//     SCK = clk/4  = 3.072 MHz      (64 SCK per WS period)
//     WS  = clk/256 = 48.000 kHz    (= fs in fft_golden.py)
//
//   Counter cnt[7:0] runs over one WS period:
//     cnt[1:0] : phase inside one SCK period (SCK pin high for 2 clk, low for 2)
//     cnt[7:2] : SCK slot 0..63;  WS = cnt[7]  (slots 0-31 left, 32-63 right)
//
//   I2S left frame: WS falls at the start of slot 0 (on an SCK falling edge),
//   slot 0 carries nothing for us, slots 1..24 carry the 24-bit sample MSB
//   first, slots 25..31 are tri-stated by the mic.
//
//   The mic changes SD after each SCK falling edge. We capture SD into an IOB
//   flip-flop one clk (81 ns) after the SCK rising edge, i.e. ~2 clk after the
//   data changed and ~1 clk before the next falling edge: plenty of margin at
//   3.072 MHz.
//
//   Output: one 24-bit sample per mic, sample_valid pulses once per 48 kHz.
// -----------------------------------------------------------------------------
module inmp441_rx (
    input  wire               clk,          // 12.288 MHz
    input  wire               rst_n,
    // pins
    output wire               i2s_sck,
    output wire               i2s_ws,
    input  wire               sd_a,          // mic2 (header pin 4)
    input  wire               sd_b,          // mic3 (header pin 7)
    // samples
    output reg  signed [23:0] sample_a,
    output reg  signed [23:0] sample_b,
    output reg                sample_valid   // 1-clk pulse, 48 kHz
);
    reg [7:0] cnt;
    always @(posedge clk) begin
        if (!rst_n) cnt <= 8'd0;
        else        cnt <= cnt + 8'd1;
    end

    // Registered outputs (packed into the IOBs) so SCK and WS leave the FPGA
    // on the same clk edge -> WS changes exactly on an SCK falling edge.
    (* IOB = "TRUE" *) reg sck_r = 1'b0;
    (* IOB = "TRUE" *) reg ws_r  = 1'b0;
    always @(posedge clk) begin
        sck_r <= cnt[1];
        ws_r  <= cnt[7];
    end
    assign i2s_sck = sck_r;
    assign i2s_ws  = ws_r;

    // SD input flip-flops (in the IOBs). Free-running; only the value captured
    // on the right phase is used.
    (* IOB = "TRUE" *) reg sd_a_q = 1'b0;
    (* IOB = "TRUE" *) reg sd_b_q = 1'b0;
    always @(posedge clk) begin
        sd_a_q <= sd_a;
        sd_b_q <= sd_b;
    end

    // When cnt[1:0] == 0, sd_*_q holds SD as it was right after the SCK rising
    // edge of the PREVIOUS slot.
    wire       use_bit = (cnt[1:0] == 2'd0);
    wire [5:0] slot    = cnt[7:2] - 6'd1;          // slot the bit belongs to
    wire       in_word = (slot >= 6'd1) && (slot <= 6'd24);

    reg [22:0] sh_a, sh_b;
    always @(posedge clk) begin
        if (!rst_n) begin
            sh_a         <= 23'd0;
            sh_b         <= 23'd0;
            sample_a     <= 24'sd0;
            sample_b     <= 24'sd0;
            sample_valid <= 1'b0;
        end else begin
            sample_valid <= 1'b0;
            if (use_bit && in_word) begin
                sh_a <= {sh_a[21:0], sd_a_q};
                sh_b <= {sh_b[21:0], sd_b_q};
                if (slot == 6'd24) begin               // LSB just arrived
                    sample_a     <= {sh_a, sd_a_q};
                    sample_b     <= {sh_b, sd_b_q};
                    sample_valid <= 1'b1;
                end
            end
        end
    end
endmodule

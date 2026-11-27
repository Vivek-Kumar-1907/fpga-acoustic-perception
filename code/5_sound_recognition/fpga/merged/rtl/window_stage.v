// -----------------------------------------------------------------------------
// window_stage
//   Multiplies each incoming 16-bit sample by a Q15 Hann coefficient and
//   arithmetic-shifts right by 15 (floor), exactly like window_fixed() in
//   fft_golden.py:   y = (x * round(WINDOW*32767)) >> 15
//
//   s_trect = 1 (sideband, per sample): use the coefficient on s_tcoef instead
//   of the Hann ROM:  y = (x * s_tcoef) >> 15. dual_framer sends 32767
//   (rectangular) or a 2400-point Hann taper for the direction frames.
//   Tie s_trect to 0 for the plain note path.
//
//   AXI-Stream in / out. Generates tlast on sample N-1 of every frame.
//   2-cycle latency. Whole pipeline stalls together when the output is
//   valid but not accepted (ce = out_ready | ~out_valid).
// -----------------------------------------------------------------------------
module window_stage #(
    parameter N         = 4096,
    parameter LOG2N     = 12,
    parameter INIT_FILE = "hann_q15.mem"
)(
    input  wire               clk,
    input  wire               rst_n,
    // input stream (mic reader)
    input  wire signed [15:0] s_tdata,
    input  wire               s_tvalid,
    input  wire               s_trect,
    input  wire        [15:0] s_tcoef,
    output wire               s_tready,
    // output stream (to FFT)
    output wire signed [15:0] m_tdata,
    output wire               m_tvalid,
    output wire               m_tlast,
    input  wire               m_tready
);
    // Window ROM (inferred as BRAM, 4096 x 16)
    reg [15:0] rom [0:N-1];
    initial $readmemh(INIT_FILE, rom);

    wire ce = m_tready | ~m_tvalid;
    assign s_tready = ce;

    wire accept = s_tvalid & ce;

    reg [LOG2N-1:0] idx;
    always @(posedge clk) begin
        if (!rst_n)       idx <= 0;
        else if (accept)  idx <= idx + 1'b1;       // wraps at N
    end

    // Stage 0: register sample, read ROM at the same index
    reg               s0_valid, s0_last, s0_rect;
    reg        [15:0] s0_c;
    reg signed [15:0] s0_x;
    reg        [15:0] s0_w;
    always @(posedge clk) begin
        if (!rst_n) begin
            s0_valid <= 1'b0;
            s0_last  <= 1'b0;
        end else if (ce) begin
            s0_valid <= s_tvalid;
            s0_last  <= (idx == N-1);
            s0_x     <= s_tdata;
            s0_rect  <= s_trect;
            s0_c     <= s_tcoef;
            s0_w     <= rom[idx];          // plain BRAM read; rect mux is after it
        end
    end

    // Stage 1: multiply (DSP48). Window is <= 32767 so it is a valid
    // positive signed 16-bit number.
    reg               s1_valid, s1_last;
    reg signed [31:0] s1_prod;
    always @(posedge clk) begin
        if (!rst_n) begin
            s1_valid <= 1'b0;
            s1_last  <= 1'b0;
        end else if (ce) begin
            s1_valid <= s0_valid;
            s1_last  <= s0_last;
            s1_prod  <= s0_x * $signed(s0_rect ? s0_c : s0_w);    // coefs <= 32767
        end
    end

    wire signed [31:0] shifted = s1_prod >>> 15;   // floor, same as Python >>
    assign m_tdata  = shifted[15:0];
    assign m_tvalid = s1_valid;
    assign m_tlast  = s1_last & s1_valid;
endmodule

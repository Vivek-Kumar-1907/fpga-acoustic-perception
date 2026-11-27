// -----------------------------------------------------------------------------
// dual_framer  --  lets ONE FFT serve the note branch and direction finding
//
//   Both mics are sampled on the same WS edge (same clock), so their samples
//   are written side by side into a ping-pong buffer (2 x 4096 x 32 bit, BRAM).
//   When a 4096-sample frame is complete, the full bank is sent to the shared
//   window + FFT as THREE frames, back to back:
//
//     pass 0  note frame : the mic chosen by note_sel (SW0), Hann window
//     pass 1  dir frame  : mic2, samples s .. s+2399 only, zeros elsewhere,
//                          window coefficient on m_tcoef (m_trect = 1):
//                            dir_int = 1 : 32767 (rectangular, like the Python)
//                            dir_int = 0 : 2400-point Hann taper (dir_hseg.mem),
//                                          so steady notes do not leave a sharp
//                                          edge at the same place in both mics
//     pass 2  dir frame  : mic3, same segment, same window
//
//   s = the 2400-sample (+-25 ms) segment centred on the loudest sample of
//   the frame (first maximum of max(|mic2|, |mic3|)), shifted so it stays
//   inside the frame: s = clamp(c - 1200, 0, 4096 - 2400). This is the
//   window real_audio_test._v2.py cuts around each clap before GCC-PHAT.
//
//   CLASSIFIER (added for the sound classifier, sc_core):
//     pass 3  overlap frame : second half of the PREVIOUS bank + first half of
//                             this bank, Hann window
//     pass 4  bank frame    : this bank, Hann window
//     Both use the note mic (note_sel) with NO gain: the top 16 bits of the
//     24-bit sample (s_ca / s_cb), stored in a second buffer. Passes 3 and 4
//     give the classifier one 4096-sample frame every 2048 samples (50%
//     overlap). The previous bank is the one now being refilled from index 0;
//     its upper half is read long before the writes get there (2048 samples
//     = 524k clocks vs ~60k clocks for all five passes).
//   Passes 0-2 are unchanged.
//
//   Sending takes 3 clocks per sample -> ~37k clocks (3 ms) per frame period
//   of 85 ms. overflow goes high (sticky) if a bank completes while the
//   previous one is still being sent (should never happen).
//   Bit-exact with framer_segment() / seg_frame() in python/gcc_hw_model.py.
// -----------------------------------------------------------------------------
module dual_framer #(
    parameter N         = 4096,
    parameter LOG2N     = 12,
    parameter SEG       = 2400,
    parameter HSEG_FILE = "dir_hseg.mem"
)(
    input  wire               clk,
    input  wire               rst_n,
    // one sample pair per 48 kHz tick
    input  wire               s_valid,
    input  wire signed [15:0] s_a,          // mic2
    input  wire signed [15:0] s_b,          // mic3
    input  wire signed [15:0] s_ca,         // mic2, top 16 bits, no gain (classifier)
    input  wire signed [15:0] s_cb,         // mic3, top 16 bits, no gain (classifier)
    input  wire               note_sel,     // 0 = mic2, 1 = mic3 for the note frame
    input  wire               dir_int,      // 1 = rectangular direction window (SW6)
    // to window_stage
    output reg  signed [15:0] m_tdata,
    output reg                m_trect,
    output reg         [15:0] m_tcoef,      // window coefficient when m_trect = 1
    output reg                m_tvalid,
    output reg         [2:0]  m_tpass,      // 0 note, 1/2 direction, 3/4 classifier
    input  wire               m_tready,
    // status
    output reg  [LOG2N-1:0]   seg_start,    // s of the last frame (debug)
    output reg                overflow
);
    // ---------------- ping-pong buffer ----------------
    reg  [31:0]      mem [0:2*N-1];          // {mic3, mic2}
    reg              wbank;
    reg  [LOG2N-1:0] widx;
    reg              rbank;
    reg  [LOG2N-1:0] ridx;
    reg  [31:0]      rdata;

    always @(posedge clk) begin
        if (s_valid) mem[{wbank, widx}] <= {s_b, s_a};
        rdata <= mem[{rbank, ridx}];
    end


    // ---------------- loudest sample of the frame being written --------
    wire [16:0] mag_a = s_a[15] ? -{s_a[15], s_a} : {1'b0, s_a};   // |x|, 0..32768
    wire [16:0] mag_b = s_b[15] ? -{s_b[15], s_b} : {1'b0, s_b};
    wire [16:0] mag   = (mag_a >= mag_b) ? mag_a : mag_b;
    reg  [16:0] best;
    reg  [LOG2N-1:0] best_idx;
    wire        first   = (widx == 0);
    wire        better  = first || (mag > best);          // strict: first maximum
    wire [LOG2N-1:0] c_idx = better ? widx : best_idx;   // includes this sample

    // segment start: clamp(c - SEG/2, 0, N - SEG)
    wire signed [LOG2N+1:0] c_m = $signed({2'b00, c_idx}) - SEG/2;
    wire [LOG2N-1:0] s_new = (c_m < 0)       ? {LOG2N{1'b0}} :
                             (c_m > N - SEG) ? N - SEG :
                                               c_m[LOG2N-1:0];

    // ---------------- reader ----------------
    localparam R_IDLE = 2'd0, R_ISSUE = 2'd1, R_LOAD = 2'd2, R_SEND = 2'd3;
    reg [1:0] rst_st;
    reg [2:0] pass;
    reg       sel_l, int_l;
    reg       start;                          // a bank just completed
    reg [LOG2N-1:0] seg_s;                     // segment of the bank being read

    wire in_seg = (ridx >= seg_s) && (ridx < seg_s + SEG);

    // classifier buffer: same layout, ungained samples
    reg  [31:0]      cmem [0:2*N-1];         // {mic3, mic2}
    reg  [31:0]      crdata;
    wire             c_bank = (pass == 3'd3 && !ridx[LOG2N-1]) ? ~rbank : rbank;
    wire [LOG2N-1:0] c_idx2 = (pass == 3'd3) ? {~ridx[LOG2N-1], ridx[LOG2N-2:0]} : ridx;
    integer ci;
    initial for (ci = 0; ci < 2*N; ci = ci + 1) cmem[ci] = 32'd0;
    always @(posedge clk) begin
        if (s_valid) cmem[{wbank, widx}] <= {s_cb, s_ca};
        crdata <= cmem[{c_bank, c_idx2}];
    end

    // Hann taper ROM (2400 x 16, BRAM), read in step with the sample buffer
    reg  [15:0] hseg [0:SEG-1];
    initial $readmemh(HSEG_FILE, hseg);
    wire [LOG2N-1:0] h_idx = in_seg ? (ridx - seg_s) : {LOG2N{1'b0}};
    reg  [15:0] hq;
    always @(posedge clk) hq <= hseg[h_idx];

    always @(posedge clk) begin
        if (!rst_n) begin
            wbank <= 1'b0; widx <= 0; best <= 0; best_idx <= 0;
            rbank <= 1'b0; ridx <= 0; pass <= 0; rst_st <= R_IDLE;
            m_tvalid <= 1'b0; m_trect <= 1'b0; m_tdata <= 0; m_tcoef <= 0; m_tpass <= 3'd0;
            start <= 1'b0; overflow <= 1'b0; seg_start <= 0; seg_s <= 0;
            sel_l <= 1'b0; int_l <= 1'b0;
        end else begin
            start <= 1'b0;

            // ---- write side ----
            if (s_valid) begin
                best     <= better ? mag : best;
                best_idx <= c_idx;
                widx     <= widx + 1'b1;
                if (widx == N - 1) begin              // frame complete
                    wbank     <= ~wbank;
                    seg_start <= s_new;
                    if (rst_st != R_IDLE) overflow <= 1'b1;
                    else begin
                        start <= 1'b1;
                        rbank <= wbank;
                        seg_s <= s_new;
                    end
                end
            end

            // ---- read side ----
            case (rst_st)
            R_IDLE: if (start) begin
                pass   <= 3'd0;
                ridx   <= 0;
                sel_l  <= note_sel;
                int_l  <= dir_int;
                rst_st <= R_ISSUE;
            end
            R_ISSUE: rst_st <= R_LOAD;                // address {rbank, ridx} held
            R_LOAD: begin                              // rdata = mem[...], hq = hseg[...]
                m_tpass <= pass;
                case (pass)
                    3'd0: begin
                        m_tdata <= sel_l ? rdata[31:16] : rdata[15:0];
                        m_trect <= 1'b0;
                        m_tcoef <= 16'd0;
                    end
                    3'd1: begin
                        m_tdata <= in_seg ? rdata[15:0]  : 16'sd0;
                        m_trect <= 1'b1;
                        m_tcoef <= !in_seg ? 16'd0 : int_l ? 16'd32767 : hq;
                    end
                    3'd3, 3'd4: begin                  // classifier: Hann, no gain
                        m_tdata <= sel_l ? crdata[31:16] : crdata[15:0];
                        m_trect <= 1'b0;
                        m_tcoef <= 16'd0;
                    end
                    default: begin
                        m_tdata <= in_seg ? rdata[31:16] : 16'sd0;
                        m_trect <= 1'b1;
                        m_tcoef <= !in_seg ? 16'd0 : int_l ? 16'd32767 : hq;
                    end
                endcase
                m_tvalid <= 1'b1;
                rst_st   <= R_SEND;
            end
            R_SEND: if (m_tready) begin
                m_tvalid <= 1'b0;
                ridx     <= ridx + 1'b1;
                if (ridx == N - 1) begin
                    if (pass == 3'd4) rst_st <= R_IDLE;
                    else begin
                        pass   <= pass + 1'b1;
                        rst_st <= R_ISSUE;
                    end
                end else
                    rst_st <= R_ISSUE;
            end
            endcase
        end
    end
endmodule

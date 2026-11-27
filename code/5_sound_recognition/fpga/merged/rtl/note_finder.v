// -----------------------------------------------------------------------------
// note_finder
//   Hardware version of the rest of max_freq() in fft_golden.py:
//     octave check  ->  parabolic interpolation (log2 domain)  ->  note lookup
//   Bit-exact against python/note_hw_model.py (hw_note()).
//
//   1. Spectrum RAM: stores re^2+im^2 for bins 0..N/2-1 as power_peak streams
//      them out (pow_* ports). 2048 x 59 bit -> Block RAM.
//   2. On peak_valid (end of frame, peak_bin = raw argmax j):
//      silent            -> note_ok = 0
//      octave check      -> while (j>>1)-2 >= MIN_BIN:
//                             read P[c-3..c+3], c = j>>1
//                             k = first argmax of P[c-2..c+2]
//                             if P[k] >= both neighbours and R*P[k] > P[j]: j = k
//                             else stop
//                           R = 10/20/50/100 for sub_sel 0..3
//                           (sub_ratio 0.1/0.05/0.02/0.01; 0 = golden)
//      interpolation     -> read P[j-1], P[j], P[j+1]; L = log2 in Q16 via
//                           leading-one + 1024-entry LUT (log2_lut.mem)
//                           if P[j] >= both and den = 2Lc-Ln-Lp > 0:
//                             pos = (2j-1)*2048 + floor(4096*(Lc-Lp)/den)
//                           else pos = j*4096          (pos = bin index, Q12)
//      note lookup       -> midi = largest m with BOUND[m] <= pos
//                           (note_bounds.mem, m = 24..127, = round(midi) in Python)
//      name / octave     -> midi = 12*(oct+1) + idx   (idx 0 = C ... 11 = B)
//   3. Pulses note_valid with the result. Takes a few hundred clocks, far
//      less than the 85 ms until the next frame writes the RAM again.
// -----------------------------------------------------------------------------
module note_finder #(
    parameter N          = 4096,
    parameter LOG2N      = 12,
    parameter PW         = 59,                // power width (2*29+1)
    parameter MIN_BIN    = 4,
    parameter MIDI_LO    = 24,
    parameter NB         = 104,               // MIDI 24..127
    parameter LUT_FILE   = "log2_lut.mem",
    parameter BOUND_FILE = "note_bounds.mem"
)(
    input  wire              clk,
    input  wire              rst_n,
    // power stream from power_peak
    input  wire              pow_valid,
    input  wire [LOG2N-1:0]  pow_bin,
    input  wire [PW-1:0]     pow_value,
    // frame result from power_peak
    input  wire              peak_valid,
    input  wire [LOG2N-1:0]  peak_bin,
    input  wire [63:0]       peak_power,
    input  wire              silent,
    // octave-check strength (SW5:SW4)
    input  wire [1:0]        sub_sel,
    // result
    output reg               note_valid,     // 1-clk pulse per frame
    output reg               note_ok,        // 0 = silence / no note
    output reg  [6:0]        note_midi,
    output reg  [3:0]        note_idx,       // 0=C 1=C# 2=D ... 11=B
    output reg  [3:0]        note_oct,       // octave number (A4 -> 4)
    output reg  [LOG2N-1:0]  note_bin,       // bin after the octave check
    output reg  [23:0]       note_pos        // interpolated position, Q12 bins
);
    localparam HB = LOG2N - 1;               // half-spectrum address width

    // ---------------- spectrum RAM ----------------
    reg  [PW-1:0] pmem [0:N/2-1];
    wire [HB-1:0] ra;
    reg  [PW-1:0] rd;
    always @(posedge clk) begin
        if (pow_valid && !pow_bin[LOG2N-1])  // bins 0 .. N/2-1
            pmem[pow_bin[HB-1:0]] <= pow_value;
        rd <= pmem[ra];
    end

    // ---------------- ROMs ----------------
    reg [15:0] lut [0:1023];
    reg [23:0] bnd [0:NB-1];
    initial begin
        $readmemh(LUT_FILE,   lut);
        $readmemh(BOUND_FILE, bnd);
    end

    // ---------------- state ----------------
    localparam S_IDLE  = 4'd0,  S_GCHK = 4'd1, S_FETCH = 4'd2, S_GUARD = 4'd3,
               S_LOG   = 4'd4,  S_CALC = 4'd5, S_DIV   = 4'd6, S_SRCH  = 4'd7,
               S_MOD   = 4'd8,  S_DONE = 4'd9, S_CALC2 = 4'd10;
    reg [3:0] st, st_after;                  // st_after: where FETCH goes next

    reg [HB-1:0]  j;
    reg [PW-1:0]  pj;
    reg [6:0]     ratio;
    reg [PW-1:0]  win [0:6];

    // ---------------- fetch: win[i] <= P[base+i], i = 0..fn-1 -----------
    reg [HB-1:0]  f_base;
    reg [2:0]     f_n, f_cnt, c_idx;
    reg           c_vld;
    assign ra = f_base + f_cnt;

    // ---------------- octave check (combinational on win[]) --------------
    wire [HB-1:0] c = j >> 1;
    reg  [2:0]    ki;
    integer       t;
    always @* begin
        ki = 3'd1;
        for (t = 2; t <= 5; t = t + 1)
            if (win[t] > win[ki]) ki = t[2:0];
    end
    wire [PW-1:0]  pk      = win[ki];
    wire           k_lmax  = (pk >= win[ki - 3'd1]) && (pk >= win[ki + 3'd1]);
    wire [PW+6:0]  pk_x_r  = pk * ratio;
    wire           k_take  = k_lmax && (pk_x_r > {7'd0, pj});
    wire [HB-1:0]  k_bin   = c - 3 + ki;

    // ---------------- log2 in Q16 (one value per clock) ----------------
    reg  [1:0]     l_cnt;
    wire [PW-1:0]  l_in = win[l_cnt];
    reg  [5:0]     l_e;
    integer        b;
    always @* begin
        l_e = 6'd0;
        for (b = 0; b < PW; b = b + 1)
            if (l_in[b]) l_e = b[5:0];
    end
    wire [63:0]    l_norm = {{(64-PW){1'b0}}, l_in} << (6'd63 - l_e);
    wire [21:0]    l_val  = {l_e, lut[l_norm[62:53]]};
    reg  [21:0]    Lp, Lc, Ln;

    // ---------------- divider: q = floor(4096*num/den), 13 bits -----------
    reg  [25:0]    dv_r, dv_d;
    reg  [12:0]    dv_q;
    reg  [3:0]     dv_b;
    wire signed [24:0] den = $signed({2'b0, Lc, 1'b0}) - $signed({3'b0, Ln}) - $signed({3'b0, Lp});
    wire           lmax_j  = (win[1] >= win[0]) && (win[1] >= win[2]);

    // ---------------- note search / name ----------------
    reg  [6:0]     s_idx;
    reg  [6:0]     midi, m_rem;
    reg  [3:0]     m_oct;

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE; note_valid <= 1'b0; note_ok <= 1'b0;
            note_midi <= 0; note_idx <= 0; note_oct <= 0; note_bin <= 0; note_pos <= 0;
            c_vld <= 1'b0; f_cnt <= 0; f_n <= 0; f_base <= 0;
        end else begin
            note_valid <= 1'b0;
            case (st)
            // ------------------------------------------------------------
            S_IDLE: if (peak_valid) begin
                j     <= peak_bin[HB-1:0];
                pj    <= peak_power[PW-1:0];
                ratio <= (sub_sel == 2'd0) ? 7'd10 :
                         (sub_sel == 2'd1) ? 7'd20 :
                         (sub_sel == 2'd2) ? 7'd50 : 7'd100;
                if (silent) begin
                    note_ok   <= 1'b0;
                    note_midi <= 0;
                    note_bin  <= peak_bin;
                    note_pos  <= 0;
                    st        <= S_DONE;
                end else
                    st <= S_GCHK;
            end
            // ------------------------------------------------------------
            S_GCHK: begin                     // another octave step possible?
                f_cnt <= 0; c_vld <= 1'b0;
                if (c >= MIN_BIN + 2) begin
                    f_base <= c - 3; f_n <= 3'd7; st_after <= S_GUARD;
                end else begin
                    f_base <= j - 1; f_n <= 3'd3; st_after <= S_LOG;
                end
                l_cnt <= 0;
                st    <= S_FETCH;
            end
            // ------------------------------------------------------------
            S_FETCH: begin
                if (f_cnt < f_n) f_cnt <= f_cnt + 1'b1;
                c_vld <= (f_cnt < f_n);
                c_idx <= f_cnt;
                if (c_vld) begin
                    win[c_idx] <= rd;
                    if (c_idx == f_n - 1'b1) st <= st_after;
                end
            end
            // ------------------------------------------------------------
            S_GUARD: begin                    // win[0..6] = P[c-3 .. c+3]
                if (k_take) begin
                    j  <= k_bin;
                    pj <= pk;
                    st <= S_GCHK;
                end else begin
                    f_base <= j - 1; f_n <= 3'd3; f_cnt <= 0; c_vld <= 1'b0;
                    st_after <= S_LOG; l_cnt <= 0;
                    st <= S_FETCH;
                end
            end
            // ------------------------------------------------------------
            S_LOG: begin                      // win[0..2] = P[j-1], P[j], P[j+1]
                case (l_cnt)
                    2'd0: Lp <= l_val;
                    2'd1: Lc <= l_val;
                    default: Ln <= l_val;
                endcase
                if (l_cnt == 2'd2) st <= S_CALC;
                else               l_cnt <= l_cnt + 1'b1;
            end
            // ------------------------------------------------------------
            S_CALC: begin
                note_bin <= {1'b0, j};
                if (lmax_j && den > 0) begin
                    dv_r <= {4'd0, Lc - Lp};
                    dv_d <= {1'b0, den};
                    dv_q <= 0;
                    dv_b <= 4'd12;
                    st   <= S_DIV;
                end else begin
                    note_pos <= {1'b0, j, 12'd0};
                    s_idx    <= NB - 1;
                    st       <= S_SRCH;
                end
            end
            // ------------------------------------------------------------
            S_DIV: begin
                if (dv_r >= dv_d) begin
                    dv_q[dv_b] <= 1'b1;
                    dv_r       <= (dv_r - dv_d) << 1;
                end else
                    dv_r       <= dv_r << 1;
                if (dv_b == 0) st <= S_CALC2;
                else           dv_b <= dv_b - 1'b1;
            end
            // ------------------------------------------------------------
            S_CALC2: begin
                note_pos <= ({1'b0, j, 1'b0} - 24'd1) * 24'd2048 + dv_q;
                s_idx    <= NB - 1;
                st       <= S_SRCH;
            end
            // ------------------------------------------------------------
            S_SRCH: begin                     // largest m with BOUND[m] <= pos
                if (bnd[s_idx] <= note_pos) begin
                    midi  <= MIDI_LO + s_idx;
                    m_rem <= MIDI_LO + s_idx;
                    m_oct <= 4'd0;
                    st    <= S_MOD;
                end else if (s_idx == 0) begin
                    note_ok   <= 1'b0;        // below the table: no note
                    note_midi <= 0;
                    st        <= S_DONE;
                end else
                    s_idx <= s_idx - 1'b1;
            end
            // ------------------------------------------------------------
            S_MOD: begin                      // midi = 12*m_oct + m_rem
                if (m_rem >= 7'd12) begin
                    m_rem <= m_rem - 7'd12;
                    m_oct <= m_oct + 1'b1;
                end else begin
                    note_ok   <= 1'b1;
                    note_midi <= midi;
                    note_idx  <= m_rem[3:0];
                    note_oct  <= m_oct - 1'b1;  // MIDI octave -1 convention
                    st        <= S_DONE;
                end
            end
            // ------------------------------------------------------------
            S_DONE: begin
                note_valid <= 1'b1;
                st         <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

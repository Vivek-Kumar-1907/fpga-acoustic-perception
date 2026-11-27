// -----------------------------------------------------------------------------
// gcc_dir  --  GCC-PHAT direction finding on the shared FFT (paper task P4)
//   Bit-exact against hw_dir() in python/gcc_hw_model.py.
//
//   Input: the FFT output stream while it carries the two direction frames
//   (fft_frame 1 = mic2, 2 = mic3; see dual_framer.v).
//
//   1. CORDIC (vectoring, 16 steps, no multipliers) turns every bin into a
//      phase (16-bit turns, 65536 = 360 deg) and a magnitude (x K = 1.6468).
//      Per bin 0..2047 and per mic: the phase and lg8 = 8*log2(magnitude)
//      (8*e + 3 mantissa bits) go to RAMs.
//      Loudness gate: some bin 4..2046 must have magnitude >= MAG_TH in BOTH
//      frames (same level as the note silence threshold), else no output.
//   2. Masked PHAT (sub mode): only bins whose weaker mic is within 40 dB of
//      the strongest such bin count:  min(lg0, lg1) >= max_f min(lg0, lg1) - 53.
//      A note or tone has energy in a few bins only; giving the other ~2000
//      noise-only bins the same weight (plain PHAT) buries it. int mode
//      (SW6 = 1) uses every bin, like the Python.
//   3. PHAT: G = B*conj(A) normalised to |G| = 1 is just a phase difference,
//      dphi_f = ph3[f] - ph2[f]. The inverse transform is evaluated directly
//      at the lags we need (instead of a second, inverse FFT):
//        R[k] = sum_{f in mask} cos(dphi_f + 2*pi*f*k/4096),  k = -LAGX..LAGX
//      cos from a 1024-entry Q14 table, one bin per clock:
//      193 lags x ~2050 clocks = ~396k clocks = 32 ms at 12.288 MHz.
//   4. kin = first max of |R| in |k| <= KMAX (as the Python).
//      yo  = max |R| outside +-KMAX; y2 = best OTHER local max of |R| in range.
//      pk  = 1000 * |R(kin)| / (16383 * nb)  (PHAT peak height, 0..1000),
//            nb = number of bins used.
//   5. sub mode: parabolic interpolation through |R| at kin-1, kin, kin+1
//      (1/256 sample). int mode: whole-sample lag.
//   6. angle = asin(c * lag / (fs * d)) from a table indexed by the lag in
//      1/16 sample (dir_angle.mem, d = 8 cm).
//   Status (dir_status), sub mode, first match wins:
//      4 FEW : nb < MIN_NB strong bins
//      5 LOW : pk < PK_MIN (the two mics are hardly correlated)
//      1 OUT : SHARP_DEN*yo > SHARP_NUM*y0 (something outside the physical
//              range is > 1.25x stronger)
//      3 AMB : SHARP_DEN*y0 < SHARP_NUM*y2 (a second in-range peak >= 0.8x)
//      2 INV : lag longer than d*fs/c allows
//      0 OK
//   int mode: only INV / OK (exactly the Python).
//   Sign convention (same as the Python, cross = B*conj(A), A = mic2):
//   positive lag = mic3 hears the sound later = source on the mic2 side.
// -----------------------------------------------------------------------------
module gcc_dir #(
    parameter N         = 4096,
    parameter LOG2N     = 12,
    parameter W         = 29,                // FFT output width
    parameter KMAX      = 12,                // ceil(d*fs/c), d = 0.08 m
    parameter LAGX      = 96,                // lags searched for the quality check
    parameter MIN_BIN   = 4,
    parameter MAG_TH    = 539594,            // round(K * 10 * 32767)
    parameter MASK_LG   = 53,                // 40 dB in lg8 units
    parameter MIN_NB    = 8,                 // FEW below this many strong bins
    parameter PK_MIN    = 150,               // LOW below this peak height (x1000)
    parameter SHARP_NUM = 5,                 // OUT / AMB ratio 5/4 = 1.25
    parameter SHARP_DEN = 4,
    parameter COS_FILE  = "dir_cos.mem",
    parameter ANG_FILE  = "dir_angle.mem"
)(
    input  wire                 clk,
    input  wire                 rst_n,
    // shared FFT output
    input  wire signed [W-1:0]  fft_re,
    input  wire signed [W-1:0]  fft_im,
    input  wire [LOG2N-1:0]     fft_bin,
    input  wire                 fft_valid,
    input  wire                 fft_last,
    input  wire [1:0]           fft_frame,   // 1 = mic2 dir frame, 2 = mic3 dir frame
    input  wire                 int_mode,    // SW6: 1 = like the Python
    // result (one per loud frame period)
    output reg                  dir_valid,
    output reg  [2:0]           dir_status,  // 0 OK 1 OUT 2 INV 3 AMB 4 FEW 5 LOW
    output reg  signed [15:0]   dir_lag_q8,  // lag in 1/256 sample
    output reg  signed [11:0]   dir_ang,     // angle in 0.1 deg (-2048 = invalid)
    output reg  [9:0]           dir_pk,      // PHAT peak height x1000
    output reg                  dir_int,     // mode used for this result
    output wire                 busy
);
    localparam HB   = LOG2N - 1;             // 11: bins 0..2047
    localparam XW   = 32;                    // CORDIC width
    localparam NL   = 2*LAGX + 1;            // 193 lags
    localparam ALEN = 32*KMAX + 1;           // angle table length (lag_q4 +-16*KMAX)

    // =====================================================================
    // 1. CORDIC pipeline (stage 0 = quadrant fix, stages 1..16 = iterations)
    // =====================================================================
    function [15:0] atan_c;                  // round(atan(2^-i) / 2pi * 65536)
        input integer i;
        case (i)
            0: atan_c = 16'd8192;  1: atan_c = 16'd4836;  2: atan_c = 16'd2555;
            3: atan_c = 16'd1297;  4: atan_c = 16'd651;   5: atan_c = 16'd326;
            6: atan_c = 16'd163;   7: atan_c = 16'd81;    8: atan_c = 16'd41;
            9: atan_c = 16'd20;   10: atan_c = 16'd10;   11: atan_c = 16'd5;
           12: atan_c = 16'd3;    13: atan_c = 16'd1;    14: atan_c = 16'd1;
            default: atan_c = 16'd0;
        endcase
    endfunction

    reg signed [XW-1:0] cx [0:16];
    reg signed [XW-1:0] cy [0:16];
    reg        [15:0]   cz [0:16];
    reg                 cv [0:16];
    reg                 cl [0:16];
    reg                 cc [0:16];           // 0 = mic2 frame, 1 = mic3 frame
    reg        [LOG2N-1:0] cb [0:16];

    wire take_in = fft_valid && (fft_frame == 2'd1 || fft_frame == 2'd2);
    wire signed [XW-1:0] in_x = {{(XW-W){fft_re[W-1]}}, fft_re};
    wire signed [XW-1:0] in_y = {{(XW-W){fft_im[W-1]}}, fft_im};

    integer ci;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (ci = 0; ci <= 16; ci = ci + 1) cv[ci] <= 1'b0;
        end else begin
            // stage 0: bring x >= 0 (rotate by 180 deg if needed)
            cv[0] <= take_in;
            cl[0] <= fft_last;
            cc[0] <= (fft_frame == 2'd2);
            cb[0] <= fft_bin;
            if (in_x < 0) begin
                cx[0] <= -in_x;  cy[0] <= -in_y;  cz[0] <= 16'h8000;
            end else begin
                cx[0] <=  in_x;  cy[0] <=  in_y;  cz[0] <= 16'h0000;
            end
            // stages 1..16: x' = x +- (y >>> i), y' = y -+ (x >>> i), z' = z +- atan(2^-i)
            for (ci = 0; ci < 16; ci = ci + 1) begin
                cv[ci+1] <= cv[ci];
                cl[ci+1] <= cl[ci];
                cc[ci+1] <= cc[ci];
                cb[ci+1] <= cb[ci];
                if (!cy[ci][XW-1]) begin           // y >= 0: rotate clockwise
                    cx[ci+1] <= cx[ci] + (cy[ci] >>> ci);
                    cy[ci+1] <= cy[ci] - (cx[ci] >>> ci);
                    cz[ci+1] <= cz[ci] + atan_c(ci);
                end else begin
                    cx[ci+1] <= cx[ci] - (cy[ci] >>> ci);
                    cy[ci+1] <= cy[ci] + (cx[ci] >>> ci);
                    cz[ci+1] <= cz[ci] - atan_c(ci);
                end
            end
        end
    end

    wire               o_v   = cv[16];
    wire               o_l   = cl[16];
    wire               o_c   = cc[16];
    wire [LOG2N-1:0]   o_b   = cb[16];
    wire [15:0]        o_ph  = cz[16];
    wire signed [XW-1:0] o_mag = cx[16];

    // ---------------- lg8 = 8*e + 3 bits after the leading one ----------
    wire [XW-1:0] mag_u = o_mag[XW-1] ? {XW{1'b0}} : o_mag;    // never negative in practice
    reg  [4:0]    lg_e;
    integer       bi;
    always @* begin
        lg_e = 5'd0;
        for (bi = 0; bi < XW; bi = bi + 1)
            if (mag_u[bi]) lg_e = bi[4:0];
    end
    wire [XW-1:0] lg_norm = mag_u << (5'd31 - lg_e);
    wire [7:0]    o_lg    = (mag_u == 0) ? 8'd0 : {lg_e, lg_norm[30:28]};

    // ---------------- per-bin RAMs (bins 0..2047): phase + lg8 -----------
    reg  [15:0] ph0 [0:N/2-1];
    reg  [15:0] ph1 [0:N/2-1];
    reg  [7:0]  lm0 [0:N/2-1];
    reg  [7:0]  lm1 [0:N/2-1];
    reg  [HB-1:0] rd_f;                       // read address (pre-pass / correlation)
    reg  [15:0] rd0, rd1;
    reg  [7:0]  rl0, rl1;
    always @(posedge clk) begin
        if (o_v && !o_b[LOG2N-1]) begin
            if (!o_c) begin ph0[o_b[HB-1:0]] <= o_ph; lm0[o_b[HB-1:0]] <= o_lg; end
            else      begin ph1[o_b[HB-1:0]] <= o_ph; lm1[o_b[HB-1:0]] <= o_lg; end
        end
        rd0 <= ph0[rd_f];
        rd1 <= ph1[rd_f];
        rl0 <= lm0[rd_f];
        rl1 <= lm1[rd_f];
    end
    wire [7:0] rl_min = (rl0 < rl1) ? rl0 : rl1;

    // ---------------- loudness gate ----------------
    wire in_rng  = (o_b >= MIN_BIN) && (o_b <= N/2 - 2);
    wire is_loud = in_rng && (o_mag >= MAG_TH);
    reg  loud0, loud1;
    always @(posedge clk) begin
        if (!rst_n) begin
            loud0 <= 1'b0; loud1 <= 1'b0;
        end else if (o_v) begin
            if (!o_c) loud0 <= (o_b == 0) ? 1'b0 : (loud0 | is_loud);
            else      loud1 <= (o_b == 0) ? 1'b0 : (loud1 | is_loud);
        end
    end
    // end of the mic3 frame: both sets of bins complete
    wire frame_done = o_v && o_l && o_c;

    // =====================================================================
    // 2-6. mask threshold, correlation, peaks, interpolation, angle, status
    // =====================================================================
    reg  [15:0] cos_rom [0:1023];
    reg  [11:0] ang_rom [0:ALEN-1];
    initial begin
        $readmemh(COS_FILE, cos_rom);
        $readmemh(ANG_FILE, ang_rom);
    end

    // correlation per lag: one write port, one read address (-> LUT RAM)
    reg signed [27:0] Rm [0:NL-1];
    reg               rm_we;
    reg  [7:0]        rm_wa;
    reg signed [27:0] rm_wd;
    always @(posedge clk)
        if (rm_we) Rm[rm_wa] <= rm_wd;

    localparam S_IDLE = 4'd0,  S_MAX  = 4'd1,  S_LAG = 4'd2,  S_RUN  = 4'd3,
               S_STORE= 4'd4,  S_PEAK = 4'd5,  S_SEC = 4'd6,  S_NEIGH= 4'd7,
               S_DIV  = 4'd8,  S_FIN  = 4'd9,  S_ANG = 4'd10, S_PK   = 4'd11,
               S_OUT  = 4'd12;
    reg [3:0]  st;
    assign busy = (st != S_IDLE);

    reg        mode_int;
    // mask threshold
    reg  [HB:0]        m_cnt;
    reg                m_v;
    reg  [7:0]         mx;
    wire signed [9:0]  thr = $signed({2'b0, mx}) - MASK_LG;
    // correlation pipeline
    reg  [7:0]  li;                            // lag index 0..NL-1 (k = li - LAGX)
    reg  [15:0] step, rot;
    reg  [HB:0] f_iss;                         // bins issued (1..2047)
    reg         p1_v, p2_v, p2_m;
    reg  [15:0] p1_rot;
    reg  [15:0] cos_q;
    reg  signed [27:0] acc;
    reg  [HB:0] nb, nb_cnt;                    // bins used

    // stage p2: theta = dphi + f*step + 32 (round to the nearest table entry)
    wire [15:0] theta = rd1 - rd0 + p1_rot + 16'd32;
    always @(posedge clk) cos_q <= cos_rom[theta[15:6]];      // ROM -> BRAM
    wire        p1_m  = mode_int || ($signed({2'b0, rl_min}) >= thr);

    // peak search
    wire signed [27:0] r_cur = Rm[li];
    wire [27:0]        a_cur = r_cur[27] ? -r_cur : r_cur;
    wire signed [8:0]  k_cur = $signed({1'b0, li}) - LAGX;
    wire               k_in  = (k_cur <= KMAX) && (k_cur >= -KMAX);
    reg                have_in;
    reg  [27:0]        best_in, yo;
    reg  signed [8:0]  kin;
    reg  [7:0]         li_in;
    // second in-range local maximum (sliding window sp2, sp1, a_cur)
    reg  [27:0]        y2, sp2, sp1;
    reg  [1:0]         sn;
    wire [7:0]         c_li = li - 1'b1;       // centre of the window
    // neighbours / interpolation
    reg  [1:0]  nbk;
    reg  [27:0] y0, ym, yp;
    reg  [31:0] dv_r, dv_d;
    reg  [8:0]  dv_q;
    reg  [3:0]  dv_b;
    reg         dv_pos;
    reg  signed [15:0] lag_q8;
    wire signed [15:0] lag_q4 = (lag_q8 + 16'sd8) >>> 4;
    wire        q4_ok = (lag_q4 <= 16*KMAX) && (lag_q4 >= -16*KMAX);
    wire [15:0] a_idx = lag_q4 + 16*KMAX;
    // pk = 1000*y0 / (16383*nb)
    reg  [35:0] pk_r;
    reg  [35:0] pk_d;
    reg  [9:0]  pk_q;
    reg  [3:0]  pk_b;

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE; dir_valid <= 1'b0; rm_we <= 1'b0;
            p1_v <= 1'b0; p2_v <= 1'b0; m_v <= 1'b0;
            dir_status <= 0; dir_lag_q8 <= 0; dir_ang <= 0; dir_pk <= 0; dir_int <= 0;
        end else begin
            dir_valid <= 1'b0;
            rm_we     <= 1'b0;
            case (st)
            // ----------------------------------------------------------
            S_IDLE: if (frame_done && loud0 && (loud1 | is_loud)) begin
                mode_int <= int_mode;
                rd_f     <= 1;
                m_cnt    <= 0;
                m_v      <= 1'b0;
                mx       <= 0;
                st       <= S_MAX;
            end
            // ---------------- mask threshold: max over f of min(lg0, lg1) ----
            S_MAX: begin
                if (m_cnt < N/2 - 1) begin            // issue f = 1..2047
                    rd_f  <= rd_f + 1'b1;
                    m_cnt <= m_cnt + 1'b1;
                end
                m_v <= (m_cnt < N/2 - 1);
                if (m_v && rl_min > mx) mx <= rl_min;
                if (m_cnt == N/2 - 1 && !m_v) begin
                    li <= 0;
                    st <= S_LAG;
                end
            end
            // ---------------- start one lag ----------------
            S_LAG: begin
                // step = 16*k mod 2^16, k = li - LAGX
                step   <= ({8'd0, li} - LAGX) << 4;
                rot    <= ({8'd0, li} - LAGX) << 4;    // f = 1
                rd_f   <= 1;
                f_iss  <= 0;
                acc    <= 0;
                nb_cnt <= 0;
                p1_v   <= 1'b0; p2_v <= 1'b0; p2_m <= 1'b0;
                st     <= S_RUN;
            end
            // ---------------- one bin per clock ----------------
            S_RUN: begin
                // issue: address rd_f is being read this clock
                if (f_iss < N/2 - 1) begin
                    p1_v   <= 1'b1;
                    p1_rot <= rot;
                    rot    <= rot + step;
                    rd_f   <= rd_f + 1'b1;
                    f_iss  <= f_iss + 1'b1;
                end else
                    p1_v   <= 1'b0;
                // p2: cosine lookup (cos_q registered above) + mask bit
                p2_v <= p1_v;
                p2_m <= p1_m;
                // p3: accumulate the bins in the mask
                if (p2_v && p2_m) begin
                    acc    <= acc + $signed({{12{cos_q[15]}}, cos_q});
                    nb_cnt <= nb_cnt + 1'b1;
                end
                if (f_iss == N/2 - 1 && !p1_v && !p2_v) st <= S_STORE;
            end
            S_STORE: begin
                rm_we <= 1'b1; rm_wa <= li; rm_wd <= acc;
                nb    <= nb_cnt;                       // same for every lag
                if (li == NL - 1) begin
                    li <= 0; have_in <= 1'b0; yo <= 0;
                    st <= S_PEAK;
                end else begin
                    li <= li + 1'b1;
                    st <= S_LAG;
                end
            end
            // ---------------- peak search ----------------
            S_PEAK: begin
                if (k_in && (!have_in || a_cur > best_in)) begin
                    have_in <= 1'b1; best_in <= a_cur; kin <= k_cur; li_in <= li;
                end
                if (!k_in && a_cur > yo) yo <= a_cur;
                if (li == NL - 1) begin
                    st <= S_SEC;
                    li <= LAGX - KMAX - 1;
                    y2 <= 0; sn <= 0;
                end else
                    li <= li + 1'b1;
            end
            // ---------------- other local maxima in +-KMAX ----------------
            S_SEC: begin
                // window: sp2 = |R[li-2]|, sp1 = |R[li-1]|, a_cur = |R[li]|
                if (sn == 2'd2 && c_li != li_in && sp1 >= sp2 && sp1 >= a_cur && sp1 > y2)
                    y2 <= sp1;
                sp2 <= sp1;
                sp1 <= a_cur;
                if (sn != 2'd2) sn <= sn + 1'b1;
                if (li == LAGX + KMAX + 1) begin
                    st  <= S_NEIGH;
                    nbk <= 2'd0;
                end else
                    li <= li + 1'b1;
            end
            // ---------------- neighbours (one read per clock) ----------
            S_NEIGH: begin
                case (nbk)
                    2'd0: li <= li_in - 1'b1;                 // address k-1
                    2'd1: begin ym <= a_cur; li <= li_in; end // read k-1, address k
                    2'd2: begin y0 <= a_cur; li <= li_in + 1'b1; end
                    default: begin
                        yp   <= a_cur;
                        st   <= S_DIV;
                        dv_b <= 4'd15;                      // marker: set up divider
                    end
                endcase
                nbk <= nbk + 1'b1;
            end
            // ---------------- interpolation ----------------
            S_DIV: begin
                if (dv_b == 4'd15) begin
                    // den2 = 2*(2*y0 - ym - yp); only for a local maximum
                    dv_pos <= (yp > ym);
                    dv_r   <= (yp > ym) ? {4'd0, yp - ym} : {4'd0, ym - yp};
                    dv_d   <= ({4'd0, y0} << 2) - ({4'd0, ym} << 1) - ({4'd0, yp} << 1);
                    dv_q   <= 0;
                    if (mode_int || !(y0 >= ym && y0 >= yp) || ({4'd0, y0} << 1) <= ({4'd0, ym} + {4'd0, yp})) begin
                        lag_q8 <= kin * 256;
                        st     <= S_ANG;
                    end else
                        dv_b <= 4'd8;
                end else begin
                    // restoring division, 9 quotient bits: floor(num*256/den2)
                    if (dv_r >= dv_d) begin
                        dv_q[dv_b] <= 1'b1;
                        dv_r       <= (dv_r - dv_d) << 1;
                    end else
                        dv_r       <= dv_r << 1;
                    if (dv_b == 0) st <= S_FIN;
                    else           dv_b <= dv_b - 1'b1;
                end
            end
            S_FIN: begin
                lag_q8 <= kin * 256 + (dv_pos ? $signed({7'd0, dv_q}) : -$signed({7'd0, dv_q}));
                st     <= S_ANG;
            end
            // ---------------- angle, start pk division ----------------
            S_ANG: begin
                dir_lag_q8 <= lag_q8;
                dir_ang    <= q4_ok ? ang_rom[a_idx] : 12'h800;
                dir_int    <= mode_int;
                pk_r       <= y0 * 36'd1000;
                pk_d       <= nb * 36'd16383;
                pk_q       <= 0;
                pk_b       <= 4'd9;
                st         <= S_PK;
            end
            // pk = floor(1000*y0 / (16383*nb)), 10 quotient bits (<= 1000)
            S_PK: begin
                if (nb == 0)
                    st <= S_OUT;
                else begin
                    if (pk_r >= (pk_d << pk_b)) begin
                        pk_r       <= pk_r - (pk_d << pk_b);
                        pk_q[pk_b] <= 1'b1;
                    end
                    if (pk_b == 0) st <= S_OUT;
                    else           pk_b <= pk_b - 1'b1;
                end
            end
            // ---------------- status ----------------
            S_OUT: begin
                dir_pk <= pk_q;                        // 0 when nb == 0
                if      (!mode_int && nb < MIN_NB)                                       dir_status <= 3'd4; // FEW
                else if (!mode_int && pk_q < PK_MIN)                                     dir_status <= 3'd5; // LOW
                else if (!mode_int && ({4'd0, yo} * SHARP_DEN > {4'd0, y0} * SHARP_NUM)) dir_status <= 3'd1; // OUT
                else if (!mode_int && ({4'd0, y0} * SHARP_DEN < {4'd0, y2} * SHARP_NUM)) dir_status <= 3'd3; // AMB
                else if (dir_ang == 12'h800)                                             dir_status <= 3'd2; // INV
                else                                                                      dir_status <= 3'd0; // OK
                dir_valid <= 1'b1;
                st        <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------------
// tb_framer_quick  --  test of dual_framer (the shared-FFT front end)
//
//   Writes 5 frames of sample pairs with a planted loudest sample, reads the
//   output with random back-pressure, and checks every output sample:
//     pass 0 : the note_sel mic, m_trect = 0
//     pass 1 : mic2 inside the 2400-sample segment, 0 outside, m_trect = 1,
//              m_tcoef = Hann taper (dir_int = 0) or 32767 (dir_int = 1), 0 outside
//     pass 2 : mic3 likewise
//   Frames alternate sub / int mode.
//   The segment start is recomputed here from the samples (first maximum of
//   max(|mic2|, |mic3|), clamp(c - 1200, 0, 1696)), as framer_segment() in
//   python/gcc_hw_model.py does. Frames cover: peak near the start (clamp 0),
//   near the end (clamp 1696), in the middle, a tie (first one wins) and
//   -32768 as the loudest value. Runs in a few seconds.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_framer_quick;
    localparam N = 4096, SEG = 2400, NF = 5;

    reg clk = 0;
    always #5 clk = ~clk;
    reg rst_n = 0;

    reg               s_valid = 0, note_sel = 0, dir_int = 0;
    reg signed [15:0] s_a = 0, s_b = 0;
    wire signed [15:0] m_tdata;
    wire              m_trect, m_tvalid;
    wire       [15:0] m_tcoef;
    reg               m_tready = 0;
    wire [11:0]       seg_start;
    wire              overflow;

    dual_framer #(.N(N), .LOG2N(12), .SEG(SEG)) dut (
        .clk(clk), .rst_n(rst_n),
        .s_valid(s_valid), .s_a(s_a), .s_b(s_b), .note_sel(note_sel), .dir_int(dir_int),
        .m_tdata(m_tdata), .m_trect(m_trect), .m_tcoef(m_tcoef),
        .m_tvalid(m_tvalid), .m_tready(m_tready),
        .seg_start(seg_start), .overflow(overflow)
    );

    reg signed [15:0] A [0:NF-1][0:N-1];
    reg signed [15:0] B [0:NF-1][0:N-1];
    integer exp_s [0:NF];
    integer errors = 0, checked = 0;
    integer rf = 0, rp = 0, ri = 0;          // output checker position: frame, pass, index
    reg signed [15:0] e_d;
    reg               e_r;
    reg        [15:0] e_c;
    reg        [15:0] HSEG [0:SEG-1];
    initial $readmemh("dir_hseg.mem", HSEG);

    function integer absv(input integer v); absv = v < 0 ? -v : v; endfunction

    // ---------------- stimulus ----------------
    integer f, i, c, best, m, seed;
    initial begin
        seed = 1;
        for (f = 0; f < NF; f = f + 1)
            for (i = 0; i < N; i = i + 1) begin
                A[f][i] = $random(seed) % 1000;
                B[f][i] = $random(seed) % 1000;
            end
        A[0][100]  = 20000;                       // near start  -> s = 0
        B[1][4000] = -25000;                      // near end    -> s = 1696
        A[2][2000] = 30000;                       // middle      -> s = 800
        A[3][1500] = 12345; B[3][3000] = -12345;  // tie: first  -> s = 300
        B[4][2500] = -32768;                      // |-32768|    -> s = 1300
        for (f = 0; f < NF; f = f + 1) begin
            best = -1; c = 0;
            for (i = 0; i < N; i = i + 1) begin
                m = absv(A[f][i]) > absv(B[f][i]) ? absv(A[f][i]) : absv(B[f][i]);
                if (m > best) begin best = m; c = i; end
            end
            exp_s[f] = (c - SEG/2 < 0) ? 0 : (c - SEG/2 > N - SEG) ? N - SEG : c - SEG/2;
        end

        repeat (5) @(posedge clk);
        rst_n = 1;
        for (f = 0; f < NF; f = f + 1) begin
            note_sel <= f[0];                     // odd frames: note frame from mic3
            dir_int  <= f[0];                     // odd frames: rectangular (int mode)
            for (i = 0; i < N; i = i + 1) begin
                repeat (19) @(posedge clk);
                s_valid <= 1'b1; s_a <= A[f][i]; s_b <= B[f][i];
                @(posedge clk);
                s_valid <= 1'b0;
            end
            repeat (3) @(posedge clk);
            if (seg_start !== exp_s[f]) begin
                $display("FAIL frame %0d: seg_start %0d, expected %0d", f, seg_start, exp_s[f]);
                errors = errors + 1;
            end else
                $display("frame %0d: segment start %0d ok", f, seg_start);
        end
        // let the last frame drain
        wait (rf == NF);
        repeat (10) @(posedge clk);
        if (overflow) begin $display("FAIL: overflow set"); errors = errors + 1; end
        $display("dual_framer: %0d output samples checked, %0d errors", checked, errors);
        if (errors == 0 && checked == NF*3*N) $display("FRAMER QUICK TEST PASSED");
        else                                  $display("FRAMER QUICK TEST FAILED");
        $finish;
    end

    // ---------------- random back-pressure ----------------
    always @(posedge clk) m_tready <= ($random(seed) % 4) != 0;

    // ---------------- output checker ----------------
    always @(posedge clk) begin
        if (rst_n && m_tvalid && m_tready) begin
            e_c = (rp == 0 || ri < exp_s[rf] || ri >= exp_s[rf] + SEG) ? 16'd0 :
                  rf[0] ? 16'd32767 : HSEG[ri - exp_s[rf]];
            case (rp)
                0: begin e_d = rf[0] ? B[rf][ri] : A[rf][ri];                       e_r = 0; end
                1: begin e_d = (ri >= exp_s[rf] && ri < exp_s[rf] + SEG) ? A[rf][ri] : 0; e_r = 1; end
                default: begin e_d = (ri >= exp_s[rf] && ri < exp_s[rf] + SEG) ? B[rf][ri] : 0; e_r = 1; end
            endcase
            if (m_tdata !== e_d || m_trect !== e_r || m_tcoef !== e_c) begin
                errors = errors + 1;
                if (errors < 10)
                    $display("FAIL frame %0d pass %0d idx %0d: got %0d rect %b coef %0d, expected %0d rect %b coef %0d",
                             rf, rp, ri, m_tdata, m_trect, m_tcoef, e_d, e_r, e_c);
            end
            checked = checked + 1;
            if (ri == N - 1) begin
                ri = 0;
                if (rp == 2) begin rp = 0; rf = rf + 1; end
                else rp = rp + 1;
            end else ri = ri + 1;
        end
    end

    initial begin #50_000_000; $display("TIMEOUT"); $finish; end
endmodule

// -----------------------------------------------------------------------------
// tb_dir_quick  --  bit-exact test of gcc_dir against python/gcc_hw_model.py
//
//   vectors/dir_tests.txt (written by gcc_hw_model.py)
//     first line : number of tests
//     each test  : name int_mode loud status lag_q8 ang_d10 pk
//                  (loud = 0: the model expects NO result for this frame pair)
//   vectors/dir_<name>_fft.txt : 8192 lines "re im" (29-bit hex),
//                  4096 bins of the mic2 direction frame, then 4096 of mic3
//                  (names end in _i / _s: int mode uses the rectangular
//                  segment, sub mode the Hann-tapered one)
//
//   Each test streams the two frames into gcc_dir exactly as the shared FFT
//   does (fft_frame = 1, then 2; tlast on bin 4095) and compares the result.
//   Cases: clap at -90..+90 deg in 3 frame positions, pure tones and notes
//   at known angles, impossible delays (INV), a stronger out-of-range path
//   (OUT), two competing paths (AMB), only 5 loud bins (FEW), uncorrelated
//   noise (LOW), silence. Both modes. Status: 0 OK 1 OUT 2 INV 3 AMB 4 FEW 5 LOW.
//   Each loud test runs ~400k clocks (193 lags x 2047 bins), so the whole
//   run is ~70M clocks: a few minutes in xsim.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

`ifndef VEC_DIR
  `include "tb_paths.vh"
`endif

module tb_dir_quick;
    localparam N = 4096;

    reg clk = 0;
    always #5 clk = ~clk;
    reg rst_n = 0;

    reg  signed [28:0] fft_re = 0, fft_im = 0;
    reg  [11:0]        fft_bin = 0;
    reg                fft_valid = 0, fft_last = 0;
    reg  [1:0]         fft_frame = 0;
    reg                int_mode = 0;

    wire               dir_valid, dir_int, busy;
    wire [2:0]         dir_status;
    wire signed [15:0] dir_lag_q8;
    wire signed [11:0] dir_ang;
    wire [9:0]         dir_pk;

    gcc_dir #(.KMAX(12), .LAGX(96), .MAG_TH(539594)) dut (
        .clk(clk), .rst_n(rst_n),
        .fft_re(fft_re), .fft_im(fft_im), .fft_bin(fft_bin),
        .fft_valid(fft_valid), .fft_last(fft_last), .fft_frame(fft_frame),
        .int_mode(int_mode),
        .dir_valid(dir_valid), .dir_status(dir_status), .dir_lag_q8(dir_lag_q8),
        .dir_ang(dir_ang), .dir_pk(dir_pk), .dir_int(dir_int), .busy(busy)
    );

    reg [31:0] RE [0:2*N-1];
    reg [31:0] IM [0:2*N-1];

    string  nm, last_nm;
    integer fd, pf, ntest, r, k, i, ch, cyc;
    integer e_int, e_loud, e_st, e_lag, e_ang, e_pk;
    integer fails = 0, shown = 0, nres = 0;
    bit     got, ok;
    reg [2:0]         g_st;
    reg signed [15:0] g_lag;
    reg signed [11:0] g_ang;
    reg [9:0]         g_pk;

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        fd = $fopen($sformatf("%sdir_tests.txt", `VEC_DIR), "r");
        if (fd == 0) begin
            $display("ERROR: cannot open %sdir_tests.txt (run python/gcc_hw_model.py)", `VEC_DIR);
            $finish;
        end
        r = $fscanf(fd, "%d", ntest);
        last_nm = "";

        for (i = 0; i < ntest; i = i + 1) begin
            r = $fscanf(fd, "%s %d %d %d %d %d %d", nm, e_int, e_loud, e_st, e_lag, e_ang, e_pk);
            if (nm != last_nm) begin
                pf = $fopen($sformatf("%sdir_%s_fft.txt", `VEC_DIR, nm), "r");
                if (pf == 0) begin $display("ERROR: cannot open dir_%s_fft.txt", nm); $finish; end
                for (k = 0; k < 2*N; k = k + 1) r = $fscanf(pf, "%h %h", RE[k], IM[k]);
                $fclose(pf);
                last_nm = nm;
            end

            // stream mic2 frame (fft_frame 1), then mic3 frame (fft_frame 2)
            int_mode <= e_int[0];
            for (ch = 0; ch < 2; ch = ch + 1)
                for (k = 0; k < N; k = k + 1) begin
                    @(posedge clk);
                    fft_valid <= 1'b1;
                    fft_frame <= ch + 1;
                    fft_bin   <= k;
                    fft_last  <= (k == N - 1);
                    fft_re    <= RE[ch*N + k][28:0];
                    fft_im    <= IM[ch*N + k][28:0];
                end
            @(posedge clk);
            fft_valid <= 1'b0; fft_last <= 1'b0; fft_frame <= 2'd0;

            // wait for the result (or confirm there is none)
            got = 0; cyc = 0;
            while (!got && cyc < 1_000_000) begin
                @(posedge clk); cyc = cyc + 1;
                if (dir_valid) begin
                    got = 1;
                    g_st = dir_status; g_lag = dir_lag_q8; g_ang = dir_ang; g_pk = dir_pk;
                end
                if (cyc > 40 && !busy && !got) cyc = 1_000_000;   // idle: no result
            end

            if (e_loud == 0) ok = !got;
            else             ok = got && (g_st == e_st) && (g_lag == e_lag) &&
                                  (g_ang == e_ang) && (g_pk == e_pk);
            if (got) nres = nres + 1;
            if (!ok) begin
                fails = fails + 1;
                if (shown < 10) begin
                    shown = shown + 1;
                    if (got)
                        $display("FAIL %s int=%0d: hw status %0d lag_q8 %0d ang %0d pk %0d | model loud %0d status %0d lag_q8 %0d ang %0d pk %0d",
                                 nm, e_int, g_st, g_lag, g_ang, g_pk, e_loud, e_st, e_lag, e_ang, e_pk);
                    else
                        $display("FAIL %s int=%0d: hw gave no result | model loud %0d status %0d lag_q8 %0d",
                                 nm, e_int, e_loud, e_st, e_lag);
                end
            end else if (got)
                $display("ok   %s %s lag %7.3f ang %6.1f pk %0d status %0d", nm,
                         e_int ? "int" : "sub", g_lag / 256.0, g_ang / 10.0, g_pk, g_st);
            repeat (20) @(posedge clk);
        end
        $fclose(fd);

        $display("gcc_dir: %0d tests, %0d results, %0d failures", ntest, nres, fails);
        if (fails == 0) $display("DIR QUICK TEST PASSED");
        else            $display("DIR QUICK TEST FAILED");
        $finish;
    end
endmodule

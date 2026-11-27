// -----------------------------------------------------------------------------
// tb_note_detector  --  self-checking testbench against the Python golden model
//
// For every case in vectors/ it:
//   1. streams vec_<case>_mic_in.txt into the DUT (with random idle cycles)
//   2. checks the window output BIT-EXACT against vec_<case>_windowed.txt
//   3. captures all 4096 FFT bins and compares them with
//      vec_<case>_fft_expected.txt  (reports max |error| and SQNR in dB)
//   4. checks the hardware peak bin against argmax of the expected spectrum
//      and the note (octave check + interpolation) against the golden note
//   5. writes the hardware spectrum to vectors/hw_<case>_fft.txt
//      (run python/compare_hw.py afterwards for Hz / note / cents)
// Then it runs an all-zero frame and expects silent = 1.
//
// VEC_DIR (path to the vectors folder, ending in '/') comes from tb_paths.vh,
// which scripts/create_project.tcl writes. Icarus: pass -DVEC_DIR=...
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

`ifndef VEC_DIR
  `include "tb_paths.vh"
`endif

module tb_note_detector;
    localparam N        = 4096;
    localparam LOG2N    = 12;
    localparam FFT_W    = 29;
    localparam MIN_BIN  = 4;
    localparam real SQNR_MIN_DB = 60.0;   // pass threshold for FFT accuracy
    localparam IDLE_PCT = 12;             // % of cycles with mic_tvalid low

    // ---------------- clock / reset ----------------
    reg clk = 0;
    always #5 clk = ~clk;                 // 100 MHz
    reg rst_n = 0;

    // ---------------- DUT ----------------
    reg  signed [15:0] mic_tdata = 0;
    reg                mic_tvalid = 0;
    wire               mic_tready;
    wire signed [15:0] win_tdata;
    wire               win_tvalid, win_tready;
    wire signed [FFT_W-1:0] fft_re, fft_im;
    wire [LOG2N-1:0]   fft_bin;
    wire               fft_valid, fft_last;
    wire               peak_valid, silent;
    wire [LOG2N-1:0]   peak_bin;
    wire [63:0]        peak_power;
    wire               ev_unexp, ev_miss;
    wire               note_valid, note_ok;
    wire [6:0]         note_midi;
    wire [3:0]         note_idx, note_oct;
    wire [LOG2N-1:0]   note_bin;
    wire [23:0]        note_pos;

    note_detector_top #(.N(N), .LOG2N(LOG2N), .FFT_W(FFT_W), .MIN_BIN(MIN_BIN)) dut (
        .clk(clk), .rst_n(rst_n),
        .mic_tdata(mic_tdata), .mic_tvalid(mic_tvalid), .mic_tready(mic_tready),
        .win_tdata(win_tdata), .win_tvalid(win_tvalid), .win_tready(win_tready),
        .fft_re(fft_re), .fft_im(fft_im), .fft_bin(fft_bin),
        .fft_valid(fft_valid), .fft_last(fft_last),
        .peak_valid(peak_valid), .peak_bin(peak_bin),
        .peak_power(peak_power), .silent(silent),
        .ev_tlast_unexpected(ev_unexp), .ev_tlast_missing(ev_miss),
        .sub_sel(2'b00),                         // golden sub_ratio = 0.1
        .note_valid(note_valid), .note_ok(note_ok), .note_midi(note_midi),
        .note_idx(note_idx), .note_oct(note_oct),
        .note_bin(note_bin), .note_pos(note_pos)
    );

    // ---------------- per-case storage ----------------
    integer mic     [0:N-1];
    integer win_exp [0:N-1];
    real    exp_re  [0:N-1];
    real    exp_im  [0:N-1];
    integer hw_re   [0:N-1];
    integer hw_im   [0:N-1];

    // ---------------- AXIS driver ----------------
    reg     drive_en = 0;
    integer ptr = 0;
    always @(posedge clk) begin
        if (!rst_n || !drive_en) begin
            mic_tvalid <= 1'b0;
            ptr        <= 0;
        end else if (!mic_tvalid || mic_tready) begin     // free to change
            if (ptr < N && ($urandom % 100) >= IDLE_PCT) begin
                mic_tdata  <= mic[ptr];
                mic_tvalid <= 1'b1;
                ptr        <= ptr + 1;
            end else
                mic_tvalid <= 1'b0;
        end
    end

    // ---------------- monitors ----------------
    reg     active = 0;
    integer wcnt = 0, wmis = 0, fcnt = 0, nev = 0;

    always @(posedge clk) if (active && win_tvalid && win_tready) begin
        if (win_tdata !== win_exp[wcnt]) begin
            if (wmis < 5)
                $display("  WINDOW MISMATCH n=%0d hw=%0d exp=%0d", wcnt, win_tdata, win_exp[wcnt]);
            wmis = wmis + 1;
        end
        wcnt = wcnt + 1;
    end

    always @(posedge clk) if (active && fft_valid) begin
        hw_re[fft_bin] = fft_re;
        hw_im[fft_bin] = fft_im;
        fcnt = fcnt + 1;
    end

    always @(posedge clk) if (ev_unexp || ev_miss) begin
        nev = nev + 1;
        $display("  FFT EVENT: tlast_unexpected=%b tlast_missing=%b", ev_unexp, ev_miss);
    end

    // ---------------- helpers ----------------
    integer fails = 0;

    task load_case(input string name);
        integer fd, k, r, a, b;
        real fr, fi;
        begin
            fd = $fopen($sformatf("%svec_%s_mic_in.txt", `VEC_DIR, name), "r");
            if (fd == 0) begin $display("ERROR: cannot open mic_in for %s (VEC_DIR=%s)", name, `VEC_DIR); $finish; end
            for (k = 0; k < N; k = k + 1) begin r = $fscanf(fd, "%d", a); mic[k] = a; end
            $fclose(fd);

            fd = $fopen($sformatf("%svec_%s_windowed.txt", `VEC_DIR, name), "r");
            if (fd == 0) begin $display("ERROR: cannot open windowed for %s", name); $finish; end
            for (k = 0; k < N; k = k + 1) begin r = $fscanf(fd, "%d", b); win_exp[k] = b; end
            $fclose(fd);

            fd = $fopen($sformatf("%svec_%s_fft_expected.txt", `VEC_DIR, name), "r");
            if (fd == 0) begin $display("ERROR: cannot open fft_expected for %s", name); $finish; end
            for (k = 0; k < N; k = k + 1) begin
                r = $fscanf(fd, "%f %f", fr, fi);
                exp_re[k] = fr; exp_im[k] = fi;
            end
            $fclose(fd);
        end
    endtask

    task load_silence;
        integer k;
        for (k = 0; k < N; k = k + 1) begin
            mic[k] = 0; win_exp[k] = 0; exp_re[k] = 0.0; exp_im[k] = 0.0;
        end
    endtask

    task run_frame(input string name, input bit expect_silent, input integer exp_midi);
        integer k, fd, exp_bin, t0;
        real sig, noise, dr, di, maxerr, p, pmax, sqnr;
        bit ok;
        begin
            $display("\n=== case %s ===", name);
            wcnt = 0; wmis = 0; fcnt = 0; nev = 0;
            for (k = 0; k < N; k = k + 1) begin hw_re[k] = 0; hw_im[k] = 0; end

            active = 1;
            t0 = $time;
            @(posedge clk) drive_en <= 1'b1;
            @(posedge clk);
            while (!peak_valid) @(posedge clk);
            @(posedge clk) drive_en <= 1'b0;
            while (!note_valid) @(posedge clk);     // octave check + interpolation
            repeat (4) @(posedge clk);
            active = 0;

            // FFT accuracy
            sig = 0; noise = 0; maxerr = 0;
            for (k = 0; k < N; k = k + 1) begin
                dr = hw_re[k] - exp_re[k];
                di = hw_im[k] - exp_im[k];
                sig   = sig   + exp_re[k]*exp_re[k] + exp_im[k]*exp_im[k];
                noise = noise + dr*dr + di*di;
                if (dr < 0) dr = -dr;
                if (di < 0) di = -di;
                if (dr > maxerr) maxerr = dr;
                if (di > maxerr) maxerr = di;
            end
            sqnr = (noise == 0.0) ? 999.0 : 10.0 * $log10(sig / noise);
            if (sig == 0.0) sqnr = (noise == 0.0) ? 999.0 : -999.0;

            // golden peak bin: argmax of expected power over MIN_BIN..N/2-2
            exp_bin = MIN_BIN; pmax = -1.0;
            for (k = MIN_BIN; k <= N/2 - 2; k = k + 1) begin
                p = exp_re[k]*exp_re[k] + exp_im[k]*exp_im[k];
                if (p > pmax) begin pmax = p; exp_bin = k; end
            end

            // dump hardware spectrum for compare_hw.py
            fd = $fopen($sformatf("%shw_%s_fft.txt", `VEC_DIR, name), "w");
            for (k = 0; k < N; k = k + 1) $fdisplay(fd, "%0d %0d", hw_re[k], hw_im[k]);
            $fclose(fd);

            $display("  window : %0d samples, %0d mismatches (bit-exact check)", wcnt, wmis);
            $display("  fft    : %0d bins, max|err| = %0.1f, SQNR = %0.1f dB", fcnt, maxerr, sqnr);
            $display("  peak   : hw bin %0d (%0.2f Hz), golden bin %0d, power %0d, silent=%b",
                     peak_bin, peak_bin * 48000.0 / N, exp_bin, peak_power, silent);
            $display("  note   : ok=%b midi %0d (expected %0d), bin after octave check %0d, pos %0.3f bins = %0.2f Hz",
                     note_ok, note_midi, exp_midi, note_bin, note_pos / 4096.0, note_pos / 4096.0 * 48000.0 / N);
            $display("  time   : %0d cycles from first sample to note_valid", ($time - t0) / 10);

            ok = (wmis == 0) && (wcnt == N) && (fcnt == N) && (nev == 0) && (silent == expect_silent);
            if (!expect_silent) ok = ok && (peak_bin == exp_bin) && (sqnr >= SQNR_MIN_DB)
                                       && note_ok && (note_midi == exp_midi);
            else                ok = ok && !note_ok;
            $display("  result : %s", ok ? "PASS" : "FAIL");
            if (!ok) fails = fails + 1;
        end
    endtask

    // ---------------- main ----------------
    initial begin
        $display("VEC_DIR = %s", `VEC_DIR);
        repeat (20) @(posedge clk);
        rst_n = 1;
        repeat (20) @(posedge clk);

        // expected MIDI notes from golden_summary.txt: A4 = 69, E2 = 40
        load_case("a440"); run_frame("a440", 0, 69);
        load_case("e2");   run_frame("e2",   0, 40);
        load_case("mix3"); run_frame("mix3", 0, 69);
        load_silence;      run_frame("silence", 1, 0);

        $display("\n==============================");
        if (fails == 0) $display("ALL TESTS PASSED");
        else            $display("%0d TEST(S) FAILED", fails);
        $display("==============================");
        $finish;
    end

    initial begin
        #10_000_000;   // 10 ms watchdog
        $display("TIMEOUT: no peak_valid. Check FFT config / tlast / reset.");
        $finish;
    end
endmodule

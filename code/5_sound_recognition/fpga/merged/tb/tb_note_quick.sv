// -----------------------------------------------------------------------------
// tb_note_quick  --  bit-exact test of note_finder against python/note_hw_model.py
//
//   vectors/note_tests.txt  (written by note_hw_model.py)
//     first line : number of tests
//     each test  : name sub_sel peak_bin peak_power(hex) silent  exp_bin exp_pos exp_midi
//   vectors/note_<name>_pow.txt : 2048 powers (hex), bins 0..2047
//
//   For each test the power spectrum is streamed in like power_peak does, then
//   peak_valid is pulsed and note_bin / note_pos / note_midi / note_idx /
//   note_oct are compared with the model. 324 tests: pure-sine sweep E2-C6
//   at -30/0/+30 cents, harmonic-rich notes (fundamental weaker than the 2nd
//   harmonic) at all four sub_sel settings, dominant 4th harmonic, the a440 /
//   e2 / mix3 vectors, silence and noise.
//   No FFT IP involved, so it runs in well under a minute.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

`ifndef VEC_DIR
  `include "tb_paths.vh"
`endif

module tb_note_quick;
    localparam N = 4096;

    reg clk = 0;
    always #5 clk = ~clk;
    reg rst_n = 0;

    reg         pow_valid = 0;
    reg  [11:0] pow_bin   = 0;
    reg  [58:0] pow_value = 0;
    reg         peak_valid = 0, silent = 0;
    reg  [11:0] peak_bin   = 0;
    reg  [63:0] peak_power = 0;
    reg  [1:0]  sub_sel    = 0;

    wire        note_valid, note_ok;
    wire [6:0]  note_midi;
    wire [3:0]  note_idx, note_oct;
    wire [11:0] note_bin;
    wire [23:0] note_pos;

    note_finder #(.N(N), .LOG2N(12), .PW(59), .MIN_BIN(4)) dut (
        .clk(clk), .rst_n(rst_n),
        .pow_valid(pow_valid), .pow_bin(pow_bin), .pow_value(pow_value),
        .peak_valid(peak_valid), .peak_bin(peak_bin),
        .peak_power(peak_power), .silent(silent),
        .sub_sel(sub_sel),
        .note_valid(note_valid), .note_ok(note_ok), .note_midi(note_midi),
        .note_idx(note_idx), .note_oct(note_oct),
        .note_bin(note_bin), .note_pos(note_pos)
    );

    reg [63:0] P [0:N/2-1];

    string  nm, last_nm;
    integer fd, pf, ntest, r, k, i;
    integer s_sel, jr, sil, ej, epos, emidi, cyc, maxcyc;
    reg [63:0] pj;
    integer fails = 0, shown = 0;
    bit ok;

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        fd = $fopen($sformatf("%snote_tests.txt", `VEC_DIR), "r");
        if (fd == 0) begin
            $display("ERROR: cannot open %snote_tests.txt (run python/note_hw_model.py)", `VEC_DIR);
            $finish;
        end
        r = $fscanf(fd, "%d", ntest);
        last_nm = "";
        maxcyc = 0;

        for (i = 0; i < ntest; i = i + 1) begin
            r = $fscanf(fd, "%s %d %d %h %d %d %d %d", nm, s_sel, jr, pj, sil, ej, epos, emidi);

            if (nm != last_nm) begin
                pf = $fopen($sformatf("%snote_%s_pow.txt", `VEC_DIR, nm), "r");
                if (pf == 0) begin $display("ERROR: cannot open note_%s_pow.txt", nm); $finish; end
                for (k = 0; k < N/2; k = k + 1) r = $fscanf(pf, "%h", P[k]);
                $fclose(pf);
                last_nm = nm;
            end

            // stream the spectrum (bins 0..2047), like power_peak's stage B
            for (k = 0; k < N/2; k = k + 1) begin
                @(posedge clk);
                pow_valid <= 1'b1; pow_bin <= k; pow_value <= P[k][58:0];
            end
            @(posedge clk);
            pow_valid <= 1'b0;

            // end of frame
            @(posedge clk);
            peak_valid <= 1'b1; peak_bin <= jr; peak_power <= pj;
            silent <= sil[0]; sub_sel <= s_sel[1:0];
            @(posedge clk);
            peak_valid <= 1'b0;

            cyc = 0;
            while (!note_valid) begin @(posedge clk); cyc = cyc + 1; end
            if (cyc > maxcyc) maxcyc = cyc;

            ok = (note_bin == ej) && (note_pos == epos) && (note_midi == emidi) &&
                 (note_ok == (emidi != 0));
            if (note_ok)
                ok = ok && (note_idx == emidi % 12) && (note_oct == emidi / 12 - 1);
            if (!ok) begin
                fails = fails + 1;
                if (shown < 10) begin
                    shown = shown + 1;
                    $display("FAIL %s sub_sel=%0d: hw bin %0d pos %0d midi %0d ok %b idx %0d oct %0d | model bin %0d pos %0d midi %0d",
                             nm, s_sel, note_bin, note_pos, note_midi, note_ok, note_idx, note_oct, ej, epos, emidi);
                end
            end
        end
        $fclose(fd);

        $display("note_finder: %0d tests, %0d failures, slowest %0d clocks from peak_valid to note_valid",
                 ntest, fails, maxcyc);
        if (fails == 0) $display("NOTE QUICK TEST PASSED");
        else            $display("NOTE QUICK TEST FAILED");
        $finish;
    end
endmodule

`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// tb_inmp441_i2s_master_rx
//   Behavioural INMP441 (L/R = 0, left channel) driving the receiver.
//   - Mic samples WS on rising SCK; a WS change starts a new word.
//   - MSB is driven on the first falling SCK edge after the rising edge
//     that sees WS change (one SCK after WS changes), 24 bits, then
//     tri-state (pulled down).
//   - SD changes T_DC ns after falling SCK (datasheet worst case ~65 ns).
//   Checks: every captured word equals the word sent, SCK and WS rates.
// -----------------------------------------------------------------------------
module tb_inmp441_i2s_master_rx;
    localparam integer NWORDS = 40;
    localparam real    T_DC   = 65.0;

    reg clk = 0, reset = 1;
    always #5 clk = ~clk;                       // 100 MHz

    wire mic_sck, mic_ws, sample_valid;
    wire [31:0] sample_out;
    tri0 mic_sd;                                // pull-down when mic is Hi-Z

    inmp441_i2s_master_rx dut (
        .clk100(clk), .reset(reset), .mic_sd(mic_sd),
        .mic_sck(mic_sck), .mic_ws(mic_ws),
        .sample_out(sample_out), .sample_valid(sample_valid));

    // ---------------- test words ----------------
    reg [23:0] words [0:NWORDS-1];
    integer i;
    initial begin
        words[0] = 24'h7FFFFF; words[1] = 24'h800000; words[2] = 24'h000001;
        words[3] = 24'hFFFFFF; words[4] = 24'h123456; words[5] = 24'hA5A5A5;
        words[6] = 24'h5A5A5A; words[7] = 24'h000000;
        for (i = 8; i < NWORDS; i = i + 1) words[i] = $random;
    end

    // ---------------- INMP441 model ----------------
    reg ws_prev = 0, ws_now = 0;
    reg sd_drv = 1'bz;
    assign mic_sd = sd_drv;
    integer bitidx = 99;          // 99 = idle
    integer word_tx = 0;          // index of word being sent
    reg     started = 0;          // first WS falling edge seen
    reg     left_word = 0;

    always @(posedge mic_sck) begin
        ws_prev <= ws_now;
        ws_now  <= mic_ws;
        if (mic_ws != ws_now) begin           // WS change seen on this rising edge
            bitidx    <= 0;                   // MSB on the next falling edge,
                                              // i.e. one SCK after WS changed
            left_word <= (mic_ws == 1'b0);
            if (mic_ws == 1'b0 && started) word_tx <= word_tx + 1;
            if (mic_ws == 1'b0) started <= 1;
        end
    end

    always @(negedge mic_sck) begin
        if (bitidx >= 0 && bitidx < 24 && left_word && started)
            sd_drv <= #(T_DC) words[word_tx % NWORDS][23 - bitidx];
        else
            sd_drv <= #(T_DC) 1'bz;
        if (bitidx < 99) bitidx <= bitidx + 1;
    end

    // ---------------- checker ----------------
    integer rx = 0, errors = 0, skipped = 0;
    reg [31:0] expect;
    always @(posedge clk) if (sample_valid) begin
        if (!started || skipped < 1) begin
            skipped = skipped + 1;            // first frame precedes mic start
        end else begin
            expect = {{8{words[rx % NWORDS][23]}}, words[rx % NWORDS]};
            if (sample_out !== expect) begin
                errors = errors + 1;
                $display("MISMATCH word %0d: got %h expected %h", rx, sample_out, expect);
            end
            rx = rx + 1;
        end
    end

    // ---------------- rate measurement ----------------
    integer sck_rises = 0, ws_falls = 0;
    realtime t_ws0 = 0, t_ws1 = 0, t_last_edge = 0, hp, hp_min = 1e9, hp_max = 0;
    always @(posedge mic_sck) sck_rises = sck_rises + 1;
    always @(mic_sck) if (!reset) begin
        if (t_last_edge > 0) begin
            hp = $realtime - t_last_edge;
            if (hp < hp_min) hp_min = hp;
            if (hp > hp_max) hp_max = hp;
        end
        t_last_edge = $realtime;
    end
    always @(negedge mic_ws) begin
        if (ws_falls == 1) t_ws0 = $realtime;
        ws_falls = ws_falls + 1;
        t_ws1 = $realtime;
    end

    initial begin
        repeat (10) @(posedge clk);
        reset = 0;
        wait (rx == 2 * NWORDS + 5);
        #1000;
        $display("--------------------------------------------");
        $display("words checked : %0d   errors : %0d", rx, errors);
        $display("WS rate       : %0.3f Hz (over %0d frames)",
                 (ws_falls - 2) * 1.0e9 / (t_ws1 - t_ws0), ws_falls - 2);
        $display("SCK half-period min/max : %0.1f / %0.1f ns", hp_min, hp_max);
        $display("SCK rises per frame     : %0.2f", sck_rises * 1.0 / ws_falls);
        if (errors == 0 && rx > 0) $display("RESULT: PASS");
        else                       $display("RESULT: FAIL");
        $finish;
    end

    initial begin
        #10_000_000;
        $display("RESULT: FAIL (timeout) words=%0d errors=%0d ws_falls=%0d", rx, errors, ws_falls);
        $finish;
    end
endmodule

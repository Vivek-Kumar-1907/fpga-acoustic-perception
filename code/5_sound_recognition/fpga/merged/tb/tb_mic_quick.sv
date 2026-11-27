// -----------------------------------------------------------------------------
// tb_mic_quick  --  fast unit test of the NEW blocks only (seconds, not minutes)
//
//   1. inmp441_rx : two INMP441 models send random 24-bit words; every word
//                   (after the first, partial one) must come out bit-exact
//                   on sample_a / sample_b.
//   2. peak_reporter + uart_tx : three fake peaks and three fake direction
//                   results are pushed in, the UART lines are decoded and
//                   compared character by character (note line + DIR line).
//
//   No clk_wiz, no FFT IP, so it runs ~10 ms of sim time in a few seconds.
//   (The FFT chain itself is covered by tb_note_detector in sim_1.)
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_mic_quick;
    reg clk = 0;
    always #40.690 clk = ~clk;              // 12.288 MHz
    reg rst_n = 0;
    integer errors = 0;

    // =====================  1. I2S receiver  =====================
    wire sck, ws;
    reg  sd2 = 0, sd3 = 0;
    wire signed [23:0] sa, sb;
    wire sv;

    inmp441_rx dut_rx (
        .clk(clk), .rst_n(rst_n),
        .i2s_sck(sck), .i2s_ws(ws), .sd_a(sd2), .sd_b(sd3),
        .sample_a(sa), .sample_b(sb), .sample_valid(sv)
    );

    localparam NW = 20;
    reg [23:0] wa [0:NW-1];
    reg [23:0] wb [0:NW-1];
    integer    wi = -1, slot = 99;
    reg        ws_d = 1;

    initial begin : init_words
        integer k;
        for (k = 0; k < NW; k = k + 1) begin
            wa[k] = $urandom;
            wb[k] = $urandom;
        end
        wa[3] = 24'h800000;  wb[3] = 24'h7FFFFF;   // extremes
        wa[4] = 24'h000001;  wb[4] = 24'hFFFFFF;
    end

    // mic model: change SD 20 ns after each SCK falling edge
    always @(negedge sck) begin
        #20;
        if (ws_d && !ws) begin slot = 0; wi = wi + 1; end
        else               slot = slot + 1;
        ws_d = ws;
        if (slot >= 1 && slot <= 24 && wi >= 0 && wi < NW) begin
            sd2 = wa[wi][24 - slot];
            sd3 = wb[wi][24 - slot];
        end else begin
            sd2 = 0; sd3 = 0;
        end
    end

    integer got = 0;
    always @(posedge clk) if (sv) begin
        // word index wi is the one just finished
        if (wi >= 1 && wi < NW) begin
            if (sa !== wa[wi] || sb !== wb[wi]) begin
                $display("I2S MISMATCH word %0d: got %h/%h expected %h/%h",
                         wi, sa, sb, wa[wi], wb[wi]);
                errors = errors + 1;
            end
            got = got + 1;
        end
    end

    // =====================  2. reporter + UART  =====================
    reg         pv = 0, psil = 0;
    reg  [11:0] pbin = 0;
    reg  [63:0] ppow = 0;
    wire        txd;

    reg         dv = 0, dint = 0;
    reg  [2:0]  dst = 0;
    reg  signed [15:0] dlag = 0;
    reg  signed [11:0] dang = 0;
    reg  [9:0]  dpk = 0;

    peak_reporter #(.LOG2N(12), .CLKS_PER_BIT(107)) dut_rep (
        .clk(clk), .rst_n(rst_n),
        .peak_valid(pv), .peak_bin(pbin), .peak_power(ppow), .silent(psil),
        .dir_valid(dv), .dir_status(dst), .dir_lag_q8(dlag), .dir_ang(dang),
        .dir_pk(dpk), .dir_int(dint),
        .uart_txd(txd)
    );

    // UART receiver -> one string per line (CR/LF stripped)
    string  cur = "", last_line = "";
    integer lines = 0;
    reg [7:0] ch;
    integer   b;
    initial forever begin
        @(negedge txd);
        repeat (53) @(posedge clk);
        if (txd !== 1'b0) continue;                 // glitch, not a start bit
        for (b = 0; b < 8; b = b + 1) begin
            repeat (107) @(posedge clk);
            ch[b] = txd;
        end
        repeat (107) @(posedge clk);
        if (txd !== 1'b1) begin $display("UART framing error"); errors = errors + 1; end
        if (ch == 8'h0A) begin
            last_line = cur; cur = ""; lines = lines + 1;
        end else if (ch != 8'h0D) begin
            cur = $sformatf("%s%c", cur, ch);
        end
    end

    task send_peak(input [11:0] bin, input [63:0] pw, input s, input string exp_line);
        integer n0;
        begin
            n0 = lines;
            @(posedge clk); pv <= 1; pbin <= bin; ppow <= pw; psil <= s;
            @(posedge clk); pv <= 0;
            wait (lines == n0 + 1);
            $display("UART: \"%s\"", last_line);
            if (last_line != exp_line) begin
                $display("      expected \"%s\"", exp_line);
                errors = errors + 1;
            end
        end
    endtask

    task send_dir(input [2:0] st, input signed [15:0] lag, input signed [11:0] ang,
                  input [9:0] pk, input im, input string exp_line);
        integer n0;
        begin
            n0 = lines;
            @(posedge clk); dv <= 1; dst <= st; dlag <= lag; dang <= ang; dpk <= pk; dint <= im;
            @(posedge clk); dv <= 0;
            wait (lines == n0 + 1);
            $display("UART: \"%s\"", last_line);
            if (last_line != exp_line) begin
                $display("      expected \"%s\"", exp_line);
                errors = errors + 1;
            end
        end
    endtask

    // =====================  sequence  =====================
    initial begin
        repeat (10) @(posedge clk);
        rst_n = 1;

        send_peak(12'd38,   64'h00000063A1F2C4E8, 1'b0,
                  "  445.3 Hz  bin   38  pow 00000063A1F2C4E8        ");
        send_peak(12'd7,    64'h0000000000123456, 1'b1,
                  "   82.0 Hz  bin    7  pow 0000000000123456  SILENT");
        send_peak(12'd2046, 64'hFEDCBA9876543210, 1'b0,
                  "23976.6 Hz  bin 2046  pow FEDCBA9876543210        ");

        // DIR lines: lag_q8 832 = 3.25 samples, angle 168 = 16.8 deg, ...
        send_dir(3'd0,  16'sd832,  12'sd168,  10'd431,  1'b0, "DIR lag +03.25 ang +16.8 pk 0.431 OK  sub");
        send_dir(3'd2, -16'sd3072, 12'sh800,  10'd87,  1'b1, "DIR lag -12.00 ang  ---- pk 0.087 INV int");
        send_dir(3'd1, -16'sd51,   -12'sd10,  10'd1000, 1'b0, "DIR lag -00.20 ang -01.0 pk 1.000 OUT sub");
        send_dir(3'd3,  16'sd384,  12'sd77,   10'd120,  1'b0, "DIR lag +01.50 ang +07.7 pk 0.120 AMB sub");
        send_dir(3'd4,  16'sd768,  12'sd158,  10'd999,  1'b0, "DIR lag +03.00 ang +15.8 pk 0.999 FEW sub");
        send_dir(3'd5, -16'sd1280, -12'sd265, 10'd59,   1'b0, "DIR lag -05.00 ang -26.5 pk 0.059 LOW sub");

        wait (wi >= NW);                             // all mic words sent
        repeat (300) @(posedge clk);
        $display("I2S: %0d words checked", got);
        if (got < NW - 2) begin $display("I2S: too few words"); errors = errors + 1; end

        if (errors == 0) $display("QUICK TEST PASSED");
        else             $display("QUICK TEST FAILED (%0d errors)", errors);
        $finish;
    end

    initial begin #50_000_000; $display("TIMEOUT"); $finish; end
endmodule

// -----------------------------------------------------------------------------
// tb_mic_reader  --  board-level test of mic_fft_board_top
//
//   Two INMP441 models (I2S, left slot, 24-bit, MSB one SCK after WS falls):
//     mic2 (sd_mic2) : 440   Hz sine, 0.8 FS   -> expect bin 38, "  445.3 Hz"
//     mic3 (sd_mic3) : 82.41 Hz sine, 0.8 FS   -> expect bin  7, "   82.0 Hz"
//   The model sends sample16 << 8, and the TB sets gain = 0, so the 16-bit
//   samples reaching the window stage are exactly round(0.8*32767*sin(...)).
//
//   A UART receiver decodes the DUT's text lines and prints them.
//   Runs FRAMES frames on mic2, flips sw[0], runs FRAMES on mic3.
//   Each frame is 85.3 ms of simulated time (~1 M clk cycles), so expect
//   this to take several minutes in xsim.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_mic_reader;
    localparam integer FRAMES = 3;
    localparam real    FS     = 48000.0;
    localparam real    PI     = 3.14159265358979;

    reg        clk_100 = 0;
    always #5 clk_100 = ~clk_100;

    reg        btn_rst = 1;
    reg  [6:0] sw      = 7'b0000000;         // mic2, gain 0, sub_ratio 0.1, dir sub mode
    wire       sck, ws, txd;
    wire [4:0] led;
    reg        sd2 = 0, sd3 = 0;

    mic_fft_board_top dut (
        .clk_100mhz(clk_100), .btn_rst(btn_rst), .sw(sw),
        .i2s_sck(sck), .i2s_ws(ws), .sd_mic2(sd2), .sd_mic3(sd3),
        .uart_txd(txd), .led(led),
        .D0_AN(), .D0_SEG(), .D1_AN(), .D1_SEG()
    );

    // ---------------- INMP441 models ----------------
    // On every SCK falling edge (+20 ns output delay): if WS just went low,
    // load a new left sample; then shift MSB first in slots 1..24.
    integer      n     = 0;      // sample index
    integer      slot  = 99;
    reg          ws_d  = 1;
    reg [23:0]   w2, w3;

    function automatic [23:0] tone24(input real f, input integer k);
        integer s16;
        begin
            s16    = $rtoi($floor(0.8 * 32767.0 * $sin(2.0*PI*f*k/FS) + 0.5));
            tone24 = s16 << 8;
        end
    endfunction

    always @(negedge sck) begin
        #20;
        if (ws_d && !ws) begin                  // WS fell: start of left word
            slot = 0;
            w2   = tone24(440.0, n);
            w3   = tone24(82.41, n);
            n    = n + 1;
        end else begin
            slot = slot + 1;
        end
        ws_d = ws;
        if (slot >= 1 && slot <= 24) begin
            sd2 = w2[24 - slot];
            sd3 = w3[24 - slot];
        end else begin
            sd2 = 1'b0;                         // tri-state + pull-down
            sd3 = 1'b0;
        end
    end

    // ---------------- UART receiver (uses the DUT clock, 107 clk/bit) ----
    wire uclk = dut.clk;
    reg [8*64-1:0] line;
    integer        nch = 0;
    integer        last_bin = -1;
    reg [7:0]      ch;
    integer        i;

    function automatic integer parse_bin(input [8*64-1:0] l, input integer len);
        // characters 16..19 of the line are the bin number
        integer j, v; reg [7:0] c;
        begin
            v = 0;
            for (j = 16; j <= 19; j = j + 1) begin
                c = l[8*(len-1-j) +: 8];
                if (c >= "0" && c <= "9") v = v*10 + (c - "0");
            end
            parse_bin = v;
        end
    endfunction

    initial begin
        forever begin
            @(negedge txd);
            repeat (53) @(posedge uclk);                    // to middle of start bit
            for (i = 0; i < 8; i = i + 1) begin
                repeat (107) @(posedge uclk);
                ch[i] = txd;
            end
            repeat (107) @(posedge uclk);                   // stop bit
            if (ch == 8'h0A) begin
                $display("[%0t ms] UART: %0s", $time/1000000, line[8*nch-1 -: 8*50]);
                // DIR lines (direction finding) start with 'D': not a note line
                if (line[8*(nch-1) +: 8] != "D") last_bin = parse_bin(line, nch);
                nch = 0; line = 0;
            end else begin
                line = {line[8*63-1:0], ch};
                nch  = nch + 1;
            end
        end
    end

    // ---------------- sequence ----------------
    integer errors = 0;
    initial begin
        #2000 btn_rst = 0;
        wait (led[4] === 1'b1);                             // MMCM locked
        $display("MMCM locked at %0t ns", $time);

        repeat (FRAMES * 4096) @(posedge ws);
        #10_000_000;                                        // let last line finish
        $display("mic2 (440 Hz): last bin = %0d (expect 38)", last_bin);
        if (last_bin != 38) errors = errors + 1;

        sw[0] = 1'b1;                                       // switch to mic3
        repeat (FRAMES * 4096) @(posedge ws);
        #10_000_000;
        $display("mic3 (82.41 Hz): last bin = %0d (expect 7)", last_bin);
        if (last_bin != 7) errors = errors + 1;

        if (led[2]) begin $display("sample overflow LED set"); errors = errors + 1; end
        if (led[3]) begin $display("FFT tlast error LED set"); errors = errors + 1; end

        if (errors == 0) $display("MIC READER TEST PASSED");
        else             $display("MIC READER TEST FAILED (%0d errors)", errors);
        $finish;
    end
endmodule

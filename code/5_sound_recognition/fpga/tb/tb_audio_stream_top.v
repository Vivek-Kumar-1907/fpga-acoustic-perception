`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// tb_audio_stream_top
//   Behavioural INMP441 (same model as tb_inmp441_i2s_master_rx) sends a known
//   word sequence; a UART receiver decodes uart_txd at 2 Mbaud and parses the
//   packets exactly like fpga_audio.py does.
//   Checks: header bytes, seq increments by 1, every 24-bit sample equals the
//   word the mic sent (after the first word, which precedes mic start-up),
//   no FIFO overflow.
// -----------------------------------------------------------------------------
module tb_audio_stream_top;
    localparam integer NWORDS   = 40;
    localparam integer NPKT     = 4;          // packets to check
    localparam integer SPP      = 128;
    localparam integer CPB      = 50;         // clocks per UART bit
    localparam real    T_DC     = 65.0;

    reg clk = 0, btn = 1;
    always #5 clk = ~clk;

    wire i2s_sck, i2s_ws, uart_txd;
    wire [4:0] led;
    tri0 sd2;
    wire sd3 = 1'b0;

    audio_stream_top #(.CLKS_PER_BIT(CPB), .SAMPLES_PER_PKT(SPP)) dut (
        .clk_100mhz(clk), .btn_rst(btn), .sw(4'b0000),
        .i2s_sck(i2s_sck), .i2s_ws(i2s_ws),
        .sd_mic2(sd2), .sd_mic3(sd3),
        .uart_txd(uart_txd), .led(led));

    // ---------------- test words ----------------
    reg [23:0] words [0:NWORDS-1];
    integer i;
    initial begin
        words[0] = 24'h7FFFFF; words[1] = 24'h800000; words[2] = 24'h000001;
        words[3] = 24'hFFFFFF; words[4] = 24'h123456; words[5] = 24'hA5A5A5;
        words[6] = 24'h5A5A5A; words[7] = 24'h000000;
        for (i = 8; i < NWORDS; i = i + 1) words[i] = $random;
    end

    // ---------------- INMP441 model (left channel) ----------------
    reg ws_now = 0;
    reg sd_drv = 1'bz;
    assign sd2 = sd_drv;
    integer bitidx = 99, word_tx = 0;
    reg started = 0, left_word = 0;

    always @(posedge i2s_sck) begin
        ws_now <= i2s_ws;
        if (i2s_ws != ws_now) begin
            bitidx    <= 0;
            left_word <= (i2s_ws == 1'b0);
            if (i2s_ws == 1'b0 && started) word_tx <= word_tx + 1;
            if (i2s_ws == 1'b0) started <= 1;
        end
    end
    always @(negedge i2s_sck) begin
        if (bitidx >= 0 && bitidx < 24 && left_word && started)
            sd_drv <= #(T_DC) words[word_tx % NWORDS][23 - bitidx];
        else
            sd_drv <= #(T_DC) 1'bz;
        if (bitidx < 99) bitidx <= bitidx + 1;
    end

    // ---------------- UART receiver (samples mid-bit) ----------------
    reg [7:0] rx_bytes [0:NPKT*(3+3*SPP)+16];
    integer   nbytes = 0;
    integer   b;
    reg [7:0] byte_v;
    initial begin
        forever begin
            @(negedge uart_txd);
            repeat (CPB / 2) @(posedge clk);
            if (uart_txd !== 1'b0) $display("WARN: false start bit at %0t", $time);
            for (b = 0; b < 8; b = b + 1) begin
                repeat (CPB) @(posedge clk);
                byte_v[b] = uart_txd;
            end
            repeat (CPB) @(posedge clk);
            if (uart_txd !== 1'b1) $display("ERROR: bad stop bit at %0t", $time);
            if (nbytes <= NPKT*(3+3*SPP)+16) rx_bytes[nbytes] = byte_v;
            nbytes = nbytes + 1;
        end
    end

    // ---------------- packet checker ----------------
    integer p, s, base, errors = 0, offset, nsmp;
    reg [23:0] got [0:NPKT*SPP-1];
    reg [23:0] exp_w;
    initial begin
        repeat (10) @(posedge clk);
        btn = 0;
        wait (nbytes >= NPKT * (3 + 3 * SPP));
        #1000;

        for (p = 0; p < NPKT; p = p + 1) begin
            base = p * (3 + 3 * SPP);
            if (rx_bytes[base] !== 8'hA5 || rx_bytes[base+1] !== 8'h5A) begin
                errors = errors + 1;
                $display("ERROR: packet %0d header %h %h", p, rx_bytes[base], rx_bytes[base+1]);
            end
            if (rx_bytes[base+2] !== p[7:0]) begin
                errors = errors + 1;
                $display("ERROR: packet %0d seq %0d", p, rx_bytes[base+2]);
            end
            for (s = 0; s < SPP; s = s + 1)
                got[p*SPP + s] = {rx_bytes[base+3+3*s+2], rx_bytes[base+3+3*s+1], rx_bytes[base+3+3*s]};
        end

        // The first sample(s) precede mic start-up; align on words[0], words[1].
        nsmp = NPKT * SPP;
        offset = -1;
        for (s = 0; s < 4; s = s + 1)
            if (offset < 0 && got[s] === words[0] && got[s+1] === words[1]) offset = s;
        if (offset < 0) begin
            errors = errors + 1;
            $display("ERROR: could not find the first test word in the stream");
        end else begin
            for (s = offset; s < nsmp; s = s + 1) begin
                exp_w = words[(s - offset) % NWORDS];
                if (got[s] !== exp_w) begin
                    errors = errors + 1;
                    if (errors < 10) $display("MISMATCH sample %0d: got %h expected %h", s, got[s], exp_w);
                end
            end
        end
        if (led[1]) begin
            errors = errors + 1;
            $display("ERROR: FIFO overflow");
        end

        $display("--------------------------------------------");
        $display("packets checked : %0d   samples checked : %0d   offset : %0d",
                 NPKT, nsmp - offset, offset);
        $display("errors          : %0d", errors);
        if (errors == 0) $display("RESULT: PASS");
        else             $display("RESULT: FAIL");
        $finish;
    end

    initial begin
        #40_000_000;
        $display("RESULT: FAIL (timeout) bytes=%0d", nbytes);
        $finish;
    end
endmodule

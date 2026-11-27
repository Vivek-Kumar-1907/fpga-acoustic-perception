`timescale 1ns / 1ps
// tb_mic_level_top: feeds a behavioural INMP441 on sd_mic2 with a constant
// amplitude per phase and checks the LED bar.
//   phase A: |x| = 2^19          -> msb 19, base 15 -> led = 00111
//   phase B: |x| = 2^22 (neg)    -> msb 22          -> led = 01111
//   phase C: x = 0 (dead mic)    -> all LEDs blink together
module tb_mic_level_top;
    reg clk = 0, btn = 1;
    reg [3:0] sw = 4'b0000;
    always #5 clk = ~clk;

    wire sck, ws, txd;
    wire [4:0] led;
    tri0 sd2;
    reg  sd_drv = 1'bz;
    assign sd2 = sd_drv;

    mic_level_top dut (.clk_100mhz(clk), .btn_rst(btn), .sw(sw),
        .i2s_sck(sck), .i2s_ws(ws), .sd_mic2(sd2), .sd_mic3(1'b0),
        .uart_txd(txd), .led(led));

    // behavioural INMP441, left channel, value = level
    reg [23:0] level = 24'h080000;            // 2^19
    reg ws_now = 0, left = 0;
    integer bitidx = 99;
    always @(posedge sck) begin
        ws_now <= ws;
        if (ws != ws_now) begin bitidx <= 0; left <= (ws == 1'b0); end
    end
    always @(negedge sck) begin
        if (bitidx < 24 && left) sd_drv <= #65 level[23 - bitidx];
        else                     sd_drv <= #65 1'bz;
        if (bitidx < 99) bitidx <= bitidx + 1;
    end

    integer errors = 0, toggles = 0;
    reg [4:0] last;
    task check(input [4:0] exp, input [8*8-1:0] name);
        begin
            if (led !== exp) begin errors = errors + 1;
                $display("FAIL %0s: led=%b expected %b", name, led, exp); end
            else $display("ok   %0s: led=%b", name, led);
        end
    endtask

    initial begin
        #200 btn = 0;
        #250_000_000;                          // > 2 windows of 0.1 s
        check(5'b00111, "A 2^19");
        level = 24'hC00000;                    // -2^22
        #250_000_000;
        check(5'b01111, "B -2^22");
        sw[1:0] = 2'b11;                       // base 9: msb 22 >= 9..17 -> all on
        #1000;  #20;
        check(5'b11111, "B sens3");
        sw[1:0] = 2'b00;
        level = 24'h000000;
        #250_000_000;
        last = led; toggles = 0;
        repeat (40) begin #10_000_000; if (led !== last) toggles = toggles + 1; last = led;
            if (led !== 5'b00000 && led !== 5'b11111) errors = errors + 1; end
        if (toggles >= 2) $display("ok   C dead mic: blinking (%0d toggles)", toggles);
        else begin errors = errors + 1; $display("FAIL C dead mic: no blink"); end
        if (errors == 0) $display("RESULT: PASS");
        else             $display("RESULT: FAIL (%0d errors)", errors);
        $finish;
    end
endmodule

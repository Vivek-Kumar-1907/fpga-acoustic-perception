`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// uart_tx  --  8N1 transmitter.
//   CLKS_PER_BIT = CLK_HZ / BAUD (100 MHz / 2 Mbaud = 50, exact).
//   Pulse `start` for one cycle while `busy` is low to send `data`.
// -----------------------------------------------------------------------------
module uart_tx #(
    parameter integer CLKS_PER_BIT = 50
) (
    input  wire       clk,
    input  wire       reset,
    input  wire       start,
    input  wire [7:0] data,
    output reg        tx,
    output wire       busy
);
    localparam integer CW = $clog2(CLKS_PER_BIT);

    reg [CW-1:0] clk_cnt;
    reg [3:0]    bit_idx;      // 0 = start bit, 1..8 = data, 9 = stop bit
    reg [8:0]    shifter;      // {data, start bit}
    reg          active;

    assign busy = active;

    always @(posedge clk) begin
        if (reset) begin
            tx      <= 1'b1;
            active  <= 1'b0;
            clk_cnt <= 0;
            bit_idx <= 0;
            shifter <= 9'h1FF;
        end else if (!active) begin
            tx <= 1'b1;
            if (start) begin
                active  <= 1'b1;
                shifter <= {data, 1'b0};
                tx      <= 1'b0;          // start bit
                clk_cnt <= 0;
                bit_idx <= 0;
            end
        end else if (clk_cnt == CLKS_PER_BIT - 1) begin
            clk_cnt <= 0;
            if (bit_idx == 4'd9) begin
                active <= 1'b0;           // stop bit finished
                tx     <= 1'b1;
            end else begin
                bit_idx <= bit_idx + 1'b1;
                shifter <= {1'b1, shifter[8:1]};
                tx      <= (bit_idx == 4'd8) ? 1'b1 : shifter[1];
            end
        end else begin
            clk_cnt <= clk_cnt + 1'b1;
        end
    end
endmodule

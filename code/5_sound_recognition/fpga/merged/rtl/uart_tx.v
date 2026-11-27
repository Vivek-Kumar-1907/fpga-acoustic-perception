// -----------------------------------------------------------------------------
// uart_tx  --  8N1 transmitter.
//   CLKS_PER_BIT = clk / baud.  12.288 MHz / 115200 = 106.67 -> 107
//   (actual 114 841 baud, 0.3 % off: well inside UART tolerance).
//   Pulse start with busy = 0; data is latched.
// -----------------------------------------------------------------------------
module uart_tx #(
    parameter CLKS_PER_BIT = 107
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] data,
    input  wire       start,
    output reg        busy,
    output reg        tx
);
    reg [15:0] clk_cnt;
    reg [3:0]  bit_idx;            // 0 = start bit, 1..8 = data, 9 = stop
    reg [9:0]  frame;              // {stop, data[7:0], start}

    always @(posedge clk) begin
        if (!rst_n) begin
            busy <= 1'b0; tx <= 1'b1; clk_cnt <= 0; bit_idx <= 0;
        end else if (!busy) begin
            tx <= 1'b1;
            if (start) begin
                frame   <= {1'b1, data, 1'b0};
                busy    <= 1'b1;
                clk_cnt <= 0;
                bit_idx <= 0;
                tx      <= 1'b0;                     // start bit right away
            end
        end else begin
            if (clk_cnt == CLKS_PER_BIT - 1) begin
                clk_cnt <= 0;
                if (bit_idx == 4'd9) begin
                    busy <= 1'b0;                    // stop bit done
                    tx   <= 1'b1;
                end else begin
                    bit_idx <= bit_idx + 1'b1;
                    tx      <= frame[bit_idx + 1];
                end
            end else begin
                clk_cnt <= clk_cnt + 1'b1;
            end
        end
    end
endmodule

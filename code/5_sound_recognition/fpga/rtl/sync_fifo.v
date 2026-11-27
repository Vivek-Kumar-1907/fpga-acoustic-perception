`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// sync_fifo  --  single-clock FIFO, block-RAM backed, first-word-fall-through.
//   rd_data is valid whenever `empty` is low; pulse `rd_en` to pop it.
//   A write while full is dropped and sets the sticky `overflow` flag.
// -----------------------------------------------------------------------------
module sync_fifo #(
    parameter integer WIDTH = 24,
    parameter integer DEPTH_LOG2 = 10
) (
    input  wire             clk,
    input  wire             reset,
    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    input  wire             rd_en,
    output reg  [WIDTH-1:0] rd_data,
    output wire             empty,
    output wire             full,
    output reg              overflow
);
    localparam integer DEPTH = 1 << DEPTH_LOG2;

    (* ram_style = "block" *) reg [WIDTH-1:0] mem [0:DEPTH-1];

    reg [DEPTH_LOG2:0] wr_ptr, rd_ptr;   // one extra bit for full/empty
    reg                out_valid;        // rd_data holds the head word

    wire ram_empty = (wr_ptr == rd_ptr);
    assign full  = (wr_ptr[DEPTH_LOG2] != rd_ptr[DEPTH_LOG2]) &&
                   (wr_ptr[DEPTH_LOG2-1:0] == rd_ptr[DEPTH_LOG2-1:0]);
    assign empty = !out_valid;

    // Load the output register from RAM when it is empty or being popped.
    wire load = !ram_empty && (!out_valid || rd_en);

    always @(posedge clk) begin
        if (wr_en && !full)
            mem[wr_ptr[DEPTH_LOG2-1:0]] <= wr_data;
        if (load)
            rd_data <= mem[rd_ptr[DEPTH_LOG2-1:0]];
    end

    always @(posedge clk) begin
        if (reset) begin
            wr_ptr    <= 0;
            rd_ptr    <= 0;
            out_valid <= 1'b0;
            overflow  <= 1'b0;
        end else begin
            if (wr_en) begin
                if (full) overflow <= 1'b1;
                else      wr_ptr   <= wr_ptr + 1'b1;
            end
            if (load) begin
                rd_ptr    <= rd_ptr + 1'b1;
                out_valid <= 1'b1;
            end else if (rd_en) begin
                out_valid <= 1'b0;
            end
        end
    end
endmodule

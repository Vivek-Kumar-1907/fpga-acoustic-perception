// -----------------------------------------------------------------------------
// xfft_0 BEHAVIOURAL STAND-IN  --  for Icarus Verilog / no-Vivado checks ONLY.
//
// Same ports as the Vivado-generated xfft_0 (see note_detector_top.v), but the
// transform is done in double precision and rounded to integers, so it is
// "ideal". Do NOT add this file to the Vivado project: there the real IP
// provides module xfft_0.
//
// Behaviour: collect N samples -> compute -> stream N bins in natural order.
// Latency/throughput differ from the real core; only the AXIS protocol and
// the numbers matter for the testbench.
// -----------------------------------------------------------------------------
module xfft_0 (
    input  wire        aclk,
    input  wire        aresetn,
    input  wire [7:0]  s_axis_config_tdata,
    input  wire        s_axis_config_tvalid,
    output wire        s_axis_config_tready,
    input  wire [31:0] s_axis_data_tdata,
    input  wire        s_axis_data_tvalid,
    output wire        s_axis_data_tready,
    input  wire        s_axis_data_tlast,
    output reg  [63:0] m_axis_data_tdata,
    output reg  [15:0] m_axis_data_tuser,
    output reg         m_axis_data_tvalid,
    input  wire        m_axis_data_tready,
    output reg         m_axis_data_tlast,
    output wire        event_frame_started,
    output reg         event_tlast_unexpected,
    output reg         event_tlast_missing,
    output wire        event_status_channel_halt,
    output wire        event_data_in_channel_halt,
    output wire        event_data_out_channel_halt
);
    localparam N = 4096, LOG2N = 12;

    real xr [0:N-1];
    real xi [0:N-1];
    reg  signed [28:0] out_re [0:N-1];
    reg  signed [28:0] out_im [0:N-1];

    localparam S_IN = 0, S_OUT = 1;
    reg        state;
    reg [12:0] cnt;
    reg        fwd;

    assign s_axis_config_tready       = 1'b1;
    assign s_axis_data_tready         = aresetn && (state == S_IN);
    assign event_frame_started        = 1'b0;
    assign event_status_channel_halt  = 1'b0;
    assign event_data_in_channel_halt = 1'b0;
    assign event_data_out_channel_halt= 1'b0;

    function integer bitrev(input integer v);
        integer b;
        begin
            bitrev = 0;
            for (b = 0; b < LOG2N; b = b + 1)
                if (v & (1 << b)) bitrev = bitrev | (1 << (LOG2N-1-b));
        end
    endfunction

    function integer rnd(input real v);       // round half away from zero
        rnd = (v >= 0.0) ? $rtoi(v + 0.5) : -$rtoi(-v + 0.5);
    endfunction

    task do_fft;
        integer i, j, len, half, k;
        real ang, wr, wi, tr, ti, ur, ui, t;
        begin
            for (i = 0; i < N; i = i + 1) begin      // bit-reverse permutation
                j = bitrev(i);
                if (j > i) begin
                    t = xr[i]; xr[i] = xr[j]; xr[j] = t;
                    t = xi[i]; xi[i] = xi[j]; xi[j] = t;
                end
            end
            for (len = 2; len <= N; len = len * 2) begin
                half = len / 2;
                for (i = 0; i < N; i = i + len)
                    for (k = 0; k < half; k = k + 1) begin
                        ang = (fwd ? -2.0 : 2.0) * 3.14159265358979323846 * k / len;
                        wr = $cos(ang); wi = $sin(ang);
                        tr = wr * xr[i+k+half] - wi * xi[i+k+half];
                        ti = wr * xi[i+k+half] + wi * xr[i+k+half];
                        ur = xr[i+k]; ui = xi[i+k];
                        xr[i+k]      = ur + tr;  xi[i+k]      = ui + ti;
                        xr[i+k+half] = ur - tr;  xi[i+k+half] = ui - ti;
                    end
            end
            for (i = 0; i < N; i = i + 1) begin
                out_re[i] = rnd(xr[i]);
                out_im[i] = rnd(xi[i]);
            end
        end
    endtask

    always @(posedge aclk) begin
        if (!aresetn) begin
            state <= S_IN; cnt <= 0; fwd <= 1'b1;
            m_axis_data_tvalid <= 1'b0; m_axis_data_tlast <= 1'b0;
            event_tlast_unexpected <= 1'b0; event_tlast_missing <= 1'b0;
        end else begin
            event_tlast_unexpected <= 1'b0;
            event_tlast_missing    <= 1'b0;
            if (s_axis_config_tvalid) fwd <= s_axis_config_tdata[0];

            case (state)
            S_IN: if (s_axis_data_tvalid) begin
                xr[cnt] = $itor($signed(s_axis_data_tdata[15:0]));
                xi[cnt] = $itor($signed(s_axis_data_tdata[31:16]));
                if (s_axis_data_tlast && cnt != N-1) event_tlast_unexpected <= 1'b1;
                if (!s_axis_data_tlast && cnt == N-1) event_tlast_missing  <= 1'b1;
                if (cnt == N-1) begin
                    do_fft;
                    cnt   <= 0;
                    state <= S_OUT;
                end else
                    cnt <= cnt + 1;
            end
            S_OUT: if (!m_axis_data_tvalid || m_axis_data_tready) begin
                if (cnt == N) begin
                    m_axis_data_tvalid <= 1'b0;
                    m_axis_data_tlast  <= 1'b0;
                    cnt   <= 0;
                    state <= S_IN;
                end else begin
                    m_axis_data_tdata  <= {{3{out_im[cnt][28]}}, out_im[cnt],
                                           {3{out_re[cnt][28]}}, out_re[cnt]};
                    m_axis_data_tuser  <= cnt[11:0];
                    m_axis_data_tvalid <= 1'b1;
                    m_axis_data_tlast  <= (cnt == N-1);
                    cnt <= cnt + 1;
                end
            end
            endcase
        end
    end
endmodule

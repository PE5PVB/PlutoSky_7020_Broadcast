// SPDX-License-Identifier: Apache-2.0
// tb_drm_mux - the exciter with control bit 4 (0x64 bit 4): the I/Q from the DMA path (dma_i/dma_q) goes through the same gain, level
// and correction as the OFDM signal. Checks i_out/q_out == (sat(dma << gain) * level) >>> 16 for one fixed delay, while dma_i/dma_q
// change (a ramp and a sign change), and that with bit 4 cleared the output no longer follows dma_i/dma_q.
`timescale 1ns/1ps
module tb_drm_mux;
    localparam integer GSH = 1;              // gain 2^1
    localparam integer LEVEL = 32768;        // carrier level 0.5
    reg l_clk = 0, s_clk = 0, rstn = 0;
    always #40.69 l_clk = ~l_clk;
    always #5 s_clk = ~s_clk;

    reg [6:0] awaddr = 0, araddr = 0; reg awvalid = 0, wvalid = 0, arvalid = 0; reg [31:0] wdata = 0;
    wire awready, wready, bvalid, arready, rvalid; wire [1:0] bresp, rresp; wire [31:0] rdata;
    wire signed [15:0] i_out, q_out;
    reg signed [15:0] di = 0, dq = 0;
    skypluto_wfm_exciter #(.LUT_FILE("../../hdl/library/skypluto_wfm/data/sine_lut.mem")) dut (
        .l_clk(l_clk), .l_clk_resetn(rstn),
        .i2s_in_bclk(1'b0), .i2s_in_lrclk(1'b0), .i2s_in_data(1'b0),
        .dac_enable_i0(1'b1), .i_out(i_out), .q_out(q_out), .dma_i(di), .dma_q(dq),
        .s_axi_aclk(s_clk), .s_axi_aresetn(rstn),
        .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(araddr), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1),
        .rx1_i_in(16'sd0), .rx1_q_in(16'sd0), .rx1_i_out(), .rx1_q_out());
    defparam dut.u_ups.COEF_FILE = "../../hdl/library/skypluto_wfm/data/interp_coefs.mem";

    task axi_wr(input [6:0] a, input [31:0] d);
        begin
            @(posedge s_clk); #1 awaddr = a; wdata = d; awvalid = 1; wvalid = 1;
            @(posedge s_clk); while (!bvalid) @(posedge s_clk);
            #1 awvalid = 0; wvalid = 0;
            @(posedge s_clk);
        end
    endtask

    function signed [15:0] sat16(input signed [31:0] v);
        sat16 = (v > 32767) ? 16'sd32767 : (v < -32768) ? -16'sd32768 : v[15:0];
    endfunction
    reg signed [15:0] hi [0:15], hq [0:15];
    integer bad [0:15]; integer checked = 0, d, j, best, nbest;
    initial for (d = 0; d < 16; d = d + 1) begin bad[d] = 0; hi[d] = 0; hq[d] = 0; end
    reg checking = 0;
    always @(posedge l_clk) if (checking) begin
        for (j = 15; j > 0; j = j - 1) begin hi[j] = hi[j-1]; hq[j] = hq[j-1]; end
        hi[0] = (sat16($signed(di) <<< GSH) * LEVEL) >>> 16;
        hq[0] = (sat16($signed(dq) <<< GSH) * LEVEL) >>> 16;
        checked = checked + 1;
        for (d = 0; d < 16; d = d + 1) if (i_out !== hi[d] || q_out !== hq[d]) bad[d] = bad[d] + 1;
    end

    integer t = 0, diff_after = 0;
    initial begin
        #300 rstn = 1;
        #2000;
        axi_wr(7'h08, LEVEL);                         // carrier level
        axi_wr(7'h00, 32'd1);                         // enable
        axi_wr(7'h64, 32'd1 | (GSH << 2) | 32'd16);   // DAB mode, gain, I/Q from the DMA path
        repeat (2000) @(posedge l_clk);
        checking = 1;
        // a ramp and a sign change; new values every 4 clocks as the DMA path delivers (a sample every 4 clocks)
        for (t = 0; t < 40000; t = t + 1) begin
            @(posedge l_clk);
            if (t % 4 == 0) begin
                di = (t / 4) * 3 - 14000;
                dq = ((t / 4) % 2) ? -(t / 4) * 2 : (t / 4) * 2 + 100;
            end
        end
        checking = 0;
        best = 0; nbest = bad[0];
        for (d = 1; d < 16; d = d + 1) if (bad[d] < nbest) begin nbest = bad[d]; best = d; end
        $display("DRMMUX: %0d samples checked, best delay %0d with %0d mismatches", checked, best, nbest);
        // bit 4 cleared: the output must no longer follow the DMA input
        axi_wr(7'h64, 32'd1 | (GSH << 2));
        repeat (200) @(posedge l_clk);
        diff_after = 0;
        for (t = 0; t < 2000; t = t + 1) begin
            @(posedge l_clk);
            di = (t % 7) * 1000; dq = -((t % 5) * 1000);
            if (i_out !== ((sat16($signed(di) <<< GSH) * LEVEL) >>> 16)) diff_after = diff_after + 1;
        end
        $display("DRMMUX: with bit 4 cleared %0d of 2000 samples differ from the DMA input (expected: nearly all)", diff_after);
        if (nbest == 0 && checked > 30000 && diff_after > 1500) $display("DRMMUX: PASS");
        else $display("DRMMUX: FAIL");
        $finish;
    end
endmodule

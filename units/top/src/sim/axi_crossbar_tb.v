// DI-OWAS: power-up test for the system AXI crossbar (vendor/verilog-axi with
// units/top/verilog-axi.patch applied, which removes all register init values).
//
// The crossbar is configured like the one in diowas_top.v (5x5, all register
// slices bypassed, 1 thread / 1 outstanding transaction per port, ID widths
// 4 -> 8); the address map is a simple 64 KiB-per-slave map. Every master
//   1. writes to an unmapped address (W before AW) and expects DECERR,
//   2. reads from an unmapped address and expects DECERR,
//   3. writes and reads back its own slot in every slave, with the write data
//      presented before, after and together with the write address.
// All masters run concurrently. Run it under Verilator with random register
// power-up values (see "make sim_axi_crossbar"): with ASIC flops nothing may
// depend on initial values, only on reset.
//
// Ends with $finish on success and $fatal on a data/response error or a hang.

`timescale 1ns/1ps

module axi_crossbar_tb;

localparam S = 5, M = 5, DW = 32, AW = 32, SW = 4, SID = 4, MID = 8;
localparam NWR = 12;              // transactions per (master, slave) pair
localparam TIMEOUT_NS = 2000000;  // everything is done after ~150 us

reg clk = 1'b0, rst = 1'b1;
always #5 clk = ~clk;

// master side (crossbar slave interfaces)
reg  [S*SID-1:0] s_awid = 0, s_arid = 0;
reg  [S*AW-1:0]  s_awaddr = 0, s_araddr = 0;
reg  [S*DW-1:0]  s_wdata = 0;
reg  [S*SW-1:0]  s_wstrb = 0;
reg  [S-1:0]     s_awvalid = 0, s_wlast = 0, s_wvalid = 0, s_bready = 0, s_arvalid = 0, s_rready = 0;
wire [S-1:0]     s_awready, s_wready, s_bvalid, s_arready, s_rlast, s_rvalid;
wire [S*SID-1:0] s_bid, s_rid;
wire [S*2-1:0]   s_bresp, s_rresp;
wire [S*DW-1:0]  s_rdata;

// slave side (crossbar master interfaces)
wire [M*MID-1:0] m_awid, m_bid, m_arid, m_rid;
wire [M*AW-1:0]  m_awaddr, m_araddr;
wire [M*8-1:0]   m_awlen, m_arlen;
wire [M*3-1:0]   m_awsize, m_awprot, m_arsize, m_arprot;
wire [M*2-1:0]   m_awburst, m_bresp, m_arburst, m_rresp;
wire [M*4-1:0]   m_awcache, m_arcache;
wire [M*DW-1:0]  m_wdata, m_rdata;
wire [M*SW-1:0]  m_wstrb;
wire [M-1:0]     m_awlock, m_awvalid, m_awready, m_wlast, m_wvalid, m_wready, m_bvalid, m_bready;
wire [M-1:0]     m_arlock, m_arvalid, m_arready, m_rlast, m_rvalid, m_rready;

axi_crossbar #(
    .S_COUNT(S), .M_COUNT(M), .DATA_WIDTH(DW), .ADDR_WIDTH(AW), .STRB_WIDTH(SW),
    .S_ID_WIDTH(SID), .M_ID_WIDTH(MID),
    .S_THREADS({S{32'd1}}), .S_ACCEPT({S{32'd1}}), .M_REGIONS(1),
    .M_BASE_ADDR({32'h0004_0000, 32'h0003_0000, 32'h0002_0000, 32'h0001_0000, 32'h0000_0000}),
    .M_ADDR_WIDTH({M{32'd16}}),
    .M_CONNECT_READ({M{{S{1'b1}}}}), .M_CONNECT_WRITE({M{{S{1'b1}}}}),
    .M_ISSUE({M{32'd1}}), .M_SECURE({M{1'b0}}),
    .S_AW_REG_TYPE({S{2'd0}}), .S_W_REG_TYPE({S{2'd0}}), .S_B_REG_TYPE({S{2'd0}}),
    .S_AR_REG_TYPE({S{2'd0}}), .S_R_REG_TYPE({S{2'd0}}),
    .M_AW_REG_TYPE({M{2'd0}}), .M_W_REG_TYPE({M{2'd0}}), .M_B_REG_TYPE({M{2'd0}}),
    .M_AR_REG_TYPE({M{2'd0}}), .M_R_REG_TYPE({M{2'd0}})
) dut (
    .clk(clk), .rst(rst),
    .s_axi_awid(s_awid), .s_axi_awaddr(s_awaddr), .s_axi_awlen({S{8'd0}}), .s_axi_awsize({S{3'd2}}),
    .s_axi_awburst({S{2'b01}}), .s_axi_awlock({S{1'b0}}), .s_axi_awcache({S{4'd3}}), .s_axi_awprot({S{3'd0}}),
    .s_axi_awqos({S{4'd0}}), .s_axi_awuser({S{1'b0}}), .s_axi_awvalid(s_awvalid), .s_axi_awready(s_awready),
    .s_axi_wdata(s_wdata), .s_axi_wstrb(s_wstrb), .s_axi_wlast(s_wlast), .s_axi_wuser({S{1'b0}}),
    .s_axi_wvalid(s_wvalid), .s_axi_wready(s_wready),
    .s_axi_bid(s_bid), .s_axi_bresp(s_bresp), .s_axi_buser(), .s_axi_bvalid(s_bvalid), .s_axi_bready(s_bready),
    .s_axi_arid(s_arid), .s_axi_araddr(s_araddr), .s_axi_arlen({S{8'd0}}), .s_axi_arsize({S{3'd2}}),
    .s_axi_arburst({S{2'b01}}), .s_axi_arlock({S{1'b0}}), .s_axi_arcache({S{4'd3}}), .s_axi_arprot({S{3'd0}}),
    .s_axi_arqos({S{4'd0}}), .s_axi_aruser({S{1'b0}}), .s_axi_arvalid(s_arvalid), .s_axi_arready(s_arready),
    .s_axi_rid(s_rid), .s_axi_rdata(s_rdata), .s_axi_rresp(s_rresp), .s_axi_rlast(s_rlast), .s_axi_ruser(),
    .s_axi_rvalid(s_rvalid), .s_axi_rready(s_rready),
    .m_axi_awid(m_awid), .m_axi_awaddr(m_awaddr), .m_axi_awlen(m_awlen), .m_axi_awsize(m_awsize),
    .m_axi_awburst(m_awburst), .m_axi_awlock(m_awlock), .m_axi_awcache(m_awcache), .m_axi_awprot(m_awprot),
    .m_axi_awqos(), .m_axi_awregion(), .m_axi_awuser(), .m_axi_awvalid(m_awvalid), .m_axi_awready(m_awready),
    .m_axi_wdata(m_wdata), .m_axi_wstrb(m_wstrb), .m_axi_wlast(m_wlast), .m_axi_wuser(),
    .m_axi_wvalid(m_wvalid), .m_axi_wready(m_wready),
    .m_axi_bid(m_bid), .m_axi_bresp(m_bresp), .m_axi_buser({M{1'b0}}), .m_axi_bvalid(m_bvalid), .m_axi_bready(m_bready),
    .m_axi_arid(m_arid), .m_axi_araddr(m_araddr), .m_axi_arlen(m_arlen), .m_axi_arsize(m_arsize),
    .m_axi_arburst(m_arburst), .m_axi_arlock(m_arlock), .m_axi_arcache(m_arcache), .m_axi_arprot(m_arprot),
    .m_axi_arqos(), .m_axi_arregion(), .m_axi_aruser(), .m_axi_arvalid(m_arvalid), .m_axi_arready(m_arready),
    .m_axi_rid(m_rid), .m_axi_rdata(m_rdata), .m_axi_rresp(m_rresp), .m_axi_rlast(m_rlast), .m_axi_ruser({M{1'b0}}),
    .m_axi_rvalid(m_rvalid), .m_axi_rready(m_rready)
);

// slaves: verilog-axi RAMs
genvar g;
generate for (g = 0; g < M; g = g + 1) begin : ram
    axi_ram #(.DATA_WIDTH(DW), .ADDR_WIDTH(16), .STRB_WIDTH(SW), .ID_WIDTH(MID)) u_ram (
        .clk(clk), .rst(rst),
        .s_axi_awid(m_awid[g*MID +: MID]), .s_axi_awaddr(m_awaddr[g*AW +: 16]), .s_axi_awlen(m_awlen[g*8 +: 8]),
        .s_axi_awsize(m_awsize[g*3 +: 3]), .s_axi_awburst(m_awburst[g*2 +: 2]), .s_axi_awlock(m_awlock[g]),
        .s_axi_awcache(m_awcache[g*4 +: 4]), .s_axi_awprot(m_awprot[g*3 +: 3]),
        .s_axi_awvalid(m_awvalid[g]), .s_axi_awready(m_awready[g]),
        .s_axi_wdata(m_wdata[g*DW +: DW]), .s_axi_wstrb(m_wstrb[g*SW +: SW]), .s_axi_wlast(m_wlast[g]),
        .s_axi_wvalid(m_wvalid[g]), .s_axi_wready(m_wready[g]),
        .s_axi_bid(m_bid[g*MID +: MID]), .s_axi_bresp(m_bresp[g*2 +: 2]), .s_axi_bvalid(m_bvalid[g]), .s_axi_bready(m_bready[g]),
        .s_axi_arid(m_arid[g*MID +: MID]), .s_axi_araddr(m_araddr[g*AW +: 16]), .s_axi_arlen(m_arlen[g*8 +: 8]),
        .s_axi_arsize(m_arsize[g*3 +: 3]), .s_axi_arburst(m_arburst[g*2 +: 2]), .s_axi_arlock(m_arlock[g]),
        .s_axi_arcache(m_arcache[g*4 +: 4]), .s_axi_arprot(m_arprot[g*3 +: 3]),
        .s_axi_arvalid(m_arvalid[g]), .s_axi_arready(m_arready[g]),
        .s_axi_rid(m_rid[g*MID +: MID]), .s_axi_rdata(m_rdata[g*DW +: DW]), .s_axi_rresp(m_rresp[g*2 +: 2]),
        .s_axi_rlast(m_rlast[g]), .s_axi_rvalid(m_rvalid[g]), .s_axi_rready(m_rready[g])
    );
end endgenerate

integer errors = 0;
reg [S-1:0] done = 0;

function [31:0] pattern(input integer mst, input integer slv, input integer k);
    pattern = {mst[7:0], slv[7:0], k[15:0]} ^ 32'hA5C3_0F96;
endfunction

// one behavioural AXI master per crossbar slave interface
generate for (g = 0; g < S; g = g + 1) begin : mst
    integer slv, k, gap;
    reg [31:0] addr;

    // handshakes sampled at the falling edge, i.e. what the next rising edge acts on
    reg aw_hs = 0, w_hs = 0, b_hs = 0, ar_hs = 0, r_hs = 0;
    reg [1:0] b_resp_q, r_resp_q;
    reg [SID-1:0] b_id_q, r_id_q;
    reg [DW-1:0] r_data_q;
    always @(negedge clk) begin
        aw_hs = s_awvalid[g] && s_awready[g];
        w_hs  = s_wvalid[g]  && s_wready[g];
        b_hs  = s_bvalid[g]  && s_bready[g];
        ar_hs = s_arvalid[g] && s_arready[g];
        r_hs  = s_rvalid[g]  && s_rready[g];
        if (b_hs) begin b_resp_q = s_bresp[g*2 +: 2]; b_id_q = s_bid[g*SID +: SID]; end
        if (r_hs) begin r_resp_q = s_rresp[g*2 +: 2]; r_id_q = s_rid[g*SID +: SID]; r_data_q = s_rdata[g*DW +: DW]; end
    end

    // single-beat write; mode 0: AW first, 1: W first, 2: both together
    task automatic do_write(input [31:0] a, input [SID-1:0] id, input [31:0] data, input integer mode);
        reg aw_pend, w_pend;
        begin
            s_awid[g*SID +: SID] <= id;
            s_awaddr[g*AW +: AW] <= a;
            s_wdata[g*DW +: DW]  <= data;
            s_wstrb[g*SW +: SW]  <= 4'hf;
            s_wlast[g]           <= 1'b1;
            aw_pend = 1'b1;
            w_pend  = 1'b1;
            if (mode != 1) s_awvalid[g] <= 1'b1;
            if (mode != 0) s_wvalid[g]  <= 1'b1;
            gap = (mode == 2) ? 0 : 3;
            while (aw_pend || w_pend) begin
                @(posedge clk);
                if (aw_hs && aw_pend) begin aw_pend = 1'b0; s_awvalid[g] <= 1'b0; end
                if (w_hs && w_pend) begin w_pend = 1'b0; s_wvalid[g] <= 1'b0; end
                if (gap > 0) begin
                    gap = gap - 1;
                    if (gap == 0 && mode == 1 && aw_pend) s_awvalid[g] <= 1'b1;
                    if (gap == 0 && mode == 0 && w_pend)  s_wvalid[g]  <= 1'b1;
                end
            end
            s_bready[g] <= 1'b1;
            do @(posedge clk); while (!b_hs);
            s_bready[g] <= 1'b0;
        end
    endtask

    task automatic do_read(input [31:0] a, input [SID-1:0] id);
        begin
            s_arid[g*SID +: SID] <= id;
            s_araddr[g*AW +: AW] <= a;
            s_arvalid[g] <= 1'b1;
            do @(posedge clk); while (!ar_hs);
            s_arvalid[g] <= 1'b0;
            s_rready[g] <= 1'b1;
            do @(posedge clk); while (!r_hs);
            s_rready[g] <= 1'b0;
        end
    endtask

    initial begin
        @(negedge rst);
        repeat (2 + g) @(posedge clk);

        // decode errors must complete and must not block the port afterwards
        do_write(32'h3000_0000, 4'hf, 32'hdead_beef, 1);
        if (b_resp_q != 2'b11 || b_id_q != 4'hf) begin
            $display("ERROR: m%0d decode-error write: bresp=%0d bid=%0d", g, b_resp_q, b_id_q);
            errors = errors + 1;
        end
        do_read(32'h3000_0000, 4'he);
        if (r_resp_q != 2'b11 || r_id_q != 4'he) begin
            $display("ERROR: m%0d decode-error read: rresp=%0d rid=%0d", g, r_resp_q, r_id_q);
            errors = errors + 1;
        end

        for (k = 0; k < NWR; k = k + 1) begin
            for (slv = 0; slv < M; slv = slv + 1) begin
                addr = (slv << 16) | (g << 8) | (k << 2);
                do_write(addr, k[SID-1:0], pattern(g, slv, k), (k + slv + g) % 3);
                if (b_resp_q != 2'b00 || b_id_q != k[SID-1:0]) begin
                    $display("ERROR: m%0d->s%0d k=%0d: bresp=%0d bid=%0d", g, slv, k, b_resp_q, b_id_q);
                    errors = errors + 1;
                end
                do_read(addr, k[SID-1:0]);
                if (r_data_q !== pattern(g, slv, k) || r_resp_q != 2'b00 || r_id_q != k[SID-1:0]) begin
                    $display("ERROR: m%0d<-s%0d k=%0d: rdata=%h (exp %h) rresp=%0d rid=%0d",
                             g, slv, k, r_data_q, pattern(g, slv, k), r_resp_q, r_id_q);
                    errors = errors + 1;
                end
            end
        end
        done[g] = 1'b1;
    end
end endgenerate

initial begin
    repeat (5) @(posedge clk);
    rst <= 1'b0;
    fork
        wait (&done);
        #(TIMEOUT_NS);
    join_any
    if (!(&done)) begin
        $display("TB: HANG, masters finished: %b", done);
        $display("  s: awv=%b awr=%b wv=%b wr=%b bv=%b br=%b arv=%b arr=%b rv=%b rr=%b",
                 s_awvalid, s_awready, s_wvalid, s_wready, s_bvalid, s_bready, s_arvalid, s_arready, s_rvalid, s_rready);
        $display("  m: awv=%b awr=%b wv=%b wr=%b bv=%b br=%b arv=%b arr=%b rv=%b rr=%b",
                 m_awvalid, m_awready, m_wvalid, m_wready, m_bvalid, m_bready, m_arvalid, m_arready, m_rvalid, m_rready);
        $fatal(1, "TB: FAILED (hang)");
    end else if (errors != 0) begin
        $fatal(1, "TB: FAILED (%0d errors)", errors);
    end else begin
        $display("TB: PASSED");
        $finish;
    end
end

endmodule

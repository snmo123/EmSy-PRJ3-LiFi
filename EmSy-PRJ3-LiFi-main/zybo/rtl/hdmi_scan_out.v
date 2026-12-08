// hdmi_scan_out.v - Zybo Z7-20 HDMI TX: 640x480 @ 60 Hz (25 MHz pixel clock) DVI output
//
//  PS (AXI-Lite) writes small memories; the PL draws the screen every frame, no frame buffer DMA.
//
//   +-------------------------------------------------------------+
//   |  16x16 scan map (28 px cells, 448x448)  | received 64x64    |
//   |  colour per cell written by the PS      | picture (x2)      |
//   |                                         | class colour box  |
//   |                                         | confidence bar    |
//   +-------------------------------------------------------------+
//
// Register map (byte offsets, 32-bit access) - must match zybo/sw/src/lifi_regs.h (HD_*)
//   0x000 ID 'HDMI' (R)        0x004 CTRL [0] enable [1] colour bar test (R/W, reset = 1)
//   0x008 STATUS (R) [0] hot-plug detect [1] MMCM locked [31:16] frame counter
//   0x00C CLASS_RGB [23:0] (R/W)   0x010 CONF [7:0] 0..255 (R/W)   0x014 VERSION (R)
//   0x400..0x7FC cell colour RGB444 [11:0], cell = row*16 + col (W)
//   0x800..0x9FC picture 64x64 1bpp, word = row*2 + half, bit31 = leftmost pixel (W)
//
// Clocks: s_axi_aclk (100 MHz FCLK0) -> MMCME2_BASE -> 25 MHz pixel, 125 MHz serial (DDR 10:1).
// The memories are written in the AXI clock and read asynchronously (LUTRAM) in the pixel clock;
// both clocks come from the same source, so Vivado times the crossing as related clocks.
// Define SIM to replace the Xilinx primitives (MMCM, OSERDESE2, OBUFDS) for iverilog.
`timescale 1ns / 1ps
`default_nettype none

module hdmi_scan_out #(
    parameter integer C_S_AXI_ADDR_WIDTH = 16
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 s_axi_aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi, ASSOCIATED_RESET s_axi_aresetn, FREQ_HZ 100000000" *)
    input  wire                          s_axi_aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 s_axi_aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                          s_axi_aresetn,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_awaddr,
    input  wire [                   2:0] s_axi_awprot,
    input  wire                          s_axi_awvalid,
    output wire                          s_axi_awready,
    input  wire [                  31:0] s_axi_wdata,
    input  wire [                   3:0] s_axi_wstrb,
    input  wire                          s_axi_wvalid,
    output wire                          s_axi_wready,
    output wire [                   1:0] s_axi_bresp,
    output reg                           s_axi_bvalid,
    input  wire                          s_axi_bready,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_araddr,
    input  wire [                   2:0] s_axi_arprot,
    input  wire                          s_axi_arvalid,
    output wire                          s_axi_arready,
    output reg  [                  31:0] s_axi_rdata,
    output wire [                   1:0] s_axi_rresp,
    output reg                           s_axi_rvalid,
    input  wire                          s_axi_rready,

    input  wire                          hdmi_hpd,
    output wire                          hdmi_clk_p,
    output wire                          hdmi_clk_n,
    output wire [                   2:0] hdmi_d_p,
    output wire [                   2:0] hdmi_d_n
`ifdef SIM
   ,output wire [                  29:0] sim_tmds,   // {ch2, ch1, ch0} 10-bit words
    output wire                          sim_pclk
`endif
);

    wire clk = s_axi_aclk;
    wire rst = ~s_axi_aresetn;

    // ======================= AXI-Lite registers =======================
    reg  [ 1:0] ctrl;
    reg  [23:0] class_rgb;
    reg  [ 7:0] conf;
    reg  [11:0] cell_mem [0:255];
    reg  [31:0] bmp_mem  [0:127];
    integer i;
    initial begin
        for (i = 0; i < 256; i = i + 1) cell_mem[i] = 12'h333;
        for (i = 0; i < 128; i = i + 1) bmp_mem[i] = 32'd0;
    end

    reg        aw_done, w_done;
    reg [11:0] awaddr_q;
    reg [31:0] wdata_q;
    assign s_axi_awready = ~aw_done;
    assign s_axi_wready  = ~w_done;
    assign s_axi_bresp   = 2'b00;
    assign s_axi_rresp   = 2'b00;
    wire do_write = aw_done & w_done & ~s_axi_bvalid;

    always @(posedge clk) begin
        if (rst) begin
            aw_done      <= 1'b0;
            w_done       <= 1'b0;
            s_axi_bvalid <= 1'b0;
            ctrl         <= 2'b01;
            class_rgb    <= 24'h202020;
            conf         <= 8'd0;
        end else begin
            if (s_axi_awvalid && !aw_done) begin
                aw_done  <= 1'b1;
                awaddr_q <= s_axi_awaddr[11:0];
            end
            if (s_axi_wvalid && !w_done) begin
                w_done  <= 1'b1;
                wdata_q <= s_axi_wdata;
            end
            if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 1'b0;
            if (do_write) begin
                aw_done      <= 1'b0;
                w_done       <= 1'b0;
                s_axi_bvalid <= 1'b1;
                if (awaddr_q[11:10] == 2'b01) begin
                    cell_mem[awaddr_q[9:2]] <= wdata_q[11:0];
                end else if (awaddr_q[11:9] == 3'b100) begin
                    bmp_mem[awaddr_q[8:2]] <= wdata_q;
                end else begin
                    case (awaddr_q[7:0])
                        8'h04: ctrl      <= wdata_q[1:0];
                        8'h0C: class_rgb <= wdata_q[23:0];
                        8'h10: conf      <= wdata_q[7:0];
                        default: ;
                    endcase
                end
            end
        end
    end

    // hot-plug detect and status into the AXI clock
    (* ASYNC_REG = "TRUE" *) reg [1:0] hpd_s, lock_s;
    reg [15:0] frame_cnt_axi;
    wire       locked;
    wire       vs_tick;           // one pclk-domain toggle per frame
    (* ASYNC_REG = "TRUE" *) reg [2:0] vs_s;
    always @(posedge clk) begin
        hpd_s  <= {hpd_s[0], hdmi_hpd};
        lock_s <= {lock_s[0], locked};
        vs_s   <= {vs_s[1:0], vs_tick};
        if (rst) frame_cnt_axi <= 16'd0;
        else if (vs_s[2] ^ vs_s[1]) frame_cnt_axi <= frame_cnt_axi + 16'd1;
    end

    assign s_axi_arready = ~s_axi_rvalid;
    always @(posedge clk) begin
        if (rst) begin
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;
        end else if (s_axi_rvalid) begin
            if (s_axi_rready) s_axi_rvalid <= 1'b0;
        end else if (s_axi_arvalid) begin
            s_axi_rvalid <= 1'b1;
            case (s_axi_araddr[11:0] & 12'hFFC)
                12'h000: s_axi_rdata <= 32'h48444D49;  // 'HDMI'
                12'h004: s_axi_rdata <= {30'd0, ctrl};
                12'h008: s_axi_rdata <= {frame_cnt_axi, 14'd0, lock_s[1], hpd_s[1]};
                12'h00C: s_axi_rdata <= {8'd0, class_rgb};
                12'h010: s_axi_rdata <= {24'd0, conf};
                12'h014: s_axi_rdata <= 32'h0001_0000;
                default: s_axi_rdata <= 32'd0;
            endcase
        end
    end

    // ======================= clocks =======================
    wire pclk, sclk;
`ifdef SIM
    reg sim_pclk_r = 1'b0;
    always #20 sim_pclk_r = ~sim_pclk_r;  // 25 MHz
    assign pclk     = sim_pclk_r;
    assign sclk     = 1'b0;
    assign locked   = 1'b1;
    assign sim_pclk = pclk;
`else
    wire clkfb, clk0_u, clk1_u;
    MMCME2_BASE #(
        .CLKIN1_PERIOD   (10.0),
        .DIVCLK_DIVIDE   (1),
        .CLKFBOUT_MULT_F (10.0),  // VCO 1000 MHz
        .CLKOUT0_DIVIDE_F(8.0),   // 125 MHz serial (DDR -> 250 Mbit/s per lane)
        .CLKOUT1_DIVIDE  (40)     // 25 MHz pixel
    ) mmcm_i (
        .CLKIN1(clk), .CLKFBIN(clkfb), .CLKFBOUT(clkfb), .CLKFBOUTB(),
        .CLKOUT0(clk0_u), .CLKOUT0B(), .CLKOUT1(clk1_u), .CLKOUT1B(),
        .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(locked), .PWRDWN(1'b0), .RST(rst)
    );
    BUFG bufg_s (.I(clk0_u), .O(sclk));
    BUFG bufg_p (.I(clk1_u), .O(pclk));
`endif

    // pixel-domain reset: held until the MMCM is locked
    (* ASYNC_REG = "TRUE" *) reg [3:0] prst_s = 4'hF;
    always @(posedge pclk or negedge locked) begin
        if (!locked) prst_s <= 4'hF;
        else         prst_s <= {prst_s[2:0], 1'b0};
    end
    wire prst = prst_s[3];

    // control registers into the pixel clock (quasi-static)
    (* ASYNC_REG = "TRUE" *) reg [1:0] ctrl_p0, ctrl_p1;
    always @(posedge pclk) begin
        ctrl_p0 <= ctrl;
        ctrl_p1 <= ctrl_p0;
    end

    // ======================= 640x480 timing =======================
    // H: 640 active, 16 front, 96 sync, 48 back (800)   V: 480, 10, 2, 33 (525), both sync negative
    reg [9:0] hc, vc;
    reg       vs_tog;
    always @(posedge pclk) begin
        if (prst) begin
            hc <= 10'd0;
            vc <= 10'd0;
            vs_tog <= 1'b0;
        end else if (hc == 10'd799) begin
            hc <= 10'd0;
            if (vc == 10'd524) begin
                vc <= 10'd0;
                vs_tog <= ~vs_tog;
            end else begin
                vc <= vc + 10'd1;
            end
        end else begin
            hc <= hc + 10'd1;
        end
    end
    assign vs_tick = vs_tog;

    // ======================= drawing =======================
    localparam [9:0] SX0 = 10'd16, SY0 = 10'd16, SCELL = 10'd28;   // scan map 448 x 448
    localparam [9:0] BX0 = 10'd496, BY0 = 10'd16;                 // picture 128 x 128
    localparam [9:0] CY0 = 10'd160, CY1 = 10'd224;                // class box
    localparam [9:0] FY0 = 10'd232, FY1 = 10'd248;                // confidence bar

    wire       de   = (hc < 10'd640) && (vc < 10'd480);
    wire       hs_n = ~((hc >= 10'd656) && (hc < 10'd752));
    wire       vs_n = ~((vc >= 10'd490) && (vc < 10'd492));

    wire       in_scan = (hc >= SX0) && (hc < SX0 + 10'd448) && (vc >= SY0) && (vc < SY0 + 10'd448);
    wire [9:0] sx = hc - SX0, sy = vc - SY0;
    // x / 28 = (x * 2341) >> 16, exact for x < 448
    wire [21:0] mx = sx * 12'd2341, my = sy * 12'd2341;
    wire [3:0] col = mx[19:16], row = my[19:16];
    wire [9:0] subx = sx - col * SCELL, suby = sy - row * SCELL;
    wire [11:0] cell_q = cell_mem[{row, col}];
    wire       grid = (subx == 10'd0) || (suby == 10'd0);

    wire       in_bmp = (hc >= BX0) && (hc < BX0 + 10'd128) && (vc >= BY0) && (vc < BY0 + 10'd128);
    wire [9:0] bx = hc - BX0, by = vc - BY0;
    wire [5:0] px = bx[6:1], py = by[6:1];
    wire [31:0] bmp_q = bmp_mem[{py, px[5]}];
    wire       bmp_bit = bmp_q[5'd31 - px[4:0]];

    wire       in_cls  = (hc >= BX0) && (hc < BX0 + 10'd128) && (vc >= CY0) && (vc < CY1);
    wire       in_conf = (hc >= BX0) && (hc < BX0 + 10'd128) && (vc >= FY0) && (vc < FY1);
    wire       conf_on = (bx < {3'd0, conf[7:1]});
    wire       frame_bmp = ((hc == BX0 - 10'd1) || (hc == BX0 + 10'd128)) && (vc >= BY0 - 10'd1) && (vc <= BY0 + 10'd128) ||
                           ((vc == BY0 - 10'd1) || (vc == BY0 + 10'd128)) && (hc >= BX0 - 10'd1) && (hc <= BX0 + 10'd128);

    reg [23:0] rgb;
    always @(*) begin
        if (ctrl_p1[1]) begin
            case (hc[9:7])  // 8 colour bars, 128 px each (5 visible)
                3'd0: rgb = 24'hFFFFFF;
                3'd1: rgb = 24'hFFFF00;
                3'd2: rgb = 24'h00FFFF;
                3'd3: rgb = 24'h00FF00;
                default: rgb = 24'hFF00FF;
            endcase
        end else if (in_scan) begin
            rgb = grid ? 24'h101010 : {cell_q[11:8], cell_q[11:8], cell_q[7:4], cell_q[7:4], cell_q[3:0], cell_q[3:0]};
        end else if (in_bmp) begin
            rgb = bmp_bit ? 24'hFFFFFF : 24'h000000;
        end else if (frame_bmp) begin
            rgb = 24'h808080;
        end else if (in_cls) begin
            rgb = class_rgb;
        end else if (in_conf) begin
            rgb = conf_on ? 24'h40D040 : 24'h303030;
        end else begin
            rgb = 24'h101828;
        end
        if (!ctrl_p1[0]) rgb = 24'h000000;
    end

    reg [23:0] rgb_q;
    reg        de_q, hs_q, vs_q;
    always @(posedge pclk) begin
        rgb_q <= de ? rgb : 24'd0;
        de_q  <= de;
        hs_q  <= hs_n;
        vs_q  <= vs_n;
    end

    // ======================= TMDS =======================
    wire [9:0] t0, t1, t2;
    tmds_encoder enc0 (.clk(pclk), .rst(prst), .d(rgb_q[7:0]),   .c0(hs_q), .c1(vs_q), .de(de_q), .q(t0)); // blue + sync
    tmds_encoder enc1 (.clk(pclk), .rst(prst), .d(rgb_q[15:8]),  .c0(1'b0), .c1(1'b0), .de(de_q), .q(t1)); // green
    tmds_encoder enc2 (.clk(pclk), .rst(prst), .d(rgb_q[23:16]), .c0(1'b0), .c1(1'b0), .de(de_q), .q(t2)); // red

`ifdef SIM
    assign sim_tmds   = {t2, t1, t0};
    assign hdmi_clk_p = pclk;
    assign hdmi_clk_n = ~pclk;
    assign hdmi_d_p   = 3'd0;
    assign hdmi_d_n   = 3'd7;
`else
    tmds_serializer ser0 (.pclk(pclk), .sclk(sclk), .rst(prst), .d(t0), .p(hdmi_d_p[0]), .n(hdmi_d_n[0]));
    tmds_serializer ser1 (.pclk(pclk), .sclk(sclk), .rst(prst), .d(t1), .p(hdmi_d_p[1]), .n(hdmi_d_n[1]));
    tmds_serializer ser2 (.pclk(pclk), .sclk(sclk), .rst(prst), .d(t2), .p(hdmi_d_p[2]), .n(hdmi_d_n[2]));
    tmds_serializer serc (.pclk(pclk), .sclk(sclk), .rst(prst), .d(10'b0000011111), .p(hdmi_clk_p), .n(hdmi_clk_n));
`endif

endmodule

// DVI 1.0 TMDS 8b/10b encoder (transition minimised + DC balanced), one word per pixel clock
module tmds_encoder (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] d,
    input  wire       c0,
    input  wire       c1,
    input  wire       de,
    output reg  [9:0] q
);
    wire [3:0] n1d = {3'd0, d[0]} + {3'd0, d[1]} + {3'd0, d[2]} + {3'd0, d[3]} +
                     {3'd0, d[4]} + {3'd0, d[5]} + {3'd0, d[6]} + {3'd0, d[7]};
    wire       use_xnor = (n1d > 4'd4) || ((n1d == 4'd4) && !d[0]);
    reg  [8:0] qm;
    integer b;
    always @(*) begin
        qm[0] = d[0];
        for (b = 1; b < 8; b = b + 1)
            qm[b] = use_xnor ? ~(qm[b-1] ^ d[b]) : (qm[b-1] ^ d[b]);
        qm[8] = ~use_xnor;
    end

    wire [3:0]        n1q  = {3'd0, qm[0]} + {3'd0, qm[1]} + {3'd0, qm[2]} + {3'd0, qm[3]} +
                             {3'd0, qm[4]} + {3'd0, qm[5]} + {3'd0, qm[6]} + {3'd0, qm[7]};
    wire signed [4:0] diff = $signed({1'b0, n1q}) - 5'sd4;  // (n1 - n0) / 2
    reg  signed [4:0] cnt;                                   // running disparity / 2

    always @(posedge clk) begin
        if (rst) begin
            q   <= 10'b1101010100;
            cnt <= 5'sd0;
        end else if (!de) begin
            cnt <= 5'sd0;
            case ({c1, c0})
                2'b00: q <= 10'b1101010100;
                2'b01: q <= 10'b0010101011;
                2'b10: q <= 10'b0101010100;
                default: q <= 10'b1010101011;
            endcase
        end else if ((cnt == 5'sd0) || (diff == 5'sd0)) begin
            q   <= {~qm[8], qm[8], qm[8] ? qm[7:0] : ~qm[7:0]};
            cnt <= qm[8] ? (cnt + diff) : (cnt - diff);
        end else if ((cnt > 5'sd0 && diff > 5'sd0) || (cnt < 5'sd0 && diff < 5'sd0)) begin
            q   <= {1'b1, qm[8], ~qm[7:0]};
            cnt <= cnt + {4'd0, qm[8]} - diff;
        end else begin
            q   <= {1'b0, qm[8], qm[7:0]};
            cnt <= cnt - {4'd0, ~qm[8]} + diff;
        end
    end
endmodule

`ifndef SIM
// 10:1 DDR serializer (OSERDESE2 master + slave) + TMDS_33 differential output, LSB first
module tmds_serializer (
    input  wire       pclk,
    input  wire       sclk,
    input  wire       rst,
    input  wire [9:0] d,
    output wire       p,
    output wire       n
);
    wire oq, s1, s2;
    OSERDESE2 #(
        .DATA_RATE_OQ("DDR"), .DATA_RATE_TQ("SDR"), .DATA_WIDTH(10),
        .SERDES_MODE("MASTER"), .TRISTATE_WIDTH(1), .TBYTE_CTL("FALSE"), .TBYTE_SRC("FALSE")
    ) master (
        .OQ(oq), .OFB(), .TQ(), .TFB(), .SHIFTOUT1(), .SHIFTOUT2(), .TBYTEOUT(),
        .CLK(sclk), .CLKDIV(pclk),
        .D1(d[0]), .D2(d[1]), .D3(d[2]), .D4(d[3]), .D5(d[4]), .D6(d[5]), .D7(d[6]), .D8(d[7]),
        .OCE(1'b1), .RST(rst), .SHIFTIN1(s1), .SHIFTIN2(s2),
        .T1(1'b0), .T2(1'b0), .T3(1'b0), .T4(1'b0), .TBYTEIN(1'b0), .TCE(1'b0)
    );
    OSERDESE2 #(
        .DATA_RATE_OQ("DDR"), .DATA_RATE_TQ("SDR"), .DATA_WIDTH(10),
        .SERDES_MODE("SLAVE"), .TRISTATE_WIDTH(1), .TBYTE_CTL("FALSE"), .TBYTE_SRC("FALSE")
    ) slave (
        .OQ(), .OFB(), .TQ(), .TFB(), .SHIFTOUT1(s1), .SHIFTOUT2(s2), .TBYTEOUT(),
        .CLK(sclk), .CLKDIV(pclk),
        .D1(1'b0), .D2(1'b0), .D3(d[8]), .D4(d[9]), .D5(1'b0), .D6(1'b0), .D7(1'b0), .D8(1'b0),
        .OCE(1'b1), .RST(rst), .SHIFTIN1(1'b0), .SHIFTIN2(1'b0),
        .T1(1'b0), .T2(1'b0), .T3(1'b0), .T4(1'b0), .TBYTEIN(1'b0), .TCE(1'b0)
    );
    OBUFDS #(.IOSTANDARD("TMDS_33")) obuf (.I(oq), .O(p), .OB(n));
endmodule
`endif

`default_nettype wire

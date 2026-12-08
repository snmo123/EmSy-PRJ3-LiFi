// xadc_sampler.v - XADC continuous conversion (single channel VAUX14 = Zybo JA1/JA7)
//
// DCLK 100 MHz, ADCCLK = 100/4 = 25 MHz, extended acquisition (10 ADCCLK) -> 32 ADCCLK per conversion
// -> about 781 kSPS. EOC drives DEN and CHANNEL drives DADDR (UG480 reference wiring).
// Input range: unipolar 0..1.0 V (VAUXP14 - VAUXN14). 12-bit result = DO[15:4].
`timescale 1ns / 1ps
`default_nettype none

module xadc_sampler (
    input  wire        clk,
    input  wire        rst,
    input  wire        vp_in,
    input  wire        vn_in,
    input  wire        vauxp14,
    input  wire        vauxn14,
    output reg  [11:0] raw,
    output reg         raw_valid
);

`ifdef SIM
    // in simulation lifi_rx_top uses its sim_raw input instead
    always @(posedge clk) begin
        raw       <= 12'd0;
        raw_valid <= 1'b0;
    end
`else
    wire        eoc;
    wire        drdy;
    wire [15:0] dout;
    wire [ 4:0] channel;

    XADC #(
        .INIT_40(16'h011E),  // ACQ=1 (extended settling), continuous (EC=0: 0x021E was event mode = no conversions), ch 0x1E = VAUX14
        .INIT_41(16'h3FFF),  // single channel mode, alarms/OT off, calibration on
        .INIT_42(16'h0400),  // ADCCLK = DCLK / 4
        .INIT_48(16'h0000),
        .INIT_49(16'h0000),
        .INIT_4A(16'h0000),
        .INIT_4B(16'h0000),
        .INIT_4C(16'h0000),
        .INIT_4D(16'h0000),
        .INIT_4E(16'h0000),
        .INIT_4F(16'h0000),
        .SIM_DEVICE("7SERIES")
    ) u_xadc (
        .CONVST      (1'b0),
        .CONVSTCLK   (1'b0),
        .DADDR       ({2'b00, channel}),
        .DCLK        (clk),
        .DEN         (eoc),
        .DI          (16'h0000),
        .DWE         (1'b0),
        .RESET       (rst),
        .VAUXN       ({1'b0, vauxn14, 14'd0}),
        .VAUXP       ({1'b0, vauxp14, 14'd0}),
        .VN          (vn_in),
        .VP          (vp_in),
        .ALM         (),
        .BUSY        (),
        .CHANNEL     (channel),
        .DO          (dout),
        .DRDY        (drdy),
        .EOC         (eoc),
        .EOS         (),
        .JTAGBUSY    (),
        .JTAGLOCKED  (),
        .JTAGMODIFIED(),
        .MUXADDR     (),
        .OT          ()
    );

    always @(posedge clk) begin
        raw_valid <= 1'b0;
        if (rst) begin
            raw <= 12'd0;
        end else if (drdy) begin
            raw       <= dout[15:4];
            raw_valid <= 1'b1;
        end
    end
`endif

endmodule

`default_nettype wire

// lifi_rx_top.v - Zybo PL optical receiver (module reference in the Vivado block design)
//
//  XADC(VAUX14) --+
//                 +- mux - LPF - fine tick sampler - lifi_rx_core - frame FIFO (4 x 64 B) - AXI-Lite - PS
//  test gen  -----+                                      |                 +- irq (FIFO not empty)
//                                                        +- capture buffer, 1024 samples (training / debug)
//
// Register map (byte offsets, 32-bit access) - must match zybo/sw/src/lifi_regs.h
//   0x000 ID 'LIFI'          0x004 VERSION          0x008 CTRL            0x00C TICK_DIV
//   0x010 THR_CFG            0x014 STATUS           0x018 SAMPLE          0x01C AMP
//   0x020..0x03C counters (FRAMES, ABORT, BADLEN, SFD, OVF, VIOL, BITS, RAW)
//   0x040 FIFO_INFO          0x044 FIFO_TS          0x048 FIFO_POP(W)     0x04C TIME_US
//   0x050 GEN_CTRL           0x054 GEN_LEVEL        0x058 GEN_NOISE       0x05C GEN_DIV
//   0x060 CAP_CTRL           0x064 CAP_WPTR         0x068 PERC_BIAS       0x06C SCRATCH
//   0x070 CAPS
//   0x100..0x13C head frame data (16 words, little-endian bytes)
//   0x200..0x27C perceptron weights w[0..31] (int8)
//   0x300..0x33C test generator buffer (16 words)
//   0x1000..0x1FFC capture buffer (1024 words, [15]=s [14]=bit [13]=locked [12]=in_frame [11:0]=x)
`timescale 1ns / 1ps
`default_nettype none

module lifi_rx_top #(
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

    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire                          irq,

    input  wire                          vp_in,
    input  wire                          vn_in,
    input  wire                          vauxp14,
    input  wire                          vauxn14,
`ifdef SIM
    input  wire [                  11:0] sim_raw,
    input  wire                          sim_raw_valid,
`endif
    output wire [                   3:0] dbg
);

    wire clk = s_axi_aclk;
    wire rst = ~s_axi_aresetn;

    // ======================= registers =======================
    reg  [31:0] ctrl;        // [0]en [1]fixed [2]invert [3]irq_en [4]dec_sel [6]loopback
    reg  [15:0] tick_div;
    reg  [31:0] thr_cfg;     // [11:0]fixed_thr [15:12]ema_k [27:16]min_amp
    reg  [15:0] gen_div;
    reg  [31:0] gen_level;   // [11:0]lo [27:16]hi
    reg  [ 7:0] gen_noise;   // [3:0]noise [7:4]isi_k
    reg  [15:0] perc_bias;
    reg  [31:0] scratch;
    reg  [31:0] cnt_frames, cnt_abort, cnt_badlen, cnt_sfd, cnt_ovf, cnt_viol, cnt_bits, cnt_raw;
    reg  [31:0] time_us;
    reg  [ 6:0] us_div;

    wire en       = ctrl[0];
    wire loopback = ctrl[6];

    // write strobes
    reg        cnt_clear;
    reg        fifo_pop;
    reg        gen_start;
    reg  [6:0] gen_nbytes;
    reg        gen_we;
    reg  [3:0] gen_waddr;
    reg [31:0] gen_wdata;
    reg        w_we;
    reg  [4:0] w_addr;
    reg  [7:0] w_data;
    reg        cap_arm, cap_manual, cap_on_sfd;

    // ======================= sample path =======================
    wire [11:0] xadc_raw;
    wire        xadc_valid;
    xadc_sampler u_xadc (
        .clk(clk), .rst(rst),
        .vp_in(vp_in), .vn_in(vn_in), .vauxp14(vauxp14), .vauxn14(vauxn14),
        .raw(xadc_raw), .raw_valid(xadc_valid)
    );

    wire [11:0] gen_raw;
    wire        gen_valid;
    wire        gen_busy;
    lifi_test_gen u_gen (
        .clk(clk), .rst(rst), .en(loopback),
        .gen_div(gen_div), .lvl_lo(gen_level[11:0]), .lvl_hi(gen_level[27:16]),
        .noise_bits(gen_noise[3:0]), .isi_k(gen_noise[7:4]),
        .start(gen_start), .nbytes(gen_nbytes),
        .buf_we(gen_we), .buf_addr(gen_waddr), .buf_data(gen_wdata),
        .busy(gen_busy), .raw(gen_raw), .raw_valid(gen_valid)
    );

`ifdef SIM
    wire [11:0] ext_raw   = sim_raw;
    wire        ext_valid = sim_raw_valid;
`else
    wire [11:0] ext_raw   = xadc_raw;
    wire        ext_valid = xadc_valid;
`endif
    wire [11:0] raw       = loopback ? gen_raw : ext_raw;
    wire        raw_valid = loopback ? gen_valid : ext_valid;

    // LPF: lpf += (raw*16 - lpf) / 4 (4 fractional bits); the PS software decoder reads this too
    reg        [15:0] lpf_q;
    wire signed [17:0] lpf_d = $signed({2'b00, raw, 4'd0}) - $signed({2'b00, lpf_q});
    wire signed [17:0] lpf_s = lpf_d >>> 2;
    always @(posedge clk) begin
        if (rst) lpf_q <= 16'd0;
        else if (raw_valid) lpf_q <= lpf_q + lpf_s[15:0];
    end

    // fine tick: 100 MHz / tick_div = 32 x bit rate
    reg [15:0] tcnt;
    reg        tick;
    reg [11:0] xs;
    always @(posedge clk) begin
        tick <= 1'b0;
        if (rst || !en) begin
            tcnt <= 16'd0;
            xs   <= 12'd0;
        end else if (tcnt + 16'd1 >= tick_div) begin
            tcnt <= 16'd0;
            tick <= 1'b1;
            xs   <= lpf_q[15:4];
        end else begin
            tcnt <= tcnt + 16'd1;
        end
    end

    // ======================= receiver core =======================
    wire [11:0] thr, amp;
    wire        locked, carrier, in_frame, s_lvl, bit_toggle;
    wire signed [15:0] perc_last;
    wire        fr_start, fr_byte_we, fr_end, fr_abort;
    wire [5:0]  fr_idx;
    wire [7:0]  fr_byte;
    wire        ev_sfd, ev_viol, ev_badlen, ev_bit;

    lifi_rx_core u_core (
        .clk(clk), .rst(rst), .tick(tick), .x(xs),
        .en(en), .fixed_mode(ctrl[1]), .fixed_thr(thr_cfg[11:0]), .ema_k(thr_cfg[15:12]),
        .invert(ctrl[2]), .min_amp(thr_cfg[27:16]), .dec_sel(ctrl[4]),
        .w_we(w_we), .w_addr(w_addr), .w_data(w_data), .bias(perc_bias),
        .thr(thr), .amp(amp), .locked(locked), .carrier(carrier), .in_frame(in_frame),
        .s(s_lvl), .bit_toggle(bit_toggle), .perc_last(perc_last),
        .fr_start(fr_start), .fr_byte_we(fr_byte_we), .fr_idx(fr_idx), .fr_byte(fr_byte),
        .fr_end(fr_end), .fr_abort(fr_abort),
        .ev_sfd(ev_sfd), .ev_viol(ev_viol), .ev_badlen(ev_badlen), .ev_bit(ev_bit)
    );

    // ======================= frame FIFO (4 slots x 64 B) =======================
    reg [31:0] fmem [0:63];        // {slot[1:0], word[3:0]}
    reg [ 5:0] slot_len  [0:3];
    reg        slot_abort[0:3];
    reg [31:0] slot_ts   [0:3];
    reg [ 1:0] wslot, rslot;
    reg [ 2:0] fcount;
    reg        dropping;
    reg [ 5:0] wbytes;
    wire       ffull = (fcount == 3'd4);

    always @(posedge clk) begin
        if (fr_byte_we && !dropping) begin
            case (fr_idx[1:0])
                2'd0: fmem[{wslot, fr_idx[5:2]}][ 7: 0] <= fr_byte;
                2'd1: fmem[{wslot, fr_idx[5:2]}][15: 8] <= fr_byte;
                2'd2: fmem[{wslot, fr_idx[5:2]}][23:16] <= fr_byte;
                default: fmem[{wslot, fr_idx[5:2]}][31:24] <= fr_byte;
            endcase
        end
    end

    reg [5:0] commit_len;
    reg       commit;
    reg       pop_ok;
    always @(posedge clk) begin
        if (rst) begin
            wslot    <= 2'd0;
            rslot    <= 2'd0;
            fcount   <= 3'd0;
            dropping <= 1'b0;
            wbytes   <= 6'd0;
        end else begin
            if (fr_start) begin
                dropping <= ffull;
                wbytes   <= 6'd0;
            end
            if (fr_byte_we) wbytes <= fr_idx + 6'd1;
            commit_len = fr_byte_we ? (fr_idx + 6'd1) : wbytes;
            commit     = fr_end && !dropping && (commit_len != 6'd0);
            pop_ok     = fifo_pop && (fcount != 3'd0);
            if (commit) begin
                slot_len[wslot]   <= commit_len;
                slot_abort[wslot] <= fr_abort;
                slot_ts[wslot]    <= time_us;
                wslot             <= wslot + 2'd1;
            end
            // count: commit (+1) and pop (-1) in the same cycle cancel
            if (commit && !pop_ok)      fcount <= fcount + 3'd1;
            else if (!commit && pop_ok) fcount <= fcount - 3'd1;
            if (pop_ok) rslot <= rslot + 2'd1;
        end
    end

    // ======================= capture buffer (1024 x 16) =======================
    reg [15:0] cmem [0:1023];
    reg [ 9:0] cap_wptr;
    reg        cap_armed, cap_trig, cap_done;
    reg [ 9:0] cap_post;
    reg        bit_seen;
    always @(posedge clk) begin
        if (ev_bit) bit_seen <= 1'b1;
        if (rst) begin
            cap_wptr  <= 10'd0;
            cap_armed <= 1'b0;
            cap_trig  <= 1'b0;
            cap_done  <= 1'b0;
            cap_post  <= 10'd0;
            bit_seen  <= 1'b0;
        end else begin
            if (cap_arm) begin
                cap_armed <= 1'b1;
                cap_trig  <= 1'b0;
                cap_done  <= 1'b0;
            end
            if (cap_armed && !cap_trig && (cap_manual || (cap_on_sfd && ev_sfd))) begin
                cap_trig <= 1'b1;
                cap_post <= 10'd767;   // 256 samples before + 768 after the trigger
            end
            if (tick && cap_armed) begin
                cmem[cap_wptr] <= {s_lvl, bit_seen, locked, in_frame, xs};
                bit_seen       <= ev_bit;
                cap_wptr       <= cap_wptr + 10'd1;
                if (cap_trig) begin
                    if (cap_post == 10'd0) begin
                        cap_armed <= 1'b0;
                        cap_done  <= 1'b1;
                    end else begin
                        cap_post <= cap_post - 10'd1;
                    end
                end
            end
        end
    end

    // ======================= counters / time =======================
    always @(posedge clk) begin
        if (rst) begin
            time_us <= 32'd0;
            us_div  <= 7'd0;
        end else if (us_div == 7'd99) begin
            us_div  <= 7'd0;
            time_us <= time_us + 32'd1;
        end else begin
            us_div <= us_div + 7'd1;
        end
    end

    always @(posedge clk) begin
        if (rst || cnt_clear) begin
            cnt_frames <= 0; cnt_abort <= 0; cnt_badlen <= 0; cnt_sfd <= 0;
            cnt_ovf <= 0; cnt_viol <= 0; cnt_bits <= 0; cnt_raw <= 0;
        end else begin
            if (fr_end && !fr_abort && !dropping) cnt_frames <= cnt_frames + 1;
            if (fr_end && fr_abort)               cnt_abort  <= cnt_abort + 1;
            if (fr_end && dropping)               cnt_ovf    <= cnt_ovf + 1;
            if (ev_badlen) cnt_badlen <= cnt_badlen + 1;
            if (ev_sfd)    cnt_sfd    <= cnt_sfd + 1;
            if (ev_viol)   cnt_viol   <= cnt_viol + 1;
            if (ev_bit)    cnt_bits   <= cnt_bits + 1;
            if (raw_valid) cnt_raw    <= cnt_raw + 1;
        end
    end

    assign irq = ctrl[3] & (fcount != 3'd0);
    assign dbg = {locked, in_frame, bit_toggle, s_lvl};

    // ======================= AXI4-Lite =======================
    reg                          aw_done, w_done;
    reg [C_S_AXI_ADDR_WIDTH-1:0] awaddr_q;
    reg [31:0]                   wdata_q;
    assign s_axi_awready = ~aw_done;
    assign s_axi_wready  = ~w_done;
    assign s_axi_bresp   = 2'b00;
    assign s_axi_rresp   = 2'b00;

    wire        do_write = aw_done & w_done & ~s_axi_bvalid;
    wire [15:0] wa       = awaddr_q[15:0] & 16'hFFFC;

    always @(posedge clk) begin
        cnt_clear  <= 1'b0;
        fifo_pop   <= 1'b0;
        gen_start  <= 1'b0;
        gen_we     <= 1'b0;
        w_we       <= 1'b0;
        cap_arm    <= 1'b0;
        cap_manual <= 1'b0;
        if (rst) begin
            aw_done      <= 1'b0;
            w_done       <= 1'b0;
            s_axi_bvalid <= 1'b0;
            ctrl         <= 32'h0000_0000;
            tick_div     <= 16'd1562;          // 2 kbps
            thr_cfg      <= {4'd0, 12'd20, 4'd5, 12'd2048};
            gen_div      <= 16'd1568;          // +0.4 % clock offset
            gen_level    <= {4'd0, 12'd2600, 4'd0, 12'd1400};
            gen_noise    <= 8'h00;
            perc_bias    <= 16'd0;
            scratch      <= 32'd0;
            cap_on_sfd   <= 1'b1;
        end else begin
            if (s_axi_awvalid && !aw_done) begin
                aw_done  <= 1'b1;
                awaddr_q <= s_axi_awaddr;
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
                case (wa[15:12])
                    4'h0: begin
                        if (wa[11:8] == 4'h0) begin
                            case (wa[7:0])
                                8'h08: begin ctrl <= wdata_q; cnt_clear <= wdata_q[8]; end
                                8'h0C: tick_div  <= wdata_q[15:0];
                                8'h10: thr_cfg   <= wdata_q;
                                8'h48: fifo_pop  <= 1'b1;
                                8'h50: begin gen_start <= wdata_q[0]; gen_nbytes <= wdata_q[14:8]; end
                                8'h54: gen_level <= wdata_q;
                                8'h58: gen_noise <= wdata_q[7:0];
                                8'h5C: gen_div   <= wdata_q[15:0];
                                8'h60: begin cap_arm <= wdata_q[0]; cap_manual <= wdata_q[1]; cap_on_sfd <= wdata_q[2]; end
                                8'h68: perc_bias <= wdata_q[15:0];
                                8'h6C: scratch   <= wdata_q;
                                default: ;
                            endcase
                        end else if (wa[11:8] == 4'h2 && wa[7] == 1'b0) begin
                            w_we   <= 1'b1;
                            w_addr <= wa[6:2];
                            w_data <= wdata_q[7:0];
                        end else if (wa[11:8] == 4'h3 && wa[7:6] == 2'b00) begin
                            gen_we    <= 1'b1;
                            gen_waddr <= wa[5:2];
                            gen_wdata <= wdata_q;
                        end
                    end
                    default: ;
                endcase
            end
        end
    end

    // read: register address -> memory read -> data (3 cycles)
    reg  [ 1:0] rd_state;
    reg  [15:0] ra;
    // shadow copy of the perceptron weights for read-back
    reg [7:0] perc_shadow [0:31];
    integer k;
    always @(posedge clk) begin
        if (rst) begin
            for (k = 0; k < 32; k = k + 1) perc_shadow[k] <= (k < 16) ? 8'hF0 : 8'h10;
        end else if (w_we) begin
            perc_shadow[w_addr] <= w_data;
        end
    end
    wire [7:0] perc_w_rd = perc_shadow[ra[6:2]];


    reg  [31:0] fmem_q;
    reg  [15:0] cmem_q;
    assign s_axi_arready = (rd_state == 2'd0) & ~s_axi_rvalid;

    always @(posedge clk) begin
        fmem_q <= fmem[{rslot, ra[5:2]}];
        cmem_q <= cmem[ra[11:2]];
    end

    always @(posedge clk) begin
        if (rst) begin
            rd_state     <= 2'd0;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;
        end else begin
            case (rd_state)
                2'd0: if (s_axi_arvalid && !s_axi_rvalid) begin
                    ra       <= s_axi_araddr[15:0] & 16'hFFFC;
                    rd_state <= 2'd1;
                end
                2'd1: rd_state <= 2'd2;   // wait for fmem_q / cmem_q
                2'd2: begin
                    s_axi_rvalid <= 1'b1;
                    rd_state     <= 2'd3;
                    if (ra[15:12] == 4'h1) begin
                        s_axi_rdata <= {16'd0, cmem_q};
                    end else if (ra[11:8] == 4'h1) begin
                        s_axi_rdata <= (ra[7:6] == 2'b00) ? fmem_q : 32'd0;
                    end else if (ra[11:8] == 4'h2) begin
                        s_axi_rdata <= {{24{perc_w_rd[7]}}, perc_w_rd};
                    end else begin
                        case (ra[7:0])
                            8'h00: s_axi_rdata <= 32'h4C494649;           // 'LIFI'
                            8'h04: s_axi_rdata <= 32'h0001_0000;
                            8'h08: s_axi_rdata <= ctrl;
                            8'h0C: s_axi_rdata <= {16'd0, tick_div};
                            8'h10: s_axi_rdata <= thr_cfg;
                            8'h14: s_axi_rdata <= {4'd0, thr, 8'd0, 1'b0, fcount, 1'b0, in_frame, carrier, locked};
                            8'h18: s_axi_rdata <= {4'd0, lpf_q[15:4], 4'd0, xs};
                            8'h1C: s_axi_rdata <= {perc_last, 4'd0, amp};
                            8'h20: s_axi_rdata <= cnt_frames;
                            8'h24: s_axi_rdata <= cnt_abort;
                            8'h28: s_axi_rdata <= cnt_badlen;
                            8'h2C: s_axi_rdata <= cnt_sfd;
                            8'h30: s_axi_rdata <= cnt_ovf;
                            8'h34: s_axi_rdata <= cnt_viol;
                            8'h38: s_axi_rdata <= cnt_bits;
                            8'h3C: s_axi_rdata <= cnt_raw;
                            8'h40: s_axi_rdata <= {16'd0, 1'b0, fcount, 2'b00, (fcount != 3'd0), slot_abort[rslot], 2'b00, slot_len[rslot]};
                            8'h44: s_axi_rdata <= slot_ts[rslot];
                            8'h4C: s_axi_rdata <= time_us;
                            8'h50: s_axi_rdata <= {31'd0, gen_busy};
                            8'h54: s_axi_rdata <= gen_level;
                            8'h58: s_axi_rdata <= {24'd0, gen_noise};
                            8'h5C: s_axi_rdata <= {16'd0, gen_div};
                            8'h60: s_axi_rdata <= {29'd0, cap_done, cap_trig, cap_armed};
                            8'h64: s_axi_rdata <= {22'd0, cap_wptr};
                            8'h68: s_axi_rdata <= {{16{perc_bias[15]}}, perc_bias};
                            8'h6C: s_axi_rdata <= scratch;
                            8'h70: s_axi_rdata <= 32'h0020_0407; // [23:16] max payload 32, [11:8] FIFO depth 4, [2:0] perceptron/capture/testgen
                            default: s_axi_rdata <= 32'd0;
                        endcase
                    end
                end
                default: if (s_axi_rready) begin
                    s_axi_rvalid <= 1'b0;
                    rd_state     <= 2'd0;
                end
            endcase
        end
    end

endmodule

`default_nettype wire

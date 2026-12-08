// lifi_rx_core.v - optical receiver core (fine-sample domain)
//
// Takes fine samples x (32 per bit, one per tick) through
//   adaptive threshold (EMA) -> slicer + 3-sample majority -> clock recovery (DPLL) -> Manchester decode
//   -> SFD (0x55 0xD5) detection -> byte stream (fr_*)
// Same algorithm as common/lifi_mdec.c (the PS software decoder).
//
// Expansion slot: perceptron bit decider (32 int8 weights + bias). With dec_sel=1 the bit is
// the sign of the dot product over the 32-sample bit window instead of the transition level.
// Default weights = Manchester matched filter (-16 x16, +16 x16). Trained weights written by the PS make it a tiny NN demodulator.
`timescale 1ns / 1ps
`default_nettype none

module lifi_rx_core (
    input  wire               clk,
    input  wire               rst,
    input  wire               tick,      // fine sample strobe
    input  wire        [11:0] x,         // fine sample
    // configuration
    input  wire               en,
    input  wire               fixed_mode,
    input  wire        [11:0] fixed_thr,
    input  wire        [ 3:0] ema_k,
    input  wire               invert,
    input  wire        [11:0] min_amp,
    input  wire               dec_sel,   // 0 = transition decision, 1 = perceptron
    // perceptron weight write
    input  wire               w_we,
    input  wire        [ 4:0] w_addr,
    input  wire        [ 7:0] w_data,
    input  wire        [15:0] bias,
    // status
    output wire        [11:0] thr,
    output wire        [11:0] amp,
    output reg                locked,
    output wire               carrier,
    output reg                in_frame,
    output reg                s,         // filtered slicer output
    output reg                bit_toggle,
    output reg  signed [15:0] perc_last,
    // byte stream
    output reg                fr_start,
    output reg                fr_byte_we,
    output reg         [ 5:0] fr_idx,
    output reg         [ 7:0] fr_byte,
    output reg                fr_end,
    output reg                fr_abort,
    // event pulses (for counters)
    output reg                ev_sfd,
    output reg                ev_viol,
    output reg                ev_badlen,
    output reg                ev_bit
);

    localparam [4:0] MID_LO = 5'd8;
    localparam [4:0] MID_HI = 5'd24;

    // ---------------- threshold / amplitude (12.12 fixed-point EMA) ----------------
    reg signed [25:0] thr_q;
    reg signed [25:0] amp_q;
    reg               primed;
    assign thr     = thr_q[23:12];
    assign amp     = amp_q[23:12];
    assign carrier = (amp_q[23:12] >= min_amp);

    // ---------------- clock recovery state ----------------
    reg        h1, h0;
    reg  [4:0] phase;
    reg        got_mid;
    reg  [1:0] viol_run;

    // bit events (one cycle, the clock after the tick)
    reg        edge_v, edge_b;
    reg        viol_v;
    reg        unlock_v;
    reg        mac_start;

    // perceptron
    reg signed [ 7:0] w    [0:31];
    reg signed [12:0] hist [0:31];
    reg signed [25:0] acc;
    reg        [ 4:0] mi;
    reg               mac_busy;
    reg               mac_done;
    reg               perc_v;
    reg               perc_b;

    // temporaries (blocking inside the clocked block)
    reg signed [25:0] thr_cur;
    reg signed [25:0] amp_cur;
    reg        [11:0] thr_used;
    reg signed [13:0] dev;
    reg        [12:0] adev;
    reg signed [25:0] d_thr;
    reg signed [25:0] d_amp;
    reg               sraw, sm, edge_now;
    reg        [ 4:0] ph;
    reg               gm, lk;
    reg signed [ 5:0] perr;

    integer i;

    always @(posedge clk) begin
        edge_v    <= 1'b0;
        viol_v    <= 1'b0;
        unlock_v  <= 1'b0;
        mac_start <= 1'b0;
        if (rst || !en) begin
            thr_q    <= 26'sd0;
            amp_q    <= 26'sd0;
            primed   <= 1'b0;
            h1       <= 1'b0;
            h0       <= 1'b0;
            s        <= 1'b0;
            phase    <= 5'd0;
            got_mid  <= 1'b0;
            locked   <= 1'b0;
            viol_run <= 2'd0;
            edge_b   <= 1'b0;
            bit_toggle <= 1'b0;
        end else if (tick) begin
            // 1) threshold (primed with the first sample)
            thr_cur  = primed ? thr_q : $signed({2'b00, x, 12'd0});
            amp_cur  = primed ? amp_q : 26'sd0;
            primed  <= 1'b1;
            thr_used = fixed_mode ? fixed_thr : thr_cur[23:12];
            dev      = $signed({2'b00, x}) - $signed({2'b00, thr_cur[23:12]});
            adev     = dev[13] ? -dev[12:0] : dev[12:0];
            d_thr    = $signed({2'b00, x, 12'd0}) - thr_cur;
            d_amp    = $signed({1'b0, adev, 12'd0}) - amp_cur;
            thr_q   <= thr_cur + (d_thr >>> ema_k);
            amp_q   <= amp_cur + (d_amp >>> ema_k);
            for (i = 0; i < 31; i = i + 1) hist[i] <= hist[i + 1];
            hist[31] <= dev[12:0];  // perceptron input: (x - thr) of this sample

            // 2) slicer + majority
            sraw     = (x > thr_used) ^ invert;
            sm       = (h1 & h0) | (h1 & sraw) | (h0 & sraw);
            h1      <= h0;
            h0      <= sraw;
            edge_now = (sm != s);
            s       <= sm;

            // 3) clock recovery
            ph = phase + 5'd1;
            gm = got_mid;
            lk = locked;
            if (ph == 5'd0) gm = 1'b0;
            if (!carrier) begin
                if (lk) unlock_v <= 1'b1;
                lk = 1'b0;
            end else if (edge_now) begin
                if (!lk) begin
                    lk = 1'b1;
                    ph = 5'd16;
                    gm = 1'b1;
                    viol_run <= 2'd0;
                    edge_v <= 1'b1;
                    edge_b <= sm;
                end else if (ph >= MID_LO && ph <= MID_HI) begin
                    perr = $signed({1'b0, ph}) - 6'sd16;
                    ph   = ph - {{1{perr[5]}}, perr[4:1]};  // correct half of the phase error
                    gm   = 1'b1;
                    viol_run <= 2'd0;
                    edge_v <= 1'b1;
                    edge_b <= sm;
                    bit_toggle <= ~bit_toggle;
                end
            end
            if (lk && ph == (MID_HI + 5'd1) && !gm) begin
                viol_v <= 1'b1;
                if (viol_run != 2'd0) begin
                    lk = 1'b0;
                    unlock_v <= 1'b1;
                end
                if (viol_run != 2'd3) viol_run <= viol_run + 2'd1;
            end
            if (lk && ph == 5'd31) mac_start <= 1'b1;
            got_mid <= gm;
            phase   <= ph;
            locked  <= lk;
        end
    end

    // ---------------- perceptron (expansion slot) ----------------
    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < 32; i = i + 1) w[i] <= (i < 16) ? -8'sd16 : 8'sd16;
        end else if (w_we) begin
            w[w_addr] <= w_data;
        end
    end

    always @(posedge clk) begin
        perc_v <= 1'b0;
        if (rst) begin
            mac_busy  <= 1'b0;
            mac_done  <= 1'b0;
            mi        <= 5'd0;
            acc       <= 26'sd0;
            perc_b    <= 1'b0;
            perc_last <= 16'sd0;
        end else if (mac_start) begin
            mac_busy <= 1'b1;
            mi       <= 5'd0;
            acc      <= {{10{bias[15]}}, bias};
        end else if (mac_busy) begin
            acc <= acc + w[mi] * hist[mi];
            mi  <= mi + 5'd1;
            if (mi == 5'd31) begin
                mac_busy <= 1'b0;
                mac_done <= 1'b1;
            end
        end else if (mac_done) begin
            mac_done  <= 1'b0;
            perc_v    <= 1'b1;
            perc_b    <= ~acc[25];
            perc_last <= (acc > 26'sd32767) ? 16'sd32767 : (acc < -26'sd32768) ? -16'sd32768 : acc[15:0];
        end
    end

    // ---------------- byte assembly ----------------
    wire       use_v = dec_sel ? perc_v : edge_v;
    wire       use_b = dec_sel ? perc_b : edge_b;
    // transition mode aborts on any violation (strict), perceptron mode only on loss of lock
    wire       abort_req = unlock_v | (viol_v & ~dec_sel);

    reg [15:0] sr;
    reg [ 7:0] cur;
    reg [ 2:0] bc;
    reg [ 5:0] nb;
    reg [ 5:0] need;
    reg [ 7:0] cur_n;
    reg [15:0] sr_n;

    always @(posedge clk) begin
        fr_start   <= 1'b0;
        fr_byte_we <= 1'b0;
        fr_end     <= 1'b0;
        ev_sfd     <= 1'b0;
        ev_viol    <= viol_v;
        ev_badlen  <= 1'b0;
        ev_bit     <= use_v;
        if (rst || !en) begin
            in_frame <= 1'b0;
            sr       <= 16'd0;
            fr_abort <= 1'b0;
            bc       <= 3'd0;
            nb       <= 6'd0;
            need     <= 6'd36;
            cur      <= 8'd0;
        end else if (in_frame && abort_req) begin
            fr_end   <= 1'b1;
            fr_abort <= 1'b1;
            in_frame <= 1'b0;
            sr       <= 16'd0;
        end else if (use_v) begin
            if (!in_frame) begin
                sr_n = {sr[14:0], use_b};
                sr  <= sr_n;
                if (sr_n == 16'h55D5) begin
                    in_frame <= 1'b1;
                    nb       <= 6'd0;
                    bc       <= 3'd0;
                    need     <= 6'd36;
                    fr_start <= 1'b1;
                    ev_sfd   <= 1'b1;
                end
            end else begin
                cur_n = {cur[6:0], use_b};
                cur  <= cur_n;
                if (bc == 3'd7) begin
                    bc         <= 3'd0;
                    fr_byte_we <= 1'b1;
                    fr_idx     <= nb;
                    fr_byte    <= cur_n;
                    nb         <= nb + 6'd1;
                    if (nb == 6'd1) begin
                        if (cur_n > 8'd32) begin
                            ev_badlen <= 1'b1;
                            fr_end    <= 1'b1;
                            fr_abort  <= 1'b1;
                            in_frame  <= 1'b0;
                            sr        <= 16'd0;
                        end else begin
                            need <= cur_n[5:0] + 6'd4;
                        end
                    end else if (nb >= 6'd2 && (nb + 6'd1) == need) begin
                        fr_end   <= 1'b1;
                        fr_abort <= 1'b0;
                        in_frame <= 1'b0;
                        sr       <= 16'd0;
                    end
                end else begin
                    bc <= bc + 3'd1;
                end
            end
        end
    end

endmodule

`default_nettype wire

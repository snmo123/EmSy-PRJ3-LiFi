// lifi_test_gen.v - internal test signal generator (loopback / self test)
//
// Verifies the PL decoder without optics: Manchester chips become 'virtual XADC samples'.
//   - idle: 0x55 repeated (same as the real Nucleo transmitter)
//   - start: sends nbytes of the buffer once (preamble, SFD, CRC written by the PS)
//   - lo/hi levels, LFSR noise, photodiode ISI (first-order lag, 2^-isi_k)
//   - gen_div differs from the receiver tick_div to exercise clock recovery
`timescale 1ns / 1ps
`default_nettype none

module lifi_test_gen (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    input  wire [15:0] gen_div,    // fine tick divider (chip = 16 ticks)
    input  wire [11:0] lvl_lo,
    input  wire [11:0] lvl_hi,
    input  wire [ 3:0] noise_bits, // noise amplitude 2^n (0 = none)
    input  wire [ 3:0] isi_k,      // 0 = no ISI
    input  wire        start,
    input  wire [ 6:0] nbytes,
    input  wire        buf_we,
    input  wire [ 3:0] buf_addr,   // word address (4 bytes, little endian)
    input  wire [31:0] buf_data,
    output reg         busy,
    output reg  [11:0] raw,
    output reg         raw_valid
);

    reg [31:0] mem [0:15];
    always @(posedge clk) if (buf_we) mem[buf_addr] <= buf_data;
    function [7:0] byte_at;
        input [5:0] idx;
        reg [31:0] wv;
        begin
            wv = mem[idx[5:2]];
            case (idx[1:0])
                2'd0: byte_at = wv[7:0];
                2'd1: byte_at = wv[15:8];
                2'd2: byte_at = wv[23:16];
                default: byte_at = wv[31:24];
            endcase
        end
    endfunction

    // fine tick
    reg [15:0] tcnt;
    reg [ 3:0] sub;      // tick inside the chip 0..15
    reg        half;     // 0 = first chip, 1 = second chip
    reg [ 2:0] bitn;     // 7..0
    reg [ 7:0] cur;
    reg        sending;
    reg        pending;
    reg [ 6:0] bi;
    reg [ 6:0] nb_q;
    reg        chip;

    always @(posedge clk) begin
        if (rst || !en) begin
            tcnt    <= 16'd0;
            sub     <= 4'd0;
            half    <= 1'b0;
            bitn    <= 3'd7;
            cur     <= 8'h55;
            sending <= 1'b0;
            pending <= 1'b0;
            bi      <= 7'd0;
            nb_q    <= 7'd0;
            busy    <= 1'b0;
        end else begin
            if (tcnt + 16'd1 >= gen_div) begin
                tcnt <= 16'd0;
                sub  <= sub + 4'd1;
                if (sub == 4'd15) begin
                    half <= ~half;
                    if (half) begin
                        // end of bit
                        if (bitn == 3'd0) begin
                            bitn <= 3'd7;
                            // end of byte: choose the next byte
                            if (sending) begin
                                if ((bi + 7'd1) < nb_q) begin
                                    bi  <= bi + 7'd1;
                                    cur <= byte_at(bi[5:0] + 6'd1);
                                end else begin
                                    sending <= 1'b0;
                                    cur     <= 8'h55;
                                    busy    <= pending;
                                end
                            end else if (pending && nb_q != 7'd0) begin
                                sending <= 1'b1;
                                pending <= 1'b0;
                                bi      <= 7'd0;
                                cur     <= byte_at(6'd0);
                            end else begin
                                pending <= 1'b0;
                                busy    <= 1'b0;
                                cur     <= 8'h55;
                            end
                        end else begin
                            bitn <= bitn - 3'd1;
                        end
                    end
                end
            end else begin
                tcnt <= tcnt + 16'd1;
            end
            // start wins over the completion handling in the same cycle
            if (start) begin
                pending <= 1'b1;
                nb_q    <= nbytes;
                busy    <= 1'b1;
            end
        end
    end

    always @(*) chip = half ? cur[bitn] : ~cur[bitn];

    // virtual XADC: one sample every 128 clocks (781.25 kSPS)
    reg  [ 6:0] scnt;
    reg  [15:0] lfsr;
    reg signed [17:0] y;     // 12.4 received level (ISI model)
    reg signed [17:0] target;
    reg signed [17:0] dy;
    reg signed [17:0] nz;
    reg signed [17:0] v;
    always @(posedge clk) begin
        raw_valid <= 1'b0;
        if (rst) begin
            scnt <= 7'd0;
            lfsr <= 16'hACE1;
            y    <= 18'sd0;
            raw  <= 12'd0;
        end else begin
            scnt <= scnt + 7'd1;
            if (scnt == 7'd127) begin
                lfsr   <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
                target  = $signed({2'b00, (chip ? lvl_hi : lvl_lo), 4'd0});
                dy      = target - y;
                y      <= (isi_k == 4'd0) ? target : y + (dy >>> isi_k);
                nz      = (noise_bits == 4'd0) ? 18'sd0 :
                          ($signed({2'b00, (lfsr & ((16'd1 << noise_bits) - 16'd1))}) -
                           $signed({2'b00, (16'd1 << (noise_bits - 4'd1))}));
                v       = (y >>> 4) + nz;
                raw    <= (v < 0) ? 12'd0 : (v > 18'sd4095) ? 12'd4095 : v[11:0];
                raw_valid <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire

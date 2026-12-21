/*
 * Copyright (c) 2026 PolyPIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Single-clock synchronized SPI Mode 0 slave (24-bit frame: 1b WE, 7b ADDR, 16b DATA).
 * All SPI inputs are synchronized into `clk` (max host SCK <= clk / 6).
 */

`default_nettype none

module polypio_spi_slave (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        spi_sck,
    input  wire        spi_mosi,
    input  wire        spi_cs_n,
    output wire        spi_miso,

    output reg         bus_wr_en,
    output reg         bus_rd_en,
    output reg  [6:0]  bus_addr,
    output reg  [15:0] bus_wdata,
    input  wire [15:0] bus_rdata
);

    // 3-FF synchronizer for edge detection on SCK and CS_N, 2-FF for MOSI
    reg [2:0] sck_sync;
    reg [2:0] cs_n_sync;
    reg [1:0] mosi_sync;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_sync  <= 3'b000;
            cs_n_sync <= 3'b111;
            mosi_sync <= 2'b00;
        end else begin
            sck_sync  <= {sck_sync[1:0], spi_sck};
            cs_n_sync <= {cs_n_sync[1:0], spi_cs_n};
            mosi_sync <= {mosi_sync[0], spi_mosi};
        end
    end

    wire cs_active = ~cs_n_sync[1];
    wire cs_fall   = ~cs_n_sync[1] & cs_n_sync[2];
    wire sck_rise  =  sck_sync[1]  & ~sck_sync[2];
    wire sck_fall  = ~sck_sync[1]  &  sck_sync[2];
    wire mosi_bit  = mosi_sync[1];

    reg [4:0]  bit_cnt;
    reg [14:0] shift_in;
    reg [15:0] tx_shift;
    reg        cmd_we;
    reg [6:0]  cmd_addr;

    // One-cycle delayed latch for read data (so bus_addr settles before reading bus_rdata)
    reg        rd_latch;

    assign spi_miso = (cs_active && !cmd_we && (bit_cnt >= 5'd8)) ? tx_shift[15] : 1'b0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bit_cnt   <= 5'd0;
            shift_in  <= 15'd0;
            tx_shift  <= 16'd0;
            cmd_we    <= 1'b0;
            cmd_addr  <= 7'd0;
            bus_wr_en <= 1'b0;
            bus_rd_en <= 1'b0;
            bus_addr  <= 7'd0;
            bus_wdata <= 16'd0;
            rd_latch  <= 1'b0;
        end else begin
            bus_wr_en <= 1'b0;
            bus_rd_en <= 1'b0;
            rd_latch  <= 1'b0;

            if (rd_latch) begin
                tx_shift  <= bus_rdata;
                bus_rd_en <= 1'b1;
            end

            if (cs_fall || !cs_active) begin
                bit_cnt <= 5'd0;
                if (cs_fall) begin
                    cmd_we <= 1'b0;
                end
            end else begin
                if (sck_rise) begin
                    shift_in <= {shift_in[13:0], mosi_bit};
                    if (bit_cnt == 5'd7) begin
                        cmd_we   <= shift_in[6];
                        cmd_addr <= {shift_in[5:0], mosi_bit};
                        bus_addr <= {shift_in[5:0], mosi_bit};
                        if (!shift_in[6]) begin
                            rd_latch <= 1'b1;
                        end
                    end else if (bit_cnt == 5'd23) begin
                        if (cmd_we) begin
                            bus_wr_en <= 1'b1;
                            bus_addr  <= cmd_addr;
                            bus_wdata <= {shift_in[14:0], mosi_bit};
                        end
                    end
                    if (bit_cnt < 5'd24) begin
                        bit_cnt <= bit_cnt + 5'd1;
                    end
                end else if (sck_fall) begin
                    if (bit_cnt >= 5'd9 && bit_cnt < 5'd24) begin
                        tx_shift <= {tx_shift[14:0], 1'b0};
                    end
                end
            end
        end
    end

endmodule

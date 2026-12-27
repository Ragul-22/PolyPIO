/*
 * Copyright (c) 2026 PolyPIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * PolyPIO Top-Level — 4-Core Programmable Protocol Emulator ASIC
 * Target: Tiny Tapeout IHP CMOS5L (8x4 tiles)
 */

`default_nettype none

module tt_um_protocol_emulator (
    input  wire [7:0] ui_in,    // [0] HOST_SCK, [1] HOST_MOSI, [2] HOST_CS_N, [7:3] proto inputs
    output wire [7:0] uo_out,   // [5:0] proto outputs, [6] HOST_IRQ, [7] HOST_MISO
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when powered
    input  wire       clk,      // system clock (target 50-60 MHz)
    input  wire       rst_n     // active-low reset
);

    localparam IMEM_DEPTH = 32;
    localparam ADDR_W     = 5;
    localparam FIFO_DEPTH = 4;
    localparam NUM_CORES  = 4;

    // -------------------------------------------------------------------------
    // Input synchronization (2-FF default, bypassable per core)
    // -------------------------------------------------------------------------
    wire [15:0] in_raw = {uio_in, ui_in};
    reg  [15:0] in_sync_0;
    reg  [15:0] in_sync_1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            in_sync_0 <= 16'd0;
            in_sync_1 <= 16'd0;
        end else begin
            in_sync_0 <= in_raw;
            in_sync_1 <= in_sync_0;
        end
    end

    // -------------------------------------------------------------------------
    // Host SPI Slave (Mode 0, 24-bit frame)
    // -------------------------------------------------------------------------
    wire        bus_wr_en;
    wire        bus_rd_en;
    wire [6:0]  bus_addr;
    wire [15:0] bus_wdata;
    reg  [15:0] bus_rdata;
    wire        spi_miso;

    polypio_spi_slave u_spi (
        .clk       (clk),
        .rst_n     (rst_n),
        .spi_sck   (ui_in[0]),
        .spi_mosi  (ui_in[1]),
        .spi_cs_n  (ui_in[2]),
        .spi_miso  (spi_miso),
        .bus_wr_en (bus_wr_en),
        .bus_rd_en (bus_rd_en),
        .bus_addr  (bus_addr),
        .bus_wdata (bus_wdata),
        .bus_rdata (bus_rdata)
    );

    // -------------------------------------------------------------------------
    // Shared IMEM (32 x 16-bit) & global CSRs
    // -------------------------------------------------------------------------
    reg [15:0] imem [0:IMEM_DEPTH-1];

    reg [3:0]  core_en;
    reg [3:0]  sync_bypass;
    reg [3:0]  evt_flags;
    reg [3:0]  irq_en;
    reg        rx_irq_en;
    reg [15:0] crc_poly;

    // Per-core CSRs
    reg [15:0]     cfg_clkdiv    [0:NUM_CORES-1];
    reg [15:0]     cfg_execctrl  [0:NUM_CORES-1];
    reg [15:0]     cfg_pinctrl0  [0:NUM_CORES-1];
    reg [15:0]     cfg_pinctrl1  [0:NUM_CORES-1];
    reg [15:0]     cfg_shiftctrl [0:NUM_CORES-1];
    reg [ADDR_W-1:0] cfg_pc_base [0:NUM_CORES-1];

    // Single-cycle pulse signals from SPI writes
    wire [3:0] core_rst_pulse;
    wire [3:0] fifo_clr_pulse;
    wire [3:0] pc_force_pulse;
    wire [3:0] host_tx_wr;
    wire [3:0] host_rx_rd;

    genvar g;
    generate
        for (g = 0; g < NUM_CORES; g = g + 1) begin : gen_pulses
            assign core_rst_pulse[g] = bus_wr_en && (bus_addr == 7'h40) && bus_wdata[4 + g];
            assign fifo_clr_pulse[g] = bus_wr_en && (bus_addr == 7'h40) && bus_wdata[8 + g];
            assign pc_force_pulse[g] = bus_wr_en && (bus_addr == (7'h55 + g * 7'd6)) && bus_wdata[6];
            assign host_tx_wr[g]     = bus_wr_en && (bus_addr == (7'h48 + g));
            assign host_rx_rd[g]     = bus_rd_en && (bus_addr == (7'h4C + g));
        end
    endgenerate

    // Core interconnects
    wire [ADDR_W-1:0] core_imem_addr [0:NUM_CORES-1];
    wire [15:0]       core_out_val   [0:NUM_CORES-1];
    wire [7:0]        core_dir_val   [0:NUM_CORES-1];
    wire [15:0]       core_out_mask  [0:NUM_CORES-1];
    wire [7:0]        core_dir_mask  [0:NUM_CORES-1];

    wire [15:0]       tx_rdata       [0:NUM_CORES-1];
    wire [3:0]        tx_empty;
    wire [3:0]        tx_full;
    wire [3:0]        tx_level       [0:NUM_CORES-1];
    wire [3:0]        core_tx_rd;

    wire [15:0]       core_rx_wdata  [0:NUM_CORES-1];
    wire [3:0]        core_rx_wr;
    wire [15:0]       rx_rdata       [0:NUM_CORES-1];
    wire [3:0]        rx_empty;
    wire [3:0]        rx_full;
    wire [3:0]        rx_level       [0:NUM_CORES-1];

    wire [3:0]        core_evt_set   [0:NUM_CORES-1];
    wire [3:0]        core_evt_clr   [0:NUM_CORES-1];

    wire [ADDR_W-1:0] core_dbg_pc    [0:NUM_CORES-1];
    wire [3:0]        core_dbg_stall;
    wire [15:0]       core_dbg_crc   [0:NUM_CORES-1];

    wire [3:0] any_evt_set = core_evt_set[0] | core_evt_set[1] | core_evt_set[2] | core_evt_set[3] |
                             ((bus_wr_en && bus_addr == 7'h41) ? bus_wdata[7:4] : 4'd0);
    wire [3:0] any_evt_clr = core_evt_clr[0] | core_evt_clr[1] | core_evt_clr[2] | core_evt_clr[3] |
                             ((bus_wr_en && bus_addr == 7'h41) ? bus_wdata[3:0] : 4'd0);

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            core_en     <= 4'd0;
            sync_bypass <= 4'd0;
            evt_flags   <= 4'd0;
            irq_en      <= 4'd0;
            rx_irq_en   <= 1'b0;
            crc_poly    <= 16'h1021; // CRC-16-CCITT default
            for (i = 0; i < IMEM_DEPTH; i = i + 1) begin
                imem[i] <= 16'd0;
            end
            for (i = 0; i < NUM_CORES; i = i + 1) begin
                cfg_clkdiv[i]    <= 16'h0010; // div 1.0
                cfg_execctrl[i]  <= 16'h07C0; // wrap_bottom=0, wrap_top=31, jmp_pin=0
                cfg_pinctrl0[i]  <= 16'h0000; // no pins claimed until configured
                cfg_pinctrl1[i]  <= 16'h0000;
                cfg_shiftctrl[i] <= 16'h0000;
                cfg_pc_base[i]   <= {ADDR_W{1'b0}};
            end
        end else begin
            // Event flag updates (set wins over clear if simultaneous)
            evt_flags <= (evt_flags & ~any_evt_clr) | any_evt_set;

            if (bus_wr_en) begin
                if (bus_addr < 7'h20) begin
                    imem[bus_addr[ADDR_W-1:0]] <= bus_wdata;
                end else begin
                    case (bus_addr)
                        7'h40: begin
                            core_en     <= bus_wdata[3:0];
                            sync_bypass <= bus_wdata[15:12];
                        end
                        7'h41: begin
                            irq_en    <= bus_wdata[11:8];
                            rx_irq_en <= bus_wdata[12];
                        end
                        7'h42: crc_poly <= bus_wdata;

                        // Core 0 CSRs (0x50..0x55)
                        7'h50: cfg_clkdiv[0]    <= bus_wdata;
                        7'h51: cfg_execctrl[0]  <= bus_wdata;
                        7'h52: cfg_pinctrl0[0]  <= bus_wdata;
                        7'h53: cfg_pinctrl1[0]  <= bus_wdata;
                        7'h54: cfg_shiftctrl[0] <= bus_wdata;
                        7'h55: cfg_pc_base[0]   <= bus_wdata[ADDR_W-1:0];

                        // Core 1 CSRs (0x56..0x5B)
                        7'h56: cfg_clkdiv[1]    <= bus_wdata;
                        7'h57: cfg_execctrl[1]  <= bus_wdata;
                        7'h58: cfg_pinctrl0[1]  <= bus_wdata;
                        7'h59: cfg_pinctrl1[1]  <= bus_wdata;
                        7'h5A: cfg_shiftctrl[1] <= bus_wdata;
                        7'h5B: cfg_pc_base[1]   <= bus_wdata[ADDR_W-1:0];

                        // Core 2 CSRs (0x5C..0x61)
                        7'h5C: cfg_clkdiv[2]    <= bus_wdata;
                        7'h5D: cfg_execctrl[2]  <= bus_wdata;
                        7'h5E: cfg_pinctrl0[2]  <= bus_wdata;
                        7'h5F: cfg_pinctrl1[2]  <= bus_wdata;
                        7'h60: cfg_shiftctrl[2] <= bus_wdata;
                        7'h61: cfg_pc_base[2]   <= bus_wdata[ADDR_W-1:0];

                        // Core 3 CSRs (0x62..0x67)
                        7'h62: cfg_clkdiv[3]    <= bus_wdata;
                        7'h63: cfg_execctrl[3]  <= bus_wdata;
                        7'h64: cfg_pinctrl0[3]  <= bus_wdata;
                        7'h65: cfg_pinctrl1[3]  <= bus_wdata;
                        7'h66: cfg_shiftctrl[3] <= bus_wdata;
                        7'h67: cfg_pc_base[3]   <= bus_wdata[ADDR_W-1:0];
                        default: ;
                    endcase
                end
            end
        end
    end

    // Register read mux
    always @(*) begin
        if (bus_addr < 7'h20) begin
            bus_rdata = imem[bus_addr[ADDR_W-1:0]];
        end else if (bus_addr < 7'h40) begin
            bus_rdata = 16'd0;
        end else begin
            case (bus_addr)
                7'h40: bus_rdata = {sync_bypass, 8'd0, core_en};
                7'h41: bus_rdata = {3'd0, rx_irq_en, irq_en, 4'd0, evt_flags};
                7'h42: bus_rdata = crc_poly;
                7'h43: bus_rdata = {rx_full, rx_empty, tx_full, tx_empty};
                7'h44: bus_rdata = 16'h5010; // PolyPIO v1.0

                7'h48: bus_rdata = {12'd0, tx_level[0]};
                7'h49: bus_rdata = {12'd0, tx_level[1]};
                7'h4A: bus_rdata = {12'd0, tx_level[2]};
                7'h4B: bus_rdata = {12'd0, tx_level[3]};

                7'h4C: bus_rdata = rx_rdata[0];
                7'h4D: bus_rdata = rx_rdata[1];
                7'h4E: bus_rdata = rx_rdata[2];
                7'h4F: bus_rdata = rx_rdata[3];

                7'h50: bus_rdata = cfg_clkdiv[0];
                7'h51: bus_rdata = cfg_execctrl[0];
                7'h52: bus_rdata = cfg_pinctrl0[0];
                7'h53: bus_rdata = cfg_pinctrl1[0];
                7'h54: bus_rdata = cfg_shiftctrl[0];
                7'h55: bus_rdata = {1'b0, core_dbg_pc[0], 2'b00, core_dbg_stall[0], 2'b00, cfg_pc_base[0]};

                7'h56: bus_rdata = cfg_clkdiv[1];
                7'h57: bus_rdata = cfg_execctrl[1];
                7'h58: bus_rdata = cfg_pinctrl0[1];
                7'h59: bus_rdata = cfg_pinctrl1[1];
                7'h5A: bus_rdata = cfg_shiftctrl[1];
                7'h5B: bus_rdata = {1'b0, core_dbg_pc[1], 2'b00, core_dbg_stall[1], 2'b00, cfg_pc_base[1]};

                7'h5C: bus_rdata = cfg_clkdiv[2];
                7'h5D: bus_rdata = cfg_execctrl[2];
                7'h5E: bus_rdata = cfg_pinctrl0[2];
                7'h5F: bus_rdata = cfg_pinctrl1[2];
                7'h60: bus_rdata = cfg_shiftctrl[2];
                7'h61: bus_rdata = {1'b0, core_dbg_pc[2], 2'b00, core_dbg_stall[2], 2'b00, cfg_pc_base[2]};

                7'h62: bus_rdata = cfg_clkdiv[3];
                7'h63: bus_rdata = cfg_execctrl[3];
                7'h64: bus_rdata = cfg_pinctrl0[3];
                7'h65: bus_rdata = cfg_pinctrl1[3];
                7'h66: bus_rdata = cfg_shiftctrl[3];
                7'h67: bus_rdata = {1'b0, core_dbg_pc[3], 2'b00, core_dbg_stall[3], 2'b00, cfg_pc_base[3]};

                7'h68: bus_rdata = core_dbg_crc[0];
                7'h69: bus_rdata = core_dbg_crc[1];
                7'h6A: bus_rdata = core_dbg_crc[2];
                7'h6B: bus_rdata = core_dbg_crc[3];

                default: bus_rdata = 16'd0;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Instantiate 4 Protocol Cores + TX/RX FIFOs
    // -------------------------------------------------------------------------
    generate
        for (g = 0; g < NUM_CORES; g = g + 1) begin : gen_core
            polypio_fifo #(
                .WIDTH(16),
                .DEPTH(FIFO_DEPTH)
            ) u_tx_fifo (
                .clk     (clk),
                .rst_n   (rst_n),
                .clear   (fifo_clr_pulse[g]),
                .wr_en   (host_tx_wr[g]),
                .wr_data (bus_wdata),
                .full    (tx_full[g]),
                .rd_en   (core_tx_rd[g]),
                .rd_data (tx_rdata[g]),
                .empty   (tx_empty[g]),
                .level   (tx_level[g])
            );

            polypio_fifo #(
                .WIDTH(16),
                .DEPTH(FIFO_DEPTH)
            ) u_rx_fifo (
                .clk     (clk),
                .rst_n   (rst_n),
                .clear   (fifo_clr_pulse[g]),
                .wr_en   (core_rx_wr[g]),
                .wr_data (core_rx_wdata[g]),
                .full    (rx_full[g]),
                .rd_en   (host_rx_rd[g]),
                .rd_data (rx_rdata[g]),
                .empty   (rx_empty[g]),
                .level   (rx_level[g])
            );

            polypio_core #(
                .CORE_ID    (g[1:0]),
                .IMEM_DEPTH (IMEM_DEPTH),
                .ADDR_W     (ADDR_W)
            ) u_core (
                .clk           (clk),
                .rst_n         (rst_n),
                .enable        (core_en[g]),
                .core_rst      (core_rst_pulse[g]),
                .pc_force_load (pc_force_pulse[g]),
                .imem_addr     (core_imem_addr[g]),
                .imem_rdata    (imem[core_imem_addr[g]]),
                .crc_poly      (crc_poly),
                .cfg_clkdiv    (cfg_clkdiv[g]),
                .cfg_execctrl  (cfg_execctrl[g]),
                .cfg_pinctrl0  (cfg_pinctrl0[g]),
                .cfg_pinctrl1  (cfg_pinctrl1[g]),
                .cfg_shiftctrl (cfg_shiftctrl[g]),
                .cfg_pc_base   (cfg_pc_base[g]),
                .in_bus        (sync_bypass[g] ? in_raw : in_sync_1),
                .out_val       (core_out_val[g]),
                .dir_val       (core_dir_val[g]),
                .out_mask      (core_out_mask[g]),
                .dir_mask      (core_dir_mask[g]),
                .tx_data       (tx_rdata[g]),
                .tx_empty      (tx_empty[g]),
                .tx_level      (tx_level[g]),
                .tx_rd_en      (core_tx_rd[g]),
                .rx_data       (core_rx_wdata[g]),
                .rx_full       (rx_full[g]),
                .rx_level      (rx_level[g]),
                .rx_wr_en      (core_rx_wr[g]),
                .evt_in        (evt_flags),
                .evt_set       (core_evt_set[g]),
                .evt_clr       (core_evt_clr[g]),
                .dbg_pc        (core_dbg_pc[g]),
                .dbg_stalled   (core_dbg_stall[g]),
                .dbg_crc       (core_dbg_crc[g])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pin output & direction priority arbitration (Core 3 highest -> Core 0 lowest)
    // -------------------------------------------------------------------------
    reg [15:0] arb_out;
    reg [7:0]  arb_dir;
    integer p;
    always @(*) begin
        for (p = 0; p < 16; p = p + 1) begin
            if (core_en[3] && core_out_mask[3][p])      arb_out[p] = core_out_val[3][p];
            else if (core_en[2] && core_out_mask[2][p]) arb_out[p] = core_out_val[2][p];
            else if (core_en[1] && core_out_mask[1][p]) arb_out[p] = core_out_val[1][p];
            else if (core_en[0] && core_out_mask[0][p]) arb_out[p] = core_out_val[0][p];
            else                                        arb_out[p] = 1'b0;
        end
        for (p = 0; p < 8; p = p + 1) begin
            if (core_en[3] && core_dir_mask[3][p])      arb_dir[p] = core_dir_val[3][p];
            else if (core_en[2] && core_dir_mask[2][p]) arb_dir[p] = core_dir_val[2][p];
            else if (core_en[1] && core_dir_mask[1][p]) arb_dir[p] = core_dir_val[1][p];
            else if (core_en[0] && core_dir_mask[0][p]) arb_dir[p] = core_dir_val[0][p];
            else                                        arb_dir[p] = 1'b0;
        end
    end

    wire host_irq = (|(evt_flags & irq_en)) || (rx_irq_en && (rx_empty != 4'b1111));

    assign uo_out  = {spi_miso, host_irq, arb_out[5:0]};
    assign uio_out = arb_out[15:8];
    assign uio_oe  = arb_dir;

    // Suppress unused warnings
    wire _unused = &{ena, arb_out[7:6], 1'b0};

endmodule

/*
 * Copyright (c) 2026 PolyPIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * PolyPIO 16-bit Protocol Engine Core.
 * Features:
 *   - 12.4 fractional clock divider
 *   - 5-bit shared sideset / post-execute delay field
 *   - Conditional JMP, WAIT (GPIO, IRQ, EDGE, FIFO), IN, OUT, PUSH/PULL, MOV, IRQ, SET
 *   - Inline programmable 16-bit CRC / LFSR engine (1-bit/cycle micro-stepped for N > 1)
 *   - Per-core autopush / autopull with programmable thresholds
 */

`default_nettype none

module polypio_core #(
    parameter [1:0] CORE_ID    = 2'd0,
    parameter       IMEM_DEPTH = 64,
    parameter       ADDR_W     = 6
) (
    input  wire              clk,
    input  wire              rst_n,

    // Control
    input  wire              enable,
    input  wire              core_rst,
    input  wire              pc_force_load,

    // Shared IMEM read port
    output wire [ADDR_W-1:0] imem_addr,
    input  wire [15:0]       imem_rdata,

    // Shared CRC polynomial
    input  wire [15:0]       crc_poly,

    // Core configuration CSRs
    input  wire [15:0]       cfg_clkdiv,     // [15:4] int (0/1=1), [3:0] frac
    input  wire [15:0]       cfg_execctrl,   // [5:0] wrap_bottom, [11:6] wrap_top, [15:12] jmp_pin
    input  wire [15:0]       cfg_pinctrl0,   // [3:0] out_base, [7:4] out_cnt, [11:8] set_base, [15:12] set_cnt
    input  wire [15:0]       cfg_pinctrl1,   // [3:0] in_base, [7:4] sideset_base, [10:8] sideset_cnt, [12:11] sideset_bits
    input  wire [15:0]       cfg_shiftctrl,  // [0] in_dir, [1] out_dir, [2] autopush, [3] autopull, [8:4] push_thr, [13:9] pull_thr, [14] open_drain, [15] crc_init_ones
    input  wire [ADDR_W-1:0] cfg_pc_base,

    // Pin inputs (16-bit unified bus: {uio_in[7:0], ui_in[7:0]})
    input  wire [15:0]       in_bus,

    // Pin outputs & masks (unified 16-bit output bus, upper 8 bits are uio)
    output reg  [15:0]       out_val,
    output reg  [7:0]        dir_val,
    output wire [15:0]       out_mask,
    output wire [7:0]        dir_mask,

    // TX FIFO interface (from host)
    input  wire [15:0]       tx_data,
    input  wire              tx_empty,
    input  wire [3:0]        tx_level,
    output reg               tx_rd_en,

    // RX FIFO interface (to host)
    output reg  [15:0]       rx_data,
    input  wire              rx_full,
    input  wire [3:0]        rx_level,
    output reg               rx_wr_en,

    // Shared cross-core event/IRQ flags
    input  wire [3:0]        evt_in,
    output reg  [3:0]        evt_set,
    output reg  [3:0]        evt_clr,

    // Status / debug
    output wire [ADDR_W-1:0] dbg_pc,
    output wire              dbg_stalled,
    output wire [15:0]       dbg_crc
);

    // -------------------------------------------------------------------------
    // Config decoding
    // -------------------------------------------------------------------------
    wire [11:0] div_int       = (cfg_clkdiv[15:4] == 12'd0) ? 12'd1 : cfg_clkdiv[15:4];
    wire [3:0]  div_frac      = cfg_clkdiv[3:0];

    wire [ADDR_W-1:0] wrap_bottom = cfg_execctrl[ADDR_W-1:0];
    wire [ADDR_W-1:0] wrap_top    = cfg_execctrl[6+ADDR_W-1:6];
    wire [3:0]        jmp_pin     = cfg_execctrl[15:12];

    wire [3:0] out_base     = cfg_pinctrl0[3:0];
    wire [3:0] out_cnt      = cfg_pinctrl0[7:4];
    wire [3:0] set_base     = cfg_pinctrl0[11:8];
    wire [3:0] set_cnt      = cfg_pinctrl0[15:12];

    wire [3:0] in_base      = cfg_pinctrl1[3:0];
    wire [3:0] sideset_base = cfg_pinctrl1[7:4];
    wire [2:0] sideset_cnt  = cfg_pinctrl1[10:8];
    wire [1:0] sideset_bits = cfg_pinctrl1[12:11];

    wire       in_shiftdir   = cfg_shiftctrl[0]; // 0=right, 1=left
    wire       out_shiftdir  = cfg_shiftctrl[1]; // 0=right, 1=left
    wire       autopush      = cfg_shiftctrl[2];
    wire       autopull      = cfg_shiftctrl[3];
    wire [4:0] push_thresh   = (cfg_shiftctrl[8:4]  == 5'd0) ? 5'd16 : cfg_shiftctrl[8:4];
    wire [4:0] pull_thresh   = (cfg_shiftctrl[13:9] == 5'd0) ? 5'd16 : cfg_shiftctrl[13:9];
    wire       open_drain_en = cfg_shiftctrl[14];
    wire       crc_init_ones = cfg_shiftctrl[15];

    // Pin range mask generator (compact LUT for (1<<cnt)-1, wraps mod 16)
    function [15:0] make_mask;
        input [3:0] base;
        input [3:0] cnt;
        reg [15:0] raw;
        begin
            case (cnt)
                4'd0:    raw = 16'h0000;
                4'd1:    raw = 16'h0001;
                4'd2:    raw = 16'h0003;
                4'd3:    raw = 16'h0007;
                4'd4:    raw = 16'h000F;
                4'd5:    raw = 16'h001F;
                4'd6:    raw = 16'h003F;
                4'd7:    raw = 16'h007F;
                4'd8:    raw = 16'h00FF;
                4'd9:    raw = 16'h01FF;
                4'd10:   raw = 16'h03FF;
                4'd11:   raw = 16'h07FF;
                4'd12:   raw = 16'h0FFF;
                4'd13:   raw = 16'h1FFF;
                4'd14:   raw = 16'h3FFF;
                default: raw = 16'h7FFF;
            endcase
            make_mask = (raw << base) | (raw >> (5'd16 - {1'b0, base}));
        end
    endfunction

    wire [15:0] out_win_mask     = make_mask(out_base, out_cnt);
    wire [15:0] set_win_mask     = make_mask(set_base, set_cnt);
    wire [15:0] sideset_win_mask = make_mask(sideset_base, {1'b0, sideset_cnt});

    assign out_mask = out_win_mask | set_win_mask | sideset_win_mask;
    assign dir_mask = out_win_mask[15:8] | set_win_mask[15:8];

    // Helpers for rotated pin read/write
    function [15:0] rot_right16;
        input [15:0] val;
        input [3:0]  sh;
        begin
            rot_right16 = (val >> sh) | (val << (5'd16 - {1'b0, sh}));
        end
    endfunction

    function [15:0] rot_left16;
        input [15:0] val;
        input [3:0]  sh;
        begin
            rot_left16 = (val << sh) | (val >> (5'd16 - {1'b0, sh}));
        end
    endfunction

    function [15:0] bitrev16;
        input [15:0] v;
        integer k;
        begin
            for (k = 0; k < 16; k = k + 1) begin
                bitrev16[k] = v[15 - k];
            end
        end
    endfunction

    // 1-bit CRC update step (MSB-first or LSB-first)
    function [15:0] crc_step1;
        input [15:0] c;
        input        bit_in;
        input [15:0] poly;
        input        msb_first;
        begin
            if (msb_first) begin
                crc_step1 = (c[15] ^ bit_in) ? ({c[14:0], 1'b0} ^ poly) : {c[14:0], 1'b0};
            end else begin
                crc_step1 = (c[0] ^ bit_in) ? ({1'b0, c[15:1]} ^ poly) : {1'b0, c[15:1]};
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // Core state
    // -------------------------------------------------------------------------
    reg [ADDR_W-1:0] pc;
    reg [15:0]       reg_x;
    reg [15:0]       reg_y;
    reg [15:0]       isr;
    reg [15:0]       osr;
    reg [4:0]        in_cnt;
    reg [4:0]        out_cnt_reg;
    reg [4:0]        delay_cnt;
    reg [15:0]       in_prev;
    reg              stalled_reg;

    // Inline CRC state & micro-stepper for multi-bit shifts
    reg [15:0]       crc_reg;
    reg              crc_in_en;
    reg              crc_out_en;
    reg              crc_msb_first;
    reg [4:0]        crc_rem;
    reg [15:0]       crc_shift_buf;

    // Fractional clock divider (12.4)
    reg [15:0]       div_acc;
    wire [15:0]      div_period = {div_int, div_frac};
    wire             div_bypass = (div_period == 16'h0010);
    wire [15:0]      div_next   = div_acc + 16'h0010;
    wire             clk_tick   = enable && (div_bypass || (div_next >= div_period));

    assign imem_addr   = pc;
    assign dbg_pc      = pc;
    assign dbg_stalled = stalled_reg;
    assign dbg_crc     = crc_reg;

    // -------------------------------------------------------------------------
    // Instruction decode
    // -------------------------------------------------------------------------
    wire [15:0] instr = imem_rdata;
    wire [2:0]  op    = instr[15:13];
    wire [4:0]  ds    = instr[12:8];
    wire [7:0]  arg   = instr[7:0];

    reg [2:0] sideset_val;
    reg [4:0] delay_val;
    always @(*) begin
        case (sideset_bits)
            2'd0: begin
                sideset_val = 3'd0;
                delay_val   = ds[4:0];
            end
            2'd1: begin
                sideset_val = {2'b00, ds[4]};
                delay_val   = {1'b0, ds[3:0]};
            end
            2'd2: begin
                sideset_val = {1'b0, ds[4:3]};
                delay_val   = {2'b00, ds[2:0]};
            end
            2'd3: begin
                sideset_val = ds[4:2];
                delay_val   = {3'b000, ds[1:0]};
            end
        endcase
    end

    wire [4:0]  bit_cnt_eff = (arg[4:0] == 5'd0) ? 5'd16 :
                              (arg[4:0] > 5'd16) ? 5'd16 : arg[4:0];
    wire [15:0] bit_mask    = (bit_cnt_eff == 5'd16) ? 16'hFFFF : ((16'h0001 << bit_cnt_eff) - 16'h0001);
    wire [15:0] in_rotated  = rot_right16(in_bus, in_base);

    // Current pin value for WAIT EDGE
    wire edge_pin_idx = arg[0];
    wire [3:0] edge_pin_abs = in_base + {3'b000, edge_pin_idx};
    wire edge_curr = in_bus[edge_pin_abs];
    wire edge_prev = in_prev[edge_pin_abs];

    // WAIT condition check
    reg wait_cond;
    always @(*) begin
        case (arg[6:5]) // SRC
            2'b00: wait_cond = (in_bus[arg[3:0]] == arg[7]);
            2'b01: wait_cond = (evt_in[arg[1:0]] == arg[7]);
            2'b10: wait_cond = arg[7] ? (edge_curr && !edge_prev) : (!edge_curr && edge_prev);
            2'b11: begin
                if (arg[0] == 1'b0)
                    wait_cond = arg[7] ? (!tx_empty) : tx_empty;
                else
                    wait_cond = arg[7] ? (!rx_full)  : rx_full;
            end
        endcase
    end

    // JMP condition check
    reg jmp_cond;
    always @(*) begin
        case (arg[7:5])
            3'b000: jmp_cond = 1'b1;
            3'b001: jmp_cond = (reg_x == 16'd0);
            3'b010: jmp_cond = (reg_x != 16'd0); // X--
            3'b011: jmp_cond = (reg_y == 16'd0);
            3'b100: jmp_cond = (reg_y != 16'd0); // Y--
            3'b101: jmp_cond = (reg_x != reg_y);
            3'b110: jmp_cond = in_bus[jmp_pin];
            3'b111: jmp_cond = (out_cnt_reg < pull_thresh); // !OSRE
        endcase
    end

    wire [ADDR_W-1:0] jmp_target = cfg_pc_base + {{(ADDR_W-5){1'b0}}, arg[4:0]};
    wire [ADDR_W-1:0] pc_inc     = (pc == wrap_top) ? wrap_bottom :
                                   ((pc == (IMEM_DEPTH[ADDR_W-1:0] - {{(ADDR_W-1){1'b0}}, 1'b1})) ? {ADDR_W{1'b0}} : (pc + {{(ADDR_W-1){1'b0}}, 1'b1}));

    // IN source mux
    reg [15:0] in_src_val;
    wire       status_cmp = arg[3] ? (tx_level < {1'b0, arg[2:0]}) : (rx_level < {1'b0, arg[2:0]});
    always @(*) begin
        case (arg[7:5])
            3'b000: in_src_val = in_rotated;
            3'b001: in_src_val = reg_x;
            3'b010: in_src_val = reg_y;
            3'b011: in_src_val = 16'd0;
            3'b100: in_src_val = isr;
            3'b101: in_src_val = osr;
            3'b110: in_src_val = crc_reg;
            3'b111: in_src_val = status_cmp ? 16'hFFFF : 16'h0000;
        endcase
    end

    // MOV source & op mux
    reg [15:0] mov_src_val;
    reg [15:0] mov_val;
    always @(*) begin
        case (arg[2:0])
            3'b000: mov_src_val = in_rotated;
            3'b001: mov_src_val = reg_x;
            3'b010: mov_src_val = reg_y;
            3'b011: mov_src_val = 16'd0;
            3'b100: mov_src_val = (tx_empty ? 16'hFFFF : 16'h0000);
            3'b101: mov_src_val = crc_reg;
            3'b110: mov_src_val = isr;
            3'b111: mov_src_val = osr;
        endcase
        case (arg[4:3])
            2'b00: mov_val = mov_src_val;
            2'b01: mov_val = ~mov_src_val;
            2'b10: mov_val = bitrev16(mov_src_val);
            2'b11: mov_val = {mov_src_val[7:0], mov_src_val[15:8]};
        endcase
    end

    // IRQ index
    wire [1:0] irq_idx = arg[5] ? (arg[1:0] + CORE_ID) : arg[1:0];

    // Shift temporaries (combinational for clean execution)
    wire [15:0] in_masked   = in_src_val & bit_mask;
    wire [15:0] isr_next    = in_shiftdir ?
                              ((isr << bit_cnt_eff) | in_masked) :
                              ((isr >> bit_cnt_eff) | (in_masked << (5'd16 - bit_cnt_eff)));
    wire [4:0]  in_cnt_sum  = in_cnt + bit_cnt_eff;
    wire [4:0]  in_cnt_sat  = (in_cnt_sum > 5'd16) ? 5'd16 : in_cnt_sum;

    wire [15:0] out_bits    = out_shiftdir ?
                              ((osr >> (5'd16 - bit_cnt_eff)) & bit_mask) :
                              (osr & bit_mask);
    wire [15:0] osr_next    = out_shiftdir ? (osr << bit_cnt_eff) : (osr >> bit_cnt_eff);
    wire [4:0]  out_cnt_sum = out_cnt_reg + bit_cnt_eff;
    wire [4:0]  out_cnt_sat = (out_cnt_sum > 5'd16) ? 5'd16 : out_cnt_sum;

    // Shared single write barrel shifter (replaces 3 separate rot_left16 instances)
    wire [15:0] wr_pin_data = (op == 3'b111) ? {11'd0, arg[4:0]} :
                              (op == 3'b101) ? mov_val : out_bits;
    wire [3:0]  wr_pin_base = (op == 3'b111) ? set_base : out_base;
    wire [15:0] wr_shifted_to_pins = rot_left16(wr_pin_data, wr_pin_base);
    wire [15:0] ss_shifted_to_pins = rot_left16({13'd0, sideset_val}, sideset_base);
    wire [15:0] out_with_ss        = (sideset_bits != 2'd0) ?
                                     ((out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask)) :
                                     out_val;

    // -------------------------------------------------------------------------
    // Sequential execution
    // -------------------------------------------------------------------------
    wire [15:0] crc_seed = crc_init_ones ? 16'hFFFF : 16'h0000;
    wire        crc_bit_from_buf = crc_msb_first ? crc_shift_buf[15] : crc_shift_buf[0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc            <= {ADDR_W{1'b0}};
            reg_x         <= 16'd0;
            reg_y         <= 16'd0;
            isr           <= 16'd0;
            osr           <= 16'd0;
            in_cnt        <= 5'd0;
            out_cnt_reg   <= 5'd16; // empty OSR at reset
            delay_cnt     <= 5'd0;
            in_prev       <= 16'd0;
            out_val       <= 16'd0;
            dir_val       <= 8'd0;
            div_acc       <= 16'd0;
            tx_rd_en      <= 1'b0;
            rx_wr_en      <= 1'b0;
            rx_data       <= 16'd0;
            evt_set       <= 4'd0;
            evt_clr       <= 4'd0;
            stalled_reg   <= 1'b0;
            crc_reg       <= 16'd0;
            crc_in_en     <= 1'b0;
            crc_out_en    <= 1'b0;
            crc_msb_first <= 1'b1;
            crc_rem       <= 5'd0;
            crc_shift_buf <= 16'd0;
        end else if (core_rst) begin
            pc            <= cfg_pc_base;
            reg_x         <= 16'd0;
            reg_y         <= 16'd0;
            isr           <= 16'd0;
            osr           <= 16'd0;
            in_cnt        <= 5'd0;
            out_cnt_reg   <= 5'd16;
            delay_cnt     <= 5'd0;
            in_prev       <= in_bus;
            out_val       <= 16'd0;
            dir_val       <= 8'd0;
            div_acc       <= 16'd0;
            tx_rd_en      <= 1'b0;
            rx_wr_en      <= 1'b0;
            evt_set       <= 4'd0;
            evt_clr       <= 4'd0;
            stalled_reg   <= 1'b0;
            crc_reg       <= crc_seed;
            crc_in_en     <= 1'b0;
            crc_out_en    <= 1'b0;
            crc_msb_first <= 1'b1;
            crc_rem       <= 5'd0;
            crc_shift_buf <= 16'd0;
        end else begin
            // Default single-cycle pulses
            tx_rd_en <= 1'b0;
            rx_wr_en <= 1'b0;
            evt_set  <= 4'd0;
            evt_clr  <= 4'd0;

            if (pc_force_load) begin
                pc        <= cfg_pc_base;
                delay_cnt <= 5'd0;
                crc_rem   <= 5'd0;
            end

            // Multi-bit CRC micro-stepper runs on full sysclk rate
            if (crc_rem != 5'd0) begin
                crc_reg <= crc_step1(crc_reg, crc_bit_from_buf, crc_poly, crc_msb_first);
                if (crc_msb_first) begin
                    crc_shift_buf <= {crc_shift_buf[14:0], 1'b0};
                end else begin
                    crc_shift_buf <= {1'b0, crc_shift_buf[15:1]};
                end
                crc_rem <= crc_rem - 5'd1;
            end

            // Divider update
            if (enable) begin
                if (div_bypass) begin
                    div_acc <= 16'd0;
                end else if (div_next >= div_period) begin
                    div_acc <= div_next - div_period;
                end else begin
                    div_acc <= div_next;
                end
            end

            // Main instruction tick (wait if multi-bit CRC still finishing)
            if (clk_tick && (crc_rem == 5'd0)) begin
                in_prev <= in_bus;

                if (delay_cnt != 5'd0) begin
                    delay_cnt   <= delay_cnt - 5'd1;
                    stalled_reg <= 1'b0;
                end else begin
                    stalled_reg <= 1'b0;

                    case (op)
                        // -----------------------------------------------------
                        // 000: JMP
                        // -----------------------------------------------------
                        3'b000: begin
                            if (sideset_bits != 2'd0) begin
                                out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                            end
                            if (arg[7:5] == 3'b010) begin
                                reg_x <= reg_x - 16'd1;
                            end else if (arg[7:5] == 3'b100) begin
                                reg_y <= reg_y - 16'd1;
                            end
                            pc        <= jmp_cond ? jmp_target : pc_inc;
                            delay_cnt <= delay_val;
                        end

                        // -----------------------------------------------------
                        // 001: WAIT
                        // -----------------------------------------------------
                        3'b001: begin
                            if (sideset_bits != 2'd0) begin
                                out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                            end
                            if (wait_cond) begin
                                if (arg[6:5] == 2'b01 && arg[4]) begin
                                    evt_clr[arg[1:0]] <= 1'b1;
                                end
                                pc        <= pc_inc;
                                delay_cnt <= delay_val;
                            end else begin
                                stalled_reg <= 1'b1;
                            end
                        end

                        // -----------------------------------------------------
                        // 010: IN
                        // -----------------------------------------------------
                        3'b010: begin
                            // Stall if autopush would trigger and RX FIFO is full
                            if (autopush && (in_cnt_sat >= push_thresh) && rx_full) begin
                                stalled_reg <= 1'b1;
                            end else begin
                                if (sideset_bits != 2'd0) begin
                                    out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                                end

                                if (autopush && (in_cnt_sat >= push_thresh)) begin
                                    rx_data  <= isr_next;
                                    rx_wr_en <= 1'b1;
                                    isr      <= 16'd0;
                                    in_cnt   <= 5'd0;
                                end else begin
                                    isr    <= isr_next;
                                    in_cnt <= in_cnt_sat;
                                end

                                // Inline CRC feed on IN
                                if (crc_in_en) begin
                                    if (bit_cnt_eff == 5'd1) begin
                                        crc_reg <= crc_step1(crc_reg, in_masked[0], crc_poly, crc_msb_first);
                                    end else begin
                                        crc_shift_buf <= crc_msb_first ?
                                                         (in_masked << (5'd16 - bit_cnt_eff)) :
                                                         in_masked;
                                        crc_rem <= bit_cnt_eff;
                                    end
                                end

                                pc        <= pc_inc;
                                delay_cnt <= delay_val;
                            end
                        end

                        // -----------------------------------------------------
                        // 011: OUT
                        // -----------------------------------------------------
                        3'b011: begin
                            // Autopull before shifting if OSR already reached pull_thresh
                            if (autopull && (out_cnt_reg >= pull_thresh)) begin
                                if (tx_empty) begin
                                    stalled_reg <= 1'b1;
                                end else begin
                                    osr         <= tx_data;
                                    out_cnt_reg <= 5'd0;
                                    tx_rd_en    <= 1'b1;
                                end
                            end else begin
                                if (sideset_bits != 2'd0) begin
                                    out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                                end

                                case (arg[7:5])
                                    3'b000: begin // PINS
                                        if (open_drain_en) begin
                                            // Drive 0 on out_val; use ~out_bits on dir_val for open-drain!
                                            out_val <= out_with_ss & ~out_win_mask;
                                            dir_val <= (dir_val & ~out_win_mask[15:8]) | (~wr_shifted_to_pins[15:8] & out_win_mask[15:8]);
                                        end else begin
                                            out_val <= (out_with_ss & ~out_win_mask) | (wr_shifted_to_pins & out_win_mask);
                                        end
                                    end
                                    3'b001: reg_x   <= out_bits;
                                    3'b010: reg_y   <= out_bits;
                                    3'b011: ; // NULL
                                    3'b100: dir_val <= (dir_val & ~out_win_mask[15:8]) | (wr_shifted_to_pins[15:8] & out_win_mask[15:8]);
                                    3'b101: ; // PC handled below
                                    3'b110: isr     <= out_bits;
                                    3'b111: ; // reserved
                                endcase

                                osr         <= osr_next;
                                out_cnt_reg <= out_cnt_sat;

                                // Inline CRC feed on OUT
                                if (crc_out_en) begin
                                    if (bit_cnt_eff == 5'd1) begin
                                        crc_reg <= crc_step1(crc_reg, out_bits[0], crc_poly, crc_msb_first);
                                    end else begin
                                        crc_shift_buf <= crc_msb_first ?
                                                         (out_bits << (5'd16 - bit_cnt_eff)) :
                                                         out_bits;
                                        crc_rem <= bit_cnt_eff;
                                    end
                                end

                                pc        <= (arg[7:5] == 3'b101) ? out_bits[ADDR_W-1:0] : pc_inc;
                                delay_cnt <= delay_val;
                            end
                        end

                        // -----------------------------------------------------
                        // 100: PUSH / PULL
                        // -----------------------------------------------------
                        3'b100: begin
                            if (arg[7] == 1'b0) begin
                                // PUSH
                                if (arg[6] && (in_cnt < push_thresh)) begin
                                    if (sideset_bits != 2'd0) begin
                                        out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                                    end
                                    pc        <= pc_inc;
                                    delay_cnt <= delay_val;
                                end else if (rx_full && arg[5]) begin
                                    stalled_reg <= 1'b1;
                                end else begin
                                    if (sideset_bits != 2'd0) begin
                                        out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                                    end
                                    if (!rx_full) begin
                                        rx_data  <= isr;
                                        rx_wr_en <= 1'b1;
                                    end
                                    isr       <= 16'd0;
                                    in_cnt    <= 5'd0;
                                    pc        <= pc_inc;
                                    delay_cnt <= delay_val;
                                end
                            end else begin
                                // PULL
                                if (arg[6] && (out_cnt_reg < pull_thresh)) begin
                                    if (sideset_bits != 2'd0) begin
                                        out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                                    end
                                    pc        <= pc_inc;
                                    delay_cnt <= delay_val;
                                end else if (tx_empty && arg[5]) begin
                                    stalled_reg <= 1'b1;
                                end else begin
                                    if (sideset_bits != 2'd0) begin
                                        out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                                    end
                                    if (!tx_empty) begin
                                        osr      <= tx_data;
                                        tx_rd_en <= 1'b1;
                                    end else begin
                                        osr <= reg_x;
                                    end
                                    out_cnt_reg <= 5'd0;
                                    pc          <= pc_inc;
                                    delay_cnt   <= delay_val;
                                end
                            end
                        end

                        // -----------------------------------------------------
                        // 101: MOV
                        // -----------------------------------------------------
                        3'b101: begin
                            if (sideset_bits != 2'd0) begin
                                out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                            end
                            case (arg[7:5])
                                3'b000: out_val <= (out_with_ss & ~out_win_mask) | (wr_shifted_to_pins & out_win_mask);
                                3'b001: reg_x   <= mov_val;
                                3'b010: reg_y   <= mov_val;
                                3'b011: dir_val <= (dir_val & ~out_win_mask[15:8]) | (wr_shifted_to_pins[15:8] & out_win_mask[15:8]);
                                3'b100: crc_reg <= mov_val;
                                3'b101: ; // PC handled below
                                3'b110: begin
                                    isr    <= mov_val;
                                    in_cnt <= 5'd0;
                                end
                                3'b111: begin
                                    osr         <= mov_val;
                                    out_cnt_reg <= 5'd0;
                                end
                            endcase
                            pc        <= (arg[7:5] == 3'b101) ? mov_val[ADDR_W-1:0] : pc_inc;
                            delay_cnt <= delay_val;
                        end

                        // -----------------------------------------------------
                        // 110: IRQ
                        // -----------------------------------------------------
                        3'b110: begin
                            if (sideset_bits != 2'd0) begin
                                out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                            end
                            if (arg[7]) begin
                                // CLR
                                evt_clr[irq_idx] <= 1'b1;
                                pc               <= pc_inc;
                                delay_cnt        <= delay_val;
                            end else if (arg[6]) begin
                                // SET & WAIT until cleared
                                if (!evt_in[irq_idx] && !stalled_reg) begin
                                    evt_set[irq_idx] <= 1'b1;
                                    stalled_reg      <= 1'b1;
                                end else if (evt_in[irq_idx]) begin
                                    stalled_reg <= 1'b1;
                                end else begin
                                    pc        <= pc_inc;
                                    delay_cnt <= delay_val;
                                end
                            end else begin
                                // SET
                                evt_set[irq_idx] <= 1'b1;
                                pc               <= pc_inc;
                                delay_cnt        <= delay_val;
                            end
                        end

                        // -----------------------------------------------------
                        // 111: SET
                        // -----------------------------------------------------
                        3'b111: begin
                            if (sideset_bits != 2'd0) begin
                                out_val <= (out_val & ~sideset_win_mask) | (ss_shifted_to_pins & sideset_win_mask);
                            end
                            case (arg[7:5])
                                3'b000: out_val <= (out_with_ss & ~set_win_mask) | (wr_shifted_to_pins & set_win_mask);
                                3'b001: reg_x   <= {11'd0, arg[4:0]};
                                3'b010: reg_y   <= {11'd0, arg[4:0]};
                                3'b011: begin
                                    crc_in_en     <= arg[0];
                                    crc_out_en    <= arg[1];
                                    if (arg[2]) begin
                                        crc_reg <= crc_seed;
                                    end
                                    crc_msb_first <= arg[3];
                                end
                                3'b100: dir_val <= (dir_val & ~set_win_mask[15:8]) | (wr_shifted_to_pins[15:8] & set_win_mask[15:8]);
                                3'b101: reg_x   <= reg_x + {11'd0, arg[4:0]};
                                3'b110: reg_x   <= {arg[4:0], reg_x[10:0]};
                                3'b111: reg_y   <= {arg[4:0], reg_y[10:0]};
                            endcase
                            pc        <= pc_inc;
                            delay_cnt <= delay_val;
                        end
                    endcase
                end
            end
        end
    end

    wire _unused_core = &{cfg_pinctrl1[15:13], cfg_execctrl[11], cfg_execctrl[5], 1'b0};

endmodule

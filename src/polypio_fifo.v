/*
 * Copyright (c) 2026 PolyPIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Synchronous parameterizable FIFO with combinational head read.
 */

`default_nettype none

module polypio_fifo #(
    parameter WIDTH = 16,
    parameter DEPTH = 4
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             clear,

    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    output wire             full,

    input  wire             rd_en,
    output wire [WIDTH-1:0] rd_data,
    output wire             empty,

    output wire [3:0]       level
);

    localparam PTR_W = $clog2(DEPTH);
    localparam integer LAST_INT = DEPTH - 1;
    localparam [PTR_W-1:0] LAST_IDX = LAST_INT[PTR_W-1:0];

    reg [WIDTH-1:0] mem [0:DEPTH-1];
    reg [PTR_W-1:0] wr_ptr;
    reg [PTR_W-1:0] rd_ptr;
    reg [PTR_W:0]   count;

    wire do_wr = wr_en && (!full || rd_en);
    wire do_rd = rd_en && !empty;

    assign full    = (count == DEPTH[PTR_W:0]);
    assign empty   = (count == {(PTR_W+1){1'b0}});
    assign rd_data = empty ? {WIDTH{1'b0}} : mem[rd_ptr];
    assign level   = {{(4-(PTR_W+1)){1'b0}}, count};

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= {PTR_W{1'b0}};
            rd_ptr <= {PTR_W{1'b0}};
            count  <= {(PTR_W+1){1'b0}};
            for (i = 0; i < DEPTH; i = i + 1) begin
                mem[i] <= {WIDTH{1'b0}};
            end
        end else if (clear) begin
            wr_ptr <= {PTR_W{1'b0}};
            rd_ptr <= {PTR_W{1'b0}};
            count  <= {(PTR_W+1){1'b0}};
        end else begin
            if (do_wr) begin
                mem[wr_ptr] <= wr_data;
                wr_ptr <= (wr_ptr == LAST_IDX) ? {PTR_W{1'b0}} : (wr_ptr + {{(PTR_W-1){1'b0}}, 1'b1});
            end
            if (do_rd) begin
                rd_ptr <= (rd_ptr == LAST_IDX) ? {PTR_W{1'b0}} : (rd_ptr + {{(PTR_W-1){1'b0}}, 1'b1});
            end
            case ({do_wr, do_rd})
                2'b10:   count <= count + {{PTR_W{1'b0}}, 1'b1};
                2'b01:   count <= count - {{PTR_W{1'b0}}, 1'b1};
                default: count <= count;
            endcase
        end
    end

endmodule

// Copyright (c) 2011-2026 Columbia University, System Level Design Group
// SPDX-License-Identifier: Apache-2.0
//
// Behavioural stand-ins for the dual-port BRAM wrappers in
// $ESP_ROOT/rtl/techmap/virtex7/mem, so the FPGA localmem path (`XILINX_FPGA)
// can be simulated without the Xilinx unisim libraries. Same ports and
// semantics: CEn-gated, WRITE_FIRST, WEMn unused, 5 ps input transport delay.

`timescale 1ps / 1ps

module tb_bram_dp #(
    parameter int WORDS = 512,
    parameter int WIDTH = 32,
    parameter int AW    = 9
) (
    input  logic            CLK0,
    input  logic [AW-1:0]   A0,
    input  logic [WIDTH-1:0] D0,
    output logic [WIDTH-1:0] Q0,
    input  logic            WE0,
    input  logic [WIDTH-1:0] WEM0,
    input  logic            CE0,
    input  logic            CLK1,
    input  logic [AW-1:0]   A1,
    input  logic [WIDTH-1:0] D1,
    output logic [WIDTH-1:0] Q1,
    input  logic            WE1,
    input  logic [WIDTH-1:0] WEM1,
    input  logic            CE1
);

    // zero-initialized like RAMB16_* INIT_xx: the L2 reset walk clears only the
    // state BRAM, so evict_way has to come up defined on its own
    logic [WIDTH-1:0] ram [WORDS] = '{default: '0};

    logic [AW-1:0]    a0_d, a1_d;
    logic [WIDTH-1:0] d0_d, d1_d;
    logic             we0_d, we1_d, ce0_d, ce1_d;

    always @(*) begin
        #5;
        a0_d  = A0;
        a1_d  = A1;
        d0_d  = D0;
        d1_d  = D1;
        we0_d = WE0;
        we1_d = WE1;
        ce0_d = CE0;
        ce1_d = CE1;
    end

    always @(posedge CLK0) begin
        if (ce0_d) begin
            if (we0_d) begin
                ram[a0_d] <= d0_d;
                Q0        <= d0_d;
            end else begin
                Q0 <= ram[a0_d];
            end
        end
    end

    always @(posedge CLK1) begin
        if (ce1_d) begin
            if (we1_d) begin
                ram[a1_d] <= d1_d;
                Q1        <= d1_d;
            end else begin
                Q1 <= ram[a1_d];
            end
        end
    end

endmodule

module BRAM_512x32 (
    input CLK0, input [8:0] A0, input [31:0] D0, output [31:0] Q0,
    input WE0, input [31:0] WEM0, input CE0,
    input CLK1, input [8:0] A1, input [31:0] D1, output [31:0] Q1,
    input WE1, input [31:0] WEM1, input CE1
);
    tb_bram_dp #(.WORDS(512), .WIDTH(32), .AW(9)) i_ram (.*);
endmodule

module BRAM_1024x16 (
    input CLK0, input [9:0] A0, input [15:0] D0, output [15:0] Q0,
    input WE0, input [15:0] WEM0, input CE0,
    input CLK1, input [9:0] A1, input [15:0] D1, output [15:0] Q1,
    input WE1, input [15:0] WEM1, input CE1
);
    tb_bram_dp #(.WORDS(1024), .WIDTH(16), .AW(10)) i_ram (.*);
endmodule

module BRAM_2048x8 (
    input CLK0, input [10:0] A0, input [7:0] D0, output [7:0] Q0,
    input WE0, input [7:0] WEM0, input CE0,
    input CLK1, input [10:0] A1, input [7:0] D1, output [7:0] Q1,
    input WE1, input [7:0] WEM1, input CE1
);
    tb_bram_dp #(.WORDS(2048), .WIDTH(8), .AW(11)) i_ram (.*);
endmodule

module BRAM_4096x4 (
    input CLK0, input [11:0] A0, input [3:0] D0, output [3:0] Q0,
    input WE0, input [3:0] WEM0, input CE0,
    input CLK1, input [11:0] A1, input [3:0] D1, output [3:0] Q1,
    input WE1, input [3:0] WEM1, input CE1
);
    tb_bram_dp #(.WORDS(4096), .WIDTH(4), .AW(12)) i_ram (.*);
endmodule

module BRAM_8192x2 (
    input CLK0, input [12:0] A0, input [1:0] D0, output [1:0] Q0,
    input WE0, input [1:0] WEM0, input CE0,
    input CLK1, input [12:0] A1, input [1:0] D1, output [1:0] Q1,
    input WE1, input [1:0] WEM1, input CE1
);
    tb_bram_dp #(.WORDS(8192), .WIDTH(2), .AW(13)) i_ram (.*);
endmodule

module BRAM_16384x1 (
    input CLK0, input [13:0] A0, input D0, output Q0,
    input WE0, input WEM0, input CE0,
    input CLK1, input [13:0] A1, input D1, output Q1,
    input WE1, input WEM1, input CE1
);
    tb_bram_dp #(.WORDS(16384), .WIDTH(1), .AW(14)) i_ram (.*);
endmodule

// Copyright (c) 2011-2026 Columbia University, System Level Design Group
// SPDX-License-Identifier: Apache-2.0
//
// Behavioural single-port SRAM for the ASIC localmem path. Same as sram_behav
// in rtl/cores/ariane/ariane/src/common_cells/src/sram.sv, carried here so tb/
// builds do not reach outside esp-caches.

`timescale 1ps / 1ps

module sram_behav #(
    parameter int unsigned DATA_WIDTH = 64,
    parameter int unsigned NUM_WORDS  = 1024
) (
    input  logic                         clk_i,
    input  logic                         req_i,
    input  logic                         we_i,
    input  logic [$clog2(NUM_WORDS)-1:0] addr_i,
    input  logic [DATA_WIDTH-1:0]        wdata_i,
    input  logic [DATA_WIDTH-1:0]        be_i,
    output logic [DATA_WIDTH-1:0]        rdata_o
);

    logic [DATA_WIDTH-1:0]        ram [NUM_WORDS-1:0];
    logic [$clog2(NUM_WORDS)-1:0] raddr_q;

    // zero-initialized: the L2 reset walk clears only the state field, so
    // evict_way has to come up defined. raddr_q is left alone - initializing it
    // would make it a second driver of an always_ff output.
    initial
        for (int i = 0; i < NUM_WORDS; i++) ram[i] = '0;

    always_ff @(posedge clk_i) begin
        if (req_i) begin
            if (!we_i) raddr_q <= addr_i;
            else
                for (int i = 0; i < DATA_WIDTH; i++)
                    if (be_i[i]) ram[addr_i][i] <= wdata_i[i];
        end
    end

    assign rdata_o = ram[raddr_q];

endmodule

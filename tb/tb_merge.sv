// Copyright (c) 2011-2026 Columbia University, System Level Design Group
// SPDX-License-Identifier: Apache-2.0
//
// Round-robin merge of N valid/ready sources onto one destination, used
// wherever several tiles share an input port of the L2 or the LLC.

`timescale 1ns / 1ps

module tb_merge #(
    parameter int N     = 2,
    parameter int WIDTH = 8
) (
    input  logic             clk,
    input  logic             rst,

    input  logic [N-1:0]     in_valid,
    output logic [N-1:0]     in_ready,
    input  logic [WIDTH-1:0] in_data [N],

    output logic             out_valid,
    input  logic             out_ready,
    output logic [WIDTH-1:0] out_data
);

    int ptr;
    int sel;

    always_comb begin
        sel = -1;
        for (int k = 0; k < N; k++) begin
            if (sel < 0 && in_valid[(ptr + k) % N]) sel = (ptr + k) % N;
        end
    end

    assign out_valid = (sel >= 0);
    assign out_data  = (sel >= 0) ? in_data[sel] : '0;

    always_comb begin
        in_ready = '0;
        if (sel >= 0 && out_ready) in_ready[sel] = 1'b1;
    end

    always_ff @(posedge clk or negedge rst) begin
        if (!rst) ptr <= 0;
        else if (out_valid && out_ready) ptr <= (sel + 1) % N;
    end

endmodule

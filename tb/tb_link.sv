// Copyright (c) 2011-2026 Columbia University, System Level Design Group
// SPDX-License-Identifier: Apache-2.0
//
// In-order valid/ready link with a randomized per-item latency, standing in for
// one NoC plane between two tiles. An item's release time is never earlier than
// that of the item before it, so a large draw delays everything behind it.

`timescale 1ns / 1ps

module tb_link #(
    parameter int WIDTH     = 8,
    parameter int DEPTH     = 64,
    parameter int MIN_DELAY = 1,
    parameter int MAX_DELAY = 8,
    parameter int SALT      = 1,
    parameter int STALL_PCT  = 20
) (
    input  logic             clk,
    input  logic             rst,
    input  logic [31:0]      seed_i,

    input  logic             in_valid,
    output logic             in_ready,
    input  logic [WIDTH-1:0] in_data,

    output logic             out_valid,
    input  logic             out_ready,
    output logic [WIDTH-1:0] out_data
);

    localparam int SPAN = MAX_DELAY - MIN_DELAY + 1;

    logic [WIDTH-1:0] q_data [DEPTH];
    longint unsigned  q_rel  [DEPTH];

    int              head, tail, cnt;
    longint unsigned now, last_rel;
    logic [31:0]     rnd, srnd;
    logic            stall;

    function automatic logic [31:0] xs32(logic [31:0] x);
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x;
    endfunction

    logic [31:0]     rnd_next;
    longint unsigned rel_next;
    logic            push, pop;

    assign rnd_next  = xs32(rnd);
    assign rel_next  = (now + MIN_DELAY + (rnd_next % SPAN) > last_rel) ?
                       now + MIN_DELAY + (rnd_next % SPAN) : last_rel;

    // the real wrappers gate these on NoC queue-full, so stall at random too
    assign in_ready  = (cnt < DEPTH) && !stall;
    assign out_valid = (cnt > 0) && (now >= q_rel[head]);
    assign out_data  = q_data[head];

    assign push = in_valid  && in_ready;
    assign pop  = out_valid && out_ready;

    always_ff @(posedge clk or negedge rst) begin
        if (!rst) begin
            head     <= 0;
            tail     <= 0;
            cnt      <= 0;
            now      <= 0;
            last_rel <= 0;
            rnd      <= (seed_i ^ SALT) | 32'h1;
            srnd     <= (seed_i ^ ~SALT) | 32'h1;
            stall    <= 1'b0;
        end else begin
            now  <= now + 1;
            srnd <= xs32(srnd);
            stall <= ((xs32(srnd) % 100) < STALL_PCT);

            if (push) begin
                q_data[tail] <= in_data;
                q_rel[tail]  <= rel_next;
                tail         <= (tail == DEPTH - 1) ? 0 : tail + 1;
                last_rel     <= rel_next;
                rnd          <= rnd_next;
            end

            if (pop) begin
                head <= (head == DEPTH - 1) ? 0 : head + 1;
            end

            cnt <= cnt + (push ? 1 : 0) - (pop ? 1 : 0);
        end
    end

endmodule

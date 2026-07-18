// Copyright (c) 2011-2023 Columbia University, System Level Design Group
// SPDC-License-Identifier: Apache-2.0

`timescale 1ps / 1ps
`include "cache_consts.svh"
`include "cache_types.svh"

// l2_wrapper.sv
// Author: Joseph Zuckerman
// top level wrapper for l2 cache

module l2_rtl_top(
    (* mark_debug = "true" *) input logic clk,
    (* mark_debug = "true" *) input logic rst,
    (* mark_debug = "true" *) input logic l2_cpu_req_valid,
    (* mark_debug = "true" *) input cpu_msg_t l2_cpu_req_data_cpu_msg,
    (* mark_debug = "true" *) input hsize_t l2_cpu_req_data_hsize,
    (* mark_debug = "true" *) input logic[1:0] l2_cpu_req_data_hprot,
    (* mark_debug = "true" *) input addr_t l2_cpu_req_data_addr,
    (* mark_debug = "true" *) input word_t l2_cpu_req_data_word,
    (* mark_debug = "true" *) input amo_t l2_cpu_req_data_amo,
    (* mark_debug = "true" *) input logic l2_fwd_in_valid,
    (* mark_debug = "true" *) input mix_msg_t l2_fwd_in_data_coh_msg,
    (* mark_debug = "true" *) input line_addr_t l2_fwd_in_data_addr,
    (* mark_debug = "true" *) input cache_id_t l2_fwd_in_data_req_id,
    (* mark_debug = "true" *) input logic l2_rsp_in_valid,
    (* mark_debug = "true" *) input coh_msg_t l2_rsp_in_data_coh_msg,
    (* mark_debug = "true" *) input line_addr_t l2_rsp_in_data_addr,
    (* mark_debug = "true" *) input line_t l2_rsp_in_data_line,
    (* mark_debug = "true" *) input invack_cnt_t l2_rsp_in_data_invack_cnt,
    (* mark_debug = "true" *) input logic l2_req_out_ready,
    (* mark_debug = "true" *) input logic l2_rsp_out_ready,
    (* mark_debug = "true" *) input logic l2_rd_rsp_ready,
    (* mark_debug = "true" *) input logic l2_flush_valid,
    (* mark_debug = "true" *) input logic l2_flush_data,
    (* mark_debug = "true" *) input logic l2_inval_ready,
    (* mark_debug = "true" *) input logic l2_stats_ready,
    (* mark_debug = "true" *) input logic l2_bresp_ready,

    (* mark_debug = "true" *) output logic l2_cpu_req_ready,
    (* mark_debug = "true" *) output logic l2_fwd_in_ready,
    (* mark_debug = "true" *) output logic l2_rsp_in_ready,
    (* mark_debug = "true" *) output logic l2_req_out_valid,
    (* mark_debug = "true" *) output coh_msg_t l2_req_out_data_coh_msg,
    (* mark_debug = "true" *) output logic[1:0] l2_req_out_data_hprot,
    (* mark_debug = "true" *) output line_addr_t l2_req_out_data_addr,
    (* mark_debug = "true" *) output line_t l2_req_out_data_line,
    (* mark_debug = "true" *) output logic l2_rsp_out_valid,
    (* mark_debug = "true" *) output coh_msg_t l2_rsp_out_data_coh_msg,
    (* mark_debug = "true" *) output cache_id_t l2_rsp_out_data_req_id,
    (* mark_debug = "true" *) output logic[1:0] l2_rsp_out_data_to_req,
    (* mark_debug = "true" *) output line_addr_t l2_rsp_out_data_addr,
    (* mark_debug = "true" *) output line_t l2_rsp_out_data_line,
    (* mark_debug = "true" *) output logic l2_rd_rsp_valid,
    (* mark_debug = "true" *) output line_t l2_rd_rsp_data_line,
    (* mark_debug = "true" *) output logic l2_flush_ready,
    (* mark_debug = "true" *) output logic l2_inval_valid,
    (* mark_debug = "true" *) output l2_inval_addr_t l2_inval_data_addr,
    (* mark_debug = "true" *) output logic[1:0] l2_inval_data_hprot,
    (* mark_debug = "true" *) output logic l2_stats_valid,
    (* mark_debug = "true" *) output logic l2_stats_data,
    (* mark_debug = "true" *) output logic flush_done,
    (* mark_debug = "true" *) output logic l2_bresp_valid,
    (* mark_debug = "true" *) output bresp_t l2_bresp_data
    );

    l2_cpu_req_t l2_cpu_req_i();
    assign l2_cpu_req_i.cpu_msg = l2_cpu_req_data_cpu_msg;
    assign l2_cpu_req_i.hsize = l2_cpu_req_data_hsize;
    assign l2_cpu_req_i.hprot = l2_cpu_req_data_hprot[0];
    assign l2_cpu_req_i.addr = l2_cpu_req_data_addr;
    assign l2_cpu_req_i.word = l2_cpu_req_data_word;
    assign l2_cpu_req_i.amo = l2_cpu_req_data_amo;

    l2_fwd_in_t l2_fwd_in_i();
    assign l2_fwd_in_i.coh_msg = l2_fwd_in_data_coh_msg;
    assign l2_fwd_in_i.addr = l2_fwd_in_data_addr;
    assign l2_fwd_in_i.req_id = l2_fwd_in_data_req_id;

    l2_rsp_in_t l2_rsp_in_i();
    assign l2_rsp_in_i.coh_msg = l2_rsp_in_data_coh_msg;
    assign l2_rsp_in_i.addr = l2_rsp_in_data_addr;
    assign l2_rsp_in_i.line = l2_rsp_in_data_line;
    assign l2_rsp_in_i.invack_cnt = l2_rsp_in_data_invack_cnt;

    l2_req_out_t l2_req_out();
    assign l2_req_out_data_coh_msg = l2_req_out.coh_msg;
    assign l2_req_out_data_hprot = {1'b0,  l2_req_out.hprot};
    assign l2_req_out_data_addr = l2_req_out.addr;
    assign l2_req_out_data_line = l2_req_out.line;

    l2_rsp_out_t l2_rsp_out();
    assign l2_rsp_out_data_coh_msg = l2_rsp_out.coh_msg;
    assign l2_rsp_out_data_req_id = l2_rsp_out.req_id;
    assign l2_rsp_out_data_to_req = l2_rsp_out.to_req;
    assign l2_rsp_out_data_addr = l2_rsp_out.addr;
    assign l2_rsp_out_data_line = l2_rsp_out.line;

    l2_rd_rsp_t l2_rd_rsp();
    assign l2_rd_rsp_data_line = l2_rd_rsp.line;

    logic l2_flush_i;
    assign l2_flush_i = l2_flush_data;

    l2_inval_t l2_inval();
    assign l2_inval_data_addr = l2_inval.addr;
    assign l2_inval_data_hprot = {1'b0, l2_inval.hprot};

    bresp_t l2_bresp;
    assign l2_bresp_data = l2_bresp;

`ifdef STATS_ENABLE
    logic l2_stats;
    assign l2_stats_data = l2_stats;
`endif

    l2_core l2_u(.*);
endmodule


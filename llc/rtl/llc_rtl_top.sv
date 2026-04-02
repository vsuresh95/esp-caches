// Copyright (c) 2011-2023 Columbia University, System Level Design Group
// SPDC-License-Identifier: Apache-2.0

`timescale 1ps / 1ps
`include "cache_consts.svh"
`include "cache_types.svh"

//  llc_wrapper.sv
//  Author: Joseph Zuckerman
//  Packs incoming signals into interfaces to pass to LLC controller

module llc_rtl_top(
        (* mark_debug = "true" *) input logic clk,
        (* mark_debug = "true" *) input logic rst,
        (* mark_debug = "true" *) input mix_msg_t llc_req_in_data_coh_msg,
        (* mark_debug = "true" *) input logic[1:0] llc_req_in_data_hprot,
        (* mark_debug = "true" *) input line_addr_t llc_req_in_data_addr,
        (* mark_debug = "true" *) input line_t llc_req_in_data_line,
        (* mark_debug = "true" *) input cache_id_t llc_req_in_data_req_id,
        (* mark_debug = "true" *) input word_offset_t llc_req_in_data_word_offset,
        (* mark_debug = "true" *) input word_offset_t llc_req_in_data_valid_words,
        (* mark_debug = "true" *) input logic llc_req_in_valid,
        (* mark_debug = "true" *) input mix_msg_t llc_dma_req_in_data_coh_msg,
        (* mark_debug = "true" *) input logic llc_dma_req_in_data_atomic,
        (* mark_debug = "true" *) input logic[1:0] llc_dma_req_in_data_hprot,
        (* mark_debug = "true" *) input line_addr_t llc_dma_req_in_data_addr,
        (* mark_debug = "true" *) input line_t llc_dma_req_in_data_line,
        (* mark_debug = "true" *) input llc_coh_dev_id_t llc_dma_req_in_data_req_id,
        (* mark_debug = "true" *) input word_offset_t llc_dma_req_in_data_word_offset,
        (* mark_debug = "true" *) input word_offset_t llc_dma_req_in_data_valid_words,
        (* mark_debug = "true" *) input logic llc_dma_req_in_valid,
        (* mark_debug = "true" *) input coh_msg_t llc_rsp_in_data_coh_msg,
        (* mark_debug = "true" *) input line_addr_t llc_rsp_in_data_addr,
        (* mark_debug = "true" *) input line_t llc_rsp_in_data_line,
        (* mark_debug = "true" *) input cache_id_t llc_rsp_in_data_req_id,
        (* mark_debug = "true" *) input logic llc_rsp_in_valid,
        (* mark_debug = "true" *) input line_t llc_mem_rsp_data_line,
        (* mark_debug = "true" *) input logic llc_mem_rsp_valid,
        (* mark_debug = "true" *) input logic llc_rst_tb_valid,
        (* mark_debug = "true" *) input logic llc_rst_tb_data,
        (* mark_debug = "true" *) input logic llc_rsp_out_ready,
        (* mark_debug = "true" *) input logic llc_dma_rsp_out_ready,
        (* mark_debug = "true" *) input logic llc_fwd_out_ready,
        (* mark_debug = "true" *) input logic llc_mem_req_ready,
        (* mark_debug = "true" *) input logic llc_rst_tb_done_ready,
      
        (* mark_debug = "true" *) output logic llc_req_in_ready,
        (* mark_debug = "true" *) output logic llc_dma_req_in_ready,
        (* mark_debug = "true" *) output logic llc_rsp_in_ready,
        (* mark_debug = "true" *) output logic llc_mem_rsp_ready,
        (* mark_debug = "true" *) output logic llc_rst_tb_ready,
        (* mark_debug = "true" *) output logic llc_rsp_out_valid,
        (* mark_debug = "true" *) output coh_msg_t llc_rsp_out_data_coh_msg,
        (* mark_debug = "true" *) output line_addr_t llc_rsp_out_data_addr,
        (* mark_debug = "true" *) output line_t llc_rsp_out_data_line,
        (* mark_debug = "true" *) output invack_cnt_t llc_rsp_out_data_invack_cnt,
        (* mark_debug = "true" *) output cache_id_t llc_rsp_out_data_req_id,
        (* mark_debug = "true" *) output cache_id_t llc_rsp_out_data_dest_id,
        (* mark_debug = "true" *) output word_offset_t llc_rsp_out_data_word_offset,
        (* mark_debug = "true" *) output logic llc_dma_rsp_out_valid,
        (* mark_debug = "true" *) output coh_msg_t llc_dma_rsp_out_data_coh_msg,
        (* mark_debug = "true" *) output logic llc_dma_rsp_out_data_atomic,
        (* mark_debug = "true" *) output line_addr_t  llc_dma_rsp_out_data_addr,
        (* mark_debug = "true" *) output line_t llc_dma_rsp_out_data_line,
        (* mark_debug = "true" *) output invack_cnt_t llc_dma_rsp_out_data_invack_cnt,
        (* mark_debug = "true" *) output llc_coh_dev_id_t llc_dma_rsp_out_data_req_id,
        (* mark_debug = "true" *) output cache_id_t llc_dma_rsp_out_data_dest_id,
        (* mark_debug = "true" *) output word_offset_t llc_dma_rsp_out_data_word_offset,
        (* mark_debug = "true" *) output logic llc_fwd_out_valid,
        (* mark_debug = "true" *) output mix_msg_t llc_fwd_out_data_coh_msg,
        (* mark_debug = "true" *) output line_addr_t llc_fwd_out_data_addr,
        (* mark_debug = "true" *) output cache_id_t llc_fwd_out_data_req_id,
        (* mark_debug = "true" *) output cache_id_t llc_fwd_out_data_dest_id,
        (* mark_debug = "true" *) output logic llc_mem_req_valid,
        (* mark_debug = "true" *) output logic llc_mem_req_data_hwrite,
        (* mark_debug = "true" *) output hsize_t llc_mem_req_data_hsize,
        (* mark_debug = "true" *) output logic[1:0] llc_mem_req_data_hprot,
        (* mark_debug = "true" *) output line_addr_t llc_mem_req_data_addr,
        (* mark_debug = "true" *) output line_t llc_mem_req_data_line,
        (* mark_debug = "true" *) output logic llc_rst_tb_done_valid,
        (* mark_debug = "true" *) output logic llc_rst_tb_done_data
`ifdef STATS_ENABLE
        , input logic llc_stats_ready,
        output logic llc_stats_valid,
        output logic llc_stats_data
`endif     
        );

      //llc req in 
      llc_req_in_t llc_req_in_i();
      assign llc_req_in_i.coh_msg     = llc_req_in_data_coh_msg;
      assign llc_req_in_i.hprot       = llc_req_in_data_hprot[0];
      assign llc_req_in_i.addr        = llc_req_in_data_addr;
      assign llc_req_in_i.line        = llc_req_in_data_line;
      assign llc_req_in_i.req_id      = llc_req_in_data_req_id;
      assign llc_req_in_i.word_offset = llc_req_in_data_word_offset;
      assign llc_req_in_i.valid_words = llc_req_in_data_valid_words;

      //llc dma req in 
      llc_dma_req_in_t llc_dma_req_in_i();
      assign llc_dma_req_in_i.coh_msg     = llc_dma_req_in_data_coh_msg;
      assign llc_dma_req_in_i.atomic      = llc_dma_req_in_data_atomic;
      assign llc_dma_req_in_i.hprot       = llc_dma_req_in_data_hprot[0];
      assign llc_dma_req_in_i.addr        = llc_dma_req_in_data_addr;
      assign llc_dma_req_in_i.line        = llc_dma_req_in_data_line;
      assign llc_dma_req_in_i.req_id      = llc_dma_req_in_data_req_id;
      assign llc_dma_req_in_i.word_offset = llc_dma_req_in_data_word_offset;
      assign llc_dma_req_in_i.valid_words = llc_dma_req_in_data_valid_words;

      //llc rsp in
      llc_rsp_in_t llc_rsp_in_i();
      assign llc_rsp_in_i.coh_msg = llc_rsp_in_data_coh_msg;
      assign llc_rsp_in_i.addr    = llc_rsp_in_data_addr;
      assign llc_rsp_in_i.line    = llc_rsp_in_data_line;
      assign llc_rsp_in_i.req_id  = llc_rsp_in_data_req_id;
  
      //llc mem rsp 
      llc_mem_rsp_t llc_mem_rsp_i();
      assign llc_mem_rsp_i.line = llc_mem_rsp_data_line;
      
      //llc rst tb
      logic llc_rst_tb_i; 
      assign llc_rst_tb_i = llc_rst_tb_data;
 
      //llc rsp out
      llc_rsp_out_t llc_rsp_out();
      assign llc_rsp_out_data_coh_msg = llc_rsp_out.coh_msg;
      assign llc_rsp_out_data_addr = llc_rsp_out.addr;
      assign llc_rsp_out_data_line = llc_rsp_out.line;
      assign llc_rsp_out_data_invack_cnt = llc_rsp_out.invack_cnt;
      assign llc_rsp_out_data_req_id = llc_rsp_out.req_id;
      assign llc_rsp_out_data_dest_id = llc_rsp_out.dest_id;
      assign llc_rsp_out_data_word_offset = llc_rsp_out.word_offset;
        
      //llc dma rsp out
      llc_dma_rsp_out_t llc_dma_rsp_out();
      assign llc_dma_rsp_out_data_coh_msg = llc_dma_rsp_out.coh_msg;
      assign llc_dma_rsp_out_data_atomic = llc_dma_rsp_out.atomic;
      assign llc_dma_rsp_out_data_addr = llc_dma_rsp_out.addr;
      assign llc_dma_rsp_out_data_line = llc_dma_rsp_out.line;
      assign llc_dma_rsp_out_data_invack_cnt = llc_dma_rsp_out.invack_cnt;
      assign llc_dma_rsp_out_data_req_id = llc_dma_rsp_out.req_id;
      assign llc_dma_rsp_out_data_dest_id = llc_dma_rsp_out.dest_id;
      assign llc_dma_rsp_out_data_word_offset = llc_dma_rsp_out.word_offset;
     
      //llc fwd out 
      llc_fwd_out_t llc_fwd_out(); 
      assign llc_fwd_out_data_coh_msg = llc_fwd_out.coh_msg;
      assign llc_fwd_out_data_addr = llc_fwd_out.addr;
      assign llc_fwd_out_data_req_id = llc_fwd_out.req_id;
      assign llc_fwd_out_data_dest_id = llc_fwd_out.dest_id;

      //llc mem req
      llc_mem_req_t llc_mem_req();
      assign llc_mem_req_data_hwrite = llc_mem_req.hwrite;
      assign llc_mem_req_data_hsize = llc_mem_req.hsize;
      assign llc_mem_req_data_hprot = {1'b0, llc_mem_req.hprot};
      assign llc_mem_req_data_addr = llc_mem_req.addr;
      assign llc_mem_req_data_line = llc_mem_req.line;
      
      //llc rst tb done  
      logic llc_rst_tb_done;
      assign llc_rst_tb_done_data = llc_rst_tb_done; 

      //llc  stats
`ifdef STATS_ENABLE
      logic llc_stats;
      assign llc_stats_data = llc_stats;
`endif

      llc_core llc_core_u(.*);

endmodule


// Copyright (c) 2011-2026 Columbia University, System Level Design Group
// SPDX-License-Identifier: Apache-2.0
//
// Packed payloads for the testbench interconnect: each channel crosses tb_link
// as one flat vector.

`ifndef __ESP_TB_DEFS_SVH__
`define __ESP_TB_DEFS_SVH__

`include "cache_consts.svh"
`include "cache_types.svh"

// L2 -> LLC request, tagged with the sending L2's cache id
typedef struct packed {
    mix_msg_t     coh_msg;
    hprot_t       hprot;
    line_addr_t   addr;
    line_t        line;
    cache_id_t    req_id;
    word_offset_t word_offset;
    word_offset_t valid_words;
} tb_req_t;

// ACC -> LLC DMA request
typedef struct packed {
    mix_msg_t         coh_msg;
    logic             atomic;
    logic [2:0]       cmd;
    hprot_t           hprot;
    line_addr_t       addr;
    line_t            line;
    llc_coh_dev_id_t  req_id;
    dma_word_offset_t word_offset;
    dma_word_offset_t valid_words;
} tb_dma_req_t;

// L2 response; to_req[0] picks the destination: 0 = LLC, 1 = L2[req_id]
typedef struct packed {
    coh_msg_t   coh_msg;
    cache_id_t  req_id;
    logic [1:0] to_req;
    line_addr_t addr;
    line_t      line;
} tb_rsp_out_t;

// anything -> L2 response
typedef struct packed {
    coh_msg_t    coh_msg;
    line_addr_t  addr;
    line_t       line;
    invack_cnt_t invack_cnt;
} tb_rsp_in_t;

// LLC -> L2 forward, routed by dest_id
typedef struct packed {
    mix_msg_t   coh_msg;
    line_addr_t addr;
    cache_id_t  req_id;
    cache_id_t  dest_id;
} tb_fwd_t;

// LLC -> ACC DMA response, routed by req_id
typedef struct packed {
    coh_msg_t         coh_msg;
    logic             atomic;
    line_addr_t       addr;
    line_t            line;
    invack_cnt_t      invack_cnt;
    llc_coh_dev_id_t  req_id;
    cache_id_t        dest_id;
    dma_word_offset_t word_offset;
} tb_dma_rsp_t;

`endif // __ESP_TB_DEFS_SVH__

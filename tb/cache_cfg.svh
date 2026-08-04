// Copyright (c) 2011-2026 Columbia University, System Level Design Group
// SPDX-License-Identifier: Apache-2.0
//
// Unified cache configuration for the standalone L2 + LLC system testbench.
// The l2/ and llc/ trees each ship their own cache_cfg.svh with the same
// include guard, so a build that instantiates both needs a single merged copy.
// This file is the one on the include path for tb/ builds; it follows the
// layout that tools/socgen/socmap_gen.py emits for a real SoC.
//
// Overridable from the command line, e.g.
//   make sim L2_SETS=1024 LLC_SETS=4096
//
// Behavioural SRAM/BRAM sizing limits (see l2/rtl/l2_localmem_asic.sv and
// llc/rtl/llc_localmem_asic.sv field packing):
//   L2_SETS  >= 128   (L2_TAG_BITS  must be <= 21)
//   LLC_SETS >= 512   (LLC_TAG_BITS must be <= 19)
// The way ports of both localmems saturate at L2_NUM_PORTS/LLC_NUM_PORTS = 8, so
//   L2_WAYS  in {2, 4, 8}
//   LLC_WAYS in {2, 4, 8, 16}

`ifndef __CACHES_CFG_SVH__
`define __CACHES_CFG_SVH__

`define LLSC
`define LITTLE_ENDIAN
`define ADDR_BITS 32
`define BYTE_BITS 3

`ifndef CACHE_LINE_BYTES_LOG2
`define CACHE_LINE_BYTES_LOG2 4
`endif
`define WORD_BITS (`CACHE_LINE_BYTES_LOG2 - `BYTE_BITS)

`ifndef L2_WAYS
`define L2_WAYS 4
`endif
`ifndef L2_SETS
`define L2_SETS 128
`endif
`ifndef LLC_WAYS
`define LLC_WAYS 16
`endif
`ifndef LLC_SETS
`define LLC_SETS 512
`endif

`endif // __CACHES_CFG_SVH__

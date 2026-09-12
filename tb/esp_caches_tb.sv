// Copyright (c) 2011-2026 Columbia University, System Level Design Group
// SPDX-License-Identifier: Apache-2.0
//
// Randomized system testbench for the SystemVerilog ESP caches: N L2 caches,
// one LLC, a backing memory model, N Ariane-like CPU agents on l2_cpu_req and
// M GEMM-like accelerator agents on llc_dma_req_in. See README.md.

`timescale 1ns / 1ps

`include "cache_consts.svh"
`include "cache_types.svh"
`include "tb_defs.svh"

`ifndef ESP_TB_N_CPU
`define ESP_TB_N_CPU 2
`endif
`ifndef ESP_TB_N_ACC
`define ESP_TB_N_ACC 1
`endif

module esp_caches_tb;

    // ------------------------------------------------------------------
    // Configuration
    // ------------------------------------------------------------------

    localparam int N_CPU = `ESP_TB_N_CPU;
    localparam int N_ACC = `ESP_TB_N_ACC;

    localparam int LINE_BYTES = 1 << `OFFSET_BITS;   // 16
    localparam int DMA_WPL    = `DMA_WORDS_PER_LINE; // 32-bit words per line
    localparam int DMA_WPL_C  = `DMA_WORDS_PER_LINE;

    localparam logic [31:0] POOL_BASE [2] = '{32'h8000_0000, 32'h9f00_0000};
    localparam logic [31:0] DMA_BASE      = 32'ha020_0000;

    localparam int SETS_USED = 64;
    localparam int TAGS_USED = 64;
    // Instruction fetches get their own tags, as a real text segment does. Four
    // tags of one parity share an L2 set, so a set fills with instruction ways
    // that a data-only flush leaves resident.
    localparam int ITAGS     = 8;
    // one tag band of lock lines: every CPU LR/SCs these, so the reservation is
    // actually contended. Only a winning SC writes them, which keeps the golden
    // image sequence totally ordered.
    localparam int LTAGS     = 1;
    localparam int TAGS_RW   = TAGS_USED - ITAGS - LTAGS;
    localparam int LOCK_TAG  = TAGS_RW;
    localparam int POOL_LINES = SETS_USED * TAGS_USED;
    localparam int CPU_LINES  = 2 * POOL_LINES;

    localparam int HOT_SETS = 2;   // narrow in sets, wide in tags: forces recalls

    localparam int ACC_LINES     = 4 * `LLC_SETS;
    localparam int MAX_DMA_WORDS = 256 * DMA_WPL_C;   // 256 lines; see +dma_words
    localparam int DMA_WORDS_CAP  = (4 * `LLC_SETS - 2) * DMA_WPL_C;
    localparam int DMA_LINES     = (N_ACC > 0) ? N_ACC * ACC_LINES : 1;
    localparam int N_ACC_A       = (N_ACC > 0) ? N_ACC : 1;   // array sizing only

    // Lines the accelerators write and the CPUs read, which is the CPU/ACC
    // shared-buffer pattern an LLC-coherent (ACC_COH_RECALL) accelerator
    // produces: a DMA write must recall the line from the L2s that hold it and
    // the dirty line must still reach memory intact.
    localparam int SH_PER_ACC = 64;
    localparam int SH_LINES   = (N_ACC > 0) ? N_ACC * SH_PER_ACC : 0;
    // second shared block: written by the owning CPU and DMA-read by the
    // accelerator, i.e. the input buffer an LLC-coherent accelerator consumes.
    // This is the only way a DMA read makes the LLC recall a dirty L2 line.
    localparam int IN_PER_ACC = (N_ACC > 0) ? 64 : 0;
    localparam int IN_LINES   = (N_ACC > 0) ? N_ACC * IN_PER_ACC : 0;
    localparam int TOT_LINES  = CPU_LINES + SH_LINES + IN_LINES;

    // Region for the directed CAS scenarios: SC_TAGS distinct tags on each of
    // SC_SETS consecutive LLC sets, so one LLC set (or one L2 set) can be filled
    // and overflowed on demand. LLC_SETS-strided, hence one L2 set per s as well.
    localparam int SC_TAGS = ((`LLC_WAYS > `L2_WAYS) ? `LLC_WAYS : `L2_WAYS) + 2;
    localparam int SC_SETS = 8;
    localparam int SC_S_CAS   = 0;   // target + LLC-way fillers
    localparam int SC_S_LOCK  = 1;   // lock lines every accelerator contends for
    localparam int SC_S_COH   = 2;   // target + L2-way conflict lines
    localparam int SC_S_WOFF  = 3;   // word-offset walk
    localparam int SC_S_BURST = 4;   // 4 consecutive lines, sets 4..7
    localparam int N_LOCK     = 4;
    // clear of the sets the CPU pools (0..SETS_USED-1) and the hot DMA band use
    localparam int SC_SET0    = 200;
    localparam int SC_OFF = ((N_ACC * ACC_LINES + SH_LINES + IN_LINES + `LLC_SETS - 1)
                             / `LLC_SETS) * `LLC_SETS;

    localparam int LH_DEPTH = 16;   // golden images kept per line

    // Interconnect and memory timing
    localparam int LINK_DEPTH   = 8;
`ifdef ESP_TB_LINK_MIN
    localparam int LINK_MIN     = `ESP_TB_LINK_MIN;
`else
    localparam int LINK_MIN     = 1;
`endif
`ifdef ESP_TB_LINK_MAX
    localparam int LINK_MAX     = `ESP_TB_LINK_MAX;
`else
    localparam int LINK_MAX     = 12;
`endif
    // The LLC's forward and response channels reach an L2 in issue order: the L2
    // answers a forward from its array, so a PUTACK that overtook a forward would
    // make it answer from a way it has already given up. Build with
    // UNORDERED_LLC_OUT=1 to drop the assumption and count the damage.
`ifdef ESP_TB_UNORDERED_LLC_OUT
    localparam int LLC_OUT_MIN  = LINK_MIN;
    localparam int LLC_OUT_MAX  = LINK_MAX;
`else
    localparam int LLC_OUT_MIN  = LINK_MAX;
    localparam int LLC_OUT_MAX  = LINK_MAX;
`endif
    localparam int MEM_MIN_LAT  = 8;    // defaults; see +mem_lat_min / +mem_lat_max
    localparam int MEM_MAX_LAT  = 40;
    localparam int MEM_Q_DEPTH  = 16;

    // Runtime knobs (plusargs)
    int unsigned cfg_seed        = 1;
    longint      cfg_max_ops     = 20000;      // completed CPU ops + DMA transfers
    longint      cfg_max_cycles  = 200_000_000;
    int          cfg_max_errors  = 20;
    int          cfg_verbose     = 0;
    int          cfg_cpu_think   = 12;         // mean idle cycles between CPU ops
    int          cfg_acc_think   = 20;         // mean idle cycles between DMA transfers
    int          cfg_pct_write   = 35;
    int          cfg_pct_instr   = 10;
    int          cfg_pct_atomic  = 8;
    int          cfg_pct_hot     = 50;         // chance of picking a contended line
    int          cfg_hot_lines   = 24;
    int          cfg_pct_dma_wr  = 50;
    int          cfg_pct_dma_cas = 15;   // share of accelerator ops that are a CAS
    int          cfg_atomic_kinds = 6;   // atomic commands in play; 1 is compare-and-swap only
    int          cfg_pct_cas_lock = 20;  // share that take the contended lock lines
    int          cfg_pct_cas_dir  = 20;  // share of acc0 ops that run a directed scenario
    int          cfg_cas_scen     = -1;  // -1 = cycle through them, else force one
    int          cfg_cas_burst    = 6;   // CAS ops per back-to-back / flush burst
    int          cfg_final_flush = 1;
    int          cfg_stall_pct   = 15;         // receiver backpressure
    int          cfg_mem_stall   = 15;         // chance per cycle of a mem_req stall burst
    int          cfg_mem_stall_len = 120;      // longest mem_req stall burst
    int          cfg_pct_shared  = 30;         // chance of touching the CPU/DMA shared block
    int          cfg_pct_short   = 70;         // chance of a short DMA burst
    int          cfg_pct_inbuf   = 25;         // chance of touching an accelerator input buffer
    int          cfg_pct_flush   = 0;          // mid-run L2 flush: see README, "Deprioritised"
    line_addr_t  cfg_watch        = 0;         // +watch=<line addr>: trace one line
    int          cfg_pct_lock     = 30;        // chance an atomic targets a contended lock line
    int          cfg_pct_abandon  = 6;         // chance an LR is never followed by its SC
    int          cfg_llc_flush    = 0;         // mid-run LLC flush: see README, "Deprioritised"
    int          cfg_mem_lat_min = MEM_MIN_LAT;
    int          cfg_mem_lat_max = MEM_MAX_LAT;
    int          cfg_lrsc_gap    = 96;         // occasional long gap between LR and SC
    int          cfg_pct_break   = 25;         // chance of an access between LR and SC
    int          cfg_break_kind  = -1;         // -1 = random, else force one kind
    longint      cfg_report_every = 50000;    // cycles between +verbose progress lines
    int          cfg_dma_words   = MAX_DMA_WORDS;

    // ------------------------------------------------------------------
    // Clock and reset
    // ------------------------------------------------------------------

    logic clk = 1'b0;
    logic rst = 1'b0;
    always #5 clk = ~clk;

    longint cycles = 0;
    always @(posedge clk) if (rst) cycles <= cycles + 1;

    logic [31:0] seed_w;

    // per-process stream, so a seed reproduces a run whatever the scheduler does

    function automatic logic [31:0] xs32(logic [31:0] x);
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x;
    endfunction

    // ------------------------------------------------------------------
    // Address map
    // ------------------------------------------------------------------

    function automatic int mk_idx(int pool, int st, int tg);
        return pool * POOL_LINES + tg * SETS_USED + st;
    endfunction

    function automatic int idx_owner(int idx);
        return ((idx % POOL_LINES) / SETS_USED) % N_CPU;
    endfunction

    function automatic logic [31:0] cpu_line_byte(int idx);
        int p, r, s, t;
        p = idx / POOL_LINES;
        r = idx % POOL_LINES;
        s = r % SETS_USED;
        t = r / SETS_USED;
        return POOL_BASE[p] + (s * LINE_BYTES) + (t * `LLC_SETS * LINE_BYTES);
    endfunction

    function automatic line_addr_t cpu_line_addr(int idx);
        return cpu_line_byte(idx) >> `OFFSET_BITS;
    endfunction

    function automatic line_addr_t dma_line_addr(int didx);
        return (DMA_BASE >> `OFFSET_BITS) + didx;
    endfunction

    // shared block sits just past the private accelerator regions, still
    // LLC_SETS-aligned so it lands on the sets the CPUs contend for
    function automatic line_addr_t sh_line_addr(int j);
        return (DMA_BASE >> `OFFSET_BITS) + N_ACC * ACC_LINES + j;
    endfunction

    // owner CPU of an input-buffer line, so it keeps a single writer
    function automatic int in_owner(int j);
        return (j / IN_PER_ACC) % N_CPU;
    endfunction

    function automatic line_addr_t in_line_addr(int j);
        return (DMA_BASE >> `OFFSET_BITS) + N_ACC * ACC_LINES + SH_LINES + j;
    endfunction

    function automatic line_addr_t sc_line_addr(int t, int s);
        return (DMA_BASE >> `OFFSET_BITS) + SC_OFF + t * `LLC_SETS + SC_SET0 + s;
    endfunction

    function automatic line_addr_t any_line_addr(int idx);
        if (idx < CPU_LINES)                 return cpu_line_addr(idx);
        else if (idx < CPU_LINES + SH_LINES) return sh_line_addr(idx - CPU_LINES);
        else                                 return in_line_addr(idx - CPU_LINES - SH_LINES);
    endfunction

    function automatic line_t init_line(line_addr_t la);
        line_t v;
        v = '0;
        for (int w = 0; w < `BITS_PER_LINE / 32; w++)
            v[32*w +: 32] = xs32({4'h0, la} ^ (32'h9e37_79b9 * (w + 1)));
        return v;
    endfunction

    // ------------------------------------------------------------------
    // Golden state
    // ------------------------------------------------------------------

    line_t cl_img  [TOT_LINES][LH_DEPTH];
    int    cl_top  [TOT_LINES];             // absolute index of newest image
    int    cl_bot  [TOT_LINES];             // absolute index of oldest kept
    int    cl_seen [N_CPU][TOT_LINES];      // newest image this CPU has seen
    int    ac_seen [N_ACC_A][TOT_LINES];    // newest image this accelerator has seen

    line_t dma_gold [DMA_LINES];

    // Directed-scenario lines. Every write to one is sequenced by the scenario
    // engine or applied by the CAS monitor in LLC reply order, so unlike the
    // randomized regions these have a single exact expected value at all times.
    line_t sc_gold [SC_TAGS][SC_SETS];
    int    sc_lock_own [N_LOCK];   // accelerator holding each lock, -1 = free

    line_t mem [longint];                   // backing store, lazily filled
    int    idx_of_line [longint];           // line address -> golden line index

    int      errors  = 0;
    longint  n_cpu_rd = 0, n_cpu_wr = 0, n_cpu_lr = 0, n_cpu_sc_ok = 0, n_cpu_sc_fail = 0;
    longint  n_instr = 0, n_dma_rd = 0, n_dma_wr = 0, n_dma_words = 0;
    longint  n_fwd = 0, n_inval = 0, n_recall = 0, n_mem_rd = 0, n_mem_wr = 0;
    longint  n_fwd_gets = 0, n_fwd_getm = 0, n_fwd_inv = 0;
    longint  n_rsp_data = 0, n_rsp_edata = 0, n_putack = 0, n_rsp_with_inv = 0;
    longint  n_req_gets = 0, n_req_getm = 0, n_req_puts = 0, n_req_putm = 0;
    longint  n_bresp = 0, n_wr_bresp = 0, n_wr_store = 0, n_llc_flush = 0;
    longint  n_fwd_no_line = 0;
    int      max_stale = 0;   // deepest image a read legitimately returned
    longint  n_evict_dirty_nv = 0, n_evict_dropped = 0, n_dma_evict_dirty = 0;
    longint  n_dma_shared = 0, n_dma_inbuf = 0, n_flush = 0;
    longint  n_dma_cas_hit = 0, n_dma_cas_miss = 0;
    longint  n_cas_evict = 0, n_cas_recall_em = 0, n_cas_recall_ssd = 0, n_cas_mem = 0;
    longint  n_cas_rp_wait = 0, n_cas_lock_acq = 0, n_cas_lock_rel = 0, n_cas_lock_busy = 0;
    longint  n_cas_wb = 0, n_cas_scen0_evict = 0;
    longint  n_cas_scen [16];
    longint  n_cas_woff [`WORDS_PER_LINE];
    longint  ops_done = 0;
    longint  last_progress = 0;
    logic    draining = 1'b0;
    logic    tb_ready = 1'b0;
    semaphore llc_cmd = new(1);   // one LLC command at a time, as the driver does

    // agent liveness, for the deadlock dump
    string  cpu_op    [N_CPU];
    longint cpu_alive [N_CPU];    // moves in every wait loop: for the dump only
    longint cpu_done  [N_CPU];    // moves only when an operation completes
    string  acc_op    [N_ACC_A];
    longint acc_alive [N_ACC_A];
    longint acc_done  [N_ACC_A];

    // Mailbox the directed-scenario engine uses to put one L2 into a chosen
    // coherence state on a scenario line. Kinds: 1 read, 2 store + read-back,
    // 3 LR, wait for sc_go, SC, 4 read L2_WAYS conflicting lines, 5 posted store.
    int          sc_cmd     [N_CPU];   // 0 = none; the CPU agent clears it when done
    int          sc_cmd_t   [N_CPU];
    int          sc_cmd_s   [N_CPU];
    int          sc_cmd_w   [N_CPU];
    logic [63:0] sc_cmd_dat [N_CPU];
    bit          sc_lr_done [N_CPU];
    bit          sc_go      [N_CPU];
    bit          sc_cmd_ok  [N_CPU];   // store-conditional result
    bit          sc_engine_busy;       // a CPU agent may not retire while set
    bit          sc_fill_busy;         // a filler's golden value is ahead of the LLC

    // Handshake completion sampled where the DUT samples it. Agents drive on the
    // negative edge, so a ready derived combinationally from their own valid
    // cannot be read back in the same time step without a delta race.
    logic cpu_req_xfer  [N_CPU];
    logic bresp_xfer    [N_CPU];
    logic dma_req_xfer  [N_ACC_A];
    logic l2_flush_xfer [N_CPU];
    logic llc_rst_xfer;

    // DUT internals mirrored out so the dump can index them at run time
    logic [`REQS_BITS_P1-1:0] dbg_reqs_cnt [N_CPU];
    logic [4:0] dbg_l2_fsm         [N_CPU];
    logic       dbg_fwd_stall      [N_CPU];
    logic       dbg_evict_stall    [N_CPU];
    logic       dbg_set_conflict   [N_CPU];
    logic       dbg_ongoing_atomic [N_CPU];
    logic       dbg_ongoing_flush  [N_CPU];
    logic       dbg_is_flush_all   [N_CPU];
    logic [`L2_SET_BITS:0] dbg_flush_set [N_CPU];
    logic [`L2_WAY_BITS:0] dbg_flush_way [N_CPU];
    logic                     dbg_fill_reqs [N_CPU];
    l2_way_t                  dbg_way_alloc [N_CPU];
    l2_set_t                  dbg_set_alloc [N_CPU];
    logic [`REQS_BITS-1:0]    dbg_reqs_i    [N_CPU];
    logic [`REQS_BITS-1:0]    dbg_at_i      [N_CPU];
    l2_way_t                  dbg_at_way    [N_CPU];
    l2_set_t                  dbg_at_set    [N_CPU];
    unstable_state_t          dbg_at_state  [N_CPU];
    l2_way_t    dbg_evict_way   [N_CPU];
    state_t     dbg_evict_state [N_CPU];
    cpu_msg_t   dbg_cur_msg   [N_CPU];
    hprot_t     dbg_cur_hprot [N_CPU];
    addr_t      dbg_cur_addr  [N_CPU];
    unstable_state_t dbg_rq_state [N_CPU][`N_REQS];
    l2_tag_t         dbg_rq_tag   [N_CPU][`N_REQS];
    l2_set_t         dbg_rq_set   [N_CPU][`N_REQS];
    l2_way_t         dbg_rq_way   [N_CPU][`N_REQS];
    cpu_msg_t        dbg_rq_msg   [N_CPU][`N_REQS];
    invack_cnt_calc_t dbg_rq_iack [N_CPU][`N_REQS];
    logic     dbg_wr_put    [N_CPU];
    logic     dbg_wr_line   [N_CPU];
    logic     dbg_wr_state  [N_CPU];
    l2_tag_t  dbg_wr_tag    [N_CPU];
    line_t    dbg_wr_dline  [N_CPU];
    state_t   dbg_wr_dstate [N_CPU];
    l2_set_t  dbg_set_in    [N_CPU];
    l2_way_t  dbg_way       [N_CPU];
    l2_way_t  dbg_way_hit   [N_CPU];
    logic     dbg_tag_hit   [N_CPU];
    l2_way_t  dbg_empty_way [N_CPU];
    line_addr_t dbg_fwd_st_addr [N_CPU];
    mix_msg_t   dbg_fwd_st_msg  [N_CPU];
    cache_id_t  dbg_fwd_st_src  [N_CPU];
    int         dbg_req_link_cnt   [N_CPU];
    int         dbg_lro_cnt        [N_CPU];
    int         dbg_fwd_cnt        [N_CPU];
    int         dbg_rso_link_cnt   [N_CPU];

    function automatic bit dma_line_known(line_addr_t la);
        return (la >= dma_line_addr(0)) && (la < sc_line_addr(SC_TAGS, 0));
    endfunction

    function automatic line_t mem_read(line_addr_t la);
        if (!mem.exists(la)) mem[la] = init_line(la);
        return mem[la];
    endfunction

    task automatic note_error(string what);
        errors++;
        $display("");
        $display("[ERROR %0d] %s   (cycle %0d, seed %0d)", errors, what, cycles, cfg_seed);
        if (errors >= cfg_max_errors) begin
            $display("");
            $display("stopping: %0d errors reached +max_errors", errors);
            report_and_finish();
        end
    endtask

    // ------------------------------------------------------------------
    // DUT signals
    // ------------------------------------------------------------------

    // L2 inputs
    logic       l2_cpu_req_valid          [N_CPU];
    cpu_msg_t   l2_cpu_req_data_cpu_msg   [N_CPU];
    hsize_t     l2_cpu_req_data_hsize     [N_CPU];
    logic [1:0] l2_cpu_req_data_hprot     [N_CPU];
    addr_t      l2_cpu_req_data_addr      [N_CPU];
    word_t      l2_cpu_req_data_word      [N_CPU];
    amo_t       l2_cpu_req_data_amo       [N_CPU];
    logic       l2_fwd_in_valid           [N_CPU];
    mix_msg_t   l2_fwd_in_data_coh_msg    [N_CPU];
    line_addr_t l2_fwd_in_data_addr       [N_CPU];
    cache_id_t  l2_fwd_in_data_req_id     [N_CPU];
    logic       l2_rsp_in_valid           [N_CPU];
    coh_msg_t   l2_rsp_in_data_coh_msg    [N_CPU];
    line_addr_t l2_rsp_in_data_addr       [N_CPU];
    line_t      l2_rsp_in_data_line       [N_CPU];
    invack_cnt_t l2_rsp_in_data_invack_cnt[N_CPU];
    logic       l2_req_out_ready          [N_CPU];
    logic       l2_rsp_out_ready          [N_CPU];
    logic       l2_rd_rsp_ready           [N_CPU];
    logic       l2_flush_valid            [N_CPU];
    logic       l2_flush_data             [N_CPU];
    logic       l2_inval_ready            [N_CPU];
    logic       l2_bresp_ready            [N_CPU];

    // L2 outputs
    logic       l2_cpu_req_ready          [N_CPU];
    logic       l2_fwd_in_ready           [N_CPU];
    logic       l2_rsp_in_ready           [N_CPU];
    logic       l2_req_out_valid          [N_CPU];
    coh_msg_t   l2_req_out_data_coh_msg   [N_CPU];
    logic [1:0] l2_req_out_data_hprot     [N_CPU];
    line_addr_t l2_req_out_data_addr      [N_CPU];
    line_t      l2_req_out_data_line      [N_CPU];
    logic       l2_rsp_out_valid          [N_CPU];
    coh_msg_t   l2_rsp_out_data_coh_msg   [N_CPU];
    cache_id_t  l2_rsp_out_data_req_id    [N_CPU];
    logic [1:0] l2_rsp_out_data_to_req    [N_CPU];
    line_addr_t l2_rsp_out_data_addr      [N_CPU];
    line_t      l2_rsp_out_data_line      [N_CPU];
    logic       l2_rd_rsp_valid           [N_CPU];
    line_t      l2_rd_rsp_data_line       [N_CPU];
    logic       l2_flush_ready            [N_CPU];
    logic       l2_inval_valid            [N_CPU];
    l2_inval_addr_t l2_inval_data_addr    [N_CPU];
    logic [1:0] l2_inval_data_hprot       [N_CPU];
    logic       l2_stats_valid            [N_CPU];
    logic       l2_stats_data             [N_CPU];
    logic       l2_flush_done             [N_CPU];
    logic       l2_bresp_valid            [N_CPU];
    bresp_t     l2_bresp_data             [N_CPU];

    // LLC inputs
    mix_msg_t         llc_req_in_data_coh_msg;
    logic [1:0]       llc_req_in_data_hprot;
    line_addr_t       llc_req_in_data_addr;
    line_t            llc_req_in_data_line;
    cache_id_t        llc_req_in_data_req_id;
    word_offset_t     llc_req_in_data_word_offset;
    word_offset_t     llc_req_in_data_valid_words;
    logic             llc_req_in_valid;
    mix_msg_t         llc_dma_req_in_data_coh_msg;
    logic             llc_dma_req_in_data_atomic;
    logic [2:0]       llc_dma_req_in_data_cmd;
    logic [1:0]       llc_dma_req_in_data_hprot;
    line_addr_t       llc_dma_req_in_data_addr;
    line_t            llc_dma_req_in_data_line;
    llc_coh_dev_id_t  llc_dma_req_in_data_req_id;
    dma_word_offset_t llc_dma_req_in_data_word_offset;
    dma_word_offset_t llc_dma_req_in_data_valid_words;
    logic             llc_dma_req_in_valid;
    coh_msg_t         llc_rsp_in_data_coh_msg;
    line_addr_t       llc_rsp_in_data_addr;
    line_t            llc_rsp_in_data_line;
    cache_id_t        llc_rsp_in_data_req_id;
    logic             llc_rsp_in_valid;
    line_t            llc_mem_rsp_data_line;
    logic             llc_mem_rsp_valid;
    logic             llc_rst_tb_valid;
    logic             llc_rst_tb_data;
    logic             llc_rsp_out_ready;
    logic             llc_dma_rsp_out_ready;
    logic             llc_fwd_out_ready;
    logic             llc_mem_req_ready;
    logic             llc_rst_tb_done_ready;
    logic             llc_stats_ready;

    // LLC outputs
    logic             llc_req_in_ready;
    logic             llc_dma_req_in_ready;
    logic             llc_rsp_in_ready;
    logic             llc_mem_rsp_ready;
    logic             llc_rst_tb_ready;
    logic             llc_rsp_out_valid;
    coh_msg_t         llc_rsp_out_data_coh_msg;
    line_addr_t       llc_rsp_out_data_addr;
    line_t            llc_rsp_out_data_line;
    invack_cnt_t      llc_rsp_out_data_invack_cnt;
    cache_id_t        llc_rsp_out_data_req_id;
    cache_id_t        llc_rsp_out_data_dest_id;
    word_offset_t     llc_rsp_out_data_word_offset;
    logic             llc_dma_rsp_out_valid;
    coh_msg_t         llc_dma_rsp_out_data_coh_msg;
    logic             llc_dma_rsp_out_data_atomic;
    line_addr_t       llc_dma_rsp_out_data_addr;
    line_t            llc_dma_rsp_out_data_line;
    invack_cnt_t      llc_dma_rsp_out_data_invack_cnt;
    llc_coh_dev_id_t  llc_dma_rsp_out_data_req_id;
    cache_id_t        llc_dma_rsp_out_data_dest_id;
    dma_word_offset_t llc_dma_rsp_out_data_word_offset;
    logic             llc_fwd_out_valid;
    mix_msg_t         llc_fwd_out_data_coh_msg;
    line_addr_t       llc_fwd_out_data_addr;
    cache_id_t        llc_fwd_out_data_req_id;
    cache_id_t        llc_fwd_out_data_dest_id;
    logic             llc_mem_req_valid;
    logic             llc_mem_req_data_hwrite;
    hsize_t           llc_mem_req_data_hsize;
    logic [1:0]       llc_mem_req_data_hprot;
    line_addr_t       llc_mem_req_data_addr;
    line_t            llc_mem_req_data_line;
    logic             llc_rst_tb_done_valid;
    logic             llc_rst_tb_done_data;
    logic             llc_stats_valid;
    logic             llc_stats_data;

    // ------------------------------------------------------------------
    // DUTs
    // ------------------------------------------------------------------

    generate
        for (genvar i = 0; i < N_CPU; i++) begin : g_l2
            l2_rtl_top u_l2 (
                .clk                       (clk),
                .rst                       (rst),
                .l2_cpu_req_valid          (l2_cpu_req_valid[i]),
                .l2_cpu_req_data_cpu_msg   (l2_cpu_req_data_cpu_msg[i]),
                .l2_cpu_req_data_hsize     (l2_cpu_req_data_hsize[i]),
                .l2_cpu_req_data_hprot     (l2_cpu_req_data_hprot[i]),
                .l2_cpu_req_data_addr      (l2_cpu_req_data_addr[i]),
                .l2_cpu_req_data_word      (l2_cpu_req_data_word[i]),
                .l2_cpu_req_data_amo       (l2_cpu_req_data_amo[i]),
                .l2_fwd_in_valid           (l2_fwd_in_valid[i]),
                .l2_fwd_in_data_coh_msg    (l2_fwd_in_data_coh_msg[i]),
                .l2_fwd_in_data_addr       (l2_fwd_in_data_addr[i]),
                .l2_fwd_in_data_req_id     (l2_fwd_in_data_req_id[i]),
                .l2_rsp_in_valid           (l2_rsp_in_valid[i]),
                .l2_rsp_in_data_coh_msg    (l2_rsp_in_data_coh_msg[i]),
                .l2_rsp_in_data_addr       (l2_rsp_in_data_addr[i]),
                .l2_rsp_in_data_line       (l2_rsp_in_data_line[i]),
                .l2_rsp_in_data_invack_cnt (l2_rsp_in_data_invack_cnt[i]),
                .l2_req_out_ready          (l2_req_out_ready[i]),
                .l2_rsp_out_ready          (l2_rsp_out_ready[i]),
                .l2_rd_rsp_ready           (l2_rd_rsp_ready[i]),
                .l2_flush_valid            (l2_flush_valid[i]),
                .l2_flush_data             (l2_flush_data[i]),
                .l2_inval_ready            (l2_inval_ready[i]),
                .l2_stats_ready            (1'b1),
                .l2_bresp_ready            (l2_bresp_ready[i]),

                .l2_cpu_req_ready          (l2_cpu_req_ready[i]),
                .l2_fwd_in_ready           (l2_fwd_in_ready[i]),
                .l2_rsp_in_ready           (l2_rsp_in_ready[i]),
                .l2_req_out_valid          (l2_req_out_valid[i]),
                .l2_req_out_data_coh_msg   (l2_req_out_data_coh_msg[i]),
                .l2_req_out_data_hprot     (l2_req_out_data_hprot[i]),
                .l2_req_out_data_addr      (l2_req_out_data_addr[i]),
                .l2_req_out_data_line      (l2_req_out_data_line[i]),
                .l2_rsp_out_valid          (l2_rsp_out_valid[i]),
                .l2_rsp_out_data_coh_msg   (l2_rsp_out_data_coh_msg[i]),
                .l2_rsp_out_data_req_id    (l2_rsp_out_data_req_id[i]),
                .l2_rsp_out_data_to_req    (l2_rsp_out_data_to_req[i]),
                .l2_rsp_out_data_addr      (l2_rsp_out_data_addr[i]),
                .l2_rsp_out_data_line      (l2_rsp_out_data_line[i]),
                .l2_rd_rsp_valid           (l2_rd_rsp_valid[i]),
                .l2_rd_rsp_data_line       (l2_rd_rsp_data_line[i]),
                .l2_flush_ready            (l2_flush_ready[i]),
                .l2_inval_valid            (l2_inval_valid[i]),
                .l2_inval_data_addr        (l2_inval_data_addr[i]),
                .l2_inval_data_hprot       (l2_inval_data_hprot[i]),
                .l2_stats_valid            (l2_stats_valid[i]),
                .l2_stats_data             (l2_stats_data[i]),
                .flush_done                (l2_flush_done[i]),
                .l2_bresp_valid            (l2_bresp_valid[i]),
                .l2_bresp_data             (l2_bresp_data[i])
            );

            for (genvar k = 0; k < `N_REQS; k++) begin : g_rq
                assign dbg_rq_state[i][k] = u_l2.l2_u.reqs[k].state;
                assign dbg_rq_tag[i][k]   = u_l2.l2_u.reqs[k].tag;
                assign dbg_rq_set[i][k]   = u_l2.l2_u.reqs[k].set;
                assign dbg_rq_way[i][k]   = u_l2.l2_u.reqs[k].way;
                assign dbg_rq_msg[i][k]   = u_l2.l2_u.reqs[k].cpu_msg;
                assign dbg_rq_iack[i][k]  = u_l2.l2_u.reqs[k].invack_cnt;
            end
            assign dbg_evict_way[i]   = u_l2.l2_u.fsm_u.evict_way_tmp;
            assign dbg_evict_state[i] = u_l2.l2_u.states_buf[u_l2.l2_u.fsm_u.evict_way_tmp];
            assign dbg_cur_msg[i]    = u_l2.l2_u.l2_cpu_req.cpu_msg;
            assign dbg_cur_hprot[i]  = u_l2.l2_u.l2_cpu_req.hprot;
            assign dbg_cur_addr[i]   = u_l2.l2_u.l2_cpu_req.addr;
            assign dbg_fill_reqs[i]  = u_l2.l2_u.fill_reqs;
            assign dbg_way_alloc[i]  = u_l2.l2_u.way_wr_data_req;
            assign dbg_set_alloc[i]  = u_l2.l2_u.addr_br.set;
            assign dbg_reqs_i[i]     = u_l2.l2_u.reqs_i;
            assign dbg_at_i[i]       = u_l2.l2_u.reqs_atomic_i;
            assign dbg_at_way[i]     = u_l2.l2_u.reqs[u_l2.l2_u.reqs_atomic_i].way;
            assign dbg_at_set[i]     = u_l2.l2_u.reqs[u_l2.l2_u.reqs_atomic_i].set;
            assign dbg_at_state[i]   = u_l2.l2_u.reqs[u_l2.l2_u.reqs_atomic_i].state;
            assign dbg_wr_put[i]    = u_l2.l2_u.wr_en_put_reqs;
            assign dbg_wr_line[i]   = u_l2.l2_u.wr_en_line;
            assign dbg_wr_state[i]  = u_l2.l2_u.wr_en_state;
            assign dbg_wr_tag[i]    = u_l2.l2_u.wr_data_tag;
            assign dbg_wr_dline[i]  = u_l2.l2_u.wr_data_line;
            assign dbg_wr_dstate[i] = u_l2.l2_u.wr_data_state;
            assign dbg_set_in[i]    = u_l2.l2_u.set_in;
            assign dbg_way[i]       = u_l2.l2_u.way;
            assign dbg_way_hit[i]   = u_l2.l2_u.way_hit;
            assign dbg_tag_hit[i]   = u_l2.l2_u.tag_hit;
            assign dbg_fwd_st_addr[i] = u_l2.l2_u.interfaces_u.l2_fwd_in_stalled.addr;
            assign dbg_fwd_st_msg[i]  = u_l2.l2_u.interfaces_u.l2_fwd_in_stalled.coh_msg;
            assign dbg_fwd_st_src[i]  = u_l2.l2_u.interfaces_u.l2_fwd_in_stalled.req_id;
            assign dbg_empty_way[i] = u_l2.l2_u.empty_way;
            assign dbg_reqs_cnt[i]       = u_l2.l2_u.reqs_cnt;
            assign dbg_l2_fsm[i]         = u_l2.l2_u.fsm_u.state;
            assign dbg_fwd_stall[i]      = u_l2.l2_u.fwd_stall;
            assign dbg_evict_stall[i]    = u_l2.l2_u.evict_stall;
            assign dbg_set_conflict[i]   = u_l2.l2_u.set_conflict;
            assign dbg_ongoing_atomic[i] = u_l2.l2_u.ongoing_atomic;
            assign dbg_ongoing_flush[i]  = u_l2.l2_u.ongoing_flush;
            assign dbg_is_flush_all[i]   = u_l2.l2_u.is_flush_all;
            assign dbg_flush_set[i]      = u_l2.l2_u.flush_set;
            assign dbg_flush_way[i]      = u_l2.l2_u.flush_way;
        end
    endgenerate

    llc_rtl_top u_llc (
        .clk                              (clk),
        .rst                              (rst),
        .llc_req_in_data_coh_msg          (llc_req_in_data_coh_msg),
        .llc_req_in_data_hprot            (llc_req_in_data_hprot),
        .llc_req_in_data_addr             (llc_req_in_data_addr),
        .llc_req_in_data_line             (llc_req_in_data_line),
        .llc_req_in_data_req_id           (llc_req_in_data_req_id),
        .llc_req_in_data_word_offset      (llc_req_in_data_word_offset),
        .llc_req_in_data_valid_words      (llc_req_in_data_valid_words),
        .llc_req_in_valid                 (llc_req_in_valid),
        .llc_dma_req_in_data_coh_msg      (llc_dma_req_in_data_coh_msg),
        .llc_dma_req_in_data_atomic       (llc_dma_req_in_data_atomic),
        .llc_dma_req_in_data_cmd          (llc_dma_req_in_data_cmd),
        .llc_dma_req_in_data_hprot        (llc_dma_req_in_data_hprot),
        .llc_dma_req_in_data_addr         (llc_dma_req_in_data_addr),
        .llc_dma_req_in_data_line         (llc_dma_req_in_data_line),
        .llc_dma_req_in_data_req_id       (llc_dma_req_in_data_req_id),
        .llc_dma_req_in_data_word_offset  (llc_dma_req_in_data_word_offset),
        .llc_dma_req_in_data_valid_words  (llc_dma_req_in_data_valid_words),
        .llc_dma_req_in_valid             (llc_dma_req_in_valid),
        .llc_rsp_in_data_coh_msg          (llc_rsp_in_data_coh_msg),
        .llc_rsp_in_data_addr             (llc_rsp_in_data_addr),
        .llc_rsp_in_data_line             (llc_rsp_in_data_line),
        .llc_rsp_in_data_req_id           (llc_rsp_in_data_req_id),
        .llc_rsp_in_valid                 (llc_rsp_in_valid),
        .llc_mem_rsp_data_line            (llc_mem_rsp_data_line),
        .llc_mem_rsp_valid                (llc_mem_rsp_valid),
        .llc_rst_tb_valid                 (llc_rst_tb_valid),
        .llc_rst_tb_data                  (llc_rst_tb_data),
        .llc_rsp_out_ready                (llc_rsp_out_ready),
        .llc_dma_rsp_out_ready            (llc_dma_rsp_out_ready),
        .llc_fwd_out_ready                (llc_fwd_out_ready),
        .llc_mem_req_ready                (llc_mem_req_ready),
        .llc_rst_tb_done_ready            (1'b1),

        .llc_req_in_ready                 (llc_req_in_ready),
        .llc_dma_req_in_ready             (llc_dma_req_in_ready),
        .llc_rsp_in_ready                 (llc_rsp_in_ready),
        .llc_mem_rsp_ready                (llc_mem_rsp_ready),
        .llc_rst_tb_ready                 (llc_rst_tb_ready),
        .llc_rsp_out_valid                (llc_rsp_out_valid),
        .llc_rsp_out_data_coh_msg         (llc_rsp_out_data_coh_msg),
        .llc_rsp_out_data_addr            (llc_rsp_out_data_addr),
        .llc_rsp_out_data_line            (llc_rsp_out_data_line),
        .llc_rsp_out_data_invack_cnt      (llc_rsp_out_data_invack_cnt),
        .llc_rsp_out_data_req_id          (llc_rsp_out_data_req_id),
        .llc_rsp_out_data_dest_id         (llc_rsp_out_data_dest_id),
        .llc_rsp_out_data_word_offset     (llc_rsp_out_data_word_offset),
        .llc_dma_rsp_out_valid            (llc_dma_rsp_out_valid),
        .llc_dma_rsp_out_data_coh_msg     (llc_dma_rsp_out_data_coh_msg),
        .llc_dma_rsp_out_data_atomic      (llc_dma_rsp_out_data_atomic),
        .llc_dma_rsp_out_data_addr        (llc_dma_rsp_out_data_addr),
        .llc_dma_rsp_out_data_line        (llc_dma_rsp_out_data_line),
        .llc_dma_rsp_out_data_invack_cnt  (llc_dma_rsp_out_data_invack_cnt),
        .llc_dma_rsp_out_data_req_id      (llc_dma_rsp_out_data_req_id),
        .llc_dma_rsp_out_data_dest_id     (llc_dma_rsp_out_data_dest_id),
        .llc_dma_rsp_out_data_word_offset (llc_dma_rsp_out_data_word_offset),
        .llc_fwd_out_valid                (llc_fwd_out_valid),
        .llc_fwd_out_data_coh_msg         (llc_fwd_out_data_coh_msg),
        .llc_fwd_out_data_addr            (llc_fwd_out_data_addr),
        .llc_fwd_out_data_req_id          (llc_fwd_out_data_req_id),
        .llc_fwd_out_data_dest_id         (llc_fwd_out_data_dest_id),
        .llc_mem_req_valid                (llc_mem_req_valid),
        .llc_mem_req_data_hwrite          (llc_mem_req_data_hwrite),
        .llc_mem_req_data_hsize           (llc_mem_req_data_hsize),
        .llc_mem_req_data_hprot           (llc_mem_req_data_hprot),
        .llc_mem_req_data_addr            (llc_mem_req_data_addr),
        .llc_mem_req_data_line            (llc_mem_req_data_line),
        .llc_rst_tb_done_valid            (llc_rst_tb_done_valid),
        .llc_rst_tb_done_data             (llc_rst_tb_done_data),
        .llc_stats_ready                  (1'b1),
        .llc_stats_valid                  (llc_stats_valid),
        .llc_stats_data                   (llc_stats_data)
    );

    // ------------------------------------------------------------------
    // Interconnect
    // ------------------------------------------------------------------

    localparam int W_REQ    = $bits(tb_req_t);
    localparam int W_RSPOUT = $bits(tb_rsp_out_t);
    localparam int W_RSPIN  = $bits(tb_rsp_in_t);
    localparam int W_FWD    = $bits(tb_fwd_t);
    localparam int W_DREQ   = $bits(tb_dma_req_t);
    localparam int W_DRSP   = $bits(tb_dma_rsp_t);

    // --- L2 req_out -> LLC req_in -------------------------------------
    logic [W_REQ-1:0]  req_l_in  [N_CPU];
    logic [W_REQ-1:0]  req_l_out [N_CPU];
    logic              req_l_ov  [N_CPU];
    logic              req_l_or  [N_CPU];
    logic [N_CPU-1:0]  req_m_v;
    logic [N_CPU-1:0]  req_m_r;

    generate
        for (genvar i = 0; i < N_CPU; i++) begin : g_reqlink
            tb_req_t p;
            always_comb begin
                p.coh_msg     = {1'b0, l2_req_out_data_coh_msg[i]};
                p.hprot       = l2_req_out_data_hprot[i][0];
                p.addr        = l2_req_out_data_addr[i];
                p.line        = l2_req_out_data_line[i];
                p.req_id      = i[`CACHE_ID_WIDTH-1:0];
                p.word_offset = '0;
                p.valid_words = '0;
                req_l_in[i]   = p;
            end
            tb_link #(.WIDTH(W_REQ), .DEPTH(LINK_DEPTH), .MIN_DELAY(LINK_MIN),
                      .MAX_DELAY(LINK_MAX), .SALT(32'h0001_0000 + i)) u_link (
                .clk(clk), .rst(rst), .seed_i(seed_w),
                .in_valid(l2_req_out_valid[i]), .in_ready(l2_req_out_ready[i]),
                .in_data(req_l_in[i]),
                .out_valid(req_l_ov[i]), .out_ready(req_l_or[i]), .out_data(req_l_out[i]));
            assign req_m_v[i] = req_l_ov[i];
            assign req_l_or[i] = req_m_r[i];
            assign dbg_req_link_cnt[i] = u_link.cnt;
        end
    endgenerate

    logic [W_REQ-1:0] req_m_data [N_CPU];
    logic [W_REQ-1:0] req_m_out;
    generate
        for (genvar i = 0; i < N_CPU; i++) assign req_m_data[i] = req_l_out[i];
    endgenerate

    tb_merge #(.N(N_CPU), .WIDTH(W_REQ)) u_req_merge (
        .clk(clk), .rst(rst),
        .in_valid(req_m_v), .in_ready(req_m_r), .in_data(req_m_data),
        .out_valid(llc_req_in_valid), .out_ready(llc_req_in_ready), .out_data(req_m_out));

    always_comb begin
        tb_req_t p;
        p = tb_req_t'(req_m_out);
        llc_req_in_data_coh_msg     = p.coh_msg;
        llc_req_in_data_hprot       = {1'b0, p.hprot};
        llc_req_in_data_addr        = p.addr;
        llc_req_in_data_line        = p.line;
        llc_req_in_data_req_id      = p.req_id;
        llc_req_in_data_word_offset  = p.word_offset;
        llc_req_in_data_valid_words  = p.valid_words;
    end

    // --- L2 rsp_out -> LLC rsp_in or peer L2 rsp_in -------------------
    logic [W_RSPOUT-1:0] rso_in  [N_CPU];
    logic [W_RSPOUT-1:0] rso_out [N_CPU];
    logic                rso_ov  [N_CPU];
    logic                rso_or  [N_CPU];

    // llc_rsp_in merge (one input per L2)
    logic [N_CPU-1:0]   lri_v, lri_r;
    logic [W_RSPIN+`CACHE_ID_WIDTH-1:0] lri_data [N_CPU];
    logic [W_RSPIN+`CACHE_ID_WIDTH-1:0] lri_out;

    // l2_rsp_in merge per L2: input 0 = LLC rsp_out, inputs 1..N = peer L2s
    logic [N_CPU:0]     l2ri_v   [N_CPU];
    logic [N_CPU:0]     l2ri_r   [N_CPU];
    logic [W_RSPIN-1:0] l2ri_data[N_CPU][N_CPU+1];
    logic [W_RSPIN-1:0] l2ri_out [N_CPU];

    generate
        for (genvar i = 0; i < N_CPU; i++) begin : g_rsolink
            tb_rsp_out_t p;
            always_comb begin
                p.coh_msg = l2_rsp_out_data_coh_msg[i];
                p.req_id  = l2_rsp_out_data_req_id[i];
                p.to_req  = l2_rsp_out_data_to_req[i];
                p.addr    = l2_rsp_out_data_addr[i];
                p.line    = l2_rsp_out_data_line[i];
                rso_in[i] = p;
            end
            tb_link #(.WIDTH(W_RSPOUT), .DEPTH(LINK_DEPTH), .MIN_DELAY(LINK_MIN),
                      .MAX_DELAY(LINK_MAX), .SALT(32'h0002_0000 + i)) u_link (
                .clk(clk), .rst(rst), .seed_i(seed_w),
                .in_valid(l2_rsp_out_valid[i]), .in_ready(l2_rsp_out_ready[i]),
                .in_data(rso_in[i]),
                .out_valid(rso_ov[i]), .out_ready(rso_or[i]), .out_data(rso_out[i]));
            assign dbg_rso_link_cnt[i] = u_link.cnt;
        end
    endgenerate

    // demux the link output of every L2 towards the LLC or towards a peer L2
    always_comb begin
        tb_rsp_out_t q;
        tb_rsp_in_t  r;
        int          dst;

        lri_v = '0;
        for (int j = 0; j < N_CPU; j++) begin
            for (int k = 1; k <= N_CPU; k++) l2ri_v[j][k] = 1'b0;
        end
        for (int i = 0; i < N_CPU; i++) rso_or[i] = 1'b0;

        for (int i = 0; i < N_CPU; i++) begin
            q = tb_rsp_out_t'(rso_out[i]);
            r.coh_msg    = q.coh_msg;
            r.addr       = q.addr;
            r.line       = q.line;
            r.invack_cnt = '0;
            dst          = q.req_id;

            lri_data[i]         = {q.req_id, r};
            l2ri_data[dst][1+i] = r;

            if (q.to_req[0]) begin
                l2ri_v[dst][1+i] = rso_ov[i];
                rso_or[i]        = l2ri_r[dst][1+i];
            end else begin
                lri_v[i]  = rso_ov[i];
                rso_or[i] = lri_r[i];
            end
        end
    end

    tb_merge #(.N(N_CPU), .WIDTH(W_RSPIN+`CACHE_ID_WIDTH)) u_lri_merge (
        .clk(clk), .rst(rst),
        .in_valid(lri_v), .in_ready(lri_r), .in_data(lri_data),
        .out_valid(llc_rsp_in_valid), .out_ready(llc_rsp_in_ready), .out_data(lri_out));

    always_comb begin
        tb_rsp_in_t r;
        r = tb_rsp_in_t'(lri_out[W_RSPIN-1:0]);
        llc_rsp_in_data_coh_msg = r.coh_msg;
        llc_rsp_in_data_addr    = r.addr;
        llc_rsp_in_data_line    = r.line;
        llc_rsp_in_data_req_id  = lri_out[W_RSPIN+`CACHE_ID_WIDTH-1:W_RSPIN];
    end

    // --- LLC rsp_out -> L2 rsp_in (input 0 of each merge) -------------
    // One link per destination. A NoC keeps order per source/destination pair,
    // not across destinations, so a single shared link would impose an ordering
    // the real system does not have, and would head-of-line block one L2 behind
    // another.
    logic [W_RSPIN-1:0] lro_in;
    logic               lro_iv [N_CPU];
    logic               lro_ir [N_CPU];

    always_comb begin
        tb_rsp_in_t r;
        int         dst;
        r.coh_msg    = llc_rsp_out_data_coh_msg;
        r.addr       = llc_rsp_out_data_addr;
        r.line       = llc_rsp_out_data_line;
        r.invack_cnt = llc_rsp_out_data_invack_cnt;
        lro_in       = r;

        dst = llc_rsp_out_data_req_id;
        for (int j = 0; j < N_CPU; j++) lro_iv[j] = 1'b0;
        if (dst < N_CPU) begin
            lro_iv[dst]       = llc_rsp_out_valid;
            llc_rsp_out_ready = lro_ir[dst];
        end else begin
            llc_rsp_out_ready = 1'b1;   // impossible destination: the checker flags it
        end
    end

    generate
        for (genvar j = 0; j < N_CPU; j++) begin : g_lro
            tb_link #(.WIDTH(W_RSPIN), .DEPTH(LINK_DEPTH), .MIN_DELAY(LLC_OUT_MIN),
                      .MAX_DELAY(LLC_OUT_MAX), .SALT(32'h0003_0000 + j)) u_link (
                .clk(clk), .rst(rst), .seed_i(seed_w),
                .in_valid(lro_iv[j]), .in_ready(lro_ir[j]), .in_data(lro_in),
                .out_valid(l2ri_v[j][0]), .out_ready(l2ri_r[j][0]),
                .out_data(l2ri_data[j][0]));
            assign dbg_lro_cnt[j] = u_link.cnt;
        end
    endgenerate

    generate
        for (genvar j = 0; j < N_CPU; j++) begin : g_l2ri
            tb_merge #(.N(N_CPU+1), .WIDTH(W_RSPIN)) u_merge (
                .clk(clk), .rst(rst),
                .in_valid(l2ri_v[j]), .in_ready(l2ri_r[j]), .in_data(l2ri_data[j]),
                .out_valid(l2_rsp_in_valid[j]), .out_ready(l2_rsp_in_ready[j]),
                .out_data(l2ri_out[j]));
            always_comb begin
                tb_rsp_in_t r;
                r = tb_rsp_in_t'(l2ri_out[j]);
                l2_rsp_in_data_coh_msg[j]    = r.coh_msg;
                l2_rsp_in_data_addr[j]       = r.addr;
                l2_rsp_in_data_line[j]       = r.line;
                l2_rsp_in_data_invack_cnt[j] = r.invack_cnt;
            end
        end
    endgenerate

    // --- LLC fwd_out -> L2 fwd_in -------------------------------------
    logic [W_FWD-1:0] fwd_in_d;
    logic             fwd_iv [N_CPU];
    logic             fwd_ir [N_CPU];
    logic [W_FWD-1:0] fwd_o  [N_CPU];

    always_comb begin
        tb_fwd_t f;
        int      dst;
        f.coh_msg = llc_fwd_out_data_coh_msg;
        f.addr    = llc_fwd_out_data_addr;
        f.req_id  = llc_fwd_out_data_req_id;
        f.dest_id = llc_fwd_out_data_dest_id;
        fwd_in_d  = f;

        dst = llc_fwd_out_data_dest_id;
        for (int j = 0; j < N_CPU; j++) fwd_iv[j] = 1'b0;
        if (dst < N_CPU) begin
            fwd_iv[dst]       = llc_fwd_out_valid;
            llc_fwd_out_ready = fwd_ir[dst];
        end else begin
            llc_fwd_out_ready = 1'b1;
        end
    end

    generate
        for (genvar j = 0; j < N_CPU; j++) begin : g_fwd
            tb_link #(.WIDTH(W_FWD), .DEPTH(LINK_DEPTH), .MIN_DELAY(LLC_OUT_MIN),
                      .MAX_DELAY(LLC_OUT_MAX), .SALT(32'h0004_0000 + j)) u_link (
                .clk(clk), .rst(rst), .seed_i(seed_w),
                .in_valid(fwd_iv[j]), .in_ready(fwd_ir[j]), .in_data(fwd_in_d),
                .out_valid(l2_fwd_in_valid[j]), .out_ready(l2_fwd_in_ready[j]),
                .out_data(fwd_o[j]));
            always_comb begin
                tb_fwd_t f;
                f = tb_fwd_t'(fwd_o[j]);
                l2_fwd_in_data_coh_msg[j] = f.coh_msg;
                l2_fwd_in_data_addr[j]    = f.addr;
                l2_fwd_in_data_req_id[j]  = f.req_id;
            end
            assign dbg_fwd_cnt[j] = u_link.cnt;
        end
    endgenerate

    // --- ACC dma_req -> LLC dma_req_in --------------------------------
    logic [W_DREQ-1:0] dreq_a_in  [N_ACC_A];
    logic              dreq_a_v   [N_ACC_A];
    logic              dreq_a_r   [N_ACC_A];
    logic [N_ACC_A-1:0] dreq_m_v, dreq_m_r;
    logic [W_DREQ-1:0] dreq_m_data[N_ACC_A];
    logic [W_DREQ-1:0] dreq_m_out, dreq_l_out;
    int                dbg_dreq_link_cnt;
    logic              dreq_m_ov, dreq_m_or, dreq_l_ov, dreq_l_or;

    generate
        if (N_ACC == 0) begin : g_no_dma
            assign dbg_dreq_link_cnt    = 0;
            assign dreq_m_ov            = 1'b0;
            assign dreq_m_or            = 1'b0;
            assign dreq_m_out           = '0;
            assign dreq_l_ov            = 1'b0;
            assign dreq_l_out           = '0;
            assign llc_dma_req_in_valid = 1'b0;
        end else begin : g_dma
            for (genvar m = 0; m < N_ACC; m++) begin : g_dreq
                assign dreq_m_v[m]    = dreq_a_v[m];
                assign dreq_a_r[m]    = dreq_m_r[m];
                assign dreq_m_data[m] = dreq_a_in[m];
            end

            tb_merge #(.N(N_ACC), .WIDTH(W_DREQ)) u_dreq_merge (
                .clk(clk), .rst(rst),
                .in_valid(dreq_m_v), .in_ready(dreq_m_r), .in_data(dreq_m_data),
                .out_valid(dreq_m_ov), .out_ready(dreq_m_or), .out_data(dreq_m_out));

            tb_link #(.WIDTH(W_DREQ), .DEPTH(LINK_DEPTH), .MIN_DELAY(LINK_MIN),
                      .MAX_DELAY(LINK_MAX), .SALT(32'h0005_0000)) u_dreq_link (
                .clk(clk), .rst(rst), .seed_i(seed_w),
                .in_valid(dreq_m_ov), .in_ready(dreq_m_or), .in_data(dreq_m_out),
                .out_valid(dreq_l_ov), .out_ready(dreq_l_or), .out_data(dreq_l_out));

            assign llc_dma_req_in_valid = dreq_l_ov;
            assign dreq_l_or            = llc_dma_req_in_ready;
            assign dbg_dreq_link_cnt    = u_dreq_link.cnt;
        end
    endgenerate

    always_comb begin
        tb_dma_req_t p;
        p = tb_dma_req_t'(dreq_l_out);
        llc_dma_req_in_data_coh_msg     = p.coh_msg;
        llc_dma_req_in_data_atomic      = p.atomic;
        llc_dma_req_in_data_cmd         = p.cmd;
        llc_dma_req_in_data_hprot       = {1'b0, p.hprot};
        llc_dma_req_in_data_addr        = p.addr;
        llc_dma_req_in_data_line        = p.line;
        llc_dma_req_in_data_req_id      = p.req_id;
        llc_dma_req_in_data_word_offset = p.word_offset;
        llc_dma_req_in_data_valid_words = p.valid_words;
    end

    // --- LLC dma_rsp_out -> ACC ---------------------------------------
    logic [W_DRSP-1:0] drsp_in_d, drsp_out_d;
    logic              drsp_ov, drsp_or;
    logic              drsp_a_v [N_ACC_A];
    logic              drsp_a_r [N_ACC_A];

    always_comb begin
        tb_dma_rsp_t d;
        d.coh_msg     = llc_dma_rsp_out_data_coh_msg;
        d.atomic      = llc_dma_rsp_out_data_atomic;
        d.addr        = llc_dma_rsp_out_data_addr;
        d.line        = llc_dma_rsp_out_data_line;
        d.invack_cnt  = llc_dma_rsp_out_data_invack_cnt;
        d.req_id      = llc_dma_rsp_out_data_req_id;
        d.dest_id     = llc_dma_rsp_out_data_dest_id;
        d.word_offset = llc_dma_rsp_out_data_word_offset;
        drsp_in_d     = d;
    end

    tb_link #(.WIDTH(W_DRSP), .DEPTH(LINK_DEPTH), .MIN_DELAY(LINK_MIN),
              .MAX_DELAY(LINK_MAX), .SALT(32'h0006_0000)) u_drsp_link (
        .clk(clk), .rst(rst), .seed_i(seed_w),
        .in_valid(llc_dma_rsp_out_valid), .in_ready(llc_dma_rsp_out_ready),
        .in_data(drsp_in_d),
        .out_valid(drsp_ov), .out_ready(drsp_or), .out_data(drsp_out_d));

    tb_dma_rsp_t drsp_q;
    assign drsp_q = tb_dma_rsp_t'(drsp_out_d);

    always_comb begin
        int dst;
        dst = drsp_q.req_id;
        for (int m = 0; m < N_ACC_A; m++) drsp_a_v[m] = 1'b0;
        if (dst < N_ACC) begin
            drsp_a_v[dst] = drsp_ov;
            drsp_or       = drsp_a_r[dst];
        end else begin
            drsp_or = 1'b1;
        end
    end

    always @(posedge clk) begin
        for (int i = 0; i < N_CPU; i++) begin
            cpu_req_xfer[i]  <= l2_cpu_req_valid[i] && l2_cpu_req_ready[i];
            bresp_xfer[i]    <= l2_bresp_valid[i]   && l2_bresp_ready[i];
            l2_flush_xfer[i] <= l2_flush_valid[i]   && l2_flush_ready[i];
        end
        for (int m = 0; m < N_ACC; m++)
            dma_req_xfer[m] <= dreq_a_v[m] && dreq_a_r[m];
        llc_rst_xfer <= llc_rst_tb_valid && llc_rst_tb_ready;
    end

    // ------------------------------------------------------------------
    // Backing memory model: in-order, randomized latency
    // ------------------------------------------------------------------

    logic       mq_wr   [MEM_Q_DEPTH];
    line_addr_t mq_addr [MEM_Q_DEPTH];
    line_t      mq_line [MEM_Q_DEPTH];
    longint     mq_rel  [MEM_Q_DEPTH];
    int         mq_head = 0, mq_tail = 0, mq_cnt = 0;
    logic [31:0] mem_rnd;
    line_t      mem_rsp_hold;
    logic       mem_rsp_pend = 1'b0;

    // Both handshakes are detected at the clock edge the DUT samples on, so the
    // model and the DUT can never disagree about whether a beat transferred.
    logic       mem_rdy = 1'b1;
    int         mem_stall_cnt = 0;
    logic       mem_req_xfer, mem_rsp_xfer;
    logic       mem_req_wr;
    line_addr_t mem_req_addr;
    line_t      mem_req_line;

    assign llc_mem_req_ready     = mem_rdy;
    assign llc_mem_rsp_valid     = mem_rsp_pend;
    assign llc_mem_rsp_data_line = mem_rsp_hold;

    always @(posedge clk) begin
        mem_req_xfer <= llc_mem_req_valid && llc_mem_req_ready;
        mem_rsp_xfer <= llc_mem_rsp_valid && llc_mem_rsp_ready;
        mem_req_wr   <= llc_mem_req_data_hwrite;
        mem_req_addr <= llc_mem_req_data_addr;
        mem_req_line <= llc_mem_req_data_line;
    end

    initial begin
        mem_rnd = 32'h1234_5678;
        forever begin
            @(negedge clk);
            if (!rst) begin
                mq_head = 0; mq_tail = 0; mq_cnt = 0; mem_rsp_pend = 1'b0;
                mem_rdy = 1'b1; mem_stall_cnt = 0;
            end else begin
                if (mem_req_xfer) begin
                    mem_rnd          = xs32(mem_rnd);
                    mq_wr[mq_tail]   = mem_req_wr;
                    mq_addr[mq_tail] = mem_req_addr;
                    mq_line[mq_tail] = mem_req_line;
                    mq_rel[mq_tail]  = cycles + cfg_mem_lat_min +
                                       (mem_rnd % (cfg_mem_lat_max - cfg_mem_lat_min + 1));
                    mq_tail = (mq_tail + 1) % MEM_Q_DEPTH;
                    mq_cnt++;
                    if (mem_req_wr) n_mem_wr++; else n_mem_rd++;
                end

                if (mem_rsp_xfer) mem_rsp_pend = 1'b0;

                if (mq_cnt > 0 && cycles >= mq_rel[mq_head]) begin
                    if (mq_wr[mq_head]) begin
                        mem[mq_addr[mq_head]] = mq_line[mq_head];
                        mq_head = (mq_head + 1) % MEM_Q_DEPTH;
                        mq_cnt--;
                    end else if (!mem_rsp_pend) begin
                        mem_rsp_hold = mem_read(mq_addr[mq_head]);
                        mem_rsp_pend = 1'b1;
                        mq_head = (mq_head + 1) % MEM_Q_DEPTH;
                        mq_cnt--;
                    end
                end

                // held until the next negative edge, so it is stable across the
                // posedge it applies to
                mem_rnd = xs32(mem_rnd);
                if (mem_stall_cnt > 0)
                    mem_stall_cnt--;
                else if ((mem_rnd % 100) < cfg_mem_stall)
                    mem_stall_cnt = 1 + (mem_rnd % cfg_mem_stall_len);
                mem_rdy = (mq_cnt < MEM_Q_DEPTH - 1) && (mem_stall_cnt == 0);
            end
        end
    end

    // ------------------------------------------------------------------
    // Golden model helpers
    // ------------------------------------------------------------------

    function automatic void gold_push(int idx, line_t img);
        cl_top[idx]++;
        cl_img[idx][cl_top[idx] % LH_DEPTH] = img;
        if (cl_top[idx] - cl_bot[idx] >= LH_DEPTH)
            cl_bot[idx] = cl_top[idx] - LH_DEPTH + 1;
    endfunction

    function automatic line_t gold_newest(int idx);
        return cl_img[idx][cl_top[idx] % LH_DEPTH];
    endfunction

    // A store-conditional's image has to be pushed before the request, because the
    // L2 commits the store in the cycle it accepts it. A failed SC writes nothing,
    // and its line has a single writer, so the speculative image can be dropped.
    function automatic void gold_undo(int idx);
        if (cl_top[idx] > cl_bot[idx]) cl_top[idx]--;
    endfunction

    // mirrors l2_write_word.sv, LITTLE_ENDIAN
    function automatic line_t merge_store(line_t base, int w_off, int b_off,
                                          hsize_t hsize, word_t word);
        line_t v;
        int    off;
        v   = base;
        off = `BITS_PER_WORD * w_off + 8 * b_off;
        case (hsize)
            `BYTE     : v[off +:  8] = word[8*b_off +:  8];
            `HALFWORD : v[off +: 16] = word[8*b_off +: 16];
            `WORD_32  : v[off +: 32] = word[8*b_off +: 32];
            default   : v[off +: `BITS_PER_WORD] = word;
        endcase
        return v;
    endfunction

    function automatic string img_list(int idx);
        string s;
        s = "";
        for (int k = cl_top[idx]; k >= cl_bot[idx]; k--)
            s = {s, $sformatf("\n                 img[%0d] = %032x", k, cl_img[idx][k % LH_DEPTH])};
        return s;
    endfunction

    // ------------------------------------------------------------------
    // CPU agents
    // ------------------------------------------------------------------

    generate
        for (genvar c = 0; c < N_CPU; c++) begin : g_cpu

            logic [31:0] rs;
            longint      my_ops = 0;
            logic        expect_rd_rsp = 0;
            logic        expect_bresp  = 0;
            // A store to the line an LR reserved is answered with a bresp, unless
            // another core stole the line first and cleared the reservation. The
            // agent cannot see which happened, so it drains at most one response.
            bit          rsv_maybe = 0;
            int          rsv_idx   = -1;
            bit          got_b;

            function automatic logic [31:0] rnd();
                rs = xs32(rs);
                return rs;
            endfunction

            function automatic int rrange(int n);
                return (n <= 1) ? 0 : (rnd() % n);
            endfunction

            // any CPU reads any line; a CPU writes only the tag indices it owns
            function automatic int pick_idx(bit for_write, bit force_hot = 0);
                int pool, st, tg, ntags;
                pool = rrange(2);
                if (force_hot || rrange(100) < cfg_pct_hot) begin
                    st    = rrange(HOT_SETS);
                    ntags = (cfg_hot_lines < TAGS_USED) ? cfg_hot_lines : TAGS_USED;
                end else begin
                    st    = rrange(SETS_USED);
                    ntags = TAGS_USED;
                end
                if (ntags > TAGS_RW) ntags = TAGS_RW;
                if (ntags < N_CPU) ntags = N_CPU;
                tg = rrange(ntags);
                if (for_write) begin
                    tg = tg - (tg % N_CPU) + c;
                        if (tg >= TAGS_RW) tg -= N_CPU;
                end
                return mk_idx(pool, st, tg);
            endfunction

            task automatic put_req(cpu_msg_t msg, hsize_t hs, logic hp,
                                   addr_t a, word_t w, amo_t am);
                l2_cpu_req_data_cpu_msg[c] = msg;
                l2_cpu_req_data_hsize[c]   = hs;
                l2_cpu_req_data_hprot[c]   = {1'b0, hp};
                l2_cpu_req_data_addr[c]    = a;
                l2_cpu_req_data_word[c]    = w;
                l2_cpu_req_data_amo[c]     = am;
                l2_cpu_req_valid[c]        = 1'b1;
                cpu_op[c] = $sformatf("put_req msg=%0d hs=%0d hp=%0d addr=0x%08x",
                                      msg, hs, hp, a);
                forever begin
                    @(negedge clk);
                    cpu_alive[c] = cycles;
                    if (cpu_req_xfer[c]) break;
                end
                l2_cpu_req_valid[c] = 1'b0;
                cpu_done[c] = cycles;
            endtask

            task automatic get_rd_rsp(output line_t line);
                expect_rd_rsp = 1'b1;
                cpu_op[c] = {cpu_op[c], " -> wait rd_rsp"};
                forever begin
                    l2_rd_rsp_ready[c] = (rrange(100) >= cfg_stall_pct);
                    if (l2_rd_rsp_valid[c] && l2_rd_rsp_ready[c]) begin
                        line = l2_rd_rsp_data_line[c];
                        cpu_done[c] = cycles;
                        @(negedge clk);
                        break;
                    end
                    @(negedge clk);
                    cpu_alive[c] = cycles;
                end
                l2_rd_rsp_ready[c] = 1'b0;
                expect_rd_rsp      = 1'b0;
                cpu_alive[c] = cycles;
            endtask

            task automatic drain_bresp(output bit got, output bresp_t b);
                got = 0;
                expect_bresp = 1'b1;
                for (int t = 0; t < 256 && !got; t++) begin
                    l2_bresp_ready[c] = 1'b1;
                    if (l2_bresp_valid[c]) begin
                        b   = l2_bresp_data[c];
                        got = 1;
                    end
                    @(negedge clk);
                    cpu_alive[c] = cycles;
                end
                l2_bresp_ready[c] = 1'b0;
                expect_bresp = 1'b0;
            endtask

            task automatic get_bresp(output bresp_t b);
                expect_bresp = 1'b1;
                cpu_op[c] = {cpu_op[c], " -> wait bresp"};
                forever begin
                    l2_bresp_ready[c] = (rrange(100) >= cfg_stall_pct);
                    if (l2_bresp_valid[c] && l2_bresp_ready[c]) begin
                        b = l2_bresp_data[c];
                        @(negedge clk);
                        break;
                    end
                    @(negedge clk);
                    cpu_alive[c] = cycles;
                end
                l2_bresp_ready[c] = 1'b0;
                expect_bresp = 1'b0;
                cpu_alive[c] = cycles;
            endtask

            task automatic check_read(int idx, addr_t a, line_t obs, string what);
                int best;
                best = -1;
                for (int k = cl_top[idx]; k >= cl_bot[idx]; k--)
                    if (cl_img[idx][k % LH_DEPTH] === obs) begin best = k; break; end

                if (best < 0) begin
                    note_error($sformatf(
                        "cpu%0d %s addr 0x%08x (line idx %0d) returned data that was never written%s\n%s%s%s",
                        c, what, a, idx,
                        (cl_bot[idx] > 0) ? " (history truncated at LH_DEPTH)" : "",
                        $sformatf("               observed = %032x", obs),
                        $sformatf("\n               golden images %0d..%0d:", cl_bot[idx], cl_top[idx]),
                        img_list(idx)));
                end else if (best < cl_seen[c][idx]) begin
                    note_error($sformatf(
                        "cpu%0d %s addr 0x%08x (line idx %0d) went backwards: matched image %0d, had already seen %0d\n%s%s",
                        c, what, a, idx, best, cl_seen[c][idx],
                        $sformatf("               observed = %032x", obs),
                        img_list(idx)));
                end else begin
                    if (cl_top[idx] - best > max_stale) max_stale = cl_top[idx] - best;
                    cl_seen[c][idx] = best;
                end
            endtask

            task automatic do_read(bit instr);
                int    idx;
                addr_t a;
                line_t obs;
                if (instr)
                    idx = mk_idx(rrange(2), rrange(HOT_SETS), TAGS_RW + LTAGS + rrange(ITAGS));
                else if (SH_LINES > 0 && rrange(100) < cfg_pct_shared)
                    idx = CPU_LINES + rrange(SH_LINES);
                else
                    idx = pick_idx(0);
                a   = (any_line_addr(idx) << `OFFSET_BITS);
                if (!instr) a = a + rrange(`WORDS_PER_LINE) * `BYTES_PER_WORD;
                // a data access to another line takes the atomic-override path,
                // which clears the reservation
                if (!instr && idx != rsv_idx) rsv_maybe = 0;
                put_req(`READ, `WORD_64, instr ? `INSTR : `DATA, a, '0, '0);
                get_rd_rsp(obs);
                check_read(idx, a, obs, instr ? "instr read" : "read");
                if (instr) n_instr++; else n_cpu_rd++;
            endtask

            // input-buffer line owned by this CPU, or -1 if it owns none
            function automatic int pick_in_idx();
                int j, tries;
                for (tries = 0; tries < 8; tries++) begin
                    j = rrange(IN_LINES);
                    if (in_owner(j) == c) return CPU_LINES + SH_LINES + j;
                end
                return -1;
            endfunction

            task automatic do_write();
                int     idx, w_off, b_off, sz;
                addr_t  a;
                word_t  w;
                hsize_t hs;
                bresp_t b_dummy;
                idx = -1;
                if (IN_LINES > 0 && rrange(100) < cfg_pct_inbuf) idx = pick_in_idx();
                if (idx < 0) idx = pick_idx(1);
                w_off = rrange(`WORDS_PER_LINE);
                sz    = rrange(4);
                case (sz)
                    0 : begin hs = `BYTE;     b_off = rrange(`BYTES_PER_WORD); end
                    1 : begin hs = `HALFWORD; b_off = rrange(`BYTES_PER_WORD / 2) * 2; end
                    2 : begin hs = `WORD_32;  b_off = rrange(`BYTES_PER_WORD / 4) * 4; end
                    default : begin hs = `WORD_64; b_off = 0; end
                endcase
                a = (any_line_addr(idx) << `OFFSET_BITS) + w_off * `BYTES_PER_WORD + b_off;
                w = {rnd(), rnd()};
                gold_push(idx, merge_store(gold_newest(idx), w_off, b_off, hs, w));
                put_req(`WRITE, hs, `DATA, a, w, '0);
                cl_seen[c][idx] = cl_top[idx];
                if (rsv_maybe && idx == rsv_idx) begin
                    n_wr_store++;
                    drain_bresp(got_b, b_dummy);
                    if (got_b) n_wr_bresp++;
                end else if (idx != rsv_idx) begin
                    rsv_maybe = 0;
                end
                n_cpu_wr++;
            endtask

            // An outstanding atomic keeps its reqs entry, and the flush walk needs
            // all of them free, so software has to have left the reservation behind
            // before it flushes. Any data access to another line does that.
            task automatic clear_rsv();
                int    idx2;
                addr_t a2;
                line_t obs;
                if (!rsv_maybe) return;
                idx2 = pick_idx(0);
                if (idx2 == rsv_idx) idx2 = (rsv_idx + SETS_USED) % CPU_LINES;
                a2   = (any_line_addr(idx2) << `OFFSET_BITS);
                put_req(`READ, `WORD_64, `DATA, a2, '0, '0);
                get_rd_rsp(obs);
                check_read(idx2, a2, obs, "read releasing the reservation");
                n_cpu_rd++;
                rsv_maybe = 0;
            endtask

            // Scenario lines have one exact expected value, so a read of one is
            // checked against it rather than against an image history. word_only
            // is for a read the engine deliberately races an atomic against: the
            // accelerator owns word 0 and the CPU the rest, so only its own words
            // are still known.
            task automatic sc_read(int t, int s, int w, string what, bit word_only = 0);
                addr_t a;
                line_t obs, exp;
                a   = (sc_line_addr(t, s) << `OFFSET_BITS) + w * `BYTES_PER_WORD;
                put_req(`READ, `WORD_64, `DATA, a, '0, '0);
                get_rd_rsp(obs);
                exp = sc_gold[t][s];
                if (word_only) begin
                    obs = obs[`BITS_PER_WORD*w +: `BITS_PER_WORD];
                    exp = exp[`BITS_PER_WORD*w +: `BITS_PER_WORD];
                end
                if (obs !== exp)
                    note_error($sformatf(
                        "cpu%0d %s scenario line 0x%07x (t %0d s %0d)\n               observed = %032x\n               expected = %032x",
                        c, what, sc_line_addr(t, s), t, s, obs, exp));
                n_cpu_rd++;
            endtask

            task automatic do_sc_cmd();
                addr_t  a;
                bresp_t b;
                line_t  obs;
                a = (sc_line_addr(sc_cmd_t[c], sc_cmd_s[c]) << `OFFSET_BITS)
                    + sc_cmd_w[c] * `BYTES_PER_WORD;
                cpu_op[c] = $sformatf("sc cmd %0d addr 0x%08x", sc_cmd[c], a);
                // any pending reservation of this CPU's own would confuse the
                // L2 state the engine is asking for
                clear_rsv();
                case (sc_cmd[c])
                    1 : sc_read(sc_cmd_t[c], sc_cmd_s[c], sc_cmd_w[c], "scenario read");
                    2 : begin
                        put_req(`WRITE, `WORD_64, `DATA, a, sc_cmd_dat[c], '0);
                        n_cpu_wr++;
                        sc_read(sc_cmd_t[c], sc_cmd_s[c], sc_cmd_w[c], "scenario read-back");
                    end
                    3 : begin
                        put_req(`READ_ATOMIC, `WORD_64, `DATA, a, '0, '0);
                        get_rd_rsp(obs);
                        if (obs !== sc_gold[sc_cmd_t[c]][sc_cmd_s[c]])
                            note_error($sformatf(
                                "cpu%0d scenario LR line 0x%07x\n               observed = %032x\n               expected = %032x",
                                c, sc_line_addr(sc_cmd_t[c], sc_cmd_s[c]), obs,
                                sc_gold[sc_cmd_t[c]][sc_cmd_s[c]]));
                        n_cpu_lr++;
                        sc_lr_done[c] = 1'b1;
                        while (!sc_go[c]) begin
                            @(negedge clk);
                            cpu_alive[c] = cycles;
                            cpu_done[c]  = cycles;
                        end
                        put_req(`WRITE_ATOMIC, `WORD_64, `DATA, a, sc_cmd_dat[c], '0);
                        get_bresp(b);
                        sc_cmd_ok[c] = (b == `BRESP_EXOKAY);
                        if (sc_cmd_ok[c]) n_cpu_sc_ok++; else n_cpu_sc_fail++;
                        rsv_maybe = 0;
                        rsv_idx   = -1;
                    end
                    4 : for (int k = 1; k <= `L2_WAYS; k++)
                            sc_read(sc_cmd_t[c] + k, sc_cmd_s[c], 0, "scenario conflict read");
                    6 : sc_read(sc_cmd_t[c], sc_cmd_s[c], sc_cmd_w[c], "scenario racing read", 1);
                    default : begin
                        put_req(`WRITE, `WORD_64, `DATA, a, sc_cmd_dat[c], '0);
                        n_cpu_wr++;
                    end
                endcase
                cpu_op[c]   = "idle";
                cpu_done[c] = cycles;
                sc_cmd[c]   = 0;
            endtask

            task automatic do_flush();
                clear_rsv();
                l2_flush_data[c]  = (rrange(4) != 0);   // mostly all, sometimes data-only
                l2_flush_valid[c] = 1'b1;
                cpu_op[c] = $sformatf("flush all=%0d", l2_flush_data[c]);
                forever begin
                    @(negedge clk);
                    cpu_alive[c] = cycles;
                    if (l2_flush_xfer[c]) break;
                end
                l2_flush_valid[c] = 1'b0;
                // the real driver blocks in pending_cmd until flush_done, so a
                // second flush can never overlap the walk
                cpu_op[c] = {cpu_op[c], " -> wait done"};
                forever begin
                    @(negedge clk);
                    cpu_alive[c] = cycles;
                    if (l2_flush_done[c]) break;
                end
                n_flush++;
            endtask

            task automatic do_atomic();
                int     idx, w_off, idx2, w_off2;
                addr_t  a, a2;
                word_t  w;
                line_t  obs;
                bresp_t b;
                amo_t   am;
                bit     lock, may_store;
                int     pool, st;
                lock  = (rrange(100) < cfg_pct_lock);
                // Every CPU reserves a lock line, so the reservation is contended
                // and forwards reach an L2 sitting in XMW; only the line's owner
                // ever stores to it, which keeps one writer per line.
                pool  = rrange(2);
                st    = rrange(HOT_SETS);
                idx   = lock ? mk_idx(pool, st, LOCK_TAG) : pick_idx(1, 1);
                may_store = !lock || (((pool * HOT_SETS + st) % N_CPU) == c);
                w_off = rrange(`WORDS_PER_LINE);
                a     = (cpu_line_addr(idx) << `OFFSET_BITS) + w_off * `BYTES_PER_WORD;
                // A core that only reserves a lock line and walks away must use
                // LR/SC: the L2 stalls forwards while an AMO sits in XMW, so an
                // AMO that never issues its store would wedge the directory.
                am    = (rrange(2) == 0 || !may_store) ? '0 : 6'h1;

                // real code retries a failed store-conditional
                for (int try_i = 0; try_i < 3; try_i++) begin
                    put_req(`READ_ATOMIC, `WORD_64, `DATA, a, '0, am);
                    get_rd_rsp(obs);
                    check_read(idx, a, obs, "LR");
                    rsv_maybe = 1;
                    rsv_idx   = idx;
                    n_cpu_lr++;
                    repeat ((rrange(4) == 0) ? rrange(cfg_lrsc_gap) : rrange(8)) @(negedge clk);

                    // A trylock that gives up leaves ongoing_atomic set until the
                    // next access to another line. Only for LR/SC: an AMO is one
                    // instruction, and the L2 stalls forwards while one is in
                    // flight, so an abandoned AMO would wedge the directory.
                    if (am == 0 && rrange(100) < cfg_pct_abandon) return;

                    // An access between the LR and the SC, which is what the L2's
                    // atomic-override and atomic-continue paths are there for.
                    // kind 2 only for LR/SC: inside an AMO it deadlocks, see README
                    if (rrange(100) < cfg_pct_break) begin
                        // an AMO leaves no room for another access: only the
                        // same-line read, which the L2 serves from its own buffer
                        case ((cfg_break_kind >= 0) ? cfg_break_kind :
                              ((am == 0) ? rrange(may_store ? 4 : 3) : 0))
                            0 : begin   // same line: the atomic survives
                                put_req(`READ, `WORD_64, `DATA, a, '0, '0);
                                get_rd_rsp(obs);
                                check_read(idx, a, obs, "read inside atomic");
                                n_cpu_rd++;
                            end
                            1 : begin   // another line: the atomic is aborted
                                idx2 = pick_idx(0);
                                a2   = (cpu_line_addr(idx2) << `OFFSET_BITS);
                                put_req(`READ, `WORD_64, `DATA, a2, '0, '0);
                                get_rd_rsp(obs);
                                check_read(idx2, a2, obs, "read aborting atomic");
                                n_cpu_rd++;
                            end
                            2 : begin
                                // same L2 set, different line: tag parity picks the set
                                int tg, tg2;
                                tg   = (idx % POOL_LINES) / SETS_USED;
                                tg2  = (tg + 2 < TAGS_RW) ? tg + 2 : tg - 2;
                                idx2 = mk_idx(idx / POOL_LINES,
                                              (idx % POOL_LINES) % SETS_USED, tg2);
                                a2   = (cpu_line_addr(idx2) << `OFFSET_BITS);
                                put_req(`READ, `WORD_64, `DATA, a2, '0, '0);
                                get_rd_rsp(obs);
                                check_read(idx2, a2, obs, "instr read inside atomic");
                                n_instr++;
                            end
                            default : begin
                                // a plain store to the reserved line: the L2 commits
                                // it into the atomic entry and answers with a bresp
                                w_off2 = rrange(`WORDS_PER_LINE);
                                w      = {rnd(), rnd()};
                                gold_push(idx, merge_store(gold_newest(idx), w_off2, 0, `WORD_64, w));
                                put_req(`WRITE, `WORD_64, `DATA,
                                        (cpu_line_addr(idx) << `OFFSET_BITS) + w_off2 * `BYTES_PER_WORD,
                                        w, '0);
                                n_wr_store++;
                                drain_bresp(got_b, b);
                                if (got_b) n_wr_bresp++;
                                n_cpu_wr++;
                                n_wr_bresp++;
                            end
                        endcase
                    end

                    // only the owner stores, so a contended lock line still has
                    // one writer; the others just hold a reservation and drop it
                    if (!may_store) return;
                    rsv_maybe = 0;

                    // SC to the same address; may fail if the line was stolen
                    w = {rnd(), rnd()};
                    gold_push(idx, merge_store(gold_newest(idx), w_off, 0, `WORD_64, w));
                    put_req(`WRITE_ATOMIC, `WORD_64, `DATA, a, w, am);
                    get_bresp(b);
                    if (b == `BRESP_EXOKAY) begin
                        cl_seen[c][idx] = cl_top[idx];
                        n_cpu_sc_ok++;
                        return;
                    end
                    gold_undo(idx);
                    n_cpu_sc_fail++;
                end
            endtask

            initial begin
                rs = (cfg_seed ^ (32'h1000_0000 + c * 32'h0001_1111)) | 32'h1;
                l2_cpu_req_valid[c]        = 1'b0;
                l2_cpu_req_data_cpu_msg[c] = '0;
                l2_cpu_req_data_hsize[c]   = '0;
                l2_cpu_req_data_hprot[c]   = '0;
                l2_cpu_req_data_addr[c]    = '0;
                l2_cpu_req_data_word[c]    = '0;
                l2_cpu_req_data_amo[c]     = '0;
                l2_rd_rsp_ready[c]         = 1'b0;
                l2_bresp_ready[c]          = 1'b0;
                l2_flush_valid[c]          = 1'b0;
                l2_flush_data[c]           = 1'b1;

                wait (tb_ready === 1'b1);
                repeat (4) @(negedge clk);

                forever begin
                    int r;
                    if (sc_cmd[c] != 0) begin
                        do_sc_cmd();
                        continue;
                    end
                    if (draining) begin
                        // a scenario still in flight may yet post a command
                        if (sc_engine_busy) begin
                            cpu_op[c] = "waiting for the scenario engine";
                            @(negedge clk);
                            cpu_alive[c] = cycles;
                            cpu_done[c]  = cycles;
                            continue;
                        end
                        clear_rsv();
                        break;
                    end
                    repeat (rrange(2 * cfg_cpu_think) + 1) begin
                        @(negedge clk);
                        cpu_alive[c] = cycles;
                    end
                    if (rrange(100) < cfg_pct_flush) begin
                        do_flush();
                    end else begin
                        r = rrange(100);
                        if (r < cfg_pct_atomic)                       do_atomic();
                        else if (r < cfg_pct_atomic + cfg_pct_instr)  do_read(1);
                        else if (r < cfg_pct_atomic + cfg_pct_instr + cfg_pct_write) do_write();
                        else                                          do_read(0);
                    end
                    my_ops++;
                    ops_done++;
                    cpu_done[c]   = cycles;
                    last_progress = cycles;
                end
                cpu_op[c] = "idle";
            end

            logic [31:0] irs;
            initial begin
                irs = (cfg_seed ^ (32'h2000_0000 + c)) | 32'h1;
                l2_inval_ready[c] = 1'b1;
                forever begin
                    @(negedge clk);
                    irs = xs32(irs);
                    l2_inval_ready[c] = ((irs % 100) >= cfg_stall_pct);
                    if (l2_inval_valid[c] && l2_inval_ready[c]) n_inval++;
                    if (bresp_xfer[c]) n_bresp++;
                    // T16: an invalidate must name the line the L2 is dropping
                    if (l2_inval_valid[c] && l2_inval_ready[c] && !draining)
                        if (!idx_of_line.exists(l2_inval_data_addr[c] >> `OFFSET_BITS) &&
                            !dma_line_known(l2_inval_data_addr[c] >> `OFFSET_BITS))
                            note_error($sformatf(
                                "cpu%0d invalidate for 0x%08x is outside every tracked region",
                                c, l2_inval_data_addr[c]));
                end
            end

            int idle_bresp;
            always @(negedge clk) begin
                if (!rst || draining) begin
                    idle_bresp <= 0;
                end else if (l2_bresp_valid[c] && !expect_bresp) begin
                    idle_bresp <= idle_bresp + 1;
                    if (idle_bresp == 8)
                        note_error($sformatf("cpu%0d saw l2_bresp_valid with no store outstanding", c));
                end else begin
                    idle_bresp <= 0;
                end
            end

            int idle_rsp;   // debounced: the flag handover is not a spurious response
            always @(negedge clk) begin
                if (!rst || draining) begin
                    idle_rsp <= 0;
                end else if (l2_rd_rsp_valid[c] && !expect_rd_rsp) begin
                    idle_rsp <= idle_rsp + 1;
                    if (idle_rsp == 8)
                        note_error($sformatf("cpu%0d saw l2_rd_rsp_valid with no read outstanding", c));
                end else begin
                    idle_rsp <= 0;
                end
            end
        end
    endgenerate

    // ------------------------------------------------------------------
    // Accelerator agents. The LLC keeps one dma_read_pending/dma_write_pending,
    // so a burst owns the DMA port until it completes.
    // ------------------------------------------------------------------

    semaphore dma_lock = new(1);      // the shared request port: one packet at a time
    semaphore dma_rsp_lock = new(1);  // read beats are routed by req_id, so one reader

    generate
        for (genvar m = 0; m < N_ACC; m++) begin : g_acc

            logic [31:0] rs;
            longint      my_xfers = 0;
            logic        expect_drsp = 0;

            function automatic logic [31:0] rnd();
                rs = xs32(rs);
                return rs;
            endfunction

            function automatic int rrange(int n);
                return (n <= 1) ? 0 : (rnd() % n);
            endfunction

            task automatic put_dma_req(mix_msg_t msg, logic hp, line_addr_t a, line_t ln,
                                       int woff, int vwords, logic atomic = 1'b0, logic [2:0] cmd = 3'd0);
                tb_dma_req_t p;
                p.coh_msg     = msg;
                p.atomic      = atomic;
                p.cmd         = cmd;
                p.hprot       = hp;
                p.addr        = a;
                p.line        = ln;
                p.req_id      = m[`LLC_COH_DEV_ID_WIDTH-1:0];
                p.word_offset = woff[`DMA_WORD_BITS-1:0];
                p.valid_words = vwords[`DMA_WORD_BITS-1:0];
                dreq_a_in[m]  = p;
                dreq_a_v[m]   = 1'b1;
                acc_op[m] = $sformatf("put_dma_req msg=%0d hp=%0d addr=0x%07x woff=%0d vw=%0d",
                                      msg, hp, a, woff, vwords);
                forever begin
                    @(negedge clk);
                    acc_alive[m] = cycles;
                    if (dma_req_xfer[m]) break;
                end
                dreq_a_v[m] = 1'b0;
                acc_done[m] = cycles;
            endtask

            task automatic port_get(semaphore sem);
                while (!sem.try_get(1)) begin
                    @(negedge clk);
                    acc_alive[m] = cycles;
                    acc_done[m]  = cycles;
                end
            endtask

            task automatic get_dma_rsp(output tb_dma_rsp_t d);
                forever begin
                    drsp_a_r[m] = (rrange(100) >= cfg_stall_pct);
                    if (drsp_a_v[m] && drsp_a_r[m]) begin
                        d = drsp_q;
                        acc_done[m] = cycles;
                        @(negedge clk);
                        break;
                    end
                    @(negedge clk);
                    acc_alive[m] = cycles;
                end
                drsp_a_r[m]  = 1'b0;
                acc_alive[m] = cycles;
            endtask

            function automatic int beat_words(int beat, int woff, int len);
                int done_before;
                done_before = (beat == 0) ? 0 : (DMA_WPL - woff) + DMA_WPL * (beat - 1);
                if (len - done_before >= ((beat == 0) ? DMA_WPL - woff : DMA_WPL))
                    return (beat == 0) ? DMA_WPL - woff : DMA_WPL;
                return len - done_before;
            endfunction

            function automatic int n_beats(int woff, int len);
                return (len + woff + DMA_WPL - 1) / DMA_WPL;
            endfunction

            // mostly short bursts, so a run does many more DMA transactions and
            // therefore many more LLC evictions and recalls, for the same time
            function automatic int pick_len(int cap);
                int lim;
                if (rrange(100) < cfg_pct_short) begin
                    lim = (cap < 4 * DMA_WPL) ? cap : 4 * DMA_WPL;
                end else begin
                    lim = cap;
                end
                if (lim < 1) lim = 1;
                return 1 + rrange(lim);
            endfunction

            // base_k mod LLC_SETS is the LLC set of the first line
            function automatic int pick_base(int woff, int len);
                int room, k;
                room = ACC_LINES - n_beats(woff, len) - 1;
                if (room < 1) room = 1;
                if (rrange(100) < cfg_pct_hot) begin
                    k = rrange(room / `LLC_SETS + 1) * `LLC_SETS + rrange(HOT_SETS);
                    while (k >= room && k >= `LLC_SETS) k -= `LLC_SETS;
                    if (k >= room) k = 0;
                    return k;
                end
                return rrange(room);
            endfunction

            task automatic check_dma_beat(int idx, int first, int vw, line_t obs);
                int best;
                best = -1;
                for (int k = cl_top[idx]; k >= cl_bot[idx] && best < 0; k--) begin
                    bit ok;
                    ok = 1;
                    for (int w = first; w < first + vw; w++)
                        if (cl_img[idx][k % LH_DEPTH][32*w +: 32] !== obs[32*w +: 32]) ok = 0;
                    if (ok) best = k;
                end
                if (best < 0)
                    note_error($sformatf(
                        "acc%0d dma read line 0x%07x (idx %0d) words %0d..%0d match no golden image\n%s%s",
                        m, any_line_addr(idx), idx, first, first + vw - 1,
                        $sformatf("               observed = %032x", obs), img_list(idx)));
                else if (first != 0 || vw != DMA_WPL)
                    ;   // a partial beat matches too many images to place it
                else if (best < ac_seen[m][idx])
                    note_error($sformatf(
                        "acc%0d dma read line 0x%07x (idx %0d) went backwards: image %0d, had seen %0d",
                        m, any_line_addr(idx), idx, best, ac_seen[m][idx]));
                else
                    ac_seen[m][idx] = best;
            endtask

            task automatic do_dma_read();
                int          base_k, woff, len, nb, vw, got;
                bit          inbuf;
                line_addr_t  la;
                line_t       req_line, exp;
                tb_dma_rsp_t d;

                inbuf = (IN_LINES > 0) && (rrange(100) < cfg_pct_inbuf);
                if (inbuf) begin
                    len  = pick_len((IN_PER_ACC - 2) * DMA_WPL);
                    woff = rrange(DMA_WPL);
                    nb   = n_beats(woff, len);
                    base_k = m * IN_PER_ACC + rrange(IN_PER_ACC - nb);
                    la     = in_line_addr(base_k);
                end else begin
                    len    = pick_len(cfg_dma_words);
                    woff   = rrange(DMA_WPL);
                    nb     = n_beats(woff, len);
                    base_k = pick_base(woff, len);
                    la     = dma_line_addr(m * ACC_LINES + base_k);
                    if (base_k + nb > ACC_LINES)
                        note_error($sformatf(
                            "tb: acc%0d read base %0d + %0d beats runs past its %0d-line region",
                            m, base_k, nb, ACC_LINES));
                end

                req_line = '0;
                req_line[`BITS_PER_LINE-1 -: `ADDR_BITS] = len;

                port_get(dma_rsp_lock);
                port_get(dma_lock);
                expect_drsp = 1'b1;
                put_dma_req(`REQ_DMA_READ_BURST, 1'b0, la, req_line, woff, 0);
                dma_lock.put(1);

                got = 0;
                for (int b = 0; b < nb; b++) begin
                    get_dma_rsp(d);
                    vw = beat_words(b, woff, len);
                    if (d.coh_msg !== `RSP_DATA_DMA)
                        note_error($sformatf("acc%0d dma read beat %0d: coh_msg %0d, expected RSP_DATA_DMA",
                                             m, b, d.coh_msg));
                    if (d.addr !== la + b)
                        note_error($sformatf("acc%0d dma read beat %0d: addr 0x%07x, expected 0x%07x",
                                             m, b, d.addr, la + b));
                    if (d.word_offset !== ((b == 0) ? woff : 0))
                        note_error($sformatf("acc%0d dma read beat %0d: word_offset %0d, expected %0d",
                                             m, b, d.word_offset, (b == 0) ? woff : 0));
                    if (int'(d.invack_cnt[`DMA_WORD_BITS:1]) + 1 !== vw)
                        note_error($sformatf("acc%0d dma read beat %0d: valid_words %0d, expected %0d (len %0d, woff %0d)",
                                             m, b, int'(d.invack_cnt[`DMA_WORD_BITS:1]) + 1, vw, len, woff));
                    if (d.invack_cnt[0] !== (b == nb - 1))
                        note_error($sformatf("acc%0d dma read beat %0d of %0d: done bit %0b",
                                             m, b, nb, d.invack_cnt[0]));

                    if (inbuf) begin
                        check_dma_beat(CPU_LINES + SH_LINES + base_k + b,
                                       (b == 0) ? woff : 0, vw, d.line);
                    end else begin
                        exp = dma_gold[m * ACC_LINES + base_k + b];
                        for (int w = ((b == 0) ? woff : 0); w < ((b == 0) ? woff : 0) + vw; w++) begin
                            if (d.line[32*w +: 32] !== exp[32*w +: 32])
                                note_error($sformatf(
                                    "acc%0d dma read line 0x%07x word %0d: got %08x, expected %08x (base 0x%07x, woff %0d, len %0d, beat %0d)",
                                    m, la + b, w, d.line[32*w +: 32], exp[32*w +: 32], la, woff, len, b));
                        end
                    end
                    got += vw;
                    acc_op[m] = $sformatf("dma read 0x%07x woff %0d len %0d: beat %0d of %0d",
                                          la, woff, len, b + 1, nb);
                end
                expect_drsp = 1'b0;
                dma_rsp_lock.put(1);

                if (got != len)
                    note_error($sformatf("acc%0d dma read returned %0d words, requested %0d", m, got, len));
                n_dma_rd++;
                n_dma_words += len;
                if (inbuf) n_dma_inbuf++;
            endtask

            // A write burst either goes to this accelerator's private region or
            // into its chunk of the block the CPUs read. Either way it is the
            // only writer of those lines, so the golden image sequence stays
            // totally ordered.
            task automatic do_dma_write();
                int         base_k, woff, len, nb, vw, first, cap;
                bit         shared;
                line_addr_t la;
                line_t      beat, img;

                shared = (SH_LINES > 0) && (rrange(100) < cfg_pct_shared);
                cap    = shared ? ((SH_PER_ACC - 2) * DMA_WPL) : cfg_dma_words;
                if (cap > cfg_dma_words) cap = cfg_dma_words;
                len    = pick_len(cap);
                woff   = rrange(DMA_WPL);
                nb     = n_beats(woff, len);
                if (shared) begin
                    base_k = m * SH_PER_ACC + (rrange(SH_PER_ACC - nb) % SETS_USED);
                    la     = sh_line_addr(base_k);
                end else begin
                    base_k = pick_base(woff, len);
                    la     = dma_line_addr(m * ACC_LINES + base_k);
                    if (base_k + nb > ACC_LINES)
                        note_error($sformatf(
                            "tb: acc%0d write base %0d + %0d beats runs past its %0d-line region",
                            m, base_k, nb, ACC_LINES));
                end

                port_get(dma_lock);
                for (int b = 0; b < nb; b++) begin
                    vw    = beat_words(b, woff, len);
                    first = (b == 0) ? woff : 0;
                    beat  = '0;
                    img   = shared ? gold_newest(CPU_LINES + base_k + b)
                                   : dma_gold[m * ACC_LINES + base_k + b];
                    for (int w = first; w < first + vw; w++) begin
                        beat[32*w +: 32] = rnd();
                        img[32*w +: 32]  = beat[32*w +: 32];
                    end
                    if (shared) gold_push(CPU_LINES + base_k + b, img);
                    else        dma_gold[m * ACC_LINES + base_k + b] = img;
                    put_dma_req(`REQ_DMA_WRITE_BURST, (b == nb - 1), la + b, beat, first, vw - 1);
                end
                dma_lock.put(1);

                n_dma_wr++;
                n_dma_words += len;
                if (shared) n_dma_shared++;
            endtask

            // A compare-and-swap on one 64-bit word. The accelerator is the only
            // writer of both the region it owns and its chunk of the shared
            // block, so what is there is known exactly and the reply can be
            // checked against it; the shared block is the interesting one,
            // because the CPUs read it and so the atomic has to fight its way
            // through recalls and evictions like any other request.
            task automatic do_dma_atomic();
                int          base_k, woff64, woff, idx, kind;
                bit          shared, want_match;
                line_addr_t  la;
                line_t       req_line, img;
                logic [63:0] cur, cmp, swp, got, nxt;
                tb_dma_rsp_t d;

                shared = (SH_LINES > 0) && (rrange(100) < cfg_pct_shared);
                woff64 = rrange(DMA_WPL / 2);       // 64-bit aligned, always
                woff   = 2 * woff64;
                idx    = 0;
                if (shared) begin
                    base_k = m * SH_PER_ACC + (rrange(SH_PER_ACC - 1) % SETS_USED);
                    la     = sh_line_addr(base_k);
                    idx    = CPU_LINES + base_k;
                    img    = gold_newest(idx);
                end else begin
                    base_k = rrange(ACC_LINES);
                    la     = dma_line_addr(m * ACC_LINES + base_k);
                    img    = dma_gold[m * ACC_LINES + base_k];
                end
                cur = img[64*woff64 +: 64];

                // Half of them compare against what is really there, so the
                // swap has to happen; the rest must leave the word alone
                // A fetch-and-op carries its operand where a CAS puts the compare word, and always writes
                kind       = rrange(cfg_atomic_kinds);
                want_match = (kind != 0) || (rrange(2) == 0);
                cmp = (kind != 0) ? {rnd(), rnd()} : (want_match ? cur : (cur ^ 64'd1));
                swp = {rnd(), rnd()};
                case (kind)
                    1       : nxt = cmp;
                    2       : nxt = cur + cmp;
                    3       : nxt = cur & cmp;
                    4       : nxt = cur | cmp;
                    5       : nxt = cur ^ cmp;
                    default : nxt = swp;
                endcase

                req_line          = '0;
                req_line[63:0]    = cmp;      // compare word
                req_line[127:64]  = swp;      // swap word

                // no dma_rsp_lock: a one-flit atomic may overlap another
                // accelerator's, and its reply is routed by req_id
                port_get(dma_lock);
                expect_drsp = 1'b1;
                put_dma_req(`REQ_DMA_WRITE_BURST, 1'b1, la, req_line, woff, 1, 1'b1, kind[2:0]);
                dma_lock.put(1);

                get_dma_rsp(d);
                expect_drsp = 1'b0;

                if (d.coh_msg !== `RSP_DATA_DMA)
                    note_error($sformatf("acc%0d atomic 0x%07x: coh_msg %0d, expected RSP_DATA_DMA",
                                         m, la, d.coh_msg));
                if (d.atomic !== 1'b1)
                    note_error($sformatf("acc%0d atomic 0x%07x: reply not marked atomic", m, la));
                if (d.addr !== la)
                    note_error($sformatf("acc%0d atomic: addr 0x%07x, expected 0x%07x",
                                         m, d.addr, la));
                got = d.line[63:0];
                if (got !== cur)
                    note_error($sformatf(
                        "acc%0d atomic 0x%07x word %0d: returned %016x, expected %016x",
                        m, la, woff64, got, cur));

                if (want_match) begin
                    img[64*woff64 +: 64] = nxt;
                    if (shared) gold_push(idx, img);
                    else        dma_gold[m * ACC_LINES + base_k] = img;
                    n_dma_cas_hit++;
                end else begin
                    n_dma_cas_miss++;
                end
            endtask

            // ----------------------------------------------------------
            // Directed CAS scenarios. Unlike the randomized regions, the
            // scenario lines have one exact expected value at every moment,
            // so a reply can be checked rather than matched against a history.
            // ----------------------------------------------------------

            // A single-flit atomic may be in flight while another accelerator's
            // is, so only the request port is serialized. A burst may not: the
            // wrapper delivers one as a single NoC packet and the LLC decoder
            // would take an interleaved request for the burst's next beat.
            task automatic sc_cas(int t, int s, int w,
                                  logic [63:0] cmp, logic [63:0] swp,
                                  output logic [63:0] got);
                line_addr_t  la;
                line_t       req_line;
                tb_dma_rsp_t d;
                la               = sc_line_addr(t, s);
                req_line         = '0;
                req_line[`BITS_PER_WORD-1:0]                    = cmp;
                req_line[2*`BITS_PER_WORD-1 -: `BITS_PER_WORD]  = swp;
                port_get(dma_lock);
                expect_drsp = 1'b1;
                put_dma_req(`REQ_DMA_WRITE_BURST, 1'b1, la, req_line,
                            w * (`BITS_PER_WORD / `DMA_BITS_PER_WORD), 1, 1'b1);
                dma_lock.put(1);
                get_dma_rsp(d);
                expect_drsp = 1'b0;
                if (d.coh_msg !== `RSP_DATA_DMA || d.atomic !== 1'b1 || d.addr !== la)
                    note_error($sformatf("acc%0d cas 0x%07x: msg %0d atomic %0b addr 0x%07x",
                                         m, la, d.coh_msg, d.atomic, d.addr));
                // one word, at offset 0: the wrapper reads the tail flit's position
                // out of invack_cnt[`DMA_WORD_BITS:1]
                if (d.word_offset !== 0 || d.invack_cnt[0] !== 1'b1
                    || d.invack_cnt[`DMA_WORD_BITS:1] !== 0)
                    note_error($sformatf("acc%0d cas 0x%07x: word_offset %0d invack 0x%01x",
                                         m, la, d.word_offset, d.invack_cnt));
                got = d.line[`BITS_PER_WORD-1:0];
                n_cas_woff[w]++;
            endtask

            task automatic sc_dma_wburst(int t, int s0, int nl);
                line_t d;
                for (int b = 0; b < nl; b++) begin
                    for (int w = 0; w < `BITS_PER_LINE / 32; w++) d[32*w +: 32] = rnd();
                    sc_gold[t][s0 + b] = d;
                end
                port_get(dma_lock);
                for (int b = 0; b < nl; b++)
                    put_dma_req(`REQ_DMA_WRITE_BURST, (b == nl - 1), sc_line_addr(t, s0) + b,
                                sc_gold[t][s0 + b], 0, DMA_WPL - 1);
                dma_lock.put(1);
                n_dma_wr++;
            endtask

            task automatic sc_dma_rburst(int t, int s0, int nl);
                line_t       req_line;
                tb_dma_rsp_t d;
                req_line = '0;
                req_line[`BITS_PER_LINE-1 -: `ADDR_BITS] = nl * DMA_WPL;
                port_get(dma_rsp_lock);
                port_get(dma_lock);
                expect_drsp = 1'b1;
                put_dma_req(`REQ_DMA_READ_BURST, 1'b0, sc_line_addr(t, s0), req_line, 0, 0);
                dma_lock.put(1);
                for (int b = 0; b < nl; b++) begin
                    get_dma_rsp(d);
                    if (d.line !== sc_gold[t][s0 + b])
                        note_error($sformatf(
                            "acc%0d read back scenario line 0x%07x (t %0d s %0d)\n               observed = %032x\n               expected = %032x",
                            m, sc_line_addr(t, s0) + b, t, s0 + b, d.line, sc_gold[t][s0 + b]));
                end
                expect_drsp = 1'b0;
                dma_rsp_lock.put(1);
                n_dma_rd++;
            endtask

            task automatic sc_wait(int n);
                repeat (n) begin
                    @(negedge clk);
                    acc_alive[m] = cycles;
                    acc_done[m]  = cycles;
                end
            endtask

            task automatic sc_cpu(int c, int kind, int t, int s, int w, logic [63:0] dat);
                sc_cmd_t[c]   = t;
                sc_cmd_s[c]   = s;
                sc_cmd_w[c]   = w;
                sc_cmd_dat[c] = dat;
                sc_lr_done[c] = 1'b0;
                sc_go[c]      = 1'b0;
                sc_cmd_ok[c]  = 1'b0;
                sc_cmd[c]     = kind;
            endtask

            task automatic sc_cpu_wait(int c);
                while (sc_cmd[c] != 0) sc_wait(1);
            endtask

            // The queue try-lock an accelerator's AMU builds out of the CAS. Every
            // accelerator races for the same words, so mutual exclusion is a real
            // property here and not an assumption; the monitor holds the invariant.
            task automatic do_cas_lock();
                int          t;
                logic [63:0] me, got;
                // lock t lives in word t mod WORDS_PER_LINE, so the contended
                // traffic walks every word offset as well
                t  = rrange(N_LOCK);
                me = 64'd1 + m;
                sc_cas(t, SC_S_LOCK, t % `WORDS_PER_LINE, 64'd0, me, got);
                if (got !== 64'd0) return;          // held by someone else
                sc_wait(rrange(8));
                sc_cas(t, SC_S_LOCK, t % `WORDS_PER_LINE, me, 64'd0, got);
                if (got !== me)
                    note_error($sformatf("acc%0d released lock %0d but the word held %016x, not %016x",
                                         m, t, got, me));
            endtask

            task automatic run_cas_scenario();
                int          sc, c;
                longint      t_mark;
                logic [63:0] cur, swp, got, v1;

                sc = (cfg_cas_scen >= 0) ? cfg_cas_scen : rrange(13);
                if (N_CPU < 2 && (sc == 3 || sc == 4 || sc == 12)) sc = 2;
                n_cas_scen[sc]++;
                c = rrange(N_CPU);
                acc_op[m] = $sformatf("cas scenario %0d", sc);
                sc_engine_busy = 1'b1;

                case (sc)
                    // A1: fill the target's LLC set with dirty lines, so the atomic
                    // has to run DMA_EVICT before it can allocate. The victim is
                    // picked round-robin, so which of the LLC_WAYS+1 lines competing
                    // for the set is out when the atomic arrives is not fixed.
                    0 : begin
                        sc_fill_busy = 1'b1;
                        for (int k = 1; k <= `LLC_WAYS + 1; k++) sc_dma_wburst(k, SC_S_CAS, 1);
                        // a read behind the writes proves the LLC has taken them all
                        sc_dma_rburst(1, SC_S_CAS, 1);
                        sc_fill_busy = 1'b0;
                        t_mark = n_cas_evict;
                        cur = sc_gold[0][SC_S_CAS][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cas(0, SC_S_CAS, 0, cur, swp, got);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas into a full LLC set returned %016x, expected %016x",
                                m, got, cur));
                        if (n_cas_evict != t_mark) n_cas_scen0_evict++;
                        // whatever was evicted can only answer these from memory
                        for (int k = 1; k <= `LLC_WAYS + 1; k++) sc_dma_rburst(k, SC_S_CAS, 1);
                        sc_dma_rburst(0, SC_S_CAS, 1);
                    end

                    // A2: the L2 holds it MODIFIED and dirty, so the word the CAS
                    // must compare against is the recalled one, not the LLC's copy
                    1 : begin
                        // the write has to be in the LLC before the CPU caches the
                        // line, or it lands on top of the CPU's store
                        sc_dma_wburst(0, SC_S_COH, 1);
                        sc_dma_rburst(0, SC_S_COH, 1);
                        v1 = {rnd(), rnd()};
                        sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0] = v1;
                        sc_cpu(c, 2, 0, SC_S_COH, 0, v1);
                        sc_cpu_wait(c);
                        swp = {rnd(), rnd()};
                        sc_cas(0, SC_S_COH, 0, v1, swp, got);
                        if (got !== v1)
                            note_error($sformatf(
                                "acc%0d cas after a recall from l2%0d returned %016x, not the dirty word %016x",
                                m, c, got, v1));
                        sc_dma_rburst(0, SC_S_COH, 1);
                    end

                    // A2, clean: the L2 read it, so the LLC holds it EXCLUSIVE
                    2 : begin
                        sc_cpu(c, 1, 0, SC_S_COH, 0, '0);
                        sc_cpu_wait(c);
                        cur = sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cas(0, SC_S_COH, 0, cur, swp, got);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas after an EXCLUSIVE recall returned %016x, expected %016x",
                                m, got, cur));
                    end

                    // A3: every L2 shares it, so the CAS drives the invalidate walk
                    3 : begin
                        for (int k = 0; k < N_CPU; k++) begin
                            sc_cpu(k, 1, 0, SC_S_COH, 0, '0);
                            sc_cpu_wait(k);
                        end
                        cur = sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cas(0, SC_S_COH, 0, cur, swp, got);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas after a SHARED recall returned %016x, expected %016x",
                                m, got, cur));
                    end

                    // A3, SD: one L2 wrote it and another then read it
                    4 : begin
                        v1 = {rnd(), rnd()};
                        sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0] = v1;
                        sc_cpu(0, 2, 0, SC_S_COH, 0, v1);
                        sc_cpu_wait(0);
                        sc_cpu(1, 1, 0, SC_S_COH, 0, '0);
                        sc_cpu_wait(1);
                        swp = {rnd(), rnd()};
                        sc_cas(0, SC_S_COH, 0, v1, swp, got);
                        if (got !== v1)
                            note_error($sformatf(
                                "acc%0d cas after an SD recall returned %016x, not the dirty word %016x",
                                m, got, v1));
                    end

                    // A4: the recall lands on an L2 sitting on its own reservation.
                    // The CPU owns word 1 and the accelerator word 0, so the two
                    // orders of the swap and the store agree on the final line.
                    5 : begin
                        v1  = {rnd(), rnd()};
                        cur = sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cpu(c, 3, 0, SC_S_COH, 1, v1);
                        while (!sc_lr_done[c]) sc_wait(1);
                        fork
                            begin
                                // long enough that the recall is certainly sitting
                                // on the L2 before its store-conditional issues
                                sc_wait(150 + rrange(200));
                                sc_go[c] = 1'b1;
                            end
                            sc_cas(0, SC_S_COH, 0, cur, swp, got);
                        join
                        sc_cpu_wait(c);
                        if (sc_cmd_ok[c])
                            sc_gold[0][SC_S_COH][`BITS_PER_WORD +: `BITS_PER_WORD] = v1;
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas against an L2 holding a reservation returned %016x, expected %016x",
                                m, got, cur));
                        sc_dma_rburst(0, SC_S_COH, 1);
                    end

                    // A4: the owning L2 is pushing the line out with a PUT while
                    // the recall for the same line is on its way to it
                    6 : begin
                        v1 = {rnd(), rnd()};
                        sc_gold[0][SC_S_COH][`BITS_PER_WORD +: `BITS_PER_WORD] = v1;
                        sc_cpu(c, 2, 0, SC_S_COH, 1, v1);
                        sc_cpu_wait(c);
                        cur = sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cpu(c, 4, 0, SC_S_COH, 0, '0);
                        sc_cas(0, SC_S_COH, 0, cur, swp, got);
                        sc_cpu_wait(c);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas racing an L2 eviction returned %016x, expected %016x",
                                m, got, cur));
                        sc_dma_rburst(0, SC_S_COH, 1);
                    end

                    // A7: a burst that has to recall a dirty L2 line first, with the
                    // CAS right behind it, so the CAS waits out recall_pending
                    7 : begin
                        v1 = {rnd(), rnd()};
                        sc_gold[1][SC_S_COH][`BITS_PER_WORD-1:0] = v1;
                        sc_cpu(c, 2, 1, SC_S_COH, 0, v1);
                        sc_cpu_wait(c);
                        sc_dma_wburst(1, SC_S_COH, 1);
                        cur = sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cas(0, SC_S_COH, 0, cur, swp, got);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas behind a pending recall returned %016x, expected %016x",
                                m, got, cur));
                        sc_dma_rburst(1, SC_S_COH, 1);
                    end

                    // A6: a CAS between a write burst and a read burst over the same
                    // lines, then a burst across the set the other accelerators lock
                    8 : begin
                        sc_dma_wburst(0, SC_S_BURST, 4);
                        cur = sc_gold[0][SC_S_BURST + 1][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cas(0, SC_S_BURST + 1, 0, cur, swp, got);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas inside a burst's lines returned %016x, expected %016x",
                                m, got, cur));
                        sc_dma_rburst(0, SC_S_BURST, 4);
                        sc_dma_wburst(SC_TAGS - 1, 0, 4);
                        sc_dma_rburst(SC_TAGS - 1, 0, 4);
                    end

                    // A10: every 64-bit word of the line, including the last, and a
                    // compare that has to fail
                    9 : begin
                        for (int w = 0; w < `WORDS_PER_LINE; w++) begin
                            cur = sc_gold[0][SC_S_WOFF][`BITS_PER_WORD*w +: `BITS_PER_WORD];
                            swp = {rnd(), rnd()};
                            sc_cas(0, SC_S_WOFF, w, cur, swp, got);
                            if (got !== cur)
                                note_error($sformatf(
                                    "acc%0d cas word %0d returned %016x, expected %016x",
                                    m, w, got, cur));
                        end
                        cur = sc_gold[0][SC_S_WOFF][`BITS_PER_WORD*(`WORDS_PER_LINE-1) +: `BITS_PER_WORD];
                        sc_cas(0, SC_S_WOFF, `WORDS_PER_LINE - 1, cur ^ 64'd1, {rnd(), rnd()}, got);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d failing cas on the last word returned %016x, expected %016x",
                                m, got, cur));
                        sc_dma_rburst(0, SC_S_WOFF, 1);
                    end

                    // A9: no gap at all between one accelerator's atomics
                    10 : for (int k = 0; k < cfg_cas_burst; k++) do_cas_lock();

                    // A4: the invalidate walk reaches an L2 that has its own GETS
                    // for the line outstanding, which is the only way into the L2's
                    // FWD_STALL: a reservation in XMW deliberately lets a forward
                    // through (see l2_reqs.sv L2_REQS_PEEK_FWD)
                    12 : begin
                        for (int k = 0; k + 1 < N_CPU; k++) begin
                            sc_cpu(k, 1, 0, SC_S_COH, 0, '0);
                            sc_cpu_wait(k);
                        end
                        // push it out of the last L2 so its read really misses
                        sc_cpu(N_CPU - 1, 4, 0, SC_S_COH, 0, '0);
                        sc_cpu_wait(N_CPU - 1);
                        cur = sc_gold[0][SC_S_COH][`BITS_PER_WORD-1:0];
                        swp = {rnd(), rnd()};
                        sc_cpu(N_CPU - 1, 6, 0, SC_S_COH, `WORDS_PER_LINE - 1, '0);
                        sc_wait(rrange(60));
                        sc_cas(0, SC_S_COH, 0, cur, swp, got);
                        sc_cpu_wait(N_CPU - 1);
                        if (got !== cur)
                            note_error($sformatf(
                                "acc%0d cas racing an L2 fill returned %016x, expected %016x",
                                m, got, cur));
                        sc_dma_rburst(0, SC_S_COH, 1);
                    end

                    // A8: atomics that have to get through an LLC flush walk
                    default : begin
                        fork
                            begin
                                llc_cmd.get(1);
                                llc_rst_tb_data  = 1'b1;
                                llc_rst_tb_valid = 1'b1;
                                forever begin
                                    @(negedge clk);
                                    if (llc_rst_xfer) break;
                                end
                                llc_rst_tb_valid = 1'b0;
                                forever begin
                                    @(negedge clk);
                                    if (llc_rst_tb_done_valid) break;
                                end
                                llc_cmd.put(1);
                                n_llc_flush++;
                            end
                            begin
                                sc_wait(rrange(200));
                                for (int k = 0; k < cfg_cas_burst; k++) do_cas_lock();
                            end
                        join
                    end
                endcase
                sc_engine_busy = 1'b0;
            endtask

            initial begin
                rs           = (cfg_seed ^ (32'h3000_0000 + m * 32'h0002_2222)) | 32'h1;
                dreq_a_v[m]  = 1'b0;
                dreq_a_in[m] = '0;
                drsp_a_r[m]  = 1'b0;

                wait (tb_ready === 1'b1);
                repeat (8) @(negedge clk);

                forever begin
                    if (draining) break;
                    repeat (rrange(2 * cfg_acc_think) + 1) begin
                        @(negedge clk);
                        acc_alive[m] = cycles;
                    end
                    // a scenario started now would command a CPU agent that has
                    // already retired, so the interlock has to be taken here
                    if (draining) break;
                    // one accelerator drives the directed scenarios; every one of
                    // them contends for the lock lines
                    if (m == 0 && rrange(100) < cfg_pct_cas_dir)
                                                           run_cas_scenario();
                    else if (rrange(100) < cfg_pct_cas_lock) do_cas_lock();
                    else if (rrange(100) < cfg_pct_dma_cas)  do_dma_atomic();
                    else if (rrange(100) < cfg_pct_dma_wr)   do_dma_write();
                    else                                     do_dma_read();
                    my_xfers++;
                    ops_done++;
                    acc_done[m]   = cycles;
                    last_progress = cycles;
                end
                acc_op[m] = "idle";
            end

            int idle_drsp;
            always @(negedge clk) begin
                if (!rst || draining) begin
                    idle_drsp <= 0;
                end else if (drsp_a_v[m] && !expect_drsp) begin
                    idle_drsp <= idle_drsp + 1;
                    if (idle_drsp == 8)
                        note_error($sformatf(
                            "acc%0d saw a DMA response with no transfer outstanding: coh_msg %0d addr 0x%07x woff %0d invack 0x%01x",
                            m, drsp_q.coh_msg, drsp_q.addr, drsp_q.word_offset, drsp_q.invack_cnt));
                end else begin
                    idle_drsp <= 0;
                end
            end
        end
    endgenerate

    // A dirty victim's write-back must not be abandoned: leaving EVICT or
    // DMA_EVICT while mem_req has not been accepted loses the line. Sampled at
    // the posedge, where ready and next_state are the values the DUT uses.
    always @(posedge clk) if (rst) begin
        if (u_llc.llc_core_u.process_request_u.state == 5'b00110) begin   // EVICT
            if (u_llc.llc_core_u.dirty_bits_buf[u_llc.llc_core_u.way]) begin
                if (u_llc.llc_core_u.states_buf[u_llc.llc_core_u.way] !== `VALID)
                    n_evict_dirty_nv++;
                if (!u_llc.llc_core_u.llc_mem_req_ready_int &&
                    u_llc.llc_core_u.process_request_u.next_state !== 5'b00110) begin
                    n_evict_dropped++;
                    note_error($sformatf(
                        "LLC dropped a dirty write-back: left EVICT for state %0d with mem_req unaccepted, set %0d way %0d victim state %0d addr 0x%07x",
                        u_llc.llc_core_u.process_request_u.next_state,
                        u_llc.llc_core_u.set, u_llc.llc_core_u.way,
                        u_llc.llc_core_u.states_buf[u_llc.llc_core_u.way],
                        u_llc.llc_core_u.addr_evict));
                end
            end
        end
        if (u_llc.llc_core_u.process_request_u.state == 5'b10100) begin    // DMA_EVICT
            if (u_llc.llc_core_u.dirty_bits_buf[u_llc.llc_core_u.way]) begin
                n_dma_evict_dirty++;
                if (u_llc.llc_core_u.evict && !u_llc.llc_core_u.llc_mem_req_ready_int &&
                    u_llc.llc_core_u.process_request_u.next_state !== 5'b10100) begin
                    n_evict_dropped++;
                    note_error($sformatf(
                        "LLC dropped a dirty write-back: left DMA_EVICT with mem_req unaccepted, set %0d way %0d addr 0x%07x",
                        u_llc.llc_core_u.set, u_llc.llc_core_u.way,
                        u_llc.llc_core_u.addr_evict));
                end
            end
        end
    end

    longint n_wb_checked = 0;

    always @(negedge clk) if (rst) begin
        if (mem_req_xfer && mem_req_wr) begin
            if (!dma_line_known(mem_req_addr) && !idx_of_line.exists(mem_req_addr))
                note_error($sformatf("LLC wrote back line 0x%07x, which is outside every tracked region",
                                     mem_req_addr));
            if (idx_of_line.exists(mem_req_addr)) begin
                int  idx;
                bit  ok;
                idx = idx_of_line[mem_req_addr];
                ok  = 0;
                for (int k = cl_top[idx]; k >= cl_bot[idx]; k--)
                    if (cl_img[idx][k % LH_DEPTH] === mem_req_line) ok = 1;
                n_wb_checked++;
                if (!ok)
                    note_error($sformatf(
                        "LLC wrote back data never written to line 0x%07x (idx %0d)\n%s%s%s",
                        mem_req_addr, idx,
                        $sformatf("               written back = %032x", mem_req_line),
                        $sformatf("\n               golden images %0d..%0d:", cl_bot[idx], cl_top[idx]),
                        img_list(idx)));
            end
        end
    end

    // Every full line that crosses a channel must match some golden image of the
    // address it is sent with. This localizes a data/address mismatch to the
    // cache that emitted it instead of waiting for the write-back or the reader.
    function automatic bit img_match(int idx, line_t obs);
        for (int k = cl_top[idx]; k >= cl_bot[idx]; k--)
            if (cl_img[idx][k % LH_DEPTH] === obs) return 1'b1;
        return 1'b0;
    endfunction

    task automatic chk_line(string who, line_addr_t la, line_t obs);
        int idx;
        if (!idx_of_line.exists(la)) return;
        idx = idx_of_line[la];
        if (!img_match(idx, obs))
            note_error($sformatf("%s sent data never written for line 0x%07x (idx %0d)\n%s%s%s",
                                 who, la, idx,
                                 $sformatf("               sent = %032x", obs),
                                 $sformatf("\n               golden images %0d..%0d:",
                                           cl_bot[idx], cl_top[idx]),
                                 img_list(idx)));
    endtask

    // Shadow of the tag each L2 way carries, so a line written into a way can be
    // checked against the address that way is tagged with. A fill that pairs one
    // request's tag with another's data is caught here, not at the reader.
    l2_tag_t sh_tag [N_CPU][`L2_SETS][`L2_WAYS];
    bit      sh_val [N_CPU][`L2_SETS][`L2_WAYS];

    task automatic chk_l2_line(int i, l2_tag_t tg, l2_set_t st, line_t ln, string what);
        line_addr_t la;
        int         idx;
        la = (line_addr_t'(tg) << `L2_SET_BITS) | st;
        if (!idx_of_line.exists(la)) return;
        idx = idx_of_line[la];
        if (!img_match(idx, ln))
            note_error($sformatf("l2%0d %s wrote data never written into set %0d tagged 0x%05x (line 0x%07x, idx %0d)\n%s%s%s",
                                 i, what, st, tg, la, idx,
                                 $sformatf("               written = %032x", ln),
                                 $sformatf("\n               golden images %0d..%0d:",
                                           cl_bot[idx], cl_top[idx]),
                                 img_list(idx)));
    endtask

    generate
        for (genvar i = 0; i < N_CPU; i++) begin : g_data_chk
            always @(negedge clk) if (rst) begin
                if (dbg_wr_put[i]) begin
                    // a way may only be refilled after its line has been given up
                    if (sh_val[i][dbg_set_in[i]][dbg_way[i]]
                        && sh_tag[i][dbg_set_in[i]][dbg_way[i]] != dbg_wr_tag[i])
                        note_error($sformatf(
                            "l2%0d refilled set %0d way %0d with tag 0x%05x while it still held tag 0x%05x (line 0x%07x): no PUT was sent",
                            i, dbg_set_in[i], dbg_way[i], dbg_wr_tag[i],
                            sh_tag[i][dbg_set_in[i]][dbg_way[i]],
                            (line_addr_t'(sh_tag[i][dbg_set_in[i]][dbg_way[i]]) << `L2_SET_BITS)
                            | dbg_set_in[i]));
                    sh_tag[i][dbg_set_in[i]][dbg_way[i]] <= dbg_wr_tag[i];
                    sh_val[i][dbg_set_in[i]][dbg_way[i]] <= 1'b1;
                    chk_l2_line(i, dbg_wr_tag[i], dbg_set_in[i], dbg_wr_dline[i], "fill");
                end else if (dbg_wr_line[i] && sh_val[i][dbg_set_in[i]][dbg_way[i]]) begin
                    chk_l2_line(i, sh_tag[i][dbg_set_in[i]][dbg_way[i]], dbg_set_in[i],
                                dbg_wr_dline[i], "write");
                end
                if (dbg_wr_state[i] && dbg_wr_dstate[i] == `INVALID)
                    sh_val[i][dbg_set_in[i]][dbg_way[i]] <= 1'b0;

                if (l2_req_out_valid[i] && l2_req_out_ready[i]
                    && l2_req_out_data_coh_msg[i] == `REQ_PUTM)
                    chk_line($sformatf("l2%0d REQ_PUTM", i),
                             l2_req_out_data_addr[i], l2_req_out_data_line[i]);
                // giving the line up releases its way
                if (l2_req_out_valid[i] && l2_req_out_ready[i]
                    && (l2_req_out_data_coh_msg[i] == `REQ_PUTM
                        || l2_req_out_data_coh_msg[i] == `REQ_PUTS)) begin
                    l2_set_t st;
                    l2_tag_t tg;
                    st = l2_req_out_data_addr[i] % `L2_SETS;
                    tg = l2_req_out_data_addr[i] >> `L2_SET_BITS;
                    for (int wy = 0; wy < `L2_WAYS; wy++)
                        if (sh_val[i][st][wy] && sh_tag[i][st][wy] == tg)
                            sh_val[i][st][wy] <= 1'b0;
                end
                if (l2_rsp_out_valid[i] && l2_rsp_out_ready[i]
                    && (l2_rsp_out_data_coh_msg[i] == `RSP_DATA
                        || l2_rsp_out_data_coh_msg[i] == `RSP_EDATA)) begin
                    int e0;
                    e0 = errors;
                    chk_line($sformatf("l2%0d RSP_DATA", i),
                             l2_rsp_out_data_addr[i], l2_rsp_out_data_line[i]);
                    if (errors != e0) begin
                        $display("               l2%0d fsm 0x%02x reqs_i %0d way %0d way_hit %0d fwd_in 0x%07x msg %0d",
                                 i, dbg_l2_fsm[i], dbg_reqs_i[i], dbg_way[i], dbg_way_hit[i],
                                 l2_fwd_in_data_addr[i], l2_fwd_in_data_coh_msg[i]);
                        for (int k = 0; k < `N_REQS; k++)
                            $display("               reqs[%0d] state %0d msg %0d set %0d way %0d tag 0x%05x",
                                     k, dbg_rq_state[i][k], dbg_rq_msg[i][k], dbg_rq_set[i][k],
                                     dbg_rq_way[i][k], dbg_rq_tag[i][k]);
                    end
                end
            end
        end
    endgenerate

    always @(negedge clk) if (rst) begin
        if (llc_rsp_out_valid && llc_rsp_out_ready
            && (llc_rsp_out_data_coh_msg == `RSP_DATA
                || llc_rsp_out_data_coh_msg == `RSP_EDATA))
            chk_line("llc RSP_DATA", llc_rsp_out_data_addr, llc_rsp_out_data_line);
    end

    // ------------------------------------------------------------------
    // CAS monitor. The LLC serializes atomics, so requests and replies pair up
    // in order and the word a reply carries is exactly what the next atomic on
    // that word will find. That is what makes the lock lines checkable even
    // though several accelerators write them.
    // ------------------------------------------------------------------

    typedef struct {
        line_addr_t  addr;
        logic [63:0] cmp;
        logic [63:0] swp;
        int          woff;
        int          id;
    } cas_rec_t;

    cas_rec_t cas_q [$];

    function automatic bit sc_decode(line_addr_t la, output int t, output int s);
        longint d;
        d = longint'(la) - longint'(sc_line_addr(0, 0));
        if (d < 0) return 1'b0;
        t = d / `LLC_SETS;
        s = d % `LLC_SETS;
        return (t < SC_TAGS) && (s < SC_SETS);
    endfunction

    task automatic cas_reply(line_addr_t la, int id, logic [63:0] got);
        cas_rec_t r;
        int t, s, w;
        if (cas_q.size() == 0) begin
            note_error($sformatf("atomic reply for 0x%07x with no atomic outstanding", la));
            return;
        end
        r = cas_q.pop_front();
        if (r.addr !== la || r.id != id) begin
            note_error($sformatf(
                "atomic reply 0x%07x id %0d does not match the outstanding request 0x%07x id %0d",
                la, id, r.addr, r.id));
            return;
        end
        if (!sc_decode(la, t, s)) return;
        w = r.woff / (`BITS_PER_WORD / `DMA_BITS_PER_WORD);
        if (got !== sc_gold[t][s][`BITS_PER_WORD*w +: `BITS_PER_WORD]) begin
            note_error($sformatf(
                "acc%0d cas on 0x%07x (t %0d s %0d word %0d) returned %016x, expected %016x",
                id, la, t, s, w, got, sc_gold[t][s][`BITS_PER_WORD*w +: `BITS_PER_WORD]));
            return;
        end
        if (got === r.cmp) begin
            sc_gold[t][s][`BITS_PER_WORD*w +: `BITS_PER_WORD] = r.swp;
            if (s == SC_S_LOCK && w == t % `WORDS_PER_LINE) begin
                if (r.swp != 0) begin
                    if (sc_lock_own[t] >= 0)
                        note_error($sformatf("lock %0d taken by acc%0d while acc%0d holds it",
                                             t, id, sc_lock_own[t]));
                    sc_lock_own[t] = id;
                    n_cas_lock_acq++;
                end else begin
                    if (sc_lock_own[t] != id)
                        note_error($sformatf("lock %0d released by acc%0d, held by %0d",
                                             t, id, sc_lock_own[t]));
                    sc_lock_own[t] = -1;
                    n_cas_lock_rel++;
                end
            end
        end else if (s == SC_S_LOCK && w == t % `WORDS_PER_LINE && r.swp != 0) begin
            n_cas_lock_busy++;
        end
    endtask

    // DMA_REQ_TO_GET is where the core takes a fresh DMA request; the port has a
    // skid buffer in front of it, so the port handshake is the wrong sample point.
    logic [4:0] cas_pst;

    always @(posedge clk) if (rst) begin
        cas_pst <= u_llc.llc_core_u.process_request_u.state;
        if (u_llc.llc_core_u.process_request_u.state == 5'b10001 && cas_pst != 5'b10001
            && u_llc.llc_core_u.llc_dma_req_in.atomic) begin
            cas_rec_t r;
            r.addr = u_llc.llc_core_u.llc_dma_req_in.addr;
            r.cmp  = u_llc.llc_core_u.llc_dma_req_in.line[`BITS_PER_WORD-1:0];
            r.swp  = u_llc.llc_core_u.llc_dma_req_in.line[2*`BITS_PER_WORD-1 -: `BITS_PER_WORD];
            r.woff = u_llc.llc_core_u.llc_dma_req_in.word_offset;
            r.id   = u_llc.llc_core_u.llc_dma_req_in.req_id;
            cas_q.push_back(r);
        end
        // A burst reaches the LLC as one NoC packet, so nothing may be decoded
        // between its beats. If an atomic were, the decoder would resume the
        // burst with it: the atomic would land at dma_addr as plain write data.
        if (u_llc.llc_core_u.llc_dma_req_in.atomic
            && (u_llc.llc_core_u.process_request_u.state == 5'b11000
                || u_llc.llc_core_u.process_request_u.state == 5'b11010))
            note_error($sformatf(
                "atomic for 0x%07x was taken as the next beat of a pending DMA write burst",
                u_llc.llc_core_u.llc_dma_req_in.addr));
        // an atomic cannot be decoded while a recall is outstanding: it waits at
        // the port instead, which is the only reachable form of A7
        if (llc_dma_req_in_valid && llc_dma_req_in_data_atomic
            && u_llc.llc_core_u.recall_pending)
            n_cas_rp_wait++;
        if (llc_dma_rsp_out_valid && llc_dma_rsp_out_ready && llc_dma_rsp_out_data_atomic)
            cas_reply(llc_dma_rsp_out_data_addr, int'(llc_dma_rsp_out_data_req_id),
                      llc_dma_rsp_out_data_line[`BITS_PER_WORD-1:0]);
    end

    // ------------------------------------------------------------------
    // FSM state coverage
    // ------------------------------------------------------------------

    localparam int N_LLC_ST = 31;
    localparam int N_L2_ST  = 28;

    string llc_st_name [N_LLC_ST] = '{
        "IDLE", "PROCESS_FLUSH_RESUME", "PROCESS_RST", "PROCESS_RSP",
        "REQ_RECALL_EM", "REQ_RECALL_SSD", "EVICT",
        "REQ_GET_S_M_IV_MEM_REQ", "REQ_GET_S_M_IV_MEM_RSP", "REQ_GET_S_M_IV_SEND_RSP",
        "REQ_GETS_S", "REQ_GET_S_M_EM", "REQ_GET_S_M_SD",
        "REQ_GETM_S_FWD", "REQ_GETM_S_RSP", "REQ_PUTS", "REQ_PUTM",
        "DMA_REQ_TO_GET", "DMA_RECALL_EM", "DMA_RECALL_SSD", "DMA_EVICT",
        "DMA_READ_RESUME_MEM_REQ", "DMA_READ_RESUME_MEM_RSP", "DMA_READ_RESUME_DMA_RSP",
        "DMA_WRITE_RESUME_MEM_REQ", "DMA_WRITE_RESUME_MEM_RSP", "DMA_WRITE_RESUME_WRITE",
        "DMA_ATOMIC_MEM_REQ", "DMA_ATOMIC_MEM_RSP", "DMA_ATOMIC_REQ", "DMA_ATOMIC_RSP"};

    string l2_st_name [N_L2_ST] = '{
        "RESET", "DECODE", "RSP_LOOKUP", "RSP_E_DATA_ISD", "RSP_DATA_XMAD",
        "RSP_DATA_XMADW", "RSP_INVACK", "RSP_PUTACK",
        "FWD_REQS_LOOKUP", "FWD_TAG_LOOKUP", "FWD_STALL", "FWD_HIT", "FWD_HIT_2",
        "FWD_NO_HIT", "FWD_NO_HIT_2",
        "ONGOING_FLUSH_LOOKUP", "ONGOING_FLUSH_PROCESS",
        "CPU_REQ_REQS_LOOKUP", "CPU_REQ_ATOMIC_OVERRIDE",
        "CPU_REQ_ATOMIC_CONTINUE_READ", "CPU_REQ_ATOMIC_CONTINUE_WRITE",
        "CPU_REQ_SET_CONFLICT", "CPU_REQ_TAG_LOOKUP",
        "CPU_REQ_READ_READ_ATOMIC_EM", "CPU_REQ_READ_ATOMIC_WRITE_S",
        "CPU_REQ_WRITE_EM", "CPU_REQ_EMPTY_WAY", "CPU_REQ_EVICT"};

    // Per-line trace: +watch=<line address in hex> logs every message and array
    // write that touches one line, which is what a coherence bug needs to debug.
    task automatic wlog(string s);
        $display("W c%0d %s", cycles, s);
    endtask

    generate
        for (genvar i = 0; i < N_CPU; i++) begin : g_watch
            always @(negedge clk) if (rst && cfg_watch != 0) begin
                if (cpu_req_xfer[i] && (l2_cpu_req_data_addr[i] >> `OFFSET_BITS) == cfg_watch)
                    wlog($sformatf("l2%0d cpu_req msg %0d hprot %0d addr 0x%08x",
                                   i, l2_cpu_req_data_cpu_msg[i], l2_cpu_req_data_hprot[i][0],
                                   l2_cpu_req_data_addr[i]));
                if (l2_req_out_valid[i] && l2_req_out_ready[i]
                    && l2_req_out_data_addr[i] == cfg_watch)
                    wlog($sformatf("l2%0d req_out msg %0d", i, l2_req_out_data_coh_msg[i]));
                if (l2_rsp_out_valid[i] && l2_rsp_out_ready[i]
                    && l2_rsp_out_data_addr[i] == cfg_watch)
                    wlog($sformatf("l2%0d rsp_out msg %0d to_req %0d line %032x",
                                   i, l2_rsp_out_data_coh_msg[i], l2_rsp_out_data_to_req[i][0],
                                   l2_rsp_out_data_line[i]));
                if (l2_fwd_in_valid[i] && l2_fwd_in_ready[i]
                    && l2_fwd_in_data_addr[i] == cfg_watch)
                    wlog($sformatf("l2%0d fwd_in msg %0d req_id %0d",
                                   i, l2_fwd_in_data_coh_msg[i], l2_fwd_in_data_req_id[i]));
                if (l2_rsp_in_valid[i] && l2_rsp_in_ready[i]
                    && l2_rsp_in_data_addr[i] == cfg_watch)
                    wlog($sformatf("l2%0d rsp_in msg %0d", i, l2_rsp_in_data_coh_msg[i]));
                if ((dbg_wr_put[i] || dbg_wr_line[i] || dbg_wr_state[i])
                    && dbg_set_in[i] == (cfg_watch % `L2_SETS))
                    wlog($sformatf("l2%0d fsm %s set %0d way %0d put %b wl %b ws %b tag 0x%05x state %0d line %032x",
                                   i, l2_st_name[dbg_l2_fsm[i]], dbg_set_in[i], dbg_way[i],
                                   dbg_wr_put[i], dbg_wr_line[i], dbg_wr_state[i],
                                   dbg_wr_tag[i], dbg_wr_dstate[i], dbg_wr_dline[i]));
            end
        end
    endgenerate

    always @(negedge clk) if (rst && cfg_watch != 0) begin
        if (llc_req_in_valid && llc_req_in_ready && llc_req_in_data_addr == cfg_watch)
            wlog($sformatf("llc req_in msg %0d req_id %0d line %032x",
                           llc_req_in_data_coh_msg, llc_req_in_data_req_id, llc_req_in_data_line));
        if (llc_rsp_in_valid && llc_rsp_in_ready && llc_rsp_in_data_addr == cfg_watch)
            wlog($sformatf("llc rsp_in msg %0d req_id %0d line %032x",
                           llc_rsp_in_data_coh_msg, llc_rsp_in_data_req_id, llc_rsp_in_data_line));
        if (llc_fwd_out_valid && llc_fwd_out_ready && llc_fwd_out_data_addr == cfg_watch)
            wlog($sformatf("llc fwd_out msg %0d req_id %0d dest %0d",
                           llc_fwd_out_data_coh_msg, llc_fwd_out_data_req_id,
                           llc_fwd_out_data_dest_id));
        if (llc_rsp_out_valid && llc_rsp_out_ready && llc_rsp_out_data_addr == cfg_watch)
            wlog($sformatf("llc rsp_out msg %0d dest %0d line %032x",
                           llc_rsp_out_data_coh_msg, llc_rsp_out_data_dest_id,
                           llc_rsp_out_data_line));
        if (llc_dma_req_in_valid && llc_dma_req_in_ready && llc_dma_req_in_data_addr == cfg_watch)
            wlog($sformatf("llc dma_req_in msg %0d req_id %0d woff %0d vw %0d hprot %0d line %032x",
                           llc_dma_req_in_data_coh_msg, llc_dma_req_in_data_req_id,
                           llc_dma_req_in_data_word_offset, llc_dma_req_in_data_valid_words,
                           llc_dma_req_in_data_hprot[0], llc_dma_req_in_data_line));
        if (llc_dma_rsp_out_valid && llc_dma_rsp_out_ready && llc_dma_rsp_out_data_addr == cfg_watch)
            wlog($sformatf("llc dma_rsp_out req_id %0d woff %0d line %032x",
                           llc_dma_rsp_out_data_req_id, llc_dma_rsp_out_data_word_offset,
                           llc_dma_rsp_out_data_line));
        if (mem_req_xfer && mem_req_addr == cfg_watch)
            wlog($sformatf("mem_req %s line %032x", mem_req_wr ? "wr" : "rd", mem_req_line));
        if (u_llc.llc_core_u.set == (cfg_watch % `LLC_SETS)
            && u_llc.llc_core_u.process_request_u.state != 0)
            wlog($sformatf("llc %s set %0d way %0d evict %b tag 0x%05x st %0d dirty %b own %0d sh 0x%02x addr_ev 0x%07x",
                           llc_st_name[u_llc.llc_core_u.process_request_u.state],
                           u_llc.llc_core_u.set, u_llc.llc_core_u.way,
                           u_llc.llc_core_u.evict,
                           u_llc.llc_core_u.tags_buf[u_llc.llc_core_u.way],
                           u_llc.llc_core_u.states_buf[u_llc.llc_core_u.way],
                           u_llc.llc_core_u.dirty_bits_buf[u_llc.llc_core_u.way],
                           u_llc.llc_core_u.owners_buf[u_llc.llc_core_u.way],
                           u_llc.llc_core_u.sharers_buf[u_llc.llc_core_u.way],
                           u_llc.llc_core_u.addr_evict));
    end


    longint     llc_st_cnt [N_LLC_ST];
    longint     l2_st_cnt  [N_L2_ST];
    logic [4:0] llc_st_prev;
    logic [4:0] l2_st_prev [N_CPU];
    // set while one atomic owns the LLC, so the path it took can be attributed
    // to it: the decoder admits nothing else between DMA_REQ_TO_GET and the reply
    logic       cas_busy;

    always @(posedge clk) begin
        if (!rst) begin
            llc_st_prev <= 5'h1f;
            cas_busy    <= 1'b0;
            for (int k = 0; k < N_LLC_ST; k++) llc_st_cnt[k] = 0;
            for (int k = 0; k < N_L2_ST;  k++) l2_st_cnt[k]  = 0;
            for (int i = 0; i < N_CPU; i++) l2_st_prev[i] <= 5'h1f;
        end else begin
            if (u_llc.llc_core_u.process_request_u.state == 5'b10001
                && u_llc.llc_core_u.llc_dma_req_in.atomic)
                cas_busy <= 1'b1;
            else if (u_llc.llc_core_u.process_request_u.state == 5'b11110)
                cas_busy <= 1'b0;
            if (u_llc.llc_core_u.process_request_u.state !== llc_st_prev) begin
                if (u_llc.llc_core_u.process_request_u.state < N_LLC_ST)
                    llc_st_cnt[u_llc.llc_core_u.process_request_u.state]++;
                if (cas_busy) case (u_llc.llc_core_u.process_request_u.state)
                    5'b10010 : n_cas_recall_em++;
                    5'b10011 : n_cas_recall_ssd++;
                    5'b10100 : n_cas_evict++;
                    5'b11011 : n_cas_mem++;
                    default  : ;
                endcase
                llc_st_prev <= u_llc.llc_core_u.process_request_u.state;
            end
            // the victim this atomic pushed out of its set
            // the port has an output skid buffer, so this has to be the core's own
            // handshake to line up with the state that issued it
            if (cas_busy && u_llc.llc_core_u.process_request_u.state == 5'b10100
                && u_llc.llc_core_u.llc_mem_req_valid_int
                && u_llc.llc_core_u.llc_mem_req_ready_int
                && u_llc.llc_core_u.llc_mem_req_o.hwrite == `LLC_WRITE) begin
                int t, s;
                n_cas_wb++;
                if (!sc_fill_busy && sc_decode(u_llc.llc_core_u.llc_mem_req_o.addr, t, s)
                    && u_llc.llc_core_u.llc_mem_req_o.line !== sc_gold[t][s])
                    note_error($sformatf(
                        "the victim an atomic evicted, 0x%07x (t %0d s %0d), went to memory with the wrong data\n               written back = %032x\n               expected     = %032x",
                        u_llc.llc_core_u.llc_mem_req_o.addr, t, s,
                        u_llc.llc_core_u.llc_mem_req_o.line, sc_gold[t][s]));
            end
            for (int i = 0; i < N_CPU; i++) begin
                if (dbg_l2_fsm[i] !== l2_st_prev[i]) begin
                    if (dbg_l2_fsm[i] < N_L2_ST) l2_st_cnt[dbg_l2_fsm[i]]++;
                    l2_st_prev[i] <= dbg_l2_fsm[i];
                end
            end
        end
    end

    task automatic report_coverage();
        string gaps;
        $display("");
        $display("  LLC process FSM state visits");
        for (int k = 0; k < N_LLC_ST; k++)
            $display("    %-26s %0d", llc_st_name[k], llc_st_cnt[k]);
        $display("  L2 FSM state visits (all %0d L2s)", N_CPU);
        for (int k = 0; k < N_L2_ST; k++)
            $display("    %-30s %0d", l2_st_name[k], l2_st_cnt[k]);
        gaps = "";
        for (int k = 1; k < N_LLC_ST; k++)
            if (llc_st_cnt[k] == 0) gaps = {gaps, " ", llc_st_name[k]};
        for (int k = 2; k < N_L2_ST; k++)
            if (l2_st_cnt[k] == 0) gaps = {gaps, " ", l2_st_name[k]};
        $display("");
        if (gaps == "") $display("  every L2 and LLC state was visited");
        else            $display("  states never visited:%s", gaps);
    endtask

    // ------------------------------------------------------------------
    // Optional traffic trace (+trace_dma=1)
    // ------------------------------------------------------------------

    int cfg_trace_dma = 0;
    int cfg_coverage  = 1;
    int cfg_cov_floor = 0;

    always @(negedge clk) if (rst && cfg_trace_dma) begin
        if (llc_dma_req_in_valid && llc_dma_req_in_ready)
            $display("  [%0d] DMA REQ  msg %0d hprot %b addr 0x%07x woff %0d vw %0d id %0d",
                     cycles, llc_dma_req_in_data_coh_msg, llc_dma_req_in_data_hprot[0],
                     llc_dma_req_in_data_addr, llc_dma_req_in_data_word_offset,
                     llc_dma_req_in_data_valid_words, llc_dma_req_in_data_req_id);
        if (llc_dma_rsp_out_valid && llc_dma_rsp_out_ready)
            $display("  [%0d] DMA RSP  msg %0d addr 0x%07x woff %0d invack 0x%01x id %0d  (pstate 0x%02x rdpend %b)",
                     cycles, llc_dma_rsp_out_data_coh_msg, llc_dma_rsp_out_data_addr,
                     llc_dma_rsp_out_data_word_offset, llc_dma_rsp_out_data_invack_cnt,
                     llc_dma_rsp_out_data_req_id,
                     u_llc.llc_core_u.process_request_u.state,
                     u_llc.llc_core_u.dma_read_pending);
        if (drsp_ov && drsp_or)
            $display("  [%0d]   link->acc  addr 0x%07x woff %0d invack 0x%01x",
                     cycles, drsp_q.addr, drsp_q.word_offset, drsp_q.invack_cnt);
    end

    // ------------------------------------------------------------------
    // Protocol checkers
    // ------------------------------------------------------------------

    always @(negedge clk) if (rst) begin
        if (llc_fwd_out_valid && llc_fwd_out_data_dest_id >= N_CPU)
            note_error($sformatf("llc_fwd_out dest_id %0d >= N_CPU (%0d), msg %0d addr 0x%07x",
                                 llc_fwd_out_data_dest_id, N_CPU, llc_fwd_out_data_coh_msg,
                                 llc_fwd_out_data_addr));
        if (llc_rsp_out_valid && llc_rsp_out_data_req_id >= N_CPU)
            note_error($sformatf("llc_rsp_out req_id %0d >= N_CPU (%0d), msg %0d addr 0x%07x",
                                 llc_rsp_out_data_req_id, N_CPU, llc_rsp_out_data_coh_msg,
                                 llc_rsp_out_data_addr));
        if (llc_dma_rsp_out_valid && llc_dma_rsp_out_data_req_id >= N_ACC)
            note_error($sformatf("llc_dma_rsp_out req_id %0d >= N_ACC (%0d)",
                                 llc_dma_rsp_out_data_req_id, N_ACC));
        if (llc_rsp_out_valid && llc_rsp_out_data_invack_cnt > N_CPU)
            note_error($sformatf("llc_rsp_out invack_cnt %0d > N_CPU (%0d) addr 0x%07x",
                                 llc_rsp_out_data_invack_cnt, N_CPU, llc_rsp_out_data_addr));
        if (llc_fwd_out_valid && llc_fwd_out_ready) begin
            n_fwd++;
            case (llc_fwd_out_data_coh_msg)
                `FWD_GETS     : n_fwd_gets++;
                `FWD_GETM     : n_fwd_getm++;
                `FWD_INV      : n_fwd_inv++;
                `FWD_GETM_LLC,
                `FWD_INV_LLC  : n_recall++;
                default       : ;
            endcase
        end
        if (llc_rsp_out_valid && llc_rsp_out_ready) begin
            case (llc_rsp_out_data_coh_msg)
                `RSP_DATA   : n_rsp_data++;
                `RSP_EDATA  : n_rsp_edata++;
                `RSP_PUTACK : n_putack++;
                default     : ;
            endcase
            if (llc_rsp_out_data_invack_cnt > 0) n_rsp_with_inv++;
        end
        if (llc_req_in_valid && llc_req_in_ready) begin
            case (llc_req_in_data_coh_msg)
                `REQ_GETS : n_req_gets++;
                `REQ_GETM : n_req_getm++;
                `REQ_PUTS : n_req_puts++;
                `REQ_PUTM : n_req_putm++;
                default   : ;
            endcase
        end
    end

    int rq_bad [N_CPU];
    generate
        for (genvar i = 0; i < N_CPU; i++) begin : g_chk
            always @(negedge clk) if (rst) begin
                if (l2_rsp_out_valid[i] && l2_rsp_out_data_to_req[i][0] &&
                    l2_rsp_out_data_req_id[i] >= N_CPU)
                    note_error($sformatf("l2%0d rsp_out to_req with req_id %0d >= N_CPU (%0d)",
                                         i, l2_rsp_out_data_req_id[i], N_CPU));

                // reqs_cnt must equal the number of free entries; debounced,
                // since the two update on different cycles mid-operation
                begin
                    int free_cnt;
                    free_cnt = 0;
                    for (int k = 0; k < `N_REQS; k++)
                        if (dbg_rq_state[i][k] == `INVALID) free_cnt++;
                    if (dbg_l2_fsm[i] == 5'b00001 && free_cnt != int'(dbg_reqs_cnt[i])) begin
                        rq_bad[i] <= rq_bad[i] + 1;
                        if (rq_bad[i] == 32)
                            note_error($sformatf(
                                "l2%0d reqs_cnt %0d but %0d of %0d entries are free: the counter leaked",
                                i, dbg_reqs_cnt[i], free_cnt, `N_REQS));
                    end else if (dbg_l2_fsm[i] == 5'b00001) begin
                        rq_bad[i] <= 0;
                    end
                end

                // a forward for a line this L2 no longer holds: FWD_NO_HIT answers
                // from lines_buf[way_hit], which is another line's data
                if (dbg_l2_fsm[i] == 5'b01101 && !dbg_tag_hit[i]) begin
                    n_fwd_no_line++;
                    if (n_fwd_no_line == 1)
                        $display("  NOTE: l2%0d was forwarded line 0x%07x, which it does not hold (cycle %0d)",
                                 i, l2_fwd_in_data_addr[i], cycles);
                end

                // CPU_REQ_EVICT has no default for an INVALID victim: it would
                // emit REQ_GETS with an INVALID next state
                if (dbg_l2_fsm[i] == 5'b11011 && dbg_evict_state[i] == `INVALID)
                    note_error($sformatf(
                        "l2%0d entered CPU_REQ_EVICT with victim way %0d in state INVALID",
                        i, dbg_evict_way[i]));

                // a new request must never be allocated with no free slot
                if (dbg_fill_reqs[i] && dbg_reqs_cnt[i] == 0)
                    note_error($sformatf(
                        "l2%0d allocated a reqs entry with reqs_cnt 0: cpu_msg %0d hprot %0d addr 0x%08x ongoing_atomic %0d set_conflict %0d",
                        i, dbg_cur_msg[i], dbg_cur_hprot[i], dbg_cur_addr[i],
                        dbg_ongoing_atomic[i], dbg_set_conflict[i]));

                // two outstanding requests must never share a way of a set
                if (dbg_fill_reqs[i] && dbg_ongoing_atomic[i] &&
                    dbg_reqs_i[i] != dbg_at_i[i] &&
                    dbg_at_state[i] != `INVALID &&
                    dbg_set_alloc[i] == dbg_at_set[i] &&
                    dbg_way_alloc[i] == dbg_at_way[i])
                    note_error($sformatf(
                        "l2%0d allocated set %0d way %0d for reqs[%0d] while the outstanding atomic in reqs[%0d] (state %0d) already owns it",
                        i, dbg_set_alloc[i], dbg_way_alloc[i], dbg_reqs_i[i],
                        dbg_at_i[i], dbg_at_state[i]));
            end
        end
    endgenerate

    // payload must hold still while valid is high and ready low
    `define STABLE(nm, v, r, d)                                                     \
        logic [$bits(d)-1:0] nm``_p; logic nm``_v;                                   \
        always @(posedge clk) begin                                                  \
            if (!rst) nm``_v <= 1'b0;                                                \
            else begin                                                               \
                if (nm``_v && !(v)) note_error(`"nm dropped valid before ready`");    \
                if (nm``_v && (d) !== nm``_p) note_error(`"nm changed payload while stalled`"); \
                nm``_v <= (v) && !(r);                                                \
                nm``_p <= (d);                                                        \
            end                                                                       \
        end

    generate
        for (genvar i = 0; i < N_CPU; i++) begin : g_stable
            `STABLE(chk_l2_req, l2_req_out_valid[i], l2_req_out_ready[i],
                    {l2_req_out_data_coh_msg[i], l2_req_out_data_addr[i],
                     l2_req_out_data_line[i]})
            `STABLE(chk_l2_rsp, l2_rsp_out_valid[i], l2_rsp_out_ready[i],
                    {l2_rsp_out_data_coh_msg[i], l2_rsp_out_data_addr[i],
                     l2_rsp_out_data_line[i], l2_rsp_out_data_req_id[i],
                     l2_rsp_out_data_to_req[i]})
            `STABLE(chk_l2_rd,  l2_rd_rsp_valid[i], l2_rd_rsp_ready[i],
                    l2_rd_rsp_data_line[i])
        end
    endgenerate

    `STABLE(chk_llc_fwd,  llc_fwd_out_valid, llc_fwd_out_ready,
            {llc_fwd_out_data_coh_msg, llc_fwd_out_data_addr,
             llc_fwd_out_data_req_id, llc_fwd_out_data_dest_id})
    `STABLE(chk_llc_rsp,  llc_rsp_out_valid, llc_rsp_out_ready,
            {llc_rsp_out_data_coh_msg, llc_rsp_out_data_addr, llc_rsp_out_data_line,
             llc_rsp_out_data_invack_cnt, llc_rsp_out_data_req_id})
    `STABLE(chk_llc_drsp, llc_dma_rsp_out_valid, llc_dma_rsp_out_ready,
            {llc_dma_rsp_out_data_coh_msg, llc_dma_rsp_out_data_addr,
             llc_dma_rsp_out_data_line, llc_dma_rsp_out_data_invack_cnt,
             llc_dma_rsp_out_data_req_id, llc_dma_rsp_out_data_word_offset})
    `STABLE(chk_llc_mreq, llc_mem_req_valid, llc_mem_req_ready,
            {llc_mem_req_data_hwrite, llc_mem_req_data_addr, llc_mem_req_data_line})

    // Software flushes the LLC while the rest of the system keeps running, so the
    // flush walk has to interleave with coherence and DMA traffic.
    logic [31:0] frs;
    initial begin
        frs = (cfg_seed ^ 32'h5a5a_0001) | 32'h1;
        wait (tb_ready === 1'b1);
        forever begin
            repeat (2000) @(negedge clk);
            if (draining) break;
            frs = xs32(frs);
            if ((frs % 100) < cfg_llc_flush) begin
                llc_cmd.get(1);
                llc_rst_tb_data  = 1'b1;
                llc_rst_tb_valid = 1'b1;
                forever begin
                    @(negedge clk);
                    if (llc_rst_xfer) break;
                end
                llc_rst_tb_valid = 1'b0;
                forever begin
                    @(negedge clk);
                    if (llc_rst_tb_done_valid) break;
                end
                llc_cmd.put(1);
                n_llc_flush++;
            end
        end
    end

    // ------------------------------------------------------------------
    // Watchdog
    // ------------------------------------------------------------------

    localparam longint STUCK_CYCLES = 500_000;

    initial begin
        forever begin
            repeat (10000) @(posedge clk);
            if (rst && !draining) begin
                longint worst;
                int     who;
                worst = last_progress;
                who   = -1;
                // a single wedged agent must not hide behind the others' progress
                for (int i = 0; i < N_CPU; i++)
                    if (cpu_done[i] < worst) begin
                        worst = cpu_done[i]; who = i;
                    end
                for (int m = 0; m < N_ACC; m++)
                    if (acc_done[m] < worst) begin
                        worst = acc_done[m]; who = 100 + m;
                    end
                if ((cycles - worst) > STUCK_CYCLES) begin
                    $display("");
                    if (who < 0)
                        $display("[ERROR] no agent completed an operation for %0d cycles: deadlock",
                                 cycles - worst);
                    else if (who < 100)
                        $display("[ERROR] cpu%0d made no progress for %0d cycles: deadlock",
                                 who, cycles - worst);
                    else
                        $display("[ERROR] acc%0d made no progress for %0d cycles: deadlock",
                                 who - 100, cycles - worst);
                    dump_state();
                    errors++;
                    report_and_finish();
                end
            end
        end
    end

    task automatic dump_state();
        $display("  cycle %0d, seed %0d, ops %0d", cycles, cfg_seed, ops_done);
        for (int i = 0; i < N_CPU; i++) begin
            $display("  l2[%0d] cpu_req v/r %b/%b  rd_rsp v/r %b/%b  req_out v/r %b/%b  fwd_in v/r %b/%b  rsp_in v/r %b/%b  bresp v %b  inval v/r %b/%b",
                     i, l2_cpu_req_valid[i], l2_cpu_req_ready[i],
                     l2_rd_rsp_valid[i], l2_rd_rsp_ready[i],
                     l2_req_out_valid[i], l2_req_out_ready[i],
                     l2_fwd_in_valid[i], l2_fwd_in_ready[i],
                     l2_rsp_in_valid[i], l2_rsp_in_ready[i],
                     l2_bresp_valid[i], l2_inval_valid[i], l2_inval_ready[i]);
            $display("         agent \"%s\" last active cycle %0d; reqs_cnt %0d fsm 0x%02x fwd_stall %b evict_stall %b set_conflict %b ongoing_atomic %b",
                     cpu_op[i], cpu_alive[i],
                     dbg_reqs_cnt[i], dbg_l2_fsm[i], dbg_fwd_stall[i],
                     dbg_evict_stall[i], dbg_set_conflict[i], dbg_ongoing_atomic[i]);
            if (dbg_ongoing_flush[i])
                $display("         flush walk: set %0d of %0d, way %0d, is_flush_all %b",
                         dbg_flush_set[i], `L2_SETS, dbg_flush_way[i], dbg_is_flush_all[i]);
            if (dbg_fwd_stall[i])
                $display("         stalled fwd: msg %0d addr 0x%07x from l2%0d; port has msg %0d addr 0x%07x v %b",
                         dbg_fwd_st_msg[i], dbg_fwd_st_addr[i], dbg_fwd_st_src[i],
                         l2_fwd_in_data_coh_msg[i], l2_fwd_in_data_addr[i], l2_fwd_in_valid[i]);
            for (int k = 0; k < `N_REQS; k++)
                if (dbg_rq_state[i][k] != `INVALID)
                    $display("         reqs[%0d] state %0d cpu_msg %0d set %0d way %0d tag 0x%05x invack %0d",
                             k, dbg_rq_state[i][k], dbg_rq_msg[i][k], dbg_rq_set[i][k],
                             dbg_rq_way[i][k], dbg_rq_tag[i][k], dbg_rq_iack[i][k]);
        end
        for (int m = 0; m < N_ACC; m++)
            $display("  acc[%0d] agent \"%s\" last active cycle %0d; dreq v/r %b/%b  drsp v/r %b/%b",
                     m, acc_op[m], acc_alive[m], dreq_a_v[m], dreq_a_r[m],
                     drsp_a_v[m], drsp_a_r[m]);
        $display("  llc phase %0d  req_stall %b  req_in_stalled_valid %b  recall_pending %b  recall_valid %b  req_pending %b  dma_rd_pend %b  dma_wr_pend %b  rst_stall %b  flush_stall %b",
                 u_llc.llc_core_u.state,
                 u_llc.llc_core_u.req_stall,
                 u_llc.llc_core_u.req_in_stalled_valid,
                 u_llc.llc_core_u.recall_pending,
                 u_llc.llc_core_u.recall_valid,
                 u_llc.llc_core_u.req_pending,
                 u_llc.llc_core_u.dma_read_pending,
                 u_llc.llc_core_u.dma_write_pending,
                 u_llc.llc_core_u.rst_stall,
                 u_llc.llc_core_u.flush_stall);
        $display("  llc process fsm 0x%02x  stalled set/tag %0d/0x%05x  recall_evict_addr 0x%07x  dma_addr 0x%08x",
                 u_llc.llc_core_u.process_request_u.state,
                 u_llc.llc_core_u.req_in_stalled_set,
                 u_llc.llc_core_u.req_in_stalled_tag,
                 u_llc.llc_core_u.recall_evict_addr,
                 u_llc.llc_core_u.dma_addr);
        $display("  llc set %0d  way %0d  way_next %0d  evict %b  evict_next %b  evict_way_buf %0d  addr_evict 0x%07x",
                 u_llc.llc_core_u.set, u_llc.llc_core_u.way, u_llc.llc_core_u.way_next,
                 u_llc.llc_core_u.evict, u_llc.llc_core_u.evict_next,
                 u_llc.llc_core_u.evict_way_buf, u_llc.llc_core_u.addr_evict);
        $display("  llc req_in: coh_msg %0d hprot %b addr 0x%07x req_id %0d",
                 u_llc.llc_core_u.llc_req_in.coh_msg, u_llc.llc_core_u.llc_req_in.hprot,
                 u_llc.llc_core_u.llc_req_in.addr, u_llc.llc_core_u.llc_req_in.req_id);
        for (int w = 0; w < `LLC_WAYS; w++)
            $display("    way %2d: state %0d dirty %b tag 0x%05x hprot %b owner %0d sharers 0x%04x",
                     w, u_llc.llc_core_u.states_buf[w], u_llc.llc_core_u.dirty_bits_buf[w],
                     u_llc.llc_core_u.tags_buf[w], u_llc.llc_core_u.hprots_buf[w],
                     u_llc.llc_core_u.owners_buf[w], u_llc.llc_core_u.sharers_buf[w]);
        for (int i = 0; i < N_CPU; i++)
            $display("  link occupancy: l2[%0d] req %0d rsp %0d",
                     i, dbg_req_link_cnt[i], dbg_rso_link_cnt[i]);
        for (int i = 0; i < N_CPU; i++)
            $display("  link occupancy: to l2[%0d] llc_rsp %0d fwd %0d",
                     i, dbg_lro_cnt[i], dbg_fwd_cnt[i]);
        $display("  link occupancy: dma_req %0d dma_rsp %0d",
                 dbg_dreq_link_cnt, u_drsp_link.cnt);
        $display("  llc req_in v/r %b/%b  dma_req v/r %b/%b  rsp_in v/r %b/%b  fwd_out v/r %b/%b  rsp_out v/r %b/%b  dma_rsp v/r %b/%b  mem_req v/r %b/%b  mem_rsp v/r %b/%b",
                 llc_req_in_valid, llc_req_in_ready,
                 llc_dma_req_in_valid, llc_dma_req_in_ready,
                 llc_rsp_in_valid, llc_rsp_in_ready,
                 llc_fwd_out_valid, llc_fwd_out_ready,
                 llc_rsp_out_valid, llc_rsp_out_ready,
                 llc_dma_rsp_out_valid, llc_dma_rsp_out_ready,
                 llc_mem_req_valid, llc_mem_req_ready,
                 llc_mem_rsp_valid, llc_mem_rsp_ready);
        $display("  mem queue %0d entries, head %0d %s addr 0x%07x due at %0d (now %0d), stall %0d",
                 mq_cnt, mq_head, mq_wr[mq_head] ? "wr" : "rd", mq_addr[mq_head],
                 mq_rel[mq_head], cycles, mem_stall_cnt);
        $display("  llc dma resume: rd %b wr %b req_to_get %b",
                 u_llc.llc_core_u.is_dma_read_to_resume,
                 u_llc.llc_core_u.is_dma_write_to_resume,
                 u_llc.llc_core_u.is_dma_req_to_get);
    endtask

    // ------------------------------------------------------------------
    // Flush and final memory comparison
    // ------------------------------------------------------------------

    task automatic flush_all();
        int busy;
        $display("  draining agents...");
        draining = 1'b1;
        for (int t = 0; t < 40_000_000; t++) begin
            @(negedge clk);
            busy = 0;
            for (int i = 0; i < N_CPU; i++) if (cpu_op[i] != "idle") busy++;
            for (int m = 0; m < N_ACC; m++) if (acc_op[m] != "idle") busy++;
            if (busy == 0) break;
        end
        if (busy != 0) begin
            note_error($sformatf("%0d agents still busy after draining", busy));
            dump_state();
        end
        repeat (2000) @(negedge clk);

        $display("  flushing L2 caches...");
        for (int i = 0; i < N_CPU; i++) begin
            l2_flush_data[i]  = 1'b1;
            l2_flush_valid[i] = 1'b1;
        end
        for (int t = 0; t < 4_000_000; t++) begin
            int busy;
            @(negedge clk);
            busy = 0;
            for (int i = 0; i < N_CPU; i++) begin
                if (l2_flush_xfer[i]) l2_flush_valid[i] = 1'b0;
                if (l2_flush_valid[i]) busy++;
            end
            if (busy == 0) break;
        end
        begin
            bit done [N_CPU];
            int n_done;
            for (int i = 0; i < N_CPU; i++) done[i] = 0;
            n_done = 0;
            for (int t = 0; t < 20_000_000 && n_done < N_CPU; t++) begin
                @(negedge clk);
                n_done = 0;
                for (int i = 0; i < N_CPU; i++) begin
                    if (l2_flush_done[i]) done[i] = 1;
                    if (done[i]) n_done++;
                end
            end
            if (n_done < N_CPU) begin
                note_error($sformatf("L2 flush did not complete on %0d of %0d caches",
                                     N_CPU - n_done, N_CPU));
                dump_state();
            end
        end

        repeat (2000) @(negedge clk);

        $display("  flushing LLC...");
        llc_cmd.get(1);
        llc_rst_tb_data  = 1'b1;
        llc_rst_tb_valid = 1'b1;
        begin
            bit got;
            got = 0;
            for (int t = 0; t < 1_000_000 && !got; t++) begin
                @(negedge clk);
                if (llc_rst_xfer) got = 1;
            end
            if (!got) note_error("LLC never accepted the flush request");
        end
        llc_rst_tb_valid = 1'b0;
        begin
            int ok;
            ok = 0;
            for (int t = 0; t < 20_000_000 && !ok; t++) begin
                @(negedge clk);
                if (llc_rst_tb_done_valid) ok = 1;
            end
            if (!ok) note_error("LLC flush did not complete");
        end
        llc_cmd.put(1);

        // let the last write-backs land in memory
        for (int t = 0; t < 100000 && (mq_cnt != 0); t++) @(negedge clk);
        repeat (200) @(negedge clk);
    endtask

    task automatic check_memory();
        int bad;
        bad = 0;
        for (int idx = 0; idx < TOT_LINES; idx++) begin
            line_addr_t la;
            la = any_line_addr(idx);
            if (cl_top[idx] != 0 || mem.exists(la)) begin
                if (mem_read(la) !== gold_newest(idx)) begin
                    if (bad < 10)
                        note_error($sformatf(
                            "memory after flush: line 0x%07x (idx %0d)\n               in memory = %032x\n               golden    = %032x",
                            la, idx, mem_read(la), gold_newest(idx)));
                    bad++;
                end
            end
        end
        for (int didx = 0; didx < DMA_LINES; didx++) begin
            line_addr_t la;
            la = dma_line_addr(didx);
            if (mem.exists(la) || dma_gold[didx] !== init_line(la)) begin
                if (mem_read(la) !== dma_gold[didx]) begin
                    if (bad < 20)
                        note_error($sformatf(
                            "memory after flush: dma line 0x%07x (acc %0d, idx %0d)\n               in memory = %032x\n               golden    = %032x",
                            la, didx / ACC_LINES, didx % ACC_LINES,
                            mem_read(la), dma_gold[didx]));
                    bad++;
                end
            end
        end
        for (int t = 0; t < SC_TAGS; t++)
            for (int s = 0; s < SC_SETS; s++) begin
                line_addr_t la;
                la = sc_line_addr(t, s);
                if (mem.exists(la) || sc_gold[t][s] !== init_line(la)) begin
                    if (mem_read(la) !== sc_gold[t][s]) begin
                        if (bad < 30)
                            note_error($sformatf(
                                "memory after flush: scenario line 0x%07x (t %0d, s %0d)\n               in memory = %032x\n               golden    = %032x",
                                la, t, s, mem_read(la), sc_gold[t][s]));
                        bad++;
                    end
                end
            end
        if (bad == 0) $display("  final memory image matches golden");
        else          $display("  final memory image: %0d lines wrong", bad);
    endtask

    // ------------------------------------------------------------------
    // Run control
    // ------------------------------------------------------------------

    bit finishing = 0;

    task automatic report_and_finish();
        if (finishing) return;
        finishing = 1;
        if (cfg_coverage) report_coverage();
        $display("");
        $display("  cycles          %0d", cycles);
        $display("  cpu reads       %0d   (instr %0d)", n_cpu_rd, n_instr);
        $display("  cpu writes      %0d", n_cpu_wr);
        $display("  LR / SC ok/fail %0d / %0d / %0d", n_cpu_lr, n_cpu_sc_ok, n_cpu_sc_fail);
        // a store to a reserved line is answered only if the reservation survived
        if (n_bresp < n_cpu_sc_ok + n_cpu_sc_fail
            || n_bresp > n_cpu_sc_ok + n_cpu_sc_fail + n_wr_store)
            note_error($sformatf("%0d write responses for %0d store-conditionals and %0d stores to a reserved line",
                                 n_bresp, n_cpu_sc_ok + n_cpu_sc_fail, n_wr_store));
        $display("  dma reads       %0d   writes %0d   words %0d", n_dma_rd, n_dma_wr, n_dma_words);
        $display("  llc requests    GETS %0d  GETM %0d  PUTS %0d  PUTM %0d",
                 n_req_gets, n_req_getm, n_req_puts, n_req_putm);
        $display("  llc responses   DATA %0d  EDATA %0d  PUTACK %0d  (with invack>0: %0d)",
                 n_rsp_data, n_rsp_edata, n_putack, n_rsp_with_inv);
        $display("  forwards        %0d   GETS %0d  GETM %0d  INV %0d  llc recalls %0d",
                 n_fwd, n_fwd_gets, n_fwd_getm, n_fwd_inv, n_recall);
        $display("  L1 invalidates  %0d", n_inval);
        $display("  mid-run flushes %0d   llc flushes %0d", n_flush, n_llc_flush);
        if (n_fwd_no_line != 0)
            $display("  forwards to an L2 without the line %0d  (each one answers from another way)",
                     n_fwd_no_line);
        $display("  memory rd / wr  %0d / %0d", n_mem_rd, n_mem_wr);
        $display("  EVICT dirty non-VALID victims %0d  (write-backs dropped %0d)",
                 n_evict_dirty_nv, n_evict_dropped);
        $display("  DMA_EVICT dirty victims       %0d", n_dma_evict_dirty);
        $display("  write-backs content-checked   %0d", n_wb_checked);
        $display("  deepest stale read observed   %0d of %0d tracked images",
                 max_stale, LH_DEPTH);
        $display("  dma writes into CPU-read lines %0d", n_dma_shared);
        $display("  atomics                        %0d (%0d swapped, %0d left alone)",
                 n_dma_cas_hit + n_dma_cas_miss, n_dma_cas_hit, n_dma_cas_miss);
        $display("  cas paths      evict %0d  recall EM %0d  recall SSD %0d  memory fetch %0d",
                 n_cas_evict, n_cas_recall_em, n_cas_recall_ssd, n_cas_mem);
        $display("  cas victim write-backs %0d  (full-set scenarios that evicted %0d of %0d)",
                 n_cas_wb, n_cas_scen0_evict, n_cas_scen[0]);
        $display("  cas waiting on a pending recall (cycles) %0d", n_cas_rp_wait);
        $display("  cas locks      acquired %0d  released %0d  found held %0d",
                 n_cas_lock_acq, n_cas_lock_rel, n_cas_lock_busy);
        begin
            string s;
            s = "";
            for (int w = 0; w < `WORDS_PER_LINE; w++)
                s = {s, $sformatf(" w%0d=%0d", w, n_cas_woff[w])};
            $display("  cas word offsets              %s", s);
            s = "";
            for (int k = 0; k < 13; k++)
                if (n_cas_scen[k] != 0) s = {s, $sformatf(" s%0d=%0d", k, n_cas_scen[k])};
            $display("  directed cas scenarios        %s", (s == "") ? " none" : s);
        end
        if (n_cas_lock_acq != n_cas_lock_rel)
            note_error($sformatf("%0d lock acquisitions but %0d releases",
                                 n_cas_lock_acq, n_cas_lock_rel));
        for (int t = 0; t < N_LOCK; t++)
            if (sc_lock_own[t] >= 0)
                note_error($sformatf("lock %0d still held by acc%0d at the end of the run",
                                     t, sc_lock_own[t]));
        if (cas_q.size() != 0)
            note_error($sformatf("%0d atomic requests never got a reply", cas_q.size()));
        $display("  dma reads of CPU-written lines %0d", n_dma_inbuf);
        $display("");
        begin
            string gaps;
            gaps = "";
            if (n_req_gets  == 0) gaps = {gaps, " REQ_GETS"};
            if (n_req_getm  == 0) gaps = {gaps, " REQ_GETM"};
            if (n_req_puts  == 0) gaps = {gaps, " REQ_PUTS"};
            if (n_req_putm  == 0) gaps = {gaps, " REQ_PUTM"};
            if (n_rsp_data  == 0) gaps = {gaps, " RSP_DATA"};
            if (n_rsp_edata == 0) gaps = {gaps, " RSP_EDATA"};
            if (n_fwd_gets  == 0) gaps = {gaps, " FWD_GETS"};
            if (n_fwd_getm  == 0) gaps = {gaps, " FWD_GETM"};
            if (n_fwd_inv   == 0) gaps = {gaps, " FWD_INV"};
            if (n_recall    == 0) gaps = {gaps, " LLC_RECALL"};
            if (n_rsp_with_inv == 0) gaps = {gaps, " INVACK>0"};
            if (n_cpu_sc_fail  == 0) gaps = {gaps, " SC_FAIL"};
            if (n_dma_rd    == 0) gaps = {gaps, " DMA_READ"};
            if (n_dma_wr    == 0) gaps = {gaps, " DMA_WRITE"};
            if (cfg_pct_atomic > 0 && n_cpu_lr == 0) gaps = {gaps, " ATOMIC(requested)"};
            if (N_ACC > 0 && n_dma_rd + n_dma_wr < 20) gaps = {gaps, " DMA(too few)"};
            if (cfg_llc_flush > 0 && n_llc_flush == 0) gaps = {gaps, " LLC_FLUSH"};
            if (N_ACC > 0 && cfg_pct_cas_dir > 0) begin
                if (n_cas_evict      == 0) gaps = {gaps, " CAS_EVICT"};
                if (n_cas_wb         == 0) gaps = {gaps, " CAS_EVICT_WB"};
                if (n_cas_scen[0] > 0 && n_cas_scen0_evict == 0)
                    gaps = {gaps, " CAS_FULL_SET_EVICT"};
                if (n_cas_recall_em  == 0) gaps = {gaps, " CAS_RECALL_EM"};
                if (n_cas_mem        == 0) gaps = {gaps, " CAS_MEM"};
                if (N_CPU > 1 && n_cas_recall_ssd == 0) gaps = {gaps, " CAS_RECALL_SSD"};
                for (int w = 0; w < `WORDS_PER_LINE; w++)
                    if (n_cas_woff[w] == 0) gaps = {gaps, $sformatf(" CAS_WORD%0d", w)};
            end
            if (N_ACC > 0 && cfg_pct_cas_lock > 0 && n_cas_lock_acq == 0)
                gaps = {gaps, " CAS_LOCK"};
            if (cfg_pct_instr  > 0 && n_instr  == 0) gaps = {gaps, " INSTR(requested)"};
            if (cfg_pct_write  > 0 && n_cpu_wr == 0) gaps = {gaps, " WRITE(requested)"};
            if (cfg_pct_flush  > 0 && n_flush  == 0) gaps = {gaps, " L2_FLUSH(requested)"};
            if (cfg_pct_flush > 0 || cfg_llc_flush > 0)
                $display("  NOTE: mid-run flush is on, so this build needs the three fixes listed under \"Deprioritised\" in README.md");
            if (ops_done == 0) note_error("no operations were issued");
            if (gaps != "") $display("  never exercised:%s", gaps);
            if (cfg_cov_floor && gaps != "")
                note_error($sformatf("coverage floor: never exercised%s", gaps));
            $display("");
        end
        if (errors == 0)
            $display("PASSED: %0d operations, seed %0d", ops_done, cfg_seed);
        else
            $display("FAILED: %0d errors in %0d operations, seed %0d  (rerun with +seed=%0d)",
                     errors, ops_done, cfg_seed, cfg_seed);
        $display("");
        $finish;
    endtask

    initial begin
        llc_rst_tb_valid = 1'b0;
        llc_rst_tb_data  = 1'b0;

        void'($value$plusargs("seed=%d",       cfg_seed));
        void'($value$plusargs("max_ops=%d",    cfg_max_ops));
        void'($value$plusargs("max_cycles=%d", cfg_max_cycles));
        void'($value$plusargs("max_errors=%d", cfg_max_errors));
        void'($value$plusargs("verbose=%d",    cfg_verbose));
        void'($value$plusargs("cpu_think=%d",  cfg_cpu_think));
        void'($value$plusargs("acc_think=%d",  cfg_acc_think));
        void'($value$plusargs("pct_write=%d",  cfg_pct_write));
        void'($value$plusargs("pct_instr=%d",  cfg_pct_instr));
        void'($value$plusargs("pct_atomic=%d", cfg_pct_atomic));
        void'($value$plusargs("pct_hot=%d",    cfg_pct_hot));
        void'($value$plusargs("hot_lines=%d",  cfg_hot_lines));
        void'($value$plusargs("pct_dma_wr=%d", cfg_pct_dma_wr));
        void'($value$plusargs("pct_dma_cas=%d", cfg_pct_dma_cas));
        void'($value$plusargs("atomic_kinds=%d", cfg_atomic_kinds));
        void'($value$plusargs("pct_cas_lock=%d", cfg_pct_cas_lock));
        void'($value$plusargs("pct_cas_dir=%d", cfg_pct_cas_dir));
        void'($value$plusargs("cas_scen=%d", cfg_cas_scen));
        void'($value$plusargs("cas_burst=%d", cfg_cas_burst));
        void'($value$plusargs("stall_pct=%d",  cfg_stall_pct));
        void'($value$plusargs("mem_stall=%d",  cfg_mem_stall));
        void'($value$plusargs("mem_stall_len=%d", cfg_mem_stall_len));
        void'($value$plusargs("pct_shared=%d", cfg_pct_shared));
        void'($value$plusargs("pct_short=%d",  cfg_pct_short));
        void'($value$plusargs("pct_inbuf=%d", cfg_pct_inbuf));
        void'($value$plusargs("pct_flush=%d", cfg_pct_flush));
        void'($value$plusargs("mem_lat_min=%d", cfg_mem_lat_min));
        void'($value$plusargs("mem_lat_max=%d", cfg_mem_lat_max));
        if (cfg_mem_lat_min < 1) cfg_mem_lat_min = 1;
        if (cfg_mem_lat_max < cfg_mem_lat_min) cfg_mem_lat_max = cfg_mem_lat_min;
        void'($value$plusargs("final_flush=%d", cfg_final_flush));
        void'($value$plusargs("trace_dma=%d", cfg_trace_dma));
        void'($value$plusargs("lrsc_gap=%d", cfg_lrsc_gap));
        void'($value$plusargs("dma_words=%d", cfg_dma_words));
        void'($value$plusargs("coverage=%d", cfg_coverage));
        void'($value$plusargs("cov_floor=%d", cfg_cov_floor));
        void'($value$plusargs("pct_break=%d", cfg_pct_break));
        void'($value$plusargs("break_kind=%d", cfg_break_kind));
        void'($value$plusargs("report_every=%d", cfg_report_every));
        void'($value$plusargs("watch=%h", cfg_watch));
        void'($value$plusargs("pct_lock=%d", cfg_pct_lock));
        void'($value$plusargs("pct_abandon=%d", cfg_pct_abandon));
        void'($value$plusargs("llc_flush=%d", cfg_llc_flush));
        if (cfg_max_ops <= 0) cfg_max_ops = 64'd1_000_000_000_000;
        if (cfg_report_every < 1000) cfg_report_every = 1000;
        if (cfg_dma_words > DMA_WORDS_CAP) cfg_dma_words = DMA_WORDS_CAP;
        seed_w = cfg_seed | 32'h1;

        $display("");
        $display("esp-caches system testbench: %0d L2 + 1 LLC + %0d ACC", N_CPU, N_ACC);
        $display("  L2  %0d sets x %0d ways, LLC %0d sets x %0d ways, %0d-bit lines",
                 `L2_SETS, `L2_WAYS, `LLC_SETS, `LLC_WAYS, `BITS_PER_LINE);
        $display("  cpu footprint %0d lines over %0d sets, dma %0d lines per acc",
                 CPU_LINES, SETS_USED, ACC_LINES);
        $display("  seed %0d, max_ops %0d, max_cycles %0d", cfg_seed, cfg_max_ops, cfg_max_cycles);
        $display("");

        for (int i = 0; i < N_CPU;   i++) cpu_op[i] = "idle";
        for (int m = 0; m < N_ACC_A; m++) acc_op[m] = "idle";

        // initialize golden state
        for (int idx = 0; idx < TOT_LINES; idx++) idx_of_line[any_line_addr(idx)] = idx;
        for (int idx = 0; idx < TOT_LINES; idx++) begin
            cl_img[idx][0] = init_line(any_line_addr(idx));
            cl_top[idx]    = 0;
            cl_bot[idx]    = 0;
            for (int c = 0; c < N_CPU; c++) cl_seen[c][idx] = 0;
            for (int m = 0; m < N_ACC_A; m++) ac_seen[m][idx] = 0;
        end
        for (int didx = 0; didx < DMA_LINES; didx++)
            dma_gold[didx] = init_line(dma_line_addr(didx));
        for (int t = 0; t < SC_TAGS; t++)
            for (int s = 0; s < SC_SETS; s++) sc_gold[t][s] = init_line(sc_line_addr(t, s));
        // a lock word has to start free, in memory as well as in the model
        for (int t = 0; t < N_LOCK; t++) begin
            sc_lock_own[t] = -1;
            sc_gold[t][SC_S_LOCK][`BITS_PER_WORD * (t % `WORDS_PER_LINE) +: `BITS_PER_WORD] = '0;
            mem[sc_line_addr(t, SC_S_LOCK)] = sc_gold[t][SC_S_LOCK];
        end
        for (int c = 0; c < N_CPU; c++) sc_cmd[c] = 0;

        repeat (4) @(negedge clk);
        rst = 1'b1;

        // the LLC self-initializes its directory before it will answer anything
        repeat (`LLC_SETS * 8 + 64) @(negedge clk);

        // the boot path issues the directory-reset command (flush_resetn), which
        // invalidates every way without writing anything back
        llc_cmd.get(1);
        llc_rst_tb_data  = 1'b0;
        llc_rst_tb_valid = 1'b1;
        forever begin
            @(negedge clk);
            if (llc_rst_xfer) break;
        end
        llc_rst_tb_valid = 1'b0;
        forever begin
            @(negedge clk);
            if (llc_rst_tb_done_valid) break;
        end
        llc_cmd.put(1);
        tb_ready = 1'b1;
        last_progress = cycles;

        // run
        while (ops_done < cfg_max_ops && cycles < cfg_max_cycles) begin
            for (longint t = 0; t < cfg_report_every; t++) begin
                @(negedge clk);
                if (ops_done >= cfg_max_ops || cycles >= cfg_max_cycles) break;
            end
            if (cfg_verbose > 0)
                $display("  [%0d cycles] ops %0d  rd %0d wr %0d lr %0d  dma %0d/%0d  fwd %0d  recall %0d  errors %0d",
                         cycles, ops_done, n_cpu_rd, n_cpu_wr, n_cpu_lr,
                         n_dma_rd, n_dma_wr, n_fwd, n_recall, errors);
        end

        if (cfg_final_flush) begin
            $display("");
            $display("  run finished after %0d ops, %0d cycles", ops_done, cycles);
            flush_all();
            check_memory();
        end
        report_and_finish();
    end

endmodule

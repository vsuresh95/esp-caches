# esp-caches system testbench

A randomized SystemVerilog testbench for the SV ESP caches: **N L2 caches + 1 LLC
+ a backing memory model**, driven by N Ariane-like CPU agents on `l2_cpu_req`
and M GEMM-like accelerator agents on `llc_dma_req_in`. It is meant to emulate a
high-stress version of Virtuoso test 25 — several cores doing coherent work
while several accelerators push bulk DMA through the LLC.

Same tool flow as `accelerators/rtl/gemm_rtl/hw/tb`: `xmvlog` / `xmelab` /
`xmsim` from Xcelium, driven by a `Makefile`.

## Quick start

```sh
./run.sh                       # 2 L2, 1 ACC, seed 1
./run.sh -n 4 -m 2 -s 1234     # 4 L2, 2 ACC, seed 1234
./run.sh -n 4 -m 2 -o 0 -v     # soak: run until +max_cycles, print progress
./run.sh --sweep               # a matrix of N/M/seed combinations
./run.sh --corners             # latency / backpressure corner cases
./run.sh -n 2 -m 1 --gui       # SimVision
./run.sh -n 4 -m 2 --build b2  # a second build dir, to run two at once
```

`run.sh` puts Xcelium on `PATH`, builds, runs, and tees to `logs/`. Or use the
Makefile directly:

```sh
make sim N=4 M=2 SEED=1234 MAX_OPS=200000 VERBOSE=1
make gui N=2 M=1
make clean
```

Xcelium needs three things in the environment; `run.sh` sets them if they are
not already set:

```sh
export PATH=/software/cadence-2025-09/XCELIUM2503/tools/bin:$PATH
export LM_LICENSE_FILE=5280@cadence.webstore.illinois.edu
export CDS_AUTO_64BIT=ALL     # else xmsim starts 32-bit and cannot load its RNG library
```

## Files

| file | what it is |
| --- | --- |
| `esp_caches_tb.sv` | the testbench: DUTs, interconnect, agents, golden model, checkers |
| `tb_link.sv` | one NoC plane between two tiles: in-order valid/ready with randomized latency |
| `tb_merge.sv` | round-robin merge of N sources onto a shared input port |
| `tb_defs.svh` | packed payloads for the channels |
| `cache_cfg.svh` | unified L2 + LLC configuration (see *Configuration* below) |
| `tb_bram_models.sv` | behavioural stand-ins for the virtex7 BRAM wrappers (`MEM=bram`, default) |
| `tb_sram_behav.sv` | behavioural `sram_behav` for the ASIC localmem path (`MEM=asic`) |
| `Makefile`, `run.sh` | build and run |

Nothing outside `esp-caches/` is read or written, so the testbench builds with
no Vivado and no ESP tree around it.

## What the agents do

**CPU agent** — one outstanding L2 request at a time, matching the AHB slave FSM
in `rtl/caches/l2_wrapper.vhd`: a `READ` or `READ_ATOMIC` waits for
`l2_rd_rsp`, a `WRITE_ATOMIC` waits for `l2_bresp`, a plain `WRITE` retires on
the `l2_cpu_req` handshake (a posted store). It randomizes request type, size
(`BYTE` / `HALFWORD` / `WORD_32` / `WORD_64`, always aligned), `hprot`
(instruction fetches are word reads, as the wrapper asserts), address, data, and
think time. LR/SC pairs go to the same address, sometimes with an intervening
access, and the SC is allowed to fail. It also sinks `l2_inval` with random
backpressure, standing in for the L1.

**ACC agent** — one DMA transfer in flight at a time, like an ESP accelerator's
`dma_read_ctrl` / `dma_write_ctrl` channel. Reads issue a single
`REQ_DMA_READ_BURST` with the length in the top 32 bits of `line` and consume
`RSP_DATA_DMA` beats; writes issue one `REQ_DMA_WRITE_BURST` beat per line with
`hprot` marking the last. The LLC tracks a single
`dma_read_pending`/`dma_write_pending`, so the M agents are serialized against
each other at transfer granularity by a semaphore — which is exactly what the
NoC does in a real SoC.

An accelerator also issues **compare-and-swap** requests, which is what an
accelerator's AMU uses as a queue try-lock. A CAS is one `REQ_DMA_WRITE_BURST`
flit with `atomic` set, the compare word at `line[BITS_PER_WORD-1:0]`, the swap
word above it, and `word_offset` naming the 64-bit word of the line; the reply is
one word, the value as found. Unlike a burst, a CAS takes only the request-port
semaphore, so several accelerators really do have atomics in flight at once.

**Scenario engine** — accelerator 0 also runs directed CAS scenarios
(`+pct_cas_dir`), which drive the LLC's `DMA_ATOMIC_*` states down paths random
traffic reaches only by luck: an atomic into a full LLC set, into a line an L2
holds `MODIFIED` and dirty, `EXCLUSIVE`, `SHARED` or `SD`, into an L2 that is
sitting on its own reservation or pushing the line out, behind a pending recall,
inside and around DMA bursts on the same lines and sets, at every 64-bit word
offset, back to back, and through an LLC flush walk. `+cas_scen=12` is the only
route this testbench has into the L2's `FWD_STALL`: a recall that lands while
that L2 has its own `GETS` outstanding on the line. A reservation does *not* do
it — `l2_reqs.sv`, `L2_REQS_PEEK_FWD`, clears the stall for `XMW` with `amo == 0`
on purpose, which is the `lr_to_xmw` behaviour described below. The race is not
deterministic; expect a hit every twenty or so invocations. They need an L2 in a chosen
state, so the engine hands the CPU agents one command at a time through a
mailbox; a CPU agent will not retire while a scenario is live.

**Interconnect** — `tb_link`s with randomized in-order latency, then round-robin
merges into shared input ports. There is **one link per source/destination pair**,
not one per source: a NoC preserves order per pair but not across destinations,
so a single shared link would impose an ordering the real system does not have
(and would head-of-line block one L2 behind another). Routing follows the
wrappers: `l2_req_out` → LLC; `l2_rsp_out` → LLC when `to_req` is 0,
else to `L2[req_id]`; `llc_fwd_out` → `L2[dest_id]`; `llc_rsp_out` →
`L2[req_id]`; `llc_dma_rsp_out` → `ACC[req_id]`.

**Memory model** — in-order queue with randomized latency between `llc_mem_req`
and `llc_mem_rsp`, lazily initialized to a per-address pattern. `llc_mem_req_ready`
stalls in **bursts**, not per-cycle coin flips: the caches have a one-entry output
queue that absorbs a single stalled beat, so only a stall that outlives a whole
LLC transaction actually applies backpressure inside the cache. That distinction
is what exposes write-back bugs — see *Findings*.

## Address map

| region | used by |
| --- | --- |
| `0x8000_0000 .. 0x81ff_ffff` | CPU pool 0 |
| `0x9f00_0000 .. 0x9fff_ffff` | CPU pool 1 |
| `0xa020_0000 ..` (`ACC_LINES` per accelerator) | DMA, one private region per ACC |
| just past those, `SH_PER_ACC` lines per ACC | written by one ACC, read by every CPU |

Within each CPU pool the footprint is shaped as `SETS_USED` (64) distinct LLC
sets × `TAGS_USED` (64) distinct tags, so far more lines compete for a set than
there are ways. Half the accesses (`+pct_hot`) go to a narrow contended band —
`HOT_SETS` (2) sets × `+hot_lines` tags — which is what drives LLC evictions of
lines the L2s still hold, and therefore recalls. Accelerator regions are
`LLC_SETS`-aligned, and some bursts deliberately start on the contended sets so
DMA and coherent traffic fight over the same LLC ways while never sharing an
address.

The last region is the CPU/accelerator shared-buffer pattern that an
LLC-coherent accelerator (`ACC_COH_RECALL`) produces: the accelerator DMAs into
lines the CPUs are caching, so the LLC has to recall each line from the L2s that
hold it, merge the DMA data, and later write the dirty line back to memory. One
accelerator owns each line, so the golden image sequence stays totally ordered
and the data is still checked exactly.

## How correctness is decided

Only the **owner** CPU of a line ever writes it (owner = tag index mod N_CPU),
so the golden image sequence of every line is totally ordered even though writes
are posted. The testbench keeps the last `LH_DEPTH` (16) images of each line plus,
per CPU, the newest image that CPU has already seen. A read must return one of
those images, and never one older than what that CPU has already observed. That
catches stale data, lost writes, wrong-line responses and torn lines with no
false positives from legitimate races.

DMA regions are private per accelerator and only one transfer is in flight per
accelerator, so DMA reads are checked **exactly**, word by word, along with the
beat count, per-beat address, `word_offset`, `valid_words` and the `done` bit.

On top of that:

* every response payload must hold still while `valid` is high and `ready` low;
* routing ids (`dest_id`, `req_id`) must name an agent that exists, and
  `invack_cnt` must not exceed N_CPU;
* an `l2_rd_rsp` or a DMA response that nobody asked for is an error;
* a dirty victim's write-back must not be abandoned: leaving `EVICT` or
  `DMA_EVICT` while `llc_mem_req` has not been accepted loses the line, and is
  reported as an error naming the set, way and address;
* two outstanding L2 requests must never be given the same way of a set;
* an L2's `reqs_cnt` must equal the number of free request entries, and no entry
  may be allocated while `reqs_cnt` is 0;
* a watchdog fails the run if no agent completes an operation for 500k cycles,
  and dumps every channel, every agent's current operation, the L2 and LLC FSM
  states, the LLC's stall/recall/DMA flags and the whole LLC set under work;
* at the end of the run every L2 is flushed, then the LLC, and the **entire
  backing memory is compared against golden** — so every dirty line has to have
  reached memory with the right contents.

Each run also prints a visit count for every state of the LLC process FSM and of
the L2 FSM, and names any state it never reached. A `+coverage=0` turns that off.

## Reproducing a failure

Everything random derives from one seed, including the link latencies and the
memory latencies, and every agent owns its own stream — so a run is reproducible
regardless of how the simulator interleaves processes. Failures print the seed
and the command to repeat:

```
FAILED: 3 errors in 41233 operations, seed 991  (rerun with +seed=991)
```

Every error names the agent, the operation, the address and the line index, and
data errors print the observed line next to the golden image history:

```
[ERROR 1] cpu2 read addr 0x9f022014 (line idx 1089) returned data that was never written
               observed = 0011223344556677aabbccdd00112233
               golden images 4..9:
                 img[9] = ...
                 img[8] = ...
```

## Configuration

Compile-time, via the Makefile (each changes the elaborated design, so it
rebuilds):

| variable | default | notes |
| --- | --- | --- |
| `N` | 2 | number of L2 caches / CPU agents, 1..16 (`MAX_N_L2`) |
| `M` | 1 | number of accelerator DMA agents |
| `L2_SETS` / `L2_WAYS` (2, 4 or 8 only: the localmem way ports saturate at 8) | 128 / 4 | `L2_SETS` ≥ 128: the localmem packs the tag into a fixed field, so `L2_TAG_BITS` must stay ≤ 21 |
| `LLC_SETS` / `LLC_WAYS` | 512 / 16 | `LLC_SETS` ≥ 512, likewise `LLC_TAG_BITS` ≤ 19 |
| `MEM` | `bram` | `bram` builds the FPGA localmem path (`XILINX_FPGA`), `asic` the behavioural-SRAM one. Both are worth running; they are different memory implementations behind the same caches. |
| `LINK_MIN` / `LINK_MAX` | 1 / 12 | interconnect latency range, in cycles |
| `UNORDERED_LLC_OUT` | 0 | 1 lets a response overtake a forward on its way to an L2. The protocol does not survive that: see *Findings*. |

The real vcu118 SoC configuration is `L2_SETS=1024 LLC_SETS=4096`; the smaller
default is deliberate, since a small cache is a stressed cache.

Run-time, via plusargs (no rebuild):

| plusarg | default | notes |
| --- | --- | --- |
| `+seed` | 1 | seeds everything |
| `+max_ops` | 20000 | finish after this many completed CPU ops + DMA transfers |
| `+max_cycles` | 200000000 | wall-clock limit in cycles |
| `+max_errors` | 20 | stop after this many errors |
| `+verbose` | 0 | periodic progress line |
| `+coverage` | 1 | print the FSM state histogram at the end |
| `+final_flush` | 1 | flush L2s + LLC and compare all of memory at the end |
| `+cpu_think` | 12 | mean idle cycles between CPU operations |
| `+acc_think` | 20 | mean idle cycles between DMA transfers |
| `+pct_write` | 35 | share of CPU operations that are stores |
| `+pct_instr` | 10 | share that are instruction fetches |
| `+pct_atomic` | 8 | share that are LR/SC pairs |
| `+pct_break` | 25 | chance of an access between the LR and the SC |
| `+lrsc_gap` | 96 | occasional long gap between LR and SC |
| `+pct_hot` | 50 | chance of picking a line from the contended band |
| `+hot_lines` | 24 | number of tags in the contended band |
| `+pct_dma_wr` | 50 | share of DMA transfers that are writes |
| `+pct_dma_cas` | 15 | share of DMA transfers that are a compare-and-swap |
| `+pct_cas_lock` | 20 | share that take a lock line every accelerator contends for |
| `+pct_cas_dir` | 20 | share of accelerator-0 transfers that run a directed CAS scenario |
| `+cas_scen` | -1 | -1 cycles through the scenarios, 0..11 forces one (see `run_cas_scenario`) |
| `+cas_burst` | 6 | atomics per back-to-back / through-a-flush burst |
| `+dma_words` | 256 | maximum burst length in 32-bit words |
| `+stall_pct` | 15 | receiver backpressure |
| `+mem_stall` | 15 | chance per cycle of starting a `llc_mem_req` stall burst |
| `+mem_stall_len` | 120 | longest `llc_mem_req` stall burst |
| `+pct_shared` | 30 | chance of touching the CPU/DMA shared block |
| `+pct_short` | 70 | chance of a short DMA burst |
| `+mem_lat_min` | 8 | shortest `llc_mem_req` → `llc_mem_rsp` latency |
| `+mem_lat_max` | 40 | longest `llc_mem_req` → `llc_mem_rsp` latency |
| `+report_every` | 50000 | cycles between `+verbose` progress lines |
| `+break_kind` | -1 | force one kind of intervening access (see *Findings*) |
| `+pct_lock` | 30 | share of atomics that target a lock line every CPU reserves |
| `+pct_abandon` | 6 | chance an LR is never followed by its SC (a trylock that gives up) |
| `+pct_inbuf` | 25 | chance of touching an accelerator input buffer |
| `+llc_flush` | 4 | chance per 20k cycles of flushing the LLC while everything runs |
| `+watch` | 0 | `+watch=<line address in hex>`: log every message and array write that touches one line |
| `+cov_floor` | 0 | fail if a listed event was never exercised |
| `+trace_dma` | 0 | print every DMA request and response |

`run.sh --sweep` runs every configuration twice: once with the defaults, and
once with a DMA-stress profile that backs the cores off so the accelerators are
not starved by the LLC's request priority, and hammers the DMA path against a
memory that stalls in bursts:

```sh
+cpu_think=120 +acc_think=1 +pct_shared=60 +pct_short=85 +mem_stall=25 +mem_stall_len=150
```

That profile raises DMA transfers per run by roughly 10x and is where the
write-back bug below shows up.

For example, to hammer the coherence protocol with a tiny shared working set:

```sh
./run.sh -n 8 -m 2 -o 0 -v -- +hot_lines=6 +pct_hot=90 +pct_atomic=20 +cpu_think=2
```

or to make it mostly a DMA test:

```sh
./run.sh -n 2 -m 8 -o 0 -v -- +acc_think=2 +dma_words=64 +cpu_think=200
```

## Coverage, and what it rests on

Write-backs are checked **as they leave the cache**, not only at the end: every
`llc_mem_req` write to a tracked line must carry one of that line's golden
images. The cache's copy may legitimately be older than golden — a posted store
may still be in an L2 — so any tracked image is accepted, but data belonging to a
different line, or never written at all, is caught at the moment it is emitted.
A run reports how many write-backs it checked.

Latency corners are swept rather than assumed. All of these pass:

| corner | knobs |
| --- | --- |
| 1-cycle memory | `+mem_lat_min=1 +mem_lat_max=1 +mem_stall=0` |
| very slow memory | `+mem_lat_min=200 +mem_lat_max=400` |
| no memory backpressure | `+mem_stall=0` |
| heavy burst backpressure | `+mem_stall=50 +mem_stall_len=400` |
| zero-jitter interconnect | `LINK_MIN=1 LINK_MAX=1` |
| very slow interconnect | `LINK_MIN=1 LINK_MAX=60` |
| no receiver backpressure | `+stall_pct=0` |
| maximum backpressure | `+stall_pct=60 +mem_stall=40 +mem_stall_len=300` |
| long DMA bursts only | `+pct_short=0 +dma_words=256` |
| DMA only / CPU only | `+cpu_think=4000` / `+acc_think=100000` |

A fast memory matters more than it looks: `+mem_lat_min=1 +mem_stall=0` raises
DMA transfers per run from ~60 to ~920, because memory latency — not the LLC — is
the DMA bottleneck at the default settings.

What the testbench still assumes, and would not catch:

* **An in-order memory.** One read is outstanding at a time and responses come
  back in request order, which is what the ESP memory tile does. A memory
  controller that reordered a write-back after a later read of the same line
  would corrupt data, and that is invisible here.
* **One writer per line.** The golden model needs a total order per line, so each
  line is written either by exactly one CPU or by exactly one accelerator.
  Concurrent CPU and DMA writes to the same line are not exercised — that is a
  software race in any case, but it does mean a merge bug in that specific
  overlap would be missed.
* **Bounded staleness.** A read is allowed to return any of the last `LH_DEPTH`
  (16) images of its line; a staler one is reported as an error. Every run prints
  the deepest stale read it actually saw, so this is measured rather than
  assumed — the worst observed across every configuration here is **1** image,
  including at eight cores with a 24-line contended set and 400-cycle memory
  stall bursts. The margin is large, and a run will tell you if that changes.
* **Peer-to-peer response ordering.** Each L2 has one link toward the LLC and one
  toward the other L2s, so LLC-bound and peer-bound responses can reorder. Two
  peer-bound responses from the same L2 to *different* L2s are still ordered,
  which the real NoC does not require.
* **Two accelerators never touch the same line with a burst**, so burst-versus-
  burst line contention is not covered. The LLC serializes DMA transactions
  anyway, so this reduces to sequential access. Atomics *are* contended: the lock
  lines are CASed by every accelerator at once.
* **A burst is never interleaved with anything.** `llc_input_decoder.sv` takes any
  DMA request arriving while `dma_write_pending` is set as the burst's next beat,
  at `dma_addr` rather than at its own address — so a CAS that slipped between two
  beats would be written into the burst's line as plain data. That cannot happen:
  `llc_wrapper.vhd` receives a whole burst as one NoC packet and leaves
  `rcv_data_dma` only on the tail flit, and wormhole routing does not interleave
  packets. The testbench holds the same invariant with its request-port semaphore
  and asserts it at the LLC: an atomic that reached `DMA_WRITE_RESUME_*` is an
  error. So A6-style interleaving is covered at transaction granularity (a CAS
  between a write burst and a read burst over the same lines, and one
  accelerator's multi-line burst across the LLC set the others are locking) and is
  unreachable *within* a burst by construction.
* `l2_cpu_req` has no link — the core and its L2 are in the same tile, so that is
  not an assumption but a fact of the topology.

## Findings

### Fixed: the atomic reply zeroed its valid-word field with the wrong constant

`llc_process_request.sv`, `DMA_ATOMIC_RSP`, cleared
`llc_dma_rsp_out_o.invack_cnt[`WORD_BITS:1]`. Every other DMA reply path uses
`` `DMA_WORD_BITS `` for that field (`dma_info[`DMA_WORD_BITS:1]` in
`DMA_READ_RESUME_DMA_RSP`), and on this SoC `` `WORD_BITS `` is 1 while
`` `DMA_WORD_BITS `` is 2, so bit 2 was left out of the explicit clear and was 0
only because of the blanket `invack_cnt = 0` default at the top of the block.
That field is the valid-word count `llc_wrapper.vhd` uses to place the reply's
tail flit (`last_lv = woffset + invack_cnt(DMA_WORD_OFFSET_BITS downto 1)`), so a
stale bit there would desynchronise the accelerator's reply parsing. Harmless as
written, wrong as a constant; the testbench now requires the whole field to be
zero on an atomic reply.

### Fixed: `l2_lookup` could hand out a way an outstanding request owns

`l2_lookup.sv` treated any way whose local-memory state is `INVALID` as an empty
way. An outstanding request reserves a way in its `reqs` entry but does **not**
write the local memory until it retires, so its way still reads `INVALID` and the
lookup could hand the same way to a second request. Whichever of the two retired
second overwrote the other, and the observed consequence was worse than either
losing a line or a stale sharer:

```
I-fetch fill overwrites a way still holding a MODIFIED line
  -> dirty line silently lost, no PUT sent
  -> the LLC still lists this L2 as the owner
  -> the L2's next request for that line misses and sends REQ_GETM
  -> the LLC forwards that GETM to the requester itself
  -> the L2 stalls its own forward forever and stops accepting forwards
  -> the first accelerator DMA that needs a recall never completes
```

Normally same-set requests are serialized by `set_conflict`, so this cannot
happen. The one request allowed past that stall is an instruction fetch while an
atomic is ongoing (`ongoing_atomic_set_conflict_instr`), which is exactly the
case that reaches it. The fix excludes every way an outstanding entry in that set
has reserved, under `` `ifdef LLSC `` so non-LLSC builds are unchanged.

That bypass is now also restricted to conflicts with the atomic entry itself
(`set_conflict_nonatomic` from `l2_reqs.sv`). Two reasons: an instruction fetch
must not be let past a conflict with a line that already has an outstanding
request, and `CPU_REQ_EVICT` assumes "no empty way found" means every way is
valid — with ways now excludable, its victim could otherwise be an `INVALID`
reserved way, for which its `case` has no arm.

The testbench keeps two permanent checks for the underlying invariant: two
outstanding requests must never be given the same way of the same set, and a way
may only be refilled after a PUT has given its line up. A regression shows up as
a named error rather than as corrupted data much later.

### Fixed: the LLC acked a PUT from the owner it had just forwarded to

With the line in `SD` — a `FWD_GETS` outstanding to its owner — the LLC answered
that owner's `REQ_PUTM`/`REQ_PUTS` with a `PUTACK` and discarded the write-back
data. The `PUTACK` travels on the response channel and can reach the L2 before
the forward does; the L2 then frees its `reqs` entry, and when the forward
arrives it answers `FWD_NO_HIT` from `lines_buf[way_hit]` with `way_hit` = 0,
i.e. another line's data. The fix stalls such a PUT with the LLC's existing
`req_in_stalled` mechanism; `PROCESS_RSP` releases it when the owner's data
arrives, which is guaranteed because the owner is in `MIA` and always answers a
forward.

### Fixed: the L2 took a `PUTACK` ahead of a forward already waiting

This is the dominant half of the PUT/forward race, and it needs **no network
reordering at all**: `l2_input_decoder.sv` gives `rsp_in` priority over `fwd_in`,
so when a PUTACK and a forward for the same line are both waiting, the L2 frees
the `reqs` entry first and then answers the forward from a way it has given up —
`FWD_NO_HIT` with `tag_hit == 0` sends `lines_buf[0]`, another line's data. The
forward is issued *before* the PUTACK by the LLC, so it has usually already
arrived and is sitting in the skid; the L2 just serviced the response ahead of it.

The decoder now defers a `PUTACK` while a non-stalled forward for the same line is
pending, comparing `fwd_in_addr_raw` against `rsp_in_addr` (both pre-latch — see
*Which side of the latch*).

**How much of the race this closes, measured.** With `UNORDERED_LLC_OUT=1`, so a
response may overtake a forward:

| skew between the two channels | runs | result | forwards to a line the L2 lacks |
| --- | --- | --- | --- |
| `LINK_MAX=12` (up to 11 cycles) | 20 (10 seeds x atomic- and DMA-stress, 8000 ops) | all pass | 0 |
| `LINK_MAX=60` (up to 59 cycles) | 6 seeds, 6000 ops | all pass | 0 |

59 cycles of skew is far more than the few cycles between the LLC issuing the
forward and issuing the PUTACK, so a response physically overtaking a forward was
well within reach and still produced nothing. Together with the LLC-side stall
below, this appears to close the race in practice, including the `FWD_GETM` half —
for which the LLC has no completion event and therefore cannot defer the PUTACK
itself. `FWD_PUTACK` (defined in `cache_consts.svh`, implemented nowhere) would
close it by construction, but on this evidence it is not needed.

`l2_input_decoder.sv` gives `rsp_in` priority over `fwd_in`, so this needs no
network reordering at all: with a `PUTACK` and a forward for the same line both
presented, the L2 freed the entry first and then answered the forward from a way
it had given up. The decoder now defers a `PUTACK` while a non-stalled forward
for the same line is pending. It compares `fwd_in_addr_raw`, not `fwd_in_addr` —
reading the muxed version there would close a combinational loop through
`set_fwd_in_from_stalled`.

### Fixed: `reqs_cnt` ran away while a write response stalled

`CPU_REQ_ATOMIC_CONTINUE_WRITE` is held while `l2_bresp` back-pressures, and
asserted `incr_reqs_cnt` every cycle of it. `reqs_cnt` is three bits: it climbs
past `N_REQS`, so `reqs_cnt == N_REQS` never matches again (no flush can ever
start) and `reqs_cnt != 0` always passes (entries get overwritten). Reaching it
needs a plain store to the line an LR reserved — a lock word and a counter in one
16-byte line — on the AXI path, where the wrapper only expects a response for
`CPU_WRITE_ATOM` and leaves the extra one undrained.

### Fixed: `if (reqs[reqs_i] != `SIA)` compared the whole struct

In `FWD_HIT`, that compares a 300-bit `reqs_buf_t` against a state constant, so
it is always true and the `SIA` branch below it was dead. With `NUM_INVALS == 1`
the taken path happens to agree, unless the L1-invalidate channel is
back-pressured, in which case the `SIA -> IIA` update is dropped and the entry can
acknowledge a second forward. It breaks outright for `CACHE_LINE_BYTES_LOG2 >= 5`.
Now `reqs[reqs_i].state != `SIA`.

### Fixed: `EVICT` dropped a dirty line's write-back

`llc_process_request.sv`'s `EVICT` state gated its exit on the victim's state:

```systemverilog
if ((states_buf[way] == `VALID && dirty_bits_buf[way] && llc_mem_req_ready_int)
    || (states_buf[way] != `VALID || !dirty_bits_buf[way])) begin
```

But `EVICT` clears that same state — it drives `states_buf_wr_data = INVALID`
with `wr_en_states_buf`, and `llc_bufs.sv` applies it on the next cycle. So the
first cycle in `EVICT` asserts the write-back and, if `llc_mem_req_ready_int` is
low, the state has already become `INVALID` by the second cycle. The
`states_buf[way] != VALID` term then fires and the FSM leaves `EVICT` with the
write-back still unaccepted. The dirty line is silently lost and memory keeps the
stale value — exactly the symptom of a shared queue variable reverting.

`DMA_EVICT` was already written correctly, gating only on the dirty bit and the
ready, which is why the coherence eviction path was the one losing data. The fix
makes `EVICT` match it:

```systemverilog
if ((dirty_bits_buf[way] && llc_mem_req_ready_int) || !dirty_bits_buf[way]) begin
```

Why it hides on the bench and bites in a real SoC: `llc_mem_req_ready_int` is the
cache's one-entry output queue, which is empty almost always unless the memory
side stalls for longer than a whole LLC transaction. With `ACC_COH_NONE` the
accelerators bypass the LLC, its memory port is quiet, and the window barely
exists. With `ACC_COH_RECALL` the DMA traffic keeps that port busy and the window
opens. Reproduce it by reverting the one line and running:

```sh
./run.sh -n 8 -m 4 -o 1500 -- +hot_lines=32 +mem_stall=25 +mem_stall_len=150
```

which reports the drop and then names the one memory line left stale:

```
[ERROR 1] LLC dropped a dirty write-back: left EVICT for state 7 with mem_req
          unaccepted, set 0 way 5 victim state 0 addr 0x9f01e00
[ERROR 2] memory after flush: line 0x9f01e00 (idx 5056)
```

### Fixed: an instruction fetch during an atomic could over-allocate the request buffer

`l2_input_decoder.sv` accepted a CPU request when

```systemverilog
(reqs_cnt != 0 || ongoing_atomic)
```

The `ongoing_atomic` term lets a request through even with the request buffer
full, because such a request takes `CPU_REQ_ATOMIC_OVERRIDE` or
`CPU_REQ_ATOMIC_CONTINUE_*`, which *free* the atomic's entry rather than allocate
one. But those paths are guarded by `ongoing_atomic && hprot == DATA`, so an
**instruction fetch** skips them, falls through to `CPU_REQ_TAG_LOOKUP`, and
allocates through `CPU_REQ_EMPTY_WAY` / `CPU_REQ_EVICT`. With `reqs_cnt` already
0 that decrements it to `3'b111` and silently overwrites a live entry.

The overwritten request never completes. Its L2 then sits with `reqs_cnt` stuck
below `N_REQS` forever, which also means `do_flush_next` never fires — so the
cache can never be flushed and whatever dirty lines it holds never reach memory.
The fix restricts the bypass to DATA requests, which are the ones that free a
slot.

Two of the three bugs found are in the same place: a request that is allowed past
a protection because an atomic is in flight. The testbench now asserts both
invariants permanently — `reqs_cnt` must equal the number of free entries, and no
entry may be allocated with `reqs_cnt` at 0.

### Which side of the latch: `rsp_in_coh_msg` vs `fwd_in_coh_msg`

`l2_interfaces.sv` exposes each input channel twice: the **pre-latch** mux (the
transaction arriving now, e.g. `rsp_in_addr`, `l2_rsp_in_next.*`) and the
**registered** interface, written only when that channel handshakes (`l2_rsp_in.*`,
`l2_fwd_in.*`). Which one a consumer needs depends on where it sits relative to the
handshake, and two neighbouring signals need opposite answers:

* `fwd_in_coh_msg` is `l2_fwd_in.coh_msg` — **registered** — because its consumer
  is `l2_reqs`' `PEEK_FWD` in `FWD_REQS_LOOKUP`, a cycle *after* the forward was
  accepted.
* `rsp_in_coh_msg` must be `l2_rsp_in_next.coh_msg` — **pre-latch** — because its
  consumer is the `DECODE` interlock that decides whether to accept the response
  *this* cycle, exactly like its sibling `rsp_in_addr`.

Getting this wrong is quiet. Taking `rsp_in_coh_msg` from the registered side made
the interlock compare *this* response's address against the *previous* response's
message type, so it almost never fired: a genuine PUTACK racing a forward was only
deferred if the previous response also happened to be a PUTACK. Nothing failed —
the interlock simply stopped protecting anything, and the corruption it was added
to prevent came back. The rule to carry forward: **a fix that reads a payload from
a multi-cycle interface must establish which transaction that payload belongs to,
and neighbouring code is not a safe template.**

### Not fixed: AMO + instruction fetch + LLC recall can deadlock

With an **AMO** (not LR/SC) in flight, an instruction fetch that misses in the
same L2 set can deadlock the whole system:

1. the fetch sets `ongoing_atomic_set_conflict_instr`, which makes
   `l2_input_decoder` stop accepting *every* CPU request, including the AMO's
   own store;
2. if the LLC then has to recall the AMO's line to make room, the L2 stalls that
   forward — `amo != 0` deliberately blocks forwards so the AMO stays atomic —
   until the store arrives;
3. the LLC blocks every request while `recall_pending` is set, so the
   instruction fetch that would clear the flag is never served.

An LR/SC pair does not hit this: it sets `lr_to_xmw`, which lets the forward
through and fails the SC. That is also the realistic case, since a core has real
instructions between an LR and its SC, whereas an AMO is a single instruction.
The testbench therefore generates instruction fetches inside LR/SC pairs only,
which still covers `ongoing_atomic_set_conflict_instr`. Use `+break_kind=2` to
force the case for every atomic and reproduce the deadlock; it is not fixed here
because breaking the cycle means either weakening AMO atomicity or letting the
store past the conflict flag, neither of which is a surgical change.

### Deprioritised: three fixes that only a mid-run cache flush can reach

The target configuration is **`ACC_COH_RECALL` with no software cache flush at
all**: an LLC-coherent accelerator has the LLC recall lines out of the L2s, so
`esp_flush()` is never called. Three bugs found during this work are reachable
*only* through a flush that overlaps live traffic, so their fixes were taken back
out to keep the RTL diff to what this configuration needs. `+pct_flush` and
`+llc_flush` therefore default to **0**; the end-of-run flush stays, because it
runs on a fully drained system where none of these three can occur, and the final
memory comparison needs it.

**If you ever enable a mid-run flush, re-apply all three first.** The testbench
prints a reminder when either knob is non-zero.

**1. `RSP_PUTACK` can resume the wrong `reqs` entry.** `l2_input_decoder.sv`
raises `flush_done` when `flush_set == L2_SETS`, without waiting for the PUTACKs
of the PUTs that `ONGOING_FLUSH_PROCESS` issued, so up to `N_REQS-1` entries can
still sit in SIA/MIA after the flush reports done. CPU traffic resumes, misses,
and takes `CPU_REQ_EVICT`, which sets `evict_stall`. A flush entry's PUTACK then
arrives while `evict_stall` is set, and `RSP_PUTACK`'s `if (evict_stall)` treats
that flush entry as the evicting one: it clears `evict_stall`, re-issues a request
built from the flush entry's `cpu_msg` (0 = `READ`) and `tag_estall` (0) — a bogus
`REQ_GETS` for tag 0 — overwrites the flush entry's tag and state, and drops the
CPU request that caused the eviction. Reproduced on seeds 4, 11 and 77 with
`+pct_flush=8 +pct_instr=30` as `returned data that was never written`.

*Fix:* register the owner of `evict_stall` (`evict_stall_i <= reqs_i` on
`set_evict_stall`, in `l2_regs.sv`) and qualify both the `RSP_PUTACK` output
branch and its `next_state` term with `reqs_i == evict_stall_i`. Without a flush
only one PUT can be outstanding at a time — an eviction blocks further CPU
requests until its own PUTACK — so the comparison is always true and the fix is
dead code.

**2. `FWD_NO_HIT_2` marks a way `SHARED` with no tag hit.** When a forward
reaches an L2 that no longer holds the line, `way_hit` is 0 and `FWD_NO_HIT_2`
writes state `SHARED` into way 0 of that set unconditionally — fabricating a valid
line whose tag belongs to a different address and which the LLC does not track.
Reaching it needs `tag_hit == 0`, which needs the way's array state to be
`INVALID`: a flush eviction invalidates the array explicitly, whereas an ordinary
capacity eviction leaves the old tag and state in place until the refill, so
`tag_hit` is 1 and the response is accidentally correct.

*Fix:* wrap that state write in `if (tag_hit)`.

**3. `llc_localmem_asic.sv` writes way `way` on every flush pass.** It has
`wr_en_port[i] = 1'b1` in the `else if (way == i)` arm where the FPGA twin
`llc_localmem.sv` has `wr_en_port[i] = wr_en`. The mixed and sharers banks enable
on `wr_en | wr_rst_flush_or`, so during a flush or reset walk the way selected by
the stale `way` register is written with the walk's data: `state <- INVALID`,
`dirty <- 0`, `sharers <- 0`. A line that is `SHARED` **and** dirty — which a
`REQ_PUTM` followed by a `REQ_GETS` creates — is skipped by the walk and not
written back, so clearing its dirty bit discards the only current copy.

*Fix:* one token, `wr_en_port[i] = wr_en;`, matching `llc_localmem.sv:59`.
Two caveats on how much this matters: it affects only builds without
`XILINX_FPGA`, and the exposure is narrower than it looks — during a flush pass
the lookup tag is 0, and no address in this map has LLC tag 0 (the pool bases give
0x40000 / 0x4f800 / 0x50100; tag 0 needs an address below 0x2000, which ESP does
not cache), so `way` lands on an already-`INVALID` way unless the set is full.
Reverting it does not fail any test here.

### An agent waiting for a shared resource is not a wedged agent

Three separate "deadlocks" during this work were the watchdog misreading a slow
shared resource as a stuck one:

* a single DMA read burst of 1882 lines legitimately outliving `STUCK_CYCLES`
  (fixed by capping `MAX_DMA_WORDS` at 256 lines, which is what a tiled
  accelerator actually issues, and by moving the liveness stamp onto completed
  handshakes);
* an accelerator queued on the testbench's DMA-port semaphore behind another that
  was progressing at 17 beats per 500k cycles, because `llc_input_decoder` gives
  resuming DMA the lowest priority and four cores at `+pct_atomic=40 +pct_lock=50`
  saturate the LLC. Semaphore waits refresh nothing, so the queued agent looked
  dead while the system was fine (`port_get` now polls with `try_get` and keeps the
  stamp moving).

The distinction that matters: the stamp must move on **forward progress** — a beat
accepted, a response taken — and while **queued for a busy resource**, but never
merely because the agent is *waiting for something that may never come*. A core
blocked forever on `l2_rd_rsp` still has no handshake, and if a port never frees
then nobody completes a beat either, so the global `last_progress` still fires.

Worth knowing for throughput, separately from correctness: an accelerator sharing
an LLC with busy cores really does crawl. That is the priority order in
`llc_input_decoder.sv`, not a bug, but it will show up as poor accelerator
throughput on a loaded system.

### Non-idempotent control: the audit, and the rule

The failure mode is: one FSM cannot leave a state because a `valid`/`ready` it
needs is low, while a control pulse it asserts *accumulates* something every
cycle it waits. `incr_reqs_cnt` in `CPU_REQ_ATOMIC_CONTINUE_WRITE` was exactly
that — the state is held while `l2_bresp` back-pressures, and `reqs_cnt` (three
bits) climbed past `N_REQS`, after which `reqs_cnt == N_REQS` never matches again
(no flush can start) and `reqs_cnt != 0` always passes (live entries get
overwritten). Reverting the fix fails in a few hundred operations.

A register is exposed to this exactly when its next value depends on its own
current value. That is a mechanical search, and this is the complete list for
both caches, with the verdict for each:

| register | driver | held-state safe? |
| --- | --- | --- |
| `reqs_cnt` (`l2_regs.sv:117,119`) | nine `incr_reqs_cnt` sites in `l2_fsm.sv` | **was the bug**; now gated on `l2_bresp_ready_int` |
| `inval_cnt` (`l2_fsm.sv:242`) | free-runs on `l2_inval_ready_int` in three states | yes — saturates, and the exit reads a sticky bit |
| `flush_set`, `flush_way` (`l2_regs.sv:71,81`) | single-cycle decoder branch / gated on `l2_req_out_ready_int` | yes |
| `rst_set` (`l2_fsm.sv:209`) | `state == RESET` — the walk itself | yes |
| `evict_way_buf` (`llc_bufs.sv:65`) | `incr_evict_way_buf` in `EVICT`, `DMA_EVICT` | yes, but only self-limiting — see below |
| `l2_cnt` (`llc_process_request.sv:163`) | `(llc_fwd_out_ready_int \|\| skip) && l2_cnt < MAX_N_L2` | yes — gated *and* saturating |
| `invack_cnt` (`llc_process_request.sv:173`) | `incr_invack_cnt`, `REQ_GETM_S_FWD` | yes — gated on `llc_fwd_out_ready_int` |
| `cur_way` (`llc_process_request.sv:610`) | `PROCESS_FLUSH_RESUME` | yes — gated on `llc_mem_req_ready_int \|\| skip` |
| `dma_addr` (`llc_regs.sv:137`) | `DMA_READ_RESUME_DMA_RSP`, `DMA_WRITE_RESUME_WRITE` | yes — first gated on the response ready, second is single-cycle |
| `rst_flush_stalled_set` (`llc_regs.sv:125`) | `llc_update.sv` walk | yes — gated on the same signal `UPDATE` exits on |

Allocating a `reqs` entry is non-idempotent too, so the six `fill_reqs` sites and
the one `fill_reqs_flush` were checked the same way; each is guarded by literally
the same expression as its state's `next_state` term.

**The rule the L2 already follows elsewhere.** `inval_cnt` is the model to copy:

```systemverilog
end else if ((state == CPU_REQ_EVICT || FWD_NO_HIT || FWD_HIT) && l2_inval_ready_int) begin
    if (inval_cnt < `NUM_INVALS) begin      // saturates
        inval_cnt <= inval_cnt + 1;
    end
    if (inval_cnt == `NUM_INVALS - 1) begin
        ready_bits[0] <= 1'b1;              // sticky "this part is done"
    end
end
```

It free-runs while the state is held, but it **saturates**, and the state's exit
condition reads the *sticky* `ready_bits[0]` instead of the counter — so an extra
cycle in the state cannot corrupt anything. So: **either gate the pulse with the
exact exit condition, or saturate the counter and latch a sticky flag for the
exit.** `reqs_cnt` had neither, and it is the one that broke.

**Two things to re-check if the surrounding timing changes.**

* `incr_evict_way_buf` is guarded by `way == evict_way_buf`, which stops matching
  after the first increment. That is safe *because `way` is stable for the whole
  pass*, not because anything gates the pulse. The `EVICT` write-back fix made
  that state commonly multi-cycle, so this now relies on the self-limiting
  property every time rather than on the state usually lasting one cycle.
* The same family with the polarity reversed: `llc_update.sv:70` gates **all**
  localmem writes on `llc_rst_tb_done_ready_int`. For the flush/reset walk that is
  correct, because `UPDATE` also exits on that signal. But for a normal request
  `UPDATE -> DECODE` is unconditional, so if that channel ever back-pressured the
  whole directory and data update — state, tag, line, dirty, sharers, owner —
  would be dropped while the pipeline moved on. Unreachable today:
  `llc_rst_tb_done_ready` is tied to `'1'` in `llc_wrapper.vhd:2154`,
  `llc_wrapper_axi.vhd:2134` and in this testbench. One-line hardening if you ever
  want it: move that test inside the two walk branches only.

### Other things worth knowing

* The L2 reset walk (`wr_rst`) clears only the **state** field of the localmem.
  `evict_way` is never reset, so it relies on the memory coming up at 0 — which
  it does on FPGA (BRAM `INIT`) and in the Xilinx simulation models. The
  behavioural memories here are zero-initialized for the same reason; leaving
  them X wedges the L2 on its first eviction.
* While a DMA **write** burst is pending the LLC will not accept anything else
  until the next beat arrives, and while `req_stall` is set it will not accept a
  DMA request at all. Both are why the accelerators are serialized at transfer
  granularity and why the DMA agents must never abandon a burst part-way.
* A **new** DMA request is the lowest priority case in `llc_input_decoder.sv` —
  below coherence requests, responses and DMA resumes. Busy cores therefore
  starve the accelerators badly: with `+cpu_think=12` a run completes single
  digit DMA transfers, and backing the cores off to `+cpu_think=120` raises that
  by an order of magnitude. Worth knowing if accelerator DMA latency ever looks
  unreasonable on hardware; it is also why the sweep has a separate DMA pass.
* Every state of the LLC process FSM and of the L2 FSM has been reached across
  the configurations in `run.sh --sweep`, but not all of them in any single
  short run: the recall states need enough L2-resident lines per LLC set to
  exhaust the ways (`-n 8 -- +hot_lines=32` gets there), and `REQ_GET_S_M_SD`
  needs a third request for a line while it is still in `SD`
  (`-n 4 -- +hot_lines=6 +pct_hot=90 +cpu_think=2` gets there). Each run prints
  what it did and did not reach, so a soak run tells you rather than leaving you
  to guess.

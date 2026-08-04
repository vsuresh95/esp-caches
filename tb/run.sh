#!/usr/bin/env bash
# Copyright (c) 2011-2026 Columbia University, System Level Design Group
# SPDX-License-Identifier: Apache-2.0
#
# Launcher for the esp-caches system testbench. Puts Xcelium on PATH, builds,
# runs, and tees the output to logs/.
#
#   ./run.sh                              N=2 M=1, default seed
#   ./run.sh -n 4 -m 2 -s 1234            4 L2, 2 ACC, seed 1234
#   ./run.sh -n 4 -m 2 -o 500000 -v       long run with progress prints
#   ./run.sh -n 4 -m 2 -o 0               run until +max_cycles (soak)
#   ./run.sh -n 4 -m 2 --gui              SimVision
#   ./run.sh --sweep                      a matrix of N/M/seed combinations
#   ./run.sh --corners                    latency / backpressure corner cases
#   ./run.sh -n 4 -m 2 --build sim_build2   a second build, to run two at once
#   ./run.sh -n 4 -m 2 -- +pct_write=60 +hot_lines=8      extra plusargs
#
# Anything after -- is passed to the simulation as plusargs; see README.md.

set -u

# ---- tools ---------------------------------------------------------------
XCELIUM_BIN=${XCELIUM_BIN:-/software/cadence-2025-09/XCELIUM2503/tools/bin}
if ! command -v xmvlog >/dev/null 2>&1; then
    if [ -x "$XCELIUM_BIN/xmvlog" ]; then
        export PATH="$XCELIUM_BIN:$PATH"
    else
        echo "error: xmvlog not on PATH and not found in $XCELIUM_BIN" >&2
        echo "       set XCELIUM_BIN to your Xcelium tools/bin directory" >&2
        exit 1
    fi
fi
export LM_LICENSE_FILE=${LM_LICENSE_FILE:-5280@cadence.webstore.illinois.edu}
# Without this xmsim starts 32-bit and cannot load its randomization library.
export CDS_AUTO_64BIT=${CDS_AUTO_64BIT:-ALL}

cd "$(dirname "$0")"

# ---- arguments -----------------------------------------------------------
N=2; M=1; SEED=1; OPS=20000; CYCLES=200000000; ERRORS=20; VERBOSE=0
L2_SETS=128; LLC_SETS=512; L2_WAYS=4; LLC_WAYS=16; MEM=bram
TARGET=sim; SWEEP=0; CORNERS=0; PLUS=""; BUILD=sim_build

while [ $# -gt 0 ]; do
    case "$1" in
        -n|--ncpu)    N=$2;        shift 2 ;;
        -m|--nacc)    M=$2;        shift 2 ;;
        -s|--seed)    SEED=$2;     shift 2 ;;
        -o|--ops)     OPS=$2;      shift 2 ;;
        -c|--cycles)  CYCLES=$2;   shift 2 ;;
        -e|--errors)  ERRORS=$2;   shift 2 ;;
        -v|--verbose) VERBOSE=1;   shift ;;
        --l2-sets)    L2_SETS=$2;  shift 2 ;;
        --llc-sets)   LLC_SETS=$2; shift 2 ;;
        --l2-ways)    L2_WAYS=$2;  shift 2 ;;
        --llc-ways)   LLC_WAYS=$2; shift 2 ;;
        --mem)        MEM=$2;      shift 2 ;;
        --build)      BUILD=$2;    shift 2 ;;
        --gui)        TARGET=gui;  shift ;;
        --sweep)      SWEEP=1;     shift ;;
        --corners)    CORNERS=1;   shift ;;
        -h|--help)    sed -n '4,20p' "$0"; exit 0 ;;
        --)           shift; PLUS="$*"; break ;;
        *)            echo "unknown option: $1" >&2; exit 1 ;;
    esac
done

# +max_ops=0 means "no operation limit", i.e. run until +max_cycles
[ "$OPS" = "0" ] && OPS=1000000000000

mkdir -p logs

run_one () {
    local n=$1 m=$2 seed=$3 extra="${4:-}" tag="${5:-}"
    local log="logs/n${n}_m${m}_seed${seed}${tag}_$(date +%Y%m%d_%H%M%S).log"
    echo ">>> N=$n M=$m seed=$seed $tag  ->  $log"
    make $TARGET BUILD="$BUILD" \
        N="$n" M="$m" SEED="$seed" \
        L2_SETS="$L2_SETS" LLC_SETS="$LLC_SETS" \
        L2_WAYS="$L2_WAYS" LLC_WAYS="$LLC_WAYS" MEM="$MEM" \
        MAX_OPS="$OPS" MAX_CYCLES="$CYCLES" MAX_ERRORS="$ERRORS" \
        VERBOSE="$VERBOSE" PLUSARGS="$PLUS $extra" 2>&1 | tee "$log"
    grep -qE '^PASSED' "$log"
}

# Second sweep pass: back off the cores so the accelerators are not starved by
# the LLC's request priority, and hammer the DMA path against a memory that
# stalls in bursts. This is where write-back and recall bugs show up.
DMA_STRESS="+cpu_think=120 +acc_think=1 +pct_shared=60 +pct_inbuf=40 +pct_short=85 +mem_stall=25 +mem_stall_len=150"

# Third sweep pass: contended lock lines, a store between LR and SC, and mid-run
# flushes - the L2's atomic and flush paths against each other.
ATOM_STRESS="+pct_atomic=40 +pct_break=60 +pct_lock=50 +lrsc_gap=200 +pct_instr=30" 

# Latency and backpressure corners. Memory latency is the DMA bottleneck at the
# defaults, so the fast-memory entries are also the highest DMA-throughput ones.
if [ "$CORNERS" = "1" ]; then
    fails=0
    DMA="+cpu_think=120 +acc_think=1 +pct_shared=60 +pct_short=85"
    BURST="+mem_stall=25 +mem_stall_len=150"
    ATOM="+pct_atomic=40 +pct_break=60 +pct_lock=50 +lrsc_gap=200 +pct_instr=30"
    corner () { # name link_vars plusargs
        local name=$1 mk=$2 pl=$3
        echo ""; echo "=== corner: $name ==="
        if ! ( eval "make sim BUILD=$BUILD N=$N M=$M $mk \
                  MAX_OPS=$OPS MAX_CYCLES=$CYCLES MAX_ERRORS=$ERRORS VERBOSE=$VERBOSE \
                  PLUSARGS='$pl'" 2>&1 | tee "logs/corner_${name}.log" | tail -4 ) ||
           ! grep -qE '^PASSED' "logs/corner_${name}.log"; then
            echo "!!! FAILED corner: $name"; fails=$((fails + 1))
        fi
    }
    corner mem_fast         ""                       "$DMA $BURST +mem_lat_min=1 +mem_lat_max=2"
    corner mem_fast_nostall ""                       "$DMA +mem_lat_min=1 +mem_lat_max=1 +mem_stall=0"
    corner mem_slow         ""                       "$DMA $BURST +mem_lat_min=200 +mem_lat_max=400"
    corner mem_nostall      ""                       "$DMA +mem_stall=0"
    corner mem_heavystall   ""                       "$DMA +mem_stall=50 +mem_stall_len=400"
    corner link_tight       "LINK_MIN=1 LINK_MAX=1"  "$DMA $BURST"
    corner link_wide        "LINK_MIN=1 LINK_MAX=60" "$DMA $BURST"
    corner no_backpressure  ""                       "$DMA +stall_pct=0 +mem_stall=0 +mem_lat_min=1 +mem_lat_max=3"
    corner max_backpressure ""                       "$DMA +stall_pct=60 +mem_stall=40 +mem_stall_len=300"
    corner dma_long_only    ""                       "$DMA $BURST +pct_short=0 +dma_words=256"
    corner dma_only         ""                       "+cpu_think=4000 +acc_think=1 +pct_shared=60 $BURST"
    corner cpu_only         ""                       "+acc_think=100000 +cpu_think=2 $BURST"
    corner asic_mem         "MEM=asic"               "$DMA $BURST"
    corner ways_2_4         "L2_WAYS=2 LLC_WAYS=4"   "$DMA $BURST"
    corner ways_8_8         "L2_WAYS=8 LLC_WAYS=8"   "$DMA $BURST"
    corner real_geometry    "L2_SETS=1024 LLC_SETS=4096" "$DMA $BURST"
    corner unordered_llc    "UNORDERED_LLC_OUT=1"    "$DMA $BURST"
    corner atomics_lock     ""                       "$ATOM"
    corner recall_storm     ""                       "$DMA $BURST +hot_lines=32 +pct_hot=90"
    echo ""
    if [ "$fails" = "0" ]; then echo "corners passed"; else echo "corners: $fails failing"; fi
    exit $fails
fi

if [ "$SWEEP" = "1" ]; then
    fails=0
    for cfg in "1 0" "2 0" "4 0" "8 0" "4 1" "4 2" "4 4" "4 8"; do
        set -- $cfg
        for seed in 1 7 991; do
            if ! run_one "$1" "$2" "$seed"; then
                echo "!!! FAILED: N=$1 M=$2 seed=$seed"
                fails=$((fails + 1))
            fi
            if ! run_one "$1" "$2" "$seed" "$ATOM_STRESS" "_atom"; then
                echo "!!! FAILED: N=$1 M=$2 seed=$seed atomic-stress"
                fails=$((fails + 1))
            fi
            if [ "$2" != "0" ]; then
                if ! run_one "$1" "$2" "$seed" "$DMA_STRESS" "_dma"; then
                    echo "!!! FAILED: N=$1 M=$2 seed=$seed dma-stress"
                    fails=$((fails + 1))
                fi
            fi
        done
    done
    echo ""
    if [ "$fails" = "0" ]; then echo "sweep passed"; else echo "sweep: $fails failing configurations"; fi
    exit $fails
fi

run_one "$N" "$M" "$SEED"

# Copyright (c) 2011-2026 Columbia University, System Level Design Group
# SPDX-License-Identifier: Apache-2.0
#
# Standalone randomized simulation of N L2 caches + 1 LLC + M accelerators.
# Same Xcelium flow as accelerators/rtl/gemm_rtl/hw/tb.
#
#   make sim                       2 L2, 1 ACC, default seed
#   make sim N=4 M=2 SEED=1234     4 L2, 2 ACC
#   make sim N=8 M=4 MAX_OPS=500000 VERBOSE=1
#   make long N=4 M=2              a long soak run
#   make sweep                     a handful of N/M/seed combinations
#   make gui N=2 M=1               SimVision
#   make clean
#
# Xcelium must be on PATH. On this host:
#   export PATH=/software/cadence-2025-09/XCELIUM2503/tools/bin:$PATH
#   export LM_LICENSE_FILE=5280@cadence.webstore.illinois.edu
#   export CDS_AUTO_64BIT=ALL      # without this xmsim cannot load its RNG lib

SIMTOP ?= esp_caches_tb
BUILD  ?= sim_build

# --- design size ---------------------------------------------------------
# N   number of L2 caches / CPU agents (1..16)
# M   number of accelerator DMA agents
# L2_SETS >= 128 and LLC_SETS >= 512, see tb/cache_cfg.svh
# MEM bram = FPGA localmem path, asic = behavioural SRAM path
N        ?= 2
M        ?= 1
L2_WAYS  ?= 4
L2_SETS  ?= 128
LLC_WAYS ?= 16
LLC_SETS ?= 512
MEM      ?= bram

# --- run knobs (plusargs, no recompile needed) ---------------------------
SEED       ?= 1
MAX_OPS    ?= 20000
MAX_CYCLES ?= 200000000
MAX_ERRORS ?= 20
VERBOSE    ?= 0
PLUSARGS   ?=

RUNARGS  = +seed=$(SEED) +max_ops=$(MAX_OPS) +max_cycles=$(MAX_CYCLES)
RUNARGS += +max_errors=$(MAX_ERRORS) +verbose=$(VERBOSE) $(PLUSARGS)

# --- sources -------------------------------------------------------------
L2_RTL  = ../l2/rtl
LLC_RTL = ../llc/rtl
COMMON  = ../common

SRCS  = $(COMMON)/rtl/interface_controller.sv
SRCS += $(L2_RTL)/l2_interface_defs.sv
SRCS += $(L2_RTL)/l2_interfaces.sv
SRCS += $(L2_RTL)/l2_regs.sv
SRCS += $(L2_RTL)/l2_reqs.sv
SRCS += $(L2_RTL)/l2_bufs.sv
SRCS += $(L2_RTL)/l2_lookup.sv
SRCS += $(L2_RTL)/l2_write_word.sv
SRCS += $(L2_RTL)/l2_input_decoder.sv
SRCS += $(L2_RTL)/l2_fsm.sv
SRCS += $(LLC_RTL)/llc_interface_defs.sv
SRCS += $(LLC_RTL)/llc_interfaces.sv
SRCS += $(LLC_RTL)/llc_regs.sv
SRCS += $(LLC_RTL)/llc_bufs.sv
SRCS += $(LLC_RTL)/pri_enc_half.sv
SRCS += $(LLC_RTL)/pri_enc.sv
SRCS += $(LLC_RTL)/llc_lookup_way.sv
SRCS += $(LLC_RTL)/llc_input_decoder.sv
SRCS += $(LLC_RTL)/llc_update.sv
SRCS += $(LLC_RTL)/llc_process_request.sv

ifeq ($(MEM),bram)
SRCS += tb_bram_models.sv
SRCS += $(L2_RTL)/l2_localmem.sv
SRCS += $(LLC_RTL)/llc_localmem.sv
MEMDEF = -define XILINX_FPGA
else
SRCS += tb_sram_behav.sv
SRCS += $(L2_RTL)/l2_localmem_asic.sv
SRCS += $(LLC_RTL)/llc_localmem_asic.sv
MEMDEF =
endif

SRCS += $(L2_RTL)/l2_core.sv
SRCS += $(L2_RTL)/l2_rtl_top.sv
SRCS += $(LLC_RTL)/llc_core.sv
SRCS += $(LLC_RTL)/llc_rtl_top.sv
SRCS += tb_link.sv
SRCS += tb_merge.sv
SRCS += esp_caches_tb.sv

# Paths are relative to $(BUILD), where xmvlog runs. tb/ must come before
# common/defs so that tb/cache_cfg.svh is the one cache_consts.svh picks up
# (l2/ and llc/ each ship a partial copy under the same include guard).
INCDIRS  = -incdir .. -incdir ../$(COMMON)/defs

LINK_MIN ?= 1
LINK_MAX ?= 12
# 1 = let a response overtake a forward on the way to an L2; see esp_caches_tb.sv
UNORDERED_LLC_OUT ?= 0

DEFS  = -define ESP_TB_N_CPU=$(N) -define ESP_TB_N_ACC=$(M)
DEFS += -define ESP_TB_LINK_MIN=$(LINK_MIN) -define ESP_TB_LINK_MAX=$(LINK_MAX)
ifeq ($(UNORDERED_LLC_OUT),1)
DEFS += -define ESP_TB_UNORDERED_LLC_OUT
endif
DEFS += -define L2_WAYS=$(L2_WAYS) -define L2_SETS=$(L2_SETS)
DEFS += -define LLC_WAYS=$(LLC_WAYS) -define LLC_SETS=$(LLC_SETS)
DEFS += $(MEMDEF)

XMLOGOPT  += -sv -nocopyright -linedebug $(INCDIRS) $(DEFS)
XMELABOPT += -nocopyright -access +rwc -timescale 1ns/1ps -notimingchecks
XMELABOPT += -nowarn CUVWSP -nowarn RECOME -nowarn ZROMCW -nowarn CUVMPW
XMSIMOPT  += -nocopyright -input xmsim.in

.PHONY: sim gui compile long sweep clean

$(BUILD)/cds.lib:
	@mkdir -p $(BUILD)/worklib
	@echo "DEFINE worklib ./worklib" > $@

$(BUILD)/hdl.var: $(BUILD)/cds.lib
	@echo "DEFINE WORK worklib" > $@

$(BUILD)/xmsim.in:
	@echo "run" > $@
	@echo "exit" >> $@

compile: $(BUILD)/hdl.var $(BUILD)/xmsim.in $(SRCS) cache_cfg.svh tb_defs.svh
	@cd $(BUILD) && \
	for f in $(SRCS); do \
		echo "  xmvlog $$f"; \
		xmvlog $(XMLOGOPT) ../$$f || exit 1; \
	done && \
	echo "  xmelab $(SIMTOP)  (N=$(N) M=$(M) L2 $(L2_SETS)x$(L2_WAYS) LLC $(LLC_SETS)x$(LLC_WAYS) mem=$(MEM))" && \
	xmelab $(XMELABOPT) worklib.$(SIMTOP)

sim: compile
	@cd $(BUILD) && xmsim $(XMSIMOPT) $(RUNARGS) worklib.$(SIMTOP)

gui: compile
	@cd $(BUILD) && xmsim -nocopyright -gui $(RUNARGS) worklib.$(SIMTOP)

# a soak run: many operations, occasional progress prints
long:
	@$(MAKE) sim N=$(N) M=$(M) L2_SETS=$(L2_SETS) LLC_SETS=$(LLC_SETS) \
		SEED=$(SEED) MAX_OPS=2000000 MAX_CYCLES=4000000000 VERBOSE=1 \
		MAX_ERRORS=$(MAX_ERRORS) PLUSARGS="$(PLUSARGS)"

# a matrix of N/M/seed combinations lives in run.sh, which reports pass/fail
sweep:
	@./run.sh --sweep

clean:
	rm -rf $(BUILD) INCA_libs xcelium.d *.log *.history .simvision waves.shm *.diag *.err

# =============================================================================
# Makefile — simulador Verilator do Supernova Core
#   make            -> build/obj_dir/Vsupernova_core (sem co-simulação)
#   make COSIM=1    -> com co-simulação lockstep Spike (libriscv)
# =============================================================================
ROOT      := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../..)
RTL       := $(ROOT)/rtl
RISCV     ?= /opt/riscv
VERILATOR ?= $(RISCV)/bin/verilator
COSIM     ?= 0
NCORES    ?= 1
OUT       ?= $(ROOT)/build/sim$(if $(filter 1,$(COSIM)),_cosim,)$(if $(filter-out 1,$(NCORES)),_smp$(NCORES),)

SRCS := $(RTL)/common/supernova_pkg.sv \
        $(RTL)/common/supernova_csr.sv \
        $(RTL)/frontend/supernova_rvc_expander.sv \
        $(RTL)/frontend/supernova_decoder.sv \
        $(RTL)/frontend/supernova_fetch.sv \
        $(RTL)/cache/supernova_icache.sv \
        $(RTL)/memory/supernova_tlb.sv \
        $(RTL)/memory/supernova_pma.sv \
        $(RTL)/memory/supernova_pmp.sv \
        $(RTL)/memory/supernova_ptw.sv \
        $(RTL)/backend/supernova_lsu.sv \
        $(RTL)/backend/supernova_rename.sv \
        $(RTL)/backend/supernova_iq.sv \
        $(RTL)/backend/supernova_div.sv \
        $(RTL)/fpu/supernova_fpu.sv \
        $(RTL)/core/supernova_core.sv \
        $(RTL)/cluster/supernova_interconnect.sv \
        $(RTL)/cluster/supernova_cluster.sv

CPP := $(abspath supernova_sim.cpp)
ifeq ($(COSIM),1)
CPP    += $(abspath cosim_spike.cpp)
CFLAGS := -O2 -std=c++17 -I$(RISCV)/include -DCOSIM
LDFLAGS:= -L$(RISCV)/lib -Wl,-rpath,$(RISCV)/lib -lriscv -lsoftfloat -ldisasm -lfesvr -ldl -lpthread
else
CPP    += $(abspath cosim_stub.cpp)
CFLAGS := -O2 -std=c++17
LDFLAGS:= -lpthread
endif

CFLAGS += $(EXTRA_CFLAGS) -DNCORES=$(NCORES)
PROF   ?= 0
FST    ?= 0
ifeq ($(FST),1)
PROF_VFLAGS += --trace-fst --trace-structs
endif
ifeq ($(PROF),1)
CFLAGS  += -pg
LDFLAGS += -pg
PROF_VFLAGS := --prof-cfuncs
endif
VFLAGS := --cc --exe --build -j 16 -O3 $(THREADS_FLAGS) --x-assign fast --x-initial fast \
          --top-module supernova_cluster -GNUM_CORES=$(NCORES) -Wno-fatal -Wno-WIDTH -Wno-UNUSED \
          -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-CASEINCOMPLETE \
          $(PROF_VFLAGS) -CFLAGS "$(CFLAGS)" -LDFLAGS "$(LDFLAGS)" --Mdir $(OUT)

all: $(OUT)/Vsupernova_cluster

$(OUT)/Vsupernova_cluster: $(SRCS) $(CPP) cosim.h
	$(VERILATOR) $(VFLAGS) $(SRCS) $(CPP)

lint:
	$(VERILATOR) --lint-only -Wall --top-module supernova_cluster $(SRCS)

clean:
	rm -rf $(ROOT)/build/sim $(ROOT)/build/sim_cosim $(ROOT)/build/sim_smp*

.PHONY: all lint clean

# -----------------------------------------------------------------------------
# Top AXI4 (supernova_axi_top) com escravo AXI em C++ — valida a ponte AXI
#   make axi [NCORES=n]
# -----------------------------------------------------------------------------
AXI_OUT ?= $(ROOT)/build/sim_axi$(if $(filter-out 1,$(NCORES)),_smp$(NCORES),)
AXI_SRCS := $(SRCS) $(RTL)/wrapper/supernova_axi_bridge.sv $(RTL)/wrapper/supernova_axi_top.sv
AXI_PMA  := -GPMA_BASE="448'h80000000000000100000000000000c000000000000020000000000000010000000000000001000" -GPMA_SIZE="448'h100000000000000000010000000000400000000000000100000000000000100000000000001000" -GPMA_ATTR="24'h3924d"

axi: $(AXI_OUT)/Vsupernova_axi_top

$(AXI_OUT)/Vsupernova_axi_top: $(AXI_SRCS) supernova_axi_sim.cpp soc_model.h
	$(VERILATOR) --cc --exe --build -j 16 -O3 --x-assign fast --x-initial fast \
	  --top-module supernova_axi_top -GNUM_CORES=$(NCORES) -GTIMER_DIV=100 $(AXI_PMA) \
	  -Wno-fatal -Wno-WIDTH -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY \
	  -Wno-CASEINCOMPLETE -CFLAGS "-O2 -std=c++17 -DNCORES=$(NCORES)" -LDFLAGS -lpthread \
	  --Mdir $(AXI_OUT) $(AXI_SRCS) $(abspath supernova_axi_sim.cpp)

.PHONY: axi

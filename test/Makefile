# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v host_bridge.v seq.v kit.v xpool.v pool.v router.v cfg_store.v blk_baud.v blk_edge.v blk_sampler.v blk_bitcnt.v blk_shift.v blk_fifo.v blk_pattern.v blk_crc.v blk_nrzi.v blk_stuff.v blk_biphase.v blk_pulse.v blk_lut.v blk_fault.v sram_bb.v

# Behavioural model of the IHP SRAM macro (RTL and gate level simulation).
# SIM also skips the macro's blackbox declaration in src/sram_bb.v.
SRAM_MODEL = $(PWD)/sram_model/RM_IHPSG13_1P_1024x16_c2_bm_bist.v $(PWD)/sram_model/RM_IHPSG13_1P_512x32_c2_bm_bist.v $(PWD)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS += -DFUNCTIONAL -DSIM -I$(SRC_DIR)

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
# Cell models for the PDK in $(PDK) (ihp-sg13cmos5l or ihp-sg13g2), e.g. sg13cmos5l_stdcell.v
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim

# Protocol flow: weavec compile + static checks, the whole-chip Python model (L1), then the generic RTL test.
#   make proto P=uart [D="period=48"]
.PHONY: proto
proto:
	python3 ../sw/weavec/weavec.py $(P) $(addprefix -D ,$(D)) -o build/proto
	python3 ../sw/model/run_proto.py $(P) $(addprefix -D ,$(D))
	rm -f results_proto.xml
	$(MAKE) -B COCOTB_TEST_MODULES=test_proto COCOTB_RESULTS_FILE=results_proto.xml PROTO=$(P) PROTO_D="$(D)"
	python3 -m cocotb_tools.check_results results_proto.xml

# Python whole-chip model only (L1), and RTL vs model pin trace (every pin, every clock).
#   make proto-model P=spi      make proto-trace P=spi
.PHONY: proto-model proto-trace
proto-model:
	python3 ../sw/model/run_proto.py $(P) $(addprefix -D ,$(D))
proto-trace:
	rm -f results_trace.xml
	$(MAKE) -B COCOTB_TEST_MODULES=test_proto_trace COCOTB_RESULTS_FILE=results_trace.xml PROTO=$(P) PROTO_D="$(D)"
	python3 -m cocotb_tools.check_results results_trace.xml

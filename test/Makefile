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
ifeq ($(BINARY_POWERUP_DIR),)
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
else
COMPILE_ARGS += -DWEAVE_BINARY_POWERUP -I$(BINARY_POWERUP_DIR)
VERILOG_SOURCES += $(BINARY_POWERUP_DIR)/udp.v $(BINARY_POWERUP_DIR)/stdcell.v
CUSTOM_COMPILE_DEPS += $(BINARY_POWERUP_DIR)/powerup.vh
endif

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

# One serial simulation for all selected profiles and their unfaulted controls.
#   make proto-fault P=uart [F=parity_flip] [D="period=48"] [GATES=yes]
FAULT_PYTHON ?= python3
.PHONY: proto-fault
proto-fault:
	+$(FAULT_PYTHON) fault_campaign.py "$(P)" --profile "$(F)" --params "$(D)" --make "$(MAKE)" --gates "$(GATES)"

# Python whole-chip model only (L1), and RTL vs model pin trace (every pin, every clock).
#   make proto-model P=spi      make proto-trace P=spi
.PHONY: proto-model proto-trace
proto-model:
	python3 ../sw/model/run_proto.py $(P) $(addprefix -D ,$(D))
proto-trace:
	rm -f results_trace.xml
	$(MAKE) -B COCOTB_TEST_MODULES=test_proto_trace COCOTB_RESULTS_FILE=results_trace.xml PROTO=$(P) PROTO_D="$(D)"
	python3 -m cocotb_tools.check_results results_trace.xml

# UART formats, independent pin timing, receive errors, and clock mismatch.
.PHONY: uart-check uart-slow-check
uart-check:
	$(MAKE) COCOTB_TEST_MODULES=test_uart COCOTB_RESULTS_FILE=results_uart.xml
	python3 -m cocotb_tools.check_results results_uart.xml

# The 300-baud case spans roughly two million 60 MHz core cycles.
uart-slow-check:
	$(MAKE) SIM=verilator SIM_BUILD=sim_build/uart_slow EXTRA_ARGS="--timing -Wno-fatal" \
		COCOTB_TEST_MODULES=test_uart_slow COCOTB_RESULTS_FILE=results_uart_slow.xml
	python3 -m cocotb_tools.check_results results_uart_slow.xml

# Full-duplex mode matrix with concurrent UART/I2C and FIFO backpressure.
.PHONY: spi-check
spi-check:
	$(MAKE) COCOTB_TEST_MODULES=test_spi COCOTB_RESULTS_FILE=results_spi.xml
	python3 -m cocotb_tools.check_results results_spi.xml

# External SCK at opposite core phases, plus both flash turnaround widths.
.PHONY: spi-family-check
spi-family-check:
	set -e; for mode in 0 1 2 3; do for phase in 1 16665; do \
		result=results_spi_target_$${mode}_$${phase}.xml; \
		$(MAKE) COCOTB_TEST_MODULES=test_proto COCOTB_RESULTS_FILE=$$result PROTO=spi_target \
			PROTO_D="mode=$$mode bits=32 msb=$$((mode % 2)) phase_ps=$$phase"; \
		python3 -m cocotb_tools.check_results $$result; \
	done; done
	set -e; for width in 2 4; do \
		result=results_spi_flash_$$width.xml; \
		$(MAKE) COCOTB_TEST_MODULES=test_proto COCOTB_RESULTS_FILE=$$result PROTO=spi_flash_read PROTO_D="width=$$width"; \
		python3 -m cocotb_tools.check_results $$result; \
	done
	$(MAKE) COCOTB_TEST_MODULES=test_sync_family COCOTB_RESULTS_FILE=results_sync_family.xml
	python3 -m cocotb_tools.check_results results_sync_family.xml

# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
# asic_ring.v / asic_loops.v (the real rings and TRNG loops, combinational loops of cells) are replaced in
# RTL simulation by the models test/asic_ring_sim.v / test/asic_loops_sim.v; asic_cells.v compiles
# behavioural (no PDK define) for the challenge buffers
PROJECT_SOURCES = tt_um_dsx99_ro_puf.v asic_ctrl.v asic_uart.v asic_spi.v asic_meas.v asic_tsrc.v asic_counter.v \
                  asic_ring_array.v asic_cells.v

# Ring counts (PUF_N7 / PUF_N15) come from src/config.json VERILOG_DEFINES, the same values the
# hardening uses; test.py reads them from there too.
PUF_DEFS := $(shell python3 -c "import json; print(' '.join('-D' + d for d in json.load(open('$(SRC_DIR)/config.json'))['VERILOG_DEFINES'] if d.startswith('PUF_') and '=' in d))")

# test.py skips the ring-running tests in gate-level simulation (zero-delay ring loops)
export GATES

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES)) $(PWD)/asic_ring_sim.v $(PWD)/asic_loops_sim.v
COMPILE_ARGS    += $(PUF_DEFS) -I$(PWD) -Wno-timescale

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DUSE_POWER_PINS
COMPILE_ARGS    += -DSIM
COMPILE_ARGS    += -DUNIT_DELAY=\#1
VERILOG_SOURCES += $(PDK_ROOT)/sky130A/libs.ref/sky130_fd_sc_hd/verilog/primitives.v
VERILOG_SOURCES += $(PDK_ROOT)/sky130A/libs.ref/sky130_fd_sc_hd/verilog/sky130_fd_sc_hd.v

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

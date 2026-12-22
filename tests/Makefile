# Makefile for z486 testing
#
# Builds and runs instruction, protected-mode, cache, x87, and timing tests for the z486 core

# Paths
Z486_DIR := ..
VERILATOR := verilator

# Source files
X87_DIR := $(Z486_DIR)/x87
X87_REF_DIR := x87_reference
X87_UCODE_GEN := $(X87_DIR)/x87_ucode.svh \
			$(X87_DIR)/x87_ucode.mif \
			$(X87_DIR)/x87_ucode.mem \
			$(X87_DIR)/x87_entries.svh
X87_COMMAND_GEN := $(X87_DIR)/x87_command_decode.svh \
			$(X87_DIR)/x87_command_decode.mif
X87_LOGEXP_GEN := $(X87_DIR)/x87_logexp_tables.svh \
			$(X87_DIR)/x87_logexp_tables.mif
X87_POLY_GEN := $(X87_DIR)/x87_poly_rom.svh
X87_GEN := $(X87_UCODE_GEN) $(X87_COMMAND_GEN) $(X87_LOGEXP_GEN) $(X87_POLY_GEN)
X87_RTL := $(X87_DIR)/x87_pkg.sv \
			$(X87_DIR)/x87_ucode_pkg.sv \
			$(X87_DIR)/x87_ucode_rom.sv \
			$(X87_DIR)/x87_sequencer.sv \
			$(X87_DIR)/x87_executor.sv \
			$(X87_DIR)/x87_fp_div.sv \
			$(X87_DIR)/x87_fp_mul.sv \
			$(X87_DIR)/x87_fp_add.sv \
			$(X87_DIR)/x87_transfer_fifo.sv \
			$(X87_DIR)/x87_command_rom.sv \
			$(X87_DIR)/x87_control.sv

RTL_SRCS := $(Z486_DIR)/z486_pkg.sv \
			$(Z486_DIR)/z486_roms.sv \
			$(Z486_DIR)/cpu_throttle.sv \
			$(Z486_DIR)/dsp_mul.sv \
			$(Z486_DIR)/z486_eu2_sidecar.sv \
			$(Z486_DIR)/z486_eu3_x87.sv \
			$(Z486_DIR)/z486_btb_pf.sv \
			$(Z486_DIR)/z486_decoder.sv \
			$(Z486_DIR)/z486_mmu_arb.sv \
			$(Z486_DIR)/z486_prot_pm.sv \
			$(Z486_DIR)/memory.sv \
			$(Z486_DIR)/bus_unit.sv \
			$(Z486_DIR)/cache_unit.sv \
			$(Z486_DIR)/l1_cache.sv \
			$(Z486_DIR)/l1_icache.sv \
			$(Z486_DIR)/paging_tlb.sv \
			$(Z486_DIR)/paging_walker.sv \
			$(X87_RTL) \
			$(Z486_DIR)/z486.sv

RTL_DEPS := $(Z486_DIR)/z486_types.svh \
			$(Z486_DIR)/z486_platform.svh \
			$(Z486_DIR)/z486_prot_pm_rom.svh \
			$(Z486_DIR)/uop_defs.svh \
			$(Z486_DIR)/rom_entries.svh \
			$(Z486_DIR)/struct_op.svh \
			$(Z486_DIR)/dispatch_op.hex \
			$(Z486_DIR)/dispatch_grp.hex \
			$(Z486_DIR)/ucode.hex \
			$(X87_GEN) \
			$(X87_DIR)/x87_logexp_rom.sv

TB_SRCS := tb_z486.sv
CPP_SRCS := sim_main.cpp

# Verilator flags (common, no --top-module -- set per target)
VFLAGS_BASE := --timing
VFLAGS_BASE += -Wall -Wno-fatal -Wno-TIMESCALEMOD -Wno-VARHIDDEN
VFLAGS_BASE += -Wno-UNOPTFLAT -Wno-SYNCASYNCNET -Wno-LATCH -Wno-MULTIDRIVEN
VFLAGS_BASE += -Wno-CASEINCOMPLETE -Wno-WIDTH -Wno-UNUSED -Wno-UNDRIVEN
VFLAGS_BASE += -DZ486_ROM_DIR='"$(abspath $(Z486_DIR))"'
VFLAGS_BASE += -cc --exe
VFLAGS_BASE += -O3
VFLAGS_BASE += --build
VFLAGS_BASE += -j 0
VFLAGS_BASE += -I$(Z486_DIR)
VFLAGS_BASE += -I$(X87_DIR)
VFLAGS_BASE += -I$(X87_REF_DIR)
VFLAGS_BASE += -CFLAGS "-std=c++14 -O3"

# With VCD trace support (singlestep tests -- short runs, need waveforms)
VFLAGS := $(VFLAGS_BASE) --trace --trace-structs
# With FST trace (test386 -- millions of cycles, FST is compact)
VFLAGS_FST := $(VFLAGS_BASE) --trace-fst
# Without trace (default unit tests and snapshot replay)
VFLAGS_NOTRACE := $(VFLAGS_BASE)

# test386 testbench sources
TB386_SRCS := tb_test386.sv
CPP386_SRCS := sim_main_test386.cpp

# protected mode testbench sources
TB_PROT_SRCS := tb_protected_mode.sv
CPP_PROT_SRCS := sim_main_protected_mode.cpp
CPP_QUAKE_SNAPSHOT_SRCS := sim_main_quake_snapshot.cpp

# Unit test sources
TB_L1_SRCS := tb_l1_cache.sv
CPP_L1_SRCS := sim_main_l1_cache.cpp
TB_L1I_SRCS := tb_l1_icache.sv
CPP_L1I_SRCS := sim_main_l1_icache.cpp
TB_MEMORY_ORDER_SRCS := tb_memory_order.sv
CPP_MEMORY_ORDER_SRCS := sim_main_memory_order.cpp
TB_X87_SEQ_SRCS := tb_x87_sequencer.sv
CPP_X87_SEQ_SRCS := sim_main_x87_sequencer.cpp
TB_X87_EXECUTOR_SRCS := tb_x87_executor.sv
CPP_X87_EXECUTOR_SRCS := sim_main_x87_executor.cpp
TB_X87_TESTFLOAT_SRCS := tb_x87_testfloat.sv
CPP_X87_TESTFLOAT_SRCS := sim_main_x87_testfloat.cpp
TB_X87_CORE_SRCS := tb_x87_core.sv
CPP_X87_CORE_SRCS := sim_main_x87_core.cpp
TB_X87_FIFO_SRCS := tb_x87_transfer_fifo.sv
CPP_X87_FIFO_SRCS := sim_main_x87_transfer_fifo.cpp

# Targets
.PHONY: all build roms test test-simple test-full test-386 test-protected \
        test-l1-cache test-l1-icache test-memory-order test-shared-mailbox \
        test-x87-sequencer test-x87-executor test-x87-testfloat test-x87-fifo \
        test-x87-core test-x87-integration test-x87-integer timing dhrystone clean help

all: build

# Build primary testbenches
build: obj_dir/Vtb_z486 obj_dir/Vtb_protected_mode

roms:
	python3 $(Z486_DIR)/scripts/sync_roms.py

obj_dir/Vtb_z486: $(RTL_SRCS) $(RTL_DEPS) $(TB_SRCS) $(CPP_SRCS)
	@echo "Building z486 testbench with Verilator..."
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS) --top-module tb_z486 $(TB_SRCS) $(RTL_SRCS) $(CPP_SRCS)
	@echo "Build complete: obj_dir/Vtb_z486"

obj_dir/Vtb_protected_mode: $(RTL_SRCS) $(RTL_DEPS) $(TB_PROT_SRCS) $(CPP_PROT_SRCS)
	@echo "Building protected mode testbench with Verilator..."
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS) --top-module tb_protected_mode $(TB_PROT_SRCS) $(RTL_SRCS) $(CPP_PROT_SRCS)
	@echo "Build complete: obj_dir/Vtb_protected_mode"

obj_dir_x87/Vtb_protected_mode: $(RTL_SRCS) $(RTL_DEPS) $(TB_PROT_SRCS) $(CPP_PROT_SRCS)
	@echo "Building x87-enabled protected mode testbench with Verilator..."
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS) --Mdir obj_dir_x87 -GENABLE_X87=1 --top-module tb_protected_mode \
		$(TB_PROT_SRCS) $(RTL_SRCS) $(CPP_PROT_SRCS)
	@echo "Build complete: obj_dir_x87/Vtb_protected_mode"

obj_dir_quake/Vtb_protected_mode: $(RTL_SRCS) $(RTL_DEPS) $(TB_PROT_SRCS) $(CPP_QUAKE_SNAPSHOT_SRCS)
	@echo "Building 64MB workload snapshot replay..."
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS_NOTRACE) --Mdir obj_dir_quake \
		-GENABLE_X87=1 -GMEM_SIZE=67108864 --top-module tb_protected_mode \
		$(TB_PROT_SRCS) $(RTL_SRCS) $(CPP_QUAKE_SNAPSHOT_SRCS)
	@echo "Build complete: obj_dir_quake/Vtb_protected_mode"

obj_dir_quake_trace/Vtb_protected_mode: $(RTL_SRCS) $(RTL_DEPS) $(TB_PROT_SRCS) $(CPP_QUAKE_SNAPSHOT_SRCS)
	@echo "Building trace-enabled 64MB workload snapshot replay..."
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS_FST) --Mdir obj_dir_quake_trace \
		-GENABLE_X87=1 -GMEM_SIZE=67108864 --top-module tb_protected_mode \
		$(TB_PROT_SRCS) $(RTL_SRCS) $(CPP_QUAKE_SNAPSHOT_SRCS)
	@echo "Build complete: obj_dir_quake_trace/Vtb_protected_mode"

# Replay ordinary workloads with the shared-mailbox cache policy enabled.
obj_dir_quake_shared/Vtb_protected_mode: $(RTL_SRCS) $(RTL_DEPS) $(TB_PROT_SRCS) $(CPP_QUAKE_SNAPSHOT_SRCS) Makefile
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS_NOTRACE) --Mdir obj_dir_quake_shared \
		-GENABLE_X87=1 -GENABLE_SHARED_MAILBOX=1 -GMEM_SIZE=67108864 \
		--top-module tb_protected_mode $(RTL_SRCS) $(TB_PROT_SRCS) $(CPP_QUAKE_SNAPSHOT_SRCS)

obj_dir_x87_int/Vtb_z486: $(RTL_SRCS) $(RTL_DEPS) $(TB_SRCS) $(CPP_SRCS)
	@echo "Building x87-enabled integer testbench with Verilator..."
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS) --Mdir obj_dir_x87_int -GENABLE_X87=1 --top-module tb_z486 \
		$(TB_SRCS) $(RTL_SRCS) $(CPP_SRCS)
	@echo "Build complete: obj_dir_x87_int/Vtb_z486"

obj_dir/Vtb_test386: $(RTL_SRCS) $(RTL_DEPS) $(TB386_SRCS) $(CPP386_SRCS)
	@echo "Building test386 testbench with Verilator..."
	cp -f $(Z486_DIR)/*.hex .
	$(VERILATOR) $(VFLAGS_FST) --top-module tb_test386 $(TB386_SRCS) $(RTL_SRCS) $(CPP386_SRCS)
	@echo "Build complete: obj_dir/Vtb_test386"

obj_dir/Vtb_l1_cache: $(Z486_DIR)/l1_cache.sv $(TB_L1_SRCS) $(CPP_L1_SRCS)
	@echo "Building L1 cache unit test with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --top-module tb_l1_cache $(TB_L1_SRCS) $(Z486_DIR)/l1_cache.sv $(CPP_L1_SRCS)
	@echo "Build complete: obj_dir/Vtb_l1_cache"

obj_dir/Vtb_l1_icache: $(Z486_DIR)/l1_icache.sv $(TB_L1I_SRCS) $(CPP_L1I_SRCS)
	@echo "Building L1 instruction cache unit test with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --top-module tb_l1_icache $(TB_L1I_SRCS) $(Z486_DIR)/l1_icache.sv $(CPP_L1I_SRCS)
	@echo "Build complete: obj_dir/Vtb_l1_icache"

obj_dir/Vtb_memory_order: $(Z486_DIR)/memory.sv $(Z486_DIR)/bus_unit.sv $(Z486_DIR)/cache_unit.sv $(Z486_DIR)/l1_cache.sv $(Z486_DIR)/l1_icache.sv $(TB_MEMORY_ORDER_SRCS) $(CPP_MEMORY_ORDER_SRCS)
	@echo "Building memory ordering unit test with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --top-module tb_memory_order $(TB_MEMORY_ORDER_SRCS) \
		$(Z486_DIR)/memory.sv $(Z486_DIR)/bus_unit.sv $(Z486_DIR)/cache_unit.sv $(Z486_DIR)/l1_cache.sv $(Z486_DIR)/l1_icache.sv $(CPP_MEMORY_ORDER_SRCS)
	@echo "Build complete: obj_dir/Vtb_memory_order"

$(X87_UCODE_GEN): $(X87_DIR)/build_x87_microcode.py
	cd $(X87_DIR) && ./build_x87_microcode.py

$(X87_COMMAND_GEN): $(X87_DIR)/build_x87_command_decode.py
	cd $(X87_DIR) && ./build_x87_command_decode.py

$(X87_LOGEXP_GEN): $(X87_DIR)/build_x87_logexp_tables.py
	cd $(X87_DIR) && ./build_x87_logexp_tables.py

obj_dir/Vtb_x87_sequencer: $(X87_DIR)/x87_ucode.svh $(X87_DIR)/x87_entries.svh \
		$(X87_DIR)/x87_ucode_pkg.sv $(X87_DIR)/x87_ucode_rom.sv \
		$(X87_DIR)/x87_sequencer.sv $(TB_X87_SEQ_SRCS) $(CPP_X87_SEQ_SRCS)
	@echo "Building x87 sequencer unit test with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --top-module tb_x87_sequencer \
		$(X87_DIR)/x87_ucode_pkg.sv $(TB_X87_SEQ_SRCS) \
		$(X87_DIR)/x87_ucode_rom.sv $(X87_DIR)/x87_sequencer.sv \
		$(CPP_X87_SEQ_SRCS)
	@echo "Build complete: obj_dir/Vtb_x87_sequencer"

obj_dir/Vtb_x87_executor: $(X87_DIR)/x87_ucode.svh $(X87_DIR)/x87_entries.svh \
		$(X87_DIR)/x87_pkg.sv $(X87_REF_DIR)/x87_roundint.sv \
		$(X87_REF_DIR)/x87_addsub.sv $(X87_REF_DIR)/x87_mul.sv \
		$(X87_REF_DIR)/x87_divsqrt.sv \
		$(X87_DIR)/x87_ucode_pkg.sv $(X87_DIR)/x87_ucode_rom.sv \
		$(X87_DIR)/x87_sequencer.sv $(X87_DIR)/x87_executor.sv \
		$(TB_X87_EXECUTOR_SRCS) $(CPP_X87_EXECUTOR_SRCS)
	@echo "Building x87 executor unit test with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --top-module tb_x87_executor \
		$(X87_DIR)/x87_pkg.sv $(X87_DIR)/x87_ucode_pkg.sv \
		$(TB_X87_EXECUTOR_SRCS) $(X87_REF_DIR)/x87_roundint.sv \
		$(X87_REF_DIR)/x87_addsub.sv $(X87_REF_DIR)/x87_mul.sv \
		$(X87_REF_DIR)/x87_divsqrt.sv \
		$(X87_DIR)/x87_ucode_rom.sv $(X87_DIR)/x87_sequencer.sv \
		$(X87_DIR)/x87_executor.sv $(CPP_X87_EXECUTOR_SRCS)
	@echo "Build complete: obj_dir/Vtb_x87_executor"

obj_dir_x87_testfloat/Vtb_x87_testfloat: \
		$(X87_DIR)/x87_ucode.svh $(X87_DIR)/x87_entries.svh \
		$(X87_DIR)/x87_pkg.sv \
		$(X87_DIR)/x87_ucode_pkg.sv $(X87_DIR)/x87_ucode_rom.sv \
		$(X87_DIR)/x87_sequencer.sv $(X87_DIR)/x87_executor.sv \
		$(TB_X87_TESTFLOAT_SRCS) $(CPP_X87_TESTFLOAT_SRCS)
	@echo "Building x87 TestFloat testbench with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --Mdir obj_dir_x87_testfloat \
		--top-module tb_x87_testfloat \
		$(X87_DIR)/x87_pkg.sv $(X87_DIR)/x87_ucode_pkg.sv \
		$(TB_X87_TESTFLOAT_SRCS) \
		$(X87_DIR)/x87_ucode_rom.sv $(X87_DIR)/x87_sequencer.sv \
		$(X87_DIR)/x87_executor.sv $(CPP_X87_TESTFLOAT_SRCS)
	@echo "Build complete: obj_dir_x87_testfloat/Vtb_x87_testfloat"

obj_dir_x87_core/Vtb_x87_core: $(X87_DIR)/x87_ucode.svh \
		$(X87_DIR)/x87_entries.svh $(X87_DIR)/x87_pkg.sv \
		$(X87_DIR)/x87_ucode_pkg.sv \
		$(X87_DIR)/x87_ucode_rom.sv $(X87_DIR)/x87_sequencer.sv \
		$(X87_DIR)/x87_executor.sv \
		$(X87_DIR)/x87_fp_div.sv $(X87_DIR)/x87_fp_mul.sv \
		$(X87_DIR)/x87_fp_add.sv \
		$(X87_DIR)/x87_transfer_fifo.sv \
		$(X87_DIR)/x87_command_rom.sv \
		$(X87_DIR)/x87_logexp_rom.sv \
		$(X87_DIR)/x87_control.sv $(TB_X87_CORE_SRCS) \
		$(CPP_X87_CORE_SRCS)
	@echo "Building x87 core unit test with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --Mdir obj_dir_x87_core \
		--top-module tb_x87_core $(TB_X87_CORE_SRCS) \
		$(X87_DIR)/x87_pkg.sv \
		$(X87_DIR)/x87_ucode_pkg.sv $(X87_DIR)/x87_ucode_rom.sv \
		$(X87_DIR)/x87_sequencer.sv $(X87_DIR)/x87_executor.sv \
		$(X87_DIR)/x87_fp_div.sv $(X87_DIR)/x87_fp_mul.sv \
		$(X87_DIR)/x87_fp_add.sv \
		$(X87_DIR)/x87_transfer_fifo.sv \
		$(X87_DIR)/x87_command_rom.sv \
		$(X87_DIR)/x87_control.sv \
		$(CPP_X87_CORE_SRCS)
	@echo "Build complete: obj_dir_x87_core/Vtb_x87_core"

obj_dir_x87_fifo/Vtb_x87_transfer_fifo: \
		$(X87_DIR)/x87_transfer_fifo.sv $(TB_X87_FIFO_SRCS) \
		$(CPP_X87_FIFO_SRCS)
	@echo "Building x87 transfer FIFO unit test with Verilator..."
	$(VERILATOR) $(VFLAGS_NOTRACE) --Mdir obj_dir_x87_fifo \
		--top-module tb_x87_transfer_fifo $(TB_X87_FIFO_SRCS) \
		$(X87_DIR)/x87_transfer_fifo.sv $(CPP_X87_FIFO_SRCS)
	@echo "Build complete: obj_dir_x87_fifo/Vtb_x87_transfer_fifo"

test: test-simple

# Run tests
test-simple: build
	@echo "Running z486 simple instruction tests..."
	./test_simple.py

test-full: build
	@echo "Running z486 full instruction tests..."
	./test_singlestep_real.py

test-protected: obj_dir/Vtb_protected_mode
	@echo "Running protected mode tests..."
	./test_protected_mode.py

test-386: obj_dir/Vtb_test386
	@echo "Running test386.asm..."
	./test386.py

test-l1-cache: obj_dir/Vtb_l1_cache
	@echo "Running L1 cache unit test..."
	./obj_dir/Vtb_l1_cache

test-l1-icache: obj_dir/Vtb_l1_icache
	@echo "Running L1 instruction cache unit test..."
	./obj_dir/Vtb_l1_icache

test-memory-order: obj_dir/Vtb_memory_order
	@echo "Running device/store ordering unit test..."
	./obj_dir/Vtb_memory_order

test-shared-mailbox: obj_dir_l1_shared/Vtb_l1_cache obj_dir_l1i_shared/Vtb_l1_icache
	./obj_dir_l1_shared/Vtb_l1_cache
	./obj_dir_l1i_shared/Vtb_l1_icache

obj_dir_l1_shared/Vtb_l1_cache: tb_l1_cache.sv ../l1_cache.sv sim_main_l1_cache.cpp
	$(VERILATOR) $(VFLAGS_NOTRACE) --Mdir obj_dir_l1_shared \
		-GENABLE_SHARED_MAILBOX=1 --top-module tb_l1_cache $^

obj_dir_l1i_shared/Vtb_l1_icache: tb_l1_icache.sv ../l1_icache.sv sim_main_l1_icache.cpp
	$(VERILATOR) $(VFLAGS_NOTRACE) --Mdir obj_dir_l1i_shared \
		-GENABLE_SHARED_MAILBOX=1 --top-module tb_l1_icache $^

test-x87-sequencer: obj_dir/Vtb_x87_sequencer
	@echo "Running x87 sequencer unit test..."
	./obj_dir/Vtb_x87_sequencer

test-x87-executor: obj_dir/Vtb_x87_executor
	@echo "Running x87 executor unit test..."
	./obj_dir/Vtb_x87_executor

TESTFLOAT_GEN ?= $(CURDIR)/../../qemu/subprojects/berkeley-testfloat-3/build/Linux-x86_64-GCC/testfloat_gen
X87_TESTFLOAT_CASES ?= 512

test-x87-testfloat: obj_dir_x87_testfloat/Vtb_x87_testfloat
	@echo "Running x87 arithmetic against Berkeley TestFloat..."
	./run_x87_testfloat.sh "$(TESTFLOAT_GEN)" \
		./obj_dir_x87_testfloat/Vtb_x87_testfloat \
		"$(X87_TESTFLOAT_CASES)"

test-x87-fifo: obj_dir_x87_fifo/Vtb_x87_transfer_fifo
	@echo "Running x87 transfer FIFO unit test..."
	./obj_dir_x87_fifo/Vtb_x87_transfer_fifo

test-x87-core: obj_dir_x87_core/Vtb_x87_core
	@echo "Running x87 core unit test..."
	./obj_dir_x87_core/Vtb_x87_core

test-x87-integration: obj_dir_x87/Vtb_protected_mode
	@echo "Running x87-enabled CPU protocol tests..."
	Z486_ENABLE_X87=1 Z486_TESTBENCH=$(CURDIR)/obj_dir_x87/Vtb_protected_mode ./test_protected_mode.py x87_protocol x87_env32 x87_arithmetic x87_m32_page_fault x87_heap32 x87_qemu_special x87_qemu_exceptions x87_off_sx x87_387_ops x87_trans_poly x87_bcd_alias x87_m80_multiply x87_store_rounding

test-x87-integer: obj_dir_x87_int/Vtb_z486
	@echo "Running integer regressions with x87 enabled..."
	Z486_TESTBENCH=$(CURDIR)/obj_dir_x87_int/Vtb_z486 ./test_simple.py --no-color
	Z486_TESTBENCH=$(CURDIR)/obj_dir_x87_int/Vtb_z486 ./test_singlestep_real.py --no-color
	Z486_TESTBENCH=$(CURDIR)/obj_dir_x87_int/Vtb_z486 ./test_singlestep_protected.py -nt

timing: obj_dir_x87/Vtb_protected_mode
	python3 run_timing.py $(TIMING_ARGS)

dhrystone:
	$(MAKE) -C dhrystone compare

# Clean build artifacts
clean:
	rm -rf obj_dir_x87_testfloat
	rm -rf obj_dir_x87_fifo
	rm -rf obj_dir_x87_core
	rm -rf obj_dir_x87
	rm -rf obj_dir_x87_int
	rm -rf obj_dir_quake
	rm -rf obj_dir_quake_trace
	rm -rf obj_dir_quake_shared
	rm -rf obj_dir_l1_shared
	rm -rf obj_dir_l1i_shared
	rm -rf obj_dir
	rm -f trace.fst trace.vcd
	rm -f result.txt
	rm -f *.hex

# Help
help:
	@echo "z486 Test Makefile"
	@echo "=================="
	@echo ""
	@echo "Targets:"
	@echo "  make build                 - Build primary testbenches with Verilator"
	@echo "  make roms                  - Regenerate microcode and dispatch ROMs"
	@echo "  make test-simple           - Run simple instruction tests"
	@echo "  make test-protected        - Run protected-mode regression tests"
	@echo "  make test-386              - Run test386.asm"
	@echo "  make test-l1-cache         - Run VIPT L1 data cache unit test"
	@echo "  make test-l1-icache        - Run L1 instruction cache unit test"
	@echo "  make test-memory-order     - Run device/store ordering unit test"
	@echo "  make test-shared-mailbox   - Run shared-mailbox cache policy tests"
	@echo "  make test-x87-core         - Run x87 state and transfer unit test"
	@echo "  make test-x87-testfloat    - Check arithmetic with Berkeley TestFloat"
	@echo "  make test-x87-integration  - Run x87-enabled CPU protocol tests"
	@echo "  make timing                - Run 65-kernel instruction & micro-kernel timing suite"
	@echo "  make dhrystone             - Run Dhrystone benchmark"
	@echo "  make clean                 - Remove build artifacts"
	@echo "  make help                  - Show this help message"

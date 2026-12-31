# BriansAGIOptimizer: build and verification.
#
#   make lint        Verilator lint of the whole die, all warnings (small configuration)
#   make lint-full   lint at full size: 128 HBM channels, 2.5 GiB of L3
#   make graph       both graph engines against a C++ reference model, random memory timing
#   make build       die simulator: 4 full cores, 4 HBM channels, 256 KiB of L3
#   make sw          C programs on the die: hello, smp_demo, graph_test
#   make isa         official riscv-tests on the die's cores (downloads them)
#   make synth       the engines through Yosys, to generic gates (pip install yowasp-yosys)
#   make test        lint, graph, sw, isa
#
# Needs Verilator 5, g++ (C++20) and riscv64-unknown-elf-gcc.

CPU := rtl/cpu/riscv_mclass_pkg.sv rtl/cpu/tage_predictor.sv rtl/cpu/fetch_10wide.sv rtl/cpu/decode_10wide.sv \
       rtl/cpu/rename_10wide.sv rtl/cpu/issue_queue.sv rtl/cpu/phys_regfile.sv rtl/cpu/exec_21pipe_engine.sv \
       rtl/cpu/rob_640.sv rtl/cpu/riscv_mclass_top.sv rtl/cpu/l1d_cache.sv rtl/cpu/l1i_cache.sv \
       rtl/cpu/mmu.sv rtl/cpu/riscv_soc_tile.sv rtl/cpu/cpu_cluster.sv
COMMON := rtl/common/reset_sync.sv rtl/common/hbm_queue.sv rtl/common/chip_fabric.sv rtl/common/plic.sv rtl/common/chip_periph.sv
ENGINES := rtl/agi/graph_builder.sv rtl/agi/graph_engine.sv rtl/agi/agi_ctrl.sv
RTL  := $(CPU) $(COMMON) rtl/agi/l3_slice.sv $(ENGINES) rtl/agi/agi_die.sv
DEFS := +define+BRV_RESET_PC=64\'h1000

# simulated configuration of the die
SIMP := -GNCH=4 -GL3_SETS=256 -GL3_WAYS=4 -GG_VCAP=512
SIMD := -DTB_NCH=4 -DTB_TW=3

JOBS    ?= 2
RVGCC   ?= riscv64-unknown-elf-gcc
RVFLAGS := -mabi=lp64 -mcmodel=medany -static -nostdlib -nostartfiles
RVTESTS_COMMIT := d11abcf43810c3f3abcb3e033d4b7de165cd07e7
# not applicable to these cores: no hardware breakpoints, fewer PMP address bits, no misaligned loads and stores
ISA_SKIP := rv64mi-p-breakpoint rv64mi-p-pmpaddr rv64ui-p-ma_data rv64ui-v-ma_data

GSIM := obj_graph/Vagi_ctrl
SIM  := obj_dir/Vagi_die

.PHONY: synth lint lint-full graph build sw isa isa-elfs test clean

lint:
	verilator --lint-only -Wall $(DEFS) -GNCH=4 -GL3_SETS=64 -GL3_WAYS=4 -GG_VCAP=1024 --top-module agi_die $(RTL)

lint-full:
	verilator --lint-only -Wall $(DEFS) --top-module agi_die $(RTL)

$(GSIM): $(ENGINES) tb/tb_graph.cpp
	verilator -O3 --cc --exe --build -j $(JOBS) --Mdir obj_graph -Wall -GVCAP=256 --top-module agi_ctrl \
	  $(ENGINES) tb/tb_graph.cpp -CFLAGS "-O2 -std=c++20 -DTB_LANES=4"

graph: $(GSIM)
	$(GSIM) +rounds=300 +seed=1
	$(GSIM) +rounds=300 +seed=2

$(SIM): $(RTL) tb/tb_die.cpp
	verilator -O2 --cc --exe --build -j $(JOBS) -Wno-fatal -Wno-lint -Wno-style $(DEFS) $(SIMP) \
	  --top-module agi_die $(RTL) tb/tb_die.cpp -CFLAGS "-O1 -std=c++20 $(SIMD)"

build: $(SIM)

build/sw/%.elf: sw/%.c sw/crt0.S sw/link.ld sw/brv.h sw/agi.h sw/graph.h
	mkdir -p build/sw
	$(RVGCC) -march=rv64im_zicsr_zifencei $(RVFLAGS) -O2 -ffreestanding -Wall -Wl,--no-warn-rwx-segments \
	  -T sw/link.ld sw/crt0.S $< -o $@

sw: $(SIM) build/sw/hello.elf build/sw/smp_demo.elf build/sw/graph_test.elf
	$(SIM) +elf=build/sw/hello.elf +elf=build/sw/smp_demo.elf +elf=build/sw/graph_test.elf +maxcycles=50000000

build/riscv-tests:
	git clone --recursive https://github.com/riscv-software-src/riscv-tests build/riscv-tests
	cd build/riscv-tests && git checkout -q $(RVTESTS_COMMIT) && git submodule update -q --init --recursive

# user, machine and supervisor tests, and the user tests again under virtual
# memory (env/v: S-mode kernel, U-mode test)
isa-elfs: build/riscv-tests
	rm -rf build/isa build/env && mkdir -p build/isa && cp -r build/riscv-tests/env build/env
	sed -i 's/fssr x0;/.word 0x00301073;/' build/env/v/vm.c
	cd build/riscv-tests/isa && for s in rv64ui rv64um rv64mi rv64si; do for f in $$s/*.S; do \
	  n=$$s-p-$$(basename $$f .S); case " $(ISA_SKIP) " in *" $$n "*) continue;; esac; \
	  $(RVGCC) -march=rv64im_zicsr_zifencei $(RVFLAGS) -fvisibility=hidden \
	    -I../env/p -Imacros/scalar -T../env/p/link.ld $$f -o $(CURDIR)/build/isa/$$n || exit 1; \
	done; done; \
	for s in rv64ui rv64um; do for f in $$s/*.S; do \
	  n=$$s-v-$$(basename $$f .S); case " $(ISA_SKIP) " in *" $$n "*) continue;; esac; \
	  $(RVGCC) -march=rv64im_zicsr_zifencei $(RVFLAGS) -fvisibility=hidden \
	    -DENTROPY=0x$$(echo $$n | md5sum | cut -c 1-7) -std=gnu99 -O2 -I$(CURDIR)/build/env/v -I$(CURDIR)/sw/libc_shim -Imacros/scalar \
	    -T$(CURDIR)/build/env/v/link.ld $(CURDIR)/build/env/v/entry.S $(CURDIR)/build/env/v/*.c $$f -o $(CURDIR)/build/isa/$$n || exit 1; \
	done; done

isa: $(SIM) isa-elfs
	$(SIM) $$(for e in build/isa/*; do echo +elf=$$e; done) +maxcycles=2000000

YOSYS ?= yowasp-yosys
synth:
	mkdir -p build
	$(YOSYS) -q -p "read_slang --threads 1 --top agi_ctrl -G VCAP=64 $(ENGINES); synth -flatten -top agi_ctrl; \
	  check -assert; tee -o build/synth.txt stat"

test: lint graph sw isa

clean:
	rm -rf obj_dir obj_graph build

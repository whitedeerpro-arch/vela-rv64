# SPDX-License-Identifier: MIT
# Vela-RV64 Top-Level Open-Source Build & Verification Makefile

SHELL := /bin/bash
include config/tools.mk
include rtl/files.mk

INC_DIR      := rtl/inc
RV64_MARCH   := rv64imac_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zbkc_zbkx_zknd_zkne_zknh_zksed_zksh_zkr_zkt
RV64G_MARCH  := rv64imafdc_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zbkc_zbkx_zknd_zkne_zknh_zksed_zksh_zkr_zkt
RV64GV_MARCH := rv64imafdcv_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zbkc_zbkx_zknd_zkne_zknh_zksed_zksh_zkr_zkt

.PHONY: help lint-cpu lint-soc unit-bku unit-bpu-v2 unit-fdivsqrt unit-fpu64 unit-l2cache unit-vpu128 \
        sim-cpu sim-soc build-m1-tests test-m1 test-m2 test-m3 test-fpu test-h test-v audit clean

help:
	@echo "Vela-RV64 Open-Source Build & Verification Targets:"
	@echo "  make lint-cpu      - Verilator (-Wall) lint check on vela_cpu_top"
	@echo "  make lint-soc      - Verilator (-Wall) lint check on full vela_soc_top"
	@echo "  make unit-bku      - Build & run RV64B + RV64K (AES/SHA/SM4/SM3) KAT unit test"
	@echo "  make unit-bpu-v2   - Build & run 3-stage overriding Frontier Hybrid BPU v2 unit test"
	@echo "  make unit-fdivsqrt - Build & run Radix-4 SRT FDIV/FSQRT unit test"
	@echo "  make unit-fpu64    - Build & run IEEE-754 RV64FD FPU64 torture unit test"
	@echo "  make unit-l2cache  - Build & run coherence-ready Unified L2 Cache unit test"
	@echo "  make unit-vpu128   - Build & run Fixed-128b RVV 1.0 + vdot4 VPU128 unit test"
	@echo "  make sim-cpu       - Build Verilator CPU lockstep RVFI simulator (Vvela_cpu_top)"
	@echo "  make sim-soc       - Build Verilator full SoC simulator (Vvela_soc_top; supports USE_DRAMSIM3=1)"
	@echo "  make test-m1       - Run 4W OoO RV64IMACBK lockstep RVFI diff-test suite"
	@echo "  make test-m2       - Run full SoC + Sv39 + L2 lockstep RVFI diff-test suite"
	@echo "  make test-m3       - Run harsh compliance + Dhrystone + Sv39 Mini-OS RVFI suite"
	@echo "  make test-fpu      - Run RV64FD compliance + DGEMM/SAXPY/FSQRT RVFI suite"
	@echo "  make test-h        - Run Hypervisor v1.0 (H CSR/Trap + Sv39x4 Guest) RVFI suite"
	@echo "  make test-v        - Run RV64GCBKHV RVV 1.0 compliance + commercial vector suite"
	@echo "  make audit         - Run public release hygiene & leak audit"
	@echo "  make clean         - Remove build/ directory"
	@echo ""
	@echo "Overrides: JOBS=$(JOBS) RISCV_PREFIX=$(RISCV_PREFIX) USE_DRAMSIM3=$(USE_DRAMSIM3) DRAMSIM3_DIR=$(DRAMSIM3_DIR)"

lint-cpu:
	$(VERILATOR) --lint-only -Wall --top-module vela_cpu_top -I$(INC_DIR) $(RTL_CPU_TOP)
	@echo "[PASS] vela_cpu_top Verilator (-Wall) lint clean."

lint-soc:
	$(VERILATOR) --lint-only -Wall --top-module vela_soc_top -I$(INC_DIR) $(RTL_SOC_TOP)
	@echo "[PASS] vela_soc_top Verilator (-Wall) lint clean."

unit-bku:
	mkdir -p build/unit_bku64
	$(VERILATOR) --cc --exe -Wall -I$(INC_DIR) --Mdir build/unit_bku64 --top-module vela_bku64 \
		rtl/common/vela_prefix_adder.sv rtl/backend/vela_bku64.sv $(ROOT_DIR)/dv/unit/bku64/tb_bku64.cpp
	$(MAKE) -j $(JOBS) -C build/unit_bku64 -f Vvela_bku64.mk Vvela_bku64
	./build/unit_bku64/Vvela_bku64

unit-bpu-v2:
	mkdir -p build/unit_bpu_v2
	$(VERILATOR) --cc --exe -O2 -Wall -I$(INC_DIR) --Mdir build/unit_bpu_v2 --top-module vela_bpu_v2 \
		rtl/frontend/vela_bpu_v2.sv $(ROOT_DIR)/dv/unit/bpu_v2/tb_bpu_v2.cpp -CFLAGS "-std=c++17 -O2"
	$(MAKE) -j $(JOBS) -C build/unit_bpu_v2 -f Vvela_bpu_v2.mk Vvela_bpu_v2
	./build/unit_bpu_v2/Vvela_bpu_v2

unit-fdivsqrt:
	mkdir -p build/unit_fdivsqrt
	$(VERILATOR) --cc --exe -O2 -Wall -I$(INC_DIR) --Mdir build/unit_fdivsqrt --top-module vela_fdivsqrt_srt4 \
		rtl/common/vela_prefix_adder.sv rtl/backend/vela_fdivsqrt_srt4.sv $(ROOT_DIR)/dv/unit/fdivsqrt/tb_fdivsqrt.cpp \
		-CFLAGS "-std=c++17 -O2" -LDFLAGS "-lm"
	$(MAKE) -j $(JOBS) -C build/unit_fdivsqrt -f Vvela_fdivsqrt_srt4.mk Vvela_fdivsqrt_srt4
	./build/unit_fdivsqrt/Vvela_fdivsqrt_srt4 $(FDS_N)

unit-fpu64:
	mkdir -p build/unit_fpu64
	$(VERILATOR) --cc --exe -O2 --output-split 8000 --output-split-cfuncs 400 -Wall -I$(INC_DIR) --Mdir build/unit_fpu64 --top-module vela_fpu64 \
		$(RTL_FPU) $(ROOT_DIR)/dv/unit/fpu64/tb_fpu64.cpp \
		-CFLAGS "-std=c++17 -O1 -frounding-math -fno-fast-math" -LDFLAGS "-lm"
	$(MAKE) -j $(JOBS) -C build/unit_fpu64 -f Vvela_fpu64.mk Vvela_fpu64
	./build/unit_fpu64/Vvela_fpu64

unit-l2cache:
	mkdir -p build/unit_l2cache
	$(VERILATOR) --cc --exe -O2 -Wall -I$(INC_DIR) --Mdir build/unit_l2cache --top-module vela_l2cache \
		rtl/uncore/vela_l2cache.sv $(ROOT_DIR)/dv/unit/l2cache/tb_l2cache.cpp \
		-CFLAGS "-std=c++17 -O2"
	$(MAKE) -j $(JOBS) -C build/unit_l2cache -f Vvela_l2cache.mk Vvela_l2cache
	./build/unit_l2cache/Vvela_l2cache

unit-vpu128:
	mkdir -p build/unit_vpu128
	$(VERILATOR) --cc --exe -O2 --output-split 10000 --output-split-cfuncs 400 -Wall -I$(INC_DIR) --Mdir build/unit_vpu128 --top-module vela_vpu128 \
		$(RTL_VPU) $(ROOT_DIR)/dv/unit/vpu128/tb_vpu128.cpp \
		-CFLAGS "-std=c++17 -O1 -frounding-math -fno-fast-math" -LDFLAGS "-lm"
	$(MAKE) -j $(JOBS) -C build/unit_vpu128 -f Vvela_vpu128.mk Vvela_vpu128
	./build/unit_vpu128/Vvela_vpu128

sim-cpu:
	mkdir -p build/sim_cpu
	$(VERILATOR) --cc --exe -O2 --output-split 15000 --output-split-cfuncs 500 -Wall -I$(INC_DIR) --Mdir build/sim_cpu --top-module vela_cpu_top \
		$(RTL_CPU_TOP) $(ROOT_DIR)/dv/verilator/tb_cpu_diff.cpp \
		-CFLAGS "-std=c++17 -O1 -frounding-math -fno-fast-math" -LDFLAGS "-lm"
	$(MAKE) -j $(JOBS) VM_PARALLEL_BUILDS=1 -C build/sim_cpu -f Vvela_cpu_top.mk Vvela_cpu_top

sim-soc:
	mkdir -p build/sim_soc
	$(VERILATOR) --cc --exe -O2 --output-split 15000 --output-split-cfuncs 500 -Wall -I$(INC_DIR) --Mdir build/sim_soc --top-module vela_soc_top \
		$(RTL_SOC_TOP) $(ROOT_DIR)/dv/verilator/tb_soc_bench.cpp \
		-CFLAGS "$(SIM_SOC_CFLAGS)" -LDFLAGS "$(SIM_SOC_LDFLAGS)"
	$(MAKE) -j $(JOBS) VM_PARALLEL_BUILDS=1 -C build/sim_soc -f Vvela_soc_top.mk Vvela_soc_top

build-m1-tests:
	mkdir -p build/tests
	$(RISCV_PREFIX)gcc -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/rv64imacbk_compliance.S -o build/tests/rv64imacbk_compliance.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/rv64imacbk_compliance.elf build/tests/rv64imacbk_compliance.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/ooo_stress.c -o build/tests/ooo_stress.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/ooo_stress.elf build/tests/ooo_stress.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/crypto_bench.c -o build/tests/crypto_bench.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/crypto_bench.elf build/tests/crypto_bench.bin

test-m1: sim-cpu build-m1-tests
	./build/sim_cpu/Vvela_cpu_top build/tests/rv64imacbk_compliance.bin
	./build/sim_cpu/Vvela_cpu_top build/tests/ooo_stress.bin
	./build/sim_cpu/Vvela_cpu_top build/tests/crypto_bench.bin

test-m2: sim-soc build-m1-tests
	mkdir -p build/tests
	$(RISCV_PREFIX)gcc -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/sv39_priv_test.S -o build/tests/sv39_priv_test.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/sv39_priv_test.elf build/tests/sv39_priv_test.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/m2_ablation_suite.c -o build/tests/m2_ablation_suite.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/m2_ablation_suite.elf build/tests/m2_ablation_suite.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/bench_branch_control.c -o build/tests/bench_branch_control.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_branch_control.elf build/tests/bench_branch_control.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/bench_mdu_div_chain.c -o build/tests/bench_mdu_div_chain.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_mdu_div_chain.elf build/tests/bench_mdu_div_chain.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/bench_coremark_mini.c -o build/tests/bench_coremark_mini.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_coremark_mini.elf build/tests/bench_coremark_mini.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/bench_h2p_frontier.c -o build/tests/bench_h2p_frontier.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_h2p_frontier.elf build/tests/bench_h2p_frontier.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/bench_l2_cache_stress.c -o build/tests/bench_l2_cache_stress.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_l2_cache_stress.elf build/tests/bench_l2_cache_stress.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/bench_bpu_large_ftb.c -o build/tests/bench_bpu_large_ftb.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_bpu_large_ftb.elf build/tests/bench_bpu_large_ftb.bin
	./build/sim_soc/Vvela_soc_top build/tests/rv64imacbk_compliance.bin
	./build/sim_soc/Vvela_soc_top build/tests/ooo_stress.bin
	./build/sim_soc/Vvela_soc_top build/tests/crypto_bench.bin
	./build/sim_soc/Vvela_soc_top build/tests/sv39_priv_test.bin
	./build/sim_soc/Vvela_soc_top build/tests/m2_ablation_suite.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_branch_control.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_mdu_div_chain.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_coremark_mini.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_h2p_frontier.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_l2_cache_stress.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_bpu_large_ftb.bin

test-m3: sim-soc
	mkdir -p build/tests
	$(RISCV_PREFIX)gcc -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/m3_harsh_compliance.S -o build/tests/m3_harsh_compliance.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/m3_harsh_compliance.elf build/tests/m3_harsh_compliance.bin
	$(RISCV_PREFIX)gcc -O2 -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/bench_dhrystone.c -o build/tests/bench_dhrystone.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_dhrystone.elf build/tests/bench_dhrystone.bin
	$(RISCV_PREFIX)gcc -O2 -fno-tree-loop-distribute-patterns -mcmodel=medany -march=$(RV64_MARCH) -mabi=lp64 -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0.S dv/tests/m3_sv39_minios.c -o build/tests/m3_sv39_minios.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/m3_sv39_minios.elf build/tests/m3_sv39_minios.bin
	./build/sim_soc/Vvela_soc_top build/tests/m3_harsh_compliance.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_dhrystone.bin
	./build/sim_soc/Vvela_soc_top build/tests/m3_sv39_minios.bin

test-fpu: sim-cpu sim-soc
	mkdir -p build/tests
	$(RISCV_PREFIX)gcc -march=$(RV64G_MARCH) -mabi=lp64d -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/rv64fd_compliance.S -o build/tests/rv64fd_compliance.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/rv64fd_compliance.elf build/tests/rv64fd_compliance.bin
	$(RISCV_PREFIX)gcc -O2 -fno-tree-loop-distribute-patterns -mcmodel=medany -march=$(RV64G_MARCH) -mabi=lp64d -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0_fp.S dv/tests/bench_fp_linpack.c -o build/tests/bench_fp_linpack.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_fp_linpack.elf build/tests/bench_fp_linpack.bin
	./build/sim_cpu/Vvela_cpu_top build/tests/rv64fd_compliance.bin
	./build/sim_soc/Vvela_soc_top build/tests/rv64fd_compliance.bin
	./build/sim_soc/Vvela_soc_top build/tests/bench_fp_linpack.bin --uart-live

test-h: sim-soc
	mkdir -p build/tests
	$(RISCV_PREFIX)gcc -O2 -fno-tree-loop-distribute-patterns -mcmodel=medany -march=$(RV64G_MARCH) -mabi=lp64d -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0_fp.S dv/tests/h_csr_trap_test.c -o build/tests/h_csr_trap_test.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/h_csr_trap_test.elf build/tests/h_csr_trap_test.bin
	$(RISCV_PREFIX)gcc -O2 -fno-tree-loop-distribute-patterns -mcmodel=medany -march=$(RV64G_MARCH) -mabi=lp64d -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0_fp.S dv/tests/h_sv39x4_guest_test.c -o build/tests/h_sv39x4_guest_test.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/h_sv39x4_guest_test.elf build/tests/h_sv39x4_guest_test.bin
	./build/sim_soc/Vvela_soc_top build/tests/h_csr_trap_test.bin --uart-live
	./build/sim_soc/Vvela_soc_top build/tests/h_sv39x4_guest_test.bin --uart-live

test-v: sim-soc
	mkdir -p build/tests
	$(RISCV_PREFIX)gcc -O2 -ffreestanding -fno-builtin -fno-tree-loop-distribute-patterns -mcmodel=medany -march=$(RV64GV_MARCH) -mabi=lp64d -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0_vec.S dv/tests/rv64v_compliance.c -o build/tests/rv64v_compliance.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/rv64v_compliance.elf build/tests/rv64v_compliance.bin
	$(RISCV_PREFIX)gcc -O3 -ffreestanding -fno-builtin -fno-tree-loop-distribute-patterns -mcmodel=medany -march=$(RV64GV_MARCH) -mabi=lp64d -nostdlib -nostartfiles -T dv/tests/link.ld dv/tests/crt0_vec.S dv/tests/bench_rvv_commercial.c -o build/tests/bench_rvv_commercial.elf
	$(RISCV_PREFIX)objcopy -O binary build/tests/bench_rvv_commercial.elf build/tests/bench_rvv_commercial.bin
	./build/sim_soc/Vvela_soc_top build/tests/rv64v_compliance.bin --uart-live
	./build/sim_soc/Vvela_soc_top build/tests/bench_rvv_commercial.bin --uart-live

audit:
	$(PYTHON) scripts/check_public_release.py

clean:
	rm -rf build

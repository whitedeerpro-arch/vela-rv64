# SPDX-License-Identifier: MIT
# Vela-RV64 Canonical RTL File Lists (Single Source of Truth)

RTL_INC_DIR := rtl/inc

RTL_COMMON := \
	rtl/common/vela_prefix_adder.sv \
	rtl/common/vela_ks_adder.sv \
	rtl/common/vela_lzc.sv \
	rtl/common/vela_csa_tree.sv \
	rtl/common/vela_booth_mul.sv \
	rtl/common/vela_age_select.sv \
	rtl/common/vela_sync_fifo.sv

RTL_FRONTEND := \
	rtl/frontend/vela_bpu_m1.sv \
	rtl/frontend/vela_ftq.sv \
	rtl/frontend/vela_ifu.sv \
	rtl/frontend/vela_ibuf.sv

RTL_MIDEND := \
	rtl/midend/vela_rvc64_decomp.sv \
	rtl/midend/vela_decode.sv \
	rtl/midend/vela_dispatch_dp.sv \
	rtl/midend/vela_rename.sv

RTL_BACKEND := \
	rtl/backend/vela_alu64.sv \
	rtl/backend/vela_bru64.sv \
	rtl/backend/vela_mdu64.sv \
	rtl/backend/vela_bku64.sv \
	rtl/backend/vela_bku64_pipe2.sv \
	rtl/backend/vela_fp_unpack.sv \
	rtl/backend/vela_fp_rounder.sv \
	rtl/backend/vela_fpu_fast.sv \
	rtl/backend/vela_fpu_fadd.sv \
	rtl/backend/vela_fpu_cvt.sv \
	rtl/backend/vela_fpu_fma.sv \
	rtl/backend/vela_fdivsqrt_srt4.sv \
	rtl/backend/vela_fpu64.sv \
	rtl/backend/vela_vpu_alu128.sv \
	rtl/backend/vela_vpu_mul128.sv \
	rtl/backend/vela_vfp32_lane.sv \
	rtl/backend/vela_vpu_fp128.sv \
	rtl/backend/vela_vpu128.sv \
	rtl/backend/vela_csr64.sv \
	rtl/backend/vela_prf.sv \
	rtl/backend/vela_iq.sv \
	rtl/backend/vela_iq_mem2p.sv \
	rtl/backend/vela_rob.sv \
	rtl/backend/vela_backend.sv

RTL_MEMBLOCK := \
	rtl/memblock/vela_memblock_m1.sv

# FPU v2 sub-tree (standalone unit test / RTL coding probes)
RTL_FPU := \
	rtl/common/vela_prefix_adder.sv \
	rtl/common/vela_ks_adder.sv \
	rtl/common/vela_lzc.sv \
	rtl/common/vela_csa_tree.sv \
	rtl/common/vela_booth_mul.sv \
	rtl/backend/vela_fp_unpack.sv \
	rtl/backend/vela_fp_rounder.sv \
	rtl/backend/vela_fpu_fast.sv \
	rtl/backend/vela_fpu_fadd.sv \
	rtl/backend/vela_fpu_cvt.sv \
	rtl/backend/vela_fpu_fma.sv \
	rtl/backend/vela_fdivsqrt_srt4.sv \
	rtl/backend/vela_fpu64.sv

# VPU-128 sub-tree (standalone unit test / compact RTL coding probes)
RTL_VPU := \
	rtl/common/vela_prefix_adder.sv \
	rtl/common/vela_ks_adder.sv \
	rtl/common/vela_lzc.sv \
	rtl/common/vela_csa_tree.sv \
	rtl/common/vela_booth_mul.sv \
	rtl/backend/vela_vpu_alu128.sv \
	rtl/backend/vela_vpu_mul128.sv \
	rtl/backend/vela_vfp32_lane.sv \
	rtl/backend/vela_vpu_fp128.sv \
	rtl/backend/vela_vpu128.sv

RTL_CPU_TOP := \
	$(RTL_COMMON) \
	$(RTL_FRONTEND) \
	$(RTL_MIDEND) \
	$(RTL_BACKEND) \
	$(RTL_MEMBLOCK) \
	rtl/top/vela_cpu_top.sv

RTL_M2_EXTRA := \
	rtl/frontend/vela_bpu_frontier.sv \
	rtl/frontend/vela_bpu_v2.sv \
	rtl/frontend/vela_icache.sv \
	rtl/memblock/vela_tlb.sv \
	rtl/memblock/vela_stlb.sv \
	rtl/memblock/vela_ptw_sv39.sv \
	rtl/memblock/vela_dcache.sv \
	rtl/memblock/vela_l1d_berti.sv \
	rtl/memblock/vela_memblock.sv

RTL_UNCORE := \
	rtl/uncore/vela_clint64.sv \
	rtl/uncore/vela_plic.sv \
	rtl/uncore/vela_uart16550.sv \
	rtl/uncore/vela_syscon.sv \
	rtl/uncore/vela_bus_xbar.sv \
	rtl/uncore/vela_l2cache.sv

RTL_SOC_TOP := \
	$(RTL_COMMON) \
	$(RTL_FRONTEND) \
	$(RTL_MIDEND) \
	$(RTL_BACKEND) \
	$(RTL_M2_EXTRA) \
	$(RTL_UNCORE) \
	rtl/top/vela_core_m2.sv \
	rtl/top/vela_soc_top.sv

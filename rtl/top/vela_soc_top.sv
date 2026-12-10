// SPDX-License-Identifier: MIT
// Vela-RV64 M2 Full 64-bit RV64GCBKHV-Interface + Sv39 SoC Top
// Connects vela_core_m2 + vela_bus_xbar + vela_clint64 + vela_plic +
// vela_uart16550 + vela_syscon with a 128-bit 4-beat burst RAM port,
// UART TX/RX, Halt/Exit status, Hardware Perf Counters, and 4-Wide RVFI port.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_soc_top #(
  parameter bit CFG_IFU_PIPE      = 1'b1,
  parameter int CFG_IFU_ENQ_W     = 8,
  parameter int CFG_IBUF_PTR_W    = 5,
  parameter bit CFG_BPU_FRONTIER  = 1'b1,
  parameter bit CFG_BPU_2SLOT_FTB = 1'b1,
  parameter bit CFG_BPU_V2        = 1'b1,
  parameter bit CFG_BPU_OVER_PIPE = 1'b1,
  parameter bit CFG_BPU_LONG_TAGE = 1'b1,
  parameter bit CFG_BPU_MP_PERC   = 1'b1,
  parameter bit CFG_BPU_RUNLTS    = 1'b1,
  parameter bit CFG_BPU_ITTAGE    = 1'b1,
  parameter bit CFG_BPU_64K       = 1'b1,
  parameter bit CFG_COMMIT_TRAIN  = 1'b0,
  parameter bit CFG_ICACHE_PREF   = 1'b0,
  parameter bit CFG_ICACHE_FDIP   = 1'b1,
  parameter bit CFG_FDIP_V2       = 1'b1,
  parameter bit CFG_RN_LEAST_OCC  = 1'b1,
  parameter bit CFG_ZERO_IDIOM    = 1'b1,
  parameter bit CFG_MOVE_ELIM     = 1'b1,
  parameter bit CFG_MACRO_FUSION  = 1'b1,
  parameter bit CFG_IBUF_BYPASS   = 1'b1,
  parameter bit CFG_DUAL_BRU      = 1'b0,
  parameter bit CFG_CONF_PRIO     = 1'b1,
  parameter bit CFG_BKU_TREE      = 1'b1,
  parameter bit CFG_BKU_PIPE2     = 1'b0,
  parameter bit CFG_DIV_EARLY_OUT = 1'b1,
  parameter int CFG_PIPE_ISSUE      = 2,
  parameter bit CFG_STA_STD_SPLIT   = 1'b1,
  parameter bit CFG_SPEC_LD_WAKE    = 1'b1,
  parameter bit CFG_L1_HIT_PRED     = 1'b0,
  parameter bit CFG_DUAL_LSU        = 1'b1,
  parameter bit CFG_UNIFIED_MEM_IQ  = 1'b1,
  parameter int CFG_MEM_IQ_ENTRIES  = 40,
  parameter bit CFG_ASYM_INT_IQ     = 1'b0,
  parameter int CFG_DCACHE_MSHR   = VELA_DCACHE_MSHR_NUM,
  parameter bit CFG_MEM_SPEC_LD   = 1'b1,
  parameter bit CFG_STLF_FAST     = 1'b1,
  parameter bit CFG_DCACHE_PREF   = 1'b1,
  parameter bit CFG_LD_PRIO_DRAIN = 1'b1,
  parameter bit CFG_MSHR_COALESCE     = 1'b1,
  parameter bit CFG_PIPE_ST_DRAIN     = 1'b1,
  parameter bit CFG_NONBLOCK_ST_DRAIN = 1'b1,
  parameter bit CFG_WC_MSHR           = 1'b1,
  parameter bit CFG_PTW_PWC           = 1'b1,
  parameter bit CFG_STORE_SETS        = 1'b1,
  parameter bit CFG_UNALIGNED_FETCH   = 1'b1,
  parameter bit CFG_L1D_BERTI       = 1'b1,
  parameter bit CFG_DEC_PIPE        = 1'b1,
  parameter bit CFG_RN_DP_DECOUPLE  = 1'b1,
  parameter int CFG_DQ_DEPTH        = 4,
  parameter bit CFG_ENABLE_L2       = 1'b1,
  parameter int CFG_L2_SETS         = 1024,
  parameter int CFG_L2_MSHR_NUM     = 12,
  parameter int CFG_L2_HIT_LAT      = 4,
  parameter bit CFG_L2_DRRIP      = 1'b1,
  parameter bit CFG_L2_BOP        = 1'b1,
  parameter bit CFG_L2_BOP_V2     = 1'b1,
  parameter bit CFG_L1D_8BANK_XOR = 1'b1,
  parameter bit CFG_DC_FAST_FILL  = 1'b1,
  parameter bit CFG_BERTI_V6      = 1'b1,
  parameter bit CFG_BERTI_V7      = 1'b1,
  parameter bit CFG_DFG_CRIT_V2     = 1'b0,
  parameter bit CFG_BPU_VAL_AWARE   = 1'b0,
  parameter bit CFG_BPU_SILENT_GHR  = 1'b1,
  parameter bit CFG_BPU_UFTB_FIX    = 1'b1,
  parameter bit CFG_BPU_TAGE_FIX    = 1'b1,
  parameter bit CFG_BPU_SC_GATE     = 1'b1,
  parameter bit CFG_BPU_UFTB_SA     = 1'b1,
  parameter int CFG_BPU_UFTB_SETS   = 128,
  parameter int CFG_BPU_FTB_SETS    = 2048,
  parameter bit CFG_BPU_FTB_TAG16   = 1'b1,
  parameter bit CFG_BPU_TAGE_BIG    = 1'b1,
  parameter bit CFG_BPU_ITTAGE_BIG  = 1'b1,
  parameter bit CFG_AFFINE_RENAME   = 1'b0,
  parameter bit CFG_AFFINE_PC_FILT  = 1'b1,
  parameter bit CFG_AFFINE_SELF_ONLY= 1'b0,
  parameter bit CFG_OP_CSA_AGU      = 1'b1,
  parameter bit CFG_OP_HAMMOCK_PRED = 1'b1,
  parameter bit CFG_OP_DFG_FUSION   = 1'b1,
  parameter bit CFG_DFG_V2_SELFCLOB = 1'b1,
  parameter bit CFG_DFG_DEAD_ELIM   = 1'b1,
  parameter bit CFG_RN_DFG_PIPE     = 1'b1
) (
  input  logic                          clk_i,
  input  logic                          rst_ni,

  // External 128-bit Burst RAM / BootROM Memory Interface
  output mem_burst_req_t                ram_req_o,
  input  logic                          ram_req_ready_i,
  input  mem_burst_rsp_t                ram_rsp_i,

  // UART 16550 Console
  output logic                          uart_tx_valid_o,
  output logic [7:0]                    uart_tx_byte_o,
  input  logic                          uart_rx_valid_i,
  input  logic [7:0]                    uart_rx_byte_i,

  // SysCon Simulation / Platform Halt
  output logic                          halt_o,
  output logic [VELA_XLEN-1:0]            exit_code_o,

  // Hardware Performance Counters (for controlled microarchitecture ablation)
  output logic [31:0]                   cnt_ic_hit_o,
  output logic [31:0]                   cnt_ic_miss_o,
  output logic [31:0]                   cnt_dc_hit_o,
  output logic [31:0]                   cnt_dc_miss_o,
  output logic [31:0]                   cnt_dc_wb_o,
  output logic [31:0]                   cnt_br_total_o,
  output logic [31:0]                   cnt_br_mispred_o,
  output logic [31:0]                   cnt_mem_viol_o,
  output logic [31:0]                   cnt_mem_replay_o,
  output logic [31:0]                   cnt_stlf_fast_o,
  output logic [31:0]                   cnt_pref_issued_o,
  output logic [31:0]                   cnt_fe_empty_o,
  output logic [31:0]                   cnt_fe_partial_o,
  output logic [31:0]                   cnt_stall_rob_o,
  output logic [31:0]                   cnt_stall_iq_int_o,
  output logic [31:0]                   cnt_stall_iq_mem_o,
  output logic [31:0]                   cnt_stall_lq_sq_o,
  output logic [31:0]                   cnt_stall_fl_chk_o,
  output logic [31:0]                   cnt_s1_hit_o,
  output logic [31:0]                   cnt_s2_ovrd_o,
  output logic [31:0]                   cnt_s3_ovrd_o,
  output logic [31:0]                   cnt_runlts_flip_o,
  output logic [31:0]                   cnt_ic_pref_hit_o,
  output logic [31:0]                   cnt_dc_coalesce_o,
  output logic [31:0]                   cnt_l2_hit_o,
  output logic [31:0]                   cnt_l2_miss_o,
  output logic [31:0]                   cnt_l2_wb_o,
  output logic [31:0]                   cnt_l2_pref_o,
  output logic [31:0]                   cnt_l2_pref_hit_o,

  // 4-Wide RVFI Lockstep Observation Port
  output rvfi_pkt_t [VELA_COMMIT_W-1:0]   rvfi_o
);
  // Core <-> Bus Xbar <-> L2 Cache wires
  mem_burst_req_t        ic_req, dc_req, xbar_ram_req;
  logic                  ic_req_ready, dc_req_ready, xbar_ram_req_ready;
  mem_burst_rsp_t        ic_rsp, dc_rsp, xbar_ram_rsp;
  l1_backinv_t           l2_backinv;

  logic                  ptw_req_valid;
  logic [VELA_PADDR_W-1:0] ptw_req_paddr;
  logic                  ptw_req_ready;
  logic                  ptw_rsp_valid;
  logic [63:0]           ptw_rsp_rdata;
  logic                  ptw_rsp_err;

  mmio_req_t             cpu_mmio_req;
  mmio_rsp_t             cpu_mmio_rsp;
  mmio_req_t             clint_req, plic_req, uart_req, syscon_req;
  mmio_rsp_t             clint_rsp, plic_rsp, uart_rsp, syscon_rsp;

  // Interrupts & mtime
  logic                  irq_msip, irq_mtip, irq_meip, irq_seip, uart_irq;
  logic [63:0]           mtime_val;
  logic [15:1]           plic_irq_src;
  assign plic_irq_src = {14'd0, uart_irq};

  vela_core_m2 #(
    .CFG_IFU_PIPE      (CFG_IFU_PIPE),
    .CFG_IFU_ENQ_W     (CFG_IFU_ENQ_W),
    .CFG_IBUF_PTR_W    (CFG_IBUF_PTR_W),
    .CFG_BPU_FRONTIER  (CFG_BPU_FRONTIER),
    .CFG_BPU_2SLOT_FTB (CFG_BPU_2SLOT_FTB),
    .CFG_BPU_V2        (CFG_BPU_V2),
    .CFG_BPU_OVER_PIPE (CFG_BPU_OVER_PIPE),
    .CFG_BPU_LONG_TAGE (CFG_BPU_LONG_TAGE),
    .CFG_BPU_MP_PERC   (CFG_BPU_MP_PERC),
    .CFG_BPU_RUNLTS    (CFG_BPU_RUNLTS),
    .CFG_BPU_ITTAGE    (CFG_BPU_ITTAGE),
    .CFG_BPU_64K       (CFG_BPU_64K),
    .CFG_COMMIT_TRAIN  (CFG_COMMIT_TRAIN),
    .CFG_ICACHE_PREF   (CFG_ICACHE_PREF),
    .CFG_ICACHE_FDIP   (CFG_ICACHE_FDIP),
    .CFG_FDIP_V2       (CFG_FDIP_V2),
    .CFG_RN_LEAST_OCC  (CFG_RN_LEAST_OCC),
    .CFG_ZERO_IDIOM    (CFG_ZERO_IDIOM),
    .CFG_MOVE_ELIM     (CFG_MOVE_ELIM),
    .CFG_MACRO_FUSION  (CFG_MACRO_FUSION),
    .CFG_IBUF_BYPASS   (CFG_IBUF_BYPASS),
    .CFG_DUAL_BRU      (CFG_DUAL_BRU),
    .CFG_CONF_PRIO     (CFG_CONF_PRIO),
    .CFG_BKU_TREE      (CFG_BKU_TREE),
    .CFG_BKU_PIPE2     (CFG_BKU_PIPE2),
    .CFG_DIV_EARLY_OUT (CFG_DIV_EARLY_OUT),
    .CFG_PIPE_ISSUE    (CFG_PIPE_ISSUE),
    .CFG_STA_STD_SPLIT (CFG_STA_STD_SPLIT),
    .CFG_SPEC_LD_WAKE  (CFG_SPEC_LD_WAKE),
    .CFG_L1_HIT_PRED   (CFG_L1_HIT_PRED),
    .CFG_DUAL_LSU      (CFG_DUAL_LSU),
    .CFG_UNIFIED_MEM_IQ (CFG_UNIFIED_MEM_IQ),
    .CFG_MEM_IQ_ENTRIES (CFG_MEM_IQ_ENTRIES),
    .CFG_ASYM_INT_IQ    (CFG_ASYM_INT_IQ),
    .CFG_DCACHE_MSHR   (CFG_DCACHE_MSHR),
    .CFG_MEM_SPEC_LD   (CFG_MEM_SPEC_LD),
    .CFG_STLF_FAST     (CFG_STLF_FAST),
    .CFG_DCACHE_PREF   (CFG_DCACHE_PREF),
    .CFG_LD_PRIO_DRAIN (CFG_LD_PRIO_DRAIN),
    .CFG_MSHR_COALESCE   (CFG_MSHR_COALESCE),
    .CFG_PIPE_ST_DRAIN     (CFG_PIPE_ST_DRAIN),
    .CFG_NONBLOCK_ST_DRAIN (CFG_NONBLOCK_ST_DRAIN),
    .CFG_WC_MSHR           (CFG_WC_MSHR),
    .CFG_PTW_PWC           (CFG_PTW_PWC),
    .CFG_STORE_SETS        (CFG_STORE_SETS),
    .CFG_UNALIGNED_FETCH   (CFG_UNALIGNED_FETCH),
    .CFG_L1D_BERTI       (CFG_L1D_BERTI),
    .CFG_DEC_PIPE        (CFG_DEC_PIPE),
    .CFG_RN_DP_DECOUPLE  (CFG_RN_DP_DECOUPLE),
    .CFG_DQ_DEPTH        (CFG_DQ_DEPTH),
    .CFG_L1D_8BANK_XOR   (CFG_L1D_8BANK_XOR),
    .CFG_DC_FAST_FILL    (CFG_DC_FAST_FILL),
    .CFG_BERTI_V6        (CFG_BERTI_V6),
    .CFG_BERTI_V7        (CFG_BERTI_V7),
    .CFG_DFG_CRIT_V2     (CFG_DFG_CRIT_V2),
    .CFG_BPU_VAL_AWARE   (CFG_BPU_VAL_AWARE),
    .CFG_BPU_SILENT_GHR  (CFG_BPU_SILENT_GHR),
    .CFG_BPU_UFTB_FIX    (CFG_BPU_UFTB_FIX),
    .CFG_BPU_TAGE_FIX    (CFG_BPU_TAGE_FIX),
    .CFG_BPU_SC_GATE     (CFG_BPU_SC_GATE),
    .CFG_BPU_UFTB_SA     (CFG_BPU_UFTB_SA),
    .CFG_BPU_UFTB_SETS   (CFG_BPU_UFTB_SETS),
    .CFG_BPU_FTB_SETS    (CFG_BPU_FTB_SETS),
    .CFG_BPU_FTB_TAG16   (CFG_BPU_FTB_TAG16),
    .CFG_BPU_TAGE_BIG    (CFG_BPU_TAGE_BIG),
    .CFG_BPU_ITTAGE_BIG  (CFG_BPU_ITTAGE_BIG),
    .CFG_AFFINE_RENAME   (CFG_AFFINE_RENAME),
    .CFG_AFFINE_PC_FILT  (CFG_AFFINE_PC_FILT),
    .CFG_AFFINE_SELF_ONLY(CFG_AFFINE_SELF_ONLY),
    .CFG_OP_CSA_AGU      (CFG_OP_CSA_AGU),
    .CFG_OP_HAMMOCK_PRED (CFG_OP_HAMMOCK_PRED),
    .CFG_OP_DFG_FUSION   (CFG_OP_DFG_FUSION),
    .CFG_DFG_V2_SELFCLOB (CFG_DFG_V2_SELFCLOB),
    .CFG_DFG_DEAD_ELIM   (CFG_DFG_DEAD_ELIM),
    .CFG_RN_DFG_PIPE     (CFG_RN_DFG_PIPE)
  ) u_core (
    .clk_i               (clk_i),
    .rst_ni              (rst_ni),
    .irq_meip_i          (irq_meip),
    .irq_mtip_i          (irq_mtip),
    .irq_msip_i          (irq_msip),
    .irq_seip_i          (irq_seip),
    .mtime_i             (mtime_val),
    .ic_mem_req_o        (ic_req),
    .ic_mem_req_ready_i  (ic_req_ready),
    .ic_mem_rsp_i        (ic_rsp),
    .dc_mem_req_o        (dc_req),
    .dc_mem_req_ready_i  (dc_req_ready),
    .dc_mem_rsp_i        (dc_rsp),
    .mmio_req_o          (cpu_mmio_req),
    .mmio_req_ready_i    (1'b1),
    .mmio_rsp_i          (cpu_mmio_rsp),
    .ptw_mem_req_valid_o (ptw_req_valid),
    .ptw_mem_req_paddr_o (ptw_req_paddr),
    .ptw_mem_req_ready_i (ptw_req_ready),
    .ptw_mem_rsp_valid_i (ptw_rsp_valid),
    .ptw_mem_rsp_rdata_i (ptw_rsp_rdata),
    .ptw_mem_rsp_err_i   (ptw_rsp_err),
    .l1_backinv_i        (l2_backinv),
    .cnt_ic_hit_o        (cnt_ic_hit_o),
    .cnt_ic_miss_o       (cnt_ic_miss_o),
    .cnt_dc_hit_o        (cnt_dc_hit_o),
    .cnt_dc_miss_o       (cnt_dc_miss_o),
    .cnt_dc_wb_o         (cnt_dc_wb_o),
    .cnt_br_total_o      (cnt_br_total_o),
    .cnt_br_mispred_o    (cnt_br_mispred_o),
    .cnt_mem_viol_o      (cnt_mem_viol_o),
    .cnt_mem_replay_o    (cnt_mem_replay_o),
    .cnt_stlf_fast_o     (cnt_stlf_fast_o),
    .cnt_pref_issued_o   (cnt_pref_issued_o),
    .cnt_fe_empty_o      (cnt_fe_empty_o),
    .cnt_fe_partial_o    (cnt_fe_partial_o),
    .cnt_stall_rob_o     (cnt_stall_rob_o),
    .cnt_stall_iq_int_o  (cnt_stall_iq_int_o),
    .cnt_stall_iq_mem_o  (cnt_stall_iq_mem_o),
    .cnt_stall_lq_sq_o   (cnt_stall_lq_sq_o),
    .cnt_stall_fl_chk_o  (cnt_stall_fl_chk_o),
    .cnt_s1_hit_o        (cnt_s1_hit_o),
    .cnt_s2_ovrd_o       (cnt_s2_ovrd_o),
    .cnt_s3_ovrd_o       (cnt_s3_ovrd_o),
    .cnt_runlts_flip_o   (cnt_runlts_flip_o),
    .cnt_ic_pref_hit_o   (cnt_ic_pref_hit_o),
    .cnt_dc_coalesce_o   (cnt_dc_coalesce_o),
    .rvfi_o              (rvfi_o)
  );

  vela_bus_xbar u_xbar (
    .clk_i           (clk_i),
    .rst_ni          (rst_ni),
    .ic_req_i        (ic_req),
    .ic_req_ready_o  (ic_req_ready),
    .ic_rsp_o        (ic_rsp),
    .dc_req_i        (dc_req),
    .dc_req_ready_o  (dc_req_ready),
    .dc_rsp_o        (dc_rsp),
    .ptw_req_valid_i (ptw_req_valid),
    .ptw_req_paddr_i (ptw_req_paddr),
    .ptw_req_ready_o (ptw_req_ready),
    .ptw_rsp_valid_o (ptw_rsp_valid),
    .ptw_rsp_rdata_o (ptw_rsp_rdata),
    .ptw_rsp_err_o   (ptw_rsp_err),
    .ram_req_o       (xbar_ram_req),
    .ram_req_ready_i (xbar_ram_req_ready),
    .ram_rsp_i       (xbar_ram_rsp),
    .cpu_mmio_req_i  (cpu_mmio_req),
    .cpu_mmio_rsp_o  (cpu_mmio_rsp),
    .clint_req_o     (clint_req),
    .clint_rsp_i     (clint_rsp),
    .plic_req_o      (plic_req),
    .plic_rsp_i      (plic_rsp),
    .uart_req_o      (uart_req),
    .uart_rsp_i      (uart_rsp),
    .syscon_req_o    (syscon_req),
    .syscon_rsp_i    (syscon_rsp)
  );

  generate
    if (CFG_ENABLE_L2) begin : gen_l2cache
      l2_snoop_req_t snoop_req_idle;
      logic          snoop_rdy_unused;
      l2_snoop_rsp_t snoop_rsp_unused;
      assign snoop_req_idle = '0;

      vela_l2cache #(
        .SETS         (CFG_L2_SETS),
        .WAYS         (8),
        .MSHR_NUM     (CFG_L2_MSHR_NUM),
        .LINE_BYTES   (VELA_LINE_BYTES),
        .HIT_LAT      (CFG_L2_HIT_LAT),
        .CFG_L2_DRRIP  (CFG_L2_DRRIP),
        .CFG_L2_BOP    (CFG_L2_BOP),
        .CFG_L2_BOP_V2 (CFG_L2_BOP_V2)
      ) u_l2 (
        .clk_i             (clk_i),
        .rst_ni            (rst_ni),
        .cpu_req_i         (xbar_ram_req),
        .cpu_req_ready_o   (xbar_ram_req_ready),
        .cpu_rsp_o         (xbar_ram_rsp),
        .mem_req_o         (ram_req_o),
        .mem_req_ready_i   (ram_req_ready_i),
        .mem_rsp_i         (ram_rsp_i),
        .snoop_req_i       (snoop_req_idle),
        .snoop_req_ready_o (snoop_rdy_unused),
        .snoop_rsp_o       (snoop_rsp_unused),
        .l1_backinv_o      (l2_backinv),
        .cnt_l2_hit_o      (cnt_l2_hit_o),
        .cnt_l2_miss_o     (cnt_l2_miss_o),
        .cnt_l2_wb_o       (cnt_l2_wb_o),
        .cnt_l2_pref_o     (cnt_l2_pref_o),
        .cnt_l2_pref_hit_o (cnt_l2_pref_hit_o)
      );

      wire unused_l2_snoop_ok = snoop_rdy_unused ^ (^snoop_rsp_unused);
    end else begin : gen_no_l2
      assign ram_req_o          = xbar_ram_req;
      assign xbar_ram_req_ready = ram_req_ready_i;
      assign xbar_ram_rsp       = ram_rsp_i;
      assign l2_backinv         = '0;
      assign cnt_l2_hit_o       = 32'd0;
      assign cnt_l2_miss_o      = 32'd0;
      assign cnt_l2_wb_o        = 32'd0;
      assign cnt_l2_pref_o      = 32'd0;
      assign cnt_l2_pref_hit_o  = 32'd0;
    end
  endgenerate

  vela_clint64 u_clint (
    .clk_i      (clk_i),
    .rst_ni     (rst_ni),
    .req_i      (clint_req),
    .rsp_o      (clint_rsp),
    .irq_msip_o (irq_msip),
    .irq_mtip_o (irq_mtip),
    .mtime_o    (mtime_val)
  );

  vela_plic u_plic (
    .clk_i      (clk_i),
    .rst_ni     (rst_ni),
    .req_i      (plic_req),
    .rsp_o      (plic_rsp),
    .irq_src_i  (plic_irq_src),
    .irq_meip_o (irq_meip),
    .irq_seip_o (irq_seip)
  );

  vela_uart16550 u_uart (
    .clk_i      (clk_i),
    .rst_ni     (rst_ni),
    .req_i      (uart_req),
    .rsp_o      (uart_rsp),
    .tx_valid_o (uart_tx_valid_o),
    .tx_byte_o  (uart_tx_byte_o),
    .rx_valid_i (uart_rx_valid_i),
    .rx_byte_i  (uart_rx_byte_i),
    .irq_o      (uart_irq)
  );

  vela_syscon u_syscon (
    .clk_i       (clk_i),
    .rst_ni      (rst_ni),
    .req_i       (syscon_req),
    .rsp_o       (syscon_rsp),
    .halt_o      (halt_o),
    .exit_code_o (exit_code_o)
  );
endmodule

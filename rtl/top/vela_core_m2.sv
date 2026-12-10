// SPDX-License-Identifier: MIT
// Vela-RV64 M2 Full 4-Wide Superscalar OoO RV64IMACBK + Sv39 CPU Core
// Integrates:
//   - Configurable BPU (M1 Baseline vs Frontier TAGE + 4W BTB + Loop + ITTAGE + GHR/RAS Chkpt)
//   - 32-entry FTQ + Configurable Pipelined 16B IFU + 16-entry I-TLB + 32 KB 8W VIPT L1 I$
//   - 16-entry IBuf + 4W Decode + 4W Rename (Least-Occupied IQ + Zero-Idiom Elimination)
//   - 5-IQ 4W OoO Backend (4x ALU64, BRU64, BKU64 [Tree/Loop], MDU64 [Early-Out Div], CSR64, 96-ROB)
//   - Non-Blocking Coherent Sv39 MemBlock (32D-TLB + 128-STLB + PTW + 32 KB 8W VIPT L1 D$ +
//     Parameterized MSHR 1/2/4/8 + Speculative Load + 256x2b MDP + Fast STLF + Stride Prefetcher)

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_core_m2 #(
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
  parameter bit CFG_L1D_8BANK_XOR   = 1'b1,
  parameter bit CFG_DC_FAST_FILL    = 1'b1,
  parameter bit CFG_BERTI_V6        = 1'b1,
  parameter bit CFG_BERTI_V7        = 1'b1,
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

  // External Interrupts & CLINT mtime
  input  logic                          irq_meip_i,
  input  logic                          irq_mtip_i,
  input  logic                          irq_msip_i,
  input  logic                          irq_seip_i,
  input  logic [63:0]                   mtime_i,

  // 128-bit Burst Bus: L1 I$ Master
  output mem_burst_req_t                ic_mem_req_o,
  input  logic                          ic_mem_req_ready_i,
  input  mem_burst_rsp_t                ic_mem_rsp_i,

  // 128-bit Burst Bus: L1 D$ Master
  output mem_burst_req_t                dc_mem_req_o,
  input  logic                          dc_mem_req_ready_i,
  input  mem_burst_rsp_t                dc_mem_rsp_i,

  // 64-bit Uncached MMIO Master (from L1 D$)
  output mmio_req_t                     mmio_req_o,
  input  logic                          mmio_req_ready_i,
  input  mmio_rsp_t                     mmio_rsp_i,

  // 64-bit PTW Memory Read Master
  output logic                          ptw_mem_req_valid_o,
  output logic [VELA_PADDR_W-1:0]         ptw_mem_req_paddr_o,
  input  logic                          ptw_mem_req_ready_i,
  input  logic                          ptw_mem_rsp_valid_i,
  input  logic [63:0]                   ptw_mem_rsp_rdata_i,
  input  logic                          ptw_mem_rsp_err_i,

  // Coherence-Ready L2 -> L1 Back-Invalidate Port (from L2 Snoop Filter)
  input  l1_backinv_t                   l1_backinv_i,

  // Hardware Performance Counters (for ablation study)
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
  // Top-Down TMAM Pipeline Stall Accounting Counters
  output logic [31:0]                   cnt_fe_empty_o,
  output logic [31:0]                   cnt_fe_partial_o,
  output logic [31:0]                   cnt_stall_rob_o,
  output logic [31:0]                   cnt_stall_iq_int_o,
  output logic [31:0]                   cnt_stall_iq_mem_o,
  output logic [31:0]                   cnt_stall_lq_sq_o,
  output logic [31:0]                   cnt_stall_fl_chk_o,
  // BPU v2 3-Stage Overriding & RUNLTS Counters
  output logic [31:0]                   cnt_s1_hit_o,
  output logic [31:0]                   cnt_s2_ovrd_o,
  output logic [31:0]                   cnt_s3_ovrd_o,
  output logic [31:0]                   cnt_runlts_flip_o,
  // L1 Cache Prediction & Coalescing Counters
  output logic [31:0]                   cnt_ic_pref_hit_o,
  output logic [31:0]                   cnt_dc_coalesce_o,

  // 4-Wide RVFI Lockstep Diff-Test Observation Port
  output rvfi_pkt_t [VELA_COMMIT_W-1:0]   rvfi_o
);
  // Global redirects & state broadcasts
  trap_flush_t trap_flush;
  br_redir_t   br_redir;
  br_redir_t   br_redir2;
  csr_live_t   csr_live;
  cdb_wb_t [VELA_CDB_W-1:0] cdb_wb;
  cdb_wb_t [VELA_CDB_W-1:0] wake_wb;
  logic [5:0]             rn_stall_cause;

  logic fe_flush;
  assign fe_flush = trap_flush.flush_valid || (br_redir.valid && br_redir.mispred);

  // BPU <-> FTQ <-> IFU <-> IBuf
  bpu_pred_t                   bpu_pred;
  bpu_ovrd_t                   bpu_ovrd;
  bpu_s3_meta_t                bpu_s3_meta;
  bpu_train_t                  bpu_train;
  logic                        ftq_ready;
  logic [VELA_FTQ_W-1:0]         ftq_alloc_idx;
  logic [VELA_PC_HW_W-1:0]       ftq_redir_start_pc;
  logic [VELA_BPU_META_W-1:0]    ftq_redir_meta;
  logic        ftq_ifu_valid;
  logic [VELA_FTQ_W-1:0] ftq_ifu_idx;
  ftq_ifu_req_t ftq_ifu_req;
  logic        ftq_ifu_pop;
  logic        ftq_pref_valid;
  logic [VELA_XLEN-1:0] ftq_pref_vaddr;
  logic        ftq_pref_pop_c;
  logic        ic_fdip_pop;

  localparam int IBUF_DEQ_FEED_W = (CFG_MACRO_FUSION || CFG_OP_CSA_AGU || CFG_OP_HAMMOCK_PRED) ? (VELA_DECODE_W + 2) : VELA_DECODE_W;
  logic [CFG_IBUF_PTR_W:0]           ibuf_free;
  if_ibuf_pkt_t [CFG_IFU_ENQ_W-1:0]  ifu_ibuf_pkt;
  if_ibuf_pkt_t [IBUF_DEQ_FEED_W-1:0] ibuf_dec_pkt;
  logic [2:0]                        dec_pop_cnt;

  // Decode -> Rename -> Backend / MemBlock
  dec_uop_t [VELA_DECODE_W-1:0]   dec_uop;
  rn_uop_t  [VELA_DISPATCH_W-1:0] rn_uop;
  logic                         rename_ready;
  logic                         dispatch_fire;

  // Resource credits & indices
  logic [VELA_ROB_W:0]   rob_free;
  logic [VELA_ROB_W-1:0] rob_head;
  logic [VELA_ROB_W-1:0] rob_tail;
  logic [VELA_IQ_W:0]    iq0_free, iq1_free, iq2_free, iq3_free, iqm_free, iqm1_free, iqf_free, iqv_free;
  vmem_req_t           vmem_req;
  logic                vmem_req_ready;
  vmem_rsp_t           vmem_rsp;
  logic [VELA_LQ_W:0]    lq_free;
  logic [VELA_LQ_W-1:0]  lq_tail;
  logic [VELA_SQ_W:0]    sq_free;
  logic [VELA_SQ_W-1:0]  sq_tail;
  logic                sq_empty;

  // FTQ <-> Backend PC lookup
  logic [VELA_INT_ISSUE_W-1:0][VELA_FTQ_W-1:0]       ex_ftq_idx;
  logic [VELA_INT_ISSUE_W-1:0][VELA_FETCH_OFF_W-1:0] ex_ftq_off;
  logic [VELA_INT_ISSUE_W-1:0][VELA_XLEN-1:0]        ex_pc;
  logic [VELA_INT_ISSUE_W-1:0][VELA_XLEN-1:0]        ex_pred_tgt;
  logic [VELA_COMMIT_W-1:0][VELA_FTQ_W-1:0]          rob_ftq_idx;
  logic [VELA_COMMIT_W-1:0][VELA_FETCH_OFF_W-1:0]    rob_ftq_off;
  logic [VELA_COMMIT_W-1:0][VELA_XLEN-1:0]           rob_pc;
  logic [VELA_FTQ_W-1:0]                           mem_ftq_idx;
  logic [VELA_FETCH_OFF_W-1:0]                     mem_ftq_off;
  logic [VELA_XLEN-1:0]                            mem_pc;
  logic [VELA_FTQ_W-1:0]                           mem1_ftq_idx;
  logic [VELA_FETCH_OFF_W-1:0]                     mem1_ftq_off;
  logic [VELA_XLEN-1:0]                            mem1_pc;
  logic [2:0]                                    commit_ftq_pop_cnt;

  // Commit reclaim & MemBlock handshake
  logic [VELA_COMMIT_W-1:0]                  commit_valid;
  logic [VELA_COMMIT_W-1:0]                  commit_rd_en;
  logic [VELA_COMMIT_W-1:0][1:0]             commit_rd_dom;
  logic [VELA_COMMIT_W-1:0][VELA_AREG_W-1:0]   commit_arch_rd;
  logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]    commit_pd;
  logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]    commit_old_pd;
  logic [VELA_COMMIT_W-1:0]                  commit_is_move_elim;
  logic [VELA_COMMIT_W-1:0]                  commit_is_aff_elim;
  logic [VELA_COMMIT_W-1:0][11:0]            commit_aff_delta;
  logic [VELA_COMMIT_W-1:0]                  commit_is_ham_sel;
  logic [VELA_COMMIT_W-1:0]                  commit_is_dfg_pin;
  logic                                    fuse_replay_suppress;

  mem_issue_t mem_issue;
  logic       mem_issue_ready;
  cdb_wb_t    mem_wb;
  mem_issue_t mem1_issue;
  logic       mem1_issue_ready;
  cdb_wb_t    mem1_wb;
  mem_std_t   mem_std;
  logic                std_done_valid;
  logic [VELA_ROB_W-1:0] std_done_rob_idx;
  logic       commit_store;
  logic [2:0] commit_store_cnt;
  logic [VELA_SQ_W-1:0] commit_sq_idx;
  logic       commit_load;
  logic [2:0] commit_load_cnt;
  logic                mem_viol_valid;
  logic [VELA_ROB_W-1:0] mem_viol_rob_idx;
  logic                mem_replay;
  logic [VELA_XLEN-1:0]  mem_replay_pc;
  logic                dc_flushing;

  logic [VELA_DISPATCH_W-1:0][VELA_FTQ_W-1:0]       disp_ftq_idx;
  logic [VELA_DISPATCH_W-1:0][VELA_FETCH_OFF_W-1:0] disp_ftq_off;
  logic [VELA_DISPATCH_W-1:0][7:0]                disp_pc_idx;
  mem_alloc_t [VELA_DISPATCH_W-1:0] mem_alloc;
  always_comb begin
    for (int d = 0; d < VELA_DISPATCH_W; d++) begin
      disp_ftq_idx[d]          = rn_uop[d].ftq_idx;
      disp_ftq_off[d]          = rn_uop[d].ftq_offset;
      mem_alloc[d].valid       = rn_uop[d].valid;
      mem_alloc[d].is_load     = rn_uop[d].is_load;
      mem_alloc[d].is_store    = rn_uop[d].is_store;
      mem_alloc[d].rob_idx     = rn_uop[d].rob_idx;
      mem_alloc[d].br_dep_mask = rn_uop[d].br_dep_mask;
      mem_alloc[d].pc_idx      = disp_pc_idx[d];
    end
  end

  // ==========================================================================
  // Block A: Configurable BPU (V2 3-Stage uFTB TAGE-MP-RUNLTS / Frontier / M1)
  // ==========================================================================
  bpu_wb_dig_t [VELA_WB_DIG_PORTS-1:0] wb_dig;

  // Value-Aware BPU: flag mispredictions that flush >= 16 younger ROB entries
  logic [VELA_ROB_W-1:0] br_rob_flushed_c;
  logic                bpu_train_heavy_mispred;
  assign br_rob_flushed_c = (rob_tail >= br_redir.rob_idx)
                            ? (rob_tail - br_redir.rob_idx)
                            : (VELA_ROB_ENTRIES[VELA_ROB_W-1:0] - (br_redir.rob_idx - rob_tail));
  assign bpu_train_heavy_mispred = br_redir.valid && br_redir.mispred && (br_rob_flushed_c >= {{(VELA_ROB_W-5){1'b0}}, 5'd17});

  ifu_phantom_redir_t ifu_phantom_redir;

  generate
    if (CFG_BPU_V2) begin : gen_bpu_v2
      vela_bpu_v2 #(
        .CFG_OVER_PIPE       (CFG_BPU_OVER_PIPE),
        .CFG_LONG_TAGE       (CFG_BPU_LONG_TAGE),
        .CFG_MP_PERC         (CFG_BPU_MP_PERC),
        .CFG_RUNLTS          (CFG_BPU_RUNLTS),
        .CFG_ITTAGE          (CFG_BPU_ITTAGE),
        .CFG_BPU_64K         (CFG_BPU_64K),
        .CFG_UNALIGNED_FETCH (CFG_UNALIGNED_FETCH),
        .CFG_VAL_AWARE       (CFG_BPU_VAL_AWARE),
        .CFG_SILENT_GHR      (CFG_BPU_SILENT_GHR),
        .CFG_UFTB_FIX        (CFG_BPU_UFTB_FIX),
        .CFG_TAGE_FIX        (CFG_BPU_TAGE_FIX),
        .CFG_SC_GATE         (CFG_BPU_SC_GATE),
        .CFG_UFTB_SA         (CFG_BPU_UFTB_SA),
        .CFG_UFTB_SETS       (CFG_BPU_UFTB_SETS),
        .CFG_FTB_SETS        (CFG_BPU_FTB_SETS),
        .CFG_FTB_TAG16       (CFG_BPU_FTB_TAG16),
        .CFG_TAGE_BIG        (CFG_BPU_TAGE_BIG),
        .CFG_ITTAGE_BIG      (CFG_BPU_ITTAGE_BIG)
      ) u_bpu (
        .clk_i                 (clk_i),
        .rst_ni                (rst_ni),
        .flush_i               (trap_flush.flush_valid),
        .flush_pc_i            (trap_flush.flush_pc),
        .br_redir_i            (br_redir),
        .ifu_phantom_redir_i   (ifu_phantom_redir),
        .redir_start_pc_i      (ftq_redir_start_pc),
        .redir_meta_i          (ftq_redir_meta),
        .train_i               (bpu_train),
        .train_heavy_mispred_i (bpu_train_heavy_mispred),
        .wb_dig_i              (wb_dig),
        .ftq_ready_i       (ftq_ready),
        .ftq_alloc_idx_i   (ftq_alloc_idx),
        .pred_o            (bpu_pred),
        .bpu_ovrd_o        (bpu_ovrd),
        .s3_meta_o         (bpu_s3_meta),
        .cnt_s1_hit_o      (cnt_s1_hit_o),
        .cnt_s2_ovrd_o     (cnt_s2_ovrd_o),
        .cnt_s3_ovrd_o     (cnt_s3_ovrd_o),
        .cnt_runlts_flip_o (cnt_runlts_flip_o)
      );
    end else if (CFG_BPU_FRONTIER) begin : gen_bpu_frontier
      assign bpu_ovrd          = '0;
      assign bpu_s3_meta       = '0;
      assign cnt_s1_hit_o      = 32'd0;
      assign cnt_s2_ovrd_o     = 32'd0;
      assign cnt_s3_ovrd_o     = 32'd0;
      assign cnt_runlts_flip_o = 32'd0;
      vela_bpu_frontier #(
        .CFG_2SLOT_FTB (CFG_BPU_2SLOT_FTB)
      ) u_bpu (
        .clk_i       (clk_i),
        .rst_ni      (rst_ni),
        .flush_i     (trap_flush.flush_valid),
        .flush_pc_i  (trap_flush.flush_pc),
        .br_redir_i  (br_redir),
        .train_i     (bpu_train),
        .ftq_ready_i (ftq_ready),
        .pred_o      (bpu_pred)
      );
    end else begin : gen_bpu_m1
      assign bpu_ovrd          = '0;
      assign bpu_s3_meta       = '0;
      assign cnt_s1_hit_o      = 32'd0;
      assign cnt_s2_ovrd_o     = 32'd0;
      assign cnt_s3_ovrd_o     = 32'd0;
      assign cnt_runlts_flip_o = 32'd0;
      vela_bpu_m1 u_bpu (
        .clk_i       (clk_i),
        .rst_ni      (rst_ni),
        .flush_i     (trap_flush.flush_valid),
        .flush_pc_i  (trap_flush.flush_pc),
        .br_redir_i  (br_redir),
        .train_i     (bpu_train),
        .ftq_ready_i (ftq_ready),
        .pred_o      (bpu_pred)
      );
    end
  endgenerate

  vela_ftq #(
    .CFG_COMMIT_TRAIN (CFG_COMMIT_TRAIN && CFG_BPU_V2),
    .CFG_FDIP_V2      (CFG_FDIP_V2)
  ) u_ftq (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .flush_i              (trap_flush.flush_valid),
    .br_redir_i           (br_redir),
    .br_redir2_i          (br_redir2),
    .bpu_pred_i           (bpu_pred),
    .bpu_ovrd_i           (bpu_ovrd),
    .s3_meta_i            (bpu_s3_meta),
    .ifu_phantom_redir_i  (ifu_phantom_redir),
    .ftq_ready_o          (ftq_ready),
    .bpu_alloc_idx_o      (ftq_alloc_idx),
    .redir_start_pc_o     (ftq_redir_start_pc),
    .redir_meta_o         (ftq_redir_meta),
    .ifu_req_valid_o      (ftq_ifu_valid),
    .ifu_req_idx_o        (ftq_ifu_idx),
    .ifu_req_o            (ftq_ifu_req),
    .ifu_req_pop_i        (ftq_ifu_pop),
    .pref_valid_o         (ftq_pref_valid),
    .pref_vaddr_o         (ftq_pref_vaddr),
    .pref_pop_i           (ftq_pref_pop_c),
    .ex_ftq_idx_i         (ex_ftq_idx),
    .ex_ftq_off_i         (ex_ftq_off),
    .ex_pc_o              (ex_pc),
    .ex_pred_tgt_o        (ex_pred_tgt),
    .rob_ftq_idx_i        (rob_ftq_idx),
    .rob_ftq_off_i        (rob_ftq_off),
    .rob_pc_o             (rob_pc),
    .mem_ftq_idx_i        (mem_ftq_idx),
    .mem_ftq_off_i        (mem_ftq_off),
    .mem_pc_o             (mem_pc),
    .mem1_ftq_idx_i       (mem1_ftq_idx),
    .mem1_ftq_off_i       (mem1_ftq_off),
    .mem1_pc_o            (mem1_pc),
    .disp_ftq_idx_i       (disp_ftq_idx),
    .disp_ftq_off_i       (disp_ftq_off),
    .disp_pc_idx_o        (disp_pc_idx),
    .commit_ftq_pop_cnt_i (commit_ftq_pop_cnt),
    .bpu_train_o          (bpu_train)
  );

  // ==========================================================================
  // Block B: 16B Pipelined IFU + 16-entry Sv39/Sv39x4 I-TLB + 32 KB 8W L1 I$
  // ==========================================================================
  logic                 ifu_req_valid;
  logic [VELA_XLEN-1:0]   ifu_req_vaddr;
  logic                 ifu_req_ready;
  logic                 ifu_rsp_valid;
  logic [127:0]         ifu_rsp_data;
  logic                 ifu_rsp_err;
  logic [4:0]           ifu_rsp_exc_code;
  logic [VELA_GPA_W-3:0]  ifu_rsp_exc_tval2;

  vela_ifu #(
    .CFG_IFU_PIPE        (CFG_IFU_PIPE),
    .ENQ_W               (CFG_IFU_ENQ_W),
    .IBUF_PTR_W          (CFG_IBUF_PTR_W),
    .CFG_UNALIGNED_FETCH (CFG_UNALIGNED_FETCH && CFG_BPU_V2)
  ) u_ifu (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .flush_i              (trap_flush.flush_valid),
    .br_mispred_i         (br_redir.valid && br_redir.mispred),
    .ftq_req_valid_i      (ftq_ifu_valid),
    .ftq_req_idx_i        (ftq_ifu_idx),
    .ftq_req_i            (ftq_ifu_req),
    .ftq_req_pop_o        (ftq_ifu_pop),
    .bpu_ovrd_i           (bpu_ovrd),
    .s3_meta_i            (bpu_s3_meta),
    .phantom_redir_o      (ifu_phantom_redir),
    .imem_req_valid_o     (ifu_req_valid),
    .imem_req_addr_o      (ifu_req_vaddr),
    .imem_req_ready_i     (ifu_req_ready),
    .imem_rsp_valid_i     (ifu_rsp_valid),
    .imem_rsp_data_i      (ifu_rsp_data),
    .imem_rsp_err_i       (ifu_rsp_err),
    .imem_rsp_exc_code_i  (ifu_rsp_exc_code),
    .imem_rsp_exc_tval2_i (ifu_rsp_exc_tval2),
    .ibuf_free_i          (ibuf_free),
    .ibuf_pkt_o           (ifu_ibuf_pkt)
  );

  // Sv39 / Sv39x4 16-entry Fully-Associative I-TLB
  logic                 if_v_mode;
  logic                 if_s1_bare;
  logic                 if_s2_bare;
  logic                 if_vm_en;
  logic [VELA_ASID_W-1:0] if_asid;
  logic [VELA_VMID_W-1:0] if_vmid;
  logic                 if_va_canon;
  logic                 if_addr_in_range;
  logic [VELA_GVPN_W-1:0] if_req_gvpn;
  logic [VELA_GVPN_W-1:0] fdip_gvpn;
  logic                 itlb_hit;
  logic [VELA_PPN_W-1:0]  itlb_ppn;
  logic [7:0]           itlb_flags;
  logic [3:0]           itlb_g_flags;
  logic [1:0]           itlb_pg_size;

  logic                 itlb_miss_valid;
  logic                 itlb_miss_bypass_stlb;
  logic                 itlb_refill_valid;
  logic                 itlb_refill_fault;
  logic                 itlb_refill_guest_fault;
  logic                 itlb_refill_access_fault;
  logic [VELA_GPA_W-1:0]  itlb_refill_gpa;
  logic                 itlb_refill_v_mode;
  logic                 itlb_refill_s1_bare;
  logic                 itlb_refill_s2_bare;
  logic [VELA_VMID_W-1:0] itlb_refill_vmid;
  logic [VELA_GVPN_W-1:0] itlb_refill_vpn;
  logic [VELA_ASID_W-1:0] itlb_refill_asid;
  logic [VELA_PPN_W-1:0]  itlb_refill_ppn;
  logic [7:0]           itlb_refill_flags;
  logic [3:0]           itlb_refill_g_flags;
  logic [1:0]           itlb_refill_pg_size;

  assign if_v_mode        = VELA_ENABLE_H && csr_live.v_mode;
  assign if_s1_bare       = (csr_live.satp[63:60] != 4'd8) || (!if_v_mode && (csr_live.priv == PRIV_M));
  assign if_s2_bare       = !if_v_mode || (csr_live.hgatp[63:60] != 4'd8);
  assign if_vm_en         = if_v_mode ? (!if_s1_bare || !if_s2_bare) : !if_s1_bare;
  assign if_asid          = csr_live.satp[59:44];
  assign if_vmid          = csr_live.hgatp[57:44];
  assign if_va_canon      = (ifu_req_vaddr[63:38] == 26'd0) || (ifu_req_vaddr[63:38] == 26'h3FF_FFFF);
  assign if_addr_in_range = if_s1_bare ? (ifu_req_vaddr[63:VELA_GPA_W] == 23'd0) : if_va_canon;
  assign if_req_gvpn      = if_s1_bare ? ifu_req_vaddr[VELA_GPA_W-1:12]  : {2'b00, ifu_req_vaddr[38:12]};
  assign fdip_gvpn        = if_s1_bare ? ftq_pref_vaddr[VELA_GPA_W-1:12] : {2'b00, ftq_pref_vaddr[38:12]};

  // Dedicated Port-1 I-TLB lookup for FDIP v2 (zero demand starvation, cross-4KiB-page Hit-Only!)
  logic fdip_canon_c;
  logic fdip_in_range_c;
  logic fdip_itlb1_req_c;
  assign fdip_canon_c     = (ftq_pref_vaddr[63:38] == 26'd0) || (ftq_pref_vaddr[63:38] == 26'h3FF_FFFF);
  assign fdip_in_range_c  = if_s1_bare ? (ftq_pref_vaddr[63:VELA_GPA_W] == 23'd0) : fdip_canon_c;
  assign fdip_itlb1_req_c = CFG_ICACHE_FDIP && ftq_pref_valid && fdip_in_range_c &&
                            if_vm_en && !fe_flush && !dc_flushing;

  logic                 itlb1_hit;
  logic [VELA_PPN_W-1:0]  itlb1_ppn;
  logic [7:0]           itlb1_flags;
  logic [3:0]           itlb1_g_flags;
  logic [1:0]           itlb1_pg_size;

  vela_tlb #(
    .ENTRIES (VELA_ITLB_ENTRIES),
    .IDX_W   ($clog2(VELA_ITLB_ENTRIES))
  ) u_itlb (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .sfence_valid_i   (trap_flush.sfence_valid),
    .sfence_scope_i   (trap_flush.sfence_scope),
    .sfence_v_mode_i  (trap_flush.sfence_v_mode),
    .sfence_vmid_i    (trap_flush.sfence_vmid),
    .sfence_asid_i    (trap_flush.sfence_asid),
    .sfence_vpn_i     (trap_flush.sfence_vpn),
    .req_valid_i      (ifu_req_valid && if_addr_in_range && if_vm_en && !fe_flush),
    .req_v_mode_i     (if_v_mode),
    .req_s1_bare_i    (if_s1_bare),
    .req_s2_bare_i    (if_s2_bare),
    .req_vmid_i       (if_vmid),
    .req_vpn_i        (if_req_gvpn),
    .req_asid_i       (if_asid),
    .hit_o            (itlb_hit),
    .hit_ppn_o        (itlb_ppn),
    .hit_flags_o      (itlb_flags),
    .hit_g_flags_o    (itlb_g_flags),
    .hit_pg_size_o    (itlb_pg_size),
    .req1_valid_i     (fdip_itlb1_req_c),
    .req1_v_mode_i    (if_v_mode),
    .req1_s1_bare_i   (if_s1_bare),
    .req1_s2_bare_i   (if_s2_bare),
    .req1_vmid_i      (if_vmid),
    .req1_vpn_i       (fdip_gvpn),
    .req1_asid_i      (if_asid),
    .hit1_o           (itlb1_hit),
    .hit1_ppn_o       (itlb1_ppn),
    .hit1_flags_o     (itlb1_flags),
    .hit1_g_flags_o   (itlb1_g_flags),
    .hit1_pg_size_o   (itlb1_pg_size),
    .refill_valid_i   (itlb_refill_valid && !itlb_refill_fault),
    .refill_v_mode_i  (itlb_refill_v_mode),
    .refill_s1_bare_i (itlb_refill_s1_bare),
    .refill_s2_bare_i (itlb_refill_s2_bare),
    .refill_vmid_i    (itlb_refill_vmid),
    .refill_vpn_i     (itlb_refill_vpn),
    .refill_asid_i    (itlb_refill_asid),
    .refill_ppn_i     (itlb_refill_ppn),
    .refill_flags_i   (itlb_refill_flags),
    .refill_g_flags_i (itlb_refill_g_flags),
    .refill_pg_size_i (itlb_refill_pg_size)
  );

  // I-TLB permission check (Sv39 + Sv39x4) & I$ dispatch
  logic                  ic_req_valid;
  logic [VELA_PADDR_W-1:0] ic_req_paddr;
  logic                  ic_req_ready;
  logic                  ic_rsp_valid;
  logic [127:0]          ic_rsp_data;
  logic                  ic_rsp_err;

  logic                  if_synth_err_fire_c;
  logic [4:0]            if_synth_exc_code_c;
  logic [VELA_GPA_W-3:0]   if_synth_tval2_c;
  logic                  if_synth_err_q;
  logic [4:0]            if_synth_exc_code_q;
  logic [VELA_GPA_W-3:0]   if_synth_tval2_q;

  // Separate I-TLB permission & miss generation from refill consumption (zero combinational loop!)
  logic itlb_s1_ok_c;
  logic itlb_s2_ok_c;
  logic itlb_need_s2_rewalk_c;

  always_comb begin
    itlb_s1_ok_c = 1'b1;
    if (!if_s1_bare) begin
      itlb_s1_ok_c = itlb_flags[6] && itlb_flags[3];
      if ((csr_live.priv == PRIV_U) && !itlb_flags[4]) itlb_s1_ok_c = 1'b0;
      if ((csr_live.priv == PRIV_S) &&  itlb_flags[4]) itlb_s1_ok_c = 1'b0; // S/VS NEVER executes U-pages
    end
    itlb_s2_ok_c          = (!if_v_mode || if_s2_bare) ? 1'b1 : itlb_g_flags[2]; // Stage-2 X bit
    itlb_need_s2_rewalk_c = itlb_hit && if_v_mode && !if_s2_bare && itlb_s1_ok_c && !itlb_s2_ok_c;
    itlb_miss_valid       = ifu_req_valid && !fe_flush && !dc_flushing && !if_synth_err_q &&
                            if_vm_en && if_addr_in_range && (!itlb_hit || itlb_need_s2_rewalk_c);
    itlb_miss_bypass_stlb = itlb_miss_valid && itlb_need_s2_rewalk_c;
  end

  always_comb begin
    ic_req_valid        = 1'b0;
    ic_req_paddr        = ifu_req_vaddr[VELA_PADDR_W-1:0];
    ifu_req_ready       = 1'b0;
    if_synth_err_fire_c = 1'b0;
    if_synth_exc_code_c = EXC_INSN_ACCESS_FAULT;
    if_synth_tval2_c    = {(VELA_GPA_W-2){1'b0}};

    if (ifu_req_valid && !fe_flush && !dc_flushing && !if_synth_err_q) begin
      if (!if_vm_en) begin
        if (|ifu_req_vaddr[63:VELA_PADDR_W]) begin
          ifu_req_ready       = 1'b1;
          if_synth_err_fire_c = 1'b1;
          if_synth_exc_code_c = EXC_INSN_ACCESS_FAULT;
        end else begin
          ic_req_valid  = 1'b1;
          ic_req_paddr  = ifu_req_vaddr[VELA_PADDR_W-1:0];
          ifu_req_ready = ic_req_ready;
        end
      end else if (!if_addr_in_range) begin
        ifu_req_ready       = 1'b1;
        if_synth_err_fire_c = 1'b1;
        if_synth_exc_code_c = if_s1_bare ? EXC_INSN_GUEST_PF : EXC_INSN_PAGE_FAULT;
        if_synth_tval2_c    = {(VELA_GPA_W-2){1'b0}};
      end else if (itlb_hit && !itlb_need_s2_rewalk_c) begin
        if (!itlb_s1_ok_c) begin
          ifu_req_ready       = 1'b1;
          if_synth_err_fire_c = 1'b1;
          if_synth_exc_code_c = EXC_INSN_PAGE_FAULT;
        end else begin
          case (itlb_pg_size)
            PG_1G:   ic_req_paddr = {itlb_ppn[27:18], ifu_req_vaddr[29:0]};
            PG_2M:   ic_req_paddr = {itlb_ppn[27:9],  ifu_req_vaddr[20:0]};
            default: ic_req_paddr = {itlb_ppn[27:0],  ifu_req_vaddr[11:0]};
          endcase
          ic_req_valid  = 1'b1;
          ifu_req_ready = ic_req_ready;
        end
      end else begin
        if (itlb_refill_valid && itlb_refill_fault &&
            (itlb_refill_v_mode == if_v_mode) &&
            (itlb_refill_s1_bare == if_s1_bare) &&
            (itlb_refill_s2_bare == if_s2_bare) &&
            (!if_v_mode || if_s2_bare || (itlb_refill_vmid == if_vmid)) &&
            (itlb_refill_vpn == if_req_gvpn) &&
            (if_s1_bare || (itlb_refill_asid == if_asid))) begin
          ifu_req_ready       = 1'b1;
          if_synth_err_fire_c = 1'b1;
          if (itlb_refill_access_fault) begin
            if_synth_exc_code_c = EXC_INSN_ACCESS_FAULT;
          end else if (itlb_refill_guest_fault) begin
            if_synth_exc_code_c = EXC_INSN_GUEST_PF;
            if_synth_tval2_c    = itlb_refill_gpa[VELA_GPA_W-1:2];
          end else begin
            if_synth_exc_code_c = EXC_INSN_PAGE_FAULT;
          end
        end
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      if_synth_err_q      <= 1'b0;
      if_synth_exc_code_q <= EXC_INSN_ACCESS_FAULT;
      if_synth_tval2_q    <= {(VELA_GPA_W-2){1'b0}};
    end else if (fe_flush) begin
      if_synth_err_q      <= 1'b0;
    end else begin
      if_synth_err_q      <= if_synth_err_fire_c;
      if_synth_exc_code_q <= if_synth_exc_code_c;
      if_synth_tval2_q    <= if_synth_tval2_c;
    end
  end

  // Coherence-Safe Zero-Starvation FDIP I-TLB Port-1 Translation (hit-only & X-perm checked; ZERO wrong-path PTW!)
  logic                  fdip_pref_valid_c;
  logic [VELA_PADDR_W-1:0] fdip_pref_paddr_c;
  logic                  fdip_can_steal_c;

  localparam int IBUF_ENTRIES_P = (1 << CFG_IBUF_PTR_W);
  assign fdip_can_steal_c = (ibuf_free <= (IBUF_ENTRIES_P[CFG_IBUF_PTR_W:0] - {{(CFG_IBUF_PTR_W-3){1'b0}}, 4'd8}));

  always_comb begin
    fdip_pref_valid_c = 1'b0;
    fdip_pref_paddr_c = {VELA_PADDR_W{1'b0}};
    if (CFG_ICACHE_FDIP && ftq_pref_valid && !fe_flush && !dc_flushing && !trap_flush.fencei_valid) begin
      if (!if_vm_en) begin
        if (!( |ftq_pref_vaddr[63:VELA_PADDR_W] )) begin
          fdip_pref_valid_c = 1'b1;
          fdip_pref_paddr_c = ftq_pref_vaddr[VELA_PADDR_W-1:0];
        end
      end else if (itlb1_hit && fdip_in_range_c) begin
        // Parallel cross-page I-TLB Port-1 lookup (strict Stage-1 & Stage-2 X-permission check)
        logic p_x, p_u, p_a, p_ok, p_s2_ok;
        p_x     = itlb1_flags[3];
        p_u     = itlb1_flags[4];
        p_a     = itlb1_flags[6];
        p_s2_ok = (!if_v_mode || if_s2_bare) ? 1'b1 : itlb1_g_flags[2];
        p_ok    = p_s2_ok;
        if (!if_s1_bare) begin
          if (!(p_a && p_x)) p_ok = 1'b0;
          if ((csr_live.priv == PRIV_U) && !p_u) p_ok = 1'b0;
          if ((csr_live.priv == PRIV_S) &&  p_u) p_ok = 1'b0;
        end
        if (p_ok) begin
          fdip_pref_valid_c = 1'b1;
          case (itlb1_pg_size)
            PG_1G:   fdip_pref_paddr_c = {itlb1_ppn[27:18], ftq_pref_vaddr[29:0]};
            PG_2M:   fdip_pref_paddr_c = {itlb1_ppn[27:9],  ftq_pref_vaddr[20:0]};
            default: fdip_pref_paddr_c = {itlb1_ppn[27:0],  ftq_pref_vaddr[11:0]};
          endcase
        end
      end
    end
  end

  // Advance FTQ pref_q on I$ probe/drop acceptance, or skip untranslated/no-X page without deadlocking
  assign ftq_pref_pop_c = CFG_ICACHE_FDIP && ftq_pref_valid && !fe_flush && !dc_flushing &&
                          !trap_flush.fencei_valid &&
                          (fdip_pref_valid_c ? ic_fdip_pop : 1'b1);

  vela_icache #(
    .SETS                (VELA_ICACHE_SETS),
    .WAYS                (VELA_ICACHE_WAYS),
    .LINE_BYTES          (VELA_LINE_BYTES),
    .CFG_ICACHE_PREF     (CFG_ICACHE_PREF),
    .CFG_ICACHE_FDIP     (CFG_ICACHE_FDIP),
    .CFG_FDIP_V2         (CFG_FDIP_V2),
    .CFG_UNALIGNED_FETCH (CFG_UNALIGNED_FETCH && CFG_BPU_V2)
  ) u_icache (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .flush_i              (fe_flush),
    .fencei_valid_i       (trap_flush.fencei_valid),
    .req_valid_i          (ic_req_valid),
    .req_vaddr_i          (ifu_req_vaddr),
    .req_paddr_i          (ic_req_paddr),
    .req_ready_o          (ic_req_ready),
    .rsp_valid_o          (ic_rsp_valid),
    .rsp_data_o           (ic_rsp_data),
    .rsp_err_o            (ic_rsp_err),
    .fdip_pref_valid_i    (fdip_pref_valid_c),
    .fdip_pref_paddr_i    (fdip_pref_paddr_c),
    .fdip_pref_va_color_i (ftq_pref_vaddr[12]),
    .fdip_can_steal_i     (fdip_can_steal_c),
    .fdip_pop_o           (ic_fdip_pop),
    .backinv_valid_i      (l1_backinv_i.valid && l1_backinv_i.inv_ic),
    .backinv_paddr_i      (l1_backinv_i.paddr),
    .mem_req_o            (ic_mem_req_o),
    .mem_req_ready_i      (ic_mem_req_ready_i),
    .mem_rsp_i            (ic_mem_rsp_i),
    .cnt_hit_o            (cnt_ic_hit_o),
    .cnt_miss_o           (cnt_ic_miss_o),
    .cnt_pref_hit_o       (cnt_ic_pref_hit_o)
  );

  assign ifu_rsp_valid     = if_synth_err_q || ic_rsp_valid;
  assign ifu_rsp_data      = if_synth_err_q ? 128'd0 : ic_rsp_data;
  assign ifu_rsp_err       = if_synth_err_q || ic_rsp_err;
  assign ifu_rsp_exc_code  = if_synth_err_q ? if_synth_exc_code_q : EXC_INSN_ACCESS_FAULT;
  assign ifu_rsp_exc_tval2 = if_synth_err_q ? if_synth_tval2_q    : {(VELA_GPA_W-2){1'b0}};

  logic                         rename_fire;
  logic                         ibuf_deq_fire;
  dec_uop_t [VELA_DECODE_W-1:0]   rn_in_uop;
  logic                         dec_pipe_v_q;
  dec_uop_t [VELA_DECODE_W-1:0]   dec_pipe_uop_q;

  vela_ibuf #(
    .ENQ_W           (CFG_IFU_ENQ_W),
    .PTR_W           (CFG_IBUF_PTR_W),
    .DEQ_FEED_W      (IBUF_DEQ_FEED_W),
    .CFG_IBUF_BYPASS (CFG_IBUF_BYPASS)
  ) u_ibuf (
    .clk_i         (clk_i),
    .rst_ni        (rst_ni),
    .flush_i       (trap_flush.flush_valid),
    .br_mispred_i  (br_redir.valid && br_redir.mispred),
    .enq_pkt_i     (ifu_ibuf_pkt),
    .free_cnt_o    (ibuf_free),
    .deq_pkt_o     (ibuf_dec_pkt),
    .deq_fire_i    (ibuf_deq_fire),
    .deq_pop_cnt_i (dec_pop_cnt)
  );

  // ==========================================================================
  // Block C: 4-Wide Mid-End (Decode + Fusion -> [Dec-Pipe] -> Rename -> [DQ] -> Dispatch)
  // ==========================================================================
  // Scalar replay suppression: after a speculative fused load faults/replays, decode
  // the next bundle unfused so Inst A commits cleanly before Inst B traps!
  logic dec_nofuse_q;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      dec_nofuse_q <= 1'b0;
    end else if (fuse_replay_suppress) begin
      dec_nofuse_q <= 1'b1;
    end else if (ibuf_deq_fire) begin
      dec_nofuse_q <= 1'b0;
    end
  end

  vela_decode #(
    .IN_W                (IBUF_DEQ_FEED_W),
    .CFG_MACRO_FUSION    (CFG_MACRO_FUSION),
    .CFG_OP_CSA_AGU      (CFG_OP_CSA_AGU),
    .CFG_OP_HAMMOCK_PRED (CFG_OP_HAMMOCK_PRED),
    .CFG_DFG_DEAD_ELIM   (CFG_DFG_DEAD_ELIM)
  ) u_decode (
    .pkt_i               (ibuf_dec_pkt),
    .csr_live_i          (csr_live),
    .suppress_mem_fuse_i (dec_nofuse_q),
    .uop_o               (dec_uop),
    .pop_cnt_o           (dec_pop_cnt)
  );

  generate
    if (CFG_DEC_PIPE) begin : gen_dec_pipe
      logic dec_pipe_can_load;
      assign dec_pipe_can_load = !fe_flush && (!dec_pipe_v_q || rename_fire);
      assign ibuf_deq_fire     = dec_pipe_can_load && dec_uop[0].valid;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          dec_pipe_v_q <= 1'b0;
        end else if (fe_flush) begin
          dec_pipe_v_q <= 1'b0;
        end else if (dec_pipe_can_load) begin
          dec_pipe_v_q <= dec_uop[0].valid;
        end
      end

      always_ff @(posedge clk_i) begin
        if (dec_pipe_can_load) begin
          dec_pipe_uop_q <= dec_uop;
        end
      end

      assign rn_in_uop = dec_pipe_v_q ? dec_pipe_uop_q : '0;
    end else begin : gen_no_dec_pipe
      assign ibuf_deq_fire  = rename_fire;
      assign rn_in_uop      = dec_uop;
      assign dec_pipe_v_q   = 1'b0;
      assign dec_pipe_uop_q = '0;
    end
  endgenerate

  logic       crit_rob_upd_v;
  logic [5:0] crit_rob_upd_sig;
  logic       crit_rob_upd_inc;

  vela_rename #(
    .CFG_RN_LEAST_OCC   (CFG_RN_LEAST_OCC),
    .CFG_ZERO_IDIOM     (CFG_ZERO_IDIOM),
    .CFG_MOVE_ELIM      (CFG_MOVE_ELIM),
    .CFG_DUAL_BRU       (CFG_DUAL_BRU),
    .CFG_CONF_PRIO      (CFG_CONF_PRIO),
    .CFG_DFG_CRIT_V2    (CFG_DFG_CRIT_V2),
    .CFG_DUAL_LSU       (CFG_DUAL_LSU),
    .CFG_UNIFIED_MEM_IQ (CFG_UNIFIED_MEM_IQ),
    .CFG_RN_DP_DECOUPLE   (CFG_RN_DP_DECOUPLE),
    .CFG_DQ_DEPTH         (CFG_DQ_DEPTH),
    .CFG_AFFINE_RENAME    (CFG_AFFINE_RENAME),
    .CFG_AFFINE_PC_FILT   (CFG_AFFINE_PC_FILT),
    .CFG_AFFINE_SELF_ONLY (CFG_AFFINE_SELF_ONLY),
    .CFG_OP_HAMMOCK_PRED  (CFG_OP_HAMMOCK_PRED),
    .CFG_OP_DFG_FUSION    (CFG_OP_DFG_FUSION),
    .CFG_DFG_V2_SELFCLOB  (CFG_DFG_V2_SELFCLOB),
    .CFG_RN_DFG_PIPE      (CFG_RN_DFG_PIPE)
  ) u_rename (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .flush_i               (trap_flush.flush_valid),
    .dec_uop_i             (rn_in_uop),
    .rename_ready_o        (rename_ready),
    .rename_fire_o         (rename_fire),
    .rob_free_i            (rob_free),
    .rob_tail_i            (rob_tail),
    .iq_int0_free_i        (iq0_free),
    .iq_int1_free_i        (iq1_free),
    .iq_int2_free_i        (iq2_free),
    .iq_int3_free_i        (iq3_free),
    .iq_mem_free_i         (iqm_free),
    .iq_mem1_free_i        (iqm1_free),
    .iq_fp_free_i          (iqf_free),
    .iq_vec_free_i         (iqv_free),
    .lq_free_i             (lq_free),
    .lq_tail_i             (lq_tail),
    .sq_free_i             (sq_free),
    .sq_tail_i             (sq_tail),
    .cdb_wb_i              (wake_wb),
    .br_redir_i            (br_redir),
    .commit_valid_i        (commit_valid),
    .commit_rd_en_i        (commit_rd_en),
    .commit_rd_dom_i       (commit_rd_dom),
    .commit_arch_rd_i      (commit_arch_rd),
    .commit_pd_i           (commit_pd),
    .commit_old_pd_i       (commit_old_pd),
    .commit_is_move_elim_i (commit_is_move_elim),
    .commit_is_aff_elim_i  (commit_is_aff_elim),
    .commit_aff_delta_i    (commit_aff_delta),
    .commit_is_ham_sel_i   (commit_is_ham_sel),
    .commit_is_dfg_pin_i   (commit_is_dfg_pin),
    .crit_rob_upd_v_i      (crit_rob_upd_v),
    .crit_rob_upd_sig_i    (crit_rob_upd_sig),
    .crit_rob_upd_inc_i    (crit_rob_upd_inc),
    .rn_uop_o              (rn_uop),
    .dispatch_fire_o       (dispatch_fire),
    .stall_cause_o         (rn_stall_cause)
  );

  // ==========================================================================
  // Block D & E: 4-Wide OoO Backend & Non-Blocking Coherent Sv39 MemBlock
  // ==========================================================================
  vela_backend #(
    .CFG_BKU_TREE      (CFG_BKU_TREE),
    .CFG_BKU_PIPE2     (CFG_BKU_PIPE2),
    .CFG_DIV_EARLY_OUT (CFG_DIV_EARLY_OUT),
    .CFG_PIPE_ISSUE    (CFG_PIPE_ISSUE),
    .CFG_DUAL_BRU      (CFG_DUAL_BRU),
    .CFG_CONF_PRIO     (CFG_CONF_PRIO),
    .CFG_DFG_CRIT_V2   (CFG_DFG_CRIT_V2),
    .CFG_STA_STD_SPLIT (CFG_STA_STD_SPLIT),
    .CFG_SPEC_LD_WAKE  (CFG_SPEC_LD_WAKE),
    .CFG_L1_HIT_PRED     (CFG_L1_HIT_PRED),
    .CFG_DUAL_LSU        (CFG_DUAL_LSU),
    .CFG_UNIFIED_MEM_IQ  (CFG_UNIFIED_MEM_IQ),
    .CFG_MEM_IQ_ENTRIES  (CFG_MEM_IQ_ENTRIES),
    .CFG_ASYM_INT_IQ     (CFG_ASYM_INT_IQ),
    .CFG_OP_HAMMOCK_PRED (CFG_OP_HAMMOCK_PRED),
    .CFG_OP_DFG_FUSION   (CFG_OP_DFG_FUSION),
    .CFG_DFG_DEAD_ELIM   (CFG_DFG_DEAD_ELIM)
  ) u_backend (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .irq_meip_i           (irq_meip_i),
    .irq_mtip_i           (irq_mtip_i),
    .irq_msip_i           (irq_msip_i),
    .irq_seip_i           (irq_seip_i),
    .mtime_i              (mtime_i),
    .disp_uop_i           (rn_uop),
    .rob_free_o           (rob_free),
    .rob_tail_o           (rob_tail),
    .iq_int0_free_o       (iq0_free),
    .iq_int1_free_o       (iq1_free),
    .iq_int2_free_o       (iq2_free),
    .iq_int3_free_o       (iq3_free),
    .iq_mem_free_o        (iqm_free),
    .iq_mem1_free_o       (iqm1_free),
    .iq_fp_free_o         (iqf_free),
    .iq_vec_free_o        (iqv_free),
    .vmem_req_o           (vmem_req),
    .vmem_req_ready_i     (vmem_req_ready),
    .vmem_rsp_i           (vmem_rsp),
    .ex_ftq_idx_o         (ex_ftq_idx),
    .ex_ftq_off_o         (ex_ftq_off),
    .ex_pc_i              (ex_pc),
    .ex_pred_tgt_i        (ex_pred_tgt),
    .rob_ftq_idx_o        (rob_ftq_idx),
    .rob_ftq_off_o        (rob_ftq_off),
    .rob_pc_i             (rob_pc),
    .commit_ftq_pop_cnt_o (commit_ftq_pop_cnt),
    .mem_issue_o          (mem_issue),
    .mem_ftq_idx_o        (mem_ftq_idx),
    .mem_ftq_off_o        (mem_ftq_off),
    .mem1_issue_o         (mem1_issue),
    .mem1_ftq_idx_o       (mem1_ftq_idx),
    .mem1_ftq_off_o       (mem1_ftq_off),
    .mem_std_o            (mem_std),
    .rob_head_o           (rob_head),
    .mem_issue_ready_i    (mem_issue_ready),
    .mem_wb_i             (mem_wb),
    .mem1_issue_ready_i   (mem1_issue_ready),
    .mem1_wb_i            (mem1_wb),
    .std_done_valid_i     (std_done_valid),
    .std_done_rob_idx_i   (std_done_rob_idx),
    .sq_empty_i           (sq_empty),
    .mem_viol_valid_i     (mem_viol_valid),
    .mem_viol_rob_idx_i   (mem_viol_rob_idx),
    .mem_replay_o         (mem_replay),
    .mem_replay_pc_o      (mem_replay_pc),
    .commit_store_o       (commit_store),
    .commit_store_cnt_o   (commit_store_cnt),
    .commit_sq_idx_o      (commit_sq_idx),
    .commit_load_o        (commit_load),
    .commit_load_cnt_o    (commit_load_cnt),
    .cdb_wb_o             (cdb_wb),
    .wake_wb_o            (wake_wb),
    .wb_dig_o             (wb_dig),
    .br_redir_o           (br_redir),
    .br_redir2_o          (br_redir2),
    .trap_flush_o         (trap_flush),
    .csr_live_o           (csr_live),
    .commit_valid_o        (commit_valid),
    .commit_rd_en_o        (commit_rd_en),
    .commit_rd_dom_o       (commit_rd_dom),
    .commit_arch_rd_o      (commit_arch_rd),
    .commit_pd_o           (commit_pd),
    .commit_old_pd_o       (commit_old_pd),
    .commit_is_move_elim_o (commit_is_move_elim),
    .commit_is_aff_elim_o  (commit_is_aff_elim),
    .commit_aff_delta_o    (commit_aff_delta),
    .commit_is_ham_sel_o   (commit_is_ham_sel),
    .commit_is_dfg_pin_o   (commit_is_dfg_pin),
    .fuse_replay_suppress_o(fuse_replay_suppress),
    .crit_rob_upd_v_o      (crit_rob_upd_v),
    .crit_rob_upd_sig_o    (crit_rob_upd_sig),
    .crit_rob_upd_inc_o    (crit_rob_upd_inc),
    .rvfi_o                (rvfi_o)
  );

  vela_memblock #(
    .CFG_DCACHE_MSHR   (CFG_DCACHE_MSHR),
    .CFG_MEM_SPEC_LD   (CFG_MEM_SPEC_LD),
    .CFG_STLF_FAST     (CFG_STLF_FAST),
    .CFG_DCACHE_PREF   (CFG_DCACHE_PREF),
    .CFG_STA_STD_SPLIT (CFG_STA_STD_SPLIT),
    .CFG_LD_PRIO_DRAIN (CFG_LD_PRIO_DRAIN),
    .CFG_MSHR_COALESCE (CFG_MSHR_COALESCE),
    .CFG_PIPE_ST_DRAIN     (CFG_PIPE_ST_DRAIN),
    .CFG_NONBLOCK_ST_DRAIN (CFG_NONBLOCK_ST_DRAIN),
    .CFG_WC_MSHR           (CFG_WC_MSHR),
    .CFG_PTW_PWC           (CFG_PTW_PWC),
    .CFG_STORE_SETS        (CFG_STORE_SETS),
    .CFG_L1D_BERTI         (CFG_L1D_BERTI),
    .CFG_L1D_8BANK_XOR (CFG_L1D_8BANK_XOR),
    .CFG_DC_FAST_FILL  (CFG_DC_FAST_FILL),
    .CFG_BERTI_V6      (CFG_BERTI_V6),
    .CFG_BERTI_V7      (CFG_BERTI_V7)
  ) u_memblock (
    .clk_i                     (clk_i),
    .rst_ni                    (rst_ni),
    .flush_i                   (trap_flush.flush_valid),
    .trap_flush_i              (trap_flush),
    .br_redir_i                (br_redir),
    .csr_live_i                (csr_live),
    .alloc_i                   (mem_alloc),
    .lq_free_o                 (lq_free),
    .lq_tail_o                 (lq_tail),
    .sq_free_o                 (sq_free),
    .sq_tail_o                 (sq_tail),
    .issue_i                   (mem_issue),
    .issue_pc_i                (mem_pc),
    .issue_ready_o             (mem_issue_ready),
    .issue1_i                  (mem1_issue),
    .issue1_pc_i               (mem1_pc),
    .issue1_ready_o            (mem1_issue_ready),
    .mem_std_i                 (mem_std),
    .std_done_valid_o          (std_done_valid),
    .std_done_rob_idx_o        (std_done_rob_idx),
    .rob_head_i                (rob_head),
    .commit_store_i            (commit_store),
    .commit_store_cnt_i        (commit_store_cnt),
    .commit_sq_idx_i           (commit_sq_idx),
    .commit_load_i             (commit_load),
    .commit_load_cnt_i         (commit_load_cnt),
    .mem_replay_i              (mem_replay),
    .mem_replay_pc_i           (mem_replay_pc),
    .sq_empty_o                (sq_empty),
    .mem_viol_valid_o          (mem_viol_valid),
    .mem_viol_rob_idx_o        (mem_viol_rob_idx),
    .wb_o                      (mem_wb),
    .wb1_o                     (mem1_wb),
    .vmem_req_i                (vmem_req),
    .vmem_req_ready_o          (vmem_req_ready),
    .vmem_rsp_o                (vmem_rsp),
    .itlb_miss_valid_i         (itlb_miss_valid),
    .itlb_miss_bypass_stlb_i   (itlb_miss_bypass_stlb),
    .itlb_miss_v_mode_i        (if_v_mode),
    .itlb_miss_s1_bare_i       (if_s1_bare),
    .itlb_miss_s2_bare_i       (if_s2_bare),
    .itlb_miss_vmid_i          (if_vmid),
    .itlb_miss_vaddr_i         (ifu_req_vaddr),
    .itlb_miss_asid_i          (if_asid),
    .itlb_refill_valid_o       (itlb_refill_valid),
    .itlb_refill_fault_o       (itlb_refill_fault),
    .itlb_refill_guest_fault_o (itlb_refill_guest_fault),
    .itlb_refill_access_fault_o(itlb_refill_access_fault),
    .itlb_refill_gpa_o         (itlb_refill_gpa),
    .itlb_refill_v_mode_o      (itlb_refill_v_mode),
    .itlb_refill_s1_bare_o     (itlb_refill_s1_bare),
    .itlb_refill_s2_bare_o     (itlb_refill_s2_bare),
    .itlb_refill_vmid_o        (itlb_refill_vmid),
    .itlb_refill_vpn_o         (itlb_refill_vpn),
    .itlb_refill_asid_o        (itlb_refill_asid),
    .itlb_refill_ppn_o         (itlb_refill_ppn),
    .itlb_refill_flags_o       (itlb_refill_flags),
    .itlb_refill_g_flags_o     (itlb_refill_g_flags),
    .itlb_refill_pg_size_o     (itlb_refill_pg_size),
    .dc_flushing_o             (dc_flushing),
    .dc_mem_req_o              (dc_mem_req_o),
    .dc_mem_req_ready_i        (dc_mem_req_ready_i),
    .dc_mem_rsp_i              (dc_mem_rsp_i),
    .mmio_req_o                (mmio_req_o),
    .mmio_req_ready_i          (mmio_req_ready_i),
    .mmio_rsp_i                (mmio_rsp_i),
    .ptw_mem_req_valid_o       (ptw_mem_req_valid_o),
    .ptw_mem_req_paddr_o       (ptw_mem_req_paddr_o),
    .ptw_mem_req_ready_i       (ptw_mem_req_ready_i),
    .ptw_mem_rsp_valid_i       (ptw_mem_rsp_valid_i),
    .ptw_mem_rsp_rdata_i       (ptw_mem_rsp_rdata_i),
    .ptw_mem_rsp_err_i         (ptw_mem_rsp_err_i),
    .cnt_dc_hit_o              (cnt_dc_hit_o),
    .cnt_dc_miss_o             (cnt_dc_miss_o),
    .cnt_dc_wb_o               (cnt_dc_wb_o),
    .cnt_mem_viol_o            (cnt_mem_viol_o),
    .cnt_stlf_fast_o           (cnt_stlf_fast_o),
    .cnt_pref_issued_o         (cnt_pref_issued_o),
    .dc_backinv_valid_i        (l1_backinv_i.valid && l1_backinv_i.inv_dc),
    .dc_backinv_paddr_i        (l1_backinv_i.paddr),
    .cnt_dc_coalesce_o         (cnt_dc_coalesce_o)
  );

  // Branch, Replay & Top-Down TMAM Pipeline Stall Performance Counters
  logic [31:0] cnt_br_total_q, cnt_br_mispred_q, cnt_mem_replay_q;
  logic [31:0] cnt_fe_empty_q, cnt_fe_partial_q;
  logic [31:0] cnt_stall_rob_q, cnt_stall_iq_int_q, cnt_stall_iq_mem_q;
  logic [31:0] cnt_stall_lq_sq_q, cnt_stall_fl_chk_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cnt_br_total_q     <= 32'd0;
      cnt_br_mispred_q   <= 32'd0;
      cnt_mem_replay_q   <= 32'd0;
      cnt_fe_empty_q     <= 32'd0;
      cnt_fe_partial_q   <= 32'd0;
      cnt_stall_rob_q    <= 32'd0;
      cnt_stall_iq_int_q <= 32'd0;
      cnt_stall_iq_mem_q <= 32'd0;
      cnt_stall_lq_sq_q  <= 32'd0;
      cnt_stall_fl_chk_q <= 32'd0;
    end else begin
      if (br_redir.valid || br_redir2.valid) begin
        cnt_br_total_q <= cnt_br_total_q + {31'd0, br_redir.valid} + {31'd0, br_redir2.valid};
        if (br_redir.valid && br_redir.mispred) begin
          cnt_br_mispred_q <= cnt_br_mispred_q + 32'd1;
        end
      end
      if (mem_replay) begin
        cnt_mem_replay_q <= cnt_mem_replay_q + 32'd1;
      end
      if (!fe_flush) begin
        if (rn_stall_cause[5]) begin
          cnt_fe_empty_q <= cnt_fe_empty_q + 32'd1;
        end else if (dispatch_fire) begin
          if (!rn_uop[3].valid) cnt_fe_partial_q <= cnt_fe_partial_q + 32'd1;
        end else begin
          if (rn_stall_cause[0]) cnt_stall_rob_q    <= cnt_stall_rob_q    + 32'd1;
          if (rn_stall_cause[1]) cnt_stall_fl_chk_q <= cnt_stall_fl_chk_q + 32'd1;
          if (rn_stall_cause[2]) cnt_stall_iq_int_q <= cnt_stall_iq_int_q + 32'd1;
          if (rn_stall_cause[3]) cnt_stall_iq_mem_q <= cnt_stall_iq_mem_q + 32'd1;
          if (rn_stall_cause[4]) cnt_stall_lq_sq_q  <= cnt_stall_lq_sq_q  + 32'd1;
        end
      end
    end
  end

  assign cnt_br_total_o     = cnt_br_total_q;
  assign cnt_br_mispred_o   = cnt_br_mispred_q;
  assign cnt_mem_replay_o   = cnt_mem_replay_q;
  assign cnt_fe_empty_o     = cnt_fe_empty_q;
  assign cnt_fe_partial_o   = cnt_fe_partial_q;
  assign cnt_stall_rob_o    = cnt_stall_rob_q;
  assign cnt_stall_iq_int_o = cnt_stall_iq_int_q;
  assign cnt_stall_iq_mem_o = cnt_stall_iq_mem_q;
  assign cnt_stall_lq_sq_o  = cnt_stall_lq_sq_q;
  assign cnt_stall_fl_chk_o = cnt_stall_fl_chk_q;

  wire unused_m2_ok = rename_ready ^ rename_fire ^ dec_pipe_v_q ^ (^dec_pipe_uop_q) ^
                      (^itlb_flags) ^ (^itlb_g_flags) ^ (^itlb_refill_gpa[1:0]) ^
                      itlb1_hit ^ (^itlb1_ppn) ^ (^itlb1_flags) ^ (^itlb1_g_flags) ^ (^itlb1_pg_size) ^
                      (^cdb_wb) ^ (^wb_dig) ^ (^ftq_alloc_idx) ^ (^ftq_redir_start_pc) ^ (^ftq_redir_meta);
endmodule

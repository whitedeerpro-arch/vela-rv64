// SPDX-License-Identifier: MIT
// Vela-RV64 4-Wide Superscalar OoO RV64IMACBK CPU Core Top (RV64GCBKHV Interfaces Frozen)
// Connects: BPU -> FTQ -> 16B IFU -> IBuf -> 4W Decode -> 4W Rename -> 5-IQ Backend <-> MemBlock

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_cpu_top (
  input  logic                          clk_i,
  input  logic                          rst_ni,

  // External Interrupts & CLINT mtime
  input  logic                          irq_meip_i,
  input  logic                          irq_mtip_i,
  input  logic                          irq_msip_i,
  input  logic                          irq_seip_i,
  input  logic [63:0]                   mtime_i,

  // 128-bit Instruction Fetch Port (M1 direct RAM/ROM; M2 32 KB 8-Way VIPT I$)
  output logic                          imem_req_valid_o,
  output logic [VELA_XLEN-1:0]            imem_req_addr_o,
  input  logic                          imem_rsp_valid_i,
  input  logic [127:0]                  imem_rsp_data_i,
  input  logic                          imem_rsp_err_i,

  // 64-bit Data Memory Port (M1 direct RAM/MMIO; M2 32 KB 8-Way VIPT D$ + Sv39)
  output logic                          dmem_req_valid_o,
  output logic                          dmem_req_we_o,
  output logic [VELA_XLEN-1:0]            dmem_req_addr_o,
  output logic [VELA_XLEN-1:0]            dmem_req_wdata_o,
  output logic [7:0]                    dmem_req_wstrb_o,
  input  logic                          dmem_rsp_valid_i,
  input  logic [VELA_XLEN-1:0]            dmem_rsp_rdata_i,
  input  logic                          dmem_rsp_err_i,

  // 4-Wide RVFI Lockstep Diff-Test Observation Port
  output rvfi_pkt_t [VELA_COMMIT_W-1:0]   rvfi_o
);
  // Global redirects & state broadcasts
  trap_flush_t trap_flush;
  br_redir_t   br_redir;
  csr_live_t   csr_live;
  cdb_wb_t [VELA_CDB_W-1:0] cdb_wb;
  cdb_wb_t [VELA_CDB_W-1:0] wake_wb_unused;
  logic [5:0]             stall_cause_unused;

  // BPU <-> FTQ <-> IFU <-> IBuf
  bpu_pred_t   bpu_pred;
  bpu_train_t  bpu_train;
  logic        ftq_ready;
  logic        ftq_ifu_valid;
  logic [VELA_FTQ_W-1:0] ftq_ifu_idx;
  ftq_ifu_req_t       ftq_ifu_req;
  logic               ftq_ifu_pop;
  ifu_phantom_redir_t ifu_phantom_redir_unused;

  logic [4:0]  ibuf_free;
  if_ibuf_pkt_t [VELA_FETCH_W-1:0]  ifu_ibuf_pkt;
  if_ibuf_pkt_t [VELA_DECODE_W-1:0] ibuf_dec_pkt;
  logic [2:0]                     dec_pop_cnt;

  // Decode -> Rename -> Backend / MemBlock
  dec_uop_t [VELA_DECODE_W-1:0]   dec_uop;
  rn_uop_t  [VELA_DISPATCH_W-1:0] rn_uop;
  logic                         rename_ready;
  logic                         dispatch_fire;

  // Resource credits & indices
  logic [VELA_ROB_W:0]   rob_free;
  logic [VELA_ROB_W-1:0] rob_tail;
  logic [VELA_IQ_W:0]    iq0_free, iq1_free, iq2_free, iq3_free, iqm_free, iqm1_free_unused, iqf_free, iqv_free;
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
  logic [2:0]                                    commit_ftq_pop_cnt;
  logic [VELA_FTQ_W-1:0]                           mem_ftq_idx_unused;
  logic [VELA_FETCH_OFF_W-1:0]                     mem_ftq_off_unused;
  logic [VELA_XLEN-1:0]                            mem_pc_unused;
  logic [VELA_FTQ_W-1:0]                           mem1_ftq_idx_unused;
  logic [VELA_FETCH_OFF_W-1:0]                     mem1_ftq_off_unused;
  logic [VELA_XLEN-1:0]                            mem1_pc_unused;
  mem_issue_t                                    mem1_issue_unused;
  logic [VELA_ROB_W-1:0]                           rob_head_unused;

  // Commit reclaim & MemBlock handshake
  logic [VELA_COMMIT_W-1:0]                  commit_valid;
  logic [VELA_COMMIT_W-1:0]                  commit_rd_en;
  logic [VELA_COMMIT_W-1:0][1:0]             commit_rd_dom;
  logic [VELA_COMMIT_W-1:0][VELA_AREG_W-1:0]   commit_arch_rd;
  logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]    commit_pd;
  logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]    commit_old_pd;
  logic [VELA_COMMIT_W-1:0]                  commit_is_move_elim;

  mem_issue_t mem_issue;
  logic       mem_issue_ready;
  cdb_wb_t    mem_wb;
  logic       commit_store;
  logic [2:0] commit_store_cnt;
  logic [VELA_SQ_W-1:0] commit_sq_idx;
  logic       commit_load;
  logic [2:0] commit_load_cnt;
  logic                mem_replay_unused;
  logic [VELA_XLEN-1:0]  mem_replay_pc_unused;
  logic                ftq_pref_v_unused;
  logic [VELA_XLEN-1:0]  ftq_pref_va_unused;
  logic [VELA_FTQ_W-1:0]      ftq_alloc_idx_unused;
  logic [VELA_PC_HW_W-1:0]    ftq_redir_pc_unused;
  logic [VELA_BPU_META_W-1:0] ftq_redir_meta_unused;
  logic [VELA_DISPATCH_W-1:0][7:0] disp_pc_idx_unused;
  br_redir_t                br_redir2_unused;

  mem_alloc_t [VELA_DISPATCH_W-1:0] mem_alloc;
  always_comb begin
    for (int d = 0; d < VELA_DISPATCH_W; d++) begin
      mem_alloc[d].valid       = rn_uop[d].valid;
      mem_alloc[d].is_load     = rn_uop[d].is_load;
      mem_alloc[d].is_store    = rn_uop[d].is_store;
      mem_alloc[d].rob_idx     = rn_uop[d].rob_idx;
      mem_alloc[d].br_dep_mask = rn_uop[d].br_dep_mask;
      mem_alloc[d].pc_idx      = 8'd0;
    end
  end

  // ==========================================================================
  // Block A & B: 4-Wide Frontend (BPU -> FTQ -> IFU -> IBuf)
  // ==========================================================================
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

  vela_ftq #(
    .CFG_COMMIT_TRAIN (1'b0)
  ) u_ftq (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .flush_i              (trap_flush.flush_valid),
    .br_redir_i           (br_redir),
    .br_redir2_i          (br_redir2_unused),
    .bpu_pred_i           (bpu_pred),
    .bpu_ovrd_i           ('0),
    .s3_meta_i            ('0),
    .ifu_phantom_redir_i  ('0),
    .ftq_ready_o          (ftq_ready),
    .bpu_alloc_idx_o      (ftq_alloc_idx_unused),
    .redir_start_pc_o     (ftq_redir_pc_unused),
    .redir_meta_o         (ftq_redir_meta_unused),
    .ifu_req_valid_o      (ftq_ifu_valid),
    .ifu_req_idx_o        (ftq_ifu_idx),
    .ifu_req_o            (ftq_ifu_req),
    .ifu_req_pop_i        (ftq_ifu_pop),
    .pref_valid_o         (ftq_pref_v_unused),
    .pref_vaddr_o         (ftq_pref_va_unused),
    .pref_pop_i           (1'b0),
    .ex_ftq_idx_i         (ex_ftq_idx),
    .ex_ftq_off_i         (ex_ftq_off),
    .ex_pc_o              (ex_pc),
    .ex_pred_tgt_o        (ex_pred_tgt),
    .rob_ftq_idx_i        (rob_ftq_idx),
    .rob_ftq_off_i        (rob_ftq_off),
    .rob_pc_o             (rob_pc),
    .mem_ftq_idx_i        (mem_ftq_idx_unused),
    .mem_ftq_off_i        (mem_ftq_off_unused),
    .mem_pc_o             (mem_pc_unused),
    .mem1_ftq_idx_i       (mem1_ftq_idx_unused),
    .mem1_ftq_off_i       (mem1_ftq_off_unused),
    .mem1_pc_o            (mem1_pc_unused),
    .disp_ftq_idx_i       ('0),
    .disp_ftq_off_i       ('0),
    .disp_pc_idx_o        (disp_pc_idx_unused),
    .commit_ftq_pop_cnt_i (commit_ftq_pop_cnt),
    .bpu_train_o          (bpu_train)
  );

  vela_ifu u_ifu (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .flush_i          (trap_flush.flush_valid),
    .br_mispred_i     (br_redir.valid && br_redir.mispred),
    .ftq_req_valid_i  (ftq_ifu_valid),
    .ftq_req_idx_i    (ftq_ifu_idx),
    .ftq_req_i        (ftq_ifu_req),
    .ftq_req_pop_o    (ftq_ifu_pop),
    .bpu_ovrd_i       ('0),
    .s3_meta_i        ('0),
    .phantom_redir_o  (ifu_phantom_redir_unused),
    .imem_req_valid_o    (imem_req_valid_o),
    .imem_req_addr_o     (imem_req_addr_o),
    .imem_req_ready_i    (1'b1),
    .imem_rsp_valid_i    (imem_rsp_valid_i),
    .imem_rsp_data_i     (imem_rsp_data_i),
    .imem_rsp_err_i      (imem_rsp_err_i),
    .imem_rsp_exc_code_i  (EXC_INSN_ACCESS_FAULT),
    .imem_rsp_exc_tval2_i ({(VELA_GPA_W-2){1'b0}}),
    .ibuf_free_i      (ibuf_free),
    .ibuf_pkt_o       (ifu_ibuf_pkt)
  );

  vela_ibuf #(
    .CFG_IBUF_BYPASS (1'b0)
  ) u_ibuf (
    .clk_i         (clk_i),
    .rst_ni        (rst_ni),
    .flush_i       (trap_flush.flush_valid),
    .br_mispred_i  (br_redir.valid && br_redir.mispred),
    .enq_pkt_i     (ifu_ibuf_pkt),
    .free_cnt_o    (ibuf_free),
    .deq_pkt_o     (ibuf_dec_pkt),
    .deq_fire_i    (dispatch_fire),
    .deq_pop_cnt_i (dec_pop_cnt)
  );

  // ==========================================================================
  // Block C: 4-Wide Mid-End (Decode -> Rename)
  // ==========================================================================
  vela_decode #(
    .IN_W             (VELA_DECODE_W),
    .CFG_MACRO_FUSION (1'b1),
    .CFG_OP_CSA_AGU   (1'b0)
  ) u_decode (
    .pkt_i               (ibuf_dec_pkt),
    .csr_live_i          (csr_live),
    .suppress_mem_fuse_i (1'b0),
    .uop_o               (dec_uop),
    .pop_cnt_o           (dec_pop_cnt)
  );

  logic       rename_fire_unused;
  logic       crit_rob_upd_v_unused;
  logic [5:0] crit_rob_upd_sig_unused;
  logic       crit_rob_upd_inc_unused;
  logic [VELA_COMMIT_W-1:0]       commit_is_aff_elim;
  logic [VELA_COMMIT_W-1:0][11:0] commit_aff_delta;
  logic [VELA_COMMIT_W-1:0]       commit_is_ham_sel;
  logic [VELA_COMMIT_W-1:0]       commit_is_dfg_pin;
  logic                         fuse_replay_suppress_unused;

  vela_rename #(
    .CFG_DUAL_LSU (1'b0)
  ) u_rename (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .flush_i               (trap_flush.flush_valid),
    .dec_uop_i             (dec_uop),
    .rename_ready_o        (rename_ready),
    .rename_fire_o         (rename_fire_unused),
    .rob_free_i            (rob_free),
    .rob_tail_i            (rob_tail),
    .iq_int0_free_i        (iq0_free),
    .iq_int1_free_i        (iq1_free),
    .iq_int2_free_i        (iq2_free),
    .iq_int3_free_i        (iq3_free),
    .iq_mem_free_i         (iqm_free),
    .iq_mem1_free_i        (iqm1_free_unused),
    .iq_fp_free_i          (iqf_free),
    .iq_vec_free_i         (iqv_free),
    .lq_free_i             (lq_free),
    .lq_tail_i             (lq_tail),
    .sq_free_i             (sq_free),
    .sq_tail_i             (sq_tail),
    .cdb_wb_i              (cdb_wb),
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
    .crit_rob_upd_v_i      (crit_rob_upd_v_unused),
    .crit_rob_upd_sig_i    (crit_rob_upd_sig_unused),
    .crit_rob_upd_inc_i    (crit_rob_upd_inc_unused),
    .rn_uop_o              (rn_uop),
    .dispatch_fire_o       (dispatch_fire),
    .stall_cause_o         (stall_cause_unused)
  );

  // ==========================================================================
  // Block D & E: 4-Wide OoO Backend & Coherent MemBlock
  // ==========================================================================
  bpu_wb_dig_t [VELA_WB_DIG_PORTS-1:0] wb_dig_unused;
  mem_std_t                          mem_std_unused;

  vela_backend #(
    .CFG_DUAL_LSU       (1'b0),
    .CFG_UNIFIED_MEM_IQ (1'b0)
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
    .iq_mem1_free_o       (iqm1_free_unused),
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
    .mem_ftq_idx_o        (mem_ftq_idx_unused),
    .mem_ftq_off_o        (mem_ftq_off_unused),
    .mem1_issue_o         (mem1_issue_unused),
    .mem1_ftq_idx_o       (mem1_ftq_idx_unused),
    .mem1_ftq_off_o       (mem1_ftq_off_unused),
    .mem_std_o            (mem_std_unused),
    .rob_head_o           (rob_head_unused),
    .mem_issue_ready_i    (mem_issue_ready),
    .mem_wb_i             (mem_wb),
    .mem1_issue_ready_i   (1'b0),
    .mem1_wb_i            ('0),
    .std_done_valid_i     (1'b0),
    .std_done_rob_idx_i   ({VELA_ROB_W{1'b0}}),
    .sq_empty_i           (sq_empty),
    .mem_viol_valid_i     (1'b0),
    .mem_viol_rob_idx_i   ({VELA_ROB_W{1'b0}}),
    .mem_replay_o         (mem_replay_unused),
    .mem_replay_pc_o      (mem_replay_pc_unused),
    .commit_store_o       (commit_store),
    .commit_store_cnt_o   (commit_store_cnt),
    .commit_sq_idx_o      (commit_sq_idx),
    .commit_load_o        (commit_load),
    .commit_load_cnt_o    (commit_load_cnt),
    .cdb_wb_o             (cdb_wb),
    .wake_wb_o            (wake_wb_unused),
    .wb_dig_o             (wb_dig_unused),
    .br_redir_o           (br_redir),
    .br_redir2_o          (br_redir2_unused),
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
    .fuse_replay_suppress_o(fuse_replay_suppress_unused),
    .crit_rob_upd_v_o      (crit_rob_upd_v_unused),
    .crit_rob_upd_sig_o    (crit_rob_upd_sig_unused),
    .crit_rob_upd_inc_o    (crit_rob_upd_inc_unused),
    .rvfi_o                (rvfi_o)
  );

  vela_memblock_m1 u_memblock (
    .clk_i             (clk_i),
    .rst_ni            (rst_ni),
    .flush_i           (trap_flush.flush_valid),
    .br_redir_i        (br_redir),
    .alloc_i           (mem_alloc),
    .lq_free_o         (lq_free),
    .lq_tail_o         (lq_tail),
    .sq_free_o         (sq_free),
    .sq_tail_o         (sq_tail),
    .issue_i           (mem_issue),
    .issue_ready_o     (mem_issue_ready),
    .commit_store_i    (commit_store),
    .commit_store_cnt_i(commit_store_cnt),
    .commit_sq_idx_i   (commit_sq_idx),
    .commit_load_i     (commit_load),
    .commit_load_cnt_i (commit_load_cnt),
    .sq_empty_o        (sq_empty),
    .wb_o              (mem_wb),
    .vmem_req_i        (vmem_req),
    .vmem_req_ready_o  (vmem_req_ready),
    .vmem_rsp_o        (vmem_rsp),
    .dmem_req_valid_o  (dmem_req_valid_o),
    .dmem_req_we_o     (dmem_req_we_o),
    .dmem_req_addr_o   (dmem_req_addr_o),
    .dmem_req_wdata_o  (dmem_req_wdata_o),
    .dmem_req_wstrb_o  (dmem_req_wstrb_o),
    .dmem_rsp_valid_i  (dmem_rsp_valid_i),
    .dmem_rsp_rdata_i  (dmem_rsp_rdata_i),
    .dmem_rsp_err_i    (dmem_rsp_err_i)
  );

  wire unused_top_ok = rename_ready ^ rename_fire_unused ^ fuse_replay_suppress_unused ^ (^trap_flush) ^ mem_replay_unused ^ (^mem_replay_pc_unused) ^
                       (^ifu_phantom_redir_unused) ^
                       (^mem_pc_unused) ^ (^mem1_pc_unused) ^ (^mem1_issue_unused) ^ (^mem_std_unused) ^ (^rob_head_unused) ^ (^disp_pc_idx_unused) ^
                       (^wake_wb_unused) ^ (^stall_cause_unused) ^ (^wb_dig_unused) ^
                       ftq_pref_v_unused ^ (^ftq_pref_va_unused) ^
                       (^ftq_alloc_idx_unused) ^ (^ftq_redir_pc_unused) ^ (^ftq_redir_meta_unused) ^
                       (^br_redir2_unused);
endmodule

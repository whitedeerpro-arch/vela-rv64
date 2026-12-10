// SPDX-License-Identifier: MIT
// Vela-RV64 96-Entry 4-Wide In-Order Commit Reorder Buffer (ROB)
// - Commits up to VELA_COMMIT_W (4) instructions/cycle in program order
// - Exact trap/interrupt/CSR/MRET/SRET/FENCE.I/SFENCE.VMA serialization at ROB head
// - 1-cycle branch misprediction tail rollback
// - Emits 4-wide RVFI observation packets for lockstep Golden ISS Diff-Test

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_rob (
  input  logic                                      clk_i,
  input  logic                                      rst_ni,

  // Dispatch from Rename (up to VELA_DISPATCH_W lanes)
  input  rn_uop_t [VELA_DISPATCH_W-1:0]               disp_uop_i,
  output logic [VELA_ROB_W:0]                         free_cnt_o,
  output logic [VELA_ROB_W-1:0]                       rob_head_o,
  output logic [VELA_ROB_W-1:0]                       rob_tail_o,
  output logic [VELA_ROB_W-1:0]                       vpu_safe_rob_o,

  // CDB Writebacks (up to VELA_CDB_W channels)
  input  cdb_wb_t [VELA_CDB_W-1:0]                    cdb_wb_i,

  // Branch Resolution (updates target PC & rolls back tail on mispred; optional 2nd Dual-BRU)
  input  br_redir_t                                 br_redir_i,
  input  br_redir_t                                 br_redir2_i,

  // MemBlock status & Store Commit handshake
  input  logic                                      sq_empty_i,
  input  logic                                      vpu_busy_i,
  input  logic                                      vpu_wb_valid_i,
  input  logic                                      vpu_wb_exc_i,
  input  logic [VELA_ROB_W-1:0]                       vpu_wb_rob_idx_i,
  input  logic                                      mem_viol_valid_i,
  input  logic [VELA_ROB_W-1:0]                       mem_viol_rob_idx_i,
  input  logic                                      std_done_valid_i,
  input  logic [VELA_ROB_W-1:0]                       std_done_rob_idx_i,
  output logic                                      mem_replay_o,
  output logic [VELA_XLEN-1:0]                        mem_replay_pc_o,
  output logic                                      commit_store_o,
  output logic [2:0]                                commit_store_cnt_o,
  output logic [VELA_SQ_W-1:0]                        commit_sq_idx_o,
  output logic                                      commit_load_o,
  output logic [2:0]                                commit_load_cnt_o,

  // FTQ PC lookup & commit retirement
  output logic [VELA_COMMIT_W-1:0][VELA_FTQ_W-1:0]      ftq_idx_o,
  output logic [VELA_COMMIT_W-1:0][VELA_FETCH_OFF_W-1:0] ftq_off_o,
  input  logic [VELA_COMMIT_W-1:0][VELA_XLEN-1:0]       rob_pc_i,
  output logic [2:0]                                commit_ftq_pop_cnt_o,

  // CSR unit interface (serialized at ROB head)
  input  csr_live_t                                 csr_live_i,
  input  logic [VELA_XLEN-1:0]                        csr_rdata_i,
  input  logic                                      csr_illegal_i,
  input  logic                                      csr_virt_insn_i,
  input  logic [VELA_XLEN-1:0]                        trap_target_pc_i,
  output logic                                      csr_valid_o,
  output logic [2:0]                                csr_funct3_o,
  output logic [11:0]                               csr_addr_o,
  output logic [VELA_XLEN-1:0]                        csr_wdata_o,
  output logic                                      csr_rs1_zero_o,
  output logic                                      csr_wb_en_o,
  output logic [VELA_PRF_W-1:0]                       csr_wb_pd_o,
  output logic [VELA_XLEN-1:0]                        csr_wb_data_o,

  // Trap / Return / Counter / FP Accrued Flags outputs to CSR
  output logic [2:0]                                commit_cnt_o,
  output logic                                      fflags_we_o,
  output logic [4:0]                                fflags_or_o,
  output logic                                      fp_dirty_o,
  output logic                                      vec_dirty_o,
  output logic                                      trap_valid_o,
  output logic                                      trap_is_intr_o,
  output logic [4:0]                                trap_cause_o,
  output logic [VELA_XLEN-1:0]                        trap_pc_o,
  output logic [VELA_XLEN-1:0]                        trap_tval_o,
  output logic [VELA_XLEN-1:0]                        trap_tval2_o,
  output logic                                      trap_gva_o,
  output logic                                      mret_valid_o,
  output logic                                      sret_valid_o,

  // Global Flush broadcast
  output trap_flush_t                               trap_flush_o,

  // Commit reclaim to Rename (up to VELA_COMMIT_W lanes)
  output logic [VELA_COMMIT_W-1:0]                    commit_valid_o,
  output logic [VELA_COMMIT_W-1:0]                    commit_rd_en_o,
  output logic [VELA_COMMIT_W-1:0][1:0]               commit_rd_dom_o,
  output logic [VELA_COMMIT_W-1:0][VELA_AREG_W-1:0]     commit_arch_rd_o,
  output logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]      commit_pd_o,
  output logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]      commit_old_pd_o,
  output logic [VELA_COMMIT_W-1:0]                    commit_is_move_elim_o,
  output logic [VELA_COMMIT_W-1:0]                    commit_is_aff_elim_o,
  output logic [VELA_COMMIT_W-1:0][11:0]              commit_aff_delta_o,
  output logic [VELA_COMMIT_W-1:0]                    commit_is_ham_sel_o,
  output logic [VELA_COMMIT_W-1:0]                    commit_is_dfg_pin_o,
  output logic                                      fuse_replay_suppress_o,

  // Simulation-only RVFI PRF readback for zero-cycle MOVE_ELIM (0 gates in RTL coding)
  output logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]      me_rvfi_pd_o,
  input  logic [VELA_COMMIT_W-1:0][VELA_XLEN-1:0]       me_rvfi_data_i,

  // DFG Criticality v2: ROB-Head Stall Feedback to Rename
  output logic                                      crit_rob_upd_v_o,
  output logic [5:0]                                crit_rob_upd_sig_o,
  output logic                                      crit_rob_upd_inc_o,

  // RVFI 4-Wide Observation Output
  output rvfi_pkt_t [VELA_COMMIT_W-1:0]               rvfi_o
);
  localparam int E = VELA_ROB_ENTRIES; // 96

  typedef struct packed {
    logic                        done;
    logic [3:0]                  fu_cat;
    logic [5:0]                  sub_op;
    logic [3:0]                  amo_op;
    logic                        rd_en;
    logic [1:0]                  rd_dom;
    logic [VELA_AREG_W-1:0]        arch_rd;
    logic [VELA_PRF_W-1:0]         pd;
    logic [VELA_PRF_W-1:0]         old_pd;
    logic                        is_store;
    logic                        is_load;
    logic                        is_branch;
    logic                        is_rvc;
    logic                        is_serial;
    logic [VELA_SQ_W-1:0]          sq_idx;
    logic [VELA_FTQ_W-1:0]         ftq_idx;
    logic [VELA_FETCH_OFF_W-1:0]   ftq_offset;
    logic                        is_ftq_end;
    logic                        is_move_elim;
    logic                        is_aff_elim;
    logic                        is_internal_sync;
    logic [1:0]                  ham_op;
    logic                        is_dfg_pin;
    logic [2:0]                  fused_type;
    logic                        fused_is_rvc;
    logic                        fused_ftq_end2;
    logic [19:0]                 fused_hi20;
    logic [31:0]                 fused_raw_inst;
    logic                        use_imm;
    logic [31:0]                 imm;
    logic [31:0]                 raw_inst;
    logic                        exc_valid;
    logic [4:0]                  exc_code;
    logic                        exc_hi_half;
    logic [VELA_GPA_W-3:0]         exc_tval2;
    logic                        mem_replay;
    logic [VELA_XLEN-1:0]          exc_tval;
    logic [4:0]                  fflags;
    logic                        fflags_en;
    logic                        vec_dirty;
    logic [VELA_XLEN-1:0]          wb_data;     // Also carries rs1/rs2 packed for CSR/SFENCE!
    logic [VELA_XLEN-1:0]          br_target;   // Resolved next PC for branches/jumps
  } rob_entry_t;

  rob_entry_t entries_q [0:E-1];
  logic [E-1:0] done_q;

  logic [VELA_ROB_W-1:0] head_q;
  logic [VELA_ROB_W-1:0] tail_q;
  logic [VELA_ROB_W:0]   cnt_q;
  logic [63:0]         rvfi_order_q;
  logic [3:0]          head_stall_cnt_q;

  function automatic logic [5:0] calc_crit_sig(
    input logic [31:0]               raw_i,
    input logic [VELA_FETCH_OFF_W-1:0] off_i
  );
    calc_crit_sig = {off_i[2:0], raw_i[19:17]} ^ raw_i[11:6] ^ raw_i[31:26] ^
                    raw_i[25:20] ^ raw_i[16:11] ^ raw_i[5:0];
  endfunction

  function automatic logic [VELA_ROB_W-1:0] rob_add(input logic [VELA_ROB_W-1:0] base, input logic [2:0] off);
    logic [VELA_ROB_W:0] s;
    s = {1'b0, base} + {{(VELA_ROB_W-2){1'b0}}, off};
    if (s >= E[VELA_ROB_W:0]) rob_add = s[VELA_ROB_W-1:0] - E[VELA_ROB_W-1:0];
    else                    rob_add = s[VELA_ROB_W-1:0];
  endfunction

  assign rob_head_o = head_q;
  assign rob_tail_o = tail_q;
  assign free_cnt_o = E[VELA_ROB_W:0] - cnt_q;

  // FTQ PC lookup + MOVE_ELIM RVFI pd lookup for head..head+3
  logic [VELA_COMMIT_W-1:0][VELA_ROB_W-1:0] head_idx;
  always_comb begin
    for (int i = 0; i < VELA_COMMIT_W; i++) begin
      head_idx[i]     = rob_add(head_q, i[2:0]);
      ftq_idx_o[i]    = entries_q[head_idx[i]].ftq_idx;
      ftq_off_o[i]    = entries_q[head_idx[i]].ftq_offset;
      me_rvfi_pd_o[i] = entries_q[head_idx[i]].pd;
    end
  end

  // Stage 1: Combinational CSR request outputs (depends ONLY on ROB head registers)
  always_comb begin
    csr_valid_o    = (cnt_q != {(VELA_ROB_W+1){1'b0}}) && !(csr_live_i.irq_pending && sq_empty_i) &&
                     done_q[head_q] && !entries_q[head_q].exc_valid &&
                     (entries_q[head_q].fu_cat == FU_CSR) && sq_empty_i;
    csr_funct3_o   = entries_q[head_q].amo_op[2:0];
    csr_addr_o     = entries_q[head_q].imm[11:0];
    csr_wdata_o    = entries_q[head_q].use_imm ? {59'd0, entries_q[head_q].imm[16:12]} : entries_q[head_q].wb_data;
    csr_rs1_zero_o = (entries_q[head_q].imm[16:12] == 5'd0);
  end

  // Stage 2: Trap / MRET / SRET / Commit decisions (depends on csr_illegal_i, NOT trap_target_pc_i)
  logic [2:0]         retire_pop_cnt;
  logic               head_flush_c;
  logic               flush_use_trap_pc_c;
  logic [VELA_XLEN-1:0] flush_seq_pc_c;
  logic               rvfi0_use_trap_pc_c;
  logic [VELA_COMMIT_W-1:0]      rvfi_use_me_c;
  logic [VELA_COMMIT_W-1:0]      rvfi_use_aff_c;
  logic [VELA_COMMIT_W-1:0][11:0] rvfi_aff_delta_c;
  logic [VELA_COMMIT_W-1:0][1:0] rvfi_me_lane_c;
  rvfi_pkt_t [VELA_COMMIT_W-1:0] rvfi_pre_c;

  logic [E-1:0]          vpu_exec_q;
  logic                  vpu_any_exec_c;
  assign vpu_any_exec_c = VELA_ENABLE_RVV && ((|vpu_exec_q) || vpu_wb_valid_i);

  // Non-speculative VPU safe frontier (4-slot lookahead past completed non-branch/non-store/non-serial ops)
  always_comb begin
    logic blocked;
    vpu_safe_rob_o = head_q;
    blocked        = (!VELA_ENABLE_RVV) || csr_live_i.irq_pending;
    for (int k = 0; k < VELA_COMMIT_W; k++) begin
      logic [VELA_ROB_W-1:0] idx;
      /* verilator lint_off UNUSED */
      rob_entry_t          ek;
      /* verilator lint_on UNUSED */
      logic                k_done_now;
      logic                k_safe;
      idx        = rob_add(head_q, k[2:0]);
      ek         = entries_q[idx];
      k_done_now = done_q[idx] ||
                   (vpu_wb_valid_i && !vpu_wb_exc_i && (vpu_wb_rob_idx_i == idx));
      k_safe     = ({{(VELA_ROB_W-2){1'b0}}, k[2:0]} < cnt_q) &&
                   k_done_now &&
                   !ek.exc_valid && !ek.mem_replay &&
                   !ek.is_branch && !ek.is_store && !ek.is_serial &&
                   !(mem_viol_valid_i && (mem_viol_rob_idx_i == idx)) &&
                   !(br_redir_i.valid && br_redir_i.mispred && (br_redir_i.rob_idx == idx));
      if (!blocked && k_safe) begin
        vpu_safe_rob_o = rob_add(head_q, k[2:0] + 3'd1);
      end else begin
        blocked = 1'b1;
      end
    end
  end

  always_comb begin
    /* verilator lint_off UNUSED */
    rob_entry_t h0;
    /* verilator lint_on UNUSED */
    logic [VELA_XLEN-1:0] h0_next_pc;
    logic [VELA_XLEN-1:0] h0_first_pc;
    logic               h0_is_fused_ld;

    h0             = entries_q[head_q];
    h0_is_fused_ld = (h0.fused_type == FUSE_CSA_AGU_LD) ||
                     (h0.fused_type == FUSE_AUIPC_LD)   ||
                     (h0.fused_type == FUSE_LUI_LD);
    h0_next_pc     = rob_pc_i[0] + (h0.is_rvc ? 64'd2 : 64'd4);
    h0_first_pc    = ((h0.fused_type == FUSE_ADDI_BR) || h0_is_fused_ld ||
                      (h0.fused_type == FUSE_DFG_ALU))
                     ? (rob_pc_i[0] - (h0.fused_is_rvc ? 64'd2 : 64'd4))
                     : rob_pc_i[0];

    commit_valid_o         = {VELA_COMMIT_W{1'b0}};
    commit_rd_en_o         = {VELA_COMMIT_W{1'b0}};
    commit_rd_dom_o        = '0;
    commit_arch_rd_o       = '0;
    commit_pd_o            = '0;
    commit_old_pd_o        = '0;
    commit_is_move_elim_o  = {VELA_COMMIT_W{1'b0}};
    commit_is_aff_elim_o   = {VELA_COMMIT_W{1'b0}};
    commit_aff_delta_o     = '0;
    commit_is_ham_sel_o    = {VELA_COMMIT_W{1'b0}};
    commit_is_dfg_pin_o    = {VELA_COMMIT_W{1'b0}};
    fuse_replay_suppress_o = 1'b0;
    commit_cnt_o         = 3'd0;
    fflags_we_o          = 1'b0;
    fflags_or_o          = 5'd0;
    fp_dirty_o           = 1'b0;
    vec_dirty_o          = 1'b0;
    retire_pop_cnt       = 3'd0;
    commit_store_o       = 1'b0;
    commit_store_cnt_o   = 3'd0;
    commit_sq_idx_o      = {VELA_SQ_W{1'b0}};
    commit_load_o        = 1'b0;
    commit_load_cnt_o    = 3'd0;
    commit_ftq_pop_cnt_o = 3'd0;
    mem_replay_o         = 1'b0;
    mem_replay_pc_o      = rob_pc_i[0];

    csr_wb_en_o          = 1'b0;
    csr_wb_pd_o          = {VELA_PRF_W{1'b0}};
    csr_wb_data_o        = 64'd0;

    trap_valid_o         = 1'b0;
    trap_is_intr_o       = 1'b0;
    trap_cause_o         = 5'd0;
    trap_pc_o            = rob_pc_i[0];
    trap_tval_o          = 64'd0;
    trap_tval2_o         = 64'd0;
    trap_gva_o           = 1'b0;
    mret_valid_o         = 1'b0;
    sret_valid_o         = 1'b0;
    head_flush_c         = 1'b0;
    flush_use_trap_pc_c  = 1'b0;
    flush_seq_pc_c       = h0_next_pc;
    rvfi0_use_trap_pc_c  = 1'b0;

    trap_flush_o.flush_valid   = 1'b0;
    trap_flush_o.sfence_valid  = 1'b0;
    trap_flush_o.sfence_scope  = SFENCE_ALL;
    trap_flush_o.sfence_v_mode = 1'b0;
    trap_flush_o.sfence_vmid   = {VELA_VMID_W{1'b0}};
    trap_flush_o.sfence_asid   = {VELA_ASID_W{1'b0}};
    trap_flush_o.sfence_vpn    = {(VELA_GPA_W-12){1'b0}};
    trap_flush_o.fencei_valid  = 1'b0;

    for (int i = 0; i < VELA_COMMIT_W; i++) begin
      rvfi_pre_c[i]       = '0;
      rvfi_use_me_c[i]    = 1'b0;
      rvfi_use_aff_c[i]   = 1'b0;
      rvfi_aff_delta_c[i] = 12'd0;
      rvfi_me_lane_c[i]   = 2'd0;
    end

    if (cnt_q != {(VELA_ROB_W+1){1'b0}}) begin
      if (csr_live_i.irq_pending && sq_empty_i && !vpu_busy_i && !vpu_any_exec_c && !h0.is_internal_sync && (h0.ham_op != HAM_SELECT)) begin
        trap_valid_o             = 1'b1;
        trap_is_intr_o           = 1'b1;
        trap_cause_o             = {1'b0, csr_live_i.irq_cause};
        trap_pc_o                = h0_first_pc;
        trap_tval_o              = 64'd0;
        trap_flush_o.flush_valid = 1'b1;
        flush_use_trap_pc_c      = 1'b1;
        head_flush_c             = 1'b1;
        rvfi_pre_c[0].valid      = 1'b1;
        rvfi_pre_c[0].order      = rvfi_order_q;
        rvfi_pre_c[0].insn       = 32'd0;
        rvfi_pre_c[0].trap       = 1'b1;
        rvfi_pre_c[0].intr       = 1'b1;
        rvfi_pre_c[0].mode       = csr_live_i.priv;
        rvfi_pre_c[0].v_mode     = csr_live_i.v_mode;
        rvfi_pre_c[0].pc_rdata   = h0_first_pc;
        rvfi0_use_trap_pc_c      = 1'b1;
      end else if (done_q[head_q]) begin
        if (h0.mem_replay || (h0.exc_valid && h0_is_fused_ld)) begin
          // Micro-architectural Memory-Order Violation OR Speculative Fused-Load Scalar Replay:
          // Wait until all older stores drain, then re-fetch from h0_first_pc without trap/RVFI.
          if (sq_empty_i) begin
            trap_flush_o.flush_valid = 1'b1;
            flush_use_trap_pc_c      = 1'b0;
            flush_seq_pc_c           = h0_first_pc;
            head_flush_c             = 1'b1;
            mem_replay_o             = h0.mem_replay;
            mem_replay_pc_o          = h0_first_pc;
            fuse_replay_suppress_o   = h0_is_fused_ld;
          end
        end else if (h0.exc_valid) begin
          logic h0_is_hlv_hsv;
          logic h0_mprv_v;
          h0_is_hlv_hsv = (h0.fu_cat == FU_LSU) &&
                          (h0.sub_op >= LSU_HLV_B) && (h0.sub_op <= LSU_HSV_D);
          h0_mprv_v     = csr_live_i.mprv && (csr_live_i.mpp != PRIV_M) && csr_live_i.mpv;

          trap_valid_o             = 1'b1;
          trap_is_intr_o           = 1'b0;
          trap_cause_o             = h0.exc_code;
          trap_pc_o                = rob_pc_i[0];
          if ((h0.exc_code == EXC_ILLEGAL_INSN) || (h0.exc_code == EXC_VIRTUAL_INSN)) begin
            trap_tval_o = {32'd0, h0.raw_inst};
          end else if ((h0.exc_code == EXC_INSN_PAGE_FAULT) ||
                       (h0.exc_code == EXC_INSN_ACCESS_FAULT) ||
                       (h0.exc_code == EXC_INSN_GUEST_PF)) begin
            trap_tval_o = rob_pc_i[0] + (h0.exc_hi_half ? 64'd2 : 64'd0);
          end else if ((h0.exc_code == EXC_ECALL_U) || (h0.exc_code == EXC_ECALL_S) ||
                       (h0.exc_code == EXC_ECALL_VS) || (h0.exc_code == EXC_ECALL_M) ||
                       (h0.exc_code == EXC_BREAKPOINT)) begin
            trap_tval_o = 64'd0;
          end else begin
            trap_tval_o = h0.exc_tval;
          end

          if ((h0.exc_code == EXC_INSN_GUEST_PF) ||
              (h0.exc_code == EXC_LOAD_GUEST_PF) ||
              (h0.exc_code == EXC_STORE_GUEST_PF)) begin
            trap_tval2_o = {{(VELA_XLEN - (VELA_GPA_W - 2)){1'b0}}, h0.exc_tval2};
          end

          if ((h0.exc_code == EXC_INSN_MISALIGNED) ||
              (h0.exc_code == EXC_INSN_ACCESS_FAULT) ||
              (h0.exc_code == EXC_INSN_PAGE_FAULT) ||
              (h0.exc_code == EXC_INSN_GUEST_PF)) begin
            trap_gva_o = csr_live_i.v_mode;
          end else if ((h0.exc_code == EXC_LOAD_MISALIGNED) ||
                       (h0.exc_code == EXC_LOAD_ACCESS_FAULT) ||
                       (h0.exc_code == EXC_STORE_MISALIGNED) ||
                       (h0.exc_code == EXC_STORE_ACCESS_FAULT) ||
                       (h0.exc_code == EXC_LOAD_PAGE_FAULT) ||
                       (h0.exc_code == EXC_STORE_PAGE_FAULT) ||
                       (h0.exc_code == EXC_LOAD_GUEST_PF) ||
                       (h0.exc_code == EXC_STORE_GUEST_PF)) begin
            trap_gva_o = csr_live_i.v_mode || h0_is_hlv_hsv || h0_mprv_v;
          end

          trap_flush_o.flush_valid = 1'b1;
          flush_use_trap_pc_c      = 1'b1;
          head_flush_c             = 1'b1;
          rvfi_pre_c[0].valid      = 1'b1;
          rvfi_pre_c[0].order      = rvfi_order_q;
          rvfi_pre_c[0].insn       = h0.raw_inst;
          rvfi_pre_c[0].trap       = 1'b1;
          rvfi_pre_c[0].mode       = csr_live_i.priv;
          rvfi_pre_c[0].v_mode     = csr_live_i.v_mode;
          rvfi_pre_c[0].pc_rdata   = rob_pc_i[0];
          rvfi0_use_trap_pc_c      = 1'b1;
        end else if (h0.fu_cat == FU_CSR) begin
          if (sq_empty_i) begin
            if (csr_illegal_i || csr_virt_insn_i) begin
              trap_valid_o             = 1'b1;
              trap_is_intr_o           = 1'b0;
              trap_cause_o             = csr_illegal_i ? EXC_ILLEGAL_INSN : EXC_VIRTUAL_INSN;
              trap_pc_o                = rob_pc_i[0];
              trap_tval_o              = {32'd0, h0.raw_inst};
              trap_flush_o.flush_valid = 1'b1;
              flush_use_trap_pc_c      = 1'b1;
              head_flush_c             = 1'b1;
              rvfi_pre_c[0].valid      = 1'b1;
              rvfi_pre_c[0].order      = rvfi_order_q;
              rvfi_pre_c[0].insn       = h0.raw_inst;
              rvfi_pre_c[0].trap       = 1'b1;
              rvfi_pre_c[0].mode       = csr_live_i.priv;
              rvfi_pre_c[0].v_mode     = csr_live_i.v_mode;
              rvfi_pre_c[0].pc_rdata   = rob_pc_i[0];
              rvfi0_use_trap_pc_c      = 1'b1;
            end else begin
              commit_valid_o[0]        = 1'b1;
              commit_rd_en_o[0]        = h0.rd_en;
              commit_rd_dom_o[0]       = h0.rd_dom;
              commit_arch_rd_o[0]      = h0.arch_rd;
              commit_pd_o[0]           = h0.pd;
              commit_old_pd_o[0]       = h0.old_pd;
              csr_wb_en_o              = h0.rd_en;
              csr_wb_pd_o              = h0.pd;
              csr_wb_data_o            = csr_rdata_i;
              commit_cnt_o             = 3'd1;
              retire_pop_cnt           = 3'd1;
              trap_flush_o.flush_valid = 1'b1;
              flush_use_trap_pc_c      = 1'b0;
              head_flush_c             = 1'b1;

              rvfi_pre_c[0].valid      = 1'b1;
              rvfi_pre_c[0].order      = rvfi_order_q;
              rvfi_pre_c[0].insn       = h0.raw_inst;
              rvfi_pre_c[0].mode       = csr_live_i.priv;
              rvfi_pre_c[0].v_mode     = csr_live_i.v_mode;
              rvfi_pre_c[0].rd_dom     = h0.rd_dom;
              rvfi_pre_c[0].rd_addr    = h0.rd_en ? h0.arch_rd : 5'd0;
              rvfi_pre_c[0].rd_wdata   = h0.rd_en ? csr_rdata_i : 64'd0;
              rvfi_pre_c[0].pc_rdata   = rob_pc_i[0];
              rvfi_pre_c[0].pc_wdata   = h0_next_pc;
            end
          end
        end else if ((h0.fu_cat == FU_SYS) &&
                     ((h0.sub_op == SYS_MRET) || (h0.sub_op == SYS_SRET) ||
                      (h0.sub_op == SYS_FENCE_I) || (h0.sub_op == SYS_SFENCE_VMA) ||
                      (h0.sub_op == SYS_HFENCE_VVMA) || (h0.sub_op == SYS_HFENCE_GVMA) ||
                      (h0.sub_op == SYS_FENCE_SYNC) || (h0.sub_op == SYS_WFI))) begin
          if (sq_empty_i) begin
            commit_valid_o[0]   = 1'b1;
            commit_cnt_o        = 3'd1;
            retire_pop_cnt      = 3'd1;
            if (h0.sub_op == SYS_MRET) begin
              mret_valid_o             = 1'b1;
              trap_flush_o.flush_valid = 1'b1;
              flush_use_trap_pc_c      = 1'b1;
              rvfi0_use_trap_pc_c      = 1'b1;
              head_flush_c             = 1'b1;
            end else if (h0.sub_op == SYS_SRET) begin
              sret_valid_o             = 1'b1;
              trap_flush_o.flush_valid = 1'b1;
              flush_use_trap_pc_c      = 1'b1;
              rvfi0_use_trap_pc_c      = 1'b1;
              head_flush_c             = 1'b1;
            end else if (h0.sub_op == SYS_FENCE_I) begin
              trap_flush_o.flush_valid  = 1'b1;
              trap_flush_o.fencei_valid = 1'b1;
              head_flush_c              = 1'b1;
            end else if ((h0.sub_op == SYS_SFENCE_VMA) || (h0.sub_op == SYS_HFENCE_VVMA)) begin
              logic rs1_nz, rs2_nz;
              rs1_nz = (h0.raw_inst[19:15] != 5'd0);
              rs2_nz = (h0.raw_inst[24:20] != 5'd0);
              trap_flush_o.flush_valid   = 1'b1;
              trap_flush_o.sfence_valid  = 1'b1;
              trap_flush_o.sfence_v_mode = (h0.sub_op == SYS_HFENCE_VVMA) ? 1'b1 : csr_live_i.v_mode;
              trap_flush_o.sfence_vmid   = csr_live_i.hgatp[57:44];
              case ({rs1_nz, rs2_nz})
                2'b00: trap_flush_o.sfence_scope = SFENCE_ALL;
                2'b01: trap_flush_o.sfence_scope = SFENCE_ASID;
                2'b10: trap_flush_o.sfence_scope = SFENCE_VADDR;
                2'b11: trap_flush_o.sfence_scope = SFENCE_VADDR_ASID;
              endcase
              trap_flush_o.sfence_asid   = h0.wb_data[63:48];
              trap_flush_o.sfence_vpn    = {2'b00, h0.wb_data[26:0]};
              head_flush_c               = 1'b1;
            end else if (h0.sub_op == SYS_HFENCE_GVMA) begin
              logic rs2_nz;
              rs2_nz = (h0.raw_inst[24:20] != 5'd0);
              trap_flush_o.flush_valid   = 1'b1;
              trap_flush_o.sfence_valid  = 1'b1;
              trap_flush_o.sfence_v_mode = 1'b1;
              trap_flush_o.sfence_vmid   = h0.wb_data[61:48];
              trap_flush_o.sfence_scope  = rs2_nz ? HFENCE_GVMA_SPEC : HFENCE_GVMA_ALL;
              trap_flush_o.sfence_asid   = {VELA_ASID_W{1'b0}};
              trap_flush_o.sfence_vpn    = h0.wb_data[28:0];
              head_flush_c               = 1'b1;
            end else begin
              commit_ftq_pop_cnt_o = {2'b00, h0.is_ftq_end};
            end

            rvfi_pre_c[0].valid    = 1'b1;
            rvfi_pre_c[0].order    = rvfi_order_q;
            rvfi_pre_c[0].insn     = h0.raw_inst;
            rvfi_pre_c[0].mode     = csr_live_i.priv;
            rvfi_pre_c[0].v_mode   = csr_live_i.v_mode;
            rvfi_pre_c[0].pc_rdata = rob_pc_i[0];
            rvfi_pre_c[0].pc_wdata = h0_next_pc;
          end
        end else begin
          logic       stop_commit;
          logic       store_seen;
          logic [2:0] rvfi_idx;
          stop_commit = 1'b0;
          store_seen  = 1'b0;
          rvfi_idx    = 3'd0;

          for (int k = 0; k < VELA_COMMIT_W; k++) begin
            /* verilator lint_off UNUSED */
            rob_entry_t ek;
            /* verilator lint_on UNUSED */
            logic       ek_fused;
            logic       ek_ham_skip;
            logic [2:0] need_slots;
            ek          = entries_q[head_idx[k]];
            ek_fused    = (ek.fused_type != FUSE_NONE);
            ek_ham_skip = (ek.ham_op == HAM_SELECT) && ek.fflags[0];
            need_slots  = (ek.is_internal_sync || ek_ham_skip) ? 3'd0 : (ek_fused ? 3'd2 : 3'd1);

            if (!stop_commit && ({1'b0, k[VELA_ROB_W-1:0]} < cnt_q) && done_q[head_idx[k]] &&
                ((rvfi_idx + need_slots) <= VELA_COMMIT_W[2:0])) begin
              if (ek.mem_replay || ek.exc_valid || (ek.fu_cat == FU_CSR) || (ek.fu_cat == FU_SYS)) begin
                stop_commit = 1'b1;
              end else if (ek.is_serial && (k > 0)) begin
                stop_commit = 1'b1;
              end else begin
`ifndef VELA_NO_RVFI
                logic [VELA_XLEN-1:0] ek_next_pc;
                if (ek.ham_op == HAM_CMP_PRED) begin
                  ek_next_pc = ek.wb_data[0]
                               ? (rob_pc_i[k] + {{32{ek.imm[31]}}, ek.imm})
                               : (rob_pc_i[k] + (ek.is_rvc ? 64'd2 : 64'd4));
                end else begin
                  ek_next_pc = ek.is_branch ? ek.br_target
                                            : (rob_pc_i[k] + (ek.is_rvc ? 64'd2 : 64'd4));
                end
`endif

                commit_valid_o[k]        = 1'b1;
                commit_rd_en_o[k]        = ek.rd_en;
                commit_rd_dom_o[k]       = ek.rd_dom;
                commit_arch_rd_o[k]      = ek.arch_rd;
                commit_pd_o[k]           = ek.pd;
                commit_old_pd_o[k]       = ek.old_pd;
                commit_is_move_elim_o[k] = ek.is_move_elim;
                commit_is_aff_elim_o[k]  = ek.is_aff_elim;
                commit_aff_delta_o[k]    = ek.fused_hi20[11:0];
                commit_is_ham_sel_o[k]   = (ek.ham_op == HAM_SELECT);
                commit_is_dfg_pin_o[k]   = ek.is_dfg_pin;
                commit_cnt_o             = commit_cnt_o + need_slots;
                retire_pop_cnt           = retire_pop_cnt + 3'd1;

                if (VELA_ENABLE_FPU) begin
                  if (ek.fflags_en && (ek.fflags != 5'd0)) begin
                    fflags_we_o = 1'b1;
                    fflags_or_o = fflags_or_o | ek.fflags;
                    fp_dirty_o  = 1'b1;
                  end
                  if (ek.rd_en && (ek.rd_dom == REG_DOM_FP)) begin
                    fp_dirty_o  = 1'b1;
                  end
                end
                if (VELA_ENABLE_RVV && ek.vec_dirty) begin
                  vec_dirty_o = 1'b1;
                end

                if (ek.is_store) begin
                  if (!store_seen) begin
                    commit_sq_idx_o = ek.sq_idx;
                  end
                  store_seen         = 1'b1;
                  commit_store_o     = 1'b1;
                  commit_store_cnt_o = commit_store_cnt_o + 3'd1;
                end
                if (ek.is_load) begin
                  commit_load_o     = 1'b1;
                  commit_load_cnt_o = commit_load_cnt_o + 3'd1;
                end
                if (ek.is_ftq_end) begin
                  commit_ftq_pop_cnt_o = commit_ftq_pop_cnt_o + (ek.fused_ftq_end2 ? 3'd2 : 3'd1);
                end

`ifndef VELA_NO_RVFI
                if (!ek.is_internal_sync && !ek_ham_skip) begin
                  if (ek_fused) begin
                    logic [VELA_XLEN-1:0] pc_a, pc_b, pc_after_b, val_a;
                    logic [1:0] s0, s1;
                    s0 = rvfi_idx[1:0];
                    s1 = rvfi_idx[1:0] + 2'd1;

                    if (ek.fused_type == FUSE_ADDI_BR) begin
                      pc_b = rob_pc_i[k];
                      pc_a = pc_b - (ek.fused_is_rvc ? 64'd2 : 64'd4);

                      rvfi_pre_c[s0].valid    = 1'b1;
                      rvfi_pre_c[s0].order    = rvfi_order_q + {61'd0, rvfi_idx};
                      rvfi_pre_c[s0].insn     = ek.fused_raw_inst;
                      rvfi_pre_c[s0].mode     = csr_live_i.priv;
                      rvfi_pre_c[s0].v_mode   = csr_live_i.v_mode;
                      rvfi_pre_c[s0].rd_dom   = REG_DOM_INT;
                      rvfi_pre_c[s0].rd_addr  = ek.arch_rd;
                      rvfi_pre_c[s0].rd_wdata = ek.wb_data;
                      rvfi_pre_c[s0].pc_rdata = pc_a;
                      rvfi_pre_c[s0].pc_wdata = pc_b;

                      rvfi_pre_c[s1].valid    = 1'b1;
                      rvfi_pre_c[s1].order    = rvfi_order_q + {61'd0, rvfi_idx} + 64'd1;
                      rvfi_pre_c[s1].insn     = ek.raw_inst;
                      rvfi_pre_c[s1].mode     = csr_live_i.priv;
                      rvfi_pre_c[s1].v_mode   = csr_live_i.v_mode;
                      rvfi_pre_c[s1].rd_dom   = REG_DOM_NONE;
                      rvfi_pre_c[s1].rd_addr  = 5'd0;
                      rvfi_pre_c[s1].rd_wdata = 64'd0;
                      rvfi_pre_c[s1].pc_rdata = pc_b;
                      rvfi_pre_c[s1].pc_wdata = ek.br_target;
                    end else if ((ek.fused_type == FUSE_CSA_AGU_LD) ||
                                 (ek.fused_type == FUSE_AUIPC_LD)   ||
                                 (ek.fused_type == FUSE_LUI_LD)     ||
                                 (ek.fused_type == FUSE_DFG_ALU)) begin
                      pc_b       = rob_pc_i[k];
                      pc_a       = pc_b - (ek.fused_is_rvc ? 64'd2 : 64'd4);
                      pc_after_b = pc_b + (ek.is_rvc ? 64'd2 : 64'd4);
                      if (ek.fused_type == FUSE_AUIPC_LD) begin
                        val_a = pc_a + {{32{ek.fused_hi20[19]}}, ek.fused_hi20, 12'd0};
                      end else if (ek.fused_type == FUSE_LUI_LD) begin
                        val_a = {{32{ek.fused_hi20[19]}}, ek.fused_hi20, 12'd0};
                      end else if (ek.fused_type == FUSE_DFG_ALU) begin
                        val_a = ek.exc_tval; // Sim-only intermediate producer result (0 gates in RTL coding)
                      end else begin
                        val_a = ek.exc_tval - {{32{ek.imm[31]}}, ek.imm}; // Sim-only non-fault base + (idx<<k)
                      end

                      rvfi_pre_c[s0].valid    = 1'b1;
                      rvfi_pre_c[s0].order    = rvfi_order_q + {61'd0, rvfi_idx};
                      rvfi_pre_c[s0].insn     = ek.fused_raw_inst;
                      rvfi_pre_c[s0].mode     = csr_live_i.priv;
                      rvfi_pre_c[s0].v_mode   = csr_live_i.v_mode;
                      rvfi_pre_c[s0].rd_dom   = REG_DOM_INT;
                      rvfi_pre_c[s0].rd_addr  = ek.arch_rd;
                      rvfi_pre_c[s0].rd_wdata = val_a;
                      rvfi_pre_c[s0].pc_rdata = pc_a;
                      rvfi_pre_c[s0].pc_wdata = pc_b;

                      rvfi_pre_c[s1].valid    = 1'b1;
                      rvfi_pre_c[s1].order    = rvfi_order_q + {61'd0, rvfi_idx} + 64'd1;
                      rvfi_pre_c[s1].insn     = ek.raw_inst;
                      rvfi_pre_c[s1].mode     = csr_live_i.priv;
                      rvfi_pre_c[s1].v_mode   = csr_live_i.v_mode;
                      rvfi_pre_c[s1].rd_dom   = ek.rd_dom;
                      rvfi_pre_c[s1].rd_addr  = ek.rd_en ? ek.arch_rd : 5'd0;
                      rvfi_pre_c[s1].rd_wdata = ek.rd_en ? ek.wb_data : 64'd0;
                      rvfi_pre_c[s1].pc_rdata = pc_b;
                      rvfi_pre_c[s1].pc_wdata = pc_after_b;
                    end else begin
                      pc_a       = rob_pc_i[k];
                      pc_b       = pc_a + (ek.is_rvc ? 64'd2 : 64'd4);
                      pc_after_b = pc_b + (ek.fused_is_rvc ? 64'd2 : 64'd4);
                      val_a      = (ek.fused_type == FUSE_AUIPC_ADDI)
                                   ? (pc_a + {{32{ek.fused_hi20[19]}}, ek.fused_hi20, 12'd0})
                                   : {{32{ek.fused_hi20[19]}}, ek.fused_hi20, 12'd0};

                      rvfi_pre_c[s0].valid    = 1'b1;
                      rvfi_pre_c[s0].order    = rvfi_order_q + {61'd0, rvfi_idx};
                      rvfi_pre_c[s0].insn     = ek.raw_inst;
                      rvfi_pre_c[s0].mode     = csr_live_i.priv;
                      rvfi_pre_c[s0].v_mode   = csr_live_i.v_mode;
                      rvfi_pre_c[s0].rd_dom   = REG_DOM_INT;
                      rvfi_pre_c[s0].rd_addr  = ek.arch_rd;
                      rvfi_pre_c[s0].rd_wdata = val_a;
                      rvfi_pre_c[s0].pc_rdata = pc_a;
                      rvfi_pre_c[s0].pc_wdata = pc_b;

                      rvfi_pre_c[s1].valid    = 1'b1;
                      rvfi_pre_c[s1].order    = rvfi_order_q + {61'd0, rvfi_idx} + 64'd1;
                      rvfi_pre_c[s1].insn     = ek.fused_raw_inst;
                      rvfi_pre_c[s1].mode     = csr_live_i.priv;
                      rvfi_pre_c[s1].v_mode   = csr_live_i.v_mode;
                      rvfi_pre_c[s1].rd_dom   = REG_DOM_INT;
                      rvfi_pre_c[s1].rd_addr  = ek.arch_rd;
                      rvfi_pre_c[s1].rd_wdata = ek.wb_data;
                      rvfi_pre_c[s1].pc_rdata = pc_b;
                      rvfi_pre_c[s1].pc_wdata = pc_after_b;
                    end
                  end else begin
                    logic [1:0] s0;
                    s0 = rvfi_idx[1:0];
                    rvfi_pre_c[s0].valid    = 1'b1;
                    rvfi_pre_c[s0].order    = rvfi_order_q + {61'd0, rvfi_idx};
                    rvfi_pre_c[s0].insn     = ek.raw_inst;
                    rvfi_pre_c[s0].mode     = csr_live_i.priv;
                    rvfi_pre_c[s0].v_mode   = csr_live_i.v_mode;
                    rvfi_pre_c[s0].rd_dom   = ek.rd_dom;
                    rvfi_pre_c[s0].rd_addr  = ek.rd_en ? ek.arch_rd : 5'd0;
                    rvfi_pre_c[s0].rd_wdata = ek.rd_en ? ek.wb_data : 64'd0;
                    rvfi_use_me_c[s0]       = ek.rd_en && ek.is_move_elim;
                    rvfi_use_aff_c[s0]      = ek.rd_en && ek.is_aff_elim;
                    rvfi_aff_delta_c[s0]    = ek.fused_hi20[11:0];
                    rvfi_me_lane_c[s0]      = k[1:0];
                    rvfi_pre_c[s0].fflags   = ek.fflags_en ? ek.fflags : 5'd0;
                    rvfi_pre_c[s0].pc_rdata = rob_pc_i[k];
                    rvfi_pre_c[s0].pc_wdata = ek_next_pc;
                  end
                end
`endif

                rvfi_idx = rvfi_idx + need_slots;
                if (ek.is_serial) stop_commit = 1'b1;
              end
            end else begin
              stop_commit = 1'b1;
            end
          end
        end
      end
    end
  end

  // Stage 3: Bind trap_target_pc_i & MOVE_ELIM RVFI readback (zero combinational loops!)
  always_comb begin
    trap_flush_o.flush_pc = flush_use_trap_pc_c ? trap_target_pc_i : flush_seq_pc_c;
`ifndef VELA_NO_RVFI
    rvfi_o                = rvfi_pre_c;
    if (rvfi0_use_trap_pc_c) begin
      rvfi_o[0].pc_wdata  = trap_target_pc_i;
    end
    for (int s = 0; s < VELA_COMMIT_W; s++) begin
      if (rvfi_use_me_c[s]) begin
        rvfi_o[s].rd_wdata = me_rvfi_data_i[rvfi_me_lane_c[s]] +
                             (rvfi_use_aff_c[s]
                              ? {{(VELA_XLEN-12){rvfi_aff_delta_c[s][11]}}, rvfi_aff_delta_c[s]}
                              : {VELA_XLEN{1'b0}});
      end
    end
`else
    rvfi_o                = '0;
`endif
  end

  // Combinational wakeup mask for pending zero-cycle MOVE_ELIM ROB entries
  logic [E-1:0] me_cdb_wake_c;
  logic [E-1:0] done_d;
  always_comb begin
    me_cdb_wake_c = {E{1'b0}};
    for (int e_i = 0; e_i < E; e_i++) begin
      if (entries_q[e_i].is_move_elim && !done_q[e_i]) begin
        for (int c = 0; c < VELA_CDB_W; c++) begin
          if (cdb_wb_i[c].valid && cdb_wb_i[c].rd_en && (cdb_wb_i[c].rd_dom == REG_DOM_INT) &&
              (cdb_wb_i[c].pd != {VELA_PRF_W{1'b0}}) && (entries_q[e_i].pd == cdb_wb_i[c].pd)) begin
            me_cdb_wake_c[e_i] = 1'b1;
          end
        end
      end
    end

    done_d = done_q | me_cdb_wake_c;
    if (!head_flush_c && !(br_redir_i.valid && br_redir_i.mispred)) begin
      for (int d = 0; d < VELA_DISPATCH_W; d++) begin
        if (disp_uop_i[d].valid) begin
          done_d[disp_uop_i[d].rob_idx] = disp_uop_i[d].exc_valid || disp_uop_i[d].is_zero_idiom ||
                                          (disp_uop_i[d].is_move_elim && disp_uop_i[d].rs1_rdy);
        end
      end
    end
    for (int c = 0; c < VELA_CDB_W; c++) begin
      if (cdb_wb_i[c].valid) begin
        done_d[cdb_wb_i[c].rob_idx] = 1'b1;
      end
    end
    if (std_done_valid_i) begin
      done_d[std_done_rob_idx_i] = 1'b1;
    end
  end

  // Dispatch count
  logic [2:0] disp_cnt_c;
  always_comb begin
    disp_cnt_c = 3'd0;
    for (int d = 0; d < VELA_DISPATCH_W; d++) begin
      if (disp_uop_i[d].valid) disp_cnt_c = disp_cnt_c + 3'd1;
    end
  end

  // DFG Criticality v2: ROB-Head Stall Signature Feedback (4-cycle stall -> inc; smooth commit -> dec)
  logic head_stalled_crit_c;
  logic head_smooth_commit_c;
  assign head_stalled_crit_c  = (cnt_q != {(VELA_ROB_W+1){1'b0}}) && !head_flush_c && !done_q[head_q] &&
                                (head_stall_cnt_q == 4'd4) &&
                                (entries_q[head_q].is_load || entries_q[head_q].is_branch ||
                                 (entries_q[head_q].fu_cat == FU_MDU) || (entries_q[head_q].fu_cat == FU_ALU));
  assign head_smooth_commit_c = commit_valid_o[0] && !head_flush_c && (head_stall_cnt_q == 4'd0) &&
                                (retire_pop_cnt >= 3'd2);
  assign crit_rob_upd_v_o     = head_stalled_crit_c || head_smooth_commit_c;
  assign crit_rob_upd_inc_o   = head_stalled_crit_c;
  assign crit_rob_upd_sig_o   = calc_crit_sig(entries_q[head_q].raw_inst, entries_q[head_q].ftq_offset);

  logic [E-1:0] vpu_exec_d;
  always_comb begin
    vpu_exec_d = vpu_exec_q;
    for (int k = 0; k < VELA_COMMIT_W; k++) begin
      if (k[2:0] < retire_pop_cnt) vpu_exec_d[rob_add(head_q, k[2:0])] = 1'b0;
    end
    if (VELA_ENABLE_RVV && vpu_wb_valid_i) begin
      vpu_exec_d[vpu_wb_rob_idx_i] = 1'b1;
    end
  end

  // Sequential ROB Pointer & Entry Updates
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      head_q           <= {VELA_ROB_W{1'b0}};
      tail_q           <= {VELA_ROB_W{1'b0}};
      cnt_q            <= {(VELA_ROB_W+1){1'b0}};
      done_q           <= {E{1'b0}};
      vpu_exec_q       <= {E{1'b0}};
      rvfi_order_q     <= 64'd0;
      head_stall_cnt_q <= 4'd0;
    end else begin
      done_q     <= head_flush_c ? {E{1'b0}} : done_d;
      vpu_exec_q <= head_flush_c ? {E{1'b0}} : vpu_exec_d;
      if (head_flush_c || (cnt_q == {(VELA_ROB_W+1){1'b0}}) || (retire_pop_cnt != 3'd0)) begin
        head_stall_cnt_q <= 4'd0;
      end else if (!done_q[head_q] && (head_stall_cnt_q != 4'd15)) begin
        head_stall_cnt_q <= head_stall_cnt_q + 4'd1;
      end
      if (rvfi_o[0].valid) begin
        if (trap_valid_o) begin
          rvfi_order_q <= rvfi_order_q + 64'd1;
        end else begin
          rvfi_order_q <= rvfi_order_q + {61'd0, commit_cnt_o};
        end
      end

      if (head_flush_c) begin
        head_q <= {VELA_ROB_W{1'b0}};
        tail_q <= {VELA_ROB_W{1'b0}};
        cnt_q  <= {(VELA_ROB_W+1){1'b0}};
      end else if (br_redir_i.valid && br_redir_i.mispred) begin
        logic [VELA_ROB_W-1:0] new_head;
        logic [VELA_ROB_W-1:0] new_tail;
        logic [VELA_ROB_W:0]   new_cnt;
        new_head = rob_add(head_q, retire_pop_cnt);
        new_tail = rob_add(br_redir_i.rob_idx, 3'd1);
        // Mispredicting branch itself remains in ROB, so new_tail == new_head means FULL (E), never 0!
        if (new_tail > new_head) begin
          new_cnt = {1'b0, new_tail} - {1'b0, new_head};
        end else begin
          new_cnt = E[VELA_ROB_W:0] - {1'b0, new_head} + {1'b0, new_tail};
        end
        head_q <= new_head;
        tail_q <= new_tail;
        cnt_q  <= new_cnt;
      end else begin
        head_q <= rob_add(head_q, retire_pop_cnt);
        tail_q <= rob_add(tail_q, disp_cnt_c);
        cnt_q  <= cnt_q + {{(VELA_ROB_W-2){1'b0}}, disp_cnt_c} - {{(VELA_ROB_W-2){1'b0}}, retire_pop_cnt};
      end
    end
  end

  always_ff @(posedge clk_i) begin
    // Dispatch write
    if (!head_flush_c && !(br_redir_i.valid && br_redir_i.mispred)) begin
      for (int d = 0; d < VELA_DISPATCH_W; d++) begin
        if (disp_uop_i[d].valid) begin
          rob_entry_t e;
          e             = '0;
          e.done        = disp_uop_i[d].exc_valid || disp_uop_i[d].is_zero_idiom ||
                          (disp_uop_i[d].is_move_elim && disp_uop_i[d].rs1_rdy);
          e.fu_cat      = disp_uop_i[d].fu_cat;
          e.sub_op      = disp_uop_i[d].sub_op;
          e.amo_op      = disp_uop_i[d].amo_op;
          e.rd_en       = disp_uop_i[d].rd_en;
          e.rd_dom      = disp_uop_i[d].rd_dom;
          e.arch_rd     = disp_uop_i[d].arch_rd;
          e.pd          = disp_uop_i[d].pd;
          e.old_pd      = disp_uop_i[d].old_pd;
          e.is_store    = disp_uop_i[d].is_store;
          e.is_load     = disp_uop_i[d].is_load;
          e.is_branch   = disp_uop_i[d].is_branch;
          e.is_rvc      = disp_uop_i[d].is_rvc;
          e.is_serial   = disp_uop_i[d].is_serial;
          e.sq_idx      = disp_uop_i[d].sq_idx;
          e.ftq_idx     = disp_uop_i[d].ftq_idx;
          e.ftq_offset  = disp_uop_i[d].ftq_offset;
          e.is_ftq_end       = disp_uop_i[d].is_ftq_end;
          e.is_move_elim     = disp_uop_i[d].is_move_elim;
          e.is_aff_elim      = disp_uop_i[d].is_aff_elim;
          e.is_internal_sync = disp_uop_i[d].is_internal_sync;
          e.ham_op           = disp_uop_i[d].ham_op;
          e.is_dfg_pin       = disp_uop_i[d].is_dfg_pin;
          e.fused_type       = disp_uop_i[d].fused_type;
          e.fused_is_rvc   = disp_uop_i[d].fused_is_rvc;
          e.fused_ftq_end2 = disp_uop_i[d].fused_ftq_end2;
          e.fused_hi20     = disp_uop_i[d].fused_hi20;
          e.fused_raw_inst = disp_uop_i[d].fused_raw_inst;
          e.use_imm     = disp_uop_i[d].use_imm;
          e.imm         = disp_uop_i[d].imm;
          e.raw_inst    = disp_uop_i[d].raw_inst;
          e.exc_valid   = disp_uop_i[d].exc_valid;
          e.exc_code    = disp_uop_i[d].exc_code;
          e.exc_hi_half = disp_uop_i[d].exc_hi_half;
          e.exc_tval2   = disp_uop_i[d].exc_tval2;
          e.mem_replay  = 1'b0;
          e.exc_tval    = {32'd0, disp_uop_i[d].raw_inst};
          entries_q[disp_uop_i[d].rob_idx] <= e;
        end
      end
    end

    // Memory-Order Violation marking (for speculative load replay at ROB head)
    if (mem_viol_valid_i) begin
      entries_q[mem_viol_rob_idx_i].mem_replay <= 1'b1;
    end

    // CDB Writebacks (done_q updated via parallel packed done_d above!)
    for (int c = 0; c < VELA_CDB_W; c++) begin
      if (cdb_wb_i[c].valid) begin
        entries_q[cdb_wb_i[c].rob_idx].wb_data   <= cdb_wb_i[c].data;
        entries_q[cdb_wb_i[c].rob_idx].fflags    <= cdb_wb_i[c].fflags;
        entries_q[cdb_wb_i[c].rob_idx].fflags_en <= cdb_wb_i[c].fflags_en;
        entries_q[cdb_wb_i[c].rob_idx].vec_dirty <= cdb_wb_i[c].vec_dirty;
        if (cdb_wb_i[c].exc_valid) begin
          entries_q[cdb_wb_i[c].rob_idx].exc_valid <= 1'b1;
          entries_q[cdb_wb_i[c].rob_idx].exc_code  <= cdb_wb_i[c].exc_code;
          entries_q[cdb_wb_i[c].rob_idx].exc_tval  <= cdb_wb_i[c].exc_tval;
          entries_q[cdb_wb_i[c].rob_idx].exc_tval2 <= cdb_wb_i[c].exc_tval2[VELA_GPA_W-3:0];
        end
`ifndef VELA_NO_RVFI
        else if ((entries_q[cdb_wb_i[c].rob_idx].fused_type == FUSE_CSA_AGU_LD) ||
                 (entries_q[cdb_wb_i[c].rob_idx].fused_type == FUSE_DFG_ALU)) begin
          entries_q[cdb_wb_i[c].rob_idx].exc_tval  <= cdb_wb_i[c].exc_tval;
        end
`endif
      end
    end

    // Branch target capture (if mispredicted, this branch becomes the final instruction of its FTQ block!)
    if (br_redir_i.valid) begin
      entries_q[br_redir_i.rob_idx].br_target <= br_redir_i.target_pc;
      if (br_redir_i.mispred) begin
        entries_q[br_redir_i.rob_idx].is_ftq_end <= 1'b1;
      end
    end
    if (br_redir2_i.valid) begin
      entries_q[br_redir2_i.rob_idx].br_target <= br_redir2_i.target_pc;
    end
  end

  wire unused_rob_ok = (^csr_live_i) ^ (^br_redir_i) ^ (^br_redir2_i) ^ (^rob_pc_i) ^
                       (^me_rvfi_data_i) ^ rvfi0_use_trap_pc_c ^ (^rvfi_use_me_c) ^
                       (^rvfi_use_aff_c) ^ (^rvfi_aff_delta_c) ^ (^rvfi_me_lane_c) ^
                       (^rvfi_pre_c);
endmodule

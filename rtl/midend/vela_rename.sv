// SPDX-License-Identifier: MIT
// Vela-RV64 Parameterized VELA_RENAME_W-Wide Superscalar Rename & Dispatch Stage
// - O(W^2) intra-group RAW & WAW dependency checking & bypass
// - Power-of-2 128-slot Circular Freelist with mathematically leak-free flush/commit pointers
// - VELA_BR_CHKPT_NUM (8) speculative branch checkpoints with 1-cycle misprediction restore
// - Dynamic ALU load-balancing across INT0/INT1/INT2/INT3 + sparse ROB/LQ/SQ allocation

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_rename #(
  parameter bit CFG_RN_LEAST_OCC   = 1'b1,
  parameter bit CFG_ZERO_IDIOM     = 1'b1,
  parameter bit CFG_MOVE_ELIM      = 1'b1,
  parameter bit CFG_DUAL_BRU       = 1'b0,
  parameter bit CFG_CONF_PRIO      = 1'b0,
  parameter bit CFG_DFG_CRIT_V2    = 1'b0,
  parameter bit CFG_DUAL_LSU         = 1'b1,
  parameter bit CFG_UNIFIED_MEM_IQ   = 1'b0,
  parameter bit CFG_RN_DP_DECOUPLE   = 1'b0,
  parameter int CFG_DQ_DEPTH         = 2,
  parameter bit CFG_AFFINE_RENAME    = 1'b0,
  parameter bit CFG_AFFINE_PC_FILT   = 1'b1,
  parameter bit CFG_AFFINE_SELF_ONLY = 1'b0,
  parameter bit CFG_OP_HAMMOCK_PRED  = 1'b0,
  parameter bit CFG_OP_DFG_FUSION    = 1'b0,
  parameter bit CFG_DFG_V2_SELFCLOB  = 1'b0,
  parameter bit CFG_RN_DFG_PIPE      = 1'b0
) (
  input  logic                                    clk_i,
  input  logic                                    rst_ni,
  input  logic                                    flush_i,

  // Decode -> Rename
  input  dec_uop_t [VELA_RENAME_W-1:0]              dec_uop_i,
  output logic                                    rename_ready_o,
  output logic                                    rename_fire_o,

  // Backend resource availability
  input  logic [VELA_ROB_W:0]                       rob_free_i,
  input  logic [VELA_ROB_W-1:0]                     rob_tail_i,
  input  logic [VELA_IQ_W:0]                        iq_int0_free_i,
  input  logic [VELA_IQ_W:0]                        iq_int1_free_i,
  input  logic [VELA_IQ_W:0]                        iq_int2_free_i,
  input  logic [VELA_IQ_W:0]                        iq_int3_free_i,
  input  logic [VELA_IQ_W:0]                        iq_mem_free_i,
  input  logic [VELA_IQ_W:0]                        iq_mem1_free_i,
  input  logic [VELA_IQ_W:0]                        iq_fp_free_i,
  input  logic [VELA_IQ_W:0]                        iq_vec_free_i,
  input  logic [VELA_LQ_W:0]                        lq_free_i,
  input  logic [VELA_LQ_W-1:0]                      lq_tail_i,
  input  logic [VELA_SQ_W:0]                        sq_free_i,
  input  logic [VELA_SQ_W-1:0]                      sq_tail_i,

  // CDB writeback wakeup (sets PRF ready bit)
  input  cdb_wb_t  [VELA_CDB_W-1:0]                 cdb_wb_i,

  // 1-Cycle Branch Resolution / Misprediction Restore
  input  br_redir_t                               br_redir_i,

  // Commit-time reclaim (from ROB head, up to VELA_COMMIT_W lanes)
  input  logic     [VELA_COMMIT_W-1:0]              commit_valid_i,
  input  logic     [VELA_COMMIT_W-1:0]              commit_rd_en_i,
  input  logic     [VELA_COMMIT_W-1:0][1:0]         commit_rd_dom_i,
  input  logic     [VELA_COMMIT_W-1:0][VELA_AREG_W-1:0] commit_arch_rd_i,
  input  logic     [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]  commit_pd_i,
  input  logic     [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]  commit_old_pd_i,
  input  logic     [VELA_COMMIT_W-1:0]              commit_is_move_elim_i,
  input  logic     [VELA_COMMIT_W-1:0]              commit_is_aff_elim_i,
  input  logic     [VELA_COMMIT_W-1:0][11:0]        commit_aff_delta_i,
  input  logic     [VELA_COMMIT_W-1:0]              commit_is_ham_sel_i,
  input  logic     [VELA_COMMIT_W-1:0]              commit_is_dfg_pin_i,

  // DFG Criticality v2: ROB-Head Stall Feedback
  input  logic                                    crit_rob_upd_v_i,
  input  logic     [5:0]                          crit_rob_upd_sig_i,
  input  logic                                    crit_rob_upd_inc_i,

  // Rename -> Dispatch (ROB / Split-IQ / MemBlock)
  output rn_uop_t  [VELA_DISPATCH_W-1:0]            rn_uop_o,
  output logic                                    dispatch_fire_o,
  // Top-Down stall cause bitmap: [5]=fe_empty [4]=lq_sq [3]=iq_mem [2]=iq_int [1]=fl_chk [0]=rob
  output logic     [5:0]                          stall_cause_o
);
  // --------------------------------------------------------------------------
  // 1. Architectural & Speculative State (Packed arrays for clean tooling/Verilator)
  // --------------------------------------------------------------------------
  logic [VELA_ARCH_REGS-1:0][VELA_PRF_W-1:0]  spec_rat_q, spec_rat_d;
  logic [VELA_ARCH_REGS-1:0][VELA_PRF_W-1:0]  comm_rat_q, comm_rat_d;
  logic [VELA_PRF_ENTRIES-1:0][5:0]         arch_cnt_q, arch_cnt_d; // Commit-only Int PRF refcount for MOVE_ELIM
  logic [VELA_PRF_ENTRIES-1:0]              prf_rdy_q, prf_rdy_d;

  // Power-of-2 circular freelist ring (1 << VELA_PRF_W slots)
  localparam int FL_DEPTH    = (1 << VELA_PRF_W);
  localparam int FP_IDX_W    = $clog2(VELA_FPRF_ENTRIES);
  localparam int INT_FL_INIT = VELA_PRF_ENTRIES  - VELA_ARCH_REGS;
  localparam int FP_FL_INIT  = VELA_FPRF_ENTRIES - VELA_ARCH_REGS;

  logic [FL_DEPTH-1:0][VELA_PRF_W-1:0] fl_mem_q, fl_mem_d;
  logic [VELA_PRF_W:0]    fl_head_q, fl_head_d;
  logic [VELA_PRF_W:0]    fl_comm_head_q, fl_comm_head_d;
  logic [VELA_PRF_W:0]    fl_tail_q, fl_tail_d;

  // Dual-Domain FP Rename State (f0..f31 all writable)
  logic [VELA_ARCH_REGS-1:0][VELA_FPRF_W-1:0]  fp_spec_rat_q, fp_spec_rat_d;
  logic [VELA_ARCH_REGS-1:0][VELA_FPRF_W-1:0]  fp_comm_rat_q, fp_comm_rat_d;
  logic [VELA_FPRF_ENTRIES-1:0]              fp_prf_rdy_q, fp_prf_rdy_d;
  logic [FL_DEPTH-1:0][VELA_FPRF_W-1:0]      fp_fl_mem_q, fp_fl_mem_d; // Power-of-2 ring
  logic [VELA_FPRF_W:0]   fp_fl_head_q, fp_fl_head_d;
  logic [VELA_FPRF_W:0]   fp_fl_comm_head_q, fp_fl_comm_head_d;
  logic [VELA_FPRF_W:0]   fp_fl_tail_q, fp_fl_tail_d;

  // Branch Checkpoint Table (8 slots, Int + FP RAT/FL snapshots)
  logic [VELA_BR_CHKPT_NUM-1:0]             chkpt_busy_q, chkpt_busy_d;
  logic [VELA_BR_MASK_W-1:0]                br_active_mask_q, br_active_mask_d;
  logic [VELA_BR_CHKPT_NUM-1:0][VELA_ARCH_REGS-1:0][VELA_PRF_W-1:0] chkpt_rat_q, chkpt_rat_d;
  logic [VELA_BR_CHKPT_NUM-1:0][VELA_PRF_W:0] chkpt_fl_head_q, chkpt_fl_head_d;
  logic [VELA_BR_CHKPT_NUM-1:0][VELA_ARCH_REGS-1:0][VELA_FPRF_W-1:0] chkpt_fp_rat_q, chkpt_fp_rat_d;
  logic [VELA_BR_CHKPT_NUM-1:0][VELA_FPRF_W:0] chkpt_fp_fl_head_q, chkpt_fp_fl_head_d;
  logic [VELA_BR_CHKPT_NUM-1:0][VELA_BR_MASK_W-1:0] chkpt_bmask_q, chkpt_bmask_d;

  // M11 Track 3: 8-Entry 1-bit Predicate Register File (P_RF) Circular Allocator
  logic [3:0]                          ham_pid_head_q, ham_pid_head_d;
  logic [3:0]                          ham_pid_comm_head_q, ham_pid_comm_head_d;
  logic [3:0]                          ham_pid_tail_q, ham_pid_tail_d;
  logic [VELA_BR_CHKPT_NUM-1:0][3:0]     chkpt_ham_head_q, chkpt_ham_head_d;

  // M12 Track 1 (CFG_DFG_V2_SELFCLOB): 16-Entry Circular Self-Clobbering PRF-Pin FIFO + Deferred-Free
  localparam int DFG_PIN_N = 32;
  localparam int DFG_PIN_W = 5;
  logic [DFG_PIN_W:0]                       dfg_pin_head_q, dfg_pin_head_d;
  logic [DFG_PIN_W:0]                       dfg_pin_comm_q, dfg_pin_comm_d;
  logic [DFG_PIN_N-1:0][VELA_PRF_W-1:0]       dfg_pin_pd_q, dfg_pin_pd_d;
  logic [VELA_BR_CHKPT_NUM-1:0][DFG_PIN_W:0]  chkpt_dfg_pin_head_q, chkpt_dfg_pin_head_d;
  logic [VELA_PRF_ENTRIES-1:0]                dfg_def_free_q, dfg_def_free_d;
  logic [VELA_PRF_ENTRIES-1:0]                pd_is_pinned_c;
  logic [DFG_PIN_W:0]                       rn2_next_pin_head_c;
  logic [VELA_RENAME_W-1:0]                   rn2_pin_push_v_c;
  logic [VELA_RENAME_W-1:0][VELA_PRF_W-1:0]     rn2_pin_push_pd_c;
  logic [VELA_RENAME_W-1:0]                   rn2_chkpt_snap_v_c;
  logic [VELA_RENAME_W-1:0][VELA_BR_ID_W-1:0]   rn2_chkpt_snap_id_c;
  logic [VELA_RENAME_W-1:0][DFG_PIN_W:0]      rn2_chkpt_snap_head_c;

  // M12 Track 3 (CFG_RN_DFG_PIPE): Optional RN1 | RN2 Pipeline Register Control
  logic                                     rn1_valid_q;
  rn_uop_t [VELA_RENAME_W-1:0]                rn1_uop_q;
  logic    [VELA_RENAME_W-1:0]                rn1_any_alu_q;
  logic    [VELA_RENAME_W-1:0][4:0]           rn1_rs1_a_q, rn1_rs2_a_q;
  logic                                     rn1_aff_sync_q;
  logic                                     rn1_has_space_c;
  logic                                     rn2_fire_c;
  logic                                     dq_enq_fire_c;

  // Round-robin tie-breaker for dynamic ALU dispatch across INT0..INT3
  logic [1:0] alu_rr_q, alu_rr_d;

  // DFG Criticality v2: 64x2b ROB-Head Stall Table (128 FFs) + Int PRF Criticality Bitmap (VELA_PRF_ENTRIES FFs)
  logic [63:0][1:0]          crit_tbl_q, crit_tbl_d;
  logic [VELA_PRF_ENTRIES-1:0] crit_prf_q, crit_prf_d, crit_prf_live;

  // M11 Track 1: 4-Slot Affine Translation Operator Engine (Val(r) = PRF[RAT[r]] + sext(delta))
  localparam int AFF_N = 4;

  typedef struct packed {
    logic        valid;
    logic [4:0]  areg;
    logic [11:0] delta;
    logic [5:0]  prod_sig;
    logic        sig_v;
    logic        useful;
  } aff_slot_t;

  typedef struct packed {
    logic        valid;
    logic [4:0]  areg;
    logic [11:0] delta;
  } aff_chk_t;

  aff_slot_t [AFF_N-1:0]                        spec_aff_q;
  aff_chk_t  [AFF_N-1:0]                        comm_aff_q;
  aff_chk_t  [VELA_BR_CHKPT_NUM-1:0][AFF_N-1:0]   chkpt_aff_q;
  logic      [63:0][1:0]                        aff_supp_q;

  // Combinational Affine Analysis & Sync Injection Signals (driven in gen_affine_rename)
  logic [AFF_N-1:0]                             aff_sync_mask_c;
  logic                                         aff_sync_mode_c;
  logic [2:0]                                   aff_sync_cnt_c;
  logic [AFF_N-1:0]                             aff_useful_set_c;
  aff_slot_t [AFF_N-1:0]                        next_spec_aff_c;
  aff_chk_t  [VELA_RENAME_W-1:0][AFF_N-1:0]       lane_aff_chkpt_c;
  logic [VELA_RENAME_W-1:0]                       lane_aff_elim_c;
  logic [VELA_RENAME_W-1:0]                       lane_aff_zero_cancel_c;
  logic [VELA_RENAME_W-1:0][11:0]                 lane_aff_delta_c;
  logic [VELA_RENAME_W-1:0]                       lane_aff_br_en_c;
  logic [VELA_RENAME_W-1:0]                       lane_aff_br_s2_c;
  logic [VELA_RENAME_W-1:0][11:0]                 lane_aff_br_delta_c;
  logic [VELA_RENAME_W-1:0]                       lane_aff_imm_ovrd_c;
  logic [VELA_RENAME_W-1:0][31:0]                 lane_aff_imm_val_c;
  logic [VELA_RENAME_W-1:0]                       lane_aff_force_addi_c;
  rn_uop_t [VELA_RENAME_W-1:0]                    sync_uop_c;
  logic [VELA_RENAME_W-1:0]                       sync_any_alu_c;
  logic [VELA_RENAME_W-1:0][2:0]                  sync_iq_sel_c;
  logic [31:0]                                  cnt_aff_elim_q, cnt_aff_sync_q;

  function automatic logic [5:0] calc_crit_sig(
    input logic [31:0]               raw_i,
    input logic [VELA_FETCH_OFF_W-1:0] off_i
  );
    calc_crit_sig = {off_i[2:0], raw_i[19:17]} ^ raw_i[11:6] ^ raw_i[31:26] ^
                    raw_i[25:20] ^ raw_i[16:11] ^ raw_i[5:0];
  endfunction

  // --------------------------------------------------------------------------
  // 2. Combinational Resource Counting, Bypass & Allocation
  // --------------------------------------------------------------------------
  logic [2:0] valid_cnt;
  logic [2:0] rd_cnt;
  logic [2:0] fp_rd_cnt;
  logic [2:0] ld_cnt;
  logic [2:0] st_cnt;
  logic [2:0] br_cnt;
  logic [2:0] ham_cnt;
  logic [2:0] int0_cnt, int1_cnt, int2_cnt, int3_cnt, mem_cnt, mem1_cnt, fp_cnt, vec_cnt;
  logic [2:0] eff_int0_cnt, eff_int1_cnt, eff_int2_cnt, eff_int3_cnt;
  logic [VELA_PRF_W:0] fl_free_cnt;
  logic [VELA_FPRF_W:0] fp_fl_free_cnt;
  logic [VELA_BR_ID_W:0] chkpt_free_cnt;
  logic [3:0] ham_free_cnt;

  logic [VELA_RENAME_W-1:0][2:0] lane_iq_sel;
  logic [VELA_RENAME_W-1:0][VELA_PRF_W-1:0] lane_alloc_pd;
  logic [VELA_RENAME_W-1:0][VELA_BR_ID_W-1:0] lane_chkpt_id;
  logic [VELA_RENAME_W-1:0] lane_alloc_chkpt;
  logic [VELA_RENAME_W-1:0][2:0] lane_ham_pid;
  logic [VELA_RENAME_W-1:0] lane_zero_idiom;
  logic [VELA_RENAME_W-1:0] lane_move_elim;
  logic [VELA_RENAME_W-1:0] lane_is_crit;

  logic can_dispatch;
  logic rn_can_enq;
  logic rn_fire_c;
  logic rn_fl_chk_stall_c;
  rn_uop_t [VELA_DISPATCH_W-1:0] coupled_uop_c;
  rn_uop_t [VELA_RENAME_W-1:0]   rn_stage_uop_c;
  rn_uop_t [VELA_RENAME_W-1:0]   rn_commit_uop_c;
  logic    [VELA_RENAME_W-1:0]   rn_stage_any_alu_c;
  logic    [5:0]               coupled_stall_c;

  // Elastic Post-Rename Dispatch Queue (DQ) pointers & Stage DP wires (active when CFG_RN_DP_DECOUPLE=1)
  localparam int DQ_E     = (CFG_DQ_DEPTH <= 2) ? 2 : 4;
  localparam int DQ_PTR_W = $clog2(DQ_E);
  localparam int DQ_MAX   = (CFG_DQ_DEPTH <= 1) ? 1 : DQ_E;

  logic    [DQ_PTR_W-1:0]    dq_head_q, dq_tail_q;
  logic    [DQ_PTR_W:0]      dq_cnt_q;
  logic                      dq_has_space_c;
  logic                      dp_pop_w;
  rn_uop_t [VELA_DISPATCH_W-1:0] dp_uop_w;
  logic                      dp_fire_w;
  logic    [5:0]             dp_stall_w;

  // Effective Int & FP PRF ready vectors including same-cycle CDB wakeups
  logic [VELA_PRF_ENTRIES-1:0]  prf_rdy_live;
  logic [VELA_FPRF_ENTRIES-1:0] fp_prf_rdy_live;
  always_comb begin
    prf_rdy_live    = prf_rdy_q;
    fp_prf_rdy_live = fp_prf_rdy_q;
    for (int c = 0; c < VELA_CDB_W; c++) begin
      if (cdb_wb_i[c].valid && cdb_wb_i[c].rd_en) begin
        if (cdb_wb_i[c].rd_dom == REG_DOM_INT) begin
          prf_rdy_live[cdb_wb_i[c].pd] = 1'b1;
        end else if (VELA_ENABLE_FPU && (cdb_wb_i[c].rd_dom == REG_DOM_FP)) begin
          fp_prf_rdy_live[cdb_wb_i[c].pd[FP_IDX_W-1:0]] = 1'b1;
        end
      end
    end
    prf_rdy_live[0] = 1'b1; // x0/p0 always ready (NOTE: fp0 is writable, NOT hardwired!)
  end

  // Helper: wrap ROB index modulo VELA_ROB_ENTRIES (96)
  function automatic logic [VELA_ROB_W-1:0] add_rob(input logic [VELA_ROB_W-1:0] base, input logic [2:0] off);
    logic [VELA_ROB_W:0] s;
    s = {1'b0, base} + {{(VELA_ROB_W-2){1'b0}}, off};
    if (s >= VELA_ROB_ENTRIES[VELA_ROB_W:0]) begin
      add_rob = s[VELA_ROB_W-1:0] - VELA_ROB_ENTRIES[VELA_ROB_W-1:0];
    end else begin
      add_rob = s[VELA_ROB_W-1:0];
    end
  endfunction

  // Helper: wrap LQ index modulo VELA_LQ_ENTRIES (24)
  function automatic logic [VELA_LQ_W-1:0] add_lq(input logic [VELA_LQ_W-1:0] base, input logic [2:0] off);
    logic [VELA_LQ_W:0] s;
    s = {1'b0, base} + {{(VELA_LQ_W-2){1'b0}}, off};
    if (s >= VELA_LQ_ENTRIES[VELA_LQ_W:0]) begin
      add_lq = s[VELA_LQ_W-1:0] - VELA_LQ_ENTRIES[VELA_LQ_W-1:0];
    end else begin
      add_lq = s[VELA_LQ_W-1:0];
    end
  endfunction

  // Helper: wrap SQ index modulo VELA_SQ_ENTRIES (16, power of 2)
  function automatic logic [VELA_SQ_W-1:0] add_sq(input logic [VELA_SQ_W-1:0] base, input logic [2:0] off);
    add_sq = base + {{(VELA_SQ_W-3){1'b0}}, off};
  endfunction

  // --------------------------------------------------------------------------
  // 1b. Pass 0: Isolated 4-Slot Affine Translation Engine (CFG_AFFINE_RENAME)
  //     Separated into small constant-indexed comb/seq blocks for fast tooling
  //     proc elaboration & zero area overhead when CFG_AFFINE_RENAME=0.
  // --------------------------------------------------------------------------
  generate
    if (CFG_AFFINE_RENAME) begin : gen_affine_rename
      logic [VELA_RENAME_W-1:0] is_zi_pre, is_mv_pre, is_addi64_pre;
      logic [VELA_RENAME_W-1:0] is_ld_aff, is_st_aff, is_jalr_aff, is_bcc_aff;
      logic [VELA_RENAME_W-1:0] rs1_is_nonaff, rs2_is_nonaff;
      logic [VELA_RENAME_W-1:0] lane_block_absorb;

      // Stage 0a: Per-lane classification + intra-bundle lookahead
      always_comb begin
        is_zi_pre         = {VELA_RENAME_W{1'b0}};
        is_mv_pre         = {VELA_RENAME_W{1'b0}};
        is_addi64_pre     = {VELA_RENAME_W{1'b0}};
        is_ld_aff         = {VELA_RENAME_W{1'b0}};
        is_st_aff         = {VELA_RENAME_W{1'b0}};
        is_jalr_aff       = {VELA_RENAME_W{1'b0}};
        is_bcc_aff        = {VELA_RENAME_W{1'b0}};
        rs1_is_nonaff     = {VELA_RENAME_W{1'b0}};
        rs2_is_nonaff     = {VELA_RENAME_W{1'b0}};
        lane_block_absorb = {VELA_RENAME_W{1'b0}};

        for (int i = 0; i < VELA_RENAME_W; i++) begin
          logic v_ok, imm12_ok;
          v_ok     = dec_uop_i[i].valid && !dec_uop_i[i].exc_valid;
          imm12_ok = (dec_uop_i[i].imm[31:11] == 21'd0) || (dec_uop_i[i].imm[31:11] == 21'h1fffff);

          is_zi_pre[i] = CFG_ZERO_IDIOM && v_ok &&
                         (dec_uop_i[i].fused_type == FUSE_NONE) && (dec_uop_i[i].ham_op == HAM_NONE) &&
                         dec_uop_i[i].rd_en && (dec_uop_i[i].rd != 5'd0) && (dec_uop_i[i].fu_cat == FU_ALU) &&
                         ( ((dec_uop_i[i].sub_op == ALU_ADD) && dec_uop_i[i].use_imm &&
                            (dec_uop_i[i].rs1 == 5'd0) && (dec_uop_i[i].imm == 32'd0)) ||
                           ((dec_uop_i[i].sub_op == ALU_AND) && dec_uop_i[i].use_imm &&
                            (dec_uop_i[i].imm == 32'd0)) ||
                           (((dec_uop_i[i].sub_op == ALU_SUB) || (dec_uop_i[i].sub_op == ALU_XOR)) &&
                            !dec_uop_i[i].use_imm && (dec_uop_i[i].rs1 == dec_uop_i[i].rs2)) );

          is_mv_pre[i] = v_ok && !is_zi_pre[i] &&
                         (dec_uop_i[i].fused_type == FUSE_NONE) && (dec_uop_i[i].ham_op == HAM_NONE) &&
                         dec_uop_i[i].rd_en && (dec_uop_i[i].rd_dom == REG_DOM_INT) &&
                         (dec_uop_i[i].rd != 5'd0) && (dec_uop_i[i].fu_cat == FU_ALU) && !dec_uop_i[i].is_word32 &&
                         (dec_uop_i[i].rs1 != 5'd0) && (dec_uop_i[i].rs1 != dec_uop_i[i].rd) &&
                         (((dec_uop_i[i].sub_op == ALU_ADD) || (dec_uop_i[i].sub_op == ALU_OR) ||
                           (dec_uop_i[i].sub_op == ALU_XOR)) &&
                          ((dec_uop_i[i].use_imm && (dec_uop_i[i].imm == 32'd0)) ||
                           (!dec_uop_i[i].use_imm && (dec_uop_i[i].rs2 == 5'd0))));

          is_addi64_pre[i] = v_ok && !is_zi_pre[i] && !is_mv_pre[i] &&
                             (dec_uop_i[i].fused_type == FUSE_NONE) && (dec_uop_i[i].ham_op == HAM_NONE) &&
                             dec_uop_i[i].rd_en && (dec_uop_i[i].rd_dom == REG_DOM_INT) &&
                             (dec_uop_i[i].rd != 5'd0) && (dec_uop_i[i].rs1 != 5'd0) &&
                             (dec_uop_i[i].fu_cat == FU_ALU) && (dec_uop_i[i].sub_op == ALU_ADD) &&
                             !dec_uop_i[i].is_word32 && dec_uop_i[i].use_imm && imm12_ok;

          is_ld_aff[i] = v_ok && dec_uop_i[i].is_load && !dec_uop_i[i].is_serial &&
                         (dec_uop_i[i].fused_type == FUSE_NONE) &&
                         dec_uop_i[i].rs1_en && (dec_uop_i[i].rs1_dom == REG_DOM_INT) && (dec_uop_i[i].rs1 != 5'd0);

          is_st_aff[i] = v_ok && dec_uop_i[i].is_store && !dec_uop_i[i].is_serial &&
                         (dec_uop_i[i].fused_type == FUSE_NONE) &&
                         dec_uop_i[i].rs1_en && (dec_uop_i[i].rs1_dom == REG_DOM_INT) && (dec_uop_i[i].rs1 != 5'd0);

          is_jalr_aff[i] = v_ok && (dec_uop_i[i].fu_cat == FU_BRU) &&
                           (dec_uop_i[i].fused_type == FUSE_NONE) && (dec_uop_i[i].ham_op == HAM_NONE) &&
                           ((dec_uop_i[i].sub_op == BRU_JALR) ||
                            (dec_uop_i[i].sub_op == BRU_JALR_CALL) ||
                            (dec_uop_i[i].sub_op == BRU_RET)) &&
                           dec_uop_i[i].rs1_en && (dec_uop_i[i].rs1 != 5'd0);

          is_bcc_aff[i] = v_ok && (dec_uop_i[i].fu_cat == FU_BRU) &&
                          (dec_uop_i[i].fused_type == FUSE_NONE) && (dec_uop_i[i].ham_op == HAM_NONE) &&
                          ((dec_uop_i[i].sub_op == BRU_BEQ)  || (dec_uop_i[i].sub_op == BRU_BNE)  ||
                           (dec_uop_i[i].sub_op == BRU_BLT)  || (dec_uop_i[i].sub_op == BRU_BGE)  ||
                           (dec_uop_i[i].sub_op == BRU_BLTU) || (dec_uop_i[i].sub_op == BRU_BGEU));

          if (v_ok && !is_zi_pre[i]) begin
            if (!(is_mv_pre[i] || is_addi64_pre[i] || is_ld_aff[i] || is_st_aff[i] ||
                  is_jalr_aff[i] || is_bcc_aff[i])) begin
              rs1_is_nonaff[i] = dec_uop_i[i].rs1_en && (dec_uop_i[i].rs1_dom == REG_DOM_INT) &&
                                 (dec_uop_i[i].rs1 != 5'd0);
              rs2_is_nonaff[i] = dec_uop_i[i].rs2_en && (dec_uop_i[i].rs2_dom == REG_DOM_INT) &&
                                 (dec_uop_i[i].rs2 != 5'd0);
            end else if (is_st_aff[i]) begin
              rs2_is_nonaff[i] = dec_uop_i[i].rs2_en && (dec_uop_i[i].rs2_dom == REG_DOM_INT) &&
                                 (dec_uop_i[i].rs2 != 5'd0);
            end
          end
        end

        for (int i = 0; i < VELA_RENAME_W; i++) begin
          if (is_addi64_pre[i] || is_mv_pre[i]) begin
            logic       ovw;
            logic [4:0] rd_i;
            ovw  = 1'b0;
            rd_i = dec_uop_i[i].rd;
            for (int j = 0; j < VELA_RENAME_W; j++) begin
              if ((j > i) && !ovw && dec_uop_i[j].valid && !dec_uop_i[j].exc_valid) begin
                if ((rs1_is_nonaff[j] && (dec_uop_i[j].rs1 == rd_i)) ||
                    (rs2_is_nonaff[j] && (dec_uop_i[j].rs2 == rd_i)) ||
                    ((dec_uop_i[j].ham_op == HAM_SPEC_ALU) && (dec_uop_i[j].rd == rd_i))) begin
                  lane_block_absorb[i] = 1'b1;
                end else if (is_bcc_aff[j]) begin
                  logic jr1, jr2;
                  jr1 = dec_uop_i[j].rs1_en && (dec_uop_i[j].rs1 == rd_i);
                  jr2 = dec_uop_i[j].rs2_en && (dec_uop_i[j].rs2 == rd_i);
                  if (jr1 && jr2) begin
                    lane_block_absorb[i] = 1'b1;
                  end else if (jr1 || jr2) begin
                    logic [4:0] oth;
                    logic       oth_en, oth_may_aff;
                    oth         = jr1 ? dec_uop_i[j].rs2    : dec_uop_i[j].rs1;
                    oth_en      = jr1 ? dec_uop_i[j].rs2_en : dec_uop_i[j].rs1_en;
                    oth_may_aff = 1'b0;
                    if (oth_en && (oth != 5'd0)) begin
                      for (int s = 0; s < AFF_N; s++) begin
                        if (spec_aff_q[s].valid && (spec_aff_q[s].areg == oth)) oth_may_aff = 1'b1;
                      end
                      for (int m = 0; m < VELA_RENAME_W; m++) begin
                        if ((m < j) && (is_addi64_pre[m] || is_mv_pre[m]) && (dec_uop_i[m].rd == oth)) begin
                          oth_may_aff = 1'b1;
                        end
                      end
                    end
                    if (oth_may_aff) lane_block_absorb[i] = 1'b1;
                  end
                end
                if (dec_uop_i[j].rd_en && (dec_uop_i[j].rd_dom == REG_DOM_INT) && (dec_uop_i[j].rd == rd_i)) begin
                  ovw = 1'b1;
                end
              end
            end
          end
        end
      end

      // Stage 0b: Constant-indexed 4-lane forward affine state propagation
      always_comb begin
        logic [AFF_N-1:0]        av;
        logic [AFF_N-1:0][4:0]   ar;
        logic [AFF_N-1:0][11:0]  ad;
        logic [AFF_N-1:0][5:0]   asig;
        logic [AFF_N-1:0]        asig_v;
        logic [AFF_N-1:0]        au;
        logic [VELA_ARCH_REGS-1:0] cur_rat_nz;

        aff_sync_mask_c        = {AFF_N{1'b0}};
        aff_sync_cnt_c         = 3'd0;
        aff_useful_set_c       = {AFF_N{1'b0}};
        lane_aff_chkpt_c       = '0;
        lane_aff_elim_c        = {VELA_RENAME_W{1'b0}};
        lane_aff_zero_cancel_c = {VELA_RENAME_W{1'b0}};
        lane_aff_delta_c       = '0;
        lane_aff_br_en_c       = {VELA_RENAME_W{1'b0}};
        lane_aff_br_s2_c       = {VELA_RENAME_W{1'b0}};
        lane_aff_br_delta_c    = '0;
        lane_aff_imm_ovrd_c    = {VELA_RENAME_W{1'b0}};
        lane_aff_imm_val_c     = '0;
        lane_aff_force_addi_c  = {VELA_RENAME_W{1'b0}};

        for (int s = 0; s < AFF_N; s++) begin
          av[s]     = spec_aff_q[s].valid;
          ar[s]     = spec_aff_q[s].areg;
          ad[s]     = spec_aff_q[s].delta;
          asig[s]   = spec_aff_q[s].prod_sig;
          asig_v[s] = spec_aff_q[s].sig_v;
          au[s]     = spec_aff_q[s].useful;
        end
        for (int r_i = 0; r_i < VELA_ARCH_REGS; r_i++) begin
          cur_rat_nz[r_i] = (spec_rat_q[r_i] != {VELA_PRF_W{1'b0}});
        end

        for (int i = 0; i < VELA_RENAME_W; i++) begin
          if (dec_uop_i[i].valid && !dec_uop_i[i].exc_valid) begin
            logic       s1_hit, s2_hit, sd_hit, free_hit;
            logic [1:0] s1_idx, s2_idx, sd_idx, free_idx;
            logic [11:0] d1, d2;
            logic [5:0] sig_i;
            logic       supp_i;
            logic       wr_slot, clr_slot;
            logic [1:0] wr_idx;
            logic [4:0] wr_areg;
            logic [11:0] wr_delta;
            logic [AFF_N-1:0] mark_u;

            s1_hit = 1'b0; s1_idx = 2'd0; d1 = 12'd0;
            s2_hit = 1'b0; s2_idx = 2'd0; d2 = 12'd0;
            sd_hit = 1'b0; sd_idx = 2'd0;
            free_hit = 1'b0; free_idx = 2'd0;
            wr_slot = 1'b0; clr_slot = 1'b0;
            wr_idx = 2'd0; wr_areg = 5'd0; wr_delta = 12'd0;
            mark_u = {AFF_N{1'b0}};

            for (int s = AFF_N - 1; s >= 0; s--) begin
              if (!av[s]) begin
                free_hit = 1'b1;
                free_idx = s[1:0];
              end
              if (av[s]) begin
                if (dec_uop_i[i].rs1_en && (dec_uop_i[i].rs1_dom == REG_DOM_INT) &&
                    (dec_uop_i[i].rs1 != 5'd0) && (ar[s] == dec_uop_i[i].rs1)) begin
                  s1_hit = 1'b1;
                  s1_idx = s[1:0];
                  d1     = ad[s];
                end
                if (dec_uop_i[i].rs2_en && (dec_uop_i[i].rs2_dom == REG_DOM_INT) &&
                    (dec_uop_i[i].rs2 != 5'd0) && (ar[s] == dec_uop_i[i].rs2)) begin
                  s2_hit = 1'b1;
                  s2_idx = s[1:0];
                  d2     = ad[s];
                end
                if (dec_uop_i[i].rd_en && (dec_uop_i[i].rd_dom == REG_DOM_INT) &&
                    (dec_uop_i[i].rd != 5'd0) && (ar[s] == dec_uop_i[i].rd)) begin
                  sd_hit = 1'b1;
                  sd_idx = s[1:0];
                end
              end
            end

            sig_i  = calc_crit_sig(dec_uop_i[i].raw_inst, dec_uop_i[i].ftq_offset);
            supp_i = CFG_AFFINE_PC_FILT && aff_supp_q[sig_i][1];

            // 1) Source operand sync / absorption
            if (rs1_is_nonaff[i] && s1_hit) aff_sync_mask_c[s1_idx] = 1'b1;
            if (rs2_is_nonaff[i] && s2_hit) aff_sync_mask_c[s2_idx] = 1'b1;
            if ((dec_uop_i[i].ham_op == HAM_SPEC_ALU) && sd_hit) aff_sync_mask_c[sd_idx] = 1'b1;

            if ((is_ld_aff[i] || is_st_aff[i] || is_jalr_aff[i]) && s1_hit) begin
              lane_aff_imm_ovrd_c[i] = 1'b1;
              lane_aff_imm_val_c[i]  = dec_uop_i[i].imm + {{20{d1[11]}}, d1};
              mark_u[s1_idx]         = 1'b1;
              if (spec_aff_q[s1_idx].valid && (spec_aff_q[s1_idx].areg == dec_uop_i[i].rs1)) begin
                aff_useful_set_c[s1_idx] = 1'b1;
              end
            end else if (is_bcc_aff[i]) begin
              if (s1_hit && s2_hit) begin
                if (spec_aff_q[s2_idx].valid && (spec_aff_q[s2_idx].areg == dec_uop_i[i].rs2)) begin
                  aff_sync_mask_c[s2_idx] = 1'b1;
                end else begin
                  aff_sync_mask_c[s1_idx] = 1'b1;
                end
              end else if (s1_hit) begin
                lane_aff_br_en_c[i]    = 1'b1;
                lane_aff_br_s2_c[i]    = 1'b0;
                lane_aff_br_delta_c[i] = d1;
                mark_u[s1_idx]         = 1'b1;
                if (spec_aff_q[s1_idx].valid && (spec_aff_q[s1_idx].areg == dec_uop_i[i].rs1)) begin
                  aff_useful_set_c[s1_idx] = 1'b1;
                end
              end else if (s2_hit) begin
                lane_aff_br_en_c[i]    = 1'b1;
                lane_aff_br_s2_c[i]    = 1'b1;
                lane_aff_br_delta_c[i] = d2;
                mark_u[s2_idx]         = 1'b1;
                if (spec_aff_q[s2_idx].valid && (spec_aff_q[s2_idx].areg == dec_uop_i[i].rs2)) begin
                  aff_useful_set_c[s2_idx] = 1'b1;
                end
              end
            end

            // 2) Destination & producer elimination
            if (is_mv_pre[i]) begin
              if (s1_hit) begin
                mark_u[s1_idx] = 1'b1;
                if (spec_aff_q[s1_idx].valid && (spec_aff_q[s1_idx].areg == dec_uop_i[i].rs1)) begin
                  aff_useful_set_c[s1_idx] = 1'b1;
                end
                if (!CFG_AFFINE_SELF_ONLY && !lane_block_absorb[i] && !supp_i &&
                    cur_rat_nz[dec_uop_i[i].rs1] && (sd_hit || free_hit)) begin
                  lane_aff_elim_c[i]          = 1'b1;
                  lane_aff_delta_c[i]         = d1;
                  wr_slot                     = 1'b1;
                  wr_idx                      = sd_hit ? sd_idx : free_idx;
                  wr_areg                     = dec_uop_i[i].rd;
                  wr_delta                    = d1;
                  cur_rat_nz[dec_uop_i[i].rd] = cur_rat_nz[dec_uop_i[i].rs1];
                end else begin
                  lane_aff_force_addi_c[i]    = 1'b1;
                  lane_aff_imm_ovrd_c[i]      = 1'b1;
                  lane_aff_imm_val_c[i]       = {{20{d1[11]}}, d1};
                  clr_slot                    = sd_hit;
                  cur_rat_nz[dec_uop_i[i].rd] = 1'b1;
                end
              end else begin
                clr_slot                    = sd_hit;
                cur_rat_nz[dec_uop_i[i].rd] = CFG_MOVE_ELIM ? cur_rat_nz[dec_uop_i[i].rs1] : 1'b1;
              end
            end else if (is_addi64_pre[i]) begin
              logic [12:0] sum13;
              logic        fits12, can_abs;
              sum13   = (s1_hit ? {d1[11], d1} : 13'd0) + {dec_uop_i[i].imm[11], dec_uop_i[i].imm[11:0]};
              fits12  = (sum13[12] == sum13[11]);
              can_abs = fits12 && (sum13[11:0] != 12'd0) && !lane_block_absorb[i] && !supp_i &&
                        (!CFG_AFFINE_SELF_ONLY || (dec_uop_i[i].rd == dec_uop_i[i].rs1)) &&
                        cur_rat_nz[dec_uop_i[i].rs1] && (sd_hit || free_hit);

              if (s1_hit) begin
                mark_u[s1_idx] = 1'b1;
                if (spec_aff_q[s1_idx].valid && (spec_aff_q[s1_idx].areg == dec_uop_i[i].rs1)) begin
                  aff_useful_set_c[s1_idx] = 1'b1;
                end
              end

              if (s1_hit && (sum13 == 13'd0) && cur_rat_nz[dec_uop_i[i].rs1]) begin
                lane_aff_zero_cancel_c[i]   = 1'b1;
                clr_slot                    = sd_hit;
                cur_rat_nz[dec_uop_i[i].rd] = 1'b1;
              end else if (can_abs) begin
                lane_aff_elim_c[i]          = 1'b1;
                lane_aff_delta_c[i]         = sum13[11:0];
                wr_slot                     = 1'b1;
                wr_idx                      = sd_hit ? sd_idx : free_idx;
                wr_areg                     = dec_uop_i[i].rd;
                wr_delta                    = sum13[11:0];
                cur_rat_nz[dec_uop_i[i].rd] = 1'b1;
              end else begin
                if (s1_hit) begin
                  lane_aff_imm_ovrd_c[i] = 1'b1;
                  lane_aff_imm_val_c[i]  = {{20{d1[11]}}, d1} + dec_uop_i[i].imm;
                end
                clr_slot                    = sd_hit;
                cur_rat_nz[dec_uop_i[i].rd] = 1'b1;
              end
            end else if (dec_uop_i[i].rd_en && (dec_uop_i[i].rd_dom == REG_DOM_INT) &&
                         (dec_uop_i[i].rd != 5'd0)) begin
              clr_slot                    = sd_hit;
              cur_rat_nz[dec_uop_i[i].rd] = !is_zi_pre[i];
            end

            // Constant-indexed slot updates (zero dynamic part-selects in tooling/tooling!)
            for (int s = 0; s < AFF_N; s++) begin
              if (mark_u[s]) au[s] = 1'b1;
              if (wr_slot && (s[1:0] == wr_idx)) begin
                av[s]     = 1'b1;
                ar[s]     = wr_areg;
                ad[s]     = wr_delta;
                asig[s]   = sig_i;
                asig_v[s] = 1'b1;
                au[s]     = 1'b0;
              end else if (clr_slot && (s[1:0] == sd_idx)) begin
                av[s]     = 1'b0;
              end
            end
          end

          for (int s = 0; s < AFF_N; s++) begin
            lane_aff_chkpt_c[i][s].valid = av[s];
            lane_aff_chkpt_c[i][s].areg  = ar[s];
            lane_aff_chkpt_c[i][s].delta = ad[s];
          end
        end

        for (int s = 0; s < AFF_N; s++) begin
          next_spec_aff_c[s].valid    = av[s];
          next_spec_aff_c[s].areg     = ar[s];
          next_spec_aff_c[s].delta    = ad[s];
          next_spec_aff_c[s].prod_sig = asig[s];
          next_spec_aff_c[s].sig_v    = asig_v[s];
          next_spec_aff_c[s].useful   = au[s];
          if (aff_sync_mask_c[s]) aff_sync_cnt_c = aff_sync_cnt_c + 3'd1;
        end
        aff_sync_mode_c = (aff_sync_mask_c != {AFF_N{1'b0}});
      end

      // Stage 0c: Isolated Affine Commit/Spec/Checkpoint/Suppression State Updates
      aff_slot_t [AFF_N-1:0]                      spec_aff_d_loc;
      aff_chk_t  [AFF_N-1:0]                      comm_aff_d_loc;
      aff_chk_t  [VELA_BR_CHKPT_NUM-1:0][AFF_N-1:0] chkpt_aff_d_loc;

      always_comb begin
        logic [AFF_N-1:0]       cv;
        logic [AFF_N-1:0][4:0]  cr;
        logic [AFF_N-1:0][11:0] cd;

        for (int s = 0; s < AFF_N; s++) begin
          cv[s] = comm_aff_q[s].valid;
          cr[s] = comm_aff_q[s].areg;
          cd[s] = comm_aff_q[s].delta;
        end

        for (int c = 0; c < VELA_COMMIT_W; c++) begin
          if (commit_valid_i[c] && commit_rd_en_i[c] &&
              (commit_rd_dom_i[c] == REG_DOM_INT) && (commit_arch_rd_i[c] != 5'd0)) begin
            logic       c_hit;
            logic [1:0] c_idx, c_fidx, dst_cs;
            c_hit = 1'b0; c_idx = 2'd0; c_fidx = 2'd0;
            for (int s = AFF_N - 1; s >= 0; s--) begin
              if (!cv[s]) c_fidx = s[1:0];
              if (cv[s] && (cr[s] == commit_arch_rd_i[c])) begin
                c_hit = 1'b1;
                c_idx = s[1:0];
              end
            end
            dst_cs = c_hit ? c_idx : c_fidx;
            for (int s = 0; s < AFF_N; s++) begin
              if (commit_is_aff_elim_i[c] && (commit_aff_delta_i[c] != 12'd0)) begin
                if (s[1:0] == dst_cs) begin
                  cv[s] = 1'b1;
                  cr[s] = commit_arch_rd_i[c];
                  cd[s] = commit_aff_delta_i[c];
                end
              end else if (c_hit && (s[1:0] == c_idx)) begin
                cv[s] = 1'b0;
              end
            end
          end
        end

        for (int s = 0; s < AFF_N; s++) begin
          comm_aff_d_loc[s].valid = cv[s];
          comm_aff_d_loc[s].areg  = cr[s];
          comm_aff_d_loc[s].delta = cd[s];
        end

        spec_aff_d_loc  = spec_aff_q;
        chkpt_aff_d_loc = chkpt_aff_q;

        if (flush_i) begin
          for (int s = 0; s < AFF_N; s++) begin
            spec_aff_d_loc[s].valid    = comm_aff_d_loc[s].valid;
            spec_aff_d_loc[s].areg     = comm_aff_d_loc[s].areg;
            spec_aff_d_loc[s].delta    = comm_aff_d_loc[s].delta;
            spec_aff_d_loc[s].prod_sig = 6'd0;
            spec_aff_d_loc[s].sig_v    = 1'b0;
            spec_aff_d_loc[s].useful   = 1'b1;
          end
        end else if (br_redir_i.valid && br_redir_i.mispred) begin
          for (int s = 0; s < AFF_N; s++) begin
            spec_aff_d_loc[s].valid    = chkpt_aff_q[br_redir_i.chkpt_id][s].valid;
            spec_aff_d_loc[s].areg     = chkpt_aff_q[br_redir_i.chkpt_id][s].areg;
            spec_aff_d_loc[s].delta    = chkpt_aff_q[br_redir_i.chkpt_id][s].delta;
            spec_aff_d_loc[s].prod_sig = 6'd0;
            spec_aff_d_loc[s].sig_v    = 1'b0;
            spec_aff_d_loc[s].useful   = 1'b1;
          end
        end else if (rn_fire_c) begin
          if (aff_sync_mode_c) begin
            for (int s = 0; s < AFF_N; s++) begin
              if (aff_sync_mask_c[s]) begin
                spec_aff_d_loc[s].valid = 1'b0;
              end
            end
          end else begin
            spec_aff_d_loc = next_spec_aff_c;
            for (int i = 0; i < VELA_RENAME_W; i++) begin
              if (rn_commit_uop_c[i].valid && rn_commit_uop_c[i].alloc_chkpt) begin
                for (int k = 0; k < VELA_BR_CHKPT_NUM; k++) begin
                  if (k[VELA_BR_ID_W-1:0] == rn_commit_uop_c[i].chkpt_id) begin
                    chkpt_aff_d_loc[k] = lane_aff_chkpt_c[i];
                  end
                end
              end
            end
          end
        end
      end

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          spec_aff_q     <= '0;
          comm_aff_q     <= '0;
          for (int idx = 0; idx < 64; idx++) begin
            aff_supp_q[idx] <= 2'b01; // 1-strike fast suppression on cold sync; drops to 00 on useful hit
          end
          cnt_aff_elim_q <= 32'd0;
          cnt_aff_sync_q <= 32'd0;
        end else begin
          spec_aff_q <= spec_aff_d_loc;
          comm_aff_q <= comm_aff_d_loc;
          if (CFG_AFFINE_PC_FILT && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && rn_fire_c) begin
            if (aff_sync_mode_c) begin
              // Every SYNC_INJECT costs a Rename stall + extra ROB/ALU uop -> penalize unconditionally!
              for (int s = 0; s < AFF_N; s++) begin
                if (aff_sync_mask_c[s] && spec_aff_q[s].sig_v) begin
                  if (aff_supp_q[spec_aff_q[s].prod_sig] != 2'b11) begin
                    aff_supp_q[spec_aff_q[s].prod_sig] <= aff_supp_q[spec_aff_q[s].prod_sig] + 2'd1;
                  end
                end
              end
            end else begin
              for (int s = 0; s < AFF_N; s++) begin
                if (spec_aff_q[s].valid && spec_aff_q[s].sig_v && aff_useful_set_c[s]) begin
                  if (aff_supp_q[spec_aff_q[s].prod_sig] != 2'b00) begin
                    aff_supp_q[spec_aff_q[s].prod_sig] <= aff_supp_q[spec_aff_q[s].prod_sig] - 2'd1;
                  end
                end
              end
            end
          end
          if (rn_fire_c) begin
            if (aff_sync_mode_c) begin
              cnt_aff_sync_q <= cnt_aff_sync_q + {29'd0, aff_sync_cnt_c};
            end else begin
              logic [2:0] elim_n;
              elim_n = 3'd0;
              for (int i = 0; i < VELA_RENAME_W; i++) begin
                if (lane_aff_elim_c[i] || lane_aff_zero_cancel_c[i]) elim_n = elim_n + 3'd1;
              end
              cnt_aff_elim_q <= cnt_aff_elim_q + {29'd0, elim_n};
            end
          end
        end
      end

      always_ff @(posedge clk_i) begin
        chkpt_aff_q <= chkpt_aff_d_loc;
      end
    end else begin : gen_no_affine_rename
      assign spec_aff_q             = '0;
      assign comm_aff_q             = '0;
      assign chkpt_aff_q            = '0;
      assign aff_supp_q             = '0;
      assign aff_sync_mask_c        = {AFF_N{1'b0}};
      assign aff_sync_mode_c        = 1'b0;
      assign aff_sync_cnt_c         = 3'd0;
      assign aff_useful_set_c       = {AFF_N{1'b0}};
      assign next_spec_aff_c        = '0;
      assign lane_aff_chkpt_c       = '0;
      assign lane_aff_elim_c        = {VELA_RENAME_W{1'b0}};
      assign lane_aff_zero_cancel_c = {VELA_RENAME_W{1'b0}};
      assign lane_aff_delta_c       = '0;
      assign lane_aff_br_en_c       = {VELA_RENAME_W{1'b0}};
      assign lane_aff_br_s2_c       = {VELA_RENAME_W{1'b0}};
      assign lane_aff_br_delta_c    = '0;
      assign lane_aff_imm_ovrd_c    = {VELA_RENAME_W{1'b0}};
      assign lane_aff_imm_val_c     = '0;
      assign lane_aff_force_addi_c  = {VELA_RENAME_W{1'b0}};
      assign cnt_aff_elim_q         = 32'd0;
      assign cnt_aff_sync_q         = 32'd0;
    end
  endgenerate

  always_comb begin
    logic [VELA_BR_CHKPT_NUM-1:0] avail_chkpt;
    logic [2:0] rd_off, ld_off, st_off, v_off;
    logic [1:0] rr_cur;

    logic [3:0][VELA_IQ_W:0] rem_free;
    logic [VELA_IQ_W:0]      rem_mem0_free, rem_mem1_free;
    logic [VELA_ARCH_REGS-1:0][VELA_PRF_W-1:0] cur_int_rat;
    logic [VELA_BR_MASK_W-1:0] sync_bmask;
    logic [2:0] eff_valid_cnt, eff_rd_cnt, eff_fp_rd_cnt, eff_ld_cnt, eff_st_cnt, eff_br_cnt, eff_ham_cnt;
    logic [2:0] eff_mem_cnt, eff_mem1_cnt, eff_fp_cnt, eff_vec_cnt;
    logic [2:0] sync_int0_cnt, sync_int1_cnt, sync_int2_cnt, sync_int3_cnt;
    logic [2:0] cur_ham_pid;

    fl_free_cnt    = fl_tail_q - fl_head_q;
    fp_fl_free_cnt = fp_fl_tail_q - fp_fl_head_q;
    ham_free_cnt   = ham_pid_tail_q - ham_pid_head_q;

    // Account for checkpoints freed this cycle by resolved non-mispred branch(es)
    avail_chkpt = ~chkpt_busy_q;
    if (br_redir_i.valid && !br_redir_i.mispred) begin
      avail_chkpt = avail_chkpt | br_redir_i.clear_mask;
    end
    chkpt_free_cnt = {(VELA_BR_ID_W+1){1'b0}};
    for (int k = 0; k < VELA_BR_CHKPT_NUM; k++) begin
      chkpt_free_cnt = chkpt_free_cnt + {{VELA_BR_ID_W{1'b0}}, avail_chkpt[k]};
    end

    sync_uop_c    = '0;
    sync_any_alu_c= {VELA_RENAME_W{1'b0}};
    sync_iq_sel_c = '0;
    sync_int0_cnt = 3'd0;
    sync_int1_cnt = 3'd0;
    sync_int2_cnt = 3'd0;
    sync_int3_cnt = 3'd0;

    valid_cnt     = 3'd0;
    rd_cnt        = 3'd0;
    fp_rd_cnt     = 3'd0;
    ld_cnt        = 3'd0;
    st_cnt        = 3'd0;
    br_cnt        = 3'd0;
    ham_cnt       = 3'd0;
    cur_ham_pid   = 3'd0;
    int0_cnt      = 3'd0;
    int1_cnt      = 3'd0;
    int2_cnt      = 3'd0;
    int3_cnt      = 3'd0;
    mem_cnt       = 3'd0;
    mem1_cnt      = 3'd0;
    fp_cnt        = 3'd0;
    vec_cnt       = 3'd0;
    rr_cur        = alu_rr_q;
    rem_free[0]   = iq_int0_free_i;
    rem_free[1]   = iq_int1_free_i;
    rem_free[2]   = iq_int2_free_i;
    rem_free[3]   = iq_int3_free_i;
    rem_mem0_free = iq_mem_free_i;
    rem_mem1_free = iq_mem1_free_i;
    cur_int_rat   = spec_rat_q;

    // Pass 1: Allocate non-IQ resources + reserve fixed-port IQ slots
    for (int i = 0; i < VELA_RENAME_W; i++) begin
      logic                is_zi;
      logic                is_me;
      logic                is_me_eff;
      logic [VELA_PRF_W-1:0] ps1_cur;
      lane_iq_sel[i]      = dec_uop_i[i].iq_sel;
      lane_alloc_pd[i]    = {VELA_PRF_W{1'b0}};
      lane_chkpt_id[i]    = {VELA_BR_ID_W{1'b0}};
      lane_alloc_chkpt[i] = 1'b0;
      lane_ham_pid[i]     = 3'd0;
      is_zi = CFG_ZERO_IDIOM && dec_uop_i[i].valid && !dec_uop_i[i].exc_valid &&
              (dec_uop_i[i].fused_type == FUSE_NONE) && (dec_uop_i[i].ham_op == HAM_NONE) &&
              dec_uop_i[i].rd_en && (dec_uop_i[i].rd != 5'd0) && (dec_uop_i[i].fu_cat == FU_ALU) &&
              ( ((dec_uop_i[i].sub_op == ALU_ADD) && dec_uop_i[i].use_imm &&
                 (dec_uop_i[i].rs1 == 5'd0) && (dec_uop_i[i].imm == 32'd0)) ||
                ((dec_uop_i[i].sub_op == ALU_AND) && dec_uop_i[i].use_imm &&
                 (dec_uop_i[i].imm == 32'd0)) ||
                (((dec_uop_i[i].sub_op == ALU_SUB) || (dec_uop_i[i].sub_op == ALU_XOR)) &&
                 !dec_uop_i[i].use_imm && (dec_uop_i[i].rs1 == dec_uop_i[i].rs2)) );

      ps1_cur = cur_int_rat[dec_uop_i[i].rs1];
      is_me   = CFG_MOVE_ELIM && dec_uop_i[i].valid && !dec_uop_i[i].exc_valid && !is_zi &&
                (dec_uop_i[i].fused_type == FUSE_NONE) && (dec_uop_i[i].ham_op == HAM_NONE) &&
                dec_uop_i[i].rd_en && (dec_uop_i[i].rd_dom == REG_DOM_INT) &&
                (dec_uop_i[i].rd != 5'd0) && (dec_uop_i[i].fu_cat == FU_ALU) && !dec_uop_i[i].is_word32 &&
                (dec_uop_i[i].rs1 != 5'd0) && (dec_uop_i[i].rs1 != dec_uop_i[i].rd) &&
                (ps1_cur != {VELA_PRF_W{1'b0}}) &&
                (((dec_uop_i[i].sub_op == ALU_ADD) || (dec_uop_i[i].sub_op == ALU_OR) ||
                  (dec_uop_i[i].sub_op == ALU_XOR)) &&
                 ((dec_uop_i[i].use_imm && (dec_uop_i[i].imm == 32'd0)) ||
                  (!dec_uop_i[i].use_imm && (dec_uop_i[i].rs2 == 5'd0))));

      is_me_eff = (is_me && !lane_aff_force_addi_c[i]) ||
                  lane_aff_elim_c[i] || lane_aff_zero_cancel_c[i];

      lane_zero_idiom[i] = is_zi;
      lane_move_elim[i]  = is_me_eff;

      if (dec_uop_i[i].valid) begin
        valid_cnt = valid_cnt + 3'd1;
        if (dec_uop_i[i].rd_en && !dec_uop_i[i].exc_valid) begin
          if (is_zi) begin
            lane_alloc_pd[i]             = {VELA_PRF_W{1'b0}};
            cur_int_rat[dec_uop_i[i].rd] = {VELA_PRF_W{1'b0}};
          end else if (is_me_eff) begin
            lane_alloc_pd[i]             = ps1_cur;
            cur_int_rat[dec_uop_i[i].rd] = ps1_cur;
          end else if ((dec_uop_i[i].rd_dom == REG_DOM_INT) && (dec_uop_i[i].rd != 5'd0)) begin
            logic [VELA_PRF_W-1:0] pop_idx;
            pop_idx                      = fl_head_q[VELA_PRF_W-1:0] + {{(VELA_PRF_W-3){1'b0}}, rd_cnt};
            lane_alloc_pd[i]             = fl_mem_q[pop_idx];
            cur_int_rat[dec_uop_i[i].rd] = fl_mem_q[pop_idx];
            rd_cnt                       = rd_cnt + 3'd1;
          end else if (VELA_ENABLE_FPU && (dec_uop_i[i].rd_dom == REG_DOM_FP)) begin
            logic [VELA_FPRF_W-1:0] fp_pop_idx;
            fp_pop_idx       = fp_fl_head_q[VELA_FPRF_W-1:0] + {{(VELA_FPRF_W-3){1'b0}}, fp_rd_cnt};
            lane_alloc_pd[i] = fp_fl_mem_q[fp_pop_idx];
            fp_rd_cnt        = fp_rd_cnt + 3'd1;
          end
        end
        if (dec_uop_i[i].is_load && !dec_uop_i[i].exc_valid) begin
          ld_cnt = ld_cnt + 3'd1;
        end
        if (dec_uop_i[i].is_store && !dec_uop_i[i].exc_valid) begin
          st_cnt = st_cnt + 3'd1;
        end
        if (dec_uop_i[i].is_branch && !dec_uop_i[i].exc_valid) begin
          br_cnt              = br_cnt + 3'd1;
          lane_alloc_chkpt[i] = 1'b1;
          // Pick lowest available checkpoint slot
          for (int k = VELA_BR_CHKPT_NUM - 1; k >= 0; k--) begin
            if (avail_chkpt[k]) begin
              lane_chkpt_id[i] = k[VELA_BR_ID_W-1:0];
            end
          end
          avail_chkpt[lane_chkpt_id[i]] = 1'b0;
        end
        if (CFG_OP_HAMMOCK_PRED && !dec_uop_i[i].exc_valid) begin
          if (dec_uop_i[i].ham_op == HAM_CMP_PRED) begin
            cur_ham_pid     = ham_pid_head_q[2:0] + ham_cnt;
            lane_ham_pid[i] = cur_ham_pid;
            ham_cnt         = ham_cnt + 3'd1;
          end else if (dec_uop_i[i].ham_op == HAM_SELECT) begin
            lane_ham_pid[i] = cur_ham_pid;
          end
        end

        if (!dec_uop_i[i].exc_valid && !dec_uop_i[i].any_alu && !is_zi && !is_me_eff &&
            !(CFG_DUAL_BRU && (dec_uop_i[i].fu_cat == FU_BRU) &&
              (dec_uop_i[i].fused_type != FUSE_ADDI_BR) && !lane_aff_br_en_c[i] &&
              (dec_uop_i[i].ham_op == HAM_NONE) && (dec_uop_i[i].dfg_op != DFG_ALU_BR)) &&
            !(CFG_DUAL_LSU && !CFG_UNIFIED_MEM_IQ && (dec_uop_i[i].iq_sel == IQ_SEL_MEM) &&
              dec_uop_i[i].is_load && !dec_uop_i[i].is_serial)) begin
          case (dec_uop_i[i].iq_sel)
            IQ_SEL_INT0: begin
              int0_cnt = int0_cnt + 3'd1;
              if (rem_free[0] != {(VELA_IQ_W+1){1'b0}}) rem_free[0] = rem_free[0] - {{VELA_IQ_W{1'b0}}, 1'b1};
            end
            IQ_SEL_INT1: begin
              int1_cnt = int1_cnt + 3'd1;
              if (rem_free[1] != {(VELA_IQ_W+1){1'b0}}) rem_free[1] = rem_free[1] - {{VELA_IQ_W{1'b0}}, 1'b1};
            end
            IQ_SEL_INT2: begin
              int2_cnt = int2_cnt + 3'd1;
              if (rem_free[2] != {(VELA_IQ_W+1){1'b0}}) rem_free[2] = rem_free[2] - {{VELA_IQ_W{1'b0}}, 1'b1};
            end
            IQ_SEL_MEM: begin
              mem_cnt  = mem_cnt + 3'd1;
              if (rem_mem0_free != {(VELA_IQ_W+1){1'b0}}) rem_mem0_free = rem_mem0_free - {{VELA_IQ_W{1'b0}}, 1'b1};
            end
            IQ_SEL_FP: begin
              fp_cnt   = fp_cnt + 3'd1;
            end
            IQ_SEL_VEC: begin
              vec_cnt  = vec_cnt + 3'd1;
            end
            default: begin
              int2_cnt = int2_cnt + 3'd1;
              if (rem_free[2] != {(VELA_IQ_W+1){1'b0}}) rem_free[2] = rem_free[2] - {{VELA_IQ_W{1'b0}}, 1'b1};
            end
          endcase
        end
      end
    end

    // Pass 1c: Dynamic Dual-LSU Load Balancing across IQ_MEM (AGU0) and IQ_MEM1 (AGU1 Load-Only)
    // Prefer IQ_MEM1 on ties so Stores/AMOs on AGU0 never head-of-line block independent Loads!
    if (CFG_DUAL_LSU && !CFG_UNIFIED_MEM_IQ) begin
      for (int i = 0; i < VELA_RENAME_W; i++) begin
        if (dec_uop_i[i].valid && !dec_uop_i[i].exc_valid &&
            (dec_uop_i[i].iq_sel == IQ_SEL_MEM) && dec_uop_i[i].is_load && !dec_uop_i[i].is_serial) begin
          if (rem_mem1_free >= rem_mem0_free) begin
            lane_iq_sel[i] = IQ_SEL_MEM1;
            mem1_cnt       = mem1_cnt + 3'd1;
            if (rem_mem1_free != {(VELA_IQ_W+1){1'b0}}) rem_mem1_free = rem_mem1_free - {{VELA_IQ_W{1'b0}}, 1'b1};
          end else begin
            lane_iq_sel[i] = IQ_SEL_MEM;
            mem_cnt        = mem_cnt + 3'd1;
            if (rem_mem0_free != {(VELA_IQ_W+1){1'b0}}) rem_mem0_free = rem_mem0_free - {{VELA_IQ_W{1'b0}}, 1'b1};
          end
        end
      end
    end

    // Pass 1b: Dynamic Dual-BRU balancing across INT0/INT1 (less-occupied wins; fused/affine BR stays on INT0)
    if (CFG_DUAL_BRU) begin
      for (int i = 0; i < VELA_RENAME_W; i++) begin
        if (dec_uop_i[i].valid && !dec_uop_i[i].exc_valid && !dec_uop_i[i].any_alu &&
            !lane_zero_idiom[i] && !lane_move_elim[i] && (dec_uop_i[i].fu_cat == FU_BRU) &&
            (dec_uop_i[i].fused_type != FUSE_ADDI_BR) && !lane_aff_br_en_c[i] &&
            (dec_uop_i[i].ham_op == HAM_NONE) && (dec_uop_i[i].dfg_op != DFG_ALU_BR)) begin
          if (rem_free[1] > rem_free[0]) begin
            lane_iq_sel[i] = IQ_SEL_INT1;
            int1_cnt       = int1_cnt + 3'd1;
            if (rem_free[1] != {(VELA_IQ_W+1){1'b0}}) rem_free[1] = rem_free[1] - {{VELA_IQ_W{1'b0}}, 1'b1};
          end else begin
            lane_iq_sel[i] = IQ_SEL_INT0;
            int0_cnt       = int0_cnt + 3'd1;
            if (rem_free[0] != {(VELA_IQ_W+1){1'b0}}) rem_free[0] = rem_free[0] - {{VELA_IQ_W{1'b0}}, 1'b1};
          end
        end
      end
    end

    // Criticality tagging: M9 1-hop low_conf branch vs M10 CFG_DFG_CRIT_V2 dual-source multi-hop slicing
    crit_prf_live = crit_prf_q;
    for (int c = 0; c < VELA_CDB_W; c++) begin
      if (cdb_wb_i[c].valid && cdb_wb_i[c].rd_en && (cdb_wb_i[c].rd_dom == REG_DOM_INT)) begin
        crit_prf_live[cdb_wb_i[c].pd] = 1'b0;
      end
    end

    for (int i = 0; i < VELA_RENAME_W; i++) begin
      lane_is_crit[i] = 1'b0;
      if (CFG_CONF_PRIO && dec_uop_i[i].valid && !dec_uop_i[i].exc_valid) begin
        if (dec_uop_i[i].is_branch && dec_uop_i[i].pred_low_conf) begin
          lane_is_crit[i] = 1'b1;
        end
        if (CFG_DFG_CRIT_V2) begin
          logic [5:0]          sig_i;
          logic [VELA_PRF_W-1:0] ps1_prev, ps2_prev;
          sig_i    = calc_crit_sig(dec_uop_i[i].raw_inst, dec_uop_i[i].ftq_offset);
          ps1_prev = spec_rat_q[dec_uop_i[i].rs1];
          ps2_prev = spec_rat_q[dec_uop_i[i].rs2];
          if (crit_tbl_q[sig_i][1]) begin
            lane_is_crit[i] = 1'b1;
          end
          if (dec_uop_i[i].rs1_en && (dec_uop_i[i].rs1_dom == REG_DOM_INT) &&
              (dec_uop_i[i].rs1 != 5'd0) && crit_prf_live[ps1_prev]) begin
            lane_is_crit[i] = 1'b1;
          end
          if (dec_uop_i[i].rs2_en && (dec_uop_i[i].rs2_dom == REG_DOM_INT) &&
              (dec_uop_i[i].rs2 != 5'd0) && crit_prf_live[ps2_prev]) begin
            lane_is_crit[i] = 1'b1;
          end
        end
      end
    end

    // Backward intra-bundle slice propagation (3-hop when CFG_DFG_CRIT_V2=1, 1-hop when 0)
    for (int i = VELA_RENAME_W - 1; i >= 0; i--) begin
      if (CFG_CONF_PRIO && dec_uop_i[i].valid && !dec_uop_i[i].exc_valid &&
          dec_uop_i[i].rd_en && (dec_uop_i[i].rd_dom == REG_DOM_INT) &&
          (dec_uop_i[i].rd != 5'd0) && !lane_zero_idiom[i]) begin
        logic overwritten;
        overwritten = 1'b0;
        for (int j = 0; j < VELA_RENAME_W; j++) begin
          if ((j > i) && dec_uop_i[j].valid && !dec_uop_i[j].exc_valid) begin
            logic j_crit_sink;
            j_crit_sink = CFG_DFG_CRIT_V2
                          ? lane_is_crit[j]
                          : (dec_uop_i[j].is_branch && dec_uop_i[j].pred_low_conf);
            if (!overwritten && j_crit_sink &&
                ((dec_uop_i[j].rs1_en && (dec_uop_i[j].rs1_dom == REG_DOM_INT) && (dec_uop_i[j].rs1 == dec_uop_i[i].rd)) ||
                 (dec_uop_i[j].rs2_en && (dec_uop_i[j].rs2_dom == REG_DOM_INT) && (dec_uop_i[j].rs2 == dec_uop_i[i].rd)))) begin
              lane_is_crit[i] = 1'b1;
            end
            if (dec_uop_i[j].rd_en && (dec_uop_i[j].rd_dom == REG_DOM_INT) && (dec_uop_i[j].rd == dec_uop_i[i].rd)) begin
              overwritten = 1'b1;
            end
          end
        end
      end
    end

    // Pass 2: Dynamic IQ selection for generic ALU ops (Least-Occupied vs Blind RR)
    for (int i = 0; i < VELA_RENAME_W; i++) begin
      if (dec_uop_i[i].valid && !dec_uop_i[i].exc_valid && dec_uop_i[i].any_alu &&
          !lane_zero_idiom[i] && !lane_move_elim[i]) begin
        logic [1:0] pick;
        if (CFG_RN_LEAST_OCC) begin
          logic [VELA_IQ_W:0] best_free;
          pick      = rr_cur;
          best_free = rem_free[rr_cur];
          for (int k = 1; k < 4; k++) begin
            logic [1:0] cand;
            cand = rr_cur + k[1:0];
            if (rem_free[cand] > best_free) begin
              best_free = rem_free[cand];
              pick      = cand;
            end
          end
          if (rem_free[pick] != {(VELA_IQ_W+1){1'b0}}) begin
            rem_free[pick] = rem_free[pick] - {{VELA_IQ_W{1'b0}}, 1'b1};
          end
        end else begin
          pick = rr_cur;
        end
        case (pick)
          2'd0: begin lane_iq_sel[i] = IQ_SEL_INT0; int0_cnt = int0_cnt + 3'd1; end
          2'd1: begin lane_iq_sel[i] = IQ_SEL_INT1; int1_cnt = int1_cnt + 3'd1; end
          2'd2: begin lane_iq_sel[i] = IQ_SEL_INT2; int2_cnt = int2_cnt + 3'd1; end
          2'd3: begin lane_iq_sel[i] = IQ_SEL_INT3; int3_cnt = int3_cnt + 3'd1; end
        endcase
        rr_cur = pick + 2'd1;
      end
    end

    // SYNC_INJECT coupled-mode IQ steering (only active when CFG_AFFINE_RENAME && aff_sync_mode_c)
    if (CFG_AFFINE_RENAME && aff_sync_mode_c) begin
      logic [3:0][VELA_IQ_W:0] sync_rem;
      logic [1:0]            sync_rr;
      logic [2:0]            sk;
      sync_rem[0] = iq_int0_free_i;
      sync_rem[1] = iq_int1_free_i;
      sync_rem[2] = iq_int2_free_i;
      sync_rem[3] = iq_int3_free_i;
      sync_rr     = alu_rr_q;
      sk          = 3'd0;
      for (int s = 0; s < AFF_N; s++) begin
        if (aff_sync_mask_c[s]) begin
          logic [1:0] spick;
          if (CFG_RN_LEAST_OCC) begin
            logic [VELA_IQ_W:0] sbest;
            spick = sync_rr;
            sbest = sync_rem[sync_rr];
            for (int k = 1; k < 4; k++) begin
              logic [1:0] scand;
              scand = sync_rr + k[1:0];
              if (sync_rem[scand] > sbest) begin
                sbest = sync_rem[scand];
                spick = scand;
              end
            end
            if (sync_rem[spick] != {(VELA_IQ_W+1){1'b0}}) begin
              sync_rem[spick] = sync_rem[spick] - {{VELA_IQ_W{1'b0}}, 1'b1};
            end
          end else begin
            spick = sync_rr;
          end
          case (spick)
            2'd0: begin sync_iq_sel_c[sk[1:0]] = IQ_SEL_INT0; sync_int0_cnt = sync_int0_cnt + 3'd1; end
            2'd1: begin sync_iq_sel_c[sk[1:0]] = IQ_SEL_INT1; sync_int1_cnt = sync_int1_cnt + 3'd1; end
            2'd2: begin sync_iq_sel_c[sk[1:0]] = IQ_SEL_INT2; sync_int2_cnt = sync_int2_cnt + 3'd1; end
            2'd3: begin sync_iq_sel_c[sk[1:0]] = IQ_SEL_INT3; sync_int3_cnt = sync_int3_cnt + 3'd1; end
          endcase
          sync_rr = spick + 2'd1;
          sk      = sk + 3'd1;
        end
      end
    end

    eff_valid_cnt = aff_sync_mode_c ? aff_sync_cnt_c : valid_cnt;
    eff_rd_cnt    = aff_sync_mode_c ? aff_sync_cnt_c : rd_cnt;
    eff_fp_rd_cnt = aff_sync_mode_c ? 3'd0           : fp_rd_cnt;
    eff_ld_cnt    = aff_sync_mode_c ? 3'd0           : ld_cnt;
    eff_st_cnt    = aff_sync_mode_c ? 3'd0           : st_cnt;
    eff_br_cnt    = aff_sync_mode_c ? 3'd0           : br_cnt;
    eff_ham_cnt   = aff_sync_mode_c ? 3'd0           : ham_cnt;
    eff_int0_cnt  = aff_sync_mode_c ? sync_int0_cnt  : int0_cnt;
    eff_int1_cnt  = aff_sync_mode_c ? sync_int1_cnt  : int1_cnt;
    eff_int2_cnt  = aff_sync_mode_c ? sync_int2_cnt  : int2_cnt;
    eff_int3_cnt  = aff_sync_mode_c ? sync_int3_cnt  : int3_cnt;
    eff_mem_cnt   = aff_sync_mode_c ? 3'd0           : mem_cnt;
    eff_mem1_cnt  = aff_sync_mode_c ? 3'd0           : mem1_cnt;
    eff_fp_cnt    = aff_sync_mode_c ? 3'd0           : fp_cnt;
    eff_vec_cnt   = aff_sync_mode_c ? 3'd0           : vec_cnt;

    can_dispatch = !flush_i && !(br_redir_i.valid && br_redir_i.mispred) &&
                   (eff_valid_cnt != 3'd0) &&
                   (rob_free_i     >= {{(VELA_ROB_W-2){1'b0}}, eff_valid_cnt}) &&
                   (fl_free_cnt    >= {{(VELA_PRF_W-2){1'b0}}, eff_rd_cnt}) &&
                   (!VELA_ENABLE_FPU || (fp_fl_free_cnt >= {{(VELA_FPRF_W-2){1'b0}}, eff_fp_rd_cnt})) &&
                   (lq_free_i      >= {{(VELA_LQ_W-2){1'b0}},  eff_ld_cnt}) &&
                   (sq_free_i      >= {{(VELA_SQ_W-2){1'b0}},  eff_st_cnt}) &&
                   (chkpt_free_cnt >= {{(VELA_BR_ID_W-2){1'b0}}, eff_br_cnt}) &&
                   (!CFG_OP_HAMMOCK_PRED || (ham_free_cnt >= {1'b0, eff_ham_cnt})) &&
                   (iq_int0_free_i >= {{(VELA_IQ_W-2){1'b0}},  eff_int0_cnt}) &&
                   (iq_int1_free_i >= {{(VELA_IQ_W-2){1'b0}},  eff_int1_cnt}) &&
                   (iq_int2_free_i >= {{(VELA_IQ_W-2){1'b0}},  eff_int2_cnt}) &&
                   (iq_int3_free_i >= {{(VELA_IQ_W-2){1'b0}},  eff_int3_cnt}) &&
                   (iq_mem_free_i  >= {{(VELA_IQ_W-2){1'b0}},  eff_mem_cnt}) &&
                   (!(CFG_DUAL_LSU && !CFG_UNIFIED_MEM_IQ) || (iq_mem1_free_i >= {{(VELA_IQ_W-2){1'b0}}, eff_mem1_cnt})) &&
                   (!VELA_ENABLE_FPU || (iq_fp_free_i >= {{(VELA_IQ_W-2){1'b0}}, eff_fp_cnt})) &&
                   (!VELA_ENABLE_RVV || (iq_vec_free_i >= {{(VELA_IQ_W-2){1'b0}}, eff_vec_cnt}));

    // Decoupled Stage RN acceptance: checks ONLY local FreeList + Checkpoint + DQ space!
    // For CFG_DQ_DEPTH >= 2, dq_has_space_c is 100% registered (zero combinational loop from Stage DP).
    dq_has_space_c = (CFG_DQ_DEPTH <= 1)
                     ? ((dq_cnt_q == {(DQ_PTR_W+1){1'b0}}) || dp_pop_w)
                     : (dq_cnt_q < DQ_MAX[DQ_PTR_W:0]);

    rn1_has_space_c = (CFG_RN_DP_DECOUPLE && CFG_RN_DFG_PIPE)
                      ? (!rn1_valid_q || dq_has_space_c)
                      : dq_has_space_c;

    rn_fl_chk_stall_c = (fl_free_cnt    < {{(VELA_PRF_W-2){1'b0}}, eff_rd_cnt}) ||
                        (VELA_ENABLE_FPU && (fp_fl_free_cnt < {{(VELA_FPRF_W-2){1'b0}}, eff_fp_rd_cnt})) ||
                        (chkpt_free_cnt < {{(VELA_BR_ID_W-2){1'b0}}, eff_br_cnt}) ||
                        (CFG_OP_HAMMOCK_PRED && (ham_free_cnt < {1'b0, eff_ham_cnt}));

    rn_can_enq = !flush_i && !(br_redir_i.valid && br_redir_i.mispred) &&
                 (eff_valid_cnt != 3'd0) && rn1_has_space_c && !rn_fl_chk_stall_c;

    rn_fire_c = CFG_RN_DP_DECOUPLE ? rn_can_enq : can_dispatch;

    rn2_fire_c = (CFG_RN_DP_DECOUPLE && CFG_RN_DFG_PIPE)
                 ? (!flush_i && !(br_redir_i.valid && br_redir_i.mispred) && rn1_valid_q && dq_has_space_c)
                 : rn_fire_c;

    dq_enq_fire_c = (CFG_RN_DP_DECOUPLE && CFG_RN_DFG_PIPE) ? rn2_fire_c : rn_can_enq;

    coupled_stall_c[5] = (eff_valid_cnt == 3'd0);
    coupled_stall_c[0] = (rob_free_i     < {{(VELA_ROB_W-2){1'b0}}, eff_valid_cnt});
    coupled_stall_c[1] = rn_fl_chk_stall_c;
    coupled_stall_c[2] = (iq_int0_free_i < {{(VELA_IQ_W-2){1'b0}},  eff_int0_cnt}) ||
                         (iq_int1_free_i < {{(VELA_IQ_W-2){1'b0}},  eff_int1_cnt}) ||
                         (iq_int2_free_i < {{(VELA_IQ_W-2){1'b0}},  eff_int2_cnt}) ||
                         (iq_int3_free_i < {{(VELA_IQ_W-2){1'b0}},  eff_int3_cnt}) ||
                         (VELA_ENABLE_FPU && (iq_fp_free_i < {{(VELA_IQ_W-2){1'b0}}, eff_fp_cnt})) ||
                         (VELA_ENABLE_RVV && (iq_vec_free_i < {{(VELA_IQ_W-2){1'b0}}, eff_vec_cnt}));
    coupled_stall_c[3] = (iq_mem_free_i  < {{(VELA_IQ_W-2){1'b0}},  eff_mem_cnt}) ||
                         (CFG_DUAL_LSU && !CFG_UNIFIED_MEM_IQ && (iq_mem1_free_i < {{(VELA_IQ_W-2){1'b0}}, eff_mem1_cnt}));
    coupled_stall_c[4] = (lq_free_i      < {{(VELA_LQ_W-2){1'b0}},  eff_ld_cnt}) ||
                         (sq_free_i      < {{(VELA_SQ_W-2){1'b0}},  eff_st_cnt});

    // Build SYNC_INJECT uops (when CFG_AFFINE_RENAME && aff_sync_mode_c)
    sync_bmask = br_active_mask_q;
    if (br_redir_i.valid && !br_redir_i.mispred) begin
      sync_bmask = sync_bmask & ~br_redir_i.clear_mask;
    end
    if (CFG_AFFINE_RENAME && aff_sync_mode_c) begin
      logic [2:0] sk;
      sk = 3'd0;
      for (int s = 0; s < AFF_N; s++) begin
        if (aff_sync_mask_c[s]) begin
          rn_uop_t             su;
          logic [4:0]          s_areg;
          logic [11:0]         s_delta;
          logic [VELA_PRF_W-1:0] s_base_pd, s_new_pd, s_pop_idx;
          s_areg    = spec_aff_q[s].areg;
          s_delta   = spec_aff_q[s].delta;
          s_base_pd = spec_rat_q[s_areg];
          s_pop_idx = fl_head_q[VELA_PRF_W-1:0] + {{(VELA_PRF_W-3){1'b0}}, sk};
          s_new_pd  = fl_mem_q[s_pop_idx];

          su                  = '0;
          su.valid            = rn_fire_c;
          su.iq_sel           = CFG_RN_DP_DECOUPLE ? IQ_SEL_INT0 : sync_iq_sel_c[sk[1:0]];
          su.fu_cat           = FU_ALU;
          su.sub_op           = ALU_ADD;
          su.amo_op           = 4'd0;
          su.rs1_en           = 1'b1;
          su.rs1_dom          = REG_DOM_INT;
          su.ps1              = s_base_pd;
          su.rs1_rdy          = CFG_RN_DP_DECOUPLE ? 1'b0 : prf_rdy_live[s_base_pd];
          su.rs2_rdy          = 1'b1;
          su.rs3_rdy          = 1'b1;
          su.rd_en            = 1'b1;
          su.rd_dom           = REG_DOM_INT;
          su.arch_rd          = s_areg;
          su.pd               = s_new_pd;
          su.old_pd           = s_base_pd;
          su.use_imm          = 1'b1;
          su.imm              = {{20{s_delta[11]}}, s_delta};
          su.rob_idx          = CFG_RN_DP_DECOUPLE ? {VELA_ROB_W{1'b0}} : add_rob(rob_tail_i, sk);
          su.br_dep_mask      = sync_bmask;
          su.ftq_idx          = dec_uop_i[0].ftq_idx;
          su.is_internal_sync = 1'b1;
          su.fused_type       = FUSE_NONE;
          su.ham_op           = HAM_NONE;

          sync_uop_c[sk[1:0]]     = su;
          sync_any_alu_c[sk[1:0]] = 1'b1;
          sk                      = sk + 3'd1;
        end
      end
    end

    // Build renamed micro-ops with O(W^2) intra-group RAW & WAW forwarding
    v_off  = 3'd0;
    rd_off = 3'd0;
    ld_off = 3'd0;
    st_off = 3'd0;

    begin
      logic [VELA_BR_MASK_W-1:0] cur_bmask;
      logic [VELA_RENAME_W-1:0]  lane_r1_rdy_loc;
      cur_bmask       = br_active_mask_q;
      lane_r1_rdy_loc = {VELA_RENAME_W{1'b0}};
      if (br_redir_i.valid && !br_redir_i.mispred) begin
        cur_bmask = cur_bmask & ~br_redir_i.clear_mask;
      end

      for (int i = 0; i < VELA_RENAME_W; i++) begin
        rn_uop_t r;
        logic [VELA_PRF_W-1:0] ps1_v, ps2_v, ps3_v, old_pd_v;
        logic                r1_rdy, r2_rdy, r3_rdy;
        logic                rd_wr_ok;

        r = '0;
        rn_stage_any_alu_c[i] = dec_uop_i[i].any_alu;
        if (dec_uop_i[i].valid) begin
          // Dual-Domain Base RAT lookup (Int vs FP)
          if (VELA_ENABLE_FPU && (dec_uop_i[i].rs1_dom == REG_DOM_FP)) begin
            ps1_v  = fp_spec_rat_q[dec_uop_i[i].rs1];
            r1_rdy = CFG_RN_DP_DECOUPLE ? 1'b0 : (!dec_uop_i[i].rs1_en || fp_prf_rdy_live[ps1_v[FP_IDX_W-1:0]]);
          end else begin
            ps1_v  = spec_rat_q[dec_uop_i[i].rs1];
            r1_rdy = CFG_RN_DP_DECOUPLE ? 1'b0 : (!dec_uop_i[i].rs1_en || (dec_uop_i[i].rs1 == 5'd0) || prf_rdy_live[ps1_v]);
          end

          if (VELA_ENABLE_FPU && (dec_uop_i[i].rs2_dom == REG_DOM_FP)) begin
            ps2_v  = fp_spec_rat_q[dec_uop_i[i].rs2];
            r2_rdy = CFG_RN_DP_DECOUPLE ? 1'b0 : (!dec_uop_i[i].rs2_en || fp_prf_rdy_live[ps2_v[FP_IDX_W-1:0]]);
          end else begin
            ps2_v  = spec_rat_q[dec_uop_i[i].rs2];
            r2_rdy = CFG_RN_DP_DECOUPLE ? 1'b0 : (!dec_uop_i[i].rs2_en || (dec_uop_i[i].rs2 == 5'd0) || prf_rdy_live[ps2_v]);
          end

          if (VELA_ENABLE_FPU && dec_uop_i[i].rs3_en && (dec_uop_i[i].rs3_dom == REG_DOM_FP)) begin
            ps3_v  = fp_spec_rat_q[dec_uop_i[i].rs3];
            r3_rdy = CFG_RN_DP_DECOUPLE ? 1'b0 : fp_prf_rdy_live[ps3_v[FP_IDX_W-1:0]];
          end else begin
            ps3_v  = {VELA_PRF_W{1'b0}};
            r3_rdy = 1'b1;
          end

          if (VELA_ENABLE_FPU && (dec_uop_i[i].rd_dom == REG_DOM_FP)) begin
            old_pd_v = fp_spec_rat_q[dec_uop_i[i].rd];
          end else begin
            old_pd_v = spec_rat_q[dec_uop_i[i].rd];
          end

          // O(W^2) Dual-Domain Intra-group RAW & WAW check against younger-most earlier lane j < i
          for (int j = 0; j < i; j++) begin
            logic j_rd_ok;
            logic j_me_rdy;
            j_rd_ok  = dec_uop_i[j].valid && dec_uop_i[j].rd_en && !dec_uop_i[j].exc_valid &&
                       ((dec_uop_i[j].rd_dom == REG_DOM_FP) || (dec_uop_i[j].rd != 5'd0));
            j_me_rdy = lane_move_elim[j] && lane_r1_rdy_loc[j];
            if (j_rd_ok) begin
              if (dec_uop_i[i].rs1_en && (dec_uop_i[i].rs1_dom == dec_uop_i[j].rd_dom) &&
                  (dec_uop_i[i].rs1 == dec_uop_i[j].rd) &&
                  !(dec_uop_i[i].ham_prev_spec && (j == (i - 1)))) begin
                ps1_v  = lane_alloc_pd[j];
                r1_rdy = lane_zero_idiom[j] || j_me_rdy;
              end
              if (dec_uop_i[i].rs2_en && (dec_uop_i[i].rs2_dom == dec_uop_i[j].rd_dom) &&
                  (dec_uop_i[i].rs2 == dec_uop_i[j].rd)) begin
                ps2_v  = lane_alloc_pd[j];
                r2_rdy = lane_zero_idiom[j] || j_me_rdy;
              end
              if (dec_uop_i[i].rs3_en && (dec_uop_i[i].rs3_dom == dec_uop_i[j].rd_dom) &&
                  (dec_uop_i[i].rs3 == dec_uop_i[j].rd)) begin
                ps3_v  = lane_alloc_pd[j];
                r3_rdy = 1'b0;
              end
              if (dec_uop_i[i].rd_en && (dec_uop_i[i].rd_dom == dec_uop_i[j].rd_dom) &&
                  (dec_uop_i[i].rd == dec_uop_i[j].rd)) begin
                old_pd_v = lane_alloc_pd[j];
              end
            end
          end

          rd_wr_ok = dec_uop_i[i].rd_en && !dec_uop_i[i].exc_valid &&
                     ((VELA_ENABLE_FPU && (dec_uop_i[i].rd_dom == REG_DOM_FP)) ||
                      ((dec_uop_i[i].rd_dom == REG_DOM_INT) && (dec_uop_i[i].rd != 5'd0)));

          r.valid       = rn_fire_c;
          r.iq_sel      = CFG_RN_DP_DECOUPLE
                          ? (lane_aff_br_en_c[i] ? IQ_SEL_INT0 : dec_uop_i[i].iq_sel)
                          : lane_iq_sel[i];
          r.fu_cat      = dec_uop_i[i].fu_cat;
          r.sub_op      = lane_aff_force_addi_c[i] ? ALU_ADD : dec_uop_i[i].sub_op;
          r.amo_op      = dec_uop_i[i].amo_op;
          r.is_word32   = dec_uop_i[i].is_word32;
          if (lane_aff_br_en_c[i] && lane_aff_br_s2_c[i]) begin
            // Swap ps1/ps2 so u_alu0 + u_bru0 CSA always applies delta to src1!
            r.rs1_en  = dec_uop_i[i].rs2_en;
            r.rs1_dom = dec_uop_i[i].rs2_dom;
            r.ps1     = ps2_v;
            r.rs1_rdy = r2_rdy;
            r.rs2_en  = dec_uop_i[i].rs1_en;
            r.rs2_dom = dec_uop_i[i].rs1_dom;
            r.ps2     = ps1_v;
            r.rs2_rdy = r1_rdy;
          end else begin
            r.rs1_en  = dec_uop_i[i].rs1_en;
            r.rs1_dom = dec_uop_i[i].rs1_dom;
            r.ps1     = ps1_v;
            r.rs1_rdy = r1_rdy;
            r.rs2_en  = lane_aff_force_addi_c[i] ? 1'b0 : dec_uop_i[i].rs2_en;
            r.rs2_dom = lane_aff_force_addi_c[i] ? REG_DOM_NONE : dec_uop_i[i].rs2_dom;
            r.ps2     = ps2_v;
            r.rs2_rdy = lane_aff_force_addi_c[i] ? 1'b1 : r2_rdy;
          end
          lane_r1_rdy_loc[i] = r1_rdy;
          r.rs3_en      = dec_uop_i[i].rs3_en;
          r.rs3_dom     = dec_uop_i[i].rs3_dom;
          r.ps3         = ps3_v;
          r.rs3_rdy     = r3_rdy;
          r.rd_en       = rd_wr_ok;
          r.rd_dom      = rd_wr_ok ? dec_uop_i[i].rd_dom : REG_DOM_NONE;
          r.arch_rd     = dec_uop_i[i].rd;
          r.pd          = r.rd_en ? lane_alloc_pd[i] : {VELA_PRF_W{1'b0}};
          r.old_pd      = r.rd_en ? old_pd_v : {VELA_PRF_W{1'b0}};
          r.use_imm     = lane_aff_force_addi_c[i] ? 1'b1 : dec_uop_i[i].use_imm;
          r.imm         = lane_aff_imm_ovrd_c[i] ? lane_aff_imm_val_c[i] : dec_uop_i[i].imm;
          r.rob_idx     = CFG_RN_DP_DECOUPLE ? {VELA_ROB_W{1'b0}} : add_rob(rob_tail_i, v_off);
          r.lq_idx      = CFG_RN_DP_DECOUPLE ? {VELA_LQ_W{1'b0}}  : add_lq(lq_tail_i, ld_off);
          r.sq_idx      = CFG_RN_DP_DECOUPLE ? {VELA_SQ_W{1'b0}}  : add_sq(sq_tail_i, st_off);
          r.br_dep_mask = cur_bmask;
          r.alloc_chkpt = lane_alloc_chkpt[i];
          r.chkpt_id    = lane_chkpt_id[i];
          r.is_store    = dec_uop_i[i].is_store && !dec_uop_i[i].exc_valid;
          r.is_load     = dec_uop_i[i].is_load  && !dec_uop_i[i].exc_valid;
          r.is_branch   = dec_uop_i[i].is_branch && !dec_uop_i[i].exc_valid;
          r.is_rvc      = dec_uop_i[i].is_rvc;
          r.is_serial   = dec_uop_i[i].is_serial;
          r.pred_taken    = dec_uop_i[i].pred_taken;
          r.pred_low_conf = dec_uop_i[i].pred_low_conf;
          r.is_crit       = lane_is_crit[i];
          r.ftq_idx     = dec_uop_i[i].ftq_idx;
          r.ftq_offset  = dec_uop_i[i].ftq_offset;
          r.is_ftq_end  = dec_uop_i[i].is_ftq_end;
          r.exc_valid      = dec_uop_i[i].exc_valid;
          r.exc_code       = dec_uop_i[i].exc_code;
          r.exc_hi_half    = dec_uop_i[i].exc_hi_half;
          r.exc_tval2      = dec_uop_i[i].exc_tval2;
          r.is_zero_idiom  = lane_zero_idiom[i];
          r.is_move_elim   = lane_move_elim[i];
          r.is_aff_elim    = lane_aff_elim_c[i];
          r.is_internal_sync = (dec_uop_i[i].ham_op == HAM_SPEC_ALU);
          r.aff_br_en      = lane_aff_br_en_c[i];
          r.ham_op         = dec_uop_i[i].ham_op;
          r.ham_use_imm    = dec_uop_i[i].ham_use_imm;
          r.ham_pid        = lane_ham_pid[i];
          r.ham_pred_rdy   = (dec_uop_i[i].ham_op != HAM_SELECT);
          r.dfg_op         = dec_uop_i[i].dfg_op;
          r.is_dfg_pin     = 1'b0;
          r.fused_type     = dec_uop_i[i].fused_type;
          r.fused_is_rvc   = dec_uop_i[i].fused_is_rvc;
          r.fused_ftq_end2 = dec_uop_i[i].fused_ftq_end2;
          r.fused_hi20     = lane_aff_elim_c[i]
                             ? {8'd0, lane_aff_delta_c[i]}
                             : (lane_aff_br_en_c[i]
                                ? {lane_aff_br_s2_c[i], 7'd0, lane_aff_br_delta_c[i]}
                                : dec_uop_i[i].fused_hi20);
          r.fused_raw_inst = dec_uop_i[i].fused_raw_inst;
          r.raw_inst       = dec_uop_i[i].raw_inst;

          v_off = v_off + 3'd1;
          if (r.rd_en)    rd_off = rd_off + 3'd1;
          if (r.is_load)  ld_off = ld_off + 3'd1;
          if (r.is_store) st_off = st_off + 3'd1;
          if (r.alloc_chkpt) begin
            cur_bmask = cur_bmask | ({{(VELA_BR_MASK_W-1){1'b0}}, 1'b1} << r.chkpt_id);
          end
        end
        coupled_uop_c[i]      = aff_sync_mode_c ? sync_uop_c[i]     : r;
        rn_stage_uop_c[i]     = aff_sync_mode_c ? sync_uop_c[i]     : r;
        rn_stage_any_alu_c[i] = aff_sync_mode_c ? sync_any_alu_c[i] : dec_uop_i[i].any_alu;
        rn_commit_uop_c[i]    = aff_sync_mode_c ? sync_uop_c[i]     : r;
      end
    end
  end

  // --------------------------------------------------------------------------
  // 2a-0. M12 Track 3 (CFG_RN_DFG_PIPE): Optional RN1 | RN2 Pipeline Register
  //       Splits Rename critical path cleanly into:
  //         RN1: 4W Speculative RAT + FreeList + 16-Chkpt + ZeroIdiom/MoveElim
  //         RN2: 32-Entry Incremental DFG-RAT v2 Graph Rewriter + dfg_pin FIFO
  // --------------------------------------------------------------------------
  rn_uop_t [VELA_RENAME_W-1:0]      rn2_in_uop_c;
  logic    [VELA_RENAME_W-1:0]      rn2_in_any_alu_c;
  logic    [VELA_RENAME_W-1:0][4:0] rn2_in_rs1_c, rn2_in_rs2_c;
  logic                           rn2_in_aff_sync_c;

  generate
    if (CFG_RN_DP_DECOUPLE && CFG_RN_DFG_PIPE) begin : gen_rn1_rn2_pipe
      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          rn1_valid_q <= 1'b0;
        end else if (flush_i || (br_redir_i.valid && br_redir_i.mispred)) begin
          rn1_valid_q <= 1'b0;
        end else if (rn1_has_space_c) begin
          rn1_valid_q <= rn_can_enq;
        end
      end

      always_ff @(posedge clk_i) begin
        if (!(flush_i || (br_redir_i.valid && br_redir_i.mispred))) begin
          if (rn1_has_space_c && rn_can_enq) begin
            rn1_uop_q      <= rn_stage_uop_c;
            rn1_any_alu_q  <= rn_stage_any_alu_c;
            rn1_aff_sync_q <= aff_sync_mode_c;
            for (int i = 0; i < VELA_RENAME_W; i++) begin
              rn1_rs1_a_q[i] <= dec_uop_i[i].rs1;
              rn1_rs2_a_q[i] <= dec_uop_i[i].rs2;
            end
          end else if (rn1_valid_q && br_redir_i.valid && !br_redir_i.mispred) begin
            for (int i = 0; i < VELA_RENAME_W; i++) begin
              rn1_uop_q[i].br_dep_mask <= rn1_uop_q[i].br_dep_mask & ~br_redir_i.clear_mask;
            end
          end
        end
      end

      always_comb begin
        rn2_in_uop_c      = rn1_uop_q;
        rn2_in_any_alu_c  = rn1_any_alu_q;
        rn2_in_rs1_c      = rn1_rs1_a_q;
        rn2_in_rs2_c      = rn1_rs2_a_q;
        rn2_in_aff_sync_c = rn1_aff_sync_q;
        if (br_redir_i.valid && !br_redir_i.mispred) begin
          for (int i = 0; i < VELA_RENAME_W; i++) begin
            rn2_in_uop_c[i].br_dep_mask = rn1_uop_q[i].br_dep_mask & ~br_redir_i.clear_mask;
          end
        end
      end
    end else begin : gen_no_rn1_rn2_pipe
      assign rn1_valid_q       = 1'b0;
      assign rn1_uop_q         = '0;
      assign rn1_any_alu_q     = {VELA_RENAME_W{1'b0}};
      assign rn1_rs1_a_q       = '0;
      assign rn1_rs2_a_q       = '0;
      assign rn1_aff_sync_q    = 1'b0;
      assign rn2_in_uop_c      = rn_stage_uop_c;
      assign rn2_in_any_alu_c  = rn_stage_any_alu_c;
      assign rn2_in_aff_sync_c = aff_sync_mode_c;
      always_comb begin
        for (int i = 0; i < VELA_RENAME_W; i++) begin
          rn2_in_rs1_c[i] = dec_uop_i[i].rs1;
          rn2_in_rs2_c[i] = dec_uop_i[i].rs2;
        end
      end
    end
  endgenerate

  // --------------------------------------------------------------------------
  // 2a. M11 Track 4 + M12 Track 1 (CFG_OP_DFG_FUSION / CFG_DFG_V2_SELFCLOB):
  //     32-Entry Speculative DFG-RAT in Stage RN2 (Read-Only FF Lookup + 4-Slot Bypass)
  //     - M11: Non-self-clobbering 5-family 2R1W operator-graph collapse (0 chkpts)
  //     - M12 v2 (CFG_DFG_V2_SELFCLOB):
  //         * Self-clobbering RVC producers via 16-entry circular dfg_pin_pd_q FIFO +
  //           160-bit deferred-free bitmap + commit-time DFG-RAT pin_pd invalidation
  //         * Transitive Semigroup Closure (N->1): ADDI/ADDIW/LUI/XOR/OR/AND/SLL/SRL re-insert
  //         * Zero-New-HW 3-Op SLLI(1..3)+ADD+Load cascade (DFG_SH_ALU/FUSE_DFG_ALU -> SHADD)
  //         * 32-bit *W (ADDIW/ADDW/SUBW) compound ALU3 & ALU->Bcc + (a op1 imm1) op2 imm2
  // --------------------------------------------------------------------------
  rn_uop_t [VELA_RENAME_W-1:0] dfg_rn_uop_c;
  rn_uop_t [VELA_RENAME_W-1:0] dfg_coupled_uop_c;
  logic    [VELA_RENAME_W-1:0] dfg_any_alu_c;

  generate
    if (CFG_OP_DFG_FUSION) begin : gen_dfg_fusion
      localparam logic [2:0] DFG_NODE_NONE    = 3'd0;
      localparam logic [2:0] DFG_NODE_SHIFT   = 3'd1;
      localparam logic [2:0] DFG_NODE_ALU_IMM = 3'd2;
      localparam logic [2:0] DFG_NODE_ALU_RR  = 3'd3;
      localparam logic [2:0] DFG_NODE_SHADD   = 3'd4;
      localparam logic [2:0] DFG_NODE_LUI     = 3'd5;
      localparam logic [2:0] DFG_NODE_CONST32 = 3'd6;

      typedef struct packed {
        logic [2:0]          kind;
        logic [5:0]          sub_op;
        logic [2:0]          op1_code;    // 0=ADD,1=XOR,2=OR,3=AND,4=SUB
        logic                is_w32;      // *W for ALU, .uw for SHADD
        logic [1:0]          sh_kind;     // 0=SLL,1=SRL,2=SRA
        logic [5:0]          shamt;       // 0..63 for SHIFT, 0..3 for SHADD
        logic [31:0]         imm32;       // full 32b signed imm for LUI/CONST32/ALU_IMM
        logic                s1_en;
        logic                s1_track;    // 1 = invalidate entry if s1_arch overwritten
        logic [4:0]          s1_arch;
        logic [VELA_PRF_W-1:0] s1_pd;
        logic                s2_en;
        logic                s2_track;    // 1 = invalidate entry if s2_arch overwritten
        logic [4:0]          s2_arch;
        logic [VELA_PRF_W-1:0] s2_pd;
        logic                is_self_clob;
        logic [VELA_PRF_W-1:0] pin_pd;      // sole self-clobbered old_pd pinned via dfg_pin FIFO
      } dfg_node_t;

      localparam logic [DFG_PIN_W:0] DFG_PIN_PAR_LIM =
          DFG_PIN_N[DFG_PIN_W:0] - VELA_RENAME_W[DFG_PIN_W:0];

      logic [31:0] dfg_v_q, dfg_v_after_comm_c, dfg_v_d;
      dfg_node_t   dfg_tbl_q [0:31];
      dfg_node_t   dfg_tbl_d [0:31];

      always_comb begin
        logic [31:0]            dfg_base_v;
        logic [31:0]            dfg_q_v;
        logic [VELA_RENAME_W-1:0] u_valid_v;
        logic [VELA_RENAME_W-1:0] u_elig_v;
        logic [VELA_RENAME_W-1:0] u_int_wr_v;
        logic [4:0]             u_rd_a       [0:VELA_RENAME_W-1];
        logic [VELA_RENAME_W-1:0] p_cand_v;
        dfg_node_t              p_cand_node  [0:VELA_RENAME_W-1];
        logic [VELA_RENAME_W-1:0] p_cand_s1_rdy;
        logic [VELA_RENAME_W-1:0] p_cand_s2_rdy;
        logic [VELA_RENAME_W-1:0] p_rewrote_v;
        logic [VELA_RENAME_W-1:0] p_reins_v;
        dfg_node_t              p_reins_node [0:VELA_RENAME_W-1];
        logic [VELA_RENAME_W-1:0] b_ins_v;
        logic [4:0]             b_ins_rd     [0:VELA_RENAME_W-1];
        dfg_node_t              b_ins_node   [0:VELA_RENAME_W-1];
        logic                   pin_has_space_all;
        logic [DFG_PIN_W:0]     cur_pin_head;

        dfg_base_v    = dfg_v_q;
        dfg_base_v[0] = 1'b0;

        // Commit-time self-clobbering DFG-RAT invalidation: guarantees every active
        // is_self_clob entry's pin_pd is still strictly alive in PRF!
        if (CFG_DFG_V2_SELFCLOB) begin
          for (int c = 0; c < VELA_COMMIT_W; c++) begin
            if (commit_valid_i[c] && commit_rd_en_i[c] && (commit_rd_dom_i[c] == REG_DOM_INT) &&
                (commit_old_pd_i[c] != {VELA_PRF_W{1'b0}})) begin
              for (int k = 1; k < 32; k++) begin
                if (dfg_base_v[k] && dfg_tbl_q[k].is_self_clob &&
                    (dfg_tbl_q[k].pin_pd == commit_old_pd_i[c])) begin
                  dfg_base_v[k] = 1'b0;
                end
              end
            end
          end
        end
        dfg_v_after_comm_c = dfg_base_v;

        // Pass A (Depth-1 Parallel RN2): Pre-decode primitive DFG producer candidates
        // purely from rn2_in_uop_c[0..W-1] (ZERO dependency on dfg_tbl_q, sum33, or rewrote!).
        pin_has_space_all     = ((dfg_pin_head_q - dfg_pin_comm_q) <= DFG_PIN_PAR_LIM);
        rn2_pin_push_v_c      = {VELA_RENAME_W{1'b0}};
        rn2_pin_push_pd_c     = '0;
        rn2_chkpt_snap_v_c    = {VELA_RENAME_W{1'b0}};
        rn2_chkpt_snap_id_c   = '0;
        rn2_chkpt_snap_head_c = '0;
        p_rewrote_v           = {VELA_RENAME_W{1'b0}};
        p_reins_v             = {VELA_RENAME_W{1'b0}};
        b_ins_v               = {VELA_RENAME_W{1'b0}};
        for (int b = 0; b < VELA_RENAME_W; b++) begin
          /* verilator lint_off UNUSED */
          rn_uop_t    ub;
          /* verilator lint_on UNUSED */
          logic [4:0] brs1_a, brs2_a;
          dfg_node_t  pn;
          logic       pv;

          ub               = rn2_in_uop_c[b];
          brs1_a           = rn2_in_rs1_c[b];
          brs2_a           = rn2_in_rs2_c[b];
          u_valid_v[b]     = (CFG_RN_DP_DECOUPLE && CFG_RN_DFG_PIPE) ? ub.valid : dec_uop_i[b].valid;
          u_elig_v[b]      = u_valid_v[b] && !rn2_in_aff_sync_c && !ub.exc_valid &&
                             !ub.is_zero_idiom && !ub.is_move_elim && !ub.is_serial &&
                             (ub.fused_type == FUSE_NONE) && (ub.ham_op == HAM_NONE);
          u_int_wr_v[b]    = u_valid_v[b] && !rn2_in_aff_sync_c && ub.rd_en &&
                             (ub.rd_dom == REG_DOM_INT) && (ub.arch_rd != 5'd0);
          u_rd_a[b]        = ub.arch_rd;
          p_cand_s1_rdy[b] = coupled_uop_c[b].rs1_rdy;
          p_cand_s2_rdy[b] = coupled_uop_c[b].rs2_rdy;
          p_reins_node[b]  = '0;
          b_ins_rd[b]      = 5'd0;
          b_ins_node[b]    = '0;

          pv = 1'b0;
          pn = '0;
          if (u_int_wr_v[b]) begin
            if (CFG_DFG_V2_SELFCLOB && !ub.exc_valid &&
                (ub.fused_type == FUSE_DFG_ALU) && (ub.dfg_op == DFG_SH_ALU) &&
                (ub.sub_op == ALU_ADD) && !ub.use_imm && !ub.is_word32 &&
                (ub.fused_hi20[7:6] == 2'd0) &&
                (ub.fused_hi20[5:0] >= 6'd1) && (ub.fused_hi20[5:0] <= 6'd3)) begin
              // Decode-fused SLLI(1..3) + ADD -> primitive DFG_NODE_SHADD for downstream Load (3-op!)
              logic p_s1_en, p_s2_en, p_s1_sc, p_s2_sc;
              logic [4:0] p_s1_a, p_s2_a;
              p_s1_en = ub.rs1_en && (ub.rs1_dom == REG_DOM_INT) && (brs1_a != 5'd0);
              p_s2_en = ub.rs2_en && (ub.rs2_dom == REG_DOM_INT) && (brs2_a != 5'd0);
              p_s1_a  = p_s1_en ? brs1_a : 5'd0;
              p_s2_a  = p_s2_en ? brs2_a : 5'd0;
              p_s1_sc = p_s1_en && (p_s1_a == ub.arch_rd);
              p_s2_sc = p_s2_en && (p_s2_a == ub.arch_rd);
              if (!(p_s1_sc && p_s2_sc) || (ub.ps1 == ub.ps2)) begin
                pv              = 1'b1;
                pn.kind         = DFG_NODE_SHADD;
                pn.is_w32       = 1'b0;
                pn.shamt        = {4'd0, ub.fused_hi20[1:0]};
                pn.s1_en        = p_s1_en;
                pn.s1_pd        = p_s1_en ? ub.ps1 : {VELA_PRF_W{1'b0}};
                pn.s1_track     = p_s1_en && !p_s1_sc;
                pn.s1_arch      = (p_s1_en && !p_s1_sc) ? p_s1_a : 5'd0;
                pn.s2_en        = p_s2_en;
                pn.s2_pd        = p_s2_en ? ub.ps2 : {VELA_PRF_W{1'b0}};
                pn.s2_track     = p_s2_en && !p_s2_sc;
                pn.s2_arch      = (p_s2_en && !p_s2_sc) ? p_s2_a : 5'd0;
                pn.is_self_clob = p_s1_sc || p_s2_sc;
                pn.pin_pd       = p_s1_sc ? ub.ps1 : (p_s2_sc ? ub.ps2 : {VELA_PRF_W{1'b0}});
              end
            end else if (u_elig_v[b]) begin
              logic       p_s1_en, p_s2_en, p_s1_sc, p_s2_sc, sc_ok;
              logic [4:0] p_s1_a, p_s2_a;
              p_s1_en = ub.rs1_en && (ub.rs1_dom == REG_DOM_INT) && (brs1_a != 5'd0);
              p_s2_en = ub.rs2_en && (ub.rs2_dom == REG_DOM_INT) && (brs2_a != 5'd0);
              p_s1_a  = p_s1_en ? brs1_a : 5'd0;
              p_s2_a  = p_s2_en ? brs2_a : 5'd0;
              p_s1_sc = p_s1_en && (p_s1_a == ub.arch_rd);
              p_s2_sc = p_s2_en && (p_s2_a == ub.arch_rd);
              sc_ok   = (!p_s1_sc && !p_s2_sc) || CFG_DFG_V2_SELFCLOB;

              if (sc_ok) begin
                pn.sub_op       = ub.sub_op;
                pn.is_w32       = ub.is_word32;
                pn.s1_en        = p_s1_en;
                pn.s1_track     = p_s1_en && !p_s1_sc;
                pn.s1_arch      = (p_s1_en && !p_s1_sc) ? p_s1_a : 5'd0;
                pn.s1_pd        = p_s1_en ? ub.ps1 : {VELA_PRF_W{1'b0}};
                pn.s2_en        = p_s2_en;
                pn.s2_track     = p_s2_en && !p_s2_sc;
                pn.s2_arch      = (p_s2_en && !p_s2_sc) ? p_s2_a : 5'd0;
                pn.s2_pd        = p_s2_en ? ub.ps2 : {VELA_PRF_W{1'b0}};
                pn.is_self_clob = p_s1_sc || p_s2_sc;
                pn.pin_pd       = p_s1_sc ? ub.ps1 : (p_s2_sc ? ub.ps2 : {VELA_PRF_W{1'b0}});

                if ((ub.fu_cat == FU_ALU) && !ub.is_word32 && ub.use_imm &&
                    ((ub.sub_op == ALU_SLL) || (ub.sub_op == ALU_SRL) || (ub.sub_op == ALU_SRA))) begin
                  pv         = 1'b1;
                  pn.kind    = DFG_NODE_SHIFT;
                  pn.shamt   = ub.imm[5:0];
                  pn.sh_kind = (ub.sub_op == ALU_SLL) ? 2'd0 :
                               (ub.sub_op == ALU_SRL) ? 2'd1 : 2'd2;
                end else if ((ub.fu_cat == FU_ALU) && ub.use_imm &&
                             ((ub.sub_op == ALU_ADD) || (ub.sub_op == ALU_XOR) ||
                              (ub.sub_op == ALU_OR)  || (ub.sub_op == ALU_AND)) &&
                             (ub.imm[31:12] == {20{ub.imm[11]}})) begin
                  pv          = 1'b1;
                  pn.kind     = DFG_NODE_ALU_IMM;
                  pn.imm32    = ub.imm;
                  pn.op1_code = (ub.sub_op == ALU_ADD) ? 3'd0 :
                                (ub.sub_op == ALU_XOR) ? 3'd1 :
                                (ub.sub_op == ALU_OR)  ? 3'd2 : 3'd3;
                end else if ((ub.fu_cat == FU_ALU) && !ub.use_imm &&
                             ((ub.sub_op == ALU_ADD) || (ub.sub_op == ALU_SUB) ||
                              (ub.sub_op == ALU_XOR) || (ub.sub_op == ALU_OR)  ||
                              (ub.sub_op == ALU_AND))) begin
                  pv          = 1'b1;
                  pn.kind     = DFG_NODE_ALU_RR;
                  pn.op1_code = (ub.sub_op == ALU_ADD) ? 3'd0 :
                                (ub.sub_op == ALU_XOR) ? 3'd1 :
                                (ub.sub_op == ALU_OR)  ? 3'd2 :
                                (ub.sub_op == ALU_AND) ? 3'd3 : 3'd4;
                end else if ((ub.fu_cat == FU_BKU) && (ub.sub_op <= BKU_SH3ADD)) begin
                  pv       = 1'b1;
                  pn.kind  = DFG_NODE_SHADD;
                  pn.shamt = {4'd0, ub.sub_op[1:0]};
                end else if ((ub.fu_cat == FU_ALU) && (ub.sub_op == ALU_LUI)) begin
                  pv              = 1'b1;
                  pn.kind         = DFG_NODE_LUI;
                  pn.imm32        = {ub.imm[31:12], 12'd0};
                  pn.s1_en        = 1'b0;
                  pn.s1_track     = 1'b0;
                  pn.s2_en        = 1'b0;
                  pn.s2_track     = 1'b0;
                  pn.is_self_clob = 1'b0;
                  pn.pin_pd       = {VELA_PRF_W{1'b0}};
                end
              end
            end
          end
          p_cand_v[b]    = pv;
          p_cand_node[b] = pn;
        end

        // Pass B (Depth-1 Parallel RN2): All 4 lanes perform DFG lookup & 5-rule rewrite
        // IN PARALLEL against dfg_tbl_q + p_cand_node[0..i-1] (breaks 4-lane serial chain!).
        for (int i = 0; i < VELA_RENAME_W; i++) begin
          rn_uop_t                u, uc;
          logic [31:0]            qv_i;
          logic [VELA_RENAME_W-1:0] palive_i;
          logic [4:0]             rs1_a, rs2_a;
          logic                   n1_hit, n2_hit, p1_inflight, p2_inflight;
          logic                   n1_from_b, n2_from_b;
          logic                   n1_bs1_rdy, n1_bs2_rdy, n2_bs1_rdy, n2_bs2_rdy;
          /* verilator lint_off UNUSED */
          dfg_node_t              n1, n2;
          /* verilator lint_on UNUSED */
          logic                   n1_s1_rdy, n1_s2_rdy, n2_s1_rdy, n2_s2_rdy_loc;
          logic                   n1_pin_ok, n2_pin_ok;
          logic                   n1_imm12_ok, n2_imm12_ok;
          logic                   rewrote;
          logic                   reins_valid;
          dfg_node_t              reins_n;
          logic [32:0]            sum33;
          logic                   sum32_ok;
          logic [6:0]             sh_sum7;
          logic                   b_is_alu_op, b_is_aluw_op, b_is_mem_op, b_is_ld_csa_ok, b_is_cond_br;

          u                = rn2_in_uop_c[i];
          uc               = coupled_uop_c[i];
          dfg_any_alu_c[i] = rn2_in_any_alu_c[i];
          rs1_a            = rn2_in_rs1_c[i];
          rs2_a            = rn2_in_rs2_c[i];
          n1               = '0;
          n2               = '0;
          n1_hit           = 1'b0;
          n2_hit           = 1'b0;
          n1_from_b        = 1'b0;
          n2_from_b        = 1'b0;
          n1_bs1_rdy       = 1'b1;
          n1_bs2_rdy       = 1'b1;
          n2_bs1_rdy       = 1'b1;
          n2_bs2_rdy       = 1'b1;
          p1_inflight      = 1'b0;
          p2_inflight      = 1'b0;
          n1_s1_rdy        = 1'b1;
          n1_s2_rdy        = 1'b1;
          n2_s1_rdy        = 1'b1;
          n2_s2_rdy_loc    = 1'b1;
          n1_pin_ok        = 1'b1;
          n2_pin_ok        = 1'b1;
          n1_imm12_ok      = 1'b0;
          n2_imm12_ok      = 1'b0;
          rewrote          = 1'b0;
          reins_valid      = 1'b0;
          reins_n          = '0;
          sum33            = 33'd0;
          sum32_ok         = 1'b0;
          sh_sum7          = 7'd0;
          b_is_alu_op      = 1'b0;
          b_is_aluw_op     = 1'b0;
          b_is_mem_op      = 1'b0;
          b_is_ld_csa_ok   = 1'b0;
          b_is_cond_br     = 1'b0;

          // Compute table & intra-bundle candidate liveness visible to lane i purely from u_rd_a[0..i-1]
          qv_i = dfg_base_v;
          for (int m = 0; m < VELA_RENAME_W; m++) begin
            if ((m < i) && u_int_wr_v[m]) begin
              for (int k = 1; k < 32; k++) begin
                if ((k[4:0] == u_rd_a[m]) ||
                    (dfg_tbl_q[k].s1_track && (dfg_tbl_q[k].s1_arch == u_rd_a[m])) ||
                    (dfg_tbl_q[k].s2_track && (dfg_tbl_q[k].s2_arch == u_rd_a[m]))) begin
                  qv_i[k] = 1'b0;
                end
              end
            end
          end
          palive_i = {VELA_RENAME_W{1'b0}};
          for (int j = 0; j < VELA_RENAME_W; j++) begin
            if ((j < i) && p_cand_v[j]) begin
              logic killed;
              killed = 1'b0;
              for (int m = 0; m < VELA_RENAME_W; m++) begin
                if ((m > j) && (m < i) && u_int_wr_v[m]) begin
                  if ((u_rd_a[j] == u_rd_a[m]) ||
                      (p_cand_node[j].s1_track && (p_cand_node[j].s1_arch == u_rd_a[m])) ||
                      (p_cand_node[j].s2_track && (p_cand_node[j].s2_arch == u_rd_a[m]))) begin
                    killed = 1'b1;
                  end
                end
              end
              palive_i[j] = !killed;
            end
          end

          if (u_elig_v[i]) begin
            if (u.rs1_en && (u.rs1_dom == REG_DOM_INT) && (rs1_a != 5'd0)) begin
              if (qv_i[rs1_a]) begin
                n1_hit = 1'b1;
                for (int k = 1; k < 32; k++) begin
                  if (k[4:0] == rs1_a) n1 = dfg_tbl_q[k];
                end
              end
              for (int j = 0; j < VELA_RENAME_W; j++) begin
                if (palive_i[j] && (u_rd_a[j] == rs1_a)) begin
                  n1_hit     = 1'b1;
                  n1_from_b  = 1'b1;
                  n1         = p_cand_node[j];
                  n1_bs1_rdy = p_cand_s1_rdy[j];
                  n1_bs2_rdy = p_cand_s2_rdy[j];
                end
              end
              if (n1_hit) begin
                p1_inflight = n1_from_b || !prf_rdy_live[u.ps1];
                n1_s1_rdy   = (!n1.s1_en || (n1.s1_pd == {VELA_PRF_W{1'b0}})) ? 1'b1
                              : (n1_from_b ? n1_bs1_rdy : prf_rdy_live[n1.s1_pd]);
                n1_s2_rdy   = (!n1.s2_en || (n1.s2_pd == {VELA_PRF_W{1'b0}})) ? 1'b1
                              : (n1_from_b ? n1_bs2_rdy : prf_rdy_live[n1.s2_pd]);
                n1_pin_ok   = !n1.is_self_clob || (CFG_DFG_V2_SELFCLOB && pin_has_space_all);
                n1_imm12_ok = (n1.imm32[31:12] == {20{n1.imm32[11]}});
              end
            end
            if (u.rs2_en && (u.rs2_dom == REG_DOM_INT) && (rs2_a != 5'd0)) begin
              if (qv_i[rs2_a]) begin
                n2_hit = 1'b1;
                for (int k = 1; k < 32; k++) begin
                  if (k[4:0] == rs2_a) n2 = dfg_tbl_q[k];
                end
              end
              for (int j = 0; j < VELA_RENAME_W; j++) begin
                if (palive_i[j] && (u_rd_a[j] == rs2_a)) begin
                  n2_hit     = 1'b1;
                  n2_from_b  = 1'b1;
                  n2         = p_cand_node[j];
                  n2_bs1_rdy = p_cand_s1_rdy[j];
                  n2_bs2_rdy = p_cand_s2_rdy[j];
                end
              end
              if (n2_hit) begin
                p2_inflight   = n2_from_b || !prf_rdy_live[u.ps2];
                n2_s1_rdy     = (!n2.s1_en || (n2.s1_pd == {VELA_PRF_W{1'b0}})) ? 1'b1
                                : (n2_from_b ? n2_bs1_rdy : prf_rdy_live[n2.s1_pd]);
                n2_s2_rdy_loc = (!n2.s2_en || (n2.s2_pd == {VELA_PRF_W{1'b0}})) ? 1'b1
                                : (n2_from_b ? n2_bs2_rdy : prf_rdy_live[n2.s2_pd]);
                n2_pin_ok     = !n2.is_self_clob || (CFG_DFG_V2_SELFCLOB && pin_has_space_all);
                n2_imm12_ok   = (n2.imm32[31:12] == {20{n2.imm32[11]}});
              end
            end

            sum33    = {n1.imm32[31], n1.imm32} + {u.imm[31], u.imm};
            sum32_ok = (sum33[32] == sum33[31]);
            sh_sum7  = {1'b0, n1.shamt} + {1'b0, u.imm[5:0]};

            b_is_alu_op    = (u.fu_cat == FU_ALU) && !u.is_word32 &&
                             ((u.sub_op == ALU_ADD) || (u.sub_op == ALU_SUB) ||
                              (u.sub_op == ALU_XOR) || (u.sub_op == ALU_OR)  ||
                              (u.sub_op == ALU_AND));
            b_is_aluw_op   = CFG_DFG_V2_SELFCLOB && (u.fu_cat == FU_ALU) && u.is_word32 &&
                             ((u.sub_op == ALU_ADD) || (u.sub_op == ALU_SUB));
            b_is_mem_op    = (u.fu_cat == FU_LSU) && (u.is_load || u.is_store) &&
                             ((u.sub_op <= LSU_LWU) || (u.sub_op == LSU_FLW) || (u.sub_op == LSU_FLD) ||
                              (u.sub_op == LSU_SB)  || (u.sub_op == LSU_SH)  || (u.sub_op == LSU_SW) ||
                              (u.sub_op == LSU_SD)  || (u.sub_op == LSU_FSW) || (u.sub_op == LSU_FSD));
            b_is_ld_csa_ok = u.is_load && (u.fu_cat == FU_LSU) &&
                             ((u.sub_op <= LSU_LWU) || (u.sub_op == LSU_FLW) || (u.sub_op == LSU_FLD));
            b_is_cond_br   = (u.fu_cat == FU_BRU) && (u.sub_op <= BRU_BGEU) &&
                             (CFG_RN_DP_DECOUPLE || (u.iq_sel == IQ_SEL_INT0));

            // ----------------------------------------------------------------
            // Rule 1: Zero-Backend-Hardware Semigroup & Address-Offset Folds
            // ----------------------------------------------------------------
            if (b_is_mem_op && n1_hit && n1_pin_ok && p1_inflight &&
                (n1.kind == DFG_NODE_ALU_IMM) && (n1.sub_op == ALU_ADD) && !n1.is_w32 && sum32_ok) begin
              u.rs1_en  = n1.s1_en; u.ps1  = n1.s1_pd; u.imm  = sum33[31:0];
              uc.rs1_en = n1.s1_en; uc.ps1 = n1.s1_pd; uc.imm = sum33[31:0]; uc.rs1_rdy = n1_s1_rdy;
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end else if (b_is_mem_op && n1_hit &&
                         ((n1.kind == DFG_NODE_LUI) || (n1.kind == DFG_NODE_CONST32)) && sum32_ok) begin
              u.rs1_en  = 1'b0; u.ps1  = {VELA_PRF_W{1'b0}}; u.imm  = sum33[31:0];
              uc.rs1_en = 1'b0; uc.ps1 = {VELA_PRF_W{1'b0}}; uc.imm = sum33[31:0]; uc.rs1_rdy = 1'b1;
              rewrote   = 1'b1;
            end else if ((u.fu_cat == FU_ALU) && u.use_imm && (u.sub_op == ALU_ADD) &&
                         n1_hit && ((n1.kind == DFG_NODE_LUI) || (n1.kind == DFG_NODE_CONST32)) &&
                         (u.is_word32 || sum32_ok)) begin
              u.sub_op  = ALU_LUI; u.rs1_en  = 1'b0; u.ps1  = {VELA_PRF_W{1'b0}}; u.imm  = sum33[31:0];
              uc.sub_op = ALU_LUI; uc.rs1_en = 1'b0; uc.ps1 = {VELA_PRF_W{1'b0}}; uc.imm = sum33[31:0]; uc.rs1_rdy = 1'b1;
              rewrote   = 1'b1;
              if (CFG_DFG_V2_SELFCLOB) begin
                reins_valid     = 1'b1;
                reins_n.kind    = DFG_NODE_CONST32;
                reins_n.imm32   = sum33[31:0];
                reins_n.s1_en   = 1'b0;
                reins_n.s2_en   = 1'b0;
              end
            end else if (((b_is_alu_op && !n1.is_w32) ||
                          (b_is_aluw_op && n1.is_w32 && (u.sub_op == ALU_ADD))) &&
                         u.use_imm && n1_hit && n1_pin_ok && p1_inflight &&
                         (n1.kind == DFG_NODE_ALU_IMM) && (n1.sub_op == u.sub_op) &&
                         ((u.sub_op != ALU_ADD) || u.is_word32 || sum32_ok)) begin
              logic [31:0] fold_imm;
              case (u.sub_op)
                ALU_ADD: fold_imm = sum33[31:0];
                ALU_XOR: fold_imm = n1.imm32 ^ u.imm;
                ALU_OR:  fold_imm = n1.imm32 | u.imm;
                default: fold_imm = n1.imm32 & u.imm;
              endcase
              u.rs1_en  = n1.s1_en; u.ps1  = n1.s1_pd; u.imm  = fold_imm;
              uc.rs1_en = n1.s1_en; uc.ps1 = n1.s1_pd; uc.imm = fold_imm; uc.rs1_rdy = n1_s1_rdy;
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
              if (CFG_DFG_V2_SELFCLOB) begin
                reins_valid          = 1'b1;
                reins_n.kind         = DFG_NODE_ALU_IMM;
                reins_n.sub_op       = u.sub_op;
                reins_n.op1_code     = n1.op1_code;
                reins_n.is_w32       = u.is_word32;
                reins_n.imm32        = fold_imm;
                reins_n.s1_en        = n1.s1_en;
                reins_n.s1_pd        = n1.s1_pd;
                reins_n.s2_en        = 1'b0;
                reins_n.s2_track     = 1'b0;
                if (n1.is_self_clob) begin
                  reins_n.is_self_clob = 1'b1;
                  reins_n.pin_pd       = n1.pin_pd;
                  reins_n.s1_track     = 1'b0;
                  reins_n.s1_arch      = 5'd0;
                end else if (n1.s1_en && (n1.s1_arch == u.arch_rd)) begin
                  reins_n.is_self_clob = 1'b1;
                  reins_n.pin_pd       = n1.s1_pd;
                  reins_n.s1_track     = 1'b0;
                  reins_n.s1_arch      = 5'd0;
                end else begin
                  reins_n.is_self_clob = 1'b0;
                  reins_n.pin_pd       = {VELA_PRF_W{1'b0}};
                  reins_n.s1_track     = n1.s1_en;
                  reins_n.s1_arch      = n1.s1_arch;
                end
              end
            end else if ((u.fu_cat == FU_ALU) && !u.is_word32 && u.use_imm &&
                         ((u.sub_op == ALU_SLL) || (u.sub_op == ALU_SRL)) &&
                         n1_hit && n1_pin_ok && p1_inflight && (n1.kind == DFG_NODE_SHIFT) &&
                         (n1.sub_op == u.sub_op) && !sh_sum7[6]) begin
              u.rs1_en  = n1.s1_en; u.ps1  = n1.s1_pd; u.imm  = {26'd0, sh_sum7[5:0]};
              uc.rs1_en = n1.s1_en; uc.ps1 = n1.s1_pd; uc.imm = {26'd0, sh_sum7[5:0]}; uc.rs1_rdy = n1_s1_rdy;
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
              if (CFG_DFG_V2_SELFCLOB) begin
                reins_valid      = 1'b1;
                reins_n.kind     = DFG_NODE_SHIFT;
                reins_n.sub_op   = u.sub_op;
                reins_n.sh_kind  = n1.sh_kind;
                reins_n.shamt    = sh_sum7[5:0];
                reins_n.s1_en    = n1.s1_en;
                reins_n.s1_pd    = n1.s1_pd;
                reins_n.s2_en    = 1'b0;
                reins_n.s2_track = 1'b0;
                if (n1.is_self_clob) begin
                  reins_n.is_self_clob = 1'b1;
                  reins_n.pin_pd       = n1.pin_pd;
                  reins_n.s1_track     = 1'b0;
                  reins_n.s1_arch      = 5'd0;
                end else if (n1.s1_en && (n1.s1_arch == u.arch_rd)) begin
                  reins_n.is_self_clob = 1'b1;
                  reins_n.pin_pd       = n1.s1_pd;
                  reins_n.s1_track     = 1'b0;
                  reins_n.s1_arch      = 5'd0;
                end else begin
                  reins_n.is_self_clob = 1'b0;
                  reins_n.pin_pd       = {VELA_PRF_W{1'b0}};
                  reins_n.s1_track     = n1.s1_en;
                  reins_n.s1_arch      = n1.s1_arch;
                end
              end
            end
            // ----------------------------------------------------------------
            // Rule 2: Symmetric Dual-AGU Base+(Idx<<k)+Imm Load Bypass (INT/FP)
            // ----------------------------------------------------------------
            else if (b_is_ld_csa_ok && n1_hit && n1_pin_ok && p1_inflight &&
                     ((n1.kind == DFG_NODE_SHADD) ||
                      ((n1.kind == DFG_NODE_ALU_RR) && (n1.sub_op == ALU_ADD) && !n1.is_w32))) begin
              logic [1:0] csa_sh;
              logic       csa_uw;
              csa_sh = (n1.kind == DFG_NODE_SHADD) ? n1.shamt[1:0] : 2'd0;
              csa_uw = (n1.kind == DFG_NODE_SHADD) ? n1.is_w32     : 1'b0;
              u.dfg_op      = DFG_CSA_LD;
              u.rs1_en      = n1.s2_en; u.rs1_dom = REG_DOM_INT; u.ps1 = n1.s2_pd; // unshifted base
              u.rs2_en      = n1.s1_en; u.rs2_dom = REG_DOM_INT; u.ps2 = n1.s1_pd; // shifted/uw index
              u.fused_hi20  = {17'd0, csa_uw, csa_sh};
              uc.dfg_op     = DFG_CSA_LD;
              uc.rs1_en     = n1.s2_en; uc.rs1_dom = REG_DOM_INT; uc.ps1 = n1.s2_pd; uc.rs1_rdy = n1_s2_rdy;
              uc.rs2_en     = n1.s1_en; uc.rs2_dom = REG_DOM_INT; uc.ps2 = n1.s1_pd; uc.rs2_rdy = n1_s1_rdy;
              uc.fused_hi20 = {17'd0, csa_uw, csa_sh};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end
            // ----------------------------------------------------------------
            // Rule 3: 1-Cycle Compound Shift + ALU (+ 3-Op SLLI(1..3)+ADD -> SHADD Cascade!)
            // ----------------------------------------------------------------
            else if (b_is_alu_op && u.use_imm && n1_hit && n1_pin_ok && p1_inflight &&
                     (n1.kind == DFG_NODE_SHIFT)) begin
              u.dfg_op      = DFG_SH_ALU;
              u.rs1_en      = n1.s1_en; u.ps1 = n1.s1_pd;
              u.fused_hi20  = {11'd0, 1'b0, n1.sh_kind, n1.shamt};
              uc.dfg_op     = DFG_SH_ALU;
              uc.rs1_en     = n1.s1_en; uc.ps1 = n1.s1_pd; uc.rs1_rdy = n1_s1_rdy;
              uc.fused_hi20 = {11'd0, 1'b0, n1.sh_kind, n1.shamt};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end else if (b_is_alu_op && !u.use_imm && (rs1_a != rs2_a) &&
                         n1_hit && n1_pin_ok && p1_inflight && (n1.kind == DFG_NODE_SHIFT)) begin
              logic                oth_en;
              logic [4:0]          oth_a;
              logic [VELA_PRF_W-1:0] oth_pd;
              oth_en  = u.rs2_en && (u.rs2_dom == REG_DOM_INT) && (rs2_a != 5'd0);
              oth_a   = oth_en ? rs2_a : 5'd0;
              oth_pd  = oth_en ? u.ps2 : {VELA_PRF_W{1'b0}};
              u.dfg_op      = DFG_SH_ALU;
              u.rs1_en      = n1.s1_en; u.ps1 = n1.s1_pd;
              u.fused_hi20  = {11'd0, 1'b0, n1.sh_kind, n1.shamt};
              uc.dfg_op     = DFG_SH_ALU;
              uc.rs1_en     = n1.s1_en; uc.ps1 = n1.s1_pd; uc.rs1_rdy = n1_s1_rdy;
              uc.fused_hi20 = {11'd0, 1'b0, n1.sh_kind, n1.shamt};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
              // Zero-New-HW 3-Op SLLI(1..3) + ADD -> re-insert DFG_NODE_SHADD for downstream Load!
              if (CFG_DFG_V2_SELFCLOB && (u.sub_op == ALU_ADD) && (n1.sh_kind == 2'd0) &&
                  (n1.shamt >= 6'd1) && (n1.shamt <= 6'd3) &&
                  (!n1.is_self_clob || !(oth_en && (oth_a == u.arch_rd)))) begin
                logic s1_sc, s2_sc;
                s1_sc = n1.is_self_clob || (n1.s1_en && (n1.s1_arch == u.arch_rd));
                s2_sc = oth_en && (oth_a == u.arch_rd);
                if (!(s1_sc && s2_sc) || (n1.s1_pd == oth_pd)) begin
                  reins_valid          = 1'b1;
                  reins_n.kind         = DFG_NODE_SHADD;
                  reins_n.is_w32       = 1'b0;
                  reins_n.shamt        = {4'd0, n1.shamt[1:0]};
                  reins_n.s1_en        = n1.s1_en;
                  reins_n.s1_pd        = n1.s1_pd;
                  reins_n.s1_track     = n1.s1_en && !s1_sc;
                  reins_n.s1_arch      = (n1.s1_en && !s1_sc) ? n1.s1_arch : 5'd0;
                  reins_n.s2_en        = oth_en;
                  reins_n.s2_pd        = oth_pd;
                  reins_n.s2_track     = oth_en && !s2_sc;
                  reins_n.s2_arch      = (oth_en && !s2_sc) ? oth_a : 5'd0;
                  reins_n.is_self_clob = s1_sc || s2_sc;
                  reins_n.pin_pd       = n1.is_self_clob ? n1.pin_pd :
                                         s1_sc           ? n1.s1_pd  :
                                         s2_sc           ? oth_pd    : {VELA_PRF_W{1'b0}};
                end
              end
            end else if (b_is_alu_op && !u.use_imm && (rs1_a != rs2_a) &&
                         n2_hit && n2_pin_ok && p2_inflight && (n2.kind == DFG_NODE_SHIFT)) begin
              logic                orig_r1_en, orig_r1_rdy, oth_en;
              logic [4:0]          oth_a;
              logic [VELA_PRF_W-1:0] orig_p1, oth_pd;
              orig_r1_en  = u.rs1_en; orig_p1 = u.ps1; orig_r1_rdy = uc.rs1_rdy;
              oth_en      = orig_r1_en && (u.rs1_dom == REG_DOM_INT) && (rs1_a != 5'd0);
              oth_a       = oth_en ? rs1_a : 5'd0;
              oth_pd      = oth_en ? orig_p1 : {VELA_PRF_W{1'b0}};
              u.dfg_op      = DFG_SH_ALU;
              u.rs1_en      = n2.s1_en;   u.ps1 = n2.s1_pd;
              u.rs2_en      = orig_r1_en; u.ps2 = orig_p1;
              u.fused_hi20  = {11'd0, 1'b1, n2.sh_kind, n2.shamt};
              uc.dfg_op     = DFG_SH_ALU;
              uc.rs1_en     = n2.s1_en;   uc.ps1 = n2.s1_pd; uc.rs1_rdy = n2_s1_rdy;
              uc.rs2_en     = orig_r1_en; uc.ps2 = orig_p1;  uc.rs2_rdy = orig_r1_rdy;
              uc.fused_hi20 = {11'd0, 1'b1, n2.sh_kind, n2.shamt};
              if (n2.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n2.pin_pd;
              end
              rewrote = 1'b1;
              if (CFG_DFG_V2_SELFCLOB && (u.sub_op == ALU_ADD) && (n2.sh_kind == 2'd0) &&
                  (n2.shamt >= 6'd1) && (n2.shamt <= 6'd3) &&
                  (!n2.is_self_clob || !(oth_en && (oth_a == u.arch_rd)))) begin
                logic s1_sc, s2_sc;
                s1_sc = n2.is_self_clob || (n2.s1_en && (n2.s1_arch == u.arch_rd));
                s2_sc = oth_en && (oth_a == u.arch_rd);
                if (!(s1_sc && s2_sc) || (n2.s1_pd == oth_pd)) begin
                  reins_valid          = 1'b1;
                  reins_n.kind         = DFG_NODE_SHADD;
                  reins_n.is_w32       = 1'b0;
                  reins_n.shamt        = {4'd0, n2.shamt[1:0]};
                  reins_n.s1_en        = n2.s1_en;
                  reins_n.s1_pd        = n2.s1_pd;
                  reins_n.s1_track     = n2.s1_en && !s1_sc;
                  reins_n.s1_arch      = (n2.s1_en && !s1_sc) ? n2.s1_arch : 5'd0;
                  reins_n.s2_en        = oth_en;
                  reins_n.s2_pd        = oth_pd;
                  reins_n.s2_track     = oth_en && !s2_sc;
                  reins_n.s2_arch      = (oth_en && !s2_sc) ? oth_a : 5'd0;
                  reins_n.is_self_clob = s1_sc || s2_sc;
                  reins_n.pin_pd       = n2.is_self_clob ? n2.pin_pd :
                                         s1_sc           ? n2.s1_pd  :
                                         s2_sc           ? oth_pd    : {VELA_PRF_W{1'b0}};
                end
              end
            end
            // ----------------------------------------------------------------
            // Rule 4: 1-Cycle 3-Input Compound ALU (2R1W, All 4 ALUs, 64b & *W!)
            // ----------------------------------------------------------------
            else if (((b_is_alu_op && !n1.is_w32) ||
                      (b_is_aluw_op && n1.is_w32 && (u.sub_op == ALU_ADD) &&
                       ((n1.sub_op == ALU_ADD) || (n1.sub_op == ALU_SUB)))) &&
                     u.use_imm && n1_hit && n1_pin_ok && p1_inflight &&
                     (n1.kind == DFG_NODE_ALU_RR)) begin
              u.dfg_op      = DFG_ALU3_IMM;
              u.rs1_en      = n1.s1_en; u.rs1_dom = REG_DOM_INT; u.ps1 = n1.s1_pd;
              u.rs2_en      = n1.s2_en; u.rs2_dom = REG_DOM_INT; u.ps2 = n1.s2_pd;
              u.fused_hi20  = {3'd0, 1'b0, 1'b0, n1.op1_code, 12'd0};
              uc.dfg_op     = DFG_ALU3_IMM;
              uc.rs1_en     = n1.s1_en; uc.rs1_dom = REG_DOM_INT; uc.ps1 = n1.s1_pd; uc.rs1_rdy = n1_s1_rdy;
              uc.rs2_en     = n1.s2_en; uc.rs2_dom = REG_DOM_INT; uc.ps2 = n1.s2_pd; uc.rs2_rdy = n1_s2_rdy;
              uc.fused_hi20 = {3'd0, 1'b0, 1'b0, n1.op1_code, 12'd0};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end else if (CFG_DFG_V2_SELFCLOB && b_is_alu_op && u.use_imm &&
                         n1_hit && n1_pin_ok && p1_inflight && (n1.kind == DFG_NODE_ALU_IMM) &&
                         !n1.is_w32 && n1_imm12_ok && (n1.sub_op != u.sub_op)) begin
              // (src1 op1 imm12_a) op2 imm12_b (aux[16] = 1)
              u.dfg_op      = DFG_ALU3_IMM;
              u.rs1_en      = n1.s1_en; u.ps1 = n1.s1_pd;
              u.rs2_en      = 1'b0; u.rs2_dom = REG_DOM_NONE; u.ps2 = {VELA_PRF_W{1'b0}};
              u.fused_hi20  = {3'd0, 1'b1, 1'b0, n1.op1_code, n1.imm32[11:0]};
              uc.dfg_op     = DFG_ALU3_IMM;
              uc.rs1_en     = n1.s1_en; uc.ps1 = n1.s1_pd; uc.rs1_rdy = n1_s1_rdy;
              uc.rs2_en     = 1'b0; uc.rs2_dom = REG_DOM_NONE; uc.ps2 = {VELA_PRF_W{1'b0}}; uc.rs2_rdy = 1'b1;
              uc.fused_hi20 = {3'd0, 1'b1, 1'b0, n1.op1_code, n1.imm32[11:0]};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end else if (((b_is_alu_op && !n1.is_w32) ||
                          (b_is_aluw_op && n1.is_w32 && (n1.sub_op == ALU_ADD))) &&
                         !u.use_imm && (rs1_a != rs2_a) &&
                         n1_hit && n1_pin_ok && p1_inflight &&
                         (n1.kind == DFG_NODE_ALU_IMM) && n1_imm12_ok) begin
              u.dfg_op      = DFG_ALU3_IMM;
              u.rs1_en      = n1.s1_en; u.ps1 = n1.s1_pd;
              u.fused_hi20  = {3'd0, 1'b0, 1'b0, n1.op1_code, n1.imm32[11:0]};
              uc.dfg_op     = DFG_ALU3_IMM;
              uc.rs1_en     = n1.s1_en; uc.ps1 = n1.s1_pd; uc.rs1_rdy = n1_s1_rdy;
              uc.fused_hi20 = {3'd0, 1'b0, 1'b0, n1.op1_code, n1.imm32[11:0]};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end else if (((b_is_alu_op && !n2.is_w32) ||
                          (b_is_aluw_op && n2.is_w32 && (n2.sub_op == ALU_ADD))) &&
                         !u.use_imm && (rs1_a != rs2_a) &&
                         n2_hit && n2_pin_ok && p2_inflight &&
                         (n2.kind == DFG_NODE_ALU_IMM) && n2_imm12_ok) begin
              logic                orig_r1_en, orig_r1_rdy;
              logic [VELA_PRF_W-1:0] orig_p1;
              orig_r1_en  = u.rs1_en; orig_p1 = u.ps1; orig_r1_rdy = uc.rs1_rdy;
              u.dfg_op      = DFG_ALU3_IMM;
              u.rs1_en      = n2.s1_en;   u.ps1 = n2.s1_pd;
              u.rs2_en      = orig_r1_en; u.ps2 = orig_p1;
              u.fused_hi20  = {3'd0, 1'b0, 1'b1, n2.op1_code, n2.imm32[11:0]};
              uc.dfg_op     = DFG_ALU3_IMM;
              uc.rs1_en     = n2.s1_en;   uc.ps1 = n2.s1_pd; uc.rs1_rdy = n2_s1_rdy;
              uc.rs2_en     = orig_r1_en; uc.ps2 = orig_p1;  uc.rs2_rdy = orig_r1_rdy;
              uc.fused_hi20 = {3'd0, 1'b0, 1'b1, n2.op1_code, n2.imm32[11:0]};
              if (n2.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n2.pin_pd;
              end
              rewrote = 1'b1;
            end
            // ----------------------------------------------------------------
            // Rule 5: Non-Adjacent ALU -> Conditional Branch (u_alu0 + u_bru0)
            // ----------------------------------------------------------------
            else if (b_is_cond_br && (rs1_a != rs2_a) && n1_hit && n1_pin_ok && p1_inflight &&
                     (((n1.kind == DFG_NODE_ALU_IMM) && n1_imm12_ok) ||
                      ((n1.kind == DFG_NODE_SHIFT) && (rs2_a == 5'd0)))) begin
              logic [11:0] br_imm12;
              br_imm12      = (n1.kind == DFG_NODE_SHIFT) ? {6'd0, n1.shamt} : n1.imm32[11:0];
              u.dfg_op      = DFG_ALU_BR;
              u.iq_sel      = IQ_SEL_INT0;
              u.is_word32   = n1.is_w32;
              u.rs1_en      = n1.s1_en; u.ps1 = n1.s1_pd;
              u.fused_hi20  = {1'b0, 1'b1, n1.sub_op, br_imm12};
              uc.dfg_op     = DFG_ALU_BR;
              uc.iq_sel     = IQ_SEL_INT0;
              uc.is_word32  = n1.is_w32;
              uc.rs1_en     = n1.s1_en; uc.ps1 = n1.s1_pd; uc.rs1_rdy = n1_s1_rdy;
              uc.fused_hi20 = {1'b0, 1'b1, n1.sub_op, br_imm12};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end else if (b_is_cond_br && (rs1_a != rs2_a) && n2_hit && n2_pin_ok && p2_inflight &&
                         (((n2.kind == DFG_NODE_ALU_IMM) && n2_imm12_ok) ||
                          ((n2.kind == DFG_NODE_SHIFT) && (rs1_a == 5'd0)))) begin
              logic                orig_r1_en, orig_r1_rdy;
              logic [VELA_PRF_W-1:0] orig_p1;
              logic [11:0]         br_imm12;
              orig_r1_en    = u.rs1_en; orig_p1 = u.ps1; orig_r1_rdy = uc.rs1_rdy;
              br_imm12      = (n2.kind == DFG_NODE_SHIFT) ? {6'd0, n2.shamt} : n2.imm32[11:0];
              u.dfg_op      = DFG_ALU_BR;
              u.iq_sel      = IQ_SEL_INT0;
              u.is_word32   = n2.is_w32;
              u.rs1_en      = n2.s1_en;   u.ps1 = n2.s1_pd;
              u.rs2_en      = orig_r1_en; u.ps2 = orig_p1;
              u.fused_hi20  = {1'b1, 1'b1, n2.sub_op, br_imm12};
              uc.dfg_op     = DFG_ALU_BR;
              uc.iq_sel     = IQ_SEL_INT0;
              uc.is_word32  = n2.is_w32;
              uc.rs1_en     = n2.s1_en;   uc.ps1 = n2.s1_pd; uc.rs1_rdy = n2_s1_rdy;
              uc.rs2_en     = orig_r1_en; uc.ps2 = orig_p1;  uc.rs2_rdy = orig_r1_rdy;
              uc.fused_hi20 = {1'b1, 1'b1, n2.sub_op, br_imm12};
              if (n2.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n2.pin_pd;
              end
              rewrote = 1'b1;
            end else if (b_is_cond_br && (rs2_a == 5'd0) && n1_hit && n1_pin_ok && p1_inflight &&
                         (n1.kind == DFG_NODE_ALU_RR)) begin
              u.dfg_op      = DFG_ALU_BR;
              u.iq_sel      = IQ_SEL_INT0;
              u.is_word32   = n1.is_w32;
              u.rs1_en      = n1.s1_en; u.rs1_dom = REG_DOM_INT; u.ps1 = n1.s1_pd;
              u.rs2_en      = n1.s2_en; u.rs2_dom = REG_DOM_INT; u.ps2 = n1.s2_pd;
              u.fused_hi20  = {1'b0, 1'b0, n1.sub_op, 12'd0};
              uc.dfg_op     = DFG_ALU_BR;
              uc.iq_sel     = IQ_SEL_INT0;
              uc.is_word32  = n1.is_w32;
              uc.rs1_en     = n1.s1_en; uc.rs1_dom = REG_DOM_INT; uc.ps1 = n1.s1_pd; uc.rs1_rdy = n1_s1_rdy;
              uc.rs2_en     = n1.s2_en; uc.rs2_dom = REG_DOM_INT; uc.ps2 = n1.s2_pd; uc.rs2_rdy = n1_s2_rdy;
              uc.fused_hi20 = {1'b0, 1'b0, n1.sub_op, 12'd0};
              if (n1.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n1.pin_pd;
              end
              rewrote = 1'b1;
            end else if (b_is_cond_br && (rs1_a == 5'd0) && n2_hit && n2_pin_ok && p2_inflight &&
                         (n2.kind == DFG_NODE_ALU_RR)) begin
              u.dfg_op      = DFG_ALU_BR;
              u.iq_sel      = IQ_SEL_INT0;
              u.is_word32   = n2.is_w32;
              u.rs1_en      = n2.s1_en; u.rs1_dom = REG_DOM_INT; u.ps1 = n2.s1_pd;
              u.rs2_en      = n2.s2_en; u.rs2_dom = REG_DOM_INT; u.ps2 = n2.s2_pd;
              u.fused_hi20  = {1'b1, 1'b0, n2.sub_op, 12'd0};
              uc.dfg_op     = DFG_ALU_BR;
              uc.iq_sel     = IQ_SEL_INT0;
              uc.is_word32  = n2.is_w32;
              uc.rs1_en     = n2.s1_en; uc.rs1_dom = REG_DOM_INT; uc.ps1 = n2.s1_pd; uc.rs1_rdy = n2_s1_rdy;
              uc.rs2_en     = n2.s2_en; uc.rs2_dom = REG_DOM_INT; uc.ps2 = n2.s2_pd; uc.rs2_rdy = n2_s2_rdy_loc;
              uc.fused_hi20 = {1'b1, 1'b0, n2.sub_op, 12'd0};
              if (n2.is_self_clob) begin
                u.is_dfg_pin = 1'b1; uc.is_dfg_pin = 1'b1;
                rn2_pin_push_v_c[i] = 1'b1; rn2_pin_push_pd_c[i] = n2.pin_pd;
              end
              rewrote = 1'b1;
            end
          end

          p_rewrote_v[i]       = rewrote;
          p_reins_v[i]         = reins_valid && u_int_wr_v[i];
          p_reins_node[i]      = reins_n;
          dfg_rn_uop_c[i]      = u;
          dfg_coupled_uop_c[i] = uc;
        end

        // Pass C: Off-critical-path 4-lane dfg_pin head popcount + checkpoint snapshots
        cur_pin_head = dfg_pin_head_q;
        for (int i = 0; i < VELA_RENAME_W; i++) begin
          if (rn2_pin_push_v_c[i]) begin
            cur_pin_head = cur_pin_head + 5'd1;
          end
          if (u_valid_v[i] && !rn2_in_aff_sync_c && rn2_in_uop_c[i].alloc_chkpt) begin
            rn2_chkpt_snap_v_c[i]    = 1'b1;
            rn2_chkpt_snap_id_c[i]   = rn2_in_uop_c[i].chkpt_id;
            rn2_chkpt_snap_head_c[i] = cur_pin_head;
          end
        end
        rn2_next_pin_head_c = cur_pin_head;

        // Pass D: Parallel end-of-cycle DFG-RAT invalidation & next-cycle table writeback
        dfg_q_v = dfg_base_v;
        for (int m = 0; m < VELA_RENAME_W; m++) begin
          if (u_int_wr_v[m]) begin
            for (int k = 1; k < 32; k++) begin
              if ((k[4:0] == u_rd_a[m]) ||
                  (dfg_tbl_q[k].s1_track && (dfg_tbl_q[k].s1_arch == u_rd_a[m])) ||
                  (dfg_tbl_q[k].s2_track && (dfg_tbl_q[k].s2_arch == u_rd_a[m]))) begin
                dfg_q_v[k] = 1'b0;
              end
            end
          end
        end

        for (int i = 0; i < VELA_RENAME_W; i++) begin
          dfg_node_t eff_n;
          logic      eff_v, killed_after;
          eff_v = p_reins_v[i] || (p_cand_v[i] && !p_rewrote_v[i]);
          eff_n = p_reins_v[i] ? p_reins_node[i] : p_cand_node[i];
          killed_after = 1'b0;
          if (eff_v) begin
            for (int m = 0; m < VELA_RENAME_W; m++) begin
              if ((m > i) && u_int_wr_v[m]) begin
                if ((u_rd_a[i] == u_rd_a[m]) ||
                    (eff_n.s1_track && (eff_n.s1_arch == u_rd_a[m])) ||
                    (eff_n.s2_track && (eff_n.s2_arch == u_rd_a[m]))) begin
                  killed_after = 1'b1;
                end
              end
            end
          end
          b_ins_v[i]    = eff_v && !killed_after;
          b_ins_rd[i]   = u_rd_a[i];
          b_ins_node[i] = eff_n;
        end

        dfg_v_d      = dfg_q_v;
        dfg_tbl_d[0] = '0;
        for (int k = 1; k < 32; k++) begin
          dfg_tbl_d[k] = dfg_tbl_q[k];
          for (int i = 0; i < VELA_RENAME_W; i++) begin
            if (b_ins_v[i] && (b_ins_rd[i] == k[4:0])) begin
              dfg_v_d[k]   = 1'b1;
              dfg_tbl_d[k] = b_ins_node[i];
            end
          end
        end
      end

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          dfg_v_q <= 32'd0;
        end else if (flush_i || (br_redir_i.valid && br_redir_i.mispred) ||
                     (rn2_fire_c && rn2_in_aff_sync_c)) begin
          dfg_v_q <= 32'd0;
        end else if (rn2_fire_c) begin
          dfg_v_q <= dfg_v_d;
        end else if (CFG_DFG_V2_SELFCLOB) begin
          dfg_v_q <= dfg_v_after_comm_c;
        end
      end

      always_ff @(posedge clk_i) begin
        if (rn2_fire_c && !rn2_in_aff_sync_c && !flush_i && !(br_redir_i.valid && br_redir_i.mispred)) begin
          dfg_tbl_q[0] <= '0;
          for (int k = 1; k < 32; k++) begin
            dfg_tbl_q[k] <= dfg_tbl_d[k];
          end
        end
      end
    end else begin : gen_no_dfg_fusion
      assign dfg_rn_uop_c          = rn2_in_uop_c;
      assign dfg_coupled_uop_c     = coupled_uop_c;
      assign dfg_any_alu_c         = rn2_in_any_alu_c;
      assign rn2_next_pin_head_c   = dfg_pin_head_q;
      assign rn2_pin_push_v_c      = {VELA_RENAME_W{1'b0}};
      assign rn2_pin_push_pd_c     = '0;
      assign rn2_chkpt_snap_v_c    = {VELA_RENAME_W{1'b0}};
      assign rn2_chkpt_snap_id_c   = '0;
      assign rn2_chkpt_snap_head_c = '0;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // 2b. Optional Decoupled Elastic Dispatch Queue (DQ) + Stage DP (M8-A2)
  // --------------------------------------------------------------------------
  generate
    if (CFG_RN_DP_DECOUPLE) begin : gen_rn_dp_decouple
      rn_uop_t [VELA_RENAME_W-1:0] dq_uop_q     [0:DQ_E-1];
      logic    [VELA_RENAME_W-1:0] dq_any_alu_q [0:DQ_E-1];
      logic dq_valid_w;
      assign dq_valid_w = (dq_cnt_q != {(DQ_PTR_W+1){1'b0}});

      vela_dispatch_dp #(
        .CFG_RN_LEAST_OCC   (CFG_RN_LEAST_OCC),
        .CFG_DUAL_BRU       (CFG_DUAL_BRU),
        .CFG_DUAL_LSU       (CFG_DUAL_LSU),
        .CFG_UNIFIED_MEM_IQ (CFG_UNIFIED_MEM_IQ)
      ) u_dp (
        .clk_i             (clk_i),
        .rst_ni            (rst_ni),
        .flush_i           (flush_i),
        .dq_valid_i        (dq_valid_w),
        .dq_uop_i          (dq_uop_q[dq_head_q]),
        .dq_any_alu_i      (dq_any_alu_q[dq_head_q]),
        .dp_pop_o          (dp_pop_w),
        .rob_free_i        (rob_free_i),
        .rob_tail_i        (rob_tail_i),
        .iq_int0_free_i    (iq_int0_free_i),
        .iq_int1_free_i    (iq_int1_free_i),
        .iq_int2_free_i    (iq_int2_free_i),
        .iq_int3_free_i    (iq_int3_free_i),
        .iq_mem_free_i     (iq_mem_free_i),
        .iq_mem1_free_i    (iq_mem1_free_i),
        .iq_fp_free_i      (iq_fp_free_i),
        .iq_vec_free_i     (iq_vec_free_i),
        .lq_free_i         (lq_free_i),
        .lq_tail_i         (lq_tail_i),
        .sq_free_i         (sq_free_i),
        .sq_tail_i         (sq_tail_i),
        .prf_rdy_live_i    (prf_rdy_live),
        .fp_prf_rdy_live_i (fp_prf_rdy_live),
        .br_redir_i        (br_redir_i),
        .rn_uop_o          (dp_uop_w),
        .dispatch_fire_o   (dp_fire_w),
        .dp_stall_cause_o  (dp_stall_w)
      );

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          dq_head_q <= {DQ_PTR_W{1'b0}};
          dq_tail_q <= {DQ_PTR_W{1'b0}};
          dq_cnt_q  <= {(DQ_PTR_W+1){1'b0}};
        end else if (flush_i || (br_redir_i.valid && br_redir_i.mispred)) begin
          dq_head_q <= {DQ_PTR_W{1'b0}};
          dq_tail_q <= {DQ_PTR_W{1'b0}};
          dq_cnt_q  <= {(DQ_PTR_W+1){1'b0}};
        end else if (CFG_DQ_DEPTH <= 1) begin
          dq_head_q <= {DQ_PTR_W{1'b0}};
          dq_tail_q <= {DQ_PTR_W{1'b0}};
          dq_cnt_q  <= dq_cnt_q + {{DQ_PTR_W{1'b0}}, dq_enq_fire_c} - {{DQ_PTR_W{1'b0}}, dp_pop_w};
        end else begin
          if (dq_enq_fire_c) dq_tail_q <= dq_tail_q + {{(DQ_PTR_W-1){1'b0}}, 1'b1};
          if (dp_pop_w)      dq_head_q <= dq_head_q + {{(DQ_PTR_W-1){1'b0}}, 1'b1};
          dq_cnt_q <= dq_cnt_q + {{DQ_PTR_W{1'b0}}, dq_enq_fire_c} - {{DQ_PTR_W{1'b0}}, dp_pop_w};
        end
      end

      always_ff @(posedge clk_i) begin
        if (!(flush_i || (br_redir_i.valid && br_redir_i.mispred))) begin
          if (br_redir_i.valid && !br_redir_i.mispred) begin
            for (int s = 0; s < DQ_E; s++) begin
              for (int i = 0; i < VELA_RENAME_W; i++) begin
                dq_uop_q[s][i].br_dep_mask <= dq_uop_q[s][i].br_dep_mask & ~br_redir_i.clear_mask;
              end
            end
          end
          if (dq_enq_fire_c) begin
            if (CFG_DQ_DEPTH <= 1) begin
              dq_uop_q[0]     <= dfg_rn_uop_c;
              dq_any_alu_q[0] <= dfg_any_alu_c;
            end else begin
              dq_uop_q[dq_tail_q]     <= dfg_rn_uop_c;
              dq_any_alu_q[dq_tail_q] <= dfg_any_alu_c;
            end
          end
        end
      end

      assign rename_ready_o  = (!aff_sync_mode_c) && (rn_can_enq || (valid_cnt == 3'd0));
      assign rename_fire_o   = rn_can_enq && !aff_sync_mode_c;
      assign dispatch_fire_o = dp_fire_w;
      assign rn_uop_o        = dp_uop_w;
      assign stall_cause_o   = dq_valid_w ? dp_stall_w
                                          : {((valid_cnt == 3'd0) && !rn1_valid_q), 3'b000, rn_fl_chk_stall_c, 1'b0};
    end else begin : gen_rn_dp_coupled
      assign dp_pop_w        = 1'b0;
      assign dp_uop_w        = '0;
      assign dp_fire_w       = 1'b0;
      assign dp_stall_w      = 6'd0;
      assign dq_head_q       = {DQ_PTR_W{1'b0}};
      assign dq_tail_q       = {DQ_PTR_W{1'b0}};
      assign dq_cnt_q        = {(DQ_PTR_W+1){1'b0}};

      assign rename_ready_o  = (!aff_sync_mode_c) && (can_dispatch || (valid_cnt == 3'd0));
      assign rename_fire_o   = can_dispatch && !aff_sync_mode_c;
      assign dispatch_fire_o = can_dispatch;
      assign rn_uop_o        = dfg_coupled_uop_c;
      assign stall_cause_o   = coupled_stall_c;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // 3. Combinational Next-State + Clean Non-Blocking Register Update
  // --------------------------------------------------------------------------
  always_comb begin
    comm_rat_d        = comm_rat_q;
    spec_rat_d        = spec_rat_q;
    arch_cnt_d        = arch_cnt_q;
    fl_mem_d          = fl_mem_q;
    fl_head_d         = fl_head_q;
    fl_comm_head_d    = fl_comm_head_q;
    fl_tail_d         = fl_tail_q;
    prf_rdy_d         = prf_rdy_live;
    fp_comm_rat_d     = fp_comm_rat_q;
    fp_spec_rat_d     = fp_spec_rat_q;
    fp_fl_mem_d       = fp_fl_mem_q;
    fp_fl_head_d      = fp_fl_head_q;
    fp_fl_comm_head_d = fp_fl_comm_head_q;
    fp_fl_tail_d      = fp_fl_tail_q;
    fp_prf_rdy_d      = fp_prf_rdy_live;
    chkpt_busy_d      = chkpt_busy_q;
    br_active_mask_d  = br_active_mask_q;
    chkpt_rat_d       = chkpt_rat_q;
    chkpt_fl_head_d   = chkpt_fl_head_q;
    chkpt_fp_rat_d    = chkpt_fp_rat_q;
    chkpt_fp_fl_head_d= chkpt_fp_fl_head_q;
    chkpt_bmask_d     = chkpt_bmask_q;
    ham_pid_head_d        = ham_pid_head_q;
    ham_pid_comm_head_d   = ham_pid_comm_head_q;
    ham_pid_tail_d        = ham_pid_tail_q;
    chkpt_ham_head_d      = chkpt_ham_head_q;
    dfg_pin_head_d        = dfg_pin_head_q;
    dfg_pin_comm_d        = dfg_pin_comm_q;
    dfg_pin_pd_d          = dfg_pin_pd_q;
    chkpt_dfg_pin_head_d  = chkpt_dfg_pin_head_q;
    dfg_def_free_d        = dfg_def_free_q;
    pd_is_pinned_c        = {VELA_PRF_ENTRIES{1'b0}};
    alu_rr_d              = alu_rr_q;
    crit_tbl_d            = crit_tbl_q;
    crit_prf_d            = crit_prf_live;

    if (CFG_OP_DFG_FUSION && CFG_DFG_V2_SELFCLOB) begin
      logic [DFG_PIN_W:0] pin_used_c;
      logic [DFG_PIN_N-1:0] pin_slot_act_c;
      for (int c = 0; c < VELA_COMMIT_W; c++) begin
        if (commit_valid_i[c] && commit_is_dfg_pin_i[c]) begin
          dfg_pin_comm_d = dfg_pin_comm_d + 5'd1;
        end
      end
      if (flush_i) begin
        dfg_pin_head_d = dfg_pin_comm_d;
      end else if (br_redir_i.valid && br_redir_i.mispred) begin
        dfg_pin_head_d = chkpt_dfg_pin_head_q[br_redir_i.chkpt_id];
      end else if (rn2_fire_c) begin
        logic [DFG_PIN_W:0] p_ptr;
        p_ptr = dfg_pin_head_q;
        for (int i = 0; i < VELA_RENAME_W; i++) begin
          if (rn2_pin_push_v_c[i]) begin
            dfg_pin_pd_d[p_ptr[DFG_PIN_W-1:0]] = rn2_pin_push_pd_c[i];
            p_ptr                              = p_ptr + 5'd1;
          end
          if (rn2_chkpt_snap_v_c[i]) begin
            chkpt_dfg_pin_head_d[rn2_chkpt_snap_id_c[i]] = rn2_chkpt_snap_head_c[i];
          end
        end
        dfg_pin_head_d = rn2_next_pin_head_c;
      end
      pin_used_c = dfg_pin_head_d - dfg_pin_comm_d;
      for (int s = 0; s < DFG_PIN_N; s++) begin
        logic [DFG_PIN_W-1:0] dist_s;
        dist_s            = s[DFG_PIN_W-1:0] - dfg_pin_comm_d[DFG_PIN_W-1:0];
        pin_slot_act_c[s] = ({1'b0, dist_s} < pin_used_c);
        if (pin_slot_act_c[s] && (dfg_pin_pd_d[s] != {VELA_PRF_W{1'b0}})) begin
          pd_is_pinned_c[dfg_pin_pd_d[s]] = 1'b1;
        end
      end
    end

    if (CFG_DFG_CRIT_V2 && crit_rob_upd_v_i) begin
      if (crit_rob_upd_inc_i) begin
        if (crit_tbl_q[crit_rob_upd_sig_i] != 2'b11)
          crit_tbl_d[crit_rob_upd_sig_i] = crit_tbl_q[crit_rob_upd_sig_i] + 2'd1;
      end else begin
        if (crit_tbl_q[crit_rob_upd_sig_i] != 2'b00)
          crit_tbl_d[crit_rob_upd_sig_i] = crit_tbl_q[crit_rob_upd_sig_i] - 2'd1;
      end
    end

    // 3a. Dual-Domain Commit updates (always apply even on flush cycle)
    // Commit-only arch_cnt_d refcounting enables leak-free zero-cycle MOVE_ELIM & AFFINE_RENAME!
    for (int c = 0; c < VELA_COMMIT_W; c++) begin
      if (commit_valid_i[c] && commit_rd_en_i[c]) begin
        if ((commit_rd_dom_i[c] == REG_DOM_INT) && (commit_arch_rd_i[c] != 5'd0)) begin
          comm_rat_d[commit_arch_rd_i[c]] = commit_pd_i[c];
          if (commit_pd_i[c] != {VELA_PRF_W{1'b0}}) begin
            arch_cnt_d[commit_pd_i[c]] = arch_cnt_d[commit_pd_i[c]] + 6'd1;
          end
          if (commit_old_pd_i[c] != {VELA_PRF_W{1'b0}}) begin
            logic [5:0] nxt_cnt;
            nxt_cnt = arch_cnt_d[commit_old_pd_i[c]] - 6'd1;
            arch_cnt_d[commit_old_pd_i[c]] = nxt_cnt;
            if (nxt_cnt == 6'd0) begin
              if (CFG_OP_DFG_FUSION && CFG_DFG_V2_SELFCLOB && pd_is_pinned_c[commit_old_pd_i[c]]) begin
                dfg_def_free_d[commit_old_pd_i[c]] = 1'b1;
              end else begin
                fl_mem_d[fl_tail_d[VELA_PRF_W-1:0]] = commit_old_pd_i[c];
                fl_tail_d                         = fl_tail_d + {{VELA_PRF_W{1'b0}}, 1'b1};
              end
            end
          end
          if ((commit_pd_i[c] != {VELA_PRF_W{1'b0}}) && !commit_is_move_elim_i[c]) begin
            fl_comm_head_d = fl_comm_head_d + {{VELA_PRF_W{1'b0}}, 1'b1};
          end
        end else if (VELA_ENABLE_FPU && (commit_rd_dom_i[c] == REG_DOM_FP)) begin
          // f0 is writable, so ALWAYS reclaim commit_old_pd_i[c] (even when 0!)
          fp_comm_rat_d[commit_arch_rd_i[c]]         = commit_pd_i[c];
          fp_fl_mem_d[fp_fl_tail_d[VELA_FPRF_W-1:0]]   = commit_old_pd_i[c];
          fp_fl_tail_d                               = fp_fl_tail_d + {{VELA_FPRF_W{1'b0}}, 1'b1};
          fp_fl_comm_head_d                          = fp_fl_comm_head_d + {{VELA_FPRF_W{1'b0}}, 1'b1};
        end
      end
      if (CFG_OP_HAMMOCK_PRED && commit_valid_i[c] && commit_is_ham_sel_i[c]) begin
        ham_pid_tail_d      = ham_pid_tail_d      + 4'd1;
        ham_pid_comm_head_d = ham_pid_comm_head_d + 4'd1;
      end
    end

    // M12 Track 1: Drain up to 2 unpinned deferred-free physical registers per cycle
    if (CFG_OP_DFG_FUSION && CFG_DFG_V2_SELFCLOB) begin
      logic [VELA_PRF_ENTRIES-1:0] drain_elig_c;
      logic [1:0]                drain_cnt_c;
      drain_elig_c = dfg_def_free_d & ~pd_is_pinned_c;
      drain_cnt_c  = 2'd0;
      for (int p = 1; p < VELA_PRF_ENTRIES; p++) begin
        if (drain_elig_c[p] && (drain_cnt_c < 2'd2)) begin
          fl_mem_d[fl_tail_d[VELA_PRF_W-1:0]] = p[VELA_PRF_W-1:0];
          fl_tail_d                         = fl_tail_d + {{VELA_PRF_W{1'b0}}, 1'b1};
          dfg_def_free_d[p]                 = 1'b0;
          drain_cnt_c                       = drain_cnt_c + 2'd1;
        end
      end
    end

    // 3b. Global Flush vs Branch Mispredict vs Normal Rename
    if (flush_i) begin
      spec_rat_d       = comm_rat_d;
      fl_head_d        = fl_comm_head_d;
      prf_rdy_d        = {VELA_PRF_ENTRIES{1'b1}};
      fp_spec_rat_d    = fp_comm_rat_d;
      fp_fl_head_d     = fp_fl_comm_head_d;
      fp_prf_rdy_d     = {VELA_FPRF_ENTRIES{1'b1}};
      chkpt_busy_d     = {VELA_BR_CHKPT_NUM{1'b0}};
      br_active_mask_d = {VELA_BR_MASK_W{1'b0}};
      crit_prf_d       = {VELA_PRF_ENTRIES{1'b0}};
      ham_pid_head_d   = ham_pid_comm_head_d;
    end else if (br_redir_i.valid && br_redir_i.mispred) begin
      spec_rat_d       = chkpt_rat_q[br_redir_i.chkpt_id];
      fl_head_d        = chkpt_fl_head_q[br_redir_i.chkpt_id];
      fp_spec_rat_d    = chkpt_fp_rat_q[br_redir_i.chkpt_id];
      fp_fl_head_d     = chkpt_fp_fl_head_q[br_redir_i.chkpt_id];
      ham_pid_head_d   = chkpt_ham_head_q[br_redir_i.chkpt_id];
      br_active_mask_d = chkpt_bmask_q[br_redir_i.chkpt_id] & ~br_redir_i.clear_mask;
      for (int k = 0; k < VELA_BR_CHKPT_NUM; k++) begin
        if ((k[VELA_BR_ID_W-1:0] == br_redir_i.chkpt_id) ||
            ((chkpt_bmask_q[k] & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}) ||
            br_redir_i.clear_mask[k]) begin
          chkpt_busy_d[k] = 1'b0;
        end
        chkpt_bmask_d[k] = chkpt_bmask_d[k] & ~br_redir_i.clear_mask;
      end
    end else begin
      if (br_redir_i.valid && !br_redir_i.mispred) begin
        chkpt_busy_d     = chkpt_busy_d     & ~br_redir_i.clear_mask;
        br_active_mask_d = br_active_mask_d & ~br_redir_i.clear_mask;
        for (int k = 0; k < VELA_BR_CHKPT_NUM; k++) begin
          chkpt_bmask_d[k] = chkpt_bmask_d[k] & ~br_redir_i.clear_mask;
        end
      end

      if (rn_fire_c) begin
        for (int i = 0; i < VELA_RENAME_W; i++) begin
          if (rn_commit_uop_c[i].valid) begin
            if (rn_commit_uop_c[i].rd_en) begin
              if (rn_commit_uop_c[i].rd_dom == REG_DOM_INT) begin
                spec_rat_d[rn_commit_uop_c[i].arch_rd] = rn_commit_uop_c[i].pd;
                if ((rn_commit_uop_c[i].pd != {VELA_PRF_W{1'b0}}) && !rn_commit_uop_c[i].is_move_elim) begin
                  prf_rdy_d[rn_commit_uop_c[i].pd] = 1'b0;
                  fl_head_d                        = fl_head_d + {{VELA_PRF_W{1'b0}}, 1'b1};
                  if (CFG_DFG_CRIT_V2 && !rn_commit_uop_c[i].is_internal_sync) begin
                    logic [5:0] sig_r;
                    sig_r = calc_crit_sig(rn_commit_uop_c[i].raw_inst, rn_commit_uop_c[i].ftq_offset);
                    crit_prf_d[rn_commit_uop_c[i].pd] = rn_commit_uop_c[i].is_crit &&
                                                        (rn_commit_uop_c[i].is_load ||
                                                         (rn_commit_uop_c[i].fu_cat == FU_MDU) ||
                                                         crit_tbl_q[sig_r][1]);
                  end
                end
              end else if (VELA_ENABLE_FPU && (rn_commit_uop_c[i].rd_dom == REG_DOM_FP)) begin
                fp_spec_rat_d[rn_commit_uop_c[i].arch_rd]            = rn_commit_uop_c[i].pd;
                fp_prf_rdy_d[rn_commit_uop_c[i].pd[FP_IDX_W-1:0]]    = 1'b0;
                fp_fl_head_d                                         = fp_fl_head_d + {{VELA_FPRF_W{1'b0}}, 1'b1};
              end
            end
            if (CFG_OP_HAMMOCK_PRED && (rn_commit_uop_c[i].ham_op == HAM_CMP_PRED)) begin
              ham_pid_head_d = ham_pid_head_d + 4'd1;
            end
            if (rn_commit_uop_c[i].alloc_chkpt) begin
              logic [VELA_BR_ID_W-1:0] cid;
              cid                     = rn_commit_uop_c[i].chkpt_id;
              chkpt_rat_d[cid]        = spec_rat_d;
              chkpt_fl_head_d[cid]    = fl_head_d;
              chkpt_fp_rat_d[cid]     = fp_spec_rat_d;
              chkpt_fp_fl_head_d[cid] = fp_fl_head_d;
              chkpt_bmask_d[cid]      = br_active_mask_d;
              chkpt_ham_head_d[cid]   = ham_pid_head_d;
              chkpt_busy_d[cid]       = 1'b1;
              br_active_mask_d[cid]   = 1'b1;
            end
          end
        end
        if (!CFG_RN_DP_DECOUPLE) begin
          alu_rr_d = alu_rr_q + (eff_int0_cnt[1:0] + eff_int1_cnt[1:0] + eff_int2_cnt[1:0] + eff_int3_cnt[1:0]);
        end
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int r = 0; r < VELA_ARCH_REGS; r++) begin
        spec_rat_q[r]    <= r[VELA_PRF_W-1:0];
        comm_rat_q[r]    <= r[VELA_PRF_W-1:0];
        fp_spec_rat_q[r] <= r[VELA_FPRF_W-1:0];
        fp_comm_rat_q[r] <= r[VELA_FPRF_W-1:0];
      end
      for (int p = 0; p < FL_DEPTH; p++) begin
        if (p < INT_FL_INIT) begin
          fl_mem_q[p] <= p[VELA_PRF_W-1:0] + VELA_ARCH_REGS[VELA_PRF_W-1:0];
        end else begin
          fl_mem_q[p] <= {VELA_PRF_W{1'b0}};
        end
        if (p < FP_FL_INIT) begin
          fp_fl_mem_q[p] <= p[VELA_FPRF_W-1:0] + VELA_ARCH_REGS[VELA_FPRF_W-1:0];
        end else begin
          fp_fl_mem_q[p] <= {VELA_FPRF_W{1'b0}};
        end
      end
      for (int p = 0; p < VELA_PRF_ENTRIES; p++) begin
        if ((p > 0) && (p < VELA_ARCH_REGS)) begin
          arch_cnt_q[p] <= 6'd1;
        end else begin
          arch_cnt_q[p] <= 6'd0;
        end
      end
      prf_rdy_q         <= {VELA_PRF_ENTRIES{1'b1}};
      fl_head_q         <= {(VELA_PRF_W+1){1'b0}};
      fl_comm_head_q    <= {(VELA_PRF_W+1){1'b0}};
      fl_tail_q         <= INT_FL_INIT[VELA_PRF_W:0];
      fp_prf_rdy_q      <= {VELA_FPRF_ENTRIES{1'b1}};
      fp_fl_head_q      <= {(VELA_FPRF_W+1){1'b0}};
      fp_fl_comm_head_q <= {(VELA_FPRF_W+1){1'b0}};
      fp_fl_tail_q      <= FP_FL_INIT[VELA_FPRF_W:0];
      chkpt_busy_q        <= {VELA_BR_CHKPT_NUM{1'b0}};
      br_active_mask_q    <= {VELA_BR_MASK_W{1'b0}};
      ham_pid_head_q      <= 4'd0;
      ham_pid_comm_head_q <= 4'd0;
      ham_pid_tail_q      <= 4'd8;
      dfg_pin_head_q      <= {(DFG_PIN_W+1){1'b0}};
      dfg_pin_comm_q      <= {(DFG_PIN_W+1){1'b0}};
      dfg_pin_pd_q        <= '0;
      chkpt_dfg_pin_head_q<= '0;
      dfg_def_free_q      <= {VELA_PRF_ENTRIES{1'b0}};
      alu_rr_q            <= 2'd0;
      crit_tbl_q        <= '0;
      crit_prf_q        <= {VELA_PRF_ENTRIES{1'b0}};
    end else begin
      spec_rat_q        <= spec_rat_d;
      comm_rat_q        <= comm_rat_d;
      arch_cnt_q        <= arch_cnt_d;
      fl_mem_q          <= fl_mem_d;
      prf_rdy_q         <= prf_rdy_d;
      fl_head_q         <= fl_head_d;
      fl_comm_head_q    <= fl_comm_head_d;
      fl_tail_q         <= fl_tail_d;
      fp_spec_rat_q     <= fp_spec_rat_d;
      fp_comm_rat_q     <= fp_comm_rat_d;
      fp_fl_mem_q       <= fp_fl_mem_d;
      fp_prf_rdy_q      <= fp_prf_rdy_d;
      fp_fl_head_q      <= fp_fl_head_d;
      fp_fl_comm_head_q <= fp_fl_comm_head_d;
      fp_fl_tail_q      <= fp_fl_tail_d;
      chkpt_busy_q        <= chkpt_busy_d;
      br_active_mask_q    <= br_active_mask_d;
      ham_pid_head_q      <= ham_pid_head_d;
      ham_pid_comm_head_q <= ham_pid_comm_head_d;
      ham_pid_tail_q      <= ham_pid_tail_d;
      dfg_pin_head_q      <= dfg_pin_head_d;
      dfg_pin_comm_q      <= dfg_pin_comm_d;
      dfg_pin_pd_q        <= dfg_pin_pd_d;
      chkpt_dfg_pin_head_q<= chkpt_dfg_pin_head_d;
      dfg_def_free_q      <= dfg_def_free_d;
      alu_rr_q            <= alu_rr_d;
      crit_tbl_q        <= crit_tbl_d;
      crit_prf_q        <= crit_prf_d;
    end
  end

  always_ff @(posedge clk_i) begin
    chkpt_rat_q        <= chkpt_rat_d;
    chkpt_fl_head_q    <= chkpt_fl_head_d;
    chkpt_fp_rat_q     <= chkpt_fp_rat_d;
    chkpt_fp_fl_head_q <= chkpt_fp_fl_head_d;
    chkpt_bmask_q      <= chkpt_bmask_d;
    chkpt_ham_head_q   <= chkpt_ham_head_d;
  end

`ifndef VELA_NO_RVFI
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      // No-op during reset
    end else begin
      if (CFG_OP_DFG_FUSION && CFG_DFG_V2_SELFCLOB) begin
        if ((dfg_pin_head_q - dfg_pin_comm_q) > DFG_PIN_N[DFG_PIN_W:0]) begin
          $fatal(1, "[DFG_PIN] FIFO overflow: head=%0d comm=%0d!", dfg_pin_head_q, dfg_pin_comm_q);
        end
      end
      if (CFG_AFFINE_RENAME) begin
      for (int s = 0; s < AFF_N; s++) begin
        if (aff_sync_mask_c[s] && !spec_aff_q[s].valid) begin
          $fatal(1, "[AFFINE_RENAME] Sync requested on invalid spec_aff_q slot %0d!", s);
        end
      end
      // Verify comm_aff never overflows 4 slots on commit
      begin
        aff_chk_t [AFF_N-1:0] chk_ca;
        chk_ca = comm_aff_q;
        for (int c = 0; c < VELA_COMMIT_W; c++) begin
          if (commit_valid_i[c] && commit_rd_en_i[c] &&
              (commit_rd_dom_i[c] == REG_DOM_INT) && (commit_arch_rd_i[c] != 5'd0)) begin
            logic ch, cf;
            logic [1:0] ci, cfi, cdst;
            ch = 1'b0; ci = 2'd0; cf = 1'b0; cfi = 2'd0;
            for (int s = AFF_N - 1; s >= 0; s--) begin
              if (!chk_ca[s].valid) begin cf = 1'b1; cfi = s[1:0]; end
              if (chk_ca[s].valid && (chk_ca[s].areg == commit_arch_rd_i[c])) begin ch = 1'b1; ci = s[1:0]; end
            end
            if (commit_is_aff_elim_i[c] && (commit_aff_delta_i[c] != 12'd0)) begin
              if (!ch && !cf) begin
                $fatal(1, "[AFFINE_RENAME] comm_aff overflow on commit lane %0d rd=x%0d!", c, commit_arch_rd_i[c]);
              end
              cdst = ch ? ci : cfi;
              chk_ca[cdst].valid = 1'b1;
              chk_ca[cdst].areg  = commit_arch_rd_i[c];
              chk_ca[cdst].delta = commit_aff_delta_i[c];
            end else if (ch) begin
              chk_ca[ci].valid = 1'b0;
            end
          end
        end
      end
      end
    end
  end
`endif

  wire unused_rn_ok = (^br_redir_i) ^ (^dq_head_q) ^ (^dq_tail_q) ^ (^dq_cnt_q) ^
                      (^dp_uop_w) ^ dp_fire_w ^ (^dp_stall_w) ^ (^coupled_uop_c) ^
                      (^coupled_stall_c) ^ (^rn_stage_uop_c) ^ (^rn_stage_any_alu_c) ^
                      crit_rob_upd_v_i ^ (^crit_rob_upd_sig_i) ^ crit_rob_upd_inc_i ^
                      (^crit_tbl_q) ^ (^crit_prf_q) ^
                      (^commit_is_aff_elim_i) ^ (^commit_aff_delta_i) ^ (^commit_is_ham_sel_i) ^
                      (^commit_is_dfg_pin_i) ^
                      (^spec_aff_q) ^ (^comm_aff_q) ^ (^chkpt_aff_q) ^ (^chkpt_ham_head_q) ^
                      (^aff_useful_set_c) ^ (^next_spec_aff_c) ^ (^lane_aff_chkpt_c) ^
                      (^cnt_aff_elim_q) ^ (^cnt_aff_sync_q) ^ (^aff_supp_q) ^
                      (^dfg_rn_uop_c) ^ (^dfg_coupled_uop_c) ^ (^dfg_any_alu_c) ^
                      (^dfg_pin_head_q) ^ (^dfg_pin_comm_q) ^ (^dfg_pin_pd_q) ^
                      (^chkpt_dfg_pin_head_q) ^ (^dfg_def_free_q) ^ (^pd_is_pinned_c) ^
                      (^rn2_next_pin_head_c) ^ (^rn2_pin_push_v_c) ^ (^rn2_pin_push_pd_c) ^
                      (^rn2_chkpt_snap_v_c) ^ (^rn2_chkpt_snap_id_c) ^ (^rn2_chkpt_snap_head_c) ^
                      rn1_valid_q ^ (^rn1_uop_q) ^ (^rn1_any_alu_q) ^ (^rn1_rs1_a_q) ^ (^rn1_rs2_a_q) ^
                      rn1_aff_sync_q ^ rn1_has_space_c ^ rn2_fire_c ^ dq_enq_fire_c ^
                      (^rn2_in_uop_c) ^ (^rn2_in_any_alu_c) ^ (^rn2_in_rs1_c) ^ (^rn2_in_rs2_c) ^
                      rn2_in_aff_sync_c;
endmodule

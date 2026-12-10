// SPDX-License-Identifier: MIT
// Vela-RV64 4-Wide OoO Execution Backend
// - 5 Split Issue Queues: INT0 (ALU0+BRU0), INT1 (ALU1+BKU64+MDU64),
//   INT2 (ALU2+CSR/SYS), INT3 (ALU3), MEM (AGU0 -> MemBlock)
// - 128 x 64-bit Unified Int PRF (10R / 6W with full bypass)
// - 96-Entry 4-Wide In-Order Commit ROB + Priv v1.12 CSR64

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_mem_defs.svh"

module vela_backend #(
  parameter bit CFG_BKU_TREE      = 1'b1,
  parameter bit CFG_BKU_PIPE2     = 1'b1,
  parameter bit CFG_DIV_EARLY_OUT = 1'b1,
  parameter int CFG_PIPE_ISSUE    = 0,     // 0=1-cyc combined IS+EX, 1=2-cyc naive, 2=2-cyc early-wakeup
  parameter bit CFG_DUAL_BRU      = 1'b0,
  parameter bit CFG_CONF_PRIO     = 1'b0,
  parameter bit CFG_DFG_CRIT_V2   = 1'b0,
  parameter bit CFG_STA_STD_SPLIT = 1'b0,
  parameter bit CFG_SPEC_LD_WAKE  = 1'b0,
  parameter bit CFG_L1_HIT_PRED     = 1'b1,
  parameter bit CFG_DUAL_LSU        = 1'b1,
  parameter bit CFG_UNIFIED_MEM_IQ  = 1'b0,
  parameter int CFG_MEM_IQ_ENTRIES  = 40,
  parameter bit CFG_ASYM_INT_IQ     = 1'b0,
  parameter bit CFG_OP_HAMMOCK_PRED = 1'b0,
  parameter bit CFG_OP_DFG_FUSION   = 1'b0,
  parameter bit CFG_DFG_DEAD_ELIM   = 1'b0
) (
  input  logic                                    clk_i,
  input  logic                                    rst_ni,

  // External Interrupts & CLINT mtime
  input  logic                                    irq_meip_i,
  input  logic                                    irq_mtip_i,
  input  logic                                    irq_msip_i,
  input  logic                                    irq_seip_i,
  input  logic [63:0]                             mtime_i,

  // Dispatch from Rename (up to VELA_DISPATCH_W lanes)
  input  rn_uop_t [VELA_DISPATCH_W-1:0]             disp_uop_i,
  output logic [VELA_ROB_W:0]                       rob_free_o,
  output logic [VELA_ROB_W-1:0]                     rob_tail_o,
  output logic [VELA_IQ_W:0]                        iq_int0_free_o,
  output logic [VELA_IQ_W:0]                        iq_int1_free_o,
  output logic [VELA_IQ_W:0]                        iq_int2_free_o,
  output logic [VELA_IQ_W:0]                        iq_int3_free_o,
  output logic [VELA_IQ_W:0]                        iq_mem_free_o,
  output logic [VELA_IQ_W:0]                        iq_mem1_free_o,
  output logic [VELA_IQ_W:0]                        iq_fp_free_o,
  output logic [VELA_IQ_W:0]                        iq_vec_free_o,

  // Coherent Vector LSU Port (VPU-128 <-> MemBlock)
  output vmem_req_t                               vmem_req_o,
  input  logic                                    vmem_req_ready_i,
  input  vmem_rsp_t                               vmem_rsp_i,

  // FTQ PC lookup & commit retirement
  output logic [VELA_INT_ISSUE_W-1:0][VELA_FTQ_W-1:0]       ex_ftq_idx_o,
  output logic [VELA_INT_ISSUE_W-1:0][VELA_FETCH_OFF_W-1:0] ex_ftq_off_o,
  input  logic [VELA_INT_ISSUE_W-1:0][VELA_XLEN-1:0]        ex_pc_i,
  input  logic [VELA_INT_ISSUE_W-1:0][VELA_XLEN-1:0]        ex_pred_tgt_i,
  output logic [VELA_COMMIT_W-1:0][VELA_FTQ_W-1:0]          rob_ftq_idx_o,
  output logic [VELA_COMMIT_W-1:0][VELA_FETCH_OFF_W-1:0]    rob_ftq_off_o,
  input  logic [VELA_COMMIT_W-1:0][VELA_XLEN-1:0]           rob_pc_i,
  output logic [2:0]                                    commit_ftq_pop_cnt_o,

  // MemBlock Interface (Port 4: AGU0 + Port 8: AGU1 Load-Only)
  output mem_issue_t                              mem_issue_o,
  output logic [VELA_FTQ_W-1:0]                     mem_ftq_idx_o,
  output logic [VELA_FETCH_OFF_W-1:0]               mem_ftq_off_o,
  output mem_issue_t                              mem1_issue_o,
  output logic [VELA_FTQ_W-1:0]                     mem1_ftq_idx_o,
  output logic [VELA_FETCH_OFF_W-1:0]               mem1_ftq_off_o,
  output mem_std_t                                mem_std_o,
  output logic [VELA_ROB_W-1:0]                     rob_head_o,
  input  logic                                    mem_issue_ready_i,
  input  cdb_wb_t                                 mem_wb_i,
  input  logic                                    mem1_issue_ready_i,
  input  cdb_wb_t                                 mem1_wb_i,
  input  logic                                    std_done_valid_i,
  input  logic [VELA_ROB_W-1:0]                     std_done_rob_idx_i,
  input  logic                                    sq_empty_i,
  input  logic                                    mem_viol_valid_i,
  input  logic [VELA_ROB_W-1:0]                     mem_viol_rob_idx_i,
  output logic                                    mem_replay_o,
  output logic [VELA_XLEN-1:0]                      mem_replay_pc_o,
  output logic                                    commit_store_o,
  output logic [2:0]                              commit_store_cnt_o,
  output logic [VELA_SQ_W-1:0]                      commit_sq_idx_o,
  output logic                                    commit_load_o,
  output logic [2:0]                              commit_load_cnt_o,

  // Broadcasts back to Frontend / Mid-End / MemBlock
  output cdb_wb_t [VELA_CDB_W-1:0]                  cdb_wb_o,
  output cdb_wb_t [VELA_CDB_W-1:0]                  wake_wb_o,
  output bpu_wb_dig_t [VELA_WB_DIG_PORTS-1:0]       wb_dig_o,
  output br_redir_t                               br_redir_o,
  output br_redir_t                               br_redir2_o,
  output trap_flush_t                             trap_flush_o,
  output csr_live_t                               csr_live_o,

  // Commit reclaim to Rename
  output logic [VELA_COMMIT_W-1:0]                  commit_valid_o,
  output logic [VELA_COMMIT_W-1:0]                  commit_rd_en_o,
  output logic [VELA_COMMIT_W-1:0][1:0]             commit_rd_dom_o,
  output logic [VELA_COMMIT_W-1:0][VELA_AREG_W-1:0]   commit_arch_rd_o,
  output logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]    commit_pd_o,
  output logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0]    commit_old_pd_o,
  output logic [VELA_COMMIT_W-1:0]                  commit_is_move_elim_o,
  output logic [VELA_COMMIT_W-1:0]                  commit_is_aff_elim_o,
  output logic [VELA_COMMIT_W-1:0][11:0]            commit_aff_delta_o,
  output logic [VELA_COMMIT_W-1:0]                  commit_is_ham_sel_o,
  output logic [VELA_COMMIT_W-1:0]                  commit_is_dfg_pin_o,
  output logic                                    fuse_replay_suppress_o,

  // DFG Criticality v2: ROB-Head Stall Feedback to Rename
  output logic                                    crit_rob_upd_v_o,
  output logic [5:0]                              crit_rob_upd_sig_o,
  output logic                                    crit_rob_upd_inc_o,

  // RVFI 4-Wide Observation Output
  output rvfi_pkt_t [VELA_COMMIT_W-1:0]             rvfi_o
);
  logic [VELA_ROB_W-1:0] rob_head;
  logic [VELA_ROB_W-1:0] vpu_safe_rob;
  logic                flush_global;
  assign flush_global = trap_flush_o.flush_valid;
  assign rob_head_o   = rob_head;

  // --------------------------------------------------------------------------
  // 1. Split Issue Queues (INT0..3, MEM0, MEM1 [AGU1 Load-Only], FP)
  // --------------------------------------------------------------------------
  localparam bit IQ_COMB_WAKE = (CFG_PIPE_ISSUE != 2);
  localparam int CDB_MEM1     = VELA_CDB_W - 1;

  logic    iq0_v, iq1_v, iq2_v, iq3_v, iqm_v, iqm1_v, iqf_v, iqv_v;
  rn_uop_t iq0_uop, iq1_uop, iq2_uop, iq3_uop, iqm_uop, iqm1_uop, iqf_uop, iqv_uop;
  logic    iq1_rdy, iqm_rdy, iqm1_rdy, iqf_rdy, iqv_rdy;

  // Stage-2 Execute-Stage uops (direct from IQ in Mode 0, registered in Mode 1/2)
  logic    ex0_v, ex1_v, ex2_v, ex3_v, exm_v, exm1_v, exf_v;
  rn_uop_t ex0_uop, ex1_uop, ex2_uop, ex3_uop, exm_uop, exm1_uop, exf_uop;
  logic    ex1_mdu_fire;

  // M5A RV64FD FPU0 + FPU1 signals
  logic    fpu0_ready, fpu1_busy;
  cdb_wb_t fpu0_wb, fpu1_wb;

  // M14B RVV 1.0 VPU-128 signals (includes scalar u_fpu64 reuse handshake)
  logic        vpu_busy;
  cdb_wb_t     vpu_wb;
  logic        vpu_vtype_we, vpu_vl_we, vpu_vstart_we, vpu_vxsat_we, vpu_vxsat_wd;
  logic [63:0] vpu_vtype_wd, vpu_vl_wd, vpu_vstart_wd;
  logic        vfpu64_req_v, vfpu64_is_sp, vfpu64_ready, vfpu64_rsp_v;
  logic [5:0]  vfpu64_op;
  logic [2:0]  vfpu64_rm;
  logic [63:0] vfpu64_s1, vfpu64_s2, vfpu64_s3, vfpu64_rsp_data;
  logic [4:0]  vfpu64_rsp_fflags;
  logic [VELA_IQ_W-1:0] iqv_idx_unused;
  logic               iqv_sta_u, iqv_std_u;

  // MDU response signals (routed via dedicated CDB slot 5 -> zero collision with ALU1/BKU1!)
  logic                mdu_req_rdy;
  logic                mdu_div_busy;
  logic                mdu_mul_s1_busy;
  logic                mdu_rsp_v;
  logic [VELA_ROB_W-1:0] mdu_rsp_rob;
  logic [VELA_PRF_W-1:0] mdu_rsp_pd;
  logic                mdu_rsp_rden;
  logic [VELA_XLEN-1:0]  mdu_rsp_data;

  // Split-latency BKU64_pipe2 slow-op signals (AES/SM4/CLMUL: 2-cycle pipelined, 1 op/cyc!)
  logic                bku_is_slow;
  logic                iq1_is_bku_slow;
  logic                bku_slow_rsp_v;
  logic [VELA_ROB_W-1:0] bku_slow_rsp_rob;
  logic [VELA_PRF_W-1:0] bku_slow_rsp_pd;
  logic                bku_slow_rsp_rden;
  logic [VELA_XLEN-1:0]  bku_slow_rsp_data;

  // Helper: identify slow 2-cycle BKU ops (CLMUL*, AES64*, SM4*) at IS stage for early-wakeup gating
  function automatic logic is_bku_slow_op(input logic [5:0] op);
    case (op)
      BKU_CLMUL, BKU_CLMULH, BKU_CLMULR,
      BKU_AES64DS, BKU_AES64DSM, BKU_AES64ES, BKU_AES64ESM,
      BKU_AES64IM, BKU_AES64KS1I, BKU_AES64KS2,
      BKU_SM4ED, BKU_SM4KS: is_bku_slow_op = 1'b1;
      default:              is_bku_slow_op = 1'b0;
    endcase
  endfunction
  assign iq1_is_bku_slow = CFG_BKU_PIPE2 && (iq1_uop.fu_cat == FU_BKU) && is_bku_slow_op(iq1_uop.sub_op);

  // Issue-stage pipeline registers (used when CFG_PIPE_ISSUE != 0)
  localparam int MEM_IQ_IDX_W = 6; // Supports unified vela_iq_mem2p up to 64 entries (32/40E)
  logic                     iss0_v_q, iss1_v_q, iss2_v_q, iss3_v_q, issm_v_q, issm1_v_q, issf_v_q;
  rn_uop_t                  iss0_uop_q, iss1_uop_q, iss2_uop_q, iss3_uop_q, issm_uop_q, issm1_uop_q, issf_uop_q;
  logic [VELA_IQ_W-1:0]       iq0_idx_unused, iq1_idx_unused, iq2_idx_unused, iq3_idx_unused, iqf_idx_unused;
  logic [MEM_IQ_IDX_W-1:0]  iqm_idx, iqm1_idx;
  logic [MEM_IQ_IDX_W-1:0]  issm_iq_idx_q, issm1_iq_idx_q;
  logic                     iq_std_v, iss_std_v_q, ex_std_v;
  rn_uop_t                  iq_std_uop, iss_std_uop_q, ex_std_uop;
  logic                iq0_sta_u, iq0_std_u, iq1_sta_u, iq1_std_u;
  logic                iq2_sta_u, iq2_std_u, iq3_sta_u, iq3_std_u, iqf_sta_u, iqf_std_u;
  logic                iqm1_sta_u, iqm1_std_u;
  logic                iqm_is_sta_only, iqm_is_std_only;
  logic                issm_sta_only_q, issm_std_only_q;
  logic                exm_is_sta_only, exm_is_std_only;
  logic                exm_killed_now, exm1_killed_now;
  logic                issm_hold_v, issm1_hold_v;
  logic                issm_replay_v, issm1_replay_v;

  // Wakeup bus fed to all IQs and Rename (early-issue wakeup in Mode 2, WB wakeup in Mode 0/1)
  cdb_wb_t [VELA_CDB_W-1:0] iq_wake_bus;
  assign wake_wb_o = iq_wake_bus;

  // M3 True Parallel Dual-BRU: BRU0 (Port 0) and BRU1 (Port 1) resolve concurrently!
  logic block_br_iq1;
  assign block_br_iq1 = 1'b0;

  // Dual Speculative Load-Hit Early Wakeup + 256x2b L1 Hit Predictor + 1-Cycle Miss Cancel
  logic [255:0][1:0]   ld_hit_pred_q;
  logic [7:0]          ld0_pred_idx_c, ld1_pred_idx_c;
  logic                ld0_pred_hit_c, ld1_pred_hit_c;
  logic                ld0_issue_ok_c, ld1_issue_ok_c;
  logic                ld0_trn_v_q, ld1_trn_v_q;
  logic [VELA_PRF_W-1:0] ld0_trn_pd_q, ld1_trn_pd_q;
  logic [7:0]          ld0_trn_idx_q, ld1_trn_idx_q;
  logic                ld0_trn_hit_c, ld1_trn_hit_c;

  logic                spec_ld_fire_c;
  logic [VELA_PRF_W-1:0] spec_ld_wake_pd_c;
  logic                spec_ld_chk_v_q;
  logic [VELA_PRF_W-1:0] spec_ld_chk_pd_q;
  logic                spec_ld_hit_c;
  logic                spec_ld_cancel_c;

  logic                spec_ld1_fire_c;
  logic [VELA_PRF_W-1:0] spec_ld1_wake_pd_c;
  logic                spec_ld1_chk_v_q;
  logic [VELA_PRF_W-1:0] spec_ld1_chk_pd_q;
  logic                spec_ld1_hit_c;
  logic                spec_ld1_cancel_c;

  assign exm_killed_now    = br_redir_o.valid && br_redir_o.mispred &&
                             ((exm_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});
  assign exm1_killed_now   = br_redir_o.valid && br_redir_o.mispred &&
                             ((exm1_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});

  assign ld0_pred_idx_c    = {exm_uop.ftq_idx[4:0], exm_uop.ftq_offset};
  assign ld1_pred_idx_c    = {exm1_uop.ftq_idx[4:0], exm1_uop.ftq_offset};
  assign ld0_pred_hit_c    = !CFG_L1_HIT_PRED || ld_hit_pred_q[ld0_pred_idx_c][1];
  assign ld1_pred_hit_c    = !CFG_L1_HIT_PRED || ld_hit_pred_q[ld1_pred_idx_c][1];

  assign ld0_issue_ok_c    = CFG_SPEC_LD_WAKE && (CFG_PIPE_ISSUE == 2) &&
                             exm_v && exm_uop.is_load && !exm_uop.is_serial &&
                             exm_uop.rd_en && (exm_uop.rd_dom == REG_DOM_INT) &&
                             (exm_uop.pd != {VELA_PRF_W{1'b0}}) &&
                             mem_issue_ready_i && !flush_global && !exm_killed_now;
  assign spec_ld_fire_c    = ld0_issue_ok_c && ld0_pred_hit_c;
  assign spec_ld_wake_pd_c = (CFG_SPEC_LD_WAKE && (CFG_PIPE_ISSUE == 2)) ? exm_uop.pd : {VELA_PRF_W{1'b0}};

  assign spec_ld_hit_c     = (mem_wb_i.valid  && mem_wb_i.rd_en  && (mem_wb_i.rd_dom  == REG_DOM_INT) && (mem_wb_i.pd  == spec_ld_chk_pd_q)) ||
                             (mem1_wb_i.valid && mem1_wb_i.rd_en && (mem1_wb_i.rd_dom == REG_DOM_INT) && (mem1_wb_i.pd == spec_ld_chk_pd_q));
  assign spec_ld_cancel_c  = CFG_SPEC_LD_WAKE && (CFG_PIPE_ISSUE == 2) &&
                             spec_ld_chk_v_q && !spec_ld_hit_c;
  assign ld0_trn_hit_c     = (mem_wb_i.valid  && mem_wb_i.rd_en  && (mem_wb_i.rd_dom  == REG_DOM_INT) && (mem_wb_i.pd  == ld0_trn_pd_q)) ||
                             (mem1_wb_i.valid && mem1_wb_i.rd_en && (mem1_wb_i.rd_dom == REG_DOM_INT) && (mem1_wb_i.pd == ld0_trn_pd_q));

  assign ld1_issue_ok_c     = CFG_DUAL_LSU && CFG_SPEC_LD_WAKE && (CFG_PIPE_ISSUE == 2) &&
                              exm1_v && exm1_uop.is_load && !exm1_uop.is_serial &&
                              exm1_uop.rd_en && (exm1_uop.rd_dom == REG_DOM_INT) &&
                              (exm1_uop.pd != {VELA_PRF_W{1'b0}}) &&
                              mem1_issue_ready_i && !flush_global && !exm1_killed_now;
  assign spec_ld1_fire_c    = ld1_issue_ok_c && ld1_pred_hit_c;
  assign spec_ld1_wake_pd_c = (CFG_DUAL_LSU && CFG_SPEC_LD_WAKE && (CFG_PIPE_ISSUE == 2)) ? exm1_uop.pd : {VELA_PRF_W{1'b0}};

  assign spec_ld1_hit_c     = (mem1_wb_i.valid && mem1_wb_i.rd_en && (mem1_wb_i.rd_dom == REG_DOM_INT) && (mem1_wb_i.pd == spec_ld1_chk_pd_q)) ||
                              (mem_wb_i.valid  && mem_wb_i.rd_en  && (mem_wb_i.rd_dom  == REG_DOM_INT) && (mem_wb_i.pd  == spec_ld1_chk_pd_q));
  assign spec_ld1_cancel_c  = CFG_DUAL_LSU && CFG_SPEC_LD_WAKE && (CFG_PIPE_ISSUE == 2) &&
                              spec_ld1_chk_v_q && !spec_ld1_hit_c;
  assign ld1_trn_hit_c      = (mem1_wb_i.valid && mem1_wb_i.rd_en && (mem1_wb_i.rd_dom == REG_DOM_INT) && (mem1_wb_i.pd == ld1_trn_pd_q)) ||
                              (mem_wb_i.valid  && mem_wb_i.rd_en  && (mem_wb_i.rd_dom  == REG_DOM_INT) && (mem_wb_i.pd  == ld1_trn_pd_q));

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      spec_ld_chk_v_q   <= 1'b0;
      spec_ld_chk_pd_q  <= {VELA_PRF_W{1'b0}};
      spec_ld1_chk_v_q  <= 1'b0;
      spec_ld1_chk_pd_q <= {VELA_PRF_W{1'b0}};
      ld0_trn_v_q       <= 1'b0;
      ld0_trn_pd_q      <= {VELA_PRF_W{1'b0}};
      ld0_trn_idx_q     <= 8'd0;
      ld1_trn_v_q       <= 1'b0;
      ld1_trn_pd_q      <= {VELA_PRF_W{1'b0}};
      ld1_trn_idx_q     <= 8'd0;
      ld_hit_pred_q     <= {256{2'b11}};
    end else if (flush_global) begin
      spec_ld_chk_v_q   <= 1'b0;
      spec_ld_chk_pd_q  <= {VELA_PRF_W{1'b0}};
      spec_ld1_chk_v_q  <= 1'b0;
      spec_ld1_chk_pd_q <= {VELA_PRF_W{1'b0}};
      ld0_trn_v_q       <= 1'b0;
      ld1_trn_v_q       <= 1'b0;
    end else begin
      spec_ld_chk_v_q  <= spec_ld_fire_c;
      if (spec_ld_fire_c) begin
        spec_ld_chk_pd_q <= spec_ld_wake_pd_c;
      end
      spec_ld1_chk_v_q <= spec_ld1_fire_c;
      if (spec_ld1_fire_c) begin
        spec_ld1_chk_pd_q <= spec_ld1_wake_pd_c;
      end
      ld0_trn_v_q <= ld0_issue_ok_c;
      if (ld0_issue_ok_c) begin
        ld0_trn_pd_q  <= exm_uop.pd;
        ld0_trn_idx_q <= ld0_pred_idx_c;
      end
      ld1_trn_v_q <= ld1_issue_ok_c;
      if (ld1_issue_ok_c) begin
        ld1_trn_pd_q  <= exm1_uop.pd;
        ld1_trn_idx_q <= ld1_pred_idx_c;
      end
      if (CFG_L1_HIT_PRED) begin
        if (ld0_trn_v_q) begin
          if (ld0_trn_hit_c) begin
            if (ld_hit_pred_q[ld0_trn_idx_q] != 2'b11)
              ld_hit_pred_q[ld0_trn_idx_q] <= ld_hit_pred_q[ld0_trn_idx_q] + 2'd1;
          end else begin
            if (ld_hit_pred_q[ld0_trn_idx_q] != 2'b00)
              ld_hit_pred_q[ld0_trn_idx_q] <= ld_hit_pred_q[ld0_trn_idx_q] - 2'd1;
          end
        end
        if (ld1_trn_v_q && (!ld0_trn_v_q || (ld1_trn_idx_q != ld0_trn_idx_q))) begin
          if (ld1_trn_hit_c) begin
            if (ld_hit_pred_q[ld1_trn_idx_q] != 2'b11)
              ld_hit_pred_q[ld1_trn_idx_q] <= ld_hit_pred_q[ld1_trn_idx_q] + 2'd1;
          end else begin
            if (ld_hit_pred_q[ld1_trn_idx_q] != 2'b00)
              ld_hit_pred_q[ld1_trn_idx_q] <= ld_hit_pred_q[ld1_trn_idx_q] - 2'd1;
          end
        end
      end
    end
  end

  logic iss1_can_consume;
  assign iss1_can_consume = !iss1_v_q ||
                            (!((iss1_uop_q.fu_cat == FU_MDU) && !mdu_req_rdy) &&
                             !((iss1_uop_q.fu_cat == FU_BKU) && bku_is_slow && mdu_mul_s1_busy));

  logic issf_is_ds;
  logic issf_can_consume;
  assign issf_is_ds       = (issf_uop_q.sub_op == FPU_DIV) || (issf_uop_q.sub_op == FPU_SQRT);
  assign issf_can_consume = !issf_v_q || (!vfpu64_req_v && fpu0_ready && !(issf_is_ds && fpu1_busy));

  generate
    if (CFG_PIPE_ISSUE == 0) begin : gen_no_pipe_issue
      logic iqf_is_ds;
      assign iqf_is_ds       = (iqf_uop.sub_op == FPU_DIV) || (iqf_uop.sub_op == FPU_SQRT);
      assign iq1_rdy         = !((iq1_uop.fu_cat == FU_MDU) && !mdu_req_rdy) &&
                               !(iq1_is_bku_slow && mdu_mul_s1_busy);
      assign iqm_rdy         = mem_issue_ready_i;
      assign iqm1_rdy        = mem1_issue_ready_i;
      assign iqf_rdy         = !vfpu64_req_v && fpu0_ready && !(iqf_is_ds && fpu1_busy);
      assign issm_hold_v     = 1'b0;
      assign issm_replay_v   = 1'b0;
      assign issm_iq_idx_q   = {MEM_IQ_IDX_W{1'b0}};
      assign issm1_hold_v    = 1'b0;
      assign issm1_replay_v  = 1'b0;
      assign issm1_iq_idx_q  = {MEM_IQ_IDX_W{1'b0}};
      assign issm_sta_only_q = 1'b0;
      assign issm_std_only_q = 1'b0;
      assign ex_std_v        = iq_std_v;
      assign ex_std_uop      = iq_std_uop;
      assign iss_std_v_q     = 1'b0;
      assign iss_std_uop_q   = '0;
      assign ex0_v           = iq0_v;
      assign ex0_uop         = iq0_uop;
      assign ex1_v           = iq1_v && iq1_rdy;
      assign ex1_uop         = iq1_uop;
      assign ex2_v           = iq2_v;
      assign ex2_uop         = iq2_uop;
      assign ex3_v           = iq3_v;
      assign ex3_uop         = iq3_uop;
      assign exm_v           = iqm_v;
      assign exm_uop         = iqm_uop;
      assign exm1_v          = iqm1_v;
      assign exm1_uop        = iqm1_uop;
      assign exf_v           = iqf_v && !vfpu64_req_v && !(iqf_is_ds && fpu1_busy);
      assign exf_uop         = iqf_uop;
      assign exm_is_sta_only = iqm_is_sta_only;
      assign exm_is_std_only = iqm_is_std_only;
      assign ex1_mdu_fire    = iq1_v && iq1_rdy && (iq1_uop.fu_cat == FU_MDU);
      // Tie unused pipeline regs cleanly
      assign iss0_v_q        = 1'b0; assign iss0_uop_q  = '0;
      assign iss1_v_q        = 1'b0; assign iss1_uop_q  = '0;
      assign iss2_v_q        = 1'b0; assign iss2_uop_q  = '0;
      assign iss3_v_q        = 1'b0; assign iss3_uop_q  = '0;
      assign issm_v_q        = 1'b0; assign issm_uop_q  = '0;
      assign issm1_v_q       = 1'b0; assign issm1_uop_q = '0;
      assign issf_v_q        = 1'b0; assign issf_uop_q  = '0;
    end else begin : gen_pipe_issue
      assign issm_hold_v     = issm_v_q;
      assign issm_replay_v   = issm_v_q && !mem_issue_ready_i && !flush_global && !exm_killed_now;
      assign issm1_hold_v    = issm1_v_q;
      assign issm1_replay_v  = issm1_v_q && !mem1_issue_ready_i && !flush_global && !exm1_killed_now;

      assign iq1_rdy         = iss1_can_consume;
      assign iqm_rdy         = !issm_replay_v;
      assign iqm1_rdy        = !issm1_replay_v;
      assign iqf_rdy         = issf_can_consume;
      assign ex0_v           = iss0_v_q;
      assign ex0_uop         = iss0_uop_q;
      assign ex1_v           = iss1_v_q && iss1_can_consume;
      assign ex1_uop         = iss1_uop_q;
      assign ex2_v           = iss2_v_q;
      assign ex2_uop         = iss2_uop_q;
      assign ex3_v           = iss3_v_q;
      assign ex3_uop         = iss3_uop_q;
      assign exm_v           = issm_v_q;
      assign exm_uop         = issm_uop_q;
      assign exm1_v          = issm1_v_q;
      assign exm1_uop        = issm1_uop_q;
      assign exf_v           = issf_v_q && !vfpu64_req_v && !(issf_is_ds && fpu1_busy);
      assign exf_uop         = issf_uop_q;
      assign exm_is_sta_only = issm_sta_only_q;
      assign exm_is_std_only = issm_std_only_q;
      assign ex_std_v        = iss_std_v_q;
      assign ex_std_uop      = iss_std_uop_q;
      assign ex1_mdu_fire    = iss1_v_q && (iss1_uop_q.fu_cat == FU_MDU) && mdu_req_rdy;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          iss0_v_q <= 1'b0; iss1_v_q <= 1'b0; iss2_v_q <= 1'b0; iss3_v_q <= 1'b0; issm_v_q <= 1'b0; issm1_v_q <= 1'b0; issf_v_q <= 1'b0; iss_std_v_q <= 1'b0;
        end else if (flush_global) begin
          iss0_v_q <= 1'b0; iss1_v_q <= 1'b0; iss2_v_q <= 1'b0; iss3_v_q <= 1'b0; issm_v_q <= 1'b0; issm1_v_q <= 1'b0; issf_v_q <= 1'b0; iss_std_v_q <= 1'b0;
        end else begin
          logic br_mis;
          br_mis = br_redir_o.valid && br_redir_o.mispred;

          iss0_v_q <= iq0_v && !(br_mis && ((iq0_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
          iss2_v_q <= iq2_v && !(br_mis && ((iq2_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
          iss3_v_q <= iq3_v && !(br_mis && ((iq3_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
          iss_std_v_q <= iq_std_v && !(br_mis && ((iq_std_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));

          if (iss1_can_consume) begin
            iss1_v_q <= iq1_v && !(br_mis && ((iq1_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
          end else if (br_mis && ((iss1_uop_q.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}})) begin
            iss1_v_q <= 1'b0;
          end

          if (issf_can_consume) begin
            issf_v_q <= iqf_v && !(br_mis && ((iqf_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
          end else if (br_mis && ((issf_uop_q.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}})) begin
            issf_v_q <= 1'b0;
          end

          // Deadlock-free 1-slot replay: if MemBlock rejects EXM/EXM1, return to IQ_MEM/IQ_MEM1!
          if (issm_replay_v) begin
            issm_v_q <= 1'b0;
          end else begin
            issm_v_q <= iqm_v && !(br_mis && ((iqm_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
          end
          if (issm1_replay_v) begin
            issm1_v_q <= 1'b0;
          end else begin
            issm1_v_q <= iqm1_v && !(br_mis && ((iqm1_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
          end
        end
      end

      always_ff @(posedge clk_i) begin
        if (iq0_v) iss0_uop_q <= iq0_uop;
        if (iq2_v) iss2_uop_q <= iq2_uop;
        if (iq3_v) iss3_uop_q <= iq3_uop;
        if (iss1_can_consume) begin
          if (iq1_v) iss1_uop_q <= iq1_uop;
        end else if (br_redir_o.valid) begin
          iss1_uop_q.br_dep_mask <= iss1_uop_q.br_dep_mask & ~br_redir_o.clear_mask;
        end
        if (issf_can_consume) begin
          if (iqf_v) issf_uop_q <= iqf_uop;
        end else if (br_redir_o.valid) begin
          issf_uop_q.br_dep_mask <= issf_uop_q.br_dep_mask & ~br_redir_o.clear_mask;
        end
        if (!issm_replay_v && iqm_v) begin
          issm_uop_q      <= iqm_uop;
          issm_iq_idx_q   <= iqm_idx;
          issm_sta_only_q <= iqm_is_sta_only;
          issm_std_only_q <= iqm_is_std_only;
        end
        if (!issm1_replay_v && iqm1_v) begin
          issm1_uop_q    <= iqm1_uop;
          issm1_iq_idx_q <= iqm1_idx;
        end
        if (iq_std_v) begin
          iss_std_uop_q <= iq_std_uop;
        end
      end
    end
  endgenerate

  // Forward-declared ROB commit CSR writeback flag (assigned by u_rob below)
  logic                csr_wb_en;

  always_comb begin
    if (CFG_PIPE_ISSUE == 2) begin
      for (int c = 0; c < VELA_CDB_W; c++) iq_wake_bus[c] = '0;
      // Early issue-time wakeup for guaranteed 1-cycle Int ops!
      if (iq0_v && iq0_uop.rd_en && (iq0_uop.rd_dom == REG_DOM_INT)) begin
        iq_wake_bus[0].valid  = 1'b1;
        iq_wake_bus[0].rd_en  = 1'b1;
        iq_wake_bus[0].rd_dom = REG_DOM_INT;
        iq_wake_bus[0].pd     = iq0_uop.pd;
      end
      if (iq1_v && iq1_rdy && (iq1_uop.fu_cat != FU_MDU) && !iq1_is_bku_slow &&
          iq1_uop.rd_en && (iq1_uop.rd_dom == REG_DOM_INT)) begin
        iq_wake_bus[1].valid  = 1'b1;
        iq_wake_bus[1].rd_en  = 1'b1;
        iq_wake_bus[1].rd_dom = REG_DOM_INT;
        iq_wake_bus[1].pd     = iq1_uop.pd;
      end
      if (iq2_v && (iq2_uop.fu_cat == FU_ALU) && iq2_uop.rd_en && (iq2_uop.rd_dom == REG_DOM_INT)) begin
        iq_wake_bus[2].valid  = 1'b1;
        iq_wake_bus[2].rd_en  = 1'b1;
        iq_wake_bus[2].rd_dom = REG_DOM_INT;
        iq_wake_bus[2].pd     = iq2_uop.pd;
      end
      if (iq3_v && iq3_uop.rd_en && (iq3_uop.rd_dom == REG_DOM_INT)) begin
        iq_wake_bus[3].valid  = 1'b1;
        iq_wake_bus[3].rd_en  = 1'b1;
        iq_wake_bus[3].rd_dom = REG_DOM_INT;
        iq_wake_bus[3].pd     = iq3_uop.pd;
      end
      // Multi-cycle / variable-latency ops: MEM wakes on WB; Slow-BKU & MDU wake 1-cycle early
      // from their registered S1/S2 response ports (which latch unconditionally into wb5_q)!
      iq_wake_bus[4] = cdb_wb_o[4]; // MEM Load WB
      if (csr_wb_en) begin
        iq_wake_bus[5] = cdb_wb_o[5];
      end else if (bku_slow_rsp_v && bku_slow_rsp_rden && !flush_global) begin
        iq_wake_bus[5].valid  = 1'b1;
        iq_wake_bus[5].rd_en  = 1'b1;
        iq_wake_bus[5].rd_dom = REG_DOM_INT;
        iq_wake_bus[5].pd     = bku_slow_rsp_pd;
      end else if (mdu_rsp_v && mdu_rsp_rden && !flush_global) begin
        iq_wake_bus[5].valid  = 1'b1;
        iq_wake_bus[5].rd_en  = 1'b1;
        iq_wake_bus[5].rd_dom = REG_DOM_INT;
        iq_wake_bus[5].pd     = mdu_rsp_pd;
      end
      if (VELA_ENABLE_FPU) begin
        iq_wake_bus[6] = cdb_wb_o[6]; // FPU0 WB (FP or Int dest)
        iq_wake_bus[7] = cdb_wb_o[7]; // FPU1 (FDIV/FSQRT) WB
      end
      if (VELA_ENABLE_RVV) begin
        iq_wake_bus[8] = cdb_wb_o[8]; // VPU0 WB (vsetvl*/vmv.x.s/vfirst/vcpop/vfmv.f.s)
      end
      iq_wake_bus[CDB_MEM1] = cdb_wb_o[CDB_MEM1]; // MEM1 (AGU1 Load1) WB
    end else begin
      iq_wake_bus = cdb_wb_o;
    end
  end

  // M11 Track 3: 8-bit 1-bit Predicate Register File (P_RF) + IQ0 Wakeup
  logic [7:0] pred_val_q;
  logic       ham_pred_wake_v_c;
  logic [2:0] ham_pred_wake_pid_c;
  assign ham_pred_wake_v_c   = CFG_OP_HAMMOCK_PRED &&
                               ((CFG_PIPE_ISSUE == 2)
                                ? (iq0_v && (iq0_uop.ham_op == HAM_CMP_PRED))
                                : (ex0_v && (ex0_uop.ham_op == HAM_CMP_PRED) &&
                                   !(br_redir_o.valid && br_redir_o.mispred &&
                                     ((ex0_uop.br_dep_mask & br_redir_o.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}))));
  assign ham_pred_wake_pid_c = (CFG_PIPE_ISSUE == 2) ? iq0_uop.ham_pid : ex0_uop.ham_pid;

  localparam int INT01_E = CFG_ASYM_INT_IQ ? 32 : VELA_IQ_ENTRIES;
  localparam int INT23_E = CFG_ASYM_INT_IQ ? 16 : VELA_IQ_ENTRIES;
  localparam int INT23_W = CFG_ASYM_INT_IQ ? 4  : VELA_IQ_W;

  vela_iq #(
    .MY_IQ_SEL         (IQ_SEL_INT0),
    .SERIAL_BARRIER    (1'b0),
    .ENTRIES           (INT01_E),
    .IDX_W             (VELA_IQ_W),
    .COMB_WAKEUP       (IQ_COMB_WAKE),
    .CFG_PRIO_SCHED    (CFG_CONF_PRIO),
    .CFG_STA_STD_SPLIT (1'b0),
    .CFG_HAM_PRED_IQ   (CFG_OP_HAMMOCK_PRED)
  ) u_iq_int0 (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .flush_i               (flush_global),
    .br_redir_i            (br_redir_o),
    .rob_head_i            (rob_head),
    .sq_empty_i            (sq_empty_i),
    .block_div_i           (1'b0),
    .block_br_i            (1'b0),
    .disp_uop_i            (disp_uop_i),
    .free_cnt_o            (iq_int0_free_o),
    .cdb_wb_i              (iq_wake_bus),
    .spec_ld_wake_v_i      (spec_ld_fire_c),
    .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
    .spec_ld_cancel_i      (spec_ld_cancel_c),
    .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
    .spec_ld1_wake_v_i     (spec_ld1_fire_c),
    .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
    .spec_ld1_cancel_i     (spec_ld1_cancel_c),
    .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
    .ham_pred_wake_v_i     (ham_pred_wake_v_c),
    .ham_pred_wake_pid_i   (ham_pred_wake_pid_c),
    .issue_ready_i         (1'b1),
    .hold_valid_i          (1'b0),
    .hold_idx_i            ({VELA_IQ_W{1'b0}}),
    .hold_is_sta_only_i    (1'b0),
    .replay_valid_i        (1'b0),
    .replay_was_sta_only_i (1'b0),
    .issue_valid_o         (iq0_v),
    .issue_idx_o           (iq0_idx_unused),
    .issue_is_sta_only_o   (iq0_sta_u),
    .issue_is_std_only_o   (iq0_std_u),
    .issue_uop_o           (iq0_uop)
  );

  vela_iq #(
    .MY_IQ_SEL         (IQ_SEL_INT1),
    .SERIAL_BARRIER    (1'b0),
    .ENTRIES           (INT01_E),
    .IDX_W             (VELA_IQ_W),
    .COMB_WAKEUP       (IQ_COMB_WAKE),
    .CFG_PRIO_SCHED    (CFG_CONF_PRIO),
    .CFG_STA_STD_SPLIT (1'b0)
  ) u_iq_int1 (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .flush_i               (flush_global),
    .br_redir_i            (br_redir_o),
    .rob_head_i            (rob_head),
    .sq_empty_i            (sq_empty_i),
    .block_div_i           (mdu_div_busy),
    .block_br_i            (block_br_iq1),
    .disp_uop_i            (disp_uop_i),
    .free_cnt_o            (iq_int1_free_o),
    .cdb_wb_i              (iq_wake_bus),
    .spec_ld_wake_v_i      (spec_ld_fire_c),
    .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
    .spec_ld_cancel_i      (spec_ld_cancel_c),
    .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
    .spec_ld1_wake_v_i     (spec_ld1_fire_c),
    .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
    .spec_ld1_cancel_i     (spec_ld1_cancel_c),
    .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
    .ham_pred_wake_v_i     (1'b0),
    .ham_pred_wake_pid_i   (3'd0),
    .issue_ready_i         (iq1_rdy),
    .hold_valid_i          (1'b0),
    .hold_idx_i            ({VELA_IQ_W{1'b0}}),
    .hold_is_sta_only_i    (1'b0),
    .replay_valid_i        (1'b0),
    .replay_was_sta_only_i (1'b0),
    .issue_valid_o         (iq1_v),
    .issue_idx_o           (iq1_idx_unused),
    .issue_is_sta_only_o   (iq1_sta_u),
    .issue_is_std_only_o   (iq1_std_u),
    .issue_uop_o           (iq1_uop)
  );

  logic [INT23_W:0]   iq2_free_raw, iq3_free_raw;
  logic [INT23_W-1:0] iq2_idx_raw, iq3_idx_raw;

  vela_iq #(
    .MY_IQ_SEL         (IQ_SEL_INT2),
    .SERIAL_BARRIER    (1'b1),
    .ENTRIES           (INT23_E),
    .IDX_W             (INT23_W),
    .COMB_WAKEUP       (IQ_COMB_WAKE),
    .CFG_PRIO_SCHED    (CFG_CONF_PRIO),
    .CFG_STA_STD_SPLIT (1'b0)
  ) u_iq_int2 (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .flush_i               (flush_global),
    .br_redir_i            (br_redir_o),
    .rob_head_i            (rob_head),
    .sq_empty_i            (sq_empty_i),
    .block_div_i           (1'b0),
    .block_br_i            (1'b0),
    .disp_uop_i            (disp_uop_i),
    .free_cnt_o            (iq2_free_raw),
    .cdb_wb_i              (iq_wake_bus),
    .spec_ld_wake_v_i      (spec_ld_fire_c),
    .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
    .spec_ld_cancel_i      (spec_ld_cancel_c),
    .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
    .spec_ld1_wake_v_i     (spec_ld1_fire_c),
    .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
    .spec_ld1_cancel_i     (spec_ld1_cancel_c),
    .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
    .ham_pred_wake_v_i     (1'b0),
    .ham_pred_wake_pid_i   (3'd0),
    .issue_ready_i         (1'b1),
    .hold_valid_i          (1'b0),
    .hold_idx_i            ({INT23_W{1'b0}}),
    .hold_is_sta_only_i    (1'b0),
    .replay_valid_i        (1'b0),
    .replay_was_sta_only_i (1'b0),
    .issue_valid_o         (iq2_v),
    .issue_idx_o           (iq2_idx_raw),
    .issue_is_sta_only_o   (iq2_sta_u),
    .issue_is_std_only_o   (iq2_std_u),
    .issue_uop_o           (iq2_uop)
  );

  vela_iq #(
    .MY_IQ_SEL         (IQ_SEL_INT3),
    .SERIAL_BARRIER    (1'b0),
    .ENTRIES           (INT23_E),
    .IDX_W             (INT23_W),
    .COMB_WAKEUP       (IQ_COMB_WAKE),
    .CFG_PRIO_SCHED    (CFG_CONF_PRIO),
    .CFG_STA_STD_SPLIT (1'b0)
  ) u_iq_int3 (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .flush_i               (flush_global),
    .br_redir_i            (br_redir_o),
    .rob_head_i            (rob_head),
    .sq_empty_i            (sq_empty_i),
    .block_div_i           (1'b0),
    .block_br_i            (1'b0),
    .disp_uop_i            (disp_uop_i),
    .free_cnt_o            (iq3_free_raw),
    .cdb_wb_i              (iq_wake_bus),
    .spec_ld_wake_v_i      (spec_ld_fire_c),
    .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
    .spec_ld_cancel_i      (spec_ld_cancel_c),
    .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
    .spec_ld1_wake_v_i     (spec_ld1_fire_c),
    .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
    .spec_ld1_cancel_i     (spec_ld1_cancel_c),
    .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
    .ham_pred_wake_v_i     (1'b0),
    .ham_pred_wake_pid_i   (3'd0),
    .issue_ready_i         (1'b1),
    .hold_valid_i          (1'b0),
    .hold_idx_i            ({INT23_W{1'b0}}),
    .hold_is_sta_only_i    (1'b0),
    .replay_valid_i        (1'b0),
    .replay_was_sta_only_i (1'b0),
    .issue_valid_o         (iq3_v),
    .issue_idx_o           (iq3_idx_raw),
    .issue_is_sta_only_o   (iq3_sta_u),
    .issue_is_std_only_o   (iq3_std_u),
    .issue_uop_o           (iq3_uop)
  );

  generate
    if (INT23_W == VELA_IQ_W) begin : gen_iq23_eq
      assign iq_int2_free_o = iq2_free_raw;
      assign iq_int3_free_o = iq3_free_raw;
      assign iq2_idx_unused = iq2_idx_raw;
      assign iq3_idx_unused = iq3_idx_raw;
    end else begin : gen_iq23_ext
      assign iq_int2_free_o = {{(VELA_IQ_W-INT23_W){1'b0}}, iq2_free_raw};
      assign iq_int3_free_o = {{(VELA_IQ_W-INT23_W){1'b0}}, iq3_free_raw};
      assign iq2_idx_unused = {{(VELA_IQ_W-INT23_W){1'b0}}, iq2_idx_raw};
      assign iq3_idx_unused = {{(VELA_IQ_W-INT23_W){1'b0}}, iq3_idx_raw};
    end
  endgenerate

  // Memory Issue Queue: Unified 2-Port + Dedicated STD (M17D1) OR Legacy Split IQ_MEM + IQ_MEM1
  generate
    if (CFG_UNIFIED_MEM_IQ && CFG_DUAL_LSU) begin : gen_iq_mem_unified
      localparam int U_IDX_W = $clog2(CFG_MEM_IQ_ENTRIES);
      logic [U_IDX_W-1:0] iqm_idx_u, iqm1_idx_u;

      vela_iq_mem2p #(
        .MY_IQ_SEL         (IQ_SEL_MEM),
        .SERIAL_BARRIER    (1'b1),
        .ENTRIES           (CFG_MEM_IQ_ENTRIES),
        .IDX_W             (U_IDX_W),
        .COMB_WAKEUP       (IQ_COMB_WAKE),
        .CFG_STA_STD_SPLIT (CFG_STA_STD_SPLIT)
      ) u_iq_mem2p (
        .clk_i                  (clk_i),
        .rst_ni                 (rst_ni),
        .flush_i                (flush_global),
        .br_redir_i             (br_redir_o),
        .rob_head_i             (rob_head),
        .sq_empty_i             (sq_empty_i),
        .disp_uop_i             (disp_uop_i),
        .free_cnt_o             (iq_mem_free_o),
        .cdb_wb_i               (iq_wake_bus),
        .spec_ld_wake_v_i       (spec_ld_fire_c),
        .spec_ld_wake_pd_i      (spec_ld_wake_pd_c),
        .spec_ld_cancel_i       (spec_ld_cancel_c),
        .spec_ld_cancel_pd_i    (spec_ld_chk_pd_q),
        .spec_ld1_wake_v_i      (spec_ld1_fire_c),
        .spec_ld1_wake_pd_i     (spec_ld1_wake_pd_c),
        .spec_ld1_cancel_i      (spec_ld1_cancel_c),
        .spec_ld1_cancel_pd_i   (spec_ld1_chk_pd_q),
        .issue0_ready_i         (iqm_rdy),
        .hold0_valid_i          (issm_hold_v),
        .hold0_idx_i            (issm_iq_idx_q[U_IDX_W-1:0]),
        .hold0_is_sta_only_i    (issm_sta_only_q),
        .replay0_valid_i        (issm_replay_v),
        .replay0_was_sta_only_i (issm_sta_only_q),
        .issue0_valid_o         (iqm_v),
        .issue0_idx_o           (iqm_idx_u),
        .issue0_is_sta_only_o   (iqm_is_sta_only),
        .issue0_uop_o           (iqm_uop),
        .issue1_ready_i         (iqm1_rdy),
        .hold1_valid_i          (issm1_hold_v),
        .hold1_idx_i            (issm1_iq_idx_q[U_IDX_W-1:0]),
        .replay1_valid_i        (issm1_replay_v),
        .issue1_valid_o         (iqm1_v),
        .issue1_idx_o           (iqm1_idx_u),
        .issue1_uop_o           (iqm1_uop),
        .std_ready_i            (1'b1),
        .std_valid_o            (iq_std_v),
        .std_uop_o              (iq_std_uop)
      );
      if (U_IDX_W == MEM_IQ_IDX_W) begin : gen_uidx_eq
        assign iqm_idx  = iqm_idx_u;
        assign iqm1_idx = iqm1_idx_u;
      end else begin : gen_uidx_ext
        assign iqm_idx  = {{(MEM_IQ_IDX_W-U_IDX_W){1'b0}}, iqm_idx_u};
        assign iqm1_idx = {{(MEM_IQ_IDX_W-U_IDX_W){1'b0}}, iqm1_idx_u};
      end
      assign iqm_is_std_only = 1'b0;
      assign iq_mem1_free_o  = CFG_MEM_IQ_ENTRIES[VELA_IQ_W:0];
      assign iqm1_sta_u      = 1'b0;
      assign iqm1_std_u      = 1'b0;
    end else begin : gen_iq_mem_split
      logic [VELA_IQ_W-1:0] iqm_idx_s;
      vela_iq #(
        .MY_IQ_SEL         (IQ_SEL_MEM),
        .SERIAL_BARRIER    (1'b1),
        .COMB_WAKEUP       (IQ_COMB_WAKE),
        .CFG_PRIO_SCHED    (1'b0),
        .CFG_STA_STD_SPLIT (CFG_STA_STD_SPLIT)
      ) u_iq_mem (
        .clk_i                 (clk_i),
        .rst_ni                (rst_ni),
        .flush_i               (flush_global),
        .br_redir_i            (br_redir_o),
        .rob_head_i            (rob_head),
        .sq_empty_i            (sq_empty_i),
        .block_div_i           (1'b0),
        .block_br_i            (1'b0),
        .disp_uop_i            (disp_uop_i),
        .free_cnt_o            (iq_mem_free_o),
        .cdb_wb_i              (iq_wake_bus),
        .spec_ld_wake_v_i      (spec_ld_fire_c),
        .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
        .spec_ld_cancel_i      (spec_ld_cancel_c),
        .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
        .spec_ld1_wake_v_i     (spec_ld1_fire_c),
        .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
        .spec_ld1_cancel_i     (spec_ld1_cancel_c),
        .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
        .ham_pred_wake_v_i     (1'b0),
        .ham_pred_wake_pid_i   (3'd0),
        .issue_ready_i         (iqm_rdy),
        .hold_valid_i          (issm_hold_v),
        .hold_idx_i            (issm_iq_idx_q[VELA_IQ_W-1:0]),
        .hold_is_sta_only_i    (issm_sta_only_q),
        .replay_valid_i        (issm_replay_v),
        .replay_was_sta_only_i (issm_sta_only_q),
        .issue_valid_o         (iqm_v),
        .issue_idx_o           (iqm_idx_s),
        .issue_is_sta_only_o   (iqm_is_sta_only),
        .issue_is_std_only_o   (iqm_is_std_only),
        .issue_uop_o           (iqm_uop)
      );
      assign iqm_idx    = {{(MEM_IQ_IDX_W-VELA_IQ_W){1'b0}}, iqm_idx_s};
      assign iq_std_v   = 1'b0;
      assign iq_std_uop = '0;

      // Dedicated Load-Only Issue Queue (IQ_MEM1 -> Port 8 AGU1)
      if (CFG_DUAL_LSU) begin : gen_iq_mem1
        logic [VELA_IQ_W-1:0] iqm1_idx_s;
        vela_iq #(
          .MY_IQ_SEL         (IQ_SEL_MEM1),
          .SERIAL_BARRIER    (1'b0),
          .COMB_WAKEUP       (IQ_COMB_WAKE),
          .CFG_PRIO_SCHED    (CFG_CONF_PRIO && CFG_DFG_CRIT_V2),
          .CFG_STA_STD_SPLIT (1'b0)
        ) u_iq_mem1 (
          .clk_i                 (clk_i),
          .rst_ni                (rst_ni),
          .flush_i               (flush_global),
          .br_redir_i            (br_redir_o),
          .rob_head_i            (rob_head),
          .sq_empty_i            (sq_empty_i),
          .block_div_i           (1'b0),
          .block_br_i            (1'b0),
          .disp_uop_i            (disp_uop_i),
          .free_cnt_o            (iq_mem1_free_o),
          .cdb_wb_i              (iq_wake_bus),
          .spec_ld_wake_v_i      (spec_ld_fire_c),
          .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
          .spec_ld_cancel_i      (spec_ld_cancel_c),
          .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
          .spec_ld1_wake_v_i     (spec_ld1_fire_c),
          .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
          .spec_ld1_cancel_i     (spec_ld1_cancel_c),
          .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
          .ham_pred_wake_v_i     (1'b0),
          .ham_pred_wake_pid_i   (3'd0),
          .issue_ready_i         (iqm1_rdy),
          .hold_valid_i          (issm1_hold_v),
          .hold_idx_i            (issm1_iq_idx_q[VELA_IQ_W-1:0]),
          .hold_is_sta_only_i    (1'b0),
          .replay_valid_i        (issm1_replay_v),
          .replay_was_sta_only_i (1'b0),
          .issue_valid_o         (iqm1_v),
          .issue_idx_o           (iqm1_idx_s),
          .issue_is_sta_only_o   (iqm1_sta_u),
          .issue_is_std_only_o   (iqm1_std_u),
          .issue_uop_o           (iqm1_uop)
        );
        assign iqm1_idx = {{(MEM_IQ_IDX_W-VELA_IQ_W){1'b0}}, iqm1_idx_s};
      end else begin : gen_no_iq_mem1
        assign iq_mem1_free_o = VELA_IQ_ENTRIES[VELA_IQ_W:0];
        assign iqm1_v         = 1'b0;
        assign iqm1_uop       = '0;
        assign iqm1_idx       = {MEM_IQ_IDX_W{1'b0}};
        assign iqm1_sta_u     = 1'b0;
        assign iqm1_std_u     = 1'b0;
      end
    end
  endgenerate

  // M5A Floating-Point Issue Queue (16 entries -> FPU0 pipelined + FPU1 non-blocking FDIV/FSQRT)
  generate
    if (VELA_ENABLE_FPU) begin : gen_iq_fp
      vela_iq #(
        .MY_IQ_SEL         (IQ_SEL_FP),
        .SERIAL_BARRIER    (1'b0),
        .COMB_WAKEUP       (IQ_COMB_WAKE),
        .CFG_PRIO_SCHED    (1'b0),
        .CFG_STA_STD_SPLIT (1'b0)
      ) u_iq_fp (
        .clk_i                 (clk_i),
        .rst_ni                (rst_ni),
        .flush_i               (flush_global),
        .br_redir_i            (br_redir_o),
        .rob_head_i            (rob_head),
        .sq_empty_i            (sq_empty_i),
        .block_div_i           (fpu1_busy || (issf_v_q && issf_is_ds)),
        .block_br_i            (1'b0),
        .disp_uop_i            (disp_uop_i),
        .free_cnt_o            (iq_fp_free_o),
        .cdb_wb_i              (iq_wake_bus),
        .spec_ld_wake_v_i      (spec_ld_fire_c),
        .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
        .spec_ld_cancel_i      (spec_ld_cancel_c),
        .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
        .spec_ld1_wake_v_i     (spec_ld1_fire_c),
        .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
        .spec_ld1_cancel_i     (spec_ld1_cancel_c),
        .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
        .ham_pred_wake_v_i     (1'b0),
        .ham_pred_wake_pid_i   (3'd0),
        .issue_ready_i         (iqf_rdy),
        .hold_valid_i          (1'b0),
        .hold_idx_i            ({VELA_IQ_W{1'b0}}),
        .hold_is_sta_only_i    (1'b0),
        .replay_valid_i        (1'b0),
        .replay_was_sta_only_i (1'b0),
        .issue_valid_o         (iqf_v),
        .issue_idx_o           (iqf_idx_unused),
        .issue_is_sta_only_o   (iqf_sta_u),
        .issue_is_std_only_o   (iqf_std_u),
        .issue_uop_o           (iqf_uop)
      );
    end else begin : gen_no_iq_fp
      assign iq_fp_free_o   = VELA_IQ_ENTRIES[VELA_IQ_W:0];
      assign iqf_v          = 1'b0;
      assign iqf_uop        = '0;
      assign iqf_idx_unused = {VELA_IQ_W{1'b0}};
      assign iqf_sta_u      = 1'b0;
      assign iqf_std_u      = 1'b0;
    end
  endgenerate

  // M14B RVV 1.0 Vector Issue Queue (IQ_SEL_VEC, Zero-Bubble 1.00 op/cyc Non-Speculative Issue!)
  // M17D1: Dedicated STD shares VPU scalar rs2/fs1 read ports (0 extra PRF ports, 1-cycle VPU yield on collision)
  assign iqv_rdy = !vpu_busy && !flush_global && !(CFG_UNIFIED_MEM_IQ && CFG_STA_STD_SPLIT && ex_std_v);
  generate
    if (VELA_ENABLE_RVV) begin : gen_iq_vec
      vela_iq #(
        .MY_IQ_SEL         (IQ_SEL_VEC),
        .SERIAL_BARRIER    (1'b0),
        .COMB_WAKEUP       (IQ_COMB_WAKE),
        .CFG_PRIO_SCHED    (1'b0),
        .CFG_STA_STD_SPLIT (1'b0),
        .ROB_HEAD_ONLY     (1'b1)
      ) u_iq_vec (
        .clk_i                 (clk_i),
        .rst_ni                (rst_ni),
        .flush_i               (flush_global),
        .br_redir_i            (br_redir_o),
        .rob_head_i            (vpu_safe_rob),
        .sq_empty_i            (sq_empty_i),
        .block_div_i           (1'b0),
        .block_br_i            (1'b0),
        .disp_uop_i            (disp_uop_i),
        .free_cnt_o            (iq_vec_free_o),
        .cdb_wb_i              (iq_wake_bus),
        .spec_ld_wake_v_i      (spec_ld_fire_c),
        .spec_ld_wake_pd_i     (spec_ld_wake_pd_c),
        .spec_ld_cancel_i      (spec_ld_cancel_c),
        .spec_ld_cancel_pd_i   (spec_ld_chk_pd_q),
        .spec_ld1_wake_v_i     (spec_ld1_fire_c),
        .spec_ld1_wake_pd_i    (spec_ld1_wake_pd_c),
        .spec_ld1_cancel_i     (spec_ld1_cancel_c),
        .spec_ld1_cancel_pd_i  (spec_ld1_chk_pd_q),
        .ham_pred_wake_v_i     (1'b0),
        .ham_pred_wake_pid_i   (3'd0),
        .issue_ready_i         (iqv_rdy),
        .hold_valid_i          (1'b0),
        .hold_idx_i            ({VELA_IQ_W{1'b0}}),
        .hold_is_sta_only_i    (1'b0),
        .replay_valid_i        (1'b0),
        .replay_was_sta_only_i (1'b0),
        .issue_valid_o         (iqv_v),
        .issue_idx_o           (iqv_idx_unused),
        .issue_is_sta_only_o   (iqv_sta_u),
        .issue_is_std_only_o   (iqv_std_u),
        .issue_uop_o           (iqv_uop)
      );
    end else begin : gen_no_iq_vec
      assign iq_vec_free_o  = VELA_IQ_ENTRIES[VELA_IQ_W:0];
      assign iqv_v          = 1'b0;
      assign iqv_uop        = '0;
      assign iqv_idx_unused = {VELA_IQ_W{1'b0}};
      assign iqv_sta_u      = 1'b0;
      assign iqv_std_u      = 1'b0;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // 2. Dual-Domain Physical Register Files (Int 15R/CDB-W + Compact FP 5R/5W)
  //    Simulation adds 4 read ports for MOVE_ELIM RVFI observation (0 gates in RTL coding).
  // --------------------------------------------------------------------------
`ifdef VELA_NO_RVFI
  localparam int INT_PRF_RP = 15;
`else
  localparam int INT_PRF_RP = 15 + VELA_COMMIT_W;
`endif
  logic [INT_PRF_RP-1:0][VELA_PRF_W-1:0] prf_raddr;
  logic [INT_PRF_RP-1:0][VELA_XLEN-1:0]  prf_rdata;

  logic [VELA_COMMIT_W-1:0][VELA_PRF_W-1:0] rob_me_rvfi_pd;
  logic [VELA_COMMIT_W-1:0][VELA_XLEN-1:0]  rob_me_rvfi_data;

  logic [VELA_CDB_W-1:0]                prf_we;
  logic [VELA_CDB_W-1:0][VELA_PRF_W-1:0]  prf_waddr;
  logic [VELA_CDB_W-1:0][VELA_XLEN-1:0]   prf_wdata;

  // CSR writeback from ROB head uses CDB slot 5 (unused by AGU1 in M1)
  // (csr_wb_en declared above for early-wakeup arbitration)
  logic [VELA_PRF_W-1:0] csr_wb_pd;
  logic [VELA_XLEN-1:0]  csr_wb_data;

  assign prf_raddr[0]  = ex0_uop.ps1;
  assign prf_raddr[1]  = ex0_uop.ps2;
  assign prf_raddr[2]  = ex1_uop.ps1;
  assign prf_raddr[3]  = ex1_uop.ps2;
  assign prf_raddr[4]  = ex2_uop.ps1;
  assign prf_raddr[5]  = ex2_uop.ps2;
  assign prf_raddr[6]  = ex3_uop.ps1;
  assign prf_raddr[7]  = ex3_uop.ps2;
  assign prf_raddr[8]  = exm_uop.ps1;
  assign prf_raddr[9]  = exm_uop.ps2;
  assign prf_raddr[10] = exf_uop.ps1;  // Int rs1 for FCVT.F.I / FMV.F.X
  assign prf_raddr[11] = exm1_uop.ps1; // AGU1 Load-Only base register
  assign prf_raddr[12] = exm1_uop.ps2; // AGU1 Symmetric CSA-AGU index register
  assign prf_raddr[13] = iqv_uop.ps1;  // VPU-128 scalar Int rs1 (vsetvl*/OPIVX/OPMVX/VLSU base)
  assign prf_raddr[14] = (CFG_UNIFIED_MEM_IQ && CFG_STA_STD_SPLIT && ex_std_v)
                         ? ex_std_uop.ps2 : iqv_uop.ps2;  // Shared: M17D1 Dedicated STD rs2 / VPU scalar Int rs2
`ifdef VELA_NO_RVFI
  assign rob_me_rvfi_data = '0;
`else
  genvar gr;
  generate
    for (gr = 0; gr < VELA_COMMIT_W; gr++) begin : gen_me_rvfi_rp
      assign prf_raddr[15 + gr]   = rob_me_rvfi_pd[gr];
      assign rob_me_rvfi_data[gr] = prf_rdata[15 + gr];
    end
  endgenerate
`endif

  always_comb begin
    for (int c = 0; c < VELA_CDB_W; c++) begin
      prf_we[c]    = cdb_wb_o[c].valid && cdb_wb_o[c].rd_en && (cdb_wb_o[c].rd_dom == REG_DOM_INT);
      prf_waddr[c] = cdb_wb_o[c].pd;
      prf_wdata[c] = cdb_wb_o[c].data;
    end
  end

  vela_prf #(.RPORTS(INT_PRF_RP), .WPORTS(VELA_CDB_W), .ENTRIES(VELA_PRF_ENTRIES), .ZERO_REG(1'b1)) u_prf (
    .clk_i   (clk_i),
    .raddr_i (prf_raddr),
    .rdata_o (prf_rdata),
    .we_i    (prf_we),
    .waddr_i (prf_waddr),
    .wdata_i (prf_wdata)
  );

  // Compact Dedicated FP PRF: 160 x 64-bit, 5R (FPU rs1/rs2/rs3 + MEM0 + VPU fs1) / 5W (MEM0/FPU0/FPU1/MEM1/VPU)
  logic [4:0][VELA_FPRF_W-1:0] fprf_raddr;
  logic [4:0][VELA_XLEN-1:0]   fprf_rdata;
  logic [4:0]                fprf_we;
  logic [4:0][VELA_FPRF_W-1:0] fprf_waddr;
  logic [4:0][VELA_XLEN-1:0]   fprf_wdata;

  assign fprf_raddr[0] = exf_uop.ps1;
  assign fprf_raddr[1] = exf_uop.ps2;
  assign fprf_raddr[2] = exf_uop.ps3;
  assign fprf_raddr[3] = exm_uop.ps2; // FSW/FSD store data
  assign fprf_raddr[4] = (CFG_UNIFIED_MEM_IQ && CFG_STA_STD_SPLIT && ex_std_v)
                         ? ex_std_uop.ps2 : iqv_uop.ps1; // Shared: M17D1 Dedicated FP STD rs2 / VPU scalar FP fs1

  generate
    if (VELA_ENABLE_FPU) begin : gen_fprf_and_fpu
      always_comb begin
        fprf_we[0]    = cdb_wb_o[4].valid && cdb_wb_o[4].rd_en && (cdb_wb_o[4].rd_dom == REG_DOM_FP);
        fprf_waddr[0] = cdb_wb_o[4].pd;
        fprf_wdata[0] = cdb_wb_o[4].data;
        fprf_we[1]    = cdb_wb_o[6].valid && cdb_wb_o[6].rd_en && (cdb_wb_o[6].rd_dom == REG_DOM_FP);
        fprf_waddr[1] = cdb_wb_o[6].pd;
        fprf_wdata[1] = cdb_wb_o[6].data;
        fprf_we[2]    = cdb_wb_o[7].valid && cdb_wb_o[7].rd_en && (cdb_wb_o[7].rd_dom == REG_DOM_FP);
        fprf_waddr[2] = cdb_wb_o[7].pd;
        fprf_wdata[2] = cdb_wb_o[7].data;
        fprf_we[3]    = cdb_wb_o[CDB_MEM1].valid && cdb_wb_o[CDB_MEM1].rd_en && (cdb_wb_o[CDB_MEM1].rd_dom == REG_DOM_FP);
        fprf_waddr[3] = cdb_wb_o[CDB_MEM1].pd;
        fprf_wdata[3] = cdb_wb_o[CDB_MEM1].data;
        fprf_we[4]    = VELA_ENABLE_RVV && cdb_wb_o[8].valid && cdb_wb_o[8].rd_en && (cdb_wb_o[8].rd_dom == REG_DOM_FP);
        fprf_waddr[4] = cdb_wb_o[8].pd;
        fprf_wdata[4] = cdb_wb_o[8].data;
      end

      vela_prf #(.RPORTS(5), .WPORTS(5), .ENTRIES(VELA_FPRF_ENTRIES), .ZERO_REG(1'b0)) u_fprf (
        .clk_i   (clk_i),
        .raddr_i (fprf_raddr),
        .rdata_o (fprf_rdata),
        .we_i    (fprf_we),
        .waddr_i (fprf_waddr),
        .wdata_i (fprf_wdata)
      );

      logic [VELA_XLEN-1:0] fpu_rs1_mux;
      rn_uop_t            vfpu64_uop_c, fpu_uop_mux;
      logic               vfpu64_is_ds_c;
      assign fpu_rs1_mux    = (exf_uop.rs1_dom == REG_DOM_INT) ? prf_rdata[10] : fprf_rdata[0];
      assign vfpu64_is_ds_c = (vfpu64_op == FPU_DIV) || (vfpu64_op == FPU_SQRT);
      assign vfpu64_ready   = fpu0_ready && !(vfpu64_is_ds_c && fpu1_busy);

      always_comb begin
        vfpu64_uop_c           = '0;
        vfpu64_uop_c.valid     = vfpu64_req_v;
        vfpu64_uop_c.fu_cat    = FU_FPU;
        vfpu64_uop_c.sub_op    = vfpu64_op;
        vfpu64_uop_c.is_word32 = vfpu64_is_sp;
        vfpu64_uop_c.amo_op    = {1'b0, vfpu64_rm};
        vfpu64_uop_c.rd_dom    = REG_DOM_VEC; // Unique tag routing response back to VPU-128!
        fpu_uop_mux            = vfpu64_req_v ? vfpu64_uop_c : exf_uop;
      end

      vela_fpu64 u_fpu64 (
        .clk_i        (clk_i),
        .rst_ni       (rst_ni),
        .flush_i      (flush_global),
        .br_redir_i   (br_redir_o),
        .br_redir2_i  (br_redir2_o),
        .frm_i        (csr_live_o.frm),
        .req_valid_i  (vfpu64_req_v ? !(vfpu64_is_ds_c && fpu1_busy) : exf_v),
        .req_uop_i    (fpu_uop_mux),
        .rs1_data_i   (vfpu64_req_v ? vfpu64_s1 : fpu_rs1_mux),
        .rs2_data_i   (vfpu64_req_v ? vfpu64_s2 : fprf_rdata[1]),
        .rs3_data_i   (vfpu64_req_v ? vfpu64_s3 : fprf_rdata[2]),
        .fpu0_ready_o (fpu0_ready),
        .fpu1_busy_o  (fpu1_busy),
        .fpu0_wb_o    (fpu0_wb),
        .fpu1_wb_o    (fpu1_wb)
      );

      assign vfpu64_rsp_v      = (fpu0_wb.valid && (fpu0_wb.rd_dom == REG_DOM_VEC)) ||
                                 (fpu1_wb.valid && (fpu1_wb.rd_dom == REG_DOM_VEC));
      assign vfpu64_rsp_data   = (fpu1_wb.valid && (fpu1_wb.rd_dom == REG_DOM_VEC)) ? fpu1_wb.data   : fpu0_wb.data;
      assign vfpu64_rsp_fflags = (fpu1_wb.valid && (fpu1_wb.rd_dom == REG_DOM_VEC)) ? fpu1_wb.fflags : fpu0_wb.fflags;
    end else begin : gen_no_fprf_and_fpu
      assign fprf_rdata        = '0;
      assign fprf_we           = 5'd0;
      assign fprf_waddr        = '0;
      assign fprf_wdata        = '0;
      assign fpu0_ready        = 1'b1;
      assign fpu1_busy         = 1'b0;
      assign fpu0_wb           = '0;
      assign fpu1_wb           = '0;
      assign vfpu64_ready      = 1'b1;
      assign vfpu64_rsp_v      = 1'b0;
      assign vfpu64_rsp_data   = 64'd0;
      assign vfpu64_rsp_fflags = 5'd0;
    end
  endgenerate

  // M14B In-Core 128-bit Commercial RVV 1.0 + Operator-Algebra Vector Engine (VPU-128)
  generate
    if (VELA_ENABLE_RVV) begin : gen_vpu128
      logic [VELA_XLEN-1:0] vpu_rs1_mux;
      assign vpu_rs1_mux = (iqv_uop.rs1_dom == REG_DOM_FP) ? fprf_rdata[4] : prf_rdata[13];

      vela_vpu128 #(.CFG_VEC_DOT4(1'b1)) u_vpu128 (
        .clk_i                (clk_i),
        .rst_ni               (rst_ni),
        .flush_i              (flush_global),
        .req_valid_i          (iqv_v && iqv_rdy),
        .req_uop_i            (iqv_uop),
        .rs1_data_i           (vpu_rs1_mux),
        .rs2_data_i           (prf_rdata[14]),
        .sq_empty_i           (sq_empty_i),
        .busy_o               (vpu_busy),
        .vtype_i              (csr_live_o.vtype),
        .vl_i                 (csr_live_o.vl),
        .vstart_i             (csr_live_o.vstart),
        .vxrm_i               (csr_live_o.vxrm),
        .frm_i                (csr_live_o.frm),
        .vtype_we_o           (vpu_vtype_we),
        .vtype_wdata_o        (vpu_vtype_wd),
        .vl_we_o              (vpu_vl_we),
        .vl_wdata_o           (vpu_vl_wd),
        .vstart_we_o          (vpu_vstart_we),
        .vstart_wdata_o       (vpu_vstart_wd),
        .vxsat_we_o           (vpu_vxsat_we),
        .vxsat_wdata_o        (vpu_vxsat_wd),
        .vmem_req_valid_o     (vmem_req_o.valid),
        .vmem_req_we_o        (vmem_req_o.we),
        .vmem_req_vaddr_o     (vmem_req_o.vaddr),
        .vmem_req_size_o      (vmem_req_o.size),
        .vmem_req_wdata_o     (vmem_req_o.wdata),
        .vmem_req_ready_i     (vmem_req_ready_i),
        .vmem_rsp_valid_i     (vmem_rsp_i.valid),
        .vmem_rsp_rdata_i     (vmem_rsp_i.rdata),
        .vmem_rsp_exc_valid_i (vmem_rsp_i.exc_valid),
        .vmem_rsp_exc_code_i  (vmem_rsp_i.exc_code),
        .vmem_rsp_exc_tval_i  (vmem_rsp_i.exc_tval),
        .vmem_rsp_exc_tval2_i (vmem_rsp_i.exc_tval2),
        .vfpu64_req_valid_o   (vfpu64_req_v),
        .vfpu64_op_o          (vfpu64_op),
        .vfpu64_is_sp_o       (vfpu64_is_sp),
        .vfpu64_rm_o          (vfpu64_rm),
        .vfpu64_s1_o          (vfpu64_s1),
        .vfpu64_s2_o          (vfpu64_s2),
        .vfpu64_s3_o          (vfpu64_s3),
        .vfpu64_ready_i       (vfpu64_ready),
        .vfpu64_rsp_valid_i   (vfpu64_rsp_v),
        .vfpu64_rsp_data_i    (vfpu64_rsp_data),
        .vfpu64_rsp_fflags_i  (vfpu64_rsp_fflags),
        .wb_o                 (vpu_wb)
      );
    end else begin : gen_no_vpu128
      assign vpu_busy       = 1'b0;
      assign vpu_wb         = '0;
      assign vpu_vtype_we   = 1'b0; assign vpu_vtype_wd  = 64'd0;
      assign vpu_vl_we      = 1'b0; assign vpu_vl_wd     = 64'd0;
      assign vpu_vstart_we  = 1'b0; assign vpu_vstart_wd = 64'd0;
      assign vpu_vxsat_we   = 1'b0; assign vpu_vxsat_wd  = 1'b0;
      assign vmem_req_o     = '0;
      assign vfpu64_req_v   = 1'b0;
      assign vfpu64_op      = 6'd0;
      assign vfpu64_is_sp   = 1'b0;
      assign vfpu64_rm      = 3'd0;
      assign vfpu64_s1      = 64'd0;
      assign vfpu64_s2      = 64'd0;
      assign vfpu64_s3      = 64'd0;
    end
  endgenerate

  // FTQ PC lookups for INT0..INT3
  assign ex_ftq_idx_o[0] = ex0_uop.ftq_idx;
  assign ex_ftq_off_o[0] = ex0_uop.ftq_offset;
  assign ex_ftq_idx_o[1] = ex1_uop.ftq_idx;
  assign ex_ftq_off_o[1] = ex1_uop.ftq_offset;
  assign ex_ftq_idx_o[2] = ex2_uop.ftq_idx;
  assign ex_ftq_off_o[2] = ex2_uop.ftq_offset;
  assign ex_ftq_idx_o[3] = ex3_uop.ftq_idx;
  assign ex_ftq_off_o[3] = ex3_uop.ftq_offset;

  // --------------------------------------------------------------------------
  // 3. Execution Units (4x ALU64 + M11 Track 4 Compound DFG ALU, BRU64, BKU64, MDU64)
  // --------------------------------------------------------------------------
  function automatic logic [VELA_XLEN-1:0] eval_dfg_alu(
    input logic [2:0]          dfg_op,
    input logic [5:0]          alu_op,
    input logic                use_imm,
    input logic                is_word32,
    input logic [VELA_XLEN-1:0]  src1,
    input logic [VELA_XLEN-1:0]  src2,
    input logic [31:0]         imm32,
    input logic [16:0]         aux
  );
    logic [VELA_XLEN-1:0] imm_sext, imm12_sext, other, sh_val, t1, raw_res;
    logic [VELA_XLEN-1:0] op1_b, op2_b;
    logic [5:0]         shamt;
    logic [1:0]         sh_kind;
    logic               swap_sub, op1_is_imm_a;
    logic [2:0]         op1;
    imm_sext     = {{(VELA_XLEN-32){imm32[31]}}, imm32};
    imm12_sext   = {{(VELA_XLEN-12){aux[11]}}, aux[11:0]};
    shamt        = aux[5:0];
    sh_kind      = aux[7:6];
    swap_sub     = (dfg_op == DFG_SH_ALU) ? aux[8] : aux[15];
    op1          = aux[14:12];
    op1_is_imm_a = aux[16];
    other        = use_imm ? imm_sext : src2;

    if (sh_kind == 2'd0)      sh_val = src1 << shamt;
    else if (sh_kind == 2'd1) sh_val = src1 >> shamt;
    else                      sh_val = $unsigned($signed(src1) >>> shamt);

    if (dfg_op == DFG_SH_ALU) begin
      case (alu_op)
        ALU_ADD: raw_res = sh_val + other;
        ALU_SUB: raw_res = swap_sub ? (other - sh_val) : (sh_val - other);
        ALU_XOR: raw_res = sh_val ^ other;
        ALU_OR:  raw_res = sh_val | other;
        ALU_AND: raw_res = sh_val & other;
        default: raw_res = sh_val + other;
      endcase
    end else begin
      op1_b = (use_imm && !op1_is_imm_a) ? src2     : imm12_sext;
      op2_b = use_imm                    ? imm_sext : src2;
      case (op1)
        3'd0:    t1 = src1 + op1_b;
        3'd1:    t1 = src1 ^ op1_b;
        3'd2:    t1 = src1 | op1_b;
        3'd3:    t1 = src1 & op1_b;
        default: t1 = src1 - op1_b;
      endcase
      case (alu_op)
        ALU_ADD: raw_res = t1 + op2_b;
        ALU_SUB: raw_res = swap_sub ? (op2_b - t1) : (t1 - op2_b);
        ALU_XOR: raw_res = t1 ^ op2_b;
        ALU_OR:  raw_res = t1 | op2_b;
        ALU_AND: raw_res = t1 & op2_b;
        default: raw_res = t1 + op2_b;
      endcase
    end
    eval_dfg_alu = is_word32 ? {{32{raw_res[31]}}, raw_res[31:0]} : raw_res;
  endfunction

`ifndef VELA_NO_RVFI
  function automatic logic [VELA_XLEN-1:0] eval_dfg_alu_mid(
    input logic [2:0]          dfg_op,
    input logic                use_imm,
    input logic                is_word32,
    input logic [VELA_XLEN-1:0]  src1,
    input logic [VELA_XLEN-1:0]  src2,
    /* verilator lint_off UNUSED */
    input logic [16:0]         aux
    /* verilator lint_on UNUSED */
  );
    logic [VELA_XLEN-1:0] imm12_sext, op1_b, mid_raw;
    logic [5:0]         shamt;
    logic [1:0]         sh_kind;
    logic               op1_is_imm_a;
    logic [2:0]         op1;
    imm12_sext   = {{(VELA_XLEN-12){aux[11]}}, aux[11:0]};
    shamt        = aux[5:0];
    sh_kind      = aux[7:6];
    op1          = aux[14:12];
    op1_is_imm_a = aux[16];
    if (dfg_op == DFG_SH_ALU) begin
      if (sh_kind == 2'd0)      mid_raw = src1 << shamt;
      else if (sh_kind == 2'd1) mid_raw = src1 >> shamt;
      else                      mid_raw = $unsigned($signed(src1) >>> shamt);
    end else begin
      op1_b = (use_imm && !op1_is_imm_a) ? src2 : imm12_sext;
      case (op1)
        3'd0:    mid_raw = src1 + op1_b;
        3'd1:    mid_raw = src1 ^ op1_b;
        3'd2:    mid_raw = src1 | op1_b;
        3'd3:    mid_raw = src1 & op1_b;
        default: mid_raw = src1 - op1_b;
      endcase
    end
    eval_dfg_alu_mid = is_word32 ? {{32{mid_raw[31]}}, mid_raw[31:0]} : mid_raw;
  endfunction
`endif

  logic [VELA_XLEN-1:0] alu0_res, alu1_res, alu2_res, alu3_res;
  logic [VELA_XLEN-1:0] alu0_eff_res, alu1_eff_res, alu2_eff_res, alu3_eff_res;
  logic [VELA_XLEN-1:0] bku1_res;

  logic               bru0_taken, bru0_mispred, bru0_exc_v;
  logic [4:0]         bru0_exc_code;
  logic [VELA_XLEN-1:0] bru0_tgt, bru0_link;
  logic [2:0]         bru0_cfi_type;

  logic               bru1_taken, bru1_mispred, bru1_exc_v;
  logic [4:0]         bru1_exc_code;
  logic [VELA_XLEN-1:0] bru1_tgt, bru1_link;
  logic [2:0]         bru1_cfi_type;

  logic               ex0_is_fused_br;
  logic               ex0_is_aff_br;
  logic               ex0_is_dfg_br;
  logic               ex0_use_bru_csa;
  logic [5:0]         ex0_fused_alu_op;
  logic               ex0_fused_use_imm;
  logic               ex0_fused_br_s2;
  logic               ex0_fused_cmp_zero;
  assign ex0_is_fused_br    = (ex0_uop.fused_type == FUSE_ADDI_BR);
  assign ex0_is_aff_br      = (ex0_uop.fu_cat == FU_BRU) && ex0_uop.aff_br_en;
  assign ex0_is_dfg_br      = CFG_OP_DFG_FUSION && (ex0_uop.dfg_op == DFG_ALU_BR);
  assign ex0_use_bru_csa    = ex0_is_fused_br || ex0_is_aff_br || ex0_is_dfg_br;
  assign ex0_fused_alu_op   = ex0_is_aff_br ? ALU_ADD : ex0_uop.fused_hi20[17:12];
  assign ex0_fused_use_imm  = ex0_is_aff_br ? 1'b1 : ex0_uop.fused_hi20[18];
  assign ex0_fused_br_s2    = ex0_uop.fused_hi20[19];
  assign ex0_fused_cmp_zero = ex0_is_aff_br ? (ex0_uop.ps2 == {VELA_PRF_W{1'b0}})
                                            : (!ex0_fused_use_imm || (ex0_uop.ps2 == {VELA_PRF_W{1'b0}}));

  vela_alu64 u_alu0 (
    .alu_op_i    (ex0_use_bru_csa ? ex0_fused_alu_op : ex0_uop.sub_op),
    .is_word32_i (ex0_is_aff_br ? 1'b0 : ex0_uop.is_word32),
    .src1_i      (prf_rdata[0]),
    .src2_i      (prf_rdata[1]),
    .pc_i        (ex_pc_i[0]),
    .imm_i       (ex0_use_bru_csa ? {{20{ex0_uop.fused_hi20[11]}}, ex0_uop.fused_hi20[11:0]} : ex0_uop.imm),
    .use_imm_i   (ex0_use_bru_csa ? ex0_fused_use_imm : ex0_uop.use_imm),
    .res_o       (alu0_res)
  );

  vela_bru64 #(.CFG_FUSED_FAST_CMP(1'b1)) u_bru0 (
    .bru_op_i         (ex0_uop.sub_op),
    .is_rvc_i         (ex0_uop.is_rvc),
    .src1_i           (prf_rdata[0]),
    .src2_i           (prf_rdata[1]),
    .pc_i             (ex_pc_i[0]),
    .imm_i            (ex0_uop.imm),
    .pred_taken_i     (ex0_uop.pred_taken),
    .pred_target_i    (ex_pred_tgt_i[0]),
    .fused_en_i       (ex0_use_bru_csa),
    .fused_cmp_zero_i (ex0_fused_cmp_zero),
    .fused_br_s2_i    (ex0_fused_br_s2),
    .fused_word32_i   (ex0_is_aff_br ? 1'b0 : ex0_uop.is_word32),
    .fused_alu_op_i   (ex0_fused_alu_op),
    .fused_alu_imm_i  (ex0_uop.fused_hi20[11:0]),
    .fused_alu_res_i  (alu0_res),
    .taken_o          (bru0_taken),
    .mispred_o        (bru0_mispred),
    .target_pc_o      (bru0_tgt),
    .link_pc_o        (bru0_link),
    .cfi_type_o       (bru0_cfi_type),
    .exc_valid_o      (bru0_exc_v),
    .exc_code_o       (bru0_exc_code)
  );

  vela_alu64 u_alu1 (
    .alu_op_i    (ex1_uop.sub_op),
    .is_word32_i (ex1_uop.is_word32),
    .src1_i      (prf_rdata[2]),
    .src2_i      (prf_rdata[3]),
    .pc_i        (ex_pc_i[1]),
    .imm_i       (ex1_uop.imm),
    .use_imm_i   (ex1_uop.use_imm),
    .res_o       (alu1_res)
  );

  generate
    if (CFG_DUAL_BRU) begin : gen_dual_bru
      vela_bru64 #(.CFG_FUSED_FAST_CMP(1'b0)) u_bru1 (
        .bru_op_i         (ex1_uop.sub_op),
        .is_rvc_i         (ex1_uop.is_rvc),
        .src1_i           (prf_rdata[2]),
        .src2_i           (prf_rdata[3]),
        .pc_i             (ex_pc_i[1]),
        .imm_i            (ex1_uop.imm),
        .pred_taken_i     (ex1_uop.pred_taken),
        .pred_target_i    (ex_pred_tgt_i[1]),
        .fused_en_i       (1'b0),
        .fused_cmp_zero_i (1'b0),
        .fused_br_s2_i    (1'b0),
        .fused_word32_i   (1'b0),
        .fused_alu_op_i   (6'd0),
        .fused_alu_imm_i  (12'd0),
        .fused_alu_res_i  ({VELA_XLEN{1'b0}}),
        .taken_o          (bru1_taken),
        .mispred_o        (bru1_mispred),
        .target_pc_o      (bru1_tgt),
        .link_pc_o        (bru1_link),
        .cfi_type_o       (bru1_cfi_type),
        .exc_valid_o      (bru1_exc_v),
        .exc_code_o       (bru1_exc_code)
      );
    end else begin : gen_no_dual_bru
      assign bru1_taken    = 1'b0;
      assign bru1_mispred  = 1'b0;
      assign bru1_tgt      = {VELA_XLEN{1'b0}};
      assign bru1_link     = {VELA_XLEN{1'b0}};
      assign bru1_cfi_type = 3'd0;
      assign bru1_exc_v    = 1'b0;
      assign bru1_exc_code = 5'd0;
    end
  endgenerate

  generate
    if (CFG_BKU_PIPE2) begin : gen_bku_pipe2
      vela_bku64_pipe2 u_bku1 (
        .clk_i              (clk_i),
        .rst_ni             (rst_ni),
        .flush_i            (flush_global),
        .br_kill_i          (br_redir_o.valid && br_redir_o.mispred),
        .br_kill_mask_i     (br_redir_o.chkpt_mask),
        .br_clear_i         (br_redir_o.valid && (br_redir_o.clear_mask != {VELA_BR_MASK_W{1'b0}})),
        .br_clear_mask_i    (br_redir_o.clear_mask),
        .req_valid_i        (ex1_v && (ex1_uop.fu_cat == FU_BKU)),
        .bku_op_i           (ex1_uop.sub_op),
        .is_word32_i        (ex1_uop.is_word32),
        .use_imm_i          (ex1_uop.use_imm),
        .src1_i             (prf_rdata[2]),
        .src2_i             (prf_rdata[3]),
        .imm_i              (ex1_uop.imm),
        .rob_idx_i          (ex1_uop.rob_idx),
        .pd_i               (ex1_uop.pd),
        .rd_en_i            (ex1_uop.rd_en),
        .br_dep_mask_i      ((br_redir_o.valid && !br_redir_o.mispred)
                             ? (ex1_uop.br_dep_mask & ~br_redir_o.chkpt_mask)
                             : ex1_uop.br_dep_mask),
        .is_slow_o          (bku_is_slow),
        .fast_res_o         (bku1_res),
        .slow_rsp_valid_o   (bku_slow_rsp_v),
        .slow_rsp_rob_idx_o (bku_slow_rsp_rob),
        .slow_rsp_pd_o      (bku_slow_rsp_pd),
        .slow_rsp_rd_en_o   (bku_slow_rsp_rden),
        .slow_rsp_data_o    (bku_slow_rsp_data)
      );
    end else begin : gen_bku_comb
      assign bku_is_slow       = 1'b0;
      assign bku_slow_rsp_v    = 1'b0;
      assign bku_slow_rsp_rob  = {VELA_ROB_W{1'b0}};
      assign bku_slow_rsp_pd   = {VELA_PRF_W{1'b0}};
      assign bku_slow_rsp_rden = 1'b0;
      assign bku_slow_rsp_data = {VELA_XLEN{1'b0}};
      vela_bku64 #(
        .CFG_BKU_TREE (CFG_BKU_TREE)
      ) u_bku1 (
        .bku_op_i    (ex1_uop.sub_op),
        .is_word32_i (ex1_uop.is_word32),
        .use_imm_i   (ex1_uop.use_imm),
        .src1_i      (prf_rdata[2]),
        .src2_i      (prf_rdata[3]),
        .imm_i       (ex1_uop.imm),
        .res_o       (bku1_res)
      );
    end
  endgenerate

  vela_mdu64 #(
    .CFG_DIV_EARLY_OUT (CFG_DIV_EARLY_OUT)
  ) u_mdu1 (
    .clk_i           (clk_i),
    .rst_ni          (rst_ni),
    .flush_i         (flush_global),
    .br_kill_i       (br_redir_o.valid && br_redir_o.mispred),
    .br_kill_mask_i  (br_redir_o.chkpt_mask),
    .br_clear_i      (br_redir_o.valid && (br_redir_o.clear_mask != {VELA_BR_MASK_W{1'b0}})),
    .br_clear_mask_i (br_redir_o.clear_mask),
    .req_valid_i     (ex1_mdu_fire),
    .req_ready_o     (mdu_req_rdy),
    .div_busy_o      (mdu_div_busy),
    .mul_s1_busy_o   (mdu_mul_s1_busy),
    .wb_block_i      (bku_slow_rsp_v),
    .mdu_op_i        (ex1_uop.sub_op),
    .is_word32_i     (ex1_uop.is_word32),
    .src1_i          (prf_rdata[2]),
    .src2_i          (prf_rdata[3]),
    .rob_idx_i       (ex1_uop.rob_idx),
    .pd_i            (ex1_uop.pd),
    .rd_en_i         (ex1_uop.rd_en),
    .br_dep_mask_i   (br_redir_o.valid
                      ? (ex1_uop.br_dep_mask & ~br_redir_o.clear_mask)
                      : ex1_uop.br_dep_mask),
    .rsp_valid_o     (mdu_rsp_v),
    .rsp_rob_idx_o   (mdu_rsp_rob),
    .rsp_pd_o        (mdu_rsp_pd),
    .rsp_rd_en_o     (mdu_rsp_rden),
    .rsp_data_o      (mdu_rsp_data)
  );

  vela_alu64 u_alu2 (
    .alu_op_i    (ex2_uop.sub_op),
    .is_word32_i (ex2_uop.is_word32),
    .src1_i      (prf_rdata[4]),
    .src2_i      (prf_rdata[5]),
    .pc_i        (ex_pc_i[2]),
    .imm_i       (ex2_uop.imm),
    .use_imm_i   (ex2_uop.use_imm),
    .res_o       (alu2_res)
  );

  vela_alu64 u_alu3 (
    .alu_op_i    (ex3_uop.sub_op),
    .is_word32_i (ex3_uop.is_word32),
    .src1_i      (prf_rdata[6]),
    .src2_i      (prf_rdata[7]),
    .pc_i        (ex_pc_i[3]),
    .imm_i       (ex3_uop.imm),
    .use_imm_i   (ex3_uop.use_imm),
    .res_o       (alu3_res)
  );

  assign alu0_eff_res = ((CFG_OP_DFG_FUSION || CFG_DFG_DEAD_ELIM) && ((ex0_uop.dfg_op == DFG_SH_ALU) || (ex0_uop.dfg_op == DFG_ALU3_IMM)))
                        ? eval_dfg_alu(ex0_uop.dfg_op, ex0_uop.sub_op, ex0_uop.use_imm, ex0_uop.is_word32,
                                       prf_rdata[0], prf_rdata[1], ex0_uop.imm, ex0_uop.fused_hi20[16:0])
                        : alu0_res;
  assign alu1_eff_res = ((CFG_OP_DFG_FUSION || CFG_DFG_DEAD_ELIM) && ((ex1_uop.dfg_op == DFG_SH_ALU) || (ex1_uop.dfg_op == DFG_ALU3_IMM)))
                        ? eval_dfg_alu(ex1_uop.dfg_op, ex1_uop.sub_op, ex1_uop.use_imm, ex1_uop.is_word32,
                                       prf_rdata[2], prf_rdata[3], ex1_uop.imm, ex1_uop.fused_hi20[16:0])
                        : alu1_res;
  assign alu2_eff_res = ((CFG_OP_DFG_FUSION || CFG_DFG_DEAD_ELIM) && ((ex2_uop.dfg_op == DFG_SH_ALU) || (ex2_uop.dfg_op == DFG_ALU3_IMM)))
                        ? eval_dfg_alu(ex2_uop.dfg_op, ex2_uop.sub_op, ex2_uop.use_imm, ex2_uop.is_word32,
                                       prf_rdata[4], prf_rdata[5], ex2_uop.imm, ex2_uop.fused_hi20[16:0])
                        : alu2_res;
  assign alu3_eff_res = ((CFG_OP_DFG_FUSION || CFG_DFG_DEAD_ELIM) && ((ex3_uop.dfg_op == DFG_SH_ALU) || (ex3_uop.dfg_op == DFG_ALU3_IMM)))
                        ? eval_dfg_alu(ex3_uop.dfg_op, ex3_uop.sub_op, ex3_uop.use_imm, ex3_uop.is_word32,
                                       prf_rdata[6], prf_rdata[7], ex3_uop.imm, ex3_uop.fused_hi20[16:0])
                        : alu3_res;

  // MemBlock Issue Packet (Port 4: AGU0 + Port 8: AGU1 Symmetric CSA-AGU Load)
  assign mem_ftq_idx_o  = exm_uop.ftq_idx;
  assign mem_ftq_off_o  = exm_uop.ftq_offset;
  assign mem1_ftq_idx_o = exm1_uop.ftq_idx;
  assign mem1_ftq_off_o = exm1_uop.ftq_offset;
  always_comb begin
    mem_issue_o             = '0;
    mem_issue_o.valid       = exm_v;
    mem_issue_o.lsu_op      = exm_uop.sub_op;
    mem_issue_o.amo_op      = exm_uop.amo_op;
    mem_issue_o.is_word32   = exm_uop.is_word32;
    mem_issue_o.is_store    = exm_uop.is_store;
    mem_issue_o.is_load     = exm_uop.is_load;
    mem_issue_o.is_serial   = exm_uop.is_serial;
    mem_issue_o.rd_dom      = exm_uop.rd_dom;
    mem_issue_o.base_val    = prf_rdata[8];
    mem_issue_o.store_val   = (VELA_ENABLE_FPU && (exm_uop.rs2_dom == REG_DOM_FP)) ? fprf_rdata[3] : prf_rdata[9];
    mem_issue_o.imm         = exm_uop.imm;
    mem_issue_o.agu_mode    = ((exm_uop.fused_type == FUSE_CSA_AGU_LD) ||
                               (CFG_OP_DFG_FUSION && (exm_uop.dfg_op == DFG_CSA_LD))) ? 2'd1 :
                              (exm_uop.fused_type == FUSE_AUIPC_LD)                   ? 2'd2 :
                              (exm_uop.fused_type == FUSE_LUI_LD)                     ? 2'd3 : 2'd0;
    mem_issue_o.agu_shamt   = exm_uop.fused_hi20[1:0];
    mem_issue_o.agu_uw      = exm_uop.fused_hi20[2];
    mem_issue_o.rob_idx     = exm_uop.rob_idx;
    mem_issue_o.arch_rd     = exm_uop.arch_rd;
    mem_issue_o.pd          = exm_uop.pd;
    mem_issue_o.rd_en       = exm_uop.rd_en;
    mem_issue_o.is_sta_only = CFG_STA_STD_SPLIT && exm_is_sta_only;
    mem_issue_o.is_std_only = CFG_STA_STD_SPLIT && exm_is_std_only;
    mem_issue_o.lq_idx      = exm_uop.lq_idx;
    mem_issue_o.sq_idx      = exm_uop.sq_idx;
    mem_issue_o.br_dep_mask = br_redir_o.valid
                              ? (exm_uop.br_dep_mask & ~br_redir_o.clear_mask)
                              : exm_uop.br_dep_mask;

    mem1_issue_o             = '0;
    mem1_issue_o.valid       = CFG_DUAL_LSU && exm1_v;
    mem1_issue_o.lsu_op      = exm1_uop.sub_op;
    mem1_issue_o.amo_op      = exm1_uop.amo_op;
    mem1_issue_o.is_word32   = exm1_uop.is_word32;
    mem1_issue_o.is_store    = 1'b0;
    mem1_issue_o.is_load     = exm1_uop.is_load;
    mem1_issue_o.is_serial   = 1'b0;
    mem1_issue_o.rd_dom      = exm1_uop.rd_dom;
    mem1_issue_o.base_val    = prf_rdata[11];
    mem1_issue_o.store_val   = prf_rdata[12];
    mem1_issue_o.imm         = exm1_uop.imm;
    mem1_issue_o.agu_mode    = ((exm1_uop.fused_type == FUSE_CSA_AGU_LD) ||
                                (CFG_OP_DFG_FUSION && (exm1_uop.dfg_op == DFG_CSA_LD))) ? 2'd1 :
                               (exm1_uop.fused_type == FUSE_AUIPC_LD)                   ? 2'd2 :
                               (exm1_uop.fused_type == FUSE_LUI_LD)                     ? 2'd3 : 2'd0;
    mem1_issue_o.agu_shamt   = exm1_uop.fused_hi20[1:0];
    mem1_issue_o.agu_uw      = exm1_uop.fused_hi20[2];
    mem1_issue_o.rob_idx     = exm1_uop.rob_idx;
    mem1_issue_o.arch_rd     = exm1_uop.arch_rd;
    mem1_issue_o.pd          = exm1_uop.pd;
    mem1_issue_o.rd_en       = exm1_uop.rd_en;
    mem1_issue_o.lq_idx      = exm1_uop.lq_idx;
    mem1_issue_o.sq_idx      = exm1_uop.sq_idx;
    mem1_issue_o.br_dep_mask = br_redir_o.valid
                               ? (exm1_uop.br_dep_mask & ~br_redir_o.clear_mask)
                               : exm1_uop.br_dep_mask;

    mem_std_o             = '0;
    mem_std_o.valid       = CFG_UNIFIED_MEM_IQ && CFG_STA_STD_SPLIT && ex_std_v;
    mem_std_o.store_val   = (VELA_ENABLE_FPU && (ex_std_uop.rs2_dom == REG_DOM_FP))
                            ? fprf_rdata[4] : prf_rdata[14];
    mem_std_o.rob_idx     = ex_std_uop.rob_idx;
    mem_std_o.sq_idx      = ex_std_uop.sq_idx;
    mem_std_o.br_dep_mask = br_redir_o.valid
                            ? (ex_std_uop.br_dep_mask & ~br_redir_o.clear_mask)
                            : ex_std_uop.br_dep_mask;
  end

  // --------------------------------------------------------------------------
  // 4. EX -> WB Pipeline Registers (1-Cycle Execution Latency + True Parallel Dual-BRU)
  // --------------------------------------------------------------------------
  cdb_wb_t   wb0_q, wb1_q, wb2_q, wb3_q, wb5_q;
  br_redir_t br_redir_q;
  br_redir_t br_redir2_q;

  function automatic logic [VELA_ROB_W-1:0] rob_age(
    input logic [VELA_ROB_W-1:0] idx,
    input logic [VELA_ROB_W-1:0] hd
  );
    if (idx >= hd) rob_age = idx - hd;
    else           rob_age = idx + VELA_ROB_ENTRIES[VELA_ROB_W-1:0] - hd;
  endfunction

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wb0_q       <= '0;
      wb1_q       <= '0;
      wb2_q       <= '0;
      wb3_q       <= '0;
      wb5_q       <= '0;
      br_redir_q  <= '0;
      br_redir2_q <= '0;
      pred_val_q  <= 8'd0;
    end else if (flush_global) begin
      wb0_q       <= '0;
      wb1_q       <= '0;
      wb2_q       <= '0;
      wb3_q       <= '0;
      wb5_q       <= '0;
      br_redir_q  <= '0;
      br_redir2_q <= '0;
      pred_val_q  <= 8'd0;
    end else begin
      logic      b0_v, b1_v;
      br_redir_t b0_p, b1_p;

      b0_v = 1'b0;
      b1_v = 1'b0;
      b0_p = '0;
      b1_p = '0;

      // Port 0: ALU0 + BRU0 (+ M11 Track 3 HAM_CMP_PRED / HAM_SELECT)
      wb0_q <= '0;
      if (ex0_v && !(br_redir_q.valid && br_redir_q.mispred &&
                     ((ex0_uop.br_dep_mask & br_redir_q.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}))) begin
        wb0_q.valid   <= 1'b1;
        wb0_q.rob_idx <= ex0_uop.rob_idx;
        wb0_q.rd_en   <= ex0_uop.rd_en && !((ex0_uop.fu_cat == FU_BRU) && bru0_exc_v);
        wb0_q.rd_dom  <= ex0_uop.rd_dom;
        wb0_q.arch_rd <= ex0_uop.arch_rd;
        wb0_q.pd      <= ex0_uop.pd;
        if (CFG_OP_HAMMOCK_PRED && (ex0_uop.ham_op == HAM_CMP_PRED)) begin
          // Predicated branch compare: record 1-bit predicate into P_RF, NO br_redir squash!
          pred_val_q[ex0_uop.ham_pid] <= bru0_taken;
          wb0_q.data                  <= {{(VELA_XLEN-1){1'b0}}, bru0_taken};
        end else if (CFG_OP_HAMMOCK_PRED && (ex0_uop.ham_op == HAM_SELECT)) begin
          logic               p_taken;
          logic [VELA_XLEN-1:0] ham_nt_val;
          p_taken       = pred_val_q[ex0_uop.ham_pid];
          ham_nt_val    = ex0_uop.ham_use_imm ? {{(VELA_XLEN-32){ex0_uop.imm[31]}}, ex0_uop.imm} : prf_rdata[1];
          wb0_q.data    <= p_taken ? prf_rdata[0] : ham_nt_val;
          wb0_q.fflags  <= {4'd0, p_taken}; // Carries taken=skip flag to ROB (fflags_en=0!)
        end else if (ex0_uop.fu_cat == FU_BRU) begin
          wb0_q.data       <= ex0_is_fused_br ? alu0_res : bru0_link;
          wb0_q.exc_valid  <= bru0_exc_v;
          wb0_q.exc_code   <= bru0_exc_code;
          wb0_q.exc_tval   <= bru0_tgt;
          b0_v              = 1'b1;
          b0_p.valid        = 1'b1;
          b0_p.mispred      = bru0_mispred && !bru0_exc_v;
          b0_p.chkpt_id     = ex0_uop.chkpt_id;
          b0_p.chkpt_mask   = ({{(VELA_BR_MASK_W-1){1'b0}}, 1'b1} << ex0_uop.chkpt_id);
          b0_p.clear_mask   = (bru0_mispred && !bru0_exc_v) ? {VELA_BR_MASK_W{1'b0}} : b0_p.chkpt_mask;
          b0_p.rob_idx      = ex0_uop.rob_idx;
          b0_p.ftq_idx      = ex0_uop.ftq_idx;
          b0_p.ftq_offset   = ex0_uop.ftq_offset;
          b0_p.is_rvc       = ex0_uop.is_rvc;
          b0_p.cfi_type     = bru0_cfi_type;
          b0_p.actual_taken = bru0_taken;
          b0_p.target_pc    = bru0_tgt;
        end else begin
          wb0_q.data <= alu0_eff_res;
`ifndef VELA_NO_RVFI
          if (CFG_DFG_DEAD_ELIM && (ex0_uop.fused_type == FUSE_DFG_ALU)) begin
            wb0_q.exc_tval <= eval_dfg_alu_mid(ex0_uop.dfg_op, ex0_uop.use_imm, ex0_uop.is_word32,
                                               prf_rdata[0], prf_rdata[1], ex0_uop.fused_hi20[16:0]);
          end
`endif
        end
      end

      // Port 1: ALU1 + optional BRU1 + Fast-BKU64 (zero collision with MDU or Slow-BKU!)
      wb1_q <= '0;
      if (ex1_v && (ex1_uop.fu_cat != FU_MDU) && !((ex1_uop.fu_cat == FU_BKU) && bku_is_slow) &&
          !(br_redir_q.valid && br_redir_q.mispred &&
            ((ex1_uop.br_dep_mask & br_redir_q.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}))) begin
        wb1_q.valid   <= 1'b1;
        wb1_q.rob_idx <= ex1_uop.rob_idx;
        wb1_q.rd_en   <= ex1_uop.rd_en && !(CFG_DUAL_BRU && (ex1_uop.fu_cat == FU_BRU) && bru1_exc_v);
        wb1_q.rd_dom  <= ex1_uop.rd_dom;
        wb1_q.arch_rd <= ex1_uop.arch_rd;
        wb1_q.pd      <= ex1_uop.pd;
        if (CFG_DUAL_BRU && (ex1_uop.fu_cat == FU_BRU)) begin
          wb1_q.data       <= bru1_link;
          wb1_q.exc_valid  <= bru1_exc_v;
          wb1_q.exc_code   <= bru1_exc_code;
          wb1_q.exc_tval   <= bru1_tgt;
          b1_v              = 1'b1;
          b1_p.valid        = 1'b1;
          b1_p.mispred      = bru1_mispred && !bru1_exc_v;
          b1_p.chkpt_id     = ex1_uop.chkpt_id;
          b1_p.chkpt_mask   = ({{(VELA_BR_MASK_W-1){1'b0}}, 1'b1} << ex1_uop.chkpt_id);
          b1_p.clear_mask   = (bru1_mispred && !bru1_exc_v) ? {VELA_BR_MASK_W{1'b0}} : b1_p.chkpt_mask;
          b1_p.rob_idx      = ex1_uop.rob_idx;
          b1_p.ftq_idx      = ex1_uop.ftq_idx;
          b1_p.ftq_offset   = ex1_uop.ftq_offset;
          b1_p.is_rvc       = ex1_uop.is_rvc;
          b1_p.cfi_type     = bru1_cfi_type;
          b1_p.actual_taken = bru1_taken;
          b1_p.target_pc    = bru1_tgt;
        end else begin
          wb1_q.data <= (ex1_uop.fu_cat == FU_BKU) ? bku1_res : alu1_eff_res;
`ifndef VELA_NO_RVFI
          if (CFG_DFG_DEAD_ELIM && (ex1_uop.fused_type == FUSE_DFG_ALU)) begin
            wb1_q.exc_tval <= eval_dfg_alu_mid(ex1_uop.dfg_op, ex1_uop.use_imm, ex1_uop.is_word32,
                                               prf_rdata[2], prf_rdata[3], ex1_uop.fused_hi20[16:0]);
          end
`endif
        end
      end

      // 4-Case Older-First Arbitration for Dual-BRU (simultaneous BRU0 + BRU1 resolution!)
      br_redir_q  <= '0;
      br_redir2_q <= '0;
      if (b0_v && b1_v) begin
        logic b0_older;
        b0_older = (rob_age(b0_p.rob_idx, rob_head) < rob_age(b1_p.rob_idx, rob_head));
        if (!b0_p.mispred && !b1_p.mispred) begin
          // Case A: Both correct -> clear BOTH checkpoints & record both in ROB/FTQ
          br_redir_q            <= b0_p;
          br_redir_q.chkpt_mask <= b0_p.chkpt_mask | b1_p.chkpt_mask;
          br_redir_q.clear_mask <= b0_p.chkpt_mask | b1_p.chkpt_mask;
          br_redir2_q           <= b1_p;
        end else if (b0_older) begin
          if (b0_p.mispred) begin
            // Case B/C: Older BRU0 mispredicted -> squash younger BRU1
            br_redir_q  <= b0_p;
            br_redir2_q <= '0;
          end else begin
            // Case D: Older BRU0 correct, younger BRU1 mispredicted -> redirect BRU1 & clear BRU0 mask!
            br_redir_q            <= b1_p;
            br_redir_q.clear_mask <= b0_p.chkpt_mask;
            br_redir2_q           <= b0_p;
          end
        end else begin
          if (b1_p.mispred) begin
            // Case B/C: Older BRU1 mispredicted -> squash younger BRU0
            br_redir_q  <= b1_p;
            br_redir2_q <= '0;
          end else begin
            // Case D: Older BRU1 correct, younger BRU0 mispredicted -> redirect BRU0 & clear BRU1 mask!
            br_redir_q            <= b0_p;
            br_redir_q.clear_mask <= b1_p.chkpt_mask;
            br_redir2_q           <= b1_p;
          end
        end
      end else if (b0_v) begin
        br_redir_q <= b0_p;
      end else if (b1_v) begin
        br_redir_q <= b1_p;
      end

      // Dedicated Slow-Op writeback channel (Slow-BKU & MUL never collide since both launch on INT1;
      // DIV_DONE holds 1 cyc via wb_block_i; CSR flushes pipeline!)
      wb5_q <= '0;
      if (bku_slow_rsp_v) begin
        wb5_q.valid   <= 1'b1;
        wb5_q.rob_idx <= bku_slow_rsp_rob;
        wb5_q.rd_en   <= bku_slow_rsp_rden;
        wb5_q.rd_dom  <= bku_slow_rsp_rden ? REG_DOM_INT : REG_DOM_NONE;
        wb5_q.pd      <= bku_slow_rsp_pd;
        wb5_q.data    <= bku_slow_rsp_data;
      end else if (mdu_rsp_v) begin
        wb5_q.valid   <= 1'b1;
        wb5_q.rob_idx <= mdu_rsp_rob;
        wb5_q.rd_en   <= mdu_rsp_rden;
        wb5_q.rd_dom  <= mdu_rsp_rden ? REG_DOM_INT : REG_DOM_NONE;
        wb5_q.pd      <= mdu_rsp_pd;
        wb5_q.data    <= mdu_rsp_data;
      end

      // Port 2: ALU2 + CSR/SYS pass-through
      wb2_q <= '0;
      if (ex2_v && !(br_redir_q.valid && br_redir_q.mispred &&
                     ((ex2_uop.br_dep_mask & br_redir_q.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}))) begin
        wb2_q.valid   <= 1'b1;
        wb2_q.rob_idx <= ex2_uop.rob_idx;
        // CSR writes PRF at ROB head commit, NOT here!
        wb2_q.rd_en   <= (ex2_uop.fu_cat == FU_ALU) ? ex2_uop.rd_en : 1'b0;
        wb2_q.rd_dom  <= (ex2_uop.fu_cat == FU_ALU) ? ex2_uop.rd_dom : REG_DOM_NONE;
        wb2_q.arch_rd <= ex2_uop.arch_rd;
        wb2_q.pd      <= ex2_uop.pd;
        if (ex2_uop.fu_cat == FU_ALU) begin
          wb2_q.data <= alu2_eff_res;
`ifndef VELA_NO_RVFI
          if (CFG_DFG_DEAD_ELIM && (ex2_uop.fused_type == FUSE_DFG_ALU)) begin
            wb2_q.exc_tval <= eval_dfg_alu_mid(ex2_uop.dfg_op, ex2_uop.use_imm, ex2_uop.is_word32,
                                               prf_rdata[4], prf_rdata[5], ex2_uop.fused_hi20[16:0]);
          end
`endif
        end else if ((ex2_uop.fu_cat == FU_SYS) &&
                     ((ex2_uop.sub_op == SYS_SFENCE_VMA) || (ex2_uop.sub_op == SYS_HFENCE_VVMA))) begin
          // Pack {asid[15:0], 21'd0, vpn[26:0]} for SFENCE.VMA / HFENCE.VVMA at ROB head
          wb2_q.data <= {prf_rdata[5][15:0], 21'd0, prf_rdata[4][38:12]};
        end else if ((ex2_uop.fu_cat == FU_SYS) && (ex2_uop.sub_op == SYS_HFENCE_GVMA)) begin
          // Pack {2'b00, vmid[13:0], 19'd0, gvpn[28:0]} (rs1 holds gpa >> 2 -> gpa[40:12] = rs1[38:10])
          wb2_q.data <= {2'b00, prf_rdata[5][13:0], 19'd0, prf_rdata[4][38:10]};
        end else begin
          wb2_q.data <= prf_rdata[4];
        end
      end

      // Port 3: ALU3
      wb3_q <= '0;
      if (ex3_v && !(br_redir_q.valid && br_redir_q.mispred &&
                     ((ex3_uop.br_dep_mask & br_redir_q.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}))) begin
        wb3_q.valid   <= 1'b1;
        wb3_q.rob_idx <= ex3_uop.rob_idx;
        wb3_q.rd_en   <= ex3_uop.rd_en;
        wb3_q.rd_dom  <= ex3_uop.rd_dom;
        wb3_q.arch_rd <= ex3_uop.arch_rd;
        wb3_q.pd      <= ex3_uop.pd;
        wb3_q.data    <= alu3_eff_res;
`ifndef VELA_NO_RVFI
        if (CFG_DFG_DEAD_ELIM && (ex3_uop.fused_type == FUSE_DFG_ALU)) begin
          wb3_q.exc_tval <= eval_dfg_alu_mid(ex3_uop.dfg_op, ex3_uop.use_imm, ex3_uop.is_word32,
                                             prf_rdata[6], prf_rdata[7], ex3_uop.fused_hi20[16:0]);
        end
`endif
      end
    end
  end

  assign br_redir_o  = br_redir_q;
  assign br_redir2_o = br_redir2_q;

  // --------------------------------------------------------------------------
  // 4b. Whole-RF RUNLTS Writeback Digest (1-Cycle Flopped, Zero EX Critical Path)
  // --------------------------------------------------------------------------
  function automatic logic [VELA_WB_DIG_W-1:0] make_runlts_digest(input logic [63:0] val);
    logic       is_zero;
    logic       is_neg;
    logic       small_pos;
    logic       small_neg;
    logic [2:0] cls;
    is_zero   = (val == 64'd0);
    is_neg    = val[63];
    small_pos = (val[63:8] == 56'd0);
    small_neg = (val[63:8] == 56'hFF_FFFF_FFFF_FFFF);
    cls       = is_zero   ? 3'd0 :
                small_pos ? 3'd1 :
                small_neg ? 3'd2 :
                is_neg    ? 3'd3 :
                (val[63:32] == 32'd0) ? 3'd4 : 3'd5;
    make_runlts_digest = {cls[2:0], val[7:0] ^ val[15:8], val[0]};
  endfunction

  bpu_wb_dig_t [VELA_WB_DIG_PORTS-1:0] wb_dig_q;
  assign wb_dig_o = wb_dig_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wb_dig_q <= '0;
    end else if (flush_global) begin
      wb_dig_q <= '0;
    end else begin
      // Lane 0: Load writeback digest from MemBlock (prioritize #1 oldest Load port first!)
      wb_dig_q[0] <= '0;
      if (CFG_UNIFIED_MEM_IQ) begin
        if (mem1_wb_i.valid && mem1_wb_i.rd_en && (mem1_wb_i.rd_dom == REG_DOM_INT) &&
            (mem1_wb_i.arch_rd != 5'd0) && !mem1_wb_i.exc_valid) begin
          wb_dig_q[0].valid   <= 1'b1;
          wb_dig_q[0].is_load <= 1'b1;
          wb_dig_q[0].arch_rd <= mem1_wb_i.arch_rd;
          wb_dig_q[0].digest  <= make_runlts_digest(mem1_wb_i.data);
        end else if (mem_wb_i.valid && mem_wb_i.rd_en && (mem_wb_i.rd_dom == REG_DOM_INT) &&
                     (mem_wb_i.arch_rd != 5'd0) && !mem_wb_i.exc_valid) begin
          wb_dig_q[0].valid   <= 1'b1;
          wb_dig_q[0].is_load <= 1'b1;
          wb_dig_q[0].arch_rd <= mem_wb_i.arch_rd;
          wb_dig_q[0].digest  <= make_runlts_digest(mem_wb_i.data);
        end
      end else begin
        if (mem_wb_i.valid && mem_wb_i.rd_en && (mem_wb_i.rd_dom == REG_DOM_INT) &&
            (mem_wb_i.arch_rd != 5'd0) && !mem_wb_i.exc_valid) begin
          wb_dig_q[0].valid   <= 1'b1;
          wb_dig_q[0].is_load <= 1'b1;
          wb_dig_q[0].arch_rd <= mem_wb_i.arch_rd;
          wb_dig_q[0].digest  <= make_runlts_digest(mem_wb_i.data);
        end else if (mem1_wb_i.valid && mem1_wb_i.rd_en && (mem1_wb_i.rd_dom == REG_DOM_INT) &&
                     (mem1_wb_i.arch_rd != 5'd0) && !mem1_wb_i.exc_valid) begin
          wb_dig_q[0].valid   <= 1'b1;
          wb_dig_q[0].is_load <= 1'b1;
          wb_dig_q[0].arch_rd <= mem1_wb_i.arch_rd;
          wb_dig_q[0].digest  <= make_runlts_digest(mem1_wb_i.data);
        end
      end

      // Lane 1: Highest-priority integer writeback digest from Ports 0..3
      wb_dig_q[1] <= '0;
      if (wb0_q.valid && wb0_q.rd_en && (wb0_q.rd_dom == REG_DOM_INT) &&
          (wb0_q.arch_rd != 5'd0) && !wb0_q.exc_valid) begin
        wb_dig_q[1].valid   <= 1'b1;
        wb_dig_q[1].is_load <= 1'b0;
        wb_dig_q[1].arch_rd <= wb0_q.arch_rd;
        wb_dig_q[1].digest  <= make_runlts_digest(wb0_q.data);
      end else if (wb1_q.valid && wb1_q.rd_en && (wb1_q.rd_dom == REG_DOM_INT) &&
                   (wb1_q.arch_rd != 5'd0) && !wb1_q.exc_valid) begin
        wb_dig_q[1].valid   <= 1'b1;
        wb_dig_q[1].is_load <= 1'b0;
        wb_dig_q[1].arch_rd <= wb1_q.arch_rd;
        wb_dig_q[1].digest  <= make_runlts_digest(wb1_q.data);
      end else if (wb2_q.valid && wb2_q.rd_en && (wb2_q.rd_dom == REG_DOM_INT) &&
                   (wb2_q.arch_rd != 5'd0) && !wb2_q.exc_valid) begin
        wb_dig_q[1].valid   <= 1'b1;
        wb_dig_q[1].is_load <= 1'b0;
        wb_dig_q[1].arch_rd <= wb2_q.arch_rd;
        wb_dig_q[1].digest  <= make_runlts_digest(wb2_q.data);
      end else if (wb3_q.valid && wb3_q.rd_en && (wb3_q.rd_dom == REG_DOM_INT) &&
                   (wb3_q.arch_rd != 5'd0) && !wb3_q.exc_valid) begin
        wb_dig_q[1].valid   <= 1'b1;
        wb_dig_q[1].is_load <= 1'b0;
        wb_dig_q[1].arch_rd <= wb3_q.arch_rd;
        wb_dig_q[1].digest  <= make_runlts_digest(wb3_q.data);
      end
    end
  end

  // (Simultaneous BRU0 + BRU1 resolution is natively arbitrated above in M3 Dual-BRU!)

  // Assemble unified CDB bus (VELA_CDB_W = 6 in M1A/M2)
  always_comb begin
    for (int c = 0; c < VELA_CDB_W; c++) begin
      cdb_wb_o[c] = '0;
    end
    cdb_wb_o[0] = wb0_q;
    cdb_wb_o[1] = wb1_q;
    cdb_wb_o[2] = wb2_q;
    cdb_wb_o[3] = wb3_q;
    cdb_wb_o[4] = mem_wb_i;
    // Slot 5 carries ROB-head CSR PRF writeback (which flushes pipeline) OR MDU writeback!
    if (csr_wb_en) begin
      cdb_wb_o[5].valid  = 1'b1;
      cdb_wb_o[5].rd_en  = 1'b1;
      cdb_wb_o[5].rd_dom = REG_DOM_INT;
      cdb_wb_o[5].pd     = csr_wb_pd;
      cdb_wb_o[5].data   = csr_wb_data;
    end else begin
      cdb_wb_o[5] = wb5_q;
    end
    if (VELA_ENABLE_FPU) begin
      cdb_wb_o[6] = (fpu0_wb.valid && (fpu0_wb.rd_dom == REG_DOM_VEC)) ? '0 : fpu0_wb;
      cdb_wb_o[7] = (fpu1_wb.valid && (fpu1_wb.rd_dom == REG_DOM_VEC)) ? '0 : fpu1_wb;
    end
    if (VELA_ENABLE_RVV) begin
      cdb_wb_o[8] = vpu_wb;
    end
    cdb_wb_o[CDB_MEM1] = CFG_DUAL_LSU ? mem1_wb_i : '0;
  end

  // --------------------------------------------------------------------------
  // 5. CSR64 & ROB (96-Entry 4-Wide In-Order Commit)
  // --------------------------------------------------------------------------
  logic                csr_valid;
  logic [2:0]          csr_funct3;
  logic [11:0]         csr_addr;
  logic [VELA_XLEN-1:0]  csr_wdata;
  logic                csr_rs1_zero;
  logic                csr_rdata_unused;
  logic [VELA_XLEN-1:0]  csr_rdata;
  logic                csr_illegal;
  logic                csr_virt_insn;
  logic [2:0]          commit_cnt;
  logic                rob_fflags_we;
  logic [4:0]          rob_fflags_or;
  logic                rob_fp_dirty;
  logic                rob_vec_dirty;
  logic                trap_valid;
  logic                trap_is_intr;
  logic [4:0]          trap_cause;
  logic [VELA_XLEN-1:0]  trap_pc;
  logic [VELA_XLEN-1:0]  trap_tval;
  logic [VELA_XLEN-1:0]  trap_tval2;
  logic                trap_gva;
  logic                mret_valid;
  logic                sret_valid;
  logic [VELA_XLEN-1:0]  trap_target_pc;

  assign csr_rdata_unused = 1'b0;

  vela_csr64 u_csr64 (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .irq_meip_i       (irq_meip_i),
    .irq_mtip_i       (irq_mtip_i),
    .irq_msip_i       (irq_msip_i),
    .irq_seip_i       (irq_seip_i),
    .mtime_i          (mtime_i),
    .csr_valid_i      (csr_valid),
    .csr_funct3_i     (csr_funct3),
    .csr_addr_i       (csr_addr),
    .csr_wdata_i      (csr_wdata),
    .csr_rs1_zero_i   (csr_rs1_zero),
    .csr_rdata_o      (csr_rdata),
    .csr_illegal_o    (csr_illegal),
    .csr_virt_insn_o  (csr_virt_insn),
    .commit_cnt_i     (commit_cnt),
    .fflags_we_i      (rob_fflags_we),
    .fflags_or_i      (rob_fflags_or),
    .fp_dirty_i       (rob_fp_dirty),
    .vec_dirty_i      (rob_vec_dirty),
    .vtype_we_i       (vpu_vtype_we),
    .vtype_wdata_i    (vpu_vtype_wd),
    .vl_we_i          (vpu_vl_we),
    .vl_wdata_i       (vpu_vl_wd),
    .vstart_we_i      (vpu_vstart_we),
    .vstart_wdata_i   (vpu_vstart_wd),
    .vxsat_we_i       (vpu_vxsat_we),
    .vxsat_wdata_i    (vpu_vxsat_wd),
    .trap_valid_i     (trap_valid),
    .trap_is_intr_i   (trap_is_intr),
    .trap_cause_i     (trap_cause),
    .trap_pc_i        (trap_pc),
    .trap_tval_i      (trap_tval),
    .trap_tval2_i     (trap_tval2),
    .trap_gva_i       (trap_gva),
    .mret_valid_i     (mret_valid),
    .sret_valid_i     (sret_valid),
    .trap_target_pc_o (trap_target_pc),
    .csr_live_o       (csr_live_o)
  );

  // Feed CDB slots 0..5 to ROB (exclude CSR writeback when csr_wb_en, keep MDU wb5_q!)
  cdb_wb_t [VELA_CDB_W-1:0] rob_cdb_in;
  always_comb begin
    rob_cdb_in    = cdb_wb_o;
    rob_cdb_in[5] = csr_wb_en ? '0 : wb5_q;
  end

  vela_rob u_rob (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .disp_uop_i           (disp_uop_i),
    .free_cnt_o           (rob_free_o),
    .rob_head_o           (rob_head),
    .rob_tail_o           (rob_tail_o),
    .vpu_safe_rob_o       (vpu_safe_rob),
    .cdb_wb_i             (rob_cdb_in),
    .br_redir_i           (br_redir_o),
    .br_redir2_i          (br_redir2_o),
    .sq_empty_i           (sq_empty_i),
    .vpu_busy_i           (vpu_busy),
    .vpu_wb_valid_i       (vpu_wb.valid),
    .vpu_wb_exc_i         (vpu_wb.exc_valid),
    .vpu_wb_rob_idx_i     (vpu_wb.rob_idx),
    .mem_viol_valid_i     (mem_viol_valid_i),
    .mem_viol_rob_idx_i   (mem_viol_rob_idx_i),
    .std_done_valid_i     (std_done_valid_i),
    .std_done_rob_idx_i   (std_done_rob_idx_i),
    .mem_replay_o         (mem_replay_o),
    .mem_replay_pc_o      (mem_replay_pc_o),
    .commit_store_o       (commit_store_o),
    .commit_store_cnt_o   (commit_store_cnt_o),
    .commit_sq_idx_o      (commit_sq_idx_o),
    .commit_load_o        (commit_load_o),
    .commit_load_cnt_o    (commit_load_cnt_o),
    .ftq_idx_o            (rob_ftq_idx_o),
    .ftq_off_o            (rob_ftq_off_o),
    .rob_pc_i             (rob_pc_i),
    .commit_ftq_pop_cnt_o (commit_ftq_pop_cnt_o),
    .csr_live_i           (csr_live_o),
    .csr_rdata_i          (csr_rdata),
    .csr_illegal_i        (csr_illegal),
    .csr_virt_insn_i      (csr_virt_insn),
    .trap_target_pc_i     (trap_target_pc),
    .csr_valid_o          (csr_valid),
    .csr_funct3_o         (csr_funct3),
    .csr_addr_o           (csr_addr),
    .csr_wdata_o          (csr_wdata),
    .csr_rs1_zero_o       (csr_rs1_zero),
    .csr_wb_en_o          (csr_wb_en),
    .csr_wb_pd_o          (csr_wb_pd),
    .csr_wb_data_o        (csr_wb_data),
    .commit_cnt_o         (commit_cnt),
    .fflags_we_o          (rob_fflags_we),
    .fflags_or_o          (rob_fflags_or),
    .fp_dirty_o           (rob_fp_dirty),
    .vec_dirty_o          (rob_vec_dirty),
    .trap_valid_o         (trap_valid),
    .trap_is_intr_o       (trap_is_intr),
    .trap_cause_o         (trap_cause),
    .trap_pc_o            (trap_pc),
    .trap_tval_o          (trap_tval),
    .trap_tval2_o         (trap_tval2),
    .trap_gva_o           (trap_gva),
    .mret_valid_o         (mret_valid),
    .sret_valid_o         (sret_valid),
    .trap_flush_o         (trap_flush_o),
    .commit_valid_o        (commit_valid_o),
    .commit_rd_en_o        (commit_rd_en_o),
    .commit_rd_dom_o       (commit_rd_dom_o),
    .commit_arch_rd_o      (commit_arch_rd_o),
    .commit_pd_o           (commit_pd_o),
    .commit_old_pd_o       (commit_old_pd_o),
    .commit_is_move_elim_o (commit_is_move_elim_o),
    .commit_is_aff_elim_o  (commit_is_aff_elim_o),
    .commit_aff_delta_o    (commit_aff_delta_o),
    .commit_is_ham_sel_o   (commit_is_ham_sel_o),
    .commit_is_dfg_pin_o   (commit_is_dfg_pin_o),
    .fuse_replay_suppress_o(fuse_replay_suppress_o),
    .me_rvfi_pd_o          (rob_me_rvfi_pd),
    .me_rvfi_data_i        (rob_me_rvfi_data),
    .crit_rob_upd_v_o      (crit_rob_upd_v_o),
    .crit_rob_upd_sig_o    (crit_rob_upd_sig_o),
    .crit_rob_upd_inc_o    (crit_rob_upd_inc_o),
    .rvfi_o                (rvfi_o)
  );

  wire unused_be_ok = (^ex_pred_tgt_i[3:1]) ^ (^iq0_uop) ^ (^iq1_uop) ^ (^iq2_uop) ^ (^iq3_uop) ^ (^iqm_uop) ^ (^iqm1_uop) ^ (^iqf_uop) ^ (^iqv_uop) ^
                      (^ex0_uop) ^ (^ex1_uop) ^ (^ex2_uop) ^ (^ex3_uop) ^ (^exm_uop) ^ (^exm1_uop) ^ (^exf_uop) ^
                      iss0_v_q ^ iss1_v_q ^ iss2_v_q ^ iss3_v_q ^ issm_v_q ^ issm1_v_q ^ issf_v_q ^
                      iq_std_v ^ iss_std_v_q ^ ex_std_v ^ (^iq_std_uop) ^ (^iss_std_uop_q) ^ (^ex_std_uop) ^
                      (^iss0_uop_q) ^ (^iss1_uop_q) ^ (^iss2_uop_q) ^ (^iss3_uop_q) ^ (^issm_uop_q) ^ (^issm1_uop_q) ^ (^issf_uop_q) ^
                      (^iq0_idx_unused) ^ (^iq1_idx_unused) ^ (^iq2_idx_unused) ^ (^iq3_idx_unused) ^ (^iqf_idx_unused) ^ (^iqv_idx_unused) ^
                      (^iqm_idx) ^ (^iqm1_idx) ^ iqm1_rdy ^ (^issm_iq_idx_q) ^ (^issm1_iq_idx_q) ^ issm1_hold_v ^ issm1_replay_v ^
                      iss1_can_consume ^ issf_can_consume ^ (^rob_me_rvfi_pd) ^ (^rob_me_rvfi_data) ^
                      iq0_sta_u ^ iq0_std_u ^ iq1_sta_u ^ iq1_std_u ^ iqv_sta_u ^ iqv_std_u ^
                      iq2_sta_u ^ iq2_std_u ^ iq3_sta_u ^ iq3_std_u ^ iqm1_sta_u ^ iqm1_std_u ^ iqf_sta_u ^ iqf_std_u ^
                      iqm_is_sta_only ^ iqm_is_std_only ^ issm_sta_only_q ^ issm_std_only_q ^
                      exm_is_sta_only ^ exm_is_std_only ^ csr_rdata_unused ^
                      (^fprf_raddr) ^ (^fprf_rdata) ^ (^fprf_we) ^ (^fprf_waddr) ^ (^fprf_wdata) ^
                      bru1_taken ^ bru1_mispred ^ bru1_exc_v ^ (^bru1_exc_code) ^ (^bru1_tgt) ^ (^bru1_link) ^ (^bru1_cfi_type) ^
                      (^pred_val_q) ^ ham_pred_wake_v_c ^ (^ham_pred_wake_pid_c);
endmodule

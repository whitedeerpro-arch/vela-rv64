// SPDX-License-Identifier: MIT
// Vela-RV64 Parameterized Split Issue Queue (IQ, 16 entries)
// - Accepts up to VELA_DISPATCH_W entries/cycle matching MY_IQ_SEL
// - Age-matrix oldest-ready selection via vela_age_select
// - Full VELA_CDB_W writeback wakeup + 1-cycle speculative branch-mask squash
// - SERIAL_BARRIER enforcement for CSR/SYS/FENCE and AMO/LR/SC ordering

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_iq #(
  parameter logic [2:0] MY_IQ_SEL         = IQ_SEL_INT0,
  parameter bit         SERIAL_BARRIER    = 1'b0,
  parameter int         ENTRIES           = VELA_IQ_ENTRIES,
  parameter int         IDX_W             = VELA_IQ_W,
  parameter bit         COMB_WAKEUP       = 1'b1,
  parameter bit         CFG_PRIO_SCHED    = 1'b0,
  parameter bit         CFG_STA_STD_SPLIT = 1'b0,
  parameter bit         CFG_HAM_PRED_IQ   = 1'b0,
  parameter bit         ROB_HEAD_ONLY     = 1'b0
) (
  input  logic                            clk_i,
  input  logic                            rst_ni,
  input  logic                            flush_i,
  input  br_redir_t                       br_redir_i,

  // ROB head & SQ empty for serializing instructions + optional DIV/BRU busy masks
  input  logic [VELA_ROB_W-1:0]             rob_head_i,
  input  logic                            sq_empty_i,
  input  logic                            block_div_i,
  input  logic                            block_br_i,

  // Dispatch from Rename (up to VELA_DISPATCH_W lanes)
  input  rn_uop_t [VELA_DISPATCH_W-1:0]     disp_uop_i,
  output logic [IDX_W:0]                  free_cnt_o,

  // CDB wakeup broadcast + Dual speculative Load-hit early wakeup / miss cancel (AGU0 + AGU1)
  input  cdb_wb_t [VELA_CDB_W-1:0]          cdb_wb_i,
  input  logic                            spec_ld_wake_v_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld_wake_pd_i,
  input  logic                            spec_ld_cancel_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld_cancel_pd_i,
  input  logic                            spec_ld1_wake_v_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld1_wake_pd_i,
  input  logic                            spec_ld1_cancel_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld1_cancel_pd_i,
  input  logic                            ham_pred_wake_v_i,
  input  logic [2:0]                      ham_pred_wake_pid_i,

  // Issue port to Execution Unit + optional 1-slot in-place replay & STA/STD split
  input  logic                            issue_ready_i,
  input  logic                            hold_valid_i,
  input  logic [IDX_W-1:0]                hold_idx_i,
  input  logic                            hold_is_sta_only_i,
  input  logic                            replay_valid_i,
  input  logic                            replay_was_sta_only_i,
  output logic                            issue_valid_o,
  output logic [IDX_W-1:0]                issue_idx_o,
  output logic                            issue_is_sta_only_o,
  output logic                            issue_is_std_only_o,
  output rn_uop_t                         issue_uop_o
);
  localparam int E = ENTRIES;

  logic [E-1:0]             valid_q;
  rn_uop_t                  entries_q [0:E-1];
  logic [E-1:0]             rs1_rdy_q;
  logic [E-1:0]             rs2_rdy_q;
  logic [E-1:0]             rs3_rdy_q;
  logic [E-1:0]             pred_rdy_q;
  logic [E-1:0]             sta_done_q;
  logic [E-1:0][VELA_BR_MASK_W-1:0] bmask_q;
  logic [E-1:0][E-1:0]      age_q; // age_q[i][j] == 1 -> i strictly older than j

  // Helper: modular ROB distance from rob_head_i (modulo VELA_ROB_ENTRIES = 96)
  function automatic logic [VELA_ROB_W-1:0] rob_dist(
    input logic [VELA_ROB_W-1:0] idx,
    input logic [VELA_ROB_W-1:0] head
  );
    if (idx >= head) begin
      rob_dist = idx - head;
    end else begin
      rob_dist = VELA_ROB_ENTRIES[VELA_ROB_W-1:0] - (head - idx);
    end
  endfunction

  // Free slot count (reserve 1 slot if hold_valid_i is active & popped; STA-only still has valid_q=1!)
  localparam int N_NIB = (E + 3) / 4;

  // Depth-3 grouped nibble first/last one-hot finders (works for any E, O(1) depth!)
  function automatic logic [E-1:0] first_oh_lo(input logic [E-1:0] vec);
    logic [N_NIB-1:0] nib_any, nib_first;
    logic [E-1:0]     out_oh;
    int               b;
    nib_any   = {N_NIB{1'b0}};
    nib_first = {N_NIB{1'b0}};
    out_oh    = {E{1'b0}};
    b         = 0;
    for (int g = 0; g < N_NIB; g++) begin
      for (int k = 0; k < 4; k++) begin
        b = g * 4 + k;
        if (b < E) nib_any[g] = nib_any[g] | vec[b];
      end
    end
    for (int g = 0; g < N_NIB; g++) begin
      logic any_prev;
      any_prev = 1'b0;
      for (int p = 0; p < g; p++) any_prev = any_prev | nib_any[p];
      nib_first[g] = nib_any[g] && !any_prev;
    end
    for (int g = 0; g < N_NIB; g++) begin
      logic [3:0] nv, noh;
      nv = 4'd0;
      for (int k = 0; k < 4; k++) begin
        b = g * 4 + k;
        if (b < E) nv[k] = vec[b];
      end
      noh[0] = nv[0];
      noh[1] = nv[1] && !nv[0];
      noh[2] = nv[2] && !nv[1] && !nv[0];
      noh[3] = nv[3] && !nv[2] && !nv[1] && !nv[0];
      for (int k = 0; k < 4; k++) begin
        b = g * 4 + k;
        if (b < E) out_oh[b] = nib_first[g] && noh[k];
      end
    end
    first_oh_lo = out_oh;
  endfunction

  function automatic logic [E-1:0] first_oh_hi(input logic [E-1:0] vec);
    logic [N_NIB-1:0] nib_any, nib_first;
    logic [E-1:0]     out_oh;
    int               b;
    nib_any   = {N_NIB{1'b0}};
    nib_first = {N_NIB{1'b0}};
    out_oh    = {E{1'b0}};
    b         = 0;
    for (int g = 0; g < N_NIB; g++) begin
      for (int k = 0; k < 4; k++) begin
        b = g * 4 + k;
        if (b < E) nib_any[g] = nib_any[g] | vec[b];
      end
    end
    for (int g = 0; g < N_NIB; g++) begin
      logic any_after;
      any_after = 1'b0;
      for (int p = g + 1; p < N_NIB; p++) any_after = any_after | nib_any[p];
      nib_first[g] = nib_any[g] && !any_after;
    end
    for (int g = 0; g < N_NIB; g++) begin
      logic [3:0] nv, noh;
      nv = 4'd0;
      for (int k = 0; k < 4; k++) begin
        b = g * 4 + k;
        if (b < E) nv[k] = vec[b];
      end
      noh[3] = nv[3];
      noh[2] = nv[2] && !nv[3];
      noh[1] = nv[1] && !nv[2] && !nv[3];
      noh[0] = nv[0] && !nv[1] && !nv[2] && !nv[3];
      for (int k = 0; k < 4; k++) begin
        b = g * 4 + k;
        if (b < E) out_oh[b] = nib_first[g] && noh[k];
      end
    end
    first_oh_hi = out_oh;
  endfunction

  logic [IDX_W:0] used_cnt;
  always_comb begin
    logic [N_NIB-1:0][2:0] nib_cnt;
    int b;
    b = 0;
    for (int g = 0; g < N_NIB; g++) begin
      logic [3:0] nv;
      nv = 4'd0;
      for (int k = 0; k < 4; k++) begin
        b = g * 4 + k;
        if (b < E) nv[k] = valid_q[b];
      end
      nib_cnt[g] = {2'd0, nv[0]} + {2'd0, nv[1]} + {2'd0, nv[2]} + {2'd0, nv[3]};
    end
    used_cnt = (hold_valid_i && !(CFG_STA_STD_SPLIT && hold_is_sta_only_i))
               ? {{IDX_W{1'b0}}, 1'b1}
               : {(IDX_W+1){1'b0}};
    for (int g = 0; g < N_NIB; g++) begin
      used_cnt = used_cnt + {{(IDX_W-2){1'b0}}, nib_cnt[g]};
    end
    free_cnt_o = E[IDX_W:0] - used_cnt;
  end

  // Live source readiness (cancel speculative Load miss, then apply real domain-matched CDB & speculative Int Load wakeups)
  logic [E-1:0] rs1_rdy_live;
  logic [E-1:0] rs2_rdy_live;
  logic [E-1:0] rs3_rdy_live;
  logic [E-1:0] pred_rdy_live;
  always_comb begin
    rs1_rdy_live  = rs1_rdy_q;
    rs2_rdy_live  = rs2_rdy_q;
    rs3_rdy_live  = rs3_rdy_q;
    pred_rdy_live = pred_rdy_q;
    for (int i = 0; i < E; i++) begin
      if (valid_q[i]) begin
        if (CFG_HAM_PRED_IQ && ham_pred_wake_v_i &&
            (entries_q[i].ham_op == HAM_SELECT) && (entries_q[i].ham_pid == ham_pred_wake_pid_i)) begin
          pred_rdy_live[i] = 1'b1;
        end
        if (spec_ld_cancel_i) begin
          if (entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 != {VELA_PRF_W{1'b0}}) &&
              (entries_q[i].ps1 == spec_ld_cancel_pd_i)) begin
            rs1_rdy_live[i] = 1'b0;
          end
          if (entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 != {VELA_PRF_W{1'b0}}) &&
              (entries_q[i].ps2 == spec_ld_cancel_pd_i)) begin
            rs2_rdy_live[i] = 1'b0;
          end
        end
        if (spec_ld1_cancel_i) begin
          if (entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 != {VELA_PRF_W{1'b0}}) &&
              (entries_q[i].ps1 == spec_ld1_cancel_pd_i)) begin
            rs1_rdy_live[i] = 1'b0;
          end
          if (entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 != {VELA_PRF_W{1'b0}}) &&
              (entries_q[i].ps2 == spec_ld1_cancel_pd_i)) begin
            rs2_rdy_live[i] = 1'b0;
          end
        end
        for (int c = 0; c < VELA_CDB_W; c++) begin
          if (cdb_wb_i[c].valid && cdb_wb_i[c].rd_en) begin
            if (entries_q[i].rs1_en && (entries_q[i].rs1_dom == cdb_wb_i[c].rd_dom) &&
                (entries_q[i].ps1 == cdb_wb_i[c].pd)) begin
              rs1_rdy_live[i] = 1'b1;
            end
            if (entries_q[i].rs2_en && (entries_q[i].rs2_dom == cdb_wb_i[c].rd_dom) &&
                (entries_q[i].ps2 == cdb_wb_i[c].pd)) begin
              rs2_rdy_live[i] = 1'b1;
            end
            if (entries_q[i].rs3_en && (entries_q[i].rs3_dom == cdb_wb_i[c].rd_dom) &&
                (entries_q[i].ps3 == cdb_wb_i[c].pd)) begin
              rs3_rdy_live[i] = 1'b1;
            end
          end
        end
        if (spec_ld_wake_v_i && (spec_ld_wake_pd_i != {VELA_PRF_W{1'b0}}) &&
            !(spec_ld_cancel_i  && (spec_ld_wake_pd_i == spec_ld_cancel_pd_i)) &&
            !(spec_ld1_cancel_i && (spec_ld_wake_pd_i == spec_ld1_cancel_pd_i))) begin
          if (entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 == spec_ld_wake_pd_i)) begin
            rs1_rdy_live[i] = 1'b1;
          end
          if (entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 == spec_ld_wake_pd_i)) begin
            rs2_rdy_live[i] = 1'b1;
          end
        end
        if (spec_ld1_wake_v_i && (spec_ld1_wake_pd_i != {VELA_PRF_W{1'b0}}) &&
            !(spec_ld_cancel_i  && (spec_ld1_wake_pd_i == spec_ld_cancel_pd_i)) &&
            !(spec_ld1_cancel_i && (spec_ld1_wake_pd_i == spec_ld1_cancel_pd_i))) begin
          if (entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 == spec_ld1_wake_pd_i)) begin
            rs1_rdy_live[i] = 1'b1;
          end
          if (entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 == spec_ld1_wake_pd_i)) begin
            rs2_rdy_live[i] = 1'b1;
          end
        end
      end
    end
  end

  // Issue eligibility vector (+ STA/STD split flags)
  logic [E-1:0] ready_vec;
  logic [E-1:0] entry_sta_only;
  logic [E-1:0] entry_std_only;
  always_comb begin
    for (int i = 0; i < E; i++) begin
      logic killed_now;
      logic blocked_by_serial;
      logic serial_ok;
      logic div_blocked;
      logic br_blocked;
      logic rs1_eff;
      logic rs2_eff;
      logic rs3_eff;
      logic is_split_st;
      logic held_here;
      logic op_rdy;

      killed_now = br_redir_i.valid && br_redir_i.mispred &&
                   ((bmask_q[i] & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});

      blocked_by_serial = 1'b0;
      if (SERIAL_BARRIER) begin
        for (int j = 0; j < E; j++) begin
          if ((j != i) && valid_q[j] && age_q[j][i] && entries_q[j].is_serial) begin
            blocked_by_serial = 1'b1;
          end
        end
      end

      if (ROB_HEAD_ONLY) begin
        serial_ok = (entries_q[i].rob_idx == rob_head_i);
      end else if (entries_q[i].is_serial) begin
        serial_ok = (entries_q[i].rob_idx == rob_head_i) && sq_empty_i;
      end else begin
        serial_ok = 1'b1;
      end

      div_blocked = block_div_i &&
                    (((entries_q[i].fu_cat == FU_MDU) &&
                      ((entries_q[i].sub_op == MDU_DIV)  || (entries_q[i].sub_op == MDU_DIVU) ||
                       (entries_q[i].sub_op == MDU_REM)  || (entries_q[i].sub_op == MDU_REMU))) ||
                     ((entries_q[i].fu_cat == FU_FPU) &&
                      ((entries_q[i].sub_op == FPU_DIV)  || (entries_q[i].sub_op == FPU_SQRT))));

      br_blocked  = block_br_i && (entries_q[i].fu_cat == FU_BRU);

      rs1_eff = (COMB_WAKEUP ? rs1_rdy_live[i] : rs1_rdy_q[i]) &&
                !(spec_ld_cancel_i && entries_q[i].rs1_en &&
                  (entries_q[i].rs1_dom == REG_DOM_INT) &&
                  (entries_q[i].ps1 != {VELA_PRF_W{1'b0}}) &&
                  (entries_q[i].ps1 == spec_ld_cancel_pd_i)) &&
                !(spec_ld1_cancel_i && entries_q[i].rs1_en &&
                  (entries_q[i].rs1_dom == REG_DOM_INT) &&
                  (entries_q[i].ps1 != {VELA_PRF_W{1'b0}}) &&
                  (entries_q[i].ps1 == spec_ld1_cancel_pd_i));
      rs2_eff = (COMB_WAKEUP ? rs2_rdy_live[i] : rs2_rdy_q[i]) &&
                !(spec_ld_cancel_i && entries_q[i].rs2_en &&
                  (entries_q[i].rs2_dom == REG_DOM_INT) &&
                  (entries_q[i].ps2 != {VELA_PRF_W{1'b0}}) &&
                  (entries_q[i].ps2 == spec_ld_cancel_pd_i)) &&
                !(spec_ld1_cancel_i && entries_q[i].rs2_en &&
                  (entries_q[i].rs2_dom == REG_DOM_INT) &&
                  (entries_q[i].ps2 != {VELA_PRF_W{1'b0}}) &&
                  (entries_q[i].ps2 == spec_ld1_cancel_pd_i));
      rs3_eff = COMB_WAKEUP ? rs3_rdy_live[i] : rs3_rdy_q[i];

      is_split_st = CFG_STA_STD_SPLIT && entries_q[i].is_store && !entries_q[i].is_serial;
      held_here   = hold_valid_i && (hold_idx_i == i[IDX_W-1:0]);

      entry_sta_only[i] = 1'b0;
      entry_std_only[i] = 1'b0;
      if (is_split_st) begin
        if (held_here) begin
          op_rdy = 1'b0;
        end else if (!sta_done_q[i]) begin
          op_rdy            = rs1_eff;
          entry_sta_only[i] = rs1_eff && !rs2_eff;
        end else begin
          op_rdy            = rs2_eff;
          entry_std_only[i] = 1'b1;
        end
      end else begin
        op_rdy = rs1_eff && rs2_eff && rs3_eff && (!CFG_HAM_PRED_IQ || pred_rdy_q[i]);
      end

      ready_vec[i] = valid_q[i] && !flush_i && !killed_now && !div_blocked && !br_blocked &&
                     op_rdy && serial_ok && !blocked_by_serial;
    end
  end

  logic             all_sel_valid;
  logic [E-1:0]     all_sel_oh;
  logic [IDX_W-1:0] all_sel_idx;
  logic             sel_valid;
  logic [E-1:0]     sel_oh;
  logic [IDX_W-1:0] sel_idx;

  vela_age_select #(
    .ENTRIES (E),
    .IDX_W   (IDX_W)
  ) u_age_sel (
    .ready_i     (ready_vec),
    .age_i       (age_q),
    .valid_o     (all_sel_valid),
    .grant_oh_o  (all_sel_oh),
    .grant_idx_o (all_sel_idx)
  );

  generate
    if (CFG_PRIO_SCHED) begin : gen_prio_sel
      logic [E-1:0]        prio_ready_vec;
      logic [E-1:0]        near_head_vec;
      logic                prio_sel_valid;
      logic [E-1:0]        prio_sel_oh;
      logic [IDX_W-1:0]    prio_sel_idx;
      logic                all_is_near_head;
      logic                use_prio;

      always_comb begin
        for (int i = 0; i < E; i++) begin
          prio_ready_vec[i] = ready_vec[i] &&
                              (entries_q[i].is_crit ||
                               (entries_q[i].is_branch && entries_q[i].pred_low_conf));
          // Precompute ROB-head proximity in parallel with u_age_sel (eliminates serial 24:1 mux + sub!)
          near_head_vec[i]  = (rob_dist(entries_q[i].rob_idx, rob_head_i) < {{(VELA_ROB_W-4){1'b0}}, 4'd8});
        end
      end

      vela_age_select #(
        .ENTRIES (E),
        .IDX_W   (IDX_W)
      ) u_age_sel_prio (
        .ready_i     (prio_ready_vec),
        .age_i       (age_q),
        .valid_o     (prio_sel_valid),
        .grant_oh_o  (prio_sel_oh),
        .grant_idx_o (prio_sel_idx)
      );

      assign all_is_near_head = |(all_sel_oh & near_head_vec);
      assign use_prio         = prio_sel_valid && !(all_sel_valid && all_is_near_head);
      assign sel_valid        = all_sel_valid;
      assign sel_oh           = use_prio ? prio_sel_oh  : all_sel_oh;
      assign sel_idx          = use_prio ? prio_sel_idx : all_sel_idx;
    end else begin : gen_no_prio_sel
      assign sel_valid = all_sel_valid;
      assign sel_oh    = all_sel_oh;
      assign sel_idx   = all_sel_idx;
    end
  endgenerate

  assign issue_valid_o       = sel_valid;
  assign issue_idx_o         = sel_idx;
  assign issue_is_sta_only_o = sel_valid && CFG_STA_STD_SPLIT && entry_sta_only[sel_idx];
  assign issue_is_std_only_o = sel_valid && CFG_STA_STD_SPLIT && entry_std_only[sel_idx];
  always_comb begin
    issue_uop_o             = entries_q[sel_idx];
    issue_uop_o.valid       = sel_valid;
    issue_uop_o.br_dep_mask = br_redir_i.valid
                              ? (bmask_q[sel_idx] & ~br_redir_i.clear_mask)
                              : bmask_q[sel_idx];
  end

  // Bidirectional parallel 4-slot free allocator {lo0, hi0, lo1, hi1}:
  // Eliminates 4-deep serial E-bit priority chain + E*4 binary comparators!
  // Proof: for any k = popcount(avail) >= m (m <= 4), the first m slots of {lo0, hi0, lo1, hi1}
  // are guaranteed strictly distinct valid free slots (a_0, a_{k-1}, a_1, a_{k-2}).
  logic [VELA_DISPATCH_W-1:0]       enq_match;
  logic [E-1:0]                   enq_slot_hit;
  logic [E-1:0][1:0]              enq_slot_lane;

  always_comb begin
    logic [E-1:0] avail;
    logic [3:0][E-1:0] free_oh;
    logic [VELA_DISPATCH_W-1:0][E-1:0] lane_oh;
    avail = ~valid_q;
    if (hold_valid_i) begin
      avail[hold_idx_i] = 1'b0;
    end
    free_oh[0] = first_oh_lo(avail);
    free_oh[1] = first_oh_hi(avail);
    free_oh[2] = first_oh_lo(avail & ~free_oh[0]);
    free_oh[3] = first_oh_hi(avail & ~free_oh[1]);

    for (int d = 0; d < VELA_DISPATCH_W; d++) begin
      logic [1:0] rk;
      enq_match[d] = disp_uop_i[d].valid && !disp_uop_i[d].exc_valid &&
                     !disp_uop_i[d].is_zero_idiom && !disp_uop_i[d].is_move_elim &&
                     (disp_uop_i[d].iq_sel == MY_IQ_SEL) &&
                     !flush_i && !(br_redir_i.valid && br_redir_i.mispred);
      rk = 2'd0;
      for (int p = 0; p < d; p++) begin
        rk = rk + {1'b0, enq_match[p]};
      end
      lane_oh[d] = enq_match[d] ? free_oh[rk] : {E{1'b0}};
    end

    for (int s = 0; s < E; s++) begin
      logic l0, l1, l2, l3;
      l0 = lane_oh[0][s];
      l1 = (VELA_DISPATCH_W > 1) ? lane_oh[1][s] : 1'b0;
      l2 = (VELA_DISPATCH_W > 2) ? lane_oh[2][s] : 1'b0;
      l3 = (VELA_DISPATCH_W > 3) ? lane_oh[3][s] : 1'b0;
      enq_slot_hit[s]  = l0 | l1 | l2 | l3;
      enq_slot_lane[s] = {l2 | l3, l1 | l3};
    end
  end

  // Next-state computation (1-level parallel slot-indexed gather: zero dynamic scatter, O(1) depth!)
  logic [E-1:0]                   valid_pre;
  logic [E-1:0]                   base_older;
  logic [E-1:0]                   valid_d;
  logic [E-1:0]                   rs1_rdy_d;
  logic [E-1:0]                   rs2_rdy_d;
  logic [E-1:0]                   rs3_rdy_d;
  logic [E-1:0]                   pred_rdy_d;
  logic [E-1:0]                   sta_done_d;
  logic [E-1:0][VELA_BR_MASK_W-1:0] bmask_d;
  logic [E-1:0][E-1:0]            age_d;

  always_comb begin
    valid_pre  = valid_q;
    rs1_rdy_d  = rs1_rdy_live;
    rs2_rdy_d  = rs2_rdy_live;
    rs3_rdy_d  = rs3_rdy_live;
    pred_rdy_d = pred_rdy_live;
    sta_done_d = sta_done_q;
    bmask_d    = bmask_q;

    // 1. Deallocate issued entry (or advance STA-only) / restore rejected 1-cycle pipelined entry
    if (sel_valid && issue_ready_i) begin
      if (CFG_STA_STD_SPLIT && entry_sta_only[sel_idx]) begin
        sta_done_d[sel_idx] = 1'b1;
      end else begin
        valid_pre[sel_idx] = 1'b0;
      end
    end
    if (replay_valid_i) begin
      valid_pre[hold_idx_i] = 1'b1;
      if (CFG_STA_STD_SPLIT && replay_was_sta_only_i) begin
        sta_done_d[hold_idx_i] = 1'b0;
      end
    end

    // 2. Branch squash or mask clear (supports concurrent Dual-BRU clear_mask)
    if (br_redir_i.valid) begin
      for (int i = 0; i < E; i++) begin
        bmask_d[i] = bmask_q[i] & ~br_redir_i.clear_mask;
        if (br_redir_i.mispred) begin
          if ((bmask_q[i] & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}) begin
            valid_pre[i]  = 1'b0;
            sta_done_d[i] = 1'b0;
          end
        end
      end
    end

    // Base older-than-new mask: any surviving valid, held-in-EX, or just-issued entry
    for (int k = 0; k < E; k++) begin
      base_older[k] = valid_pre[k] ||
                      (hold_valid_i && (k[IDX_W-1:0] == hold_idx_i)) ||
                      (sel_valid && issue_ready_i && (k[IDX_W-1:0] == sel_idx));
    end

    // 3. Constant-index parallel slot update on packed disp_uop_i
    valid_d = valid_pre;
    for (int s = 0; s < E; s++) begin
      if (enq_slot_hit[s]) begin
        valid_d[s]    = 1'b1;
        sta_done_d[s] = 1'b0;
        for (int d = 0; d < VELA_DISPATCH_W; d++) begin
          if (enq_slot_lane[s] == d[1:0]) begin
            rs1_rdy_d[s]  = disp_uop_i[d].rs1_rdy;
            rs2_rdy_d[s]  = disp_uop_i[d].rs2_rdy;
            rs3_rdy_d[s]  = disp_uop_i[d].rs3_rdy;
            pred_rdy_d[s] = (!CFG_HAM_PRED_IQ) || (disp_uop_i[d].ham_op != HAM_SELECT);
            bmask_d[s]    = disp_uop_i[d].br_dep_mask;
          end
        end
      end
    end
  end

  // Structural generate E x E age-matrix update (zero proc_mux overhead, O(1) gate depth!)
  genvar gk, gs;
  generate
    for (gk = 0; gk < E; gk++) begin : gen_age_k
      for (gs = 0; gs < E; gs++) begin : gen_age_s
        if (gk == gs) begin : gen_age_diag
          assign age_d[gk][gs] = 1'b0;
        end else begin : gen_age_offdiag
          assign age_d[gk][gs] = enq_slot_hit[gs]
                                 ? (base_older[gk] || (enq_slot_hit[gk] && (enq_slot_lane[gk] < enq_slot_lane[gs])))
                                 : (enq_slot_hit[gk] ? 1'b0 : age_q[gk][gs]);
        end
      end
    end
  endgenerate

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_q    <= {E{1'b0}};
      rs1_rdy_q  <= {E{1'b0}};
      rs2_rdy_q  <= {E{1'b0}};
      rs3_rdy_q  <= {E{1'b0}};
      pred_rdy_q <= {E{1'b1}};
      sta_done_q <= {E{1'b0}};
      bmask_q    <= '0;
      age_q      <= '0;
    end else if (flush_i) begin
      valid_q    <= {E{1'b0}};
      rs1_rdy_q  <= {E{1'b0}};
      rs2_rdy_q  <= {E{1'b0}};
      rs3_rdy_q  <= {E{1'b0}};
      pred_rdy_q <= {E{1'b1}};
      sta_done_q <= {E{1'b0}};
      bmask_q    <= '0;
      age_q      <= '0;
    end else begin
      valid_q    <= valid_d;
      rs1_rdy_q  <= rs1_rdy_d;
      rs2_rdy_q  <= rs2_rdy_d;
      rs3_rdy_q  <= rs3_rdy_d;
      pred_rdy_q <= pred_rdy_d;
      sta_done_q <= sta_done_d;
      bmask_q    <= bmask_d;
      age_q      <= age_d;
    end
  end

  always_ff @(posedge clk_i) begin
    for (int s = 0; s < E; s++) begin
      if (enq_slot_hit[s]) begin
        for (int d = 0; d < VELA_DISPATCH_W; d++) begin
          if (enq_slot_lane[s] == d[1:0]) begin
            entries_q[s] <= disp_uop_i[d];
          end
        end
      end
    end
  end

  wire unused_iq_ok = (^sel_oh) ^ (^br_redir_i) ^ hold_is_sta_only_i ^ replay_was_sta_only_i ^
                      (^entry_sta_only) ^ (^entry_std_only) ^ (^sta_done_q) ^
                      ham_pred_wake_v_i ^ (^ham_pred_wake_pid_i) ^ (^pred_rdy_q);
endmodule

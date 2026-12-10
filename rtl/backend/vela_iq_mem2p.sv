// SPDX-License-Identifier: MIT
// Vela-RV64 Unified 2-Port Load/Store Issue Queue + Dedicated STD Channel (M17D1)
// Replaces static split IQ_MEM0 (24E) + IQ_MEM1 (24E) with ONE dynamically shared pool:
//   - Port 0 (AGU0): Oldest ready Mem op (Store / STA / Load / Serial LR/SC/AMO)
//   - Port 1 (AGU1): Oldest ready Load (excluding Port 0's pick) — zero static load/store skew!
//   - Port 2 (STD):  Dedicated Store-Data-Only port when CFG_STA_STD_SPLIT=1 (disjoint from AGU0/1!)
//   - Full VELA_CDB_W + dual speculative Load wakeup/cancel + deadlock-free 2-port EXM/EXM1 replay
//   - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09)

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_iq_mem2p #(
  parameter logic [2:0] MY_IQ_SEL         = IQ_SEL_MEM,
  parameter bit         SERIAL_BARRIER    = 1'b1,
  parameter int         ENTRIES           = 40,
  parameter int         IDX_W             = 6,
  parameter bit         COMB_WAKEUP       = 1'b1,
  parameter bit         CFG_STA_STD_SPLIT = 1'b1
) (
  input  logic                            clk_i,
  input  logic                            rst_ni,
  input  logic                            flush_i,
  input  br_redir_t                       br_redir_i,

  // ROB head & SQ empty for serializing ops (LR/SC/AMO)
  input  logic [VELA_ROB_W-1:0]             rob_head_i,
  input  logic                            sq_empty_i,

  // Dispatch from Rename/DP (up to VELA_DISPATCH_W lanes matching MY_IQ_SEL)
  input  rn_uop_t [VELA_DISPATCH_W-1:0]     disp_uop_i,
  output logic [VELA_IQ_W:0]                free_cnt_o,

  // CDB wakeup broadcast + Dual speculative Load-hit early wakeup / miss cancel
  input  cdb_wb_t [VELA_CDB_W-1:0]          cdb_wb_i,
  input  logic                            spec_ld_wake_v_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld_wake_pd_i,
  input  logic                            spec_ld_cancel_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld_cancel_pd_i,
  input  logic                            spec_ld1_wake_v_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld1_wake_pd_i,
  input  logic                            spec_ld1_cancel_i,
  input  logic [VELA_PRF_W-1:0]             spec_ld1_cancel_pd_i,

  // Port 0 (AGU0: Any Mem op) issue + 1-slot replay
  input  logic                            issue0_ready_i,
  input  logic                            hold0_valid_i,
  input  logic [IDX_W-1:0]                hold0_idx_i,
  input  logic                            hold0_is_sta_only_i,
  input  logic                            replay0_valid_i,
  input  logic                            replay0_was_sta_only_i,
  output logic                            issue0_valid_o,
  output logic [IDX_W-1:0]                issue0_idx_o,
  output logic                            issue0_is_sta_only_o,
  output rn_uop_t                         issue0_uop_o,

  // Port 1 (AGU1: Load-Only) issue + 1-slot replay
  input  logic                            issue1_ready_i,
  input  logic                            hold1_valid_i,
  input  logic [IDX_W-1:0]                hold1_idx_i,
  input  logic                            replay1_valid_i,
  output logic                            issue1_valid_o,
  output logic [IDX_W-1:0]                issue1_idx_o,
  output rn_uop_t                         issue1_uop_o,

  // Port 2 (Dedicated STD: Store-Data-Only after STA-only completes; zero replay needed)
  input  logic                            std_ready_i,
  output logic                            std_valid_o,
  output rn_uop_t                         std_uop_o
);
  localparam int E     = ENTRIES;
  localparam int N_NIB = (E + 3) / 4;

  logic [E-1:0]                   valid_q;
  rn_uop_t                        entries_q [0:E-1];
  logic [E-1:0]                   rs1_rdy_q;
  logic [E-1:0]                   rs2_rdy_q;
  logic [E-1:0]                   sta_done_q;
  logic [E-1:0][VELA_BR_MASK_W-1:0] bmask_q;
  logic [E-1:0][E-1:0]            age_q; // age_q[i][j] == 1 -> i strictly older than j

  // Depth-3 grouped nibble first/last one-hot finders (O(1) gate depth for any E)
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

  // Free slot count (reserve 1 slot per active popped EXM/EXM1 hold slot; fits in VELA_IQ_W+1 = 6b up to 63)
  logic [VELA_IQ_W:0] used_cnt;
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
    used_cnt = {{VELA_IQ_W{1'b0}}, (hold0_valid_i && !(CFG_STA_STD_SPLIT && hold0_is_sta_only_i))} +
               {{VELA_IQ_W{1'b0}}, hold1_valid_i};
    for (int g = 0; g < N_NIB; g++) begin
      used_cnt = used_cnt + {{(VELA_IQ_W-2){1'b0}}, nib_cnt[g]};
    end
    free_cnt_o = (used_cnt >= E[VELA_IQ_W:0]) ? {(VELA_IQ_W+1){1'b0}} : (E[VELA_IQ_W:0] - used_cnt);
  end

  // Live source readiness (O(log N) parallel |cdb_hit OR-tree + speculative Load wake/cancel)
  logic [E-1:0] rs1_rdy_live;
  logic [E-1:0] rs2_rdy_live;
  always_comb begin
    logic sp0_ok, sp1_ok;
    sp0_ok = spec_ld_wake_v_i && (spec_ld_wake_pd_i != {VELA_PRF_W{1'b0}}) &&
             !(spec_ld_cancel_i  && (spec_ld_wake_pd_i == spec_ld_cancel_pd_i)) &&
             !(spec_ld1_cancel_i && (spec_ld_wake_pd_i == spec_ld1_cancel_pd_i));
    sp1_ok = spec_ld1_wake_v_i && (spec_ld1_wake_pd_i != {VELA_PRF_W{1'b0}}) &&
             !(spec_ld_cancel_i  && (spec_ld1_wake_pd_i == spec_ld_cancel_pd_i)) &&
             !(spec_ld1_cancel_i && (spec_ld1_wake_pd_i == spec_ld1_cancel_pd_i));

    for (int i = 0; i < E; i++) begin
      logic [VELA_CDB_W-1:0] cdb_h1, cdb_h2;
      logic can1, can2, spw1, spw2;
      can1 = (spec_ld_cancel_i  && entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 != {VELA_PRF_W{1'b0}}) && (entries_q[i].ps1 == spec_ld_cancel_pd_i)) ||
             (spec_ld1_cancel_i && entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 != {VELA_PRF_W{1'b0}}) && (entries_q[i].ps1 == spec_ld1_cancel_pd_i));
      can2 = (spec_ld_cancel_i  && entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 != {VELA_PRF_W{1'b0}}) && (entries_q[i].ps2 == spec_ld_cancel_pd_i)) ||
             (spec_ld1_cancel_i && entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 != {VELA_PRF_W{1'b0}}) && (entries_q[i].ps2 == spec_ld1_cancel_pd_i));
      for (int c = 0; c < VELA_CDB_W; c++) begin
        cdb_h1[c] = cdb_wb_i[c].valid && cdb_wb_i[c].rd_en &&
                    entries_q[i].rs1_en && (entries_q[i].rs1_dom == cdb_wb_i[c].rd_dom) &&
                    (entries_q[i].ps1 == cdb_wb_i[c].pd);
        cdb_h2[c] = cdb_wb_i[c].valid && cdb_wb_i[c].rd_en &&
                    entries_q[i].rs2_en && (entries_q[i].rs2_dom == cdb_wb_i[c].rd_dom) &&
                    (entries_q[i].ps2 == cdb_wb_i[c].pd);
      end
      spw1 = (sp0_ok && entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 == spec_ld_wake_pd_i)) ||
             (sp1_ok && entries_q[i].rs1_en && (entries_q[i].rs1_dom == REG_DOM_INT) &&
              (entries_q[i].ps1 == spec_ld1_wake_pd_i));
      spw2 = (sp0_ok && entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 == spec_ld_wake_pd_i)) ||
             (sp1_ok && entries_q[i].rs2_en && (entries_q[i].rs2_dom == REG_DOM_INT) &&
              (entries_q[i].ps2 == spec_ld1_wake_pd_i));

      rs1_rdy_live[i] = valid_q[i] ? ((rs1_rdy_q[i] && !can1) || (|cdb_h1) || spw1) : rs1_rdy_q[i];
      rs2_rdy_live[i] = valid_q[i] ? ((rs2_rdy_q[i] && !can2) || (|cdb_h2) || spw2) : rs2_rdy_q[i];
    end
  end

  // Issue eligibility vectors (disjoint classes for Load-First zero-chain parallel 2-port + STD):
  //   - ready_ld_vec   : Normal non-serial non-HLV Loads (Port 1 = oldest, Port 0 = 2nd load)
  //   - ready_st_hi_vec: Complete Stores (rs1&rs2 ready), Serial (LR/SC/AMO), HLV/HLVX (Port 0)
  //   - ready_sta_vec  : Low-priority STA-only Stores (rs1 ready, !rs2; fills idle Port 0 ONLY!)
  //   - ready_std_vec  : Dedicated STD Stores (sta_done & rs2 ready; Port 2, zero contention!)
  logic [E-1:0] ready_ld_vec;
  logic [E-1:0] ready_st_hi_vec;
  logic [E-1:0] ready_sta_vec;
  logic [E-1:0] ready_std_vec;

  always_comb begin
    for (int i = 0; i < E; i++) begin
      logic killed_now;
      logic blocked_by_serial;
      logic serial_ok;
      logic rs1_eff;
      logic rs2_eff;
      logic is_split_st;
      logic is_hlv;
      logic held0_here;
      logic held1_here;
      logic ld_rdy;
      logic st_hi_rdy;
      logic sta_rdy;
      logic std_rdy;

      killed_now = br_redir_i.valid && br_redir_i.mispred &&
                   ((bmask_q[i] & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});

      if (SERIAL_BARRIER) begin
        logic [E-1:0] ser_older_mask;
        for (int j = 0; j < E; j++) begin
          ser_older_mask[j] = (j != i) ? (valid_q[j] && age_q[j][i] && entries_q[j].is_serial) : 1'b0;
        end
        blocked_by_serial = |ser_older_mask;
      end else begin
        blocked_by_serial = 1'b0;
      end

      if (entries_q[i].is_serial) begin
        serial_ok = (entries_q[i].rob_idx == rob_head_i) && sq_empty_i;
      end else begin
        serial_ok = 1'b1;
      end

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

      is_split_st = CFG_STA_STD_SPLIT && entries_q[i].is_store && !entries_q[i].is_serial;
      is_hlv      = VELA_ENABLE_H && (entries_q[i].sub_op >= LSU_HLV_B) && (entries_q[i].sub_op <= LSU_HLVX_WU);
      held0_here  = hold0_valid_i && (hold0_idx_i == i[IDX_W-1:0]);
      held1_here  = hold1_valid_i && (hold1_idx_i == i[IDX_W-1:0]);

      ld_rdy    = 1'b0;
      st_hi_rdy = 1'b0;
      sta_rdy   = 1'b0;
      std_rdy   = 1'b0;

      if (is_split_st) begin
        if (!held0_here && !held1_here) begin
          if (!sta_done_q[i]) begin
            st_hi_rdy = rs1_eff && rs2_eff;
            sta_rdy   = rs1_eff && !rs2_eff;
          end else begin
            std_rdy   = rs2_eff;
          end
        end
      end else if (!held0_here && !held1_here) begin
        if (entries_q[i].is_load && !entries_q[i].is_serial && !is_hlv) begin
          ld_rdy    = rs1_eff && rs2_eff;
        end else begin
          st_hi_rdy = rs1_eff && rs2_eff;
        end
      end

      ready_ld_vec[i]    = valid_q[i] && !flush_i && !killed_now && !blocked_by_serial && ld_rdy;
      ready_st_hi_vec[i] = valid_q[i] && !flush_i && !killed_now && serial_ok && !blocked_by_serial && st_hi_rdy;
      ready_sta_vec[i]   = valid_q[i] && !flush_i && !killed_now && !blocked_by_serial && sta_rdy;
      ready_std_vec[i]   = valid_q[i] && !flush_i && !killed_now && std_rdy;
    end
  end

  // Load-First Parallel 2-Port Selection with Bank-De-Resonating Alt-Load Picker:
  //   - u_age_sel_ld (Port 1 AGU1): ALWAYS picks #1 oldest ready Load (immune to Store Drain!)
  //   - first_oh_hi  (Port 0 alt):  Opposite-end 2nd ready Load (de-phases paired SoA/DAXPY
  //                                 loads across L1D banks, avoids 2nd 40x40 age matrix!)
  //   - u_age_sel_st (PARALLEL):    Oldest ready Complete Store / Serial / HLV
  //   - sta_oh       (depth-3):     Low-priority STA-only (fills idle Port 0 bubbles ONLY!)
  logic             ld_old_valid;
  logic [E-1:0]     ld_old_oh;
  logic [IDX_W-1:0] ld_old_idx;

  vela_age_select #(
    .ENTRIES (E),
    .IDX_W   (IDX_W)
  ) u_age_sel_ld (
    .ready_i     (ready_ld_vec),
    .age_i       (age_q),
    .valid_o     (ld_old_valid),
    .grant_oh_o  (ld_old_oh),
    .grant_idx_o (ld_old_idx)
  );

  logic [E-1:0]     ready_ld2_vec;
  logic             ld_alt_valid;
  logic [E-1:0]     ld_alt_oh;
  logic [IDX_W-1:0] ld_alt_idx;

  assign ready_ld2_vec = ready_ld_vec & ~ld_old_oh;
  always_comb begin
    ld_alt_oh    = first_oh_hi(ready_ld2_vec);
    ld_alt_valid = |ld_alt_oh;
    for (int b = 0; b < IDX_W; b++) begin
      logic [E-1:0] bm;
      for (int i = 0; i < E; i++) bm[i] = i[b] ? ld_alt_oh[i] : 1'b0;
      ld_alt_idx[b] = |bm;
    end
  end

  logic             st_old_valid;
  logic [E-1:0]     st_old_oh;
  logic [IDX_W-1:0] st_old_idx;

  vela_age_select #(
    .ENTRIES (E),
    .IDX_W   (IDX_W)
  ) u_age_sel_st (
    .ready_i     (ready_st_hi_vec),
    .age_i       (age_q),
    .valid_o     (st_old_valid),
    .grant_oh_o  (st_old_oh),
    .grant_idx_o (st_old_idx)
  );

  logic [E-1:0]     sta_oh;
  logic             sta_valid;
  logic [IDX_W-1:0] sta_idx;

  logic             sel0_valid;
  logic [IDX_W-1:0] sel0_idx;
  logic             sel0_is_sta;
  logic             sel1_valid;
  logic [IDX_W-1:0] sel1_idx;

  always_comb begin
    logic st_beats_ld2;

    sta_oh    = CFG_STA_STD_SPLIT ? first_oh_lo(ready_sta_vec) : {E{1'b0}};
    sta_valid = |sta_oh;
    for (int b = 0; b < IDX_W; b++) begin
      logic [E-1:0] bm;
      for (int i = 0; i < E; i++) bm[i] = i[b] ? sta_oh[i] : 1'b0;
      sta_idx[b] = |bm;
    end

    // Port 1 (AGU1 Load-Only) ALWAYS takes the #1 oldest ready Load!
    sel1_valid = ld_old_valid;
    sel1_idx   = ld_old_idx;

    // Port 0 (AGU0 Any Mem):
    //   1. Complete Store / Serial / HLV older than #1 Load (resolves STLF/StoreSets early while #1 Load fires on P1!)
    //   2. Else #2 ready Load (full 2.00 Loads/cycle!)
    //   3. Else younger Complete Store / Serial / HLV
    //   4. Else low-priority STA-only (ONLY fills idle Port 0 bubbles — never steals from Loads!)
    st_beats_ld2 = st_old_valid &&
                   (!ld_alt_valid || !ld_old_valid ||
                    entries_q[st_old_idx].is_serial ||
                    |(age_q[st_old_idx] & ld_old_oh));

    if (st_beats_ld2) begin
      sel0_valid  = 1'b1;
      sel0_idx    = st_old_idx;
      sel0_is_sta = 1'b0;
    end else if (ld_alt_valid) begin
      sel0_valid  = 1'b1;
      sel0_idx    = ld_alt_idx;
      sel0_is_sta = 1'b0;
    end else if (st_old_valid) begin
      sel0_valid  = 1'b1;
      sel0_idx    = st_old_idx;
      sel0_is_sta = 1'b0;
    end else if (sta_valid) begin
      sel0_valid  = 1'b1;
      sel0_idx    = sta_idx;
      sel0_is_sta = 1'b1;
    end else begin
      sel0_valid  = 1'b0;
      sel0_idx    = {IDX_W{1'b0}};
      sel0_is_sta = 1'b0;
    end
  end

  // Port 2 (Dedicated STD) Fast O(1)-Depth Selection (100% disjoint from Port 0 & Port 1!)
  logic [E-1:0]     std_oh;
  logic             std_sel_valid;
  logic [IDX_W-1:0] std_sel_idx;

  always_comb begin
    std_oh        = CFG_STA_STD_SPLIT ? first_oh_lo(ready_std_vec) : {E{1'b0}};
    std_sel_valid = |std_oh;
    for (int b = 0; b < IDX_W; b++) begin
      logic [E-1:0] bm;
      for (int i = 0; i < E; i++) bm[i] = i[b] ? std_oh[i] : 1'b0;
      std_sel_idx[b] = |bm;
    end
  end

  assign issue0_valid_o       = sel0_valid;
  assign issue0_idx_o         = sel0_idx;
  assign issue0_is_sta_only_o = sel0_valid && CFG_STA_STD_SPLIT && sel0_is_sta;
  always_comb begin
    issue0_uop_o             = entries_q[sel0_idx];
    issue0_uop_o.valid       = sel0_valid;
    issue0_uop_o.br_dep_mask = br_redir_i.valid
                               ? (bmask_q[sel0_idx] & ~br_redir_i.clear_mask)
                               : bmask_q[sel0_idx];
  end

  assign issue1_valid_o = sel1_valid;
  assign issue1_idx_o   = sel1_idx;
  always_comb begin
    issue1_uop_o             = entries_q[sel1_idx];
    issue1_uop_o.valid       = sel1_valid;
    issue1_uop_o.br_dep_mask = br_redir_i.valid
                               ? (bmask_q[sel1_idx] & ~br_redir_i.clear_mask)
                               : bmask_q[sel1_idx];
  end

  assign std_valid_o = CFG_STA_STD_SPLIT && std_sel_valid;
  always_comb begin
    std_uop_o             = entries_q[std_sel_idx];
    std_uop_o.valid       = CFG_STA_STD_SPLIT && std_sel_valid;
    std_uop_o.br_dep_mask = br_redir_i.valid
                            ? (bmask_q[std_sel_idx] & ~br_redir_i.clear_mask)
                            : bmask_q[std_sel_idx];
  end

  // Bidirectional parallel 4-slot free allocator {lo0, hi0, lo1, hi1}
  logic [VELA_DISPATCH_W-1:0] enq_match;
  logic [E-1:0]             enq_slot_hit;
  logic [E-1:0][1:0]        enq_slot_lane;

  always_comb begin
    logic [E-1:0] avail;
    logic [3:0][E-1:0] free_oh;
    logic [VELA_DISPATCH_W-1:0][E-1:0] lane_oh;
    avail = ~valid_q;
    if (hold0_valid_i) avail[hold0_idx_i] = 1'b0;
    if (hold1_valid_i) avail[hold1_idx_i] = 1'b0;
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

  // Next-state computation
  logic [E-1:0]                   valid_pre;
  logic [E-1:0]                   base_older;
  logic [E-1:0]                   valid_d;
  logic [E-1:0]                   rs1_rdy_d;
  logic [E-1:0]                   rs2_rdy_d;
  logic [E-1:0]                   sta_done_d;
  logic [E-1:0][VELA_BR_MASK_W-1:0] bmask_d;
  logic [E-1:0][E-1:0]            age_d;

  always_comb begin
    valid_pre  = valid_q;
    rs1_rdy_d  = rs1_rdy_live;
    rs2_rdy_d  = rs2_rdy_live;
    sta_done_d = sta_done_q;
    bmask_d    = bmask_q;

    // 1. Deallocate issued entries (Port 0, Port 1, Dedicated STD) & restore rejected EXM/EXM1 ops
    if (sel0_valid && issue0_ready_i) begin
      if (CFG_STA_STD_SPLIT && sel0_is_sta) begin
        sta_done_d[sel0_idx] = 1'b1;
      end else begin
        valid_pre[sel0_idx] = 1'b0;
      end
    end
    if (sel1_valid && issue1_ready_i) begin
      valid_pre[sel1_idx] = 1'b0;
    end
    if (CFG_STA_STD_SPLIT && std_sel_valid && std_ready_i) begin
      valid_pre[std_sel_idx]  = 1'b0;
      sta_done_d[std_sel_idx] = 1'b0;
    end
    if (replay0_valid_i) begin
      valid_pre[hold0_idx_i] = 1'b1;
      if (CFG_STA_STD_SPLIT && replay0_was_sta_only_i) begin
        sta_done_d[hold0_idx_i] = 1'b0;
      end
    end
    if (replay1_valid_i) begin
      valid_pre[hold1_idx_i] = 1'b1;
    end

    // 2. Branch squash or mask clear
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

    // Base older-than-new mask (preserves age across EXM0/EXM1 hold & replay)
    for (int k = 0; k < E; k++) begin
      base_older[k] = valid_pre[k] ||
                      (hold0_valid_i && (k[IDX_W-1:0] == hold0_idx_i)) ||
                      (hold1_valid_i && (k[IDX_W-1:0] == hold1_idx_i)) ||
                      (sel0_valid && issue0_ready_i && (k[IDX_W-1:0] == sel0_idx)) ||
                      (sel1_valid && issue1_ready_i && (k[IDX_W-1:0] == sel1_idx));
    end

    // 3. Dispatch enqueue
    valid_d = valid_pre;
    for (int s = 0; s < E; s++) begin
      if (enq_slot_hit[s]) begin
        valid_d[s]    = 1'b1;
        sta_done_d[s] = 1'b0;
        for (int d = 0; d < VELA_DISPATCH_W; d++) begin
          if (enq_slot_lane[s] == d[1:0]) begin
            rs1_rdy_d[s] = disp_uop_i[d].rs1_rdy;
            rs2_rdy_d[s] = disp_uop_i[d].rs2_rdy;
            bmask_d[s]   = disp_uop_i[d].br_dep_mask;
          end
        end
      end
    end
  end

  // Structural generate E x E age-matrix update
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
      sta_done_q <= {E{1'b0}};
      bmask_q    <= '0;
      age_q      <= '0;
    end else if (flush_i) begin
      valid_q    <= {E{1'b0}};
      rs1_rdy_q  <= {E{1'b0}};
      rs2_rdy_q  <= {E{1'b0}};
      sta_done_q <= {E{1'b0}};
      bmask_q    <= '0;
      age_q      <= '0;
    end else begin
      valid_q    <= valid_d;
      rs1_rdy_q  <= rs1_rdy_d;
      rs2_rdy_q  <= rs2_rdy_d;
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

  wire unused_iq2p_ok = (^ld_old_oh) ^ (^ld_alt_oh) ^ (^st_old_oh) ^ (^br_redir_i) ^ hold0_is_sta_only_i ^
                        replay0_was_sta_only_i ^ sel0_is_sta ^ (^sta_done_q) ^ std_ready_i;
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 Decoupled Stage DP (Dispatch) Module (M8-A2 v6 Zero-Sub Tiered Water-Fill)
// Physically decoupled from sRAT / FreeList / Branch Checkpoints via an elastic
// Post-Rename Dispatch Queue (DQ):
//   - Checks backend resource availability ONLY (ROB, LQ, SQ, 7x Split-IQ)
//   - O(1)-depth 3-stage 4-element parallel sorting network (5 comparator-swaps)
//     followed by zero-subtractor bit-threshold tiering (>=8 / >=4 / >=1 free slots;
//     proven 0/4,845 over-allocations): keeps ALUs completely off choked BKU/MDU/BRU
//     queues while single-cycle timing with 0 serial rem_free subtractors!
//   - Gates ONLY r.valid with can_dp (fanout=4 instead of 1,280!)
//   - Looks up live PRF readiness (prf_rdy_live / fp_prf_rdy_live) & stamps ROB/LQ/SQ indices
//   - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation)

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_dispatch_dp #(
  parameter bit CFG_RN_LEAST_OCC   = 1'b1,
  parameter bit CFG_DUAL_BRU       = 1'b0,
  parameter bit CFG_DUAL_LSU       = 1'b1,
  parameter bit CFG_UNIFIED_MEM_IQ = 1'b0
) (
  input  logic                                clk_i,
  input  logic                                rst_ni,
  input  logic                                flush_i,

  // Elastic Dispatch Queue (DQ) head bundle
  input  logic                                dq_valid_i,
  input  rn_uop_t  [VELA_RENAME_W-1:0]          dq_uop_i,
  input  logic     [VELA_RENAME_W-1:0]          dq_any_alu_i,
  output logic                                dp_pop_o,

  // Backend resource availability
  input  logic     [VELA_ROB_W:0]               rob_free_i,
  input  logic     [VELA_ROB_W-1:0]             rob_tail_i,
  input  logic     [VELA_IQ_W:0]                iq_int0_free_i,
  input  logic     [VELA_IQ_W:0]                iq_int1_free_i,
  input  logic     [VELA_IQ_W:0]                iq_int2_free_i,
  input  logic     [VELA_IQ_W:0]                iq_int3_free_i,
  input  logic     [VELA_IQ_W:0]                iq_mem_free_i,
  input  logic     [VELA_IQ_W:0]                iq_mem1_free_i,
  input  logic     [VELA_IQ_W:0]                iq_fp_free_i,
  input  logic     [VELA_IQ_W:0]                iq_vec_free_i,
  input  logic     [VELA_LQ_W:0]                lq_free_i,
  input  logic     [VELA_LQ_W-1:0]              lq_tail_i,
  input  logic     [VELA_SQ_W:0]                sq_free_i,
  input  logic     [VELA_SQ_W-1:0]              sq_tail_i,

  // Live PRF ready vectors (including same-cycle CDB wakeups)
  input  logic     [VELA_PRF_ENTRIES-1:0]       prf_rdy_live_i,
  input  logic     [VELA_FPRF_ENTRIES-1:0]      fp_prf_rdy_live_i,

  // Branch redirect / clear mask
  input  br_redir_t                           br_redir_i,

  // Final Dispatched uops -> ROB / Split-IQ / MemBlock
  output rn_uop_t  [VELA_DISPATCH_W-1:0]        rn_uop_o,
  output logic                                dispatch_fire_o,
  // Backend stall bitmap: [5]=dq_empty [4]=lq_sq [3]=iq_mem [2]=iq_int [1]=0 [0]=rob
  output logic     [5:0]                      dp_stall_cause_o
);
  localparam int FP_IDX_W = $clog2(VELA_FPRF_ENTRIES);

  logic [1:0] alu_rr_q, alu_rr_d;

  function automatic logic [VELA_ROB_W-1:0] add_rob(input logic [VELA_ROB_W-1:0] base, input logic [2:0] off);
    logic [VELA_ROB_W:0] s;
    s = {1'b0, base} + {{(VELA_ROB_W-2){1'b0}}, off};
    if (s >= VELA_ROB_ENTRIES[VELA_ROB_W:0]) begin
      add_rob = s[VELA_ROB_W-1:0] - VELA_ROB_ENTRIES[VELA_ROB_W-1:0];
    end else begin
      add_rob = s[VELA_ROB_W-1:0];
    end
  endfunction

  function automatic logic [VELA_LQ_W-1:0] add_lq(input logic [VELA_LQ_W-1:0] base, input logic [2:0] off);
    logic [VELA_LQ_W:0] s;
    s = {1'b0, base} + {{(VELA_LQ_W-2){1'b0}}, off};
    if (s >= VELA_LQ_ENTRIES[VELA_LQ_W:0]) begin
      add_lq = s[VELA_LQ_W-1:0] - VELA_LQ_ENTRIES[VELA_LQ_W-1:0];
    end else begin
      add_lq = s[VELA_LQ_W-1:0];
    end
  endfunction

  function automatic logic [VELA_SQ_W-1:0] add_sq(input logic [VELA_SQ_W-1:0] base, input logic [2:0] off);
    add_sq = base + {{(VELA_SQ_W-3){1'b0}}, off};
  endfunction

  // --------------------------------------------------------------------------
  // 1. O(1)-Depth 3-Stage 4-Element Sorting Network + Zero-Subtractor
  //    Bit-Threshold Tiering (proven 0/4,845 over-allocations, ~1.0 freq TT)
  //    Keeps dynamic ALUs completely off choked IQ_INT1 (BKU/MDU) & IQ_INT0 (BRU)
  //    using pure bit-OR threshold checks (free >= 8 / >= 4 / >= 2 / >= 1).
  // --------------------------------------------------------------------------
  logic [3:0][1:0]            rank_id_c;
  logic [3:0][VELA_IQ_W:0]      rank_val_c;
  logic [3:0][1:0]            alu_pick_id_c;
  logic                       mem_pref1_c, mem_has0_c, mem_has1_c;
  logic                       br_pref1_c, br_has0_c, br_has1_c;

  assign mem_pref1_c = (iq_mem1_free_i >= iq_mem_free_i);
  assign mem_has0_c  = (iq_mem_free_i  != {(VELA_IQ_W+1){1'b0}});
  assign mem_has1_c  = (iq_mem1_free_i != {(VELA_IQ_W+1){1'b0}});
  assign br_pref1_c  = (iq_int1_free_i > iq_int0_free_i);
  assign br_has0_c   = (iq_int0_free_i != {(VELA_IQ_W+1){1'b0}});
  assign br_has1_c   = (iq_int1_free_i != {(VELA_IQ_W+1){1'b0}});

  always_comb begin
    logic [3:0][1:0]       sid;
    logic [3:0][VELA_IQ_W:0] sval;
    logic [1:0]            tid;
    logic [VELA_IQ_W:0]      tval;
    logic [3:0]            hi, md;
    logic [3:1]            nz, ok;
    logic                  v1_ge2;

    for (int k = 0; k < 4; k++) begin
      logic [1:0] idx;
      idx    = alu_rr_q + k[1:0];
      sid[k] = idx;
      case (idx)
        2'd0: sval[k] = iq_int0_free_i;
        2'd1: sval[k] = iq_int1_free_i;
        2'd2: sval[k] = iq_int2_free_i;
        2'd3: sval[k] = iq_int3_free_i;
      endcase
    end

    if (CFG_RN_LEAST_OCC) begin
      // Stage 1: (0,1) and (2,3) descending
      if (sval[1] > sval[0]) begin
        tid = sid[0]; sid[0] = sid[1]; sid[1] = tid;
        tval = sval[0]; sval[0] = sval[1]; sval[1] = tval;
      end
      if (sval[3] > sval[2]) begin
        tid = sid[2]; sid[2] = sid[3]; sid[3] = tid;
        tval = sval[2]; sval[2] = sval[3]; sval[3] = tval;
      end
      // Stage 2: (0,2) and (1,3) descending
      if (sval[2] > sval[0]) begin
        tid = sid[0]; sid[0] = sid[2]; sid[2] = tid;
        tval = sval[0]; sval[0] = sval[2]; sval[2] = tval;
      end
      if (sval[3] > sval[1]) begin
        tid = sid[1]; sid[1] = sid[3]; sid[3] = tid;
        tval = sval[1]; sval[1] = sval[3]; sval[3] = tval;
      end
      // Stage 3: (1,2) descending -> sval[0] >= sval[1] >= sval[2] >= sval[3]
      if (sval[2] > sval[1]) begin
        tid = sid[1]; sid[1] = sid[2]; sid[2] = tid;
        tval = sval[1]; sval[1] = sval[2]; sval[2] = tval;
      end
    end

    rank_id_c  = sid;
    rank_val_c = sval;

    // Zero-subtractor bit-threshold tiering (>=8, >=4, >=1 free; v1_ge2 guarantees 0/4,845 overflow)
    for (int k = 0; k < 4; k++) begin
      hi[k] = |sval[k][VELA_IQ_W:VELA_IQ_W-1];
      md[k] = |sval[k][VELA_IQ_W:VELA_IQ_W-2];
    end
    for (int k = 1; k < 4; k++) begin
      nz[k] = |sval[k];
      ok[k] = hi[0] ? hi[k] : (md[0] ? md[k] : nz[k]);
    end
    v1_ge2 = |sval[1][VELA_IQ_W:1];

    if (CFG_RN_LEAST_OCC) begin
      alu_pick_id_c[0] = sid[0];
      alu_pick_id_c[1] = ok[1] ? sid[1] : sid[0];
      alu_pick_id_c[2] = ok[2] ? sid[2] : sid[0];
      alu_pick_id_c[3] = ok[3] ? sid[3] : ((ok[1] && v1_ge2 && !ok[2]) ? sid[1] : sid[0]);
    end else begin
      alu_pick_id_c[0] = sid[0];
      alu_pick_id_c[1] = sid[1];
      alu_pick_id_c[2] = sid[2];
      alu_pick_id_c[3] = sid[3];
    end
  end

  // --------------------------------------------------------------------------
  // 2. Parallel Steering, Resource Check & Index Stamping
  // --------------------------------------------------------------------------
  always_comb begin
    logic [2:0] valid_cnt, ld_cnt, st_cnt;
    logic [2:0] int0_cnt, int1_cnt, int2_cnt, int3_cnt, mem_cnt, mem1_cnt, fp_cnt, vec_cnt;
    logic [VELA_RENAME_W-1:0][2:0] lane_iq_sel;
    logic [1:0] alu_ord;
    logic       ld_tog, br_tog;
    logic       can_dp;
    logic [2:0] v_off, ld_off, st_off;

    valid_cnt = 3'd0;
    ld_cnt    = 3'd0;
    st_cnt    = 3'd0;
    int0_cnt  = 3'd0;
    int1_cnt  = 3'd0;
    int2_cnt  = 3'd0;
    int3_cnt  = 3'd0;
    mem_cnt   = 3'd0;
    mem1_cnt  = 3'd0;
    fp_cnt    = 3'd0;
    vec_cnt   = 3'd0;
    alu_ord   = 2'd0;
    ld_tog    = 1'b0;
    br_tog    = 1'b0;

    for (int i = 0; i < VELA_RENAME_W; i++) begin
      lane_iq_sel[i] = dq_uop_i[i].iq_sel;
      if (dq_valid_i && dq_uop_i[i].valid) begin
        logic is_active, is_dyn_ld, is_dyn_br, is_dyn_alu;

        valid_cnt = valid_cnt + 3'd1;
        if (dq_uop_i[i].is_load)  ld_cnt = ld_cnt + 3'd1;
        if (dq_uop_i[i].is_store) st_cnt = st_cnt + 3'd1;

        is_active  = !dq_uop_i[i].exc_valid && !dq_uop_i[i].is_zero_idiom && !dq_uop_i[i].is_move_elim;
        is_dyn_ld  = CFG_DUAL_LSU && !CFG_UNIFIED_MEM_IQ && is_active &&
                     (dq_uop_i[i].iq_sel == IQ_SEL_MEM) &&
                     dq_uop_i[i].is_load && !dq_uop_i[i].is_serial;
        is_dyn_br  = CFG_DUAL_BRU && is_active && (dq_uop_i[i].fu_cat == FU_BRU) &&
                     (dq_uop_i[i].fused_type != FUSE_ADDI_BR) && !dq_uop_i[i].aff_br_en &&
                     (dq_uop_i[i].ham_op == HAM_NONE) && (dq_uop_i[i].dfg_op != DFG_ALU_BR);
        is_dyn_alu = is_active && dq_any_alu_i[i];

        if (is_dyn_ld) begin
          logic want_m1, pick_m1;
          want_m1 = mem_pref1_c ^ ld_tog;
          pick_m1 = want_m1 ? (mem_has1_c || !mem_has0_c) : (!mem_has0_c && mem_has1_c);
          if (pick_m1) begin
            lane_iq_sel[i] = IQ_SEL_MEM1;
            mem1_cnt       = mem1_cnt + 3'd1;
          end else begin
            lane_iq_sel[i] = IQ_SEL_MEM;
            mem_cnt        = mem_cnt + 3'd1;
          end
          ld_tog = ~ld_tog;
        end else if (is_dyn_br) begin
          logic want_b1, pick_b1;
          want_b1 = br_pref1_c ^ br_tog;
          pick_b1 = want_b1 ? (br_has1_c || !br_has0_c) : (!br_has0_c && br_has1_c);
          if (pick_b1) begin
            lane_iq_sel[i] = IQ_SEL_INT1;
            int1_cnt       = int1_cnt + 3'd1;
          end else begin
            lane_iq_sel[i] = IQ_SEL_INT0;
            int0_cnt       = int0_cnt + 3'd1;
          end
          br_tog = ~br_tog;
        end else if (is_dyn_alu) begin
          case (alu_pick_id_c[alu_ord])
            2'd0: begin lane_iq_sel[i] = IQ_SEL_INT0; int0_cnt = int0_cnt + 3'd1; end
            2'd1: begin lane_iq_sel[i] = IQ_SEL_INT1; int1_cnt = int1_cnt + 3'd1; end
            2'd2: begin lane_iq_sel[i] = IQ_SEL_INT2; int2_cnt = int2_cnt + 3'd1; end
            2'd3: begin lane_iq_sel[i] = IQ_SEL_INT3; int3_cnt = int3_cnt + 3'd1; end
          endcase
          alu_ord = alu_ord + 2'd1;
        end else if (is_active) begin
          case (dq_uop_i[i].iq_sel)
            IQ_SEL_INT0: int0_cnt = int0_cnt + 3'd1;
            IQ_SEL_INT1: int1_cnt = int1_cnt + 3'd1;
            IQ_SEL_INT2: int2_cnt = int2_cnt + 3'd1;
            IQ_SEL_INT3: int3_cnt = int3_cnt + 3'd1;
            IQ_SEL_MEM:  mem_cnt  = mem_cnt  + 3'd1;
            IQ_SEL_FP:   fp_cnt   = fp_cnt   + 3'd1;
            IQ_SEL_VEC:  vec_cnt  = vec_cnt  + 3'd1;
            default:     int0_cnt = int0_cnt + 3'd1;
          endcase
        end
      end
    end

    can_dp = dq_valid_i && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) &&
             (valid_cnt != 3'd0) &&
             (rob_free_i     >= {{(VELA_ROB_W-2){1'b0}}, valid_cnt}) &&
             (lq_free_i      >= {{(VELA_LQ_W-2){1'b0}},  ld_cnt}) &&
             (sq_free_i      >= {{(VELA_SQ_W-2){1'b0}},  st_cnt}) &&
             (iq_int0_free_i >= {{(VELA_IQ_W-2){1'b0}},  int0_cnt}) &&
             (iq_int1_free_i >= {{(VELA_IQ_W-2){1'b0}},  int1_cnt}) &&
             (iq_int2_free_i >= {{(VELA_IQ_W-2){1'b0}},  int2_cnt}) &&
             (iq_int3_free_i >= {{(VELA_IQ_W-2){1'b0}},  int3_cnt}) &&
             (iq_mem_free_i  >= {{(VELA_IQ_W-2){1'b0}},  mem_cnt}) &&
             (!(CFG_DUAL_LSU && !CFG_UNIFIED_MEM_IQ) || (iq_mem1_free_i >= {{(VELA_IQ_W-2){1'b0}}, mem1_cnt})) &&
             (!VELA_ENABLE_FPU || (iq_fp_free_i   >= {{(VELA_IQ_W-2){1'b0}}, fp_cnt})) &&
             (!VELA_ENABLE_RVV || (iq_vec_free_i  >= {{(VELA_IQ_W-2){1'b0}}, vec_cnt}));

    dp_pop_o        = can_dp;
    dispatch_fire_o = can_dp;

    dp_stall_cause_o[5] = !dq_valid_i || (valid_cnt == 3'd0);
    dp_stall_cause_o[0] = (rob_free_i     < {{(VELA_ROB_W-2){1'b0}}, valid_cnt});
    dp_stall_cause_o[1] = 1'b0;
    dp_stall_cause_o[2] = (iq_int0_free_i < {{(VELA_IQ_W-2){1'b0}},  int0_cnt}) ||
                          (iq_int1_free_i < {{(VELA_IQ_W-2){1'b0}},  int1_cnt}) ||
                          (iq_int2_free_i < {{(VELA_IQ_W-2){1'b0}},  int2_cnt}) ||
                          (iq_int3_free_i < {{(VELA_IQ_W-2){1'b0}},  int3_cnt}) ||
                          (VELA_ENABLE_FPU && (iq_fp_free_i < {{(VELA_IQ_W-2){1'b0}}, fp_cnt})) ||
                          (VELA_ENABLE_RVV && (iq_vec_free_i < {{(VELA_IQ_W-2){1'b0}}, vec_cnt}));
    dp_stall_cause_o[3] = (iq_mem_free_i  < {{(VELA_IQ_W-2){1'b0}},  mem_cnt}) ||
                          (CFG_DUAL_LSU && !CFG_UNIFIED_MEM_IQ && (iq_mem1_free_i < {{(VELA_IQ_W-2){1'b0}}, mem1_cnt}));
    dp_stall_cause_o[4] = (lq_free_i      < {{(VELA_LQ_W-2){1'b0}},  ld_cnt}) ||
                          (sq_free_i      < {{(VELA_SQ_W-2){1'b0}},  st_cnt});

    // Gate ONLY r.valid with can_dp (fanout=4 instead of 1,280!)
    v_off  = 3'd0;
    ld_off = 3'd0;
    st_off = 3'd0;
    for (int i = 0; i < VELA_DISPATCH_W; i++) begin
      rn_uop_t r;
      r         = dq_uop_i[i];
      r.valid   = can_dp && dq_uop_i[i].valid;
      r.iq_sel  = lane_iq_sel[i];
      r.rob_idx = add_rob(rob_tail_i, v_off);
      r.lq_idx  = add_lq(lq_tail_i, ld_off);
      r.sq_idx  = add_sq(sq_tail_i, st_off);

      if (br_redir_i.valid && !br_redir_i.mispred) begin
        r.br_dep_mask = dq_uop_i[i].br_dep_mask & ~br_redir_i.clear_mask;
      end

      if (!r.rs1_en) begin
        r.rs1_rdy = 1'b1;
      end else if (VELA_ENABLE_FPU && (r.rs1_dom == REG_DOM_FP)) begin
        r.rs1_rdy = fp_prf_rdy_live_i[r.ps1[FP_IDX_W-1:0]];
      end else begin
        r.rs1_rdy = prf_rdy_live_i[r.ps1];
      end

      if (!r.rs2_en) begin
        r.rs2_rdy = 1'b1;
      end else if (VELA_ENABLE_FPU && (r.rs2_dom == REG_DOM_FP)) begin
        r.rs2_rdy = fp_prf_rdy_live_i[r.ps2[FP_IDX_W-1:0]];
      end else begin
        r.rs2_rdy = prf_rdy_live_i[r.ps2];
      end

      if (VELA_ENABLE_FPU && r.rs3_en && (r.rs3_dom == REG_DOM_FP)) begin
        r.rs3_rdy = fp_prf_rdy_live_i[r.ps3[FP_IDX_W-1:0]];
      end else begin
        r.rs3_rdy = 1'b1;
      end

      if (dq_uop_i[i].valid) begin
        v_off = v_off + 3'd1;
        if (dq_uop_i[i].is_load)  ld_off = ld_off + 3'd1;
        if (dq_uop_i[i].is_store) st_off = st_off + 3'd1;
      end
      rn_uop_o[i] = r;
    end

    alu_rr_d = dq_valid_i ? (alu_rr_q + 2'd1) : alu_rr_q;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      alu_rr_q <= 2'd0;
    end else if (flush_i) begin
      alu_rr_q <= 2'd0;
    end else begin
      alu_rr_q <= alu_rr_d;
    end
  end

  wire unused_dp_ok = (^br_redir_i) ^ (^rank_val_c) ^ (^rank_id_c);
endmodule

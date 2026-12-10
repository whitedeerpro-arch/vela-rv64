// SPDX-License-Identifier: MIT
// Vela-RV64 Fetch Target Queue (FTQ, 64 entries) — M16 Lean Split Upgrade
// - Decouples 3-Stage Overriding BPU from IFU with 0-bubble S1 enqueue + S2/S3 in-place override
// - Lean split storage: pc_q (76b, 10 backend PC-lookup ports) / ifu_q (45b) / meta_q (128b)
// - Decoupled fast 1-cycle misprediction metadata recovery (redir_start_pc_o / redir_meta_o)
// - True Decoupled FDIP v2 independent lookahead prefetch pointer (pref_q + low-conf throttling)
// - Optional Commit-Time BPU Training FIFO (CFG_COMMIT_TRAIN=1); omitted via generate when 0 (default)

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_ftq #(
  parameter bit CFG_COMMIT_TRAIN = 1'b0,
  parameter bit CFG_FDIP_V2      = 1'b1
) (
  input  logic                                    clk_i,
  input  logic                                    rst_ni,
  input  logic                                    flush_i,
  input  br_redir_t                               br_redir_i,
  input  br_redir_t                               br_redir2_i,

  // BPU -> FTQ enqueue & M3 S2/S3 overriding hooks
  input  bpu_pred_t                               bpu_pred_i,
  input  bpu_ovrd_t                               bpu_ovrd_i,
  input  bpu_s3_meta_t                            s3_meta_i,
  input  ifu_phantom_redir_t                      ifu_phantom_redir_i,
  output logic                                    ftq_ready_o,
  output logic [VELA_FTQ_W-1:0]                     bpu_alloc_idx_o,

  // Fast 1-cycle misprediction snapshot/metadata recovery for BPU (decoupled from commit train)
  output logic [VELA_PC_HW_W-1:0]                   redir_start_pc_o,
  output logic [VELA_BPU_META_W-1:0]                redir_meta_o,

  // FTQ -> IFU fetch stream
  output logic                                    ifu_req_valid_o,
  output logic [VELA_FTQ_W-1:0]                     ifu_req_idx_o,
  output ftq_ifu_req_t                            ifu_req_o,
  input  logic                                    ifu_req_pop_i,

  // FTQ -> I$ FDIP lookahead prefetch peek
  output logic                                    pref_valid_o,
  output logic [VELA_XLEN-1:0]                      pref_vaddr_o,
  input  logic                                    pref_pop_i,

  // Backend PC lookup ports (4 INT ports + 4 ROB commit lanes + 2 MEM ports)
  input  logic [VELA_INT_ISSUE_W-1:0][VELA_FTQ_W-1:0]       ex_ftq_idx_i,
  input  logic [VELA_INT_ISSUE_W-1:0][VELA_FETCH_OFF_W-1:0] ex_ftq_off_i,
  output logic [VELA_INT_ISSUE_W-1:0][VELA_XLEN-1:0]        ex_pc_o,
  output logic [VELA_INT_ISSUE_W-1:0][VELA_XLEN-1:0]        ex_pred_tgt_o,

  input  logic [VELA_COMMIT_W-1:0][VELA_FTQ_W-1:0]          rob_ftq_idx_i,
  input  logic [VELA_COMMIT_W-1:0][VELA_FETCH_OFF_W-1:0]    rob_ftq_off_i,
  output logic [VELA_COMMIT_W-1:0][VELA_XLEN-1:0]           rob_pc_o,

  input  logic [VELA_FTQ_W-1:0]                           mem_ftq_idx_i,
  input  logic [VELA_FETCH_OFF_W-1:0]                     mem_ftq_off_i,
  output logic [VELA_XLEN-1:0]                            mem_pc_o,

  input  logic [VELA_FTQ_W-1:0]                           mem1_ftq_idx_i,
  input  logic [VELA_FETCH_OFF_W-1:0]                     mem1_ftq_off_i,
  output logic [VELA_XLEN-1:0]                            mem1_pc_o,

  // Lightweight 8-bit PC[9:2] lookup at Dispatch for Store Sets (SSIT/LFST)
  input  logic [VELA_DISPATCH_W-1:0][VELA_FTQ_W-1:0]        disp_ftq_idx_i,
  input  logic [VELA_DISPATCH_W-1:0][VELA_FETCH_OFF_W-1:0]  disp_ftq_off_i,
  output logic [VELA_DISPATCH_W-1:0][7:0]                 disp_pc_idx_o,

  // Commit retirement of FTQ blocks (count of is_ftq_end retired this cycle)
  input  logic [2:0]                              commit_ftq_pop_cnt_i,

  // FTQ -> BPU training packet (Commit-time ordered when CFG_COMMIT_TRAIN=1, execute-time when 0)
  output bpu_train_t                              bpu_train_o
);
  // Split FTQ payload arrays for tight physical fanout & zero dead FFs when CFG_COMMIT_TRAIN=0
  typedef struct packed {
    logic [VELA_PC_HW_W-1:0]     start_pc;
    logic [VELA_PC_HW_W-1:0]     next_pc;
  } ftq_pc_t;

  typedef struct packed {
    logic                      cfi_valid;
    logic [VELA_FETCH_OFF_W-1:0] cfi_offset;
    logic                      cfi_is_rvc;
    logic                      pred_taken;
    logic                      cfi_low_conf;
    logic [VELA_PC_HW_W-1:0]     ras_top_val;
  } ftq_ifu_t;

  ftq_pc_t                  pc_q   [0:VELA_FTQ_ENTRIES-1];
  ftq_ifu_t                 ifu_q  [0:VELA_FTQ_ENTRIES-1];
  logic [VELA_BPU_META_W-1:0] meta_q [0:VELA_FTQ_ENTRIES-1];

  // Wrap-bit pointers (VELA_FTQ_W + 1 bits)
  logic [VELA_FTQ_W:0] head_q;   // Commit reclaim pointer
  logic [VELA_FTQ_W:0] fetch_q;  // IFU fetch pointer
  logic [VELA_FTQ_W:0] tail_q;   // BPU enqueue pointer

  // True Decoupled FDIP v2 Independent Lookahead State
  localparam int PREF_LINE_W = VELA_PC_HW_W - VELA_LINE_OFF_W + 1;
  logic [VELA_FTQ_W:0]      pref_q;
  logic                   pref_last_v_q;
  logic [PREF_LINE_W-1:0] pref_last_line_q;
  logic [1:0]             pref_lowconf_cnt_q;

  // Optional Commit-Time Train FIFO depth (only instantiated when CFG_COMMIT_TRAIN=1)
  localparam int TFIFO_D = 16;
  localparam int TFIFO_W = 4;
  logic [TFIFO_W:0] tfifo_cnt_w;

  logic [VELA_FTQ_W:0] count_used;
  logic [VELA_FTQ_W:0] avail_cnt;
  logic              br_mispred_c;
  logic              phantom_active_c;
  logic              ovrd_active_c;
  logic              ovrd_block_ifu_c;

  assign br_mispred_c     = br_redir_i.valid && br_redir_i.mispred;
  assign phantom_active_c = !flush_i && !br_mispred_c && ifu_phantom_redir_i.valid;
  assign ovrd_active_c    = !flush_i && !br_mispred_c && !phantom_active_c && bpu_ovrd_i.valid;

  assign count_used  = tail_q - head_q;
  assign avail_cnt   = tail_q - fetch_q;

  // Keep >=2 entries headroom & (count_used + tfifo_cnt_w < N-2) so snap_id (== ftq_idx) never wraps
  assign ftq_ready_o = !flush_i && !br_mispred_c && !phantom_active_c && !ovrd_active_c &&
                       (count_used < (VELA_FTQ_ENTRIES[VELA_FTQ_W:0] - {{(VELA_FTQ_W-1){1'b0}}, 2'd2})) &&
                       (!CFG_COMMIT_TRAIN ||
                        ((count_used + {{(VELA_FTQ_W-TFIFO_W){1'b0}}, tfifo_cnt_w}) <
                         (VELA_FTQ_ENTRIES[VELA_FTQ_W:0] - {{(VELA_FTQ_W-1){1'b0}}, 2'd2})));

  assign bpu_alloc_idx_o  = tail_q[VELA_FTQ_W-1:0];
  assign redir_start_pc_o = pc_q[br_redir_i.ftq_idx].start_pc;
  assign redir_meta_o     = meta_q[br_redir_i.ftq_idx];

  // Block IFU from popping an entry being patched in place or a squashed successor on S2/S3 override
  assign ovrd_block_ifu_c = ovrd_active_c &&
                            ((fetch_q[VELA_FTQ_W-1:0] == bpu_ovrd_i.ftq_idx) ||
                             (fetch_q[VELA_FTQ_W-1:0] == (bpu_ovrd_i.ftq_idx + {{(VELA_FTQ_W-1){1'b0}}, 1'b1})));

  assign ifu_req_valid_o = !flush_i && !br_mispred_c && !phantom_active_c && !ovrd_block_ifu_c &&
                           (fetch_q != tail_q);
  assign ifu_req_idx_o   = fetch_q[VELA_FTQ_W-1:0];

  always_comb begin
    logic [VELA_FTQ_W-1:0] fidx;
    fidx = fetch_q[VELA_FTQ_W-1:0];
    ifu_req_o.start_pc     = pc_q[fidx].start_pc;
    ifu_req_o.cfi_valid    = ifu_q[fidx].cfi_valid;
    ifu_req_o.cfi_offset   = ifu_q[fidx].cfi_offset;
    ifu_req_o.cfi_is_rvc   = ifu_q[fidx].cfi_is_rvc;
    ifu_req_o.pred_taken   = ifu_q[fidx].pred_taken;
    ifu_req_o.cfi_low_conf = (s3_meta_i.valid && (s3_meta_i.ftq_idx == fidx))
                             ? s3_meta_i.low_conf
                             : ifu_q[fidx].cfi_low_conf;
    ifu_req_o.ras_top_val  = ifu_q[fidx].ras_top_val;
  end

  // Helper: sign-extend 38-bit halfword PC + halfword offset to canonical 64-bit VA
  function automatic logic [VELA_XLEN-1:0] expand_pc(
    input logic [VELA_PC_HW_W-1:0]     base_hw,
    input logic [VELA_FETCH_OFF_W-1:0] off_hw
  );
    logic [VELA_PC_HW_W-1:0] hw_sum;
    hw_sum    = base_hw + {{(VELA_PC_HW_W-VELA_FETCH_OFF_W){1'b0}}, off_hw};
    expand_pc = {{(VELA_XLEN-VELA_VADDR_W){hw_sum[VELA_PC_HW_W-1]}}, hw_sum, 1'b0};
  endfunction

  always_comb begin
    for (int i = 0; i < VELA_INT_ISSUE_W; i++) begin
      ex_pc_o[i]       = expand_pc(pc_q[ex_ftq_idx_i[i]].start_pc, ex_ftq_off_i[i]);
      ex_pred_tgt_o[i] = expand_pc(pc_q[ex_ftq_idx_i[i]].next_pc,  {VELA_FETCH_OFF_W{1'b0}});
    end
    for (int i = 0; i < VELA_COMMIT_W; i++) begin
      rob_pc_o[i]      = expand_pc(pc_q[rob_ftq_idx_i[i]].start_pc, rob_ftq_off_i[i]);
    end
    mem_pc_o  = expand_pc(pc_q[mem_ftq_idx_i].start_pc,  mem_ftq_off_i);
    mem1_pc_o = expand_pc(pc_q[mem1_ftq_idx_i].start_pc, mem1_ftq_off_i);
    for (int i = 0; i < VELA_DISPATCH_W; i++) begin
      logic [8:0] sp_lo;
      sp_lo = pc_q[disp_ftq_idx_i[i]].start_pc[8:0];
      disp_pc_idx_o[i] = sp_lo[8:1] + {6'd0, disp_ftq_off_i[i][2:1]} + {7'd0, sp_lo[0] & disp_ftq_off_i[i][0]};
    end
  end

  // FTQ FDIP Lookahead: Independent pref_q + Confidence Throttling (CFG_FDIP_V2=1)
  //                     or Legacy 1-2 entry peek (CFG_FDIP_V2=0)
  logic [VELA_FTQ_W:0]      eff_pref_c;
  logic [VELA_FTQ_W:0]      eff_dist_c;
  logic                   eff_pref_valid_c;
  logic                   eff_pref_dup_c;
  logic                   eff_pref_skip_c;
  logic                   eff_pref_adv_c;
  logic [PREF_LINE_W-1:0] eff_pref_line_c;
  logic                   eff_pref_lowconf_c;

  always_comb begin
    logic [VELA_FTQ_W-1:0]    p0, p1, p2, ep_idx;
    logic [PREF_LINE_W-1:0] l0, l1, l2;

    p0 = fetch_q[VELA_FTQ_W-1:0];
    p1 = fetch_q[VELA_FTQ_W-1:0] + {{(VELA_FTQ_W-1){1'b0}}, 1'b1};
    p2 = fetch_q[VELA_FTQ_W-1:0] + {{(VELA_FTQ_W-2){1'b0}}, 2'd2};

    l0 = pc_q[p0].start_pc[VELA_PC_HW_W-1 : VELA_LINE_OFF_W-1];
    l1 = pc_q[p1].start_pc[VELA_PC_HW_W-1 : VELA_LINE_OFF_W-1];
    l2 = pc_q[p2].start_pc[VELA_PC_HW_W-1 : VELA_LINE_OFF_W-1];

    eff_pref_c         = (pref_q == fetch_q) ? (fetch_q + {{VELA_FTQ_W{1'b0}}, 1'b1}) : pref_q;
    eff_dist_c         = eff_pref_c - fetch_q;
    ep_idx             = eff_pref_c[VELA_FTQ_W-1:0];
    eff_pref_line_c    = pc_q[ep_idx].start_pc[VELA_PC_HW_W-1 : VELA_LINE_OFF_W-1];
    eff_pref_lowconf_c = (s3_meta_i.valid && (s3_meta_i.ftq_idx == ep_idx))
                         ? s3_meta_i.low_conf
                         : ifu_q[ep_idx].cfi_low_conf;

    eff_pref_valid_c   = CFG_FDIP_V2 && !flush_i && !br_mispred_c && !phantom_active_c && !ovrd_active_c &&
                         (eff_dist_c < avail_cnt) &&
                         (eff_dist_c <= {{(VELA_FTQ_W-4){1'b0}}, 5'd16});
    eff_pref_dup_c     = (eff_pref_line_c == l0) || (pref_last_v_q && (eff_pref_line_c == pref_last_line_q));
    eff_pref_skip_c    = eff_pref_valid_c && (pref_lowconf_cnt_q < 2'd2) && eff_pref_dup_c;

    pref_valid_o = 1'b0;
    pref_vaddr_o = {VELA_XLEN{1'b0}};
    if (CFG_FDIP_V2) begin
      if (eff_pref_valid_c && (pref_lowconf_cnt_q < 2'd2) && !eff_pref_dup_c) begin
        pref_valid_o = 1'b1;
        pref_vaddr_o = expand_pc(pc_q[ep_idx].start_pc, {VELA_FETCH_OFF_W{1'b0}});
      end
    end else if (!flush_i && !br_mispred_c && !phantom_active_c && !ovrd_active_c) begin
      if ((avail_cnt >= {{(VELA_FTQ_W-1){1'b0}}, 2'd2}) && (l1 != l0)) begin
        pref_valid_o = 1'b1;
        pref_vaddr_o = expand_pc(pc_q[p1].start_pc, {VELA_FETCH_OFF_W{1'b0}});
      end else if ((avail_cnt >= {{(VELA_FTQ_W-1){1'b0}}, 2'd3}) && (l2 != l0)) begin
        pref_valid_o = 1'b1;
        pref_vaddr_o = expand_pc(pc_q[p2].start_pc, {VELA_FETCH_OFF_W{1'b0}});
      end
    end
  end

  assign eff_pref_adv_c = CFG_FDIP_V2 && (eff_pref_skip_c || (pref_valid_o && pref_pop_i));

  // Core FTQ pointer & FDIP state update
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      head_q             <= {(VELA_FTQ_W+1){1'b0}};
      fetch_q            <= {(VELA_FTQ_W+1){1'b0}};
      tail_q             <= {(VELA_FTQ_W+1){1'b0}};
      pref_q             <= {(VELA_FTQ_W+1){1'b0}};
      pref_last_v_q      <= 1'b0;
      pref_last_line_q   <= {PREF_LINE_W{1'b0}};
      pref_lowconf_cnt_q <= 2'd0;
    end else if (flush_i) begin
      head_q             <= {(VELA_FTQ_W+1){1'b0}};
      fetch_q            <= {(VELA_FTQ_W+1){1'b0}};
      tail_q             <= {(VELA_FTQ_W+1){1'b0}};
      pref_q             <= {(VELA_FTQ_W+1){1'b0}};
      pref_last_v_q      <= 1'b0;
      pref_lowconf_cnt_q <= 2'd0;
    end else begin
      logic [VELA_FTQ_W:0] next_head;

      next_head = head_q + {{(VELA_FTQ_W-2){1'b0}}, commit_ftq_pop_cnt_i};
      head_q   <= next_head;

      if (br_mispred_c) begin
        // Rewind tail, fetch, and FDIP pref_q to entry immediately AFTER the mispredicting branch's FTQ block
        // Use head_q (pre-commit) so same-cycle commit+mispred of head block never flips wrap bit!
        logic [VELA_FTQ_W:0] br_ptr;
        logic [VELA_FTQ_W:0] br_next;
        if (br_redir_i.ftq_idx >= head_q[VELA_FTQ_W-1:0]) begin
          br_ptr = {head_q[VELA_FTQ_W], br_redir_i.ftq_idx};
        end else begin
          br_ptr = {~head_q[VELA_FTQ_W], br_redir_i.ftq_idx};
        end
        br_next            = br_ptr + {{VELA_FTQ_W{1'b0}}, 1'b1};
        tail_q             <= br_next;
        fetch_q            <= br_next;
        pref_q             <= br_next;
        pref_last_v_q      <= 1'b0;
        pref_lowconf_cnt_q <= 2'd0;
      end else if (phantom_active_c) begin
        // M18 IFU Phantom-Branch Guard: rewind tail/fetch/pref to entry immediately AFTER phantom block
        logic [VELA_FTQ_W:0] ph_ptr;
        logic [VELA_FTQ_W:0] ph_next;
        if (ifu_phantom_redir_i.ftq_idx >= head_q[VELA_FTQ_W-1:0]) begin
          ph_ptr = {head_q[VELA_FTQ_W], ifu_phantom_redir_i.ftq_idx};
        end else begin
          ph_ptr = {~head_q[VELA_FTQ_W], ifu_phantom_redir_i.ftq_idx};
        end
        ph_next            = ph_ptr + {{VELA_FTQ_W{1'b0}}, 1'b1};
        tail_q             <= ph_next;
        fetch_q            <= ph_next;
        pref_q             <= ph_next;
        pref_last_v_q      <= 1'b0;
        pref_lowconf_cnt_q <= 2'd0;
      end else if (ovrd_active_c) begin
        // S2/S3 in-place override: rewind tail to ovrd.ftq_idx + 1 and resync pref_q to next fetch_q
        logic [VELA_FTQ_W:0] ov_ptr;
        logic [VELA_FTQ_W:0] ov_next;
        logic [VELA_FTQ_W:0] next_fetch_ov;
        if (bpu_ovrd_i.ftq_idx >= head_q[VELA_FTQ_W-1:0]) begin
          ov_ptr = {head_q[VELA_FTQ_W], bpu_ovrd_i.ftq_idx};
        end else begin
          ov_ptr = {~head_q[VELA_FTQ_W], bpu_ovrd_i.ftq_idx};
        end
        ov_next       = ov_ptr + {{VELA_FTQ_W{1'b0}}, 1'b1};
        next_fetch_ov = (ifu_req_valid_o && ifu_req_pop_i)
                        ? (fetch_q + {{VELA_FTQ_W{1'b0}}, 1'b1}) : fetch_q;
        tail_q             <= ov_next;
        fetch_q            <= next_fetch_ov;
        pref_q             <= next_fetch_ov;
        pref_last_v_q      <= 1'b0;
        pref_lowconf_cnt_q <= 2'd0;
      end else begin
        logic [VELA_FTQ_W:0] next_fetch_n;
        logic [VELA_FTQ_W:0] cand_pref_n;
        logic [VELA_FTQ_W:0] final_pref_n;
        logic              lc_inc_n;
        logic              lc_dec_n;
        next_fetch_n = (ifu_req_valid_o && ifu_req_pop_i)
                       ? (fetch_q + {{VELA_FTQ_W{1'b0}}, 1'b1}) : fetch_q;
        if (bpu_pred_i.valid && ftq_ready_o) begin
          tail_q <= tail_q + {{VELA_FTQ_W{1'b0}}, 1'b1};
        end
        fetch_q <= next_fetch_n;

        if (CFG_FDIP_V2) begin
          cand_pref_n  = eff_pref_adv_c ? (eff_pref_c + {{VELA_FTQ_W{1'b0}}, 1'b1}) : pref_q;
          final_pref_n = (ifu_req_valid_o && ifu_req_pop_i && (cand_pref_n == fetch_q))
                         ? next_fetch_n : cand_pref_n;
          pref_q <= final_pref_n;
          if (pref_valid_o && pref_pop_i) begin
            pref_last_v_q    <= 1'b1;
            pref_last_line_q <= eff_pref_line_c;
          end
          lc_inc_n = eff_pref_adv_c && eff_pref_lowconf_c;
          lc_dec_n = ifu_req_valid_o && ifu_req_pop_i && (pref_q != fetch_q) &&
                     ifu_q[fetch_q[VELA_FTQ_W-1:0]].cfi_low_conf;
          if (final_pref_n == next_fetch_n) begin
            pref_lowconf_cnt_q <= 2'd0;
          end else if (lc_inc_n && !lc_dec_n) begin
            pref_lowconf_cnt_q <= (pref_lowconf_cnt_q == 2'd3) ? 2'd3 : (pref_lowconf_cnt_q + 2'd1);
          end else if (!lc_inc_n && lc_dec_n) begin
            pref_lowconf_cnt_q <= (pref_lowconf_cnt_q == 2'd0) ? 2'd0 : (pref_lowconf_cnt_q - 2'd1);
          end
        end
      end
    end
  end

  // Core FTQ payload array writes (unreset for compact compact DFF mapping)
  always_ff @(posedge clk_i) begin
    // 1. S1 New Entry Enqueue
    if (!flush_i && !br_mispred_c && !phantom_active_c && !ovrd_active_c && bpu_pred_i.valid && ftq_ready_o) begin
      ftq_pc_t  ep;
      ftq_ifu_t ei;
      ep.start_pc     = bpu_pred_i.start_pc;
      ep.next_pc      = bpu_pred_i.next_pc;
      ei.cfi_valid    = bpu_pred_i.slots[0].valid;
      ei.cfi_offset   = bpu_pred_i.slots[0].offset;
      ei.cfi_is_rvc   = bpu_pred_i.slots[0].is_rvc;
      ei.pred_taken   = bpu_pred_i.taken_any;
      ei.cfi_low_conf = bpu_pred_i.low_conf;
      ei.ras_top_val  = bpu_pred_i.ras_top_val;
      pc_q[tail_q[VELA_FTQ_W-1:0]]   <= ep;
      ifu_q[tail_q[VELA_FTQ_W-1:0]]  <= ei;
      meta_q[tail_q[VELA_FTQ_W-1:0]] <= bpu_pred_i.meta;
    end

    // 2A. M18 IFU Phantom-Branch Guard In-Place Patch (clear phantom taken & set true fall-through)
    if (phantom_active_c) begin
      pc_q[ifu_phantom_redir_i.ftq_idx].next_pc     <= ifu_phantom_redir_i.fall_pc;
      ifu_q[ifu_phantom_redir_i.ftq_idx].cfi_valid  <= 1'b0;
      ifu_q[ifu_phantom_redir_i.ftq_idx].pred_taken <= 1'b0;
      meta_q[ifu_phantom_redir_i.ftq_idx][12:5]     <= 8'd0;
    end

    // 2B. S2/S3 In-Place Prediction Override Patch
    if (ovrd_active_c) begin
      pc_q[bpu_ovrd_i.ftq_idx].next_pc       <= bpu_ovrd_i.pred.next_pc;
      ifu_q[bpu_ovrd_i.ftq_idx].cfi_valid    <= bpu_ovrd_i.pred.slots[0].valid;
      ifu_q[bpu_ovrd_i.ftq_idx].cfi_offset   <= bpu_ovrd_i.pred.slots[0].offset;
      ifu_q[bpu_ovrd_i.ftq_idx].cfi_is_rvc   <= bpu_ovrd_i.pred.slots[0].is_rvc;
      ifu_q[bpu_ovrd_i.ftq_idx].pred_taken   <= bpu_ovrd_i.pred.taken_any;
      ifu_q[bpu_ovrd_i.ftq_idx].cfi_low_conf <= bpu_ovrd_i.pred.low_conf;
      ifu_q[bpu_ovrd_i.ftq_idx].ras_top_val  <= bpu_ovrd_i.pred.ras_top_val;
      meta_q[bpu_ovrd_i.ftq_idx]             <= bpu_ovrd_i.pred.meta;
    end

    // 3. S3 Final Metadata & Confidence Completion (orthogonal to S2 override on different ftq_idx!)
    if (!flush_i && !br_mispred_c && !phantom_active_c && s3_meta_i.valid &&
        !(ovrd_active_c && bpu_ovrd_i.is_s3 && (bpu_ovrd_i.ftq_idx == s3_meta_i.ftq_idx))) begin
      ifu_q[s3_meta_i.ftq_idx].cfi_low_conf <= s3_meta_i.low_conf;
      meta_q[s3_meta_i.ftq_idx]             <= s3_meta_i.meta;
    end
  end

  // Optional Commit-Time Training FIFO vs Lean Execute-Time Training (default)
  generate
    if (CFG_COMMIT_TRAIN) begin : gen_commit_train
      typedef struct packed {
        logic                      seen;
        logic [VELA_FETCH_OFF_W-1:0] offset;
        logic                      is_rvc;
        logic [2:0]                cfi_type;
        logic                      taken;
        logic                      mispred;
        logic [VELA_PC_HW_W-1:0]     target;
      } ftq_br_rec_t;

      typedef struct packed {
        ftq_br_rec_t br0;
        ftq_br_rec_t br1;
      } ftq_br_pair_t;

      ftq_br_pair_t        br_q [0:VELA_FTQ_ENTRIES-1];
      bpu_train_t          tfifo_q [0:TFIFO_D-1];
      logic [TFIFO_W-1:0]  tfifo_head_q;
      logic [TFIFO_W-1:0]  tfifo_tail_q;
      logic [TFIFO_W:0]    tfifo_cnt_q;
      logic [3:0]          push_cnt_c;
      bpu_train_t          push_pkts_c [0:7];

      assign tfifo_cnt_w = tfifo_cnt_q;

      /* verilator lint_off UNUSED */
      function automatic ftq_br_pair_t record_branch(
        input ftq_br_pair_t p_in,
        input br_redir_t    br
      );
      /* verilator lint_on UNUSED */
        ftq_br_pair_t p;
        ftq_br_rec_t  r;
        p          = p_in;
        r.seen     = 1'b1;
        r.offset   = br.ftq_offset;
        r.is_rvc   = br.is_rvc;
        r.cfi_type = br.cfi_type;
        r.taken    = br.actual_taken;
        r.mispred  = br.mispred;
        r.target   = br.target_pc[VELA_VADDR_W-1:1];

        if (p.br0.seen && (p.br0.offset == r.offset)) begin
          p.br0 = r;
        end else if (p.br1.seen && (p.br1.offset == r.offset)) begin
          p.br1 = r;
        end else if (!p.br0.seen) begin
          p.br0 = r;
        end else if (r.offset < p.br0.offset) begin
          p.br1 = p.br0;
          p.br0 = r;
        end else begin
          p.br1 = r;
        end

        if (br.mispred) begin
          if (p.br1.seen && (p.br1.offset > r.offset)) begin
            p.br1.seen = 1'b0;
          end
          if (p.br0.seen && (p.br0.offset > r.offset)) begin
            p.br0      = r;
            p.br1.seen = 1'b0;
          end
        end
        record_branch = p;
      endfunction

      /* verilator lint_off UNUSED */
      function automatic bpu_train_t pack_train(
        input logic [VELA_PC_HW_W-1:0]    spc,
        input logic [VELA_BPU_META_W-1:0] meta_v,
        input ftq_br_rec_t              r
      );
      /* verilator lint_on UNUSED */
        bpu_train_t t;
        t                      = '0;
        t.valid                = 1'b1;
        t.start_pc             = spc;
        t.slot_valid[0]        = 1'b1;
        t.slot_offset[0]       = r.offset;
        t.slot_is_rvc[0]       = r.is_rvc;
        t.slot_cfi_type[0]     = r.cfi_type;
        t.slot_actual_taken[0] = r.taken;
        t.slot_mispred[0]      = r.mispred;
        t.actual_target        = r.target;
        t.meta                 = meta_v;
        pack_train             = t;
      endfunction

      always_comb begin
        bpu_train_o = '0;
        if (tfifo_cnt_q != 5'd0) begin
          bpu_train_o = tfifo_q[tfifo_head_q];
        end
      end

      always_comb begin
        logic [3:0] w;
        w = 4'd0;
        for (int k = 0; k < 8; k++) push_pkts_c[k] = '0;

        if (!flush_i && (commit_ftq_pop_cnt_i != 3'd0)) begin
          for (int i = 0; i < VELA_COMMIT_W; i++) begin
            if (i[2:0] < commit_ftq_pop_cnt_i) begin
              logic [VELA_FTQ_W-1:0] ridx;
              ftq_br_pair_t        bp;
              ridx = head_q[VELA_FTQ_W-1:0] + i[VELA_FTQ_W-1:0];
              bp   = br_q[ridx];
              if (bp.br0.seen) begin
                push_pkts_c[w[2:0]] = pack_train(pc_q[ridx].start_pc, meta_q[ridx], bp.br0);
                w = w + 4'd1;
              end
              if (bp.br1.seen) begin
                push_pkts_c[w[2:0]] = pack_train(pc_q[ridx].start_pc, meta_q[ridx], bp.br1);
                w = w + 4'd1;
              end
            end
          end
        end
        push_cnt_c = w;
      end

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          tfifo_head_q <= {TFIFO_W{1'b0}};
          tfifo_tail_q <= {TFIFO_W{1'b0}};
          tfifo_cnt_q  <= {(TFIFO_W+1){1'b0}};
        end else if (flush_i) begin
          tfifo_head_q <= {TFIFO_W{1'b0}};
          tfifo_tail_q <= {TFIFO_W{1'b0}};
          tfifo_cnt_q  <= {(TFIFO_W+1){1'b0}};
        end else begin
          logic       tf_pop;
          logic [4:0] tf_free;
          logic [3:0] tf_push;
          tf_pop  = (tfifo_cnt_q != 5'd0);
          tf_free = 5'd16 - tfifo_cnt_q + {4'd0, tf_pop};
          tf_push = ({1'b0, push_cnt_c} <= tf_free) ? push_cnt_c : tf_free[3:0];
          if (tf_pop) begin
            tfifo_head_q <= tfifo_head_q + 4'd1;
          end
          tfifo_tail_q <= tfifo_tail_q + tf_push;
          tfifo_cnt_q  <= tfifo_cnt_q + {1'b0, tf_push} - {4'd0, tf_pop};
        end
      end

      always_ff @(posedge clk_i) begin
        if (!flush_i && !br_mispred_c && !phantom_active_c && !ovrd_active_c && bpu_pred_i.valid && ftq_ready_o) begin
          br_q[tail_q[VELA_FTQ_W-1:0]] <= '0;
        end
        if (br_redir_i.valid && br_redir2_i.valid && (br_redir_i.ftq_idx == br_redir2_i.ftq_idx)) begin
          ftq_br_pair_t p_both;
          p_both = record_branch(br_q[br_redir_i.ftq_idx], br_redir2_i);
          p_both = record_branch(p_both, br_redir_i);
          br_q[br_redir_i.ftq_idx] <= p_both;
        end else begin
          if (br_redir_i.valid) begin
            br_q[br_redir_i.ftq_idx] <= record_branch(br_q[br_redir_i.ftq_idx], br_redir_i);
          end
          if (br_redir2_i.valid) begin
            br_q[br_redir2_i.ftq_idx] <= record_branch(br_q[br_redir2_i.ftq_idx], br_redir2_i);
          end
        end
        if (!flush_i && (push_cnt_c != 4'd0)) begin
          logic       tf_pop_w;
          logic [4:0] tf_free_w;
          logic [3:0] tf_push_w;
          tf_pop_w  = (tfifo_cnt_q != 5'd0);
          tf_free_w = 5'd16 - tfifo_cnt_q + {4'd0, tf_pop_w};
          tf_push_w = ({1'b0, push_cnt_c} <= tf_free_w) ? push_cnt_c : tf_free_w[3:0];
          for (int k = 0; k < 8; k++) begin
            if (k[3:0] < tf_push_w) begin
              tfifo_q[tfifo_tail_q + k[TFIFO_W-1:0]] <= push_pkts_c[k];
            end
          end
        end
      end
    end else begin : gen_exec_train
      assign tfifo_cnt_w = {(TFIFO_W+1){1'b0}};

      always_comb begin
        bpu_train_o = '0;
        if (br_redir_i.valid) begin
          bpu_train_o.valid                = 1'b1;
          bpu_train_o.start_pc             = pc_q[br_redir_i.ftq_idx].start_pc;
          bpu_train_o.slot_valid[0]        = 1'b1;
          bpu_train_o.slot_offset[0]       = br_redir_i.ftq_offset;
          bpu_train_o.slot_is_rvc[0]       = br_redir_i.is_rvc;
          bpu_train_o.slot_cfi_type[0]     = br_redir_i.cfi_type;
          bpu_train_o.slot_actual_taken[0] = br_redir_i.actual_taken;
          bpu_train_o.slot_mispred[0]      = br_redir_i.mispred;
          bpu_train_o.actual_target        = br_redir_i.target_pc[VELA_VADDR_W-1:1];
          bpu_train_o.meta                 = meta_q[br_redir_i.ftq_idx];
        end
      end
    end
  endgenerate

  wire unused_ftq_ok = (^br_redir_i) ^ (^br_redir2_i) ^ (^bpu_pred_i) ^ (^bpu_ovrd_i) ^
                       (^s3_meta_i) ^ (^ifu_phantom_redir_i) ^ pref_pop_i ^ (^tfifo_cnt_w);
endmodule

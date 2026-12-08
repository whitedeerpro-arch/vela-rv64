// SPDX-License-Identifier: MIT
// Vela-RV64 Fetch Target Queue (FTQ, 32 entries) — M3 Upgrade
// - Decouples 3-Stage Overriding BPU from IFU with 0-bubble S1 enqueue + S2/S3 in-place override
// - Stores block PCs & branch metadata, serves PC lookups to Backend (ALU/BRU/ROB/MEM)
// - Decoupled fast 1-cycle misprediction metadata recovery (redir_start_pc_o / redir_meta_o)
// - Dual-branch per-block recording (br0/br1, offset-sorted) + Dual-BRU concurrent record
// - Zero-wrong-path-pollution Commit-Time BPU Training via 16-entry ordered Train FIFO
//   (parameterizable CFG_COMMIT_TRAIN=1 for M3 default, 0 for M2 execute-time ablation)

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_ftq #(
  parameter bit CFG_COMMIT_TRAIN = 1'b1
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

  // Backend PC lookup ports (4 INT ports + 4 ROB commit lanes + MEM)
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

  // Commit retirement of FTQ blocks (count of is_ftq_end retired this cycle)
  input  logic [2:0]                              commit_ftq_pop_cnt_i,

  // FTQ -> BPU training packet (Commit-time ordered when CFG_COMMIT_TRAIN=1)
  output bpu_train_t                              bpu_train_o
);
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
    logic [VELA_PC_HW_W-1:0]     start_pc;
    logic [VELA_PC_HW_W-1:0]     next_pc;
    logic                      cfi_valid;
    logic [VELA_FETCH_OFF_W-1:0] cfi_offset;
    logic                      cfi_is_rvc;
    logic                      pred_taken;
    logic                      cfi_low_conf;
    logic [VELA_PC_HW_W-1:0]     ras_top_val;
    logic [VELA_BPU_META_W-1:0]  meta;
    // Dual-branch resolution slots for Commit-Time 2-Slot FTB training (br0.offset < br1.offset)
    ftq_br_rec_t               br0;
    ftq_br_rec_t               br1;
  } ftq_entry_t;

  ftq_entry_t entries_q [0:VELA_FTQ_ENTRIES-1];

  // Wrap-bit pointers (VELA_FTQ_W + 1 bits)
  logic [VELA_FTQ_W:0] head_q;   // Commit reclaim pointer
  logic [VELA_FTQ_W:0] fetch_q;  // IFU fetch pointer
  logic [VELA_FTQ_W:0] tail_q;   // BPU enqueue pointer

  // 16-entry Commit-Time BPU Train FIFO (drains 1 branch/cycle -> zero wrong-path pollution)
  localparam int TFIFO_D = 16;
  localparam int TFIFO_W = 4;
  bpu_train_t          tfifo_q [0:TFIFO_D-1];
  logic [TFIFO_W-1:0]  tfifo_head_q;
  logic [TFIFO_W-1:0]  tfifo_tail_q;
  logic [TFIFO_W:0]    tfifo_cnt_q;

  logic [VELA_FTQ_W:0] count_used;
  logic [VELA_FTQ_W:0] avail_cnt;
  logic              br_mispred_c;
  logic              ovrd_active_c;
  logic              ovrd_block_ifu_c;

  assign br_mispred_c  = br_redir_i.valid && br_redir_i.mispred;
  assign ovrd_active_c = !flush_i && !br_mispred_c && bpu_ovrd_i.valid;

  assign count_used  = tail_q - head_q;
  assign avail_cnt   = tail_q - fetch_q;

  // Keep >=2 entries headroom & (count_used + tfifo_cnt_q < 30) so snap_id (== ftq_idx) never wraps onto a queued train
  assign ftq_ready_o = !flush_i && !br_mispred_c && !ovrd_active_c &&
                       (count_used < (VELA_FTQ_ENTRIES[VELA_FTQ_W:0] - {{(VELA_FTQ_W-1){1'b0}}, 2'd2})) &&
                       (!CFG_COMMIT_TRAIN || ((count_used + {1'b0, tfifo_cnt_q}) < (VELA_FTQ_ENTRIES[VELA_FTQ_W:0] - {{(VELA_FTQ_W-1){1'b0}}, 2'd2})));

  assign bpu_alloc_idx_o  = tail_q[VELA_FTQ_W-1:0];
  assign redir_start_pc_o = entries_q[br_redir_i.ftq_idx].start_pc;
  assign redir_meta_o     = entries_q[br_redir_i.ftq_idx].meta;

  // Block IFU from popping an entry being patched in place or a squashed successor on S2/S3 override
  assign ovrd_block_ifu_c = ovrd_active_c &&
                            ((fetch_q[VELA_FTQ_W-1:0] == bpu_ovrd_i.ftq_idx) ||
                             (fetch_q[VELA_FTQ_W-1:0] == (bpu_ovrd_i.ftq_idx + {{(VELA_FTQ_W-1){1'b0}}, 1'b1})));

  assign ifu_req_valid_o = !flush_i && !br_mispred_c && !ovrd_block_ifu_c &&
                           (fetch_q != tail_q);
  assign ifu_req_idx_o   = fetch_q[VELA_FTQ_W-1:0];

  always_comb begin
    logic [VELA_FTQ_W-1:0] fidx;
    fidx = fetch_q[VELA_FTQ_W-1:0];
    ifu_req_o.start_pc     = entries_q[fidx].start_pc;
    ifu_req_o.cfi_valid    = entries_q[fidx].cfi_valid;
    ifu_req_o.cfi_offset   = entries_q[fidx].cfi_offset;
    ifu_req_o.cfi_is_rvc   = entries_q[fidx].cfi_is_rvc;
    ifu_req_o.pred_taken   = entries_q[fidx].pred_taken;
    ifu_req_o.cfi_low_conf = (s3_meta_i.valid && (s3_meta_i.ftq_idx == fidx))
                             ? s3_meta_i.low_conf
                             : entries_q[fidx].cfi_low_conf;
    ifu_req_o.ras_top_val  = entries_q[fidx].ras_top_val;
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

  // Helper: insert a resolved branch into an entry's 2-slot offset-sorted record
  /* verilator lint_off UNUSED */
  function automatic ftq_entry_t record_branch(
    input ftq_entry_t e_in,
    input br_redir_t  br
  );
  /* verilator lint_on UNUSED */
    ftq_entry_t  e;
    ftq_br_rec_t r;
    e          = e_in;
    r.seen     = 1'b1;
    r.offset   = br.ftq_offset;
    r.is_rvc   = br.is_rvc;
    r.cfi_type = br.cfi_type;
    r.taken    = br.actual_taken;
    r.mispred  = br.mispred;
    r.target   = br.target_pc[VELA_VADDR_W-1:1];

    if (e.br0.seen && (e.br0.offset == r.offset)) begin
      e.br0 = r;
    end else if (e.br1.seen && (e.br1.offset == r.offset)) begin
      e.br1 = r;
    end else if (!e.br0.seen) begin
      e.br0 = r;
    end else if (r.offset < e.br0.offset) begin
      e.br1 = e.br0;
      e.br0 = r;
    end else begin
      e.br1 = r;
    end

    // On mispredict, any younger speculative branch recorded in this same 16B block is squashed
    if (br.mispred) begin
      if (e.br1.seen && (e.br1.offset > r.offset)) begin
        e.br1.seen = 1'b0;
      end
      if (e.br0.seen && (e.br0.offset > r.offset)) begin
        e.br0 = r;
        e.br1.seen = 1'b0;
      end
    end
    record_branch = e;
  endfunction

  // Helper: pack a single committed branch record into bpu_train_t
  /* verilator lint_off UNUSED */
  function automatic bpu_train_t pack_train(
    input ftq_entry_t  e,
    input ftq_br_rec_t r
  );
  /* verilator lint_on UNUSED */
    bpu_train_t t;
    t                      = '0;
    t.valid                = 1'b1;
    t.start_pc             = e.start_pc;
    t.slot_valid[0]        = 1'b1;
    t.slot_offset[0]       = r.offset;
    t.slot_is_rvc[0]       = r.is_rvc;
    t.slot_cfi_type[0]     = r.cfi_type;
    t.slot_actual_taken[0] = r.taken;
    t.slot_mispred[0]      = r.mispred;
    t.actual_target        = r.target;
    t.meta                 = e.meta;
    pack_train             = t;
  endfunction

  always_comb begin
    for (int i = 0; i < VELA_INT_ISSUE_W; i++) begin
      ex_pc_o[i]       = expand_pc(entries_q[ex_ftq_idx_i[i]].start_pc, ex_ftq_off_i[i]);
      ex_pred_tgt_o[i] = expand_pc(entries_q[ex_ftq_idx_i[i]].next_pc,  {VELA_FETCH_OFF_W{1'b0}});
    end
    for (int i = 0; i < VELA_COMMIT_W; i++) begin
      rob_pc_o[i]      = expand_pc(entries_q[rob_ftq_idx_i[i]].start_pc, rob_ftq_off_i[i]);
    end
    mem_pc_o  = expand_pc(entries_q[mem_ftq_idx_i].start_pc,  mem_ftq_off_i);
    mem1_pc_o = expand_pc(entries_q[mem1_ftq_idx_i].start_pc, mem1_ftq_off_i);
  end

  // Purely combinational FTQ lookahead peek for I$ FDIP (1-2 entries ahead of fetch_q)
  always_comb begin
    logic [VELA_FTQ_W-1:0]               p0, p1, p2;
    logic [VELA_PC_HW_W-VELA_LINE_OFF_W:0] l0, l1, l2;

    p0 = fetch_q[VELA_FTQ_W-1:0];
    p1 = fetch_q[VELA_FTQ_W-1:0] + {{(VELA_FTQ_W-1){1'b0}}, 1'b1};
    p2 = fetch_q[VELA_FTQ_W-1:0] + {{(VELA_FTQ_W-2){1'b0}}, 2'd2};

    l0 = entries_q[p0].start_pc[VELA_PC_HW_W-1 : VELA_LINE_OFF_W-1];
    l1 = entries_q[p1].start_pc[VELA_PC_HW_W-1 : VELA_LINE_OFF_W-1];
    l2 = entries_q[p2].start_pc[VELA_PC_HW_W-1 : VELA_LINE_OFF_W-1];

    pref_valid_o = 1'b0;
    pref_vaddr_o = {VELA_XLEN{1'b0}};
    if (!flush_i && !br_mispred_c && !ovrd_active_c) begin
      if ((avail_cnt >= {{(VELA_FTQ_W-1){1'b0}}, 2'd2}) && (l1 != l0)) begin
        pref_valid_o = 1'b1;
        pref_vaddr_o = expand_pc(entries_q[p1].start_pc, {VELA_FETCH_OFF_W{1'b0}});
      end else if ((avail_cnt >= {{(VELA_FTQ_W-1){1'b0}}, 2'd3}) && (l2 != l0)) begin
        pref_valid_o = 1'b1;
        pref_vaddr_o = expand_pc(entries_q[p2].start_pc, {VELA_FETCH_OFF_W{1'b0}});
      end
    end
  end

  // BPU Training Output: Commit-Time FIFO when CFG_COMMIT_TRAIN=1, Execute-Time when 0
  always_comb begin
    bpu_train_o = '0;
    if (CFG_COMMIT_TRAIN) begin
      if (tfifo_cnt_q != 5'd0) begin
        bpu_train_o = tfifo_q[tfifo_head_q];
      end
    end else begin
      if (br_redir_i.valid) begin
        bpu_train_o.valid                = 1'b1;
        bpu_train_o.start_pc             = entries_q[br_redir_i.ftq_idx].start_pc;
        bpu_train_o.slot_valid[0]        = 1'b1;
        bpu_train_o.slot_offset[0]       = br_redir_i.ftq_offset;
        bpu_train_o.slot_is_rvc[0]       = br_redir_i.is_rvc;
        bpu_train_o.slot_cfi_type[0]     = br_redir_i.cfi_type;
        bpu_train_o.slot_actual_taken[0] = br_redir_i.actual_taken;
        bpu_train_o.slot_mispred[0]      = br_redir_i.mispred;
        bpu_train_o.actual_target        = br_redir_i.target_pc[VELA_VADDR_W-1:1];
        bpu_train_o.meta                 = entries_q[br_redir_i.ftq_idx].meta;
      end
    end
  end

  // Collect up to 8 committed branches from up to 4 retiring FTQ blocks this cycle
  logic [3:0] push_cnt_c;
  bpu_train_t push_pkts_c [0:7];

  always_comb begin
    logic [3:0] w;
    w = 4'd0;
    for (int k = 0; k < 8; k++) push_pkts_c[k] = '0;

    if (CFG_COMMIT_TRAIN && !flush_i && (commit_ftq_pop_cnt_i != 3'd0)) begin
      for (int i = 0; i < VELA_COMMIT_W; i++) begin
        if (i[2:0] < commit_ftq_pop_cnt_i) begin
          logic [VELA_FTQ_W-1:0] ridx;
          ftq_entry_t          re;
          ridx = head_q[VELA_FTQ_W-1:0] + i[VELA_FTQ_W-1:0];
          re   = entries_q[ridx];
          if (re.br0.seen) begin
            push_pkts_c[w[2:0]] = pack_train(re, re.br0);
            w = w + 4'd1;
          end
          if (re.br1.seen) begin
            push_pkts_c[w[2:0]] = pack_train(re, re.br1);
            w = w + 4'd1;
          end
        end
      end
    end
    push_cnt_c = w;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      head_q       <= {(VELA_FTQ_W+1){1'b0}};
      fetch_q      <= {(VELA_FTQ_W+1){1'b0}};
      tail_q       <= {(VELA_FTQ_W+1){1'b0}};
      tfifo_head_q <= {TFIFO_W{1'b0}};
      tfifo_tail_q <= {TFIFO_W{1'b0}};
      tfifo_cnt_q  <= {(TFIFO_W+1){1'b0}};
    end else if (flush_i) begin
      head_q       <= {(VELA_FTQ_W+1){1'b0}};
      fetch_q      <= {(VELA_FTQ_W+1){1'b0}};
      tail_q       <= {(VELA_FTQ_W+1){1'b0}};
      tfifo_head_q <= {TFIFO_W{1'b0}};
      tfifo_tail_q <= {TFIFO_W{1'b0}};
      tfifo_cnt_q  <= {(TFIFO_W+1){1'b0}};
    end else begin
      logic [VELA_FTQ_W:0] next_head;
      logic              tf_pop;
      logic [4:0]        tf_free;
      logic [3:0]        tf_push;

      next_head = head_q + {{(VELA_FTQ_W-2){1'b0}}, commit_ftq_pop_cnt_i};
      head_q   <= next_head;

      // Commit-time Train FIFO pointer maintenance (drains 1/cyc, pushes up to 8/cyc)
      if (CFG_COMMIT_TRAIN) begin
        tf_pop  = (tfifo_cnt_q != 5'd0);
        tf_free = 5'd16 - tfifo_cnt_q + {4'd0, tf_pop};
        tf_push = ({1'b0, push_cnt_c} <= tf_free) ? push_cnt_c : tf_free[3:0];
        if (tf_pop) begin
          tfifo_head_q <= tfifo_head_q + 4'd1;
        end
        tfifo_tail_q <= tfifo_tail_q + tf_push;
        tfifo_cnt_q  <= tfifo_cnt_q + {1'b0, tf_push} - {4'd0, tf_pop};
      end

      if (br_mispred_c) begin
        // Rewind tail and fetch to entry immediately AFTER the mispredicting branch's FTQ block
        // Use head_q (pre-commit) so same-cycle commit+mispred of head block never flips wrap bit!
        logic [VELA_FTQ_W:0] br_ptr;
        logic [VELA_FTQ_W:0] br_next;
        if (br_redir_i.ftq_idx >= head_q[VELA_FTQ_W-1:0]) begin
          br_ptr = {head_q[VELA_FTQ_W], br_redir_i.ftq_idx};
        end else begin
          br_ptr = {~head_q[VELA_FTQ_W], br_redir_i.ftq_idx};
        end
        br_next  = br_ptr + {{VELA_FTQ_W{1'b0}}, 1'b1};
        tail_q  <= br_next;
        fetch_q <= br_next;
      end else if (ovrd_active_c) begin
        // S2/S3 in-place override: rewind tail to ovrd.ftq_idx + 1 (keep fetch_q untouched or advance if behind)
        logic [VELA_FTQ_W:0] ov_ptr;
        logic [VELA_FTQ_W:0] ov_next;
        if (bpu_ovrd_i.ftq_idx >= head_q[VELA_FTQ_W-1:0]) begin
          ov_ptr = {head_q[VELA_FTQ_W], bpu_ovrd_i.ftq_idx};
        end else begin
          ov_ptr = {~head_q[VELA_FTQ_W], bpu_ovrd_i.ftq_idx};
        end
        ov_next = ov_ptr + {{VELA_FTQ_W{1'b0}}, 1'b1};
        tail_q <= ov_next;
        if (ifu_req_valid_o && ifu_req_pop_i) begin
          fetch_q <= fetch_q + {{VELA_FTQ_W{1'b0}}, 1'b1};
        end
      end else begin
        if (bpu_pred_i.valid && ftq_ready_o) begin
          tail_q <= tail_q + {{VELA_FTQ_W{1'b0}}, 1'b1};
        end
        if (ifu_req_valid_o && ifu_req_pop_i) begin
          fetch_q <= fetch_q + {{VELA_FTQ_W{1'b0}}, 1'b1};
        end
      end
    end
  end

  always_ff @(posedge clk_i) begin
    // 1. S1 New Entry Enqueue
    if (!flush_i && !br_mispred_c && !ovrd_active_c && bpu_pred_i.valid && ftq_ready_o) begin
      ftq_entry_t e;
      e              = '0;
      e.start_pc     = bpu_pred_i.start_pc;
      e.next_pc      = bpu_pred_i.next_pc;
      e.cfi_valid    = bpu_pred_i.slots[0].valid;
      e.cfi_offset   = bpu_pred_i.slots[0].offset;
      e.cfi_is_rvc   = bpu_pred_i.slots[0].is_rvc;
      e.pred_taken   = bpu_pred_i.taken_any;
      e.cfi_low_conf = bpu_pred_i.low_conf;
      e.ras_top_val  = bpu_pred_i.ras_top_val;
      e.meta         = bpu_pred_i.meta;
      entries_q[tail_q[VELA_FTQ_W-1:0]] <= e;
    end

    // 2. S2/S3 In-Place Prediction Override Patch
    if (ovrd_active_c) begin
      entries_q[bpu_ovrd_i.ftq_idx].next_pc      <= bpu_ovrd_i.pred.next_pc;
      entries_q[bpu_ovrd_i.ftq_idx].cfi_valid    <= bpu_ovrd_i.pred.slots[0].valid;
      entries_q[bpu_ovrd_i.ftq_idx].cfi_offset   <= bpu_ovrd_i.pred.slots[0].offset;
      entries_q[bpu_ovrd_i.ftq_idx].cfi_is_rvc   <= bpu_ovrd_i.pred.slots[0].is_rvc;
      entries_q[bpu_ovrd_i.ftq_idx].pred_taken   <= bpu_ovrd_i.pred.taken_any;
      entries_q[bpu_ovrd_i.ftq_idx].cfi_low_conf <= bpu_ovrd_i.pred.low_conf;
      entries_q[bpu_ovrd_i.ftq_idx].ras_top_val  <= bpu_ovrd_i.pred.ras_top_val;
      entries_q[bpu_ovrd_i.ftq_idx].meta         <= bpu_ovrd_i.pred.meta;
    end

    // 3. S3 Final Metadata & Confidence Completion (orthogonal to S2 override on different ftq_idx!)
    if (!flush_i && !br_mispred_c && s3_meta_i.valid &&
        !(ovrd_active_c && bpu_ovrd_i.is_s3 && (bpu_ovrd_i.ftq_idx == s3_meta_i.ftq_idx))) begin
      entries_q[s3_meta_i.ftq_idx].cfi_low_conf <= s3_meta_i.low_conf;
      entries_q[s3_meta_i.ftq_idx].meta         <= s3_meta_i.meta;
    end

    // 4. Dual-Branch Resolution Recording (handles BRU0 + optional BRU1 even on same FTQ block!)
    if (br_redir_i.valid && br_redir2_i.valid && (br_redir_i.ftq_idx == br_redir2_i.ftq_idx)) begin
      ftq_entry_t e_both;
      e_both = record_branch(entries_q[br_redir_i.ftq_idx], br_redir2_i);
      e_both = record_branch(e_both, br_redir_i);
      entries_q[br_redir_i.ftq_idx] <= e_both;
    end else begin
      if (br_redir_i.valid) begin
        entries_q[br_redir_i.ftq_idx] <= record_branch(entries_q[br_redir_i.ftq_idx], br_redir_i);
      end
      if (br_redir2_i.valid) begin
        entries_q[br_redir2_i.ftq_idx] <= record_branch(entries_q[br_redir2_i.ftq_idx], br_redir2_i);
      end
    end

    // 5. Commit-Time Train FIFO Payload Push
    if (CFG_COMMIT_TRAIN && !flush_i && (push_cnt_c != 4'd0)) begin
      logic              tf_pop_w;
      logic [4:0]        tf_free_w;
      logic [3:0]        tf_push_w;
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

  wire unused_ftq_ok = (^br_redir_i) ^ (^br_redir2_i) ^ (^bpu_pred_i) ^ (^bpu_ovrd_i) ^ (^s3_meta_i);
endmodule

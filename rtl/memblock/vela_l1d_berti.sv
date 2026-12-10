// SPDX-License-Identifier: MIT
// Vela-RV64 Berti-Style Timely Local-Delta L1D Hardware Prefetcher (M15 Berti v7)
// Inspired by Navarro-Torres et al. (MICRO'22), micro-pipelined for compact 1.2+ freq TT:
//   - S0  (Input Latch):  Registered training request (+ 1-bit VA color for 64KB True VIPT!)
//   - S1a (Table Read):   32-entry PC-indexed Local-Delta Table read (with S1c bypass) -> s1_e_q.
//   - S1b (Delta Update): Pure delta/confidence update -> latches one-hot s2_wr_oh_q & s2_wr_data_q.
//   - S1c (Direct Write): Zero-comb registered write + v6/v7 closed-loop accuracy & high-conf deg-4.
//   - S2  (Emit/Dedup):   1 lookahead candidate/cycle, 32-RPF + 16-PQ dedup, exact VA-color tag.
//   - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation).

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_l1d_berti #(
  parameter int LINE_BYTES   = VELA_LINE_BYTES,
  parameter bit CFG_BERTI_V6 = 1'b1,
  parameter bit CFG_BERTI_V7 = 1'b1
) (
  input  logic                  clk_i,
  input  logic                  rst_ni,
  input  logic                  flush_i,          // Pipeline flush (gates training only)
  input  logic                  fence_flush_i,    // FENCE.I / SFENCE.VMA (clears PQ, RPF & gen)

  // Training input: verified cacheable RAM demand access (Load0/Load1 fair RR / Store0 at S0)
  input  logic                  train_valid_i,
  input  logic [VELA_XLEN-1:0]    train_pc_i,
  input  logic [VELA_PADDR_W-1:0] train_paddr_i,
  input  logic                  train_va_color_i, // VA[12] for 64KB True VIPT same-page color match!

  // Berti v6/v7: Closed-loop L1D accuracy & hot-set squelch feedback (4 x 1-bit)
  input  logic                  dem_miss_i,       // Demand L1D miss allocated MSHR (re-arms squelch)
  input  logic                  pref_useful_i,    // Demand hit or first coalesce on prefetched line
  input  logic                  pref_doa_i,       // Prefetched line evicted untouched (DOA)
  input  logic                  pref_red_i,       // Prefetch hit line already resident in L1D

  // Prefetch issue interface -> L1 D$ Port 0 (lowest priority, MSHR headroom gated)
  input  logic                  mshr_pref_ok_i,
  output logic                  pref_valid_o,
  output logic [VELA_PADDR_W-1:0] pref_paddr_o,
  output logic                  pref_va_color_o,
  input  logic                  pref_ready_i
);
  localparam int LINE_OFF_W  = $clog2(LINE_BYTES);           // 6
  localparam int LINE_ADDR_W = VELA_PADDR_W - LINE_OFF_W;      // 34
  localparam int PG_ADDR_W   = VELA_PADDR_W - 12;              // 28
  localparam int TBL_ENTRIES = CFG_BERTI_V7 ? 32 : 16;
  localparam int TBL_IDX_W   = CFG_BERTI_V7 ? 5  : 4;
  localparam int PC_TAG_W    = 8;
  localparam int PQ_DEPTH    = CFG_BERTI_V7 ? 16 : 8;
  localparam int PQ_PTR_W    = CFG_BERTI_V7 ? 4  : 3;
  localparam int RPF_DEPTH   = CFG_BERTI_V7 ? 32 : 16;
  localparam int RPF_PTR_W   = CFG_BERTI_V7 ? 5  : 4;

  typedef struct packed {
    logic [PC_TAG_W-1:0]  pc_tag;
    logic [PG_ADDR_W-1:0] last_pg;
    logic [1:0]           hist_cnt;
    logic [5:0]           hist0;
    logic [5:0]           hist1;
    logic [5:0]           hist2;
    logic signed [6:0]    d0;
    logic signed [6:0]    d1;
    logic signed [6:0]    d2;
    logic [2:0]           c0;
    logic [2:0]           c1;
    logic [2:0]           c2;
  } berti_entry_t;

  // S0: Registered training request
  logic                 tr_v_q;
  logic [TBL_IDX_W-1:0] tr_idx_q;
  logic [PC_TAG_W-1:0]  tr_tag_q;
  logic [PG_ADDR_W-1:0] tr_pg_q;
  logic [5:0]           tr_lo_q;
  logic                 tr_vc_q;

  // S1a -> S1b: Latched table entry + metadata
  logic                 s1_v_q;
  logic [TBL_IDX_W-1:0] s1_idx_q;
  logic [PC_TAG_W-1:0]  s1_tag_q;
  logic [PG_ADDR_W-1:0] s1_pg_q;
  logic [5:0]           s1_lo_q;
  logic                 s1_vc_q;
  logic                 s1_ev_q;
  berti_entry_t         s1_e_q;

  // Berti v6/v7: 5-bit accuracy counter (0..31), 5-bit probe divider & 8-bit hot-L1 squelch window
  logic [4:0]           pf_acc_q;
  logic [4:0]           pf_probe_cnt_q;
  logic [7:0]           pf_active_win_q;

  // S1b -> S1c: Registered one-hot table writeback + deferred best-delta trigger
  logic                   s2_wr_v_q;
  logic [TBL_IDX_W-1:0]   s2_wr_idx_q;
  logic [TBL_ENTRIES-1:0] s2_wr_oh_q;
  berti_entry_t           s2_wr_data_q;
  logic                   s2_gen_cand_q;
  logic                   s2_gen_pgcross_q;
  logic [PG_ADDR_W-1:0]   s2_gen_pg_q;
  logic [5:0]             s2_gen_lo_q;
  logic                   s2_gen_vc_q;

  // S1b -> S2: 1-entry pending lookahead generator (emits 1 candidate/cycle, up to degree 4)
  logic [2:0]           gen_rem_q;
  logic [PG_ADDR_W-1:0] gen_pg_q;
  logic [5:0]           gen_lo_q;
  logic                 gen_vc_q;
  logic signed [6:0]    gen_d_q;

  // Resettable valid bits & queue pointers
  logic [TBL_ENTRIES-1:0] tbl_valid_q;
  logic [PQ_PTR_W-1:0]    pq_head_q;
  logic [PQ_PTR_W-1:0]    pq_tail_q;
  logic [PQ_PTR_W:0]      pq_cnt_q;
  logic [PQ_DEPTH-1:0]    pq_valid_q;
  logic [PQ_DEPTH-1:0]    pq_vc_q;
  logic [RPF_DEPTH-1:0]   rpf_valid_q;
  logic [RPF_PTR_W-1:0]   rpf_ptr_q;

  // Unreset compact data arrays (zero async reset -> lean compact DFFs)
  berti_entry_t           tbl_q      [0:TBL_ENTRIES-1];
  logic [LINE_ADDR_W-1:0] pq_line_q  [0:PQ_DEPTH-1];
  logic [LINE_ADDR_W-1:0] rpf_line_q [0:RPF_DEPTH-1];

  function automatic logic is_line_ram(input logic [LINE_ADDR_W-1:0] line_a);
    logic [VELA_PADDR_W-1:0] pa;
    pa          = {line_a, {LINE_OFF_W{1'b0}}};
    is_line_ram = (pa >= SOC_RAM_BASE) && (pa <= SOC_RAM_END);
  endfunction

  function automatic logic [2:0] sat3_inc(input logic [2:0] v);
    sat3_inc = (v == 3'd7) ? 3'd7 : (v + 3'd1);
  endfunction

  function automatic logic [2:0] sat3_dec(input logic [2:0] v);
    sat3_dec = (v == 3'd0) ? 3'd0 : (v - 3'd1);
  endfunction

  // S0 input filter
  logic s0_fire_c;
  assign s0_fire_c = train_valid_i && !flush_i && !fence_flush_i &&
                     is_line_ram(train_paddr_i[VELA_PADDR_W-1:LINE_OFF_W]);

  // Output PQ interface
  logic              pq_pop_c;
  logic [PQ_PTR_W:0] pq_free_c;
  assign pref_valid_o    = (pq_cnt_q != {(PQ_PTR_W+1){1'b0}}) && mshr_pref_ok_i && !fence_flush_i;
  assign pref_paddr_o    = {pq_line_q[pq_head_q], {LINE_OFF_W{1'b0}}};
  assign pref_va_color_o = CFG_BERTI_V7 ? pq_vc_q[pq_head_q] : pref_paddr_o[12];
  assign pq_pop_c        = pref_valid_o && pref_ready_i;
  assign pq_free_c       = PQ_DEPTH[PQ_PTR_W:0] - pq_cnt_q + {{PQ_PTR_W{1'b0}}, pq_pop_c};

  // ---------------------------------------------------------------------------
  // Stage 1a: Table Read (with S1c bypass, zero delta ALU!)
  // ---------------------------------------------------------------------------
  logic         s1a_byp_c;
  logic         s1a_ev_c;
  berti_entry_t s1a_e_c;

  assign s1a_byp_c = s2_wr_v_q && (s2_wr_idx_q == tr_idx_q);
  assign s1a_ev_c  = s1a_byp_c ? 1'b1         : tbl_valid_q[tr_idx_q];
  assign s1a_e_c   = s1a_byp_c ? s2_wr_data_q : tbl_q[tr_idx_q];

  // ---------------------------------------------------------------------------
  // Stage 1b: Local-Delta Update & Confidence Scoring
  // ---------------------------------------------------------------------------
  logic         s1b_wr_en_c;
  berti_entry_t s1b_wr_data_c;
  logic         s1b_gen_cand_c;
  logic         s1b_gen_pgcross_c;

  always_comb begin
    berti_entry_t      cur_e;
    berti_entry_t      nxt_e;
    logic              e_hit;
    logic              same_pg;
    logic              new_line;
    logic signed [6:0] d_imm;
    logic signed [6:0] d_2step;

    cur_e             = s1_e_q;
    nxt_e             = cur_e;
    s1b_wr_en_c       = 1'b0;
    s1b_wr_data_c     = cur_e;
    s1b_gen_cand_c    = 1'b0;
    s1b_gen_pgcross_c = 1'b0;

    e_hit    = s1_ev_q && (cur_e.pc_tag == s1_tag_q);
    same_pg  = e_hit && (cur_e.last_pg == s1_pg_q);
    new_line = same_pg && (cur_e.hist0 != s1_lo_q);

    if (s1_v_q && !fence_flush_i && !(s2_wr_v_q && (s2_wr_idx_q == s1_idx_q))) begin
      if (!e_hit) begin
        nxt_e          = '0;
        nxt_e.pc_tag   = s1_tag_q;
        nxt_e.last_pg  = s1_pg_q;
        nxt_e.hist_cnt = 2'd1;
        nxt_e.hist0    = s1_lo_q;
        s1b_wr_en_c    = 1'b1;
        s1b_wr_data_c  = nxt_e;
      end else if (!same_pg) begin
        logic near_pg_edge;
        near_pg_edge      = (s1_lo_q <= 6'd3) || (s1_lo_q >= 6'd60);
        nxt_e.last_pg     = s1_pg_q;
        nxt_e.hist_cnt    = 2'd1;
        nxt_e.hist0       = s1_lo_q;
        s1b_wr_en_c       = 1'b1;
        s1b_wr_data_c     = nxt_e;
        // Gate page-cross generation by page-edge entry (blocks random ptr-chase page jumps!)
        s1b_gen_cand_c    = CFG_BERTI_V6 ? near_pg_edge : 1'b1;
        s1b_gen_pgcross_c = CFG_BERTI_V6 ? near_pg_edge : 1'b1;
      end else if (new_line) begin
        d_imm   = $signed({1'b0, s1_lo_q}) - $signed({1'b0, cur_e.hist0});
        d_2step = $signed({1'b0, s1_lo_q}) - $signed({1'b0, cur_e.hist1});

        if ((cur_e.c0 != 3'd0) && (cur_e.d0 == d_imm)) begin
          nxt_e.c0 = sat3_inc(cur_e.c0);
        end else if ((cur_e.c1 != 3'd0) && (cur_e.d1 == d_imm)) begin
          nxt_e.c1 = sat3_inc(cur_e.c1);
        end else if ((cur_e.c2 != 3'd0) && (cur_e.d2 == d_imm)) begin
          nxt_e.c2 = sat3_inc(cur_e.c2);
        end else if (cur_e.c0 == 3'd0) begin
          nxt_e.d0 = d_imm;
          nxt_e.c0 = 3'd2;
        end else if (cur_e.c1 == 3'd0) begin
          nxt_e.d1 = d_imm;
          nxt_e.c1 = 3'd2;
        end else if (cur_e.c2 == 3'd0) begin
          nxt_e.d2 = d_imm;
          nxt_e.c2 = 3'd2;
        end else begin
          nxt_e.c0 = sat3_dec(cur_e.c0);
          nxt_e.c1 = sat3_dec(cur_e.c1);
          nxt_e.c2 = sat3_dec(cur_e.c2);
          if ((cur_e.c0 <= cur_e.c1) && (cur_e.c0 <= cur_e.c2) && (cur_e.c0 <= 3'd1)) begin
            nxt_e.d0 = d_imm;
            nxt_e.c0 = 3'd2;
          end else if ((cur_e.c1 <= cur_e.c2) && (cur_e.c1 <= 3'd1)) begin
            nxt_e.d1 = d_imm;
            nxt_e.c1 = 3'd2;
          end else if (cur_e.c2 <= 3'd1) begin
            nxt_e.d2 = d_imm;
            nxt_e.c2 = 3'd2;
          end
        end

        if ((cur_e.hist_cnt >= 2'd2) && (d_2step != 7'sd0) && (d_2step != d_imm)) begin
          if ((nxt_e.c0 != 3'd0) && (nxt_e.d0 == d_2step))      nxt_e.c0 = sat3_inc(nxt_e.c0);
          else if ((nxt_e.c1 != 3'd0) && (nxt_e.d1 == d_2step)) nxt_e.c1 = sat3_inc(nxt_e.c1);
          else if ((nxt_e.c2 != 3'd0) && (nxt_e.d2 == d_2step)) nxt_e.c2 = sat3_inc(nxt_e.c2);
        end

        nxt_e.hist2    = cur_e.hist1;
        nxt_e.hist1    = cur_e.hist0;
        nxt_e.hist0    = s1_lo_q;
        nxt_e.hist_cnt = (cur_e.hist_cnt == 2'd3) ? 2'd3 : (cur_e.hist_cnt + 2'd1);
        s1b_wr_en_c    = 1'b1;
        s1b_wr_data_c  = nxt_e;
        s1b_gen_cand_c = 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Stage 1c: Best-Delta Picker + Berti v6/v7 Closed-Loop Accuracy & High-Conf Deg-4
  // ---------------------------------------------------------------------------
  logic              s1c_do_gen_c;
  logic [2:0]        s1c_gen_deg_c;
  logic signed [6:0] s1c_best_d_c;

  always_comb begin
    logic [2:0] best_c;
    logic       raw_do_gen;
    logic [2:0] raw_deg;
    logic       hot_l1_squelch;

    raw_do_gen     = 1'b0;
    raw_deg        = 3'd0;
    hot_l1_squelch = (pf_active_win_q == 8'd0);
    s1c_best_d_c   = s2_wr_data_q.d0;
    best_c         = s2_wr_data_q.c0;
    if (s2_wr_data_q.c1 > best_c) begin s1c_best_d_c = s2_wr_data_q.d1; best_c = s2_wr_data_q.c1; end
    if (s2_wr_data_q.c2 > best_c) begin s1c_best_d_c = s2_wr_data_q.d2; best_c = s2_wr_data_q.c2; end

    if (s2_gen_cand_q && !fence_flush_i && (s1c_best_d_c != 7'sd0)) begin
      if (s2_gen_pgcross_q) begin
        if (best_c >= 3'd5) begin
          raw_do_gen = 1'b1;
          raw_deg    = (CFG_BERTI_V7 && (best_c == 3'd7) && (pf_acc_q >= 5'd22)) ? 3'd3 : 3'd2;
        end
      end else if (best_c >= 3'd3) begin
        raw_do_gen = 1'b1;
        if (CFG_BERTI_V7 && (best_c == 3'd7) && (pf_acc_q >= 5'd22)) raw_deg = 3'd4;
        else if (best_c >= 3'd6)                                     raw_deg = 3'd3;
        else if (best_c >= 3'd4)                                     raw_deg = 3'd2;
        else                                                         raw_deg = 3'd1;
      end
    end

    if (CFG_BERTI_V6) begin
      if (hot_l1_squelch) begin
        s1c_do_gen_c  = 1'b0;
        s1c_gen_deg_c = 3'd0;
      end else if (pf_acc_q >= 5'd14) begin
        s1c_do_gen_c  = raw_do_gen;
        s1c_gen_deg_c = raw_deg;
      end else if (pf_acc_q >= 5'd8) begin
        s1c_do_gen_c  = raw_do_gen && !s2_gen_pgcross_q;
        s1c_gen_deg_c = (raw_do_gen && !s2_gen_pgcross_q) ? 3'd1 : 3'd0;
      end else begin
        s1c_do_gen_c  = raw_do_gen && !s2_gen_pgcross_q && (pf_probe_cnt_q == 5'd31);
        s1c_gen_deg_c = s1c_do_gen_c ? 3'd1 : 3'd0;
      end
    end else begin
      s1c_do_gen_c  = raw_do_gen;
      s1c_gen_deg_c = raw_deg;
    end
  end

  // ---------------------------------------------------------------------------
  // Stage 2: 1-Candidate/Cycle In-Place Deduplication & Single-Slot PQ/RPF Enqueue
  // ---------------------------------------------------------------------------
  logic                   s2_active_c;
  logic                   s2_in_bounds_c;
  logic [5:0]             s2_nxt_lo_c;
  logic [LINE_ADDR_W-1:0] s2_cand_line_c;
  logic                   s2_dup_hit_c;
  logic                   s2_enq_fire_c;
  logic                   s2_step_done_c;

  always_comb begin
    logic signed [7:0] nxt_lo_s;
    s2_active_c    = (gen_rem_q != 3'd0) && !fence_flush_i;
    nxt_lo_s       = $signed({2'b00, gen_lo_q}) + {{1{gen_d_q[6]}}, gen_d_q};
    s2_nxt_lo_c    = nxt_lo_s[5:0];
    s2_cand_line_c = {gen_pg_q, nxt_lo_s[5:0]};
    s2_in_bounds_c = (nxt_lo_s >= 8'sd0) && (nxt_lo_s < 8'sd64) && is_line_ram(s2_cand_line_c);

    s2_dup_hit_c = 1'b0;
    for (int r = 0; r < RPF_DEPTH; r++) begin
      if (rpf_valid_q[r] && (rpf_line_q[r] == s2_cand_line_c)) begin
        s2_dup_hit_c = 1'b1;
      end
    end
    for (int q = 0; q < PQ_DEPTH; q++) begin
      if (pq_valid_q[q] && (pq_line_q[q] == s2_cand_line_c)) begin
        s2_dup_hit_c = 1'b1;
      end
    end

    s2_enq_fire_c  = s2_active_c && s2_in_bounds_c && !s2_dup_hit_c &&
                     (pq_free_c != {(PQ_PTR_W+1){1'b0}});
    s2_step_done_c = s2_active_c && (!s2_in_bounds_c || s2_dup_hit_c || s2_enq_fire_c);
  end

  // Resettable control registers
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      tr_v_q           <= 1'b0;
      s1_v_q           <= 1'b0;
      pf_acc_q         <= 5'd20;
      pf_probe_cnt_q   <= 5'd0;
      pf_active_win_q  <= 8'd255;
      s2_wr_v_q        <= 1'b0;
      s2_wr_oh_q       <= {TBL_ENTRIES{1'b0}};
      s2_gen_cand_q    <= 1'b0;
      s2_gen_pgcross_q <= 1'b0;
      gen_rem_q        <= 3'd0;
      tbl_valid_q      <= {TBL_ENTRIES{1'b0}};
      pq_head_q        <= {PQ_PTR_W{1'b0}};
      pq_tail_q        <= {PQ_PTR_W{1'b0}};
      pq_cnt_q         <= {(PQ_PTR_W+1){1'b0}};
      pq_valid_q       <= {PQ_DEPTH{1'b0}};
      pq_vc_q          <= {PQ_DEPTH{1'b0}};
      rpf_valid_q      <= {RPF_DEPTH{1'b0}};
      rpf_ptr_q        <= {RPF_PTR_W{1'b0}};
    end else if (fence_flush_i) begin
      tr_v_q           <= 1'b0;
      s1_v_q           <= 1'b0;
      pf_acc_q         <= 5'd20;
      pf_probe_cnt_q   <= 5'd0;
      pf_active_win_q  <= 8'd255;
      s2_wr_v_q        <= 1'b0;
      s2_wr_oh_q       <= {TBL_ENTRIES{1'b0}};
      s2_gen_cand_q    <= 1'b0;
      s2_gen_pgcross_q <= 1'b0;
      gen_rem_q        <= 3'd0;
      pq_head_q        <= {PQ_PTR_W{1'b0}};
      pq_tail_q        <= {PQ_PTR_W{1'b0}};
      pq_cnt_q         <= {(PQ_PTR_W+1){1'b0}};
      pq_valid_q       <= {PQ_DEPTH{1'b0}};
      pq_vc_q          <= {PQ_DEPTH{1'b0}};
      rpf_valid_q      <= {RPF_DEPTH{1'b0}};
      rpf_ptr_q        <= {RPF_PTR_W{1'b0}};
    end else begin
      tr_v_q     <= s0_fire_c;
      s1_v_q     <= tr_v_q;

      if (CFG_BERTI_V6) begin
        if (pref_useful_i && !pref_doa_i) begin
          pf_acc_q <= (pf_acc_q >= 5'd28) ? 5'd31 : (pf_acc_q + 5'd3);
        end else if (pref_doa_i && !pref_useful_i) begin
          pf_acc_q <= (pf_acc_q == 5'd0)  ? 5'd0  : (pf_acc_q - 5'd1);
        end else if (pref_useful_i && pref_doa_i) begin
          pf_acc_q <= (pf_acc_q >= 5'd29) ? 5'd31 : (pf_acc_q + 5'd2);
        end
        if (s2_gen_cand_q && (pf_acc_q < 5'd8)) begin
          pf_probe_cnt_q <= pf_probe_cnt_q + 5'd1;
        end

        if (dem_miss_i || pref_useful_i) begin
          pf_active_win_q <= 8'd255;
        end else if (pref_red_i) begin
          pf_active_win_q <= (pf_active_win_q <= 8'd16) ? 8'd0 : (pf_active_win_q - 8'd16);
        end
      end
      s2_wr_v_q        <= s1b_wr_en_c;
      s2_wr_oh_q       <= s1b_wr_en_c ? ({{(TBL_ENTRIES-1){1'b0}}, 1'b1} << s1_idx_q)
                                      : {TBL_ENTRIES{1'b0}};
      s2_gen_cand_q    <= s1b_gen_cand_c;
      s2_gen_pgcross_q <= s1b_gen_pgcross_c;

      tbl_valid_q <= tbl_valid_q | s2_wr_oh_q;

      if (s1c_do_gen_c) begin
        gen_rem_q <= s1c_gen_deg_c;
      end else if (s2_step_done_c) begin
        gen_rem_q <= s2_in_bounds_c ? (gen_rem_q - 3'd1) : 3'd0;
      end

      if (pq_pop_c) begin
        pq_head_q             <= pq_head_q + {{(PQ_PTR_W-1){1'b0}}, 1'b1};
        pq_valid_q[pq_head_q] <= 1'b0;
      end
      if (s2_enq_fire_c) begin
        pq_tail_q              <= pq_tail_q + {{(PQ_PTR_W-1){1'b0}}, 1'b1};
        pq_valid_q[pq_tail_q]  <= 1'b1;
        pq_vc_q[pq_tail_q]     <= gen_vc_q;
        rpf_ptr_q              <= rpf_ptr_q + {{(RPF_PTR_W-1){1'b0}}, 1'b1};
        rpf_valid_q[rpf_ptr_q] <= 1'b1;
      end
      pq_cnt_q <= pq_cnt_q + {{PQ_PTR_W{1'b0}}, s2_enq_fire_c} - {{PQ_PTR_W{1'b0}}, pq_pop_c};
    end
  end

  // Unreset payload registers & compact 32-entry table (lean compact DFFs)
  always_ff @(posedge clk_i) begin
    if (s0_fire_c) begin
      if (CFG_BERTI_V7) begin
        tr_idx_q <= train_pc_i[5:1] ^ train_pc_i[10:6];
        tr_tag_q <= train_pc_i[13:6];
      end else begin
        tr_idx_q <= train_pc_i[TBL_IDX_W:1] ^ train_pc_i[TBL_IDX_W+4:5];
        tr_tag_q <= train_pc_i[12:5];
      end
      tr_pg_q  <= train_paddr_i[VELA_PADDR_W-1:12];
      tr_lo_q  <= train_paddr_i[11:6];
      tr_vc_q  <= train_va_color_i;
    end

    if (tr_v_q) begin
      s1_idx_q <= tr_idx_q;
      s1_tag_q <= tr_tag_q;
      s1_pg_q  <= tr_pg_q;
      s1_lo_q  <= tr_lo_q;
      s1_vc_q  <= tr_vc_q;
      s1_ev_q  <= s1a_ev_c;
      s1_e_q   <= s1a_e_c;
    end

    if (s1b_wr_en_c) begin
      s2_wr_idx_q  <= s1_idx_q;
      s2_wr_data_q <= s1b_wr_data_c;
    end
    if (s1b_gen_cand_c) begin
      s2_gen_pg_q <= s1_pg_q;
      s2_gen_lo_q <= s1_lo_q;
      s2_gen_vc_q <= s1_vc_q;
    end

    for (int e = 0; e < TBL_ENTRIES; e++) begin
      if (s2_wr_oh_q[e]) begin
        tbl_q[e] <= s2_wr_data_q;
      end
    end

    if (s1c_do_gen_c) begin
      gen_pg_q <= s2_gen_pg_q;
      gen_lo_q <= s2_gen_lo_q;
      gen_vc_q <= s2_gen_vc_q;
      gen_d_q  <= s1c_best_d_c;
    end else if (s2_step_done_c && s2_in_bounds_c) begin
      gen_lo_q <= s2_nxt_lo_c;
    end

    if (s2_enq_fire_c) begin
      pq_line_q[pq_tail_q]  <= s2_cand_line_c;
      rpf_line_q[rpf_ptr_q] <= s2_cand_line_c;
    end
  end

  wire unused_berti_ok = (^train_pc_i[VELA_XLEN-1:14]) ^ train_pc_i[0] ^ (^train_paddr_i[5:0]) ^
                         dem_miss_i ^ pref_useful_i ^ pref_doa_i ^ pref_red_i ^
                         train_va_color_i ^ (^pf_acc_q) ^ (^pf_probe_cnt_q) ^ (^pf_active_win_q);
endmodule

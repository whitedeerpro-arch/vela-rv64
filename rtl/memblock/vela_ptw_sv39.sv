// SPDX-License-Identifier: MIT
// Vela-RV64 Sv39 & Sv39x4 (H v1.0 Two-Stage) Hardware Page Table Walker (PTW)
// - 1-Stage Sv39 (V=0 or s2_bare): 3-level 9-bit VPN walk (1G / 2M / 4K)
// - 2-Stage Sv39x4 (V=1, H v1.0):
//   * Stage-1 Bare + Stage-2 Sv39x4 (11b-9b-9b 41-bit GPA walk, 16 KiB aligned root)
//   * Stage-1 Sv39 + Stage-2 Sv39x4 (full 2D nested walk: every Stage-1 PTE GPA & final
//     Stage-1 leaf GPA translated through Stage-2 Sv39x4, enforcing RISC-V H v1.0 fault
//     priority, G-stage U=1/A=1/host-MXR rules, exact fault_gpa, and min(s1,s2) pg_size)

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_mem_defs.svh"

module vela_ptw_sv39 #(
  parameter bit CFG_PTW_PWC = 1'b0
) (
  input  logic                  clk_i,
  input  logic                  rst_ni,
  input  logic                  flush_i,

  // SFENCE.VMA / HFENCE.VVMA / HFENCE.GVMA invalidation for Page Walk Cache (PWC)
  input  logic                  sfence_valid_i,
  input  logic [2:0]            sfence_scope_i,
  input  logic                  sfence_v_mode_i,

  // Walk Request (from TLB/STLB miss arbiter)
  input  ptw_req_t              req_i,
  output logic                  req_ready_o,
  output ptw_rsp_t              rsp_o,

  // 64-bit Coherent Memory Read Port (to Bus/D$)
  output logic                  mem_req_valid_o,
  output logic [VELA_PADDR_W-1:0] mem_req_paddr_o,
  input  logic                  mem_req_ready_i,
  input  logic                  mem_rsp_valid_i,
  input  logic [63:0]           mem_rsp_rdata_i,
  input  logic                  mem_rsp_err_i
);
  typedef enum logic [2:0] {
    PTW_IDLE    = 3'd0,
    PTW_S1_STEP = 3'd1, // 2D mode: translate Stage-1 PTE GPA through Stage-2
    PTW_REQ     = 3'd2, // Issue Host PA memory read (Stage-1 PTE or Stage-2 PTE)
    PTW_WAIT    = 3'd3, // Receive PTE and advance S1/S2 FSM
    PTW_DONE    = 3'd4  // 1-cycle response pulse
  } ptw_state_e;

  ptw_state_e            st_q;
  ptw_req_t              req_q;
  ptw_rsp_t              rsp_q;

  // Stage-1 (VS/HS) walker state
  logic [1:0]            s1_lvl_q;       // 2 -> 1 -> 0
  logic [43:0]           s1_table_ppn_q; // Current 44-bit Stage-1 table PPN (HPA or GPA)
  logic                  s1_use_hpa_q;   // 1 = issue S1 PTE read directly at s1_pte_hpa_q
  logic [VELA_PADDR_W-1:0] s1_pte_hpa_q;   // Translated Host PA of current Stage-1 PTE
  logic [7:0]            s1_flags_q;     // Saved Stage-1 leaf flags during final Stage-2 walk
  logic [1:0]            s1_pg_size_q;   // Saved Stage-1 leaf pg_size during final Stage-2 walk

  // Stage-2 (G-stage Sv39x4) sub-walker state
  logic                  s2_active_q;    // 1 = currently walking Stage-2 Sv39x4 table
  logic                  s2_for_leaf_q;  // 0 = translating S1 PTE GPA, 1 = translating final GPA
  logic [1:0]            s2_lvl_q;       // 2 -> 1 -> 0
  logic [43:0]           s2_table_ppn_q; // Current 44-bit Stage-2 table HPA PPN
  logic [VELA_GPA_W-1:0]   s2_gpa_q;       // 41-bit GPA being translated by Stage-2

  // --------------------------------------------------------------------------
  // Dual-Stage Non-Leaf Page Walk Cache (PWC: 16E Stage-1 + 16E Stage-2)
  // Caches ONLY validated non-leaf pointers (L2->L1 and L1->L0) to collapse
  // 3-level Sv39 walks to 1 read and 15-read 2D Sv39x4 walks to 2 reads.
  // --------------------------------------------------------------------------
  localparam int PWC_S1_E = 16;
  localparam int PWC_S2_E = 16;

  typedef struct packed {
    logic        v_mode;
    logic        s2_bare;
    logic        m_mxr;
    logic        is_l1;
    logic [43:0] root_ppn;
    logic [25:0] hgatp_ppn;
    logic [8:0]  vpn2;
    logic [8:0]  vpn1;
    logic [43:0] next_ppn;
  } pwc_s1_t;

  typedef struct packed {
    logic        is_l1;
    logic [25:0] hgatp_ppn;
    logic [10:0] gvpn2;
    logic [8:0]  gvpn1;
    logic [43:0] next_ppn;
  } pwc_s2_t;

  logic [PWC_S1_E-1:0] pwc_s1_v_q;
  pwc_s1_t             pwc_s1_q [0:PWC_S1_E-1];
  logic [3:0]          pwc_s1_rr_q;

  logic [PWC_S2_E-1:0] pwc_s2_v_q;
  pwc_s2_t             pwc_s2_q [0:PWC_S2_E-1];
  logic [3:0]          pwc_s2_rr_q;

  // Combinational PWC lookup results (S1 on PTW_IDLE; S2 shared across IDLE / S1_STEP / WAIT)
  logic        pwc_s1_hit_l1_c, pwc_s1_hit_l2_c;
  logic [43:0] pwc_s1_ppn_l1_c, pwc_s1_ppn_l2_c;
  logic [1:0]  pwc_s1_init_lvl_c;
  logic [43:0] pwc_s1_init_ppn_c;

  logic [43:0] pwc_s2_lkp_hgatp_c;
  logic [VELA_GPA_W-1:0] pwc_s2_lkp_gpa_c;
  logic        pwc_s2_hit_l1_c, pwc_s2_hit_l2_c;
  logic [43:0] pwc_s2_ppn_l1_c, pwc_s2_ppn_l2_c;
  logic [1:0]  pwc_s2_init_lvl_c;
  logic [43:0] pwc_s2_init_ppn_c;

  logic        pwc_s1_ins_v_c;
  logic        pwc_s1_dup_c;
  logic [3:0]  pwc_s1_ins_idx_c;
  logic        pwc_s2_ins_v_c;
  logic        pwc_s2_dup_c;
  logic [3:0]  pwc_s2_ins_idx_c;
  logic [PWC_S1_E-1:0] pwc_s1_clr_c;
  logic [PWC_S2_E-1:0] pwc_s2_clr_c;

  assign req_ready_o = (st_q == PTW_IDLE);
  assign rsp_o       = (st_q == PTW_DONE) ? rsp_q : '0;

  // Stage-1 leaf permission check (checked BEFORE final Stage-2 walk per H v1.0 spec)
  function automatic logic check_s1_perm(
    input logic       is_data,
    input logic       is_store,
    input logic       is_exec_hlvx,
    input logic [1:0] eff_priv,
    input logic       s1_sum,
    input logic       s1_mxr,
    input logic       fl_d,
    input logic       fl_a,
    input logic       fl_u,
    input logic       fl_x,
    input logic       fl_w,
    input logic       fl_r
  );
    logic ok;
    ok = fl_a;
    if (!is_data) begin
      if (!fl_x) ok = 1'b0;
      if ((eff_priv == PRIV_U) && !fl_u) ok = 1'b0;
      if ((eff_priv == PRIV_S) &&  fl_u) ok = 1'b0;
    end else begin
      if (is_exec_hlvx) begin
        if (!fl_x) ok = 1'b0;
      end else if (is_store) begin
        if (!fl_w || !fl_d) ok = 1'b0;
      end else begin
        if (!(fl_r || (s1_mxr && fl_x))) ok = 1'b0;
      end
      if ((eff_priv == PRIV_U) && !fl_u)           ok = 1'b0;
      if ((eff_priv == PRIV_S) &&  fl_u && !s1_sum) ok = 1'b0;
    end
    check_s1_perm = ok;
  endfunction

  // Stage-2 leaf permission check (G-stage always enforces U=1, A=1, host mstatus.MXR only)
  function automatic logic check_s2_perm(
    input logic is_data,
    input logic is_store,
    input logic is_exec_hlvx,
    input logic m_mxr,
    input logic for_leaf, // 0 = S1 PTE implicit read, 1 = final guest access
    input logic fl_d,
    input logic fl_a,
    input logic fl_u,
    input logic fl_x,
    input logic fl_w,
    input logic fl_r
  );
    logic ok;
    ok = fl_a && fl_u; // A=1 and U=1 always required in G-stage
    if (!for_leaf) begin
      if (!(fl_r || (m_mxr && fl_x))) ok = 1'b0;
    end else if (!is_data || is_exec_hlvx) begin
      if (!fl_x) ok = 1'b0;
    end else if (is_store) begin
      if (!fl_w || !fl_d) ok = 1'b0;
    end else begin
      if (!(fl_r || (m_mxr && fl_x))) ok = 1'b0;
    end
    check_s2_perm = ok;
  endfunction

  // Current Stage-1 9-bit VPN index & 56-bit Stage-1 PTE address (HPA in 1D, GPA in 2D)
  logic [8:0]  s1_vpn_idx_c;
  logic [55:0] s1_pte_addr56_c;
  logic        s1_pte_gpa_oob_c;

  always_comb begin
    case (s1_lvl_q)
      2'd2:    s1_vpn_idx_c = req_q.vaddr[38:30];
      2'd1:    s1_vpn_idx_c = req_q.vaddr[29:21];
      default: s1_vpn_idx_c = req_q.vaddr[20:12];
    endcase
    s1_pte_addr56_c  = {s1_table_ppn_q, s1_vpn_idx_c, 3'b000};
    s1_pte_gpa_oob_c = |s1_pte_addr56_c[55:VELA_GPA_W];
  end

  // Current 56-bit Host PA for memory read in PTW_REQ
  logic [55:0] pte_full_pa_c;
  logic        pa_out_of_range_c;

  always_comb begin
    if (s2_active_q) begin
      case (s2_lvl_q)
        // Sv39x4 root table is 16 KiB (2048 x 8B PTEs, 11-bit VPN[2] = gpa[40:30])
        2'd2:    pte_full_pa_c = {s2_table_ppn_q[43:2], s2_gpa_q[40:30], 3'b000};
        2'd1:    pte_full_pa_c = {s2_table_ppn_q, s2_gpa_q[29:21], 3'b000};
        default: pte_full_pa_c = {s2_table_ppn_q, s2_gpa_q[20:12], 3'b000};
      endcase
    end else if (s1_use_hpa_q) begin
      pte_full_pa_c = {{(56 - VELA_PADDR_W){1'b0}}, s1_pte_hpa_q};
    end else begin
      pte_full_pa_c = s1_pte_addr56_c;
    end
    pa_out_of_range_c = |pte_full_pa_c[55:VELA_PADDR_W];
  end

  assign mem_req_valid_o = (st_q == PTW_REQ) && !pa_out_of_range_c && !flush_i;
  assign mem_req_paddr_o = pte_full_pa_c[VELA_PADDR_W-1:0];

  // Decode returned 64-bit PTE (shared for Stage-1 and Stage-2)
  logic        pte_v, pte_r, pte_w, pte_x, pte_u, pte_g, pte_a, pte_d;
  logic [7:0]  pte_flags_c;
  logic [43:0] pte_ppn_c;
  logic        pte_reserved_nz_c;
  logic        pte_is_leaf_c;
  logic [1:0]  cur_lvl_c;
  logic        pte_malformed_c;
  logic        pte_sp_misaligned_c;
  logic [43:0] s1_leaf_ppn_c;
  logic [43:0] s2_leaf_ppn_c;
  logic [1:0]  cur_pg_size_c;

  always_comb begin
    pte_v             = mem_rsp_rdata_i[0];
    pte_r             = mem_rsp_rdata_i[1];
    pte_w             = mem_rsp_rdata_i[2];
    pte_x             = mem_rsp_rdata_i[3];
    pte_u             = mem_rsp_rdata_i[4];
    pte_g             = mem_rsp_rdata_i[5];
    pte_a             = mem_rsp_rdata_i[6];
    pte_d             = mem_rsp_rdata_i[7];
    pte_flags_c       = {pte_d, pte_a, pte_g, pte_u, pte_x, pte_w, pte_r, pte_v};
    pte_ppn_c         = mem_rsp_rdata_i[53:10];
    pte_reserved_nz_c = |mem_rsp_rdata_i[63:54];
    pte_is_leaf_c     = pte_r || pte_x;
    cur_lvl_c         = s2_active_q ? s2_lvl_q : s1_lvl_q;

    // Invalid if V==0, W&&!R, reserved[63:54]!=0, or non-leaf with D/A/U set, or non-leaf at level 0
    pte_malformed_c = !pte_v || (pte_w && !pte_r) || pte_reserved_nz_c ||
                      (!pte_is_leaf_c && ((cur_lvl_c == 2'd0) || pte_d || pte_a || pte_u));

    pte_sp_misaligned_c = pte_is_leaf_c && (
                          ((cur_lvl_c == 2'd2) && (|pte_ppn_c[17:0])) ||
                          ((cur_lvl_c == 2'd1) && (|pte_ppn_c[8:0])));

    cur_pg_size_c = (cur_lvl_c == 2'd2) ? PG_1G : ((cur_lvl_c == 2'd1) ? PG_2M : PG_4K);

    case (s1_lvl_q)
      2'd2:    s1_leaf_ppn_c = {pte_ppn_c[43:18], req_q.vaddr[29:12]};
      2'd1:    s1_leaf_ppn_c = {pte_ppn_c[43:9],  req_q.vaddr[20:12]};
      default: s1_leaf_ppn_c = pte_ppn_c;
    endcase

    case (s2_lvl_q)
      2'd2:    s2_leaf_ppn_c = {pte_ppn_c[43:18], s2_gpa_q[29:12]};
      2'd1:    s2_leaf_ppn_c = {pte_ppn_c[43:9],  s2_gpa_q[20:12]};
      default: s2_leaf_ppn_c = pte_ppn_c;
    endcase
  end

  // PWC Combinational Lookup, Duplicate-Insert Check & SFENCE/HFENCE Invalidation Masks
  always_comb begin
    pwc_s1_hit_l1_c = 1'b0;
    pwc_s1_hit_l2_c = 1'b0;
    pwc_s1_ppn_l1_c = 44'd0;
    pwc_s1_ppn_l2_c = 44'd0;

    pwc_s2_lkp_hgatp_c = (st_q == PTW_IDLE) ? req_i.hgatp_ppn : req_q.hgatp_ppn;
    if (st_q == PTW_IDLE) begin
      pwc_s2_lkp_gpa_c = req_i.vaddr;
    end else if (st_q == PTW_S1_STEP) begin
      pwc_s2_lkp_gpa_c = s1_pte_addr56_c[VELA_GPA_W-1:0];
    end else begin
      pwc_s2_lkp_gpa_c = {s1_leaf_ppn_c[VELA_GVPN_W-1:0], req_q.vaddr[11:0]};
    end

    pwc_s2_hit_l1_c = 1'b0;
    pwc_s2_hit_l2_c = 1'b0;
    pwc_s2_ppn_l1_c = 44'd0;
    pwc_s2_ppn_l2_c = 44'd0;

    if (CFG_PTW_PWC) begin
      logic req_is_2d;
      req_is_2d = VELA_ENABLE_H && req_i.v_mode && !req_i.s2_bare;
      for (int k = 0; k < PWC_S1_E; k++) begin
        if (pwc_s1_v_q[k] &&
            (pwc_s1_q[k].v_mode   == req_i.v_mode) &&
            (pwc_s1_q[k].s2_bare  == req_i.s2_bare) &&
            (pwc_s1_q[k].root_ppn == req_i.root_ppn) &&
            (!req_is_2d || ((pwc_s1_q[k].hgatp_ppn == req_i.hgatp_ppn[27:2]) &&
                            (pwc_s1_q[k].m_mxr == req_i.m_mxr) &&
                            !(|req_i.hgatp_ppn[43:28]))) &&
            (pwc_s1_q[k].vpn2 == req_i.vaddr[38:30])) begin
          if (pwc_s1_q[k].is_l1) begin
            if (pwc_s1_q[k].vpn1 == req_i.vaddr[29:21]) begin
              pwc_s1_hit_l1_c = 1'b1;
              pwc_s1_ppn_l1_c = pwc_s1_q[k].next_ppn;
            end
          end else begin
            pwc_s1_hit_l2_c = 1'b1;
            pwc_s1_ppn_l2_c = pwc_s1_q[k].next_ppn;
          end
        end
      end

      if (VELA_ENABLE_H && !(|pwc_s2_lkp_hgatp_c[43:28])) begin
        for (int k = 0; k < PWC_S2_E; k++) begin
          if (pwc_s2_v_q[k] &&
              (pwc_s2_q[k].hgatp_ppn == pwc_s2_lkp_hgatp_c[27:2]) &&
              (pwc_s2_q[k].gvpn2     == pwc_s2_lkp_gpa_c[40:30])) begin
            if (pwc_s2_q[k].is_l1) begin
              if (pwc_s2_q[k].gvpn1 == pwc_s2_lkp_gpa_c[29:21]) begin
                pwc_s2_hit_l1_c = 1'b1;
                pwc_s2_ppn_l1_c = pwc_s2_q[k].next_ppn;
              end
            end else begin
              pwc_s2_hit_l2_c = 1'b1;
              pwc_s2_ppn_l2_c = pwc_s2_q[k].next_ppn;
            end
          end
        end
      end
    end

    if (CFG_PTW_PWC && pwc_s1_hit_l1_c) begin
      pwc_s1_init_lvl_c = 2'd0;
      pwc_s1_init_ppn_c = pwc_s1_ppn_l1_c;
    end else if (CFG_PTW_PWC && pwc_s1_hit_l2_c) begin
      pwc_s1_init_lvl_c = 2'd1;
      pwc_s1_init_ppn_c = pwc_s1_ppn_l2_c;
    end else begin
      pwc_s1_init_lvl_c = 2'd2;
      pwc_s1_init_ppn_c = req_i.root_ppn;
    end

    if (CFG_PTW_PWC && pwc_s2_hit_l1_c) begin
      pwc_s2_init_lvl_c = 2'd0;
      pwc_s2_init_ppn_c = pwc_s2_ppn_l1_c;
    end else if (CFG_PTW_PWC && pwc_s2_hit_l2_c) begin
      pwc_s2_init_lvl_c = 2'd1;
      pwc_s2_init_ppn_c = pwc_s2_ppn_l2_c;
    end else begin
      pwc_s2_init_lvl_c = 2'd2;
      pwc_s2_init_ppn_c = {pwc_s2_lkp_hgatp_c[43:2], 2'b00};
    end

    // Insertion triggers on validated non-leaf PTE response in PTW_WAIT
    pwc_s1_ins_v_c   = CFG_PTW_PWC && (st_q == PTW_WAIT) && mem_rsp_valid_i && !mem_rsp_err_i &&
                       !s2_active_q && !pte_malformed_c && !pte_sp_misaligned_c && !pte_is_leaf_c &&
                       (!req_q.v_mode || req_q.s2_bare || !(|req_q.hgatp_ppn[43:28]));
    pwc_s2_ins_v_c   = CFG_PTW_PWC && VELA_ENABLE_H && (st_q == PTW_WAIT) && mem_rsp_valid_i && !mem_rsp_err_i &&
                       s2_active_q && !pte_malformed_c && !pte_sp_misaligned_c && !pte_is_leaf_c &&
                       !(|req_q.hgatp_ppn[43:28]);

    pwc_s1_dup_c     = 1'b0;
    pwc_s1_ins_idx_c = pwc_s1_rr_q;
    if (pwc_s1_ins_v_c) begin
      logic ins_is_2d;
      logic ins_is_l1;
      ins_is_2d = VELA_ENABLE_H && req_q.v_mode && !req_q.s2_bare;
      ins_is_l1 = (s1_lvl_q == 2'd1);
      for (int k = 0; k < PWC_S1_E; k++) begin
        if (pwc_s1_v_q[k] &&
            (pwc_s1_q[k].v_mode   == req_q.v_mode) &&
            (pwc_s1_q[k].s2_bare  == req_q.s2_bare) &&
            (pwc_s1_q[k].is_l1    == ins_is_l1) &&
            (pwc_s1_q[k].root_ppn == req_q.root_ppn) &&
            (!ins_is_2d || ((pwc_s1_q[k].hgatp_ppn == req_q.hgatp_ppn[27:2]) &&
                            (pwc_s1_q[k].m_mxr == req_q.m_mxr))) &&
            (pwc_s1_q[k].vpn2 == req_q.vaddr[38:30]) &&
            (!ins_is_l1 || (pwc_s1_q[k].vpn1 == req_q.vaddr[29:21]))) begin
          pwc_s1_dup_c     = 1'b1;
          pwc_s1_ins_idx_c = k[3:0];
        end
      end
    end

    pwc_s2_dup_c     = 1'b0;
    pwc_s2_ins_idx_c = pwc_s2_rr_q;
    if (pwc_s2_ins_v_c) begin
      logic ins2_is_l1;
      ins2_is_l1 = (s2_lvl_q == 2'd1);
      for (int k = 0; k < PWC_S2_E; k++) begin
        if (pwc_s2_v_q[k] &&
            (pwc_s2_q[k].is_l1     == ins2_is_l1) &&
            (pwc_s2_q[k].hgatp_ppn == req_q.hgatp_ppn[27:2]) &&
            (pwc_s2_q[k].gvpn2     == s2_gpa_q[40:30]) &&
            (!ins2_is_l1 || (pwc_s2_q[k].gvpn1 == s2_gpa_q[29:21]))) begin
          pwc_s2_dup_c     = 1'b1;
          pwc_s2_ins_idx_c = k[3:0];
        end
      end
    end

    // Conservative exact SFENCE.VMA / HFENCE.VVMA / HFENCE.GVMA invalidation masks
    pwc_s1_clr_c = {PWC_S1_E{1'b0}};
    pwc_s2_clr_c = {PWC_S2_E{1'b0}};
    if (CFG_PTW_PWC && sfence_valid_i) begin
      if ((sfence_scope_i == HFENCE_GVMA_ALL) || (sfence_scope_i == HFENCE_GVMA_SPEC)) begin
        pwc_s2_clr_c = {PWC_S2_E{1'b1}};
        for (int k = 0; k < PWC_S1_E; k++) begin
          if (pwc_s1_v_q[k] && pwc_s1_q[k].v_mode) begin
            pwc_s1_clr_c[k] = 1'b1;
          end
        end
      end else begin
        for (int k = 0; k < PWC_S1_E; k++) begin
          if (pwc_s1_v_q[k] && (pwc_s1_q[k].v_mode == sfence_v_mode_i)) begin
            pwc_s1_clr_c[k] = 1'b1;
          end
        end
      end
    end
  end

  // PWC Sequential Control (Reset) & Payload (Unreset)
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pwc_s1_v_q  <= {PWC_S1_E{1'b0}};
      pwc_s1_rr_q <= 4'd0;
      pwc_s2_v_q  <= {PWC_S2_E{1'b0}};
      pwc_s2_rr_q <= 4'd0;
    end else if (CFG_PTW_PWC) begin
      if (sfence_valid_i) begin
        pwc_s1_v_q <= pwc_s1_v_q & ~pwc_s1_clr_c;
        pwc_s2_v_q <= pwc_s2_v_q & ~pwc_s2_clr_c;
      end else if (!flush_i) begin
        if (pwc_s1_ins_v_c) begin
          pwc_s1_v_q[pwc_s1_ins_idx_c] <= 1'b1;
          if (!pwc_s1_dup_c) pwc_s1_rr_q <= pwc_s1_rr_q + 4'd1;
        end
        if (pwc_s2_ins_v_c) begin
          pwc_s2_v_q[pwc_s2_ins_idx_c] <= 1'b1;
          if (!pwc_s2_dup_c) pwc_s2_rr_q <= pwc_s2_rr_q + 4'd1;
        end
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (CFG_PTW_PWC && !sfence_valid_i && !flush_i) begin
      if (pwc_s1_ins_v_c) begin
        pwc_s1_t e1;
        e1.v_mode    = req_q.v_mode;
        e1.s2_bare   = req_q.s2_bare;
        e1.m_mxr     = req_q.m_mxr;
        e1.is_l1     = (s1_lvl_q == 2'd1);
        e1.root_ppn  = req_q.root_ppn;
        e1.hgatp_ppn = req_q.hgatp_ppn[27:2];
        e1.vpn2      = req_q.vaddr[38:30];
        e1.vpn1      = req_q.vaddr[29:21];
        e1.next_ppn  = pte_ppn_c;
        pwc_s1_q[pwc_s1_ins_idx_c] <= e1;
      end
      if (pwc_s2_ins_v_c) begin
        pwc_s2_t e2;
        e2.is_l1     = (s2_lvl_q == 2'd1);
        e2.hgatp_ppn = req_q.hgatp_ppn[27:2];
        e2.gvpn2     = s2_gpa_q[40:30];
        e2.gvpn1     = s2_gpa_q[29:21];
        e2.next_ppn  = pte_ppn_c;
        pwc_s2_q[pwc_s2_ins_idx_c] <= e2;
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_q           <= PTW_IDLE;
      req_q          <= '0;
      rsp_q          <= '0;
      s1_lvl_q       <= 2'd2;
      s1_table_ppn_q <= 44'd0;
      s1_use_hpa_q   <= 1'b0;
      s1_pte_hpa_q   <= {VELA_PADDR_W{1'b0}};
      s1_flags_q     <= 8'd0;
      s1_pg_size_q   <= PG_4K;
      s2_active_q    <= 1'b0;
      s2_for_leaf_q  <= 1'b0;
      s2_lvl_q       <= 2'd2;
      s2_table_ppn_q <= 44'd0;
      s2_gpa_q       <= {VELA_GPA_W{1'b0}};
    end else if (flush_i) begin
      st_q         <= PTW_IDLE;
      rsp_q        <= '0;
      s1_use_hpa_q <= 1'b0;
      s2_active_q  <= 1'b0;
    end else begin
      case (st_q)
        PTW_IDLE: begin
          if (req_i.valid) begin
            req_q        <= req_i;
            s1_use_hpa_q <= 1'b0;
            if (!VELA_ENABLE_H || !req_i.v_mode || req_i.s2_bare) begin
              // 1-stage Stage-1 Sv39 walk (accelerated by S1-PWC!)
              s2_active_q    <= 1'b0;
              s2_for_leaf_q  <= 1'b0;
              s1_lvl_q       <= pwc_s1_init_lvl_c;
              s1_table_ppn_q <= pwc_s1_init_ppn_c;
              st_q           <= PTW_REQ;
            end else if (req_i.s1_bare) begin
              // Stage-1 Bare + Stage-2 Sv39x4 walk on 41-bit GPA (accelerated by S2-PWC!)
              s2_active_q    <= 1'b1;
              s2_for_leaf_q  <= 1'b1;
              s2_lvl_q       <= pwc_s2_init_lvl_c;
              s2_table_ppn_q <= pwc_s2_init_ppn_c;
              s2_gpa_q       <= req_i.vaddr;
              st_q           <= PTW_REQ;
            end else begin
              // Full 2D nested Sv39 -> Sv39x4 walk (accelerated by S1-PWC!)
              s2_active_q    <= 1'b0;
              s2_for_leaf_q  <= 1'b0;
              s1_lvl_q       <= pwc_s1_init_lvl_c;
              s1_table_ppn_q <= pwc_s1_init_ppn_c;
              st_q           <= PTW_S1_STEP;
            end
          end
        end

        PTW_S1_STEP: begin
          // Translate current Stage-1 PTE GPA through Stage-2 Sv39x4
          if (s1_pte_gpa_oob_c) begin
            rsp_q             <= '0;
            rsp_q.valid       <= 1'b1;
            rsp_q.is_data     <= req_q.is_data;
            rsp_q.vpn         <= req_q.vaddr[VELA_GPA_W-1:12];
            rsp_q.guest_fault <= 1'b1;
            rsp_q.fault_gpa   <= {VELA_GPA_W{1'b0}};
            st_q              <= PTW_DONE;
          end else begin
            s2_active_q    <= 1'b1;
            s2_for_leaf_q  <= 1'b0;
            s2_lvl_q       <= pwc_s2_init_lvl_c;
            s2_table_ppn_q <= pwc_s2_init_ppn_c;
            s2_gpa_q       <= s1_pte_addr56_c[VELA_GPA_W-1:0];
            st_q           <= PTW_REQ;
          end
        end

        PTW_REQ: begin
          if (pa_out_of_range_c) begin
            rsp_q              <= '0;
            rsp_q.valid        <= 1'b1;
            rsp_q.is_data      <= req_q.is_data;
            rsp_q.vpn          <= req_q.vaddr[VELA_GPA_W-1:12];
            rsp_q.access_fault <= 1'b1;
            st_q               <= PTW_DONE;
          end else if (mem_req_ready_i) begin
            st_q <= PTW_WAIT;
          end
        end

        PTW_WAIT: begin
          if (mem_rsp_valid_i) begin
            if (mem_rsp_err_i) begin
              rsp_q              <= '0;
              rsp_q.valid        <= 1'b1;
              rsp_q.is_data      <= req_q.is_data;
              rsp_q.vpn          <= req_q.vaddr[VELA_GPA_W-1:12];
              rsp_q.access_fault <= 1'b1;
              st_q               <= PTW_DONE;
            end else if (s2_active_q) begin
              // ---- Stage-2 (Sv39x4 G-stage) PTE response ----
              if (pte_malformed_c || pte_sp_misaligned_c) begin
                rsp_q             <= '0;
                rsp_q.valid       <= 1'b1;
                rsp_q.is_data     <= req_q.is_data;
                rsp_q.vpn         <= req_q.vaddr[VELA_GPA_W-1:12];
                rsp_q.guest_fault <= 1'b1;
                rsp_q.fault_gpa   <= s2_gpa_q;
                st_q              <= PTW_DONE;
              end else if (!pte_is_leaf_c) begin
                s2_table_ppn_q <= pte_ppn_c;
                s2_lvl_q       <= s2_lvl_q - 2'd1;
                st_q           <= PTW_REQ;
              end else if (!check_s2_perm(req_q.is_data, req_q.is_store, req_q.is_exec_hlvx, req_q.m_mxr,
                                          s2_for_leaf_q, pte_d, pte_a, pte_u, pte_x, pte_w, pte_r)) begin
                rsp_q             <= '0;
                rsp_q.valid       <= 1'b1;
                rsp_q.is_data     <= req_q.is_data;
                rsp_q.vpn         <= req_q.vaddr[VELA_GPA_W-1:12];
                rsp_q.guest_fault <= 1'b1;
                rsp_q.fault_gpa   <= s2_gpa_q;
                st_q              <= PTW_DONE;
              end else if (|s2_leaf_ppn_c[43:VELA_PPN_W]) begin
                rsp_q              <= '0;
                rsp_q.valid        <= 1'b1;
                rsp_q.is_data      <= req_q.is_data;
                rsp_q.vpn          <= req_q.vaddr[VELA_GPA_W-1:12];
                rsp_q.access_fault <= 1'b1;
                st_q               <= PTW_DONE;
              end else if (!s2_for_leaf_q) begin
                // Stage-1 PTE GPA translated to Host PA -> now fetch the Stage-1 PTE
                s1_pte_hpa_q <= {s2_leaf_ppn_c[VELA_PPN_W-1:0], s2_gpa_q[11:0]};
                s2_active_q  <= 1'b0;
                s1_use_hpa_q <= 1'b1;
                st_q         <= PTW_REQ;
              end else begin
                // Final Stage-2 leaf succeeded!
                rsp_q           <= '0;
                rsp_q.valid     <= 1'b1;
                rsp_q.is_data   <= req_q.is_data;
                rsp_q.vpn       <= req_q.vaddr[VELA_GPA_W-1:12];
                rsp_q.ppn       <= s2_leaf_ppn_c[VELA_PPN_W-1:0];
                rsp_q.g_flags   <= {pte_d, pte_x, pte_w, pte_r};
                if (req_q.s1_bare) begin
                  rsp_q.pg_size   <= cur_pg_size_c;
                  rsp_q.pte_flags <= 8'b1101_1111; // Stage-1 bare: all allowed, G=0
                end else begin
                  rsp_q.pg_size   <= (s1_pg_size_q < cur_pg_size_c) ? s1_pg_size_q : cur_pg_size_c;
                  rsp_q.pte_flags <= s1_flags_q;
                end
                st_q <= PTW_DONE;
              end
            end else begin
              // ---- Stage-1 (VS/HS Sv39) PTE response ----
              s1_use_hpa_q <= 1'b0;
              if (pte_malformed_c || pte_sp_misaligned_c) begin
                rsp_q         <= '0;
                rsp_q.valid   <= 1'b1;
                rsp_q.is_data <= req_q.is_data;
                rsp_q.vpn     <= req_q.vaddr[VELA_GPA_W-1:12];
                rsp_q.fault   <= 1'b1;
                st_q          <= PTW_DONE;
              end else if (!pte_is_leaf_c) begin
                // Non-leaf pointer: descend Stage-1
                s1_table_ppn_q <= pte_ppn_c;
                s1_lvl_q       <= s1_lvl_q - 2'd1;
                st_q           <= (VELA_ENABLE_H && req_q.v_mode && !req_q.s2_bare) ? PTW_S1_STEP : PTW_REQ;
              end else if (!VELA_ENABLE_H || !req_q.v_mode || req_q.s2_bare) begin
                // 1-stage Stage-1 leaf complete: per Priv v1.12 §4.3.2, Stage-1 permission fault
                // (Step 5) takes priority over Physical Access Fault (Step 8) when PA is out-of-range!
                rsp_q           <= '0;
                rsp_q.valid     <= 1'b1;
                rsp_q.is_data   <= req_q.is_data;
                rsp_q.vpn       <= req_q.vaddr[VELA_GPA_W-1:12];
                if ((|s1_leaf_ppn_c[43:VELA_PPN_W]) &&
                    !check_s1_perm(req_q.is_data, req_q.is_store, req_q.is_exec_hlvx,
                                   req_q.eff_priv, req_q.s1_sum, req_q.s1_mxr,
                                   pte_d, pte_a, pte_u, pte_x, pte_w, pte_r)) begin
                  rsp_q.fault        <= 1'b1;
                end else begin
                  rsp_q.ppn          <= s1_leaf_ppn_c[VELA_PPN_W-1:0];
                  rsp_q.pg_size      <= cur_pg_size_c;
                  rsp_q.pte_flags    <= pte_flags_c;
                  rsp_q.g_flags      <= 4'b1111;
                  rsp_q.access_fault <= |s1_leaf_ppn_c[43:VELA_PPN_W];
                end
                st_q            <= PTW_DONE;
              end else if (!check_s1_perm(req_q.is_data, req_q.is_store, req_q.is_exec_hlvx,
                                          req_q.eff_priv, req_q.s1_sum, req_q.s1_mxr,
                                          pte_d, pte_a, pte_u, pte_x, pte_w, pte_r)) begin
                // 2D mode: Stage-1 permission fault has priority over final Stage-2 translation!
                rsp_q         <= '0;
                rsp_q.valid   <= 1'b1;
                rsp_q.is_data <= req_q.is_data;
                rsp_q.vpn     <= req_q.vaddr[VELA_GPA_W-1:12];
                rsp_q.fault   <= 1'b1;
                st_q          <= PTW_DONE;
              end else if (|s1_leaf_ppn_c[43:VELA_GVPN_W]) begin
                // Stage-1 leaf GPA exceeds 41-bit Sv39x4 GPA width -> Guest-Page Fault
                rsp_q             <= '0;
                rsp_q.valid       <= 1'b1;
                rsp_q.is_data     <= req_q.is_data;
                rsp_q.vpn         <= req_q.vaddr[VELA_GPA_W-1:12];
                rsp_q.guest_fault <= 1'b1;
                rsp_q.fault_gpa   <= {VELA_GPA_W{1'b0}};
                st_q              <= PTW_DONE;
              end else begin
                // Stage-1 leaf valid & permitted -> launch final Stage-2 Sv39x4 walk on leaf GPA (S2-PWC accelerated!)
                s1_flags_q     <= pte_flags_c;
                s1_pg_size_q   <= cur_pg_size_c;
                s2_active_q    <= 1'b1;
                s2_for_leaf_q  <= 1'b1;
                s2_lvl_q       <= pwc_s2_init_lvl_c;
                s2_table_ppn_q <= pwc_s2_init_ppn_c;
                s2_gpa_q       <= {s1_leaf_ppn_c[VELA_GVPN_W-1:0], req_q.vaddr[11:0]};
                st_q           <= PTW_REQ;
              end
            end
          end
        end

        PTW_DONE: begin
          st_q         <= PTW_IDLE;
          s2_active_q  <= 1'b0;
          s1_use_hpa_q <= 1'b0;
        end

        default: begin
          st_q <= PTW_IDLE;
        end
      endcase
    end
  end

  wire unused_ptw_ok = (^req_q) ^ (^mem_rsp_rdata_i[9:8]) ^ (^s2_table_ppn_q[1:0]) ^
                       (^pwc_s2_lkp_gpa_c[20:0]) ^ (^pwc_s2_lkp_hgatp_c[1:0]) ^
                       sfence_valid_i ^ (^sfence_scope_i) ^ sfence_v_mode_i;
endmodule

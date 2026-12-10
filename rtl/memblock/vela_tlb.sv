// SPDX-License-Identifier: MIT
// Vela-RV64 Parameterized Fully-Associative Sv39 / Sv39x4 L1 TLB (16I / 32D)
// Supports 4 KiB (PG_4K), 2 MiB (PG_2M), and 1 GiB (PG_1G) pages,
// 29-bit GVPN (Sv39 39b VA + Sv39x4 41b Bare GPA), 16-bit ASID + 14-bit VMID + V-mode,
// separate Stage-1 (8b) and Stage-2 (4b) permission flags, and SFENCE.VMA / HFENCE.VVMA / HFENCE.GVMA.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_mem_defs.svh"

module vela_tlb #(
  parameter int ENTRIES = 16,
  parameter int IDX_W   = 4
) (
  input  logic                    clk_i,
  input  logic                    rst_ni,

  // SFENCE.VMA / HFENCE.VVMA / HFENCE.GVMA invalidation
  input  logic                    sfence_valid_i,
  input  logic [2:0]              sfence_scope_i,
  input  logic                    sfence_v_mode_i,
  input  logic [VELA_VMID_W-1:0]    sfence_vmid_i,
  input  logic [VELA_ASID_W-1:0]    sfence_asid_i,
  input  logic [VELA_GVPN_W-1:0]    sfence_vpn_i,

  // Combinational Lookup Port 0
  input  logic                    req_valid_i,
  input  logic                    req_v_mode_i,
  input  logic                    req_s1_bare_i,
  input  logic                    req_s2_bare_i,
  input  logic [VELA_VMID_W-1:0]    req_vmid_i,
  input  logic [VELA_GVPN_W-1:0]    req_vpn_i,
  input  logic [VELA_ASID_W-1:0]    req_asid_i,
  output logic                    hit_o,
  output logic [VELA_PPN_W-1:0]     hit_ppn_o,
  output logic [7:0]              hit_flags_o,
  output logic [3:0]              hit_g_flags_o,
  output logic [1:0]              hit_pg_size_o,

  // Combinational Lookup Port 1 (for 2-AGU Dual-LSU; tie req1_valid_i=0 on I-TLB)
  input  logic                    req1_valid_i,
  input  logic                    req1_v_mode_i,
  input  logic                    req1_s1_bare_i,
  input  logic                    req1_s2_bare_i,
  input  logic [VELA_VMID_W-1:0]    req1_vmid_i,
  input  logic [VELA_GVPN_W-1:0]    req1_vpn_i,
  input  logic [VELA_ASID_W-1:0]    req1_asid_i,
  output logic                    hit1_o,
  output logic [VELA_PPN_W-1:0]     hit1_ppn_o,
  output logic [7:0]              hit1_flags_o,
  output logic [3:0]              hit1_g_flags_o,
  output logic [1:0]              hit1_pg_size_o,

  // Refill from STLB or Sv39/Sv39x4 PTW
  input  logic                    refill_valid_i,
  input  logic                    refill_v_mode_i,
  input  logic                    refill_s1_bare_i,
  input  logic                    refill_s2_bare_i,
  input  logic [VELA_VMID_W-1:0]    refill_vmid_i,
  input  logic [VELA_GVPN_W-1:0]    refill_vpn_i,
  input  logic [VELA_ASID_W-1:0]    refill_asid_i,
  input  logic [VELA_PPN_W-1:0]     refill_ppn_i,
  input  logic [7:0]              refill_flags_i,
  input  logic [3:0]              refill_g_flags_i,
  input  logic [1:0]              refill_pg_size_i
);
  typedef struct packed {
    logic                  v_mode;
    logic                  s1_bare;
    logic                  s2_bare;
    logic [VELA_VMID_W-1:0]  vmid;
    logic [VELA_GVPN_W-1:0]  vpn;
    logic [VELA_ASID_W-1:0]  asid;
    logic [VELA_PPN_W-1:0]   ppn;
    logic [7:0]            flags;   // Stage-1 {D, A, G, U, X, W, R, V}
    logic [3:0]            g_flags; // Stage-2 {D, X, W, R}
    logic [1:0]            pg_size; // PG_4K / PG_2M / PG_1G
  } tlb_entry_t;

  logic [ENTRIES-1:0] valid_q;
  tlb_entry_t         entries_q [0:ENTRIES-1];
  logic [IDX_W-1:0]   repl_ptr_q;

  // Helper: 29-bit GVPN match accounting for 4K / 2M / 1G superpages
  function automatic logic vpn_match(
    input logic [VELA_GVPN_W-1:0] a,
    input logic [VELA_GVPN_W-1:0] b,
    input logic [1:0]           pg_sz
  );
    case (pg_sz)
      PG_1G:   vpn_match = (a[28:18] == b[28:18]);
      PG_2M:   vpn_match = (a[28:9]  == b[28:9]);
      default: vpn_match = (a        == b);
    endcase
  endfunction

  // Helper: Assemble final PPN substituting superpage VPN lower bits
  function automatic logic [VELA_PPN_W-1:0] compose_ppn(
    input logic [VELA_PPN_W-1:0] entry_ppn,
    input logic [17:0]         req_vpn_lo,
    input logic [1:0]          pg_sz
  );
    case (pg_sz)
      PG_1G:   compose_ppn = {entry_ppn[VELA_PPN_W-1:18], req_vpn_lo[17:0]};
      PG_2M:   compose_ppn = {entry_ppn[VELA_PPN_W-1:9],  req_vpn_lo[8:0]};
      default: compose_ppn = entry_ppn;
    endcase
  endfunction

  // Parallel CAM match vectors + 2-level balanced one-hot OR trees (O(log2 E) depth!)
  localparam int GRP_SZ = 8;
  localparam int N_GRPS = (ENTRIES + GRP_SZ - 1) / GRP_SZ;

  logic [ENTRIES-1:0] hit0_vec_c, hit1_vec_c, dup_vec_c;
  logic [VELA_PPN_W-1:0] raw_ppn0_c, raw_ppn1_c;
  logic [7:0]          raw_fl0_c, raw_fl1_c;
  logic [3:0]          raw_gfl0_c, raw_gfl1_c;
  logic [1:0]          raw_pg0_c, raw_pg1_c;
  logic                dup_found_c;
  logic [IDX_W-1:0]    dup_idx_c;
  logic [IDX_W-1:0]    refill_widx_c;

  // Combinational fully-associative lookup: Port 0 (isolated block -> zero Verilator UNOPTFLAT!)
  always_comb begin
    logic [N_GRPS-1:0][VELA_PPN_W-1:0] g0_ppn;
    logic [N_GRPS-1:0][7:0]          g0_fl;
    logic [N_GRPS-1:0][3:0]          g0_gfl;
    logic [N_GRPS-1:0][1:0]          g0_pg;
    int                              idx;

    for (int i = 0; i < ENTRIES; i++) begin
      hit0_vec_c[i] = req_valid_i && valid_q[i] &&
                      (entries_q[i].v_mode  == req_v_mode_i) &&
                      (entries_q[i].s1_bare == req_s1_bare_i) &&
                      (entries_q[i].s2_bare == req_s2_bare_i) &&
                      (!req_v_mode_i || req_s2_bare_i || (entries_q[i].vmid == req_vmid_i)) &&
                      (req_s1_bare_i || entries_q[i].flags[5] || (entries_q[i].asid == req_asid_i)) &&
                      vpn_match(entries_q[i].vpn, req_vpn_i, entries_q[i].pg_size);
    end

    idx = 0;
    for (int g = 0; g < N_GRPS; g++) begin
      g0_ppn[g] = {VELA_PPN_W{1'b0}}; g0_fl[g] = 8'd0; g0_gfl[g] = 4'd0; g0_pg[g] = 2'd0;
      for (int k = 0; k < GRP_SZ; k++) begin
        idx = g * GRP_SZ + k;
        if (idx < ENTRIES) begin
          g0_ppn[g] = g0_ppn[g] | ({VELA_PPN_W{hit0_vec_c[idx]}} & entries_q[idx].ppn);
          g0_fl[g]  = g0_fl[g]  | ({8{hit0_vec_c[idx]}}        & entries_q[idx].flags);
          g0_gfl[g] = g0_gfl[g] | ({4{hit0_vec_c[idx]}}        & entries_q[idx].g_flags);
          g0_pg[g]  = g0_pg[g]  | ({2{hit0_vec_c[idx]}}        & entries_q[idx].pg_size);
        end
      end
    end

    raw_ppn0_c = {VELA_PPN_W{1'b0}}; raw_fl0_c = 8'd0; raw_gfl0_c = 4'd0; raw_pg0_c = 2'd0;
    for (int g = 0; g < N_GRPS; g++) begin
      raw_ppn0_c = raw_ppn0_c | g0_ppn[g];
      raw_fl0_c  = raw_fl0_c  | g0_fl[g];
      raw_gfl0_c = raw_gfl0_c | g0_gfl[g];
      raw_pg0_c  = raw_pg0_c  | g0_pg[g];
    end

    hit_o         = |hit0_vec_c;
    hit_ppn_o     = hit_o ? compose_ppn(raw_ppn0_c, req_vpn_i[17:0], raw_pg0_c) : {VELA_PPN_W{1'b0}};
    hit_flags_o   = raw_fl0_c;
    hit_g_flags_o = hit_o ? raw_gfl0_c : 4'b1111;
    hit_pg_size_o = raw_pg0_c;
  end

  // Combinational fully-associative lookup: Port 1 (isolated block -> zero Verilator UNOPTFLAT!)
  always_comb begin
    logic [N_GRPS-1:0][VELA_PPN_W-1:0] g1_ppn;
    logic [N_GRPS-1:0][7:0]          g1_fl;
    logic [N_GRPS-1:0][3:0]          g1_gfl;
    logic [N_GRPS-1:0][1:0]          g1_pg;
    int                              idx;

    for (int i = 0; i < ENTRIES; i++) begin
      hit1_vec_c[i] = req1_valid_i && valid_q[i] &&
                      (entries_q[i].v_mode  == req1_v_mode_i) &&
                      (entries_q[i].s1_bare == req1_s1_bare_i) &&
                      (entries_q[i].s2_bare == req1_s2_bare_i) &&
                      (!req1_v_mode_i || req1_s2_bare_i || (entries_q[i].vmid == req1_vmid_i)) &&
                      (req1_s1_bare_i || entries_q[i].flags[5] || (entries_q[i].asid == req1_asid_i)) &&
                      vpn_match(entries_q[i].vpn, req1_vpn_i, entries_q[i].pg_size);
    end

    idx = 0;
    for (int g = 0; g < N_GRPS; g++) begin
      g1_ppn[g] = {VELA_PPN_W{1'b0}}; g1_fl[g] = 8'd0; g1_gfl[g] = 4'd0; g1_pg[g] = 2'd0;
      for (int k = 0; k < GRP_SZ; k++) begin
        idx = g * GRP_SZ + k;
        if (idx < ENTRIES) begin
          g1_ppn[g] = g1_ppn[g] | ({VELA_PPN_W{hit1_vec_c[idx]}} & entries_q[idx].ppn);
          g1_fl[g]  = g1_fl[g]  | ({8{hit1_vec_c[idx]}}        & entries_q[idx].flags);
          g1_gfl[g] = g1_gfl[g] | ({4{hit1_vec_c[idx]}}        & entries_q[idx].g_flags);
          g1_pg[g]  = g1_pg[g]  | ({2{hit1_vec_c[idx]}}        & entries_q[idx].pg_size);
        end
      end
    end

    raw_ppn1_c = {VELA_PPN_W{1'b0}}; raw_fl1_c = 8'd0; raw_gfl1_c = 4'd0; raw_pg1_c = 2'd0;
    for (int g = 0; g < N_GRPS; g++) begin
      raw_ppn1_c = raw_ppn1_c | g1_ppn[g];
      raw_fl1_c  = raw_fl1_c  | g1_fl[g];
      raw_gfl1_c = raw_gfl1_c | g1_gfl[g];
      raw_pg1_c  = raw_pg1_c  | g1_pg[g];
    end

    hit1_o         = |hit1_vec_c;
    hit1_ppn_o     = hit1_o ? compose_ppn(raw_ppn1_c, req1_vpn_i[17:0], raw_pg1_c) : {VELA_PPN_W{1'b0}};
    hit1_flags_o   = raw_fl1_c;
    hit1_g_flags_o = hit1_o ? raw_gfl1_c : 4'b1111;
    hit1_pg_size_o = raw_pg1_c;
  end

  // Combinational Refill duplicate check (isolated from Port 0/1 lookups!)
  always_comb begin
    logic [N_GRPS-1:0][IDX_W-1:0] gd_idx;
    int                           idx;

    for (int i = 0; i < ENTRIES; i++) begin
      dup_vec_c[i]  = valid_q[i] &&
                      (entries_q[i].v_mode  == refill_v_mode_i) &&
                      (entries_q[i].s1_bare == refill_s1_bare_i) &&
                      (entries_q[i].s2_bare == refill_s2_bare_i) &&
                      (!refill_v_mode_i || refill_s2_bare_i || (entries_q[i].vmid == refill_vmid_i)) &&
                      (refill_s1_bare_i || entries_q[i].flags[5] || (entries_q[i].asid == refill_asid_i)) &&
                      vpn_match(entries_q[i].vpn, refill_vpn_i, entries_q[i].pg_size);
    end

    idx = 0;
    for (int g = 0; g < N_GRPS; g++) begin
      gd_idx[g] = {IDX_W{1'b0}};
      for (int k = 0; k < GRP_SZ; k++) begin
        idx = g * GRP_SZ + k;
        if (idx < ENTRIES) begin
          gd_idx[g] = gd_idx[g] | ({IDX_W{dup_vec_c[idx]}} & idx[IDX_W-1:0]);
        end
      end
    end

    dup_idx_c = {IDX_W{1'b0}};
    for (int g = 0; g < N_GRPS; g++) begin
      dup_idx_c = dup_idx_c | gd_idx[g];
    end

    dup_found_c   = |dup_vec_c;
    refill_widx_c = dup_found_c ? dup_idx_c : repl_ptr_q;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_q    <= {ENTRIES{1'b0}};
      repl_ptr_q <= {IDX_W{1'b0}};
    end else if (sfence_valid_i) begin
      for (int i = 0; i < ENTRIES; i++) begin
        if (valid_q[i]) begin
          if (sfence_scope_i == HFENCE_GVMA_ALL) begin
            if (entries_q[i].v_mode) valid_q[i] <= 1'b0;
          end else if (sfence_scope_i == HFENCE_GVMA_SPEC) begin
            if (entries_q[i].v_mode && (entries_q[i].s2_bare || (entries_q[i].vmid == sfence_vmid_i))) begin
              valid_q[i] <= 1'b0;
            end
          end else begin
            logic ctx_match;
            logic is_global;
            logic asid_eq;
            logic vpn_eq;
            ctx_match = (entries_q[i].v_mode == sfence_v_mode_i) &&
                        (!sfence_v_mode_i || entries_q[i].s2_bare || (entries_q[i].vmid == sfence_vmid_i));
            is_global = entries_q[i].flags[5];
            asid_eq   = (entries_q[i].asid == sfence_asid_i);
            vpn_eq    = vpn_match(entries_q[i].vpn, sfence_vpn_i, entries_q[i].pg_size);
            if (ctx_match) begin
              case (sfence_scope_i[1:0])
                2'b00: valid_q[i] <= 1'b0;
                2'b01: if (!is_global && asid_eq)              valid_q[i] <= 1'b0;
                2'b10: if (vpn_eq)                             valid_q[i] <= 1'b0;
                2'b11: if (vpn_eq && (!is_global && asid_eq))  valid_q[i] <= 1'b0;
              endcase
            end
          end
        end
      end
    end else if (refill_valid_i) begin
      valid_q[refill_widx_c] <= 1'b1;
      if (!dup_found_c) begin
        repl_ptr_q <= repl_ptr_q + {{(IDX_W-1){1'b0}}, 1'b1};
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (!sfence_valid_i && refill_valid_i) begin
      entries_q[refill_widx_c].v_mode  <= refill_v_mode_i;
      entries_q[refill_widx_c].s1_bare <= refill_s1_bare_i;
      entries_q[refill_widx_c].s2_bare <= refill_s2_bare_i;
      entries_q[refill_widx_c].vmid    <= refill_vmid_i;
      entries_q[refill_widx_c].vpn     <= refill_vpn_i;
      entries_q[refill_widx_c].asid    <= refill_asid_i;
      entries_q[refill_widx_c].ppn     <= refill_ppn_i;
      entries_q[refill_widx_c].flags   <= refill_flags_i;
      entries_q[refill_widx_c].g_flags <= refill_g_flags_i;
      entries_q[refill_widx_c].pg_size <= refill_pg_size_i;
    end
  end
endmodule

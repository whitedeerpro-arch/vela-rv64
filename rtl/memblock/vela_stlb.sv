// SPDX-License-Identifier: MIT
// Vela-RV64 128-Entry 4-Way Set-Associative Unified L2 STLB (32 Sets x 4 Ways)
// Supports Sv39 + Sv39x4 (H v1.0): 29-bit GVPN, 16-bit ASID, 14-bit VMID, V-mode,
// separate Stage-1 (8b) and Stage-2 (4b) flags, 4-entry superpage cache, and
// SFENCE.VMA / HFENCE.VVMA / HFENCE.GVMA invalidation.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_mem_defs.svh"

module vela_stlb #(
  parameter int SETS = VELA_STLB_ENTRIES / 4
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

  // Lookup (from iTLB or dTLB miss arbiter)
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

  // Refill from Sv39 / Sv39x4 PTW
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
  localparam int WAYS  = 4;
  localparam int SP_E  = 4;
  localparam int SET_W = $clog2(SETS);
  localparam int TAG_W = VELA_GVPN_W - SET_W;

  typedef struct packed {
    logic                  v_mode;
    logic                  s1_bare;
    logic                  s2_bare;
    logic [VELA_VMID_W-1:0]  vmid;
    logic [TAG_W-1:0]      tag;
    logic [VELA_ASID_W-1:0]  asid;
    logic [VELA_PPN_W-1:0]   ppn;
    logic [7:0]            flags;
    logic [3:0]            g_flags;
  } stlb_4k_t;

  typedef struct packed {
    logic                  v_mode;
    logic                  s1_bare;
    logic                  s2_bare;
    logic [VELA_VMID_W-1:0]  vmid;
    logic [VELA_GVPN_W-1:0]  vpn;
    logic [VELA_ASID_W-1:0]  asid;
    logic [VELA_PPN_W-1:0]   ppn;
    logic [7:0]            flags;
    logic [3:0]            g_flags;
    logic [1:0]            pg_size;
  } stlb_sp_t;

  logic [SETS-1:0][WAYS-1:0] set_valid_q;
  stlb_4k_t                  sets_q [0:SETS-1][0:WAYS-1];
  logic [1:0]                set_rr_q [0:SETS-1];
  logic [SP_E-1:0]           sp_valid_q;
  stlb_sp_t                  sp_q [0:SP_E-1];
  logic [1:0]                sp_rr_q;

  logic [SET_W-1:0]     req_set;
  logic [TAG_W-1:0]     req_tag;
  assign req_set = req_vpn_i[SET_W-1:0];
  assign req_tag = req_vpn_i[VELA_GVPN_W-1:SET_W];

  always_comb begin
    hit_o         = 1'b0;
    hit_ppn_o     = {VELA_PPN_W{1'b0}};
    hit_flags_o   = 8'd0;
    hit_g_flags_o = 4'b1111;
    hit_pg_size_o = PG_4K;

    if (req_valid_i) begin
      for (int w = 0; w < WAYS; w++) begin
        if (set_valid_q[req_set][w] &&
            (sets_q[req_set][w].v_mode  == req_v_mode_i) &&
            (sets_q[req_set][w].s1_bare == req_s1_bare_i) &&
            (sets_q[req_set][w].s2_bare == req_s2_bare_i) &&
            (!req_v_mode_i || req_s2_bare_i || (sets_q[req_set][w].vmid == req_vmid_i)) &&
            (sets_q[req_set][w].tag == req_tag) &&
            (req_s1_bare_i || sets_q[req_set][w].flags[5] || (sets_q[req_set][w].asid == req_asid_i))) begin
          hit_o         = 1'b1;
          hit_ppn_o     = sets_q[req_set][w].ppn;
          hit_flags_o   = sets_q[req_set][w].flags;
          hit_g_flags_o = sets_q[req_set][w].g_flags;
          hit_pg_size_o = PG_4K;
        end
      end
      if (!hit_o) begin
        for (int s = 0; s < SP_E; s++) begin
          logic sp_match;
          sp_match = (sp_q[s].pg_size == PG_1G) ? (sp_q[s].vpn[28:18] == req_vpn_i[28:18])
                                                : (sp_q[s].vpn[28:9]  == req_vpn_i[28:9]);
          if (sp_valid_q[s] && sp_match &&
              (sp_q[s].v_mode  == req_v_mode_i) &&
              (sp_q[s].s1_bare == req_s1_bare_i) &&
              (sp_q[s].s2_bare == req_s2_bare_i) &&
              (!req_v_mode_i || req_s2_bare_i || (sp_q[s].vmid == req_vmid_i)) &&
              (req_s1_bare_i || sp_q[s].flags[5] || (sp_q[s].asid == req_asid_i))) begin
            hit_o         = 1'b1;
            hit_ppn_o     = (sp_q[s].pg_size == PG_1G)
                            ? {sp_q[s].ppn[VELA_PPN_W-1:18], req_vpn_i[17:0]}
                            : {sp_q[s].ppn[VELA_PPN_W-1:9],  req_vpn_i[8:0]};
            hit_flags_o   = sp_q[s].flags;
            hit_g_flags_o = sp_q[s].g_flags;
            hit_pg_size_o = sp_q[s].pg_size;
          end
        end
      end
    end
  end

  // Precompute combinational invalidation masks so always_ff updates set_valid_q in 1 clean masked step
  logic [SETS-1:0][WAYS-1:0] sfence_clr_4k_c;
  logic [SP_E-1:0]           sfence_clr_sp_c;

  always_comb begin
    sfence_clr_4k_c = '0;
    sfence_clr_sp_c = {SP_E{1'b0}};
    if (sfence_valid_i) begin
      for (int i = 0; i < SETS; i++) begin
        for (int w = 0; w < WAYS; w++) begin
          if (set_valid_q[i][w]) begin
            if (sfence_scope_i == HFENCE_GVMA_ALL) begin
              sfence_clr_4k_c[i][w] = sets_q[i][w].v_mode;
            end else if (sfence_scope_i == HFENCE_GVMA_SPEC) begin
              sfence_clr_4k_c[i][w] = sets_q[i][w].v_mode &&
                                      (sets_q[i][w].s2_bare || (sets_q[i][w].vmid == sfence_vmid_i));
            end else begin
              logic ctx_m, g_bit, a_eq, v_eq;
              ctx_m = (sets_q[i][w].v_mode == sfence_v_mode_i) &&
                      (!sfence_v_mode_i || sets_q[i][w].s2_bare || (sets_q[i][w].vmid == sfence_vmid_i));
              g_bit = sets_q[i][w].flags[5];
              a_eq  = (sets_q[i][w].asid == sfence_asid_i);
              v_eq  = (i[SET_W-1:0] == sfence_vpn_i[SET_W-1:0]) && (sets_q[i][w].tag == sfence_vpn_i[VELA_GVPN_W-1:SET_W]);
              if (ctx_m) begin
                case (sfence_scope_i[1:0])
                  2'b00: sfence_clr_4k_c[i][w] = 1'b1;
                  2'b01: sfence_clr_4k_c[i][w] = !g_bit && a_eq;
                  2'b10: sfence_clr_4k_c[i][w] = v_eq;
                  2'b11: sfence_clr_4k_c[i][w] = v_eq && !g_bit && a_eq;
                endcase
              end
            end
          end
        end
      end
      for (int s = 0; s < SP_E; s++) begin
        if (sp_valid_q[s]) begin
          if (sfence_scope_i == HFENCE_GVMA_ALL) begin
            sfence_clr_sp_c[s] = sp_q[s].v_mode;
          end else if (sfence_scope_i == HFENCE_GVMA_SPEC) begin
            sfence_clr_sp_c[s] = sp_q[s].v_mode &&
                                 (sp_q[s].s2_bare || (sp_q[s].vmid == sfence_vmid_i));
          end else begin
            logic ctx_m, g_bit, a_eq, v_eq;
            ctx_m = (sp_q[s].v_mode == sfence_v_mode_i) &&
                    (!sfence_v_mode_i || sp_q[s].s2_bare || (sp_q[s].vmid == sfence_vmid_i));
            g_bit = sp_q[s].flags[5];
            a_eq  = (sp_q[s].asid == sfence_asid_i);
            v_eq  = (sp_q[s].pg_size == PG_1G) ? (sp_q[s].vpn[28:18] == sfence_vpn_i[28:18])
                                               : (sp_q[s].vpn[28:9]  == sfence_vpn_i[28:9]);
            if (ctx_m) begin
              case (sfence_scope_i[1:0])
                2'b00: sfence_clr_sp_c[s] = 1'b1;
                2'b01: sfence_clr_sp_c[s] = !g_bit && a_eq;
                2'b10: sfence_clr_sp_c[s] = v_eq;
                2'b11: sfence_clr_sp_c[s] = v_eq && !g_bit && a_eq;
              endcase
            end
          end
        end
      end
    end
  end

  // Duplicate-entry in-place refill lookup (prevents stale duplicate ways after RR wrap!)
  logic [SET_W-1:0]     refill_set_c;
  logic [TAG_W-1:0]     refill_tag_c;
  logic                 dup_4k_found_c;
  logic [1:0]           refill_4k_way_c;
  logic                 dup_sp_found_c;
  logic [1:0]           refill_sp_idx_c;

  assign refill_set_c = refill_vpn_i[SET_W-1:0];
  assign refill_tag_c = refill_vpn_i[VELA_GVPN_W-1:SET_W];

  always_comb begin
    dup_4k_found_c  = 1'b0;
    refill_4k_way_c = set_rr_q[refill_set_c];
    for (int w = 0; w < WAYS; w++) begin
      if (set_valid_q[refill_set_c][w] &&
          (sets_q[refill_set_c][w].v_mode  == refill_v_mode_i) &&
          (sets_q[refill_set_c][w].s1_bare == refill_s1_bare_i) &&
          (sets_q[refill_set_c][w].s2_bare == refill_s2_bare_i) &&
          (!refill_v_mode_i || refill_s2_bare_i || (sets_q[refill_set_c][w].vmid == refill_vmid_i)) &&
          (sets_q[refill_set_c][w].tag == refill_tag_c) &&
          (refill_s1_bare_i || sets_q[refill_set_c][w].flags[5] || (sets_q[refill_set_c][w].asid == refill_asid_i))) begin
        dup_4k_found_c  = 1'b1;
        refill_4k_way_c = w[1:0];
      end
    end

    dup_sp_found_c  = 1'b0;
    refill_sp_idx_c = sp_rr_q;
    for (int s = 0; s < SP_E; s++) begin
      logic sp_m;
      sp_m = (sp_q[s].pg_size == PG_1G) ? (sp_q[s].vpn[28:18] == refill_vpn_i[28:18])
                                        : (sp_q[s].vpn[28:9]  == refill_vpn_i[28:9]);
      if (sp_valid_q[s] && sp_m &&
          (sp_q[s].v_mode  == refill_v_mode_i) &&
          (sp_q[s].s1_bare == refill_s1_bare_i) &&
          (sp_q[s].s2_bare == refill_s2_bare_i) &&
          (!refill_v_mode_i || refill_s2_bare_i || (sp_q[s].vmid == refill_vmid_i)) &&
          (refill_s1_bare_i || sp_q[s].flags[5] || (sp_q[s].asid == refill_asid_i))) begin
        dup_sp_found_c  = 1'b1;
        refill_sp_idx_c = s[1:0];
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      set_valid_q <= '0;
      for (int i = 0; i < SETS; i++) begin
        set_rr_q[i] <= 2'd0;
      end
      sp_valid_q <= {SP_E{1'b0}};
      sp_rr_q    <= 2'd0;
    end else if (sfence_valid_i) begin
      set_valid_q <= set_valid_q & ~sfence_clr_4k_c;
      sp_valid_q  <= sp_valid_q  & ~sfence_clr_sp_c;
    end else if (refill_valid_i) begin
      if (refill_pg_size_i == PG_4K) begin
        set_valid_q[refill_set_c][refill_4k_way_c] <= 1'b1;
        if (!dup_4k_found_c) begin
          set_rr_q[refill_set_c] <= refill_4k_way_c + 2'd1;
        end
      end else begin
        sp_valid_q[refill_sp_idx_c] <= 1'b1;
        if (!dup_sp_found_c) begin
          sp_rr_q <= refill_sp_idx_c + 2'd1;
        end
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (!sfence_valid_i && refill_valid_i) begin
      if (refill_pg_size_i == PG_4K) begin
        stlb_4k_t e4k;
        e4k.v_mode  = refill_v_mode_i;
        e4k.s1_bare = refill_s1_bare_i;
        e4k.s2_bare = refill_s2_bare_i;
        e4k.vmid    = refill_vmid_i;
        e4k.tag     = refill_tag_c;
        e4k.asid    = refill_asid_i;
        e4k.ppn     = refill_ppn_i;
        e4k.flags   = refill_flags_i;
        e4k.g_flags = refill_g_flags_i;
        sets_q[refill_set_c][refill_4k_way_c] <= e4k;
      end else begin
        stlb_sp_t esp;
        esp.v_mode  = refill_v_mode_i;
        esp.s1_bare = refill_s1_bare_i;
        esp.s2_bare = refill_s2_bare_i;
        esp.vmid    = refill_vmid_i;
        esp.vpn     = refill_vpn_i;
        esp.asid    = refill_asid_i;
        esp.ppn     = refill_ppn_i;
        esp.flags   = refill_flags_i;
        esp.g_flags = refill_g_flags_i;
        esp.pg_size = refill_pg_size_i;
        sp_q[refill_sp_idx_c] <= esp;
      end
    end
  end
endmodule

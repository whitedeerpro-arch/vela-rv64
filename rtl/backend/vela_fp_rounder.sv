// SPDX-License-Identifier: MIT
// Vela-RV64 Shared IEEE-754 Fixed-Position Rounder & Packer (RV64FD)
//
// Input contract (produced by every FPU pipe: FMA / FADD / CVT / FDIV-FSQRT):
//   value = (-1)^sign_i * sig_i * 2^(exp_i - 55), exp_i = unbiased exponent of sig_i[55]
//   DP : sig_i[55] hidden, [54:3] fraction, [2] guard, [1] round, [0] sticky
//   SP : sig_i[55] hidden, [54:32] fraction, [31] guard, [30] round, |[29:0] sticky
//   exp_i >= emin(fmt) always; exp_i > emin  ==> sig_i[55] == 1 (normalized);
//   exp_i == emin && !sig_i[55] encodes a (pre-rounding) subnormal -> NO shifter here.
//   Exact zero results are handled by the caller.
// Output: packed result (SP NaN-boxed) and {NV=0, DZ=0, OF, UF, NX}.
//   - Single 53-bit prefix incrementer for both formats (SP pads ones below its LSB).
//   - Exact RISC-V/IEEE "tininess after rounding": a subnormal pre-result is NOT tiny iff
//     rounding it at full precision (one bit finer) carries into 2^emin.

`timescale 1ns/1ps

module vela_fp_rounder (
  input  logic               sign_i,
  input  logic signed [12:0] exp_i,
  input  logic [55:0]        sig_i,
  input  logic               is_sp_i,
  input  logic [2:0]         rm_i,
  output logic [63:0]        data_o,
  output logic [4:0]         fflags_o
);
  localparam logic [2:0] RM_RNE = 3'b000;
  localparam logic [2:0] RM_RTZ = 3'b001;
  localparam logic [2:0] RM_RDN = 3'b010;
  localparam logic [2:0] RM_RUP = 3'b011;
  localparam logic [2:0] RM_RMM = 3'b100;

  function automatic logic round_up(
    input logic [2:0] rm, input logic sign, input logic lsb, input logic g, input logic st
  );
    case (rm)
      RM_RNE:  round_up = g & (lsb | st);
      RM_RTZ:  round_up = 1'b0;
      RM_RDN:  round_up = sign & (g | st);
      RM_RUP:  round_up = ~sign & (g | st);
      RM_RMM:  round_up = g;
      default: round_up = g & (lsb | st);
    endcase
  endfunction

  // ---- Field extraction ----
  logic [52:0] m_u;
  logic        g_b, r_b, s_b, lsb_b;
  logic        fine_ones, fine_lsb, fine_g, fine_s;

  always_comb begin
    if (is_sp_i) begin
      m_u       = {sig_i[55:32], {29{1'b1}}};
      lsb_b     = sig_i[32];
      g_b       = sig_i[31];
      r_b       = sig_i[30];
      s_b       = |sig_i[29:0];
      fine_ones = &sig_i[54:31];
      fine_lsb  = sig_i[31];
      fine_g    = sig_i[30];
      fine_s    = |sig_i[29:0];
    end else begin
      m_u       = sig_i[55:3];
      lsb_b     = sig_i[3];
      g_b       = sig_i[2];
      r_b       = sig_i[1];
      s_b       = sig_i[0];
      fine_ones = &sig_i[54:2];
      fine_lsb  = sig_i[2];
      fine_g    = sig_i[1];
      fine_s    = sig_i[0];
    end
  end

  logic rup, inexact;
  assign rup     = round_up(rm_i, sign_i, lsb_b, g_b, r_b | s_b);
  assign inexact = g_b | r_b | s_b;

  // ---- Prefix incrementer (m_u + 1) ----
  logic [52:0] m_inc;
  logic        m_all1;
  /* verilator lint_off UNUSED */
  logic [52:0] inc_unused0;
  logic        inc_unused1;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(53)) u_inc (
    .a_i     (m_u),
    .b_i     (53'd0),
    .sum0_o  (inc_unused0),
    .sum1_o  (m_inc),
    .cout0_o (inc_unused1),
    .cout1_o (m_all1)
  );

  // ---- Biased exponent candidates (exp + bias, exp + bias + 1) ----
  logic [12:0] fld0, fld1;
  /* verilator lint_off UNUSED */
  logic        fld_c0, fld_c1;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(13)) u_bias (
    .a_i     (exp_i),
    .b_i     (is_sp_i ? 13'd127 : 13'd1023),
    .sum0_o  (fld0),
    .sum1_o  (fld1),
    .cout0_o (fld_c0),
    .cout1_o (fld_c1)
  );

  always_comb begin
    logic [52:0] m_r;
    logic        carry, hidden;
    /* verilator lint_off UNUSED */
    logic [12:0] fld;
    /* verilator lint_on UNUSED */
    logic        is_emin, ovf, ovf_to_inf, tiny;
    logic [62:0] mag_d;
    logic [30:0] mag_s;

    carry   = rup & m_all1;
    m_r     = rup ? m_inc : m_u;
    hidden  = m_r[52] | carry;
    fld     = carry ? fld1 : fld0;

    is_emin = (fld0 == 13'd1);
    if (is_sp_i) ovf = (fld0 >= 13'd255)  || ((fld0 == 13'd254)  && carry);
    else         ovf = (fld0 >= 13'd2047) || ((fld0 == 13'd2046) && carry);

    ovf_to_inf = (rm_i == RM_RNE) || (rm_i == RM_RMM) ||
                 ((rm_i == RM_RUP) && !sign_i) || ((rm_i == RM_RDN) && sign_i);

    tiny = is_emin && !sig_i[55] &&
           !(fine_ones && round_up(rm_i, sign_i, fine_lsb, fine_g, fine_s));

    mag_d = {(hidden ? fld[10:0] : 11'd0), m_r[51:0]};
    mag_s = {(hidden ? fld[7:0]  : 8'd0),  m_r[51:29]};

    if (ovf) begin
      fflags_o = 5'b00101; // OF | NX
      if (is_sp_i) data_o = {32'hFFFF_FFFF, sign_i, (ovf_to_inf ? 31'h7F80_0000 : 31'h7F7F_FFFF)};
      else         data_o = {sign_i, (ovf_to_inf ? 63'h7FF0_0000_0000_0000 : 63'h7FEF_FFFF_FFFF_FFFF)};
    end else begin
      fflags_o = {2'b00, 1'b0, tiny & inexact, inexact};
      if (is_sp_i) data_o = {32'hFFFF_FFFF, sign_i, mag_s};
      else         data_o = {sign_i, mag_d};
    end
  end

endmodule

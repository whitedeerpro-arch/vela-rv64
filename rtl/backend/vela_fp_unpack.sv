// SPDX-License-Identifier: MIT
// Vela-RV64 Lightweight IEEE-754 Operand Unpacker (RV64FD, SP NaN-boxing aware)
//
// No normalization of subnormals (no LZC/shift on the issue path): a subnormal or zero
// operand is reported with exp_o = emin and hidden bit 0. SP significands are left-aligned
// in the 53-bit field ({hidden, f[22:0], 29'b0}) so FMA/FADD share one datapath.

`timescale 1ns/1ps

module vela_fp_unpack (
  input  logic [63:0]        raw_i,
  input  logic               is_sp_i,
  output logic               sign_o,
  output logic [10:0]        efld_o,   // max(biased exponent field, 1) (SP zero-extended)
  output logic signed [12:0] exp_o,    // unbiased exponent (subnormal/zero -> emin)
  output logic [52:0]        sig_o,    // {hidden, fraction} (SP left-aligned)
  output logic               is_zero_o,
  output logic               is_sub_o,
  output logic               is_inf_o,
  output logic               is_nan_o,
  output logic               is_snan_o,
  output logic [31:0]        raw32_o   // SP: boxed value or canonical qNaN if unboxed
);
  logic [31:0] r32;
  logic        e_max, e_zero, f_zero;
  logic [10:0] efld;

  always_comb begin
    r32 = (raw_i[63:32] == 32'hFFFF_FFFF) ? raw_i[31:0] : 32'h7FC0_0000;
    if (is_sp_i) begin
      sign_o = r32[31];
      e_max  = (r32[30:23] == 8'hFF);
      e_zero = (r32[30:23] == 8'h00);
      f_zero = (r32[22:0] == 23'd0);
      efld   = e_zero ? 11'd1 : {3'd0, r32[30:23]};
      sig_o  = {~e_zero, r32[22:0], 29'd0};
      is_snan_o = e_max && !f_zero && !r32[22];
    end else begin
      sign_o = raw_i[63];
      e_max  = (raw_i[62:52] == 11'h7FF);
      e_zero = (raw_i[62:52] == 11'h000);
      f_zero = (raw_i[51:0] == 52'd0);
      efld   = e_zero ? 11'd1 : raw_i[62:52];
      sig_o  = {~e_zero, raw_i[51:0]};
      is_snan_o = e_max && !f_zero && !raw_i[51];
    end
    is_zero_o = e_zero && f_zero;
    is_sub_o  = e_zero && !f_zero;
    is_inf_o  = e_max && f_zero;
    is_nan_o  = e_max && !f_zero;
    raw32_o   = r32;
  end

  assign efld_o = efld;

  // Unbiased exponent = efld - bias (13-bit log-depth add of a constant)
  /* verilator lint_off UNUSED */
  logic [12:0] e_s1;
  logic        e_c0, e_c1;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(13)) u_unb (
    .a_i     ({2'b00, efld}),
    .b_i     (is_sp_i ? 13'h1F81 : 13'h1C01), // -127 / -1023
    .sum0_o  (exp_o),
    .sum1_o  (e_s1),
    .cout0_o (e_c0),
    .cout1_o (e_c1)
  );

endmodule

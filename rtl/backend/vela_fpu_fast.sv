// SPDX-License-Identifier: MIT
// Vela-RV64 1-Cycle FPU Fast Path (RV64FD, FPU0)
//   FSGNJ{,N,X}, FMIN/FMAX, FEQ/FLT/FLE, FCLASS, FMV.X.{W,D}, FMV.{W,D}.X
//   Ordering uses a raw sign-magnitude compare (Kogge-Stone carry-out + equality tree);
//   no operand normalization (no LZC) is needed on this 1-cycle path.

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_fpu_fast (
  input  logic [5:0]  op_i,
  input  logic        is_sp_i,
  input  logic [63:0] a_i,
  input  logic [63:0] b_i,
  output logic [63:0] data_o,
  output logic [4:0]  fflags_o,
  output logic        fflags_en_o
);
  /* verilator lint_off UNUSED */
  logic               ua_sign, ub_sign;
  logic [10:0]        ua_efld, ub_efld;
  logic signed [12:0] ua_exp, ub_exp;
  logic [52:0]        ua_sig, ub_sig;
  logic               ua_zero, ub_zero, ua_sub, ub_sub, ua_inf, ub_inf, ua_nan, ub_nan, ua_snan, ub_snan;
  logic [31:0]        ua_r32, ub_r32;
  /* verilator lint_on UNUSED */

  vela_fp_unpack u_unp_a (.raw_i(a_i), .is_sp_i(is_sp_i), .sign_o(ua_sign), .efld_o(ua_efld),
    .exp_o(ua_exp), .sig_o(ua_sig), .is_zero_o(ua_zero), .is_sub_o(ua_sub), .is_inf_o(ua_inf),
    .is_nan_o(ua_nan), .is_snan_o(ua_snan), .raw32_o(ua_r32));
  vela_fp_unpack u_unp_b (.raw_i(b_i), .is_sp_i(is_sp_i), .sign_o(ub_sign), .efld_o(ub_efld),
    .exp_o(ub_exp), .sig_o(ub_sig), .is_zero_o(ub_zero), .is_sub_o(ub_sub), .is_inf_o(ub_inf),
    .is_nan_o(ub_nan), .is_snan_o(ub_snan), .raw32_o(ub_r32));

  // Magnitude compare: ma >= mb  <=>  carry-out of (ma + ~mb + 1)
  logic [62:0] ma, mb;
  logic        a_ge_mag, a_eq_mag;
  /* verilator lint_off UNUSED */
  logic [62:0] cmp_s0, cmp_s1;
  logic        cmp_c0;
  /* verilator lint_on UNUSED */
  assign ma = is_sp_i ? {32'd0, ua_r32[30:0]} : a_i[62:0];
  assign mb = is_sp_i ? {32'd0, ub_r32[30:0]} : b_i[62:0];
  vela_ks_adder #(.WIDTH(63)) u_cmp (.a_i(ma), .b_i(~mb),
    .sum0_o(cmp_s0), .sum1_o(cmp_s1), .cout0_o(cmp_c0), .cout1_o(a_ge_mag));
  assign a_eq_mag = (ma == mb);

  always_comb begin
    logic        a_lt_b, a_eq_b, both0;
    logic [63:0] a_box, b_box, qnan;
    logic [9:0]  cls;

    a_box = is_sp_i ? {32'hFFFF_FFFF, ua_r32} : a_i;
    b_box = is_sp_i ? {32'hFFFF_FFFF, ub_r32} : b_i;
    qnan  = is_sp_i ? {32'hFFFF_FFFF, 32'h7FC0_0000} : 64'h7FF8_0000_0000_0000;
    both0 = ua_zero && ub_zero;

    if (both0) begin
      a_eq_b = 1'b1;
      a_lt_b = 1'b0;
    end else if (ua_sign != ub_sign) begin
      a_eq_b = 1'b0;
      a_lt_b = ua_sign;
    end else begin
      a_eq_b = a_eq_mag;
      a_lt_b = ua_sign ? (a_ge_mag && !a_eq_mag) : !a_ge_mag;
    end

    data_o      = 64'd0;
    fflags_o    = 5'd0;
    fflags_en_o = 1'b0;

    case (op_i)
      FPU_SGNJ, FPU_SGNJN, FPU_SGNJX: begin
        logic s;
        if (op_i == FPU_SGNJ)       s = ub_sign;
        else if (op_i == FPU_SGNJN) s = ~ub_sign;
        else                        s = ua_sign ^ ub_sign;
        data_o = is_sp_i ? {32'hFFFF_FFFF, s, ua_r32[30:0]} : {s, a_i[62:0]};
      end
      FPU_MIN, FPU_MAX: begin
        fflags_en_o = 1'b1;
        fflags_o    = (ua_snan || ub_snan) ? 5'b10000 : 5'd0;
        if (ua_nan && ub_nan)  data_o = qnan;
        else if (ua_nan)       data_o = b_box;
        else if (ub_nan)       data_o = a_box;
        else if (both0) begin
          // -0.0 < +0.0 for FMIN/FMAX
          if (op_i == FPU_MIN) data_o = (ua_sign ? a_box : b_box);
          else                 data_o = (ua_sign ? b_box : a_box);
        end else if (op_i == FPU_MIN) data_o = a_lt_b ? a_box : b_box;
        else                          data_o = a_lt_b ? b_box : a_box;
      end
      FPU_FEQ: begin
        fflags_en_o = 1'b1;
        fflags_o    = (ua_snan || ub_snan) ? 5'b10000 : 5'd0;
        data_o      = {63'd0, !ua_nan && !ub_nan && a_eq_b};
      end
      FPU_FLT: begin
        fflags_en_o = 1'b1;
        fflags_o    = (ua_nan || ub_nan) ? 5'b10000 : 5'd0;
        data_o      = {63'd0, !ua_nan && !ub_nan && a_lt_b};
      end
      FPU_FLE: begin
        fflags_en_o = 1'b1;
        fflags_o    = (ua_nan || ub_nan) ? 5'b10000 : 5'd0;
        data_o      = {63'd0, !ua_nan && !ub_nan && (a_lt_b || a_eq_b)};
      end
      FPU_CLASS: begin
        cls = 10'd0;
        if (ua_snan)                    cls[8] = 1'b1;
        else if (ua_nan)                cls[9] = 1'b1;
        else if (ua_inf)                cls[ua_sign ? 0 : 7] = 1'b1;
        else if (ua_zero)               cls[ua_sign ? 3 : 4] = 1'b1;
        else if (ua_sub)                cls[ua_sign ? 2 : 5] = 1'b1;
        else                            cls[ua_sign ? 1 : 6] = 1'b1;
        data_o = {54'd0, cls};
      end
      FPU_MV_X2F: data_o = is_sp_i ? {32'hFFFF_FFFF, a_i[31:0]} : a_i;
      FPU_MV_F2X: data_o = is_sp_i ? {{32{a_i[31]}}, a_i[31:0]} : a_i;
      default:    data_o = 64'd0;
    endcase
  end

endmodule

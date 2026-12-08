// SPDX-License-Identifier: MIT
// Vela-RV64 3-Stage FP Conversion Pipeline (RV64FD, FPU0)
//
//   FCVT.{W,WU,L,LU}.{S,D}  FCVT.{S,D}.{W,WU,L,LU}  FCVT.S.D  FCVT.D.S   (latency 3)
//
//   C1 : int sign-extend + prefix-incrementer negation (I2F); unpack-lite + shift amounts +
//        trailing-zero count (F2I / D2S); S2D passes the left-aligned significand.
//   C2 : I2F/S2D : tree LZC + left normalize -> rounder format
//        F2I/D2S : ONE shared 65b right shifter; sticky from TZC compare (no OR-tree on the
//                  shifted-out bits); D2S denormalizes SP-subnormal results here.
//   C3 : I2F/S2D/D2S : shared rounder;  F2I : integer round via two parallel prefix
//        incrementers (int+1, -int) + AND/OR-tree saturation checks.

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_fpu_cvt (
  input  logic        clk_i,
  input  logic        c1_en_i,
  input  logic        c2_en_i,
  input  logic [5:0]  op_i,
  input  logic        is_sp_i,   // F2I: source is SP; I2F: destination is SP
  input  logic [2:0]  rm_i,
  input  logic [63:0] raw_i,
  output logic [63:0] data_o,    // C3 result (combinational from stage-2 registers)
  output logic [4:0]  fflags_o
);
  // ==========================================================================
  // C1
  // ==========================================================================
  logic is_f2i, is_i2f, is_sgn, is_64, is_s2d, is_d2s, src_sp;
  always_comb begin
    is_f2i = (op_i == FPU_CVT_F2W) || (op_i == FPU_CVT_F2WU) || (op_i == FPU_CVT_F2L) || (op_i == FPU_CVT_F2LU);
    is_i2f = (op_i == FPU_CVT_W2F) || (op_i == FPU_CVT_WU2F) || (op_i == FPU_CVT_L2F) || (op_i == FPU_CVT_LU2F);
    is_sgn = (op_i == FPU_CVT_F2W) || (op_i == FPU_CVT_F2L)  || (op_i == FPU_CVT_W2F) || (op_i == FPU_CVT_L2F);
    is_64  = (op_i == FPU_CVT_F2L) || (op_i == FPU_CVT_F2LU) || (op_i == FPU_CVT_L2F) || (op_i == FPU_CVT_LU2F);
    is_s2d = (op_i == FPU_CVT_S2D);
    is_d2s = (op_i == FPU_CVT_D2S);
    src_sp = is_f2i ? is_sp_i : is_s2d;
  end

  /* verilator lint_off UNUSED */
  logic               u_sign;
  logic [10:0]        u_efld;
  logic signed [12:0] u_exp;
  logic [52:0]        u_sig;
  logic               u_zero, u_sub, u_inf, u_nan, u_snan;
  logic [31:0]        u_r32;
  /* verilator lint_on UNUSED */
  vela_fp_unpack u_unp (.raw_i(raw_i), .is_sp_i(src_sp), .sign_o(u_sign), .efld_o(u_efld),
    .exp_o(u_exp), .sig_o(u_sig), .is_zero_o(u_zero), .is_sub_o(u_sub), .is_inf_o(u_inf),
    .is_nan_o(u_nan), .is_snan_o(u_snan), .raw32_o(u_r32));

  // Integer source: extend + negate (two's complement via prefix incrementer of ~x)
  logic [63:0] ival, ineg;
  logic        ival_neg;
  /* verilator lint_off UNUSED */
  logic [63:0] ineg_u;
  logic [1:0]  ineg_c;
  /* verilator lint_on UNUSED */
  always_comb begin
    if (is_64)       ival = raw_i;
    else if (is_sgn) ival = {{32{raw_i[31]}}, raw_i[31:0]};
    else             ival = {32'd0, raw_i[31:0]};
    ival_neg = is_sgn && ival[63];
  end
  vela_ks_adder #(.WIDTH(64)) u_ineg (.a_i(~ival), .b_i(64'd0),
    .sum0_o(ineg_u), .sum1_o(ineg), .cout0_o(ineg_c[0]), .cout1_o(ineg_c[1]));

  // Significand trailing zeros (sticky tests in C2)
  logic [52:0] sig_rev;
  logic [5:0]  sig_tz;
  /* verilator lint_off UNUSED */
  logic        sig_tzz;
  /* verilator lint_on UNUSED */
  always_comb begin
    for (int i = 0; i < 53; i++) sig_rev[i] = u_sig[52 - i];
  end
  vela_lzc #(.WIDTH(53), .CNT_W(6)) u_tz (.in_i(sig_rev), .cnt_o(sig_tz), .zero_o(sig_tzz));

  // D2S denormalization distance: -126 - e = 897 - efld (from the raw field, off the unbias adder)
  logic [12:0] d2s_sh;
  /* verilator lint_off UNUSED */
  logic [12:0] d2s_u;
  logic [1:0]  d2s_c;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(13)) u_d2s (.a_i(~{2'b00, u_efld}), .b_i(13'd898),
    .sum0_o(d2s_sh), .sum1_o(d2s_u), .cout0_o(d2s_c[0]), .cout1_o(d2s_c[1]));

  logic [63:0] c1_val;
  logic [6:0]  c1_amt;
  logic        c1_big, c1_e_gt63, c1_e_lt_m1;
  logic signed [12:0] c1_exp;

  always_comb begin
    logic [6:0] kp;
    // all from the biased field: kp = (63 - e) mod 128 = (62 - efld) mod 128 for SP and DP
    kp         = 7'd62 - u_efld[6:0];
    c1_e_gt63  = src_sp ? (u_efld > 11'd190) : (u_efld > 11'd1086);
    c1_e_lt_m1 = src_sp ? (u_efld < 11'd126) : (u_efld < 11'd1022);
    c1_big     = 1'b0;
    c1_exp     = u_exp;
    if (is_i2f) begin
      c1_val = ival_neg ? ineg : ival;
      c1_amt = 7'd0;
    end else if (is_f2i) begin
      c1_val = {u_sig, 11'd0};
      c1_amt = kp;
    end else if (is_d2s) begin
      c1_val = {u_sig, 11'd0};
      if (d2s_sh[12] || d2s_sh == 13'd0) begin
        c1_amt = 7'd0;
      end else begin
        c1_amt = (d2s_sh[12:6] != 7'd0) ? 7'd63 : {1'b0, d2s_sh[5:0]};
        c1_big = (d2s_sh[12:6] != 7'd0);
        c1_exp = -13'sd126;
      end
    end else begin // S2D
      c1_val = {u_sig, 11'd0};
      c1_amt = 7'd0;
    end
  end

  // ---- Stage-1 registers ----
  logic [63:0] c1_val_q;
  logic [6:0]  c1_amt_q;
  logic [7:0]  c1_tt_q;     // sticky threshold: F2I tz(F)+2 = tz+13 ; D2S tz+4
  logic signed [12:0] c1_exp_q;
  logic        c1_big_q, c1_gt63_q, c1_ltm1_q;
  logic        c1_f2i_q, c1_i2f_q, c1_sgn_q, c1_64_q, c1_s2d_q, c1_d2s_q, c1_sp_q;
  logic        c1_sign_q, c1_zero_q, c1_inf_q, c1_nan_q, c1_snan_q;
  logic [2:0]  c1_rm_q;

  always_ff @(posedge clk_i) begin
    if (c1_en_i) begin
      c1_val_q  <= c1_val;
      c1_amt_q  <= c1_amt;
      c1_tt_q   <= {2'b00, sig_tz} + (is_f2i ? 8'd13 : 8'd4);
      c1_exp_q  <= c1_exp;
      c1_big_q  <= c1_big;
      c1_gt63_q <= c1_e_gt63;
      c1_ltm1_q <= c1_e_lt_m1;
      c1_f2i_q  <= is_f2i;
      c1_i2f_q  <= is_i2f;
      c1_sgn_q  <= is_sgn;
      c1_64_q   <= is_64;
      c1_s2d_q  <= is_s2d;
      c1_d2s_q  <= is_d2s;
      c1_sp_q   <= is_sp_i;
      c1_sign_q <= is_i2f ? ival_neg : u_sign;
      c1_zero_q <= is_i2f ? (ival == 64'd0) : u_zero;
      c1_inf_q  <= !is_i2f && u_inf;
      c1_nan_q  <= !is_i2f && u_nan;
      c1_snan_q <= !is_i2f && u_snan;
      c1_rm_q   <= rm_i;
    end
  end

  // ==========================================================================
  // C2
  // ==========================================================================
  logic [6:0] lz64;
  /* verilator lint_off UNUSED */
  logic       lz64_z;
  /* verilator lint_on UNUSED */
  vela_lzc #(.WIDTH(64), .CNT_W(7)) u_lz64 (.in_i(c1_val_q), .cnt_o(lz64), .zero_o(lz64_z));

  logic [12:0] s2d_e;
  /* verilator lint_off UNUSED */
  logic [12:0] s2d_u;
  logic [1:0]  s2d_c;
  /* verilator lint_on UNUSED */
  // exp - lz (I2F uses 63 - lz)
  vela_ks_adder #(.WIDTH(13)) u_s2d_e (.a_i(c1_i2f_q ? 13'd63 : c1_exp_q), .b_i(~{6'd0, lz64}),
    .sum0_o(s2d_u), .sum1_o(s2d_e), .cout0_o(s2d_c[0]), .cout1_o(s2d_c[1]));

  // amt >= threshold (KS carry-out): shifted-out bits below the kept window are nonzero
  logic       amt_ge_tt;
  /* verilator lint_off UNUSED */
  logic [7:0] age_s0, age_s1;
  logic       age_c0;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(8)) u_age (.a_i({1'b0, c1_amt_q}), .b_i(~c1_tt_q),
    .sum0_o(age_s0), .sum1_o(age_s1), .cout0_o(age_c0), .cout1_o(amt_ge_tt));

  logic [55:0] c2_sig;
  logic [12:0] c2_exp;
  logic [63:0] c2_int;
  logic        c2_g, c2_s;

  always_comb begin
    logic [63:0] norm;
    logic [64:0] rsh;
    norm   = c1_val_q << lz64;
    rsh    = {c1_val_q, 1'b0} >> c1_amt_q;
    c2_int = 64'd0;
    c2_g   = 1'b0;
    c2_s   = 1'b0;
    if (c1_i2f_q || c1_s2d_q) begin
      c2_sig = {norm[63:9], |norm[8:0]};
      c2_exp = s2d_e;
    end else if (c1_d2s_q) begin
      // {sig,000} >> amt ; shifted-out bits nonzero iff tz(sig) + 3 < amt
      c2_sig    = rsh[64:9];
      c2_sig[0] = rsh[9] | c1_big_q | amt_ge_tt;
      c2_exp    = c1_exp_q;
    end else begin
      c2_sig = 56'd0;
      c2_exp = c1_exp_q;
      if (c1_ltm1_q) begin
        c2_s = !c1_zero_q;
      end else if (!c1_gt63_q) begin
        // e in [-1, 63]: int = F >> (63-e), guard = next bit, sticky iff tz(F)+2 <= 63-e
        c2_int = rsh[64:1];
        c2_g   = rsh[0];
        c2_s   = !c1_zero_q && amt_ge_tt;
      end
    end
  end

  // ---- Stage-2 registers ----
  logic [55:0] c2_sig_q;
  logic [12:0] c2_exp_q;
  logic [63:0] c2_int_q;
  logic        c2_g_q, c2_s_q, c2_gt63_q;
  logic        c2_f2i_q, c2_sgn_q, c2_64_q, c2_rsp_q, c2_i2f_q;
  logic        c2_sign_q, c2_zero_q, c2_inf_q, c2_nan_q, c2_snan_q;
  logic [2:0]  c2_rm_q;

  always_ff @(posedge clk_i) begin
    if (c2_en_i) begin
      c2_sig_q  <= c2_sig;
      c2_exp_q  <= c2_exp;
      c2_int_q  <= c2_int;
      c2_g_q    <= c2_g;
      c2_s_q    <= c2_s;
      c2_gt63_q <= c1_gt63_q;
      c2_f2i_q  <= c1_f2i_q;
      c2_sgn_q  <= c1_sgn_q;
      c2_64_q   <= c1_64_q;
      c2_rsp_q  <= c1_d2s_q || (c1_i2f_q && c1_sp_q);   // rounding target is SP
      c2_i2f_q  <= c1_i2f_q;
      c2_sign_q <= c1_sign_q;
      c2_zero_q <= c1_zero_q;
      c2_inf_q  <= c1_inf_q;
      c2_nan_q  <= c1_nan_q;
      c2_snan_q <= c1_snan_q;
      c2_rm_q   <= c1_rm_q;
    end
  end

  // ==========================================================================
  // C3
  // ==========================================================================
  logic [63:0] rnd_data;
  logic [4:0]  rnd_flg;
  vela_fp_rounder u_rnd (
    .sign_i   (c2_sign_q),
    .exp_i    (c2_exp_q),
    .sig_i    (c2_sig_q),
    .is_sp_i  (c2_rsp_q),
    .rm_i     (c2_rm_q),
    .data_o   (rnd_data),
    .fflags_o (rnd_flg)
  );

  // Float -> Int: int+1 and -int from two parallel prefix incrementers
  logic [63:0] i_inc, i_neg;
  logic        i_all1;
  /* verilator lint_off UNUSED */
  logic [63:0] i_u0, i_u1;
  logic [1:0]  i_uc;
  logic        i_uc2;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(64)) u_iinc (.a_i(c2_int_q), .b_i(64'd0),
    .sum0_o(i_u0), .sum1_o(i_inc), .cout0_o(i_uc[0]), .cout1_o(i_all1));
  vela_ks_adder #(.WIDTH(64)) u_ineg2 (.a_i(~c2_int_q), .b_i(64'd0),
    .sum0_o(i_u1), .sum1_o(i_neg), .cout0_o(i_uc[1]), .cout1_o(i_uc2));

  function automatic logic round_up(
    input logic [2:0] rm, input logic sign, input logic lsb, input logic g, input logic st
  );
    case (rm)
      3'b000:  round_up = g & (lsb | st);
      3'b001:  round_up = 1'b0;
      3'b010:  round_up = sign & (g | st);
      3'b011:  round_up = ~sign & (g | st);
      3'b100:  round_up = g;
      default: round_up = g & (lsb | st);
    endcase
  endfunction

  logic [63:0] f2i_data;
  logic [4:0]  f2i_flg;
  always_comb begin
    logic [63:0] max_pos, min_neg, v;
    logic        rup, inx, ovf;
    logic        hi32_nz, hi33_nz, lo63_nz, lo31_nz, lo63_1, lo31_1, lo32_1;
    max_pos = c2_64_q ? (c2_sgn_q ? 64'h7FFF_FFFF_FFFF_FFFF : 64'hFFFF_FFFF_FFFF_FFFF)
                      : (c2_sgn_q ? 64'h0000_0000_7FFF_FFFF : 64'h0000_0000_FFFF_FFFF);
    min_neg = c2_sgn_q ? (c2_64_q ? 64'h8000_0000_0000_0000 : 64'hFFFF_FFFF_8000_0000) : 64'd0;
    rup     = round_up(c2_rm_q, c2_sign_q, c2_int_q[0], c2_g_q, c2_s_q);
    inx     = c2_g_q | c2_s_q;
    hi32_nz = |c2_int_q[63:32];
    hi33_nz = |c2_int_q[63:31];
    lo63_nz = |c2_int_q[62:0];
    lo31_nz = |c2_int_q[30:0];
    lo63_1  = &c2_int_q[62:0];
    lo31_1  = &c2_int_q[30:0];
    lo32_1  = &c2_int_q[31:0];
    ovf     = 1'b0;
    v       = 64'd0;
    if (c2_nan_q) begin
      ovf = 1'b1;
      v   = max_pos;
    end else if (c2_inf_q || c2_gt63_q) begin
      ovf = 1'b1;
      v   = c2_sign_q ? min_neg : max_pos;
    end else if (c2_sign_q) begin
      if ((c2_int_q == 64'd0) && !rup) begin
        v = 64'd0;
      end else if (!c2_sgn_q) begin
        ovf = 1'b1;
        v   = 64'd0;
      end else if (c2_64_q ? (c2_int_q[63] && (lo63_nz || rup))
                           : (hi32_nz || (c2_int_q[31] && (lo31_nz || rup)))) begin
        ovf = 1'b1;
        v   = min_neg;
      end else begin
        v = rup ? ~c2_int_q : i_neg;
      end
    end else begin
      if (c2_64_q ? (c2_sgn_q ? (c2_int_q[63] || (lo63_1 && rup)) : (i_all1 && rup))
                  : (c2_sgn_q ? (hi33_nz || (lo31_1 && rup)) : (hi32_nz || (lo32_1 && rup)))) begin
        ovf = 1'b1;
        v   = max_pos;
      end else begin
        v = rup ? i_inc : c2_int_q;
      end
    end
    f2i_flg  = ovf ? 5'b10000 : (inx ? 5'b00001 : 5'd0);
    f2i_data = c2_64_q ? v : {{32{v[31]}}, v[31:0]};
  end

  always_comb begin
    if (c2_f2i_q) begin
      data_o   = f2i_data;
      fflags_o = f2i_flg;
    end else if (c2_nan_q) begin
      data_o   = c2_rsp_q ? {32'hFFFF_FFFF, 32'h7FC0_0000} : 64'h7FF8_0000_0000_0000;
      fflags_o = c2_snan_q ? 5'b10000 : 5'd0;
    end else if (c2_inf_q) begin
      data_o   = c2_rsp_q ? {32'hFFFF_FFFF, c2_sign_q, 31'h7F80_0000} : {c2_sign_q, 63'h7FF0_0000_0000_0000};
      fflags_o = 5'd0;
    end else if (c2_zero_q) begin
      data_o   = c2_rsp_q ? {32'hFFFF_FFFF, (c2_sign_q && !c2_i2f_q), 31'd0} : {(c2_sign_q && !c2_i2f_q), 63'd0};
      fflags_o = 5'd0;
    end else begin
      data_o   = rnd_data;
      fflags_o = rnd_flg;
    end
  end

endmodule

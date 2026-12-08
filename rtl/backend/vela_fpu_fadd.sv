// SPDX-License-Identifier: MIT
// Vela-RV64 3-Stage Dual-Path (Far / Close) Floating-Point Adder (RV64FD, FPU0)
//
//   FADD.{S,D} / FSUB.{S,D}, 1.0 op/cyc, latency 3 (vs 5 through the FMA pipe).
//
//   A1 : unpack-lite, compound exponent difference straight from the biased fields (ea-eb and
//        eb-ea from ONE KS adder), operand swap, alignment sticky via early (tz+4) KS
//        compare, special cases.                                              [issue cycle]
//   A2 : FAR  (effective add, or effective sub with |ea-eb| >= 2):
//          56b alignment shifter {Y,G,R,S} + sticky jam, 56b compound KS add/sub,
//          1-bit normalization (carry -> >>1, lost MSB -> <<1)
//        CLOSE (effective sub with |ea-eb| <= 1; Y pre-shifted by at most 1 bit):
//          54b compound subtract -> |x| = T1 or ~T0 (no negation adder), barrier tree LZC
//          (min(lz, ex - emin)) for massive cancellation / subnormal results.
//   A3 : FAR + close(lz==0, d==1) -> shared rounder; CLOSE otherwise is EXACT -> 54b
//        normalize shift + pack (no rounding); special/zero override.
//   Additions never underflow inexactly, so FADD raises UF = 0 by construction.

`timescale 1ns/1ps

module vela_fpu_fadd (
  input  logic        clk_i,
  input  logic        a1_en_i,
  input  logic        a2_en_i,
  input  logic        is_sp_i,
  input  logic [2:0]  rm_i,
  input  logic        is_sub_i,
  input  logic [63:0] a_i,
  input  logic [63:0] b_i,
  output logic [63:0] data_o,    // A3 result (combinational from stage-2 registers)
  output logic [4:0]  fflags_o
);
  // ==========================================================================
  // A1
  // ==========================================================================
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

  logic sb_eff, eff_sub_c;
  assign sb_eff    = ub_sign ^ is_sub_i;
  assign eff_sub_c = ua_sign ^ sb_eff;

  // Compound exponent difference straight from the raw (biased, subnormal->1) fields — the
  // bias cancels, so the unbiasing adders are off this path: sum1 = ea - eb, ~sum0 = eb - ea
  logic [11:0] dif0, dif1;
  /* verilator lint_off UNUSED */
  logic        dif_c0, dif_c1;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(12)) u_ediff (.a_i({1'b0, ua_efld}), .b_i(~{1'b0, ub_efld}),
    .sum0_o(dif0), .sum1_o(dif1), .cout0_o(dif_c0), .cout1_o(dif_c1));

  // Trailing-zero counts of both significands (swap-independent, parallel to the subtract)
  logic [52:0] a_rev, b_rev;
  logic [5:0]  a_tz, b_tz;
  /* verilator lint_off UNUSED */
  logic        a_tzz, b_tzz;
  /* verilator lint_on UNUSED */
  always_comb begin
    for (int i = 0; i < 53; i++) begin
      a_rev[i] = ua_sig[52 - i];
      b_rev[i] = ub_sig[52 - i];
    end
  end
  vela_lzc #(.WIDTH(53), .CNT_W(6)) u_tz_a (.in_i(a_rev), .cnt_o(a_tz), .zero_o(a_tzz));
  vela_lzc #(.WIDTH(53), .CNT_W(6)) u_tz_b (.in_i(b_rev), .cnt_o(b_tz), .zero_o(b_tzz));

  // Alignment sticky threshold t4 = tz + 4 (early, per operand): sticky <=> d >= t4
  logic [6:0] a_t4, b_t4;
  assign a_t4 = {1'b0, a_tz} + 7'd4;
  assign b_t4 = {1'b0, b_tz} + 7'd4;

  // d[5:0] >= t4 via a 7-bit Kogge-Stone carry-out (both swap orders, selected late)
  logic [5:0]  d_pos;
  logic [6:0]  t4_sel;
  logic        d_ge_t4;
  /* verilator lint_off UNUSED */
  logic [6:0]  dge_s0, dge_s1;
  logic        dge_c0;
  /* verilator lint_on UNUSED */
  assign d_pos  = !dif1[11] ? dif1[5:0] : ~dif0[5:0];
  assign t4_sel = !dif1[11] ? b_t4 : a_t4;
  vela_ks_adder #(.WIDTH(7)) u_dge (.a_i({1'b0, d_pos}), .b_i(~t4_sel),
    .sum0_o(dge_s0), .sum1_o(dge_s1), .cout0_o(dge_c0), .cout1_o(d_ge_t4));

  logic [52:0] xs_c, ys_c;   // swapped significands (Y not yet aligned)
  logic [5:0]  sh_c;
  logic        stk_c;
  logic [12:0] ex_c;
  logic [10:0] efx_c;     // exponent field of the larger operand (headroom = efx - 1)
  logic        sx_c, far_c, d1_c;
  logic        spec_v_c;
  logic [63:0] spec_data_c;
  logic [4:0]  spec_flg_c;

  always_comb begin
    logic        a_ge;
    logic [11:0] d;
    logic [52:0] ysig;
    logic        yzero;
    logic [5:0]  sh;
    logic        sticky;
    logic        zs;

    a_ge = !dif1[11];
    d    = a_ge ? dif1 : ~dif0;
    ex_c = a_ge ? ua_exp : ub_exp;
    sx_c = a_ge ? ua_sign : sb_eff;
    ysig = a_ge ? ub_sig : ua_sig;
    yzero = a_ge ? b_tzz : a_tzz;
    xs_c = a_ge ? ua_sig : ub_sig;
    ys_c = ysig;
    sh   = (d[11:6] != 6'd0) ? 6'd63 : d[5:0];
    sh_c = sh;
    // bits of {Y,000} shifted out below bit 0 are nonzero iff tz(Y) + 3 < d  (d >= t4)
    sticky = !yzero && ((d[11:6] != 6'd0) || d_ge_t4);
    stk_c  = sticky;
    d1_c    = (d == 12'd1);
    far_c   = !eff_sub_c || !((d == 12'd0) || (d == 12'd1));
    efx_c   = a_ge ? ua_efld : ub_efld;

    // Special cases
    spec_v_c    = 1'b0;
    spec_data_c = 64'd0;
    spec_flg_c  = 5'd0;
    zs          = (ua_sign == sb_eff) ? ua_sign : (rm_i == 3'b010);
    if (ua_nan || ub_nan || (ua_inf && ub_inf && eff_sub_c)) begin
      spec_v_c    = 1'b1;
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, 32'h7FC0_0000} : 64'h7FF8_0000_0000_0000;
      spec_flg_c  = (ua_snan || ub_snan || (ua_inf && ub_inf && eff_sub_c)) ? 5'b10000 : 5'd0;
    end else if (ua_inf || ub_inf) begin
      spec_v_c    = 1'b1;
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, (ua_inf ? ua_sign : sb_eff), 31'h7F80_0000}
                            : {(ua_inf ? ua_sign : sb_eff), 63'h7FF0_0000_0000_0000};
    end else if (ua_zero && ub_zero) begin
      spec_v_c    = 1'b1;
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, zs, 31'd0} : {zs, 63'd0};
    end
  end

  // ---- Stage-1 registers ----
  logic [52:0] a1_xs_q, a1_ys_q;
  logic [5:0]  a1_sh_q;
  logic        a1_stk_q;
  logic [12:0] a1_ex_q;
  logic [10:0] a1_efx_q;
  logic        a1_sx_q, a1_far_q, a1_d1_q, a1_eff_sub_q;
  logic        a1_spec_v_q;
  logic [63:0] a1_spec_data_q;
  logic [4:0]  a1_spec_flg_q;
  logic        a1_sp_q;
  logic [2:0]  a1_rm_q;

  always_ff @(posedge clk_i) begin
    if (a1_en_i) begin
      a1_xs_q        <= xs_c;
      a1_ys_q        <= ys_c;
      a1_sh_q        <= sh_c;
      a1_stk_q       <= stk_c;
      a1_ex_q        <= ex_c;
      a1_efx_q       <= efx_c;
      a1_sx_q        <= sx_c;
      a1_far_q       <= far_c;
      a1_d1_q        <= d1_c;
      a1_eff_sub_q   <= eff_sub_c;
      a1_spec_v_q    <= spec_v_c;
      a1_spec_data_q <= spec_data_c;
      a1_spec_flg_q  <= spec_flg_c;
      a1_sp_q        <= is_sp_i;
      a1_rm_q        <= rm_i;
    end
  end

  // ==========================================================================
  // A2
  // ==========================================================================
  // FAR: alignment shifter (moved from A1 to balance stages) + sticky jam
  logic [55:0] a1_xf, a1_yf;
  logic [53:0] cl_y;
  always_comb begin
    a1_xf    = {a1_xs_q, 3'b000};
    a1_yf    = {a1_ys_q, 3'b000} >> a1_sh_q;
    a1_yf[0] = a1_yf[0] | a1_stk_q;
    cl_y     = a1_d1_q ? {1'b0, a1_ys_q} : {a1_ys_q, 1'b0};   // CLOSE: 1-bit pre-shift only
  end

  // FAR: 56b compound add/sub
  logic [55:0] far_s0, far_s1;
  logic        far_c0, far_c1;
  vela_ks_adder #(.WIDTH(56)) u_far (
    .a_i(a1_xf), .b_i(a1_eff_sub_q ? ~a1_yf : a1_yf),
    .sum0_o(far_s0), .sum1_o(far_s1), .cout0_o(far_c0), .cout1_o(far_c1));

  // CLOSE: 54b compound subtract on the top 54 bits (no sticky can exist for d <= 1)
  logic [53:0] cl_t0, cl_t1;
  /* verilator lint_off UNUSED */
  logic        cl_c0;
  /* verilator lint_on UNUSED */
  logic        cl_c1;
  vela_ks_adder #(.WIDTH(54)) u_close (
    .a_i({a1_xs_q, 1'b0}), .b_i(~cl_y),
    .sum0_o(cl_t0), .sum1_o(cl_t1), .cout0_o(cl_c0), .cout1_o(cl_c1));

  // Exponent neighbours (ex+1 / ex-1) and the close-path biased exponent
  logic [12:0] ex_p1, ex_m1, ex_b;
  /* verilator lint_off UNUSED */
  logic [12:0] exu0, exu1, exu2;
  logic [5:0]  exuc;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(13)) u_exp1 (.a_i(a1_ex_q), .b_i(13'd0),
    .sum0_o(exu0), .sum1_o(ex_p1), .cout0_o(exuc[0]), .cout1_o(exuc[1]));
  vela_ks_adder #(.WIDTH(13)) u_exm1 (.a_i(a1_ex_q), .b_i(13'h1FFF),
    .sum0_o(ex_m1), .sum1_o(exu1), .cout0_o(exuc[2]), .cout1_o(exuc[3]));
  vela_ks_adder #(.WIDTH(13)) u_exb (.a_i(a1_ex_q), .b_i(a1_sp_q ? 13'd127 : 13'd1023),
    .sum0_o(ex_b), .sum1_o(exu2), .cout0_o(exuc[4]), .cout1_o(exuc[5]));

  logic [55:0] a2_sig_c;    // FAR: rounder input / CLOSE: {mag54, 2'b00}
  logic [12:0] a2_exp_c;
  logic        a2_sign_c, a2_rnd_c, a2_zero_c;
  logic [5:0]  a2_lz_c;
  logic [53:0] cl_mag;
  logic [53:0] cl_bar;
  logic [5:0]  cl_lz;
  /* verilator lint_off UNUSED */
  logic        cl_lzz;
  /* verilator lint_on UNUSED */

  always_comb begin
    cl_mag = cl_c1 ? cl_t1 : ~cl_t0;
    for (int k = 0; k < 54; k++) begin
      // barrier at bit 53 - headroom, headroom = ex - emin = efx - 1
      cl_bar[k] = (a1_efx_q == (11'd54 - k[10:0]));
    end
  end

  vela_lzc #(.WIDTH(54), .CNT_W(6)) u_cl_lzc (.in_i(cl_mag | cl_bar), .cnt_o(cl_lz), .zero_o(cl_lzz));

  always_comb begin
    logic [55:0] fs;
    logic        fc;
    fs = a1_eff_sub_q ? far_s1 : far_s0;
    fc = a1_eff_sub_q ? far_c1 : far_c0;
    a2_lz_c   = cl_lz;
    a2_zero_c = 1'b0;
    if (a1_far_q) begin
      a2_sign_c = a1_sx_q;
      a2_rnd_c  = 1'b1;
      if (!a1_eff_sub_q && fc) begin
        a2_sig_c = {1'b1, fs[55:2], fs[1] | fs[0]};
        a2_exp_c = ex_p1;
      end else if (a1_eff_sub_q && !fs[55]) begin
        a2_sig_c = {fs[54:0], 1'b0};
        a2_exp_c = ex_m1;
      end else begin
        a2_sig_c = fs;
        a2_exp_c = a1_ex_q;
      end
    end else begin
      a2_sign_c = cl_c1 ? a1_sx_q : ~a1_sx_q;
      a2_sig_c  = {cl_mag, 2'b00};
      a2_exp_c  = ex_b;                      // close path keeps the biased exponent (exact pack)
      a2_rnd_c  = a1_d1_q && (cl_lz == 6'd0) && cl_mag[53];
      a2_zero_c = (cl_mag == 54'd0);
    end
  end

  // ---- Stage-2 registers ----
  logic [55:0] a2_sig_q;
  logic [12:0] a2_exp_q, a2_ex_q;
  logic        a2_far_q, a2_sign_q, a2_rnd_q, a2_zero_q;
  logic [5:0]  a2_lz_q;
  logic        a2_spec_v_q;
  logic [63:0] a2_spec_data_q;
  logic [4:0]  a2_spec_flg_q;
  logic        a2_sp_q;
  logic [2:0]  a2_rm_q;

  always_ff @(posedge clk_i) begin
    if (a2_en_i) begin
      a2_sig_q       <= a2_sig_c;
      a2_exp_q       <= a2_exp_c;
      a2_ex_q        <= a1_ex_q;
      a2_far_q       <= a1_far_q;
      a2_sign_q      <= a2_sign_c;
      a2_rnd_q       <= a2_rnd_c;
      a2_zero_q      <= a2_zero_c;
      a2_lz_q        <= a2_lz_c;
      a2_spec_v_q    <= a1_spec_v_q;
      a2_spec_data_q <= a1_spec_data_q;
      a2_spec_flg_q  <= a1_spec_flg_q;
      a2_sp_q        <= a1_sp_q;
      a2_rm_q        <= a1_rm_q;
    end
  end

  // ==========================================================================
  // A3 : rounder (FAR, CLOSE d=1 & lz=0) || exact CLOSE normalize + pack
  // ==========================================================================
  logic [63:0] rnd_data;
  logic [4:0]  rnd_flg;

  vela_fp_rounder u_rnd (
    .sign_i   (a2_sign_q),
    .exp_i    (a2_far_q ? a2_exp_q : a2_ex_q),
    .sig_i    (a2_sig_q),
    .is_sp_i  (a2_sp_q),
    .rm_i     (a2_rm_q),
    .data_o   (rnd_data),
    .fflags_o (rnd_flg)
  );

  // Exact close-path result: field = hidden ? (ex + bias - lz) : 0
  /* verilator lint_off UNUSED */
  logic [12:0] cl_fld;
  logic [12:0] cl_fu;
  logic [1:0]  cl_fc;
  logic [53:0] cl_norm;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(13)) u_cl_fld (.a_i(a2_exp_q), .b_i(~{7'd0, a2_lz_q}),
    .sum0_o(cl_fu), .sum1_o(cl_fld), .cout0_o(cl_fc[0]), .cout1_o(cl_fc[1]));

  always_comb begin
    logic [10:0] fld;
    logic        zs;
    cl_norm = a2_sig_q[55:2] << a2_lz_q;
    fld     = cl_norm[53] ? cl_fld[10:0] : 11'd0;
    zs      = (a2_rm_q == 3'b010);
    if (a2_spec_v_q) begin
      data_o   = a2_spec_data_q;
      fflags_o = a2_spec_flg_q;
    end else if (a2_zero_q) begin
      data_o   = a2_sp_q ? {32'hFFFF_FFFF, zs, 31'd0} : {zs, 63'd0};
      fflags_o = 5'd0;
    end else if (a2_far_q || a2_rnd_q) begin
      data_o   = rnd_data;
      fflags_o = rnd_flg;
    end else begin
      data_o   = a2_sp_q ? {32'hFFFF_FFFF, a2_sign_q, fld[7:0], cl_norm[52:30]}
                         : {a2_sign_q, fld, cl_norm[52:1]};
      fflags_o = 5'd0;
    end
  end

endmodule

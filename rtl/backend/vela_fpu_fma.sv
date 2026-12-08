// SPDX-License-Identifier: MIT
// Vela-RV64 5-Stage Pipelined Fused Multiply-Add Datapath (RV64FD, FPU0)
//
//   FMADD/FMSUB/FNMSUB/FNMADD + FMUL (addend = signed zero), 1.0 op/cyc, latency 5.
//   Control (valid / branch masks / ROB metadata) lives in vela_fpu64; this module only
//   holds the datapath pipeline registers, advanced by sN_en_i.
//
// Datapath frame (W = 163 = 3p+4 bits, p = 53, SP shares the DP frame left-aligned):
//   P_f = (sa*sb) << 2 occupies frame bits [107:2]; frame bit k weighs 2^(e_anchor-106+k).
//   The addend significand starts at [162:110] and is shifted right by
//   s = ep + 56 - ec (ep = ea + eb), clamped to [0,163]:
//     s <= 0   : addend-dominant  -> product collapses to a sticky at frame bit 0
//     s >= 163 : addend below frame -> addend collapses to sticky (OR-ed into rounding sticky)
//   Unnormalized subnormal inputs are used directly (no input LZC); a full-width LZC with a
//   one-hot "barrier" at bit (162 - headroom) yields min(lz, headroom), which normalizes
//   normal results and denormalizes subnormal ones in a single left shift.
//
//   F1 : unpack-lite, exponent CSA+KS straight from the biased fields, Radix-4 Booth
//        (27 PP + const) -> CSA 28->6, alignment distance        [issue cycle]
//   F2 : 163b addend alignment shift + complement, CSA {6 product rows, addend low 110b}
//        -> 2 rows; addend-high incrementer, addend sticky (KS compare), barrier decode
//   F3 : 110b compound Kogge-Stone (x+y, x+y+1) + carry-out lemma + carry-select upper
//        53b -> |result| without a negation adder (T1 or ~T0)
//   F4 : tree LZC(|mag| | barrier) & tree TZC, 163b normalize shift, sticky via TZC compare
//   F5 : shared fixed-position rounder (prefix incrementer) + special-case override

`timescale 1ns/1ps

module vela_fpu_fma (
  input  logic        clk_i,
  input  logic        s1_en_i,
  input  logic        s2_en_i,
  input  logic        s3_en_i,
  input  logic        s4_en_i,
  input  logic        is_sp_i,
  input  logic [2:0]  rm_i,
  input  logic        is_mul_i,    // FMUL: c := (sa ^ sb) 0.0
  input  logic        neg_prod_i,  // FNMSUB / FNMADD
  input  logic        neg_add_i,   // FMSUB  / FNMADD
  input  logic [63:0] a_i,
  input  logic [63:0] b_i,
  input  logic [63:0] c_i,
  output logic [63:0] data_o,      // F5 result (combinational from stage-4 registers)
  output logic [4:0]  fflags_o
);
  localparam int W  = 163;
  localparam int LW = 110;               // low (product) region of the frame
  localparam int HW = W - LW;            // 53-bit high region (addend only)

  // ==========================================================================
  // F1 : Unpack, specials, exponents, Booth front-end, addend alignment
  // ==========================================================================
  /* verilator lint_off UNUSED */
  logic               ua_sign, ub_sign, uc_sign;
  logic [10:0]        ua_efld, ub_efld, uc_efld;
  logic signed [12:0] ua_exp, ub_exp, uc_exp;
  logic [52:0]        ua_sig, ub_sig, uc_sig;
  logic               ua_zero, ub_zero, uc_zero, ua_sub, ub_sub, uc_sub;
  logic               ua_inf, ub_inf, uc_inf, ua_nan, ub_nan, uc_nan;
  logic               ua_snan, ub_snan, uc_snan;
  logic [31:0]        ua_r32, ub_r32, uc_r32;
  /* verilator lint_on UNUSED */

  vela_fp_unpack u_unp_a (.raw_i(a_i), .is_sp_i(is_sp_i), .sign_o(ua_sign), .efld_o(ua_efld),
    .exp_o(ua_exp), .sig_o(ua_sig), .is_zero_o(ua_zero), .is_sub_o(ua_sub), .is_inf_o(ua_inf),
    .is_nan_o(ua_nan), .is_snan_o(ua_snan), .raw32_o(ua_r32));
  vela_fp_unpack u_unp_b (.raw_i(b_i), .is_sp_i(is_sp_i), .sign_o(ub_sign), .efld_o(ub_efld),
    .exp_o(ub_exp), .sig_o(ub_sig), .is_zero_o(ub_zero), .is_sub_o(ub_sub), .is_inf_o(ub_inf),
    .is_nan_o(ub_nan), .is_snan_o(ub_snan), .raw32_o(ub_r32));
  vela_fp_unpack u_unp_c (.raw_i(c_i), .is_sp_i(is_sp_i), .sign_o(uc_sign), .efld_o(uc_efld),
    .exp_o(uc_exp), .sig_o(uc_sig), .is_zero_o(uc_zero), .is_sub_o(uc_sub), .is_inf_o(uc_inf),
    .is_nan_o(uc_nan), .is_snan_o(uc_snan), .raw32_o(uc_r32));

  // Addend selection (FMUL -> exact signed zero)
  logic               c_sign, c_zero, c_inf, c_nan, c_snan;
  logic signed [12:0] c_exp;
  logic [52:0]        c_sig;
  logic signed [12:0] emin;

  always_comb begin
    emin = is_sp_i ? -13'sd126 : -13'sd1022;
    if (is_mul_i) begin
      c_sign = ua_sign ^ ub_sign;
      c_zero = 1'b1;
      c_inf  = 1'b0;
      c_nan  = 1'b0;
      c_snan = 1'b0;
      c_exp  = emin;
      c_sig  = 53'd0;
    end else begin
      c_sign = uc_sign;
      c_zero = uc_zero;
      c_inf  = uc_inf;
      c_nan  = uc_nan;
      c_snan = uc_snan;
      c_exp  = uc_exp;
      c_sig  = uc_sig;
    end
  end

  logic        p_sign_c, a_sign_c, eff_sub_c, p_zero_c;
  logic        spec_v_c;
  logic [63:0] spec_data_c;
  logic [4:0]  spec_flg_c;

  always_comb begin
    logic has_snan, has_nan, p_inv, p_inf, zsign;
    p_sign_c  = ua_sign ^ ub_sign ^ neg_prod_i;
    a_sign_c  = c_sign ^ neg_add_i;
    eff_sub_c = p_sign_c ^ a_sign_c;
    p_zero_c  = ua_zero | ub_zero;

    has_snan = ua_snan | ub_snan | c_snan;
    has_nan  = ua_nan  | ub_nan  | c_nan;
    p_inv    = (ua_zero & ub_inf) | (ua_inf & ub_zero);
    p_inf    = (ua_inf | ub_inf) & !p_inv;

    spec_v_c    = 1'b0;
    spec_data_c = 64'd0;
    spec_flg_c  = 5'd0;
    if (has_nan || p_inv) begin
      spec_v_c    = 1'b1;
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, 32'h7FC0_0000} : 64'h7FF8_0000_0000_0000;
      spec_flg_c  = (has_snan || p_inv) ? 5'b10000 : 5'd0;
    end else if (p_inf && c_inf && eff_sub_c) begin
      spec_v_c    = 1'b1;
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, 32'h7FC0_0000} : 64'h7FF8_0000_0000_0000;
      spec_flg_c  = 5'b10000;
    end else if (p_inf) begin
      spec_v_c    = 1'b1;
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, p_sign_c, 31'h7F80_0000} : {p_sign_c, 63'h7FF0_0000_0000_0000};
    end else if (c_inf) begin
      spec_v_c    = 1'b1;
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, a_sign_c, 31'h7F80_0000} : {a_sign_c, 63'h7FF0_0000_0000_0000};
    end else if (p_zero_c && c_zero) begin
      spec_v_c    = 1'b1;
      zsign       = (p_sign_c == a_sign_c) ? p_sign_c : (rm_i == 3'b010);
      spec_data_c = is_sp_i ? {32'hFFFF_FFFF, zsign, 31'd0} : {zsign, 63'd0};
    end
  end

  // ---- Exponent arithmetic (CSA + KS) straight from the biased fields f = e + bias ----
  // (the unbiasing adders of the unpackers are kept off the alignment path)
  // s     = ea + eb - ec + 56 = fa + fb - fc + 56 - bias
  // etop_n = ea + eb + 56     = fa + fb + 56 - 2*bias
  // hr_n  = etop_n - emin     = fa + fb + 55 - bias          (emin = 1 - bias)
  // ec_hr = ec - emin         = fc - 1
  logic [12:0] s_c, etop_n_c, hr_n_c, ec_hr_c;

  function automatic logic [25:0] csa13x3(input logic [12:0] x, input logic [12:0] y, input logic [12:0] z);
    logic [12:0] sm, cy;
    sm = x ^ y ^ z;
    cy = ((x & y) | (x & z) | (y & z)) << 1;
    return {cy, sm};
  endfunction

  /* verilator lint_off UNUSED */
  logic [12:0] ks_u0, ks_u1, ks_u2, ks_u3;
  logic [7:0]  ks_cu;
  /* verilator lint_on UNUSED */
  logic [25:0] cs_s1, cs_s2, cs_t1, cs_h1, cs_h2;

  logic [12:0] fa13, fb13, fc13, bias13;
  always_comb begin
    fa13   = {2'b00, ua_efld};
    fb13   = {2'b00, ub_efld};
    fc13   = is_mul_i ? 13'd1 : {2'b00, uc_efld};
    bias13 = is_sp_i ? 13'd127 : 13'd1023;
    cs_s1  = csa13x3(fa13, fb13, ~fc13);
    cs_s2  = csa13x3(cs_s1[12:0], cs_s1[25:13], 13'd57 - bias13);   // +56 +1 (two's complement of fc)
    cs_t1  = csa13x3(fa13, fb13, 13'd56 - (bias13 << 1));
    cs_h1  = csa13x3(fa13, fb13, 13'd55 - bias13);
    cs_h2  = cs_h1;
  end

  vela_ks_adder #(.WIDTH(13)) u_ks_s (.a_i(cs_s2[12:0]), .b_i(cs_s2[25:13]),
    .sum0_o(s_c), .sum1_o(ks_u0), .cout0_o(ks_cu[0]), .cout1_o(ks_cu[1]));
  vela_ks_adder #(.WIDTH(13)) u_ks_t (.a_i(cs_t1[12:0]), .b_i(cs_t1[25:13]),
    .sum0_o(etop_n_c), .sum1_o(ks_u1), .cout0_o(ks_cu[2]), .cout1_o(ks_cu[3]));
  vela_ks_adder #(.WIDTH(13)) u_ks_h (.a_i(cs_h2[12:0]), .b_i(cs_h2[25:13]),
    .sum0_o(hr_n_c), .sum1_o(ks_u2), .cout0_o(ks_cu[4]), .cout1_o(ks_cu[5]));
  vela_ks_adder #(.WIDTH(13)) u_ks_e (.a_i(fc13), .b_i(13'h1FFF),
    .sum0_o(ec_hr_c), .sum1_o(ks_u3), .cout0_o(ks_cu[6]), .cout1_o(ks_cu[7]));

  // ---- Case classification & addend alignment ----
  logic         cdom_c, ptiny_c, big_c;
  logic [12:0]  etop_c;
  logic [7:0]   hr_c;       // clamped headroom (>= 163 -> 163 means "no barrier")
  logic [7:0]   sh_c;       // addend alignment distance (shift itself happens in F2)

  always_comb begin
    logic         s_le0;
    logic [12:0]  hr;

    s_le0   = s_c[12] || (s_c == 13'd0);
    big_c   = !s_c[12] && ((s_c[11:8] != 4'd0) || (s_c[7:0] >= 8'd163));
    ptiny_c = c_zero && !p_zero_c && hr_n_c[12];
    cdom_c  = (!c_zero && !p_zero_c && s_le0) || (p_zero_c && !c_zero);

    if (cdom_c) begin
      etop_c = c_exp;
      hr     = ec_hr_c;
    end else if (ptiny_c) begin
      etop_c = emin;
      hr     = 13'd0;
    end else begin
      etop_c = etop_n_c;
      hr     = hr_n_c;
    end
    hr_c = (hr[12:8] != 5'd0 || hr[7:0] > 8'd162) ? 8'd163 : hr[7:0];

    if (cdom_c || s_le0)  sh_c = 8'd0;
    else if (big_c)       sh_c = 8'd163;
    else                  sh_c = s_c[7:0];
  end

  // Trailing-zero count of the addend significand (for the alignment sticky in F2)
  logic [5:0] c_tzc_c;
  /* verilator lint_off UNUSED */
  logic       c_tzc_zero;
  /* verilator lint_on UNUSED */
  logic [52:0] c_sig_rev;
  always_comb begin
    for (int i = 0; i < 53; i++) c_sig_rev[i] = c_sig[52 - i];
  end
  vela_lzc #(.WIDTH(53), .CNT_W(6)) u_c_tzc (.in_i(c_sig_rev), .cnt_o(c_tzc_c), .zero_o(c_tzc_zero));

  // Booth radix-4 multiplier front-end: 28 rows -> 6 rows
  logic [6*108-1:0] pp6_c;
  vela_booth_mul #(.N(53), .PW(108), .NOUT(6)) u_booth (
    .a_i    (ua_sig),
    .b_i    (ub_sig),
    .rows_o (pp6_c)
  );

  // ---- Stage-1 registers ----
  logic [6*108-1:0] s1_pp6_q;
  logic [52:0]      s1_csig_q;
  logic [7:0]       s1_sh_q;
  logic [7:0]       s1_c_t111_q;   // tz(c) + 111: addend sticky <=> s >= tz + 111
  /* verilator lint_off UNUSED */
  logic [12:0]      s1_s_q;
  /* verilator lint_on UNUSED */
  logic [12:0]      s1_etop_q;
  logic [7:0]       s1_hr_q;
  logic             s1_big_q, s1_cdom_q, s1_ptiny_q, s1_czero_q, s1_psticky_q;
  logic             s1_eff_sub_q, s1_psign_q, s1_asign_q;
  logic             s1_spec_v_q;
  logic [63:0]      s1_spec_data_q;
  logic [4:0]       s1_spec_flg_q;
  logic             s1_sp_q;
  logic [2:0]       s1_rm_q;

  always_ff @(posedge clk_i) begin
    if (s1_en_i) begin
      s1_pp6_q       <= pp6_c;
      s1_csig_q      <= c_sig;
      s1_sh_q        <= sh_c;
      s1_c_t111_q    <= {2'b00, c_tzc_c} + 8'd111;
      s1_s_q         <= s_c;
      s1_etop_q      <= etop_c;
      s1_hr_q        <= hr_c;
      s1_big_q       <= big_c;
      s1_cdom_q      <= cdom_c;
      s1_ptiny_q     <= ptiny_c;
      s1_czero_q     <= c_zero;
      s1_psticky_q   <= (cdom_c && !p_zero_c) || ptiny_c;  // nonzero product collapsed to sticky
      s1_eff_sub_q   <= eff_sub_c;
      s1_psign_q     <= p_sign_c;
      s1_asign_q     <= a_sign_c;
      s1_spec_v_q    <= spec_v_c;
      s1_spec_data_q <= spec_data_c;
      s1_spec_flg_q  <= spec_flg_c;
      s1_sp_q        <= is_sp_i;
      s1_rm_q        <= rm_i;
    end
  end

  // ==========================================================================
  // F2 : CSA merge (6 product rows + addend low) -> 2 rows, high incrementer, sticky
  // ==========================================================================
  // Addend bits shifted below frame bit 0 (110 < s < 163) are nonzero iff s >= tz(c) + 111
  logic       f2_s_ge_t;
  /* verilator lint_off UNUSED */
  logic [7:0] f2_ge_s0, f2_ge_s1;
  logic       f2_ge_c0;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(8)) u_f2_ge (.a_i(s1_s_q[7:0]), .b_i(~s1_c_t111_q),
    .sum0_o(f2_ge_s0), .sum1_o(f2_ge_s1), .cout0_o(f2_ge_c0), .cout1_o(f2_s_ge_t));

  // Addend alignment (moved from F1): 163b right shift + complement for effective subtraction
  logic [W-1:0] s1_cx;
  always_comb begin
    logic [W-1:0] c_al;
    c_al  = {s1_csig_q, {LW{1'b0}}} >> s1_sh_q;
    s1_cx = s1_eff_sub_q ? ~c_al : c_al;
  end

  logic [7*LW-1:0] f2_rows_c;
  logic [2*LW-1:0] f2_cs_c;
  logic            f2_sticky_c;
  logic [W-1:0]    f2_bar_c;

  always_comb begin
    logic        gate;
    gate = s1_cdom_q || s1_ptiny_q;
    for (int r = 0; r < 6; r++) begin
      f2_rows_c[r*LW +: LW] = gate ? {LW{1'b0}} : {s1_pp6_q[r*108 +: 108], 2'b00};
    end
    f2_rows_c[0] = s1_psticky_q;                 // collapsed product -> sticky at frame bit 0
    f2_rows_c[6*LW +: LW] = s1_cx[LW-1:0];

    f2_sticky_c = !s1_czero_q && !s1_cdom_q && !s1_ptiny_q && !s1_s_q[12] &&
                  (s1_big_q || f2_s_ge_t);

    for (int k = 0; k < W; k++) f2_bar_c[k] = ({1'b0, s1_hr_q} == (9'd162 - k[8:0]));
  end

  vela_csa_tree #(.N_IN(7), .N_OUT(2), .W(LW)) u_f2_tree (
    .rows_i (f2_rows_c),
    .rows_o (f2_cs_c)
  );

  logic [HW-1:0] f2_chi_inc_c;
  logic          f2_chi_all1_c;
  /* verilator lint_off UNUSED */
  logic [HW-1:0] f2_chi_u;
  logic          f2_chi_cu;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(HW)) u_f2_inc (
    .a_i(s1_cx[W-1:LW]), .b_i({HW{1'b0}}),
    .sum0_o(f2_chi_u), .sum1_o(f2_chi_inc_c), .cout0_o(f2_chi_cu), .cout1_o(f2_chi_all1_c));

  // ---- Stage-2 registers ----
  logic [2*LW-1:0] s2_cs_q;
  logic [HW-1:0]   s2_chi_q, s2_chi_inc_q;
  logic            s2_chi_all1_q, s2_clo_top_q;
  logic            s2_sticky_q, s2_eff_sub_q, s2_psign_q, s2_asign_q;
  logic [12:0]     s2_etop_q;
  logic [W-1:0]    s2_bar_q;
  logic            s2_spec_v_q;
  logic [63:0]     s2_spec_data_q;
  logic [4:0]      s2_spec_flg_q;
  logic            s2_sp_q;
  logic [2:0]      s2_rm_q;

  always_ff @(posedge clk_i) begin
    if (s2_en_i) begin
      s2_cs_q        <= f2_cs_c;
      s2_chi_q       <= s1_cx[W-1:LW];
      s2_chi_inc_q   <= f2_chi_inc_c;
      s2_chi_all1_q  <= f2_chi_all1_c;
      s2_clo_top_q   <= s1_cx[LW-1];
      s2_sticky_q    <= f2_sticky_c;
      s2_eff_sub_q   <= s1_eff_sub_q;
      s2_psign_q     <= s1_psign_q;
      s2_asign_q     <= s1_asign_q;
      s2_etop_q      <= s1_etop_q;
      s2_bar_q       <= f2_bar_c;
      s2_spec_v_q    <= s1_spec_v_q;
      s2_spec_data_q <= s1_spec_data_q;
      s2_spec_flg_q  <= s1_spec_flg_q;
      s2_sp_q        <= s1_sp_q;
      s2_rm_q        <= s1_rm_q;
    end
  end

  // ==========================================================================
  // F3 : 110b compound CPA + carry lemma + carry-select upper half + |x| select
  // ==========================================================================
  // Lemma: product part P_f < 2^(LW-1)  ==>  carry(Clo + P_f + cin) = Clo[LW-1] & ~R[LW-1],
  // independent of the modulo-2^LW wrap of the carry-save rows.
  logic [LW-1:0] f3_r0, f3_r1;
  /* verilator lint_off UNUSED */
  logic          f3_rc0, f3_rc1;
  /* verilator lint_on UNUSED */
  vela_ks_adder #(.WIDTH(LW)) u_f3_cpa (
    .a_i(s2_cs_q[0 +: LW]), .b_i(s2_cs_q[LW +: LW]),
    .sum0_o(f3_r0), .sum1_o(f3_r1), .cout0_o(f3_rc0), .cout1_o(f3_rc1));

  logic [W-1:0] f3_mag_c;
  logic         f3_sign_c;

  always_comb begin
    logic          c0, c1, cout_t1;
    logic [HW-1:0] u0, u1;
    logic [W-1:0]  t0, t1;
    c0      = s2_clo_top_q & ~f3_r0[LW-1];
    c1      = s2_clo_top_q & ~f3_r1[LW-1];
    u0      = c0 ? s2_chi_inc_q : s2_chi_q;
    u1      = c1 ? s2_chi_inc_q : s2_chi_q;
    cout_t1 = c1 & s2_chi_all1_q;
    t0      = {u0, f3_r0};
    t1      = {u1, f3_r1};
    if (!s2_eff_sub_q || s2_sticky_q) begin
      f3_mag_c  = t0;
      f3_sign_c = s2_psign_q;
    end else if (cout_t1) begin
      f3_mag_c  = t1;
      f3_sign_c = s2_psign_q;
    end else begin
      f3_mag_c  = ~t0;
      f3_sign_c = s2_asign_q;
    end
  end

  // ---- Stage-3 registers ----
  logic [W-1:0] s3_mag_q, s3_bar_q;
  logic         s3_sign_q, s3_sticky_q;
  logic [12:0]  s3_etop_q;
  logic         s3_spec_v_q;
  logic [63:0]  s3_spec_data_q;
  logic [4:0]   s3_spec_flg_q;
  logic         s3_sp_q;
  logic [2:0]   s3_rm_q;

  always_ff @(posedge clk_i) begin
    if (s3_en_i) begin
      s3_mag_q       <= f3_mag_c;
      s3_bar_q       <= s2_bar_q;
      s3_sign_q      <= f3_sign_c;
      s3_sticky_q    <= s2_sticky_q;
      s3_etop_q      <= s2_etop_q;
      s3_spec_v_q    <= s2_spec_v_q;
      s3_spec_data_q <= s2_spec_data_q;
      s3_spec_flg_q  <= s2_spec_flg_q;
      s3_sp_q        <= s2_sp_q;
      s3_rm_q        <= s2_rm_q;
    end
  end

  // ==========================================================================
  // F4 : barrier LZC + TZC, normalization shift, sticky, exponent
  // ==========================================================================
  logic [7:0]   f4_lz;
  /* verilator lint_off UNUSED */
  logic         f4_lz_zero;
  /* verilator lint_on UNUSED */
  logic [7:0]   f4_tz;
  logic         f4_zero;
  logic [W-1:0] f4_mag_rev;

  always_comb begin
    for (int i = 0; i < W; i++) f4_mag_rev[i] = s3_mag_q[W-1-i];
  end

  vela_lzc #(.WIDTH(W), .CNT_W(8)) u_f4_lzc (.in_i(s3_mag_q | s3_bar_q), .cnt_o(f4_lz), .zero_o(f4_lz_zero));
  vela_lzc #(.WIDTH(W), .CNT_W(8)) u_f4_tzc (.in_i(f4_mag_rev),          .cnt_o(f4_tz), .zero_o(f4_zero));

  logic [54:0]  f4_top_c;
  logic         f4_sticky_c;
  logic [12:0]  f4_exp_c;
  /* verilator lint_off UNUSED */
  logic [W-1:0] f4_norm;
  logic [8:0]   f4_tzl;
  logic [12:0]  f4_eu;
  logic [1:0]   f4_ec;
  logic [8:0]   f4_tzu;
  logic [1:0]   f4_tzc;
  /* verilator lint_on UNUSED */

  // tz + lz (9-bit) for the sticky test (bits landing below frame bit 108 after the shift)
  vela_ks_adder #(.WIDTH(9)) u_f4_tzl (.a_i({1'b0, f4_tz}), .b_i({1'b0, f4_lz}),
    .sum0_o(f4_tzl), .sum1_o(f4_tzu), .cout0_o(f4_tzc[0]), .cout1_o(f4_tzc[1]));
  // exp = etop - lz
  vela_ks_adder #(.WIDTH(13)) u_f4_exp (.a_i(s3_etop_q), .b_i(~{5'd0, f4_lz}),
    .sum0_o(f4_eu), .sum1_o(f4_exp_c), .cout0_o(f4_ec[0]), .cout1_o(f4_ec[1]));

  always_comb begin
    f4_norm     = s3_mag_q << f4_lz;
    f4_top_c    = f4_norm[W-1:W-55];
    f4_sticky_c = s3_sticky_q || (!f4_zero && (f4_tzl <= 9'd107));
  end

  // ---- Stage-4 registers ----
  logic [54:0]  s4_top_q;
  logic         s4_sticky_q, s4_zero_q, s4_sign_q;
  logic [12:0]  s4_exp_q;
  logic         s4_spec_v_q;
  logic [63:0]  s4_spec_data_q;
  logic [4:0]   s4_spec_flg_q;
  logic         s4_sp_q;
  logic [2:0]   s4_rm_q;

  always_ff @(posedge clk_i) begin
    if (s4_en_i) begin
      s4_top_q       <= f4_top_c;
      s4_sticky_q    <= f4_sticky_c;
      s4_zero_q      <= f4_zero && !s3_sticky_q;
      s4_sign_q      <= s3_sign_q;
      s4_exp_q       <= f4_exp_c;
      s4_spec_v_q    <= s3_spec_v_q;
      s4_spec_data_q <= s3_spec_data_q;
      s4_spec_flg_q  <= s3_spec_flg_q;
      s4_sp_q        <= s3_sp_q;
      s4_rm_q        <= s3_rm_q;
    end
  end

  // ==========================================================================
  // F5 : shared rounder + result select
  // ==========================================================================
  logic [63:0] rnd_data;
  logic [4:0]  rnd_flg;

  vela_fp_rounder u_rnd (
    .sign_i   (s4_sign_q),
    .exp_i    (s4_exp_q),
    .sig_i    ({s4_top_q, s4_sticky_q}),
    .is_sp_i  (s4_sp_q),
    .rm_i     (s4_rm_q),
    .data_o   (rnd_data),
    .fflags_o (rnd_flg)
  );

  always_comb begin
    logic zs;
    zs = (s4_rm_q == 3'b010);
    if (s4_spec_v_q) begin
      data_o   = s4_spec_data_q;
      fflags_o = s4_spec_flg_q;
    end else if (s4_zero_q) begin
      data_o   = s4_sp_q ? {32'hFFFF_FFFF, zs, 31'd0} : {zs, 63'd0};
      fflags_o = 5'd0;
    end else begin
      data_o   = rnd_data;
      fflags_o = rnd_flg;
    end
  end

endmodule

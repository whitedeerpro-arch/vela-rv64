// SPDX-License-Identifier: MIT
// Vela-RV64 4-Stage Pipelined IEEE-754-2008 FP32 Vector Lane (1.3+ freq compact)
// Instantiated 4x inside vela_vpu_fp128 for 128-bit commercial FP32 throughput
// (Audio FIR/IIR, AI Softmax/RMSNorm, Mobile DSP); lane 0 also serves vfred* reductions
// (eliminating the duplicate 5th reduction lane!).
//
// Balanced 4-Stage Pipeline (3 internal unreset register banks s1_q, s2_q, s3_q):
//   Stage 1 (in -> s1_q)  : Unpack, special-case detect, 24x24 Radix-4 Booth+CSA mul,
//                           exponent diff, fast non-FMA ops & FCVT unpack/LZC
//   Stage 2 (s1_q -> s2_q): 48b Kogge-Stone product CPA + single 7-stage barrel align/sticky,
//                           FCVT.W/WU.S rounding
//   Stage 3 (s2_q -> s3_q): 77b Compound Kogge-Stone add/mag-sub + 76b tree LZC
//   Stage 4 (s3_q -> out) : 76b barrel norm shift + 5-stage subnormal shift + IEEE-754 round/pack
//
// Supported ops (op_i):
//   0: FADD (a + b)       1: FSUB (a - b)       2: FMUL (a * b)
//   3: FMADD (a*b + c)    4: FMSUB (a*b - c)    5: FNMSUB (-a*b + c)  6: FNMADD (-a*b - c)
//   7: FSGNJ              8: FSGNJN             9: FSGNJX
//  10: FMIN              11: FMAX
//  12: FEQ               13: FLT               14: FLE               15: FGT  16: FGE  17: FNE
//  18: FCVT.W.S          19: FCVT.WU.S         20: FCVT.S.W          21: FCVT.S.WU
//  22: FCLASS            23: FMERGE/FMV
// Exact IEEE-754-2008 RNE/RTZ/RDN/RUP/RMM rounding, subnormals, canonical qNaN, 5-bit fflags.
// clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09).

`timescale 1ns/1ps

module vela_vfp32_lane (
  input  logic        clk_i,
  input  logic        s1_en_i,
  input  logic        s2_en_i,
  input  logic        s3_en_i,
  input  logic [4:0]  op_i,
  input  logic [2:0]  rm_i,      // 0=RNE, 1=RTZ, 2=RDN, 3=RUP, 4=RMM
  input  logic [31:0] a_i,       // vs2 (or mul_a)
  input  logic [31:0] b_i,       // vs1 / scalar_f (or mul_b)
  input  logic [31:0] c_i,       // addend for FMA (vd or vs2)
  output logic [31:0] res_o,
  output logic        cmp_o,
  output logic [4:0]  fflags_o   // {NV, DZ, OF, UF, NX}
);
  localparam logic [31:0] SP_QNAN = 32'h7FC0_0000;

  // --------------------------------------------------------------------------
  // Logarithmic Right-Shifters with Sticky Accumulation (Zero Serial Loops!)
  // --------------------------------------------------------------------------
  function automatic logic [76:0] rshift76_sticky(
    input logic [75:0] v,
    input logic [6:0]  sh,
    input logic        ovf_sh
  );
    logic [75:0] d;
    logic        st;
    if (ovf_sh) begin
      d  = 76'd0;
      st = |v;
    end else begin
      d  = v;
      st = 1'b0;
      if (sh[0]) begin st = st | d[0];       d = {1'b0,  d[75:1]};  end
      if (sh[1]) begin st = st | (|d[1:0]);  d = {2'd0,  d[75:2]};  end
      if (sh[2]) begin st = st | (|d[3:0]);  d = {4'd0,  d[75:4]};  end
      if (sh[3]) begin st = st | (|d[7:0]);  d = {8'd0,  d[75:8]};  end
      if (sh[4]) begin st = st | (|d[15:0]); d = {16'd0, d[75:16]}; end
      if (sh[5]) begin st = st | (|d[31:0]); d = {32'd0, d[75:32]}; end
      if (sh[6]) begin st = st | (|d[63:0]); d = {64'd0, d[75:64]}; end
    end
    rshift76_sticky = {d, st};
  endfunction

  function automatic logic [27:0] rshift27_sticky(
    input logic [26:0] v,
    input logic [4:0]  sh,
    input logic        ovf_sh
  );
    logic [26:0] d;
    logic        st;
    if (ovf_sh) begin
      d  = 27'd0;
      st = |v;
    end else begin
      d  = v;
      st = 1'b0;
      if (sh[0]) begin st = st | d[0];       d = {1'b0,  d[26:1]};  end
      if (sh[1]) begin st = st | (|d[1:0]);  d = {2'd0,  d[26:2]};  end
      if (sh[2]) begin st = st | (|d[3:0]);  d = {4'd0,  d[26:4]};  end
      if (sh[3]) begin st = st | (|d[7:0]);  d = {8'd0,  d[26:8]};  end
      if (sh[4]) begin st = st | (|d[15:0]); d = {16'd0, d[26:16]}; end
    end
    rshift27_sticky = {d, st};
  endfunction

  function automatic logic [26:0] rshift26_sticky(
    input logic [25:0] v,
    input logic [4:0]  sh,
    input logic        ovf_sh
  );
    logic [25:0] d;
    logic        st;
    if (ovf_sh) begin
      d  = 26'd0;
      st = |v;
    end else begin
      d  = v;
      st = 1'b0;
      if (sh[0]) begin st = st | d[0];       d = {1'b0,  d[25:1]};  end
      if (sh[1]) begin st = st | (|d[1:0]);  d = {2'd0,  d[25:2]};  end
      if (sh[2]) begin st = st | (|d[3:0]);  d = {4'd0,  d[25:4]};  end
      if (sh[3]) begin st = st | (|d[7:0]);  d = {8'd0,  d[25:8]};  end
      if (sh[4]) begin st = st | (|d[15:0]); d = {16'd0, d[25:16]}; end
    end
    rshift26_sticky = {d, st};
  endfunction

  // Round-and-pack for normalized 24-bit mantissa + G, R, S and signed unbiased exponent
  function automatic logic [36:0] sp_round_pack(
    input logic               sgn,
    input logic signed [10:0] exp_unb,
    input logic [23:0]        mant,
    input logic               g,
    input logic               r,
    input logic               s,
    input logic [2:0]         rm
  );
    logic signed [10:0] e_b;
    logic [23:0]        m_use;
    logic               g_u, r_u, s_u, inc, inexact, uf, ovf, tininess;
    logic [24:0]        m_rnd;
    logic [31:0]        packed_v;
    logic [4:0]         fl;

    e_b      = exp_unb + 11'sd127;
    m_use    = mant;
    g_u      = g;
    r_u      = r;
    s_u      = s;
    tininess = 1'b0;
    uf       = 1'b0;
    ovf      = 1'b0;

    if (e_b <= 11'sd0) begin
      logic [10:0] sh;
      logic [27:0] sh_res;
      tininess = 1'b1;
      sh       = 11'd1 - e_b;
      sh_res   = rshift27_sticky({m_use, g_u, r_u, s_u}, sh[4:0], (sh >= 11'd27));
      m_use    = sh_res[27:4];
      g_u      = sh_res[3];
      r_u      = sh_res[2];
      s_u      = sh_res[1] | sh_res[0];
      e_b      = 11'sd0;
    end

    inexact = g_u || r_u || s_u;
    unique case (rm)
      3'd0:    inc = g_u && (r_u || s_u || m_use[0]); // RNE
      3'd1:    inc = 1'b0;                             // RTZ
      3'd2:    inc = sgn && inexact;                   // RDN
      3'd3:    inc = !sgn && inexact;                  // RUP
      3'd4:    inc = g_u;                              // RMM
      default: inc = g_u && (r_u || s_u || m_use[0]);
    endcase

    m_rnd = {1'b0, m_use} + {24'd0, inc};
    if (e_b == 11'sd0) begin
      if (m_rnd[23]) begin
        e_b   = 11'sd1;
        m_use = m_rnd[23:0];
        uf    = inexact;
      end else begin
        m_use = m_rnd[23:0];
        uf    = tininess && inexact;
      end
    end else if (m_rnd[24]) begin
      e_b   = e_b + 11'sd1;
      m_use = m_rnd[24:1];
    end else begin
      m_use = m_rnd[23:0];
    end

    if (e_b >= 11'sd255) begin
      ovf     = 1'b1;
      inexact = 1'b1;
      if ((rm == 3'd1) || ((rm == 3'd2) && !sgn) || ((rm == 3'd3) && sgn)) begin
        packed_v = {sgn, 8'hFE, 23'h7FFFFF};
      end else begin
        packed_v = {sgn, 8'hFF, 23'd0};
      end
    end else if ((e_b == 11'sd0) && (m_use == 24'd0)) begin
      packed_v = {sgn, 31'd0};
    end else begin
      packed_v = {sgn, e_b[7:0], m_use[22:0]};
    end

    fl = {1'b0, 1'b0, ovf, uf, inexact};
    sp_round_pack = {fl, packed_v};
  endfunction

  // ==========================================================================
  // STAGE 1: Unpack, Special-Case Detect, 24x24 Booth+CSA Mul, Non-FMA & FCVT1
  // ==========================================================================
  logic        sa, sb, sc;
  logic [7:0]  ea_r, eb_r, ec_r;
  logic [22:0] fa, fb, fc;
  logic        a_zero, b_zero, a_inf, a_nan, b_nan, a_snan, b_snan, a_sub;

  assign sa = a_i[31]; assign ea_r = a_i[30:23]; assign fa = a_i[22:0];
  assign sb = b_i[31]; assign eb_r = b_i[30:23]; assign fb = b_i[22:0];
  assign sc = c_i[31]; assign ec_r = c_i[30:23]; assign fc = c_i[22:0];

  assign a_zero = (ea_r == 8'd0)  && (fa == 23'd0);
  assign b_zero = (eb_r == 8'd0)  && (fb == 23'd0);
  assign a_sub  = (ea_r == 8'd0)  && (fa != 23'd0);
  assign a_inf  = (ea_r == 8'hFF) && (fa == 23'd0);
  assign a_nan  = (ea_r == 8'hFF) && (fa != 23'd0);
  assign b_nan  = (eb_r == 8'hFF) && (fb != 23'd0);
  assign a_snan = a_nan && !fa[22];
  assign b_snan = b_nan && !fb[22];

  logic        s1_is_fma_c, s1_sp_v_c, s1_mc_z_c, s1_c_big_c, s1_sh_ovf_c, s1_eff_sub_c;
  logic        s1_p_s_c, s1_mc_s_c;
  logic [31:0] s1_sp_res_c;
  logic [4:0]  s1_sp_fl_c;
  logic [23:0] s1_ma_m_c, s1_mb_m_c, s1_mc_m_c;
  logic signed [10:0] s1_e_top_c;
  logic [6:0]  s1_sh_amt_c;

  // Non-FMA & FCVT Stage-1 signals
  logic [1:0]  s1_nf_mode_c; // 0=done(bypass), 1=f2i_stage2, 2=i2f_stage2
  logic [31:0] s1_nf_res_c;
  logic        s1_nf_cmp_c;
  logic [4:0]  s1_nf_fl_c;
  // F2I stage1 -> stage2 payload
  logic        s1_f2i_u_c, s1_f2i_sa_c, s1_f2i_gr_c, s1_f2i_rd_c, s1_f2i_st_c;
  logic [31:0] s1_f2i_int_c;
  // I2F stage1 -> stage2 payload
  logic        s1_i2f_neg_c;
  logic [31:0] s1_i2f_abs_c;
  logic [5:0]  s1_i2f_lzc_c;
  logic        s1_i2f_zero_c;

  always_comb begin
    logic        ma_s, mb_s, mc_s, p_s;
    logic [7:0]  ma_er, mb_er, mc_er;
    logic [22:0] ma_f, mb_f, mc_f;
    logic        ma_z, mb_z, mc_z, ma_i, mb_i, mc_i, ma_n, mb_n, mc_n, ma_sn, mb_sn, mc_sn;
    logic        is_sub_c, neg_p;
    logic signed [10:0] ea_u, eb_u, ec_u, ep_u, diff_u;

    s1_is_fma_c  = (op_i <= 5'd6);
    neg_p        = (op_i == 5'd5) || (op_i == 5'd6);
    is_sub_c     = (op_i == 5'd1) || (op_i == 5'd4) || (op_i == 5'd6);

    if ((op_i == 5'd0) || (op_i == 5'd1)) begin
      ma_s = sa; ma_er = ea_r; ma_f = fa;
      mb_s = 1'b0; mb_er = 8'd127; mb_f = 23'd0;
      mc_s = sb ^ is_sub_c; mc_er = eb_r; mc_f = fb;
    end else if (op_i == 5'd2) begin
      ma_s = sa; ma_er = ea_r; ma_f = fa;
      mb_s = sb; mb_er = eb_r; mb_f = fb;
      mc_s = sa ^ sb; mc_er = 8'd0; mc_f = 23'd0;
    end else begin
      ma_s = sa; ma_er = ea_r; ma_f = fa;
      mb_s = sb; mb_er = eb_r; mb_f = fb;
      mc_s = sc ^ is_sub_c; mc_er = ec_r; mc_f = fc;
    end

    ma_z  = (ma_er == 8'd0)  && (ma_f == 23'd0);
    mb_z  = (mb_er == 8'd0)  && (mb_f == 23'd0);
    mc_z  = (mc_er == 8'd0)  && (mc_f == 23'd0);
    ma_i  = (ma_er == 8'hFF) && (ma_f == 23'd0);
    mb_i  = (mb_er == 8'hFF) && (mb_f == 23'd0);
    mc_i  = (mc_er == 8'hFF) && (mc_f == 23'd0);
    ma_n  = (ma_er == 8'hFF) && (ma_f != 23'd0);
    mb_n  = (mb_er == 8'hFF) && (mb_f != 23'd0);
    mc_n  = (mc_er == 8'hFF) && (mc_f != 23'd0);
    ma_sn = ma_n && !ma_f[22];
    mb_sn = mb_n && !mb_f[22];
    mc_sn = mc_n && !mc_f[22];
    p_s   = ma_s ^ mb_s ^ neg_p;

    s1_sp_v_c   = 1'b0;
    s1_sp_res_c = 32'd0;
    s1_sp_fl_c  = 5'd0;

    if (ma_n || mb_n || mc_n) begin
      s1_sp_v_c   = 1'b1;
      s1_sp_res_c = SP_QNAN;
      s1_sp_fl_c  = {(ma_sn || mb_sn || mc_sn || ((ma_i && mb_z) || (mb_i && ma_z))), 4'd0};
    end else if ((ma_i && mb_z) || (mb_i && ma_z)) begin
      s1_sp_v_c   = 1'b1;
      s1_sp_res_c = SP_QNAN;
      s1_sp_fl_c  = 5'b10000;
    end else if (ma_i || mb_i) begin
      s1_sp_v_c = 1'b1;
      if (mc_i && (p_s != mc_s)) begin
        s1_sp_res_c = SP_QNAN;
        s1_sp_fl_c  = 5'b10000;
      end else begin
        s1_sp_res_c = {p_s, 8'hFF, 23'd0};
      end
    end else if (mc_i) begin
      s1_sp_v_c   = 1'b1;
      s1_sp_res_c = {mc_s, 8'hFF, 23'd0};
    end else if ((ma_z || mb_z) && mc_z) begin
      s1_sp_v_c   = 1'b1;
      s1_sp_res_c = {((p_s == mc_s) ? p_s : (rm_i == 3'd2)), 31'd0};
    end else if (ma_z || mb_z) begin
      s1_sp_v_c   = 1'b1;
      s1_sp_res_c = {mc_s, mc_er, mc_f};
    end

    ea_u = (ma_er == 8'd0) ? -11'sd126 : ($signed({3'd0, ma_er}) - 11'sd127);
    eb_u = (mb_er == 8'd0) ? -11'sd126 : ($signed({3'd0, mb_er}) - 11'sd127);
    ec_u = (mc_er == 8'd0) ? -11'sd126 : ($signed({3'd0, mc_er}) - 11'sd127);
    ep_u = ea_u + eb_u + 11'sd1;

    s1_ma_m_c    = {(ma_er != 8'd0), ma_f};
    s1_mb_m_c    = {(mb_er != 8'd0), mb_f};
    s1_mc_m_c    = {(mc_er != 8'd0), mc_f};
    s1_mc_z_c    = mc_z;
    s1_p_s_c     = p_s;
    s1_mc_s_c    = mc_s;
    s1_eff_sub_c = (p_s != mc_s) && !mc_z;
    s1_c_big_c   = !mc_z && (ep_u < ec_u);
    s1_e_top_c   = s1_c_big_c ? ec_u : ep_u;
    diff_u       = s1_c_big_c ? (ec_u - ep_u) : (ep_u - ec_u);
    s1_sh_ovf_c  = (diff_u >= 11'sd76);
    s1_sh_amt_c  = diff_u[6:0];
  end

  // Structural 24x24 Radix-4 Booth + Wallace CSA Tree -> 2 x 50-bit rows
  logic [99:0] mul_rows_c;
  vela_booth_mul #(
    .N    (24),
    .PW   (50),
    .NOUT (2)
  ) u_mul24 (
    .a_i    (s1_ma_m_c),
    .b_i    (s1_mb_m_c),
    .rows_o (mul_rows_c)
  );

  // Structural 32-bit LZC for FCVT.S.W / FCVT.S.WU
  assign s1_i2f_neg_c = (op_i == 5'd20) && a_i[31];
  assign s1_i2f_abs_c = s1_i2f_neg_c ? (~a_i + 32'd1) : a_i;

  vela_lzc #(
    .WIDTH (32),
    .CNT_W (6)
  ) u_i2f_lzc (
    .in_i   (s1_i2f_abs_c),
    .cnt_o  (s1_i2f_lzc_c),
    .zero_o (s1_i2f_zero_c)
  );

  // Non-FMA Stage-1 decode & fast execution
  always_comb begin
    logic a_lt_b, a_eq_b, both_z;
    s1_nf_mode_c = 2'd0;
    s1_nf_res_c  = 32'd0;
    s1_nf_cmp_c  = 1'b0;
    s1_nf_fl_c   = 5'd0;
    s1_f2i_u_c   = (op_i == 5'd19);
    s1_f2i_sa_c  = sa;
    s1_f2i_int_c = 32'd0;
    s1_f2i_gr_c  = 1'b0;
    s1_f2i_rd_c  = 1'b0;
    s1_f2i_st_c  = 1'b0;

    both_z = a_zero && b_zero;
    a_eq_b = !a_nan && !b_nan && ((a_i == b_i) || both_z);
    if (a_nan || b_nan || both_z) a_lt_b = 1'b0;
    else if (sa != sb)            a_lt_b = sa;
    else if (!sa)                 a_lt_b = (a_i[30:0] < b_i[30:0]);
    else                          a_lt_b = (a_i[30:0] > b_i[30:0]);

    unique case (op_i)
      5'd7:  s1_nf_res_c = {sb, a_i[30:0]};
      5'd8:  s1_nf_res_c = {~sb, a_i[30:0]};
      5'd9:  s1_nf_res_c = {sa ^ sb, a_i[30:0]};
      5'd10: begin
        s1_nf_fl_c = {(a_snan || b_snan), 4'd0};
        if (a_nan && b_nan) s1_nf_res_c = SP_QNAN;
        else if (a_nan)     s1_nf_res_c = b_i;
        else if (b_nan)     s1_nf_res_c = a_i;
        else if (both_z)    s1_nf_res_c = (sa || sb) ? 32'h8000_0000 : 32'h0000_0000;
        else                s1_nf_res_c = a_lt_b ? a_i : b_i;
      end
      5'd11: begin
        s1_nf_fl_c = {(a_snan || b_snan), 4'd0};
        if (a_nan && b_nan) s1_nf_res_c = SP_QNAN;
        else if (a_nan)     s1_nf_res_c = b_i;
        else if (b_nan)     s1_nf_res_c = a_i;
        else if (both_z)    s1_nf_res_c = (sa && sb) ? 32'h8000_0000 : 32'h0000_0000;
        else                s1_nf_res_c = a_lt_b ? b_i : a_i;
      end
      5'd12: begin s1_nf_cmp_c = a_eq_b;                           s1_nf_fl_c = {(a_snan || b_snan), 4'd0}; end
      5'd13: begin s1_nf_cmp_c = a_lt_b;                           s1_nf_fl_c = {(a_nan  || b_nan),  4'd0}; end
      5'd14: begin s1_nf_cmp_c = a_lt_b || a_eq_b;                 s1_nf_fl_c = {(a_nan  || b_nan),  4'd0}; end
      5'd15: begin s1_nf_cmp_c = !a_nan && !b_nan && !a_lt_b && !a_eq_b; s1_nf_fl_c = {(a_nan || b_nan), 4'd0}; end
      5'd16: begin s1_nf_cmp_c = !a_nan && !b_nan && !a_lt_b;            s1_nf_fl_c = {(a_nan || b_nan), 4'd0}; end
      5'd17: begin s1_nf_cmp_c = !a_eq_b;                          s1_nf_fl_c = {(a_snan || b_snan), 4'd0}; end
      5'd18, 5'd19: begin
        logic is_u;
        logic signed [10:0] eu;
        logic [23:0] m24;
        /* verilator lint_off UNUSED */
        logic [55:0] mag;
        /* verilator lint_on UNUSED */
        is_u = (op_i == 5'd19);
        eu   = (ea_r == 8'd0) ? -11'sd126 : ($signed({3'd0, ea_r}) - 11'sd127);
        m24  = {(ea_r != 8'd0), fa};
        if (a_nan) begin
          s1_nf_res_c = is_u ? 32'hFFFF_FFFF : 32'h7FFF_FFFF;
          s1_nf_fl_c  = 5'b10000;
        end else if (a_inf) begin
          s1_nf_res_c = is_u ? (sa ? 32'd0 : 32'hFFFF_FFFF) : (sa ? 32'h8000_0000 : 32'h7FFF_FFFF);
          s1_nf_fl_c  = 5'b10000;
        end else if (a_zero) begin
          s1_nf_res_c = 32'd0;
        end else if (eu >= 11'sd32) begin
          s1_nf_res_c = is_u ? (sa ? 32'd0 : 32'hFFFF_FFFF) : (sa ? 32'h8000_0000 : 32'h7FFF_FFFF);
          s1_nf_fl_c  = 5'b10000;
        end else begin
          s1_nf_mode_c = 2'd1;
          if (eu >= 11'sd0) begin
            mag          = ({32'd0, m24} << eu[4:0]);
            s1_f2i_gr_c  = mag[22];
            s1_f2i_rd_c  = mag[21];
            s1_f2i_st_c  = (|mag[20:0]);
            s1_f2i_int_c = mag[54:23];
          end else begin
            logic [10:0] rsh;
            /* verilator lint_off UNUSED */
            logic [26:0] sr;
            /* verilator lint_on UNUSED */
            rsh          = -eu;
            sr           = rshift26_sticky({m24, 2'b00}, rsh[4:0], (rsh >= 11'd26));
            s1_f2i_int_c = 32'd0;
            s1_f2i_gr_c  = sr[25];
            s1_f2i_rd_c  = sr[24];
            s1_f2i_st_c  = (|sr[23:0]);
          end
        end
      end
      5'd20, 5'd21: begin
        if (s1_i2f_zero_c) begin
          s1_nf_res_c = 32'd0;
        end else begin
          s1_nf_mode_c = 2'd2;
        end
      end
      5'd22: begin
        s1_nf_res_c = {22'd0,
                       a_nan && !a_snan, a_snan,
                       !sa && a_inf, !sa && !a_inf && !a_nan && !a_zero && !a_sub, !sa && a_sub, !sa && a_zero,
                       sa && a_zero, sa && a_sub, sa && !a_inf && !a_nan && !a_zero && !a_sub, sa && a_inf};
      end
      5'd23: s1_nf_res_c = b_i;
      default: ;
    endcase
  end

  // --- Stage 1 -> Stage 2 Pipeline Registers (Unreset Data Payload) ---
  logic               s1_is_fma_q, s1_sp_v_q, s1_mc_z_q, s1_c_big_q, s1_sh_ovf_q, s1_eff_sub_q;
  logic               s1_p_s_q, s1_mc_s_q;
  logic [2:0]         s1_rm_q;
  logic [31:0]        s1_sp_res_q;
  logic [4:0]         s1_sp_fl_q;
  logic [47:0]        s1_mul_s_q, s1_mul_c_q;
  logic [23:0]        s1_mc_m_q;
  logic signed [10:0] s1_e_top_q;
  logic [6:0]         s1_sh_amt_q;
  logic [1:0]         s1_nf_mode_q;
  logic [31:0]        s1_nf_res_q;
  logic               s1_nf_cmp_q;
  logic [4:0]         s1_nf_fl_q;
  logic               s1_f2i_u_q, s1_f2i_sa_q, s1_f2i_gr_q, s1_f2i_rd_q, s1_f2i_st_q;
  logic [31:0]        s1_f2i_int_q;
  logic               s1_i2f_neg_q;
  logic [31:0]        s1_i2f_abs_q;
  logic [4:0]         s1_i2f_lzc_q;

  always_ff @(posedge clk_i) begin
    if (s1_en_i) begin
      s1_is_fma_q  <= s1_is_fma_c;
      s1_sp_v_q    <= s1_sp_v_c;
      s1_mc_z_q    <= s1_mc_z_c;
      s1_c_big_q   <= s1_c_big_c;
      s1_sh_ovf_q  <= s1_sh_ovf_c;
      s1_eff_sub_q <= s1_eff_sub_c;
      s1_p_s_q     <= s1_p_s_c;
      s1_mc_s_q    <= s1_mc_s_c;
      s1_rm_q      <= rm_i;
      s1_sp_res_q  <= s1_sp_res_c;
      s1_sp_fl_q   <= s1_sp_fl_c;
      s1_mul_s_q   <= mul_rows_c[47:0];
      s1_mul_c_q   <= mul_rows_c[50 +: 48];
      s1_mc_m_q    <= s1_mc_m_c;
      s1_e_top_q   <= s1_e_top_c;
      s1_sh_amt_q  <= s1_sh_amt_c;
      s1_nf_mode_q <= s1_nf_mode_c;
      s1_nf_res_q  <= s1_nf_res_c;
      s1_nf_cmp_q  <= s1_nf_cmp_c;
      s1_nf_fl_q   <= s1_nf_fl_c;
      s1_f2i_u_q   <= s1_f2i_u_c;
      s1_f2i_sa_q  <= s1_f2i_sa_c;
      s1_f2i_gr_q  <= s1_f2i_gr_c;
      s1_f2i_rd_q  <= s1_f2i_rd_c;
      s1_f2i_st_q  <= s1_f2i_st_c;
      s1_f2i_int_q <= s1_f2i_int_c;
      s1_i2f_neg_q <= s1_i2f_neg_c;
      s1_i2f_abs_q <= s1_i2f_abs_c;
      s1_i2f_lzc_q <= s1_i2f_lzc_c[4:0];
    end
  end

  // ==========================================================================
  // STAGE 2: 48b Kogge-Stone Product CPA + 7-Stage Barrel Align/Sticky + FCVT2
  // ==========================================================================
  logic [47:0] prod48_c, prod48_u1;
  logic        prod48_c0_u, prod48_c1_u;

  vela_ks_adder #(.WIDTH(48)) u_prod_cpa (
    .a_i     (s1_mul_s_q),
    .b_i     (s1_mul_c_q),
    .sum0_o  (prod48_c),
    .sum1_o  (prod48_u1),
    .cout0_o (prod48_c0_u),
    .cout1_o (prod48_c1_u)
  );

  logic [75:0] s2_p_al_c, s2_c_al_c;
  logic        s2_p_st_c, s2_c_st_c;
  logic [31:0] s2_nf_res_c;
  logic [4:0]  s2_nf_fl_c;
  logic        s2_is_i2f_c;
  logic [31:0] s2_i2f_nv_c;

  always_comb begin
    logic [75:0] p_big, c_big, sh_in;
    logic [76:0] sh_out;
    p_big  = {2'b00, prod48_c, 26'd0};
    c_big  = s1_mc_z_q ? 76'd0 : {2'b00, s1_mc_m_q, 50'd0};
    sh_in  = s1_c_big_q ? p_big : c_big;
    sh_out = rshift76_sticky(sh_in, s1_sh_amt_q, s1_sh_ovf_q);

    if (s1_c_big_q) begin
      s2_c_al_c = c_big;
      s2_c_st_c = 1'b0;
      s2_p_al_c = sh_out[76:1];
      s2_p_st_c = sh_out[0];
    end else begin
      s2_p_al_c = p_big;
      s2_p_st_c = 1'b0;
      s2_c_al_c = s1_mc_z_q ? 76'd0 : sh_out[76:1];
      s2_c_st_c = s1_mc_z_q ? 1'b0  : sh_out[0];
    end

    // Finish FCVT.W/WU.S rounding in Stage 2; shift FCVT.S.W/WU (rounds in Stage 4!)
    s2_nf_res_c = s1_nf_res_q;
    s2_nf_fl_c  = s1_nf_fl_q;
    s2_is_i2f_c = (!s1_is_fma_q && (s1_nf_mode_q == 2'd2));
    s2_i2f_nv_c = s1_i2f_abs_q << s1_i2f_lzc_q;

    if (!s1_is_fma_q && (s1_nf_mode_q == 2'd1)) begin
      logic        inx, inc, ov;
      logic [32:0] rounded;
      inx = s1_f2i_gr_q || s1_f2i_rd_q || s1_f2i_st_q;
      unique case (s1_rm_q)
        3'd0:    inc = s1_f2i_gr_q && (s1_f2i_rd_q || s1_f2i_st_q || s1_f2i_int_q[0]);
        3'd1:    inc = 1'b0;
        3'd2:    inc = s1_f2i_sa_q && inx;
        3'd3:    inc = !s1_f2i_sa_q && inx;
        3'd4:    inc = s1_f2i_gr_q;
        default: inc = s1_f2i_gr_q && (s1_f2i_rd_q || s1_f2i_st_q || s1_f2i_int_q[0]);
      endcase
      rounded = {1'b0, s1_f2i_int_q} + {32'd0, inc};
      ov      = 1'b0;
      if (s1_f2i_u_q) begin
        if (s1_f2i_sa_q && (rounded != 33'd0)) begin s2_nf_res_c = 32'd0;          ov = 1'b1; end
        else if (rounded[32])                  begin s2_nf_res_c = 32'hFFFF_FFFF;  ov = 1'b1; end
        else                                   begin s2_nf_res_c = rounded[31:0];            end
      end else begin
        if (!s1_f2i_sa_q && (rounded >= 33'h0_8000_0000)) begin s2_nf_res_c = 32'h7FFF_FFFF; ov = 1'b1; end
        else if (s1_f2i_sa_q && (rounded > 33'h0_8000_0000)) begin s2_nf_res_c = 32'h8000_0000; ov = 1'b1; end
        else s2_nf_res_c = s1_f2i_sa_q ? (~rounded[31:0] + 32'd1) : rounded[31:0];
      end
      s2_nf_fl_c = ov ? 5'b10000 : {4'd0, inx};
    end
  end

  // --- Stage 2 -> Stage 3 Pipeline Registers (Unreset Data Payload) ---
  logic               s2_is_fma_q, s2_sp_v_q, s2_eff_sub_q, s2_p_s_q, s2_mc_s_q;
  logic               s2_p_st_q, s2_c_st_q;
  logic [2:0]         s2_rm_q;
  logic [31:0]        s2_sp_res_q;
  logic [4:0]         s2_sp_fl_q;
  logic [75:0]        s2_p_al_q, s2_c_al_q;
  logic signed [10:0] s2_e_top_q;
  logic [31:0]        s2_nf_res_q;
  logic               s2_nf_cmp_q;
  logic [4:0]         s2_nf_fl_q;
  logic               s2_is_i2f_q, s2_i2f_neg_q;
  logic [31:0]        s2_i2f_nv_q;
  logic [4:0]         s2_i2f_lzc_q;

  always_ff @(posedge clk_i) begin
    if (s2_en_i) begin
      s2_is_fma_q  <= s1_is_fma_q;
      s2_sp_v_q    <= s1_sp_v_q;
      s2_eff_sub_q <= s1_eff_sub_q;
      s2_p_s_q     <= s1_p_s_q;
      s2_mc_s_q    <= s1_mc_s_q;
      s2_p_st_q    <= s2_p_st_c;
      s2_c_st_q    <= s2_c_st_c;
      s2_rm_q      <= s1_rm_q;
      s2_sp_res_q  <= s1_sp_res_q;
      s2_sp_fl_q   <= s1_sp_fl_q;
      s2_p_al_q    <= s2_p_al_c;
      s2_c_al_q    <= s2_c_al_c;
      s2_e_top_q   <= s1_e_top_q;
      s2_nf_res_q  <= s2_nf_res_c;
      s2_nf_cmp_q  <= s1_nf_cmp_q;
      s2_nf_fl_q   <= s2_nf_fl_c;
      s2_is_i2f_q  <= s2_is_i2f_c;
      s2_i2f_neg_q <= s1_i2f_neg_q;
      s2_i2f_nv_q  <= s2_i2f_nv_c;
      s2_i2f_lzc_q <= s1_i2f_lzc_q;
    end
  end

  // ==========================================================================
  // STAGE 3: 77b Compound Kogge-Stone Add/Mag-Sub + 76b Tree LZC
  // ==========================================================================
  logic [76:0] add_a_c, add_b_c, add_s0_c, add_s1_c;
  logic        add_c0_u, add_c1_c;

  assign add_a_c = {s2_p_al_q, s2_eff_sub_q ? s2_p_st_q : 1'b0};
  assign add_b_c = s2_eff_sub_q ? ~{s2_c_al_q, s2_c_st_q} : {s2_c_al_q, 1'b0};

  vela_ks_adder #(.WIDTH(77)) u_fma_add (
    .a_i     (add_a_c),
    .b_i     (add_b_c),
    .sum0_o  (add_s0_c),
    .sum1_o  (add_s1_c),
    .cout0_o (add_c0_u),
    .cout1_o (add_c1_c)
  );

  logic [75:0] s3_sum_c;
  logic        s3_res_s_c;

  always_comb begin
    if (!s2_eff_sub_q) begin
      s3_sum_c   = {add_s0_c[76:2], add_s0_c[1] | s2_p_st_q | s2_c_st_q};
      s3_res_s_c = s2_p_s_q;
    end else begin
      logic [76:0] d_x;
      d_x        = add_c1_c ? add_s1_c : ~add_s0_c;
      s3_res_s_c = add_c1_c ? s2_p_s_q : s2_mc_s_q;
      s3_sum_c   = {d_x[76:2], d_x[1] | d_x[0]};
    end
  end

  logic [6:0] s3_lzc_c;
  logic       s3_zero_c;

  vela_lzc #(
    .WIDTH (76),
    .CNT_W (7)
  ) u_fma_lzc (
    .in_i   (s3_sum_c),
    .cnt_o  (s3_lzc_c),
    .zero_o (s3_zero_c)
  );

  // --- Stage 3 -> Stage 4 Pipeline Registers (Unreset Data Payload) ---
  logic               s3_is_fma_q, s3_sp_v_q, s3_zero_q, s3_res_s_q;
  logic [2:0]         s3_rm_q;
  logic [31:0]        s3_sp_res_q;
  logic [4:0]         s3_sp_fl_q;
  logic [75:0]        s3_sum_q;
  logic [6:0]         s3_lzc_q;
  logic signed [10:0] s3_e_top_q;
  logic [31:0]        s3_nf_res_q;
  logic               s3_nf_cmp_q;
  logic [4:0]         s3_nf_fl_q;
  logic               s3_is_i2f_q, s3_i2f_neg_q;
  logic [31:0]        s3_i2f_nv_q;
  logic [4:0]         s3_i2f_lzc_q;

  always_ff @(posedge clk_i) begin
    if (s3_en_i) begin
      s3_is_fma_q  <= s2_is_fma_q;
      s3_sp_v_q    <= s2_sp_v_q;
      s3_zero_q    <= s3_zero_c;
      s3_res_s_q   <= s3_res_s_c;
      s3_rm_q      <= s2_rm_q;
      s3_sp_res_q  <= s2_sp_res_q;
      s3_sp_fl_q   <= s2_sp_fl_q;
      s3_sum_q     <= s3_sum_c;
      s3_lzc_q     <= s3_lzc_c;
      s3_e_top_q   <= s2_e_top_q;
      s3_nf_res_q  <= s2_nf_res_q;
      s3_nf_cmp_q  <= s2_nf_cmp_q;
      s3_nf_fl_q   <= s2_nf_fl_q;
      s3_is_i2f_q  <= s2_is_i2f_q;
      s3_i2f_neg_q <= s2_i2f_neg_q;
      s3_i2f_nv_q  <= s2_i2f_nv_q;
      s3_i2f_lzc_q <= s2_i2f_lzc_q;
    end
  end

  // ==========================================================================
  // STAGE 4: Barrel Normalization + Shared IEEE-754 Round/Pack
  // ==========================================================================
  always_comb begin
    logic [75:0]        norm_v;
    logic signed [10:0] e_norm;
    logic               rp_sgn;
    logic [23:0]        rp_mant;
    logic               rp_g, rp_r, rp_s;
    logic [36:0]        rp;

    norm_v = s3_sum_q << s3_lzc_q;
    e_norm = s3_is_i2f_q
             ? (11'sd31 - $signed({6'd0, s3_i2f_lzc_q}))
             : (s3_e_top_q + 11'sd2 - $signed({4'd0, s3_lzc_q}));
    rp_sgn  = s3_is_i2f_q ? s3_i2f_neg_q      : s3_res_s_q;
    rp_mant = s3_is_i2f_q ? s3_i2f_nv_q[31:8] : norm_v[75:52];
    rp_g    = s3_is_i2f_q ? s3_i2f_nv_q[7]    : norm_v[51];
    rp_r    = s3_is_i2f_q ? s3_i2f_nv_q[6]    : norm_v[50];
    rp_s    = s3_is_i2f_q ? (|s3_i2f_nv_q[5:0]) : (|norm_v[49:0]);

    rp = sp_round_pack(rp_sgn, e_norm, rp_mant, rp_g, rp_r, rp_s, s3_rm_q);

    cmp_o = 1'b0;
    if (s3_is_fma_q) begin
      if (s3_sp_v_q) begin
        res_o    = s3_sp_res_q;
        fflags_o = s3_sp_fl_q;
      end else if (s3_zero_q) begin
        res_o    = {((s3_rm_q == 3'd2) ? 1'b1 : 1'b0), 31'd0};
        fflags_o = 5'd0;
      end else begin
        res_o    = rp[31:0];
        fflags_o = rp[36:32];
      end
    end else if (s3_is_i2f_q) begin
      res_o    = rp[31:0];
      fflags_o = rp[36:32];
    end else begin
      res_o    = s3_nf_res_q;
      cmp_o    = s3_nf_cmp_q;
      fflags_o = s3_nf_fl_q;
    end
  end

  wire unused_ok = (^prod48_u1) ^ prod48_c0_u ^ prod48_c1_u ^ add_c0_u ^
                   (^mul_rows_c[49:48]) ^ (^mul_rows_c[99:98]) ^ s1_i2f_lzc_c[5];
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 FPU1: Radix-4 SRT FDIV/FSQRT, 2 digits/cycle (effective radix-16)
//
// Algorithm
//   * Radix-4 SRT, digit set {-2..2} (a=2, rho=2/3), carry-save partial remainder
//     (60b, bit b weight 2^(b-57)); quotient-digit selection from an 8-bit estimate
//     (3 int + 5 frac bits of 4w) and a 10-row index of the divisor / partial root
//     (3 bits after the leading 1, plus LOW (S<1/2) / HIGH (S>=1) rows for sqrt).
//     The estimate is never assimilated: each threshold compare is a 3:2 CSA of
//     (ws, wc, -m_k) followed by an 8-bit carry tree (mod-256 wrap fixed via ge_0).
//   * Two iterations per clock: the 2nd digit is selected speculatively for all
//     5 candidates of the 1st digit, then muxed.
//   * DIV and SQRT share the residual datapath.  Div: w0 = ma/8, D = mb/2.
//     Sqrt: w_j = 4^j (x - S_j^2)/2, x in [1/4,1); the "divisor" operand
//     F = -s (S_j + s 4^-(j+1)/2) is formed by concatenation from the on-the-fly
//     S/SM (= Q/QM) registers; S_2 (4 fractional bits) comes from a 48-entry
//     table indexed by the 6 leading bits of x, so iterations start at digit 3.
//   * On-the-fly conversion (Q/QM, fixed position one-hot digit pointer); no wide
//     CPA inside the loop.  Final cycle: residual sign (60b prefix carry) and
//     zero (carry-free CS zero detect), Q/QM select, denormalize + sticky
//     (both Q and QM pre-shifted in parallel by the precomputed amount).
//   * Selection constants and the sqrt start table were derived and checked
//     (containment for every index interval incl. CS estimate error) with a
//     bit-accurate model before writing this RTL.
//
// Latency (cycle of start_i = 0 -> cycle in which done_o = 1), independent of
// operand values (special operands take the same latency):
//     FDIV.D = 18, FDIV.S = 10, FSQRT.D = 17, FSQRT.S = 10
//   cycle 0: IDLE, operands captured | 1: unpack + LZC normalize + specials
//   [sqrt: 1 cycle initial-root table] | ITER x N (N = 15/7 div, 13/6 sqrt)
//   | 1 final cycle (sign/zero/shift/sticky -> output regs) | done_o pulse.
// Protocol
//   * ready_o = 1 only in IDLE.  The unit returns to IDLE in the same cycle in
//     which done_o is high, so a new start_i is accepted in the done_o cycle
//     (back-to-back throughput = latency).
//   * kill_i (synchronous) aborts any in-flight op: next cycle IDLE/ready_o=1,
//     no done_o.  kill_i in the done_o cycle does NOT suppress that pulse
//     (outputs come straight from flops); start_i with kill_i is ignored.
//   * All outputs are flops; values are only meaningful while done_o = 1.
// Output format (consumed by the shared rounder)
//   value = (-1)^sign_o * sig_o * 2^(exp_o-55); exp_o >= emin (denormalized
//   with OR-jammed sticky when the exact exponent < emin; overflow passes through).
//   DP: sig[55]=hidden, [54:3]=frac, [2]=G, [1]=R, [0]=S.
//   SP: sig[55]=hidden, [54:32]=frac, [31]=G, [30]=R, OR(sig[29:0])=S.
//
// clean clean: Verilator 4.028 -Wall, tooling -> Verilator.

`timescale 1ns/1ps

module vela_fdivsqrt_srt4 (
  input  logic               clk_i,
  input  logic               rst_ni,
  input  logic               kill_i,
  input  logic               start_i,
  input  logic               is_sqrt_i,
  input  logic               is_sp_i,
  input  logic [63:0]        a_i,
  input  logic [63:0]        b_i,
  output logic               ready_o,
  output logic               done_o,
  output logic               spec_v_o,
  output logic [63:0]        spec_data_o,
  output logic [4:0]         spec_flg_o,
  output logic               sign_o,
  output logic signed [12:0] exp_o,
  output logic [55:0]        sig_o
);
  // ==========================================================================
  // 1. Constants
  // ==========================================================================
  localparam int FLEN = 64;     // FP register width
  localparam int MW   = 53;     // DP significand incl. hidden bit
  localparam int RW   = 60;     // residual width, bit b <-> 2^(b-57)
  localparam int QW   = 61;     // Q/QM width, bit k <-> 2^-k
  localparam int ND   = 31;     // one-hot digit pointer P[m], digit m <-> 4^-m
  localparam int CW   = 59;     // final alignment vector, index = position + 2
  localparam int EW   = 13;     // exponent width (signed)

  localparam logic [3:0] NIT_DIV_DP = 4'd15;
  localparam logic [3:0] NIT_DIV_SP = 4'd7;
  localparam logic [3:0] NIT_SQ_DP  = 4'd13;
  localparam logic [3:0] NIT_SQ_SP  = 4'd6;

  localparam logic [EW-1:0] EMIN_DP  = 13'h1C02;   // -1022
  localparam logic [EW-1:0] EMIN_SP  = 13'h1F82;   // -126
  localparam logic [EW-1:0] NBIAS_DP = 13'h1C01;   // -1023
  localparam logic [EW-1:0] NBIAS_SP = 13'h1F81;   // -127

  localparam logic [31:0]     CANON_QNAN_S = 32'h7FC0_0000;
  localparam logic [FLEN-1:0] CANON_QNAN_D = 64'h7FF8_0000_0000_0000;
  localparam logic [4:0]      FLG_NV = 5'b10000;
  localparam logic [4:0]      FLG_DZ = 5'b01000;

  typedef enum logic [2:0] {
    ST_IDLE = 3'd0,
    ST_UNP  = 3'd1,
    ST_SQI  = 3'd2,
    ST_ITER = 3'd3,
    ST_FIN  = 3'd4
  } st_e;

  typedef struct packed {
    logic          sign;
    logic          is_zero;
    logic          is_inf;
    logic          is_nan;
    logic          is_snan;
    logic [10:0]   fexp;     // biased exponent field, 0 -> 1 (subnormal)
    logic [5:0]    lz;       // normalization shift
    logic [MW-1:0] m;        // normalized significand (bit 52 = 1 if finite nonzero)
  } unp_t;

  // ==========================================================================
  // 2. Helper functions
  // ==========================================================================
  // Log-depth leading-zero counter (binary tree of {valid, count} nodes).
  function automatic logic [6:0] lzc64(input logic [63:0] v);
    logic [31:0] v1, n1;
    logic [15:0] v2;
    logic [31:0] n2;
    logic [7:0]  v3;
    logic [23:0] n3;
    logic [3:0]  v4;
    logic [15:0] n4;
    logic [1:0]  v5;
    logic [9:0]  n5;
    logic        v6;
    logic [5:0]  n6;
    for (int i = 0; i < 32; i++) begin
      v1[i] = v[2*i+1] | v[2*i];
      n1[i] = ~v[2*i+1];
    end
    for (int i = 0; i < 16; i++) begin
      v2[i]        = v1[2*i+1] | v1[2*i];
      n2[2*i +: 2] = v1[2*i+1] ? {1'b0, n1[2*i+1]} : {1'b1, n1[2*i]};
    end
    for (int i = 0; i < 8; i++) begin
      v3[i]        = v2[2*i+1] | v2[2*i];
      n3[3*i +: 3] = v2[2*i+1] ? {1'b0, n2[2*(2*i+1) +: 2]} : {1'b1, n2[2*(2*i) +: 2]};
    end
    for (int i = 0; i < 4; i++) begin
      v4[i]        = v3[2*i+1] | v3[2*i];
      n4[4*i +: 4] = v3[2*i+1] ? {1'b0, n3[3*(2*i+1) +: 3]} : {1'b1, n3[3*(2*i) +: 3]};
    end
    for (int i = 0; i < 2; i++) begin
      v5[i]        = v4[2*i+1] | v4[2*i];
      n5[5*i +: 5] = v4[2*i+1] ? {1'b0, n4[4*(2*i+1) +: 4]} : {1'b1, n4[4*(2*i) +: 4]};
    end
    v6 = v5[1] | v5[0];
    n6 = v5[1] ? {1'b0, n5[9:5]} : {1'b1, n5[4:0]};
    lzc64 = v6 ? {1'b0, n6} : 7'd64;
  endfunction

  function automatic unp_t unpack(input logic [FLEN-1:0] raw, input logic sp);
    unp_t        u;
    logic [31:0] r32;
    logic        e_all1, e_zero, f_zero;
    logic [51:0] f;
    logic [MW-1:0] v;
    /* verilator lint_off UNUSED */
    logic [6:0]  lzw;              // bit 6 (all-zero) only for zero operands
    /* verilator lint_on UNUSED */
    r32 = (&raw[63:32]) ? raw[31:0] : CANON_QNAN_S;   // NaN-boxing check
    if (sp) begin
      u.sign  = r32[31];
      e_all1  = &r32[30:23];
      e_zero  = ~|r32[30:23];
      f       = {r32[22:0], 29'd0};
      u.fexp  = {3'd0, r32[30:24], r32[23] | e_zero};
    end else begin
      u.sign  = raw[63];
      e_all1  = &raw[62:52];
      e_zero  = ~|raw[62:52];
      f       = raw[51:0];
      u.fexp  = {raw[62:53], raw[52] | e_zero};
    end
    f_zero    = ~|f;
    v         = {~e_zero, f};
    lzw       = lzc64({v, 11'd0});
    u.lz      = lzw[5:0];
    u.m       = v << lzw[5:0];
    u.is_zero = e_zero & f_zero;
    u.is_inf  = e_all1 & f_zero;
    u.is_nan  = e_all1 & ~f_zero;
    u.is_snan = e_all1 & ~f_zero & ~f[51];
    unpack    = u;
  endfunction

  // Quotient-digit selection. a/b: top 8 bits ([57:50]) of the carry-save
  // residual (= 3 int + 5 frac bits of 4w); negm = {-m2,-m1,-m0,-m(-1)} mod 256.
  // ge_k = sign of (a + b - m_k) mod 256 via 3:2 CSA + 8-bit carry tree.
  // Returns one-hot {+2,+1,0,-1,-2}.
  function automatic logic [4:0] sel_q(input logic [7:0] a, input logic [7:0] b,
                                       input logic [31:0] negm);
    logic [3:0] ge;
    logic [7:0] n, s, c, g0, p0, g1, p1, g2, p2;
    /* verilator lint_off UNUSED */
    logic [7:0] g3;                // only the carry into bit 7 is needed
    /* verilator lint_on UNUSED */
    logic       g2t, gm1t;
    for (int k = 0; k < 4; k++) begin
      n  = negm[8*k +: 8];
      s  = a ^ b ^ n;
      c  = {(a[6:0] & b[6:0]) | (a[6:0] & n[6:0]) | (b[6:0] & n[6:0]), 1'b0};
      g0 = s & c;
      p0 = s ^ c;
      g1 = g0;
      p1 = p0;
      for (int i = 1; i < 8; i++) begin
        g1[i] = g0[i] | (p0[i] & g0[i-1]);
        p1[i] = p0[i] & p0[i-1];
      end
      g2 = g1;
      p2 = p1;
      for (int i = 2; i < 8; i++) begin
        g2[i] = g1[i] | (p1[i] & g1[i-2]);
        p2[i] = p1[i] & p1[i-2];
      end
      g3 = g2;
      for (int i = 4; i < 8; i++) begin
        g3[i] = g2[i] | (p2[i] & g2[i-4]);
      end
      ge[k] = ~(p0[7] ^ g3[6]);
    end
    g2t      = ge[3] & ge[1];
    gm1t     = ge[0] | ge[1];
    sel_q[4] = g2t;
    sel_q[3] = ge[2] & ~g2t;
    sel_q[2] = ge[1] & ~ge[2];
    sel_q[1] = gm1t & ~ge[1];
    sel_q[0] = ~gm1t;
  endfunction

  // Selection row from bits [57:53] of a residual-coordinate divisor/root.
  function automatic logic [3:0] row_of(input logic [4:0] t);
    if (t[4])       row_of = 4'd9;                // S >= 1   (sqrt only)
    else if (!t[3]) row_of = 4'd8;                // S < 1/2  (sqrt only)
    else            row_of = {1'b0, t[2:0]};
  endfunction

  // Thresholds -m_k (units 2^-5, mod 256), {k=2, k=1, k=0, k=-1}.
  function automatic logic [31:0] negm_of(input logic [3:0] r);
    case (r)
      4'd0:    negm_of = {8'hE7, 8'hF8, 8'h08, 8'h19};  // m = -25, -8,  8, 25
      4'd1:    negm_of = {8'hE4, 8'hF7, 8'h09, 8'h1C};  // m = -28, -9,  9, 28
      4'd2:    negm_of = {8'hE1, 8'hF6, 8'h0A, 8'h20};  // m = -32,-10, 10, 31
      4'd3:    negm_of = {8'hDE, 8'hF5, 8'h0B, 8'h22};  // m = -34,-11, 11, 34
      4'd4:    negm_of = {8'hDB, 8'hF4, 8'h0C, 8'h25};  // m = -37,-12, 12, 37
      4'd5:    negm_of = {8'hD8, 8'hF3, 8'h0D, 8'h28};  // m = -40,-13, 13, 40
      4'd6:    negm_of = {8'hD5, 8'hF2, 8'h0E, 8'h2B};  // m = -43,-14, 14, 43
      4'd7:    negm_of = {8'hD2, 8'hF1, 8'h0F, 8'h2E};  // m = -46,-15, 15, 46
      4'd8:    negm_of = {8'hEA, 8'hF9, 8'h08, 8'h17};  // m = -23, -8,  7, 22 (LOW)
      default: negm_of = {8'hD0, 8'hF0, 8'h10, 8'h31};  // m = -49,-16, 16, 48 (HIGH)
    endcase
  endfunction

  // Sqrt initial root S_2 = s/16 for x in [X6/64, (X6+1)/64) and
  // c8 = -8*S_2^2 (units 2^-5, mod 8) placed at residual bits [59:52].
  function automatic logic [12:0] sqrt_tab(input logic [5:0] x6);
    logic [4:0] s5;
    logic [7:0] c8;
    case (x6)
      6'd16, 6'd17:                                    begin s5 = 5'd8;  c8 = 8'hC0; end
      6'd18, 6'd19, 6'd20, 6'd21, 6'd22:               begin s5 = 5'd9;  c8 = 8'hAF; end
      6'd23, 6'd24, 6'd25, 6'd26, 6'd27:               begin s5 = 5'd10; c8 = 8'h9C; end
      6'd28, 6'd29, 6'd30, 6'd31, 6'd32:               begin s5 = 5'd11; c8 = 8'h87; end
      6'd33, 6'd34, 6'd35, 6'd36, 6'd37, 6'd38:        begin s5 = 5'd12; c8 = 8'h70; end
      6'd39, 6'd40, 6'd41, 6'd42, 6'd43, 6'd44, 6'd45: begin s5 = 5'd13; c8 = 8'h57; end
      6'd46, 6'd47, 6'd48, 6'd49, 6'd50, 6'd51, 6'd52: begin s5 = 5'd14; c8 = 8'h3C; end
      6'd53, 6'd54, 6'd55, 6'd56, 6'd57, 6'd58, 6'd59: begin s5 = 5'd15; c8 = 8'h1F; end
      default:                                         begin s5 = 5'd16; c8 = 8'h00; end
    endcase
    sqrt_tab = {s5, c8};
  endfunction

  // ==========================================================================
  // 3. State
  // ==========================================================================
  st_e              st_q;
  logic [3:0]       cnt_q;
  logic             done_q;
  logic             first_q;

  logic             sq_q, sp_q;
  logic [FLEN-1:0]  a_q, b_q;

  logic             spec_v_q;
  logic [FLEN-1:0]  spec_data_q;
  logic [4:0]       spec_flg_q;
  logic             sign_q;
  logic [10:0]      fa_q, fb_q;
  logic [5:0]       lza_q, lzb_q;
  logic             par_q;

  logic [RW-1:0]    ws_q, wc_q;     // carry-save partial remainder
  logic [RW-1:0]    bs_q, bsm_q;    // div: D, D | sqrt: S_j, SM_j (residual coords)
  logic [31:0]      negs_q, negsm_q;// selection thresholds for rows of bs_q / bsm_q
  logic [ND-1:0]    pr_q;           // sqrt digit pointer for operand concatenation (0 for div)
  logic [ND-1:0]    p_q, pd_q;      // digit pointer / delayed pointer (Q coords)
  logic [QW-1:0]    q_q, qm_q;      // quotient / root, updated one cycle late
  logic [9:0]       dq_q;           // registered digits {q2oh, q1oh}
  logic             dv_q;

  logic [EW-1:0]    xa_q, xb_q, e_q, t_q, expo_q;
  logic             cmp_q;
  logic [5:0]       rsh_q;
  logic [CW-1:0]    mask_q;
  logic [55:0]      sig_q;

  assign ready_o     = (st_q == ST_IDLE);
  assign done_o      = done_q;
  assign spec_v_o    = spec_v_q;
  assign spec_data_o = spec_data_q;
  assign spec_flg_o  = spec_flg_q;
  assign sign_o      = sign_q;
  assign exp_o       = expo_q;
  assign sig_o       = sig_q;

  // ==========================================================================
  // 4. Unpack / specials (ST_UNP)
  // ==========================================================================
  unp_t            ua, ub;
  logic            u_spec_v;
  logic [FLEN-1:0] u_spec_data;
  logic [4:0]      u_spec_flg;
  logic            u_sign;
  logic [31:0]     u_negm;

  always_comb begin
    logic [FLEN-1:0] qnan, inf_v, zero_v;
    ua = unpack(a_q, sp_q);
    ub = unpack(b_q, sp_q);
    u_negm = negm_of({1'b0, ub.m[51:49]});
    u_sign = sq_q ? ua.sign : (ua.sign ^ ub.sign);
    qnan   = sp_q ? {32'hFFFF_FFFF, CANON_QNAN_S} : CANON_QNAN_D;
    inf_v  = sp_q ? {32'hFFFF_FFFF, u_sign, 8'hFF, 23'd0} : {u_sign, 11'h7FF, 52'd0};
    zero_v = sp_q ? {32'hFFFF_FFFF, u_sign, 31'd0} : {u_sign, 63'd0};
    u_spec_v    = 1'b1;
    u_spec_data = qnan;
    u_spec_flg  = 5'd0;
    if (!sq_q) begin
      if (ua.is_nan || ub.is_nan) begin
        u_spec_flg = (ua.is_snan || ub.is_snan) ? FLG_NV : 5'd0;
      end else if ((ua.is_zero && ub.is_zero) || (ua.is_inf && ub.is_inf)) begin
        u_spec_flg = FLG_NV;
      end else if (ua.is_inf) begin
        u_spec_data = inf_v;
      end else if (ub.is_zero) begin
        u_spec_data = inf_v;
        u_spec_flg  = FLG_DZ;
      end else if (ua.is_zero || ub.is_inf) begin
        u_spec_data = zero_v;
      end else begin
        u_spec_v = 1'b0;
      end
    end else begin
      if (ua.is_nan) begin
        u_spec_flg = ua.is_snan ? FLG_NV : 5'd0;
      end else if (ua.is_zero) begin
        u_spec_data = zero_v;               // sqrt(+-0) = +-0
      end else if (ua.sign) begin
        u_spec_flg = FLG_NV;                // negative nonzero (incl. -inf)
      end else if (ua.is_inf) begin
        u_spec_data = inf_v;                // +inf (u_sign = 0)
      end else begin
        u_spec_v = 1'b0;
      end
    end
  end

  // ==========================================================================
  // 5. Sqrt initial root (ST_SQI)
  // ==========================================================================
  logic [5:0]    sqi_x6;
  logic [12:0]   sqi_tab;
  logic [4:0]    sqi_s, sqi_sm;
  logic [QW-1:0] sqi_q, sqi_qm;
  logic [RW-1:0] sqi_ws;

  always_comb begin
    sqi_x6  = par_q ? {1'b1, ws_q[53:49]} : {2'b01, ws_q[53:50]};
    sqi_tab = sqrt_tab(sqi_x6);
    sqi_s   = sqi_tab[12:8];
    sqi_sm  = sqi_s - 5'd1;
    sqi_q   = '0;
    sqi_qm  = '0;
    for (int k = 0; k < 5; k++) begin
      sqi_q[k]  = sqi_s[4-k];
      sqi_qm[k] = sqi_sm[4-k];
    end
    sqi_ws = par_q ? {ws_q[RW-6:0], 5'd0} : {ws_q[RW-5:0], 4'd0};
  end

  // ==========================================================================
  // 6. Iteration datapath (ST_ITER): two radix-4 digits per cycle
  // ==========================================================================
  logic [RW-1:0] lb1, mb1, hb1, lb2, mb2, hb2;
  logic [RW-1:0] ws4, wc4;
  logic [RW-1:0] o1p2, o1p1, o1m1, o1m2;
  logic [4:0]    q1oh, q2oh;
  logic [24:0]   q2c;             // 5 candidates x one-hot {+2..-2}
  logic [RW-1:0] op1, ws1x4, wc1x4;
  /* verilator lint_off UNUSED */
  logic [RW-1:0] ws1, wc1;        // top 2 bits drop out of 4*w1
  /* verilator lint_on UNUSED */
  logic [RW-1:0] bs2, bsm2, bs_n, bsm_n;
  logic [RW-1:0] o2p2, o2p1, o2m1, o2m2, op2, ws2, wc2;
  logic [31:0]   negs_n, negsm_n;

  // digit position masks (residual coords) for sqrt operand concatenation
  always_comb begin
    lb1 = '0; mb1 = '0; hb1 = '0; lb2 = '0; mb2 = '0; hb2 = '0;
    for (int m = 1; m <= 28; m++) begin
      mb1[58-2*m] = pr_q[m];
      lb1[57-2*m] = pr_q[m];
      hb1[56-2*m] = pr_q[m];
      mb2[58-2*m] = pr_q[m-1];
      lb2[57-2*m] = pr_q[m-1];
      hb2[56-2*m] = pr_q[m-1];
    end
  end

  always_comb begin
    ws4  = {ws_q[RW-3:0], 2'b00};
    wc4  = {wc_q[RW-3:0], 2'b00};
    // step-1 operands (added to 4w): -2D, -D, +D, +2D (sqrt: concatenated F)
    o1p1 = ~(bs_q | hb1);
    o1p2 = ~{bs_q[RW-2:0] | lb1[RW-2:0], 1'b0};
    o1m1 = bsm_q | mb1 | lb1 | hb1;
    o1m2 = {bsm_q[RW-2:0] | mb1[RW-2:0] | lb1[RW-2:0], 1'b0};
    q1oh = sel_q(ws_q[57:50], wc_q[57:50], negs_q);
  end

  // speculative 2nd-digit selection for each 1st-digit candidate
  always_comb begin
    /* verilator lint_off UNUSED */
    logic [RW-1:0] o;              // only the estimate window is used here
    /* verilator lint_on UNUSED */
    logic [7:0]    xs, xc;
    for (int k = 0; k < 5; k++) begin
      case (k)
        0:       o = o1m2;
        1:       o = o1m1;
        2:       o = '0;
        3:       o = o1p1;
        default: o = o1p2;
      endcase
      xs = ws4[57:50] ^ wc4[57:50] ^ o[57:50];
      xc = (ws4[56:49] & wc4[56:49]) | (ws4[56:49] & o[56:49]) | (wc4[56:49] & o[56:49]);
      q2c[5*k +: 5] = sel_q(xs, xc, (k >= 2) ? negs_q : negsm_q);
    end
  end

  always_comb begin
    logic       q1nn, q1pos, q2nn, q2pos;
    logic [1:0] c1, cm1, c2, cm2;
    /* verilator lint_off UNUSED */
    logic [RW-1:0] mj1, mj2;       // MSB carry shifts out
    /* verilator lint_on UNUSED */
    q2oh = ({5{q1oh[0]}} & q2c[4:0])   | ({5{q1oh[1]}} & q2c[9:5])   | ({5{q1oh[2]}} & q2c[14:10]) |
           ({5{q1oh[3]}} & q2c[19:15]) | ({5{q1oh[4]}} & q2c[24:20]);

    // ---- step 1 CSA
    op1 = ({RW{q1oh[4]}} & o1p2) | ({RW{q1oh[3]}} & o1p1) |
          ({RW{q1oh[1]}} & o1m1) | ({RW{q1oh[0]}} & o1m2);
    ws1 = ws4 ^ wc4 ^ op1;
    mj1 = (ws4 & wc4) | (ws4 & op1) | (wc4 & op1);
    wc1 = {mj1[RW-2:0], q1oh[4] | q1oh[3]};

    // on-the-fly digit codes: c = q (q>=0) / q+4 (q<0); cm = q-1 (q>0) / q+3 (q<=0)
    q1nn  = q1oh[4] | q1oh[3] | q1oh[2];
    q1pos = q1oh[4] | q1oh[3];
    c1    = {q1oh[4] | q1oh[1] | q1oh[0], q1oh[3] | q1oh[1]};
    cm1   = {q1oh[2] | q1oh[1], q1oh[4] | q1oh[2] | q1oh[0]};
    q2nn  = q2oh[4] | q2oh[3] | q2oh[2];
    q2pos = q2oh[4] | q2oh[3];
    c2    = {q2oh[4] | q2oh[1] | q2oh[0], q2oh[3] | q2oh[1]};
    cm2   = {q2oh[2] | q2oh[1], q2oh[4] | q2oh[2] | q2oh[0]};

    // ---- step 2 operands from S_{j+1}/SM_{j+1} (div: both = D, masks = 0)
    bs2  = (q1nn  ? bs_q : bsm_q) | ({RW{c1[1]}}  & mb1) | ({RW{c1[0]}}  & lb1);
    bsm2 = (q1pos ? bs_q : bsm_q) | ({RW{cm1[1]}} & mb1) | ({RW{cm1[0]}} & lb1);
    o2p1 = ~(bs2 | hb2);
    o2p2 = ~{bs2[RW-2:0] | lb2[RW-2:0], 1'b0};
    o2m1 = bsm2 | mb2 | lb2 | hb2;
    o2m2 = {bsm2[RW-2:0] | mb2[RW-2:0] | lb2[RW-2:0], 1'b0};
    op2  = ({RW{q2oh[4]}} & o2p2) | ({RW{q2oh[3]}} & o2p1) |
           ({RW{q2oh[1]}} & o2m1) | ({RW{q2oh[0]}} & o2m2);

    // ---- step 2 CSA
    ws1x4 = {ws1[RW-3:0], 2'b00};
    wc1x4 = {wc1[RW-3:0], 2'b00};
    ws2   = ws1x4 ^ wc1x4 ^ op2;
    mj2   = (ws1x4 & wc1x4) | (ws1x4 & op2) | (wc1x4 & op2);
    wc2   = {mj2[RW-2:0], q2oh[4] | q2oh[3]};

    // ---- next partial root S_{j+2}/SM_{j+2} (sqrt; div: unchanged D)
    bs_n  = (q2nn  ? bs2 : bsm2) | ({RW{c2[1]}}  & mb2) | ({RW{c2[0]}}  & lb2);
    bsm_n = (q2pos ? bs2 : bsm2) | ({RW{cm2[1]}} & mb2) | ({RW{cm2[0]}} & lb2);
    // rows of S_{j+2}/SM_{j+2}: their top bits [57:53] are those of S_j or SM_j
    negs_n  = (q2nn  ? q1nn : q1pos) ? negs_q : negsm_q;
    negsm_n = (q2pos ? q1nn : q1pos) ? negs_q : negsm_q;
  end

  // ---- deferred on-the-fly conversion of the registered digit pair (Q coords)
  logic [QW-1:0] qc, qmc;
  always_comb begin
    logic [QW-1:0] ql1, qh1, ql2, qh2, q1v, qm1v;
    logic [4:0]    d1, d2;
    logic          d1nn, d1pos, d2nn, d2pos;
    logic [1:0]    c1, cm1, c2, cm2;
    ql1 = '0; qh1 = '0; ql2 = '0; qh2 = '0;
    for (int m = 1; m <= 30; m++) begin
      qh1[2*m-1] = pd_q[m];
      ql1[2*m]   = pd_q[m];
      qh2[2*m-1] = pd_q[m-1];
      ql2[2*m]   = pd_q[m-1];
    end
    d1    = dq_q[4:0];
    d2    = dq_q[9:5];
    d1nn  = d1[4] | d1[3] | d1[2];
    d1pos = d1[4] | d1[3];
    c1    = {d1[4] | d1[1] | d1[0], d1[3] | d1[1]};
    cm1   = {d1[2] | d1[1], d1[4] | d1[2] | d1[0]};
    d2nn  = d2[4] | d2[3] | d2[2];
    d2pos = d2[4] | d2[3];
    c2    = {d2[4] | d2[1] | d2[0], d2[3] | d2[1]};
    cm2   = {d2[2] | d2[1], d2[4] | d2[2] | d2[0]};
    q1v   = (d1nn  ? q_q : qm_q) | ({QW{c1[1]}}  & qh1) | ({QW{c1[0]}}  & ql1);
    qm1v  = (d1pos ? q_q : qm_q) | ({QW{cm1[1]}} & qh1) | ({QW{cm1[0]}} & ql1);
    qc    = (d2nn  ? q1v : qm1v) | ({QW{c2[1]}}  & qh2) | ({QW{c2[0]}}  & ql2);
    qmc   = (d2pos ? q1v : qm1v) | ({QW{cm2[1]}} & qh2) | ({QW{cm2[0]}} & ql2);
  end

  // ==========================================================================
  // 7. Exponent / denormalization pipeline (runs in the shadow of ITER)
  //    S1: xa/xb = biased exp - lz  | cmp = (ma >= mb) on the 1st ITER cycle
  //    S2: e  = div: xa - xb - !cmp ; sqrt: (xa - bias) >>> 1
  //    S3: t  = emin - e            | S4: rsh / expo | S5: sticky mask
  // ==========================================================================
  logic [EW-1:0] xa_d, xb_d, esum_d, e_d, t_d, emin_c;
  logic          cmp_d;
  logic [5:0]    rsh_d;
  logic [EW-1:0] expo_d;
  logic [CW-1:0] mask_d;
  /* verilator lint_off UNUSED */
  logic          co_xa, co_xb, co_e, co_t, co_res;
  logic [MW-1:0] cmp_sum;
  logic [RW-1:0] res_sum;
  /* verilator lint_on UNUSED */

  assign emin_c = sp_q ? EMIN_SP : EMIN_DP;

  vela_prefix_adder #(.WIDTH(EW)) u_add_xa (
    .a_i({2'b00, fa_q}), .b_i(~{7'd0, lza_q}), .cin_i(1'b1), .sum_o(xa_d), .cout_o(co_xa));
  vela_prefix_adder #(.WIDTH(EW)) u_add_xb (
    .a_i({2'b00, fb_q}), .b_i(~{7'd0, lzb_q}), .cin_i(1'b1), .sum_o(xb_d), .cout_o(co_xb));
  vela_prefix_adder #(.WIDTH(EW)) u_add_e (
    .a_i(xa_q), .b_i(sq_q ? (sp_q ? NBIAS_SP : NBIAS_DP) : ~xb_q), .cin_i(~sq_q & cmp_q),
    .sum_o(esum_d), .cout_o(co_e));
  vela_prefix_adder #(.WIDTH(EW)) u_add_t (
    .a_i(emin_c), .b_i(~e_q), .cin_i(1'b1), .sum_o(t_d), .cout_o(co_t));
  // ma >= mb (div): ws_q[54:2] = ma, bs_q[56:4] = mb on the first ITER cycle
  vela_prefix_adder #(.WIDTH(MW)) u_cmp (
    .a_i(ws_q[54:2]), .b_i(~bs_q[56:4]), .cin_i(1'b1), .sum_o(cmp_sum), .cout_o(cmp_d));

  always_comb begin
    logic tpos, tbig;
    e_d  = sq_q ? {esum_d[EW-1], esum_d[EW-1:1]} : esum_d;
    tpos = ~sq_q & ~t_q[EW-1] & (|t_q[EW-2:0]);
    tbig = (|t_q[EW-2:6]) | (&t_q[5:0]);
    if (sq_q)       rsh_d = 6'd0;
    else if (!tpos) rsh_d = {5'd0, cmp_q};
    else if (tbig)  rsh_d = 6'd63;
    else            rsh_d = t_q[5:0] + {5'd0, cmp_q};
    expo_d = tpos ? emin_c : e_q;
    for (int i = 0; i < CW; i++) begin
      mask_d[i] = ({1'b0, rsh_q} + 7'd2) >= i[6:0];
    end
  end

  // ==========================================================================
  // 8. Final cycle (ST_FIN): sign/zero of residual, Q/QM select, denormalize
  // ==========================================================================
  logic [55:0] sig_d;

  vela_prefix_adder #(.WIDTH(RW)) u_res (
    .a_i(ws_q), .b_i(wc_q), .cin_i(1'b0), .sum_o(res_sum), .cout_o(co_res));

  always_comb begin
    logic          neg, zero, stq;
    logic [CW-1:0] cq, cqm;
    /* verilator lint_off UNUSED */
    logic [CW-1:0] shq, shqm;      // only sig positions [57:3] are kept
    /* verilator lint_on UNUSED */
    neg  = res_sum[RW-1];
    zero = &(~((ws_q ^ wc_q) ^ {(ws_q[RW-2:0] | wc_q[RW-2:0]), 1'b0}));
    for (int i = 0; i < CW; i++) begin
      cq[i]  = sq_q ? qc[58-i]  : qc[60-i];
      cqm[i] = sq_q ? qmc[58-i] : qmc[60-i];
    end
    shq   = cq  >> rsh_q;
    shqm  = cqm >> rsh_q;
    stq   = |(cq & mask_q);
    sig_d = {(neg ? shqm[57:3] : shq[57:3]), neg | ~zero | stq};
  end

  // ==========================================================================
  // 9. Sequential logic
  // ==========================================================================
  // control (async reset)
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_q    <= ST_IDLE;
      cnt_q   <= 4'd0;
      done_q  <= 1'b0;
      first_q <= 1'b0;
      dv_q    <= 1'b0;
    end else begin
      done_q <= 1'b0;
      if (kill_i) begin
        st_q <= ST_IDLE;
      end else begin
        case (st_q)
          ST_IDLE: if (start_i) st_q <= ST_UNP;
          ST_UNP: begin
            first_q <= 1'b1;
            dv_q    <= 1'b0;
            if (sq_q) begin
              st_q <= ST_SQI;
            end else begin
              st_q  <= ST_ITER;
              cnt_q <= sp_q ? NIT_DIV_SP : NIT_DIV_DP;
            end
          end
          ST_SQI: begin
            st_q  <= ST_ITER;
            cnt_q <= sp_q ? NIT_SQ_SP : NIT_SQ_DP;
          end
          ST_ITER: begin
            first_q <= 1'b0;
            dv_q    <= 1'b1;
            cnt_q   <= cnt_q - 4'd1;
            if (cnt_q == 4'd1) st_q <= ST_FIN;
          end
          ST_FIN: begin
            st_q   <= ST_IDLE;
            done_q <= 1'b1;
          end
          default: st_q <= ST_IDLE;
        endcase
      end
    end
  end

  // datapath (no reset)
  always_ff @(posedge clk_i) begin
    if (st_q == ST_IDLE && start_i) begin
      a_q  <= a_i;
      b_q  <= b_i;
      sq_q <= is_sqrt_i;
      sp_q <= is_sp_i;
    end
    if (st_q == ST_UNP) begin
      spec_v_q    <= u_spec_v;
      spec_data_q <= u_spec_data;
      spec_flg_q  <= u_spec_flg;
      sign_q      <= u_sign;
      fa_q        <= ua.fexp;
      fb_q        <= ub.fexp;
      lza_q       <= ua.lz;
      lzb_q       <= ub.lz;
      par_q       <= ~(ua.fexp[0] ^ ua.lz[0]);
      ws_q        <= {5'd0, ua.m, 2'd0};
      wc_q        <= '0;
      bs_q        <= {3'd0, ub.m, 4'd0};
      bsm_q       <= {3'd0, ub.m, 4'd0};
      negs_q      <= u_negm;
      negsm_q     <= u_negm;
      q_q         <= '0;
      qm_q        <= '0;
      p_q         <= {{(ND-2){1'b0}}, 2'b10};          // digit 1
      pr_q        <= '0;                               // div: no concatenation
    end
    if (st_q == ST_SQI) begin
      ws_q    <= sqi_ws;
      wc_q    <= {sqi_tab[7:0], {(RW-8){1'b0}}};
      bs_q    <= {2'b00, sqi_s,  {(RW-7){1'b0}}};
      bsm_q   <= {2'b00, sqi_sm, {(RW-7){1'b0}}};
      negs_q  <= negm_of(row_of(sqi_s));
      negsm_q <= negm_of(row_of(sqi_sm));
      q_q     <= sqi_q;
      qm_q    <= sqi_qm;
      p_q     <= {{(ND-4){1'b0}}, 4'b1000};            // digit 3
      pr_q    <= {{(ND-4){1'b0}}, 4'b1000};
    end
    if (st_q == ST_ITER) begin
      ws_q    <= ws2;
      wc_q    <= wc2;
      bs_q    <= bs_n;
      bsm_q   <= bsm_n;
      negs_q  <= negs_n;
      negsm_q <= negsm_n;
      dq_q    <= {q2oh, q1oh};
      pd_q    <= p_q;
      p_q     <= {p_q[ND-3:0], 2'b00};
      pr_q    <= {pr_q[ND-3:0], 2'b00};
      if (dv_q) begin
        q_q  <= qc;
        qm_q <= qmc;
      end
      if (first_q) cmp_q <= cmp_d;
    end
    if (st_q != ST_IDLE) begin
      xa_q   <= xa_d;
      xb_q   <= xb_d;
      e_q    <= e_d;
      t_q    <= t_d;
      rsh_q  <= rsh_d;
      expo_q <= expo_d;
      mask_q <= mask_d;
    end
    if (st_q == ST_FIN) begin
      sig_q <= sig_d;
    end
  end

endmodule

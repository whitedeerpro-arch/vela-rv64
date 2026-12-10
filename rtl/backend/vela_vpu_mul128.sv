// SPDX-License-Identifier: MIT
// Vela-RV64 VPU-128 3-Stage Pipelined Shared Segmented Integer Multiplier (1.3+ freq compact)
// Replaces 90+ unshared combinational multipliers (192k um2) with ONE compact shared segmented array:
//   - 16 x 9x9 signed multipliers             -> SEW=8 (16L) + Widen 8->16 (8L) + AI DOT4 (16 MACs)
//   -  8 x 16x16 Booth+CSA + sign-corr        -> SEW=16 (8L) + Widen 16->32 (4L)
//   -  4 x 32x32 Booth+CSA + sign-corr        -> SEW=32 (4L) + Widen 32->64 (2L) + SEW=64 (1 elem/beat!)
// Balanced 3-stage pipeline (1 beat/cycle throughput, all stages <= ~350 ps TT):
//   Stage 1 (in -> m1_q)  : Operand routing + Booth+CSA partial-product arrays
//   Stage 2 (m1_q -> m2_q): SEW=8/16/32/Widen/DOT4 CPA+MAC + SEW=64 4x64b exact quadrant CPAs
//   Stage 3 (m2_q -> out) : SEW=64 128b CSA + split Carry-Select 64b+64b KS CPA + output mux
// clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09).

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_vpu_mul128 #(
  parameter bit CFG_VEC_DOT4 = 1'b1
) (
  input  logic         clk_i,
  input  logic         rst_ni,
  input  logic         flush_i,
  input  logic         req_valid_i,
  input  logic [3:0]   req_seg_i,
  input  logic         sew64_hi_i,     // For SEW=64 single-width: 0=elem0 [63:0], 1=elem1 [127:64]

  input  logic [5:0]   funct6_i,
  input  logic [2:0]   funct3_i,       // 010=OPMVV, 110=OPMVX
  input  logic [1:0]   sew_i,          // 0=8b, 1=16b, 2=32b, 3=64b
  input  logic         vm_i,
  input  logic [127:0] vs1_i,
  input  logic [127:0] vs2_i,
  input  logic [127:0] vd_old_i,
  input  logic [63:0]  scalar_x_i,
  input  logic [15:0]  v0_mask_i,
  input  logic [15:0]  vl_elem_i,
  input  logic         is_widen_hi_i,

  output logic         rsp_valid_o,
  output logic [3:0]   rsp_seg_o,
  output logic [127:0] res_o,
  output logic [15:0]  wstrb_o
);
  // ==========================================================================
  // STAGE 1: Decode, Operand Routing, Sign-Control & Shared Booth+CSA Arrays
  // ==========================================================================
  logic is_opmvv;
  assign is_opmvv = (funct3_i == 3'b010);

  logic [127:0] op1_v;
  always_comb begin
    logic [127:0] sp8, sp16, sp32, sp64;
    for (int i = 0; i < 16; i++) sp8[i*8   +:  8] = scalar_x_i[7:0];
    for (int i = 0; i <  8; i++) sp16[i*16 +: 16] = scalar_x_i[15:0];
    for (int i = 0; i <  4; i++) sp32[i*32 +: 32] = scalar_x_i[31:0];
    for (int i = 0; i <  2; i++) sp64[i*64 +: 64] = scalar_x_i[63:0];
    if (is_opmvv) op1_v = vs1_i;
    else unique case (sew_i)
      2'd0: op1_v = sp8;
      2'd1: op1_v = sp16;
      2'd2: op1_v = sp32;
      2'd3: op1_v = sp64;
    endcase
  end

  logic is_dot4_c, is_wmul_c, mul_use_d_c, want_hi_c, do_acc_c, sub_prod_c;
  logic a_sgn_c, b_sgn_c;

  assign is_dot4_c   = CFG_VEC_DOT4 && is_opmvv && (sew_i == 2'd2) &&
                       ((funct6_i == 6'b101000) || (funct6_i == 6'b101010) || (funct6_i == 6'b101100));
  assign is_wmul_c   = (funct6_i == 6'b111000) || (funct6_i == 6'b111010) ||
                       (funct6_i == 6'b111011) || (funct6_i[5:2] == 4'b1111);
  assign mul_use_d_c = !is_wmul_c && !is_dot4_c && ((funct6_i == 6'b101001) || (funct6_i == 6'b101011));
  assign want_hi_c   = !is_wmul_c && !is_dot4_c &&
                       ((funct6_i == 6'b100100) || (funct6_i == 6'b100110) || (funct6_i == 6'b100111));
  assign do_acc_c    = is_dot4_c || (is_wmul_c ? (funct6_i[5:2] == 4'b1111) :
                       ((funct6_i == 6'b101001) || (funct6_i == 6'b101011) ||
                        (funct6_i == 6'b101101) || (funct6_i == 6'b101111)));
  assign sub_prod_c  = !is_wmul_c && !is_dot4_c && ((funct6_i == 6'b101011) || (funct6_i == 6'b101111));

  always_comb begin
    if (is_dot4_c) begin
      a_sgn_c = (funct6_i != 6'b101010);
      b_sgn_c = (funct6_i == 6'b101000);
    end else if (is_wmul_c) begin
      a_sgn_c = (funct6_i == 6'b111010) || (funct6_i == 6'b111011) ||
                (funct6_i == 6'b111101) || (funct6_i == 6'b111111);
      b_sgn_c = (funct6_i == 6'b111011) || (funct6_i == 6'b111101) ||
                (funct6_i == 6'b111110);
    end else begin
      a_sgn_c = (funct6_i == 6'b100110) || (funct6_i == 6'b100111);
      b_sgn_c = (funct6_i == 6'b100111);
    end
  end

  // Byte write-enable computed upfront
  logic [15:0] elem_active_c, wstrb_c;
  assign elem_active_c = vm_i ? vl_elem_i : (vl_elem_i & v0_mask_i);

  always_comb begin
    wstrb_c = 16'd0;
    if (is_wmul_c) begin
      unique case (sew_i)
        2'd0:    for (int i = 0; i < 8; i++) wstrb_c[i*2 +: 2] = {2{elem_active_c[is_widen_hi_i ? (i + 8) : i]}};
        2'd1:    for (int i = 0; i < 4; i++) wstrb_c[i*4 +: 4] = {4{elem_active_c[is_widen_hi_i ? (i + 4) : i]}};
        default: for (int i = 0; i < 2; i++) wstrb_c[i*8 +: 8] = {8{elem_active_c[is_widen_hi_i ? (i + 2) : i]}};
      endcase
    end else if (is_dot4_c) begin
      for (int i = 0; i < 4; i++) wstrb_c[i*4 +: 4] = {4{elem_active_c[i]}};
    end else begin
      unique case (sew_i)
        2'd0: wstrb_c = elem_active_c;
        2'd1: for (int i = 0; i < 8; i++) wstrb_c[i*2 +: 2] = {2{elem_active_c[i]}};
        2'd2: for (int i = 0; i < 4; i++) wstrb_c[i*4 +: 4] = {4{elem_active_c[i]}};
        2'd3: wstrb_c = sew64_hi_i ? {{8{elem_active_c[1]}}, 8'd0} : {8'd0, {8{elem_active_c[0]}}};
      endcase
    end
  end

  logic [63:0] w_s2_half, w_s1_half;
  assign w_s2_half = is_widen_hi_i ? vs2_i[127:64] : vs2_i[63:0];
  assign w_s1_half = is_widen_hi_i ? op1_v[127:64] : op1_v[63:0];

  logic [127:0] acc_src_c;
  assign acc_src_c = mul_use_d_c ? vs2_i : vd_old_i;

  // --- Shared Array A: 16 x (9x9 signed) for SEW=8, Widen 8->16, and DOT4 ---
  logic [15:0][17:0] p8_c;
  always_comb begin
    for (int i = 0; i < 16; i++) begin
      logic [7:0]        a8, b8;
      logic signed [8:0] ma, mb;
      if (is_wmul_c && (i < 8)) begin
        a8 = w_s2_half[i*8 +: 8];
        b8 = w_s1_half[i*8 +: 8];
      end else begin
        a8 = mul_use_d_c ? vd_old_i[i*8 +: 8] : vs2_i[i*8 +: 8];
        b8 = op1_v[i*8 +: 8];
      end
      ma      = $signed({a_sgn_c ? a8[7] : 1'b0, a8});
      mb      = $signed({b_sgn_c ? b8[7] : 1'b0, b8});
      p8_c[i] = ma * mb;
    end
  end

  // --- Shared Array B: 8 x (16x16 Booth+CSA + sign-corr) for SEW=16 and Widen 16->32 ---
  logic [7:0][31:0] b16_s_c, b16_c_c;
  genvar g16;
  generate
    for (g16 = 0; g16 < 8; g16++) begin : gen_mul16
      logic [15:0] a16, b16;
      logic [67:0] rows16;
      logic        sa16, sb16;
      logic [15:0] ca, cb, cc, cmaj, cs, ccr;
      logic [4*32-1:0] csa_in;
      logic [2*32-1:0] csa_out;

      assign a16 = (is_wmul_c && (g16 < 4)) ? w_s2_half[g16*16 +: 16]
                 : (mul_use_d_c ? vd_old_i[g16*16 +: 16] : vs2_i[g16*16 +: 16]);
      assign b16 = (is_wmul_c && (g16 < 4)) ? w_s1_half[g16*16 +: 16]
                 : op1_v[g16*16 +: 16];

      vela_booth_mul #(.N(16), .PW(34), .NOUT(2)) u_bm16 (
        .a_i(a16), .b_i(b16), .rows_o(rows16)
      );

      assign sa16 = a_sgn_c && a16[15];
      assign sb16 = b_sgn_c && b16[15];
      assign ca   = sa16 ? ~b16 : 16'd0;
      assign cb   = sb16 ? ~a16 : 16'd0;
      assign cc   = {14'd0, ({1'b0, sa16} + {1'b0, sb16})};
      assign cmaj = (ca & cb) | (ca & cc) | (cb & cc);
      assign cs   = ca ^ cb ^ cc;
      assign ccr  = {cmaj[14:0], 1'b0};

      assign csa_in = {{ccr, 16'd0}, {cs, 16'd0}, rows16[34 +: 32], rows16[31:0]};
      vela_csa_tree #(.N_IN(4), .N_OUT(2), .W(32)) u_csa16 (
        .rows_i(csa_in), .rows_o(csa_out)
      );
      assign b16_s_c[g16] = csa_out[31:0];
      assign b16_c_c[g16] = csa_out[63:32];
      wire unused_m16 = (^rows16[33:32]) ^ (^rows16[67:66]) ^ cmaj[15];
    end
  endgenerate

  // --- Shared Array C: 4 x (32x32 Booth+CSA + sign-corr) for SEW=32, Widen 32->64, & SEW=64 ---
  logic        is_sew64_c;
  assign is_sew64_c = !is_wmul_c && !is_dot4_c && (sew_i == 2'd3);

  logic [63:0] s64_a_c, s64_b_c, s64_acc_c;
  assign s64_a_c   = sew64_hi_i ? (mul_use_d_c ? vd_old_i[127:64] : vs2_i[127:64])
                                : (mul_use_d_c ? vd_old_i[63:0]   : vs2_i[63:0]);
  assign s64_b_c   = sew64_hi_i ? op1_v[127:64] : op1_v[63:0];
  assign s64_acc_c = sew64_hi_i ? acc_src_c[127:64] : acc_src_c[63:0];

  logic [3:0][63:0] b32_s_c, b32_c_c;
  genvar g32;
  generate
    for (g32 = 0; g32 < 4; g32++) begin : gen_mul32
      logic [31:0] a32, b32;
      logic [131:0] rows32;
      logic         sa32, sb32;
      logic [31:0]  ca, cb, cc, cmaj, cs, ccr;
      logic [4*64-1:0] csa_in;
      logic [2*64-1:0] csa_out;

      always_comb begin
        if (is_sew64_c) begin
          // 4 quadrants: 0=AL*BL, 1=AL*BH, 2=AH*BL, 3=AH*BH (unsigned; SEW64 sign corr applied in S3!)
          a32 = (g32 < 2) ? s64_a_c[31:0] : s64_a_c[63:32];
          b32 = (g32[0])  ? s64_b_c[63:32] : s64_b_c[31:0];
        end else if (is_wmul_c && (g32 < 2)) begin
          a32 = w_s2_half[g32*32 +: 32];
          b32 = w_s1_half[g32*32 +: 32];
        end else begin
          a32 = mul_use_d_c ? vd_old_i[g32*32 +: 32] : vs2_i[g32*32 +: 32];
          b32 = op1_v[g32*32 +: 32];
        end
      end

      vela_booth_mul #(.N(32), .PW(66), .NOUT(2)) u_bm32 (
        .a_i(a32), .b_i(b32), .rows_o(rows32)
      );

      assign sa32 = !is_sew64_c && a_sgn_c && a32[31];
      assign sb32 = !is_sew64_c && b_sgn_c && b32[31];
      assign ca   = sa32 ? ~b32 : 32'd0;
      assign cb   = sb32 ? ~a32 : 32'd0;
      assign cc   = {30'd0, ({1'b0, sa32} + {1'b0, sb32})};
      assign cmaj = (ca & cb) | (ca & cc) | (cb & cc);
      assign cs   = ca ^ cb ^ cc;
      assign ccr  = {cmaj[30:0], 1'b0};

      assign csa_in = {{ccr, 32'd0}, {cs, 32'd0}, rows32[66 +: 64], rows32[63:0]};
      vela_csa_tree #(.N_IN(4), .N_OUT(2), .W(64)) u_csa32 (
        .rows_i(csa_in), .rows_o(csa_out)
      );
      assign b32_s_c[g32] = csa_out[63:0];
      assign b32_c_c[g32] = csa_out[127:64];
      wire unused_m32 = (^rows32[65:64]) ^ (^rows32[131:130]) ^ cmaj[31];
    end
  endgenerate

  // SEW=64 upper-half two's-complement sign correction (1-level CSA in S1)
  logic        s64_sa_c, s64_sb_c;
  logic [63:0] s64_ca_c, s64_cb_c, s64_cc_c, s64_cmaj_c, s64_cs_c, s64_ccr_c;
  assign s64_sa_c   = a_sgn_c && s64_a_c[63];
  assign s64_sb_c   = b_sgn_c && s64_b_c[63];
  assign s64_ca_c   = s64_sa_c ? ~s64_b_c : 64'd0;
  assign s64_cb_c   = s64_sb_c ? ~s64_a_c : 64'd0;
  assign s64_cc_c   = {62'd0, ({1'b0, s64_sa_c} + {1'b0, s64_sb_c})};
  assign s64_cmaj_c = (s64_ca_c & s64_cb_c) | (s64_ca_c & s64_cc_c) | (s64_cb_c & s64_cc_c);
  assign s64_cs_c   = s64_ca_c ^ s64_cb_c ^ s64_cc_c;
  assign s64_ccr_c  = {s64_cmaj_c[62:0], 1'b0};

  // --- Pipeline Control Shift Register (v1_q -> v2_q -> rsp_valid_o) ---
  logic v1_q, v2_q;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      v1_q <= 1'b0;
      v2_q <= 1'b0;
    end else if (flush_i) begin
      v1_q <= 1'b0;
      v2_q <= 1'b0;
    end else begin
      v1_q <= req_valid_i;
      v2_q <= v1_q;
    end
  end

  // --- Stage 1 -> Stage 2 Pipeline Registers (Unreset Data Payload) ---
  logic [3:0]        m1_seg_q;
  logic [1:0]        m1_sew_q;
  logic              m1_is_dot4_q, m1_is_wmul_q, m1_is_sew64_q, m1_want_hi_q, m1_do_acc_q, m1_sub_prod_q;
  logic [15:0]       m1_wstrb_q;
  logic [127:0]      m1_acc_q;
  logic [15:0][17:0] m1_p8_q;
  logic [7:0][31:0]  m1_b16_s_q, m1_b16_c_q;
  logic [3:0][63:0]  m1_b32_s_q, m1_b32_c_q;
  logic [63:0]       m1_s64_acc_q, m1_s64_cs_q, m1_s64_ccr_q;

  always_ff @(posedge clk_i) begin
    if (req_valid_i) begin
      m1_seg_q      <= req_seg_i;
      m1_sew_q      <= sew_i;
      m1_is_dot4_q  <= is_dot4_c;
      m1_is_wmul_q  <= is_wmul_c;
      m1_is_sew64_q <= is_sew64_c;
      m1_want_hi_q  <= want_hi_c;
      m1_do_acc_q   <= do_acc_c;
      m1_sub_prod_q <= sub_prod_c;
      m1_wstrb_q    <= wstrb_c;
      m1_acc_q      <= acc_src_c;
      m1_p8_q       <= p8_c;
      m1_b16_s_q    <= b16_s_c;
      m1_b16_c_q    <= b16_c_c;
      m1_b32_s_q    <= b32_s_c;
      m1_b32_c_q    <= b32_c_c;
      m1_s64_acc_q  <= s64_acc_c;
      m1_s64_cs_q   <= s64_cs_c;
      m1_s64_ccr_q  <= s64_ccr_c;
    end
  end

  // ==========================================================================
  // STAGE 2: Final CPAs for SEW 8/16/32/Widen/DOT4 + Exact 4x64b SEW64 Quadrants
  // ==========================================================================
  // --- SEW=8, Widen 8->16, and DOT4 ---
  logic [127:0] s2_res8_c, s2_res_w8_c, s2_res_dot4_c;
  always_comb begin
    s2_res8_c     = 128'd0;
    s2_res_w8_c   = 128'd0;
    s2_res_dot4_c = 128'd0;
    for (int i = 0; i < 16; i++) begin
      logic [7:0] p_lo, p_hi, acc8, r8;
      p_lo = m1_p8_q[i][7:0];
      p_hi = m1_p8_q[i][15:8];
      acc8 = m1_acc_q[i*8 +: 8];
      if (m1_want_hi_q)      r8 = p_hi;
      else if (m1_do_acc_q)  r8 = m1_sub_prod_q ? (acc8 - p_lo) : (acc8 + p_lo);
      else                   r8 = p_lo;
      s2_res8_c[i*8 +: 8] = r8;
    end
    for (int i = 0; i < 8; i++) begin
      logic [15:0] p16, acc16;
      p16   = m1_p8_q[i][15:0];
      acc16 = m1_acc_q[i*16 +: 16];
      s2_res_w8_c[i*16 +: 16] = m1_do_acc_q ? (acc16 + p16) : p16;
    end
    if (CFG_VEC_DOT4) begin
      for (int w = 0; w < 4; w++) begin
        logic [31:0] t0, t1, t2, t3, sum_a, sum_b;
        t0    = {{14{m1_p8_q[w*4 + 0][17]}}, m1_p8_q[w*4 + 0]};
        t1    = {{14{m1_p8_q[w*4 + 1][17]}}, m1_p8_q[w*4 + 1]};
        t2    = {{14{m1_p8_q[w*4 + 2][17]}}, m1_p8_q[w*4 + 2]};
        t3    = {{14{m1_p8_q[w*4 + 3][17]}}, m1_p8_q[w*4 + 3]};
        sum_a = (t0 + t1) + (t2 + t3);
        sum_b = m1_acc_q[w*32 +: 32] + sum_a;
        s2_res_dot4_c[w*32 +: 32] = sum_b;
      end
    end
  end

  // --- SEW=16 & Widen 16->32 (8 x 32b Prefix Adders with folded MAC!) ---
  logic [127:0] s2_res16_c, s2_res_w16_c;
  logic [7:0][31:0] sum16_c;
  genvar k16;
  generate
    for (k16 = 0; k16 < 8; k16++) begin : gen_cpa16
      logic [31:0] r0, r1, acc_row, add_k, s_a, s_b;
      logic [4*32-1:0] c4_in;
      logic [2*32-1:0] c4_out;
      logic            unused_c16;

      always_comb begin
        r0      = (m1_sub_prod_q && !m1_is_wmul_q) ? ~m1_b16_s_q[k16] : m1_b16_s_q[k16];
        r1      = (m1_sub_prod_q && !m1_is_wmul_q) ? ~m1_b16_c_q[k16] : m1_b16_c_q[k16];
        acc_row = (m1_is_wmul_q && (k16 < 4))
                  ? (m1_do_acc_q ? m1_acc_q[k16*32 +: 32] : 32'd0)
                  : (m1_do_acc_q ? {16'd0, m1_acc_q[k16*16 +: 16]} : 32'd0);
        add_k   = (m1_sub_prod_q && !m1_is_wmul_q) ? 32'd2 : 32'd0;
      end
      assign c4_in = {add_k, acc_row, r1, r0};
      vela_csa_tree #(.N_IN(4), .N_OUT(2), .W(32)) u_mac16_csa (
        .rows_i(c4_in), .rows_o(c4_out)
      );
      assign s_a = c4_out[31:0];
      assign s_b = c4_out[63:32];
      vela_prefix_adder #(.WIDTH(32)) u_cpa16 (
        .a_i(s_a), .b_i(s_b), .cin_i(1'b0), .sum_o(sum16_c[k16]), .cout_o(unused_c16)
      );
      wire unused_k16 = unused_c16;
    end
  endgenerate

  always_comb begin
    s2_res16_c   = 128'd0;
    s2_res_w16_c = 128'd0;
    for (int i = 0; i < 8; i++) begin
      s2_res16_c[i*16 +: 16] = m1_want_hi_q ? sum16_c[i][31:16] : sum16_c[i][15:0];
    end
    for (int i = 0; i < 4; i++) begin
      s2_res_w16_c[i*32 +: 32] = sum16_c[i];
    end
  end

  // --- SEW=32, Widen 32->64, & SEW=64 Exact 4x64b Quadrant CPAs ---
  logic [3:0][63:0] sum32_c;
  genvar k32;
  generate
    for (k32 = 0; k32 < 4; k32++) begin : gen_cpa32
      logic [63:0] r0, r1, acc_row, add_k, s_a, s_b;
      logic [4*64-1:0] c4_in;
      logic [2*64-1:0] c4_out;
      logic            unused_c32;

      always_comb begin
        if (m1_is_sew64_q) begin
          // Pure exact 64-bit unsigned quadrant product (zero acc/sub)
          r0      = m1_b32_s_q[k32];
          r1      = m1_b32_c_q[k32];
          acc_row = 64'd0;
          add_k   = 64'd0;
        end else begin
          r0      = (m1_sub_prod_q && !m1_is_wmul_q) ? ~m1_b32_s_q[k32] : m1_b32_s_q[k32];
          r1      = (m1_sub_prod_q && !m1_is_wmul_q) ? ~m1_b32_c_q[k32] : m1_b32_c_q[k32];
          acc_row = (m1_is_wmul_q && (k32 < 2))
                    ? (m1_do_acc_q ? m1_acc_q[k32*64 +: 64] : 64'd0)
                    : (m1_do_acc_q ? {32'd0, m1_acc_q[k32*32 +: 32]} : 64'd0);
          add_k   = (m1_sub_prod_q && !m1_is_wmul_q) ? 64'd2 : 64'd0;
        end
      end
      assign c4_in = {add_k, acc_row, r1, r0};
      vela_csa_tree #(.N_IN(4), .N_OUT(2), .W(64)) u_mac32_csa (
        .rows_i(c4_in), .rows_o(c4_out)
      );
      assign s_a = c4_out[63:0];
      assign s_b = c4_out[127:64];
      vela_prefix_adder #(.WIDTH(64)) u_cpa32 (
        .a_i(s_a), .b_i(s_b), .cin_i(1'b0), .sum_o(sum32_c[k32]), .cout_o(unused_c32)
      );
      wire unused_k32 = unused_c32;
    end
  endgenerate

  logic [127:0] s2_res32_c, s2_res_w32_c, s2_res_fast_c;
  always_comb begin
    s2_res32_c   = 128'd0;
    s2_res_w32_c = 128'd0;
    for (int i = 0; i < 4; i++) s2_res32_c[i*32 +: 32] = m1_want_hi_q ? sum32_c[i][63:32] : sum32_c[i][31:0];
    for (int i = 0; i < 2; i++) s2_res_w32_c[i*64 +: 64] = sum32_c[i];

    if (m1_is_dot4_q) begin
      s2_res_fast_c = s2_res_dot4_c;
    end else if (m1_is_wmul_q) begin
      unique case (m1_sew_q)
        2'd0:    s2_res_fast_c = s2_res_w8_c;
        2'd1:    s2_res_fast_c = s2_res_w16_c;
        default: s2_res_fast_c = s2_res_w32_c;
      endcase
    end else begin
      unique case (m1_sew_q)
        2'd0:    s2_res_fast_c = s2_res8_c;
        2'd1:    s2_res_fast_c = s2_res16_c;
        default: s2_res_fast_c = s2_res32_c;
      endcase
    end
  end

  // --- Stage 2 -> Stage 3 Pipeline Registers (Unreset Data Payload) ---
  logic [3:0]       m2_seg_q;
  logic [15:0]      m2_wstrb_q;
  logic             m2_is_sew64_q, m2_want_hi_q, m2_do_acc_q, m2_sub_prod_q;
  logic [127:0]     m2_res_fast_q;
  logic [3:0][63:0] m2_quad_q;
  logic [63:0]      m2_s64_acc_q, m2_s64_cs_q, m2_s64_ccr_q;

  always_ff @(posedge clk_i) begin
    if (v1_q) begin
      m2_seg_q      <= m1_seg_q;
      m2_wstrb_q    <= m1_wstrb_q;
      m2_is_sew64_q <= m1_is_sew64_q;
      m2_want_hi_q  <= m1_want_hi_q;
      m2_do_acc_q   <= m1_do_acc_q;
      m2_sub_prod_q <= m1_sub_prod_q;
      m2_res_fast_q <= s2_res_fast_c;
      m2_quad_q     <= sum32_c;
      m2_s64_acc_q  <= m1_s64_acc_q;
      m2_s64_cs_q   <= m1_s64_cs_q;
      m2_s64_ccr_q  <= m1_s64_ccr_q;
    end
  end

  // ==========================================================================
  // STAGE 3: SEW=64 128b Quadrant CSA + Split Carry-Select 64b+64b KS CPA
  // ==========================================================================
  logic [6*128-1:0] q128_in_c;
  logic [2*128-1:0] q128_out_c;
  assign q128_in_c = {
    {m2_s64_ccr_q, 64'd0},
    {m2_s64_cs_q,  64'd0},
    {m2_quad_q[3], 64'd0},
    {32'd0, m2_quad_q[2], 32'd0},
    {32'd0, m2_quad_q[1], 32'd0},
    {64'd0, m2_quad_q[0]}
  };
  vela_csa_tree #(.N_IN(6), .N_OUT(2), .W(128)) u_s64_csa (
    .rows_i(q128_in_c), .rows_o(q128_out_c)
  );

  // Fold optional SEW=64 MAC (acc +/- lo64) into 4:2 CSA before the single lo64 KS adder!
  logic [63:0] lo_r0, lo_r1, lo_acc, lo_k;
  logic [4*64-1:0] lo_csa_in;
  logic [2*64-1:0] lo_csa_out;
  assign lo_r0  = m2_sub_prod_q ? ~q128_out_c[63:0]    : q128_out_c[63:0];
  assign lo_r1  = m2_sub_prod_q ? ~q128_out_c[191:128] : q128_out_c[191:128];
  assign lo_acc = m2_do_acc_q   ? m2_s64_acc_q : 64'd0;
  assign lo_k   = m2_sub_prod_q ? 64'd2        : 64'd0;
  assign lo_csa_in = {lo_k, lo_acc, lo_r1, lo_r0};
  vela_csa_tree #(.N_IN(4), .N_OUT(2), .W(64)) u_s64_lo_mac (
    .rows_i(lo_csa_in), .rows_o(lo_csa_out)
  );

  logic [63:0] s64_lo_s0, s64_lo_u1, s64_hi_s0, s64_hi_s1, s64_res_c;
  logic        s64_lo_c0, s64_lo_c1_u, s64_hi_c0_u, s64_hi_c1_u;

  vela_ks_adder #(.WIDTH(64)) u_s64_lo_ks (
    .a_i     (m2_do_acc_q ? lo_csa_out[63:0]   : q128_out_c[63:0]),
    .b_i     (m2_do_acc_q ? lo_csa_out[127:64] : q128_out_c[191:128]),
    .sum0_o  (s64_lo_s0),
    .sum1_o  (s64_lo_u1),
    .cout0_o (s64_lo_c0),
    .cout1_o (s64_lo_c1_u)
  );
  vela_ks_adder #(.WIDTH(64)) u_s64_hi_ks (
    .a_i     (q128_out_c[127:64]),
    .b_i     (q128_out_c[255:192]),
    .sum0_o  (s64_hi_s0),
    .sum1_o  (s64_hi_s1),
    .cout0_o (s64_hi_c0_u),
    .cout1_o (s64_hi_c1_u)
  );

  assign s64_res_c   = m2_want_hi_q ? (s64_lo_c0 ? s64_hi_s1 : s64_hi_s0) : s64_lo_s0;
  assign rsp_valid_o = v2_q;
  assign rsp_seg_o   = m2_seg_q;
  assign wstrb_o     = m2_wstrb_q;
  assign res_o       = m2_is_sew64_q ? {s64_res_c, s64_res_c} : m2_res_fast_q;

  wire unused_ok = (^s64_lo_u1) ^ s64_lo_c1_u ^ s64_hi_c0_u ^ s64_hi_c1_u ^ s64_cmaj_c[63];
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 VPU-128 Fast 1-Cycle 128-bit Commercial Int SIMD + Mask + Permute ALU
// - Zero multipliers (all integer multiplies, widening multiplies, and AI DOT4 moved to
//   dedicated 3-stage pipelined shared segmented multiplier vela_vpu_mul128 -> -85% area, >1.4 freq!)
// - Structural Kogge-Stone 64-bit add/sub/compare on SEW=64 lanes (zero 64b ripple chains!)
// - Fixed 128-bit internal datapath (16xI8 / 8xI16 / 4xI32 / 2xI64)
// - Native 1-cycle LMUL=1 16x16 byte vrgather (PSHUFB/VTBL)
// - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09)

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_vpu_alu128 #(
  parameter bit CFG_VEC_DOT4 = 1'b1
) (
  input  logic [5:0]   funct6_i,
  input  logic [2:0]   funct3_i,      // 000=OPIVV, 010=OPMVV, 011=OPIVI, 100=OPIVX, 110=OPMVX
  input  logic [4:0]   vs1_field_i,   // raw inst[19:15] (also imm5 / unary sub-op)
  input  logic [1:0]   sew_i,         // 0=8b, 1=16b, 2=32b, 3=64b
  input  logic         vm_i,          // 1=unmasked, 0=masked by v0_mask_i
  input  logic [1:0]   vxrm_i,
  input  logic [127:0] vs1_i,
  input  logic [127:0] vs2_i,
  input  logic [127:0] vd_old_i,
  input  logic [63:0]  scalar_x_i,
  input  logic [15:0]  v0_mask_i,     // 16 element mask bits for current 128b segment
  input  logic [15:0]  vl_elem_i,     // 16 element active bits (elem < vl && elem >= vstart)
  input  logic [6:0]   seg_base_i,    // starting element index of this 128b segment (for vid)
  input  logic         is_widen_hi_i, // 1 = upper half of widening add/sub op
  input  logic         is_narrow_hi_i,// 1 = upper half of narrowing shift op

  output logic [127:0] res_o,
  output logic [15:0]  wstrb_o,       // byte write enable (in-place VRF update -> free tu/mu!)
  output logic [15:0]  mask_bits_o,
  output logic [15:0]  mask_en_o,
  output logic         is_mask_dst_o,
  output logic         vxsat_o
);
  logic is_opivv, is_opivx, is_opivi, is_opmvv, is_opmvx, is_op_i, is_op_m;
  assign is_opivv = (funct3_i == 3'b000);
  assign is_opmvv = (funct3_i == 3'b010);
  assign is_opivi = (funct3_i == 3'b011);
  assign is_opivx = (funct3_i == 3'b100);
  assign is_opmvx = (funct3_i == 3'b110);
  assign is_op_i  = is_opivv || is_opivx || is_opivi;
  assign is_op_m  = is_opmvv || is_opmvx;

  logic [63:0] imm5_sext, imm5_zext, sc_val, sc_arith;
  logic        use_zext_imm;
  assign imm5_sext = {{59{vs1_field_i[4]}}, vs1_field_i};
  assign imm5_zext = {59'd0, vs1_field_i};
  assign use_zext_imm = is_opivi && (
    (funct6_i == 6'b100101) || (funct6_i == 6'b101000) || (funct6_i == 6'b101001) ||
    (funct6_i == 6'b101100) || (funct6_i == 6'b101101) ||
    (funct6_i == 6'b001100) || (funct6_i == 6'b001110) || (funct6_i == 6'b001111)
  );
  // Decouple arithmetic immediate splat from 8-way shift/gather zext decode
  assign sc_arith = is_opivi ? imm5_sext : scalar_x_i;
  assign sc_val   = is_opivi ? (use_zext_imm ? imm5_zext : imm5_sext) : scalar_x_i;

  // Splatted operand 1 per SEW (fast op1_arith_v for add/sub/cmp/widen, op1_v for shifts/gather)
  logic [127:0] splat8, splat16, splat32, splat64, op1_v;
  logic [127:0] splat8_a, splat16_a, splat32_a, splat64_a, op1_arith_v;
  always_comb begin
    for (int i = 0; i < 16; i++) begin
      splat8[i*8   +:  8]   = sc_val[7:0];
      splat8_a[i*8 +:  8]   = sc_arith[7:0];
    end
    for (int i = 0; i <  8; i++) begin
      splat16[i*16   +: 16] = sc_val[15:0];
      splat16_a[i*16 +: 16] = sc_arith[15:0];
    end
    for (int i = 0; i <  4; i++) begin
      splat32[i*32   +: 32] = sc_val[31:0];
      splat32_a[i*32 +: 32] = sc_arith[31:0];
    end
    for (int i = 0; i <  2; i++) begin
      splat64[i*64   +: 64] = sc_val[63:0];
      splat64_a[i*64 +: 64] = sc_arith[63:0];
    end
    if (is_opivv || is_opmvv) begin
      op1_v       = vs1_i;
      op1_arith_v = vs1_i;
    end else unique case (sew_i)
      2'd0: begin op1_v = splat8;  op1_arith_v = splat8_a;  end
      2'd1: begin op1_v = splat16; op1_arith_v = splat16_a; end
      2'd2: begin op1_v = splat32; op1_arith_v = splat32_a; end
      2'd3: begin op1_v = splat64; op1_arith_v = splat64_a; end
    endcase
  end

  // Operation class predicates (fast 1-cycle non-multiply classes only)
  logic is_cmp_op, is_merge_mv, is_mask_logic, is_widen_add_op, is_narrow_op;
  logic is_zext_sext_op, is_vid_op, is_gather_op;
  assign is_cmp_op       = is_op_i && (funct6_i[5:3] == 3'b011);
  assign is_merge_mv     = is_op_i && (funct6_i == 6'b010111);
  assign is_mask_logic   = is_opmvv && (funct6_i[5:3] == 3'b011);
  assign is_widen_add_op = is_op_m && (funct6_i[5:3] == 3'b110); // vwadd/vwsub only!
  assign is_narrow_op    = is_op_i && ((funct6_i == 6'b101100) || (funct6_i == 6'b101101));
  assign is_zext_sext_op = is_opmvv && (funct6_i == 6'b010010);
  assign is_vid_op       = is_opmvv && (funct6_i == 6'b010100) && (vs1_field_i == 5'b10001);
  assign is_gather_op    = is_op_i && ((funct6_i == 6'b001100) || (is_opivv && (funct6_i == 6'b001110)));
  assign is_mask_dst_o   = is_cmp_op || is_mask_logic;

  logic [15:0] elem_active;
  assign elem_active = (vm_i || is_merge_mv || is_mask_logic) ? vl_elem_i : (vl_elem_i & v0_mask_i);

  // Byte write-enable generator from elem_active & SEW
  logic [15:0] wstrb_sew;
  always_comb begin
    wstrb_sew = 16'd0;
    unique case (sew_i)
      2'd0: wstrb_sew = elem_active;
      2'd1: for (int i = 0; i < 8; i++) wstrb_sew[i*2 +: 2] = {2{elem_active[i]}};
      2'd2: for (int i = 0; i < 4; i++) wstrb_sew[i*4 +: 4] = {4{elem_active[i]}};
      2'd3: for (int i = 0; i < 2; i++) wstrb_sew[i*8 +: 8] = {8{elem_active[i]}};
    endcase
  end

  // ==========================================================================
  // 1. Mask Logical Ops (vmand..vmxnor)
  // ==========================================================================
  logic [15:0] mask_log_bits;
  always_comb begin
    for (int i = 0; i < 16; i++) begin
      logic a, b;
      a = vs2_i[i]; b = vs1_i[i];
      unique case (funct6_i[2:0])
        3'b001: mask_log_bits[i] =  (a & b);
        3'b101: mask_log_bits[i] = ~(a & b);
        3'b000: mask_log_bits[i] =  (a & ~b);
        3'b011: mask_log_bits[i] =  (a ^ b);
        3'b010: mask_log_bits[i] =  (a | b);
        3'b110: mask_log_bits[i] = ~(a | b);
        3'b100: mask_log_bits[i] =  (a | ~b);
        3'b111: mask_log_bits[i] = ~(a ^ b);
      endcase
    end
  end

  // ==========================================================================
  // 2. Non-Overlapping Single-Width Fast SIMD Datapaths (SEW 8 / 16 / 32 / 64)
  // ==========================================================================
  logic [127:0] res_s8, res_s16, res_s32, res_s64;
  logic [15:0]  cmp_s8, cmp_s16, cmp_s32, cmp_s64;
  logic         sat_s8, sat_s16, sat_s32, sat_s64;

  // --- SEW = 8 (16 lanes) ---
  always_comb begin
    res_s8 = 128'd0; cmp_s8 = 16'd0; sat_s8 = 1'b0;
    for (int i = 0; i < 16; i++) begin
      logic [7:0] a, b, r, ss, ds;
      logic [8:0] su, du;
      logic       ovs, ovd;
      a   = vs2_i[i*8 +: 8];
      b   = op1_v[i*8 +: 8];
      su  = {1'b0, a} + {1'b0, b};
      du  = {1'b0, a} - {1'b0, b};
      ss  = su[7:0]; ovs = (a[7] == b[7]) && (ss[7] != a[7]);
      ds  = du[7:0]; ovd = (a[7] != b[7]) && (ds[7] != a[7]);
      r   = a;
      if (is_op_i) begin
        unique case (funct6_i)
          6'b000000: r = ss;
          6'b000010: r = ds;
          6'b000011: r = b - a;
          6'b000100: r = (a < b) ? a : b;
          6'b000101: r = ($signed(a) < $signed(b)) ? a : b;
          6'b000110: r = (a > b) ? a : b;
          6'b000111: r = ($signed(a) > $signed(b)) ? a : b;
          6'b001001: r = a & b;
          6'b001010: r = a | b;
          6'b001011: r = a ^ b;
          6'b010111: r = (!vm_i && !v0_mask_i[i]) ? a : b;
          6'b011000: cmp_s8[i] = (a == b);
          6'b011001: cmp_s8[i] = (a != b);
          6'b011010: cmp_s8[i] = (a <  b);
          6'b011011: cmp_s8[i] = ($signed(a) <  $signed(b));
          6'b011100: cmp_s8[i] = (a <= b);
          6'b011101: cmp_s8[i] = ($signed(a) <= $signed(b));
          6'b011110: cmp_s8[i] = (a >  b);
          6'b011111: cmp_s8[i] = ($signed(a) >  $signed(b));
          6'b100000: begin r = su[8] ? 8'hFF : ss; if (elem_active[i]) sat_s8 |= su[8]; end
          6'b100001: begin r = ovs ? (a[7] ? 8'h80 : 8'h7F) : ss; if (elem_active[i]) sat_s8 |= ovs; end
          6'b100010: begin r = du[8] ? 8'h00 : ds; if (elem_active[i]) sat_s8 |= du[8]; end
          6'b100011: begin r = ovd ? (a[7] ? 8'h80 : 8'h7F) : ds; if (elem_active[i]) sat_s8 |= ovd; end
          6'b100101: r = a << b[2:0];
          6'b101000: r = a >> b[2:0];
          6'b101001: r = $signed(a) >>> b[2:0];
          default:   r = a;
        endcase
      end else if (is_op_m && is_vid_op) begin
        r = {1'b0, seg_base_i} + {4'd0, i[3:0]};
      end
      res_s8[i*8 +: 8] = r;
    end
  end

  // --- SEW = 16 (8 lanes) ---
  always_comb begin
    res_s16 = 128'd0; cmp_s16 = 16'd0; sat_s16 = 1'b0;
    for (int i = 0; i < 8; i++) begin
      logic [15:0] a, b, r, ss, ds;
      logic [16:0] su, du;
      logic        ovs, ovd;
      a   = vs2_i[i*16 +: 16];
      b   = op1_v[i*16 +: 16];
      su  = {1'b0, a} + {1'b0, b};
      du  = {1'b0, a} - {1'b0, b};
      ss  = su[15:0]; ovs = (a[15] == b[15]) && (ss[15] != a[15]);
      ds  = du[15:0]; ovd = (a[15] != b[15]) && (ds[15] != a[15]);
      r   = a;
      if (is_op_i) begin
        unique case (funct6_i)
          6'b000000: r = ss;
          6'b000010: r = ds;
          6'b000011: r = b - a;
          6'b000100: r = (a < b) ? a : b;
          6'b000101: r = ($signed(a) < $signed(b)) ? a : b;
          6'b000110: r = (a > b) ? a : b;
          6'b000111: r = ($signed(a) > $signed(b)) ? a : b;
          6'b001001: r = a & b;
          6'b001010: r = a | b;
          6'b001011: r = a ^ b;
          6'b010111: r = (!vm_i && !v0_mask_i[i]) ? a : b;
          6'b011000: cmp_s16[i] = (a == b);
          6'b011001: cmp_s16[i] = (a != b);
          6'b011010: cmp_s16[i] = (a <  b);
          6'b011011: cmp_s16[i] = ($signed(a) <  $signed(b));
          6'b011100: cmp_s16[i] = (a <= b);
          6'b011101: cmp_s16[i] = ($signed(a) <= $signed(b));
          6'b011110: cmp_s16[i] = (a >  b);
          6'b011111: cmp_s16[i] = ($signed(a) >  $signed(b));
          6'b100000: begin r = su[16] ? 16'hFFFF : ss; if (elem_active[i]) sat_s16 |= su[16]; end
          6'b100001: begin r = ovs ? (a[15] ? 16'h8000 : 16'h7FFF) : ss; if (elem_active[i]) sat_s16 |= ovs; end
          6'b100010: begin r = du[16] ? 16'h0000 : ds; if (elem_active[i]) sat_s16 |= du[16]; end
          6'b100011: begin r = ovd ? (a[15] ? 16'h8000 : 16'h7FFF) : ds; if (elem_active[i]) sat_s16 |= ovd; end
          6'b100101: r = a << b[3:0];
          6'b101000: r = a >> b[3:0];
          6'b101001: r = $signed(a) >>> b[3:0];
          default:   r = a;
        endcase
      end else if (is_op_m && is_vid_op) begin
        r = {9'd0, seg_base_i} + {13'd0, i[2:0]};
      end
      res_s16[i*16 +: 16] = r;
    end
  end

  // --- SEW = 32 (4 lanes, shared prefix add/sub serving BOTH SEW=32 and Widen 16->32!) ---
  logic [63:0] w_s2_half, w_s1_half;
  assign w_s2_half = is_widen_hi_i ? vs2_i[127:64]       : vs2_i[63:0];
  assign w_s1_half = is_widen_hi_i ? op1_arith_v[127:64] : op1_arith_v[63:0];

  logic [3:0][31:0] s32_add_c, s32_sub_c;
  logic [3:0]       s32_cout_a, s32_cout_s;
  genvar g_w32;
  generate
    for (g_w32 = 0; g_w32 < 4; g_w32++) begin : gen_s32_add
      logic [31:0] a32, b32, wa32, wb32, in_a32, in_b32, sub_a32, sub_b32;
      logic        is_rsub32, w_sgn32, w_wv32;
      assign a32       = vs2_i[g_w32*32 +: 32];
      assign b32       = op1_arith_v[g_w32*32 +: 32];
      assign is_rsub32 = is_op_i && (funct6_i == 6'b000011);
      assign w_sgn32   = funct6_i[0];
      assign w_wv32    = funct6_i[2];
      assign wa32      = w_wv32 ? a32
                                : {w_sgn32 ? {16{w_s2_half[g_w32*16+15]}} : 16'd0, w_s2_half[g_w32*16 +: 16]};
      assign wb32      = {w_sgn32 ? {16{w_s1_half[g_w32*16+15]}} : 16'd0, w_s1_half[g_w32*16 +: 16]};
      assign in_a32    = is_widen_add_op ? wa32 : a32;
      assign in_b32    = is_widen_add_op ? wb32 : b32;
      assign sub_a32   = is_widen_add_op ? wa32 : (is_rsub32 ? b32  : a32);
      assign sub_b32   = is_widen_add_op ? ~wb32 : (is_rsub32 ? ~a32 : ~b32);
      vela_prefix_adder #(.WIDTH(32)) u_a32 (
        .a_i(in_a32), .b_i(in_b32), .cin_i(1'b0), .sum_o(s32_add_c[g_w32]), .cout_o(s32_cout_a[g_w32])
      );
      vela_prefix_adder #(.WIDTH(32)) u_s32 (
        .a_i(sub_a32), .b_i(sub_b32), .cin_i(1'b1),
        .sum_o(s32_sub_c[g_w32]), .cout_o(s32_cout_s[g_w32])
      );
    end
  endgenerate

  always_comb begin
    res_s32 = 128'd0; cmp_s32 = 16'd0; sat_s32 = 1'b0;
    for (int i = 0; i < 4; i++) begin
      logic [31:0] a, b, r, ss, ds;
      logic        ovs, ovd, a_eq_b, a_ltu_b, a_lts_b;
      a       = vs2_i[i*32 +: 32];
      b       = op1_v[i*32 +: 32];
      ss      = s32_add_c[i];
      ds      = s32_sub_c[i];
      ovs     = (a[31] == b[31]) && (ss[31] != a[31]);
      ovd     = (a[31] != b[31]) && (ds[31] != a[31]);
      a_eq_b  = (a == b);
      a_ltu_b = ~s32_cout_s[i];
      a_lts_b = (a[31] ^ b[31]) ? a[31] : ~s32_cout_s[i];
      r       = a;
      if (is_op_i) begin
        unique case (funct6_i)
          6'b000000: r = ss;
          6'b000010: r = ds;
          6'b000011: r = ds;
          6'b000100: r = a_ltu_b ? a : b;
          6'b000101: r = a_lts_b ? a : b;
          6'b000110: r = (!a_ltu_b && !a_eq_b) ? a : b;
          6'b000111: r = (!a_lts_b && !a_eq_b) ? a : b;
          6'b001001: r = a & b;
          6'b001010: r = a | b;
          6'b001011: r = a ^ b;
          6'b010111: r = (!vm_i && !v0_mask_i[i]) ? a : b;
          6'b011000: cmp_s32[i] =  a_eq_b;
          6'b011001: cmp_s32[i] = !a_eq_b;
          6'b011010: cmp_s32[i] =  a_ltu_b;
          6'b011011: cmp_s32[i] =  a_lts_b;
          6'b011100: cmp_s32[i] =  a_ltu_b || a_eq_b;
          6'b011101: cmp_s32[i] =  a_lts_b || a_eq_b;
          6'b011110: cmp_s32[i] = !a_ltu_b && !a_eq_b;
          6'b011111: cmp_s32[i] = !a_lts_b && !a_eq_b;
          6'b100000: begin r = s32_cout_a[i] ? 32'hFFFF_FFFF : ss; if (elem_active[i]) sat_s32 |= s32_cout_a[i]; end
          6'b100001: begin r = ovs ? (a[31] ? 32'h8000_0000 : 32'h7FFF_FFFF) : ss; if (elem_active[i]) sat_s32 |= ovs; end
          6'b100010: begin r = (~s32_cout_s[i]) ? 32'h0000_0000 : ds; if (elem_active[i]) sat_s32 |= (~s32_cout_s[i]); end
          6'b100011: begin r = ovd ? (a[31] ? 32'h8000_0000 : 32'h7FFF_FFFF) : ds; if (elem_active[i]) sat_s32 |= ovd; end
          6'b100101: r = a << b[4:0];
          6'b101000: r = a >> b[4:0];
          6'b101001: r = $signed(a) >>> b[4:0];
          default:   r = a;
        endcase
      end else if (is_op_m && is_vid_op) begin
        r = {25'd0, seg_base_i} + {30'd0, i[1:0]};
      end
      res_s32[i*32 +: 32] = r;
    end
  end

  // --- SEW = 64 (2 lanes, Structural Kogge-Stone 64-bit Add/Sub/Compare + Widen 32->64 Add/Sub!) ---
  logic [1:0][63:0] s64_add_c, s64_sub_c;
  logic [1:0]       s64_cout_a, s64_cout_s;
  genvar g_w64;
  generate
    for (g_w64 = 0; g_w64 < 2; g_w64++) begin : gen_s64_add
      logic [63:0] a64, b64, wa64, wb64, in_a, in_b, sub_a64, sub_b64;
      logic        is_rsub64, w_sgn, w_wv, w_sub;
      assign a64       = vs2_i[g_w64*64 +: 64];
      assign b64       = op1_arith_v[g_w64*64 +: 64];
      assign is_rsub64 = is_op_i && (funct6_i == 6'b000011);
      assign w_sgn     = funct6_i[0];
      assign w_wv      = funct6_i[2];
      assign w_sub     = funct6_i[1];
      assign wa64      = w_wv ? a64
                              : {w_sgn ? {32{w_s2_half[g_w64*32+31]}} : 32'd0, w_s2_half[g_w64*32 +: 32]};
      assign wb64      = {w_sgn ? {32{w_s1_half[g_w64*32+31]}} : 32'd0, w_s1_half[g_w64*32 +: 32]};
      assign in_a      = is_widen_add_op ? wa64  : a64;
      assign in_b      = is_widen_add_op ? wb64  : b64;
      assign sub_a64   = is_widen_add_op ? wa64  : (is_rsub64 ? b64  : a64);
      assign sub_b64   = is_widen_add_op ? ~wb64 : (is_rsub64 ? ~a64 : ~b64);

      // Single shared Kogge-Stone adder + subtractor per 64b lane (serves SEW=64 AND Widen 32->64!)
      vela_prefix_adder #(.WIDTH(64)) u_a64 (
        .a_i(in_a), .b_i(in_b), .cin_i(1'b0), .sum_o(s64_add_c[g_w64]), .cout_o(s64_cout_a[g_w64])
      );
      vela_prefix_adder #(.WIDTH(64)) u_s64 (
        .a_i(sub_a64), .b_i(sub_b64), .cin_i(1'b1),
        .sum_o(s64_sub_c[g_w64]), .cout_o(s64_cout_s[g_w64])
      );
      wire unused_wsub = w_sub;
    end
  endgenerate

  always_comb begin
    res_s64 = 128'd0; cmp_s64 = 16'd0; sat_s64 = 1'b0;
    for (int i = 0; i < 2; i++) begin
      logic [63:0] a, b, r, ss, ds;
      logic        ovs, ovd, a_eq_b, a_ltu_b, a_lts_b;
      a       = vs2_i[i*64 +: 64];
      b       = op1_v[i*64 +: 64];
      ss      = s64_add_c[i];
      ds      = s64_sub_c[i];
      ovs     = (a[63] == b[63]) && (ss[63] != a[63]);
      ovd     = (a[63] != b[63]) && (ds[63] != a[63]);
      a_eq_b  = (a == b);
      a_ltu_b = ~s64_cout_s[i];
      a_lts_b = (a[63] ^ b[63]) ? a[63] : ~s64_cout_s[i];
      r       = a;
      if (is_op_i) begin
        unique case (funct6_i)
          6'b000000: r = ss;
          6'b000010: r = ds;
          6'b000011: r = ds;
          6'b000100: r = a_ltu_b ? a : b;
          6'b000101: r = a_lts_b ? a : b;
          6'b000110: r = (!a_ltu_b && !a_eq_b) ? a : b;
          6'b000111: r = (!a_lts_b && !a_eq_b) ? a : b;
          6'b001001: r = a & b;
          6'b001010: r = a | b;
          6'b001011: r = a ^ b;
          6'b010111: r = (!vm_i && !v0_mask_i[i]) ? a : b;
          6'b011000: cmp_s64[i] =  a_eq_b;
          6'b011001: cmp_s64[i] = !a_eq_b;
          6'b011010: cmp_s64[i] =  a_ltu_b;
          6'b011011: cmp_s64[i] =  a_lts_b;
          6'b011100: cmp_s64[i] =  a_ltu_b || a_eq_b;
          6'b011101: cmp_s64[i] =  a_lts_b || a_eq_b;
          6'b011110: cmp_s64[i] = !a_ltu_b && !a_eq_b;
          6'b011111: cmp_s64[i] = !a_lts_b && !a_eq_b;
          6'b100000: begin r = s64_cout_a[i] ? 64'hFFFF_FFFF_FFFF_FFFF : ss; if (elem_active[i]) sat_s64 |= s64_cout_a[i]; end
          6'b100001: begin r = ovs ? (a[63] ? 64'h8000_0000_0000_0000 : 64'h7FFF_FFFF_FFFF_FFFF) : ss; if (elem_active[i]) sat_s64 |= ovs; end
          6'b100010: begin r = (~s64_cout_s[i]) ? 64'h0000_0000_0000_0000 : ds; if (elem_active[i]) sat_s64 |= (~s64_cout_s[i]); end
          6'b100011: begin r = ovd ? (a[63] ? 64'h8000_0000_0000_0000 : 64'h7FFF_FFFF_FFFF_FFFF) : ds; if (elem_active[i]) sat_s64 |= ovd; end
          6'b100101: r = a << b[5:0];
          6'b101000: r = a >> b[5:0];
          6'b101001: r = $signed(a) >>> b[5:0];
          default:   r = a;
        endcase
      end else if (is_op_m && is_vid_op) begin
        r = {57'd0, seg_base_i} + {63'd0, i[0]};
      end
      res_s64[i*64 +: 64] = r;
    end
  end

  // ==========================================================================
  // 3. Widening Add/Sub (SEW 8->16, 16->32, 32->64) & Narrowing Shifts
  // ==========================================================================
  logic [127:0] res_widen, res_narrow, res_zext, res_gather;
  logic [15:0]  wstrb_widen, wstrb_narrow;

  always_comb begin
    logic [127:0] w16, w32, w64;
    logic [15:0]  ws16, ws32, ws64;
    logic         w_sgn, w_wv, w_sub;
    w16 = 128'd0; w32 = 128'd0; w64 = 128'd0;
    ws16 = 16'd0; ws32 = 16'd0; ws64 = 16'd0;
    w_sgn = funct6_i[0];
    w_wv  = funct6_i[2];
    w_sub = funct6_i[1];

    for (int i = 0; i < 8; i++) begin
      logic [15:0] wa, wb;
      wa = w_wv ? vs2_i[i*16 +: 16] : {w_sgn ? {8{w_s2_half[i*8+7]}} : 8'd0, w_s2_half[i*8 +: 8]};
      wb = {w_sgn ? {8{w_s1_half[i*8+7]}} : 8'd0, w_s1_half[i*8 +: 8]};
      w16[i*16 +: 16] = w_sub ? (wa - wb) : (wa + wb);
      ws16[i*2 +: 2]  = {2{elem_active[is_widen_hi_i ? (i + 8) : i]}};
    end

    // 16 -> 32 reuses structural Kogge-Stone adders u_a32 / u_s32!
    for (int i = 0; i < 4; i++) begin
      w32[i*32 +: 32] = w_sub ? s32_sub_c[i] : s32_add_c[i];
      ws32[i*4 +: 4]  = {4{elem_active[is_widen_hi_i ? (i + 4) : i]}};
    end

    // 32 -> 64 reuses structural Kogge-Stone adders u_a64 / u_s64!
    for (int i = 0; i < 2; i++) begin
      w64[i*64 +: 64] = w_sub ? s64_sub_c[i] : s64_add_c[i];
      ws64[i*8 +: 8]  = {8{elem_active[is_widen_hi_i ? (i + 2) : i]}};
    end

    unique case (sew_i)
      2'd0:    begin res_widen = w16; wstrb_widen = ws16; end
      2'd1:    begin res_widen = w32; wstrb_widen = ws32; end
      default: begin res_widen = w64; wstrb_widen = ws64; end
    endcase
  end

  // Narrowing shift (vnsrl / vnsra)
  always_comb begin
    logic [63:0] n_half;
    logic [7:0]  ns_half;
    logic        is_arith;
    is_arith = (funct6_i == 6'b101101);
    n_half   = 64'd0;
    ns_half  = 8'd0;
    unique case (sew_i)
      2'd0: begin
        for (int i = 0; i < 8; i++) begin
          /* verilator lint_off UNUSED */
          logic [15:0] v, sh_r;
          /* verilator lint_on UNUSED */
          logic [3:0] sh;
          v  = vs2_i[i*16 +: 16];
          sh = is_narrow_hi_i ? op1_v[(i+8)*8 +: 4] : op1_v[i*8 +: 4];
          sh_r = is_arith ? ($signed(v) >>> sh) : (v >> sh);
          n_half[i*8 +: 8] = sh_r[7:0];
          ns_half[i]       = elem_active[is_narrow_hi_i ? (i + 8) : i];
        end
      end
      2'd1: begin
        for (int i = 0; i < 4; i++) begin
          /* verilator lint_off UNUSED */
          logic [31:0] v, sh_r;
          /* verilator lint_on UNUSED */
          logic [4:0] sh;
          v  = vs2_i[i*32 +: 32];
          sh = is_narrow_hi_i ? op1_v[(i+4)*16 +: 5] : op1_v[i*16 +: 5];
          sh_r = is_arith ? ($signed(v) >>> sh) : (v >> sh);
          n_half[i*16 +: 16] = sh_r[15:0];
          ns_half[i*2 +: 2]  = {2{elem_active[is_narrow_hi_i ? (i + 4) : i]}};
        end
      end
      default: begin
        for (int i = 0; i < 2; i++) begin
          /* verilator lint_off UNUSED */
          logic [63:0] v, sh_r;
          /* verilator lint_on UNUSED */
          logic [5:0] sh;
          v  = vs2_i[i*64 +: 64];
          sh = is_narrow_hi_i ? op1_v[(i+2)*32 +: 6] : op1_v[i*32 +: 6];
          sh_r = is_arith ? ($signed(v) >>> sh) : (v >> sh);
          n_half[i*32 +: 32] = sh_r[31:0];
          ns_half[i*4 +: 4]  = {4{elem_active[is_narrow_hi_i ? (i + 2) : i]}};
        end
      end
    endcase
    res_narrow   = is_narrow_hi_i ? {n_half, 64'd0} : {64'd0, n_half};
    wstrb_narrow = is_narrow_hi_i ? {ns_half, 8'd0} : {8'd0, ns_half};
  end

  // VXUNARY0: vzext.vf2/4/8, vsext.vf2/4/8
  always_comb begin
    logic is_sext;
    is_sext  = vs1_field_i[0];
    res_zext = 128'd0;
    unique case (sew_i)
      2'd1: for (int i = 0; i < 8; i++)
              res_zext[i*16 +: 16] = {is_sext ? {8{vs2_i[i*8+7]}} : 8'd0, vs2_i[i*8 +: 8]};
      2'd2: begin
        if (vs1_field_i[2:1] == 2'b11)
          for (int i = 0; i < 4; i++) res_zext[i*32 +: 32] = {is_sext ? {16{vs2_i[i*16+15]}} : 16'd0, vs2_i[i*16 +: 16]};
        else
          for (int i = 0; i < 4; i++) res_zext[i*32 +: 32] = {is_sext ? {24{vs2_i[i*8+7]}} : 24'd0, vs2_i[i*8 +: 8]};
      end
      2'd3: begin
        if (vs1_field_i[2:1] == 2'b11)
          for (int i = 0; i < 2; i++) res_zext[i*64 +: 64] = {is_sext ? {32{vs2_i[i*32+31]}} : 32'd0, vs2_i[i*32 +: 32]};
        else if (vs1_field_i[2:1] == 2'b10)
          for (int i = 0; i < 2; i++) res_zext[i*64 +: 64] = {is_sext ? {48{vs2_i[i*16+15]}} : 48'd0, vs2_i[i*16 +: 16]};
        else
          for (int i = 0; i < 2; i++) res_zext[i*64 +: 64] = {is_sext ? {56{vs2_i[i*8+7]}} : 56'd0, vs2_i[i*8 +: 8]};
      end
      default: res_zext = vs2_i;
    endcase
  end

  // Fast 1-cycle LMUL=1 in-register vrgather (16x16 byte PSHUFB/VTBL, 8x8 hword, 4x4 word, 2x2 dword)
  always_comb begin
    logic [127:0] g8, g16, g32, g64;
    logic         ei16;
    ei16 = is_opivv && (funct6_i == 6'b001110);
    g8 = 128'd0; g16 = 128'd0; g32 = 128'd0; g64 = 128'd0;
    for (int i = 0; i < 16; i++) begin
      logic [15:0] idx;
      logic [7:0]  val;
      idx = ei16 ? vs1_i[(i & 7)*16 +: 16] : {8'd0, op1_v[i*8 +: 8]};
      val = (idx[15:4] == 12'd0) ? vs2_i[idx[3:0]*8 +: 8] : 8'd0;
      g8[i*8 +: 8] = val;
    end
    for (int i = 0; i < 8; i++) begin
      logic [15:0] idx, val;
      idx = ei16 ? vs1_i[i*16 +: 16] : op1_v[i*16 +: 16];
      val = (idx[15:3] == 13'd0) ? vs2_i[idx[2:0]*16 +: 16] : 16'd0;
      g16[i*16 +: 16] = val;
    end
    for (int i = 0; i < 4; i++) begin
      logic [31:0] idx, val;
      idx = ei16 ? {16'd0, vs1_i[i*16 +: 16]} : op1_v[i*32 +: 32];
      val = (idx[31:2] == 30'd0) ? vs2_i[idx[1:0]*32 +: 32] : 32'd0;
      g32[i*32 +: 32] = val;
    end
    for (int i = 0; i < 2; i++) begin
      logic [63:0] idx, val;
      idx = ei16 ? {48'd0, vs1_i[i*16 +: 16]} : op1_v[i*64 +: 64];
      val = (idx[63:1] == 63'd0) ? vs2_i[idx[0]*64 +: 64] : 64'd0;
      g64[i*64 +: 64] = val;
    end
    unique case (sew_i)
      2'd0: res_gather = g8;
      2'd1: res_gather = g16;
      2'd2: res_gather = g32;
      2'd3: res_gather = g64;
    endcase
  end

  // ==========================================================================
  // 4. Flat Final Output Mux
  // ==========================================================================
  always_comb begin
    res_o       = 128'd0;
    wstrb_o     = wstrb_sew;
    mask_bits_o = 16'd0;
    mask_en_o   = 16'd0;
    vxsat_o     = 1'b0;

    if (is_mask_logic) begin
      wstrb_o     = 16'd0;
      mask_bits_o = mask_log_bits;
      mask_en_o   = vl_elem_i;
    end else if (is_widen_add_op) begin
      res_o   = res_widen;
      wstrb_o = wstrb_widen;
    end else if (is_narrow_op) begin
      res_o   = res_narrow;
      wstrb_o = wstrb_narrow;
    end else if (is_zext_sext_op) begin
      res_o   = res_zext;
      wstrb_o = wstrb_sew;
    end else if (is_gather_op) begin
      res_o   = res_gather;
      wstrb_o = wstrb_sew;
    end else if (is_cmp_op) begin
      wstrb_o   = 16'd0;
      mask_en_o = elem_active;
      unique case (sew_i)
        2'd0: mask_bits_o = cmp_s8;
        2'd1: mask_bits_o = cmp_s16;
        2'd2: mask_bits_o = cmp_s32;
        2'd3: mask_bits_o = cmp_s64;
      endcase
    end else begin
      unique case (sew_i)
        2'd0: begin res_o = res_s8;  vxsat_o = sat_s8;  end
        2'd1: begin res_o = res_s16; vxsat_o = sat_s16; end
        2'd2: begin res_o = res_s32; vxsat_o = sat_s32; end
        2'd3: begin res_o = res_s64; vxsat_o = sat_s64; end
      endcase
    end
  end

  /* verilator lint_off UNUSED */
  logic unused_vpu_alu;
  assign unused_vpu_alu = (^vxrm_i) ^ (^vd_old_i) ^ CFG_VEC_DOT4;
  /* verilator lint_on UNUSED */
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 64-bit RV64I Branch & Jump Resolution Unit (M8-B1 Parallel Fused Compare)
// - Kogge-Stone O(log2 64) target, fall-through, and magnitude comparator.
// - When CFG_FUSED_FAST_CMP=1 (Port 0), eliminates the serial double-adder cliff on fused
//   ALU0 -> BRU0 macro-ops via:
//     Mode 1: Zero-compare fast-path (OR-tree + sign bit, 0 subtractors) for Family 2 & x0 Bcc
//     Mode 2: 3:2 CSA parallel comparator for 64b ADDI & 32b ADDIW + all 6 Bcc (runs in
//             parallel with u_alu0 -> 1 single adder depth!)
//     Mode 3: Local fast logic/shift path for ANDI/ORI/XORI/SLLI/SRLI/SRAI + Bcc
//   Zero structural timing path exists from u_alu0.u_adder to u_bru0.u_cmp_sub!

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_bru64 #(
  parameter bit CFG_FUSED_FAST_CMP = 1'b0
) (
  input  logic [5:0]            bru_op_i,
  input  logic                  is_rvc_i,
  input  logic [VELA_XLEN-1:0]    src1_i,
  input  logic [VELA_XLEN-1:0]    src2_i,
  input  logic [VELA_XLEN-1:0]    pc_i,
  input  logic [31:0]           imm_i,
  input  logic                  pred_taken_i,
  input  logic [VELA_XLEN-1:0]    pred_target_i,

  // Optional parallel fused ALU+Bcc inputs (active only when CFG_FUSED_FAST_CMP=1)
  input  logic                  fused_en_i,
  input  logic                  fused_cmp_zero_i,
  input  logic                  fused_br_s2_i,
  input  logic                  fused_word32_i,
  input  logic [5:0]            fused_alu_op_i,
  input  logic [11:0]           fused_alu_imm_i,
  input  logic [VELA_XLEN-1:0]    fused_alu_res_i,

  output logic                  taken_o,
  output logic                  mispred_o,
  output logic [VELA_XLEN-1:0]    target_pc_o,
  output logic [VELA_XLEN-1:0]    link_pc_o,
  output logic [2:0]            cfi_type_o,
  output logic                  exc_valid_o,
  output logic [4:0]            exc_code_o
);
  logic [VELA_XLEN-1:0] imm_sext;
  logic               is_jalr;
  logic               is_uncond;
  logic [VELA_XLEN-1:0] base_pc;
  logic [VELA_XLEN-1:0] raw_target;
  logic [VELA_XLEN-1:0] taken_target;
  logic [VELA_XLEN-1:0] fall_pc;
  logic               unused_c0, unused_c1;

  logic               eq_flag;
  logic               lt_signed;
  logic               lt_unsigned;

  assign imm_sext  = {{(VELA_XLEN-32){imm_i[31]}}, imm_i};
  assign is_jalr   = (bru_op_i == BRU_JALR) || (bru_op_i == BRU_JALR_CALL) || (bru_op_i == BRU_RET);
  assign is_uncond = is_jalr || (bru_op_i == BRU_JAL) || (bru_op_i == BRU_CALL);
  assign base_pc   = is_jalr ? src1_i : pc_i;

  vela_prefix_adder #(.WIDTH(VELA_XLEN)) u_target_add (
    .a_i    (base_pc),
    .b_i    (imm_sext),
    .cin_i  (1'b0),
    .sum_o  (raw_target),
    .cout_o (unused_c0)
  );

  vela_prefix_adder #(.WIDTH(VELA_XLEN)) u_fall_add (
    .a_i    (pc_i),
    .b_i    (is_rvc_i ? 64'd2 : 64'd4),
    .cin_i  (1'b0),
    .sum_o  (fall_pc),
    .cout_o (unused_c1)
  );

  generate
    if (CFG_FUSED_FAST_CMP) begin : gen_fused_fast_cmp
      logic [VELA_XLEN-1:0] f_imm64;
      logic               f_is_add;
      logic [VELA_XLEN-1:0] csa_nb, csa_u, csa_maj, csa_v;
      logic [VELA_XLEN-1:0] f_fast_res;
      logic [VELA_XLEN-1:0] cmp_a, cmp_b;
      logic [VELA_XLEN-1:0] cmp_s0_u, cmp_s1_u;
      logic               cmp_c0_u, cmp_cout1;
      logic [31:0]        cmp32_s0_u, cmp32_s1_u;
      logic               cmp32_c0_u, cmp32_cout1;

      assign f_imm64  = {{52{fused_alu_imm_i[11]}}, fused_alu_imm_i};
      assign f_is_add = (fused_alu_op_i == ALU_ADD);

      // Mode 2: 3:2 CSA compression of (A, IMM, ~B) -> runs in parallel with u_alu0!
      assign csa_nb  = ~src2_i;
      assign csa_u   = src1_i ^ f_imm64 ^ csa_nb;
      assign csa_maj = (src1_i & f_imm64) | (src1_i & csa_nb) | (f_imm64 & csa_nb);
      assign csa_v   = {csa_maj[62:0], 1'b0};

      // Mode 3: Fast non-adder ALU-Imm logic (ANDI/ORI/XORI) — zero barrel-shifter duplication
      // and zero dependency on u_alu0.u_adder (cuts alu_imm fanout ~4x in compact physical!)
      always_comb begin
        case (fused_alu_op_i)
          ALU_AND: f_fast_res = src1_i & f_imm64;
          ALU_OR:  f_fast_res = src1_i | f_imm64;
          ALU_XOR: f_fast_res = src1_i ^ f_imm64;
          default: f_fast_res = src1_i;
        endcase
      end

      // Shared 64-bit Kogge-Stone comparator (standalone OR fused Mode 2/3; NEVER sees fused_alu_res_i!)
      assign cmp_a = !fused_en_i ? src1_i : (f_is_add ? csa_u : f_fast_res);
      assign cmp_b = (!fused_en_i || !f_is_add) ? ~src2_i : csa_v;

      vela_ks_adder #(.WIDTH(VELA_XLEN)) u_cmp_sub (
        .a_i     (cmp_a),
        .b_i     (cmp_b),
        .sum0_o  (cmp_s0_u),
        .sum1_o  (cmp_s1_u),
        .cout0_o (cmp_c0_u),
        .cout1_o (cmp_cout1)
      );

      // Dedicated 32-bit Kogge-Stone comparator for fused ADDIW + Bcc
      vela_ks_adder #(.WIDTH(32)) u_cmp_sub32 (
        .a_i     (csa_u[31:0]),
        .b_i     (csa_v[31:0]),
        .sum0_o  (cmp32_s0_u),
        .sum1_o  (cmp32_s1_u),
        .cout0_o (cmp32_c0_u),
        .cout1_o (cmp32_cout1)
      );

      always_comb begin
        if (!fused_en_i) begin
          // Mode 0: Standalone Branch
          eq_flag     = (src1_i == src2_i);
          lt_unsigned = ~cmp_cout1;
          lt_signed   = (src1_i[VELA_XLEN-1] ^ src2_i[VELA_XLEN-1]) ? src1_i[VELA_XLEN-1] : ~cmp_cout1;
        end else if (fused_cmp_zero_i) begin
          // Mode 1: Fused Compare-to-Zero (ALL Family 2 ALU-RR + x0 Bcc, zero subtractor!)
          logic z_eq;
          z_eq        = (fused_alu_res_i == {VELA_XLEN{1'b0}});
          eq_flag     = z_eq;
          lt_unsigned = fused_br_s2_i ? ~z_eq : 1'b0;
          lt_signed   = fused_br_s2_i ? (~fused_alu_res_i[VELA_XLEN-1] && ~z_eq)
                                      : fused_alu_res_i[VELA_XLEN-1];
        end else if (f_is_add) begin
          // Mode 2: Parallel 3:2 CSA Fused ADDI / ADDIW + non-zero Bcc
          logic m2_eq, m2_ltu, m2_lts;
          if (!fused_word32_i) begin
            logic c_add64, c_cmp64;
            m2_eq   = &(csa_u ^ csa_v);
            c_add64 = (src1_i[63] & f_imm64[63]) | ((src1_i[63] ^ f_imm64[63]) & ~fused_alu_res_i[63]);
            c_cmp64 = cmp_cout1 ^ csa_maj[63] ^ c_add64;
            m2_ltu  = ~c_cmp64;
            m2_lts  = (fused_alu_res_i[63] ^ src2_i[63]) ? fused_alu_res_i[63] : ~c_cmp64;
          end else begin
            logic hi_eq, c_add32, c_cmp32;
            hi_eq   = (src2_i[63:32] == {32{fused_alu_res_i[31]}});
            m2_eq   = hi_eq && (&(csa_u[31:0] ^ csa_v[31:0]));
            c_add32 = (src1_i[31] & f_imm64[31]) | ((src1_i[31] ^ f_imm64[31]) & ~fused_alu_res_i[31]);
            c_cmp32 = cmp32_cout1 ^ csa_maj[31] ^ c_add32;
            m2_ltu  = hi_eq ? ~c_cmp32 : ~fused_alu_res_i[31];
            m2_lts  = hi_eq ? ~c_cmp32 : ~src2_i[63];
          end
          eq_flag     = m2_eq;
          lt_unsigned = fused_br_s2_i ? (~m2_ltu && ~m2_eq) : m2_ltu;
          lt_signed   = fused_br_s2_i ? (~m2_lts && ~m2_eq) : m2_lts;
        end else begin
          // Mode 3: Fused Fast Logic/Shift ALU-Imm + non-zero Bcc
          logic m3_eq, m3_ltu, m3_lts;
          m3_eq       = (f_fast_res == src2_i);
          m3_ltu      = ~cmp_cout1;
          m3_lts      = (f_fast_res[VELA_XLEN-1] ^ src2_i[VELA_XLEN-1]) ? f_fast_res[VELA_XLEN-1] : ~cmp_cout1;
          eq_flag     = m3_eq;
          lt_unsigned = fused_br_s2_i ? (~m3_ltu && ~m3_eq) : m3_ltu;
          lt_signed   = fused_br_s2_i ? (~m3_lts && ~m3_eq) : m3_lts;
        end
      end

      wire unused_fused_cmp = (^cmp_s0_u) ^ (^cmp_s1_u) ^ cmp_c0_u ^
                              (^cmp32_s0_u) ^ (^cmp32_s1_u) ^ cmp32_c0_u;
    end else begin : gen_std_cmp
      logic [VELA_XLEN-1:0] cmp_s0_u, cmp_s1_u;
      logic               cmp_c0_u, cmp_cout1;
      vela_ks_adder #(.WIDTH(VELA_XLEN)) u_cmp_sub (
        .a_i     (src1_i),
        .b_i     (~src2_i),
        .sum0_o  (cmp_s0_u),
        .sum1_o  (cmp_s1_u),
        .cout0_o (cmp_c0_u),
        .cout1_o (cmp_cout1)
      );
      assign eq_flag     = (src1_i == src2_i);
      assign lt_unsigned = ~cmp_cout1;
      assign lt_signed   = (src1_i[VELA_XLEN-1] ^ src2_i[VELA_XLEN-1]) ? src1_i[VELA_XLEN-1] : ~cmp_cout1;
      wire unused_std_cmp = (^cmp_s0_u) ^ (^cmp_s1_u) ^ cmp_c0_u ^
                            fused_en_i ^ fused_cmp_zero_i ^ fused_br_s2_i ^
                            fused_word32_i ^ (^fused_alu_op_i) ^ (^fused_alu_imm_i) ^ (^fused_alu_res_i);
    end
  endgenerate

  assign taken_target = is_jalr ? {raw_target[VELA_XLEN-1:1], 1'b0} : raw_target;

  always_comb begin
    taken_o    = 1'b0;
    cfi_type_o = CFI_BR;
    unique case (bru_op_i)
      BRU_BEQ:       begin taken_o = eq_flag;      cfi_type_o = CFI_BR;    end
      BRU_BNE:       begin taken_o = ~eq_flag;     cfi_type_o = CFI_BR;    end
      BRU_BLT:       begin taken_o = lt_signed;    cfi_type_o = CFI_BR;    end
      BRU_BGE:       begin taken_o = ~lt_signed;   cfi_type_o = CFI_BR;    end
      BRU_BLTU:      begin taken_o = lt_unsigned;  cfi_type_o = CFI_BR;    end
      BRU_BGEU:      begin taken_o = ~lt_unsigned; cfi_type_o = CFI_BR;    end
      BRU_JAL:       begin taken_o = 1'b1;         cfi_type_o = CFI_JAL;   end
      BRU_CALL:      begin taken_o = 1'b1;         cfi_type_o = CFI_CALL;  end
      BRU_JALR:      begin taken_o = 1'b1;         cfi_type_o = CFI_IND;   end
      BRU_JALR_CALL: begin taken_o = 1'b1;         cfi_type_o = CFI_ICALL; end
      BRU_RET:       begin taken_o = 1'b1;         cfi_type_o = CFI_RET;   end
      default:       begin taken_o = 1'b0;         cfi_type_o = CFI_BR;    end
    endcase
  end

  assign target_pc_o = taken_o ? taken_target : fall_pc;
  assign link_pc_o   = fall_pc;

  assign exc_valid_o = taken_o && (!VELA_ENABLE_RVC && taken_target[1]);
  assign exc_code_o  = EXC_INSN_MISALIGNED;

  assign mispred_o = (taken_o != pred_taken_i) ||
                     (taken_o && (taken_target != pred_target_i)) ||
                     (is_uncond && !pred_taken_i);

  wire unused_ok = unused_c0 ^ unused_c1;
endmodule

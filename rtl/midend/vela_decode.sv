// SPDX-License-Identifier: MIT
// Vela-RV64 Parameterized VELA_DECODE_W-Wide RV64IMACBK Decoder
// Supports full RV64I, RV64M, RV64A, RV64C, RV64B (Zba/Zbb/Zbc/Zbs),
// RV64K (Zbkb/Zbkc/Zbkx/Zknd/Zkne/Zknh/Zksed/Zksh/Zkr), Zicsr, Zifencei, Priv v1.12.
// Interfaces & domain tags preserved for RV64FD (FPU), H (Hypervisor), and RVV 1.0.

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_decode #(
  parameter int IN_W                = VELA_DECODE_W,
  parameter bit CFG_MACRO_FUSION    = 1'b1,
  parameter bit CFG_OP_CSA_AGU      = 1'b0,
  parameter bit CFG_OP_HAMMOCK_PRED = 1'b0,
  parameter bit CFG_DFG_DEAD_ELIM   = 1'b0
) (
  input  if_ibuf_pkt_t [IN_W-1:0]        pkt_i,
  input  csr_live_t                      csr_live_i,
  input  logic                           suppress_mem_fuse_i,
  output dec_uop_t     [VELA_DECODE_W-1:0] uop_o,
  output logic         [2:0]             pop_cnt_o
);
  logic [IN_W-1:0][31:0] exp_inst;
  logic [IN_W-1:0]       rvc_ill;
  dec_uop_t [IN_W-1:0]   raw_uop;

  genvar g;
  generate
    for (g = 0; g < IN_W; g++) begin : g_rvc
      vela_rvc64_decomp u_rvc64 (
        .c_inst_i  (pkt_i[g].inst[15:0]),
        .inst32_o  (exp_inst[g]),
        .illegal_o (rvc_ill[g])
      );
    end
  endgenerate

  always_comb begin
    for (int i = 0; i < IN_W; i++) begin
      logic [31:0] inst;
      logic [6:0]  opcode;
      logic [2:0]  funct3;
      logic [6:0]  funct7;
      logic [4:0]  rs1, rs2, rd;
      logic [31:0] imm_i, imm_s, imm_b, imm_u, imm_j;
      logic        ill, virt_ill;
      dec_uop_t    u;

      inst   = pkt_i[i].is_rvc ? exp_inst[i] : pkt_i[i].inst;
      opcode = inst[6:0];
      funct3 = inst[14:12];
      funct7 = inst[31:25];
      rs1    = inst[19:15];
      rs2    = inst[24:20];
      rd     = inst[11:7];

      imm_i  = {{20{inst[31]}}, inst[31:20]};
      imm_s  = {{20{inst[31]}}, inst[31:25], inst[11:7]};
      imm_b  = {{19{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:8], 1'b0};
      imm_u  = {inst[31:12], 12'd0};
      imm_j  = {{11{inst[31]}}, inst[31], inst[19:12], inst[20], inst[30:21], 1'b0};

      u              = '0;
      u.valid        = pkt_i[i].valid;
      u.iq_sel       = IQ_SEL_INT0;
      u.fu_cat       = FU_ALU;
      u.sub_op       = ALU_ADD;
      u.rs1_dom      = REG_DOM_INT;
      u.rs2_dom      = REG_DOM_INT;
      u.rs3_dom      = REG_DOM_NONE;
      u.rd_dom       = REG_DOM_NONE;
      u.rs1          = rs1;
      u.rs2          = rs2;
      u.rd           = rd;
      u.is_rvc       = pkt_i[i].is_rvc;
      u.pred_taken    = pkt_i[i].pred_taken;
      u.pred_low_conf = pkt_i[i].pred_low_conf;
      u.ftq_idx      = pkt_i[i].ftq_idx;
      u.ftq_offset   = pkt_i[i].ftq_offset;
      u.is_ftq_end   = pkt_i[i].is_ftq_end;
      u.exc_valid    = pkt_i[i].exc_valid;
      u.exc_code     = pkt_i[i].exc_code;
      u.exc_hi_half  = pkt_i[i].exc_hi_half;
      u.exc_tval2    = pkt_i[i].exc_tval2;
      u.raw_inst     = pkt_i[i].inst;

      ill      = 1'b0;
      virt_ill = 1'b0;

      if (pkt_i[i].valid && !pkt_i[i].exc_valid) begin
        if (pkt_i[i].is_rvc && rvc_ill[i]) begin
          ill = 1'b1;
        end else begin
          case (opcode)
            // ================================================================
            // LUI / AUIPC
            // ================================================================
            7'b0110111: begin // LUI
              u.fu_cat  = FU_ALU;
              u.sub_op  = ALU_LUI;
              u.any_alu = 1'b1;
              u.rd_en   = (rd != 5'd0);
              u.rd_dom  = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              u.use_imm = 1'b1;
              u.imm     = imm_u;
            end
            7'b0010111: begin // AUIPC
              u.fu_cat  = FU_ALU;
              u.sub_op  = ALU_AUIPC;
              u.any_alu = 1'b1;
              u.rd_en   = (rd != 5'd0);
              u.rd_dom  = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              u.use_imm = 1'b1;
              u.imm     = imm_u;
            end

            // ================================================================
            // JAL / JALR / BRANCH
            // ================================================================
            7'b1101111: begin // JAL
              u.iq_sel    = IQ_SEL_INT0;
              u.fu_cat    = FU_BRU;
              u.sub_op    = ((rd == 5'd1) || (rd == 5'd5)) ? BRU_CALL : BRU_JAL;
              u.rd_en     = (rd != 5'd0);
              u.rd_dom    = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              u.use_imm   = 1'b1;
              u.imm       = imm_j;
              u.is_branch = 1'b1;
            end
            7'b1100111: begin // JALR
              if (funct3 != 3'b000) begin
                ill = 1'b1;
              end else begin
                logic rd_link, rs1_link;
                rd_link     = (rd == 5'd1) || (rd == 5'd5);
                rs1_link    = (rs1 == 5'd1) || (rs1 == 5'd5);
                u.iq_sel    = IQ_SEL_INT0;
                u.fu_cat    = FU_BRU;
                if (rd_link)                 u.sub_op = BRU_JALR_CALL;
                else if (rs1_link && (rd == 5'd0)) u.sub_op = BRU_RET;
                else                         u.sub_op = BRU_JALR;
                u.rs1_en    = 1'b1;
                u.rd_en     = (rd != 5'd0);
                u.rd_dom    = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                u.use_imm   = 1'b1;
                u.imm       = imm_i;
                u.is_branch = 1'b1;
              end
            end
            7'b1100011: begin // BRANCH
              u.iq_sel    = IQ_SEL_INT0;
              u.fu_cat    = FU_BRU;
              u.rs1_en    = 1'b1;
              u.rs2_en    = 1'b1;
              u.imm       = imm_b;
              u.is_branch = 1'b1;
              case (funct3)
                3'b000: u.sub_op = BRU_BEQ;
                3'b001: u.sub_op = BRU_BNE;
                3'b100: u.sub_op = BRU_BLT;
                3'b101: u.sub_op = BRU_BGE;
                3'b110: u.sub_op = BRU_BLTU;
                3'b111: u.sub_op = BRU_BGEU;
                default: ill = 1'b1;
              endcase
            end

            // ================================================================
            // LOADS / STORES (RV64I)
            // ================================================================
            7'b0000011: begin // LOAD
              u.iq_sel  = IQ_SEL_MEM;
              u.fu_cat  = FU_LSU;
              u.rs1_en  = 1'b1;
              u.rd_en   = (rd != 5'd0);
              u.rd_dom  = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              u.use_imm = 1'b1;
              u.imm     = imm_i;
              u.is_load = 1'b1;
              case (funct3)
                3'b000: u.sub_op = LSU_LB;
                3'b001: u.sub_op = LSU_LH;
                3'b010: u.sub_op = LSU_LW;
                3'b011: u.sub_op = LSU_LD;
                3'b100: u.sub_op = LSU_LBU;
                3'b101: u.sub_op = LSU_LHU;
                3'b110: u.sub_op = LSU_LWU;
                default: ill = 1'b1;
              endcase
            end
            7'b0100011: begin // STORE
              u.iq_sel   = IQ_SEL_MEM;
              u.fu_cat   = FU_LSU;
              u.rs1_en   = 1'b1;
              u.rs2_en   = 1'b1;
              u.use_imm  = 1'b1;
              u.imm      = imm_s;
              u.is_store = 1'b1;
              case (funct3)
                3'b000: u.sub_op = LSU_SB;
                3'b001: u.sub_op = LSU_SH;
                3'b010: u.sub_op = LSU_SW;
                3'b011: u.sub_op = LSU_SD;
                default: ill = 1'b1;
              endcase
            end

            // ================================================================
            // OP-IMM (RV64I + Zbb/Zbs/Zbkb/Zknd/Zkne/Zknh/Zksh)
            // ================================================================
            7'b0010011: begin
              u.rs1_en  = 1'b1;
              u.rd_en   = (rd != 5'd0);
              u.rd_dom  = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              u.use_imm = 1'b1;
              u.imm     = imm_i;
              case (funct3)
                3'b000: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_ADD;  end
                3'b010: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SLT;  end
                3'b011: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SLTU; end
                3'b100: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_XOR;  end
                3'b110: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_OR;   end
                3'b111: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_AND;  end
                3'b001: begin
                  if (inst[31:26] == 6'b000000) begin
                    u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SLL;
                  end else if (VELA_ENABLE_B && (inst[31:26] == 6'b001010)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_BSET; // bseti
                  end else if (VELA_ENABLE_B && (inst[31:26] == 6'b010010)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_BCLR; // bclri
                  end else if (VELA_ENABLE_B && (inst[31:26] == 6'b011010)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_BINV; // binvi
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h600)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_CLZ;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h601)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_CTZ;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h602)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_CPOP;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h604)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SEXT_B;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h605)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SEXT_H;
                  end else if (VELA_ENABLE_K && (inst[31:24] == 8'h31) && (inst[23:20] <= 4'hA)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_AES64KS1I;
                    u.imm    = {28'd0, inst[23:20]};
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h300)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_AES64IM;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h100)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA256SUM0;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h101)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA256SUM1;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h102)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA256SIG0;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h103)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA256SIG1;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h104)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA512SUM0;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h105)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA512SUM1;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h106)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA512SIG0;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h107)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SHA512SIG1;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h108)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SM3P0;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h109)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SM3P1;
                  end else begin
                    ill = 1'b1;
                  end
                end
                3'b101: begin
                  if (inst[31:26] == 6'b000000) begin
                    u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SRL;
                  end else if (inst[31:26] == 6'b010000) begin
                    u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SRA;
                  end else if (VELA_ENABLE_B && (inst[31:26] == 6'b011000)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_ROR;  // rori
                  end else if (VELA_ENABLE_B && (inst[31:26] == 6'b010010)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_BEXT; // bexti
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h287)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_ORC_B;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h6B8)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_REV8;
                  end else if (VELA_ENABLE_K && (inst[31:20] == 12'h687)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_BREV8;
                  end else begin
                    ill = 1'b1;
                  end
                end
              endcase
            end

            // ================================================================
            // OP-IMM-32 (RV64I *W + Zba slli.uw + Zbb clzw/ctzw/cpopw/roriw)
            // ================================================================
            7'b0011011: begin
              u.rs1_en    = 1'b1;
              u.rd_en     = (rd != 5'd0);
              u.rd_dom    = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              u.use_imm   = 1'b1;
              u.is_word32 = 1'b1;
              u.imm       = imm_i;
              case (funct3)
                3'b000: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_ADD; end // ADDIW
                3'b001: begin
                  if (funct7 == 7'b0000000) begin
                    u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SLL; // SLLIW
                  end else if (VELA_ENABLE_B && (inst[31:26] == 6'b000010)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SLLI_UW;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h600)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_CLZ;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h601)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_CTZ;
                  end else if (VELA_ENABLE_B && (inst[31:20] == 12'h602)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_CPOP;
                  end else begin
                    ill = 1'b1;
                  end
                end
                3'b101: begin
                  if (funct7 == 7'b0000000) begin
                    u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SRL; // SRLIW
                  end else if (funct7 == 7'b0100000) begin
                    u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SRA; // SRAIW
                  end else if (VELA_ENABLE_B && (funct7 == 7'b0110000)) begin
                    u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_ROR; // RORIW
                  end else begin
                    ill = 1'b1;
                  end
                end
                default: ill = 1'b1;
              endcase
            end

            // ================================================================
            // OP (RV64I + RV64M + Zba/Zbb/Zbc/Zbs/Zbkb/Zbkx/Zknd/Zkne/Zksed)
            // ================================================================
            7'b0110011: begin
              u.rs1_en = 1'b1;
              u.rs2_en = 1'b1;
              u.rd_en  = (rd != 5'd0);
              u.rd_dom = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              if (funct7 == 7'b0000000) begin
                u.fu_cat  = FU_ALU;
                u.any_alu = 1'b1;
                case (funct3)
                  3'b000: u.sub_op = ALU_ADD;
                  3'b001: u.sub_op = ALU_SLL;
                  3'b010: u.sub_op = ALU_SLT;
                  3'b011: u.sub_op = ALU_SLTU;
                  3'b100: u.sub_op = ALU_XOR;
                  3'b101: u.sub_op = ALU_SRL;
                  3'b110: u.sub_op = ALU_OR;
                  3'b111: u.sub_op = ALU_AND;
                endcase
              end else if (funct7 == 7'b0100000) begin
                case (funct3)
                  3'b000: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SUB; end
                  3'b101: begin u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_SRA; end
                  3'b100: if (VELA_ENABLE_B) begin u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_XNOR; end else ill = 1'b1;
                  3'b110: if (VELA_ENABLE_B) begin u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_ORN;  end else ill = 1'b1;
                  3'b111: if (VELA_ENABLE_B) begin u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_ANDN; end else ill = 1'b1;
                  default: ill = 1'b1;
                endcase
              end else if (funct7 == 7'b0000001) begin
                // RV64M
                u.iq_sel = IQ_SEL_INT1;
                u.fu_cat = FU_MDU;
                u.sub_op = {3'b000, funct3}; // Matches mdu_op_e exactly!
              end else if (VELA_ENABLE_ZICOND && (funct7 == 7'b0000111)) begin
                if (funct3 == 3'b101) begin
                  u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_CZERO_EQZ;
                end else if (funct3 == 3'b111) begin
                  u.fu_cat = FU_ALU; u.any_alu = 1'b1; u.sub_op = ALU_CZERO_NEZ;
                end else begin
                  ill = 1'b1;
                end
              end else if (VELA_ENABLE_B && (funct7 == 7'b0000101)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                case (funct3)
                  3'b001: u.sub_op = BKU_CLMUL;
                  3'b010: u.sub_op = BKU_CLMULR;
                  3'b011: u.sub_op = BKU_CLMULH;
                  3'b100: u.sub_op = BKU_MIN;
                  3'b101: u.sub_op = BKU_MINU;
                  3'b110: u.sub_op = BKU_MAX;
                  3'b111: u.sub_op = BKU_MAXU;
                  default: ill = 1'b1;
                endcase
              end else if (VELA_ENABLE_B && (funct7 == 7'b0010000)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                case (funct3)
                  3'b010: u.sub_op = BKU_SH1ADD;
                  3'b100: u.sub_op = BKU_SH2ADD;
                  3'b110: u.sub_op = BKU_SH3ADD;
                  default: ill = 1'b1;
                endcase
              end else if (VELA_ENABLE_B && (funct7 == 7'b0110000)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                if      (funct3 == 3'b001) u.sub_op = BKU_ROL;
                else if (funct3 == 3'b101) u.sub_op = BKU_ROR;
                else ill = 1'b1;
              end else if (VELA_ENABLE_B && (funct7 == 7'b0010100) && (funct3 == 3'b001)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_BSET;
              end else if (VELA_ENABLE_B && (funct7 == 7'b0100100)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                if      (funct3 == 3'b001) u.sub_op = BKU_BCLR;
                else if (funct3 == 3'b101) u.sub_op = BKU_BEXT;
                else ill = 1'b1;
              end else if (VELA_ENABLE_B && (funct7 == 7'b0110100) && (funct3 == 3'b001)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_BINV;
              end else if (VELA_ENABLE_K && (funct7 == 7'b0000100)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                if      (funct3 == 3'b100) u.sub_op = BKU_PACK;
                else if (funct3 == 3'b111) u.sub_op = BKU_PACKH;
                else ill = 1'b1;
              end else if (VELA_ENABLE_K && (funct7 == 7'b0010100)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                if      (funct3 == 3'b010) u.sub_op = BKU_XPERM4;
                else if (funct3 == 3'b100) u.sub_op = BKU_XPERM8;
                else ill = 1'b1;
              end else if (VELA_ENABLE_K && (funct3 == 3'b000) && (funct7 == 7'b0011001)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_AES64ES;
              end else if (VELA_ENABLE_K && (funct3 == 3'b000) && (funct7 == 7'b0011011)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_AES64ESM;
              end else if (VELA_ENABLE_K && (funct3 == 3'b000) && (funct7 == 7'b0011101)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_AES64DS;
              end else if (VELA_ENABLE_K && (funct3 == 3'b000) && (funct7 == 7'b0011111)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_AES64DSM;
              end else if (VELA_ENABLE_K && (funct3 == 3'b000) && (funct7 == 7'b0111111)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_AES64KS2;
              end else if (VELA_ENABLE_K && (funct3 == 3'b000) && (inst[29:25] == 5'b11000)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SM4ED;
                u.imm    = {30'd0, inst[31:30]}; // bs[1:0]
              end else if (VELA_ENABLE_K && (funct3 == 3'b000) && (inst[29:25] == 5'b11010)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_SM4KS;
                u.imm    = {30'd0, inst[31:30]}; // bs[1:0]
              end else begin
                ill = 1'b1;
              end
            end

            // ================================================================
            // OP-32 (RV64I *W + RV64M *W + Zba *.UW + Zbb zext.h/rolw/rorw + Zbkb packw)
            // ================================================================
            7'b0111011: begin
              u.rs1_en    = 1'b1;
              u.rs2_en    = 1'b1;
              u.rd_en     = (rd != 5'd0);
              u.rd_dom    = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
              u.is_word32 = 1'b1;
              if (funct7 == 7'b0000000) begin
                u.fu_cat = FU_ALU; u.any_alu = 1'b1;
                case (funct3)
                  3'b000: u.sub_op = ALU_ADD;
                  3'b001: u.sub_op = ALU_SLL;
                  3'b101: u.sub_op = ALU_SRL;
                  default: ill = 1'b1;
                endcase
              end else if (funct7 == 7'b0100000) begin
                u.fu_cat = FU_ALU; u.any_alu = 1'b1;
                case (funct3)
                  3'b000: u.sub_op = ALU_SUB;
                  3'b101: u.sub_op = ALU_SRA;
                  default: ill = 1'b1;
                endcase
              end else if (funct7 == 7'b0000001) begin
                // RV64M *W: MULW(000), DIVW(100), DIVUW(101), REMW(110), REMUW(111)
                u.iq_sel = IQ_SEL_INT1;
                u.fu_cat = FU_MDU;
                case (funct3)
                  3'b000: u.sub_op = MDU_MUL;
                  3'b100: u.sub_op = MDU_DIV;
                  3'b101: u.sub_op = MDU_DIVU;
                  3'b110: u.sub_op = MDU_REM;
                  3'b111: u.sub_op = MDU_REMU;
                  default: ill = 1'b1;
                endcase
              end else if (VELA_ENABLE_B && (funct7 == 7'b0000100) && (funct3 == 3'b000)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU; u.sub_op = BKU_ADD_UW;
              end else if (VELA_ENABLE_B && (funct7 == 7'b0010000)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                case (funct3)
                  3'b010: u.sub_op = BKU_SH1ADD; // sh1add.uw
                  3'b100: u.sub_op = BKU_SH2ADD; // sh2add.uw
                  3'b110: u.sub_op = BKU_SH3ADD; // sh3add.uw
                  default: ill = 1'b1;
                endcase
              end else if (VELA_ENABLE_B && (funct7 == 7'b0000100) && (funct3 == 3'b100)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                if (rs2 == 5'd0) begin
                  u.rs2_en = 1'b0;
                  u.sub_op = BKU_ZEXT_H; // zext.h (RV64 encoding is packw with rs2=0!)
                end else if (VELA_ENABLE_K) begin
                  u.sub_op = BKU_PACK;   // packw
                end else begin
                  ill = 1'b1;
                end
              end else if (VELA_ENABLE_B && (funct7 == 7'b0110000)) begin
                u.iq_sel = IQ_SEL_INT1; u.fu_cat = FU_BKU;
                if      (funct3 == 3'b001) u.sub_op = BKU_ROL;
                else if (funct3 == 3'b101) u.sub_op = BKU_ROR;
                else ill = 1'b1;
              end else begin
                ill = 1'b1;
              end
            end

            // ================================================================
            // RV64A (LR/SC/AMO .W and .D)
            // ================================================================
            7'b0101111: begin
              if ((funct3 != 3'b010) && (funct3 != 3'b011)) begin
                ill = 1'b1;
              end else begin
                u.iq_sel    = IQ_SEL_MEM;
                u.fu_cat    = FU_LSU;
                u.is_word32 = (funct3 == 3'b010);
                u.rs1_en    = 1'b1;
                u.rd_en     = (rd != 5'd0);
                u.rd_dom    = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                u.is_serial = 1'b1;
                case (inst[31:27])
                  5'b00010: begin // LR
                    if (rs2 != 5'd0) ill = 1'b1;
                    u.sub_op  = LSU_LR;
                    u.is_load = 1'b1;
                  end
                  5'b00011: begin // SC
                    u.sub_op   = LSU_SC;
                    u.rs2_en   = 1'b1;
                    u.is_store = 1'b1;
                  end
                  5'b00001: begin u.sub_op = LSU_AMO; u.amo_op = AMO_SWAP; u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b00000: begin u.sub_op = LSU_AMO; u.amo_op = AMO_ADD;  u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b00100: begin u.sub_op = LSU_AMO; u.amo_op = AMO_XOR;  u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b01100: begin u.sub_op = LSU_AMO; u.amo_op = AMO_AND;  u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b01000: begin u.sub_op = LSU_AMO; u.amo_op = AMO_OR;   u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b10000: begin u.sub_op = LSU_AMO; u.amo_op = AMO_MIN;  u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b10100: begin u.sub_op = LSU_AMO; u.amo_op = AMO_MAX;  u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b11000: begin u.sub_op = LSU_AMO; u.amo_op = AMO_MINU; u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  5'b11100: begin u.sub_op = LSU_AMO; u.amo_op = AMO_MAXU; u.rs2_en = 1'b1; u.is_store = 1'b1; end
                  default: ill = 1'b1;
                endcase
              end
            end

            // ================================================================
            // MISC-MEM (FENCE / FENCE.I)
            // ================================================================
            7'b0001111: begin
              u.iq_sel    = IQ_SEL_INT2;
              u.fu_cat    = FU_SYS;
              u.is_serial = 1'b1;
              if (funct3 == 3'b000) begin
                u.sub_op = SYS_FENCE_SYNC;
              end else if (funct3 == 3'b001) begin
                u.sub_op = SYS_FENCE_I;
              end else begin
                ill = 1'b1;
              end
            end

            // ================================================================
            // SYSTEM (CSR / ECALL / EBREAK / MRET / SRET / WFI / SFENCE / HFENCE / HLV / HSV)
            // ================================================================
            7'b1110011: begin
              u.iq_sel    = IQ_SEL_INT2;
              u.is_serial = 1'b1;
              if (funct3 == 3'b000) begin
                u.fu_cat = FU_SYS;
                if (inst == 32'h0000_0073) begin
                  u.sub_op    = SYS_ECALL;
                  u.exc_valid = 1'b1;
                  if      (csr_live_i.priv == PRIV_M)                    u.exc_code = EXC_ECALL_M;
                  else if (csr_live_i.priv == PRIV_S)                    u.exc_code = (VELA_ENABLE_H && csr_live_i.v_mode) ? EXC_ECALL_VS : EXC_ECALL_S;
                  else                                                   u.exc_code = EXC_ECALL_U;
                end else if (inst == 32'h0010_0073) begin
                  u.sub_op    = SYS_EBREAK;
                  u.exc_valid = 1'b1;
                  u.exc_code  = EXC_BREAKPOINT;
                end else if (inst == 32'h3020_0073) begin
                  if (csr_live_i.priv != PRIV_M) ill = 1'b1;
                  else u.sub_op = SYS_MRET;
                end else if (inst == 32'h1020_0073) begin
                  if (VELA_ENABLE_H && csr_live_i.v_mode) begin
                    if ((csr_live_i.priv == PRIV_U) || csr_live_i.vtsr) virt_ill = 1'b1;
                    else u.sub_op = SYS_SRET;
                  end else begin
                    if ((csr_live_i.priv == PRIV_U) ||
                        ((csr_live_i.priv == PRIV_S) && csr_live_i.tsr)) ill = 1'b1;
                    else u.sub_op = SYS_SRET;
                  end
                end else if (inst == 32'h1050_0073) begin
                  if ((csr_live_i.priv != PRIV_M) && csr_live_i.tw) begin
                    ill = 1'b1;
                  end else if (VELA_ENABLE_H && csr_live_i.v_mode &&
                               ((csr_live_i.priv == PRIV_U) || csr_live_i.vtw)) begin
                    virt_ill = 1'b1;
                  end else begin
                    u.sub_op = SYS_WFI;
                  end
                end else if ((funct7 == 7'b0001001) && (rd == 5'd0)) begin
                  if (VELA_ENABLE_H && csr_live_i.v_mode) begin
                    if ((csr_live_i.priv == PRIV_U) || csr_live_i.vtvm) begin
                      virt_ill = 1'b1;
                    end else begin
                      u.sub_op = SYS_SFENCE_VMA;
                      u.rs1_en = (rs1 != 5'd0);
                      u.rs2_en = (rs2 != 5'd0);
                    end
                  end else begin
                    if ((csr_live_i.priv == PRIV_U) ||
                        ((csr_live_i.priv == PRIV_S) && csr_live_i.tvm)) begin
                      ill = 1'b1;
                    end else begin
                      u.sub_op = SYS_SFENCE_VMA;
                      u.rs1_en = (rs1 != 5'd0);
                      u.rs2_en = (rs2 != 5'd0);
                    end
                  end
                end else if (VELA_ENABLE_H && (funct7 == 7'b0010001) && (rd == 5'd0)) begin
                  // H v1.0: HFENCE.VVMA rs1, rs2
                  if (csr_live_i.v_mode) begin
                    virt_ill = 1'b1;
                  end else if (csr_live_i.priv == PRIV_U) begin
                    ill = 1'b1;
                  end else begin
                    u.sub_op = SYS_HFENCE_VVMA;
                    u.rs1_en = (rs1 != 5'd0);
                    u.rs2_en = (rs2 != 5'd0);
                  end
                end else if (VELA_ENABLE_H && (funct7 == 7'b0110001) && (rd == 5'd0)) begin
                  // H v1.0: HFENCE.GVMA rs1, rs2
                  if (csr_live_i.v_mode) begin
                    virt_ill = 1'b1;
                  end else if ((csr_live_i.priv == PRIV_U) ||
                               ((csr_live_i.priv == PRIV_S) && csr_live_i.tvm)) begin
                    ill = 1'b1;
                  end else begin
                    u.sub_op = SYS_HFENCE_GVMA;
                    u.rs1_en = (rs1 != 5'd0);
                    u.rs2_en = (rs2 != 5'd0);
                  end
                end else begin
                  ill = 1'b1;
                end
              end else if (funct3 == 3'b100) begin
                // H v1.0: Hypervisor Virtual-Machine Load/Store (HLV.* / HLVX.* / HSV.*)
                if (!VELA_ENABLE_H) begin
                  ill = 1'b1;
                end else begin
                  logic hlv_valid, hsv_valid;
                  logic [5:0] h_lsu_op;
                  hlv_valid = 1'b0;
                  hsv_valid = 1'b0;
                  h_lsu_op  = LSU_HLV_B;

                  if      ((funct7 == 7'b0110000) && (rs2 == 5'd0)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLV_B;   end
                  else if ((funct7 == 7'b0110000) && (rs2 == 5'd1)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLV_BU;  end
                  else if ((funct7 == 7'b0110010) && (rs2 == 5'd0)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLV_H;   end
                  else if ((funct7 == 7'b0110010) && (rs2 == 5'd1)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLV_HU;  end
                  else if ((funct7 == 7'b0110010) && (rs2 == 5'd3)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLVX_HU; end
                  else if ((funct7 == 7'b0110100) && (rs2 == 5'd0)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLV_W;   end
                  else if ((funct7 == 7'b0110100) && (rs2 == 5'd1)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLV_WU;  end
                  else if ((funct7 == 7'b0110100) && (rs2 == 5'd3)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLVX_WU; end
                  else if ((funct7 == 7'b0110110) && (rs2 == 5'd0)) begin hlv_valid = 1'b1; h_lsu_op = LSU_HLV_D;   end
                  else if ((funct7 == 7'b0110001) && (rd  == 5'd0)) begin hsv_valid = 1'b1; h_lsu_op = LSU_HSV_B;   end
                  else if ((funct7 == 7'b0110011) && (rd  == 5'd0)) begin hsv_valid = 1'b1; h_lsu_op = LSU_HSV_H;   end
                  else if ((funct7 == 7'b0110101) && (rd  == 5'd0)) begin hsv_valid = 1'b1; h_lsu_op = LSU_HSV_W;   end
                  else if ((funct7 == 7'b0110111) && (rd  == 5'd0)) begin hsv_valid = 1'b1; h_lsu_op = LSU_HSV_D;   end

                  if (!hlv_valid && !hsv_valid) begin
                    ill = 1'b1;
                  end else if (csr_live_i.v_mode) begin
                    virt_ill = 1'b1;
                  end else if ((csr_live_i.priv == PRIV_U) && !csr_live_i.hu) begin
                    ill = 1'b1;
                  end else begin
                    u.iq_sel  = IQ_SEL_MEM;
                    u.fu_cat  = FU_LSU;
                    u.sub_op  = h_lsu_op;
                    u.rs1_en  = 1'b1;
                    u.use_imm = 1'b1;
                    u.imm     = 32'd0;
                    if (hlv_valid) begin
                      u.is_load = 1'b1;
                      u.rd_en   = (rd != 5'd0);
                      u.rd_dom  = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                    end else begin
                      u.is_store = 1'b1;
                      u.rs2_en   = 1'b1;
                    end
                  end
                end
              end else begin
                // CSRRW/CSRRS/CSRRC / CSRRWI/CSRRSI/CSRRCI
                u.fu_cat  = FU_CSR;
                u.sub_op  = SYS_CSR;
                u.amo_op  = {1'b0, funct3};
                u.rs1_en  = !funct3[2];
                u.use_imm = funct3[2];
                u.rd_en   = (rd != 5'd0);
                u.rd_dom  = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                u.imm     = {15'd0, rs1, inst[31:20]}; // [11:0]=csr_addr, [16:12]=zimm/rs1
              end
            end

            // ================================================================
            // RV64FD Floating-Point Load / Store / FMA / OP-FP
            // ================================================================
            7'b0000111: begin // LOAD-FP: FLW / FLD (F/D) + Vector Loads (RVV 1.0)
              if ((funct3 == 3'b010) || (funct3 == 3'b011)) begin
                if (!VELA_ENABLE_FPU || (csr_live_i.fs == 2'b00)) begin
                  ill = 1'b1;
                end else if (VELA_ENABLE_H && csr_live_i.v_mode && (csr_live_i.vs_fs == 2'b00)) begin
                  virt_ill = 1'b1;
                end else begin
                  u.iq_sel    = IQ_SEL_MEM;
                  u.fu_cat    = FU_LSU;
                  u.sub_op    = (funct3 == 3'b010) ? LSU_FLW : LSU_FLD;
                  u.is_word32 = (funct3 == 3'b010);
                  u.is_load   = 1'b1;
                  u.rs1_en    = 1'b1;
                  u.rs1_dom   = REG_DOM_INT;
                  u.rd_en     = 1'b1; // f0 is writable!
                  u.rd_dom    = REG_DOM_FP;
                  u.use_imm   = 1'b1;
                  u.imm       = imm_i;
                end
              end else if (VELA_ENABLE_RVV &&
                           ((funct3 == 3'b000) || (funct3 == 3'b101) || (funct3 == 3'b110) || (funct3 == 3'b111))) begin
                if (csr_live_i.vs == 2'b00) begin
                  ill = 1'b1;
                end else if (VELA_ENABLE_H && csr_live_i.v_mode && (csr_live_i.vs_vs == 2'b00)) begin
                  virt_ill = 1'b1;
                end else begin
                  u.iq_sel    = IQ_SEL_VEC;
                  u.fu_cat    = FU_VEC_LSU;
                  u.sub_op    = 6'd0;
                  u.rs1_en    = 1'b1;
                  u.rs1_dom   = REG_DOM_INT;
                  u.rs2_en    = (inst[27:26] == 2'b10); // Strided vlse* reads stride from rs2
                  u.rs2_dom   = (inst[27:26] == 2'b10) ? REG_DOM_INT : REG_DOM_NONE;
                  u.rd_en     = 1'b0;
                  u.rd_dom    = REG_DOM_NONE;
                end
              end else begin
                ill = 1'b1;
              end
            end

            7'b0100111: begin // STORE-FP: FSW / FSD (F/D) + Vector Stores (RVV 1.0)
              if ((funct3 == 3'b010) || (funct3 == 3'b011)) begin
                if (!VELA_ENABLE_FPU || (csr_live_i.fs == 2'b00)) begin
                  ill = 1'b1;
                end else if (VELA_ENABLE_H && csr_live_i.v_mode && (csr_live_i.vs_fs == 2'b00)) begin
                  virt_ill = 1'b1;
                end else begin
                  u.iq_sel    = IQ_SEL_MEM;
                  u.fu_cat    = FU_LSU;
                  u.sub_op    = (funct3 == 3'b010) ? LSU_FSW : LSU_FSD;
                  u.is_word32 = (funct3 == 3'b010);
                  u.is_store  = 1'b1;
                  u.rs1_en    = 1'b1;
                  u.rs1_dom   = REG_DOM_INT;
                  u.rs2_en    = 1'b1;
                  u.rs2_dom   = REG_DOM_FP;
                  u.use_imm   = 1'b1;
                  u.imm       = imm_s;
                end
              end else if (VELA_ENABLE_RVV &&
                           ((funct3 == 3'b000) || (funct3 == 3'b101) || (funct3 == 3'b110) || (funct3 == 3'b111))) begin
                if (csr_live_i.vs == 2'b00) begin
                  ill = 1'b1;
                end else if (VELA_ENABLE_H && csr_live_i.v_mode && (csr_live_i.vs_vs == 2'b00)) begin
                  virt_ill = 1'b1;
                end else begin
                  u.iq_sel    = IQ_SEL_VEC;
                  u.fu_cat    = FU_VEC_LSU;
                  u.sub_op    = 6'd1;
                  u.rs1_en    = 1'b1;
                  u.rs1_dom   = REG_DOM_INT;
                  u.rs2_en    = (inst[27:26] == 2'b10); // Strided vsse* reads stride from rs2
                  u.rs2_dom   = (inst[27:26] == 2'b10) ? REG_DOM_INT : REG_DOM_NONE;
                  u.rd_en     = 1'b0;
                  u.rd_dom    = REG_DOM_NONE;
                end
              end else begin
                ill = 1'b1;
              end
            end

            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin // FMADD / FMSUB / FNMSUB / FNMADD
              if (!VELA_ENABLE_FPU || (csr_live_i.fs == 2'b00) ||
                  ((inst[26:25] != 2'b00) && (inst[26:25] != 2'b01)) ||
                  (funct3 == 3'b101) || (funct3 == 3'b110) ||
                  ((funct3 == 3'b111) && (csr_live_i.frm >= 3'd5))) begin
                ill = 1'b1;
              end else if (VELA_ENABLE_H && csr_live_i.v_mode && (csr_live_i.vs_fs == 2'b00)) begin
                virt_ill = 1'b1;
              end else begin
                u.iq_sel    = IQ_SEL_FP;
                u.fu_cat    = FU_FPU;
                u.is_word32 = (inst[26:25] == 2'b00);
                u.amo_op    = {1'b0, funct3};
                u.rs1_en    = 1'b1; u.rs1_dom = REG_DOM_FP;
                u.rs2_en    = 1'b1; u.rs2_dom = REG_DOM_FP;
                u.rs3_en    = 1'b1; u.rs3_dom = REG_DOM_FP;
                u.rs3       = inst[31:27];
                u.rd_en     = 1'b1; u.rd_dom  = REG_DOM_FP;
                case (opcode)
                  7'b1000011: u.sub_op = FPU_FMADD;
                  7'b1000111: u.sub_op = FPU_FMSUB;
                  7'b1001011: u.sub_op = FPU_FNMSUB;
                  default:    u.sub_op = FPU_FNMADD;
                endcase
              end
            end

            7'b1010011: begin // OP-FP (.S / .D)
              if (!VELA_ENABLE_FPU || (csr_live_i.fs == 2'b00) ||
                  ((inst[26:25] != 2'b00) && (inst[26:25] != 2'b01))) begin
                ill = 1'b1;
              end else if (VELA_ENABLE_H && csr_live_i.v_mode && (csr_live_i.vs_fs == 2'b00)) begin
                virt_ill = 1'b1;
              end else begin
                logic fp_sp;
                logic rm_ok;
                fp_sp = (inst[26:25] == 2'b00);
                rm_ok = (funct3 != 3'b101) && (funct3 != 3'b110) &&
                        !((funct3 == 3'b111) && (csr_live_i.frm >= 3'd5));
                u.iq_sel    = IQ_SEL_FP;
                u.fu_cat    = FU_FPU;
                u.is_word32 = fp_sp;
                u.amo_op    = {1'b0, funct3};

                case (funct7[6:2])
                  5'b00000, 5'b00001, 5'b00010, 5'b00011: begin // FADD / FSUB / FMUL / FDIV
                    if (!rm_ok) ill = 1'b1;
                    else begin
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                      u.rs2_en = 1'b1; u.rs2_dom = REG_DOM_FP;
                      u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                      case (funct7[6:2])
                        5'b00000: u.sub_op = FPU_ADD;
                        5'b00001: u.sub_op = FPU_SUB;
                        5'b00010: u.sub_op = FPU_MUL;
                        default:  u.sub_op = FPU_DIV;
                      endcase
                    end
                  end
                  5'b01011: begin // FSQRT
                    if (!rm_ok || (rs2 != 5'd0)) ill = 1'b1;
                    else begin
                      u.sub_op = FPU_SQRT;
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                      u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                    end
                  end
                  5'b00100: begin // FSGNJ / FSGNJN / FSGNJX
                    u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                    u.rs2_en = 1'b1; u.rs2_dom = REG_DOM_FP;
                    u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                    case (funct3)
                      3'b000:  u.sub_op = FPU_SGNJ;
                      3'b001:  u.sub_op = FPU_SGNJN;
                      3'b010:  u.sub_op = FPU_SGNJX;
                      default: ill = 1'b1;
                    endcase
                  end
                  5'b00101: begin // FMIN / FMAX
                    u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                    u.rs2_en = 1'b1; u.rs2_dom = REG_DOM_FP;
                    u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                    case (funct3)
                      3'b000:  u.sub_op = FPU_MIN;
                      3'b001:  u.sub_op = FPU_MAX;
                      default: ill = 1'b1;
                    endcase
                  end
                  5'b01000: begin // FCVT.S.D (fp_sp=1, rs2=1) / FCVT.D.S (fp_sp=0, rs2=0)
                    if (!rm_ok) ill = 1'b1;
                    else if (fp_sp && (rs2 == 5'd1)) begin
                      u.sub_op = FPU_CVT_D2S;
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                      u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                    end else if (!fp_sp && (rs2 == 5'd0)) begin
                      u.sub_op = FPU_CVT_S2D;
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                      u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                    end else begin
                      ill = 1'b1;
                    end
                  end
                  5'b10100: begin // FEQ / FLT / FLE (-> Int rd)
                    u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                    u.rs2_en = 1'b1; u.rs2_dom = REG_DOM_FP;
                    u.rd_en  = (rd != 5'd0);
                    u.rd_dom = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                    case (funct3)
                      3'b010:  u.sub_op = FPU_FEQ;
                      3'b001:  u.sub_op = FPU_FLT;
                      3'b000:  u.sub_op = FPU_FLE;
                      default: ill = 1'b1;
                    endcase
                  end
                  5'b11000: begin // FCVT.{W,WU,L,LU}.{S,D} (-> Int rd)
                    if (!rm_ok) ill = 1'b1;
                    else begin
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                      u.rd_en  = (rd != 5'd0);
                      u.rd_dom = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                      case (rs2)
                        5'd0:    u.sub_op = FPU_CVT_F2W;
                        5'd1:    u.sub_op = FPU_CVT_F2WU;
                        5'd2:    u.sub_op = FPU_CVT_F2L;
                        5'd3:    u.sub_op = FPU_CVT_F2LU;
                        default: ill = 1'b1;
                      endcase
                    end
                  end
                  5'b11010: begin // FCVT.{S,D}.{W,WU,L,LU} (Int rs1 -> FP rd)
                    if (!rm_ok) ill = 1'b1;
                    else begin
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_INT;
                      u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                      case (rs2)
                        5'd0:    u.sub_op = FPU_CVT_W2F;
                        5'd1:    u.sub_op = FPU_CVT_WU2F;
                        5'd2:    u.sub_op = FPU_CVT_L2F;
                        5'd3:    u.sub_op = FPU_CVT_LU2F;
                        default: ill = 1'b1;
                      endcase
                    end
                  end
                  5'b11100: begin // FMV.X.{W,D} (funct3=0) / FCLASS.{S,D} (funct3=1)
                    if (rs2 != 5'd0) ill = 1'b1;
                    else begin
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_FP;
                      u.rd_en  = (rd != 5'd0);
                      u.rd_dom = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                      case (funct3)
                        3'b000:  u.sub_op = FPU_MV_F2X;
                        3'b001:  u.sub_op = FPU_CLASS;
                        default: ill = 1'b1;
                      endcase
                    end
                  end
                  5'b11110: begin // FMV.{W,D}.X (Int rs1 -> FP rd)
                    if ((rs2 != 5'd0) || (funct3 != 3'b000)) ill = 1'b1;
                    else begin
                      u.sub_op = FPU_MV_X2F;
                      u.rs1_en = 1'b1; u.rs1_dom = REG_DOM_INT;
                      u.rd_en  = 1'b1; u.rd_dom  = REG_DOM_FP;
                    end
                  end
                  default: ill = 1'b1;
                endcase
              end
            end

            // ================================================================
            // RVV 1.0 OP-V (vsetvl*, OPI*, OPM*, OPF*, + Operator-Algebra vdot4)
            // ================================================================
            7'b1010111: begin
              logic is_v_fp;
              is_v_fp = (funct3 == 3'b001) || (funct3 == 3'b101);
              if (!VELA_ENABLE_RVV || (csr_live_i.vs == 2'b00) ||
                  (is_v_fp && (!VELA_ENABLE_FPU || (csr_live_i.fs == 2'b00)))) begin
                ill = 1'b1;
              end else if (VELA_ENABLE_H && csr_live_i.v_mode &&
                           ((csr_live_i.vs_vs == 2'b00) || (is_v_fp && (csr_live_i.vs_fs == 2'b00)))) begin
                virt_ill = 1'b1;
              end else begin
                u.iq_sel  = IQ_SEL_VEC;
                u.fu_cat  = FU_VEC;
                u.sub_op  = inst[31:26];
                case (funct3)
                  3'b111: begin // vsetvli / vsetivli / vsetvl
                    if (inst[31:30] == 2'b11) begin // vsetivli
                      u.rs1_en = 1'b0;
                      u.rs2_en = 1'b0;
                    end else if (inst[31] == 1'b0) begin // vsetvli
                      u.rs1_en  = (rs1 != 5'd0);
                      u.rs1_dom = (rs1 != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                    end else begin // vsetvl
                      u.rs1_en  = (rs1 != 5'd0);
                      u.rs1_dom = (rs1 != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                      u.rs2_en  = 1'b1;
                      u.rs2_dom = REG_DOM_INT;
                    end
                    u.rd_en  = (rd != 5'd0);
                    u.rd_dom = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                  end
                  3'b100, 3'b110: begin // OPIVX / OPMVX -> scalar Int rs1
                    u.rs1_en  = 1'b1;
                    u.rs1_dom = REG_DOM_INT;
                  end
                  3'b101: begin // OPFVF -> scalar FP fs1
                    u.rs1_en  = 1'b1;
                    u.rs1_dom = REG_DOM_FP;
                  end
                  3'b010: begin // OPMVV -> vmv.x.s / vcpop.m / vfirst.m write Int rd
                    if ((inst[31:26] == 6'b010000) &&
                        ((rs1 == 5'b00000) || (rs1 == 5'b10000) || (rs1 == 5'b10001))) begin
                      u.rd_en  = (rd != 5'd0);
                      u.rd_dom = (rd != 5'd0) ? REG_DOM_INT : REG_DOM_NONE;
                    end
                  end
                  3'b001: begin // OPFVV -> vfmv.f.s writes FP fd (f0 is writable!)
                    if ((inst[31:26] == 6'b010000) && (rs1 == 5'b00000)) begin
                      u.rd_en  = 1'b1;
                      u.rd_dom = REG_DOM_FP;
                    end
                  end
                  default: ; // 3'b000 (OPIVV) / 3'b011 (OPIVI): no scalar operands
                endcase
              end
            end

            default: ill = 1'b1;
          endcase
        end
      end

      if (ill || virt_ill) begin
        u.exc_valid = 1'b1;
        u.exc_code  = ill ? EXC_ILLEGAL_INSN : EXC_VIRTUAL_INSN;
        u.rd_en     = 1'b0;
        u.rd_dom    = REG_DOM_NONE;
        u.rs1_en    = 1'b0;
        u.rs2_en    = 1'b0;
        u.rs3_en    = 1'b0;
        u.is_load   = 1'b0;
        u.is_store  = 1'b0;
        u.is_branch = 1'b0;
        u.is_serial = 1'b1;
        u.fu_cat    = FU_SYS;
        u.iq_sel    = IQ_SEL_INT2;
      end

      raw_uop[i] = u;
    end
  end

  // --------------------------------------------------------------------------
  // RV64 Macro-Op Fusion Compactor (IN_W raw insns -> up to VELA_DECODE_W uops)
  // Ultra-Shallow Parallel Architecture (for 1.2+ freq compact closure):
  //   1. Fast Parallel Pre-Decode (directly from exp_inst/pkt_i, bypassing the
  //      full RV64GCBKHV CSR/FPU/VPU/H decoder cone!) computes pair_kind_c[idx]
  //      in parallel with raw_uop[idx].
  //   2. One-Hot Depth-2 Parallel Lookahead (for VELA_DECODE_W == 4, with generic
  //      fallback for any other width) computes p1/p2/p3 and all 4 lane enables
  //      BEFORE raw_uop[idx] even finishes!
  //   3. Single Flat Pruned One-Hot Output Mux per output lane uop_o[0..3].
  // --------------------------------------------------------------------------
  localparam int PAIR_W = (IN_W > 1) ? (IN_W - 1) : 1;

  localparam logic [1:0] PK_NORM = 2'd0;
  localparam logic [1:0] PK_FUSE = 2'd1;
  localparam logic [1:0] PK_HAM2 = 2'd2;
  localparam logic [1:0] PK_HAM3 = 2'd3;

  // Stage 1A: Fast Parallel Pre-Decode directly off exp_inst (ZERO raw_uop dependency!)
  logic [IN_W-1:0]        raw_valid_c;
  logic [IN_W-1:0]        fp_rd_nz, fp_w32, fp_is_add, fp_is_sub;
  logic [IN_W-1:0]        fp_lui, fp_auipc, fp_cond_br, fp_load;
  logic [IN_W-1:0]        fp_addi64, fp_addi32, fp_imm_sh64;
  logic [IN_W-1:0]        fp_imm4, fp_alu_imm, fp_rr_add64, fp_rr5, fp_alu_rr, fp_alu_le_and;
  logic [IN_W-1:0]        fp_zba_csa;
  logic [IN_W-1:0][4:0]   fp_rs1, fp_rs2, fp_rd;
  logic [IN_W-1:0][11:0]  fp_imm_i_lo;
  logic [IN_W-1:0][19:0]  fp_imm_u_hi;
  logic [IN_W-1:0][31:0]  fp_imm_b;

  always_comb begin
    for (int i = 0; i < IN_W; i++) begin
      logic [31:0] inst;
      logic [6:0]  op, f7;
      logic [2:0]  f3;
      logic        ok, imm_log64, imm_slt64, imm_sh32;
      logic        rr_sub64, rr_log64, rr_oth64, rr_add32, rr_sub32, rr_sh32;

      raw_valid_c[i] = pkt_i[i].valid;
      inst           = pkt_i[i].is_rvc ? exp_inst[i] : pkt_i[i].inst;
      op             = inst[6:0];
      f3             = inst[14:12];
      f7             = inst[31:25];
      ok             = pkt_i[i].valid && !pkt_i[i].exc_valid && !(pkt_i[i].is_rvc && rvc_ill[i]);

      fp_rs1[i]      = inst[19:15];
      fp_rs2[i]      = inst[24:20];
      fp_rd[i]       = inst[11:7];
      fp_rd_nz[i]    = (inst[11:7] != 5'd0);
      fp_imm_i_lo[i] = inst[31:20];
      fp_imm_u_hi[i] = inst[31:12];
      fp_imm_b[i]    = {{19{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:8], 1'b0};

      fp_lui[i]      = ok && (op == 7'b0110111);
      fp_auipc[i]    = ok && (op == 7'b0010111);
      fp_cond_br[i]  = ok && (op == 7'b1100011) && (f3 != 3'b010) && (f3 != 3'b011);
      fp_load[i]     = ok && (op == 7'b0000011) && (f3 != 3'b111);

      fp_addi64[i]   = ok && (op == 7'b0010011) && (f3 == 3'b000);
      fp_addi32[i]   = ok && (op == 7'b0011011) && (f3 == 3'b000);
      imm_log64      = ok && (op == 7'b0010011) && ((f3 == 3'b100) || (f3 == 3'b110) || (f3 == 3'b111));
      imm_slt64      = ok && (op == 7'b0010011) && ((f3 == 3'b010) || (f3 == 3'b011));
      fp_imm_sh64[i] = ok && (op == 7'b0010011) &&
                       (((f3 == 3'b001) && (inst[31:26] == 6'b000000)) ||
                        ((f3 == 3'b101) && ((inst[31:26] == 6'b000000) || (inst[31:26] == 6'b010000))));
      imm_sh32       = ok && (op == 7'b0011011) &&
                       (((f3 == 3'b001) && (f7 == 7'b0000000)) ||
                        ((f3 == 3'b101) && ((f7 == 7'b0000000) || (f7 == 7'b0100000))));

      fp_rr_add64[i] = ok && (op == 7'b0110011) && (f7 == 7'b0000000) && (f3 == 3'b000);
      rr_sub64       = ok && (op == 7'b0110011) && (f7 == 7'b0100000) && (f3 == 3'b000);
      rr_log64       = ok && (op == 7'b0110011) && (f7 == 7'b0000000) &&
                       ((f3 == 3'b100) || (f3 == 3'b110) || (f3 == 3'b111));
      rr_oth64       = ok && (op == 7'b0110011) &&
                       (((f7 == 7'b0000000) && ((f3 == 3'b001) || (f3 == 3'b010) || (f3 == 3'b011) || (f3 == 3'b101))) ||
                        ((f7 == 7'b0100000) && (f3 == 3'b101)));
      rr_add32       = ok && (op == 7'b0111011) && (f7 == 7'b0000000) && (f3 == 3'b000);
      rr_sub32       = ok && (op == 7'b0111011) && (f7 == 7'b0100000) && (f3 == 3'b000);
      rr_sh32        = ok && (op == 7'b0111011) &&
                       (((f7 == 7'b0000000) && ((f3 == 3'b001) || (f3 == 3'b101))) ||
                        ((f7 == 7'b0100000) && (f3 == 3'b101)));

      fp_zba_csa[i]  = ok && VELA_ENABLE_B &&
                       (((op == 7'b0110011) && (f7 == 7'b0010000) && ((f3 == 3'b010) || (f3 == 3'b100) || (f3 == 3'b110))) ||
                        ((op == 7'b0111011) &&
                         (((f7 == 7'b0010000) && ((f3 == 3'b010) || (f3 == 3'b100) || (f3 == 3'b110))) ||
                          ((f7 == 7'b0000100) && (f3 == 3'b000)))));

      fp_w32[i]        = fp_addi32[i] || imm_sh32 || rr_add32 || rr_sub32 || rr_sh32;
      fp_imm4[i]       = fp_addi64[i] || fp_addi32[i] || imm_log64;
      fp_alu_imm[i]    = fp_imm4[i] || imm_slt64 || fp_imm_sh64[i] || imm_sh32;
      fp_rr5[i]        = fp_rr_add64[i] || rr_sub64 || rr_log64 || rr_add32 || rr_sub32;
      fp_alu_rr[i]     = fp_rr5[i] || rr_oth64 || rr_sh32;
      fp_alu_le_and[i] = fp_alu_imm[i] || fp_alu_rr[i];
      fp_is_add[i]     = fp_addi64[i] || fp_addi32[i] || fp_rr_add64[i] || rr_add32;
      fp_is_sub[i]     = rr_sub64 || rr_sub32;
    end
  end

  // Stage 1B: Fast Adjacent-Pair Match (ZERO raw_uop dependency -> ready before raw_uop!)
  logic [IN_W-1:0][1:0]  pair_kind_c;
  logic [PAIR_W-1:0]     pm_auipc_addi, pm_lui_addi, pm_addi_br, pm_csa_agu_ld;
  logic [PAIR_W-1:0]     pm_auipc_ld, pm_lui_ld;
  logic [PAIR_W-1:0]     pm_dfg_sh, pm_dfg_rr_i, pm_dfg_i_rr, pm_dfg_i_i;
  logic [PAIR_W-1:0]     pm_ham_match, pm_ham_2to2, pm_ham_li;

  always_comb begin
    for (int idx = 0; idx < IN_W; idx++) pair_kind_c[idx] = PK_NORM;
    for (int idx = 0; idx < PAIR_W; idx++) begin
      logic        has_b, sum32_ok, auipc_ld_ok, b_m4_neg;
      logic        f_auipc_addi, f_lui_addi, f_alu_imm_br, f_alu_rr_br, f_addi_br;
      logic        b_is_fuse_ld, f_csa_agu_ld, f_auipc_ld, f_lui_ld;
      logic [2:0]  ham_expect_off;
      logic        a_is_ham_br, b_is_ham_body, b_is_ham_li, b_is_ham_mv, h_match, h_2to2;
      logic        dfg_ab, f_dfg_sh, f_dfg_rr_i, f_dfg_i_rr, f_dfg_i_i, any_fuse;
      logic [4:0]  rd_a, rs1_b, rs2_b, rd_b;
      logic [19:0] a_hi;
      logic [11:0] b_lo;

      has_b = ((idx + 1) < IN_W) &&
              (CFG_MACRO_FUSION || CFG_OP_CSA_AGU || CFG_OP_HAMMOCK_PRED || CFG_DFG_DEAD_ELIM) &&
              pkt_i[idx].valid && pkt_i[idx + 1].valid;

      rd_a  = fp_rd[idx];
      rs1_b = ((idx + 1) < IN_W) ? fp_rs1[idx + 1] : 5'd0;
      rs2_b = ((idx + 1) < IN_W) ? fp_rs2[idx + 1] : 5'd0;
      rd_b  = ((idx + 1) < IN_W) ? fp_rd[idx + 1]  : 5'd0;
      a_hi  = fp_imm_u_hi[idx];
      b_lo  = ((idx + 1) < IN_W) ? fp_imm_i_lo[idx + 1] : 12'd0;

      b_m4_neg    = b_lo[11] || (b_lo[11:2] == 10'd0);
      sum32_ok    = !(b_lo[11] && (a_hi == 20'h80000));
      auipc_ld_ok = !(b_m4_neg && (a_hi == 20'h80000));

      f_auipc_addi = CFG_MACRO_FUSION && has_b && fp_auipc[idx] && fp_rd_nz[idx] &&
                     fp_addi64[idx + 1] && (rs1_b == rd_a) && (rd_b == rd_a) && sum32_ok;

      f_lui_addi   = CFG_MACRO_FUSION && has_b && fp_lui[idx] && fp_rd_nz[idx] &&
                     (fp_addi64[idx + 1] || fp_addi32[idx + 1]) &&
                     (rs1_b == rd_a) && (rd_b == rd_a) && (fp_addi32[idx + 1] || sum32_ok);

      f_alu_imm_br = CFG_MACRO_FUSION && has_b && !pkt_i[idx].is_ftq_end &&
                     fp_alu_imm[idx] && fp_rd_nz[idx] &&
                     (fp_imm4[idx] || (rs1_b == 5'd0) || (rs2_b == 5'd0)) &&
                     fp_cond_br[idx + 1] &&
                     (((rs1_b == rd_a) && (rs2_b != rd_a)) || ((rs2_b == rd_a) && (rs1_b != rd_a)));

      f_alu_rr_br  = CFG_MACRO_FUSION && has_b && !pkt_i[idx].is_ftq_end &&
                     fp_alu_rr[idx] && fp_rd_nz[idx] &&
                     fp_cond_br[idx + 1] &&
                     (((rs1_b == rd_a) && (rs2_b == 5'd0)) || ((rs2_b == rd_a) && (rs1_b == 5'd0)));

      f_addi_br    = f_alu_imm_br || f_alu_rr_br;

      b_is_fuse_ld = CFG_OP_CSA_AGU && !suppress_mem_fuse_i && has_b && !pkt_i[idx].is_ftq_end &&
                     fp_rd_nz[idx] && fp_load[idx + 1] && (rs1_b == rd_a) && (rd_b == rd_a);
      f_csa_agu_ld = b_is_fuse_ld && (fp_rr_add64[idx] || fp_zba_csa[idx]);
      f_auipc_ld   = b_is_fuse_ld && fp_auipc[idx] && auipc_ld_ok;
      f_lui_ld     = b_is_fuse_ld && fp_lui[idx] && sum32_ok;

      ham_expect_off = (pkt_i[idx].is_rvc ? 3'd2 : 3'd4) + (pkt_i[idx + 1].is_rvc ? 3'd2 : 3'd4);
      a_is_ham_br    = CFG_OP_HAMMOCK_PRED && has_b &&
                       !pkt_i[idx].is_ftq_end && !pkt_i[idx].pred_taken && pkt_i[idx].pred_low_conf &&
                       fp_cond_br[idx] && (fp_imm_b[idx] == {29'd0, ham_expect_off});
      b_is_ham_body  = (fp_alu_le_and[idx + 1] || fp_lui[idx + 1]) && fp_rd_nz[idx + 1];
      b_is_ham_li    = ((fp_addi64[idx + 1] || fp_addi32[idx + 1]) && (rs1_b == 5'd0)) || fp_lui[idx + 1];
      b_is_ham_mv    = (rs1_b != 5'd0) &&
                       ((fp_addi64[idx + 1] && (b_lo == 12'd0)) || (fp_rr_add64[idx + 1] && (rs2_b == 5'd0)));
      h_match        = a_is_ham_br && b_is_ham_body;
      h_2to2         = b_is_ham_li || b_is_ham_mv;

      dfg_ab      = CFG_DFG_DEAD_ELIM && has_b && !pkt_i[idx].is_ftq_end &&
                    fp_rd_nz[idx] && (rd_b == rd_a);
      f_dfg_sh    = dfg_ab && fp_imm_sh64[idx] && !fp_w32[idx + 1] &&
                    ((fp_imm4[idx + 1] && (rs1_b == rd_a)) ||
                     (fp_rr5[idx + 1]  && (((rs1_b == rd_a) && (rs2_b != rd_a)) ||
                                           ((rs2_b == rd_a) && (rs1_b != rd_a)))));
      f_dfg_rr_i  = dfg_ab && fp_rr5[idx] && fp_imm4[idx + 1] && (rs1_b == rd_a) &&
                    (fp_w32[idx] == fp_w32[idx + 1]) &&
                    (!fp_w32[idx + 1] || ((fp_is_add[idx] || fp_is_sub[idx]) && fp_is_add[idx + 1]));
      f_dfg_i_rr  = dfg_ab && fp_imm4[idx] && fp_rr5[idx + 1] &&
                    (((rs1_b == rd_a) && (rs2_b != rd_a)) || ((rs2_b == rd_a) && (rs1_b != rd_a))) &&
                    (fp_w32[idx] == fp_w32[idx + 1]) &&
                    (!fp_w32[idx + 1] || (fp_is_add[idx] && (fp_is_add[idx + 1] || fp_is_sub[idx + 1])));
      f_dfg_i_i   = dfg_ab && fp_imm4[idx] && fp_imm4[idx + 1] && (rs1_b == rd_a) &&
                    (fp_w32[idx] == fp_w32[idx + 1]) &&
                    (!fp_w32[idx + 1] || (fp_is_add[idx] && fp_is_add[idx + 1]));

      pm_auipc_addi[idx] = f_auipc_addi;
      pm_lui_addi[idx]   = f_lui_addi;
      pm_addi_br[idx]    = f_addi_br;
      pm_csa_agu_ld[idx] = f_csa_agu_ld;
      pm_auipc_ld[idx]   = f_auipc_ld;
      pm_lui_ld[idx]     = f_lui_ld;
      pm_dfg_sh[idx]     = f_dfg_sh;
      pm_dfg_rr_i[idx]   = f_dfg_rr_i;
      pm_dfg_i_rr[idx]   = f_dfg_i_rr;
      pm_dfg_i_i[idx]    = f_dfg_i_i;
      pm_ham_match[idx]  = h_match;
      pm_ham_2to2[idx]   = h_2to2;
      pm_ham_li[idx]     = b_is_ham_li;

      any_fuse = f_auipc_addi || f_lui_addi || f_addi_br || f_csa_agu_ld ||
                 f_auipc_ld   || f_lui_ld   || f_dfg_sh  || f_dfg_rr_i   ||
                 f_dfg_i_rr   || f_dfg_i_i;
      if (any_fuse)                             pair_kind_c[idx] = PK_FUSE;
      else if (CFG_OP_HAMMOCK_PRED && h_match)  pair_kind_c[idx] = h_2to2 ? PK_HAM2 : PK_HAM3;
    end
  end

  // Stage 1C (Parallel with Stage 2 Control): Build fused/hammock payload structs per pair
  dec_uop_t [PAIR_W-1:0] pair_f_c;
  dec_uop_t [PAIR_W-1:0] pair_h0_c;
  dec_uop_t [PAIR_W-1:0] pair_h1_c;
  dec_uop_t [PAIR_W-1:0] pair_h2_c;

  always_comb begin
    for (int idx = 0; idx < PAIR_W; idx++) begin
      dec_uop_t    a, b, f, h0, h1, h2;
      logic [19:0] a_hi, a_hi_m1;
      logic [11:0] b_m4_lo;
      logic        b_m4_neg, br_src2_is_alu_c, csa_is_uw;
      logic [31:0] sum32, sum32_auipc_ld;
      logic [1:0]  csa_shamt, dfg_sh_kind;
      logic [2:0]  dfg_op1_code;

      a  = raw_uop[idx];
      b  = ((idx + 1) < IN_W) ? raw_uop[idx + 1] : '0;
      f  = '0;
      h0 = '0;
      h1 = '0;
      h2 = '0;

      a_hi             = a.imm[31:12];
      a_hi_m1          = a_hi - 20'd1;
      b_m4_lo          = b.imm[11:0] - 12'd4;
      b_m4_neg         = b.imm[11] || (b.imm[11:2] == 10'd0);
      sum32            = {b.imm[11] ? a_hi_m1 : a_hi, b.imm[11:0]};
      sum32_auipc_ld   = {b_m4_neg  ? a_hi_m1 : a_hi, b_m4_lo};
      br_src2_is_alu_c = (b.rs2 == a.rd);
      csa_shamt        = fp_zba_csa[idx] ? a.sub_op[1:0] : 2'd0;
      csa_is_uw        = fp_zba_csa[idx] ? a.is_word32   : 1'b0;
      dfg_sh_kind      = (a.sub_op == ALU_SLL) ? 2'd0 : (a.sub_op == ALU_SRL) ? 2'd1 : 2'd2;
      dfg_op1_code     = (a.sub_op == ALU_ADD) ? 3'd0 :
                         (a.sub_op == ALU_XOR) ? 3'd1 :
                         (a.sub_op == ALU_OR)  ? 3'd2 :
                         (a.sub_op == ALU_AND) ? 3'd3 : 3'd4;

      if (pm_auipc_addi[idx]) begin
        f                = a;
        f.imm            = sum32;
        f.is_ftq_end     = a.is_ftq_end || b.is_ftq_end;
        f.fused_type     = FUSE_AUIPC_ADDI;
        f.fused_is_rvc   = b.is_rvc;
        f.fused_ftq_end2 = a.is_ftq_end && b.is_ftq_end;
        f.fused_hi20     = a.imm[31:12];
        f.fused_raw_inst = b.raw_inst;
      end else if (pm_lui_addi[idx]) begin
        f                = a;
        f.imm            = sum32;
        f.is_ftq_end     = a.is_ftq_end || b.is_ftq_end;
        f.fused_type     = FUSE_LUI_ADDI;
        f.fused_is_rvc   = b.is_rvc;
        f.fused_ftq_end2 = a.is_ftq_end && b.is_ftq_end;
        f.fused_hi20     = a.imm[31:12];
        f.fused_raw_inst = b.raw_inst;
      end else if (pm_addi_br[idx]) begin
        f                = b;
        f.iq_sel         = IQ_SEL_INT0;
        f.any_alu        = 1'b0;
        f.is_word32      = a.is_word32;
        f.rs1_en         = 1'b1;
        f.rs1_dom        = REG_DOM_INT;
        f.rs1            = a.rs1;
        f.rs2_en         = 1'b1;
        f.rs2_dom        = REG_DOM_INT;
        f.rs2            = a.use_imm ? ((b.rs1 == a.rd) ? b.rs2 : b.rs1) : a.rs2;
        f.rd_en          = 1'b1;
        f.rd_dom         = REG_DOM_INT;
        f.rd             = a.rd;
        f.fused_type     = FUSE_ADDI_BR;
        f.fused_is_rvc   = a.is_rvc;
        f.fused_ftq_end2 = 1'b0;
        f.fused_hi20     = {br_src2_is_alu_c, a.use_imm, a.sub_op[5:0], a.imm[11:0]};
        f.fused_raw_inst = a.raw_inst;
      end else if (pm_csa_agu_ld[idx]) begin
        f                = b;
        f.iq_sel         = IQ_SEL_MEM;
        f.rs1_en         = 1'b1;
        f.rs1_dom        = REG_DOM_INT;
        f.rs1            = a.rs2;
        f.rs2_en         = 1'b1;
        f.rs2_dom        = REG_DOM_INT;
        f.rs2            = a.rs1;
        f.fused_type     = FUSE_CSA_AGU_LD;
        f.fused_is_rvc   = a.is_rvc;
        f.fused_ftq_end2 = 1'b0;
        f.fused_hi20     = {17'd0, csa_is_uw, csa_shamt};
        f.fused_raw_inst = a.raw_inst;
      end else if (pm_auipc_ld[idx]) begin
        f                = b;
        f.rs1_en         = 1'b0;
        f.rs1_dom        = REG_DOM_NONE;
        f.rs1            = 5'd0;
        f.rs2_en         = 1'b0;
        f.rs2_dom        = REG_DOM_NONE;
        f.rs2            = 5'd0;
        f.imm            = sum32_auipc_ld;
        f.fused_type     = FUSE_AUIPC_LD;
        f.fused_is_rvc   = 1'b0;
        f.fused_ftq_end2 = 1'b0;
        f.fused_hi20     = a.imm[31:12];
        f.fused_raw_inst = a.raw_inst;
      end else if (pm_lui_ld[idx]) begin
        f                = b;
        f.rs1_en         = 1'b0;
        f.rs1_dom        = REG_DOM_NONE;
        f.rs1            = 5'd0;
        f.rs2_en         = 1'b0;
        f.rs2_dom        = REG_DOM_NONE;
        f.rs2            = 5'd0;
        f.imm            = sum32;
        f.fused_type     = FUSE_LUI_LD;
        f.fused_is_rvc   = a.is_rvc;
        f.fused_ftq_end2 = 1'b0;
        f.fused_hi20     = a.imm[31:12];
        f.fused_raw_inst = a.raw_inst;
      end else if (pm_dfg_sh[idx] || pm_dfg_rr_i[idx] || pm_dfg_i_rr[idx] || pm_dfg_i_i[idx]) begin
        f                = b;
        f.fused_type     = FUSE_DFG_ALU;
        f.fused_is_rvc   = a.is_rvc;
        f.fused_ftq_end2 = 1'b0;
        f.fused_raw_inst = a.raw_inst;
        if (pm_dfg_sh[idx]) begin
          f.dfg_op       = DFG_SH_ALU;
          f.rs1_en       = a.rs1_en;
          f.rs1_dom      = a.rs1_dom;
          f.rs1          = a.rs1;
          if (!b.use_imm && (b.rs2 == a.rd)) begin
            f.rs2_en     = b.rs1_en;
            f.rs2_dom    = b.rs1_dom;
            f.rs2        = b.rs1;
            f.fused_hi20 = {11'd0, 1'b1, dfg_sh_kind, a.imm[5:0]};
          end else begin
            f.fused_hi20 = {11'd0, 1'b0, dfg_sh_kind, a.imm[5:0]};
          end
        end else if (pm_dfg_rr_i[idx]) begin
          f.dfg_op       = DFG_ALU3_IMM;
          f.rs1_en       = a.rs1_en;
          f.rs1_dom      = REG_DOM_INT;
          f.rs1          = a.rs1;
          f.rs2_en       = a.rs2_en;
          f.rs2_dom      = REG_DOM_INT;
          f.rs2          = a.rs2;
          f.fused_hi20   = {3'd0, 1'b0, 1'b0, dfg_op1_code, 12'd0};
        end else if (pm_dfg_i_rr[idx]) begin
          f.dfg_op       = DFG_ALU3_IMM;
          f.rs1_en       = a.rs1_en;
          f.rs1_dom      = a.rs1_dom;
          f.rs1          = a.rs1;
          if (b.rs2 == a.rd) begin
            f.rs2_en     = b.rs1_en;
            f.rs2_dom    = b.rs1_dom;
            f.rs2        = b.rs1;
            f.fused_hi20 = {3'd0, 1'b0, 1'b1, dfg_op1_code, a.imm[11:0]};
          end else begin
            f.fused_hi20 = {3'd0, 1'b0, 1'b0, dfg_op1_code, a.imm[11:0]};
          end
        end else begin
          f.dfg_op       = DFG_ALU3_IMM;
          f.rs1_en       = a.rs1_en;
          f.rs1_dom      = a.rs1_dom;
          f.rs1          = a.rs1;
          f.rs2_en       = 1'b0;
          f.rs2_dom      = REG_DOM_NONE;
          f.rs2          = 5'd0;
          f.fused_hi20   = {3'd0, 1'b1, 1'b0, dfg_op1_code, a.imm[11:0]};
        end
      end

      if (CFG_OP_HAMMOCK_PRED && pm_ham_match[idx]) begin
        h0            = a;
        h0.iq_sel     = IQ_SEL_INT0;
        h0.any_alu    = 1'b0;
        h0.is_branch  = 1'b0;
        h0.ham_op     = HAM_CMP_PRED;
        h0.is_ftq_end = 1'b0;

        if (pm_ham_2to2[idx]) begin
          h1               = b;
          h1.iq_sel        = IQ_SEL_INT0;
          h1.any_alu       = 1'b0;
          h1.fu_cat        = FU_ALU;
          h1.ham_op        = HAM_SELECT;
          h1.ham_prev_spec = 1'b0;
          h1.rs1_en        = 1'b1;
          h1.rs1_dom       = REG_DOM_INT;
          h1.rs1           = b.rd;
          if (pm_ham_li[idx]) begin
            h1.ham_use_imm = 1'b1;
            h1.rs2_en      = 1'b0;
            h1.rs2_dom     = REG_DOM_NONE;
            h1.rs2         = 5'd0;
          end else begin
            h1.ham_use_imm = 1'b0;
            h1.rs2_en      = 1'b1;
            h1.rs2_dom     = REG_DOM_INT;
            h1.rs2         = b.rs1;
          end
        end else begin
          h1               = b;
          h1.ham_op        = HAM_SPEC_ALU;
          h1.is_ftq_end    = 1'b0;

          h2               = b;
          h2.iq_sel        = IQ_SEL_INT0;
          h2.any_alu       = 1'b0;
          h2.fu_cat        = FU_ALU;
          h2.ham_op        = HAM_SELECT;
          h2.ham_use_imm   = 1'b0;
          h2.ham_prev_spec = 1'b1;
          h2.rs1_en        = 1'b1;
          h2.rs1_dom       = REG_DOM_INT;
          h2.rs1           = b.rd;
          h2.rs2_en        = 1'b1;
          h2.rs2_dom       = REG_DOM_INT;
          h2.rs2           = b.rd;
        end
      end

      pair_f_c[idx]  = f;
      pair_h0_c[idx] = h0;
      pair_h1_c[idx] = h1;
      pair_h2_c[idx] = h2;
    end
  end

  // Stage 2 + Stage 3: One-Hot Depth-2 Parallel Lookahead (VELA_DECODE_W == 4)
  // with generic parameterized fallback for VELA_DECODE_W != 4.
  generate
    if (VELA_DECODE_W == 4) begin : gen_dec_w4_fast
      logic [6:0]      v_pad;
      logic [6:0][1:0] k_pad;
      logic [6:0]      a_pad; // 1 if pair consumes 2 raw inputs (PK != PK_NORM)

      always_comb begin
        for (int i = 0; i < 7; i++) begin
          if (i < IN_W) begin
            v_pad[i] = raw_valid_c[i];
            k_pad[i] = pair_kind_c[i];
            a_pad[i] = raw_valid_c[i] && (pair_kind_c[i] != PK_NORM);
          end else begin
            v_pad[i] = 1'b0;
            k_pad[i] = PK_NORM;
            a_pad[i] = 1'b0;
          end
        end
      end

      // Depth-2 One-Hot step pointers (ZERO serial 3-bit adders!)
      logic p1_1, p1_2;
      logic p2_2, p2_3, p2_4;
      logic p3_3, p3_4, p3_5, p3_6;
      assign p1_1 = ~a_pad[0];
      assign p1_2 =  a_pad[0];
      assign p2_2 = ~a_pad[0] & ~a_pad[1];
      assign p2_3 = (~a_pad[0] & a_pad[1]) | (a_pad[0] & ~a_pad[2]);
      assign p2_4 =  a_pad[0] &  a_pad[2];
      assign p3_3 =  p2_2 & ~a_pad[2];
      assign p3_4 = (p2_2 &  a_pad[2]) | (p2_3 & ~a_pad[3]);
      assign p3_5 = (p2_3 &  a_pad[3]) | (p2_4 & ~a_pad[4]);
      assign p3_6 =  p2_4 &  a_pad[4];

      // Step valids, kinds, advances in parallel
      logic       sv0, sv1, sv2, sv3, a3;
      logic [1:0] sk0, sk1, sk2, sk3;
      assign sv0 = v_pad[0];
      assign sk0 = k_pad[0];
      assign sv1 = p1_1 ? v_pad[1] : v_pad[2];
      assign sk1 = p1_1 ? k_pad[1] : k_pad[2];
      assign sv2 = (p2_2 & v_pad[2]) | (p2_3 & v_pad[3]) | (p2_4 & v_pad[4]);
      assign sk2 = ({2{p2_2}} & k_pad[2]) | ({2{p2_3}} & k_pad[3]) | ({2{p2_4}} & k_pad[4]);
      assign sv3 = (p3_3 & v_pad[3]) | (p3_4 & v_pad[4]) | (p3_5 & v_pad[5]) | (p3_6 & v_pad[6]);
      assign sk3 = ({2{p3_3}} & k_pad[3]) | ({2{p3_4}} & k_pad[4]) | ({2{p3_5}} & k_pad[5]) | ({2{p3_6}} & k_pad[6]);
      assign a3  = (p3_3 & a_pad[3]) | (p3_4 & a_pad[4]) | (p3_5 & a_pad[5]) | (p3_6 & a_pad[6]);

      logic s0_raw, s0_fuse, s0_w1, s0_h2, s0_h3;
      logic s1_w1, s1_h2, s1_h3;
      logic s2_w1, s2_h2;
      logic s3_w1;
      assign s0_raw  = (sk0 == PK_NORM);
      assign s0_fuse = (sk0 == PK_FUSE);
      assign s0_h2   = CFG_OP_HAMMOCK_PRED && (sk0 == PK_HAM2);
      assign s0_h3   = CFG_OP_HAMMOCK_PRED && (sk0 == PK_HAM3);
      assign s0_w1   = !(s0_h2 || s0_h3);

      assign s1_h2   = CFG_OP_HAMMOCK_PRED && (sk1 == PK_HAM2);
      assign s1_h3   = CFG_OP_HAMMOCK_PRED && (sk1 == PK_HAM3);
      assign s1_w1   = !(s1_h2 || s1_h3);

      assign s2_h2   = CFG_OP_HAMMOCK_PRED && (sk2 == PK_HAM2);
      assign s2_w1   = !(s2_h2 || (CFG_OP_HAMMOCK_PRED && (sk2 == PK_HAM3)));

      assign s3_w1   = !(CFG_OP_HAMMOCK_PRED && ((sk3 == PK_HAM2) || (sk3 == PK_HAM3)));

      // Output lane offsets & take flags (pure 3-gate parallel lookahead!)
      logic o1_1, o1_2, o1_3, o2_2, o2_3, o3_3;
      logic fit1, fit2, fit3;
      logic take0, take1, take2, take3;
      assign o1_1  = s0_w1;
      assign o1_2  = s0_h2;
      assign o1_3  = s0_h3;
      assign fit1  = s1_w1 || (s1_h2 && (o1_1 || o1_2)) || (s1_h3 && o1_1);
      assign take0 = sv0;
      assign take1 = take0 && sv1 && fit1;

      assign o2_2  = o1_1 && s1_w1;
      assign o2_3  = (o1_1 && s1_h2) || (o1_2 && s1_w1);
      assign fit2  = (s2_w1 && (o2_2 || o2_3)) || (s2_h2 && o2_2);
      assign take2 = take1 && sv2 && fit2;

      assign o3_3  = o2_2 && s2_w1;
      assign fit3  = o3_3 && s3_w1;
      assign take3 = take2 && sv3 && fit3;

      // Pop count (exact!)
      logic [2:0] p1_v, p2_v, p3_v, p4_v;
      assign p1_v      = a_pad[0] ? 3'd2 : 3'd1;
      assign p2_v      = p2_4 ? 3'd4 : (p2_3 ? 3'd3 : 3'd2);
      assign p3_v      = p3_6 ? 3'd6 : (p3_5 ? 3'd5 : (p3_4 ? 3'd4 : 3'd3));
      assign p4_v      = p3_v + (a3 ? 3'd2 : 3'd1);
      assign pop_cnt_o = take3 ? p4_v : (take2 ? p3_v : (take1 ? p2_v : (take0 ? p1_v : 3'd0)));

      // Stage 3: Direct Pruned One-Hot Parallel Output Muxes (1 flat AND-OR level!)
      always_comb begin
        logic [6:0] p1_vec, p2_vec, p3_vec;
        dec_uop_t   o0, o1, o2, o3;

        p1_vec    = 7'd0; p1_vec[1] = p1_1; p1_vec[2] = p1_2;
        p2_vec    = 7'd0; p2_vec[2] = p2_2; p2_vec[3] = p2_3; p2_vec[4] = p2_4;
        p3_vec    = 7'd0; p3_vec[3] = p3_3; p3_vec[4] = p3_4; p3_vec[5] = p3_5; p3_vec[6] = p3_6;

        // Lane 0: ONLY idx=0 (3 candidates!)
        o0 = '0;
        if (take0 && s0_raw)               o0 |= raw_uop[0];
        if (take0 && s0_fuse)              o0 |= pair_f_c[0];
        if (take0 && (s0_h2 || s0_h3))     o0 |= pair_h0_c[0];

        // Lane 1: h1[0] or Step 1 at idx in {1, 2}
        o1 = '0;
        if (take0 && (s0_h2 || s0_h3))     o1 |= pair_h1_c[0];
        for (int idx = 1; idx <= 2; idx++) begin
          if (idx < IN_W) begin
            logic en1;
            en1 = take1 && o1_1 && p1_vec[idx];
            if (en1 && (k_pad[idx] == PK_NORM)) o1 |= raw_uop[idx];
            if (idx < PAIR_W) begin
              if (en1 && (k_pad[idx] == PK_FUSE)) o1 |= pair_f_c[idx];
              if (en1 && CFG_OP_HAMMOCK_PRED && ((k_pad[idx] == PK_HAM2) || (k_pad[idx] == PK_HAM3)))
                o1 |= pair_h0_c[idx];
            end
          end
        end

        // Lane 2: h2[0], Step 1 h1 at {1,2}, or Step 1(o1_2)/Step 2(o2_2) at {1..4}
        o2 = '0;
        if (take0 && s0_h3) o2 |= pair_h2_c[0];
        for (int idx = 1; idx <= 2; idx++) begin
          if (idx < PAIR_W) begin
            if (take1 && o1_1 && (s1_h2 || s1_h3) && p1_vec[idx]) o2 |= pair_h1_c[idx];
          end
        end
        for (int idx = 1; idx <= 4; idx++) begin
          if (idx < IN_W) begin
            logic en2;
            en2 = (take1 && o1_2 && p1_vec[idx]) || (take2 && o2_2 && p2_vec[idx]);
            if (en2 && (k_pad[idx] == PK_NORM)) o2 |= raw_uop[idx];
            if (idx < PAIR_W) begin
              if (en2 && (k_pad[idx] == PK_FUSE)) o2 |= pair_f_c[idx];
              if (en2 && CFG_OP_HAMMOCK_PRED && (k_pad[idx] == PK_HAM2)) o2 |= pair_h0_c[idx];
            end
          end
        end

        // Lane 3: Step 1 h2 at {1,2}, Step 1/2 h1 at {1..4}, or Step 1/2/3 w1 at {1..6}
        o3 = '0;
        for (int idx = 1; idx <= 2; idx++) begin
          if (idx < PAIR_W) begin
            if (take1 && o1_1 && s1_h3 && p1_vec[idx]) o3 |= pair_h2_c[idx];
          end
        end
        for (int idx = 1; idx <= 4; idx++) begin
          if (idx < PAIR_W) begin
            if ((take1 && o1_2 && s1_h2 && p1_vec[idx]) ||
                (take2 && o2_2 && s2_h2 && p2_vec[idx]))
              o3 |= pair_h1_c[idx];
          end
        end
        for (int idx = 1; idx <= 6; idx++) begin
          if (idx < IN_W) begin
            logic en3;
            en3 = (take1 && o1_3 && p1_vec[idx]) ||
                  (take2 && o2_3 && p2_vec[idx]) ||
                  (take3 && p3_vec[idx]);
            if (en3 && (k_pad[idx] == PK_NORM)) o3 |= raw_uop[idx];
            if (idx < PAIR_W) begin
              if (en3 && (k_pad[idx] == PK_FUSE)) o3 |= pair_f_c[idx];
            end
          end
        end

        uop_o[0] = o0;
        uop_o[1] = o1;
        uop_o[2] = o2;
        uop_o[3] = o3;
      end
    end else begin : gen_dec_generic
      localparam logic [2:0] OSEL_ZERO = 3'd0;
      localparam logic [2:0] OSEL_RAW  = 3'd1;
      localparam logic [2:0] OSEL_FUSE = 3'd2;
      localparam logic [2:0] OSEL_H0   = 3'd3;
      localparam logic [2:0] OSEL_H1   = 3'd4;
      localparam logic [2:0] OSEL_H2   = 3'd5;

      logic [VELA_DECODE_W-1:0][2:0] out_src_idx_c;
      logic [VELA_DECODE_W-1:0][2:0] out_src_sel_c;

      always_comb begin
        logic [2:0] p, out_idx;
        logic       stop_dec, cur_v;
        logic [1:0] cur_k, oi0, oi1, oi2;
        for (int o = 0; o < VELA_DECODE_W; o++) begin
          out_src_idx_c[o] = 3'd0;
          out_src_sel_c[o] = OSEL_ZERO;
        end
        p = 3'd0; out_idx = 3'd0; stop_dec = 1'b0;
        for (int step = 0; step < VELA_DECODE_W; step++) begin
          cur_v = 1'b0; cur_k = PK_NORM;
          for (int idx = 0; idx < IN_W; idx++) begin
            if (p == idx[2:0]) begin cur_v = raw_valid_c[idx]; cur_k = pair_kind_c[idx]; end
          end
          if (!stop_dec && cur_v && (!CFG_OP_HAMMOCK_PRED || (out_idx < VELA_DECODE_W[2:0]))) begin
            oi0 = CFG_OP_HAMMOCK_PRED ? out_idx[1:0] : step[1:0];
            oi1 = out_idx[1:0] + 2'd1;
            oi2 = out_idx[1:0] + 2'd2;
            if (cur_k == PK_FUSE) begin
              for (int k = 0; k < VELA_DECODE_W; k++)
                if (k[1:0] == oi0) begin out_src_idx_c[k] = p; out_src_sel_c[k] = OSEL_FUSE; end
              p = p + 3'd2; out_idx = out_idx + 3'd1;
            end else if (CFG_OP_HAMMOCK_PRED && (cur_k == PK_HAM2)) begin
              if ((out_idx + 3'd2) <= VELA_DECODE_W[2:0]) begin
                for (int k = 0; k < VELA_DECODE_W; k++) begin
                  if (k[1:0] == oi0) begin out_src_idx_c[k] = p; out_src_sel_c[k] = OSEL_H0; end
                  if (k[1:0] == oi1) begin out_src_idx_c[k] = p; out_src_sel_c[k] = OSEL_H1; end
                end
                p = p + 3'd2; out_idx = out_idx + 3'd2;
              end else stop_dec = 1'b1;
            end else if (CFG_OP_HAMMOCK_PRED && (cur_k == PK_HAM3)) begin
              if ((out_idx + 3'd3) <= VELA_DECODE_W[2:0]) begin
                for (int k = 0; k < VELA_DECODE_W; k++) begin
                  if (k[1:0] == oi0) begin out_src_idx_c[k] = p; out_src_sel_c[k] = OSEL_H0; end
                  if (k[1:0] == oi1) begin out_src_idx_c[k] = p; out_src_sel_c[k] = OSEL_H1; end
                  if (k[1:0] == oi2) begin out_src_idx_c[k] = p; out_src_sel_c[k] = OSEL_H2; end
                end
                p = p + 3'd2; out_idx = out_idx + 3'd3;
              end else stop_dec = 1'b1;
            end else begin
              for (int k = 0; k < VELA_DECODE_W; k++)
                if (k[1:0] == oi0) begin out_src_idx_c[k] = p; out_src_sel_c[k] = OSEL_RAW; end
              p = p + 3'd1; out_idx = out_idx + 3'd1;
            end
          end
        end
        pop_cnt_o = p;
      end

      always_comb begin
        for (int o = 0; o < VELA_DECODE_W; o++) begin
          dec_uop_t sel_raw, sel_f, sel_h0, sel_h1, sel_h2;
          sel_raw = '0; sel_f = '0; sel_h0 = '0; sel_h1 = '0; sel_h2 = '0;
          for (int idx = 0; idx < IN_W; idx++)
            if (out_src_idx_c[o] == idx[2:0]) sel_raw = raw_uop[idx];
          for (int idx = 0; idx < PAIR_W; idx++)
            if (out_src_idx_c[o] == idx[2:0]) begin
              sel_f = pair_f_c[idx]; sel_h0 = pair_h0_c[idx];
              sel_h1 = pair_h1_c[idx]; sel_h2 = pair_h2_c[idx];
            end
          unique case (out_src_sel_c[o])
            OSEL_RAW:  uop_o[o] = sel_raw;
            OSEL_FUSE: uop_o[o] = sel_f;
            OSEL_H0:   uop_o[o] = sel_h0;
            OSEL_H1:   uop_o[o] = sel_h1;
            OSEL_H2:   uop_o[o] = sel_h2;
            default:   uop_o[o] = '0;
          endcase
        end
      end
    end
  endgenerate

  wire unused_dec_ok = (^csr_live_i) ^ suppress_mem_fuse_i ^ (^fp_imm_u_hi) ^ (^fp_imm_i_lo);
endmodule

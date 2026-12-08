// SPDX-License-Identifier: MIT
// Vela-RV64 RV64GC Compressed (16-bit RVC) Decompressor
// Full RV64C integer expansion (C.LD/SD/ADDIW/ADDW/SUBW/LDSP/SDSP + 6-bit shifts)
// plus RV64GC C.FLD/C.FSD/C.FLDSP/C.FSDSP when VELA_ENABLE_FPU == 1.

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_rvc64_decomp (
  input  logic [15:0] c_inst_i,
  output logic [31:0] inst32_o,
  output logic        illegal_o
);
  logic [1:0] op;
  logic [2:0] funct3;
  logic [4:0] rd_p, rs1_p, rs2_p;
  logic [4:0] rd_f, rs1_f, rs2_f;

  assign op     = c_inst_i[1:0];
  assign funct3 = c_inst_i[15:13];
  assign rd_p   = {2'b01, c_inst_i[4:2]};
  assign rs1_p  = {2'b01, c_inst_i[9:7]};
  assign rs2_p  = {2'b01, c_inst_i[4:2]};
  assign rd_f   = c_inst_i[11:7];
  assign rs1_f  = c_inst_i[11:7];
  assign rs2_f  = c_inst_i[6:2];

  always_comb begin
    logic [11:0] imm_i;
    logic [11:0] imm_s;
    logic [12:1] imm_b;
    logic [20:1] imm_j;
    logic [19:0] imm_u;
    logic [5:0]  shamt6;

    inst32_o  = {16'd0, c_inst_i};
    illegal_o = 1'b0;
    imm_i     = 12'd0;
    imm_s     = 12'd0;
    imm_b     = 12'd0;
    imm_j     = 20'd0;
    imm_u     = 20'd0;
    shamt6    = {c_inst_i[12], c_inst_i[6:2]};

    if (!VELA_ENABLE_RVC) begin
      illegal_o = 1'b1;
    end else begin
      case (op)
        // ====================================================================
        // Quadrant 0 (op == 2'b00)
        // ====================================================================
        2'b00: begin
          case (funct3)
            3'b000: begin
              // C.ADDI4SPN: addi rd', x2, nzuimm[9:2]
              imm_i = {2'b00, c_inst_i[10:7], c_inst_i[12:11], c_inst_i[5], c_inst_i[6], 2'b00};
              if (imm_i == 12'd0) begin
                illegal_o = 1'b1;
              end else begin
                inst32_o = {imm_i, 5'd2, 3'b000, rd_p, 7'b0010011};
              end
            end
            3'b001: begin
              // C.FLD: fld rd', uimm[7:3](rs1')
              imm_i = {4'b0000, c_inst_i[6:5], c_inst_i[12:10], 3'b000};
              if (VELA_ENABLE_FPU) begin
                inst32_o = {imm_i, rs1_p, 3'b011, rd_p, 7'b0000111};
              end else begin
                illegal_o = 1'b1;
              end
            end
            3'b010: begin
              // C.LW: lw rd', uimm[6:2](rs1')
              imm_i    = {5'b00000, c_inst_i[5], c_inst_i[12:10], c_inst_i[6], 2'b00};
              inst32_o = {imm_i, rs1_p, 3'b010, rd_p, 7'b0000011};
            end
            3'b011: begin
              // C.LD (RV64): ld rd', uimm[7:3](rs1')
              imm_i    = {4'b0000, c_inst_i[6:5], c_inst_i[12:10], 3'b000};
              inst32_o = {imm_i, rs1_p, 3'b011, rd_p, 7'b0000011};
            end
            3'b101: begin
              // C.FSD: fsd rs2', uimm[7:3](rs1')
              imm_s = {4'b0000, c_inst_i[6:5], c_inst_i[12:10], 3'b000};
              if (VELA_ENABLE_FPU) begin
                inst32_o = {imm_s[11:5], rs2_p, rs1_p, 3'b011, imm_s[4:0], 7'b0100111};
              end else begin
                illegal_o = 1'b1;
              end
            end
            3'b110: begin
              // C.SW: sw rs2', uimm[6:2](rs1')
              imm_s    = {5'b00000, c_inst_i[5], c_inst_i[12:10], c_inst_i[6], 2'b00};
              inst32_o = {imm_s[11:5], rs2_p, rs1_p, 3'b010, imm_s[4:0], 7'b0100011};
            end
            3'b111: begin
              // C.SD (RV64): sd rs2', uimm[7:3](rs1')
              imm_s    = {4'b0000, c_inst_i[6:5], c_inst_i[12:10], 3'b000};
              inst32_o = {imm_s[11:5], rs2_p, rs1_p, 3'b011, imm_s[4:0], 7'b0100011};
            end
            default: illegal_o = 1'b1;
          endcase
        end

        // ====================================================================
        // Quadrant 1 (op == 2'b01)
        // ====================================================================
        2'b01: begin
          case (funct3)
            3'b000: begin
              // C.NOP / C.ADDI: addi rd, rd, nzimm[5:0]
              imm_i    = {{7{c_inst_i[12]}}, c_inst_i[6:2]};
              inst32_o = {imm_i, rd_f, 3'b000, rd_f, 7'b0010011};
            end
            3'b001: begin
              // C.ADDIW (RV64): addiw rd, rd, imm[5:0] (rd==0 is reserved/illegal)
              imm_i = {{7{c_inst_i[12]}}, c_inst_i[6:2]};
              if (rd_f == 5'd0) begin
                illegal_o = 1'b1;
              end else begin
                inst32_o = {imm_i, rd_f, 3'b000, rd_f, 7'b0011011};
              end
            end
            3'b010: begin
              // C.LI: addi rd, x0, imm[5:0]
              imm_i    = {{7{c_inst_i[12]}}, c_inst_i[6:2]};
              inst32_o = {imm_i, 5'd0, 3'b000, rd_f, 7'b0010011};
            end
            3'b011: begin
              if (rd_f == 5'd2) begin
                // C.ADDI16SP: addi x2, x2, nzimm[9:4]
                imm_i = {{3{c_inst_i[12]}}, c_inst_i[4:3], c_inst_i[5], c_inst_i[2], c_inst_i[6], 4'b0000};
                if (imm_i == 12'd0) begin
                  illegal_o = 1'b1;
                end else begin
                  inst32_o = {imm_i, 5'd2, 3'b000, 5'd2, 7'b0010011};
                end
              end else begin
                // C.LUI: lui rd, nzimm[17:12]
                imm_u = {{15{c_inst_i[12]}}, c_inst_i[6:2]};
                if (imm_u == 20'd0) begin
                  illegal_o = 1'b1;
                end else begin
                  inst32_o = {imm_u, rd_f, 7'b0110111};
                end
              end
            end
            3'b100: begin
              case (c_inst_i[11:10])
                2'b00: begin
                  // C.SRLI (RV64: 6-bit shamt)
                  inst32_o = {6'b000000, shamt6, rs1_p, 3'b101, rs1_p, 7'b0010011};
                end
                2'b01: begin
                  // C.SRAI (RV64: 6-bit shamt)
                  inst32_o = {6'b010000, shamt6, rs1_p, 3'b101, rs1_p, 7'b0010011};
                end
                2'b10: begin
                  // C.ANDI
                  imm_i    = {{7{c_inst_i[12]}}, c_inst_i[6:2]};
                  inst32_o = {imm_i, rs1_p, 3'b111, rs1_p, 7'b0010011};
                end
                2'b11: begin
                  if (!c_inst_i[12]) begin
                    case (c_inst_i[6:5])
                      2'b00: inst32_o = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011}; // C.SUB
                      2'b01: inst32_o = {7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011}; // C.XOR
                      2'b10: inst32_o = {7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011}; // C.OR
                      2'b11: inst32_o = {7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011}; // C.AND
                    endcase
                  end else begin
                    case (c_inst_i[6:5])
                      2'b00: inst32_o = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0111011}; // C.SUBW (RV64)
                      2'b01: inst32_o = {7'b0000000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0111011}; // C.ADDW (RV64)
                      default: illegal_o = 1'b1;
                    endcase
                  end
                end
              endcase
            end
            3'b101: begin
              // C.J: jal x0, imm[11:1]
              imm_j    = {{10{c_inst_i[12]}}, c_inst_i[8], c_inst_i[10:9], c_inst_i[6],
                          c_inst_i[7], c_inst_i[2], c_inst_i[11], c_inst_i[5:3]};
              inst32_o = {imm_j[20], imm_j[10:1], imm_j[11], imm_j[19:12], 5'd0, 7'b1101111};
            end
            3'b110: begin
              // C.BEQZ: beq rs1', x0, imm[8:1]
              imm_b    = {{5{c_inst_i[12]}}, c_inst_i[6:5], c_inst_i[2], c_inst_i[11:10], c_inst_i[4:3]};
              inst32_o = {imm_b[12], imm_b[10:5], 5'd0, rs1_p, 3'b000, imm_b[4:1], imm_b[11], 7'b1100011};
            end
            3'b111: begin
              // C.BNEZ: bne rs1', x0, imm[8:1]
              imm_b    = {{5{c_inst_i[12]}}, c_inst_i[6:5], c_inst_i[2], c_inst_i[11:10], c_inst_i[4:3]};
              inst32_o = {imm_b[12], imm_b[10:5], 5'd0, rs1_p, 3'b001, imm_b[4:1], imm_b[11], 7'b1100011};
            end
          endcase
        end

        // ====================================================================
        // Quadrant 2 (op == 2'b10)
        // ====================================================================
        2'b10: begin
          case (funct3)
            3'b000: begin
              // C.SLLI (RV64: 6-bit shamt)
              inst32_o = {6'b000000, shamt6, rd_f, 3'b001, rd_f, 7'b0010011};
            end
            3'b001: begin
              // C.FLDSP: fld rd, uimm[8:3](x2)
              imm_i = {3'b000, c_inst_i[4:2], c_inst_i[12], c_inst_i[6:5], 3'b000};
              if (VELA_ENABLE_FPU) begin
                inst32_o = {imm_i, 5'd2, 3'b011, rd_f, 7'b0000111};
              end else begin
                illegal_o = 1'b1;
              end
            end
            3'b010: begin
              // C.LWSP: lw rd, uimm[7:2](x2) (rd==0 reserved)
              imm_i = {4'b0000, c_inst_i[3:2], c_inst_i[12], c_inst_i[6:4], 2'b00};
              if (rd_f == 5'd0) begin
                illegal_o = 1'b1;
              end else begin
                inst32_o = {imm_i, 5'd2, 3'b010, rd_f, 7'b0000011};
              end
            end
            3'b011: begin
              // C.LDSP (RV64): ld rd, uimm[8:3](x2) (rd==0 reserved)
              imm_i = {3'b000, c_inst_i[4:2], c_inst_i[12], c_inst_i[6:5], 3'b000};
              if (rd_f == 5'd0) begin
                illegal_o = 1'b1;
              end else begin
                inst32_o = {imm_i, 5'd2, 3'b011, rd_f, 7'b0000011};
              end
            end
            3'b100: begin
              if (!c_inst_i[12]) begin
                if (rs2_f == 5'd0) begin
                  // C.JR: jalr x0, 0(rs1) (rs1==0 reserved)
                  if (rs1_f == 5'd0) begin
                    illegal_o = 1'b1;
                  end else begin
                    inst32_o = {12'd0, rs1_f, 3'b000, 5'd0, 7'b1100111};
                  end
                end else begin
                  // C.MV: canonicalize as addi rd, rs2, 0 (identical semantics, enables zero-cycle MOVE_ELIM)
                  inst32_o = {12'd0, rs2_f, 3'b000, rd_f, 7'b0010011};
                end
              end else begin
                if (rs2_f == 5'd0) begin
                  if (rs1_f == 5'd0) begin
                    // C.EBREAK
                    inst32_o = 32'h0010_0073;
                  end else begin
                    // C.JALR: jalr x1, 0(rs1)
                    inst32_o = {12'd0, rs1_f, 3'b000, 5'd1, 7'b1100111};
                  end
                end else begin
                  // C.ADD: add rd, rd, rs2
                  inst32_o = {7'b0000000, rs2_f, rd_f, 3'b000, rd_f, 7'b0110011};
                end
              end
            end
            3'b101: begin
              // C.FSDSP: fsd rs2, uimm[8:3](x2)
              imm_s = {3'b000, c_inst_i[9:7], c_inst_i[12:10], 3'b000};
              if (VELA_ENABLE_FPU) begin
                inst32_o = {imm_s[11:5], rs2_f, 5'd2, 3'b011, imm_s[4:0], 7'b0100111};
              end else begin
                illegal_o = 1'b1;
              end
            end
            3'b110: begin
              // C.SWSP: sw rs2, uimm[7:2](x2)
              imm_s    = {4'b0000, c_inst_i[8:7], c_inst_i[12:9], 2'b00};
              inst32_o = {imm_s[11:5], rs2_f, 5'd2, 3'b010, imm_s[4:0], 7'b0100011};
            end
            3'b111: begin
              // C.SDSP (RV64): sd rs2, uimm[8:3](x2)
              imm_s    = {3'b000, c_inst_i[9:7], c_inst_i[12:10], 3'b000};
              inst32_o = {imm_s[11:5], rs2_f, 5'd2, 3'b011, imm_s[4:0], 7'b0100011};
            end
          endcase
        end

        default: illegal_o = 1'b1;
      endcase
    end
  end
endmodule

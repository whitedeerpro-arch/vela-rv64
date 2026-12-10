// SPDX-License-Identifier: MIT
// Vela-RV64 VPU-128 4-Stage Pipelined 4xFP32 Parallel Vector FP Unit (1.3+ freq compact)
// - Instantiates 4x pipelined vela_vfp32_lane in parallel (1 beat/cycle throughput, 4-stage latency).
// - Lane 0 is also time-shared for vfred* FP32 reductions (eliminating the duplicate 5th FP32 lane!).
// - SEW=64 (2xFP64) and FDIV/FSQRT reuse existing scalar vela_fpu64 (zero duplicate DP/SRT!).
// - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09).

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_vpu_fp128 (
  input  logic         clk_i,
  input  logic         rst_ni,
  input  logic         flush_i,
  input  logic         req_valid_i,
  input  logic [3:0]   req_seg_i,     // Segment tag carried through pipeline
  input  logic         red_en_i,      // 1 = single-lane FP32 reduction on lane 0
  input  logic [4:0]   red_op_i,      // 0=FADD, 10=FMIN, 11=FMAX
  input  logic [31:0]  red_a_i,       // Current accumulator
  input  logic [31:0]  red_b_i,       // Next element

  input  logic [5:0]   funct6_i,
  input  logic [2:0]   funct3_i,     // 001=OPFVV, 101=OPFVF
  input  logic [4:0]   vs1_field_i,  // unary sub-opcode for VFUNARY0/1
  input  logic         vm_i,
  input  logic [2:0]   frm_i,
  input  logic [127:0] vs1_i,
  input  logic [127:0] vs2_i,
  input  logic [127:0] vd_old_i,
  input  logic [31:0]  scalar_f32_i, // FP32 scalar (already NaN-box checked by caller)
  input  logic [3:0]   v0_mask_i,
  input  logic [3:0]   vl_elem_i,

  output logic         rsp_valid_o,
  output logic [3:0]   rsp_seg_o,
  output logic         rsp_red_o,
  output logic [127:0] res_o,
  output logic [15:0]  wstrb_o,
  output logic [3:0]   cmp_bits_o,
  output logic [3:0]   cmp_en_o,
  output logic         is_cmp_o,
  output logic [4:0]   fflags_o
);
  logic is_opfvf;
  assign is_opfvf = (funct3_i == 3'b101);

  // Decode RVV OPFVV/OPFVF funct6 into vela_vfp32_lane op_i & operand routing
  logic [4:0] lane_op;
  logic [2:0] lane_rm;
  logic       swap_ab;
  logic       is_fma_acc;
  logic       is_fma_add;
  logic       is_fmerge;
  logic       is_fcmp;

  always_comb begin
    lane_op    = 5'd0;
    lane_rm    = frm_i;
    swap_ab    = 1'b0;
    is_fma_acc = 1'b0;
    is_fma_add = 1'b0;
    is_fmerge  = 1'b0;
    is_fcmp    = 1'b0;

    unique case (funct6_i)
      6'b000000: lane_op = 5'd0;                                       // vfadd
      6'b000010: lane_op = 5'd1;                                       // vfsub (vs2 - op1)
      6'b100111: begin lane_op = 5'd1; swap_ab = 1'b1; end             // vfrsub (op1 - vs2)
      6'b100100: lane_op = 5'd2;                                       // vfmul
      6'b101100: begin lane_op = 5'd3; is_fma_acc = 1'b1; end          // vfmacc
      6'b101101: begin lane_op = 5'd6; is_fma_acc = 1'b1; end          // vfnmacc
      6'b101110: begin lane_op = 5'd4; is_fma_acc = 1'b1; end          // vfmsac
      6'b101111: begin lane_op = 5'd5; is_fma_acc = 1'b1; end          // vfnmsac
      6'b101000: begin lane_op = 5'd3; is_fma_add = 1'b1; end          // vfmadd
      6'b101001: begin lane_op = 5'd6; is_fma_add = 1'b1; end          // vfnmadd
      6'b101010: begin lane_op = 5'd4; is_fma_add = 1'b1; end          // vfmsub
      6'b101011: begin lane_op = 5'd5; is_fma_add = 1'b1; end          // vfnmsub
      6'b001000: lane_op = 5'd7;                                       // vfsgnj
      6'b001001: lane_op = 5'd8;                                       // vfsgnjn
      6'b001010: lane_op = 5'd9;                                       // vfsgnjx
      6'b000100: lane_op = 5'd10;                                      // vfmin
      6'b000110: lane_op = 5'd11;                                      // vfmax
      6'b011000: begin lane_op = 5'd12; is_fcmp = 1'b1; end            // vmfeq
      6'b011001: begin lane_op = 5'd14; is_fcmp = 1'b1; end            // vmfle
      6'b011011: begin lane_op = 5'd13; is_fcmp = 1'b1; end            // vmflt
      6'b011100: begin lane_op = 5'd17; is_fcmp = 1'b1; end            // vmfne
      6'b011101: begin lane_op = 5'd15; is_fcmp = 1'b1; end            // vmfgt
      6'b011111: begin lane_op = 5'd16; is_fcmp = 1'b1; end            // vmfge
      6'b010111: begin lane_op = 5'd23; is_fmerge = 1'b1; end          // vfmerge / vfmv.v.f
      6'b010010: begin // VFUNARY0 (vfcvt)
        unique case (vs1_field_i)
          5'b00000: lane_op = 5'd19;
          5'b00001: lane_op = 5'd18;
          5'b00010: lane_op = 5'd21;
          5'b00011: lane_op = 5'd20;
          5'b00110: begin lane_op = 5'd19; lane_rm = 3'd1; end
          5'b00111: begin lane_op = 5'd18; lane_rm = 3'd1; end
          default:  lane_op = 5'd23;
        endcase
      end
      6'b010011: lane_op = 5'd22;                                      // vfclass
      default:   lane_op = 5'd0;
    endcase
  end

  logic [3:0] elem_active_c;
  assign elem_active_c = red_en_i ? 4'b0001 : ((vm_i || is_fmerge) ? vl_elem_i : (vl_elem_i & v0_mask_i));

  // 3-stage control/metadata pipeline aligned with 4-stage lanes (s1_q, s2_q, s3_q -> out)
  logic       v1_q, v2_q, v3_q;
  logic [3:0] seg1_q, seg2_q, seg3_q;
  logic [3:0] act1_q, act2_q, act3_q;
  logic       cmp1_q, cmp2_q, cmp3_q;
  logic       red1_q, red2_q, red3_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      v1_q <= 1'b0;
      v2_q <= 1'b0;
      v3_q <= 1'b0;
    end else if (flush_i) begin
      v1_q <= 1'b0;
      v2_q <= 1'b0;
      v3_q <= 1'b0;
    end else begin
      v1_q <= req_valid_i;
      v2_q <= v1_q;
      v3_q <= v2_q;
    end
  end

  always_ff @(posedge clk_i) begin
    if (req_valid_i) begin
      seg1_q <= req_seg_i;
      act1_q <= elem_active_c;
      cmp1_q <= is_fcmp && !red_en_i;
      red1_q <= red_en_i;
    end
    if (v1_q) begin
      seg2_q <= seg1_q;
      act2_q <= act1_q;
      cmp2_q <= cmp1_q;
      red2_q <= red1_q;
    end
    if (v2_q) begin
      seg3_q <= seg2_q;
      act3_q <= act2_q;
      cmp3_q <= cmp2_q;
      red3_q <= red2_q;
    end
  end

  logic [3:0][31:0] l_res;
  logic [3:0]       l_cmp;
  logic [3:0][4:0]  l_fl;

  genvar g;
  generate
    for (g = 0; g < 4; g++) begin : gen_fp32_lane
      logic [31:0] op1_e, vs2_e, vd_e, in_a, in_b, in_c;
      logic [4:0]  eff_op;
      logic [2:0]  eff_rm;
      assign op1_e = is_opfvf ? scalar_f32_i : vs1_i[g*32 +: 32];
      assign vs2_e = vs2_i[g*32 +: 32];
      assign vd_e  = vd_old_i[g*32 +: 32];

      always_comb begin
        if ((g == 0) && red_en_i) begin
          eff_op = red_op_i;
          eff_rm = frm_i;
          in_a   = red_a_i;
          in_b   = red_b_i;
          in_c   = 32'd0;
        end else begin
          eff_op = lane_op;
          eff_rm = lane_rm;
          if (is_fmerge) begin
            in_a = vs2_e;
            in_b = (!vm_i && !v0_mask_i[g]) ? vs2_e : op1_e;
            in_c = 32'd0;
          end else if (is_fma_acc) begin
            in_a = op1_e;
            in_b = vs2_e;
            in_c = vd_e;
          end else if (is_fma_add) begin
            in_a = op1_e;
            in_b = vd_e;
            in_c = vs2_e;
          end else if (swap_ab) begin
            in_a = op1_e;
            in_b = vs2_e;
            in_c = 32'd0;
          end else begin
            in_a = vs2_e;
            in_b = op1_e;
            in_c = 32'd0;
          end
        end
      end

      vela_vfp32_lane u_lane (
        .clk_i    (clk_i),
        .s1_en_i  (req_valid_i),
        .s2_en_i  (v1_q),
        .s3_en_i  (v2_q),
        .op_i     (eff_op),
        .rm_i     (eff_rm),
        .a_i      (in_a),
        .b_i      (in_b),
        .c_i      (in_c),
        .res_o    (l_res[g]),
        .cmp_o    (l_cmp[g]),
        .fflags_o (l_fl[g])
      );
    end
  endgenerate

  assign rsp_valid_o = v3_q;
  assign rsp_seg_o   = seg3_q;
  assign rsp_red_o   = red3_q;
  assign is_cmp_o    = cmp3_q;

  always_comb begin
    res_o      = 128'd0;
    wstrb_o    = 16'd0;
    cmp_bits_o = 4'd0;
    cmp_en_o   = 4'd0;
    fflags_o   = 5'd0;
    for (int i = 0; i < 4; i++) begin
      res_o[i*32 +: 32] = l_res[i];
      cmp_bits_o[i]     = l_cmp[i];
      if (act3_q[i]) begin
        fflags_o = fflags_o | l_fl[i];
        if (cmp3_q) cmp_en_o[i]       = 1'b1;
        else        wstrb_o[i*4 +: 4] = 4'hF;
      end
    end
  end
endmodule

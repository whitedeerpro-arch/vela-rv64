// SPDX-License-Identifier: MIT
// Vela-RV64 VPU-128: In-Core 128-bit Commercial RVV 1.0 + Operator-Algebra Vector Engine
// Architecture ("Internal Fixed-128b SIMD+Mask Engine + Thin RVV 1.0 Shell"):
//   - VLEN = 128, ELEN = 64, Architectural VRF = 32 x 128-bit (unreset payload, clean 3R+v0 / 1W!)
//   - 1-cycle fast path for vsetvl*, LMUL=1 Int ALU/Mask/16x16 byte vrgather (PSHUFB)/vdot4/vfirst/vcpop
//   - Commercial 4xFP32 parallel vector FP engine (vela_vpu_fp128); SEW=64 FP64 & vfdiv/vfsqrt
//     reuse existing scalar vela_fpu64 (zero duplicate DP FMA / SRT4 silicon!)
//   - Coherent Vector LSU sharing MemBlock's D-TLB/STLB/Sv39x4 PTW + 64KB 8-Bank True VIPT L1D + 512KB L2:
//       * Unit-Stride 8-byte fast beats (2 beats = 128b)
//       * Full Unaligned, Masked, Whole-Reg, Mask-LD/ST, Strided, Indexed Gather/Scatter,
//         Segment (nf=1..7), Fault-Only-First (vle*ff), and exact vstart trap precision!
// - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09)

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_vpu128 #(
  parameter bit CFG_VEC_DOT4 = 1'b1
) (
  input  logic                  clk_i,
  input  logic                  rst_ni,
  input  logic                  flush_i,

  // Non-speculative ROB-head issue from Backend
  input  logic                  req_valid_i,
  /* verilator lint_off UNUSED */
  input  rn_uop_t               req_uop_i,
  /* verilator lint_on UNUSED */
  input  logic [VELA_XLEN-1:0]    rs1_data_i,
  input  logic [VELA_XLEN-1:0]    rs2_data_i,
  input  logic                  sq_empty_i,
  output logic                  busy_o,

  // Live Vector CSR inputs from vela_csr64
  /* verilator lint_off UNUSED */
  input  logic [VELA_XLEN-1:0]    vtype_i,
  input  logic [VELA_XLEN-1:0]    vl_i,
  input  logic [VELA_XLEN-1:0]    vstart_i,
  /* verilator lint_on UNUSED */
  input  logic [1:0]            vxrm_i,
  input  logic [2:0]            frm_i,

  // Vector CSR update pulses back to vela_csr64
  output logic                  vtype_we_o,
  output logic [VELA_XLEN-1:0]    vtype_wdata_o,
  output logic                  vl_we_o,
  output logic [VELA_XLEN-1:0]    vl_wdata_o,
  output logic                  vstart_we_o,
  output logic [VELA_XLEN-1:0]    vstart_wdata_o,
  output logic                  vxsat_we_o,
  output logic                  vxsat_wdata_o,

  // Direct Coherent Memory Port -> vela_memblock (Sv39/Sv39x4 + 64KB True VIPT L1D + 512KB L2)
  output logic                  vmem_req_valid_o,
  output logic                  vmem_req_we_o,
  output logic [VELA_XLEN-1:0]    vmem_req_vaddr_o,
  output logic [1:0]            vmem_req_size_o,   // 0=1B, 1=2B, 2=4B, 3=8B
  output logic [63:0]           vmem_req_wdata_o,
  input  logic                  vmem_req_ready_i,
  input  logic                  vmem_rsp_valid_i,
  input  logic [63:0]           vmem_rsp_rdata_i,
  input  logic                  vmem_rsp_exc_valid_i,
  input  logic [4:0]            vmem_rsp_exc_code_i,
  input  logic [VELA_XLEN-1:0]    vmem_rsp_exc_tval_i,
  input  logic [VELA_XLEN-1:0]    vmem_rsp_exc_tval2_i,

  // Direct Reuse Port -> Existing Scalar vela_fpu64 (for SEW=64 FP64 & vfdiv/vfsqrt)
  output logic                  vfpu64_req_valid_o,
  output logic [5:0]            vfpu64_op_o,       // fpu_op_e
  output logic                  vfpu64_is_sp_o,
  output logic [2:0]            vfpu64_rm_o,
  output logic [63:0]           vfpu64_s1_o,
  output logic [63:0]           vfpu64_s2_o,
  output logic [63:0]           vfpu64_s3_o,
  input  logic                  vfpu64_ready_i,
  input  logic                  vfpu64_rsp_valid_i,
  input  logic [63:0]           vfpu64_rsp_data_i,
  input  logic [4:0]            vfpu64_rsp_fflags_i,

  // CDB Writeback (Slot 8)
  output cdb_wb_t               wb_o
);

  // ==========================================================================
  // 1. Architectural 32x128b VRF (Unreset, Clean 3R+v0 / 1W) & 8x128b Scratch
  // ==========================================================================
  logic [127:0] vrf_q  [0:31];
  logic [127:0] vtmp_q [0:7];

  // ==========================================================================
  // 2. FSM States & Latched Instruction Context
  // ==========================================================================
  typedef enum logic [3:0] {
    VS_IDLE       = 4'd0,
    VS_STAGE_INIT = 4'd1,  // Copy vd..vd+n-1 -> vtmp_q (1 reg/cyc) for aliasing-safe perm/widen
    VS_ALU_LOOP   = 4'd2,  // Multi-beat LMUL/Widen/Narrow/Copy/FP32 loop
    VS_PERM_LOOP  = 4'd3,  // Cross-reg vrgather / vslide* / vcompress / viota / vmsbf
    VS_RED_LOOP   = 4'd4,  // Int & FP32 reductions (vred* / vfred*)
    VS_FPU64_REQ  = 4'd5,  // Reuse scalar u_fpu64 for SEW=64 FP or vfdiv/vfsqrt (issue)
    VS_FPU64_WAIT = 4'd6,  // Wait for scalar u_fpu64 response
    VS_DIV_LOOP   = 4'd7,  // Iterative integer vdiv/vrem per active element
    VS_MEM_WAIT_SQ= 4'd8,  // Wait for older scalar SQ stores to drain before vector LSU
    VS_MEM_REQ    = 4'd9,  // Issue coherent memory beat to vela_memblock
    VS_MEM_WAIT   = 4'd10, // Wait for vela_memblock response / Sv39x4 translation
    VS_DONE       = 4'd11, // Writeback staged vtmp_q -> vrf_q (1 reg/cyc) & complete
    VS_FP_PIPE    = 4'd12, // 4-stage pipelined 4xFP32 vector execution (1 beat/cyc!)
    VS_MUL_PIPE   = 4'd13  // 3-stage pipelined shared segmented int mul / widen-mul / DOT4
  } vpu_state_e;

  vpu_state_e           st_q;
  logic [31:0]          inst_q;
  logic [VELA_ROB_W-1:0]  rob_q;
  logic [63:0]          rs1_q, rs2_q;

  logic [1:0]           sew_q;
  logic [2:0]           lmul_q;
  logic [7:0]           vl_q;
  logic [7:0]           vstart_q;

  logic [3:0]           seg_q;
  logic [3:0]           seg_max_q;
  logic [3:0]           stage_dst_cnt_q;
  logic                 stage_to_alu_q;
  logic                 pipe_issue_done_q;
  logic [3:0]           pipe_rsp_cnt_q;
  logic                 mul_to_vtmp_q;
  logic                 red_wait_q;
  logic [7:0]           elem_q;
  logic [7:0]           elem_max_q;
  logic [7:0]           dst_idx_q;
  logic [2:0]           fld_q;
  logic [63:0]          acc_q;
  logic [4:0]           fflags_q;
  logic                 vxsat_q;
  logic                 vec_dirty_q;
  logic                 first_red_q;

  logic [2:0]           sub_b0_q;
  logic [63:0]          sub_buf_q;
  logic [1:0]           mem_eew_q;
  logic                 mem_is_st_q;
  logic                 mem_is_ff_q;
  logic                 mem_fast8_q;
  logic [1:0]           mem_mop_q;
  logic [2:0]           mem_nf_q;
  logic                 mem_vm_q;

  logic [6:0]           div_cnt_q;
  logic [63:0]          div_rem_q, div_quo_q, div_den_q;
  logic                 div_neg_q_q, div_neg_r_q, div_is_rem_q, div_is_sgn_q;

  // ==========================================================================
  // 3. Helper Functions
  // ==========================================================================
  function automatic logic [7:0] calc_vlmax(input logic [1:0] sew, input logic [2:0] lmul);
    logic [7:0] base;
    base = (sew == 2'd0) ? 8'd16 : (sew == 2'd1) ? 8'd8 : (sew == 2'd2) ? 8'd4 : 8'd2;
    unique case (lmul)
      3'b000:  return base;
      3'b001:  return base << 1;
      3'b010:  return base << 2;
      3'b011:  return base << 3;
      3'b111:  return base >> 1;
      3'b110:  return base >> 2;
      3'b101:  return base >> 3;
      default: return 8'd0;
    endcase
  endfunction

  /* verilator lint_off UNUSED */
  function automatic logic vtype_is_legal(input logic [63:0] vt);
  /* verilator lint_on UNUSED */
    logic [2:0] sew3, lmul3;
    sew3  = vt[5:3];
    lmul3 = vt[2:0];
    if (vt[63:8] != 56'd0) return 1'b0;
    if (sew3 > 3'd3) return 1'b0;
    if (lmul3 == 3'b100) return 1'b0;
    if ((lmul3 == 3'b101) && (sew3 != 3'd0)) return 1'b0;
    if ((lmul3 == 3'b110) && (sew3 >  3'd1)) return 1'b0;
    if ((lmul3 == 3'b111) && (sew3 >  3'd2)) return 1'b0;
    return 1'b1;
  endfunction

  function automatic logic [3:0] lmul_to_nregs(input logic [2:0] lmul);
    unique case (lmul)
      3'b001:  return 4'd2;
      3'b010:  return 4'd4;
      3'b011:  return 4'd8;
      default: return 4'd1;
    endcase
  endfunction

  function automatic logic [4:0] elems_per_reg(input logic [1:0] sew);
    unique case (sew)
      2'd0: return 5'd16;
      2'd1: return 5'd8;
      2'd2: return 5'd4;
      2'd3: return 5'd2;
    endcase
  endfunction

  function automatic logic [1:0] width_to_eew(input logic [2:0] w);
    unique case (w)
      3'b000:  return 2'd0;
      3'b101:  return 2'd1;
      3'b110:  return 2'd2;
      default: return 2'd3;
    endcase
  endfunction

  function automatic logic [63:0] vrf_read_elem_u(input logic [127:0] reg_val, input logic [3:0] eidx, input logic [1:0] sew);
    unique case (sew)
      2'd0: return {56'd0, reg_val[eidx*8       +:  8]};
      2'd1: return {48'd0, reg_val[eidx[2:0]*16 +: 16]};
      2'd2: return {32'd0, reg_val[eidx[1:0]*32 +: 32]};
      2'd3: return         reg_val[eidx[0]*64   +: 64];
    endcase
  endfunction

  function automatic logic [63:0] vrf_read_elem_s(input logic [127:0] reg_val, input logic [3:0] eidx, input logic [1:0] sew);
    unique case (sew)
      2'd0: return {{56{reg_val[eidx*8       +  7]}}, reg_val[eidx*8       +:  8]};
      2'd1: return {{48{reg_val[eidx[2:0]*16 + 15]}}, reg_val[eidx[2:0]*16 +: 16]};
      2'd2: return {{32{reg_val[eidx[1:0]*32 + 31]}}, reg_val[eidx[1:0]*32 +: 32]};
      2'd3: return                                    reg_val[eidx[0]*64   +: 64];
    endcase
  endfunction

  function automatic logic [127:0] vrf_write_elem(
    input logic [127:0] old_val,
    input logic [3:0]   eidx,
    input logic [1:0]   sew,
    input logic [63:0]  val
  );
    logic [127:0] o;
    o = old_val;
    unique case (sew)
      2'd0: o[eidx*8       +:  8] = val[7:0];
      2'd1: o[eidx[2:0]*16 +: 16] = val[15:0];
      2'd2: o[eidx[1:0]*32 +: 32] = val[31:0];
      2'd3: o[eidx[0]*64   +: 64] = val;
    endcase
    return o;
  endfunction

  function automatic logic [127:0] apply_wstrb(
    input logic [127:0] old_v,
    input logic [127:0] new_v,
    input logic [15:0]  wstrb
  );
    logic [127:0] o;
    for (int b = 0; b < 16; b++) begin
      o[b*8 +: 8] = wstrb[b] ? new_v[b*8 +: 8] : old_v[b*8 +: 8];
    end
    return o;
  endfunction

  function automatic logic elem_is_active(
    input logic [7:0]   e,
    input logic         vm,
    input logic [127:0] v0
  );
    return vm || ((e < 8'd128) && v0[e[6:0]]);
  endfunction

  // ==========================================================================
  // 4. Current Instruction Decode (Supports Live req_i & Latched inst_q)
  // ==========================================================================
  cdb_wb_t     wb_q;
  logic        vtype_we_q, vl_we_q, vstart_we_q, vxsat_we_q, vxsat_wd_q;
  logic [63:0] vtype_wd_q, vl_wd_q, vstart_wd_q;
  // 1-cycle local bypass of vtype/vl/vstart from previous VPU op (zero-bubble back-to-back!)
  /* verilator lint_off UNUSED */
  logic [63:0] eff_vtype_c, eff_vl_c, eff_vstart_c;
  /* verilator lint_on UNUSED */
  assign eff_vtype_c  = vtype_we_q  ? vtype_wd_q  : vtype_i;
  assign eff_vl_c     = vl_we_q     ? vl_wd_q     : vl_i;
  assign eff_vstart_c = vstart_we_q ? vstart_wd_q : vstart_i;

  logic [31:0] cur_inst;
  logic [1:0]  cur_sew;
  logic [2:0]  cur_lmul;
  logic [7:0]  cur_vl, cur_vstart;
  logic [63:0] cur_rs1, cur_rs2;
  logic [3:0]  cur_seg;

  assign cur_inst   = (st_q == VS_IDLE) ? req_uop_i.raw_inst : inst_q;
  assign cur_sew    = (st_q == VS_IDLE) ? eff_vtype_c[4:3]   : sew_q;
  assign cur_lmul   = (st_q == VS_IDLE) ? eff_vtype_c[2:0]   : lmul_q;
  assign cur_vl     = (st_q == VS_IDLE) ? eff_vl_c[7:0]      : vl_q;
  assign cur_vstart = (st_q == VS_IDLE) ? eff_vstart_c[7:0]  : vstart_q;
  assign cur_rs1    = (st_q == VS_IDLE) ? rs1_data_i         : rs1_q;
  assign cur_rs2    = (st_q == VS_IDLE) ? rs2_data_i         : rs2_q;
  assign cur_seg    = (st_q == VS_IDLE) ? 4'd0               : seg_q;

  logic [6:0] cur_opc;
  logic [4:0] cur_vd, cur_vs1, cur_vs2;
  logic [2:0] cur_f3;
  logic       cur_vm;
  logic [5:0] cur_f6;
  assign cur_opc = cur_inst[6:0];
  assign cur_vd  = cur_inst[11:7];
  assign cur_f3  = cur_inst[14:12];
  assign cur_vs1 = cur_inst[19:15];
  assign cur_vs2 = cur_inst[24:20];
  assign cur_vm  = cur_inst[25];
  assign cur_f6  = cur_inst[31:26];

  logic is_opv, is_vld, is_vst, is_vset;
  assign is_opv  = (cur_opc == 7'b1010111);
  assign is_vld  = (cur_opc == 7'b0000111);
  assign is_vst  = (cur_opc == 7'b0100111);
  assign is_vset = is_opv && (cur_f3 == 3'b111);

  logic is_op_i, is_op_m, is_op_f;
  assign is_op_i = is_opv && ((cur_f3 == 3'b000) || (cur_f3 == 3'b011) || (cur_f3 == 3'b100));
  assign is_op_m = is_opv && ((cur_f3 == 3'b010) || (cur_f3 == 3'b110));
  assign is_op_f = is_opv && ((cur_f3 == 3'b001) || (cur_f3 == 3'b101));

  logic is_vmvr_copy;
  logic is_vmv_xs, is_vmv_sx, is_vfmv_fs, is_vfmv_sf;
  logic is_vcpop, is_vfirst, is_vmunary_mask, is_viota, is_vcompress;
  logic is_vred_int, is_vwred_int, is_vfred;
  logic is_vslide, is_vslide1, is_vfslide1, is_vrgather_any, is_vrgatherei16;
  logic is_vdiv_int, is_vfdiv_sqrt, is_widen_int, is_widen_mul, is_dot4_inst, is_sw_mul, is_vec_mul_op, is_mul_sew64_c;
  logic is_narrow_int, is_mask_log_op, is_zext_op;

  assign is_vmvr_copy    = is_opv && (cur_f3 == 3'b011) && (cur_f6 == 6'b100111);
  assign is_vmv_xs       = is_opv && (cur_f3 == 3'b010) && (cur_f6 == 6'b010000) && (cur_vs1 == 5'b00000);
  assign is_vcpop        = is_opv && (cur_f3 == 3'b010) && (cur_f6 == 6'b010000) && (cur_vs1 == 5'b10000);
  assign is_vfirst       = is_opv && (cur_f3 == 3'b010) && (cur_f6 == 6'b010000) && (cur_vs1 == 5'b10001);
  assign is_vmv_sx       = is_opv && (cur_f3 == 3'b110) && (cur_f6 == 6'b010000) && (cur_vs2 == 5'b00000);
  assign is_vfmv_fs      = is_opv && (cur_f3 == 3'b001) && (cur_f6 == 6'b010000) && (cur_vs1 == 5'b00000);
  assign is_vfmv_sf      = is_opv && (cur_f3 == 3'b101) && (cur_f6 == 6'b010000) && (cur_vs2 == 5'b00000);
  assign is_vmunary_mask = is_opv && (cur_f3 == 3'b010) && (cur_f6 == 6'b010100) &&
                           ((cur_vs1 == 5'b00001) || (cur_vs1 == 5'b00010) || (cur_vs1 == 5'b00011));
  assign is_viota        = is_opv && (cur_f3 == 3'b010) && (cur_f6 == 6'b010100) && (cur_vs1 == 5'b10000);
  assign is_vcompress    = is_opv && (cur_f3 == 3'b010) && (cur_f6 == 6'b010111);
  assign is_vwred_int    = is_opv && (cur_f3 == 3'b000) && ((cur_f6 == 6'b110000) || (cur_f6 == 6'b110001));
  assign is_vred_int     = (is_opv && (cur_f3 == 3'b010) && (cur_f6[5:3] == 3'b000)) || is_vwred_int;
  assign is_vfred        = is_opv && (cur_f3 == 3'b001) &&
                           ((cur_f6 == 6'b000001) || (cur_f6 == 6'b000011) ||
                            (cur_f6 == 6'b000101) || (cur_f6 == 6'b000111));
  assign is_vslide       = is_op_i && ((cur_f3 == 3'b100) || (cur_f3 == 3'b011)) &&
                           ((cur_f6 == 6'b001110) || (cur_f6 == 6'b001111));
  assign is_vslide1      = is_opv && (cur_f3 == 3'b110) && ((cur_f6 == 6'b001110) || (cur_f6 == 6'b001111));
  assign is_vfslide1     = is_opv && (cur_f3 == 3'b101) && ((cur_f6 == 6'b001110) || (cur_f6 == 6'b001111));
  assign is_vrgatherei16 = is_opv && (cur_f3 == 3'b000) && (cur_f6 == 6'b001110);
  assign is_vrgather_any = is_op_i && ((cur_f6 == 6'b001100) || is_vrgatherei16);
  assign is_vdiv_int     = is_op_m && (cur_f6[5:2] == 4'b1000);
  assign is_vfdiv_sqrt   = is_op_f && ((cur_f6 == 6'b100000) || (cur_f6 == 6'b100001) ||
                                       ((cur_f3 == 3'b001) && (cur_f6 == 6'b010011) && (cur_vs1 == 5'b00000)));
  assign is_widen_mul    = is_op_m && (
                             (cur_f6 == 6'b111000) || (cur_f6 == 6'b111010) || (cur_f6 == 6'b111011) ||
                             (cur_f6[5:2] == 4'b1111));
  assign is_widen_int    = is_op_m && ((cur_f6[5:3] == 3'b110) || is_widen_mul);
  assign is_dot4_inst    = CFG_VEC_DOT4 && is_opv && (cur_f3 == 3'b010) && (cur_sew == 2'd2) &&
                           ((cur_f6 == 6'b101000) || (cur_f6 == 6'b101010) || (cur_f6 == 6'b101100));
  assign is_sw_mul       = is_op_m && (
                             (cur_f6[5:2] == 4'b1001) ||
                             (cur_f6 == 6'b101001) || (cur_f6 == 6'b101011) ||
                             (cur_f6 == 6'b101101) || (cur_f6 == 6'b101111));
  assign is_vec_mul_op   = is_widen_mul || is_dot4_inst || is_sw_mul;
  assign is_mul_sew64_c  = is_sw_mul && (cur_sew == 2'd3);
  assign is_narrow_int   = is_op_i && ((cur_f6 == 6'b101100) || (cur_f6 == 6'b101101));
  assign is_mask_log_op  = is_opv && (cur_f3 == 3'b010) && (cur_f6[5:3] == 3'b011);
  assign is_zext_op      = is_opv && (cur_f3 == 3'b010) && (cur_f6 == 6'b010010);

  logic [3:0] cur_nregs;
  assign cur_nregs = lmul_to_nregs(cur_lmul);

  logic use_perm_fsm;
  assign use_perm_fsm = is_vslide || is_vslide1 || is_vfslide1 || is_vcompress ||
                        is_viota || is_vmunary_mask || is_vrgatherei16 ||
                        (is_vrgather_any && (cur_nregs > 4'd1));

  // Element -> (reg_offset, elem_idx_in_reg) for current elem_q at sew_q
  logic [3:0] elem_ro_c, elem_ei_c;
  always_comb begin
    unique case (sew_q)
      2'd0: begin elem_ro_c = {1'b0, elem_q[6:4]}; elem_ei_c = elem_q[3:0];         end
      2'd1: begin elem_ro_c = {1'b0, elem_q[5:3]}; elem_ei_c = {1'b0, elem_q[2:0]}; end
      2'd2: begin elem_ro_c = {1'b0, elem_q[4:2]}; elem_ei_c = {2'b0, elem_q[1:0]}; end
      2'd3: begin elem_ro_c = {1'b0, elem_q[3:1]}; elem_ei_c = {3'b0, elem_q[0]};   end
    endcase
  end

  // ==========================================================================
  // 5. Segment Addressing for ALU / FP32 / Permute / Mem / FPU64
  // ==========================================================================
  logic [4:0]  epr_c;
  logic [6:0]  seg_elem_base_c;
  logic [15:0] seg_v0_mask_c, seg_vl_elem_c;
  logic [4:0]  alu_vs1_reg, alu_vs2_reg, alu_vd_reg, zext_vs2_reg;
  logic        alu_widen_hi, alu_narrow_hi, is_widen_wv_wx;

  assign epr_c          = elems_per_reg(cur_sew);
  assign is_widen_wv_wx = is_widen_int && (cur_f6[5:2] == 4'b1101);

  always_comb begin
    logic [7:0] base_e;
    if (cur_vs1[2:1] == 2'b11)      zext_vs2_reg = cur_vs2 + {2'd0, cur_seg[3:1]};
    else if (cur_vs1[2:1] == 2'b10) zext_vs2_reg = cur_vs2 + {3'd0, cur_seg[3:2]};
    else                            zext_vs2_reg = cur_vs2 + {4'd0, cur_seg[3]};

    if (is_widen_int) begin
      alu_widen_hi  = cur_seg[0];
      alu_narrow_hi = 1'b0;
      alu_vs1_reg   = cur_vs1 + {2'd0, cur_seg[3:1]};
      alu_vs2_reg   = is_widen_wv_wx ? (cur_vs2 + {1'd0, cur_seg}) : (cur_vs2 + {2'd0, cur_seg[3:1]});
      alu_vd_reg    = cur_vd  + {1'd0, cur_seg};
      base_e        = ({4'd0, cur_seg[3:1]} * {3'd0, epr_c});
    end else if (is_narrow_int) begin
      alu_widen_hi  = 1'b0;
      alu_narrow_hi = cur_seg[0];
      alu_vs1_reg   = cur_vs1 + {2'd0, cur_seg[3:1]};
      alu_vs2_reg   = cur_vs2 + {1'd0, cur_seg};
      alu_vd_reg    = cur_vd  + {2'd0, cur_seg[3:1]};
      base_e        = ({4'd0, cur_seg[3:1]} * {3'd0, epr_c});
    end else if (is_zext_op) begin
      alu_widen_hi  = 1'b0;
      alu_narrow_hi = 1'b0;
      alu_vs1_reg   = cur_vs1;
      alu_vs2_reg   = zext_vs2_reg;
      alu_vd_reg    = cur_vd + {1'd0, cur_seg};
      base_e        = ({4'd0, cur_seg} * {3'd0, epr_c});
    end else if ((st_q == VS_MUL_PIPE) && is_mul_sew64_c) begin
      alu_widen_hi  = 1'b0;
      alu_narrow_hi = 1'b0;
      alu_vs1_reg   = cur_vs1 + {2'd0, cur_seg[3:1]};
      alu_vs2_reg   = cur_vs2 + {2'd0, cur_seg[3:1]};
      alu_vd_reg    = cur_vd  + {2'd0, cur_seg[3:1]};
      base_e        = ({5'd0, cur_seg[3:1]} << 1);
    end else begin
      alu_widen_hi  = 1'b0;
      alu_narrow_hi = 1'b0;
      alu_vs1_reg   = cur_vs1 + {1'd0, cur_seg};
      alu_vs2_reg   = cur_vs2 + {1'd0, cur_seg};
      alu_vd_reg    = cur_vd  + {1'd0, cur_seg};
      base_e        = ({4'd0, cur_seg} * {3'd0, epr_c});
    end

    seg_elem_base_c = base_e[6:0];
    seg_v0_mask_c   = 16'd0;
    seg_vl_elem_c   = 16'd0;
    for (int i = 0; i < 16; i++) begin
      logic [7:0] ae;
      ae = base_e + {4'd0, i[3:0]};
      if (is_mask_log_op) begin
        seg_vl_elem_c[i] = ({cur_seg, i[3:0]} < cur_vl);
        seg_v0_mask_c[i] = 1'b1;
      end else begin
        seg_vl_elem_c[i] = (i[4:0] < epr_c) && (ae < cur_vl) && (ae >= cur_vstart);
        seg_v0_mask_c[i] = (ae < 8'd128) ? vrf_q[0][ae[6:0]] : 1'b0;
      end
    end
  end

  // Pre-compute Vector LSU element addressing (for clean VRF read port muxing)
  logic [3:0] vmem_reg_idx_c, vmem_eidx_c, vmem_iro_c, vmem_iei_c;
  logic [1:0] vmem_ieew_c;
  logic [4:0] vmem_vreg_num_c;
  always_comb begin
    logic [3:0] f_step;
    unique case (mem_eew_q)
      2'd0: begin vmem_reg_idx_c = {1'b0, elem_q[6:4]}; vmem_eidx_c = elem_q[3:0];         end
      2'd1: begin vmem_reg_idx_c = {1'b0, elem_q[5:3]}; vmem_eidx_c = {1'b0, elem_q[2:0]}; end
      2'd2: begin vmem_reg_idx_c = {1'b0, elem_q[4:2]}; vmem_eidx_c = {2'b0, elem_q[1:0]}; end
      2'd3: begin vmem_reg_idx_c = {1'b0, elem_q[3:1]}; vmem_eidx_c = {3'b0, elem_q[0]};   end
    endcase
    vmem_ieew_c = width_to_eew(cur_f3);
    unique case (vmem_ieew_c)
      2'd0: begin vmem_iro_c = {1'b0, elem_q[6:4]}; vmem_iei_c = elem_q[3:0];         end
      2'd1: begin vmem_iro_c = {1'b0, elem_q[5:3]}; vmem_iei_c = {1'b0, elem_q[2:0]}; end
      2'd2: begin vmem_iro_c = {1'b0, elem_q[4:2]}; vmem_iei_c = {2'b0, elem_q[1:0]}; end
      2'd3: begin vmem_iro_c = {1'b0, elem_q[3:1]}; vmem_iei_c = {3'b0, elem_q[0]};   end
    endcase
    f_step          = (mem_nf_q == 3'd0) ? 4'd1 : lmul_to_nregs(lmul_q);
    vmem_vreg_num_c = cur_vd + {1'b0, (({1'b0, fld_q} * f_step) + vmem_reg_idx_c)};
  end

  // ==========================================================================
  // 6. Unified 3R+v0 VRF Read Ports & 1R Scratch Read Port
  // ==========================================================================
  logic [4:0]   vrf_r1_addr_c, vrf_r2_addr_c, vrf_rd_addr_c;
  logic [127:0] vrf_r1_c, vrf_r2_c, vrf_rd_c, vrf_v0_c;
  logic [2:0]   vtmp_raddr_c;
  logic [127:0] vtmp_r_c;

  // Permute source register offset (needs vrf_r1_c for vrgather index!)
  logic [3:0]   perm_s_ro_c, perm_s_ei_c, perm_c_ei_c;
  logic [2:0]   perm_c_ro_c;
  logic         perm_src_valid_c, perm_use_scalar_c;
  logic [63:0]  perm_scalar_val_c;

  // Port 1 (vs1) address & read (always independent of other VRF ports)
  always_comb begin
    unique case (st_q)
      VS_IDLE, VS_ALU_LOOP, VS_FP_PIPE, VS_MUL_PIPE:
        vrf_r1_addr_c = is_op_f ? (cur_vs1 + {1'd0, cur_seg}) : alu_vs1_reg;
      VS_PERM_LOOP: begin
        if (is_vcompress)        vrf_r1_addr_c = cur_vs1;
        else if (is_vrgatherei16) vrf_r1_addr_c = cur_vs1 + {2'd0, elem_q[5:3]};
        else                     vrf_r1_addr_c = cur_vs1 + {1'd0, elem_ro_c};
      end
      VS_FPU64_REQ, VS_FPU64_WAIT, VS_DIV_LOOP:
        vrf_r1_addr_c = cur_vs1 + {1'd0, elem_ro_c};
      default: vrf_r1_addr_c = cur_vs1;
    endcase
  end

  assign vrf_v0_c = vrf_q[0];
  assign vrf_r1_c = vrf_q[vrf_r1_addr_c];

  // IEEE-754 RV64FD NaN-boxing check for scalar FP32 operand (OPFVF)
  logic [31:0] scalar_f32_c;
  assign scalar_f32_c = (cur_rs1[63:32] == 32'hFFFF_FFFF) ? cur_rs1[31:0] : 32'h7FC0_0000;

  // Compute permute source index/register from vrf_r1_c / rs1_q / imm
  always_comb begin
    logic [63:0] vlmax64, off, s_idx;
    logic        is_up;
    vlmax64           = {56'd0, calc_vlmax(sew_q, lmul_q)};
    perm_s_ro_c       = elem_ro_c;
    perm_s_ei_c       = elem_ei_c;
    perm_src_valid_c  = 1'b1;
    perm_use_scalar_c = 1'b0;
    perm_scalar_val_c = (is_vfslide1 && (sew_q == 2'd2)) ? {32'd0, scalar_f32_c} : rs1_q;

    unique case (sew_q)
      2'd0: begin perm_c_ro_c = dst_idx_q[6:4]; perm_c_ei_c = dst_idx_q[3:0];         end
      2'd1: begin perm_c_ro_c = dst_idx_q[5:3]; perm_c_ei_c = {1'b0, dst_idx_q[2:0]}; end
      2'd2: begin perm_c_ro_c = dst_idx_q[4:2]; perm_c_ei_c = {2'b0, dst_idx_q[1:0]}; end
      2'd3: begin perm_c_ro_c = dst_idx_q[3:1]; perm_c_ei_c = {3'b0, dst_idx_q[0]};   end
    endcase

    if (is_vslide || is_vslide1 || is_vfslide1) begin
      is_up = (cur_f6 == 6'b001110);
      off   = (is_vslide1 || is_vfslide1) ? 64'd1 :
              (cur_f3 == 3'b011)          ? {59'd0, cur_vs1} : rs1_q;
      if (is_up) begin
        if ({56'd0, elem_q} >= off) begin
          s_idx = {56'd0, elem_q} - off;
        end else begin
          s_idx            = 64'd0;
          perm_src_valid_c = 1'b0;
          perm_use_scalar_c = (is_vslide1 || is_vfslide1);
        end
      end else begin
        s_idx = {56'd0, elem_q} + off;
        if ((is_vslide1 || is_vfslide1) && (elem_q == (elem_max_q - 8'd1))) begin
          perm_src_valid_c  = 1'b0;
          perm_use_scalar_c = 1'b1;
        end else if (s_idx >= vlmax64) begin
          perm_src_valid_c  = 1'b0;
        end
      end
      unique case (sew_q)
        2'd0: begin perm_s_ro_c = {1'b0, s_idx[6:4]}; perm_s_ei_c = s_idx[3:0];         end
        2'd1: begin perm_s_ro_c = {1'b0, s_idx[5:3]}; perm_s_ei_c = {1'b0, s_idx[2:0]}; end
        2'd2: begin perm_s_ro_c = {1'b0, s_idx[4:2]}; perm_s_ei_c = {2'b0, s_idx[1:0]}; end
        2'd3: begin perm_s_ro_c = {1'b0, s_idx[3:1]}; perm_s_ei_c = {3'b0, s_idx[0]};   end
      endcase
    end else if (is_vrgather_any) begin
      if (is_vrgatherei16)       s_idx = {48'd0, vrf_r1_c[elem_q[2:0]*16 +: 16]};
      else if (cur_f3 == 3'b000) s_idx = vrf_read_elem_u(vrf_r1_c, elem_ei_c, sew_q);
      else if (cur_f3 == 3'b011) s_idx = {59'd0, cur_vs1};
      else                       s_idx = rs1_q;
      if (s_idx >= vlmax64) begin
        perm_src_valid_c = 1'b0;
        s_idx            = 64'd0;
      end
      unique case (sew_q)
        2'd0: begin perm_s_ro_c = {1'b0, s_idx[6:4]}; perm_s_ei_c = s_idx[3:0];         end
        2'd1: begin perm_s_ro_c = {1'b0, s_idx[5:3]}; perm_s_ei_c = {1'b0, s_idx[2:0]}; end
        2'd2: begin perm_s_ro_c = {1'b0, s_idx[4:2]}; perm_s_ei_c = {2'b0, s_idx[1:0]}; end
        2'd3: begin perm_s_ro_c = {1'b0, s_idx[3:1]}; perm_s_ei_c = {3'b0, s_idx[0]};   end
      endcase
    end
  end

  // Ports 2 (vs2) & 3 (vd) address muxes + scratch read address
  logic is_fp_cmp_inst_c, is_alu_mdst_inst_c;
  assign is_fp_cmp_inst_c   = is_op_f && ((cur_f6 == 6'b011000) || (cur_f6 == 6'b011001) ||
                                          (cur_f6 == 6'b011011) || (cur_f6 == 6'b011100) ||
                                          (cur_f6 == 6'b011101) || (cur_f6 == 6'b011111));
  assign is_alu_mdst_inst_c = is_mask_log_op ||
                              (is_op_i && ((cur_f6[5:3] == 3'b011) || (cur_f6 == 6'b010001) || (cur_f6 == 6'b010011)));

  always_comb begin
    unique case (st_q)
      VS_IDLE, VS_ALU_LOOP, VS_FP_PIPE, VS_MUL_PIPE: begin
        vrf_r2_addr_c = is_vmvr_copy ? (cur_vs2 + {1'd0, cur_seg}) :
                        is_op_f      ? (cur_vs2 + {1'd0, cur_seg}) : alu_vs2_reg;
        vrf_rd_addr_c = is_op_f ? (is_fp_cmp_inst_c   ? cur_vd : (cur_vd + {1'd0, cur_seg})) :
                                  (is_alu_mdst_inst_c ? cur_vd : alu_vd_reg);
      end
      VS_STAGE_INIT: begin
        vrf_r2_addr_c = cur_vs2;
        vrf_rd_addr_c = cur_vd + {1'd0, seg_q};
      end
      VS_PERM_LOOP: begin
        vrf_r2_addr_c = (is_vmunary_mask || is_viota) ? cur_vs2 :
                        is_vcompress                  ? (cur_vs2 + {1'd0, elem_ro_c}) :
                                                        (cur_vs2 + {1'd0, perm_s_ro_c});
        vrf_rd_addr_c = cur_vd;
      end
      VS_RED_LOOP: begin
        vrf_r2_addr_c = cur_vs2 + {1'd0, elem_ro_c};
        vrf_rd_addr_c = cur_vd;
      end
      VS_FPU64_REQ, VS_FPU64_WAIT: begin
        vrf_r2_addr_c = cur_vs2 + {1'd0, elem_ro_c};
        vrf_rd_addr_c = (is_vfred || is_fp_cmp_inst_c) ? cur_vd : (cur_vd + {1'd0, elem_ro_c});
      end
      VS_DIV_LOOP: begin
        vrf_r2_addr_c = cur_vs2 + {1'd0, elem_ro_c};
        vrf_rd_addr_c = cur_vd  + {1'd0, elem_ro_c};
      end
      VS_MEM_REQ, VS_MEM_WAIT: begin
        vrf_r2_addr_c = cur_vs2 + {1'd0, vmem_iro_c};
        vrf_rd_addr_c = mem_fast8_q ? (cur_vd + {2'd0, elem_q[3:1]}) : vmem_vreg_num_c;
      end
      default: begin
        vrf_r2_addr_c = cur_vs2;
        vrf_rd_addr_c = cur_vd;
      end
    endcase

    unique case (st_q)
      VS_ALU_LOOP:  vtmp_raddr_c = is_narrow_int ? seg_q[3:1] : seg_q[2:0];
      VS_MUL_PIPE:  vtmp_raddr_c = seg_q[2:0];
      VS_PERM_LOOP: vtmp_raddr_c = is_vmunary_mask ? 3'd0 : is_vcompress ? perm_c_ro_c[2:0] : elem_ro_c[2:0];
      VS_DONE:      vtmp_raddr_c = seg_q[2:0];
      default:      vtmp_raddr_c = 3'd0;
    endcase
  end

  assign vrf_r2_c = vrf_q[vrf_r2_addr_c];
  assign vrf_rd_c = vrf_q[vrf_rd_addr_c];
  assign vtmp_r_c = vtmp_q[vtmp_raddr_c];

  // ==========================================================================
  // 7. Combinational vsetvli / vsetivli / vsetvl Evaluation (1-Cycle!)
  // ==========================================================================
  logic [63:0] vset_new_vtype, vset_new_vl;
  always_comb begin
    logic [63:0] req_vt, avl;
    logic [7:0]  new_vlmax, old_vlmax;
    logic        legal;
    if (cur_inst[31] == 1'b0) begin
      req_vt = {53'd0, cur_inst[30:20]};
      avl    = cur_rs1;
    end else if (cur_inst[30] == 1'b1) begin
      req_vt = {54'd0, cur_inst[29:20]};
      avl    = {59'd0, cur_vs1};
    end else begin
      req_vt = cur_rs2;
      avl    = cur_rs1;
    end

    legal     = vtype_is_legal(req_vt);
    new_vlmax = legal ? calc_vlmax(req_vt[4:3], req_vt[2:0]) : 8'd0;
    old_vlmax = (!eff_vtype_c[63]) ? calc_vlmax(eff_vtype_c[4:3], eff_vtype_c[2:0]) : 8'd0;

    if (!legal) begin
      vset_new_vtype = 64'h8000_0000_0000_0000;
      vset_new_vl    = 64'd0;
    end else if ((cur_inst[31:30] != 2'b11) && (cur_vs1 == 5'd0) && (cur_vd == 5'd0)) begin
      if (!eff_vtype_c[63] && (new_vlmax == old_vlmax)) begin
        vset_new_vtype = req_vt;
        vset_new_vl    = eff_vl_c;
      end else begin
        vset_new_vtype = 64'h8000_0000_0000_0000;
        vset_new_vl    = 64'd0;
      end
    end else if ((cur_inst[31:30] != 2'b11) && (cur_vs1 == 5'd0)) begin
      vset_new_vtype = req_vt;
      vset_new_vl    = {56'd0, new_vlmax};
    end else begin
      vset_new_vtype = req_vt;
      vset_new_vl    = (avl > {56'd0, new_vlmax}) ? {56'd0, new_vlmax} : avl;
    end
  end

  // ==========================================================================
  // 8. 1-Cycle Mask Query (vcpop.m / vfirst.m) & Scalar Extract (vmv.x.s / vfmv.f.s)
  // ==========================================================================
  logic [63:0] vcpop_res_c, vfirst_res_c, vmv_xs_res_c, vfmv_fs_res_c;
  always_comb begin
    logic [127:0] m_eff;
    logic [7:0]   pop;
    logic         fnd;
    logic [63:0]  fst;
    m_eff = 128'd0;
    for (int i = 0; i < 128; i++) begin
      m_eff[i] = (i[7:0] < cur_vl) && vrf_r2_c[i] && (cur_vm || vrf_v0_c[i]);
    end
    pop = 8'd0;
    fst = 64'hFFFF_FFFF_FFFF_FFFF;
    fnd = 1'b0;
    for (int i = 0; i < 128; i++) begin
      pop = pop + {7'd0, m_eff[i]};
      if (!fnd && m_eff[i]) begin
        fst = {57'd0, i[6:0]};
        fnd = 1'b1;
      end
    end
    vcpop_res_c   = {56'd0, pop};
    vfirst_res_c  = fst;
    vmv_xs_res_c  = vrf_read_elem_s(vrf_r2_c, 4'd0, cur_sew);
    vfmv_fs_res_c = (cur_sew == 2'd2) ? {32'hFFFF_FFFF, vrf_r2_c[31:0]} : vrf_r2_c[63:0];
  end

  // ==========================================================================
  // 9. Fast 1-Cycle 128b ALU + 3-Stage Shared Mul + 4-Stage 4xFP32 Pipe
  // ==========================================================================
  logic [127:0] alu_vs2_val, alu_vd_in_val;
  always_comb begin
    alu_vs2_val = vrf_r2_c;
    if (is_zext_op) begin
      if (cur_vs1[2:1] == 2'b11)      alu_vs2_val = {64'd0,  cur_seg[0] ? vrf_r2_c[127:64] : vrf_r2_c[63:0]};
      else if (cur_vs1[2:1] == 2'b10) alu_vs2_val = {96'd0,  vrf_r2_c[cur_seg[1:0]*32 +: 32]};
      else                            alu_vs2_val = {112'd0, vrf_r2_c[cur_seg[2:0]*16 +: 16]};
    end
    alu_vd_in_val = (((st_q == VS_ALU_LOOP) && (is_widen_int || is_narrow_int)) ||
                     ((st_q == VS_MUL_PIPE) && mul_to_vtmp_q))
                    ? vtmp_r_c : vrf_rd_c;
  end

  logic [127:0] alu_res_c;
  logic [15:0]  alu_wstrb_c, alu_mbits_c, alu_men_c;
  logic         alu_is_mdst_c, alu_vxsat_c;

  vela_vpu_alu128 #(.CFG_VEC_DOT4(CFG_VEC_DOT4)) u_alu128 (
    .funct6_i      (cur_f6),
    .funct3_i      (cur_f3),
    .vs1_field_i   (cur_vs1),
    .sew_i         (cur_sew),
    .vm_i          (cur_vm),
    .vxrm_i        (vxrm_i),
    .vs1_i         (vrf_r1_c),
    .vs2_i         (alu_vs2_val),
    .vd_old_i      (alu_vd_in_val),
    .scalar_x_i    (cur_rs1),
    .v0_mask_i     (seg_v0_mask_c),
    .vl_elem_i     (seg_vl_elem_c),
    .seg_base_i    (seg_elem_base_c),
    .is_widen_hi_i (alu_widen_hi),
    .is_narrow_hi_i(alu_narrow_hi),
    .res_o         (alu_res_c),
    .wstrb_o       (alu_wstrb_c),
    .mask_bits_o   (alu_mbits_c),
    .mask_en_o     (alu_men_c),
    .is_mask_dst_o (alu_is_mdst_c),
    .vxsat_o       (alu_vxsat_c)
  );

  // 3-Stage Pipelined Shared Segmented Integer Multiplier (vmul/vmacc/vwmul/vwmacc/vdot4)
  logic         mul_req_valid_c, mul_rsp_valid_c;
  logic [3:0]   mul_rsp_seg_c;
  logic [127:0] mul_res_c;
  logic [15:0]  mul_wstrb_c;

  assign mul_req_valid_c = (st_q == VS_MUL_PIPE) && !pipe_issue_done_q && !flush_i;

  vela_vpu_mul128 #(.CFG_VEC_DOT4(CFG_VEC_DOT4)) u_mul128 (
    .clk_i         (clk_i),
    .rst_ni        (rst_ni),
    .flush_i       (flush_i),
    .req_valid_i   (mul_req_valid_c),
    .req_seg_i     (seg_q),
    .sew64_hi_i    (is_mul_sew64_c && seg_q[0]),
    .funct6_i      (cur_f6),
    .funct3_i      (cur_f3),
    .sew_i         (cur_sew),
    .vm_i          (cur_vm),
    .vs1_i         (vrf_r1_c),
    .vs2_i         (vrf_r2_c),
    .vd_old_i      (alu_vd_in_val),
    .scalar_x_i    (cur_rs1),
    .v0_mask_i     (seg_v0_mask_c),
    .vl_elem_i     (seg_vl_elem_c),
    .is_widen_hi_i (alu_widen_hi),
    .rsp_valid_o   (mul_rsp_valid_c),
    .rsp_seg_o     (mul_rsp_seg_c),
    .res_o         (mul_res_c),
    .wstrb_o       (mul_wstrb_c)
  );

  // 4-Stage Pipelined 4xFP32 Unit (lane 0 time-shared for vfred* — 0 duplicate 5th lane!)
  logic         fp_red_req_c, fp_vec_req_c, fp_rsp_valid_c, fp_rsp_red_c;
  logic [3:0]   fp_rsp_seg_c;
  logic [4:0]   fred_op_c;
  logic [31:0]  fred_b_c;
  logic [127:0] fp_res_c;
  logic [15:0]  fp_wstrb_c;
  logic [3:0]   fp_cmp_bits_c, fp_cmp_en_c;
  logic         fp_is_cmp_c;
  logic [4:0]   fp_fflags_c;

  always_comb begin
    fred_b_c     = vrf_r2_c[elem_ei_c[1:0]*32 +: 32];
    fred_op_c    = (cur_f6 == 6'b000101) ? 5'd10 : (cur_f6 == 6'b000111) ? 5'd11 : 5'd0;
    fp_red_req_c = (st_q == VS_RED_LOOP) && is_vfred && !red_wait_q && !flush_i &&
                   (elem_q < elem_max_q) && elem_is_active(elem_q, cur_vm, vrf_v0_c);
    fp_vec_req_c = (st_q == VS_FP_PIPE) && !pipe_issue_done_q && !flush_i;
  end

  vela_vpu_fp128 u_fp128 (
    .clk_i        (clk_i),
    .rst_ni       (rst_ni),
    .flush_i      (flush_i),
    .req_valid_i  (fp_vec_req_c || fp_red_req_c),
    .req_seg_i    (seg_q),
    .red_en_i     (fp_red_req_c),
    .red_op_i     (fred_op_c),
    .red_a_i      (acc_q[31:0]),
    .red_b_i      (fred_b_c),
    .funct6_i     (cur_f6),
    .funct3_i     (cur_f3),
    .vs1_field_i  (cur_vs1),
    .vm_i         (cur_vm),
    .frm_i        (frm_i),
    .vs1_i        (vrf_r1_c),
    .vs2_i        (vrf_r2_c),
    .vd_old_i     (vrf_rd_c),
    .scalar_f32_i (scalar_f32_c),
    .v0_mask_i    (seg_v0_mask_c[3:0]),
    .vl_elem_i    (seg_vl_elem_c[3:0]),
    .rsp_valid_o  (fp_rsp_valid_c),
    .rsp_seg_o    (fp_rsp_seg_c),
    .rsp_red_o    (fp_rsp_red_c),
    .res_o        (fp_res_c),
    .wstrb_o      (fp_wstrb_c),
    .cmp_bits_o   (fp_cmp_bits_c),
    .cmp_en_o     (fp_cmp_en_c),
    .is_cmp_o     (fp_is_cmp_c),
    .fflags_o     (fp_fflags_c)
  );

  // Combinational mask destination merge for FP32 compare & Int compare/mask-logic
  logic [127:0] fp_cmp_mnew_c, alu_cmp_mnew_c;
  always_comb begin
    fp_cmp_mnew_c = vrf_rd_c;
    for (int b = 0; b < 4; b++) begin
      if (fp_cmp_en_c[b]) fp_cmp_mnew_c[{2'b00, fp_rsp_seg_c[2:0], b[1:0]}] = fp_cmp_bits_c[b];
    end
    alu_cmp_mnew_c = vrf_rd_c;
    for (int b = 0; b < 16; b++) begin
      logic [6:0] bit_pos;
      bit_pos = is_mask_log_op ? {cur_seg[2:0], b[3:0]} : (seg_elem_base_c + {3'd0, b[3:0]});
      if (alu_men_c[b]) alu_cmp_mnew_c[bit_pos] = alu_mbits_c[b];
    end
  end

  wire unused_fp_red = fp_rsp_red_c;

  // ==========================================================================
  // 10. Scalar FPU64 Reuse Formatter (SEW=64 FP64 & vfdiv/vfsqrt)
  // ==========================================================================
  logic [5:0]  f64_op_c;
  logic        f64_is_sp_c, f64_is_cmp_c, f64_is_fmerge_c;
  logic [63:0] f64_s1_c, f64_s2_c, f64_s3_c;

  always_comb begin
    logic [63:0] e_vs2, e_op1, e_vd;
    f64_is_sp_c = (sew_q == 2'd2);
    if (f64_is_sp_c) begin
      e_vs2 = {32'hFFFF_FFFF, vrf_r2_c[elem_ei_c[1:0]*32 +: 32]};
      e_op1 = (cur_f3 == 3'b101) ? {32'hFFFF_FFFF, scalar_f32_c}
                                 : {32'hFFFF_FFFF, vrf_r1_c[elem_ei_c[1:0]*32 +: 32]};
      e_vd  = {32'hFFFF_FFFF, vrf_rd_c[elem_ei_c[1:0]*32 +: 32]};
    end else begin
      e_vs2 = vrf_r2_c[elem_ei_c[0]*64 +: 64];
      e_op1 = (cur_f3 == 3'b101) ? rs1_q : vrf_r1_c[elem_ei_c[0]*64 +: 64];
      e_vd  = vrf_rd_c[elem_ei_c[0]*64 +: 64];
    end

    f64_op_c        = FPU_ADD;
    f64_s1_c        = e_vs2;
    f64_s2_c        = e_op1;
    f64_s3_c        = 64'd0;
    f64_is_cmp_c    = 1'b0;
    f64_is_fmerge_c = 1'b0;

    if (is_vfred) begin
      f64_s1_c = acc_q;
      f64_s2_c = e_vs2;
      f64_op_c = (cur_f6 == 6'b000101) ? FPU_MIN : (cur_f6 == 6'b000111) ? FPU_MAX : FPU_ADD;
    end else begin
      unique case (cur_f6)
        6'b000000: f64_op_c = FPU_ADD;
        6'b000010: f64_op_c = FPU_SUB;
        6'b100111: begin f64_op_c = FPU_SUB; f64_s1_c = e_op1; f64_s2_c = e_vs2; end
        6'b100100: f64_op_c = FPU_MUL;
        6'b100000: f64_op_c = FPU_DIV;
        6'b100001: begin f64_op_c = FPU_DIV; f64_s1_c = e_op1; f64_s2_c = e_vs2; end
        6'b101100: begin f64_op_c = FPU_FMADD;  f64_s1_c = e_op1; f64_s2_c = e_vs2; f64_s3_c = e_vd; end
        6'b101101: begin f64_op_c = FPU_FNMADD; f64_s1_c = e_op1; f64_s2_c = e_vs2; f64_s3_c = e_vd; end
        6'b101110: begin f64_op_c = FPU_FMSUB;  f64_s1_c = e_op1; f64_s2_c = e_vs2; f64_s3_c = e_vd; end
        6'b101111: begin f64_op_c = FPU_FNMSUB; f64_s1_c = e_op1; f64_s2_c = e_vs2; f64_s3_c = e_vd; end
        6'b101000: begin f64_op_c = FPU_FMADD;  f64_s1_c = e_op1; f64_s2_c = e_vd;  f64_s3_c = e_vs2; end
        6'b101001: begin f64_op_c = FPU_FNMADD; f64_s1_c = e_op1; f64_s2_c = e_vd;  f64_s3_c = e_vs2; end
        6'b101010: begin f64_op_c = FPU_FMSUB;  f64_s1_c = e_op1; f64_s2_c = e_vd;  f64_s3_c = e_vs2; end
        6'b101011: begin f64_op_c = FPU_FNMSUB; f64_s1_c = e_op1; f64_s2_c = e_vd;  f64_s3_c = e_vs2; end
        6'b001000: f64_op_c = FPU_SGNJ;
        6'b001001: f64_op_c = FPU_SGNJN;
        6'b001010: f64_op_c = FPU_SGNJX;
        6'b000100: f64_op_c = FPU_MIN;
        6'b000110: f64_op_c = FPU_MAX;
        6'b011000: begin f64_op_c = FPU_FEQ; f64_is_cmp_c = 1'b1; end
        6'b011001: begin f64_op_c = FPU_FLE; f64_is_cmp_c = 1'b1; end
        6'b011011: begin f64_op_c = FPU_FLT; f64_is_cmp_c = 1'b1; end
        6'b011100: begin f64_op_c = FPU_FEQ; f64_is_cmp_c = 1'b1; end
        6'b011101: begin f64_op_c = FPU_FLT; f64_is_cmp_c = 1'b1; f64_s1_c = e_op1; f64_s2_c = e_vs2; end
        6'b011111: begin f64_op_c = FPU_FLE; f64_is_cmp_c = 1'b1; f64_s1_c = e_op1; f64_s2_c = e_vs2; end
        6'b010111: f64_is_fmerge_c = 1'b1;
        6'b010011: f64_op_c = (cur_vs1 == 5'b00000) ? FPU_SQRT : FPU_CLASS;
        6'b010010: begin
          unique case (cur_vs1)
            5'b00000, 5'b00110: f64_op_c = FPU_CVT_F2LU;
            5'b00001, 5'b00111: f64_op_c = FPU_CVT_F2L;
            5'b00010:           f64_op_c = FPU_CVT_LU2F;
            default:            f64_op_c = FPU_CVT_L2F;
          endcase
        end
        default: f64_op_c = FPU_ADD;
      endcase
    end
  end

  assign vfpu64_req_valid_o = (st_q == VS_FPU64_REQ) && (elem_q < elem_max_q) &&
                              !f64_is_fmerge_c && elem_is_active(elem_q, cur_vm, vrf_v0_c);
  assign vfpu64_op_o        = f64_op_c;
  assign vfpu64_is_sp_o     = f64_is_sp_c;
  assign vfpu64_rm_o        = ((cur_f6 == 6'b010010) && ((cur_vs1 == 5'b00110) || (cur_vs1 == 5'b00111))) ? 3'd1 : frm_i;
  assign vfpu64_s1_o        = f64_s1_c;
  assign vfpu64_s2_o        = f64_s2_c;
  assign vfpu64_s3_o        = f64_s3_c;

  // ==========================================================================
  // 11. Vector LSU Address / Size / Store-Data Formation
  // ==========================================================================
  logic [63:0] vmem_cur_va_c, vmem_cur_wdata_c, vmem_nbuf_c;
  logic [1:0]  vmem_cur_size_c;
  logic        vmem_cur_cross8_c;
  logic [3:0]  vmem_ebytes_c;

  always_comb begin
    logic [63:0] base_ea, idx_off, st_val;
    logic [3:0]  n_per_reg_shift;

    vmem_nbuf_c = sub_buf_q;
    vmem_nbuf_c[sub_b0_q*8 +: 8] = vmem_rsp_rdata_i[7:0];

    unique case (mem_eew_q)
      2'd0: begin vmem_ebytes_c = 4'd1; n_per_reg_shift = 4'd0; end
      2'd1: begin vmem_ebytes_c = 4'd2; n_per_reg_shift = 4'd1; end
      2'd2: begin vmem_ebytes_c = 4'd4; n_per_reg_shift = 4'd2; end
      2'd3: begin vmem_ebytes_c = 4'd8; n_per_reg_shift = 4'd3; end
    endcase

    if (mem_fast8_q) begin
      base_ea = rs1_q + {53'd0, elem_q, 3'b000};
    end else if (mem_mop_q == 2'b00) begin
      logic [11:0] el_off;
      el_off  = ({4'd0, elem_q} * {9'd0, (mem_nf_q + 3'd1)}) + {9'd0, fld_q};
      base_ea = rs1_q + ({52'd0, el_off} << n_per_reg_shift);
    end else if (mem_mop_q == 2'b10) begin
      base_ea = rs1_q + ({56'd0, elem_q} * rs2_q) + ({61'd0, fld_q} << n_per_reg_shift);
    end else begin
      idx_off = vrf_read_elem_u(vrf_r2_c, vmem_iei_c, vmem_ieew_c);
      base_ea = rs1_q + idx_off + ({61'd0, fld_q} << n_per_reg_shift);
    end

    if (mem_fast8_q) begin
      st_val            = elem_q[0] ? vrf_rd_c[127:64] : vrf_rd_c[63:0];
      vmem_cur_va_c     = base_ea;
      vmem_cur_size_c   = 2'd3;
      vmem_cur_wdata_c  = st_val;
      vmem_cur_cross8_c = 1'b0;
    end else begin
      st_val            = vrf_read_elem_u(vrf_rd_c, vmem_eidx_c, mem_eew_q);
      vmem_cur_cross8_c = ({1'b0, base_ea[2:0]} + vmem_ebytes_c) > 4'd8;
      if (!vmem_cur_cross8_c) begin
        vmem_cur_va_c    = base_ea;
        vmem_cur_size_c  = mem_eew_q;
        vmem_cur_wdata_c = st_val;
      end else begin
        vmem_cur_va_c    = base_ea + {61'd0, sub_b0_q};
        vmem_cur_size_c  = 2'd0;
        vmem_cur_wdata_c = {56'd0, st_val[sub_b0_q*8 +: 8]};
      end
    end
  end

  assign vmem_req_valid_o = (st_q == VS_MEM_REQ) && (elem_q < elem_max_q) &&
                            (mem_fast8_q || elem_is_active(elem_q, mem_vm_q, vrf_v0_c));
  assign vmem_req_we_o    = mem_is_st_q;
  assign vmem_req_vaddr_o = vmem_cur_va_c;
  assign vmem_req_size_o  = vmem_cur_size_c;
  assign vmem_req_wdata_o = vmem_cur_wdata_c;

  // ==========================================================================
  // 12. Unified Single-Port Write Control for vrf_q (1W) & vtmp_q (1W)
  // ==========================================================================
  logic         vrf_we_c;
  logic [4:0]   vrf_waddr_c;
  logic [127:0] vrf_wdata_c;
  logic [15:0]  vrf_wstrb_c;

  logic         vtmp_we_c;
  logic [2:0]   vtmp_waddr_c;
  logic [127:0] vtmp_wdata_c;
  logic [15:0]  vtmp_wstrb_c;

  // Divider combinational trial step (used in VS_DIV_LOOP both for vrf_we_c & next reg)
  logic [64:0]  div_trial_c;
  logic [63:0]  div_nrem_c, div_nquo_c, div_fin_c;
  logic [63:0]  div_a_u_c, div_a_s_c, div_b_u_c, div_b_s_c, div_min_neg_c;
  logic [6:0]   div_nbits_c;
  always_comb begin
    unique case (sew_q)
      2'd0: begin div_nbits_c = 7'd8;  div_min_neg_c = 64'h80; end
      2'd1: begin div_nbits_c = 7'd16; div_min_neg_c = 64'h8000; end
      2'd2: begin div_nbits_c = 7'd32; div_min_neg_c = 64'h8000_0000; end
      2'd3: begin div_nbits_c = 7'd64; div_min_neg_c = 64'h8000_0000_0000_0000; end
    endcase
    div_a_u_c = vrf_read_elem_u(vrf_r2_c, elem_ei_c, sew_q);
    div_a_s_c = vrf_read_elem_s(vrf_r2_c, elem_ei_c, sew_q);
    if (cur_f3 == 3'b110) begin
      unique case (sew_q)
        2'd0: begin div_b_u_c = {56'd0, rs1_q[7:0]};  div_b_s_c = {{56{rs1_q[7]}},  rs1_q[7:0]};  end
        2'd1: begin div_b_u_c = {48'd0, rs1_q[15:0]}; div_b_s_c = {{48{rs1_q[15]}}, rs1_q[15:0]}; end
        2'd2: begin div_b_u_c = {32'd0, rs1_q[31:0]}; div_b_s_c = {{32{rs1_q[31]}}, rs1_q[31:0]}; end
        2'd3: begin div_b_u_c = rs1_q;                div_b_s_c = rs1_q;                          end
      endcase
    end else begin
      div_b_u_c = vrf_read_elem_u(vrf_r1_c, elem_ei_c, sew_q);
      div_b_s_c = vrf_read_elem_s(vrf_r1_c, elem_ei_c, sew_q);
    end

    div_trial_c = {div_rem_q, div_quo_q[63]} - {1'b0, div_den_q};
    if (!div_trial_c[64]) begin
      div_nrem_c = div_trial_c[63:0];
      div_nquo_c = {div_quo_q[62:0], 1'b1};
    end else begin
      div_nrem_c = {div_rem_q[62:0], div_quo_q[63]};
      div_nquo_c = {div_quo_q[62:0], 1'b0};
    end
    div_fin_c = div_is_rem_q ? (div_neg_r_q ? (~div_nrem_c + 64'd1) : div_nrem_c)
                             : (div_neg_q_q ? (~div_nquo_c + 64'd1) : div_nquo_c);
  end

  // Helper: does this IDLE op need multi-seg widen/narrow staging?
  logic idle_widen_needs_stage_c;
  assign idle_widen_needs_stage_c = (is_widen_int || is_narrow_int) && !cur_lmul[2];

  always_comb begin
    vrf_we_c     = 1'b0;
    vrf_waddr_c  = vrf_rd_addr_c;
    vrf_wdata_c  = vrf_rd_c;
    vrf_wstrb_c  = 16'hFFFF;
    vtmp_we_c    = 1'b0;
    vtmp_waddr_c = vtmp_raddr_c;
    vtmp_wdata_c = vtmp_r_c;
    vtmp_wstrb_c = 16'hFFFF;

    if (!flush_i) begin
      unique case (st_q)
        VS_IDLE: begin
          if (req_valid_i && !is_vset) begin
            if (is_vmvr_copy) begin
              vrf_we_c    = 1'b1;
              vrf_waddr_c = cur_vd;
              vrf_wdata_c = vrf_r2_c;
            end else if (!is_vld && !is_vst && !eff_vtype_c[63]) begin
              if (is_vmv_sx || is_vfmv_sf) begin
                if ((eff_vl_c[7:0] != 8'd0) && (eff_vstart_c[7:0] == 8'd0)) begin
                  logic [63:0] wv;
                  wv          = (is_vfmv_sf && (eff_vtype_c[4:3] == 2'd2)) ? {32'd0, scalar_f32_c} : rs1_data_i;
                  vrf_we_c    = 1'b1;
                  vrf_waddr_c = cur_vd;
                  vrf_wdata_c = vrf_write_elem(vrf_rd_c, 4'd0, eff_vtype_c[4:3], wv);
                end
              end else if (!is_vmv_xs && !is_vcpop && !is_vfirst && !is_vfmv_fs &&
                           (eff_vl_c[7:0] != 8'd0) && (eff_vstart_c[7:0] < eff_vl_c[7:0]) &&
                           !is_vred_int && !is_vfred && !use_perm_fsm && !is_vdiv_int &&
                           !is_op_f && !is_vec_mul_op && !idle_widen_needs_stage_c) begin
                vrf_we_c    = 1'b1;
                vrf_waddr_c = alu_is_mdst_c ? cur_vd : alu_vd_reg;
                vrf_wdata_c = alu_is_mdst_c ? alu_cmp_mnew_c : alu_res_c;
                vrf_wstrb_c = alu_is_mdst_c ? 16'hFFFF : alu_wstrb_c;
              end
            end
          end
        end

        VS_STAGE_INIT: begin
          vtmp_we_c    = 1'b1;
          vtmp_waddr_c = seg_q[2:0];
          vtmp_wdata_c = vrf_rd_c;
        end

        VS_ALU_LOOP: begin
          if (is_vmvr_copy) begin
            vrf_we_c    = 1'b1;
            vrf_waddr_c = cur_vd + {1'b0, seg_q};
            vrf_wdata_c = vrf_r2_c;
          end else if (alu_is_mdst_c) begin
            vrf_we_c    = 1'b1;
            vrf_waddr_c = cur_vd;
            vrf_wdata_c = alu_cmp_mnew_c;
          end else if (is_widen_int || is_narrow_int) begin
            vtmp_we_c    = 1'b1;
            vtmp_waddr_c = is_narrow_int ? seg_q[3:1] : seg_q[2:0];
            vtmp_wdata_c = alu_res_c;
            vtmp_wstrb_c = alu_wstrb_c;
          end else begin
            vrf_we_c    = 1'b1;
            vrf_waddr_c = alu_vd_reg;
            vrf_wdata_c = alu_res_c;
            vrf_wstrb_c = alu_wstrb_c;
          end
        end

        VS_FP_PIPE: begin
          if (fp_rsp_valid_c) begin
            vrf_we_c    = 1'b1;
            vrf_waddr_c = fp_is_cmp_c ? cur_vd : (cur_vd + {1'b0, fp_rsp_seg_c});
            vrf_wdata_c = fp_is_cmp_c ? fp_cmp_mnew_c : fp_res_c;
            vrf_wstrb_c = fp_is_cmp_c ? 16'hFFFF : fp_wstrb_c;
          end
        end

        VS_MUL_PIPE: begin
          if (mul_rsp_valid_c) begin
            if (mul_to_vtmp_q) begin
              vtmp_we_c    = 1'b1;
              vtmp_waddr_c = mul_rsp_seg_c[2:0];
              vtmp_wdata_c = mul_res_c;
              vtmp_wstrb_c = mul_wstrb_c;
            end else begin
              vrf_we_c    = 1'b1;
              vrf_waddr_c = is_mul_sew64_c ? (cur_vd + {2'b0, mul_rsp_seg_c[3:1]}) : (cur_vd + {1'b0, mul_rsp_seg_c});
              vrf_wdata_c = mul_res_c;
              vrf_wstrb_c = mul_wstrb_c;
            end
          end
        end

        VS_PERM_LOOP: begin
          if (elem_q < elem_max_q) begin
            logic act;
            act = elem_is_active(elem_q, cur_vm, vrf_v0_c);
            if (is_vmunary_mask && act) begin
              logic mbit, outb;
              mbit = vrf_r2_c[elem_q[6:0]];
              if (cur_vs1 == 5'b00001)      outb = !first_red_q && !mbit;
              else if (cur_vs1 == 5'b00010) outb = !first_red_q &&  mbit;
              else                          outb = !first_red_q;
              vtmp_we_c             = 1'b1;
              vtmp_waddr_c          = 3'd0;
              vtmp_wdata_c          = vtmp_r_c;
              vtmp_wdata_c[elem_q[6:0]] = outb;
            end else if (is_viota && act) begin
              vtmp_we_c    = 1'b1;
              vtmp_waddr_c = elem_ro_c[2:0];
              vtmp_wdata_c = vrf_write_elem(vtmp_r_c, elem_ei_c, sew_q, {56'd0, dst_idx_q});
            end else if (is_vcompress && vrf_r1_c[elem_q[6:0]]) begin
              logic [63:0] sval;
              sval         = vrf_read_elem_u(vrf_r2_c, elem_ei_c, sew_q);
              vtmp_we_c    = 1'b1;
              vtmp_waddr_c = perm_c_ro_c[2:0];
              vtmp_wdata_c = vrf_write_elem(vtmp_r_c, perm_c_ei_c, sew_q, sval);
            end else if ((is_vslide || is_vslide1 || is_vfslide1 || is_vrgather_any) && act) begin
              logic [63:0] sval;
              if (perm_src_valid_c) begin
                sval         = vrf_read_elem_u(vrf_r2_c, perm_s_ei_c, sew_q);
                vtmp_we_c    = 1'b1;
                vtmp_waddr_c = elem_ro_c[2:0];
                vtmp_wdata_c = vrf_write_elem(vtmp_r_c, elem_ei_c, sew_q, sval);
              end else if (perm_use_scalar_c) begin
                vtmp_we_c    = 1'b1;
                vtmp_waddr_c = elem_ro_c[2:0];
                vtmp_wdata_c = vrf_write_elem(vtmp_r_c, elem_ei_c, sew_q, perm_scalar_val_c);
              end else if (!is_vslide || (cur_f6 != 6'b001110)) begin
                // vslidedown / vrgather out-of-range -> 0 (vslideup idx<off stays undisturbed!)
                vtmp_we_c    = 1'b1;
                vtmp_waddr_c = elem_ro_c[2:0];
                vtmp_wdata_c = vrf_write_elem(vtmp_r_c, elem_ei_c, sew_q, 64'd0);
              end
            end
          end
        end

        VS_RED_LOOP: begin
          if (elem_q >= elem_max_q) begin
            vrf_we_c    = 1'b1;
            vrf_waddr_c = cur_vd;
            vrf_wdata_c = vrf_write_elem(vrf_rd_c, 4'd0, is_vwred_int ? (sew_q + 2'd1) : sew_q, acc_q);
          end
        end

        VS_FPU64_REQ: begin
          if (elem_q >= elem_max_q) begin
            if (is_vfred) begin
              vrf_we_c    = 1'b1;
              vrf_waddr_c = cur_vd;
              vrf_wdata_c = vrf_write_elem(vrf_rd_c, 4'd0, sew_q, acc_q);
            end
          end else if (f64_is_fmerge_c) begin
            logic [63:0] mv_v;
            mv_v        = (!cur_vm && !vrf_v0_c[elem_q[6:0]]) ? f64_s1_c : f64_s2_c;
            vrf_we_c    = 1'b1;
            vrf_waddr_c = cur_vd + {1'b0, elem_ro_c};
            vrf_wdata_c = vrf_write_elem(vrf_rd_c, elem_ei_c, 2'd3, mv_v);
          end
        end

        VS_FPU64_WAIT: begin
          if (vfpu64_rsp_valid_i && !is_vfred) begin
            vrf_we_c = 1'b1;
            if (f64_is_cmp_c) begin
              vrf_waddr_c               = cur_vd;
              vrf_wdata_c               = vrf_rd_c;
              vrf_wdata_c[elem_q[6:0]]  = (cur_f6 == 6'b011100) ? !vfpu64_rsp_data_i[0] : vfpu64_rsp_data_i[0];
            end else begin
              vrf_waddr_c = cur_vd + {1'b0, elem_ro_c};
              vrf_wdata_c = vrf_write_elem(vrf_rd_c, elem_ei_c, f64_is_sp_c ? 2'd2 : 2'd3, vfpu64_rsp_data_i);
            end
          end
        end

        VS_DIV_LOOP: begin
          if ((elem_q < elem_max_q) && elem_is_active(elem_q, cur_vm, vrf_v0_c)) begin
            if (div_cnt_q == 7'd0) begin
              if (div_b_u_c == 64'd0) begin
                vrf_we_c    = 1'b1;
                vrf_waddr_c = cur_vd + {1'b0, elem_ro_c};
                vrf_wdata_c = vrf_write_elem(vrf_rd_c, elem_ei_c, sew_q, div_is_rem_q ? div_a_u_c : 64'hFFFF_FFFF_FFFF_FFFF);
              end else if (div_is_sgn_q && (div_a_u_c == div_min_neg_c) && (div_b_s_c == 64'hFFFF_FFFF_FFFF_FFFF)) begin
                vrf_we_c    = 1'b1;
                vrf_waddr_c = cur_vd + {1'b0, elem_ro_c};
                vrf_wdata_c = vrf_write_elem(vrf_rd_c, elem_ei_c, sew_q, div_is_rem_q ? 64'd0 : div_min_neg_c);
              end
            end else if (div_cnt_q == 7'd1) begin
              vrf_we_c    = 1'b1;
              vrf_waddr_c = cur_vd + {1'b0, elem_ro_c};
              vrf_wdata_c = vrf_write_elem(vrf_rd_c, elem_ei_c, sew_q, div_fin_c);
            end
          end
        end

        VS_MEM_WAIT: begin
          if (vmem_rsp_valid_i && !vmem_rsp_exc_valid_i && !mem_is_st_q) begin
            if (mem_fast8_q) begin
              vrf_we_c    = 1'b1;
              vrf_waddr_c = cur_vd + {2'd0, elem_q[3:1]};
              vrf_wdata_c = elem_q[0] ? {vmem_rsp_rdata_i, vrf_rd_c[63:0]} : {vrf_rd_c[127:64], vmem_rsp_rdata_i};
            end else if (vmem_cur_cross8_c) begin
              if ({1'b0, sub_b0_q} + 4'd1 >= vmem_ebytes_c) begin
                vrf_we_c    = 1'b1;
                vrf_waddr_c = vmem_vreg_num_c;
                vrf_wdata_c = vrf_write_elem(vrf_rd_c, vmem_eidx_c, mem_eew_q, vmem_nbuf_c);
              end
            end else begin
              vrf_we_c    = 1'b1;
              vrf_waddr_c = vmem_vreg_num_c;
              vrf_wdata_c = vrf_write_elem(vrf_rd_c, vmem_eidx_c, mem_eew_q, vmem_rsp_rdata_i);
            end
          end
        end

        VS_DONE: begin
          vrf_we_c    = 1'b1;
          vrf_waddr_c = cur_vd + {1'b0, seg_q};
          vrf_wdata_c = vtmp_r_c;
        end

        default: ;
      endcase
    end
  end

  // Single-write-port byte-masked unreset register files (zero RMW read-port conflict!)
  always_ff @(posedge clk_i) begin
    if (vrf_we_c) begin
      for (int b = 0; b < 16; b++) begin
        if (vrf_wstrb_c[b]) vrf_q[vrf_waddr_c][b*8 +: 8] <= vrf_wdata_c[b*8 +: 8];
      end
    end
    if (vtmp_we_c) begin
      for (int b = 0; b < 16; b++) begin
        if (vtmp_wstrb_c[b]) vtmp_q[vtmp_waddr_c][b*8 +: 8] <= vtmp_wdata_c[b*8 +: 8];
      end
    end
  end

  // ==========================================================================
  // 13. Main Sequential Control FSM & Registered CDB Writeback / CSR Pulses
  // ==========================================================================
  assign wb_o           = wb_q;
  assign busy_o         = (st_q != VS_IDLE);
  assign vtype_we_o     = vtype_we_q;
  assign vtype_wdata_o  = vtype_wd_q;
  assign vl_we_o        = vl_we_q;
  assign vl_wdata_o     = vl_wd_q;
  assign vstart_we_o    = vstart_we_q;
  assign vstart_wdata_o = vstart_wd_q;
  assign vxsat_we_o     = vxsat_we_q;
  assign vxsat_wdata_o  = vxsat_wd_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_q            <= VS_IDLE;
      inst_q          <= 32'd0;
      rob_q           <= {VELA_ROB_W{1'b0}};
      rs1_q           <= 64'd0;
      rs2_q           <= 64'd0;
      sew_q           <= 2'd0;
      lmul_q          <= 3'd0;
      vl_q            <= 8'd0;
      vstart_q        <= 8'd0;
      seg_q           <= 4'd0;
      seg_max_q       <= 4'd0;
      stage_dst_cnt_q <= 4'd0;
      stage_to_alu_q  <= 1'b0;
      pipe_issue_done_q <= 1'b0;
      pipe_rsp_cnt_q  <= 4'd0;
      mul_to_vtmp_q   <= 1'b0;
      red_wait_q      <= 1'b0;
      elem_q          <= 8'd0;
      elem_max_q      <= 8'd0;
      dst_idx_q       <= 8'd0;
      fld_q           <= 3'd0;
      acc_q           <= 64'd0;
      fflags_q        <= 5'd0;
      vxsat_q         <= 1'b0;
      vec_dirty_q     <= 1'b0;
      first_red_q     <= 1'b0;
      sub_b0_q        <= 3'd0;
      sub_buf_q       <= 64'd0;
      mem_eew_q       <= 2'd0;
      mem_is_st_q     <= 1'b0;
      mem_is_ff_q     <= 1'b0;
      mem_fast8_q     <= 1'b0;
      mem_mop_q       <= 2'd0;
      mem_nf_q        <= 3'd0;
      mem_vm_q        <= 1'b1;
      div_cnt_q       <= 7'd0;
      div_rem_q       <= 64'd0;
      div_quo_q       <= 64'd0;
      div_den_q       <= 64'd0;
      div_neg_q_q     <= 1'b0;
      div_neg_r_q     <= 1'b0;
      div_is_rem_q    <= 1'b0;
      div_is_sgn_q    <= 1'b0;
      wb_q            <= '0;
      vtype_we_q      <= 1'b0;
      vtype_wd_q      <= 64'd0;
      vl_we_q         <= 1'b0;
      vl_wd_q         <= 64'd0;
      vstart_we_q     <= 1'b0;
      vstart_wd_q     <= 64'd0;
      vxsat_we_q      <= 1'b0;
      vxsat_wd_q      <= 1'b0;
    end else if (flush_i) begin
      st_q              <= VS_IDLE;
      pipe_issue_done_q <= 1'b0;
      pipe_rsp_cnt_q    <= 4'd0;
      mul_to_vtmp_q     <= 1'b0;
      red_wait_q        <= 1'b0;
      wb_q              <= '0;
      vtype_we_q  <= 1'b0;
      vl_we_q     <= 1'b0;
      vstart_we_q <= 1'b0;
      vxsat_we_q  <= 1'b0;
    end else begin
      wb_q        <= '0;
      vtype_we_q  <= 1'b0;
      vl_we_q     <= 1'b0;
      vstart_we_q <= 1'b0;
      vxsat_we_q  <= 1'b0;

      case (st_q)
        VS_IDLE: begin
          if (req_valid_i) begin
            inst_q      <= req_uop_i.raw_inst;
            rob_q       <= req_uop_i.rob_idx;
            rs1_q       <= rs1_data_i;
            rs2_q       <= rs2_data_i;
            sew_q       <= eff_vtype_c[4:3];
            lmul_q      <= eff_vtype_c[2:0];
            vl_q        <= eff_vl_c[7:0];
            vstart_q    <= eff_vstart_c[7:0];
            fflags_q    <= 5'd0;
            vxsat_q     <= 1'b0;
            vec_dirty_q <= 1'b1;

            // --- Case 1: vsetvli / vsetivli / vsetvl (1-CYCLE!) ---
            if (is_vset) begin
              vtype_we_q     <= 1'b1; vtype_wd_q  <= vset_new_vtype;
              vl_we_q        <= 1'b1; vl_wd_q     <= vset_new_vl;
              vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
              wb_q.valid     <= 1'b1;
              wb_q.rob_idx   <= req_uop_i.rob_idx;
              wb_q.rd_en     <= req_uop_i.rd_en;
              wb_q.rd_dom    <= req_uop_i.rd_dom;
              wb_q.arch_rd   <= req_uop_i.arch_rd;
              wb_q.pd        <= req_uop_i.pd;
              wb_q.data      <= vset_new_vl;
              wb_q.vec_dirty <= 1'b1;

            // --- Case 2: Whole-Register Copy vmv{1,2,4,8}r.v ---
            end else if (is_vmvr_copy) begin
              if (cur_vs1[2:0] == 3'd0) begin
                vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
                wb_q.valid     <= 1'b1; wb_q.rob_idx <= req_uop_i.rob_idx;
                wb_q.vec_dirty <= 1'b1;
              end else begin
                seg_q     <= 4'd1;
                seg_max_q <= {1'b0, cur_vs1[2:0]};
                st_q      <= VS_ALU_LOOP;
              end

            // --- Case 3: Vector Load / Store ---
            end else if (is_vld || is_vst) begin
              logic [1:0] mop, eew_d, eew_i;
              logic [2:0] nf;
              logic [4:0] umop;
              logic       is_whole, is_mask, is_ff, can_fast8;
              logic [7:0] evl;
              logic [9:0] tot_bytes;
              mop       = cur_inst[27:26];
              nf        = cur_inst[31:29];
              umop      = cur_inst[24:20];
              eew_i     = width_to_eew(cur_f3);
              is_whole  = (mop == 2'b00) && (umop == 5'b01000);
              is_mask   = (mop == 2'b00) && (umop == 5'b01011);
              is_ff     = is_vld && (mop == 2'b00) && (umop == 5'b10000);
              eew_d     = ((mop == 2'b01) || (mop == 2'b11)) ? eff_vtype_c[4:3] : (is_mask ? 2'd0 : eew_i);
              evl       = is_whole ? (({5'd0, nf} + 8'd1) * {3'd0, elems_per_reg(eew_d)}) :
                          is_mask  ? ((eff_vl_c[7:0] + 8'd7) >> 3) : eff_vl_c[7:0];
              tot_bytes = ({2'd0, evl} << eew_d);
              can_fast8 = (mop == 2'b00) && ((nf == 3'd0) || is_whole) && !is_ff && !is_mask &&
                          (cur_vm || is_whole) && (eff_vstart_c[7:0] == 8'd0) &&
                          (rs1_data_i[2:0] == 3'b000) && (tot_bytes >= 10'd8) && (tot_bytes[2:0] == 3'b000);

              if (!is_whole && eff_vtype_c[63]) begin
                wb_q.valid     <= 1'b1; wb_q.rob_idx <= req_uop_i.rob_idx;
                wb_q.exc_valid <= 1'b1; wb_q.exc_code <= EXC_ILLEGAL_INSN;
                wb_q.exc_tval  <= {32'd0, req_uop_i.raw_inst};
              end else if ((evl == 8'd0) || (!is_whole && !is_mask && (eff_vstart_c[7:0] >= evl))) begin
                vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
                wb_q.valid     <= 1'b1; wb_q.rob_idx <= req_uop_i.rob_idx;
                wb_q.vec_dirty <= is_vld || (eff_vstart_c != 64'd0);
              end else begin
                mem_fast8_q <= can_fast8;
                elem_max_q  <= can_fast8 ? {1'b0, tot_bytes[9:3]} : evl;
                mem_is_st_q <= is_vst;
                mem_is_ff_q <= is_ff;
                mem_eew_q   <= eew_d;
                mem_mop_q   <= mop;
                mem_nf_q    <= is_whole ? 3'd0 : nf;
                mem_vm_q    <= cur_vm || is_whole || is_mask;
                elem_q      <= (is_whole || is_mask) ? 8'd0 : eff_vstart_c[7:0];
                fld_q       <= 3'd0;
                sub_b0_q    <= 3'd0;
                sub_buf_q   <= 64'd0;
                vec_dirty_q <= is_vld || (eff_vstart_c != 64'd0);
                st_q        <= sq_empty_i ? VS_MEM_REQ : VS_MEM_WAIT_SQ;
              end

            // --- Case 4: vill=1 check ---
            end else if (eff_vtype_c[63]) begin
              wb_q.valid     <= 1'b1; wb_q.rob_idx <= req_uop_i.rob_idx;
              wb_q.exc_valid <= 1'b1; wb_q.exc_code <= EXC_ILLEGAL_INSN;
              wb_q.exc_tval  <= {32'd0, req_uop_i.raw_inst};

            // --- Case 5: 1-Cycle Scalar <-> Vector Moves & Mask Queries ---
            end else if (is_vmv_xs || is_vcpop || is_vfirst || is_vfmv_fs) begin
              vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
              wb_q.valid     <= 1'b1;
              wb_q.rob_idx   <= req_uop_i.rob_idx;
              wb_q.rd_en     <= req_uop_i.rd_en;
              wb_q.rd_dom    <= req_uop_i.rd_dom;
              wb_q.arch_rd   <= req_uop_i.arch_rd;
              wb_q.pd        <= req_uop_i.pd;
              wb_q.data      <= is_vmv_xs  ? vmv_xs_res_c  :
                                is_vcpop   ? vcpop_res_c   :
                                is_vfirst  ? vfirst_res_c  : vfmv_fs_res_c;
              wb_q.vec_dirty <= (eff_vstart_c != 64'd0);

            end else if (is_vmv_sx || is_vfmv_sf) begin
              vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
              wb_q.valid     <= 1'b1; wb_q.rob_idx <= req_uop_i.rob_idx;
              wb_q.vec_dirty <= 1'b1;

            // --- Case 6: vl == 0 NOP fast exit ---
            end else if ((eff_vl_c[7:0] == 8'd0) || (eff_vstart_c[7:0] >= eff_vl_c[7:0])) begin
              vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
              wb_q.valid     <= 1'b1; wb_q.rob_idx <= req_uop_i.rob_idx;
              wb_q.vec_dirty <= 1'b1;

            // --- Case 7: Integer & FP Reductions ---
            end else if (is_vred_int || is_vfred) begin
              acc_q      <= vrf_read_elem_u(vrf_r1_c, 4'd0, is_vwred_int ? (eff_vtype_c[4:3] + 2'd1) : eff_vtype_c[4:3]);
              elem_q     <= 8'd0;
              elem_max_q <= eff_vl_c[7:0];
              red_wait_q <= 1'b0;
              st_q       <= (is_vfred && (eff_vtype_c[4:3] == 2'd3)) ? VS_FPU64_REQ : VS_RED_LOOP;

            // --- Case 8: Cross-Lane Permute / Slide / Compress / Mask-Prefix ---
            end else if (use_perm_fsm) begin
              logic [3:0] nd;
              nd              = is_vmunary_mask ? 4'd1 : cur_nregs;
              seg_q           <= 4'd0;
              seg_max_q       <= nd - 4'd1;
              stage_dst_cnt_q <= nd;
              stage_to_alu_q  <= 1'b0;
              elem_q          <= is_vmunary_mask ? 8'd0 : eff_vstart_c[7:0];
              elem_max_q      <= eff_vl_c[7:0];
              dst_idx_q       <= 8'd0;
              first_red_q     <= 1'b0;
              st_q            <= VS_STAGE_INIT;

            // --- Case 9: Integer Divide / Remainder ---
            end else if (is_vdiv_int) begin
              elem_q       <= eff_vstart_c[7:0];
              elem_max_q   <= eff_vl_c[7:0];
              div_cnt_q    <= 7'd0;
              div_is_rem_q <= cur_f6[1];
              div_is_sgn_q <= cur_f6[0];
              st_q         <= VS_DIV_LOOP;

            // --- Case 10: FP64 or vfdiv/vfsqrt -> Reuse Existing Scalar u_fpu64 ---
            end else if (is_op_f && ((eff_vtype_c[4:3] == 2'd3) || is_vfdiv_sqrt)) begin
              elem_q     <= eff_vstart_c[7:0];
              elem_max_q <= eff_vl_c[7:0];
              st_q       <= VS_FPU64_REQ;

            // --- Case 11: Commercial 4xFP32 4-Stage Pipelined Vector FP ---
            end else if (is_op_f && (eff_vtype_c[4:3] == 2'd2)) begin
              seg_q             <= 4'd0;
              seg_max_q         <= cur_nregs - 4'd1;
              pipe_issue_done_q <= 1'b0;
              pipe_rsp_cnt_q    <= 4'd0;
              st_q              <= VS_FP_PIPE;

            // --- Case 12: 128b Int ALU / MulPipe / Compare / Mask / LMUL=1 vrgather / DOT4 / Widen / Narrow ---
            end else begin
              logic [3:0] total_segs;
              if (is_mask_log_op) begin
                /* verilator lint_off UNUSED */
                logic [7:0] vl_m1;
                /* verilator lint_on UNUSED */
                vl_m1      = eff_vl_c[7:0] - 8'd1;
                total_segs = {1'b0, vl_m1[6:4]} + 4'd1;
              end else if (is_widen_int || is_narrow_int) begin
                total_segs = cur_lmul[2] ? 4'd1 : (cur_nregs << 1);
              end else if (is_mul_sew64_c) begin
                // SEW=64 multiply: 2 beats per vector reg (lo64, hi64) using shared 4x32x32 array
                total_segs = (cur_nregs << 1);
              end else begin
                total_segs = cur_nregs;
              end

              if (idle_widen_needs_stage_c) begin
                logic [3:0] nd;
                nd              = is_widen_int ? (cur_nregs << 1) : cur_nregs;
                seg_q           <= 4'd0;
                seg_max_q       <= nd - 4'd1;
                stage_dst_cnt_q <= nd;
                stage_to_alu_q  <= 1'b1;
                st_q            <= VS_STAGE_INIT;
              end else if (is_vec_mul_op) begin
                seg_q             <= 4'd0;
                seg_max_q         <= (is_mul_sew64_c && (cur_nregs == 4'd8)) ? 4'd15 : (total_segs - 4'd1);
                pipe_issue_done_q <= 1'b0;
                pipe_rsp_cnt_q    <= 4'd0;
                mul_to_vtmp_q     <= 1'b0;
                st_q              <= VS_MUL_PIPE;
              end else if (total_segs <= 4'd1) begin
                vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
                vxsat_we_q     <= alu_vxsat_c;
                vxsat_wd_q     <= alu_vxsat_c;
                wb_q.valid     <= 1'b1; wb_q.rob_idx <= req_uop_i.rob_idx;
                wb_q.vxsat     <= alu_vxsat_c;
                wb_q.vec_dirty <= 1'b1;
              end else begin
                vxsat_q   <= alu_vxsat_c;
                seg_q     <= 4'd1;
                seg_max_q <= total_segs - 4'd1;
                st_q      <= VS_ALU_LOOP;
              end
            end
          end
        end

        // ====================================================================
        // VS_STAGE_INIT: Copy vd..vd+nd-1 into vtmp_q (1 reg/cycle)
        // ====================================================================
        VS_STAGE_INIT: begin
          if (seg_q >= seg_max_q) begin
            if (stage_to_alu_q) begin
              seg_q     <= 4'd0;
              seg_max_q <= (lmul_to_nregs(lmul_q) << 1) - 4'd1;
              if (is_widen_mul) begin
                pipe_issue_done_q <= 1'b0;
                pipe_rsp_cnt_q    <= 4'd0;
                mul_to_vtmp_q     <= 1'b1;
                st_q              <= VS_MUL_PIPE;
              end else begin
                st_q <= VS_ALU_LOOP;
              end
            end else begin
              st_q <= VS_PERM_LOOP;
            end
          end else begin
            seg_q <= seg_q + 4'd1;
          end
        end

        // ====================================================================
        // VS_ALU_LOOP: Multi-beat LMUL=2/4/8, Widen-Add, Narrow, Copy (Non-Mul)
        // ====================================================================
        VS_ALU_LOOP: begin
          if (!is_vmvr_copy) vxsat_q <= vxsat_q | alu_vxsat_c;

          if (seg_q >= seg_max_q) begin
            if (is_widen_int || is_narrow_int) begin
              seg_q     <= 4'd0;
              seg_max_q <= stage_dst_cnt_q - 4'd1;
              st_q      <= VS_DONE;
            end else begin
              vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
              vxsat_we_q     <= (!is_vmvr_copy) ? (vxsat_q | alu_vxsat_c) : 1'b0;
              vxsat_wd_q     <= (!is_vmvr_copy) ? (vxsat_q | alu_vxsat_c) : 1'b0;
              wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
              wb_q.vxsat     <= (!is_vmvr_copy) ? (vxsat_q | alu_vxsat_c) : 1'b0;
              wb_q.vec_dirty <= 1'b1;
              st_q           <= VS_IDLE;
            end
          end else begin
            seg_q <= seg_q + 4'd1;
          end
        end

        // ====================================================================
        // VS_FP_PIPE: 4-Stage Pipelined 4xFP32 Execution (1 beat/cycle!)
        // ====================================================================
        VS_FP_PIPE: begin
          if (!pipe_issue_done_q) begin
            if (seg_q == seg_max_q) pipe_issue_done_q <= 1'b1;
            else                    seg_q <= seg_q + 4'd1;
          end
          if (fp_rsp_valid_c) begin
            fflags_q <= fflags_q | fp_fflags_c;
            if (pipe_rsp_cnt_q == seg_max_q) begin
              vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
              wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
              wb_q.fflags    <= fflags_q | fp_fflags_c;
              wb_q.fflags_en <= ((fflags_q | fp_fflags_c) != 5'd0);
              wb_q.vec_dirty <= 1'b1;
              st_q           <= VS_IDLE;
            end else begin
              pipe_rsp_cnt_q <= pipe_rsp_cnt_q + 4'd1;
            end
          end
        end

        // ====================================================================
        // VS_MUL_PIPE: 3-Stage Pipelined Shared Segmented Multiplier
        // ====================================================================
        VS_MUL_PIPE: begin
          if (!pipe_issue_done_q) begin
            if (seg_q == seg_max_q) pipe_issue_done_q <= 1'b1;
            else                    seg_q <= seg_q + 4'd1;
          end
          if (mul_rsp_valid_c) begin
            if (pipe_rsp_cnt_q == seg_max_q) begin
              if (mul_to_vtmp_q) begin
                seg_q         <= 4'd0;
                seg_max_q     <= stage_dst_cnt_q - 4'd1;
                mul_to_vtmp_q <= 1'b0;
                st_q          <= VS_DONE;
              end else begin
                vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
                wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
                wb_q.vec_dirty <= 1'b1;
                st_q           <= VS_IDLE;
              end
            end else begin
              pipe_rsp_cnt_q <= pipe_rsp_cnt_q + 4'd1;
            end
          end
        end

        // ====================================================================
        // VS_PERM_LOOP: Cross-register Permutes / Slide / Compress / Mask-Prefix
        // ====================================================================
        VS_PERM_LOOP: begin
          if (elem_q >= elem_max_q) begin
            seg_q     <= 4'd0;
            seg_max_q <= stage_dst_cnt_q - 4'd1;
            st_q      <= VS_DONE;
          end else begin
            logic act;
            act = elem_is_active(elem_q, cur_vm, vrf_v0_c);
            if (is_vmunary_mask && act && vrf_r2_c[elem_q[6:0]]) begin
              first_red_q <= 1'b1;
            end else if (is_viota && act && vrf_r2_c[elem_q[6:0]]) begin
              dst_idx_q <= dst_idx_q + 8'd1;
            end else if (is_vcompress && vrf_r1_c[elem_q[6:0]]) begin
              dst_idx_q <= dst_idx_q + 8'd1;
            end
            elem_q <= elem_q + 8'd1;
          end
        end

        // ====================================================================
        // VS_RED_LOOP: Integer & Pipelined FP32 Reductions (reuses u_fp128 lane 0!)
        // ====================================================================
        VS_RED_LOOP: begin
          if (elem_q >= elem_max_q) begin
            vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
            wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
            wb_q.fflags    <= is_vfred ? fflags_q : 5'd0;
            wb_q.fflags_en <= is_vfred && (fflags_q != 5'd0);
            wb_q.vec_dirty <= 1'b1;
            red_wait_q     <= 1'b0;
            st_q           <= VS_IDLE;
          end else if (is_vfred) begin
            if (!red_wait_q) begin
              if (elem_is_active(elem_q, cur_vm, vrf_v0_c)) begin
                red_wait_q <= 1'b1;
              end else begin
                elem_q <= elem_q + 8'd1;
              end
            end else if (fp_rsp_valid_c) begin
              acc_q      <= {32'd0, fp_res_c[31:0]};
              fflags_q   <= fflags_q | fp_fflags_c;
              red_wait_q <= 1'b0;
              elem_q     <= elem_q + 8'd1;
            end
          end else begin
            if (elem_is_active(elem_q, cur_vm, vrf_v0_c)) begin
              logic [63:0] b_u, b_s, a_s;
              b_u = vrf_read_elem_u(vrf_r2_c, elem_ei_c, sew_q);
              b_s = vrf_read_elem_s(vrf_r2_c, elem_ei_c, sew_q);
              a_s = (sew_q == 2'd0) ? {{56{acc_q[7]}},  acc_q[7:0]}  :
                    (sew_q == 2'd1) ? {{48{acc_q[15]}}, acc_q[15:0]} :
                    (sew_q == 2'd2) ? {{32{acc_q[31]}}, acc_q[31:0]} : acc_q;
              if (is_vwred_int) begin
                acc_q <= cur_f6[0] ? (acc_q + b_s) : (acc_q + b_u);
              end else begin
                unique case (cur_f6[2:0])
                  3'b000: acc_q <= acc_q + b_u;
                  3'b001: acc_q <= acc_q & b_u;
                  3'b010: acc_q <= acc_q | b_u;
                  3'b011: acc_q <= acc_q ^ b_u;
                  3'b100: acc_q <= (acc_q < b_u) ? acc_q : b_u;
                  3'b101: acc_q <= ($signed(a_s) < $signed(b_s)) ? acc_q : b_u;
                  3'b110: acc_q <= (acc_q > b_u) ? acc_q : b_u;
                  3'b111: acc_q <= ($signed(a_s) > $signed(b_s)) ? acc_q : b_u;
                endcase
              end
            end
            elem_q <= elem_q + 8'd1;
          end
        end

        // ====================================================================
        // VS_FPU64_REQ / VS_FPU64_WAIT: Reuse Existing Scalar vela_fpu64
        // ====================================================================
        VS_FPU64_REQ: begin
          if (elem_q >= elem_max_q) begin
            vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
            wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
            wb_q.fflags    <= fflags_q;
            wb_q.fflags_en <= (fflags_q != 5'd0);
            wb_q.vec_dirty <= 1'b1;
            st_q           <= VS_IDLE;
          end else if (!elem_is_active(elem_q, cur_vm || f64_is_fmerge_c, vrf_v0_c) || f64_is_fmerge_c) begin
            elem_q <= elem_q + 8'd1;
          end else if (vfpu64_ready_i) begin
            st_q <= VS_FPU64_WAIT;
          end
        end

        VS_FPU64_WAIT: begin
          if (vfpu64_rsp_valid_i) begin
            fflags_q <= fflags_q | vfpu64_rsp_fflags_i;
            if (is_vfred) acc_q <= vfpu64_rsp_data_i;
            elem_q <= elem_q + 8'd1;
            st_q   <= VS_FPU64_REQ;
          end
        end

        // ====================================================================
        // VS_DIV_LOOP: Compact Restoring Integer Divider per Active Element
        // ====================================================================
        VS_DIV_LOOP: begin
          if (elem_q >= elem_max_q) begin
            vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
            wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
            wb_q.vec_dirty <= 1'b1;
            st_q           <= VS_IDLE;
          end else if (!elem_is_active(elem_q, cur_vm, vrf_v0_c)) begin
            elem_q <= elem_q + 8'd1;
          end else if (div_cnt_q == 7'd0) begin
            if ((div_b_u_c == 64'd0) ||
                (div_is_sgn_q && (div_a_u_c == div_min_neg_c) && (div_b_s_c == 64'hFFFF_FFFF_FFFF_FFFF))) begin
              elem_q <= elem_q + 8'd1;
            end else begin
              logic        a_neg, b_neg;
              logic [63:0] a_abs, b_abs;
              a_neg = div_is_sgn_q && div_a_s_c[63];
              b_neg = div_is_sgn_q && div_b_s_c[63];
              a_abs = a_neg ? (~div_a_s_c + 64'd1) : div_a_u_c;
              b_abs = b_neg ? (~div_b_s_c + 64'd1) : div_b_u_c;
              div_quo_q   <= (sew_q == 2'd0) ? {a_abs[7:0],  56'd0} :
                             (sew_q == 2'd1) ? {a_abs[15:0], 48'd0} :
                             (sew_q == 2'd2) ? {a_abs[31:0], 32'd0} : a_abs;
              div_rem_q   <= 64'd0;
              div_den_q   <= b_abs;
              div_neg_q_q <= a_neg ^ b_neg;
              div_neg_r_q <= a_neg;
              div_cnt_q   <= div_nbits_c;
            end
          end else begin
            div_rem_q <= div_nrem_c;
            div_quo_q <= div_nquo_c;
            if (div_cnt_q == 7'd1) begin
              div_cnt_q <= 7'd0;
              elem_q    <= elem_q + 8'd1;
            end else begin
              div_cnt_q <= div_cnt_q - 7'd1;
            end
          end
        end

        // ====================================================================
        // VS_MEM_WAIT_SQ / VS_MEM_REQ / VS_MEM_WAIT: Coherent Vector LSU
        // ====================================================================
        VS_MEM_WAIT_SQ: begin
          if (sq_empty_i) st_q <= VS_MEM_REQ;
        end

        VS_MEM_REQ: begin
          if (elem_q >= elem_max_q) begin
            vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
            wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
            wb_q.vec_dirty <= vec_dirty_q;
            st_q           <= VS_IDLE;
          end else if (!mem_fast8_q && !elem_is_active(elem_q, mem_vm_q, vrf_v0_c)) begin
            elem_q   <= elem_q + 8'd1;
            fld_q    <= 3'd0;
            sub_b0_q <= 3'd0;
          end else if (vmem_req_ready_i) begin
            st_q <= VS_MEM_WAIT;
          end
        end

        VS_MEM_WAIT: begin
          if (vmem_rsp_valid_i) begin
            if (vmem_rsp_exc_valid_i) begin
              if (mem_is_ff_q && (elem_q != 8'd0)) begin
                vl_we_q        <= 1'b1; vl_wd_q     <= {56'd0, elem_q};
                vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
                wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
                wb_q.vec_dirty <= 1'b1;
                st_q           <= VS_IDLE;
              end else begin
                vstart_we_q    <= 1'b1;
                vstart_wd_q    <= mem_fast8_q ? ({56'd0, elem_q} << (2'd3 - mem_eew_q)) : {56'd0, elem_q};
                wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
                wb_q.exc_valid <= 1'b1;
                wb_q.exc_code  <= vmem_rsp_exc_code_i;
                wb_q.exc_tval  <= vmem_rsp_exc_tval_i;
                wb_q.exc_tval2 <= vmem_rsp_exc_tval2_i;
                st_q           <= VS_IDLE;
              end
            end else begin
              if (mem_fast8_q) begin
                elem_q <= elem_q + 8'd1;
                st_q   <= VS_MEM_REQ;
              end else if (vmem_cur_cross8_c) begin
                sub_buf_q <= vmem_nbuf_c;
                if ({1'b0, sub_b0_q} + 4'd1 >= vmem_ebytes_c) begin
                  sub_b0_q <= 3'd0;
                  if (fld_q >= mem_nf_q) begin fld_q <= 3'd0; elem_q <= elem_q + 8'd1; end
                  else                   begin fld_q <= fld_q + 3'd1; end
                end else begin
                  sub_b0_q <= sub_b0_q + 3'd1;
                end
                st_q <= VS_MEM_REQ;
              end else begin
                if (fld_q >= mem_nf_q) begin fld_q <= 3'd0; elem_q <= elem_q + 8'd1; end
                else                   begin fld_q <= fld_q + 3'd1; end
                st_q <= VS_MEM_REQ;
              end
            end
          end
        end

        // ====================================================================
        // VS_DONE: Writeback Staged vtmp_q -> vrf_q (1 reg/cycle) & Complete
        // ====================================================================
        VS_DONE: begin
          if (seg_q >= seg_max_q) begin
            vstart_we_q    <= 1'b1; vstart_wd_q <= 64'd0;
            vxsat_we_q     <= vxsat_q;
            vxsat_wd_q     <= vxsat_q;
            wb_q.valid     <= 1'b1; wb_q.rob_idx <= rob_q;
            wb_q.vxsat     <= vxsat_q;
            wb_q.vec_dirty <= 1'b1;
            st_q           <= VS_IDLE;
          end else begin
            seg_q <= seg_q + 4'd1;
          end
        end

        default: st_q <= VS_IDLE;
      endcase
    end
  end

endmodule

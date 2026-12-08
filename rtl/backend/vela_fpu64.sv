// SPDX-License-Identifier: MIT
// Vela-RV64 Frequency-Optimized IEEE-754-2008 RV64FD Dual-Unit FPU (v2)
//
// FPU0 (CDB[6]) — four independent fixed-latency pipes sharing one writeback port:
//   * Fast   1c : FSGNJ{,N,X}, FMIN/FMAX, FEQ/FLT/FLE, FCLASS, FMV        (vela_fpu_fast)
//   * FADD   3c : FADD/FSUB dual-path Far/Close adder                     (vela_fpu_fadd)
//   * CVT    3c : FCVT int<->fp, S<->D                                    (vela_fpu_cvt)
//   * FMA    5c : FMADD/FMSUB/FNMSUB/FNMADD/FMUL, Booth-R4 + CSA + KS CPA (vela_fpu_fma)
//   Writeback-slot reservation from raw pipeline valid bits (squash-agnostic, conservative):
//     FMA never stalls; FADD/CVT stall while an FMA sits in stage 2; Fast stalls while an
//     FMA (stage 4), FADD (stage 2) or CVT (stage 2) retires in the same cycle.
// FPU1 (CDB[7]) — non-blocking Radix-4 SRT FDIV/FSQRT, two iterations per cycle
//   (vela_fdivsqrt_srt4) followed by the shared rounder.
// All wide adders / comparators / LZCs are explicit log-depth structures (rtl/common).

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_fpu64 (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        flush_i,
  input  br_redir_t                   br_redir_i,
  input  br_redir_t                   br_redir2_i,
  input  logic [2:0]                  frm_i,

  // Unified issue interface from IQ_FP (dispatches to FPU0 or FPU1)
  input  logic                        req_valid_i,
  /* verilator lint_off UNUSED */
  input  rn_uop_t                     req_uop_i,
  /* verilator lint_on UNUSED */
  input  logic [VELA_XLEN-1:0]          rs1_data_i, // FP rs1 or Int rs1 (FCVT.F.I / FMV.F.X)
  input  logic [VELA_XLEN-1:0]          rs2_data_i,
  input  logic [VELA_XLEN-1:0]          rs3_data_i,

  output logic                        fpu0_ready_o, // 0 if the op would collide on CDB[6]
  output logic                        fpu1_busy_o,  // 1 while FDIV/FSQRT is in flight

  output cdb_wb_t                     fpu0_wb_o,
  output cdb_wb_t                     fpu1_wb_o
);
  localparam logic [2:0] RM_DYN = 3'b111;

  typedef struct packed {
    logic [VELA_ROB_W-1:0]     rob;
    logic                    rden;
    logic [1:0]              rddom;
    logic [VELA_AREG_W-1:0]    ard;
    logic [VELA_PRF_W-1:0]     pd;
    logic [VELA_BR_MASK_W-1:0] bm;
  } fp_meta_t;

  // ==========================================================================
  // Branch-squash helpers
  // ==========================================================================
  /* verilator lint_off UNUSED */
  function automatic logic is_squashed(
    input logic [VELA_BR_MASK_W-1:0] bmask,
    input logic                    fl,
    input br_redir_t               r1,
    input br_redir_t               r2
  );
    logic k1, k2;
    k1 = r1.valid && r1.mispred && ((bmask & r1.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});
    k2 = r2.valid && r2.mispred && ((bmask & r2.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});
    is_squashed = fl || k1 || k2;
  endfunction

  function automatic logic [VELA_BR_MASK_W-1:0] upd_bmask(
    input logic [VELA_BR_MASK_W-1:0] bmask,
    input br_redir_t               r1,
    input br_redir_t               r2
  );
    logic [VELA_BR_MASK_W-1:0] clr;
    clr = {VELA_BR_MASK_W{1'b0}};
    if (r1.valid && !r1.mispred) clr = clr | r1.clear_mask;
    if (r2.valid && !r2.mispred) clr = clr | r2.clear_mask;
    upd_bmask = bmask & ~clr;
  endfunction
  /* verilator lint_on UNUSED */

  function automatic fp_meta_t adv_meta(input fp_meta_t m, input br_redir_t r1, input br_redir_t r2);
    fp_meta_t o;
    o    = m;
    o.bm = upd_bmask(m.bm, r1, r2);
    return o;
  endfunction

  // ==========================================================================
  // Request classification
  // ==========================================================================
  logic [5:0] op;
  logic [2:0] req_rm;
  logic       req_is_sp, req_is_ds, req_is_fma, req_is_add, req_is_cvt, req_is_fast;

  always_comb begin
    op          = req_uop_i.sub_op;
    req_is_sp   = req_uop_i.is_word32;
    req_rm      = (req_uop_i.amo_op[2:0] == RM_DYN) ? frm_i : req_uop_i.amo_op[2:0];
    req_is_ds   = (op == FPU_DIV) || (op == FPU_SQRT);
    req_is_add  = (op == FPU_ADD) || (op == FPU_SUB);
    req_is_fma  = (op == FPU_MUL) || (op == FPU_FMADD) || (op == FPU_FMSUB) ||
                  (op == FPU_FNMSUB) || (op == FPU_FNMADD);
    req_is_cvt  = (op == FPU_CVT_F2W) || (op == FPU_CVT_F2WU) || (op == FPU_CVT_F2L) ||
                  (op == FPU_CVT_F2LU) || (op == FPU_CVT_W2F) || (op == FPU_CVT_WU2F) ||
                  (op == FPU_CVT_L2F) || (op == FPU_CVT_LU2F) || (op == FPU_CVT_S2D) ||
                  (op == FPU_CVT_D2S);
    req_is_fast = !req_is_ds && !req_is_add && !req_is_fma && !req_is_cvt;
  end

  fp_meta_t req_meta;
  always_comb begin
    req_meta.rob   = req_uop_i.rob_idx;
    req_meta.rden  = req_uop_i.rd_en;
    req_meta.rddom = req_uop_i.rd_dom;
    req_meta.ard   = req_uop_i.arch_rd;
    req_meta.pd    = req_uop_i.pd;
    req_meta.bm    = upd_bmask(req_uop_i.br_dep_mask, br_redir_i, br_redir2_i);
  end

  logic req_alive;
  assign req_alive = req_valid_i && !is_squashed(req_uop_i.br_dep_mask, flush_i, br_redir_i, br_redir2_i);

  // ==========================================================================
  // FPU0 pipeline control (valid bits + metadata)
  // ==========================================================================
  logic     [4:1] fma_v_q, fma_alive;
  fp_meta_t [4:1] fma_m_q;
  logic     [2:1] add_v_q, add_alive, cvt_v_q, cvt_alive;
  fp_meta_t [2:1] add_m_q, cvt_m_q;

  always_comb begin
    for (int s = 1; s <= 4; s++) begin
      fma_alive[s] = fma_v_q[s] && !is_squashed(fma_m_q[s].bm, flush_i, br_redir_i, br_redir2_i);
    end
    for (int s = 1; s <= 2; s++) begin
      add_alive[s] = add_v_q[s] && !is_squashed(add_m_q[s].bm, flush_i, br_redir_i, br_redir2_i);
      cvt_alive[s] = cvt_v_q[s] && !is_squashed(cvt_m_q[s].bm, flush_i, br_redir_i, br_redir2_i);
    end
  end

  // Decoupled Dual-CDB Writeback Scheduling:
  //   FMA  (5c) -> CDB[6] (fpu0_wb_o) exclusively (zero stalls ever!)
  //   FADD (3c) -> CDB[7] (fpu1_wb_o) (zero collision with FMA!)
  //   CVT  (3c) -> CDB[7] (fpu1_wb_o) (zero collision with FMA!)
  //   Fast (1c) -> CDB[6] when !fma_v_q[4], else CDB[7] when !(add_v_q[2] || cvt_v_q[2])
  //   FDIV/FSQRT -> CDB[7] directly when free, else 1-entry ds_pend_q buffer!
  logic fast_to_cdb6_c, fast_to_cdb7_c;
  always_comb begin
    fpu0_ready_o   = 1'b1;
    fast_to_cdb6_c = 1'b0;
    fast_to_cdb7_c = 1'b0;
    if (req_valid_i && req_is_fast) begin
      if (!fma_v_q[4]) begin
        fast_to_cdb6_c = 1'b1;
      end else if (!add_v_q[2] && !cvt_v_q[2]) begin
        fast_to_cdb7_c = 1'b1;
      end else begin
        fpu0_ready_o = 1'b0;
      end
    end
  end

  logic fire_fma, fire_add, fire_cvt, fire_fast;
  assign fire_fma  = req_alive && req_is_fma;
  assign fire_add  = req_alive && req_is_add;
  assign fire_cvt  = req_alive && req_is_cvt;
  assign fire_fast = req_alive && req_is_fast && fpu0_ready_o;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fma_v_q <= '0;
      add_v_q <= '0;
      cvt_v_q <= '0;
    end else begin
      fma_v_q <= {fma_alive[3:1], fire_fma};
      add_v_q <= {add_alive[1], fire_add};
      cvt_v_q <= {cvt_alive[1], fire_cvt};
    end
  end

  always_ff @(posedge clk_i) begin
    if (fire_fma) fma_m_q[1] <= req_meta;
    for (int s = 2; s <= 4; s++) begin
      if (fma_alive[s-1]) fma_m_q[s] <= adv_meta(fma_m_q[s-1], br_redir_i, br_redir2_i);
    end
    if (fire_add)     add_m_q[1] <= req_meta;
    if (add_alive[1]) add_m_q[2] <= adv_meta(add_m_q[1], br_redir_i, br_redir2_i);
    if (fire_cvt)     cvt_m_q[1] <= req_meta;
    if (cvt_alive[1]) cvt_m_q[2] <= adv_meta(cvt_m_q[1], br_redir_i, br_redir2_i);
  end

  // ==========================================================================
  // FPU0 datapaths
  // ==========================================================================
  logic [63:0] fma_data, add_data, cvt_data, fast_data;
  logic [4:0]  fma_flg,  add_flg,  cvt_flg,  fast_flg;
  logic        fast_flg_en;

  vela_fpu_fma u_fma (
    .clk_i      (clk_i),
    .s1_en_i    (fire_fma),
    .s2_en_i    (fma_alive[1]),
    .s3_en_i    (fma_alive[2]),
    .s4_en_i    (fma_alive[3]),
    .is_sp_i    (req_is_sp),
    .rm_i       (req_rm),
    .is_mul_i   (op == FPU_MUL),
    .neg_prod_i ((op == FPU_FNMSUB) || (op == FPU_FNMADD)),
    .neg_add_i  ((op == FPU_FMSUB)  || (op == FPU_FNMADD)),
    .a_i        (rs1_data_i),
    .b_i        (rs2_data_i),
    .c_i        (rs3_data_i),
    .data_o     (fma_data),
    .fflags_o   (fma_flg)
  );

  vela_fpu_fadd u_fadd (
    .clk_i    (clk_i),
    .a1_en_i  (fire_add),
    .a2_en_i  (add_alive[1]),
    .is_sp_i  (req_is_sp),
    .rm_i     (req_rm),
    .is_sub_i (op == FPU_SUB),
    .a_i      (rs1_data_i),
    .b_i      (rs2_data_i),
    .data_o   (add_data),
    .fflags_o (add_flg)
  );

  vela_fpu_cvt u_cvt (
    .clk_i    (clk_i),
    .c1_en_i  (fire_cvt),
    .c2_en_i  (cvt_alive[1]),
    .op_i     (op),
    .is_sp_i  (req_is_sp),
    .rm_i     (req_rm),
    .raw_i    (rs1_data_i),
    .data_o   (cvt_data),
    .fflags_o (cvt_flg)
  );

  vela_fpu_fast u_fast (
    .op_i        (op),
    .is_sp_i     (req_is_sp),
    .a_i         (rs1_data_i),
    .b_i         (rs2_data_i),
    .data_o      (fast_data),
    .fflags_o    (fast_flg),
    .fflags_en_o (fast_flg_en)
  );

  // ==========================================================================
  // FPU0 conflict-free CDB[6] writeback (FMA + Fast when FMA idle)
  // ==========================================================================
  cdb_wb_t fpu0_wb_q;
  assign fpu0_wb_o = fpu0_wb_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fpu0_wb_q <= '0;
    end else begin
      fpu0_wb_q <= '0;
      if (fma_alive[4]) begin
        fpu0_wb_q.valid     <= 1'b1;
        fpu0_wb_q.rob_idx   <= fma_m_q[4].rob;
        fpu0_wb_q.rd_en     <= fma_m_q[4].rden;
        fpu0_wb_q.rd_dom    <= fma_m_q[4].rddom;
        fpu0_wb_q.arch_rd   <= fma_m_q[4].ard;
        fpu0_wb_q.pd        <= fma_m_q[4].pd;
        fpu0_wb_q.data      <= fma_data;
        fpu0_wb_q.fflags    <= fma_flg;
        fpu0_wb_q.fflags_en <= 1'b1;
      end else if (fire_fast && fast_to_cdb6_c) begin
        fpu0_wb_q.valid     <= 1'b1;
        fpu0_wb_q.rob_idx   <= req_uop_i.rob_idx;
        fpu0_wb_q.rd_en     <= req_uop_i.rd_en;
        fpu0_wb_q.rd_dom    <= req_uop_i.rd_dom;
        fpu0_wb_q.arch_rd   <= req_uop_i.arch_rd;
        fpu0_wb_q.pd        <= req_uop_i.pd;
        fpu0_wb_q.data      <= fast_data;
        fpu0_wb_q.fflags    <= fast_flg;
        fpu0_wb_q.fflags_en <= fast_flg_en;
      end
    end
  end

`ifndef VELA_NO_RVFI
  always_ff @(posedge clk_i) begin
    if (fma_alive[4] && fire_fast && fast_to_cdb6_c) begin
      $error("vela_fpu64: FPU0 CDB[6] writeback collision");
    end
    if ((add_alive[2] && cvt_alive[2]) || ((add_alive[2] || cvt_alive[2]) && fire_fast && fast_to_cdb7_c)) begin
      $error("vela_fpu64: FPU1 CDB[7] writeback collision");
    end
  end
`endif

  // ==========================================================================
  // FPU1 : Radix-4 SRT FDIV / FSQRT + Decoupled FADD/CVT/Fast Spill on CDB[7]
  // ==========================================================================
  logic               ds_ready, ds_done, ds_spec_v, ds_sign;
  logic [63:0]        ds_spec_data;
  logic [4:0]         ds_spec_flg;
  logic signed [12:0] ds_exp;
  logic [55:0]        ds_sig;
  logic               ds_busy_q, ds_sp_q;
  logic [2:0]         ds_rm_q;
  fp_meta_t           ds_m_q;
  logic               ds_kill, ds_start;

  // 1-entry lossless hold buffer for FDIV/FSQRT completion if CDB[7] is used by FADD/CVT/Fast
  logic               ds_pend_v_q;
  fp_meta_t           ds_pend_m_q;
  logic [63:0]        ds_pend_data_q;
  logic [4:0]         ds_pend_flg_q;
  logic               ds_pend_alive;
  logic               cdb7_pipe_busy;

  assign ds_start       = req_alive && req_is_ds;
  assign ds_kill        = ds_busy_q && is_squashed(ds_m_q.bm, flush_i, br_redir_i, br_redir2_i);
  assign ds_pend_alive  = ds_pend_v_q && !is_squashed(ds_pend_m_q.bm, flush_i, br_redir_i, br_redir2_i);
  assign cdb7_pipe_busy = add_alive[2] || cvt_alive[2] || (fire_fast && fast_to_cdb7_c);
  assign fpu1_busy_o    = ds_busy_q || ds_pend_v_q || !ds_ready;

  vela_fdivsqrt_srt4 u_divsqrt (
    .clk_i       (clk_i),
    .rst_ni      (rst_ni),
    .kill_i      (ds_kill),
    .start_i     (ds_start),
    .is_sqrt_i   (op == FPU_SQRT),
    .is_sp_i     (req_is_sp),
    .a_i         (rs1_data_i),
    .b_i         (rs2_data_i),
    .ready_o     (ds_ready),
    .done_o      (ds_done),
    .spec_v_o    (ds_spec_v),
    .spec_data_o (ds_spec_data),
    .spec_flg_o  (ds_spec_flg),
    .sign_o      (ds_sign),
    .exp_o       (ds_exp),
    .sig_o       (ds_sig)
  );

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ds_busy_q   <= 1'b0;
      ds_pend_v_q <= 1'b0;
    end else begin
      if (ds_start) begin
        ds_busy_q <= 1'b1;
      end else if (ds_kill || ds_done) begin
        ds_busy_q <= 1'b0;
      end

      if (ds_busy_q && ds_done && !ds_kill && cdb7_pipe_busy) begin
        ds_pend_v_q <= 1'b1;
      end else if (ds_pend_v_q && (!ds_pend_alive || !cdb7_pipe_busy)) begin
        ds_pend_v_q <= 1'b0;
      end
    end
  end

  logic [63:0] ds_rnd_data;
  logic [4:0]  ds_rnd_flg;

  always_ff @(posedge clk_i) begin
    if (ds_start) begin
      ds_m_q  <= req_meta;
      ds_sp_q <= req_is_sp;
      ds_rm_q <= req_rm;
    end else if (ds_busy_q) begin
      ds_m_q  <= adv_meta(ds_m_q, br_redir_i, br_redir2_i);
    end

    if (ds_busy_q && ds_done && !ds_kill && cdb7_pipe_busy) begin
      ds_pend_m_q    <= adv_meta(ds_m_q, br_redir_i, br_redir2_i);
      ds_pend_data_q <= ds_spec_v ? ds_spec_data : ds_rnd_data;
      ds_pend_flg_q  <= ds_spec_v ? ds_spec_flg  : ds_rnd_flg;
    end else if (ds_pend_alive) begin
      ds_pend_m_q <= adv_meta(ds_pend_m_q, br_redir_i, br_redir2_i);
    end
  end

  vela_fp_rounder u_ds_rnd (
    .sign_i   (ds_sign),
    .exp_i    (ds_exp),
    .sig_i    (ds_sig),
    .is_sp_i  (ds_sp_q),
    .rm_i     (ds_rm_q),
    .data_o   (ds_rnd_data),
    .fflags_o (ds_rnd_flg)
  );

  cdb_wb_t fpu1_wb_q;
  assign fpu1_wb_o = fpu1_wb_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fpu1_wb_q <= '0;
    end else begin
      fpu1_wb_q <= '0;
      if (add_alive[2]) begin
        fpu1_wb_q.valid     <= 1'b1;
        fpu1_wb_q.rob_idx   <= add_m_q[2].rob;
        fpu1_wb_q.rd_en     <= add_m_q[2].rden;
        fpu1_wb_q.rd_dom    <= add_m_q[2].rddom;
        fpu1_wb_q.arch_rd   <= add_m_q[2].ard;
        fpu1_wb_q.pd        <= add_m_q[2].pd;
        fpu1_wb_q.data      <= add_data;
        fpu1_wb_q.fflags    <= add_flg;
        fpu1_wb_q.fflags_en <= 1'b1;
      end else if (cvt_alive[2]) begin
        fpu1_wb_q.valid     <= 1'b1;
        fpu1_wb_q.rob_idx   <= cvt_m_q[2].rob;
        fpu1_wb_q.rd_en     <= cvt_m_q[2].rden;
        fpu1_wb_q.rd_dom    <= cvt_m_q[2].rddom;
        fpu1_wb_q.arch_rd   <= cvt_m_q[2].ard;
        fpu1_wb_q.pd        <= cvt_m_q[2].pd;
        fpu1_wb_q.data      <= cvt_data;
        fpu1_wb_q.fflags    <= cvt_flg;
        fpu1_wb_q.fflags_en <= 1'b1;
      end else if (fire_fast && fast_to_cdb7_c) begin
        fpu1_wb_q.valid     <= 1'b1;
        fpu1_wb_q.rob_idx   <= req_uop_i.rob_idx;
        fpu1_wb_q.rd_en     <= req_uop_i.rd_en;
        fpu1_wb_q.rd_dom    <= req_uop_i.rd_dom;
        fpu1_wb_q.arch_rd   <= req_uop_i.arch_rd;
        fpu1_wb_q.pd        <= req_uop_i.pd;
        fpu1_wb_q.data      <= fast_data;
        fpu1_wb_q.fflags    <= fast_flg;
        fpu1_wb_q.fflags_en <= fast_flg_en;
      end else if (ds_pend_alive) begin
        fpu1_wb_q.valid     <= 1'b1;
        fpu1_wb_q.rob_idx   <= ds_pend_m_q.rob;
        fpu1_wb_q.rd_en     <= ds_pend_m_q.rden;
        fpu1_wb_q.rd_dom    <= ds_pend_m_q.rddom;
        fpu1_wb_q.arch_rd   <= ds_pend_m_q.ard;
        fpu1_wb_q.pd        <= ds_pend_m_q.pd;
        fpu1_wb_q.data      <= ds_pend_data_q;
        fpu1_wb_q.fflags    <= ds_pend_flg_q;
        fpu1_wb_q.fflags_en <= 1'b1;
      end else if (ds_busy_q && ds_done && !ds_kill) begin
        fpu1_wb_q.valid     <= 1'b1;
        fpu1_wb_q.rob_idx   <= ds_m_q.rob;
        fpu1_wb_q.rd_en     <= ds_m_q.rden;
        fpu1_wb_q.rd_dom    <= ds_m_q.rddom;
        fpu1_wb_q.arch_rd   <= ds_m_q.ard;
        fpu1_wb_q.pd        <= ds_m_q.pd;
        fpu1_wb_q.data      <= ds_spec_v ? ds_spec_data : ds_rnd_data;
        fpu1_wb_q.fflags    <= ds_spec_v ? ds_spec_flg  : ds_rnd_flg;
        fpu1_wb_q.fflags_en <= 1'b1;
      end
    end
  end

`ifndef VELA_NO_RVFI
  always_ff @(posedge clk_i) begin
    if (ds_start && (ds_busy_q || !ds_ready)) begin
      $error("vela_fpu64: FDIV/FSQRT issued while FPU1 busy");
    end
  end
`endif

endmodule

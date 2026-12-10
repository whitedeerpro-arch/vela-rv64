// SPDX-License-Identifier: MIT
// Vela-RV64 High-Frequency 64-bit RV64M Multiply & Divide Unit (MDU64 v2, M8-B2)
// - MUL/MULH/MULHSU/MULHU/MULW: Structural Radix-4 Booth + Wallace 3:2 CSA +
//   Split Carry-Select 128-bit Kogge-Stone Adder (CFG_MUL_PIPE3=0: 2-cycle;
//   CFG_MUL_PIPE3=1: 3-cycle; 1.0 op/cyc throughput, Zkt data-independent latency).
// - DIV/DIVU/REM/REMU/DIVW/DIVUW/REMW/REMUW: Non-blocking 2-stage launch
//   (DIV_IDLE -> DIV_NORM) + Parallel Radix-4 (1D/2D/3D) 66-bit Kogge-Stone
//   divider (2 bits/cycle, zero serial subtractors, exact RISC-V div-by-0 &
//   signed overflow semantics).
// - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation).

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_mdu64 #(
  parameter bit CFG_DIV_EARLY_OUT = 1'b1,
  parameter bit CFG_MUL_BALANCED  = 1'b1,
  parameter bit CFG_MUL_PIPE3     = 1'b1
) (
  input  logic                    clk_i,
  input  logic                    rst_ni,
  input  logic                    flush_i,
  input  logic                    br_kill_i,
  input  logic [VELA_BR_MASK_W-1:0] br_kill_mask_i,
  input  logic                    br_clear_i,
  input  logic [VELA_BR_MASK_W-1:0] br_clear_mask_i,

  input  logic                    req_valid_i,
  output logic                    req_ready_o,
  output logic                    div_busy_o,
  output logic                    mul_s1_busy_o,
  input  logic                    wb_block_i,
  input  logic [5:0]              mdu_op_i,
  input  logic                    is_word32_i,
  input  logic [VELA_XLEN-1:0]      src1_i,
  input  logic [VELA_XLEN-1:0]      src2_i,
  input  logic [VELA_ROB_W-1:0]     rob_idx_i,
  input  logic [VELA_PRF_W-1:0]     pd_i,
  input  logic                    rd_en_i,
  input  logic [VELA_BR_MASK_W-1:0] br_dep_mask_i,

  output logic                    rsp_valid_o,
  output logic [VELA_ROB_W-1:0]     rsp_rob_idx_o,
  output logic [VELA_PRF_W-1:0]     rsp_pd_o,
  output logic                    rsp_rd_en_o,
  output logic [VELA_XLEN-1:0]      rsp_data_o
);
  // --------------------------------------------------------------------------
  // 1. Structural Radix-4 Booth + Wallace CSA + Split-KS 128-bit Multiplier
  //    (Zkt Data-Independent Latency, 1.0 op/cycle)
  // --------------------------------------------------------------------------
  localparam int BOOTH_PW   = 130; // 2*64 + 2 for in-bounds Radix-4 Booth slicing
  localparam int BOOTH_NOUT = CFG_MUL_PIPE3 ? 6 : 4;

  logic is_mul_req;
  logic is_div_req;
  assign is_mul_req = (mdu_op_i == MDU_MUL) || (mdu_op_i == MDU_MULH) ||
                      (mdu_op_i == MDU_MULHSU) || (mdu_op_i == MDU_MULHU);
  assign is_div_req = !is_mul_req;

  // Stage 1: Unsigned 64x64 Booth + partial CSA reduction & 1-level upper sign-correction CSA
  logic [BOOTH_NOUT*BOOTH_PW-1:0] booth_rows_c;
  vela_booth_mul #(
    .N    (64),
    .PW   (BOOTH_PW),
    .NOUT (BOOTH_NOUT)
  ) u_mul_booth (
    .a_i    (src1_i),
    .b_i    (src2_i),
    .rows_o (booth_rows_c)
  );

  // Two's-complement upper-half correction:
  // (A - s_a*2^64)*(B - s_b*2^64) == A*B + (s_a*~B + s_b*~A + s_a + s_b)*2^64 (mod 2^128)
  logic        mul_a_sign_c, mul_b_sign_c, mul_sa_c, mul_sb_c;
  logic [63:0] mul_ca_c, mul_cb_c, mul_cc_c, mul_corr_maj_c;
  logic [63:0] mul_corr_s_c, mul_corr_c_c;
  assign mul_a_sign_c   = (mdu_op_i == MDU_MULH) || (mdu_op_i == MDU_MULHSU);
  assign mul_b_sign_c   = (mdu_op_i == MDU_MULH);
  assign mul_sa_c       = mul_a_sign_c && src1_i[63];
  assign mul_sb_c       = mul_b_sign_c && src2_i[63];
  assign mul_ca_c       = mul_sa_c ? ~src2_i : 64'd0;
  assign mul_cb_c       = mul_sb_c ? ~src1_i : 64'd0;
  assign mul_cc_c       = {62'd0, ({1'b0, mul_sa_c} + {1'b0, mul_sb_c})};
  assign mul_corr_maj_c = (mul_ca_c & mul_cb_c) | (mul_ca_c & mul_cc_c) | (mul_cb_c & mul_cc_c);
  assign mul_corr_s_c   = mul_ca_c ^ mul_cb_c ^ mul_cc_c;
  assign mul_corr_c_c   = {mul_corr_maj_c[62:0], 1'b0};

  // S1 Pipeline Registers
  logic                    mul_s1_v_q;
  logic [5:0]              mul_s1_op_q;
  logic                    mul_s1_w32_q;
  logic [VELA_ROB_W-1:0]     mul_s1_rob_q;
  logic [VELA_PRF_W-1:0]     mul_s1_pd_q;
  logic                    mul_s1_rden_q;
  logic [VELA_BR_MASK_W-1:0] mul_s1_bmask_q;
  logic [BOOTH_NOUT-1:0][127:0] mul_s1_rows_q;
  logic [63:0]             mul_s1_cs_q;
  logic [63:0]             mul_s1_cc_q;

  // Stage 2 CSA reduction: (BOOTH_NOUT + 2) rows -> 2 rows (128-bit sum + carry)
  logic [(BOOTH_NOUT+2)*128-1:0] mul_s2_in_c;
  logic [2*128-1:0]              mul_s2_cs2_c;
  always_comb begin
    for (int r = 0; r < BOOTH_NOUT; r++) begin
      mul_s2_in_c[r*128 +: 128] = mul_s1_rows_q[r];
    end
    mul_s2_in_c[BOOTH_NOUT*128 +: 128]     = {mul_s1_cs_q, 64'd0};
    mul_s2_in_c[(BOOTH_NOUT+1)*128 +: 128] = {mul_s1_cc_q, 64'd0};
  end

  vela_csa_tree #(
    .N_IN  (BOOTH_NOUT + 2),
    .N_OUT (2),
    .W     (128)
  ) u_mul_csa2 (
    .rows_i (mul_s2_in_c),
    .rows_o (mul_s2_cs2_c)
  );

  // S2 intermediate control (payload regs live inside gen_mul_pipe3 -> zero UNUSED when PIPE3=0)
  logic                    mul_s2_v_q;
  logic [VELA_BR_MASK_W-1:0] mul_s2_bmask_q;

  // Final Output Registers (S2 when PIPE3=0, S3 when PIPE3=1)
  logic                    mul_out_v_q;
  logic [VELA_ROB_W-1:0]     mul_out_rob_q;
  logic [VELA_PRF_W-1:0]     mul_out_pd_q;
  logic                    mul_out_rden_q;
  logic [VELA_XLEN-1:0]      mul_out_res_q;

  function automatic logic [VELA_BR_MASK_W-1:0] upd_bmask(input logic [VELA_BR_MASK_W-1:0] m);
    upd_bmask = br_clear_i ? (m & ~br_clear_mask_i) : m;
  endfunction

  logic mul_s1_killed, mul_s2_killed, div_killed;
  assign mul_s1_killed = br_kill_i && ((mul_s1_bmask_q & br_kill_mask_i) != {VELA_BR_MASK_W{1'b0}});

  // Select CPA inputs & metadata (combinational from S1 if 2-stage, registered from S2 if 3-stage)
  logic [127:0] cpa_r0_c, cpa_r1_c;
  logic [5:0]   cpa_op_c;
  logic         cpa_w32_c;
  logic         cpa_en_c;
  logic [VELA_ROB_W-1:0] cpa_rob_c;
  logic [VELA_PRF_W-1:0] cpa_pd_c;
  logic                cpa_rden_c;

  generate
    if (CFG_MUL_PIPE3) begin : gen_mul_pipe3
      logic [5:0]          mul_s2_op_q;
      logic                mul_s2_w32_q;
      logic [VELA_ROB_W-1:0] mul_s2_rob_q;
      logic [VELA_PRF_W-1:0] mul_s2_pd_q;
      logic                mul_s2_rden_q;
      logic [127:0]        mul_s2_r0_q;
      logic [127:0]        mul_s2_r1_q;

      assign cpa_r0_c   = mul_s2_r0_q;
      assign cpa_r1_c   = mul_s2_r1_q;
      assign cpa_op_c   = mul_s2_op_q;
      assign cpa_w32_c  = mul_s2_w32_q;
      assign cpa_en_c   = mul_s2_v_q;
      assign cpa_rob_c  = mul_s2_rob_q;
      assign cpa_pd_c   = mul_s2_pd_q;
      assign cpa_rden_c = mul_s2_rden_q;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          mul_s2_v_q     <= 1'b0;
          mul_s2_bmask_q <= {VELA_BR_MASK_W{1'b0}};
        end else if (flush_i) begin
          mul_s2_v_q     <= 1'b0;
          mul_s2_bmask_q <= {VELA_BR_MASK_W{1'b0}};
        end else if (mul_s1_v_q && !mul_s1_killed) begin
          mul_s2_v_q     <= 1'b1;
          mul_s2_bmask_q <= upd_bmask(mul_s1_bmask_q);
        end else begin
          mul_s2_v_q     <= 1'b0;
        end
      end

      always_ff @(posedge clk_i) begin
        if (mul_s1_v_q) begin
          mul_s2_op_q   <= mul_s1_op_q;
          mul_s2_w32_q  <= mul_s1_w32_q;
          mul_s2_rob_q  <= mul_s1_rob_q;
          mul_s2_pd_q   <= mul_s1_pd_q;
          mul_s2_rden_q <= mul_s1_rden_q;
          mul_s2_r0_q   <= mul_s2_cs2_c[127:0];
          mul_s2_r1_q   <= mul_s2_cs2_c[255:128];
        end
      end
    end else begin : gen_mul_pipe2
      assign mul_s2_v_q     = 1'b0;
      assign mul_s2_bmask_q = {VELA_BR_MASK_W{1'b0}};

      assign cpa_r0_c   = mul_s2_cs2_c[127:0];
      assign cpa_r1_c   = mul_s2_cs2_c[255:128];
      assign cpa_op_c   = mul_s1_op_q;
      assign cpa_w32_c  = mul_s1_w32_q;
      assign cpa_en_c   = mul_s1_v_q;
      assign cpa_rob_c  = mul_s1_rob_q;
      assign cpa_pd_c   = mul_s1_pd_q;
      assign cpa_rden_c = mul_s1_rden_q;
    end
  endgenerate

  // Split Carry-Select 128-bit Kogge-Stone Adder (two parallel 64-bit KS adders!)
  logic [63:0] mul_lo_sum0_c, mul_lo_sum1_unused;
  logic        mul_lo_cout0_c, mul_lo_cout1_unused;
  logic [63:0] mul_hi_sum0_c, mul_hi_sum1_c;
  logic        mul_hi_cout0_unused, mul_hi_cout1_unused;
  logic [63:0] mul_hi_sel_c;
  logic [63:0] mul_final_res_c;

  vela_ks_adder #(.WIDTH(64)) u_mul_ks_lo (
    .a_i     (cpa_r0_c[63:0]),
    .b_i     (cpa_r1_c[63:0]),
    .sum0_o  (mul_lo_sum0_c),
    .sum1_o  (mul_lo_sum1_unused),
    .cout0_o (mul_lo_cout0_c),
    .cout1_o (mul_lo_cout1_unused)
  );

  vela_ks_adder #(.WIDTH(64)) u_mul_ks_hi (
    .a_i     (cpa_r0_c[127:64]),
    .b_i     (cpa_r1_c[127:64]),
    .sum0_o  (mul_hi_sum0_c),
    .sum1_o  (mul_hi_sum1_c),
    .cout0_o (mul_hi_cout0_unused),
    .cout1_o (mul_hi_cout1_unused)
  );

  assign mul_hi_sel_c = mul_lo_cout0_c ? mul_hi_sum1_c : mul_hi_sum0_c;
  always_comb begin
    if (cpa_w32_c) begin
      mul_final_res_c = {{32{mul_lo_sum0_c[31]}}, mul_lo_sum0_c[31:0]};
    end else if (cpa_op_c == MDU_MUL) begin
      mul_final_res_c = mul_lo_sum0_c;
    end else begin
      mul_final_res_c = mul_hi_sel_c;
    end
  end

  // --------------------------------------------------------------------------
  // 2. High-Frequency Parallel Radix-4 (1D/2D/3D) Kogge-Stone Divider
  //    - DIV_IDLE -> DIV_NORM (CLZ + early-out + 3D precompute) -> DIV_RUN -> DIV_DONE
  //    - 2 bits/cycle with 3 parallel 66-bit KS subtractors (zero serial chain!)
  // --------------------------------------------------------------------------
  typedef enum logic [1:0] {
    DIV_IDLE = 2'd0,
    DIV_NORM = 2'd1,
    DIV_RUN  = 2'd2,
    DIV_DONE = 2'd3
  } div_state_e;

  div_state_e              div_st_q;
  logic [5:0]              div_op_q;
  logic                    div_w32_q;
  logic [VELA_ROB_W-1:0]     div_rob_q;
  logic [VELA_PRF_W-1:0]     div_pd_q;
  logic                    div_rden_q;
  logic [VELA_BR_MASK_W-1:0] div_bmask_q;
  logic                    div_q_neg_q;
  logic                    div_r_neg_q;
  logic                    div_special_q;
  logic [VELA_XLEN-1:0]      div_special_res_q;
  logic [63:0]             div_n_raw_q;
  logic [63:0]             div_rem_q;
  logic [63:0]             div_quot_q;
  logic [63:0]             div_divisor_q;
  logic [65:0]             div_3d_q;
  logic [5:0]              div_cnt_q;

  // Non-blocking MUL during active DIV!
  // mul_s1_busy_o marks the stage 1 cycle before MUL output writeback (blocks slow BKU collision)
  logic mul_pre_out_v_c;
  assign mul_pre_out_v_c = CFG_MUL_PIPE3 ? mul_s2_v_q : mul_s1_v_q;
  assign mul_s1_busy_o   = mul_pre_out_v_c;
  assign div_busy_o      = (div_st_q != DIV_IDLE) || mul_pre_out_v_c;
  assign req_ready_o     = is_mul_req ? 1'b1 : !div_busy_o;

  // 2a. DIV_IDLE Launch Magnitude Computation (2 parallel 64-bit KS adders)
  logic        lnch_signed_c, lnch_rem_c, lnch_n_neg_c, lnch_d_neg_c;
  logic [63:0] lnch_n_val_c, lnch_d_val_c;
  logic [63:0] lnch_n_neg_s0_u, lnch_n_abs_neg_c;
  logic [63:0] lnch_d_neg_s0_u, lnch_d_abs_neg_c;
  logic        lnch_nc0_u, lnch_nc1_u, lnch_dc0_u, lnch_dc1_u;
  logic [63:0] lnch_n_abs_c, lnch_d_abs_c;

  assign lnch_signed_c = (mdu_op_i == MDU_DIV) || (mdu_op_i == MDU_REM);
  assign lnch_rem_c    = (mdu_op_i == MDU_REM) || (mdu_op_i == MDU_REMU);
  assign lnch_n_val_c  = is_word32_i
                         ? (lnch_signed_c ? {{32{src1_i[31]}}, src1_i[31:0]} : {32'd0, src1_i[31:0]})
                         : src1_i;
  assign lnch_d_val_c  = is_word32_i
                         ? (lnch_signed_c ? {{32{src2_i[31]}}, src2_i[31:0]} : {32'd0, src2_i[31:0]})
                         : src2_i;
  assign lnch_n_neg_c  = lnch_signed_c && lnch_n_val_c[63];
  assign lnch_d_neg_c  = lnch_signed_c && lnch_d_val_c[63];

  vela_ks_adder #(.WIDTH(64)) u_div_nabs (
    .a_i     (~lnch_n_val_c),
    .b_i     (64'd0),
    .sum0_o  (lnch_n_neg_s0_u),
    .sum1_o  (lnch_n_abs_neg_c),
    .cout0_o (lnch_nc0_u),
    .cout1_o (lnch_nc1_u)
  );
  vela_ks_adder #(.WIDTH(64)) u_div_dabs (
    .a_i     (~lnch_d_val_c),
    .b_i     (64'd0),
    .sum0_o  (lnch_d_neg_s0_u),
    .sum1_o  (lnch_d_abs_neg_c),
    .cout0_o (lnch_dc0_u),
    .cout1_o (lnch_dc1_u)
  );
  assign lnch_n_abs_c = lnch_n_neg_c ? lnch_n_abs_neg_c : lnch_n_val_c;
  assign lnch_d_abs_c = lnch_d_neg_c ? lnch_d_abs_neg_c : lnch_d_val_c;

  // 2b. DIV_NORM: Parallel KS compare (|N| < |D|), 3*D precompute, and O(log2 64) CLZ + shift
  logic [63:0] norm_cmp_s0_u, norm_cmp_s1_u;
  logic        norm_cmp_c0_u, norm_ge_c;
  logic        norm_lt_c;
  vela_ks_adder #(.WIDTH(64)) u_div_norm_cmp (
    .a_i     (div_quot_q),
    .b_i     (~div_divisor_q),
    .sum0_o  (norm_cmp_s0_u),
    .sum1_o  (norm_cmp_s1_u),
    .cout0_o (norm_cmp_c0_u),
    .cout1_o (norm_ge_c)
  );
  assign norm_lt_c = ~norm_ge_c;

  logic [65:0] norm_3d_c, norm_3d_s1_u;
  logic        norm_3d_c0_u, norm_3d_c1_u;
  vela_ks_adder #(.WIDTH(66)) u_div_3d (
    .a_i     ({2'b00, div_divisor_q}),
    .b_i     ({1'b0, div_divisor_q, 1'b0}),
    .sum0_o  (norm_3d_c),
    .sum1_o  (norm_3d_s1_u),
    .cout0_o (norm_3d_c0_u),
    .cout1_o (norm_3d_c1_u)
  );

  logic [4:0]  norm_clz_hi_c;
  logic [63:0] norm_shifted_c;
  always_comb begin
    logic [31:0] s1;
    logic [15:0] s2;
    logic [7:0]  s3;
    /* verilator lint_off UNUSED */
    logic [3:0]  s4;
    /* verilator lint_on UNUSED */
    logic [5:0]  skip_even;
    norm_clz_hi_c[4] = ~(|div_quot_q[63:32]);
    s1               = norm_clz_hi_c[4] ? div_quot_q[31:0] : div_quot_q[63:32];
    norm_clz_hi_c[3] = ~(|s1[31:16]);
    s2               = norm_clz_hi_c[3] ? s1[15:0]         : s1[31:16];
    norm_clz_hi_c[2] = ~(|s2[15:8]);
    s3               = norm_clz_hi_c[2] ? s2[7:0]          : s2[15:8];
    norm_clz_hi_c[1] = ~(|s3[7:4]);
    s4               = norm_clz_hi_c[1] ? s3[3:0]          : s3[7:4];
    norm_clz_hi_c[0] = ~(|s4[3:2]);
    skip_even        = {norm_clz_hi_c, 1'b0};
    norm_shifted_c   = div_quot_q << skip_even;
  end

  // 2c. DIV_RUN: Parallel Radix-4 (1D / 2D / 3D) 66-bit Kogge-Stone Trial Subtractors
  //     Zero serial subtractor dependency between the 2 quotient bits per cycle!
  logic [65:0] sh_rem2_c;
  logic [65:0] sub1_s0_u, sub1_diff_c;
  logic [65:0] sub2_s0_u, sub2_diff_c;
  logic [65:0] sub3_s0_u, sub3_diff_c;
  logic        sub1_c0_u, sub1_ge_c;
  logic        sub2_c0_u, sub2_ge_c;
  logic        sub3_c0_u, sub3_ge_c;
  logic [63:0] step_rem_nxt_c;
  logic [63:0] step_quot_nxt_c;

  assign sh_rem2_c = {div_rem_q[63:0], div_quot_q[63:62]};

  vela_ks_adder #(.WIDTH(66)) u_div_sub1 (
    .a_i     (sh_rem2_c),
    .b_i     (~{2'b00, div_divisor_q}),
    .sum0_o  (sub1_s0_u),
    .sum1_o  (sub1_diff_c),
    .cout0_o (sub1_c0_u),
    .cout1_o (sub1_ge_c)
  );
  vela_ks_adder #(.WIDTH(66)) u_div_sub2 (
    .a_i     (sh_rem2_c),
    .b_i     (~{1'b0, div_divisor_q, 1'b0}),
    .sum0_o  (sub2_s0_u),
    .sum1_o  (sub2_diff_c),
    .cout0_o (sub2_c0_u),
    .cout1_o (sub2_ge_c)
  );
  vela_ks_adder #(.WIDTH(66)) u_div_sub3 (
    .a_i     (sh_rem2_c),
    .b_i     (~div_3d_q),
    .sum0_o  (sub3_s0_u),
    .sum1_o  (sub3_diff_c),
    .cout0_o (sub3_c0_u),
    .cout1_o (sub3_ge_c)
  );

  always_comb begin
    if (sub3_ge_c) begin
      step_rem_nxt_c  = sub3_diff_c[63:0];
      step_quot_nxt_c = {div_quot_q[61:0], 2'b11};
    end else if (sub2_ge_c) begin
      step_rem_nxt_c  = sub2_diff_c[63:0];
      step_quot_nxt_c = {div_quot_q[61:0], 2'b10};
    end else if (sub1_ge_c) begin
      step_rem_nxt_c  = sub1_diff_c[63:0];
      step_quot_nxt_c = {div_quot_q[61:0], 2'b01};
    end else begin
      step_rem_nxt_c  = sh_rem2_c[63:0];
      step_quot_nxt_c = {div_quot_q[61:0], 2'b00};
    end
  end

  // 2d. DIV_DONE Final Sign Correction (1 shared 64-bit KS adder)
  logic        div_is_rem_c;
  logic [63:0] div_mag_c, div_neg_s0_u, div_neg_c;
  logic        div_neg_c0_u, div_neg_c1_u;
  logic [VELA_XLEN-1:0] div_final_res_c;

  assign div_is_rem_c = (div_op_q == MDU_REM) || (div_op_q == MDU_REMU);
  assign div_mag_c    = div_is_rem_c ? div_rem_q : div_quot_q;

  vela_ks_adder #(.WIDTH(64)) u_div_final_neg (
    .a_i     (~div_mag_c),
    .b_i     (64'd0),
    .sum0_o  (div_neg_s0_u),
    .sum1_o  (div_neg_c),
    .cout0_o (div_neg_c0_u),
    .cout1_o (div_neg_c1_u)
  );

  always_comb begin
    logic        do_neg;
    logic [63:0] raw_out;
    do_neg = div_is_rem_c ? div_r_neg_q : div_q_neg_q;
    if (div_special_q) begin
      raw_out = div_special_res_q;
    end else begin
      raw_out = do_neg ? div_neg_c : div_mag_c;
    end
    div_final_res_c = div_w32_q ? {{32{raw_out[31]}}, raw_out[31:0]} : raw_out;
  end

  // --------------------------------------------------------------------------
  // 3. Branch Kill / Mask Clear Helpers & Control Registers
  // --------------------------------------------------------------------------
  assign mul_s2_killed = br_kill_i && ((mul_s2_bmask_q & br_kill_mask_i) != {VELA_BR_MASK_W{1'b0}});
  assign div_killed    = br_kill_i && ((div_bmask_q    & br_kill_mask_i) != {VELA_BR_MASK_W{1'b0}});

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mul_s1_v_q     <= 1'b0;
      mul_s1_bmask_q <= {VELA_BR_MASK_W{1'b0}};
      mul_out_v_q    <= 1'b0;
      div_st_q       <= DIV_IDLE;
      div_bmask_q    <= {VELA_BR_MASK_W{1'b0}};
    end else if (flush_i) begin
      mul_s1_v_q     <= 1'b0;
      mul_s1_bmask_q <= {VELA_BR_MASK_W{1'b0}};
      mul_out_v_q    <= 1'b0;
      div_st_q       <= DIV_IDLE;
      div_bmask_q    <= {VELA_BR_MASK_W{1'b0}};
    end else begin
      // Final MUL output stage (from S2 if PIPE3=1, else from S1)
      if (CFG_MUL_PIPE3) begin
        mul_out_v_q <= mul_s2_v_q && !mul_s2_killed;
      end else begin
        mul_out_v_q <= mul_s1_v_q && !mul_s1_killed;
      end

      // Stage 1 of MUL
      if (req_valid_i && req_ready_o && is_mul_req &&
          !(br_kill_i && ((br_dep_mask_i & br_kill_mask_i) != {VELA_BR_MASK_W{1'b0}}))) begin
        mul_s1_v_q     <= 1'b1;
        mul_s1_bmask_q <= upd_bmask(br_dep_mask_i);
      end else begin
        mul_s1_v_q     <= 1'b0;
      end

      // Divider FSM
      case (div_st_q)
        DIV_IDLE: begin
          if (req_valid_i && req_ready_o && is_div_req &&
              !(br_kill_i && ((br_dep_mask_i & br_kill_mask_i) != {VELA_BR_MASK_W{1'b0}}))) begin
            logic lnch_div0, lnch_ovf64, lnch_ovf32;
            lnch_div0  = (lnch_d_val_c == 64'd0);
            lnch_ovf64 = lnch_signed_c && !is_word32_i &&
                         (lnch_n_val_c == 64'h8000_0000_0000_0000) && (lnch_d_val_c == 64'hFFFF_FFFF_FFFF_FFFF);
            lnch_ovf32 = lnch_signed_c && is_word32_i &&
                         (src1_i[31:0] == 32'h8000_0000) && (src2_i[31:0] == 32'hFFFF_FFFF);
            div_bmask_q <= upd_bmask(br_dep_mask_i);
            div_st_q    <= (lnch_div0 || lnch_ovf64 || lnch_ovf32) ? DIV_DONE : DIV_NORM;
          end
        end
        DIV_NORM: begin
          if (div_killed) begin
            div_st_q <= DIV_IDLE;
          end else begin
            div_bmask_q <= upd_bmask(div_bmask_q);
            if (CFG_DIV_EARLY_OUT && norm_lt_c) begin
              div_st_q <= DIV_DONE;
            end else begin
              div_st_q <= DIV_RUN;
            end
          end
        end
        DIV_RUN: begin
          if (div_killed) begin
            div_st_q <= DIV_IDLE;
          end else begin
            div_bmask_q <= upd_bmask(div_bmask_q);
            if (div_cnt_q == 6'd0) begin
              div_st_q <= DIV_DONE;
            end
          end
        end
        DIV_DONE: begin
          if (div_killed) begin
            div_st_q <= DIV_IDLE;
          end else if (!mul_out_v_q && !wb_block_i) begin
            div_st_q <= DIV_IDLE;
          end else begin
            div_bmask_q <= upd_bmask(div_bmask_q);
          end
        end
        default: div_st_q <= DIV_IDLE;
      endcase
    end
  end

  // --------------------------------------------------------------------------
  // 4. Unreset Payload Datapath Registers (Compact compact DFFs)
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i) begin
    // MUL S1
    if (req_valid_i && req_ready_o && is_mul_req) begin
      mul_s1_op_q   <= mdu_op_i;
      mul_s1_w32_q  <= is_word32_i;
      mul_s1_rob_q  <= rob_idx_i;
      mul_s1_pd_q   <= pd_i;
      mul_s1_rden_q <= rd_en_i;
      for (int r = 0; r < BOOTH_NOUT; r++) begin
        mul_s1_rows_q[r] <= booth_rows_c[r*BOOTH_PW +: 128];
      end
      mul_s1_cs_q <= mul_corr_s_c;
      mul_s1_cc_q <= mul_corr_c_c;
    end

    // MUL Final Output
    if (cpa_en_c) begin
      mul_out_rob_q  <= cpa_rob_c;
      mul_out_pd_q   <= cpa_pd_c;
      mul_out_rden_q <= cpa_rden_c;
      mul_out_res_q  <= mul_final_res_c;
    end

    // DIV Datapath
    if ((div_st_q == DIV_IDLE) && req_valid_i && req_ready_o && is_div_req) begin
      div_op_q      <= mdu_op_i;
      div_w32_q     <= is_word32_i;
      div_rob_q     <= rob_idx_i;
      div_pd_q      <= pd_i;
      div_rden_q    <= rd_en_i;
      div_q_neg_q   <= lnch_n_neg_c ^ lnch_d_neg_c;
      div_r_neg_q   <= lnch_n_neg_c;
      div_n_raw_q   <= lnch_n_val_c;
      div_rem_q     <= 64'd0;
      div_divisor_q <= lnch_d_abs_c;

      if (lnch_d_val_c == 64'd0) begin
        div_special_q     <= 1'b1;
        div_special_res_q <= lnch_rem_c ? lnch_n_val_c : 64'hFFFF_FFFF_FFFF_FFFF;
        div_quot_q        <= 64'd0;
      end else if (lnch_signed_c && !is_word32_i &&
                   (lnch_n_val_c == 64'h8000_0000_0000_0000) && (lnch_d_val_c == 64'hFFFF_FFFF_FFFF_FFFF)) begin
        div_special_q     <= 1'b1;
        div_special_res_q <= lnch_rem_c ? 64'd0 : 64'h8000_0000_0000_0000;
        div_quot_q        <= 64'd0;
      end else if (lnch_signed_c && is_word32_i &&
                   (src1_i[31:0] == 32'h8000_0000) && (src2_i[31:0] == 32'hFFFF_FFFF)) begin
        div_special_q     <= 1'b1;
        div_special_res_q <= lnch_rem_c ? 64'd0 : 64'hFFFF_FFFF_8000_0000;
        div_quot_q        <= 64'd0;
      end else begin
        div_special_q     <= 1'b0;
        div_quot_q        <= lnch_n_abs_c;
      end
    end else if (div_st_q == DIV_NORM) begin
      div_3d_q <= norm_3d_c;
      if (CFG_DIV_EARLY_OUT && norm_lt_c) begin
        div_special_q     <= 1'b1;
        div_special_res_q <= div_is_rem_c ? div_n_raw_q : 64'd0;
        div_quot_q        <= 64'd0;
        div_cnt_q         <= 6'd0;
      end else if (CFG_DIV_EARLY_OUT) begin
        div_quot_q <= norm_shifted_c;
        div_cnt_q  <= 6'd31 - {1'b0, norm_clz_hi_c};
      end else if (div_w32_q) begin
        div_quot_q <= {div_quot_q[31:0], 32'd0};
        div_cnt_q  <= 6'd15;
      end else begin
        div_cnt_q  <= 6'd31;
      end
    end else if (div_st_q == DIV_RUN) begin
      div_rem_q  <= step_rem_nxt_c;
      div_quot_q <= step_quot_nxt_c;
      if (div_cnt_q != 6'd0) begin
        div_cnt_q <= div_cnt_q - 6'd1;
      end
    end
  end

  // Writeback mux (MUL output has priority over DIV DONE, DIV holds cleanly if colliding)
  always_comb begin
    if (mul_out_v_q) begin
      rsp_valid_o   = 1'b1;
      rsp_rob_idx_o = mul_out_rob_q;
      rsp_pd_o      = mul_out_pd_q;
      rsp_rd_en_o   = mul_out_rden_q;
      rsp_data_o    = mul_out_res_q;
    end else if ((div_st_q == DIV_DONE) && !div_killed && !wb_block_i) begin
      rsp_valid_o   = 1'b1;
      rsp_rob_idx_o = div_rob_q;
      rsp_pd_o      = div_pd_q;
      rsp_rd_en_o   = div_rden_q;
      rsp_data_o    = div_final_res_c;
    end else begin
      rsp_valid_o   = 1'b0;
      rsp_rob_idx_o = {VELA_ROB_W{1'b0}};
      rsp_pd_o      = {VELA_PRF_W{1'b0}};
      rsp_rd_en_o   = 1'b0;
      rsp_data_o    = {VELA_XLEN{1'b0}};
    end
  end

  wire unused_mdu_ok = CFG_MUL_BALANCED ^ (^booth_rows_c) ^ (^mul_lo_sum1_unused) ^
                       mul_lo_cout1_unused ^ mul_hi_cout0_unused ^ mul_hi_cout1_unused ^
                       (^lnch_n_neg_s0_u) ^ (^lnch_d_neg_s0_u) ^ lnch_nc0_u ^ lnch_nc1_u ^
                       lnch_dc0_u ^ lnch_dc1_u ^ (^norm_cmp_s0_u) ^ (^norm_cmp_s1_u) ^
                       norm_cmp_c0_u ^ (^norm_3d_s1_u) ^ norm_3d_c0_u ^ norm_3d_c1_u ^
                       (^sub1_s0_u) ^ (^sub1_diff_c[65:64]) ^ sub1_c0_u ^
                       (^sub2_s0_u) ^ (^sub2_diff_c[65:64]) ^ sub2_c0_u ^
                       (^sub3_s0_u) ^ (^sub3_diff_c[65:64]) ^ sub3_c0_u ^
                       (^sh_rem2_c[65:64]) ^ (^div_neg_s0_u) ^ div_neg_c0_u ^ div_neg_c1_u ^
                       (^mul_s2_bmask_q) ^ mul_corr_maj_c[63];
endmodule

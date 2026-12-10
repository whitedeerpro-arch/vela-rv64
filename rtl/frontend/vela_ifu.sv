// SPDX-License-Identifier: MIT
// Vela-RV64 Superscalar 16-Byte Instruction Fetch Unit (IFU)
// Fetches 128-bit (16B) aligned lines from I-Mem/I$, handles mixed 16-bit RVC &
// 32-bit instructions including cross-16B-boundary 32-bit instructions (both
// fall-through spill and predicted-taken straddle), and emits up to ENQ_W (4 or 8)
// compacted instructions/cycle into the Instruction Buffer using a parallel-prefix
// halfword boundary scanner.
//
// Architectural Ablation Parameters:
//   CFG_IFU_PIPE = 1: Back-to-back 1-cycle/16B pipelined scan-on-return
//   CFG_IFU_PIPE = 0: Baseline 2-cycle/16B IF_WAIT_LINE -> IF_SCAN
//   ENQ_W        = 8: Full 16B RVC line (up to 8 insns) drained in 1 cycle
//   ENQ_W        = 4: 4 insns/cycle (dense RVC 16B line requires 2 scan cycles)

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_ifu #(
  parameter bit CFG_IFU_PIPE        = 1'b1,
  parameter int ENQ_W               = VELA_FETCH_W,
  parameter int IBUF_PTR_W          = 4,
  parameter bit CFG_UNALIGNED_FETCH = 1'b0
) (
  input  logic                                clk_i,
  input  logic                                rst_ni,
  input  logic                                flush_i,
  input  logic                                br_mispred_i,

  // FTQ -> IFU
  input  logic                                ftq_req_valid_i,
  input  logic [VELA_FTQ_W-1:0]                 ftq_req_idx_i,
  input  ftq_ifu_req_t                        ftq_req_i,
  output logic                                ftq_req_pop_o,

  // M3 3-Stage Overriding BPU -> IFU in-place patch hook (zero I$ refetch, preserves spill)
  input  bpu_ovrd_t                           bpu_ovrd_i,
  input  bpu_s3_meta_t                        s3_meta_i,

  // M18 IFU Predecode Phantom-Branch Guard -> FTQ & BPU fast 1-cycle recovery
  output ifu_phantom_redir_t                  phantom_redir_o,

  // IFU -> 128-bit Instruction Memory / L1 I$ + I-TLB
  output logic                                imem_req_valid_o,
  output logic [VELA_XLEN-1:0]                  imem_req_addr_o,
  input  logic                                imem_req_ready_i,
  input  logic                                imem_rsp_valid_i,
  input  logic [127:0]                        imem_rsp_data_i,
  input  logic                                imem_rsp_err_i,
  input  logic [4:0]                          imem_rsp_exc_code_i,
  input  logic [VELA_GPA_W-3:0]                 imem_rsp_exc_tval2_i,

  // IFU -> IBuffer (up to ENQ_W compacted packets/cycle)
  input  logic [IBUF_PTR_W:0]                 ibuf_free_i,
  output if_ibuf_pkt_t [ENQ_W-1:0]            ibuf_pkt_o
);
  localparam int ENQ_IDX_W = (ENQ_W > 4) ? 3 : 2;

  typedef enum logic [1:0] {
    IF_IDLE      = 2'd0,
    IF_WAIT_LINE = 2'd1,
    IF_SCAN      = 2'd2,
    IF_STRADDLE  = 2'd3  // Fetching hi16 of a predicted-taken 32b insn at hw7
  } if_state_e;

  if_state_e               st_q;
  logic [VELA_FTQ_W-1:0]     cur_ftq_idx_q;
  ftq_ifu_req_t            cur_req_q;
  logic [127:0]            line_q;
  logic                    line_err_q;
  logic [4:0]              line_exc_code_q;
  logic [VELA_GPA_W-3:0]     line_exc_tval2_q;
  logic [3:0]              pos_q;      // Current halfword position in 16B line (0..8)
  logic [3:0]              end_pos_q;  // Exclusive stop halfword position in 16B line (1..8)
  logic                    check_phantom_q; // 1 = verify pred_taken CFI on first scan of current block

  // Sequential cross-16B-boundary 32-bit instruction spill state
  logic                    spill_valid_q;
  logic [15:0]             spill_lo16_q;
  logic [VELA_FTQ_W-1:0]     spill_ftq_idx_q;
  logic [VELA_FETCH_OFF_W-1:0] spill_ftq_off_q;
  logic                    spill_err_q;
  logic [4:0]              spill_exc_code_q;
  logic [VELA_GPA_W-3:0]     spill_exc_tval2_q;

  // Straddle hi16 response buffer (prevents dropping 1-cycle I$ rsp when IBuf is full!)
  logic                    strad_rsp_valid_q;
  logic [15:0]             strad_hi16_q;
  logic                    strad_err_q;
  logic [4:0]              strad_exc_code_q;
  logic [VELA_GPA_W-3:0]     strad_exc_tval2_q;
  logic                    strad_have_rsp_c;
  logic [15:0]             strad_hi16_c;
  logic                    strad_err_c;
  logic [4:0]              strad_exc_code_c;
  logic [VELA_GPA_W-3:0]     strad_exc_tval2_c;

  assign strad_have_rsp_c  = strad_rsp_valid_q || imem_rsp_valid_i;
  assign strad_hi16_c      = strad_rsp_valid_q ? strad_hi16_q      : imem_rsp_data_i[15:0];
  assign strad_err_c       = strad_rsp_valid_q ? strad_err_q       : imem_rsp_err_i;
  assign strad_exc_code_c  = strad_rsp_valid_q ? strad_exc_code_q  : imem_rsp_exc_code_i;
  assign strad_exc_tval2_c = strad_rsp_valid_q ? strad_exc_tval2_q : imem_rsp_exc_tval2_i;

  function automatic logic [3:0] calc_rem_hw(input logic [4:0] p_lo5);
    if (CFG_UNALIGNED_FETCH) begin
      if (p_lo5 == 5'd23)      calc_rem_hw = 4'd7;
      else if (p_lo5 <= 5'd24) calc_rem_hw = 4'd8;
      else                     calc_rem_hw = 4'd0 - p_lo5[3:0];
    end else begin
      calc_rem_hw = 4'd8 - {1'b0, p_lo5[2:0]};
    end
  endfunction

  // Compute start/end halfword bounds for a newly returned line
  logic [3:0] cur_blk_lim_c;
  logic [3:0] cur_last_hw_c;
  logic [3:0] wait_start_pos_c;
  logic [3:0] wait_end_pos_c;
  assign cur_blk_lim_c = CFG_UNALIGNED_FETCH ? calc_rem_hw(cur_req_q.start_pc[4:0]) : 4'd8;
  assign cur_last_hw_c = cur_blk_lim_c - 4'd1;

  always_comb begin
    logic [3:0] cfi_end;
    wait_start_pos_c = CFG_UNALIGNED_FETCH ? 4'd0 : {1'b0, cur_req_q.start_pc[2:0]};
    if (cur_req_q.pred_taken) begin
      cfi_end        = wait_start_pos_c + {1'b0, cur_req_q.cfi_offset} +
                       (cur_req_q.cfi_is_rvc ? 4'd1 : 4'd2);
      wait_end_pos_c = (cfi_end > cur_blk_lim_c) ? cur_blk_lim_c : cfi_end;
    end else begin
      wait_end_pos_c = cur_blk_lim_c;
    end
  end

  // M3 S3 in-place override detection for the currently in-flight IF_WAIT_LINE block
  logic         ovrd_hit_cur_c;
  logic         s3_meta_hit_cur_c;
  ftq_ifu_req_t ovrd_req_c;
  logic [3:0]   ovrd_end_pos_c;
  logic         eff_low_conf_c;

  assign ovrd_hit_cur_c    = bpu_ovrd_i.valid && bpu_ovrd_i.is_s3 &&
                             (st_q == IF_WAIT_LINE) && (cur_ftq_idx_q == bpu_ovrd_i.ftq_idx);
  assign s3_meta_hit_cur_c = s3_meta_i.valid &&
                             (st_q == IF_WAIT_LINE) && (cur_ftq_idx_q == s3_meta_i.ftq_idx);
  assign eff_low_conf_c    = s3_meta_hit_cur_c ? s3_meta_i.low_conf : cur_req_q.cfi_low_conf;

  always_comb begin
    logic [3:0] ov_cfi_end;
    logic [3:0] ov_blk_lim;
    logic [3:0] ov_start_pos;
    ovrd_req_c.start_pc     = bpu_ovrd_i.pred.start_pc;
    ovrd_req_c.cfi_valid    = bpu_ovrd_i.pred.slots[0].valid;
    ovrd_req_c.cfi_offset   = bpu_ovrd_i.pred.slots[0].offset;
    ovrd_req_c.cfi_is_rvc   = bpu_ovrd_i.pred.slots[0].is_rvc;
    ovrd_req_c.pred_taken   = bpu_ovrd_i.pred.taken_any;
    ovrd_req_c.cfi_low_conf = bpu_ovrd_i.pred.low_conf;
    ovrd_req_c.ras_top_val  = bpu_ovrd_i.pred.ras_top_val;

    ov_blk_lim   = CFG_UNALIGNED_FETCH ? calc_rem_hw(ovrd_req_c.start_pc[4:0]) : 4'd8;
    ov_start_pos = CFG_UNALIGNED_FETCH ? 4'd0 : {1'b0, ovrd_req_c.start_pc[2:0]};
    if (ovrd_req_c.pred_taken) begin
      ov_cfi_end     = ov_start_pos + {1'b0, ovrd_req_c.cfi_offset} +
                       (ovrd_req_c.cfi_is_rvc ? 4'd1 : 4'd2);
      ovrd_end_pos_c = (ov_cfi_end > ov_blk_lim) ? ov_blk_lim : ov_cfi_end;
    end else begin
      ovrd_end_pos_c = ov_blk_lim;
    end
  end

  // Active scan window: bypass directly on imem_rsp_valid_i when CFG_IFU_PIPE == 1 (inhibited on S3 override)
  logic        pipe_bypass_scan_c;
  logic        scan_active_c;
  logic [127:0] active_line_c;
  logic        active_err_c;
  logic [4:0]  active_exc_code_c;
  logic [3:0]  active_pos_c;
  logic [3:0]  active_end_pos_c;

  assign pipe_bypass_scan_c = CFG_IFU_PIPE && (st_q == IF_WAIT_LINE) && imem_rsp_valid_i && !ovrd_hit_cur_c;
  assign scan_active_c      = (st_q == IF_SCAN) || pipe_bypass_scan_c;
  assign active_line_c      = pipe_bypass_scan_c ? imem_rsp_data_i     : line_q;
  assign active_err_c       = pipe_bypass_scan_c ? imem_rsp_err_i      : line_err_q;
  assign active_exc_code_c  = pipe_bypass_scan_c ? imem_rsp_exc_code_i  : line_exc_code_q;
  logic [VELA_GPA_W-3:0] active_exc_tval2_c;
  assign active_exc_tval2_c = pipe_bypass_scan_c ? imem_rsp_exc_tval2_i : line_exc_tval2_q;
  assign active_pos_c       = pipe_bypass_scan_c ? wait_start_pos_c    : pos_q;
  assign active_end_pos_c   = (spill_valid_q && ((pipe_bypass_scan_c ? wait_end_pos_c : end_pos_q) < 4'd2))
                              ? cur_blk_lim_c
                              : (pipe_bypass_scan_c ? wait_end_pos_c : end_pos_q);

  // Combinational parallel-prefix ENQ_W-wide scanner over current 16B line
  if_ibuf_pkt_t [ENQ_W-1:0] scan_pkts_c;
  logic [3:0]               next_pos_c;
  logic                     block_done_c;
  logic                     need_spill_save_c;
  logic                     need_straddle_fetch_c;
  logic                     consumed_spill_c;
  logic                     phantom_hit_c;

  logic [VELA_XLEN-1:0]    aligned_ftq_addr;
  logic [VELA_PC_HW_W-1:0] cur_fall_hw_c;
  logic [VELA_XLEN-1:0]    straddle_next_addr;

  assign cur_fall_hw_c      = cur_req_q.start_pc + {{(VELA_PC_HW_W-4){1'b0}}, calc_rem_hw(cur_req_q.start_pc[4:0])};
  assign aligned_ftq_addr   = CFG_UNALIGNED_FETCH
                              ? {{(VELA_XLEN-VELA_VADDR_W){ftq_req_i.start_pc[VELA_PC_HW_W-1]}}, ftq_req_i.start_pc, 1'b0}
                              : {{(VELA_XLEN-VELA_VADDR_W){ftq_req_i.start_pc[VELA_PC_HW_W-1]}},
                                 ftq_req_i.start_pc[VELA_PC_HW_W-1:3], 4'b0000};
  assign straddle_next_addr = {{(VELA_XLEN-VELA_VADDR_W){cur_fall_hw_c[VELA_PC_HW_W-1]}}, cur_fall_hw_c, 1'b0};

  // Can we emit a full ENQ_W scan burst into IBuf this cycle?
  logic ibuf_can_accept;
  assign ibuf_can_accept = (ibuf_free_i >= ENQ_W[IBUF_PTR_W:0]);

  always_comb begin
    logic [3:0]  first_hw;
    logic        sp_v;
    logic [2:0]  start_hw;
    logic [7:0]  hw_is_32b;
    logic [7:0]  hw_is_cfi;
    logic [7:0]  hw_is_real_cfi;
    logic [7:0]  hw_start;
    logic [7:0]  hw_after_cfi;
    logic [7:0]  hw_emit;
    logic [3:0]  cfi_abs_h;
    logic        cfi_in_blk;
    logic        cfi_is_valid_start;
    logic        cfi_is_real;
    logic        cfi_len_ok;
    logic [3:0]  hw_rank_0, hw_rank_1, hw_rank_2, hw_rank_3;
    logic [3:0]  hw_rank_4, hw_rank_5, hw_rank_6, hw_rank_7;
    logic [3:0]  rank_cnt;
    logic        found_overflow;
    logic [3:0]  overflow_pos;
    logic [3:0]  last_end_pos;

    for (int i = 0; i < ENQ_W; i++) begin
      scan_pkts_c[i] = '0;
    end
    sp_v                  = spill_valid_q;
    start_hw              = cur_req_q.start_pc[2:0];
    first_hw              = sp_v ? 4'd1 : active_pos_c;
    block_done_c          = 1'b0;
    need_spill_save_c     = 1'b0;
    need_straddle_fetch_c = 1'b0;
    consumed_spill_c      = 1'b0;
    phantom_hit_c         = 1'b0;
    next_pos_c            = active_pos_c;

    // Step 1: Constant-slice per-halfword length, predicted CFI, and exact RV64GC CFI predecode
    for (int h = 0; h < 8; h++) begin
      logic [15:0] hw_bits;
      logic [2:0]  rel_off_h;
      logic        is_32b_cfi;
      logic        is_16b_cfi;
      hw_bits        = active_line_c[{h[2:0], 4'b0000} +: 16];
      hw_is_32b[h]   = (hw_bits[1:0] == 2'b11);
      rel_off_h      = CFG_UNALIGNED_FETCH ? h[2:0] : (h[2:0] - start_hw);
      hw_is_cfi[h]   = cur_req_q.pred_taken && (rel_off_h == cur_req_q.cfi_offset);

      is_32b_cfi     = (hw_bits[1:0] == 2'b11) &&
                       ((hw_bits[6:0] == 7'b1101111) || // JAL
                        ((hw_bits[6:0] == 7'b1100111) && (hw_bits[14:12] == 3'b000)) || // JALR
                        ((hw_bits[6:0] == 7'b1100011) && (hw_bits[14:12] != 3'b010) && (hw_bits[14:12] != 3'b011))); // BRANCH
      is_16b_cfi     = ((hw_bits[1:0] == 2'b01) &&
                        ((hw_bits[15:13] == 3'b101) || (hw_bits[15:13] == 3'b110) || (hw_bits[15:13] == 3'b111))) || // C.J / C.BEQZ / C.BNEZ (RV64C)
                       ((hw_bits[1:0] == 2'b10) && (hw_bits[15:13] == 3'b100) &&
                        (hw_bits[6:2] == 5'd0) && (hw_bits[11:7] != 5'd0)); // C.JR / C.JALR (excl. C.EBREAK)
      hw_is_real_cfi[h] = is_32b_cfi || is_16b_cfi;
    end

    // Step 2: 1-bit parallel-prefix instruction boundary start-mask (7 AOI gates)
    hw_start     = 8'd0;
    hw_after_cfi = 8'd0;
    for (int h = 0; h < 8; h++) begin
      logic in_range;
      in_range = (h[3:0] >= first_hw) && (h[3:0] < active_end_pos_c);
      if (h == 0) begin
        hw_after_cfi[0] = 1'b0;
        hw_start[0]     = in_range && (first_hw == 4'd0);
      end else begin
        hw_after_cfi[h] = hw_after_cfi[h-1] || (hw_start[h-1] && hw_is_cfi[h-1]);
        if (!in_range || hw_after_cfi[h]) begin
          hw_start[h] = 1'b0;
        end else if (h[3:0] == first_hw) begin
          hw_start[h] = 1'b1;
        end else begin
          hw_start[h] = !(hw_start[h-1] && hw_is_32b[h-1]);
        end
      end
    end

    // Step 2A: M18 Phantom-Branch Predecode Guard (catches partial-tag FTB/uFTB false hits!)
    cfi_abs_h          = CFG_UNALIGNED_FETCH
                         ? {1'b0, cur_req_q.cfi_offset}
                         : ({1'b0, start_hw} + {1'b0, cur_req_q.cfi_offset});
    cfi_in_blk         = (cfi_abs_h < cur_blk_lim_c) && (cfi_abs_h >= first_hw);
    cfi_is_valid_start = cfi_in_blk && hw_start[cfi_abs_h[2:0]];
    cfi_is_real        = cfi_in_blk && hw_is_real_cfi[cfi_abs_h[2:0]];
    cfi_len_ok         = cfi_in_blk && ((!hw_is_32b[cfi_abs_h[2:0]]) == cur_req_q.cfi_is_rvc);
    phantom_hit_c      = check_phantom_q && scan_active_c && !flush_i && !br_mispred_i &&
                         cur_req_q.pred_taken && !active_err_c &&
                         !(cfi_is_valid_start && cfi_is_real && cfi_len_ok);

    // Step 2B: Parallel prefix rank per halfword (no dynamic array writes -> fast tooling!)
    hw_rank_0 = sp_v ? 4'd1 : 4'd0;
    hw_rank_1 = hw_rank_0 + {3'd0, hw_start[0]};
    hw_rank_2 = hw_rank_1 + {3'd0, hw_start[1]};
    hw_rank_3 = hw_rank_2 + {3'd0, hw_start[2]};
    hw_rank_4 = hw_rank_3 + {3'd0, hw_start[3]};
    hw_rank_5 = hw_rank_4 + {3'd0, hw_start[4]};
    hw_rank_6 = hw_rank_5 + {3'd0, hw_start[5]};
    hw_rank_7 = hw_rank_6 + {3'd0, hw_start[6]};

    hw_emit        = 8'd0;
    rank_cnt       = sp_v ? 4'd1 : 4'd0;
    found_overflow = 1'b0;
    overflow_pos   = active_pos_c;
    last_end_pos   = first_hw;

    if (scan_active_c && ibuf_can_accept && !flush_i && !br_mispred_i) begin
      if (sp_v) begin
        consumed_spill_c = 1'b1;
        last_end_pos     = 4'd1;
        if (4'd1 >= active_end_pos_c) begin
          block_done_c = 1'b1;
        end
      end else if (active_pos_c >= active_end_pos_c) begin
        block_done_c = 1'b1;
      end

      // Determine emitted halfwords, block completion, spill/straddle, and next_pos
      for (int h = 0; h < 8; h++) begin
        if (hw_start[h]) begin
          if (rank_cnt < ENQ_W[3:0]) begin
            if ((h[3:0] == cur_last_hw_c) && hw_is_32b[h]) begin
              if (hw_is_cfi[h]) begin
                need_straddle_fetch_c = 1'b1;
                last_end_pos          = cur_last_hw_c;
              end else begin
                need_spill_save_c = 1'b1;
                block_done_c      = 1'b1;
                last_end_pos      = cur_blk_lim_c;
              end
            end else begin
              logic [3:0] next_p_h;
              hw_emit[h]   = 1'b1;
              next_p_h     = hw_is_32b[h] ? (h[3:0] + 4'd2) : (h[3:0] + 4'd1);
              last_end_pos = next_p_h;
              if (hw_is_cfi[h] || (next_p_h >= active_end_pos_c)) begin
                block_done_c = 1'b1;
              end
              rank_cnt = rank_cnt + 4'd1;
            end
          end else if (!found_overflow) begin
            found_overflow = 1'b1;
            overflow_pos   = h[3:0];
          end
        end
      end

      // Step 3: 1-Level Parallel Gather per Fixed Output Slot s = 0..ENQ_W-1 (constant index!)
      for (int s = 0; s < ENQ_W; s++) begin
        if ((s == 0) && sp_v) begin
          scan_pkts_c[0].valid       = 1'b1;
          scan_pkts_c[0].inst        = {active_line_c[15:0], spill_lo16_q};
          scan_pkts_c[0].is_rvc      = 1'b0;
          scan_pkts_c[0].ftq_idx     = spill_ftq_idx_q;
          scan_pkts_c[0].ftq_offset  = spill_ftq_off_q;
          scan_pkts_c[0].is_ftq_end  = 1'b1;
          scan_pkts_c[0].pred_taken    = 1'b0;
          scan_pkts_c[0].pred_low_conf = 1'b0;
          scan_pkts_c[0].exc_valid   = spill_err_q || active_err_c;
          scan_pkts_c[0].exc_code    = spill_err_q ? spill_exc_code_q  : active_exc_code_c;
          scan_pkts_c[0].exc_tval2   = spill_err_q ? spill_exc_tval2_q : active_exc_tval2_c;
          scan_pkts_c[0].exc_hi_half = !spill_err_q && active_err_c;
        end else begin
          for (int h = 0; h < 8; h++) begin
            logic [3:0] rh;
            case (h)
              0: rh = hw_rank_0;
              1: rh = hw_rank_1;
              2: rh = hw_rank_2;
              3: rh = hw_rank_3;
              4: rh = hw_rank_4;
              5: rh = hw_rank_5;
              6: rh = hw_rank_6;
              default: rh = hw_rank_7;
            endcase
            if (hw_emit[h] && (rh == s[3:0])) begin
              logic [15:0] hw_lo_h, hw_hi_h;
              logic [3:0]  next_p_h;
              hw_lo_h  = active_line_c[{h[2:0], 4'b0000} +: 16];
              hw_hi_h  = (h < 7) ? active_line_c[{(h[2:0] + 3'd1), 4'b0000} +: 16] : 16'd0;
              next_p_h = hw_is_32b[h] ? (h[3:0] + 4'd2) : (h[3:0] + 4'd1);

              scan_pkts_c[s].valid       = 1'b1;
              scan_pkts_c[s].inst        = hw_is_32b[h] ? {hw_hi_h, hw_lo_h} : {16'd0, hw_lo_h};
              scan_pkts_c[s].is_rvc      = !hw_is_32b[h];
              scan_pkts_c[s].ftq_idx     = cur_ftq_idx_q;
              scan_pkts_c[s].ftq_offset  = CFG_UNALIGNED_FETCH ? h[2:0] : (h[2:0] - start_hw);
              scan_pkts_c[s].is_ftq_end  = hw_is_cfi[h] || (next_p_h >= active_end_pos_c);
              scan_pkts_c[s].pred_taken    = hw_is_cfi[h];
              scan_pkts_c[s].pred_low_conf = eff_low_conf_c;
              scan_pkts_c[s].exc_valid   = active_err_c;
              scan_pkts_c[s].exc_code    = active_exc_code_c;
              scan_pkts_c[s].exc_tval2   = active_exc_tval2_c;
              scan_pkts_c[s].exc_hi_half = 1'b0;
            end
          end
        end
      end

      next_pos_c = found_overflow ? overflow_pos : last_end_pos;

      // Late-stage parallel gating on phantom_hit_c (keeps 512b data muxes off phantom critical path!)
      if (phantom_hit_c) begin
        for (int s = 0; s < ENQ_W; s++) begin
          scan_pkts_c[s].valid = 1'b0;
        end
        block_done_c          = 1'b0;
        need_spill_save_c     = 1'b0;
        need_straddle_fetch_c = 1'b0;
        consumed_spill_c      = 1'b0;
      end
    end else if ((st_q == IF_STRADDLE) && strad_have_rsp_c && ibuf_can_accept &&
                 !flush_i && !br_mispred_i) begin
      // Complete predicted-taken straddling 32-bit instruction
      scan_pkts_c[0].valid       = 1'b1;
      scan_pkts_c[0].inst        = {strad_hi16_c, line_q[{cur_last_hw_c[2:0], 4'b0000} +: 16]};
      scan_pkts_c[0].is_rvc      = 1'b0;
      scan_pkts_c[0].ftq_idx     = cur_ftq_idx_q;
      scan_pkts_c[0].ftq_offset  = CFG_UNALIGNED_FETCH ? cur_last_hw_c[2:0] : (3'd7 - cur_req_q.start_pc[2:0]);
      scan_pkts_c[0].is_ftq_end  = 1'b1;
      scan_pkts_c[0].pred_taken    = 1'b1;
      scan_pkts_c[0].pred_low_conf = cur_req_q.cfi_low_conf;
      scan_pkts_c[0].exc_valid   = line_err_q || strad_err_c;
      scan_pkts_c[0].exc_code    = line_err_q ? line_exc_code_q  : strad_exc_code_c;
      scan_pkts_c[0].exc_tval2   = line_err_q ? line_exc_tval2_q : strad_exc_tval2_c;
      scan_pkts_c[0].exc_hi_half = !line_err_q && strad_err_c;
      block_done_c               = 1'b1;
    end
  end

  assign ibuf_pkt_o = scan_pkts_c;

  always_comb begin
    phantom_redir_o          = '0;
    phantom_redir_o.valid    = phantom_hit_c;
    phantom_redir_o.ftq_idx  = cur_ftq_idx_q;
    phantom_redir_o.start_pc = cur_req_q.start_pc;
    phantom_redir_o.fall_pc  = cur_fall_hw_c;
  end

  // Standard Valid/Ready handshake: imem_req_valid_o & imem_req_addr_o MUST NOT depend on imem_req_ready_i!
  logic want_new_ftq_c;
  logic launch_new_ftq;

  assign want_new_ftq_c  = !flush_i && !br_mispred_i && ftq_req_valid_i &&
                           ((st_q == IF_IDLE) ||
                            (scan_active_c && block_done_c && !need_straddle_fetch_c) ||
                            ((st_q == IF_STRADDLE) && strad_have_rsp_c && ibuf_can_accept));
  assign launch_new_ftq  = want_new_ftq_c && imem_req_ready_i;

  assign ftq_req_pop_o = launch_new_ftq;

  always_comb begin
    if (need_straddle_fetch_c) begin
      imem_req_valid_o = 1'b1;
      imem_req_addr_o  = straddle_next_addr;
    end else if (want_new_ftq_c) begin
      imem_req_valid_o = 1'b1;
      imem_req_addr_o  = aligned_ftq_addr;
    end else begin
      imem_req_valid_o = 1'b0;
      imem_req_addr_o  = 64'd0;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_q              <= IF_IDLE;
      spill_valid_q     <= 1'b0;
      strad_rsp_valid_q <= 1'b0;
      pos_q             <= 4'd0;
      end_pos_q         <= 4'd8;
      check_phantom_q   <= 1'b0;
    end else if (flush_i || br_mispred_i) begin
      st_q              <= IF_IDLE;
      spill_valid_q     <= 1'b0;
      strad_rsp_valid_q <= 1'b0;
      pos_q             <= 4'd0;
      end_pos_q         <= 4'd8;
      check_phantom_q   <= 1'b0;
    end else begin
      if (launch_new_ftq || ovrd_hit_cur_c) begin
        check_phantom_q <= 1'b1;
      end else if (scan_active_c) begin
        check_phantom_q <= 1'b0;
      end

      if (consumed_spill_c) begin
        spill_valid_q <= 1'b0;
      end
      if (need_spill_save_c) begin
        spill_valid_q <= 1'b1;
      end

      case (st_q)
        IF_IDLE: begin
          if (launch_new_ftq) begin
            st_q <= IF_WAIT_LINE;
          end
        end
        IF_WAIT_LINE: begin
          if (imem_rsp_valid_i) begin
            if (ovrd_hit_cur_c) begin
              // S3 overrode this block's CFI/taken on return cycle: latch line & scan next cycle with patched cur_req_q
              st_q      <= IF_SCAN;
              pos_q     <= wait_start_pos_c;
              end_pos_q <= ovrd_end_pos_c;
            end else if (phantom_hit_c) begin
              // M18 Phantom-Branch Guard: cancel pred_taken, redirect BPU/FTQ, re-scan full block next cycle
              st_q      <= IF_SCAN;
              pos_q     <= wait_start_pos_c;
              end_pos_q <= cur_blk_lim_c;
            end else if (CFG_IFU_PIPE && ibuf_can_accept) begin
              if (need_straddle_fetch_c) begin
                if (imem_req_ready_i) begin
                  st_q <= IF_STRADDLE;
                end else begin
                  st_q      <= IF_SCAN;
                  pos_q     <= next_pos_c;
                  end_pos_q <= wait_end_pos_c;
                end
              end else if (block_done_c) begin
                st_q <= launch_new_ftq ? IF_WAIT_LINE : IF_IDLE;
              end else begin
                st_q      <= IF_SCAN;
                pos_q     <= next_pos_c;
                end_pos_q <= wait_end_pos_c;
              end
            end else begin
              st_q      <= IF_SCAN;
              pos_q     <= wait_start_pos_c;
              end_pos_q <= wait_end_pos_c;
            end
          end
        end
        IF_SCAN: begin
          if (phantom_hit_c) begin
            pos_q     <= wait_start_pos_c;
            end_pos_q <= cur_blk_lim_c;
          end else if (need_straddle_fetch_c) begin
            if (imem_req_ready_i) begin
              st_q              <= IF_STRADDLE;
              strad_rsp_valid_q <= 1'b0;
            end else begin
              pos_q <= next_pos_c; // Advance to hw7 so earlier emitted insns are not duplicated
            end
          end else if (block_done_c) begin
            st_q <= launch_new_ftq ? IF_WAIT_LINE : IF_IDLE;
          end else if (ibuf_can_accept) begin
            pos_q <= next_pos_c;
          end
        end
        IF_STRADDLE: begin
          if (strad_have_rsp_c && ibuf_can_accept) begin
            strad_rsp_valid_q <= 1'b0;
            st_q              <= launch_new_ftq ? IF_WAIT_LINE : IF_IDLE;
          end else if (imem_rsp_valid_i) begin
            strad_rsp_valid_q <= 1'b1;
          end
        end
      endcase
    end
  end

  always_ff @(posedge clk_i) begin
    if (launch_new_ftq) begin
      cur_ftq_idx_q <= ftq_req_idx_i;
      cur_req_q     <= ftq_req_i;
    end else if (ovrd_hit_cur_c) begin
      cur_req_q     <= ovrd_req_c;
    end else if (phantom_hit_c) begin
      cur_req_q.pred_taken <= 1'b0;
      cur_req_q.cfi_valid  <= 1'b0;
    end else if (s3_meta_hit_cur_c) begin
      cur_req_q.cfi_low_conf <= s3_meta_i.low_conf;
    end
    if ((st_q == IF_WAIT_LINE) && imem_rsp_valid_i) begin
      line_q           <= imem_rsp_data_i;
      line_err_q       <= imem_rsp_err_i;
      line_exc_code_q  <= imem_rsp_exc_code_i;
      line_exc_tval2_q <= imem_rsp_exc_tval2_i;
    end
    if ((st_q == IF_STRADDLE) && imem_rsp_valid_i && !ibuf_can_accept) begin
      strad_hi16_q      <= imem_rsp_data_i[15:0];
      strad_err_q       <= imem_rsp_err_i;
      strad_exc_code_q  <= imem_rsp_exc_code_i;
      strad_exc_tval2_q <= imem_rsp_exc_tval2_i;
    end
    if (need_spill_save_c) begin
      spill_lo16_q      <= active_line_c[{cur_last_hw_c[2:0], 4'b0000} +: 16];
      spill_ftq_idx_q   <= cur_ftq_idx_q;
      spill_ftq_off_q   <= CFG_UNALIGNED_FETCH ? cur_last_hw_c[2:0] : (3'd7 - cur_req_q.start_pc[2:0]);
      spill_err_q       <= active_err_c;
      spill_exc_code_q  <= active_exc_code_c;
      spill_exc_tval2_q <= active_exc_tval2_c;
    end
  end

  wire unused_ifu_ok = (^cur_req_q) ^ (^bpu_ovrd_i) ^ (^s3_meta_i);
endmodule

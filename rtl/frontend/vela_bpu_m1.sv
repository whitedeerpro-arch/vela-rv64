// SPDX-License-Identifier: MIT
// Vela-RV64 M1 Baseline Branch Prediction Unit (BPU)
// Conforms strictly to bpu_pred_t / bpu_train_t contracts so M3 can drop in the
// 64 KB 3-Stage Overriding Frontier BPU (TAGE-MP-RUNLTS + 2-Slot FTB) seamlessly.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"

module vela_bpu_m1 (
  input  logic                  clk_i,
  input  logic                  rst_ni,
  input  logic                  flush_i,
  input  logic [VELA_XLEN-1:0]    flush_pc_i,
  input  br_redir_t             br_redir_i,
  input  bpu_train_t            train_i,

  input  logic                  ftq_ready_i,
  output bpu_pred_t             pred_o
);
  localparam int BTB_ENTRIES = 64;
  localparam int BTB_IDX_W   = 6;
  localparam int BIM_ENTRIES = 256;
  localparam int BIM_IDX_W   = 8;

  // Fetch PC register (halfword-aligned PC[38:1])
  logic [VELA_PC_HW_W-1:0] pc_q;

  // Lightweight M1 BTB + Bimodal + RAS
  logic [BTB_ENTRIES-1:0]                  btb_valid_q;
  logic [BTB_ENTRIES-1:0][VELA_PC_HW_W-1:0]  btb_tag_q;
  logic [BTB_ENTRIES-1:0][VELA_FETCH_OFF_W-1:0] btb_off_q;
  logic [BTB_ENTRIES-1:0]                  btb_rvc_q;
  logic [BTB_ENTRIES-1:0][2:0]             btb_type_q;
  logic [BTB_ENTRIES-1:0][VELA_PC_HW_W-1:0]  btb_tgt_q;

  logic [BIM_ENTRIES-1:0][1:0]             bim_q;
  logic [VELA_RAS_DEPTH-1:0][VELA_PC_HW_W-1:0] ras_q;
  logic [VELA_RAS_W-1:0]                     ras_tos_q;

  // Combinational prediction for pc_q
  logic [BTB_IDX_W-1:0]  btb_idx;
  logic [BIM_IDX_W-1:0]  bim_idx;
  logic [2:0]            start_hw;
  logic [3:0]            rem_hw;
  logic [VELA_PC_HW_W-1:0] fall_next_pc;
  logic                  btb_hit;
  logic                  pred_taken_c;
  logic [VELA_PC_HW_W-1:0] pred_target_c;
  logic [2:0]            hit_type;
  logic [VELA_FETCH_OFF_W-1:0] hit_off;
  logic                  hit_rvc;

  assign btb_idx      = pc_q[BTB_IDX_W+2:3]; // Indexed by 16B block
  assign bim_idx      = pc_q[BIM_IDX_W-1:0];
  assign start_hw     = pc_q[2:0];
  assign rem_hw       = 4'd8 - {1'b0, start_hw};
  assign fall_next_pc = pc_q + {{(VELA_PC_HW_W-4){1'b0}}, rem_hw};

  assign btb_hit  = btb_valid_q[btb_idx] &&
                    (btb_tag_q[btb_idx] == pc_q) &&
                    ({1'b0, btb_off_q[btb_idx]} < rem_hw);
  assign hit_type = btb_type_q[btb_idx];
  assign hit_off  = btb_off_q[btb_idx];
  assign hit_rvc  = btb_rvc_q[btb_idx];

  always_comb begin
    pred_taken_c  = 1'b0;
    pred_target_c = fall_next_pc;

    if (btb_hit) begin
      if (hit_type == CFI_BR) begin
        pred_taken_c  = bim_q[bim_idx][1];
        pred_target_c = pred_taken_c ? btb_tgt_q[btb_idx] : fall_next_pc;
      end else if (hit_type == CFI_RET) begin
        pred_taken_c  = 1'b1;
        pred_target_c = ras_q[ras_tos_q];
      end else begin
        pred_taken_c  = 1'b1;
        pred_target_c = btb_tgt_q[btb_idx];
      end
    end

    pred_o = '0;
    pred_o.valid               = !flush_i && !(br_redir_i.valid && br_redir_i.mispred);
    pred_o.start_pc            = pc_q;
    pred_o.fall_off            = rem_hw[2:0] - 3'd1;
    pred_o.slots[0].valid      = btb_hit;
    pred_o.slots[0].offset     = hit_off;
    pred_o.slots[0].is_rvc     = hit_rvc;
    pred_o.slots[0].cfi_type   = hit_type;
    pred_o.slots[0].pred_taken = pred_taken_c;
    pred_o.slots[0].pred_target = pred_target_c;
    pred_o.taken_any           = pred_taken_c;
    pred_o.taken_slot          = 1'b0;
    pred_o.next_pc             = pred_target_c;
    pred_o.ras_tos             = ras_tos_q;
    pred_o.ras_top_val         = ras_q[ras_tos_q];
    pred_o.meta                = {VELA_BPU_META_W{1'b0}};
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pc_q        <= SOC_RESET_PC[VELA_VADDR_W-1:1];
      btb_valid_q <= {BTB_ENTRIES{1'b0}};
      for (int i = 0; i < BIM_ENTRIES; i++) begin
        bim_q[i] <= 2'b01; // Weakly not-taken
      end
      for (int i = 0; i < VELA_RAS_DEPTH; i++) begin
        ras_q[i] <= {VELA_PC_HW_W{1'b0}};
      end
      ras_tos_q <= {VELA_RAS_W{1'b0}};
    end else begin
      // PC & speculative RAS update
      if (flush_i) begin
        pc_q <= flush_pc_i[VELA_VADDR_W-1:1];
      end else if (br_redir_i.valid && br_redir_i.mispred) begin
        pc_q <= br_redir_i.target_pc[VELA_VADDR_W-1:1];
      end else if (ftq_ready_i) begin
        pc_q <= pred_target_c;
        if (btb_hit && pred_taken_c) begin
          if ((hit_type == CFI_CALL) || (hit_type == CFI_ICALL)) begin
            logic [VELA_RAS_W-1:0] nxt_tos;
            nxt_tos        = ras_tos_q + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
            ras_tos_q     <= nxt_tos;
            ras_q[nxt_tos] <= pc_q + {{(VELA_PC_HW_W-3){1'b0}}, hit_off} +
                              (hit_rvc ? {{(VELA_PC_HW_W-1){1'b0}}, 1'b1} : {{(VELA_PC_HW_W-2){1'b0}}, 2'd2});
          end else if (hit_type == CFI_RET) begin
            ras_tos_q <= ras_tos_q - {{(VELA_RAS_W-1){1'b0}}, 1'b1};
          end
        end
      end

      // Training update (from FTQ commit or mispredict)
      if (train_i.valid && train_i.slot_valid[0]) begin
        logic [BTB_IDX_W-1:0] t_btb_idx;
        logic [BIM_IDX_W-1:0] t_bim_idx;
        t_btb_idx = train_i.start_pc[BTB_IDX_W+2:3];
        t_bim_idx = train_i.start_pc[BIM_IDX_W-1:0];

        if (train_i.slot_actual_taken[0] || train_i.slot_mispred[0]) begin
          btb_valid_q[t_btb_idx] <= 1'b1;
          btb_tag_q[t_btb_idx]   <= train_i.start_pc;
          btb_off_q[t_btb_idx]   <= train_i.slot_offset[0];
          btb_rvc_q[t_btb_idx]   <= train_i.slot_is_rvc[0];
          btb_type_q[t_btb_idx]  <= train_i.slot_cfi_type[0];
          btb_tgt_q[t_btb_idx]   <= train_i.actual_target;
        end

        if (train_i.slot_cfi_type[0] == CFI_BR) begin
          if (train_i.slot_actual_taken[0]) begin
            if (bim_q[t_bim_idx] != 2'b11) bim_q[t_bim_idx] <= bim_q[t_bim_idx] + 2'd1;
          end else begin
            if (bim_q[t_bim_idx] != 2'b00) bim_q[t_bim_idx] <= bim_q[t_bim_idx] - 2'd1;
          end
        end
      end
    end
  end

  wire unused_ok = (^flush_pc_i[63:VELA_VADDR_W]) ^ flush_pc_i[0] ^
                   (^br_redir_i) ^ (^train_i);
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 Frontier Branch Prediction Unit (True 2-Slot FTB + 4-Bank TAGE + Loop + ITTAGE-lite)
// 100% drop-in port-compatible replacement for vela_bpu_m1 (zero FTQ/IFU changes needed):
//   1. 4-Way Set-Associative 2-Slot FTB (256 entries = 64 sets x 4 ways, Tree Pseudo-LRU)
//        - Keyed by 16B block address (PC[9:4] set, folded 11b tag) — entry-offset independent!
//        - Each entry holds 2 ordered branch slots (s0_off < s1_off, absolute halfword offset 0..7)
//        - Filters eligible slots by (abs_off >= start_hw) and reports relative offset (abs_off - start_hw)
//   2. 4-Bank TAGE Conditional Direction Predictor indexed by exact branch PC {block, abs_off}:
//        - Base Bimodal: 512 x 2-bit (reset to 2'b01)
//        - T1/T2/T3 Tagged Tables: 3 x 128 entries, GHR lengths {6, 16, 32} + USE_ALT_ON_NA
//        - Parallel dual lookup for s0 (using ghr_q) & s1 (using ghr_s1 = ghr with s0=NT)
//   3. 16-Entry Loop Predictor (direct-mapped by exact branch PC[6:3], dual lookup for s0 & s1)
//   4. 32-Entry GHR-Indexed Indirect Target Cache (ITTAGE-lite: br_pc[7:3] ^ eff_ghr[4:0])
//   5. Exact Speculative 32-bit GHR & VELA_RAS_DEPTH-entry RAS Checkpoint/Restore via meta[63:0]

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"

module vela_bpu_frontier #(
  parameter bit CFG_2SLOT_FTB = 1'b1
) (
  input  logic                  clk_i,
  input  logic                  rst_ni,
  input  logic                  flush_i,
  input  logic [VELA_XLEN-1:0]    flush_pc_i,
  input  br_redir_t             br_redir_i,
  input  bpu_train_t            train_i,

  input  logic                  ftq_ready_i,
  output bpu_pred_t             pred_o
);
  // ==========================================================================
  // Local Geometry Parameters
  // ==========================================================================
  localparam int BTB_SETS     = 64;
  localparam int BTB_SET_W    = 6;
  localparam int BTB_WAYS     = 4;
  localparam int BTB_TAG_W    = 11; // 16B-block tag: pc[19:9] ^ pc[30:20]

  localparam int BIM_ENTRIES  = 512;
  localparam int BIM_IDX_W    = 9;

  localparam int TAGE_ENTRIES = 128;
  localparam int TAGE_IDX_W   = 7;
  localparam int TAGE_TAG_W   = 8;
  localparam int GHR_W        = 32;

  localparam int LOOP_ENTRIES = 16;
  localparam int LOOP_IDX_W   = 4;
  localparam int LOOP_TAG_W   = 10;

  localparam int IND_ENTRIES  = 32;
  localparam int IND_IDX_W    = 5;
  localparam int IND_TAG_W    = 10;

  typedef struct packed {
    logic [BTB_TAG_W-1:0]      tag;
    // Slot 0 (earlier branch in 16B block; s0_off < s1_off whenever both valid)
    logic                      s0_valid;
    logic [VELA_FETCH_OFF_W-1:0] s0_off;
    logic                      s0_rvc;
    logic [2:0]                s0_type;
    logic [VELA_PC_HW_W-1:0]     s0_tgt;
    // Slot 1 (later branch in 16B block)
    logic                      s1_valid;
    logic [VELA_FETCH_OFF_W-1:0] s1_off;
    logic                      s1_rvc;
    logic [2:0]                s1_type;
    logic [VELA_PC_HW_W-1:0]     s1_tgt;
  } ftb_payload_t;

  typedef struct packed {
    logic [TAGE_TAG_W-1:0]     tag;
    logic [2:0]                ctr;
    logic [1:0]                u;
  } tage_entry_t;

  // ==========================================================================
  // Architectural / Speculative Control State (Async Reset)
  // ==========================================================================
  logic [VELA_PC_HW_W-1:0]              pc_q;
  logic [GHR_W-1:0]                   ghr_q;
  logic [VELA_RAS_W-1:0]                ras_tos_q;
  logic [VELA_RAS_DEPTH-1:0]            ras_valid_q;

  logic [BTB_SETS-1:0][BTB_WAYS-1:0]  btb_valid_q;
  logic [BTB_SETS-1:0][2:0]           btb_plru_q;

  logic [BIM_ENTRIES-1:0][1:0]        bim_q;
  logic [TAGE_ENTRIES-1:0]            t1_valid_q;
  logic [TAGE_ENTRIES-1:0]            t2_valid_q;
  logic [TAGE_ENTRIES-1:0]            t3_valid_q;
  logic [3:0]                         use_alt_on_na_q;
  logic [7:0]                         alloc_lfsr_q;

  logic [LOOP_ENTRIES-1:0]            loop_valid_q;
  logic [IND_ENTRIES-1:0]             ind_valid_q;

  // ==========================================================================
  // Large Payload Arrays (Unreset to minimize reset fanout)
  // ==========================================================================
  ftb_payload_t [BTB_WAYS-1:0]        btb_data_q [0:BTB_SETS-1];
  tage_entry_t                        t1_q       [0:TAGE_ENTRIES-1];
  tage_entry_t                        t2_q       [0:TAGE_ENTRIES-1];
  tage_entry_t                        t3_q       [0:TAGE_ENTRIES-1];

  logic [LOOP_TAG_W-1:0]              loop_tag_q        [0:LOOP_ENTRIES-1];
  logic [7:0]                         loop_train_iter_q [0:LOOP_ENTRIES-1];
  logic [7:0]                         loop_spec_iter_q  [0:LOOP_ENTRIES-1];
  logic [7:0]                         loop_trip_q       [0:LOOP_ENTRIES-1];
  logic [1:0]                         loop_conf_q       [0:LOOP_ENTRIES-1];

  logic [IND_TAG_W-1:0]               ind_tag_q  [0:IND_ENTRIES-1];
  logic [VELA_PC_HW_W-1:0]              ind_tgt_q  [0:IND_ENTRIES-1];

  logic [VELA_PC_HW_W-1:0]              ras_q      [0:VELA_RAS_DEPTH-1];

  // ==========================================================================
  // Hash & Helper Functions (Shared Between Dual Prediction and Training)
  // ==========================================================================
  function automatic logic [TAGE_IDX_W-1:0] calc_t1_idx(
    input logic [13:0] pc_lo,
    input logic [5:0]  ghr_lo
  );
    calc_t1_idx = pc_lo[6:0] ^ pc_lo[13:7] ^ {1'b0, ghr_lo};
  endfunction

  function automatic logic [TAGE_TAG_W-1:0] calc_t1_tag(
    input logic [7:0]  pc_lo,
    input logic [5:0]  ghr_lo
  );
    calc_t1_tag = pc_lo ^ {2'b00, ghr_lo} ^ {1'b0, ghr_lo, 1'b0};
  endfunction

  function automatic logic [TAGE_IDX_W-1:0] calc_t2_idx(
    input logic [13:0] pc_lo,
    input logic [15:0] ghr_lo
  );
    logic [6:0] h_fold;
    h_fold      = ghr_lo[6:0] ^ ghr_lo[13:7] ^ {5'd0, ghr_lo[15:14]};
    calc_t2_idx = pc_lo[6:0] ^ pc_lo[13:7] ^ h_fold;
  endfunction

  function automatic logic [TAGE_TAG_W-1:0] calc_t2_tag(
    input logic [7:0]  pc_lo,
    input logic [15:0] ghr_lo
  );
    logic [7:0] csr1;
    logic [6:0] csr2;
    csr1        = ghr_lo[7:0] ^ ghr_lo[15:8];
    csr2        = ghr_lo[6:0] ^ ghr_lo[13:7] ^ {5'd0, ghr_lo[15:14]};
    calc_t2_tag = pc_lo ^ csr1 ^ {csr2, 1'b0};
  endfunction

  function automatic logic [TAGE_IDX_W-1:0] calc_t3_idx(
    input logic [13:0] pc_lo,
    input logic [31:0] ghr_lo
  );
    logic [6:0] h_fold;
    h_fold      = ghr_lo[6:0] ^ ghr_lo[13:7] ^ ghr_lo[20:14] ^ ghr_lo[27:21] ^ {3'd0, ghr_lo[31:28]};
    calc_t3_idx = pc_lo[6:0] ^ pc_lo[13:7] ^ h_fold;
  endfunction

  function automatic logic [TAGE_TAG_W-1:0] calc_t3_tag(
    input logic [7:0]  pc_lo,
    input logic [31:0] ghr_lo
  );
    logic [7:0] csr1;
    logic [6:0] csr2;
    csr1        = ghr_lo[7:0] ^ ghr_lo[15:8] ^ ghr_lo[23:16] ^ ghr_lo[31:24];
    csr2        = ghr_lo[6:0] ^ ghr_lo[13:7] ^ ghr_lo[20:14] ^ ghr_lo[27:21] ^ {3'd0, ghr_lo[31:28]};
    calc_t3_tag = pc_lo ^ csr1 ^ {csr2, 1'b0};
  endfunction

  function automatic logic [1:0] sat2_upd(input logic [1:0] c, input logic up);
    if (up) sat2_upd = (c == 2'd3) ? 2'd3 : (c + 2'd1);
    else    sat2_upd = (c == 2'd0) ? 2'd0 : (c - 2'd1);
  endfunction

  function automatic logic [2:0] sat3_upd(input logic [2:0] c, input logic up);
    if (up) sat3_upd = (c == 3'd7) ? 3'd7 : (c + 3'd1);
    else    sat3_upd = (c == 3'd0) ? 3'd0 : (c - 3'd1);
  endfunction

  function automatic logic [3:0] sat4_upd(input logic [3:0] c, input logic up);
    if (up) sat4_upd = (c == 4'd15) ? 4'd15 : (c + 4'd1);
    else    sat4_upd = (c == 4'd0)  ? 4'd0  : (c - 4'd1);
  endfunction

  function automatic logic [2:0] plru_update(input logic [2:0] cur, input logic [1:0] way);
    logic [2:0] nxt;
    nxt = cur;
    case (way)
      2'd0: begin nxt[0] = 1'b1; nxt[1] = 1'b1; end
      2'd1: begin nxt[0] = 1'b1; nxt[1] = 1'b0; end
      2'd2: begin nxt[0] = 1'b0; nxt[2] = 1'b1; end
      default: begin nxt[0] = 1'b0; nxt[2] = 1'b0; end
    endcase
    plru_update = nxt;
  endfunction

  function automatic logic [1:0] plru_victim(
    input logic [BTB_WAYS-1:0] valids,
    input logic [2:0]          plru
  );
    if      (!valids[0]) plru_victim = 2'd0;
    else if (!valids[1]) plru_victim = 2'd1;
    else if (!valids[2]) plru_victim = 2'd2;
    else if (!valids[3]) plru_victim = 2'd3;
    else if (!plru[0])   plru_victim = plru[1] ? 2'd1 : 2'd0;
    else                 plru_victim = plru[2] ? 2'd3 : 2'd2;
  endfunction

  // ==========================================================================
  // Combinational 2-Slot FTB + Parallel Dual TAGE/Loop/ITTAGE Prediction Path
  // ==========================================================================
  logic [2:0]            start_hw;
  logic [3:0]            rem_hw;
  logic [VELA_PC_HW_W-1:0] fall_next_pc;

  assign start_hw     = pc_q[2:0];
  assign rem_hw       = 4'd8 - {1'b0, start_hw};
  assign fall_next_pc = pc_q + {{(VELA_PC_HW_W-4){1'b0}}, rem_hw};

  // 1. 4-Way 16B-Block FTB Lookup (entry-offset independent!)
  logic [BTB_SET_W-1:0]  p_btb_set;
  logic [BTB_TAG_W-1:0]  p_btb_tag;
  logic                  btb_hit;
  logic [1:0]            btb_hit_way;
  ftb_payload_t          btb_hit_e;

  assign p_btb_set = pc_q[BTB_SET_W+2:3];
  assign p_btb_tag = pc_q[19:9] ^ pc_q[30:20];

  always_comb begin
    btb_hit     = 1'b0;
    btb_hit_way = 2'd0;
    btb_hit_e   = '0;
    for (int w = 0; w < BTB_WAYS; w++) begin
      if (btb_valid_q[p_btb_set][w] && (btb_data_q[p_btb_set][w].tag == p_btb_tag)) begin
        btb_hit     = 1'b1;
        btb_hit_way = w[1:0];
        btb_hit_e   = btb_data_q[p_btb_set][w];
      end
    end
  end

  // Filter eligible slots by abs_off >= start_hw & derive exact branch PCs
  logic                  s0_elig, s1_elig;
  logic                  s0_is_br, s1_is_br;
  logic [VELA_PC_HW_W-1:0] s0_br_pc, s1_br_pc;
  logic [GHR_W-1:0]      ghr_s0, ghr_s1;

  assign s0_elig  = btb_hit && btb_hit_e.s0_valid && (btb_hit_e.s0_off >= start_hw);
  assign s1_elig  = CFG_2SLOT_FTB && btb_hit && btb_hit_e.s1_valid && (btb_hit_e.s1_off >= start_hw);
  assign s0_is_br = s0_elig && (btb_hit_e.s0_type == CFI_BR);
  assign s1_is_br = s1_elig && (btb_hit_e.s1_type == CFI_BR);
  assign s0_br_pc = {pc_q[VELA_PC_HW_W-1:3], btb_hit_e.s0_off};
  assign s1_br_pc = {pc_q[VELA_PC_HW_W-1:3], btb_hit_e.s1_off};

  // s1 is only reached if s0 fell through Not-Taken -> exact speculative GHR for s1 in parallel!
  assign ghr_s0   = ghr_q;
  assign ghr_s1   = s0_is_br ? {ghr_q[GHR_W-2:0], 1'b0} : ghr_q;

  // 2A. Slot-0 4-Bank TAGE Lookup (indexed by exact s0_br_pc & ghr_s0)
  logic [BIM_IDX_W-1:0]  s0_bim_idx;
  logic [TAGE_IDX_W-1:0] s0_t1_idx, s0_t2_idx, s0_t3_idx;
  logic [TAGE_TAG_W-1:0] s0_t1_tag, s0_t2_tag, s0_t3_tag;
  logic                  s0_t1_hit, s0_t2_hit, s0_t3_hit;
  logic                  s0_base_dir;
  logic [1:0]            s0_prov_bank;
  logic                  s0_prov_dir, s0_alt_dir, s0_prov_weak, s0_tage_dir;

  assign s0_bim_idx  = s0_br_pc[BIM_IDX_W-1:0];
  assign s0_t1_idx   = calc_t1_idx(s0_br_pc[13:0], ghr_s0[5:0]);
  assign s0_t2_idx   = calc_t2_idx(s0_br_pc[13:0], ghr_s0[15:0]);
  assign s0_t3_idx   = calc_t3_idx(s0_br_pc[13:0], ghr_s0);
  assign s0_t1_tag   = calc_t1_tag(s0_br_pc[7:0],  ghr_s0[5:0]);
  assign s0_t2_tag   = calc_t2_tag(s0_br_pc[7:0],  ghr_s0[15:0]);
  assign s0_t3_tag   = calc_t3_tag(s0_br_pc[7:0],  ghr_s0);

  assign s0_base_dir = bim_q[s0_bim_idx][1];
  assign s0_t1_hit   = t1_valid_q[s0_t1_idx] && (t1_q[s0_t1_idx].tag == s0_t1_tag);
  assign s0_t2_hit   = t2_valid_q[s0_t2_idx] && (t2_q[s0_t2_idx].tag == s0_t2_tag);
  assign s0_t3_hit   = t3_valid_q[s0_t3_idx] && (t3_q[s0_t3_idx].tag == s0_t3_tag);

  always_comb begin
    if (s0_t3_hit) begin
      s0_prov_bank = 2'd3;
      s0_prov_dir  = t3_q[s0_t3_idx].ctr[2];
      s0_prov_weak = (t3_q[s0_t3_idx].u == 2'd0) &&
                     ((t3_q[s0_t3_idx].ctr == 3'd3) || (t3_q[s0_t3_idx].ctr == 3'd4));
      s0_alt_dir   = s0_t2_hit ? t2_q[s0_t2_idx].ctr[2] :
                     (s0_t1_hit ? t1_q[s0_t1_idx].ctr[2] : s0_base_dir);
    end else if (s0_t2_hit) begin
      s0_prov_bank = 2'd2;
      s0_prov_dir  = t2_q[s0_t2_idx].ctr[2];
      s0_prov_weak = (t2_q[s0_t2_idx].u == 2'd0) &&
                     ((t2_q[s0_t2_idx].ctr == 3'd3) || (t2_q[s0_t2_idx].ctr == 3'd4));
      s0_alt_dir   = s0_t1_hit ? t1_q[s0_t1_idx].ctr[2] : s0_base_dir;
    end else if (s0_t1_hit) begin
      s0_prov_bank = 2'd1;
      s0_prov_dir  = t1_q[s0_t1_idx].ctr[2];
      s0_prov_weak = (t1_q[s0_t1_idx].u == 2'd0) &&
                     ((t1_q[s0_t1_idx].ctr == 3'd3) || (t1_q[s0_t1_idx].ctr == 3'd4));
      s0_alt_dir   = s0_base_dir;
    end else begin
      s0_prov_bank = 2'd0;
      s0_prov_dir  = s0_base_dir;
      s0_prov_weak = 1'b0;
      s0_alt_dir   = s0_base_dir;
    end
    s0_tage_dir = (s0_prov_weak && use_alt_on_na_q[3]) ? s0_alt_dir : s0_prov_dir;
  end

  // 2B. Slot-1 4-Bank TAGE Lookup (in parallel, indexed by exact s1_br_pc & ghr_s1)
  logic [BIM_IDX_W-1:0]  s1_bim_idx;
  logic [TAGE_IDX_W-1:0] s1_t1_idx, s1_t2_idx, s1_t3_idx;
  logic [TAGE_TAG_W-1:0] s1_t1_tag, s1_t2_tag, s1_t3_tag;
  logic                  s1_t1_hit, s1_t2_hit, s1_t3_hit;
  logic                  s1_base_dir;
  logic [1:0]            s1_prov_bank;
  logic                  s1_prov_dir, s1_alt_dir, s1_prov_weak, s1_tage_dir;

  assign s1_bim_idx  = s1_br_pc[BIM_IDX_W-1:0];
  assign s1_t1_idx   = calc_t1_idx(s1_br_pc[13:0], ghr_s1[5:0]);
  assign s1_t2_idx   = calc_t2_idx(s1_br_pc[13:0], ghr_s1[15:0]);
  assign s1_t3_idx   = calc_t3_idx(s1_br_pc[13:0], ghr_s1);
  assign s1_t1_tag   = calc_t1_tag(s1_br_pc[7:0],  ghr_s1[5:0]);
  assign s1_t2_tag   = calc_t2_tag(s1_br_pc[7:0],  ghr_s1[15:0]);
  assign s1_t3_tag   = calc_t3_tag(s1_br_pc[7:0],  ghr_s1);

  assign s1_base_dir = bim_q[s1_bim_idx][1];
  assign s1_t1_hit   = t1_valid_q[s1_t1_idx] && (t1_q[s1_t1_idx].tag == s1_t1_tag);
  assign s1_t2_hit   = t2_valid_q[s1_t2_idx] && (t2_q[s1_t2_idx].tag == s1_t2_tag);
  assign s1_t3_hit   = t3_valid_q[s1_t3_idx] && (t3_q[s1_t3_idx].tag == s1_t3_tag);

  always_comb begin
    if (s1_t3_hit) begin
      s1_prov_bank = 2'd3;
      s1_prov_dir  = t3_q[s1_t3_idx].ctr[2];
      s1_prov_weak = (t3_q[s1_t3_idx].u == 2'd0) &&
                     ((t3_q[s1_t3_idx].ctr == 3'd3) || (t3_q[s1_t3_idx].ctr == 3'd4));
      s1_alt_dir   = s1_t2_hit ? t2_q[s1_t2_idx].ctr[2] :
                     (s1_t1_hit ? t1_q[s1_t1_idx].ctr[2] : s1_base_dir);
    end else if (s1_t2_hit) begin
      s1_prov_bank = 2'd2;
      s1_prov_dir  = t2_q[s1_t2_idx].ctr[2];
      s1_prov_weak = (t2_q[s1_t2_idx].u == 2'd0) &&
                     ((t2_q[s1_t2_idx].ctr == 3'd3) || (t2_q[s1_t2_idx].ctr == 3'd4));
      s1_alt_dir   = s1_t1_hit ? t1_q[s1_t1_idx].ctr[2] : s1_base_dir;
    end else if (s1_t1_hit) begin
      s1_prov_bank = 2'd1;
      s1_prov_dir  = t1_q[s1_t1_idx].ctr[2];
      s1_prov_weak = (t1_q[s1_t1_idx].u == 2'd0) &&
                     ((t1_q[s1_t1_idx].ctr == 3'd3) || (t1_q[s1_t1_idx].ctr == 3'd4));
      s1_alt_dir   = s1_base_dir;
    end else begin
      s1_prov_bank = 2'd0;
      s1_prov_dir  = s1_base_dir;
      s1_prov_weak = 1'b0;
      s1_alt_dir   = s1_base_dir;
    end
    s1_tage_dir = (s1_prov_weak && use_alt_on_na_q[3]) ? s1_alt_dir : s1_prov_dir;
  end

  // 3. Parallel Dual Loop Predictor Lookup (indexed by exact br_pc[5:2] = byte PC[6:3])
  logic [LOOP_IDX_W-1:0] s0_loop_idx, s1_loop_idx;
  logic [LOOP_TAG_W-1:0] s0_loop_tag, s1_loop_tag;
  logic                  s0_loop_hit, s1_loop_hit;
  logic                  s0_loop_ov,  s1_loop_ov;

  assign s0_loop_idx = s0_br_pc[5:2];
  assign s0_loop_tag = {s0_br_pc[13:6], s0_br_pc[1:0]};
  assign s0_loop_hit = loop_valid_q[s0_loop_idx] && (loop_tag_q[s0_loop_idx] == s0_loop_tag);
  assign s0_loop_ov  = s0_is_br && s0_loop_hit && (btb_hit_e.s0_tgt <= s0_br_pc) &&
                       (loop_conf_q[s0_loop_idx] == 2'b11) &&
                       (loop_trip_q[s0_loop_idx] != 8'd0) &&
                       (loop_spec_iter_q[s0_loop_idx] == loop_trip_q[s0_loop_idx]);

  assign s1_loop_idx = s1_br_pc[5:2];
  assign s1_loop_tag = {s1_br_pc[13:6], s1_br_pc[1:0]};
  assign s1_loop_hit = loop_valid_q[s1_loop_idx] && (loop_tag_q[s1_loop_idx] == s1_loop_tag);
  assign s1_loop_ov  = s1_is_br && s1_loop_hit && (btb_hit_e.s1_tgt <= s1_br_pc) &&
                       (loop_conf_q[s1_loop_idx] == 2'b11) &&
                       (loop_trip_q[s1_loop_idx] != 8'd0) &&
                       (loop_spec_iter_q[s1_loop_idx] == loop_trip_q[s1_loop_idx]);

  // 4. Parallel Dual ITTAGE-lite Indirect Target Lookup
  logic [IND_IDX_W-1:0]  s0_ind_idx, s1_ind_idx;
  logic [IND_TAG_W-1:0]  s0_ind_tag, s1_ind_tag;
  logic                  s0_ind_hit, s1_ind_hit;

  assign s0_ind_idx = s0_br_pc[6:2] ^ ghr_s0[4:0];
  assign s0_ind_tag = {s0_br_pc[14:7], s0_br_pc[1:0]};
  assign s0_ind_hit = ind_valid_q[s0_ind_idx] && (ind_tag_q[s0_ind_idx] == s0_ind_tag);

  assign s1_ind_idx = s1_br_pc[6:2] ^ ghr_s1[4:0];
  assign s1_ind_tag = {s1_br_pc[14:7], s1_br_pc[1:0]};
  assign s1_ind_hit = ind_valid_q[s1_ind_idx] && (ind_tag_q[s1_ind_idx] == s1_ind_tag);

  // 5. Per-Slot Resolution & 2-Slot Priority Selection (s0 > s1 > fall-through)
  logic [VELA_PC_HW_W-1:0]     ras_top_val_c;
  logic                      s0_taken_c, s1_taken_c;
  logic [VELA_PC_HW_W-1:0]     s0_target_c, s1_target_c;
  logic                      pred_taken_c;
  logic [VELA_PC_HW_W-1:0]     pred_target_c;
  logic                      win_is_s1_c;
  logic [VELA_FETCH_OFF_W-1:0] win_abs_off_c;
  logic                      win_is_rvc_c;
  logic [2:0]                win_cfi_type_c;

  assign ras_top_val_c = ras_valid_q[ras_tos_q] ? ras_q[ras_tos_q] : {VELA_PC_HW_W{1'b0}};

  always_comb begin
    // Slot 0 decision
    s0_taken_c  = 1'b0;
    s0_target_c = fall_next_pc;
    if (s0_elig) begin
      if (btb_hit_e.s0_type == CFI_BR) begin
        s0_taken_c  = s0_loop_ov ? 1'b0 : s0_tage_dir;
        s0_target_c = s0_taken_c ? btb_hit_e.s0_tgt : fall_next_pc;
      end else if (btb_hit_e.s0_type == CFI_RET) begin
        s0_taken_c  = 1'b1;
        s0_target_c = ras_top_val_c;
      end else if ((btb_hit_e.s0_type == CFI_IND) || (btb_hit_e.s0_type == CFI_ICALL)) begin
        s0_taken_c  = 1'b1;
        s0_target_c = s0_ind_hit ? ind_tgt_q[s0_ind_idx] : btb_hit_e.s0_tgt;
      end else begin
        s0_taken_c  = 1'b1;
        s0_target_c = btb_hit_e.s0_tgt;
      end
    end

    // Slot 1 decision
    s1_taken_c  = 1'b0;
    s1_target_c = fall_next_pc;
    if (s1_elig) begin
      if (btb_hit_e.s1_type == CFI_BR) begin
        s1_taken_c  = s1_loop_ov ? 1'b0 : s1_tage_dir;
        s1_target_c = s1_taken_c ? btb_hit_e.s1_tgt : fall_next_pc;
      end else if (btb_hit_e.s1_type == CFI_RET) begin
        s1_taken_c  = 1'b1;
        s1_target_c = ras_top_val_c;
      end else if ((btb_hit_e.s1_type == CFI_IND) || (btb_hit_e.s1_type == CFI_ICALL)) begin
        s1_taken_c  = 1'b1;
        s1_target_c = s1_ind_hit ? ind_tgt_q[s1_ind_idx] : btb_hit_e.s1_tgt;
      end else begin
        s1_taken_c  = 1'b1;
        s1_target_c = btb_hit_e.s1_tgt;
      end
    end

    // Pick first taken slot (s0 before s1); report relative offset (abs_off - start_hw) in slots[0]
    if (s0_taken_c) begin
      pred_taken_c   = 1'b1;
      pred_target_c  = s0_target_c;
      win_is_s1_c    = 1'b0;
      win_abs_off_c  = btb_hit_e.s0_off;
      win_is_rvc_c   = btb_hit_e.s0_rvc;
      win_cfi_type_c = btb_hit_e.s0_type;
    end else if (s1_taken_c) begin
      pred_taken_c   = 1'b1;
      pred_target_c  = s1_target_c;
      win_is_s1_c    = 1'b1;
      win_abs_off_c  = btb_hit_e.s1_off;
      win_is_rvc_c   = btb_hit_e.s1_rvc;
      win_cfi_type_c = btb_hit_e.s1_type;
    end else begin
      pred_taken_c   = 1'b0;
      pred_target_c  = fall_next_pc;
      win_is_s1_c    = (!s0_elig && s1_elig);
      win_abs_off_c  = s0_elig ? btb_hit_e.s0_off  : btb_hit_e.s1_off;
      win_is_rvc_c   = s0_elig ? btb_hit_e.s0_rvc  : btb_hit_e.s1_rvc;
      win_cfi_type_c = s0_elig ? btb_hit_e.s0_type : btb_hit_e.s1_type;
    end

    pred_o = '0;
    pred_o.valid                = !flush_i && !(br_redir_i.valid && br_redir_i.mispred);
    pred_o.start_pc             = pc_q;
    pred_o.fall_off             = rem_hw[2:0] - 3'd1;
    // FTQ consumes pred_o.slots[0] as the active CFI of this block
    pred_o.slots[0].valid       = s0_elig || s1_elig;
    pred_o.slots[0].offset      = (s0_elig || s1_elig) ? (win_abs_off_c - start_hw) : 3'd0;
    pred_o.slots[0].is_rvc      = win_is_rvc_c;
    pred_o.slots[0].cfi_type    = win_cfi_type_c;
    pred_o.slots[0].pred_taken  = pred_taken_c;
    pred_o.slots[0].pred_target = pred_target_c;
    // Also expose raw slot 1 observability
    pred_o.slots[1].valid       = s1_elig;
    pred_o.slots[1].offset      = s1_elig ? (btb_hit_e.s1_off - start_hw) : 3'd0;
    pred_o.slots[1].is_rvc      = btb_hit_e.s1_rvc;
    pred_o.slots[1].cfi_type    = btb_hit_e.s1_type;
    pred_o.slots[1].pred_taken  = s1_taken_c;
    pred_o.slots[1].pred_target = s1_target_c;

    pred_o.taken_any            = pred_taken_c;
    pred_o.taken_slot           = win_is_s1_c && pred_taken_c;
    pred_o.next_pc              = pred_target_c;
    pred_o.ras_tos              = ras_tos_q;
    pred_o.ras_top_val          = ras_top_val_c;

    // Pack exact 2-slot checkpoint metadata into pred_o.meta[63:0]
    pred_o.meta                 = {VELA_BPU_META_W{1'b0}};
    pred_o.meta[31:0]           = ghr_q;
    pred_o.meta[36:32]          = ras_tos_q;
    pred_o.meta[38:37]          = s0_prov_bank;
    pred_o.meta[39]             = s0_prov_dir;
    pred_o.meta[40]             = s0_alt_dir;
    pred_o.meta[41]             = s0_loop_ov;
    pred_o.meta[42]             = s0_is_br;
    pred_o.meta[45:43]          = btb_hit_e.s0_off;
    pred_o.meta[47:46]          = s1_prov_bank;
    pred_o.meta[48]             = s1_prov_dir;
    pred_o.meta[49]             = s1_alt_dir;
    pred_o.meta[50]             = s1_loop_ov;
    pred_o.meta[51]             = s1_is_br;
    pred_o.meta[54:52]          = btb_hit_e.s1_off;
    pred_o.meta[55]             = s0_elig;
    pred_o.meta[56]             = s1_elig;
    pred_o.meta[63:57]          = 7'd0;
  end

  // ==========================================================================
  // Combinational Training Decode (Exact Branch PC & Per-Slot Metadata)
  // ==========================================================================
  logic                      t_en;
  logic [VELA_PC_HW_W-1:0]     t_br_pc;
  logic [VELA_FETCH_OFF_W-1:0] t_abs_off;
  logic [2:0]                t_cfi_type;
  logic                      t_taken;
  logic                      t_mispred;
  logic                      t_is_br;
  logic                      t_is_ind;

  // Match resolving branch against s0 / s1 metadata & reconstruct exact GHR seen
  logic                      t_m_s0_elig;
  logic                      t_m_s1_elig;
  logic                      t_m_s0_is_br;
  logic [2:0]                t_m_s0_off;
  logic [2:0]                t_m_s1_off;
  logic                      t_is_s0;
  logic                      t_is_s1;
  logic                      t_had_prior_s0_br;
  logic [GHR_W-1:0]          t_eff_ghr;

  logic [1:0]                t_prov_bank;
  logic                      t_prov_dir;
  logic                      t_alt_dir;
  logic                      t_loop_ov;

  // FTB training lookup
  logic [BTB_SET_W-1:0]      t_btb_set;
  logic [BTB_TAG_W-1:0]      t_btb_tag;
  logic                      t_btb_hit;
  logic [1:0]                t_btb_hit_way;
  logic [1:0]                t_btb_wr_way;
  logic                      t_btb_do_write;

  // TAGE training indices, tags & allocation selection
  logic [BIM_IDX_W-1:0]      t_bim_idx;
  logic [TAGE_IDX_W-1:0]     t_t1_idx, t_t2_idx, t_t3_idx;
  logic [TAGE_TAG_W-1:0]     t_t1_tag, t_t2_tag, t_t3_tag;
  logic                      t_need_alloc;
  logic                      t_free1, t_free2, t_free3;
  logic [1:0]                t_alloc_bank;
  logic                      t_dec_u_all;

  // Loop & ITTAGE-lite training decode
  logic [LOOP_IDX_W-1:0]     t_loop_idx;
  logic [LOOP_TAG_W-1:0]     t_loop_tag;
  logic                      t_loop_hit;
  logic                      t_loop_bwd;
  logic [IND_IDX_W-1:0]      t_ind_idx;
  logic [IND_TAG_W-1:0]      t_ind_tag;

  assign t_en         = train_i.valid && train_i.slot_valid[0];
  assign t_br_pc      = train_i.start_pc + {{(VELA_PC_HW_W-VELA_FETCH_OFF_W){1'b0}}, train_i.slot_offset[0]};
  assign t_abs_off    = t_br_pc[2:0];
  assign t_cfi_type   = train_i.slot_cfi_type[0];
  assign t_taken      = train_i.slot_actual_taken[0];
  assign t_mispred    = train_i.slot_mispred[0];
  assign t_is_br      = (t_cfi_type == CFI_BR);
  assign t_is_ind     = (t_cfi_type == CFI_IND) || (t_cfi_type == CFI_ICALL);

  assign t_m_s0_elig  = train_i.meta[55];
  assign t_m_s1_elig  = train_i.meta[56];
  assign t_m_s0_is_br = train_i.meta[42];
  assign t_m_s0_off   = train_i.meta[45:43];
  assign t_m_s1_off   = train_i.meta[54:52];

  assign t_is_s0      = t_m_s0_elig && (t_abs_off == t_m_s0_off);
  assign t_is_s1      = t_m_s1_elig && (t_abs_off == t_m_s1_off) && !t_is_s0;

  // If an eligible conditional branch in s0 preceded this branch in the same 16B block,
  // it MUST have been Not-Taken (0) for execution to reach t_abs_off!
  assign t_had_prior_s0_br = t_m_s0_is_br && (t_abs_off > t_m_s0_off);
  assign t_eff_ghr         = t_had_prior_s0_br ? {train_i.meta[30:0], 1'b0} : train_i.meta[31:0];

  always_comb begin
    if (t_is_s1) begin
      t_prov_bank = train_i.meta[47:46];
      t_prov_dir  = train_i.meta[48];
      t_alt_dir   = train_i.meta[49];
      t_loop_ov   = train_i.meta[50];
    end else if (t_is_s0) begin
      t_prov_bank = train_i.meta[38:37];
      t_prov_dir  = train_i.meta[39];
      t_alt_dir   = train_i.meta[40];
      t_loop_ov   = train_i.meta[41];
    end else begin
      // Cold FTB miss: train bimodal & allocate TAGE cleanly
      t_prov_bank = 2'd0;
      t_prov_dir  = 1'b0;
      t_alt_dir   = 1'b0;
      t_loop_ov   = 1'b0;
    end
  end

  assign t_btb_set = t_br_pc[BTB_SET_W+2:3];
  assign t_btb_tag = t_br_pc[19:9] ^ t_br_pc[30:20];

  always_comb begin
    t_btb_hit     = 1'b0;
    t_btb_hit_way = 2'd0;
    for (int w = 0; w < BTB_WAYS; w++) begin
      if (btb_valid_q[t_btb_set][w] && (btb_data_q[t_btb_set][w].tag == t_btb_tag)) begin
        t_btb_hit     = 1'b1;
        t_btb_hit_way = w[1:0];
      end
    end
    t_btb_wr_way   = t_btb_hit ? t_btb_hit_way : plru_victim(btb_valid_q[t_btb_set], btb_plru_q[t_btb_set]);
    // Do not overwrite FTB taken-target with fall-through PC when a conditional branch is Not-Taken
    t_btb_do_write = t_en && (t_is_br ? t_taken : (t_taken || t_mispred));
  end

  assign t_bim_idx = t_br_pc[BIM_IDX_W-1:0];
  assign t_t1_idx  = calc_t1_idx(t_br_pc[13:0], t_eff_ghr[5:0]);
  assign t_t2_idx  = calc_t2_idx(t_br_pc[13:0], t_eff_ghr[15:0]);
  assign t_t3_idx  = calc_t3_idx(t_br_pc[13:0], t_eff_ghr);
  assign t_t1_tag  = calc_t1_tag(t_br_pc[7:0],  t_eff_ghr[5:0]);
  assign t_t2_tag  = calc_t2_tag(t_br_pc[7:0],  t_eff_ghr[15:0]);
  assign t_t3_tag  = calc_t3_tag(t_br_pc[7:0],  t_eff_ghr);

  always_comb begin
    t_need_alloc = t_en && t_is_br && t_mispred && (t_prov_bank < 2'd3) &&
                   !(t_loop_ov && (t_prov_dir == t_taken));
    t_free1      = (t_prov_bank < 2'd1) && (!t1_valid_q[t_t1_idx] || (t1_q[t_t1_idx].u == 2'd0));
    t_free2      = (t_prov_bank < 2'd2) && (!t2_valid_q[t_t2_idx] || (t2_q[t_t2_idx].u == 2'd0));
    t_free3      = (t_prov_bank < 2'd3) && (!t3_valid_q[t_t3_idx] || (t3_q[t_t3_idx].u == 2'd0));

    t_alloc_bank = 2'd0;
    t_dec_u_all  = 1'b0;

    if (t_need_alloc) begin
      if (t_free1 && (t_free2 || t_free3) && alloc_lfsr_q[0]) begin
        t_alloc_bank = t_free2 ? 2'd2 : 2'd3;
      end else if (t_free1) begin
        t_alloc_bank = 2'd1;
      end else if (t_free2 && t_free3 && alloc_lfsr_q[1]) begin
        t_alloc_bank = 2'd3;
      end else if (t_free2) begin
        t_alloc_bank = 2'd2;
      end else if (t_free3) begin
        t_alloc_bank = 2'd3;
      end else begin
        t_dec_u_all  = 1'b1;
      end
    end
  end

  assign t_loop_idx = t_br_pc[5:2];
  assign t_loop_tag = {t_br_pc[13:6], t_br_pc[1:0]};
  assign t_loop_hit = loop_valid_q[t_loop_idx] && (loop_tag_q[t_loop_idx] == t_loop_tag);
  assign t_loop_bwd = (train_i.actual_target <= t_br_pc);

  assign t_ind_idx  = t_br_pc[6:2] ^ t_eff_ghr[4:0];
  assign t_ind_tag  = {t_br_pc[14:7], t_br_pc[1:0]};

  // ==========================================================================
  // Sequential Control, Valid Vectors, Bimodal, GHR & RAS TOS (Async Reset)
  // ==========================================================================
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pc_q            <= SOC_RESET_PC[VELA_VADDR_W-1:1];
      ghr_q           <= {GHR_W{1'b0}};
      ras_tos_q       <= {VELA_RAS_W{1'b0}};
      ras_valid_q     <= {VELA_RAS_DEPTH{1'b0}};
      btb_valid_q     <= '0;
      btb_plru_q      <= '0;
      for (int i = 0; i < BIM_ENTRIES; i++) begin
        bim_q[i] <= 2'b01; // Weakly not-taken
      end
      t1_valid_q      <= {TAGE_ENTRIES{1'b0}};
      t2_valid_q      <= {TAGE_ENTRIES{1'b0}};
      t3_valid_q      <= {TAGE_ENTRIES{1'b0}};
      use_alt_on_na_q <= 4'd8;
      alloc_lfsr_q    <= 8'hA5;
      loop_valid_q    <= {LOOP_ENTRIES{1'b0}};
      ind_valid_q     <= {IND_ENTRIES{1'b0}};
    end else begin
      alloc_lfsr_q <= {alloc_lfsr_q[6:0],
                       alloc_lfsr_q[7] ^ alloc_lfsr_q[5] ^ alloc_lfsr_q[4] ^ alloc_lfsr_q[3]};

      // ----------------------------------------------------------------------
      // 1. PC, Speculative 2-Slot GHR & RAS TOS Update / Checkpoint Restore
      // ----------------------------------------------------------------------
      if (flush_i) begin
        pc_q <= flush_pc_i[VELA_VADDR_W-1:1];
      end else if (br_redir_i.valid && br_redir_i.mispred) begin
        logic [VELA_RAS_W-1:0] base_tos;
        pc_q     <= br_redir_i.target_pc[VELA_VADDR_W-1:1];
        ghr_q    <= (t_cfi_type == CFI_BR)
                    ? {t_eff_ghr[GHR_W-2:0], br_redir_i.actual_taken}
                    : t_eff_ghr;
        base_tos = train_i.meta[36:32];
        if ((t_cfi_type == CFI_CALL) || (t_cfi_type == CFI_ICALL)) begin
          logic [VELA_RAS_W-1:0] nxt_tos;
          nxt_tos              = base_tos + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
          ras_tos_q           <= nxt_tos;
          ras_valid_q[nxt_tos] <= 1'b1;
        end else if (t_cfi_type == CFI_RET) begin
          ras_tos_q <= base_tos - {{(VELA_RAS_W-1){1'b0}}, 1'b1};
        end else begin
          ras_tos_q <= base_tos;
        end
      end else if (ftq_ready_i) begin
        pc_q <= pred_target_c;

        // Exact 2-slot speculative GHR update
        if (s0_is_br) begin
          if (s0_taken_c) begin
            ghr_q <= {ghr_q[GHR_W-2:0], 1'b1};
          end else if (s1_is_br) begin
            ghr_q <= {ghr_q[GHR_W-3:0], 1'b0, s1_taken_c};
          end else begin
            ghr_q <= {ghr_q[GHR_W-2:0], 1'b0};
          end
        end else if (!s0_taken_c && s1_is_br) begin
          ghr_q <= {ghr_q[GHR_W-2:0], s1_taken_c};
        end

        // Speculative RAS push / pop for the winning taken slot
        if (pred_taken_c) begin
          if ((win_cfi_type_c == CFI_CALL) || (win_cfi_type_c == CFI_ICALL)) begin
            logic [VELA_RAS_W-1:0] nxt_tos;
            nxt_tos              = ras_tos_q + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
            ras_tos_q           <= nxt_tos;
            ras_valid_q[nxt_tos] <= 1'b1;
          end else if (win_cfi_type_c == CFI_RET) begin
            ras_tos_q <= ras_tos_q - {{(VELA_RAS_W-1){1'b0}}, 1'b1};
          end
        end

        if (btb_hit) begin
          btb_plru_q[p_btb_set] <= plru_update(btb_plru_q[p_btb_set], btb_hit_way);
        end
      end

      // ----------------------------------------------------------------------
      // 2. FTB Valid & PLRU Training
      // ----------------------------------------------------------------------
      if (t_btb_do_write) begin
        btb_valid_q[t_btb_set][t_btb_wr_way] <= 1'b1;
        btb_plru_q[t_btb_set]                <= plru_update(btb_plru_q[t_btb_set], t_btb_wr_way);
      end else if (t_en && t_btb_hit) begin
        btb_plru_q[t_btb_set]                <= plru_update(btb_plru_q[t_btb_set], t_btb_hit_way);
      end

      // ----------------------------------------------------------------------
      // 3. TAGE Base Bimodal, Valid Bits & USE_ALT_ON_NA Training
      // ----------------------------------------------------------------------
      if (t_en && t_is_br) begin
        if (t_prov_bank == 2'd0) begin
          bim_q[t_bim_idx] <= sat2_upd(bim_q[t_bim_idx], t_taken);
        end

        if ((t_prov_bank != 2'd0) && (t_prov_dir != t_alt_dir)) begin
          use_alt_on_na_q <= sat4_upd(use_alt_on_na_q, (t_alt_dir == t_taken));
        end

        if (t_alloc_bank == 2'd1) t1_valid_q[t_t1_idx] <= 1'b1;
        if (t_alloc_bank == 2'd2) t2_valid_q[t_t2_idx] <= 1'b1;
        if (t_alloc_bank == 2'd3) t3_valid_q[t_t3_idx] <= 1'b1;
      end

      // ----------------------------------------------------------------------
      // 4. Loop Predictor & ITTAGE-lite Valid Bits Training
      // ----------------------------------------------------------------------
      if (t_en && t_is_br && !t_loop_hit && t_taken && t_loop_bwd) begin
        loop_valid_q[t_loop_idx] <= 1'b1;
      end

      if (t_en && t_is_ind) begin
        ind_valid_q[t_ind_idx] <= 1'b1;
      end
    end
  end

  // ==========================================================================
  // Unreset Payload Arrays (2-Slot FTB, TAGE T1-T3, Loop, ITTAGE-lite, RAS)
  // ==========================================================================
  always_ff @(posedge clk_i) begin
    // ------------------------------------------------------------------------
    // 1. RAS Payload Push (Normal Fetch or Mispredict Call Recovery)
    // ------------------------------------------------------------------------
    if (!flush_i) begin
      if (br_redir_i.valid && br_redir_i.mispred) begin
        if ((t_cfi_type == CFI_CALL) || (t_cfi_type == CFI_ICALL)) begin
          logic [VELA_RAS_W-1:0] r_tos;
          r_tos = train_i.meta[36:32] + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
          ras_q[r_tos] <= t_br_pc +
                          (br_redir_i.is_rvc ? {{(VELA_PC_HW_W-1){1'b0}}, 1'b1}
                                             : {{(VELA_PC_HW_W-2){1'b0}}, 2'd2});
        end
      end else if (ftq_ready_i && pred_taken_c &&
                   ((win_cfi_type_c == CFI_CALL) || (win_cfi_type_c == CFI_ICALL))) begin
        logic [VELA_RAS_W-1:0] f_tos;
        f_tos = ras_tos_q + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
        ras_q[f_tos] <= {pc_q[VELA_PC_HW_W-1:3], win_abs_off_c} +
                        (win_is_rvc_c ? {{(VELA_PC_HW_W-1){1'b0}}, 1'b1}
                                      : {{(VELA_PC_HW_W-2){1'b0}}, 2'd2});
      end
    end

    // ------------------------------------------------------------------------
    // 2. 4-Way 2-Slot FTB Payload Update (maintains s0_off < s1_off invariant!)
    // ------------------------------------------------------------------------
    if (t_btb_do_write) begin
      ftb_payload_t nxt_e;
      if (t_btb_hit && CFG_2SLOT_FTB) begin
        nxt_e = btb_data_q[t_btb_set][t_btb_hit_way];
        if (nxt_e.s0_valid && (nxt_e.s0_off == t_abs_off)) begin
          // Update existing Slot 0
          nxt_e.s0_rvc  = train_i.slot_is_rvc[0];
          nxt_e.s0_type = t_cfi_type;
          nxt_e.s0_tgt  = train_i.actual_target;
        end else if (nxt_e.s1_valid && (nxt_e.s1_off == t_abs_off)) begin
          // Update existing Slot 1
          nxt_e.s1_rvc  = train_i.slot_is_rvc[0];
          nxt_e.s1_type = t_cfi_type;
          nxt_e.s1_tgt  = train_i.actual_target;
        end else if (!nxt_e.s0_valid) begin
          nxt_e.s0_valid = 1'b1;
          nxt_e.s0_off   = t_abs_off;
          nxt_e.s0_rvc   = train_i.slot_is_rvc[0];
          nxt_e.s0_type  = t_cfi_type;
          nxt_e.s0_tgt   = train_i.actual_target;
        end else if (t_abs_off < nxt_e.s0_off) begin
          // Insert earlier branch into Slot 0; shift old Slot 0 -> Slot 1
          nxt_e.s1_valid = 1'b1;
          nxt_e.s1_off   = nxt_e.s0_off;
          nxt_e.s1_rvc   = nxt_e.s0_rvc;
          nxt_e.s1_type  = nxt_e.s0_type;
          nxt_e.s1_tgt   = nxt_e.s0_tgt;
          nxt_e.s0_valid = 1'b1;
          nxt_e.s0_off   = t_abs_off;
          nxt_e.s0_rvc   = train_i.slot_is_rvc[0];
          nxt_e.s0_type  = t_cfi_type;
          nxt_e.s0_tgt   = train_i.actual_target;
        end else begin
          // Insert or replace Slot 1 (t_abs_off > nxt_e.s0_off)
          nxt_e.s1_valid = 1'b1;
          nxt_e.s1_off   = t_abs_off;
          nxt_e.s1_rvc   = train_i.slot_is_rvc[0];
          nxt_e.s1_type  = t_cfi_type;
          nxt_e.s1_tgt   = train_i.actual_target;
        end
      end else begin
        // FTB miss (or 1-slot ablation mode): allocate fresh entry with Slot 0 only
        nxt_e          = '0;
        nxt_e.tag      = t_btb_tag;
        nxt_e.s0_valid = 1'b1;
        nxt_e.s0_off   = t_abs_off;
        nxt_e.s0_rvc   = train_i.slot_is_rvc[0];
        nxt_e.s0_type  = t_cfi_type;
        nxt_e.s0_tgt   = train_i.actual_target;
        nxt_e.s1_valid = 1'b0;
      end
      btb_data_q[t_btb_set][t_btb_wr_way] <= nxt_e;
    end

    // ------------------------------------------------------------------------
    // 3. TAGE T1 / T2 / T3 Payload Update (Provider, Useful, Allocation)
    // ------------------------------------------------------------------------
    if (t_en && t_is_br) begin
      if ((t_prov_bank == 2'd1) && t1_valid_q[t_t1_idx] && (t1_q[t_t1_idx].tag == t_t1_tag)) begin
        t1_q[t_t1_idx].ctr <= sat3_upd(t1_q[t_t1_idx].ctr, t_taken);
        if (t_prov_dir != t_alt_dir) begin
          t1_q[t_t1_idx].u <= sat2_upd(t1_q[t_t1_idx].u, (t_prov_dir == t_taken));
        end
      end else if ((t_prov_bank == 2'd2) && t2_valid_q[t_t2_idx] && (t2_q[t_t2_idx].tag == t_t2_tag)) begin
        t2_q[t_t2_idx].ctr <= sat3_upd(t2_q[t_t2_idx].ctr, t_taken);
        if (t_prov_dir != t_alt_dir) begin
          t2_q[t_t2_idx].u <= sat2_upd(t2_q[t_t2_idx].u, (t_prov_dir == t_taken));
        end
      end else if ((t_prov_bank == 2'd3) && t3_valid_q[t_t3_idx] && (t3_q[t_t3_idx].tag == t_t3_tag)) begin
        t3_q[t_t3_idx].ctr <= sat3_upd(t3_q[t_t3_idx].ctr, t_taken);
        if (t_prov_dir != t_alt_dir) begin
          t3_q[t_t3_idx].u <= sat2_upd(t3_q[t_t3_idx].u, (t_prov_dir == t_taken));
        end
      end

      if (t_alloc_bank == 2'd1) begin
        t1_q[t_t1_idx].tag <= t_t1_tag;
        t1_q[t_t1_idx].ctr <= t_taken ? 3'd4 : 3'd3;
        t1_q[t_t1_idx].u   <= 2'd0;
      end else if (t_alloc_bank == 2'd2) begin
        t2_q[t_t2_idx].tag <= t_t2_tag;
        t2_q[t_t2_idx].ctr <= t_taken ? 3'd4 : 3'd3;
        t2_q[t_t2_idx].u   <= 2'd0;
      end else if (t_alloc_bank == 2'd3) begin
        t3_q[t_t3_idx].tag <= t_t3_tag;
        t3_q[t_t3_idx].ctr <= t_taken ? 3'd4 : 3'd3;
        t3_q[t_t3_idx].u   <= 2'd0;
      end else if (t_dec_u_all) begin
        if ((t_prov_bank < 2'd1) && t1_valid_q[t_t1_idx] && (t1_q[t_t1_idx].u != 2'd0)) begin
          t1_q[t_t1_idx].u <= t1_q[t_t1_idx].u - 2'd1;
        end
        if ((t_prov_bank < 2'd2) && t2_valid_q[t_t2_idx] && (t2_q[t_t2_idx].u != 2'd0)) begin
          t2_q[t_t2_idx].u <= t2_q[t_t2_idx].u - 2'd1;
        end
        if ((t_prov_bank < 2'd3) && t3_valid_q[t_t3_idx] && (t3_q[t_t3_idx].u != 2'd0)) begin
          t3_q[t_t3_idx].u <= t3_q[t_t3_idx].u - 2'd1;
        end
      end
    end

    // ------------------------------------------------------------------------
    // 4. 16-Entry Loop Predictor Payload Update & Speculative Resync
    // ------------------------------------------------------------------------
    begin
      logic [7:0] next_tr_iter;
      logic       do_loop_resync;

      next_tr_iter   = loop_train_iter_q[t_loop_idx];
      do_loop_resync = flush_i || (br_redir_i.valid && br_redir_i.mispred);

      // Speculative iteration count advance on fetch (supports s0 & s1 in same 16B block)
      if (!do_loop_resync && ftq_ready_i) begin
        if (s0_is_br && s0_loop_hit) begin
          if (s0_taken_c) begin
            loop_spec_iter_q[s0_loop_idx] <= (loop_spec_iter_q[s0_loop_idx] == 8'hFF)
                                             ? 8'hFF
                                             : (loop_spec_iter_q[s0_loop_idx] + 8'd1);
          end else begin
            loop_spec_iter_q[s0_loop_idx] <= 8'd0;
          end
        end
        if (!s0_taken_c && s1_is_br && s1_loop_hit) begin
          if (s1_taken_c) begin
            loop_spec_iter_q[s1_loop_idx] <= (loop_spec_iter_q[s1_loop_idx] == 8'hFF)
                                             ? 8'hFF
                                             : (loop_spec_iter_q[s1_loop_idx] + 8'd1);
          end else begin
            loop_spec_iter_q[s1_loop_idx] <= 8'd0;
          end
        end
      end

      // Trained loop count & confidence update
      if (t_en && t_is_br) begin
        if (t_loop_hit) begin
          if (t_taken) begin
            if (((loop_conf_q[t_loop_idx] == 2'b11) && (loop_trip_q[t_loop_idx] != 8'd0) &&
                 (loop_train_iter_q[t_loop_idx] == loop_trip_q[t_loop_idx])) ||
                (loop_train_iter_q[t_loop_idx] == 8'hFF)) begin
              next_tr_iter                  = 8'd0;
              loop_trip_q[t_loop_idx]      <= 8'd0;
              loop_conf_q[t_loop_idx]      <= 2'd0;
            end else begin
              next_tr_iter                  = loop_train_iter_q[t_loop_idx] + 8'd1;
            end
          end else begin
            if (loop_train_iter_q[t_loop_idx] == 8'd0) begin
              loop_trip_q[t_loop_idx] <= 8'd0;
              loop_conf_q[t_loop_idx] <= 2'd0;
            end else if (loop_train_iter_q[t_loop_idx] == loop_trip_q[t_loop_idx]) begin
              if (loop_conf_q[t_loop_idx] != 2'b11) begin
                loop_conf_q[t_loop_idx] <= loop_conf_q[t_loop_idx] + 2'd1;
              end
            end else begin
              loop_trip_q[t_loop_idx] <= loop_train_iter_q[t_loop_idx];
              loop_conf_q[t_loop_idx] <= 2'd1;
            end
            next_tr_iter = 8'd0;
          end
          loop_train_iter_q[t_loop_idx] <= next_tr_iter;
        end else if (t_taken && t_loop_bwd) begin
          next_tr_iter                  = 8'd1;
          loop_tag_q[t_loop_idx]       <= t_loop_tag;
          loop_train_iter_q[t_loop_idx] <= 8'd1;
          loop_spec_iter_q[t_loop_idx]  <= 8'd1;
          loop_trip_q[t_loop_idx]      <= 8'd0;
          loop_conf_q[t_loop_idx]      <= 2'd0;
        end
      end

      if (do_loop_resync) begin
        for (int i = 0; i < LOOP_ENTRIES; i++) begin
          if (t_en && t_is_br && (i[LOOP_IDX_W-1:0] == t_loop_idx) &&
              (t_loop_hit || (t_taken && t_loop_bwd))) begin
            loop_spec_iter_q[i] <= next_tr_iter;
          end else begin
            loop_spec_iter_q[i] <= loop_train_iter_q[i];
          end
        end
      end
    end

    // ------------------------------------------------------------------------
    // 5. 32-Entry ITTAGE-lite Indirect Target Cache Update
    // ------------------------------------------------------------------------
    if (t_en && t_is_ind) begin
      ind_tag_q[t_ind_idx] <= t_ind_tag;
      ind_tgt_q[t_ind_idx] <= train_i.actual_target;
    end
  end

  wire unused_bpu_ok = (^flush_pc_i[63:VELA_VADDR_W]) ^ flush_pc_i[0] ^
                       (^br_redir_i) ^ (^train_i) ^ (^btb_hit_e.tag);
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 Frontier Hybrid BPU v2 (Full Architectural 3-Stage Overriding BPU)
//
// 3-Stage Overriding Pipeline (CFG_OVER_PIPE = 1; or ideal 1-cyc when CFG_OVER_PIPE = 0):
//   - Stage 1 (S1, 0-bubble):
//       * 32-entry Fully-Associative 2-Slot uFTB (100% isomorphic with Main FTB, 31-bit Tree PLRU)
//       * 32-entry Return Address Stack (RAS)
//   - Stage 2 (S2, +1-cycle override):
//       * 1024-entry (256 sets x 4 ways, Tree PLRU) 2-Slot Main FTB
//       * 4096 x 2b Base Bimodal
//       * 6-Table Geometric TAGE (L = {6, 16, 36, 80, 160, 320} when CFG_LONG_TAGE=1;
//         3-Table {6, 16, 32} when CFG_LONG_TAGE=0; 512 entries/table, 11b tag, 3b ctr, 2b u, USE_ALT_ON_NA)
//       * 32-entry Loop Predictor with speculative iter tracking & resync
//   - Stage 3 (S3, +2-cycle override):
//       * 12-Table Multiperspective Hashed Perceptron (256 x 6b signed each:
//         BIAS+GH4, GH12/24/48/96/180, PATH 24x8b, BLURRY 16x8b, LHT 256x16b,
//         IMLI 8b, MODHIST 32x16b, RECENCY 8x10b MRU stack)
//       * Whole-RF RUNLTS Data-Aware Perspective (live 32x12b RF digest via wb_dig_i[0..1],
//         4-write sequence hash + ABI a0/a1/a2/t0/s0 digest, two 512x6b signed tables,
//         64-entry 4b signed PC confidence gates)
//       * Online Meta-Weighted SGD Fusion (6 x 6b signed w_tage_q + adaptive theta_q)
//       * 4-Table Geometric ITTAGE (4 x 64 entries, L = {0, 4, 12, 28}, 10b tag, 2b u)
//       * Low-confidence branch tagging (pred_o.low_conf)
//   - Lossless 320-bit GHR + 24-bit PHR + 5-bit RAS-TOS Checkpoint/Restore via 32-entry
//     internal snapshot table indexed by snap_id = pred_o.meta[4:0].

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"

module vela_bpu_v2 #(
  parameter bit CFG_OVER_PIPE = 1'b1, // 1=zero-startup-bubble 3-stage overriding (S1 0c, S2 +1c, S3 +2c); 0=ideal 1c
  parameter bit CFG_LONG_TAGE = 1'b1, // 1=6-table TAGE {6,16,36,80,160,320}; 0=3-table {6,16,32}
  parameter bit CFG_MP_PERC   = 1'b1, // 1=Multiperspective Perceptron + online meta-weighted fusion
  parameter bit CFG_RUNLTS    = 1'b1, // 1=Whole-RF RUNLTS data-aware perspective via wb_dig_i
  parameter bit CFG_ITTAGE          = 1'b1, // 1=4-table geometric ITTAGE (4x64 / 4x128)
  parameter bit CFG_BPU_64K         = 1'b0, // 1=Full ~56 KB M3 SRAM-class capacity; 0=Compact ~26 KB
  parameter bit CFG_UNALIGNED_FETCH = 1'b0, // 1=Unaligned 16B within-64B fetch window (exact start_pc FTB)
  parameter bit CFG_VAL_AWARE       = 1'b0, // 1=Value-aware TAGE protection (protect heavy-cost branches)
  parameter bit CFG_SILENT_GHR      = 1'b1, // M18 T1A: Zero-bubble silent GHR forward on NT S1/S2 GHR-only mismatch
  parameter bit CFG_UFTB_FIX        = 1'b1, // M18 T1B: Fix uFTB tag-check sync, anti-S3 ping-pong, taken-only refill, priority
  parameter bit CFG_TAGE_FIX        = 1'b1, // M18 T1C: Fix TAGE len-scaled PHR + PC salt + 16E use_alt + ITTAGE L=0 g[0] bug
  parameter bit CFG_SC_GATE         = 1'b1, // M18 T1D: Confidence-gated S3 MP-Perceptron override over strong TAGE
  parameter bit CFG_UFTB_SA         = 1'b1, // M18 T2A: 1=4-Way Set-Associative SRAM-mappable uFTB (16b tag); 0=Legacy FA
  parameter int CFG_UFTB_SETS       = 128,  // M18 T2A: Sets when CFG_UFTB_SA=1 (128->512E default, 64->256E compact)
  parameter int CFG_FTB_SETS        = 2048, // M18 T2B: Main FTB sets override (2048->8192E default, 1024->4096E compact, 0=legacy)
  parameter bit CFG_FTB_TAG16       = 1'b1, // M18 T2B: 1=16-bit full-coverage bijective XOR-folded FTB tag; 0=12-bit legacy
  parameter bit CFG_TAGE_BIG        = 1'b1, // M18 T2C: 1=8-Table x 2048E TAGE (L={4,9,18,36,72,144,240,320}, 12b tag) + 16K Bimodal
  parameter bit CFG_ITTAGE_BIG      = 1'b1  // M18 T2D: 1=6-Table x 256E ITTAGE (L={0,4,12,28,64,128}, 12b tag)
) (
  input  logic                                    clk_i,
  input  logic                                    rst_ni,
  input  logic                                    flush_i,
  input  logic [VELA_XLEN-1:0]                      flush_pc_i,
  input  br_redir_t                               br_redir_i,
  input  ifu_phantom_redir_t                      ifu_phantom_redir_i,
  input  logic [VELA_PC_HW_W-1:0]                   redir_start_pc_i,
  input  logic [VELA_BPU_META_W-1:0]                redir_meta_i,
  input  bpu_train_t                              train_i,
  input  logic                                    train_heavy_mispred_i,
  input  bpu_wb_dig_t [VELA_WB_DIG_PORTS-1:0]       wb_dig_i,

  input  logic                                    ftq_ready_i,
  input  logic [VELA_FTQ_W-1:0]                     ftq_alloc_idx_i,
  output bpu_pred_t                               pred_o,
  output bpu_ovrd_t                               bpu_ovrd_o,
  output bpu_s3_meta_t                            s3_meta_o,

  output logic [31:0]                             cnt_s1_hit_o,
  output logic [31:0]                             cnt_s2_ovrd_o,
  output logic [31:0]                             cnt_s3_ovrd_o,
  output logic [31:0]                             cnt_runlts_flip_o
);
  // ==========================================================================
  // 1. Local Geometry Parameters & Packed Internal Structs
  // ==========================================================================
  localparam int GHR_W        = VELA_GHR_W; // 320
  localparam int PHR_W        = 24;
  localparam int BLK_TAG_W    = VELA_PC_HW_W;                  // 38b (exact start_pc or zero-padded aligned)
  localparam int SNAP_ENTRIES = VELA_FTQ_ENTRIES;              // 32 (1:1 bijection with FTQ)
  localparam int SNAP_W       = VELA_FTQ_W;                    // 5

  // S1: Legacy 32/64-entry FA uFTB OR M18 4-Way Set-Associative SRAM-mappable uFTB (256E/512E, 16b tag)
  localparam int UFTB_ENTRIES    = CFG_UFTB_SA ? 4 : (CFG_BPU_64K ? 64 : 32);
  localparam int UFTB_IDX_W      = CFG_UFTB_SA ? 2 : (CFG_BPU_64K ? 6  : 5);
  localparam int UFTB_SA_SETS    = CFG_UFTB_SA ? CFG_UFTB_SETS : 16;
  localparam int UFTB_SA_SET_W   = $clog2(UFTB_SA_SETS);
  localparam int UFTB_SA_WAYS    = 4;
  localparam int UFTB_SA_TAG_W   = 16;

  // S2: Main FTB (Legacy 1024/2048E or M18 4096E/8192E, 4-way, 12b or 16b full-coverage tag)
  localparam int BTB_SETS        = (CFG_FTB_SETS > 0) ? CFG_FTB_SETS : (CFG_BPU_64K ? 512 : 256);
  localparam int BTB_SET_W       = $clog2(BTB_SETS);
  localparam int BTB_WAYS        = 4;
  localparam int BTB_TAG_W       = CFG_FTB_TAG16 ? 16 : 12;

  // S2: Bimodal (4K/8K/16K x 2b) + Geometric TAGE (6x512/1024 11b-tag OR 8x2048 12b-tag)
  localparam int BIM_ENTRIES     = CFG_TAGE_BIG ? 16384 : (CFG_BPU_64K ? 8192 : 4096);
  localparam int BIM_IDX_W       = CFG_TAGE_BIG ? 14    : (CFG_BPU_64K ? 13   : 12);
  localparam int TAGE_NT         = CFG_TAGE_BIG ? 8 : 6;
  localparam int TAGE_ENTRIES    = CFG_TAGE_BIG ? 2048 : (CFG_BPU_64K ? 1024 : 512);
  localparam int TAGE_IDX_W      = CFG_TAGE_BIG ? 11   : (CFG_BPU_64K ? 10   : 9);
  localparam int TAGE_TAG_W      = CFG_TAGE_BIG ? 12 : 11;

  // S2: 32/64-entry Loop Predictor
  localparam int LOOP_ENTRIES = CFG_BPU_64K ? 64 : 32;
  localparam int LOOP_IDX_W   = CFG_BPU_64K ? 6  : 5;
  localparam int LOOP_TAG_W   = 10;

  // S3: 12-Table MP-Perceptron (256/512 x 6b signed each)
  localparam int MP_NT        = 12;
  localparam int MP_ENTRIES   = CFG_BPU_64K ? 512 : 256;
  localparam int MP_IDX_W     = CFG_BPU_64K ? 9   : 8;
  localparam int PATH_LEN     = 24;
  localparam int BLURRY_LEN   = 16;
  localparam int LHT_ENTRIES  = 256;
  localparam int MOD_BUCKETS  = 32;
  localparam int REC_DEPTH    = 8;

  // S3: Whole-RF RUNLTS (32 x 12b live RF, two 512/1024 x 6b signed tables, 64 x 4b gates)
  localparam int WRF_ENTRIES  = CFG_BPU_64K ? 1024 : 512;
  localparam int WRF_IDX_W    = CFG_BPU_64K ? 10   : 9;
  localparam int WRF_GATES    = 64;
  localparam int WRF_GATE_W   = 6;

  // S3: Geometric ITTAGE (Legacy 4x64/128 10b-tag L={0,4,12,28} OR M18 6x256 12b-tag L={0,4,12,28,64,128})
  localparam int ITT_NT       = CFG_ITTAGE_BIG ? 6   : 4;
  localparam int ITT_ENTRIES  = CFG_ITTAGE_BIG ? 256 : (CFG_BPU_64K ? 128 : 64);
  localparam int ITT_IDX_W    = CFG_ITTAGE_BIG ? 8   : (CFG_BPU_64K ? 7   : 6);
  localparam int ITT_TAG_W    = CFG_ITTAGE_BIG ? 12  : 10;

  typedef struct packed {
    logic [BLK_TAG_W-1:0]      blk_tag;
    logic                      s0_valid;
    logic [VELA_FETCH_OFF_W-1:0] s0_off;
    logic                      s0_rvc;
    logic [2:0]                s0_type;
    logic [VELA_PC_HW_W-1:0]     s0_tgt;
    logic [1:0]                s0_ctr;
    logic                      s1_valid;
    logic [VELA_FETCH_OFF_W-1:0] s1_off;
    logic                      s1_rvc;
    logic [2:0]                s1_type;
    logic [VELA_PC_HW_W-1:0]     s1_tgt;
    logic [1:0]                s1_ctr;
  } uftb_entry_t;

  typedef struct packed {
    logic [UFTB_SA_TAG_W-1:0]  tag;
    logic                      s0_valid;
    logic [VELA_FETCH_OFF_W-1:0] s0_off;
    logic                      s0_rvc;
    logic [2:0]                s0_type;
    logic [VELA_PC_HW_W-1:0]     s0_tgt;
    logic [1:0]                s0_ctr;
    logic                      s1_valid;
    logic [VELA_FETCH_OFF_W-1:0] s1_off;
    logic                      s1_rvc;
    logic [2:0]                s1_type;
    logic [VELA_PC_HW_W-1:0]     s1_tgt;
    logic [1:0]                s1_ctr;
  } uftb_sa_entry_t;

  typedef struct packed {
    logic [BTB_TAG_W-1:0]      tag;
    logic                      s0_valid;
    logic [VELA_FETCH_OFF_W-1:0] s0_off;
    logic                      s0_rvc;
    logic [2:0]                s0_type;
    logic [VELA_PC_HW_W-1:0]     s0_tgt;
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

  typedef struct packed {
    logic [ITT_TAG_W-1:0]      tag;
    logic [VELA_PC_HW_W-1:0]     tgt;
    logic [1:0]                u;
  } ittage_entry_t;

  // S1 -> S2 Pipeline Register Payload
  typedef struct packed {
    logic [VELA_FTQ_W-1:0]       ftq_idx;
    logic [VELA_PC_HW_W-1:0]     start_pc;
    logic [GHR_W-1:0]          entry_ghr;
    logic [PHR_W-1:0]          entry_phr;
    logic [VELA_RAS_W-1:0]       entry_ras_tos;
    logic [VELA_PC_HW_W-1:0]     entry_ras_top_val;
    logic                      s1_hit;
    logic [UFTB_IDX_W-1:0]     s1_uftb_idx;
    logic [VELA_PC_HW_W-1:0]     s1_next_pc;
    logic                      s1_taken_any;
    logic                      s1_taken_slot;
    logic [1:0]                s1_ghr_sh_cnt;
    logic [1:0]                s1_ghr_sh_bits;
    logic                      s1_phr_bit;
    logic [VELA_RAS_W-1:0]       s1_ras_tos_next;
  } s2_pipe_t;

  // S2 -> S3 Pipeline Register Payload
  typedef struct packed {
    logic [VELA_FTQ_W-1:0]       ftq_idx;
    logic                      s1_hit;
    logic [UFTB_IDX_W-1:0]     s1_uftb_idx;
    logic [VELA_PC_HW_W-1:0]     start_pc;
    logic [GHR_W-1:0]          entry_ghr;
    logic [PHR_W-1:0]          entry_phr;
    logic [VELA_RAS_W-1:0]       entry_ras_tos;
    logic [VELA_PC_HW_W-1:0]     entry_ras_top_val;
    logic                      s0_elig;
    logic [VELA_FETCH_OFF_W-1:0] s0_off;
    logic                      s0_rvc;
    logic [2:0]                s0_type;
    logic [VELA_PC_HW_W-1:0]     s0_tgt;
    logic [3:0]                s0_prov_bank;
    logic                      s0_prov_dir;
    logic                      s0_alt_dir;
    logic                      s0_prov_weak;
    logic                      s0_tage_dir;
    logic [2:0]                s0_tage_bkt;
    logic                      s0_loop_ov;
    logic                      s1_elig;
    logic [VELA_FETCH_OFF_W-1:0] s1_off;
    logic                      s1_rvc;
    logic [2:0]                s1_type;
    logic [VELA_PC_HW_W-1:0]     s1_tgt;
    logic [3:0]                s1_prov_bank;
    logic                      s1_prov_dir;
    logic                      s1_alt_dir;
    logic                      s1_prov_weak;
    logic                      s1_tage_dir;
    logic [2:0]                s1_tage_bkt;
    logic                      s1_loop_ov;
    logic [VELA_PC_HW_W-1:0]     s2_next_pc;
    logic                      s2_taken_any;
    logic                      s2_taken_slot;
    logic [1:0]                s2_ghr_sh_cnt;
    logic [1:0]                s2_ghr_sh_bits;
    logic                      s2_phr_bit;
    logic [VELA_RAS_W-1:0]       s2_ras_tos_next;
  } s3_pipe_t;

  // ==========================================================================
  // 2. Architectural / Control State (Async Reset)
  // ==========================================================================
  logic [VELA_PC_HW_W-1:0]                pc_q;
  logic [GHR_W-1:0]                     ghr_q;
  logic [PHR_W-1:0]                     phr_q;
  logic [VELA_RAS_W-1:0]                  ras_tos_q;
  logic [VELA_RAS_DEPTH-1:0]              ras_valid_q;
  logic [SNAP_W-1:0]                    snap_ptr_q;

  // 3-Stage Pipeline Valid Registers
  logic                                 s2_valid_q;
  logic                                 s3_valid_q;
  s2_pipe_t                             s2_reg_q;
  s3_pipe_t                             s3_reg_q;

  // Performance Counters
  logic [31:0]                          cnt_s1_hit_q;
  logic [31:0]                          cnt_s2_ovrd_q;
  logic [31:0]                          cnt_s3_ovrd_q;
  logic [31:0]                          cnt_runlts_flip_q;

  assign cnt_s1_hit_o      = cnt_s1_hit_q;
  assign cnt_s2_ovrd_o     = cnt_s2_ovrd_q;
  assign cnt_s3_ovrd_o     = cnt_s3_ovrd_q;
  assign cnt_runlts_flip_o = cnt_runlts_flip_q;

  // S1 uFTB Control (Legacy FA + M18 4-Way Set-Associative)
  logic [UFTB_ENTRIES-1:0]                       uftb_valid_q;
  logic [UFTB_ENTRIES-2:0]                       uftb_plru_q;
  logic [UFTB_SA_SETS-1:0][UFTB_SA_WAYS-1:0]     uftb_sa_valid_q;
  logic [UFTB_SA_SETS-1:0][2:0]                  uftb_sa_plru_q;

  // S2 Main FTB / Bimodal / TAGE / Loop Control
  logic [BTB_SETS-1:0][BTB_WAYS-1:0]    btb_valid_q;
  logic [BTB_SETS-1:0][2:0]             btb_plru_q;
  logic [BIM_ENTRIES-1:0][1:0]          bim_q;
  logic [7:0][TAGE_ENTRIES-1:0]         tage_valid_q;
  logic [3:0]                           use_alt_on_na_q;
  logic [3:0]                           use_alt_tbl_q [0:15];
  logic [7:0]                           alloc_lfsr_q;
  logic [7:0]                           tage_br_cnt_q;
  logic [TAGE_IDX_W-1:0]                tage_scrub_row_q;
  logic [LOOP_ENTRIES-1:0]              loop_valid_q;

  // S3 Online Meta-Weights, Adaptive Threshold, MP Histories, RUNLTS Gates, ITTAGE Valid
  logic signed [5:0]                    w_tage_q [0:5];
  logic [7:0]                           theta_q;
  logic signed [6:0]                    tc_q;
  logic [7:0]                           imli_cnt_q;
  logic [7:0]                           last_blurry_q;
  logic [VELA_ARCH_REGS-1:0]              wrf_valid_q;
  logic [2:0]                           wrf_seq_cnt_q;
  logic [3:0]                           wrf_seq_is_ld_q;
  logic [3:0][VELA_AREG_W-1:0]            wrf_seq_rd_q;
  logic [3:0][VELA_WB_DIG_W-1:0]          wrf_seq_dig_q;
  logic [2:0]                           wrf_last_abi_q; // 0=none, 1=a0, 2=a1, 3=a2, 4=t0, 5=s0
  logic signed [3:0]                    wrf_seq_gate_q [0:WRF_GATES-1];
  logic signed [3:0]                    wrf_abi_gate_q [0:WRF_GATES-1];
  logic [5:0][ITT_ENTRIES-1:0]          itt_valid_q;
  logic [MP_NT-1:0][MP_ENTRIES-1:0]     mp_valid_q;
  logic [WRF_ENTRIES-1:0]               wrf_seq_valid_q;
  logic [WRF_ENTRIES-1:0]               wrf_abi_valid_q;
  logic [LHT_ENTRIES-1:0]               lht_valid_q;

  // ==========================================================================
  // 3. Large Payload Arrays (Unreset for Optimal DFF Mapping)
  // ==========================================================================
  uftb_entry_t                          uftb_data_q    [0:UFTB_ENTRIES-1];
  uftb_sa_entry_t [UFTB_SA_WAYS-1:0]    uftb_sa_data_q [0:UFTB_SA_SETS-1];
  logic [VELA_PC_HW_W-1:0]                ras_q          [0:VELA_RAS_DEPTH-1];

  ftb_payload_t [BTB_WAYS-1:0]          btb_data_q  [0:BTB_SETS-1];
  tage_entry_t                          tage_t0_q   [0:TAGE_ENTRIES-1];
  tage_entry_t                          tage_t1_q   [0:TAGE_ENTRIES-1];
  tage_entry_t                          tage_t2_q   [0:TAGE_ENTRIES-1];
  tage_entry_t                          tage_t3_q   [0:TAGE_ENTRIES-1];
  tage_entry_t                          tage_t4_q   [0:TAGE_ENTRIES-1];
  tage_entry_t                          tage_t5_q   [0:TAGE_ENTRIES-1];
  localparam int TAGE_EXT_N = CFG_TAGE_BIG ? TAGE_ENTRIES : 2;
  localparam int TAGE_EXT_W = CFG_TAGE_BIG ? TAGE_IDX_W : 1;
  tage_entry_t                          tage_t6_q   [0:TAGE_EXT_N-1];
  tage_entry_t                          tage_t7_q   [0:TAGE_EXT_N-1];

  logic [LOOP_TAG_W-1:0]                loop_tag_q        [0:LOOP_ENTRIES-1];
  logic [7:0]                           loop_train_iter_q [0:LOOP_ENTRIES-1];
  logic [7:0]                           loop_spec_iter_q  [0:LOOP_ENTRIES-1];
  logic [7:0]                           loop_trip_q       [0:LOOP_ENTRIES-1];
  logic [1:0]                           loop_conf_q       [0:LOOP_ENTRIES-1];

  // S3 MP-Perceptron Tables & Histories (reset weights to 0 on async reset for deterministic convergence)
  logic signed [5:0]                    mp_w_q        [0:MP_NT-1][0:MP_ENTRIES-1];
  logic [7:0]                           path_ring_q   [0:PATH_LEN-1];
  logic [7:0]                           blurry_ring_q [0:BLURRY_LEN-1];
  logic [15:0]                          lht_q         [0:LHT_ENTRIES-1];
  logic [15:0]                          mod_hist_q    [0:MOD_BUCKETS-1];
  logic [9:0]                           recency_q     [0:REC_DEPTH-1];

  // S3 Whole-RF RUNLTS Live Register Digest & Weight Tables
  logic [VELA_WB_DIG_W-1:0]               wrf_dig_q     [0:VELA_ARCH_REGS-1];
  logic signed [5:0]                    sc_wrf_seq_q  [0:WRF_ENTRIES-1];
  logic signed [5:0]                    sc_wrf_abi_q  [0:WRF_ENTRIES-1];

  // S3 4/6-Table Geometric ITTAGE
  ittage_entry_t                        itt_t0_q      [0:ITT_ENTRIES-1];
  ittage_entry_t                        itt_t1_q      [0:ITT_ENTRIES-1];
  ittage_entry_t                        itt_t2_q      [0:ITT_ENTRIES-1];
  ittage_entry_t                        itt_t3_q      [0:ITT_ENTRIES-1];
  localparam int ITT_EXT_N = CFG_ITTAGE_BIG ? ITT_ENTRIES : 2;
  localparam int ITT_EXT_W = CFG_ITTAGE_BIG ? ITT_IDX_W : 1;
  ittage_entry_t                        itt_t4_q      [0:ITT_EXT_N-1];
  ittage_entry_t                        itt_t5_q      [0:ITT_EXT_N-1];

  // 64-Entry Exact Snapshot Table (indexed by snap_id[5:0] = {meta[122], meta[4:0]})
  logic [GHR_W-1:0]                     snap_ghr_q        [0:SNAP_ENTRIES-1];
  logic [PHR_W-1:0]                     snap_phr_q        [0:SNAP_ENTRIES-1];
  logic [VELA_RAS_W-1:0]                  snap_ras_tos_q    [0:SNAP_ENTRIES-1];
  logic [MP_NT-1:0][MP_IDX_W-1:0]       snap_s0_mp_idx_q  [0:SNAP_ENTRIES-1];
  logic [MP_NT-1:0][MP_IDX_W-1:0]       snap_s1_mp_idx_q  [0:SNAP_ENTRIES-1];
  logic [WRF_IDX_W-1:0]                 snap_s0_wseq_q    [0:SNAP_ENTRIES-1];
  logic [WRF_IDX_W-1:0]                 snap_s0_wabi_q    [0:SNAP_ENTRIES-1];
  logic [WRF_IDX_W-1:0]                 snap_s1_wseq_q    [0:SNAP_ENTRIES-1];
  logic [WRF_IDX_W-1:0]                 snap_s1_wabi_q    [0:SNAP_ENTRIES-1];

  // ==========================================================================
  // 4. Helper Functions (Folding, Hashing, Saturation, PLRU)
  // ==========================================================================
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

  function automatic logic signed [3:0] sat_s4_upd(input logic signed [3:0] c, input logic up);
    if (up) sat_s4_upd = (c == 4'sd7)  ? 4'sd7  : (c + 4'sd1);
    else    sat_s4_upd = (c == -4'sd8) ? -4'sd8 : (c - 4'sd1);
  endfunction

  function automatic logic signed [5:0] sat_s6_upd(input logic signed [5:0] c, input logic up);
    if (up) sat_s6_upd = (c == 6'sd31)  ? 6'sd31  : (c + 6'sd1);
    else    sat_s6_upd = (c == -6'sd32) ? -6'sd32 : (c - 6'sd1);
  endfunction

  function automatic logic signed [5:0] sat_u5_upd(input logic signed [5:0] c, input logic up);
    if (up) sat_u5_upd = (c >= 6'sd31) ? 6'sd31 : (c + 6'sd1);
    else    sat_u5_upd = (c <= 6'sd0)  ? 6'sd0  : (c - 6'sd1);
  endfunction

  function automatic logic [2:0] plru4_update(input logic [2:0] cur, input logic [1:0] way);
    logic [2:0] nxt;
    nxt = cur;
    case (way)
      2'd0:    begin nxt[0] = 1'b1; nxt[1] = 1'b1; end
      2'd1:    begin nxt[0] = 1'b1; nxt[1] = 1'b0; end
      2'd2:    begin nxt[0] = 1'b0; nxt[2] = 1'b1; end
      default: begin nxt[0] = 1'b0; nxt[2] = 1'b0; end
    endcase
    plru4_update = nxt;
  endfunction

  function automatic logic [1:0] plru4_victim(
    input logic [BTB_WAYS-1:0] valids,
    input logic [2:0]          plru
  );
    if      (!valids[0]) plru4_victim = 2'd0;
    else if (!valids[1]) plru4_victim = 2'd1;
    else if (!valids[2]) plru4_victim = 2'd2;
    else if (!valids[3]) plru4_victim = 2'd3;
    else if (!plru[0])   plru4_victim = plru[1] ? 2'd1 : 2'd0;
    else                 plru4_victim = plru[2] ? 2'd3 : 2'd2;
  endfunction

  // Parameterized 32/64-entry Binary Tree PLRU
  function automatic logic [UFTB_ENTRIES-2:0] plru_uftb_update(
    input logic [UFTB_ENTRIES-2:0] cur,
    input logic [UFTB_IDX_W-1:0]   idx
  );
    logic [UFTB_ENTRIES-2:0] nxt;
    logic [UFTB_IDX_W-1:0]   node_id;
    nxt     = cur;
    node_id = {UFTB_IDX_W{1'b0}};
    for (int lvl = UFTB_IDX_W-1; lvl >= 0; lvl--) begin
      nxt[node_id] = ~idx[lvl];
      node_id      = {node_id[UFTB_IDX_W-2:0], 1'b0} +
                     (idx[lvl] ? {{(UFTB_IDX_W-2){1'b0}}, 2'd2} : {{(UFTB_IDX_W-1){1'b0}}, 1'b1});
    end
    plru_uftb_update = nxt;
  endfunction

  function automatic logic [UFTB_IDX_W-1:0] plru_uftb_victim(
    input logic [UFTB_ENTRIES-1:0] valids,
    input logic [UFTB_ENTRIES-2:0] plru
  );
    logic                  found_inv;
    logic [UFTB_IDX_W-1:0] inv_idx;
    logic [UFTB_IDX_W-1:0] node_id;
    logic [UFTB_IDX_W-1:0] vic;
    logic                  dir;
    found_inv = 1'b0;
    inv_idx   = {UFTB_IDX_W{1'b0}};
    for (int i = UFTB_ENTRIES-1; i >= 0; i--) begin
      if (!valids[i]) begin
        found_inv = 1'b1;
        inv_idx   = i[UFTB_IDX_W-1:0];
      end
    end
    if (found_inv) begin
      plru_uftb_victim = inv_idx;
    end else begin
      node_id = {UFTB_IDX_W{1'b0}};
      vic     = {UFTB_IDX_W{1'b0}};
      for (int lvl = UFTB_IDX_W-1; lvl >= 0; lvl--) begin
        dir      = plru[node_id];
        vic[lvl] = dir;
        node_id  = {node_id[UFTB_IDX_W-2:0], 1'b0} +
                   (dir ? {{(UFTB_IDX_W-2){1'b0}}, 2'd2} : {{(UFTB_IDX_W-1){1'b0}}, 1'b1});
      end
      plru_uftb_victim = vic;
    end
  endfunction

  // XOR-Folding Functions for 320-bit GHR (zero variable part-selects -> Verilator & tooling clean)
  function automatic logic [8:0] fold_ghr_9(input logic [GHR_W-1:0] g, input int len);
    logic [8:0] res;
    res = 9'd0;
    for (int b = 0; b < GHR_W; b++) begin
      if (b < len) res[b % 9] = res[b % 9] ^ g[b];
    end
    fold_ghr_9 = res;
  endfunction

  function automatic logic [10:0] fold_ghr_11(input logic [GHR_W-1:0] g, input int len);
    logic [10:0] res;
    res = 11'd0;
    for (int b = 0; b < GHR_W; b++) begin
      if (b < len) res[b % 11] = res[b % 11] ^ g[b];
    end
    fold_ghr_11 = res;
  endfunction

  function automatic logic [9:0] fold_ghr_10(input logic [GHR_W-1:0] g, input int len);
    logic [9:0] res;
    res = 10'd0;
    for (int b = 0; b < GHR_W; b++) begin
      if (b < len) res[b % 10] = res[b % 10] ^ g[b];
    end
    fold_ghr_10 = res;
  endfunction

  function automatic logic [11:0] fold_ghr_12(input logic [GHR_W-1:0] g, input int len);
    logic [11:0] res;
    res = 12'd0;
    for (int b = 0; b < GHR_W; b++) begin
      if (b < len) res[b % 12] = res[b % 12] ^ g[b];
    end
    fold_ghr_12 = res;
  endfunction

  function automatic logic [7:0] fold_ghr_8(input logic [GHR_W-1:0] g, input int len);
    logic [7:0] res;
    res = 8'd0;
    for (int b = 0; b < 180; b++) begin
      if (b < len) res[b % 8] = res[b % 8] ^ g[b];
    end
    fold_ghr_8 = res;
  endfunction

  function automatic logic [7:0] fold_phr_8(input logic [PHR_W-1:0] p, input int len);
    logic [7:0] res;
    res = 8'd0;
    for (int b = 0; b < PHR_W; b++) begin
      if (b < len) res[b % 8] = res[b % 8] ^ p[b];
    end
    fold_phr_8 = res;
  endfunction

  function automatic logic [11:0] fold_phr_12(input logic [PHR_W-1:0] p, input int len);
    logic [11:0] res;
    res = 12'd0;
    for (int b = 0; b < PHR_W; b++) begin
      if (b < len) res[b % 12] = res[b % 12] ^ p[b];
    end
    fold_phr_12 = res;
  endfunction

  function automatic logic [5:0] fold_ghr_6(input logic [GHR_W-1:0] g, input int len);
    logic [5:0] res;
    res = 6'd0;
    for (int b = 0; b < 28; b++) begin
      if (b < len) res[b % 6] = res[b % 6] ^ g[b];
    end
    fold_ghr_6 = res;
  endfunction

  function automatic logic [5:0] fold_phr_6(input logic [PHR_W-1:0] p, input int len);
    logic [5:0] res;
    res = 6'd0;
    for (int b = 0; b < PHR_W; b++) begin
      if (b < len) res[b % 6] = res[b % 6] ^ p[b];
    end
    fold_phr_6 = res;
  endfunction

  function automatic logic [9:0] fold_phr_10(input logic [PHR_W-1:0] p, input int len);
    logic [9:0] res;
    res = 10'd0;
    for (int b = 0; b < PHR_W; b++) begin
      if (b < len) res[b % 10] = res[b % 10] ^ p[b];
    end
    fold_phr_10 = res;
  endfunction

  // TAGE Index & Tag Calculations (512 / 1024 / 2048 entries, 11-bit or 12-bit tags)
  /* verilator lint_off UNUSED */
  function automatic logic [TAGE_IDX_W-1:0] calc_tage_idx(
    input logic [17:0]           pc_lo,
    input logic [GHR_W-1:0]      g,
    input logic [PHR_W-1:0]      p,
    input int                    len,
    input int                    t_id
  );
    logic [10:0] f11;
    logic [10:0] p_f11;
    logic [10:0] pc_m11;
    logic [10:0] f10_ext;
    logic [10:0] f9_ext;
    logic [9:0]  p_f10;
    logic [8:0]  p_f9;
    logic [9:0]  pc_m10;
    logic [8:0]  pc_m9;
    if (CFG_TAGE_FIX || CFG_TAGE_BIG) begin
      // Scale PHR length cleanly to geometric history length (zero distant PHR noise in short tables!)
      if      (len <= 6)  p_f11 = 11'd0;
      else if (len <= 18) p_f11 = {7'd0, p[3:0]};
      else if (len <= 40) p_f11 = {1'b0, p[9:0]};
      else                p_f11 = p[10:0] ^ p[21:11] ^ {9'd0, p[23:22]};

      if      (len <= 6)  p_f10 = 10'd0;
      else if (len <= 18) p_f10 = {6'd0, p[3:0]};
      else if (len <= 40) p_f10 = p[9:0];
      else                p_f10 = p[9:0] ^ p[19:10] ^ {6'd0, p[23:20]};

      if      (len <= 6)  p_f9  = 9'd0;
      else if (len <= 18) p_f9  = {5'd0, p[3:0]};
      else if (len <= 40) p_f9  = p[8:0];
      else                p_f9  = p[8:0] ^ p[17:9] ^ {3'd0, p[23:18]};

      // Per-table PC rotation salt prevents identical PC-hash collisions across TAGE tables
      case (t_id)
        0:       pc_m11 = pc_lo[10:0] ^ {4'd0, pc_lo[17:11]};
        1:       pc_m11 = pc_lo[11:1] ^ {3'd0, pc_lo[17:12], pc_lo[0], 1'b0};
        2:       pc_m11 = pc_lo[12:2] ^ {2'd0, pc_lo[17:13], pc_lo[1:0], 2'd0};
        3:       pc_m11 = pc_lo[13:3] ^ {1'd0, pc_lo[17:14], pc_lo[2:0], 3'd0};
        4:       pc_m11 = pc_lo[14:4] ^ {pc_lo[17:15], pc_lo[3:0], 4'd0};
        5:       pc_m11 = pc_lo[15:5] ^ {pc_lo[17:16], pc_lo[4:0], 4'd0};
        6:       pc_m11 = pc_lo[16:6] ^ {pc_lo[17], pc_lo[5:0], 4'd0};
        default: pc_m11 = pc_lo[17:7] ^ {pc_lo[6:0], 4'd0};
      endcase
      case (t_id)
        0:       pc_m10 = pc_lo[9:0]  ^ {2'd0, pc_lo[17:10]};
        1:       pc_m10 = pc_lo[10:1] ^ {1'd0, pc_lo[17:11], pc_lo[0], 1'b0};
        2:       pc_m10 = pc_lo[11:2] ^ {pc_lo[17:12], pc_lo[1:0], 2'd0};
        3:       pc_m10 = pc_lo[12:3] ^ {pc_lo[17:13], pc_lo[2:0], 2'd0};
        4:       pc_m10 = pc_lo[13:4] ^ {pc_lo[17:14], pc_lo[3:0], 2'd0};
        default: pc_m10 = pc_lo[14:5] ^ {pc_lo[17:15], pc_lo[4:0], 2'd0};
      endcase
      case (t_id)
        0:       pc_m9  = pc_lo[8:0]  ^ pc_lo[17:9];
        1:       pc_m9  = pc_lo[9:1]  ^ {pc_lo[17:10], pc_lo[0]};
        2:       pc_m9  = pc_lo[10:2] ^ {pc_lo[17:11], pc_lo[1:0]};
        3:       pc_m9  = pc_lo[11:3] ^ {pc_lo[17:12], pc_lo[2:0]};
        4:       pc_m9  = pc_lo[12:4] ^ {pc_lo[17:13], pc_lo[3:0]};
        default: pc_m9  = pc_lo[13:5] ^ {pc_lo[17:14], pc_lo[4:0]};
      endcase
    end else begin
      p_f11  = p[10:0] ^ p[21:11] ^ {9'd0, p[23:22]};
      p_f10  = p[9:0] ^ p[19:10] ^ {6'd0, p[23:20]};
      p_f9   = p[8:0] ^ p[17:9] ^ {3'd0, p[23:18]};
      pc_m11 = pc_lo[10:0] ^ {4'd0, pc_lo[17:11]};
      pc_m10 = pc_lo[9:0] ^ {2'd0, pc_lo[17:10]};
      pc_m9  = pc_lo[8:0] ^ pc_lo[17:9];
    end
    f11           = pc_m11 ^ fold_ghr_11(g, len) ^ p_f11;
    f10_ext       = {1'b0, (pc_m10 ^ fold_ghr_10(g, len) ^ p_f10)};
    f9_ext        = {2'b0, (pc_m9  ^ fold_ghr_9(g, len)  ^ p_f9)};
    if (CFG_TAGE_BIG)       calc_tage_idx = f11[TAGE_IDX_W-1:0];
    else if (CFG_BPU_64K)   calc_tage_idx = f10_ext[TAGE_IDX_W-1:0];
    else                    calc_tage_idx = f9_ext[TAGE_IDX_W-1:0];
  endfunction

  function automatic logic [TAGE_TAG_W-1:0] calc_tage_tag(
    input logic [17:0]           pc_lo,
    input logic [GHR_W-1:0]      g,
    input int                    len
  );
    logic [11:0] t12;
    logic [11:0] t11_ext;
    logic [11:0] c12;
    logic [10:0] csr1;
    logic [9:0]  csr2;
    c12           = fold_ghr_12(g, len);
    csr1          = fold_ghr_11(g, len);
    csr2          = fold_ghr_10(g, len);
    t12           = pc_lo[11:0] ^ {pc_lo[17:12], pc_lo[5:0]} ^ c12 ^ {csr1, 1'b0};
    t11_ext       = {1'b0, (pc_lo[10:0] ^ pc_lo[17:7] ^ csr1 ^ {csr2, 1'b0})};
    calc_tage_tag = CFG_TAGE_BIG ? t12[TAGE_TAG_W-1:0] : t11_ext[TAGE_TAG_W-1:0];
  endfunction

  // ITTAGE Index & Tag Calculations (64/128/256 entries, 10/12-bit tags, L={0,4,12,28[,64,128]})
  function automatic logic [ITT_IDX_W-1:0] calc_itt_idx(
    input logic [15:0]           pc_lo,
    input logic [GHR_W-1:0]      g,
    input logic [PHR_W-1:0]      p,
    input int                    len
  );
    logic [7:0] gf8;
    logic [7:0] pf8;
    logic [7:0] full8;
    logic [5:0] gf;
    logic [5:0] pf;
    logic [5:0] base6;
    logic [7:0] full7_ext;
    if (CFG_ITTAGE_BIG) begin
      if (len == 0) begin
        full8 = pc_lo[7:0] ^ pc_lo[15:8];
      end else if (len == 4) begin
        full8 = pc_lo[7:0] ^ pc_lo[15:8] ^ {p[3:0], g[3:0]};
      end else begin
        gf8   = fold_ghr_8(g, len);
        pf8   = fold_phr_8(p, len);
        full8 = pc_lo[7:0] ^ pc_lo[15:8] ^ gf8 ^ {pf8[3:0], pf8[7:4]};
      end
      calc_itt_idx = full8[ITT_IDX_W-1:0];
    end else begin
      if (len == 0) begin
        base6 = pc_lo[5:0] ^ pc_lo[11:6];
      end else if (len == 4) begin
        base6 = pc_lo[5:0] ^ pc_lo[11:6] ^ {p[1:0], g[3:0]};
      end else begin
        gf    = fold_ghr_6(g, len);
        pf    = fold_phr_6(p, len);
        base6 = pc_lo[5:0] ^ pc_lo[11:6] ^ gf ^ {pf[2:0], pf[5:3]};
      end
      if (CFG_TAGE_FIX && (len == 0)) begin
        full7_ext = {1'b0, (pc_lo[6] ^ pc_lo[0]), base6};
      end else begin
        full7_ext = {1'b0, (pc_lo[6] ^ pc_lo[0] ^ g[0]), base6};
      end
      calc_itt_idx = full7_ext[ITT_IDX_W-1:0];
    end
  endfunction

  function automatic logic [ITT_TAG_W-1:0] calc_itt_tag(
    input logic [17:0]           pc_lo,
    input logic [GHR_W-1:0]      g,
    input logic [PHR_W-1:0]      p,
    input int                    len
  );
    logic [11:0] gf12, pf12, t12, t10_ext;
    logic [9:0]  gf, pf;
    if (CFG_ITTAGE_BIG) begin
      if (len == 0) begin
        t12 = pc_lo[11:0] ^ {pc_lo[17:12], pc_lo[5:0]};
      end else if (len == 4) begin
        t12 = pc_lo[11:0] ^ {pc_lo[17:12], pc_lo[5:0]} ^ {4'd0, p[3:0], g[3:0]};
      end else begin
        gf12 = fold_ghr_12(g, len);
        pf12 = fold_phr_12(p, len);
        t12  = pc_lo[11:0] ^ {pc_lo[17:12], pc_lo[5:0]} ^ gf12 ^ {pf12[5:0], pf12[11:6]};
      end
      calc_itt_tag = t12[ITT_TAG_W-1:0];
    end else begin
      if (len == 0) begin
        t10_ext = {2'b0, (pc_lo[9:0] ^ pc_lo[17:8])};
      end else if (len == 4) begin
        t10_ext = {2'b0, (pc_lo[9:0] ^ pc_lo[17:8] ^ {4'd0, p[1:0], g[3:0]})};
      end else begin
        gf      = fold_ghr_10(g, len);
        pf      = fold_phr_10(p, len);
        t10_ext = {2'b0, (pc_lo[9:0] ^ pc_lo[17:8] ^ gf ^ {pf[4:0], pf[9:5]})};
      end
      calc_itt_tag = t10_ext[ITT_TAG_W-1:0];
    end
  endfunction

  // 8/9-bit MP-Perceptron hash mixer (PC + table salt + 8-bit feature signature)
  function automatic logic [MP_IDX_W-1:0] mp_hash8(
    input logic [15:0]           pc_lo,
    input logic [3:0]            salt,
    input logic [7:0]            sig
  );
    logic [7:0] h;
    logic [7:0] m;
    logic [8:0] full9;
    h        = pc_lo[7:0] ^ pc_lo[15:8] ^ {salt, salt} ^ sig;
    m        = h ^ {h[4:0], h[7:5]};
    full9    = {pc_lo[8] ^ salt[0] ^ sig[7], m};
    mp_hash8 = full9[MP_IDX_W-1:0];
  endfunction

  // 9/10-bit Whole-RF RUNLTS hash mixer (PC + 15-bit {tag/rd, digest})
  function automatic logic [WRF_IDX_W-1:0] wrf_hash9(
    input logic [17:0]           pc_lo,
    input logic [14:0]           feat
  );
    logic [8:0] h;
    logic [8:0] m;
    logic [9:0] full10;
    h         = pc_lo[8:0] ^ pc_lo[17:9] ^ feat[8:0] ^ {feat[14:9], feat[2:0]};
    m         = h ^ {h[5:0], h[8:6]};
    full10    = {pc_lo[9] ^ feat[9] ^ feat[14], m};
    wrf_hash9 = full10[WRF_IDX_W-1:0];
  endfunction
  /* verilator lint_on UNUSED */

  // 320-bit GHR speculative advance helper
  function automatic logic [GHR_W-1:0] ghr_apply(
    input logic [GHR_W-1:0] base_ghr,
    input logic [1:0]       sh_cnt,
    input logic [1:0]       sh_bits
  );
    if      (sh_cnt == 2'd2) ghr_apply = {base_ghr[GHR_W-3:0], sh_bits};
    else if (sh_cnt == 2'd1) ghr_apply = {base_ghr[GHR_W-2:0], sh_bits[0]};
    else                     ghr_apply = base_ghr;
  endfunction

  // ABI register classifier: a0(x10)=1, a1(x11)=2, a2(x12)=3, t0(x5)=4, s0(x8)=5, else 0
  function automatic logic [2:0] abi_reg_code(input logic [VELA_AREG_W-1:0] rd);
    case (rd)
      5'd10:   abi_reg_code = 3'd1; // a0
      5'd11:   abi_reg_code = 3'd2; // a1
      5'd12:   abi_reg_code = 3'd3; // a2
      5'd5:    abi_reg_code = 3'd4; // t0
      5'd8:    abi_reg_code = 3'd5; // s0
      default: abi_reg_code = 3'd0;
    endcase
  endfunction

  // TAGE confidence bucket helper (0=bim_wk, 1=bim_st, 2=t_wk, 3=t_med, 4=t_hi, 5=t_sat)
  function automatic logic [2:0] calc_tage_bkt(
    input logic [3:0] prov_bank,
    input logic [2:0] prov_ctr,
    input logic       bim_strong,
    input logic       use_alt_fired
  );
    logic [1:0] abs_c;
    if (prov_bank == 4'd0) begin
      calc_tage_bkt = bim_strong ? 3'd1 : 3'd0;
    end else if (use_alt_fired) begin
      calc_tage_bkt = 3'd2;
    end else begin
      abs_c         = prov_ctr[2] ? prov_ctr[1:0] : (~prov_ctr[1:0]);
      calc_tage_bkt = 3'd2 + {1'b0, abs_c};
    end
  endfunction

  // Fetch-block geometry helpers (Aligned 16B vs Unaligned 16B-within-64B-Line)
  /* verilator lint_off UNUSED */
  function automatic logic [3:0] calc_rem_hw(input logic [VELA_PC_HW_W-1:0] p);
    if (CFG_UNALIGNED_FETCH) begin
      if (p[4:0] == 5'd23)      calc_rem_hw = 4'd7; // Keep sequential fall-through >= 2 hw before 64B end
      else if (p[4:0] <= 5'd24) calc_rem_hw = 4'd8;
      else                      calc_rem_hw = 4'd0 - p[3:0];
    end else begin
      calc_rem_hw = 4'd8 - {1'b0, p[2:0]};
    end
  endfunction

  function automatic logic [BLK_TAG_W-1:0] calc_blk_tag(input logic [VELA_PC_HW_W-1:0] p);
    if (CFG_UNALIGNED_FETCH) calc_blk_tag = p;
    else                     calc_blk_tag = {3'd0, p[VELA_PC_HW_W-1:3]};
  endfunction

  function automatic logic [UFTB_SA_SET_W-1:0] calc_uftb_set(input logic [VELA_PC_HW_W-1:0] p);
    if (CFG_UNALIGNED_FETCH)
      calc_uftb_set = p[UFTB_SA_SET_W+2:3] ^ {{(UFTB_SA_SET_W-3){1'b0}}, p[2:0]};
    else
      calc_uftb_set = p[UFTB_SA_SET_W+2:3];
  endfunction

  function automatic logic [UFTB_SA_TAG_W-1:0] calc_uftb_tag(input logic [VELA_PC_HW_W-1:0] p);
    if (CFG_UNALIGNED_FETCH)
      calc_uftb_tag = {p[2:0], p[(UFTB_SA_SET_W+3) +: 13] ^ {1'b0, p[VELA_PC_HW_W-1 : VELA_PC_HW_W-12]}};
    else
      calc_uftb_tag = p[(UFTB_SA_SET_W+3) +: 16] ^ {4'd0, p[VELA_PC_HW_W-1 : VELA_PC_HW_W-12]};
  endfunction

  function automatic logic [BTB_SET_W-1:0] calc_btb_set(input logic [VELA_PC_HW_W-1:0] p);
    if (CFG_UNALIGNED_FETCH && CFG_FTB_TAG16)
      calc_btb_set = p[BTB_SET_W+2:3] ^ {{(BTB_SET_W-3){1'b0}}, p[2:0]};
    else if (CFG_UNALIGNED_FETCH)
      calc_btb_set = p[BTB_SET_W-1:0];
    else
      calc_btb_set = p[BTB_SET_W+2:3];
  endfunction

  function automatic logic [BTB_TAG_W-1:0] calc_btb_tag(input logic [VELA_PC_HW_W-1:0] p);
    logic [15:0] t16;
    logic [15:0] t12_ext;
    if (CFG_UNALIGNED_FETCH) begin
      t16     = {p[2:0], p[(BTB_SET_W+3) +: 13] ^ {1'b0, p[VELA_PC_HW_W-1 : VELA_PC_HW_W-12]}};
      t12_ext = {4'd0, (p[20:9] ^ p[32:21])};
    end else begin
      t16     = p[(BTB_SET_W+3) +: 16] ^ {4'd0, p[VELA_PC_HW_W-1 : VELA_PC_HW_W-12]};
      t12_ext = {4'd0, (p[22:11] ^ p[34:23])};
    end
    calc_btb_tag = CFG_FTB_TAG16 ? t16[BTB_TAG_W-1:0] : t12_ext[BTB_TAG_W-1:0];
  endfunction
  /* verilator lint_on UNUSED */

  function automatic logic [VELA_PC_HW_W-1:0] calc_br_pc(
    input logic [VELA_PC_HW_W-1:0]     base_p,
    input logic [VELA_FETCH_OFF_W-1:0] off
  );
    if (CFG_UNALIGNED_FETCH) calc_br_pc = base_p + {{(VELA_PC_HW_W-VELA_FETCH_OFF_W){1'b0}}, off};
    else                     calc_br_pc = {base_p[VELA_PC_HW_W-1:3], off};
  endfunction

  // ==========================================================================
  // 5. STAGE 1 (S1): 32-Entry Fully-Associative 2-Slot uFTB + 32-Entry RAS
  // ==========================================================================
  logic [2:0]                 s1_start_hw;
  logic [3:0]                 s1_rem_hw;
  logic [VELA_PC_HW_W-1:0]      s1_fall_pc;
  logic [BLK_TAG_W-1:0]       s1_blk_tag;
  logic [UFTB_SA_SET_W-1:0]   s1_uftb_set;
  logic [UFTB_SA_TAG_W-1:0]   s1_uftb_tag;
  logic                       s1_uftb_hit;
  logic [UFTB_IDX_W-1:0]      s1_uftb_hit_idx;
  uftb_entry_t                s1_uftb_e;
  logic [VELA_PC_HW_W-1:0]      s1_ras_top_val;

  logic                       s1_s0_elig, s1_s1_elig;
  logic                       s1_s0_is_br, s1_s1_is_br;
  logic                       s1_s0_taken, s1_s1_taken;
  logic [VELA_PC_HW_W-1:0]      s1_s0_tgt, s1_s1_tgt;
  logic                       s1_taken_any, s1_taken_slot;
  logic [VELA_PC_HW_W-1:0]      s1_next_pc;
  logic [VELA_FETCH_OFF_W-1:0]  s1_win_off;
  logic                       s1_win_rvc;
  logic [2:0]                 s1_win_type;
  logic [1:0]                 s1_ghr_sh_cnt;
  logic [1:0]                 s1_ghr_sh_bits;
  logic                       s1_phr_bit;
  logic [GHR_W-1:0]           s1_ghr_next;
  logic [PHR_W-1:0]           s1_phr_next;
  logic [VELA_RAS_W-1:0]        s1_ras_tos_next;
  logic                       s1_ras_do_push;
  logic [VELA_PC_HW_W-1:0]      s1_ras_push_val;

  assign s1_start_hw    = pc_q[2:0];
  assign s1_rem_hw      = calc_rem_hw(pc_q);
  assign s1_fall_pc     = pc_q + {{(VELA_PC_HW_W-4){1'b0}}, s1_rem_hw};
  assign s1_blk_tag     = calc_blk_tag(pc_q);
  assign s1_uftb_set    = calc_uftb_set(pc_q);
  assign s1_uftb_tag    = calc_uftb_tag(pc_q);
  assign s1_ras_top_val = ras_valid_q[ras_tos_q] ? ras_q[ras_tos_q] : {VELA_PC_HW_W{1'b0}};

  always_comb begin
    s1_uftb_hit     = 1'b0;
    s1_uftb_hit_idx = {UFTB_IDX_W{1'b0}};
    s1_uftb_e       = '0;
    if (CFG_UFTB_SA) begin
      for (int w = 0; w < UFTB_SA_WAYS; w++) begin
        if (uftb_sa_valid_q[s1_uftb_set][w] && (uftb_sa_data_q[s1_uftb_set][w].tag == s1_uftb_tag)) begin
          s1_uftb_hit        = 1'b1;
          s1_uftb_hit_idx    = w[UFTB_IDX_W-1:0];
          s1_uftb_e.blk_tag  = s1_blk_tag;
          s1_uftb_e.s0_valid = uftb_sa_data_q[s1_uftb_set][w].s0_valid;
          s1_uftb_e.s0_off   = uftb_sa_data_q[s1_uftb_set][w].s0_off;
          s1_uftb_e.s0_rvc   = uftb_sa_data_q[s1_uftb_set][w].s0_rvc;
          s1_uftb_e.s0_type  = uftb_sa_data_q[s1_uftb_set][w].s0_type;
          s1_uftb_e.s0_tgt   = uftb_sa_data_q[s1_uftb_set][w].s0_tgt;
          s1_uftb_e.s0_ctr   = uftb_sa_data_q[s1_uftb_set][w].s0_ctr;
          s1_uftb_e.s1_valid = uftb_sa_data_q[s1_uftb_set][w].s1_valid;
          s1_uftb_e.s1_off   = uftb_sa_data_q[s1_uftb_set][w].s1_off;
          s1_uftb_e.s1_rvc   = uftb_sa_data_q[s1_uftb_set][w].s1_rvc;
          s1_uftb_e.s1_type  = uftb_sa_data_q[s1_uftb_set][w].s1_type;
          s1_uftb_e.s1_tgt   = uftb_sa_data_q[s1_uftb_set][w].s1_tgt;
          s1_uftb_e.s1_ctr   = uftb_sa_data_q[s1_uftb_set][w].s1_ctr;
        end
      end
    end else begin
      for (int i = 0; i < UFTB_ENTRIES; i++) begin
        if (uftb_valid_q[i] && (uftb_data_q[i].blk_tag == s1_blk_tag)) begin
          s1_uftb_hit     = 1'b1;
          s1_uftb_hit_idx = i[UFTB_IDX_W-1:0];
          s1_uftb_e       = uftb_data_q[i];
        end
      end
    end

    s1_s0_elig  = s1_uftb_hit && s1_uftb_e.s0_valid &&
                  (CFG_UNALIGNED_FETCH ? ({1'b0, s1_uftb_e.s0_off} < s1_rem_hw) : (s1_uftb_e.s0_off >= s1_start_hw));
    s1_s1_elig  = s1_uftb_hit && s1_uftb_e.s1_valid &&
                  (CFG_UNALIGNED_FETCH ? ({1'b0, s1_uftb_e.s1_off} < s1_rem_hw) : (s1_uftb_e.s1_off >= s1_start_hw));
    s1_s0_is_br = s1_s0_elig && (s1_uftb_e.s0_type == CFI_BR);
    s1_s1_is_br = s1_s1_elig && (s1_uftb_e.s1_type == CFI_BR);

    s1_s0_taken = 1'b0;
    s1_s0_tgt   = s1_fall_pc;
    if (s1_s0_elig) begin
      if (s1_uftb_e.s0_type == CFI_BR) begin
        s1_s0_taken = s1_uftb_e.s0_ctr[1];
        s1_s0_tgt   = s1_s0_taken ? s1_uftb_e.s0_tgt : s1_fall_pc;
      end else if (s1_uftb_e.s0_type == CFI_RET) begin
        s1_s0_taken = 1'b1;
        s1_s0_tgt   = s1_ras_top_val;
      end else begin
        s1_s0_taken = 1'b1;
        s1_s0_tgt   = s1_uftb_e.s0_tgt;
      end
    end

    s1_s1_taken = 1'b0;
    s1_s1_tgt   = s1_fall_pc;
    if (s1_s1_elig) begin
      if (s1_uftb_e.s1_type == CFI_BR) begin
        s1_s1_taken = s1_uftb_e.s1_ctr[1];
        s1_s1_tgt   = s1_s1_taken ? s1_uftb_e.s1_tgt : s1_fall_pc;
      end else if (s1_uftb_e.s1_type == CFI_RET) begin
        s1_s1_taken = 1'b1;
        s1_s1_tgt   = s1_ras_top_val;
      end else begin
        s1_s1_taken = 1'b1;
        s1_s1_tgt   = s1_uftb_e.s1_tgt;
      end
    end

    if (s1_s0_taken) begin
      s1_taken_any  = 1'b1;
      s1_taken_slot = 1'b0;
      s1_next_pc    = s1_s0_tgt;
      s1_win_off    = s1_uftb_e.s0_off;
      s1_win_rvc    = s1_uftb_e.s0_rvc;
      s1_win_type   = s1_uftb_e.s0_type;
    end else if (s1_s1_taken) begin
      s1_taken_any  = 1'b1;
      s1_taken_slot = 1'b1;
      s1_next_pc    = s1_s1_tgt;
      s1_win_off    = s1_uftb_e.s1_off;
      s1_win_rvc    = s1_uftb_e.s1_rvc;
      s1_win_type   = s1_uftb_e.s1_type;
    end else begin
      s1_taken_any  = 1'b0;
      s1_taken_slot = 1'b0;
      s1_next_pc    = s1_fall_pc;
      s1_win_off    = s1_s0_elig ? s1_uftb_e.s0_off  : s1_uftb_e.s1_off;
      s1_win_rvc    = s1_s0_elig ? s1_uftb_e.s0_rvc  : s1_uftb_e.s1_rvc;
      s1_win_type   = s1_s0_elig ? s1_uftb_e.s0_type : s1_uftb_e.s1_type;
    end

    // Exact 2-slot speculative GHR shift action for S1
    if (s1_s0_is_br) begin
      if (s1_s0_taken) begin
        s1_ghr_sh_cnt  = 2'd1;
        s1_ghr_sh_bits = 2'b01;
      end else if (s1_s1_is_br) begin
        s1_ghr_sh_cnt  = 2'd2;
        s1_ghr_sh_bits = {1'b0, s1_s1_taken};
      end else begin
        s1_ghr_sh_cnt  = 2'd1;
        s1_ghr_sh_bits = 2'b00;
      end
    end else if (!s1_s0_taken && s1_s1_is_br) begin
      s1_ghr_sh_cnt  = 2'd1;
      s1_ghr_sh_bits = {1'b0, s1_s1_taken};
    end else begin
      s1_ghr_sh_cnt  = 2'd0;
      s1_ghr_sh_bits = 2'b00;
    end

    s1_ghr_next = ghr_apply(ghr_q, s1_ghr_sh_cnt, s1_ghr_sh_bits);
    s1_phr_bit  = s1_win_off[0] ^ s1_next_pc[1];
    s1_phr_next = s1_taken_any ? {phr_q[PHR_W-2:0], s1_phr_bit} : phr_q;

    s1_ras_tos_next = ras_tos_q;
    s1_ras_do_push  = 1'b0;
    s1_ras_push_val = calc_br_pc(pc_q, s1_win_off) +
                      (s1_win_rvc ? {{(VELA_PC_HW_W-1){1'b0}}, 1'b1}
                                  : {{(VELA_PC_HW_W-2){1'b0}}, 2'd2});
    if (s1_taken_any) begin
      if ((s1_win_type == CFI_CALL) || (s1_win_type == CFI_ICALL)) begin
        s1_ras_tos_next = ras_tos_q + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
        s1_ras_do_push  = 1'b1;
      end else if (s1_win_type == CFI_RET) begin
        s1_ras_tos_next = ras_tos_q - {{(VELA_RAS_W-1){1'b0}}, 1'b1};
      end
    end
  end

  // ==========================================================================
  // 6. STAGE 2 (S2): 1024-Entry Main FTB + 4K Bimodal + 6-Table TAGE + 32-Loop
  // ==========================================================================
  logic                   s2_in_valid;
  logic [VELA_PC_HW_W-1:0]  s2_in_pc;
  logic [GHR_W-1:0]       s2_in_ghr;
  logic [PHR_W-1:0]       s2_in_phr;
  logic [VELA_RAS_W-1:0]    s2_in_ras_tos;
  logic [VELA_PC_HW_W-1:0]  s2_in_ras_top_val;

  assign s2_in_valid       = CFG_OVER_PIPE ? s2_valid_q               : 1'b1;
  assign s2_in_pc          = CFG_OVER_PIPE ? s2_reg_q.start_pc        : pc_q;
  assign s2_in_ghr         = CFG_OVER_PIPE ? s2_reg_q.entry_ghr       : ghr_q;
  assign s2_in_phr         = CFG_OVER_PIPE ? s2_reg_q.entry_phr       : phr_q;
  assign s2_in_ras_tos     = CFG_OVER_PIPE ? s2_reg_q.entry_ras_tos   : ras_tos_q;
  assign s2_in_ras_top_val = CFG_OVER_PIPE ? s2_reg_q.entry_ras_top_val : s1_ras_top_val;

  logic [2:0]             s2_start_hw;
  logic [3:0]             s2_rem_hw;
  logic [VELA_PC_HW_W-1:0]  s2_fall_pc;
  logic [BTB_SET_W-1:0]   s2_btb_set;
  logic [BTB_TAG_W-1:0]   s2_btb_tag;
  logic                   s2_btb_hit;
  logic [1:0]             s2_btb_hit_way;
  ftb_payload_t           s2_btb_e;

  assign s2_start_hw = s2_in_pc[2:0];
  assign s2_rem_hw   = calc_rem_hw(s2_in_pc);
  assign s2_fall_pc  = s2_in_pc + {{(VELA_PC_HW_W-4){1'b0}}, s2_rem_hw};
  assign s2_btb_set  = calc_btb_set(s2_in_pc);
  assign s2_btb_tag  = calc_btb_tag(s2_in_pc);

  always_comb begin
    s2_btb_hit     = 1'b0;
    s2_btb_hit_way = 2'd0;
    s2_btb_e       = '0;
    for (int w = 0; w < BTB_WAYS; w++) begin
      if (btb_valid_q[s2_btb_set][w] && (btb_data_q[s2_btb_set][w].tag == s2_btb_tag)) begin
        s2_btb_hit     = 1'b1;
        s2_btb_hit_way = w[1:0];
        s2_btb_e       = btb_data_q[s2_btb_set][w];
      end
    end
  end

  logic                   s2_s0_elig, s2_s1_elig;
  logic                   s2_s0_is_br, s2_s1_is_br;
  logic [VELA_PC_HW_W-1:0]  s2_s0_br_pc, s2_s1_br_pc;
  logic [GHR_W-1:0]       s2_ghr_s0, s2_ghr_s1;

  assign s2_s0_elig  = s2_btb_hit && s2_btb_e.s0_valid &&
                       (CFG_UNALIGNED_FETCH ? ({1'b0, s2_btb_e.s0_off} < s2_rem_hw) : (s2_btb_e.s0_off >= s2_start_hw));
  assign s2_s1_elig  = s2_btb_hit && s2_btb_e.s1_valid &&
                       (CFG_UNALIGNED_FETCH ? ({1'b0, s2_btb_e.s1_off} < s2_rem_hw) : (s2_btb_e.s1_off >= s2_start_hw));
  assign s2_s0_is_br = s2_s0_elig && (s2_btb_e.s0_type == CFI_BR);
  assign s2_s1_is_br = s2_s1_elig && (s2_btb_e.s1_type == CFI_BR);
  assign s2_s0_br_pc = calc_br_pc(s2_in_pc, s2_btb_e.s0_off);
  assign s2_s1_br_pc = calc_br_pc(s2_in_pc, s2_btb_e.s1_off);
  assign s2_ghr_s0   = s2_in_ghr;
  assign s2_ghr_s1   = s2_s0_is_br ? {s2_in_ghr[GHR_W-2:0], 1'b0} : s2_in_ghr;

  // 6/8-Table TAGE Parallel Dual Lookup
  // Legacy: L = {6, 16, 36/32, 80, 160, 320}
  // CFG_TAGE_BIG: L = {4, 9, 18, 36, 72, 144, 240, 320}
  localparam int TAGE_L0 = CFG_TAGE_BIG ? 4   : 6;
  localparam int TAGE_L1 = CFG_TAGE_BIG ? 9   : 16;
  localparam int TAGE_L2 = CFG_TAGE_BIG ? 18  : (CFG_LONG_TAGE ? 36 : 32);
  localparam int TAGE_L3 = CFG_TAGE_BIG ? 36  : 80;
  localparam int TAGE_L4 = CFG_TAGE_BIG ? 72  : 160;
  localparam int TAGE_L5 = CFG_TAGE_BIG ? 144 : 320;
  localparam int TAGE_L6 = 240;
  localparam int TAGE_L7 = 320;

  logic [BIM_IDX_W-1:0]               s2_s0_bim_idx, s2_s1_bim_idx;
  logic                               s2_s0_bim_dir, s2_s0_bim_st;
  logic                               s2_s1_bim_dir, s2_s1_bim_st;
  logic [7:0][TAGE_IDX_W-1:0]         s2_s0_t_idx, s2_s1_t_idx;
  logic [7:0][TAGE_TAG_W-1:0]         s2_s0_t_tag, s2_s1_t_tag;
  logic [7:0]                         s2_s0_t_hit, s2_s1_t_hit;
  logic [7:0][2:0]                    s2_s0_t_ctr, s2_s1_t_ctr;
  logic [7:0][1:0]                    s2_s0_t_u,   s2_s1_t_u;

  logic [3:0] s2_s0_prov_bank, s2_s1_prov_bank;
  logic [2:0] s2_s0_prov_ctr,  s2_s1_prov_ctr;
  logic       s2_s0_prov_dir,  s2_s1_prov_dir;
  logic       s2_s0_alt_dir,   s2_s1_alt_dir;
  logic       s2_s0_prov_weak, s2_s1_prov_weak;
  logic       s2_s0_tage_dir,  s2_s1_tage_dir;
  logic [2:0] s2_s0_tage_bkt,  s2_s1_tage_bkt;

  assign s2_s0_bim_idx = s2_s0_br_pc[BIM_IDX_W-1:0];
  assign s2_s1_bim_idx = s2_s1_br_pc[BIM_IDX_W-1:0];
  assign s2_s0_bim_dir = bim_q[s2_s0_bim_idx][1];
  assign s2_s0_bim_st  = (bim_q[s2_s0_bim_idx] == 2'b00) || (bim_q[s2_s0_bim_idx] == 2'b11);
  assign s2_s1_bim_dir = bim_q[s2_s1_bim_idx][1];
  assign s2_s1_bim_st  = (bim_q[s2_s1_bim_idx] == 2'b00) || (bim_q[s2_s1_bim_idx] == 2'b11);

  always_comb begin
    logic s2_s0_ua_bit;
    logic s2_s1_ua_bit;
    s2_s0_ua_bit = (CFG_TAGE_FIX || CFG_TAGE_BIG) ? use_alt_tbl_q[s2_s0_br_pc[3:0]][3] : use_alt_on_na_q[3];
    s2_s1_ua_bit = (CFG_TAGE_FIX || CFG_TAGE_BIG) ? use_alt_tbl_q[s2_s1_br_pc[3:0]][3] : use_alt_on_na_q[3];

    // Slot 0 TAGE indices/tags/hits
    s2_s0_t_idx[0] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L0, 0);
    s2_s0_t_idx[1] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L1, 1);
    s2_s0_t_idx[2] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L2, 2);
    s2_s0_t_idx[3] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L3, 3);
    s2_s0_t_idx[4] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L4, 4);
    s2_s0_t_idx[5] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L5, 5);
    s2_s0_t_idx[6] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L6, 6);
    s2_s0_t_idx[7] = calc_tage_idx(s2_s0_br_pc[17:0], s2_ghr_s0, s2_in_phr, TAGE_L7, 7);

    s2_s0_t_tag[0] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L0);
    s2_s0_t_tag[1] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L1);
    s2_s0_t_tag[2] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L2);
    s2_s0_t_tag[3] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L3);
    s2_s0_t_tag[4] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L4);
    s2_s0_t_tag[5] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L5);
    s2_s0_t_tag[6] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L6);
    s2_s0_t_tag[7] = calc_tage_tag(s2_s0_br_pc[17:0], s2_ghr_s0, TAGE_L7);

    s2_s0_t_hit[0] = tage_valid_q[0][s2_s0_t_idx[0]] && (tage_t0_q[s2_s0_t_idx[0]].tag == s2_s0_t_tag[0]);
    s2_s0_t_hit[1] = tage_valid_q[1][s2_s0_t_idx[1]] && (tage_t1_q[s2_s0_t_idx[1]].tag == s2_s0_t_tag[1]);
    s2_s0_t_hit[2] = tage_valid_q[2][s2_s0_t_idx[2]] && (tage_t2_q[s2_s0_t_idx[2]].tag == s2_s0_t_tag[2]);
    s2_s0_t_hit[3] = CFG_LONG_TAGE && tage_valid_q[3][s2_s0_t_idx[3]] && (tage_t3_q[s2_s0_t_idx[3]].tag == s2_s0_t_tag[3]);
    s2_s0_t_hit[4] = CFG_LONG_TAGE && tage_valid_q[4][s2_s0_t_idx[4]] && (tage_t4_q[s2_s0_t_idx[4]].tag == s2_s0_t_tag[4]);
    s2_s0_t_hit[5] = CFG_LONG_TAGE && tage_valid_q[5][s2_s0_t_idx[5]] && (tage_t5_q[s2_s0_t_idx[5]].tag == s2_s0_t_tag[5]);
    s2_s0_t_hit[6] = CFG_TAGE_BIG && CFG_LONG_TAGE && tage_valid_q[6][s2_s0_t_idx[6]] && (tage_t6_q[s2_s0_t_idx[6][TAGE_EXT_W-1:0]].tag == s2_s0_t_tag[6]);
    s2_s0_t_hit[7] = CFG_TAGE_BIG && CFG_LONG_TAGE && tage_valid_q[7][s2_s0_t_idx[7]] && (tage_t7_q[s2_s0_t_idx[7][TAGE_EXT_W-1:0]].tag == s2_s0_t_tag[7]);

    s2_s0_t_ctr[0] = tage_t0_q[s2_s0_t_idx[0]].ctr; s2_s0_t_u[0] = tage_t0_q[s2_s0_t_idx[0]].u;
    s2_s0_t_ctr[1] = tage_t1_q[s2_s0_t_idx[1]].ctr; s2_s0_t_u[1] = tage_t1_q[s2_s0_t_idx[1]].u;
    s2_s0_t_ctr[2] = tage_t2_q[s2_s0_t_idx[2]].ctr; s2_s0_t_u[2] = tage_t2_q[s2_s0_t_idx[2]].u;
    s2_s0_t_ctr[3] = tage_t3_q[s2_s0_t_idx[3]].ctr; s2_s0_t_u[3] = tage_t3_q[s2_s0_t_idx[3]].u;
    s2_s0_t_ctr[4] = tage_t4_q[s2_s0_t_idx[4]].ctr; s2_s0_t_u[4] = tage_t4_q[s2_s0_t_idx[4]].u;
    s2_s0_t_ctr[5] = tage_t5_q[s2_s0_t_idx[5]].ctr; s2_s0_t_u[5] = tage_t5_q[s2_s0_t_idx[5]].u;
    s2_s0_t_ctr[6] = tage_t6_q[s2_s0_t_idx[6][TAGE_EXT_W-1:0]].ctr;
    s2_s0_t_u[6]   = tage_t6_q[s2_s0_t_idx[6][TAGE_EXT_W-1:0]].u;
    s2_s0_t_ctr[7] = tage_t7_q[s2_s0_t_idx[7][TAGE_EXT_W-1:0]].ctr;
    s2_s0_t_u[7]   = tage_t7_q[s2_s0_t_idx[7][TAGE_EXT_W-1:0]].u;

    s2_s0_prov_bank = 4'd0;
    s2_s0_prov_ctr  = 3'd0;
    s2_s0_prov_dir  = s2_s0_bim_dir;
    s2_s0_alt_dir   = s2_s0_bim_dir;
    s2_s0_prov_weak = 1'b0;
    for (int t = 0; t < TAGE_NT; t++) begin
      if (s2_s0_t_hit[t]) begin
        s2_s0_alt_dir   = s2_s0_prov_dir;
        s2_s0_prov_bank = t[3:0] + 4'd1;
        s2_s0_prov_ctr  = s2_s0_t_ctr[t];
        s2_s0_prov_dir  = s2_s0_t_ctr[t][2];
        s2_s0_prov_weak = (s2_s0_t_u[t] == 2'd0) &&
                          ((s2_s0_t_ctr[t] == 3'd3) || (s2_s0_t_ctr[t] == 3'd4));
      end
    end
    s2_s0_tage_dir = (s2_s0_prov_weak && s2_s0_ua_bit) ? s2_s0_alt_dir : s2_s0_prov_dir;
    s2_s0_tage_bkt = calc_tage_bkt(s2_s0_prov_bank, s2_s0_prov_ctr, s2_s0_bim_st,
                                   s2_s0_prov_weak && s2_s0_ua_bit);

    // Slot 1 TAGE indices/tags/hits
    s2_s1_t_idx[0] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L0, 0);
    s2_s1_t_idx[1] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L1, 1);
    s2_s1_t_idx[2] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L2, 2);
    s2_s1_t_idx[3] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L3, 3);
    s2_s1_t_idx[4] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L4, 4);
    s2_s1_t_idx[5] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L5, 5);
    s2_s1_t_idx[6] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L6, 6);
    s2_s1_t_idx[7] = calc_tage_idx(s2_s1_br_pc[17:0], s2_ghr_s1, s2_in_phr, TAGE_L7, 7);

    s2_s1_t_tag[0] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L0);
    s2_s1_t_tag[1] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L1);
    s2_s1_t_tag[2] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L2);
    s2_s1_t_tag[3] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L3);
    s2_s1_t_tag[4] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L4);
    s2_s1_t_tag[5] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L5);
    s2_s1_t_tag[6] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L6);
    s2_s1_t_tag[7] = calc_tage_tag(s2_s1_br_pc[17:0], s2_ghr_s1, TAGE_L7);

    s2_s1_t_hit[0] = tage_valid_q[0][s2_s1_t_idx[0]] && (tage_t0_q[s2_s1_t_idx[0]].tag == s2_s1_t_tag[0]);
    s2_s1_t_hit[1] = tage_valid_q[1][s2_s1_t_idx[1]] && (tage_t1_q[s2_s1_t_idx[1]].tag == s2_s1_t_tag[1]);
    s2_s1_t_hit[2] = tage_valid_q[2][s2_s1_t_idx[2]] && (tage_t2_q[s2_s1_t_idx[2]].tag == s2_s1_t_tag[2]);
    s2_s1_t_hit[3] = CFG_LONG_TAGE && tage_valid_q[3][s2_s1_t_idx[3]] && (tage_t3_q[s2_s1_t_idx[3]].tag == s2_s1_t_tag[3]);
    s2_s1_t_hit[4] = CFG_LONG_TAGE && tage_valid_q[4][s2_s1_t_idx[4]] && (tage_t4_q[s2_s1_t_idx[4]].tag == s2_s1_t_tag[4]);
    s2_s1_t_hit[5] = CFG_LONG_TAGE && tage_valid_q[5][s2_s1_t_idx[5]] && (tage_t5_q[s2_s1_t_idx[5]].tag == s2_s1_t_tag[5]);
    s2_s1_t_hit[6] = CFG_TAGE_BIG && CFG_LONG_TAGE && tage_valid_q[6][s2_s1_t_idx[6]] && (tage_t6_q[s2_s1_t_idx[6][TAGE_EXT_W-1:0]].tag == s2_s1_t_tag[6]);
    s2_s1_t_hit[7] = CFG_TAGE_BIG && CFG_LONG_TAGE && tage_valid_q[7][s2_s1_t_idx[7]] && (tage_t7_q[s2_s1_t_idx[7][TAGE_EXT_W-1:0]].tag == s2_s1_t_tag[7]);

    s2_s1_t_ctr[0] = tage_t0_q[s2_s1_t_idx[0]].ctr; s2_s1_t_u[0] = tage_t0_q[s2_s1_t_idx[0]].u;
    s2_s1_t_ctr[1] = tage_t1_q[s2_s1_t_idx[1]].ctr; s2_s1_t_u[1] = tage_t1_q[s2_s1_t_idx[1]].u;
    s2_s1_t_ctr[2] = tage_t2_q[s2_s1_t_idx[2]].ctr; s2_s1_t_u[2] = tage_t2_q[s2_s1_t_idx[2]].u;
    s2_s1_t_ctr[3] = tage_t3_q[s2_s1_t_idx[3]].ctr; s2_s1_t_u[3] = tage_t3_q[s2_s1_t_idx[3]].u;
    s2_s1_t_ctr[4] = tage_t4_q[s2_s1_t_idx[4]].ctr; s2_s1_t_u[4] = tage_t4_q[s2_s1_t_idx[4]].u;
    s2_s1_t_ctr[5] = tage_t5_q[s2_s1_t_idx[5]].ctr; s2_s1_t_u[5] = tage_t5_q[s2_s1_t_idx[5]].u;
    s2_s1_t_ctr[6] = tage_t6_q[s2_s1_t_idx[6][TAGE_EXT_W-1:0]].ctr;
    s2_s1_t_u[6]   = tage_t6_q[s2_s1_t_idx[6][TAGE_EXT_W-1:0]].u;
    s2_s1_t_ctr[7] = tage_t7_q[s2_s1_t_idx[7][TAGE_EXT_W-1:0]].ctr;
    s2_s1_t_u[7]   = tage_t7_q[s2_s1_t_idx[7][TAGE_EXT_W-1:0]].u;

    s2_s1_prov_bank = 4'd0;
    s2_s1_prov_ctr  = 3'd0;
    s2_s1_prov_dir  = s2_s1_bim_dir;
    s2_s1_alt_dir   = s2_s1_bim_dir;
    s2_s1_prov_weak = 1'b0;
    for (int t = 0; t < TAGE_NT; t++) begin
      if (s2_s1_t_hit[t]) begin
        s2_s1_alt_dir   = s2_s1_prov_dir;
        s2_s1_prov_bank = t[3:0] + 4'd1;
        s2_s1_prov_ctr  = s2_s1_t_ctr[t];
        s2_s1_prov_dir  = s2_s1_t_ctr[t][2];
        s2_s1_prov_weak = (s2_s1_t_u[t] == 2'd0) &&
                          ((s2_s1_t_ctr[t] == 3'd3) || (s2_s1_t_ctr[t] == 3'd4));
      end
    end
    s2_s1_tage_dir = (s2_s1_prov_weak && s2_s1_ua_bit) ? s2_s1_alt_dir : s2_s1_prov_dir;
    s2_s1_tage_bkt = calc_tage_bkt(s2_s1_prov_bank, s2_s1_prov_ctr, s2_s1_bim_st,
                                   s2_s1_prov_weak && s2_s1_ua_bit);
  end

  // 32-Entry Loop Predictor Lookup (Parallel s0 & s1)
  logic [LOOP_IDX_W-1:0] s2_s0_loop_idx, s2_s1_loop_idx;
  logic [LOOP_TAG_W-1:0] s2_s0_loop_tag, s2_s1_loop_tag;
  logic                  s2_s0_loop_hit, s2_s1_loop_hit;
  logic                  s2_s0_loop_ov,  s2_s1_loop_ov;

  assign s2_s0_loop_idx = s2_s0_br_pc[LOOP_IDX_W+1:2];
  assign s2_s0_loop_tag = {s2_s0_br_pc[14:7], s2_s0_br_pc[1:0]};
  assign s2_s0_loop_hit = loop_valid_q[s2_s0_loop_idx] && (loop_tag_q[s2_s0_loop_idx] == s2_s0_loop_tag);
  assign s2_s0_loop_ov  = s2_s0_is_br && s2_s0_loop_hit && (s2_btb_e.s0_tgt <= s2_s0_br_pc) &&
                          (loop_conf_q[s2_s0_loop_idx] == 2'b11) &&
                          (loop_trip_q[s2_s0_loop_idx] != 8'd0) &&
                          (loop_spec_iter_q[s2_s0_loop_idx] == loop_trip_q[s2_s0_loop_idx]);

  assign s2_s1_loop_idx = s2_s1_br_pc[LOOP_IDX_W+1:2];
  assign s2_s1_loop_tag = {s2_s1_br_pc[14:7], s2_s1_br_pc[1:0]};
  assign s2_s1_loop_hit = loop_valid_q[s2_s1_loop_idx] && (loop_tag_q[s2_s1_loop_idx] == s2_s1_loop_tag);
  assign s2_s1_loop_ov  = s2_s1_is_br && s2_s1_loop_hit && (s2_btb_e.s1_tgt <= s2_s1_br_pc) &&
                          (loop_conf_q[s2_s1_loop_idx] == 2'b11) &&
                          (loop_trip_q[s2_s1_loop_idx] != 8'd0) &&
                          (loop_spec_iter_q[s2_s1_loop_idx] == loop_trip_q[s2_s1_loop_idx]);

  // S2 Resolution & Override Detection
  logic                  s2_s0_taken, s2_s1_taken;
  logic [VELA_PC_HW_W-1:0] s2_s0_tgt, s2_s1_tgt;
  logic                  s2_taken_any, s2_taken_slot;
  logic [VELA_PC_HW_W-1:0] s2_next_pc;
  logic [VELA_FETCH_OFF_W-1:0] s2_win_off;
  logic                  s2_win_rvc;
  logic [2:0]            s2_win_type;
  logic [1:0]            s2_ghr_sh_cnt, s2_ghr_sh_bits;
  logic                  s2_phr_bit;
  logic [GHR_W-1:0]      s2_ghr_next;
  logic [PHR_W-1:0]      s2_phr_next;
  logic [VELA_RAS_W-1:0]   s2_ras_tos_next;
  logic                  s2_ras_do_push;
  logic [VELA_PC_HW_W-1:0] s2_ras_push_val;
  logic                  s2_flow_ovrd;
  logic                  s2_ghr_only_fix;
  logic                  s2_ovrd;

  always_comb begin
    s2_s0_taken = 1'b0;
    s2_s0_tgt   = s2_fall_pc;
    if (s2_s0_elig) begin
      if (s2_btb_e.s0_type == CFI_BR) begin
        s2_s0_taken = s2_s0_loop_ov ? 1'b0 : s2_s0_tage_dir;
        s2_s0_tgt   = s2_s0_taken ? s2_btb_e.s0_tgt : s2_fall_pc;
      end else if (s2_btb_e.s0_type == CFI_RET) begin
        s2_s0_taken = 1'b1;
        s2_s0_tgt   = s2_in_ras_top_val;
      end else begin
        s2_s0_taken = 1'b1;
        s2_s0_tgt   = s2_btb_e.s0_tgt;
      end
    end

    s2_s1_taken = 1'b0;
    s2_s1_tgt   = s2_fall_pc;
    if (s2_s1_elig) begin
      if (s2_btb_e.s1_type == CFI_BR) begin
        s2_s1_taken = s2_s1_loop_ov ? 1'b0 : s2_s1_tage_dir;
        s2_s1_tgt   = s2_s1_taken ? s2_btb_e.s1_tgt : s2_fall_pc;
      end else if (s2_btb_e.s1_type == CFI_RET) begin
        s2_s1_taken = 1'b1;
        s2_s1_tgt   = s2_in_ras_top_val;
      end else begin
        s2_s1_taken = 1'b1;
        s2_s1_tgt   = s2_btb_e.s1_tgt;
      end
    end

    if (s2_s0_taken) begin
      s2_taken_any  = 1'b1;
      s2_taken_slot = 1'b0;
      s2_next_pc    = s2_s0_tgt;
      s2_win_off    = s2_btb_e.s0_off;
      s2_win_rvc    = s2_btb_e.s0_rvc;
      s2_win_type   = s2_btb_e.s0_type;
    end else if (s2_s1_taken) begin
      s2_taken_any  = 1'b1;
      s2_taken_slot = 1'b1;
      s2_next_pc    = s2_s1_tgt;
      s2_win_off    = s2_btb_e.s1_off;
      s2_win_rvc    = s2_btb_e.s1_rvc;
      s2_win_type   = s2_btb_e.s1_type;
    end else begin
      s2_taken_any  = 1'b0;
      s2_taken_slot = 1'b0;
      s2_next_pc    = s2_fall_pc;
      s2_win_off    = s2_s0_elig ? s2_btb_e.s0_off  : s2_btb_e.s1_off;
      s2_win_rvc    = s2_s0_elig ? s2_btb_e.s0_rvc  : s2_btb_e.s1_rvc;
      s2_win_type   = s2_s0_elig ? s2_btb_e.s0_type : s2_btb_e.s1_type;
    end

    if (s2_s0_is_br) begin
      if (s2_s0_taken) begin
        s2_ghr_sh_cnt  = 2'd1;
        s2_ghr_sh_bits = 2'b01;
      end else if (s2_s1_is_br) begin
        s2_ghr_sh_cnt  = 2'd2;
        s2_ghr_sh_bits = {1'b0, s2_s1_taken};
      end else begin
        s2_ghr_sh_cnt  = 2'd1;
        s2_ghr_sh_bits = 2'b00;
      end
    end else if (!s2_s0_taken && s2_s1_is_br) begin
      s2_ghr_sh_cnt  = 2'd1;
      s2_ghr_sh_bits = {1'b0, s2_s1_taken};
    end else begin
      s2_ghr_sh_cnt  = 2'd0;
      s2_ghr_sh_bits = 2'b00;
    end

    s2_ghr_next = ghr_apply(s2_in_ghr, s2_ghr_sh_cnt, s2_ghr_sh_bits);
    s2_phr_bit  = s2_win_off[0] ^ s2_next_pc[1];
    s2_phr_next = s2_taken_any ? {s2_in_phr[PHR_W-2:0], s2_phr_bit} : s2_in_phr;

    s2_ras_tos_next = s2_in_ras_tos;
    s2_ras_do_push  = 1'b0;
    s2_ras_push_val = calc_br_pc(s2_in_pc, s2_win_off) +
                      (s2_win_rvc ? {{(VELA_PC_HW_W-1){1'b0}}, 1'b1}
                                  : {{(VELA_PC_HW_W-2){1'b0}}, 2'd2});
    if (s2_taken_any) begin
      if ((s2_win_type == CFI_CALL) || (s2_win_type == CFI_ICALL)) begin
        s2_ras_tos_next = s2_in_ras_tos + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
        s2_ras_do_push  = 1'b1;
      end else if (s2_win_type == CFI_RET) begin
        s2_ras_tos_next = s2_in_ras_tos - {{(VELA_RAS_W-1){1'b0}}, 1'b1};
      end
    end

    s2_flow_ovrd = CFG_OVER_PIPE && s2_valid_q && (
                     (s2_next_pc      != s2_reg_q.s1_next_pc)     ||
                     (s2_taken_any    != s2_reg_q.s1_taken_any)   ||
                     (s2_taken_slot   != s2_reg_q.s1_taken_slot)  ||
                     (s2_taken_any    && (s2_phr_bit != s2_reg_q.s1_phr_bit)) ||
                     (s2_ras_tos_next != s2_reg_q.s1_ras_tos_next)
                   );
    s2_ghr_only_fix = CFG_OVER_PIPE && s2_valid_q && !s2_flow_ovrd && (
                        (s2_ghr_sh_cnt  != s2_reg_q.s1_ghr_sh_cnt) ||
                        (s2_ghr_sh_bits != s2_reg_q.s1_ghr_sh_bits)
                      );
    s2_ovrd = CFG_SILENT_GHR ? s2_flow_ovrd : (s2_flow_ovrd || s2_ghr_only_fix);
  end

  // Pack S2 outputs into s3_pipe_t for either registering (CFG_OVER_PIPE=1) or bypass (CFG_OVER_PIPE=0)
  s3_pipe_t  s2_out_pkt;
  bpu_pred_t s1_pred_c;
  bpu_pred_t s2_pred_c;
  always_comb begin
    s2_out_pkt                   = '0;
    s2_out_pkt.ftq_idx           = CFG_OVER_PIPE ? s2_reg_q.ftq_idx     : ftq_alloc_idx_i;
    s2_out_pkt.s1_hit            = CFG_OVER_PIPE ? s2_reg_q.s1_hit      : s1_uftb_hit;
    s2_out_pkt.s1_uftb_idx       = CFG_OVER_PIPE ? s2_reg_q.s1_uftb_idx : s1_uftb_hit_idx;
    s2_out_pkt.start_pc          = s2_in_pc;
    s2_out_pkt.entry_ghr         = s2_in_ghr;
    s2_out_pkt.entry_phr         = s2_in_phr;
    s2_out_pkt.entry_ras_tos     = s2_in_ras_tos;
    s2_out_pkt.entry_ras_top_val = s2_in_ras_top_val;
    s2_out_pkt.s0_elig           = s2_s0_elig;
    s2_out_pkt.s0_off            = s2_btb_e.s0_off;
    s2_out_pkt.s0_rvc            = s2_btb_e.s0_rvc;
    s2_out_pkt.s0_type           = s2_btb_e.s0_type;
    s2_out_pkt.s0_tgt            = s2_btb_e.s0_tgt;
    s2_out_pkt.s0_prov_bank      = s2_s0_prov_bank;
    s2_out_pkt.s0_prov_dir       = s2_s0_prov_dir;
    s2_out_pkt.s0_alt_dir        = s2_s0_alt_dir;
    s2_out_pkt.s0_prov_weak      = s2_s0_prov_weak;
    s2_out_pkt.s0_tage_dir       = s2_s0_tage_dir;
    s2_out_pkt.s0_tage_bkt       = s2_s0_tage_bkt;
    s2_out_pkt.s0_loop_ov        = s2_s0_loop_ov;
    s2_out_pkt.s1_elig           = s2_s1_elig;
    s2_out_pkt.s1_off            = s2_btb_e.s1_off;
    s2_out_pkt.s1_rvc            = s2_btb_e.s1_rvc;
    s2_out_pkt.s1_type           = s2_btb_e.s1_type;
    s2_out_pkt.s1_tgt            = s2_btb_e.s1_tgt;
    s2_out_pkt.s1_prov_bank      = s2_s1_prov_bank;
    s2_out_pkt.s1_prov_dir       = s2_s1_prov_dir;
    s2_out_pkt.s1_alt_dir        = s2_s1_alt_dir;
    s2_out_pkt.s1_prov_weak      = s2_s1_prov_weak;
    s2_out_pkt.s1_tage_dir       = s2_s1_tage_dir;
    s2_out_pkt.s1_tage_bkt       = s2_s1_tage_bkt;
    s2_out_pkt.s1_loop_ov        = s2_s1_loop_ov;
    s2_out_pkt.s2_next_pc        = s2_next_pc;
    s2_out_pkt.s2_taken_any      = s2_taken_any;
    s2_out_pkt.s2_taken_slot     = s2_taken_slot;
    s2_out_pkt.s2_ghr_sh_cnt     = s2_ghr_sh_cnt;
    s2_out_pkt.s2_ghr_sh_bits    = s2_ghr_sh_bits;
    s2_out_pkt.s2_phr_bit        = s2_phr_bit;
    s2_out_pkt.s2_ras_tos_next   = s2_ras_tos_next;

    // S1 fast prediction packet (emitted to FTQ at Cycle 0 when CFG_OVER_PIPE=1)
    s1_pred_c                      = '0;
    s1_pred_c.valid                = !flush_i && !(br_redir_i.valid && br_redir_i.mispred);
    s1_pred_c.start_pc             = pc_q;
    s1_pred_c.fall_off             = s1_rem_hw[2:0] - 3'd1;
    s1_pred_c.slots[0].valid       = s1_s0_elig || s1_s1_elig;
    s1_pred_c.slots[0].offset      = (s1_s0_elig || s1_s1_elig)
                                     ? (CFG_UNALIGNED_FETCH ? s1_win_off : (s1_win_off - s1_start_hw)) : 3'd0;
    s1_pred_c.slots[0].is_rvc      = s1_win_rvc;
    s1_pred_c.slots[0].cfi_type    = s1_win_type;
    s1_pred_c.slots[0].pred_taken  = s1_taken_any;
    s1_pred_c.slots[0].pred_target = s1_next_pc;
    s1_pred_c.slots[1].valid       = s1_s1_elig;
    s1_pred_c.slots[1].offset      = s1_s1_elig
                                     ? (CFG_UNALIGNED_FETCH ? s1_uftb_e.s1_off : (s1_uftb_e.s1_off - s1_start_hw)) : 3'd0;
    s1_pred_c.slots[1].is_rvc      = s1_uftb_e.s1_rvc;
    s1_pred_c.slots[1].cfi_type    = s1_uftb_e.s1_type;
    s1_pred_c.slots[1].pred_taken  = s1_s1_taken;
    s1_pred_c.slots[1].pred_target = s1_s1_tgt;
    s1_pred_c.taken_any            = s1_taken_any;
    s1_pred_c.taken_slot           = s1_taken_slot;
    s1_pred_c.low_conf             = 1'b0;
    s1_pred_c.next_pc              = s1_next_pc;
    s1_pred_c.ras_tos              = ras_tos_q;
    s1_pred_c.ras_top_val          = s1_ras_top_val;
    s1_pred_c.meta                 = {VELA_BPU_META_W{1'b0}};
    s1_pred_c.meta[4:0]            = ftq_alloc_idx_i[4:0];
    s1_pred_c.meta[122]            = ftq_alloc_idx_i[5];
    s1_pred_c.meta[9:5]            = ras_tos_q;

    // S2 override prediction packet (patches FTQ[s2_reg_q.ftq_idx] on s2_ovrd)
    s2_pred_c                      = '0;
    s2_pred_c.valid                = s2_in_valid && !flush_i && !(br_redir_i.valid && br_redir_i.mispred);
    s2_pred_c.start_pc             = s2_in_pc;
    s2_pred_c.fall_off             = s2_rem_hw[2:0] - 3'd1;
    s2_pred_c.slots[0].valid       = s2_s0_elig || s2_s1_elig;
    s2_pred_c.slots[0].offset      = (s2_s0_elig || s2_s1_elig)
                                     ? (CFG_UNALIGNED_FETCH ? s2_win_off : (s2_win_off - s2_start_hw)) : 3'd0;
    s2_pred_c.slots[0].is_rvc      = s2_win_rvc;
    s2_pred_c.slots[0].cfi_type    = s2_win_type;
    s2_pred_c.slots[0].pred_taken  = s2_taken_any;
    s2_pred_c.slots[0].pred_target = s2_next_pc;
    s2_pred_c.slots[1].valid       = s2_s1_elig;
    s2_pred_c.slots[1].offset      = s2_s1_elig
                                     ? (CFG_UNALIGNED_FETCH ? s2_btb_e.s1_off : (s2_btb_e.s1_off - s2_start_hw)) : 3'd0;
    s2_pred_c.slots[1].is_rvc      = s2_btb_e.s1_rvc;
    s2_pred_c.slots[1].cfi_type    = s2_btb_e.s1_type;
    s2_pred_c.slots[1].pred_taken  = s2_s1_taken;
    s2_pred_c.slots[1].pred_target = s2_s1_tgt;
    s2_pred_c.taken_any            = s2_taken_any;
    s2_pred_c.taken_slot           = s2_taken_slot;
    s2_pred_c.low_conf             = 1'b0;
    s2_pred_c.next_pc              = s2_next_pc;
    s2_pred_c.ras_tos              = s2_in_ras_tos;
    s2_pred_c.ras_top_val          = s2_in_ras_top_val;
    s2_pred_c.meta                 = {VELA_BPU_META_W{1'b0}};
    s2_pred_c.meta[4:0]            = s2_out_pkt.ftq_idx[4:0];
    s2_pred_c.meta[122]            = s2_out_pkt.ftq_idx[5];
    s2_pred_c.meta[9:5]            = s2_in_ras_tos;
  end

  // ==========================================================================
  // 7. STAGE 3 (S3): MP-Perceptron + Whole-RF RUNLTS + Online SGD + 4T ITTAGE
  // ==========================================================================
  logic     s3_in_valid;
  s3_pipe_t s3_in;

  assign s3_in_valid = CFG_OVER_PIPE ? s3_valid_q : 1'b1;
  assign s3_in       = CFG_OVER_PIPE ? s3_reg_q   : s2_out_pkt;

  logic [2:0]            s3_start_hw;
  logic [3:0]            s3_rem_hw;
  logic [VELA_PC_HW_W-1:0] s3_fall_pc;
  logic                  s3_s0_is_br, s3_s1_is_br;
  logic [17:0]           s3_s0_br_pc, s3_s1_br_pc;
  logic [GHR_W-1:0]      s3_ghr_s0, s3_ghr_s1;

  assign s3_start_hw = s3_in.start_pc[2:0];
  assign s3_rem_hw   = calc_rem_hw(s3_in.start_pc);
  assign s3_fall_pc  = s3_in.start_pc + {{(VELA_PC_HW_W-4){1'b0}}, s3_rem_hw};
  assign s3_s0_is_br = s3_in.s0_elig && (s3_in.s0_type == CFI_BR);
  assign s3_s1_is_br = s3_in.s1_elig && (s3_in.s1_type == CFI_BR);
  assign s3_s0_br_pc = CFG_UNALIGNED_FETCH ? (s3_in.start_pc[17:0] + {15'd0, s3_in.s0_off})
                                           : {s3_in.start_pc[17:3], s3_in.s0_off};
  assign s3_s1_br_pc = CFG_UNALIGNED_FETCH ? (s3_in.start_pc[17:0] + {15'd0, s3_in.s1_off})
                                           : {s3_in.start_pc[17:3], s3_in.s1_off};
  assign s3_ghr_s0   = s3_in.entry_ghr;
  assign s3_ghr_s1   = s3_s0_is_br ? {s3_in.entry_ghr[GHR_W-2:0], 1'b0} : s3_in.entry_ghr;

  // Shared non-GHR MP-Perceptron signatures (PATH, BLURRY, RECENCY)
  logic [7:0] mp_path_sig;
  logic [7:0] mp_blurry_sig;
  logic [7:0] mp_rec_sig;

  always_comb begin
    logic [7:0] ph;
    logic [7:0] bh;
    logic [7:0] rh;
    ph = 8'hC5;
    for (int i = 0; i < PATH_LEN; i++) begin
      ph = {ph[6:0], ph[7]} ^ path_ring_q[i];
    end
    mp_path_sig = ph;

    bh = 8'h5A;
    for (int i = 0; i < BLURRY_LEN; i++) begin
      bh = {bh[5:0], bh[7:6]} ^ blurry_ring_q[i];
    end
    mp_blurry_sig = bh;

    rh = 8'h88;
    for (int i = 0; i < REC_DEPTH; i++) begin
      rh = {rh[4:0], rh[7:5]} ^ recency_q[i][7:0] ^ {6'd0, recency_q[i][9:8]};
    end
    mp_rec_sig = rh;
  end

  // Whole-RF RUNLTS Live Feature Extraction (Recent 4-Write Sequence + ABI a0/a1/a2/t0/s0)
  logic        wrf_seq_has_feat;
  logic [14:0] wrf_seq_feat;
  logic        wrf_abi_has_feat;
  logic [14:0] wrf_abi_feat;

  always_comb begin
    logic [1:0] seq_pick;
    logic       found_ld;

    // Prioritize most recent load write in 4-write sequence ring; else most recent write
    found_ld = 1'b0;
    seq_pick = 2'd0;
    for (int k = 3; k >= 0; k--) begin
      if ((k < {29'd0, wrf_seq_cnt_q}) && wrf_seq_is_ld_q[k]) begin
        found_ld = 1'b1;
        seq_pick = k[1:0];
      end
    end

    wrf_seq_has_feat = (wrf_seq_cnt_q != 3'd0);
    if (found_ld) begin
      wrf_seq_feat = {wrf_seq_rd_q[seq_pick][2:0], wrf_seq_dig_q[seq_pick]};
    end else begin
      wrf_seq_feat = {wrf_seq_rd_q[0][2:0], wrf_seq_dig_q[0]};
    end

    // ABI digest from live 32x12b RF table: pick most recently written ABI reg among a0/a1/a2/t0/s0
    wrf_abi_has_feat = (wrf_last_abi_q != 3'd0);
    case (wrf_last_abi_q)
      3'd1:    wrf_abi_feat = {3'd1, wrf_dig_q[10]}; // a0
      3'd2:    wrf_abi_feat = {3'd2, wrf_dig_q[11]}; // a1
      3'd3:    wrf_abi_feat = {3'd3, wrf_dig_q[12]}; // a2
      3'd4:    wrf_abi_feat = {3'd4, wrf_dig_q[5]};  // t0
      3'd5:    wrf_abi_feat = {3'd5, wrf_dig_q[8]};  // s0
      default: wrf_abi_feat = 15'd0;
    endcase
  end

  // Per-Slot MP-Perceptron + RUNLTS + Online Meta-Weighted Fusion (Parallel s0 & s1)
  logic [MP_NT-1:0][MP_IDX_W-1:0] s3_s0_mp_idx, s3_s1_mp_idx;
  logic [WRF_IDX_W-1:0]           s3_s0_wseq_idx, s3_s0_wabi_idx;
  logic [WRF_IDX_W-1:0]           s3_s1_wseq_idx, s3_s1_wabi_idx;
  logic [WRF_GATE_W-1:0]          s3_s0_gslot, s3_s1_gslot;
  logic [1:0]                     s3_s0_wrf_avail, s3_s1_wrf_avail;
  logic                           s3_s0_wrf_act, s3_s1_wrf_act;
  logic signed [10:0]             s3_s0_sum, s3_s1_sum;
  logic [10:0]                    s3_s0_abs_sum, s3_s1_abs_sum;
  logic                           s3_s0_ctrl_pred, s3_s1_ctrl_pred;
  logic                           s3_s0_dir, s3_s1_dir;

  always_comb begin
    logic [15:0]        lhr0, lhr1, mh0, mh1;
    logic [4:0]         mb0, mb1;
    logic signed [10:0] acc0, acc1;
    logic signed [10:0] tw0, tw1;
    logic signed [5:0]  w_tmp;

    // ---- Slot 0 ----
    lhr0 = lht_valid_q[s3_s0_br_pc[7:0]] ? lht_q[s3_s0_br_pc[7:0]] : 16'd0;
    mb0  = s3_s0_br_pc[4:0] ^ s3_s0_br_pc[8:4];
    mh0  = mod_hist_q[mb0];

    s3_s0_mp_idx[0]  = mp_hash8(s3_s0_br_pc[15:0], 4'd0,  {3'b0, s3_in.s0_tage_dir, s3_ghr_s0[3:0]});
    s3_s0_mp_idx[1]  = mp_hash8(s3_s0_br_pc[15:0], 4'd1,  fold_ghr_8(s3_ghr_s0, 12));
    s3_s0_mp_idx[2]  = mp_hash8(s3_s0_br_pc[15:0], 4'd2,  fold_ghr_8(s3_ghr_s0, 24));
    s3_s0_mp_idx[3]  = mp_hash8(s3_s0_br_pc[15:0], 4'd3,  fold_ghr_8(s3_ghr_s0, 48));
    s3_s0_mp_idx[4]  = mp_hash8(s3_s0_br_pc[15:0], 4'd4,  fold_ghr_8(s3_ghr_s0, 96));
    s3_s0_mp_idx[5]  = mp_hash8(s3_s0_br_pc[15:0], 4'd5,  fold_ghr_8(s3_ghr_s0, 180));
    s3_s0_mp_idx[6]  = mp_hash8(s3_s0_br_pc[15:0], 4'd6,  mp_path_sig);
    s3_s0_mp_idx[7]  = mp_hash8(s3_s0_br_pc[15:0], 4'd7,  mp_blurry_sig);
    s3_s0_mp_idx[8]  = mp_hash8(s3_s0_br_pc[15:0], 4'd8,  lhr0[7:0] ^ lhr0[15:8]);
    s3_s0_mp_idx[9]  = mp_hash8(s3_s0_br_pc[15:0], 4'd9,  imli_cnt_q ^ {s3_ghr_s0[3:0], 4'b0});
    s3_s0_mp_idx[10] = mp_hash8(s3_s0_br_pc[15:0], 4'd10, mh0[7:0] ^ mh0[15:8]);
    s3_s0_mp_idx[11] = mp_hash8(s3_s0_br_pc[15:0], 4'd11, mp_rec_sig);

    w_tmp = w_tage_q[s3_in.s0_tage_bkt];
    tw0   = {{4{w_tmp[5]}}, w_tmp, 1'b0}; // 2 * w_tage
    acc0  = s3_in.s0_tage_dir ? tw0 : -tw0;

    if (CFG_MP_PERC) begin
      for (int k = 0; k < MP_NT; k++) begin
        w_tmp = mp_valid_q[k][s3_s0_mp_idx[k]] ? mp_w_q[k][s3_s0_mp_idx[k]] : 6'sd0;
        acc0  = acc0 + {{5{w_tmp[5]}}, w_tmp};
      end
    end
    s3_s0_ctrl_pred = (acc0 >= 11'sd0);

    s3_s0_gslot     = s3_s0_br_pc[WRF_GATE_W-1:0];
    s3_s0_wseq_idx  = wrf_hash9(s3_s0_br_pc[17:0], wrf_seq_feat);
    s3_s0_wabi_idx  = wrf_hash9(s3_s0_br_pc[17:0], wrf_abi_feat);
    s3_s0_wrf_avail = CFG_RUNLTS ? {wrf_abi_has_feat, wrf_seq_has_feat} : 2'b00;
    s3_s0_wrf_act   = 1'b0;

    if (CFG_RUNLTS) begin
      if (wrf_seq_has_feat && (wrf_seq_gate_q[s3_s0_gslot] >= 4'sd1)) begin
        w_tmp         = wrf_seq_valid_q[s3_s0_wseq_idx] ? sc_wrf_seq_q[s3_s0_wseq_idx] : 6'sd0;
        acc0          = acc0 + {{4{w_tmp[5]}}, w_tmp, 1'b0}; // 2 * sc_wrf_seq
        s3_s0_wrf_act = 1'b1;
      end
      if (wrf_abi_has_feat && (wrf_abi_gate_q[s3_s0_gslot] >= 4'sd1)) begin
        w_tmp         = wrf_abi_valid_q[s3_s0_wabi_idx] ? sc_wrf_abi_q[s3_s0_wabi_idx] : 6'sd0;
        acc0          = acc0 + {{4{w_tmp[5]}}, w_tmp, 1'b0}; // 2 * sc_wrf_abi
        s3_s0_wrf_act = 1'b1;
      end
    end

    s3_s0_sum     = acc0;
    s3_s0_abs_sum = acc0[10] ? (~acc0 + 11'd1) : acc0;
    if (s3_in.s0_loop_ov) begin
      s3_s0_dir = 1'b0;
    end else if (!CFG_MP_PERC && !CFG_RUNLTS) begin
      s3_s0_dir = s3_in.s0_tage_dir;
    end else if (CFG_SC_GATE && !s3_s0_wrf_act && (s3_in.s0_tage_bkt >= 3'd4) &&
                 (s3_s0_abs_sum < {3'd0, theta_q})) begin
      s3_s0_dir = s3_in.s0_tage_dir;
    end else begin
      s3_s0_dir = (acc0 >= 11'sd0);
    end

    // ---- Slot 1 ----
    lhr1 = lht_valid_q[s3_s1_br_pc[7:0]] ? lht_q[s3_s1_br_pc[7:0]] : 16'd0;
    mb1  = s3_s1_br_pc[4:0] ^ s3_s1_br_pc[8:4];
    mh1  = mod_hist_q[mb1];

    s3_s1_mp_idx[0]  = mp_hash8(s3_s1_br_pc[15:0], 4'd0,  {3'b0, s3_in.s1_tage_dir, s3_ghr_s1[3:0]});
    s3_s1_mp_idx[1]  = mp_hash8(s3_s1_br_pc[15:0], 4'd1,  fold_ghr_8(s3_ghr_s1, 12));
    s3_s1_mp_idx[2]  = mp_hash8(s3_s1_br_pc[15:0], 4'd2,  fold_ghr_8(s3_ghr_s1, 24));
    s3_s1_mp_idx[3]  = mp_hash8(s3_s1_br_pc[15:0], 4'd3,  fold_ghr_8(s3_ghr_s1, 48));
    s3_s1_mp_idx[4]  = mp_hash8(s3_s1_br_pc[15:0], 4'd4,  fold_ghr_8(s3_ghr_s1, 96));
    s3_s1_mp_idx[5]  = mp_hash8(s3_s1_br_pc[15:0], 4'd5,  fold_ghr_8(s3_ghr_s1, 180));
    s3_s1_mp_idx[6]  = mp_hash8(s3_s1_br_pc[15:0], 4'd6,  mp_path_sig);
    s3_s1_mp_idx[7]  = mp_hash8(s3_s1_br_pc[15:0], 4'd7,  mp_blurry_sig);
    s3_s1_mp_idx[8]  = mp_hash8(s3_s1_br_pc[15:0], 4'd8,  lhr1[7:0] ^ lhr1[15:8]);
    s3_s1_mp_idx[9]  = mp_hash8(s3_s1_br_pc[15:0], 4'd9,  imli_cnt_q ^ {s3_ghr_s1[3:0], 4'b0});
    s3_s1_mp_idx[10] = mp_hash8(s3_s1_br_pc[15:0], 4'd10, mh1[7:0] ^ mh1[15:8]);
    s3_s1_mp_idx[11] = mp_hash8(s3_s1_br_pc[15:0], 4'd11, mp_rec_sig);

    w_tmp = w_tage_q[s3_in.s1_tage_bkt];
    tw1   = {{4{w_tmp[5]}}, w_tmp, 1'b0};
    acc1  = s3_in.s1_tage_dir ? tw1 : -tw1;

    if (CFG_MP_PERC) begin
      for (int k = 0; k < MP_NT; k++) begin
        w_tmp = mp_valid_q[k][s3_s1_mp_idx[k]] ? mp_w_q[k][s3_s1_mp_idx[k]] : 6'sd0;
        acc1  = acc1 + {{5{w_tmp[5]}}, w_tmp};
      end
    end
    s3_s1_ctrl_pred = (acc1 >= 11'sd0);

    s3_s1_gslot     = s3_s1_br_pc[WRF_GATE_W-1:0];
    s3_s1_wseq_idx  = wrf_hash9(s3_s1_br_pc[17:0], wrf_seq_feat);
    s3_s1_wabi_idx  = wrf_hash9(s3_s1_br_pc[17:0], wrf_abi_feat);
    s3_s1_wrf_avail = CFG_RUNLTS ? {wrf_abi_has_feat, wrf_seq_has_feat} : 2'b00;
    s3_s1_wrf_act   = 1'b0;

    if (CFG_RUNLTS) begin
      if (wrf_seq_has_feat && (wrf_seq_gate_q[s3_s1_gslot] >= 4'sd1)) begin
        w_tmp         = wrf_seq_valid_q[s3_s1_wseq_idx] ? sc_wrf_seq_q[s3_s1_wseq_idx] : 6'sd0;
        acc1          = acc1 + {{4{w_tmp[5]}}, w_tmp, 1'b0};
        s3_s1_wrf_act = 1'b1;
      end
      if (wrf_abi_has_feat && (wrf_abi_gate_q[s3_s1_gslot] >= 4'sd1)) begin
        w_tmp         = wrf_abi_valid_q[s3_s1_wabi_idx] ? sc_wrf_abi_q[s3_s1_wabi_idx] : 6'sd0;
        acc1          = acc1 + {{4{w_tmp[5]}}, w_tmp, 1'b0};
        s3_s1_wrf_act = 1'b1;
      end
    end

    s3_s1_sum     = acc1;
    s3_s1_abs_sum = acc1[10] ? (~acc1 + 11'd1) : acc1;
    if (s3_in.s1_loop_ov) begin
      s3_s1_dir = 1'b0;
    end else if (!CFG_MP_PERC && !CFG_RUNLTS) begin
      s3_s1_dir = s3_in.s1_tage_dir;
    end else if (CFG_SC_GATE && !s3_s1_wrf_act && (s3_in.s1_tage_bkt >= 3'd4) &&
                 (s3_s1_abs_sum < {3'd0, theta_q})) begin
      s3_s1_dir = s3_in.s1_tage_dir;
    end else begin
      s3_s1_dir = (acc1 >= 11'sd0);
    end
  end

  // 4/6-Table Geometric ITTAGE Lookup in S3 (L = {0, 4, 12, 28[, 64, 128]})
  logic [5:0][ITT_IDX_W-1:0]         s3_s0_it_idx, s3_s1_it_idx;
  logic [5:0][ITT_TAG_W-1:0]         s3_s0_it_tag, s3_s1_it_tag;
  logic [5:0]                        s3_s0_it_hit, s3_s1_it_hit;
  logic [2:0]                        s3_s0_itt_prov, s3_s1_itt_prov;
  logic [1:0]                        s3_s0_itt_u,    s3_s1_itt_u;
  logic [VELA_PC_HW_W-1:0]             s3_s0_itt_tgt,  s3_s1_itt_tgt;

  always_comb begin
    s3_s0_it_idx[0] = calc_itt_idx(s3_s0_br_pc[15:0], s3_ghr_s0, s3_in.entry_phr, 0);
    s3_s0_it_idx[1] = calc_itt_idx(s3_s0_br_pc[15:0], s3_ghr_s0, s3_in.entry_phr, 4);
    s3_s0_it_idx[2] = calc_itt_idx(s3_s0_br_pc[15:0], s3_ghr_s0, s3_in.entry_phr, 12);
    s3_s0_it_idx[3] = calc_itt_idx(s3_s0_br_pc[15:0], s3_ghr_s0, s3_in.entry_phr, 28);
    s3_s0_it_idx[4] = calc_itt_idx(s3_s0_br_pc[15:0], s3_ghr_s0, s3_in.entry_phr, 64);
    s3_s0_it_idx[5] = calc_itt_idx(s3_s0_br_pc[15:0], s3_ghr_s0, s3_in.entry_phr, 128);

    s3_s0_it_tag[0] = calc_itt_tag(s3_s0_br_pc[17:0], s3_ghr_s0, s3_in.entry_phr, 0);
    s3_s0_it_tag[1] = calc_itt_tag(s3_s0_br_pc[17:0], s3_ghr_s0, s3_in.entry_phr, 4);
    s3_s0_it_tag[2] = calc_itt_tag(s3_s0_br_pc[17:0], s3_ghr_s0, s3_in.entry_phr, 12);
    s3_s0_it_tag[3] = calc_itt_tag(s3_s0_br_pc[17:0], s3_ghr_s0, s3_in.entry_phr, 28);
    s3_s0_it_tag[4] = calc_itt_tag(s3_s0_br_pc[17:0], s3_ghr_s0, s3_in.entry_phr, 64);
    s3_s0_it_tag[5] = calc_itt_tag(s3_s0_br_pc[17:0], s3_ghr_s0, s3_in.entry_phr, 128);

    s3_s0_it_hit[0] = CFG_ITTAGE && itt_valid_q[0][s3_s0_it_idx[0]] && (itt_t0_q[s3_s0_it_idx[0]].tag == s3_s0_it_tag[0]);
    s3_s0_it_hit[1] = CFG_ITTAGE && itt_valid_q[1][s3_s0_it_idx[1]] && (itt_t1_q[s3_s0_it_idx[1]].tag == s3_s0_it_tag[1]);
    s3_s0_it_hit[2] = CFG_ITTAGE && itt_valid_q[2][s3_s0_it_idx[2]] && (itt_t2_q[s3_s0_it_idx[2]].tag == s3_s0_it_tag[2]);
    s3_s0_it_hit[3] = CFG_ITTAGE && itt_valid_q[3][s3_s0_it_idx[3]] && (itt_t3_q[s3_s0_it_idx[3]].tag == s3_s0_it_tag[3]);
    s3_s0_it_hit[4] = CFG_ITTAGE && CFG_ITTAGE_BIG && itt_valid_q[4][s3_s0_it_idx[4]] && (itt_t4_q[s3_s0_it_idx[4][ITT_EXT_W-1:0]].tag == s3_s0_it_tag[4]);
    s3_s0_it_hit[5] = CFG_ITTAGE && CFG_ITTAGE_BIG && itt_valid_q[5][s3_s0_it_idx[5]] && (itt_t5_q[s3_s0_it_idx[5][ITT_EXT_W-1:0]].tag == s3_s0_it_tag[5]);

    if (s3_s0_it_hit[5]) begin
      s3_s0_itt_prov = 3'd6;
      s3_s0_itt_tgt  = itt_t5_q[s3_s0_it_idx[5][ITT_EXT_W-1:0]].tgt;
      s3_s0_itt_u    = itt_t5_q[s3_s0_it_idx[5][ITT_EXT_W-1:0]].u;
    end else if (s3_s0_it_hit[4]) begin
      s3_s0_itt_prov = 3'd5;
      s3_s0_itt_tgt  = itt_t4_q[s3_s0_it_idx[4][ITT_EXT_W-1:0]].tgt;
      s3_s0_itt_u    = itt_t4_q[s3_s0_it_idx[4][ITT_EXT_W-1:0]].u;
    end else if (s3_s0_it_hit[3]) begin
      s3_s0_itt_prov = 3'd4; s3_s0_itt_tgt = itt_t3_q[s3_s0_it_idx[3]].tgt; s3_s0_itt_u = itt_t3_q[s3_s0_it_idx[3]].u;
    end else if (s3_s0_it_hit[2]) begin
      s3_s0_itt_prov = 3'd3; s3_s0_itt_tgt = itt_t2_q[s3_s0_it_idx[2]].tgt; s3_s0_itt_u = itt_t2_q[s3_s0_it_idx[2]].u;
    end else if (s3_s0_it_hit[1]) begin
      s3_s0_itt_prov = 3'd2; s3_s0_itt_tgt = itt_t1_q[s3_s0_it_idx[1]].tgt; s3_s0_itt_u = itt_t1_q[s3_s0_it_idx[1]].u;
    end else if (s3_s0_it_hit[0]) begin
      s3_s0_itt_prov = 3'd1; s3_s0_itt_tgt = itt_t0_q[s3_s0_it_idx[0]].tgt; s3_s0_itt_u = itt_t0_q[s3_s0_it_idx[0]].u;
    end else begin
      s3_s0_itt_prov = 3'd0; s3_s0_itt_tgt = s3_in.s0_tgt;                 s3_s0_itt_u = 2'd0;
    end

    s3_s1_it_idx[0] = calc_itt_idx(s3_s1_br_pc[15:0], s3_ghr_s1, s3_in.entry_phr, 0);
    s3_s1_it_idx[1] = calc_itt_idx(s3_s1_br_pc[15:0], s3_ghr_s1, s3_in.entry_phr, 4);
    s3_s1_it_idx[2] = calc_itt_idx(s3_s1_br_pc[15:0], s3_ghr_s1, s3_in.entry_phr, 12);
    s3_s1_it_idx[3] = calc_itt_idx(s3_s1_br_pc[15:0], s3_ghr_s1, s3_in.entry_phr, 28);
    s3_s1_it_idx[4] = calc_itt_idx(s3_s1_br_pc[15:0], s3_ghr_s1, s3_in.entry_phr, 64);
    s3_s1_it_idx[5] = calc_itt_idx(s3_s1_br_pc[15:0], s3_ghr_s1, s3_in.entry_phr, 128);

    s3_s1_it_tag[0] = calc_itt_tag(s3_s1_br_pc[17:0], s3_ghr_s1, s3_in.entry_phr, 0);
    s3_s1_it_tag[1] = calc_itt_tag(s3_s1_br_pc[17:0], s3_ghr_s1, s3_in.entry_phr, 4);
    s3_s1_it_tag[2] = calc_itt_tag(s3_s1_br_pc[17:0], s3_ghr_s1, s3_in.entry_phr, 12);
    s3_s1_it_tag[3] = calc_itt_tag(s3_s1_br_pc[17:0], s3_ghr_s1, s3_in.entry_phr, 28);
    s3_s1_it_tag[4] = calc_itt_tag(s3_s1_br_pc[17:0], s3_ghr_s1, s3_in.entry_phr, 64);
    s3_s1_it_tag[5] = calc_itt_tag(s3_s1_br_pc[17:0], s3_ghr_s1, s3_in.entry_phr, 128);

    s3_s1_it_hit[0] = CFG_ITTAGE && itt_valid_q[0][s3_s1_it_idx[0]] && (itt_t0_q[s3_s1_it_idx[0]].tag == s3_s1_it_tag[0]);
    s3_s1_it_hit[1] = CFG_ITTAGE && itt_valid_q[1][s3_s1_it_idx[1]] && (itt_t1_q[s3_s1_it_idx[1]].tag == s3_s1_it_tag[1]);
    s3_s1_it_hit[2] = CFG_ITTAGE && itt_valid_q[2][s3_s1_it_idx[2]] && (itt_t2_q[s3_s1_it_idx[2]].tag == s3_s1_it_tag[2]);
    s3_s1_it_hit[3] = CFG_ITTAGE && itt_valid_q[3][s3_s1_it_idx[3]] && (itt_t3_q[s3_s1_it_idx[3]].tag == s3_s1_it_tag[3]);
    s3_s1_it_hit[4] = CFG_ITTAGE && CFG_ITTAGE_BIG && itt_valid_q[4][s3_s1_it_idx[4]] && (itt_t4_q[s3_s1_it_idx[4][ITT_EXT_W-1:0]].tag == s3_s1_it_tag[4]);
    s3_s1_it_hit[5] = CFG_ITTAGE && CFG_ITTAGE_BIG && itt_valid_q[5][s3_s1_it_idx[5]] && (itt_t5_q[s3_s1_it_idx[5][ITT_EXT_W-1:0]].tag == s3_s1_it_tag[5]);

    if (s3_s1_it_hit[5]) begin
      s3_s1_itt_prov = 3'd6;
      s3_s1_itt_tgt  = itt_t5_q[s3_s1_it_idx[5][ITT_EXT_W-1:0]].tgt;
      s3_s1_itt_u    = itt_t5_q[s3_s1_it_idx[5][ITT_EXT_W-1:0]].u;
    end else if (s3_s1_it_hit[4]) begin
      s3_s1_itt_prov = 3'd5;
      s3_s1_itt_tgt  = itt_t4_q[s3_s1_it_idx[4][ITT_EXT_W-1:0]].tgt;
      s3_s1_itt_u    = itt_t4_q[s3_s1_it_idx[4][ITT_EXT_W-1:0]].u;
    end else if (s3_s1_it_hit[3]) begin
      s3_s1_itt_prov = 3'd4; s3_s1_itt_tgt = itt_t3_q[s3_s1_it_idx[3]].tgt; s3_s1_itt_u = itt_t3_q[s3_s1_it_idx[3]].u;
    end else if (s3_s1_it_hit[2]) begin
      s3_s1_itt_prov = 3'd3; s3_s1_itt_tgt = itt_t2_q[s3_s1_it_idx[2]].tgt; s3_s1_itt_u = itt_t2_q[s3_s1_it_idx[2]].u;
    end else if (s3_s1_it_hit[1]) begin
      s3_s1_itt_prov = 3'd2; s3_s1_itt_tgt = itt_t1_q[s3_s1_it_idx[1]].tgt; s3_s1_itt_u = itt_t1_q[s3_s1_it_idx[1]].u;
    end else if (s3_s1_it_hit[0]) begin
      s3_s1_itt_prov = 3'd1; s3_s1_itt_tgt = itt_t0_q[s3_s1_it_idx[0]].tgt; s3_s1_itt_u = itt_t0_q[s3_s1_it_idx[0]].u;
    end else begin
      s3_s1_itt_prov = 3'd0; s3_s1_itt_tgt = s3_in.s1_tgt;                 s3_s1_itt_u = 2'd0;
    end
  end

  // S3 Final Resolution, Override Detection, Low-Conf Tagging & pred_o Output
  logic                  s3_s0_taken, s3_s1_taken;
  logic [VELA_PC_HW_W-1:0] s3_s0_tgt, s3_s1_tgt;
  logic                  s3_taken_any, s3_taken_slot;
  logic [VELA_PC_HW_W-1:0] s3_next_pc;
  logic [VELA_FETCH_OFF_W-1:0] s3_win_off;
  logic                  s3_win_rvc;
  logic [2:0]            s3_win_type;
  logic                  s3_win_is_s1;
  logic [1:0]            s3_ghr_sh_cnt, s3_ghr_sh_bits;
  logic                  s3_phr_bit;
  logic [GHR_W-1:0]      s3_ghr_next;
  logic [PHR_W-1:0]      s3_phr_next;
  logic [VELA_RAS_W-1:0]   s3_ras_tos_next;
  logic                  s3_ras_do_push;
  logic [VELA_PC_HW_W-1:0] s3_ras_push_val;
  logic                  s3_ovrd;
  logic                  s3_low_conf;
  logic                  s3_runlts_flip;

  always_comb begin
    s3_s0_taken = 1'b0;
    s3_s0_tgt   = s3_fall_pc;
    if (s3_in.s0_elig) begin
      if (s3_in.s0_type == CFI_BR) begin
        s3_s0_taken = s3_s0_dir;
        s3_s0_tgt   = s3_s0_taken ? s3_in.s0_tgt : s3_fall_pc;
      end else if (s3_in.s0_type == CFI_RET) begin
        s3_s0_taken = 1'b1;
        s3_s0_tgt   = s3_in.entry_ras_top_val;
      end else if ((s3_in.s0_type == CFI_IND) || (s3_in.s0_type == CFI_ICALL)) begin
        s3_s0_taken = 1'b1;
        s3_s0_tgt   = s3_s0_itt_tgt;
      end else begin
        s3_s0_taken = 1'b1;
        s3_s0_tgt   = s3_in.s0_tgt;
      end
    end

    s3_s1_taken = 1'b0;
    s3_s1_tgt   = s3_fall_pc;
    if (s3_in.s1_elig) begin
      if (s3_in.s1_type == CFI_BR) begin
        s3_s1_taken = s3_s1_dir;
        s3_s1_tgt   = s3_s1_taken ? s3_in.s1_tgt : s3_fall_pc;
      end else if (s3_in.s1_type == CFI_RET) begin
        s3_s1_taken = 1'b1;
        s3_s1_tgt   = s3_in.entry_ras_top_val;
      end else if ((s3_in.s1_type == CFI_IND) || (s3_in.s1_type == CFI_ICALL)) begin
        s3_s1_taken = 1'b1;
        s3_s1_tgt   = s3_s1_itt_tgt;
      end else begin
        s3_s1_taken = 1'b1;
        s3_s1_tgt   = s3_in.s1_tgt;
      end
    end

    if (s3_s0_taken) begin
      s3_taken_any  = 1'b1;
      s3_taken_slot = 1'b0;
      s3_win_is_s1  = 1'b0;
      s3_next_pc    = s3_s0_tgt;
      s3_win_off    = s3_in.s0_off;
      s3_win_rvc    = s3_in.s0_rvc;
      s3_win_type   = s3_in.s0_type;
    end else if (s3_s1_taken) begin
      s3_taken_any  = 1'b1;
      s3_taken_slot = 1'b1;
      s3_win_is_s1  = 1'b1;
      s3_next_pc    = s3_s1_tgt;
      s3_win_off    = s3_in.s1_off;
      s3_win_rvc    = s3_in.s1_rvc;
      s3_win_type   = s3_in.s1_type;
    end else begin
      s3_taken_any  = 1'b0;
      s3_taken_slot = 1'b0;
      s3_win_is_s1  = (!s3_in.s0_elig && s3_in.s1_elig);
      s3_next_pc    = s3_fall_pc;
      s3_win_off    = s3_in.s0_elig ? s3_in.s0_off  : s3_in.s1_off;
      s3_win_rvc    = s3_in.s0_elig ? s3_in.s0_rvc  : s3_in.s1_rvc;
      s3_win_type   = s3_in.s0_elig ? s3_in.s0_type : s3_in.s1_type;
    end

    if (s3_s0_is_br) begin
      if (s3_s0_taken) begin
        s3_ghr_sh_cnt  = 2'd1;
        s3_ghr_sh_bits = 2'b01;
      end else if (s3_s1_is_br) begin
        s3_ghr_sh_cnt  = 2'd2;
        s3_ghr_sh_bits = {1'b0, s3_s1_taken};
      end else begin
        s3_ghr_sh_cnt  = 2'd1;
        s3_ghr_sh_bits = 2'b00;
      end
    end else if (!s3_s0_taken && s3_s1_is_br) begin
      s3_ghr_sh_cnt  = 2'd1;
      s3_ghr_sh_bits = {1'b0, s3_s1_taken};
    end else begin
      s3_ghr_sh_cnt  = 2'd0;
      s3_ghr_sh_bits = 2'b00;
    end

    s3_ghr_next = ghr_apply(s3_in.entry_ghr, s3_ghr_sh_cnt, s3_ghr_sh_bits);
    s3_phr_bit  = s3_win_off[0] ^ s3_next_pc[1];
    s3_phr_next = s3_taken_any ? {s3_in.entry_phr[PHR_W-2:0], s3_phr_bit} : s3_in.entry_phr;

    s3_ras_tos_next = s3_in.entry_ras_tos;
    s3_ras_do_push  = 1'b0;
    s3_ras_push_val = calc_br_pc(s3_in.start_pc, s3_win_off) +
                      (s3_win_rvc ? {{(VELA_PC_HW_W-1){1'b0}}, 1'b1}
                                  : {{(VELA_PC_HW_W-2){1'b0}}, 2'd2});
    if (s3_taken_any) begin
      if ((s3_win_type == CFI_CALL) || (s3_win_type == CFI_ICALL)) begin
        s3_ras_tos_next = s3_in.entry_ras_tos + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
        s3_ras_do_push  = 1'b1;
      end else if (s3_win_type == CFI_RET) begin
        s3_ras_tos_next = s3_in.entry_ras_tos - {{(VELA_RAS_W-1){1'b0}}, 1'b1};
      end
    end

    s3_ovrd = CFG_OVER_PIPE && s3_valid_q && (
                (s3_next_pc      != s3_reg_q.s2_next_pc)     ||
                (s3_taken_any    != s3_reg_q.s2_taken_any)   ||
                (s3_taken_slot   != s3_reg_q.s2_taken_slot)  ||
                (s3_ghr_sh_cnt   != s3_reg_q.s2_ghr_sh_cnt)  ||
                (s3_ghr_sh_bits  != s3_reg_q.s2_ghr_sh_bits) ||
                (s3_taken_any    && (s3_phr_bit != s3_reg_q.s2_phr_bit)) ||
                (s3_ras_tos_next != s3_reg_q.s2_ras_tos_next)
              );

    // Low-confidence tagging for IQ priority hints
    s3_low_conf = 1'b0;
    if (s3_in.s0_elig || s3_in.s1_elig) begin
      if (s3_win_type == CFI_BR) begin
        if (!s3_win_is_s1 && !s3_in.s0_loop_ov) begin
          s3_low_conf = (s3_in.s0_tage_bkt == 3'd0) || (s3_in.s0_tage_bkt == 3'd2) ||
                        ((CFG_MP_PERC || CFG_RUNLTS) && (s3_s0_abs_sum < 11'd24));
        end else if (s3_win_is_s1 && !s3_in.s1_loop_ov) begin
          s3_low_conf = (s3_in.s1_tage_bkt == 3'd0) || (s3_in.s1_tage_bkt == 3'd2) ||
                        ((CFG_MP_PERC || CFG_RUNLTS) && (s3_s1_abs_sum < 11'd24));
        end
      end else if ((s3_win_type == CFI_IND) || (s3_win_type == CFI_ICALL)) begin
        if (!s3_win_is_s1) begin
          s3_low_conf = (s3_s0_itt_prov == 3'd0) || (s3_s0_itt_u == 2'd0);
        end else begin
          s3_low_conf = (s3_s1_itt_prov == 3'd0) || (s3_s1_itt_u == 2'd0);
        end
      end
    end

    // Detect if Whole-RF RUNLTS actively flipped a conditional branch direction
    s3_runlts_flip = (s3_s0_is_br && !s3_in.s0_loop_ov && s3_s0_wrf_act && (s3_s0_dir != s3_s0_ctrl_pred)) ||
                     (!s3_s0_taken && s3_s1_is_br && !s3_in.s1_loop_ov && s3_s1_wrf_act && (s3_s1_dir != s3_s1_ctrl_pred));

    // Pack full S3 prediction + 128-bit metadata (snap_id == ftq_idx for exact 1:1 bijection!)
    begin
      bpu_pred_t s3_pred_c;
      s3_pred_c                      = '0;
      s3_pred_c.valid                = s3_in_valid && !flush_i && !(br_redir_i.valid && br_redir_i.mispred);
      s3_pred_c.start_pc             = s3_in.start_pc;
      s3_pred_c.fall_off             = s3_rem_hw[2:0] - 3'd1;
      s3_pred_c.slots[0].valid       = s3_in.s0_elig || s3_in.s1_elig;
      s3_pred_c.slots[0].offset      = (s3_in.s0_elig || s3_in.s1_elig)
                                       ? (CFG_UNALIGNED_FETCH ? s3_win_off : (s3_win_off - s3_start_hw)) : 3'd0;
      s3_pred_c.slots[0].is_rvc      = s3_win_rvc;
      s3_pred_c.slots[0].cfi_type    = s3_win_type;
      s3_pred_c.slots[0].pred_taken  = s3_taken_any;
      s3_pred_c.slots[0].pred_target = s3_next_pc;

      s3_pred_c.slots[1].valid       = s3_in.s1_elig;
      s3_pred_c.slots[1].offset      = s3_in.s1_elig
                                       ? (CFG_UNALIGNED_FETCH ? s3_in.s1_off : (s3_in.s1_off - s3_start_hw)) : 3'd0;
      s3_pred_c.slots[1].is_rvc      = s3_in.s1_rvc;
      s3_pred_c.slots[1].cfi_type    = s3_in.s1_type;
      s3_pred_c.slots[1].pred_taken  = s3_s1_taken;
      s3_pred_c.slots[1].pred_target = s3_s1_tgt;

      s3_pred_c.taken_any            = s3_taken_any;
      s3_pred_c.taken_slot           = s3_taken_slot;
      s3_pred_c.low_conf             = s3_low_conf;
      s3_pred_c.next_pc              = s3_next_pc;
      s3_pred_c.ras_tos              = s3_in.entry_ras_tos;
      s3_pred_c.ras_top_val          = s3_in.entry_ras_top_val;

      s3_pred_c.meta                 = {VELA_BPU_META_W{1'b0}};
      s3_pred_c.meta[4:0]            = s3_in.ftq_idx[4:0];
      s3_pred_c.meta[9:5]            = s3_in.entry_ras_tos;
      s3_pred_c.meta[10]             = s3_in.s0_elig;
      s3_pred_c.meta[11]             = s3_in.s1_elig;
      s3_pred_c.meta[12]             = s3_s0_is_br;
      s3_pred_c.meta[13]             = s3_s1_is_br;
      s3_pred_c.meta[16:14]          = s3_in.s0_off;
      s3_pred_c.meta[19:17]          = s3_in.s1_off;
      // Slot 0 meta
      s3_pred_c.meta[22:20]          = s3_in.s0_prov_bank[2:0];
      s3_pred_c.meta[23]             = s3_in.s0_prov_dir;
      s3_pred_c.meta[24]             = s3_in.s0_alt_dir;
      s3_pred_c.meta[25]             = s3_in.s0_prov_weak;
      s3_pred_c.meta[26]             = s3_in.s0_tage_dir;
      s3_pred_c.meta[29:27]          = s3_in.s0_tage_bkt;
      s3_pred_c.meta[30]             = s3_in.s0_loop_ov;
      s3_pred_c.meta[31]             = s3_s0_ctrl_pred;
      s3_pred_c.meta[32]             = s3_s0_dir;
      s3_pred_c.meta[35:33]          = s3_s0_itt_prov;
      s3_pred_c.meta[37:36]          = s3_s0_wrf_avail;
      s3_pred_c.meta[43:38]          = s3_s0_gslot;
      // Slot 1 meta
      s3_pred_c.meta[46:44]          = s3_in.s1_prov_bank[2:0];
      s3_pred_c.meta[47]             = s3_in.s1_prov_dir;
      s3_pred_c.meta[48]             = s3_in.s1_alt_dir;
      s3_pred_c.meta[49]             = s3_in.s1_prov_weak;
      s3_pred_c.meta[50]             = s3_in.s1_tage_dir;
      s3_pred_c.meta[53:51]          = s3_in.s1_tage_bkt;
      s3_pred_c.meta[54]             = s3_in.s1_loop_ov;
      s3_pred_c.meta[55]             = s3_s1_ctrl_pred;
      s3_pred_c.meta[56]             = s3_s1_dir;
      s3_pred_c.meta[59:57]          = s3_s1_itt_prov;
      s3_pred_c.meta[61:60]          = s3_s1_wrf_avail;
      s3_pred_c.meta[67:62]          = s3_s1_gslot;
      // Signed sums + observable GHR[31:0]
      s3_pred_c.meta[78:68]          = s3_s0_sum;
      s3_pred_c.meta[89:79]          = s3_s1_sum;
      s3_pred_c.meta[121:90]         = s3_in.entry_ghr[31:0];
      s3_pred_c.meta[122]            = s3_in.ftq_idx[5];
      s3_pred_c.meta[123]            = s3_in.s0_prov_bank[3];
      s3_pred_c.meta[124]            = s3_in.s1_prov_bank[3];
      s3_pred_c.meta[127:125]        = 3'd0;

      // Drive FTQ enqueue port & overriding channels (FTQ gives phantom_redir strict priority over pred/ovrd/s3_meta)
      if (CFG_OVER_PIPE) begin
        pred_o       = s1_pred_c;
        pred_o.valid = !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !s3_ovrd && !s2_ovrd;

        bpu_ovrd_o   = '0;
        if (!flush_i && !(br_redir_i.valid && br_redir_i.mispred)) begin
          if (s3_ovrd) begin
            bpu_ovrd_o.valid   = 1'b1;
            bpu_ovrd_o.is_s3   = 1'b1;
            bpu_ovrd_o.ftq_idx = s3_reg_q.ftq_idx;
            bpu_ovrd_o.pred    = s3_pred_c;
          end else if (s2_ovrd) begin
            bpu_ovrd_o.valid   = 1'b1;
            bpu_ovrd_o.is_s3   = 1'b0;
            bpu_ovrd_o.ftq_idx = s2_reg_q.ftq_idx;
            bpu_ovrd_o.pred    = s2_pred_c;
          end
        end

        s3_meta_o          = '0;
        s3_meta_o.valid    = !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && s3_valid_q;
        s3_meta_o.ftq_idx  = s3_reg_q.ftq_idx;
        s3_meta_o.low_conf = s3_low_conf;
        s3_meta_o.meta     = s3_pred_c.meta;
      end else begin
        pred_o     = s3_pred_c;
        bpu_ovrd_o = '0;
        s3_meta_o  = '0;
      end
    end
  end

  // ==========================================================================
  // 8A. Decoupled Fast Misprediction Recovery Decode (Independent of Commit train_i!)
  // ==========================================================================
  logic [VELA_PC_HW_W-1:0] r_br_pc;
  logic [2:0]            r_abs_off;
  logic [SNAP_W-1:0]     r_snap_id;
  logic [GHR_W-1:0]      r_snap_ghr;
  logic [PHR_W-1:0]      r_snap_phr;
  logic [VELA_RAS_W-1:0]   r_snap_ras_tos;
  logic                  r_m_s0_is_br;
  logic [2:0]            r_m_s0_off;
  logic                  r_had_prior_s0;
  logic [GHR_W-1:0]      r_eff_ghr;

  assign r_br_pc        = redir_start_pc_i + {{(VELA_PC_HW_W-VELA_FETCH_OFF_W){1'b0}}, br_redir_i.ftq_offset};
  assign r_abs_off      = CFG_UNALIGNED_FETCH ? br_redir_i.ftq_offset : r_br_pc[2:0];
  assign r_snap_id      = {redir_meta_i[122], redir_meta_i[4:0]};
  assign r_snap_ghr     = snap_ghr_q[r_snap_id];
  assign r_snap_phr     = snap_phr_q[r_snap_id];
  assign r_snap_ras_tos = snap_ras_tos_q[r_snap_id];
  assign r_m_s0_is_br   = redir_meta_i[12];
  assign r_m_s0_off     = redir_meta_i[16:14];
  assign r_had_prior_s0 = r_m_s0_is_br && (r_abs_off > r_m_s0_off);
  assign r_eff_ghr      = r_had_prior_s0 ? {r_snap_ghr[GHR_W-2:0], 1'b0} : r_snap_ghr;

  // ==========================================================================
  // 8. Combinational Training Decode (Exact 320-bit GHR/PHR/MP/RUNLTS Restore)
  // ==========================================================================
  logic                      t_en;
  logic [VELA_PC_HW_W-1:0]     t_br_pc;
  logic [VELA_FETCH_OFF_W-1:0] t_abs_off;
  logic [BLK_TAG_W-1:0]      t_blk_tag;
  logic [2:0]                t_cfi_type;
  logic                      t_taken;
  logic                      t_mispred;
  logic                      t_is_br;
  logic                      t_is_ind;

  logic [SNAP_W-1:0]         t_snap_id;
  logic [GHR_W-1:0]          t_snap_ghr;
  logic [PHR_W-1:0]          t_snap_phr;
  logic [VELA_RAS_W-1:0]       t_snap_ras_tos;

  logic                      t_m_s0_elig, t_m_s1_elig;
  logic                      t_m_s0_is_br;
  logic [2:0]                t_m_s0_off, t_m_s1_off;
  logic                      t_is_s0, t_is_s1;
  logic                      t_had_prior_s0_br;
  logic [GHR_W-1:0]          t_eff_ghr;

  logic [3:0]                t_prov_bank;
  logic                      t_prov_dir, t_alt_dir, t_prov_weak, t_tage_dir;
  logic [2:0]                t_tage_bkt;
  logic                      t_loop_ov;
  logic                      t_ctrl_pred, t_s3_dir;
  logic [2:0]                t_itt_prov;
  logic [1:0]                t_wrf_avail;
  logic [WRF_GATE_W-1:0]     t_wrf_gslot;
  logic signed [10:0]        t_sum;
  logic [10:0]               t_abs_sum;
  logic                      t_sgd_mispred;
  logic                      t_sgd_do_upd;

  logic [MP_NT-1:0][MP_IDX_W-1:0] t_mp_idx;
  logic [WRF_IDX_W-1:0]           t_wseq_idx, t_wabi_idx;

  // uFTB & Main FTB training lookup
  logic [UFTB_SA_SET_W-1:0]  t_uftb_set;
  logic [UFTB_SA_TAG_W-1:0]  t_uftb_tag;
  logic                      t_uftb_hit;
  logic [UFTB_IDX_W-1:0]     t_uftb_hit_idx;
  logic [UFTB_IDX_W-1:0]     t_uftb_wr_idx;
  logic [1:0]                t_uftb_sa_hit_way;
  logic [1:0]                t_uftb_sa_wr_way;
  logic [BTB_SET_W-1:0]      t_btb_set;
  logic [BTB_TAG_W-1:0]      t_btb_tag;
  logic                      t_btb_hit;
  logic [1:0]                t_btb_hit_way;
  logic [1:0]                t_btb_wr_way;
  logic                      t_btb_do_write;

  // TAGE training indices, tags & allocation
  logic [BIM_IDX_W-1:0]               t_bim_idx;
  logic [7:0][TAGE_IDX_W-1:0]         t_t_idx;
  logic [7:0][TAGE_TAG_W-1:0]         t_t_tag;
  logic                               t_tage_need_alloc;
  logic [3:0]                         t_tage_alloc_bank; // 0=none, 1..8=T0..T7
  logic                               t_tage_dec_u_all;

  // Loop & ITTAGE training decode
  logic [LOOP_IDX_W-1:0]              t_loop_idx;
  logic [LOOP_TAG_W-1:0]              t_loop_tag;
  logic                               t_loop_hit;
  logic                               t_loop_bwd;

  logic [5:0][ITT_IDX_W-1:0]          t_it_idx;
  logic [5:0][ITT_TAG_W-1:0]          t_it_tag;
  logic [2:0]                         t_it_alloc_bank; // 0=none, 1..6=IT0..IT5
  logic                               t_it_dec_u_all;

  assign t_en           = train_i.valid && train_i.slot_valid[0];
  assign t_br_pc        = train_i.start_pc + {{(VELA_PC_HW_W-VELA_FETCH_OFF_W){1'b0}}, train_i.slot_offset[0]};
  assign t_abs_off      = CFG_UNALIGNED_FETCH ? train_i.slot_offset[0] : t_br_pc[2:0];
  assign t_blk_tag      = calc_blk_tag(CFG_UNALIGNED_FETCH ? train_i.start_pc : t_br_pc);
  assign t_cfi_type     = train_i.valid ? train_i.slot_cfi_type[0] : br_redir_i.cfi_type;
  assign t_taken        = train_i.slot_actual_taken[0];
  assign t_mispred      = train_i.slot_mispred[0];
  assign t_is_br        = (t_cfi_type == CFI_BR);
  assign t_is_ind       = (t_cfi_type == CFI_IND) || (t_cfi_type == CFI_ICALL);

  assign t_snap_id      = {train_i.meta[122], train_i.meta[4:0]};
  assign t_snap_ghr     = snap_ghr_q[t_snap_id];
  assign t_snap_phr     = snap_phr_q[t_snap_id];
  assign t_snap_ras_tos = snap_ras_tos_q[t_snap_id];

  assign t_m_s0_elig    = train_i.meta[10];
  assign t_m_s1_elig    = train_i.meta[11];
  assign t_m_s0_is_br   = train_i.meta[12];
  assign t_m_s0_off     = train_i.meta[16:14];
  assign t_m_s1_off     = train_i.meta[19:17];

  assign t_is_s0        = t_m_s0_elig && (t_abs_off == t_m_s0_off);
  assign t_is_s1        = t_m_s1_elig && (t_abs_off == t_m_s1_off) && !t_is_s0;

  assign t_had_prior_s0_br = t_m_s0_is_br && (t_abs_off > t_m_s0_off);
  assign t_eff_ghr         = t_had_prior_s0_br ? {t_snap_ghr[GHR_W-2:0], 1'b0} : t_snap_ghr;

  always_comb begin
    if (t_is_s1) begin
      t_prov_bank = {train_i.meta[124], train_i.meta[46:44]};
      t_prov_dir  = train_i.meta[47];
      t_alt_dir   = train_i.meta[48];
      t_prov_weak = train_i.meta[49];
      t_tage_dir  = train_i.meta[50];
      t_tage_bkt  = train_i.meta[53:51];
      t_loop_ov   = train_i.meta[54];
      t_ctrl_pred = train_i.meta[55];
      t_s3_dir    = train_i.meta[56];
      t_itt_prov  = train_i.meta[59:57];
      t_wrf_avail = train_i.meta[61:60];
      t_wrf_gslot = train_i.meta[67:62];
      t_sum       = train_i.meta[89:79];
      t_mp_idx    = snap_s1_mp_idx_q[t_snap_id];
      t_wseq_idx  = snap_s1_wseq_q[t_snap_id];
      t_wabi_idx  = snap_s1_wabi_q[t_snap_id];
    end else if (t_is_s0) begin
      t_prov_bank = {train_i.meta[123], train_i.meta[22:20]};
      t_prov_dir  = train_i.meta[23];
      t_alt_dir   = train_i.meta[24];
      t_prov_weak = train_i.meta[25];
      t_tage_dir  = train_i.meta[26];
      t_tage_bkt  = train_i.meta[29:27];
      t_loop_ov   = train_i.meta[30];
      t_ctrl_pred = train_i.meta[31];
      t_s3_dir    = train_i.meta[32];
      t_itt_prov  = train_i.meta[35:33];
      t_wrf_avail = train_i.meta[37:36];
      t_wrf_gslot = train_i.meta[43:38];
      t_sum       = train_i.meta[78:68];
      t_mp_idx    = snap_s0_mp_idx_q[t_snap_id];
      t_wseq_idx  = snap_s0_wseq_q[t_snap_id];
      t_wabi_idx  = snap_s0_wabi_q[t_snap_id];
    end else begin
      t_prov_bank = 4'd0;
      t_prov_dir  = 1'b0;
      t_alt_dir   = 1'b0;
      t_prov_weak = 1'b0;
      t_tage_dir  = 1'b0;
      t_tage_bkt  = 3'd0;
      t_loop_ov   = 1'b0;
      t_ctrl_pred = 1'b0;
      t_s3_dir    = 1'b0;
      t_itt_prov  = 3'd0;
      t_wrf_avail = 2'b00;
      t_wrf_gslot = t_br_pc[WRF_GATE_W-1:0];
      t_sum       = 11'sd0;
      t_mp_idx    = '0;
      t_wseq_idx  = {WRF_IDX_W{1'b0}};
      t_wabi_idx  = {WRF_IDX_W{1'b0}};
    end

    t_abs_sum     = t_sum[10] ? (~t_sum + 11'd1) : t_sum;
    t_sgd_mispred = (t_s3_dir != t_taken);
    t_sgd_do_upd  = t_en && t_is_br && (t_is_s0 || t_is_s1) &&
                    (t_sgd_mispred || (t_abs_sum <= {3'd0, theta_q}));
  end

  // uFTB & Main FTB training lookups
  assign t_uftb_set = calc_uftb_set(CFG_UNALIGNED_FETCH ? train_i.start_pc : t_br_pc);
  assign t_uftb_tag = calc_uftb_tag(CFG_UNALIGNED_FETCH ? train_i.start_pc : t_br_pc);
  assign t_btb_set  = calc_btb_set(CFG_UNALIGNED_FETCH ? train_i.start_pc : t_br_pc);
  assign t_btb_tag  = calc_btb_tag(CFG_UNALIGNED_FETCH ? train_i.start_pc : t_br_pc);

  always_comb begin
    t_uftb_hit        = 1'b0;
    t_uftb_hit_idx    = {UFTB_IDX_W{1'b0}};
    t_uftb_sa_hit_way = 2'd0;
    if (CFG_UFTB_SA) begin
      for (int w = 0; w < UFTB_SA_WAYS; w++) begin
        if (uftb_sa_valid_q[t_uftb_set][w] && (uftb_sa_data_q[t_uftb_set][w].tag == t_uftb_tag)) begin
          t_uftb_hit        = 1'b1;
          t_uftb_sa_hit_way = w[1:0];
          t_uftb_hit_idx    = w[UFTB_IDX_W-1:0];
        end
      end
      t_uftb_sa_wr_way = t_uftb_hit ? t_uftb_sa_hit_way
                                    : plru4_victim(uftb_sa_valid_q[t_uftb_set], uftb_sa_plru_q[t_uftb_set]);
      t_uftb_wr_idx    = {UFTB_IDX_W{1'b0}};
    end else begin
      for (int i = 0; i < UFTB_ENTRIES; i++) begin
        if (uftb_valid_q[i] && (uftb_data_q[i].blk_tag == t_blk_tag)) begin
          t_uftb_hit     = 1'b1;
          t_uftb_hit_idx = i[UFTB_IDX_W-1:0];
        end
      end
      t_uftb_wr_idx    = t_uftb_hit ? t_uftb_hit_idx : plru_uftb_victim(uftb_valid_q, uftb_plru_q);
      t_uftb_sa_wr_way = 2'd0;
    end

    t_btb_hit     = 1'b0;
    t_btb_hit_way = 2'd0;
    for (int w = 0; w < BTB_WAYS; w++) begin
      if (btb_valid_q[t_btb_set][w] && (btb_data_q[t_btb_set][w].tag == t_btb_tag)) begin
        t_btb_hit     = 1'b1;
        t_btb_hit_way = w[1:0];
      end
    end
    t_btb_wr_way   = t_btb_hit ? t_btb_hit_way : plru4_victim(btb_valid_q[t_btb_set], btb_plru_q[t_btb_set]);
    t_btb_do_write = t_en && (t_is_br ? t_taken : (t_taken || t_mispred));
  end

  // TAGE Training Indices, Tags & Allocation Selection
  assign t_bim_idx = t_br_pc[BIM_IDX_W-1:0];
  logic t_heavy_mis;
  assign t_heavy_mis = CFG_VAL_AWARE && train_heavy_mispred_i && t_mispred;

  always_comb begin
    logic [7:0]         t_free;
    logic [3:0]         max_bank;
    logic [3:0]         start_t;
    logic [3:0]         beg_t;
    logic               skip1;
    logic               found_a;

    t_t_idx[0] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L0, 0);
    t_t_idx[1] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L1, 1);
    t_t_idx[2] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L2, 2);
    t_t_idx[3] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L3, 3);
    t_t_idx[4] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L4, 4);
    t_t_idx[5] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L5, 5);
    t_t_idx[6] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L6, 6);
    t_t_idx[7] = calc_tage_idx(t_br_pc[17:0], t_eff_ghr, t_snap_phr, TAGE_L7, 7);

    t_t_tag[0] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L0);
    t_t_tag[1] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L1);
    t_t_tag[2] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L2);
    t_t_tag[3] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L3);
    t_t_tag[4] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L4);
    t_t_tag[5] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L5);
    t_t_tag[6] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L6);
    t_t_tag[7] = calc_tage_tag(t_br_pc[17:0], t_eff_ghr, TAGE_L7);

    max_bank = CFG_LONG_TAGE ? (CFG_TAGE_BIG ? 4'd8 : 4'd6) : 4'd3;
    t_tage_need_alloc = t_en && t_is_br && (t_tage_dir != t_taken) &&
                        (t_prov_bank < max_bank) && !(t_loop_ov && (t_prov_dir == t_taken));

    t_free[0] = (t_prov_bank < 4'd1) && (!tage_valid_q[0][t_t_idx[0]] || (tage_t0_q[t_t_idx[0]].u == 2'd0));
    t_free[1] = (t_prov_bank < 4'd2) && (!tage_valid_q[1][t_t_idx[1]] || (tage_t1_q[t_t_idx[1]].u == 2'd0));
    t_free[2] = (t_prov_bank < 4'd3) && (!tage_valid_q[2][t_t_idx[2]] || (tage_t2_q[t_t_idx[2]].u == 2'd0));
    t_free[3] = CFG_LONG_TAGE && (t_prov_bank < 4'd4) && (!tage_valid_q[3][t_t_idx[3]] || (tage_t3_q[t_t_idx[3]].u == 2'd0));
    t_free[4] = CFG_LONG_TAGE && (t_prov_bank < 4'd5) && (!tage_valid_q[4][t_t_idx[4]] || (tage_t4_q[t_t_idx[4]].u == 2'd0));
    t_free[5] = CFG_LONG_TAGE && (t_prov_bank < 4'd6) && (!tage_valid_q[5][t_t_idx[5]] || (tage_t5_q[t_t_idx[5]].u == 2'd0));
    t_free[6] = CFG_TAGE_BIG && CFG_LONG_TAGE && (t_prov_bank < 4'd7) && (!tage_valid_q[6][t_t_idx[6]] || (tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u == 2'd0));
    t_free[7] = CFG_TAGE_BIG && CFG_LONG_TAGE && (t_prov_bank < 4'd8) && (!tage_valid_q[7][t_t_idx[7]] || (tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u == 2'd0));

    t_tage_alloc_bank = 4'd0;
    t_tage_dec_u_all  = 1'b0;
    start_t           = t_prov_bank; // 0..7 -> 0-based table index
    // Value-aware BPU: disable probabilistic skip backoff for high-cost mispredictions
    skip1             = !t_heavy_mis && (alloc_lfsr_q[1:0] == 2'b00) && ((start_t + 4'd1) < max_bank);
    beg_t             = start_t + (skip1 ? 4'd1 : 4'd0);
    found_a           = 1'b0;

    if (t_tage_need_alloc) begin
      // Pass 1: starting from beg_t (with probabilistic skip)
      for (int k = 0; k < TAGE_NT; k++) begin
        if (!found_a && (k[3:0] >= beg_t) && (k[3:0] < max_bank) && t_free[k]) begin
          t_tage_alloc_bank = k[3:0] + 4'd1;
          found_a           = 1'b1;
        end
      end
      // Pass 2: fallback to start_t if skipped slot was the only free one
      for (int k = 0; k < TAGE_NT; k++) begin
        if (!found_a && (k[3:0] >= start_t) && (k[3:0] < max_bank) && t_free[k]) begin
          t_tage_alloc_bank = k[3:0] + 4'd1;
          found_a           = 1'b1;
        end
      end
      if (!found_a) begin
        t_tage_dec_u_all = 1'b1;
      end
    end
  end

  // Loop & ITTAGE Training Decode
  assign t_loop_idx = t_br_pc[LOOP_IDX_W+1:2];
  assign t_loop_tag = {t_br_pc[14:7], t_br_pc[1:0]};
  assign t_loop_hit = loop_valid_q[t_loop_idx] && (loop_tag_q[t_loop_idx] == t_loop_tag);
  assign t_loop_bwd = (train_i.actual_target <= t_br_pc);

  always_comb begin
    logic [5:0] it_free;
    logic       it_found;
    logic       it_need_alloc;
    logic [2:0] it_max_bank;

    t_it_idx[0] = calc_itt_idx(t_br_pc[15:0], t_eff_ghr, t_snap_phr, 0);
    t_it_idx[1] = calc_itt_idx(t_br_pc[15:0], t_eff_ghr, t_snap_phr, 4);
    t_it_idx[2] = calc_itt_idx(t_br_pc[15:0], t_eff_ghr, t_snap_phr, 12);
    t_it_idx[3] = calc_itt_idx(t_br_pc[15:0], t_eff_ghr, t_snap_phr, 28);
    t_it_idx[4] = calc_itt_idx(t_br_pc[15:0], t_eff_ghr, t_snap_phr, 64);
    t_it_idx[5] = calc_itt_idx(t_br_pc[15:0], t_eff_ghr, t_snap_phr, 128);

    t_it_tag[0] = calc_itt_tag(t_br_pc[17:0], t_eff_ghr, t_snap_phr, 0);
    t_it_tag[1] = calc_itt_tag(t_br_pc[17:0], t_eff_ghr, t_snap_phr, 4);
    t_it_tag[2] = calc_itt_tag(t_br_pc[17:0], t_eff_ghr, t_snap_phr, 12);
    t_it_tag[3] = calc_itt_tag(t_br_pc[17:0], t_eff_ghr, t_snap_phr, 28);
    t_it_tag[4] = calc_itt_tag(t_br_pc[17:0], t_eff_ghr, t_snap_phr, 64);
    t_it_tag[5] = calc_itt_tag(t_br_pc[17:0], t_eff_ghr, t_snap_phr, 128);

    it_free[0] = (t_itt_prov < 3'd1) && (!itt_valid_q[0][t_it_idx[0]] || (itt_t0_q[t_it_idx[0]].u == 2'd0));
    it_free[1] = (t_itt_prov < 3'd2) && (!itt_valid_q[1][t_it_idx[1]] || (itt_t1_q[t_it_idx[1]].u == 2'd0));
    it_free[2] = (t_itt_prov < 3'd3) && (!itt_valid_q[2][t_it_idx[2]] || (itt_t2_q[t_it_idx[2]].u == 2'd0));
    it_free[3] = (t_itt_prov < 3'd4) && (!itt_valid_q[3][t_it_idx[3]] || (itt_t3_q[t_it_idx[3]].u == 2'd0));
    it_free[4] = CFG_ITTAGE_BIG && (t_itt_prov < 3'd5) && (!itt_valid_q[4][t_it_idx[4]] || (itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u == 2'd0));
    it_free[5] = CFG_ITTAGE_BIG && (t_itt_prov < 3'd6) && (!itt_valid_q[5][t_it_idx[5]] || (itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u == 2'd0));

    it_max_bank     = CFG_ITTAGE_BIG ? 3'd6 : 3'd4;
    it_need_alloc   = CFG_ITTAGE && t_en && t_is_ind && ((t_itt_prov == 3'd0) || (t_mispred && (t_itt_prov < it_max_bank)));
    t_it_alloc_bank = 3'd0;
    t_it_dec_u_all  = 1'b0;
    it_found        = 1'b0;

    if (it_need_alloc) begin
      for (int k = 0; k < ITT_NT; k++) begin
        if (!it_found && it_free[k]) begin
          t_it_alloc_bank = k[2:0] + 3'd1;
          it_found        = 1'b1;
        end
      end
      if (!it_found) begin
        t_it_dec_u_all = 1'b1;
      end
    end
  end

  // ==========================================================================
  // 9. Sequential Control State, Valid Vectors, Counters & Pipeline (Async Reset)
  // ==========================================================================
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pc_q              <= SOC_RESET_PC[VELA_VADDR_W-1:1];
      ghr_q             <= {GHR_W{1'b0}};
      phr_q             <= {PHR_W{1'b0}};
      ras_tos_q         <= {VELA_RAS_W{1'b0}};
      ras_valid_q       <= {VELA_RAS_DEPTH{1'b0}};
      snap_ptr_q        <= {SNAP_W{1'b0}};
      s2_valid_q        <= 1'b0;
      s3_valid_q        <= 1'b0;
      s2_reg_q          <= '0;
      s3_reg_q          <= '0;
      cnt_s1_hit_q      <= 32'd0;
      cnt_s2_ovrd_q     <= 32'd0;
      cnt_s3_ovrd_q     <= 32'd0;
      cnt_runlts_flip_q <= 32'd0;

      uftb_valid_q      <= {UFTB_ENTRIES{1'b0}};
      uftb_plru_q       <= {(UFTB_ENTRIES-1){1'b0}};
      uftb_sa_valid_q   <= '0;
      uftb_sa_plru_q    <= '0;
      btb_valid_q       <= '0;
      btb_plru_q        <= '0;
      for (int i = 0; i < (BIM_ENTRIES / 256); i++) begin
        bim_q[i*256 +: 256] <= {256{2'b01}};
      end
      for (int t = 0; t < 8; t++) begin
        tage_valid_q[t] <= {TAGE_ENTRIES{1'b0}};
      end
      use_alt_on_na_q   <= 4'd8;
      for (int i = 0; i < 16; i++) begin
        use_alt_tbl_q[i] <= 4'd8;
      end
      alloc_lfsr_q      <= 8'hA5;
      tage_br_cnt_q     <= 8'd0;
      tage_scrub_row_q  <= {TAGE_IDX_W{1'b0}};
      loop_valid_q      <= {LOOP_ENTRIES{1'b0}};

      // Online TAGE meta-weights initialized to {4, 10, 6, 14, 22, 28}
      w_tage_q[0]       <= 6'sd4;
      w_tage_q[1]       <= 6'sd10;
      w_tage_q[2]       <= 6'sd6;
      w_tage_q[3]       <= 6'sd14;
      w_tage_q[4]       <= 6'sd22;
      w_tage_q[5]       <= 6'sd28;
      theta_q           <= 8'd45;
      tc_q              <= 7'sd0;
      imli_cnt_q        <= 8'd0;
      last_blurry_q     <= 8'd0;

      wrf_valid_q       <= {VELA_ARCH_REGS{1'b0}};
      wrf_seq_cnt_q     <= 3'd0;
      wrf_seq_is_ld_q   <= 4'd0;
      wrf_seq_rd_q      <= '0;
      wrf_seq_dig_q     <= '0;
      wrf_last_abi_q    <= 3'd0;
      for (int g = 0; g < WRF_GATES; g++) begin
        wrf_seq_gate_q[g] <= 4'sd0;
        wrf_abi_gate_q[g] <= 4'sd0;
      end
      itt_valid_q       <= '0;
      mp_valid_q        <= '0;
      wrf_seq_valid_q   <= {WRF_ENTRIES{1'b0}};
      wrf_abi_valid_q   <= {WRF_ENTRIES{1'b0}};
      lht_valid_q       <= {LHT_ENTRIES{1'b0}};

      for (int i = 0; i < PATH_LEN; i++)   path_ring_q[i]   <= 8'd0;
      for (int i = 0; i < BLURRY_LEN; i++) blurry_ring_q[i] <= 8'd0;
      for (int i = 0; i < MOD_BUCKETS; i++) mod_hist_q[i]   <= 16'd0;
      for (int i = 0; i < REC_DEPTH; i++)   recency_q[i]    <= 10'd0;
    end else begin
      alloc_lfsr_q <= {alloc_lfsr_q[6:0],
                       alloc_lfsr_q[7] ^ alloc_lfsr_q[5] ^ alloc_lfsr_q[4] ^ alloc_lfsr_q[3]};

      // ----------------------------------------------------------------------
      // A. Whole-RF RUNLTS Live Register Digest Update (Every Cycle from wb_dig_i)
      // ----------------------------------------------------------------------
      if (CFG_RUNLTS) begin
        logic [2:0]                 n_cnt;
        logic [3:0]                 n_is_ld;
        logic [3:0][VELA_AREG_W-1:0]  n_rd;
        logic [3:0][VELA_WB_DIG_W-1:0] n_dig;
        logic [2:0]                 n_abi;
        logic [2:0]                 ac;

        n_cnt   = wrf_seq_cnt_q;
        n_is_ld = wrf_seq_is_ld_q;
        n_rd    = wrf_seq_rd_q;
        n_dig   = wrf_seq_dig_q;
        n_abi   = wrf_last_abi_q;

        for (int p = 0; p < VELA_WB_DIG_PORTS; p++) begin
          if (wb_dig_i[p].valid && (wb_dig_i[p].arch_rd != {VELA_AREG_W{1'b0}})) begin
            wrf_valid_q[wb_dig_i[p].arch_rd] <= 1'b1;
            n_is_ld = {n_is_ld[2:0], wb_dig_i[p].is_load};
            n_rd[3] = n_rd[2]; n_rd[2] = n_rd[1]; n_rd[1] = n_rd[0]; n_rd[0] = wb_dig_i[p].arch_rd;
            n_dig[3] = n_dig[2]; n_dig[2] = n_dig[1]; n_dig[1] = n_dig[0]; n_dig[0] = wb_dig_i[p].digest;
            if (n_cnt < 3'd4) n_cnt = n_cnt + 3'd1;
            ac = abi_reg_code(wb_dig_i[p].arch_rd);
            if (ac != 3'd0) n_abi = ac;
          end
        end

        wrf_seq_cnt_q   <= n_cnt;
        wrf_seq_is_ld_q <= n_is_ld;
        wrf_seq_rd_q    <= n_rd;
        wrf_seq_dig_q   <= n_dig;
        wrf_last_abi_q  <= n_abi;
      end

      // ----------------------------------------------------------------------
      // B. 3-Stage Overriding Pipeline Control & Redirects (Priority: Flush > Mispred > S3 > S2 > S1)
      // ----------------------------------------------------------------------
      if (flush_i) begin
        pc_q       <= flush_pc_i[VELA_VADDR_W-1:1];
        s2_valid_q <= 1'b0;
        s3_valid_q <= 1'b0;
        snap_ptr_q <= {SNAP_W{1'b0}};
      end else if (br_redir_i.valid && br_redir_i.mispred) begin
        logic [VELA_RAS_W-1:0] base_tos;
        logic [VELA_RAS_W-1:0] nxt_tos;
        logic                pbit_r;

        pc_q       <= br_redir_i.target_pc[VELA_VADDR_W-1:1];
        s2_valid_q <= 1'b0;
        s3_valid_q <= 1'b0;
        snap_ptr_q <= r_snap_id + {{(SNAP_W-1){1'b0}}, 1'b1};

        ghr_q <= (br_redir_i.cfi_type == CFI_BR)
                 ? {r_eff_ghr[GHR_W-2:0], br_redir_i.actual_taken}
                 : r_eff_ghr;
        pbit_r = r_br_pc[0] ^ br_redir_i.target_pc[2];
        phr_q <= br_redir_i.actual_taken ? {r_snap_phr[PHR_W-2:0], pbit_r} : r_snap_phr;

        base_tos = r_snap_ras_tos;
        if ((br_redir_i.cfi_type == CFI_CALL) || (br_redir_i.cfi_type == CFI_ICALL)) begin
          nxt_tos               = base_tos + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
          ras_tos_q            <= nxt_tos;
          ras_valid_q[nxt_tos] <= 1'b1;
        end else if (br_redir_i.cfi_type == CFI_RET) begin
          ras_tos_q <= base_tos - {{(VELA_RAS_W-1){1'b0}}, 1'b1};
        end else begin
          ras_tos_q <= base_tos;
        end
      end else if (ifu_phantom_redir_i.valid) begin
        // M18 IFU Phantom-Branch Guard: flush S2/S3, redirect PC to fall-through, restore entry GHR/PHR/RAS
        logic [SNAP_W-1:0] ph_idx;
        ph_idx     = ifu_phantom_redir_i.ftq_idx;
        pc_q       <= ifu_phantom_redir_i.fall_pc;
        s2_valid_q <= 1'b0;
        s3_valid_q <= 1'b0;
        snap_ptr_q <= ph_idx + {{(SNAP_W-1){1'b0}}, 1'b1};
        if (s3_valid_q && (s3_reg_q.ftq_idx == ph_idx)) begin
          ghr_q     <= s3_reg_q.entry_ghr;
          phr_q     <= s3_reg_q.entry_phr;
          ras_tos_q <= s3_reg_q.entry_ras_tos;
        end else if (s2_valid_q && (s2_reg_q.ftq_idx == ph_idx)) begin
          ghr_q     <= s2_reg_q.entry_ghr;
          phr_q     <= s2_reg_q.entry_phr;
          ras_tos_q <= s2_reg_q.entry_ras_tos;
        end else begin
          ghr_q     <= snap_ghr_q[ph_idx];
          phr_q     <= snap_phr_q[ph_idx];
          ras_tos_q <= snap_ras_tos_q[ph_idx];
        end
      end else if (!CFG_OVER_PIPE) begin
        // Ideal 1-cycle mode (advances only on ftq_ready_i)
        if (ftq_ready_i) begin
          snap_ptr_q <= snap_ptr_q + {{(SNAP_W-1){1'b0}}, 1'b1};
          if (s3_runlts_flip) begin
            cnt_runlts_flip_q <= cnt_runlts_flip_q + 32'd1;
          end
          pc_q      <= s3_next_pc;
          ghr_q     <= s3_ghr_next;
          phr_q     <= s3_phr_next;
          ras_tos_q <= s3_ras_tos_next;
          if (s3_ras_do_push) ras_valid_q[s3_ras_tos_next] <= 1'b1;
          if (s1_uftb_hit) begin
            cnt_s1_hit_q <= cnt_s1_hit_q + 32'd1;
            if (CFG_UFTB_SA) uftb_sa_plru_q[s1_uftb_set] <= plru4_update(uftb_sa_plru_q[s1_uftb_set], s1_uftb_hit_idx[1:0]);
            else             uftb_plru_q                 <= plru_uftb_update(uftb_plru_q, s1_uftb_hit_idx);
          end
          if (s2_btb_hit) begin
            btb_plru_q[s2_btb_set] <= plru4_update(btb_plru_q[s2_btb_set], s2_btb_hit_way);
          end
        end
      end else begin
        // True Zero-Startup-Bubble 3-Stage Overriding Mode (S2 & S3 drain unconditionally!)
        if (s3_valid_q && s3_runlts_flip) begin
          cnt_runlts_flip_q <= cnt_runlts_flip_q + 32'd1;
        end

        if (s3_ovrd) begin
          // S3 Override (+2c): S3 patches FTQ[s3_ftq_idx] & rewinds tail; squash S2 & S1!
          cnt_s3_ovrd_q <= cnt_s3_ovrd_q + 32'd1;
          s3_valid_q    <= 1'b0;
          s2_valid_q    <= 1'b0;
          pc_q          <= s3_next_pc;
          ghr_q         <= s3_ghr_next;
          phr_q         <= s3_phr_next;
          ras_tos_q     <= s3_ras_tos_next;
          if (s3_ras_do_push) ras_valid_q[s3_ras_tos_next] <= 1'b1;
        end else if (s2_ovrd) begin
          // S2 Override (+1c): S2 patches FTQ[s2_ftq_idx], advances to S3; squash S1!
          cnt_s2_ovrd_q <= cnt_s2_ovrd_q + 32'd1;
          s3_valid_q    <= 1'b1;
          s3_reg_q      <= s2_out_pkt;
          s2_valid_q    <= 1'b0;
          pc_q          <= s2_next_pc;
          ghr_q         <= s2_ghr_next;
          phr_q         <= s2_phr_next;
          ras_tos_q     <= s2_ras_tos_next;
          if (s2_ras_do_push) ras_valid_q[s2_ras_tos_next] <= 1'b1;
          if (s2_btb_hit) begin
            btb_plru_q[s2_btb_set] <= plru4_update(btb_plru_q[s2_btb_set], s2_btb_hit_way);
          end
        end else begin
          // S2 -> S3 drains unconditionally so the 2-cycle FTQ/IFU override invariant NEVER breaks!
          s3_valid_q <= s2_valid_q;
          s3_reg_q   <= s2_out_pkt;
          if (s2_valid_q && s2_btb_hit) begin
            btb_plru_q[s2_btb_set] <= plru4_update(btb_plru_q[s2_btb_set], s2_btb_hit_way);
          end

          // S1 -> S2 launches whenever FTQ has room
          if (ftq_ready_i) begin
            logic [GHR_W-1:0] eff_s1_ghr_base;
            eff_s1_ghr_base            = (CFG_SILENT_GHR && s2_ghr_only_fix) ? s2_ghr_next : ghr_q;
            s2_valid_q                 <= 1'b1;
            s2_reg_q.ftq_idx           <= ftq_alloc_idx_i;
            s2_reg_q.start_pc          <= pc_q;
            s2_reg_q.entry_ghr         <= eff_s1_ghr_base;
            s2_reg_q.entry_phr         <= phr_q;
            s2_reg_q.entry_ras_tos     <= ras_tos_q;
            s2_reg_q.entry_ras_top_val <= s1_ras_top_val;
            s2_reg_q.s1_hit            <= s1_uftb_hit;
            s2_reg_q.s1_uftb_idx       <= s1_uftb_hit_idx;
            s2_reg_q.s1_next_pc        <= s1_next_pc;
            s2_reg_q.s1_taken_any      <= s1_taken_any;
            s2_reg_q.s1_taken_slot     <= s1_taken_slot;
            s2_reg_q.s1_ghr_sh_cnt     <= s1_ghr_sh_cnt;
            s2_reg_q.s1_ghr_sh_bits    <= s1_ghr_sh_bits;
            s2_reg_q.s1_phr_bit        <= s1_phr_bit;
            s2_reg_q.s1_ras_tos_next   <= s1_ras_tos_next;

            pc_q      <= s1_next_pc;
            ghr_q     <= ghr_apply(eff_s1_ghr_base, s1_ghr_sh_cnt, s1_ghr_sh_bits);
            phr_q     <= s1_phr_next;
            ras_tos_q <= s1_ras_tos_next;
            if (s1_ras_do_push) ras_valid_q[s1_ras_tos_next] <= 1'b1;
            if (s1_uftb_hit) begin
              cnt_s1_hit_q <= cnt_s1_hit_q + 32'd1;
              if (CFG_UFTB_SA) uftb_sa_plru_q[s1_uftb_set] <= plru4_update(uftb_sa_plru_q[s1_uftb_set], s1_uftb_hit_idx[1:0]);
              else             uftb_plru_q                 <= plru_uftb_update(uftb_plru_q, s1_uftb_hit_idx);
            end
          end else begin
            s2_valid_q <= 1'b0;
            if (CFG_SILENT_GHR && s2_ghr_only_fix) begin
              ghr_q <= s2_ghr_next;
            end
          end
        end
      end

      // ----------------------------------------------------------------------
      // C. uFTB & Main FTB Valid / PLRU Training
      // ----------------------------------------------------------------------
      if (t_btb_do_write) begin
        if (CFG_UFTB_SA) begin
          uftb_sa_valid_q[t_uftb_set][t_uftb_sa_wr_way] <= 1'b1;
          uftb_sa_plru_q[t_uftb_set]                    <= plru4_update(uftb_sa_plru_q[t_uftb_set], t_uftb_sa_wr_way);
        end else begin
          uftb_valid_q[t_uftb_wr_idx] <= 1'b1;
          uftb_plru_q                 <= plru_uftb_update(uftb_plru_q, t_uftb_wr_idx);
        end
        btb_valid_q[t_btb_set][t_btb_wr_way] <= 1'b1;
        btb_plru_q[t_btb_set]                <= plru4_update(btb_plru_q[t_btb_set], t_btb_wr_way);
      end else begin
        if (t_en && t_btb_hit) btb_plru_q[t_btb_set] <= plru4_update(btb_plru_q[t_btb_set], t_btb_hit_way);
        if (CFG_UFTB_FIX) begin
          if (CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
              !s3_ovrd && s2_valid_q && s2_btb_hit && !s2_reg_q.s1_hit &&
              (!CFG_SILENT_GHR || s2_taken_any)) begin
            if (CFG_UFTB_SA) begin
              logic [UFTB_SA_SET_W-1:0] ref_set;
              logic [1:0]               ref_way;
              ref_set = calc_uftb_set(s2_in_pc);
              ref_way = plru4_victim(uftb_sa_valid_q[ref_set], uftb_sa_plru_q[ref_set]);
              uftb_sa_valid_q[ref_set][ref_way] <= 1'b1;
              uftb_sa_plru_q[ref_set]           <= plru4_update(uftb_sa_plru_q[ref_set], ref_way);
            end else begin
              logic [UFTB_IDX_W-1:0] ref_idx;
              ref_idx = plru_uftb_victim(uftb_valid_q, uftb_plru_q);
              uftb_valid_q[ref_idx] <= 1'b1;
              uftb_plru_q           <= plru_uftb_update(uftb_plru_q, ref_idx);
            end
          end else if (t_en && t_uftb_hit) begin
            if (CFG_UFTB_SA) uftb_sa_plru_q[t_uftb_set] <= plru4_update(uftb_sa_plru_q[t_uftb_set], t_uftb_sa_hit_way);
            else             uftb_plru_q                <= plru_uftb_update(uftb_plru_q, t_uftb_hit_idx);
          end
        end else if (t_en) begin
          if (t_uftb_hit) begin
            if (CFG_UFTB_SA) uftb_sa_plru_q[t_uftb_set] <= plru4_update(uftb_sa_plru_q[t_uftb_set], t_uftb_sa_hit_way);
            else             uftb_plru_q                <= plru_uftb_update(uftb_plru_q, t_uftb_hit_idx);
          end
        end else if (CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                     !s3_ovrd && s2_valid_q && s2_btb_hit && !s2_reg_q.s1_hit) begin
          // Fast uFTB refill on S2 Main FTB hit after uFTB miss/eviction
          if (CFG_UFTB_SA) begin
            logic [UFTB_SA_SET_W-1:0] ref_set;
            logic [1:0]               ref_way;
            ref_set = calc_uftb_set(s2_in_pc);
            ref_way = plru4_victim(uftb_sa_valid_q[ref_set], uftb_sa_plru_q[ref_set]);
            uftb_sa_valid_q[ref_set][ref_way] <= 1'b1;
            uftb_sa_plru_q[ref_set]           <= plru4_update(uftb_sa_plru_q[ref_set], ref_way);
          end else begin
            logic [UFTB_IDX_W-1:0] ref_idx;
            ref_idx = plru_uftb_victim(uftb_valid_q, uftb_plru_q);
            uftb_valid_q[ref_idx] <= 1'b1;
            uftb_plru_q           <= plru_uftb_update(uftb_plru_q, ref_idx);
          end
        end
      end

      // M18 Phantom-Branch Guard: immediately invalidate phantom entry in uFTB & Main FTB
      if (!flush_i && !(br_redir_i.valid && br_redir_i.mispred) && ifu_phantom_redir_i.valid) begin
        logic [BTB_SET_W-1:0] ph_b_set;
        logic [BTB_TAG_W-1:0] ph_b_tag;
        ph_b_set = calc_btb_set(ifu_phantom_redir_i.start_pc);
        ph_b_tag = calc_btb_tag(ifu_phantom_redir_i.start_pc);
        for (int w = 0; w < BTB_WAYS; w++) begin
          if (btb_valid_q[ph_b_set][w] && (btb_data_q[ph_b_set][w].tag == ph_b_tag)) begin
            btb_valid_q[ph_b_set][w] <= 1'b0;
          end
        end
        if (CFG_UFTB_SA) begin
          logic [UFTB_SA_SET_W-1:0] ph_u_set;
          logic [UFTB_SA_TAG_W-1:0] ph_u_tag;
          ph_u_set = calc_uftb_set(ifu_phantom_redir_i.start_pc);
          ph_u_tag = calc_uftb_tag(ifu_phantom_redir_i.start_pc);
          for (int w = 0; w < UFTB_SA_WAYS; w++) begin
            if (uftb_sa_valid_q[ph_u_set][w] && (uftb_sa_data_q[ph_u_set][w].tag == ph_u_tag)) begin
              uftb_sa_valid_q[ph_u_set][w] <= 1'b0;
            end
          end
        end else begin
          logic [BLK_TAG_W-1:0] ph_blk_tag;
          ph_blk_tag = calc_blk_tag(ifu_phantom_redir_i.start_pc);
          for (int i = 0; i < UFTB_ENTRIES; i++) begin
            if (uftb_valid_q[i] && (uftb_data_q[i].blk_tag == ph_blk_tag)) begin
              uftb_valid_q[i] <= 1'b0;
            end
          end
        end
      end

      // ----------------------------------------------------------------------
      // D. Bimodal, 6/8-Table TAGE Valid Bits, USE_ALT_ON_NA & Periodic Scrub
      // ----------------------------------------------------------------------
      if (t_en && t_is_br) begin
        if (t_prov_bank == 4'd0) begin
          bim_q[t_bim_idx] <= sat2_upd(bim_q[t_bim_idx], t_taken);
        end
        if ((t_prov_bank != 4'd0) && t_prov_weak && (t_prov_dir != t_alt_dir)) begin
          use_alt_on_na_q                <= sat4_upd(use_alt_on_na_q, (t_alt_dir == t_taken));
          use_alt_tbl_q[t_br_pc[3:0]]    <= sat4_upd(use_alt_tbl_q[t_br_pc[3:0]], (t_alt_dir == t_taken));
        end
        case (t_tage_alloc_bank)
          4'd1: tage_valid_q[0][t_t_idx[0]] <= 1'b1;
          4'd2: tage_valid_q[1][t_t_idx[1]] <= 1'b1;
          4'd3: tage_valid_q[2][t_t_idx[2]] <= 1'b1;
          4'd4: tage_valid_q[3][t_t_idx[3]] <= 1'b1;
          4'd5: tage_valid_q[4][t_t_idx[4]] <= 1'b1;
          4'd6: tage_valid_q[5][t_t_idx[5]] <= 1'b1;
          4'd7: if (CFG_TAGE_BIG) tage_valid_q[6][t_t_idx[6]] <= 1'b1;
          4'd8: if (CFG_TAGE_BIG) tage_valid_q[7][t_t_idx[7]] <= 1'b1;
          default: ;
        endcase
        tage_br_cnt_q <= tage_br_cnt_q + 8'd1;
        if (tage_br_cnt_q == 8'hFF) begin
          tage_scrub_row_q <= tage_scrub_row_q + {{(TAGE_IDX_W-1){1'b0}}, 1'b1};
        end
      end

      // ----------------------------------------------------------------------
      // E. Loop & ITTAGE Valid Bits Training
      // ----------------------------------------------------------------------
      if (t_en && t_is_br && !t_loop_hit && t_taken && t_loop_bwd) begin
        loop_valid_q[t_loop_idx] <= 1'b1;
      end

      if (CFG_ITTAGE && t_en && t_is_ind) begin
        case (t_it_alloc_bank)
          3'd1: itt_valid_q[0][t_it_idx[0]] <= 1'b1;
          3'd2: itt_valid_q[1][t_it_idx[1]] <= 1'b1;
          3'd3: itt_valid_q[2][t_it_idx[2]] <= 1'b1;
          3'd4: itt_valid_q[3][t_it_idx[3]] <= 1'b1;
          3'd5: if (CFG_ITTAGE_BIG) itt_valid_q[4][t_it_idx[4]] <= 1'b1;
          3'd6: if (CFG_ITTAGE_BIG) itt_valid_q[5][t_it_idx[5]] <= 1'b1;
          default: ;
        endcase
      end

      // ----------------------------------------------------------------------
      // F. Online Meta-Weighted SGD, Valid Flags, RUNLTS Gates & Small Histories
      // ----------------------------------------------------------------------
      if (t_en && t_is_br) begin
        // Local history valid, modulo history & IMLI counter update
        lht_valid_q[t_br_pc[7:0]] <= 1'b1;
        mod_hist_q[t_br_pc[4:0] ^ t_br_pc[8:4]] <= {mod_hist_q[t_br_pc[4:0] ^ t_br_pc[8:4]][14:0], t_taken};
        if (train_i.actual_target <= t_br_pc) begin
          if (t_taken) imli_cnt_q <= (imli_cnt_q == 8'hFF) ? 8'hFF : (imli_cnt_q + 8'd1);
          else         imli_cnt_q <= 8'd0;
        end

        // Online meta-weights + MP/RUNLTS valid masks & PC confidence gates
        if (t_sgd_do_upd) begin
          w_tage_q[t_tage_bkt] <= sat_u5_upd(w_tage_q[t_tage_bkt], (t_tage_dir == t_taken));

          if (CFG_MP_PERC) begin
            for (int k = 0; k < MP_NT; k++) begin
              mp_valid_q[k][t_mp_idx[k]] <= 1'b1;
            end
          end

          if (CFG_RUNLTS) begin
            if (t_wrf_avail[0]) begin
              logic signed [5:0] wv;
              logic              wp;
              logic              wst;
              wv  = wrf_seq_valid_q[t_wseq_idx] ? sc_wrf_seq_q[t_wseq_idx] : 6'sd0;
              wp  = (wv >= 6'sd0);
              wst = (wv >= 6'sd2) || (wv <= -6'sd2);
              if (wst && (wp != t_ctrl_pred)) begin
                wrf_seq_gate_q[t_wrf_gslot] <= sat_s4_upd(wrf_seq_gate_q[t_wrf_gslot], (wp == t_taken));
              end
              wrf_seq_valid_q[t_wseq_idx] <= 1'b1;
            end

            if (t_wrf_avail[1]) begin
              logic signed [5:0] wv;
              logic              wp;
              logic              wst;
              wv  = wrf_abi_valid_q[t_wabi_idx] ? sc_wrf_abi_q[t_wabi_idx] : 6'sd0;
              wp  = (wv >= 6'sd0);
              wst = (wv >= 6'sd2) || (wv <= -6'sd2);
              if (wst && (wp != t_ctrl_pred)) begin
                wrf_abi_gate_q[t_wrf_gslot] <= sat_s4_upd(wrf_abi_gate_q[t_wrf_gslot], (wp == t_taken));
              end
              wrf_abi_valid_q[t_wabi_idx] <= 1'b1;
            end
          end
        end

        // Adaptive threshold theta_q & tc_q
        if (t_is_s0 || t_is_s1) begin
          if (t_sgd_mispred) begin
            if (tc_q >= 7'sd30) begin
              if (theta_q < 8'd255) theta_q <= theta_q + 8'd1;
              tc_q <= 7'sd0;
            end else begin
              tc_q <= tc_q + 7'sd1;
            end
          end else if (t_abs_sum <= {3'd0, theta_q}) begin
            if (tc_q <= -7'sd31) begin
              if (theta_q > 8'd16) theta_q <= theta_q - 8'd1;
              tc_q <= 7'sd0;
            end else begin
              tc_q <= tc_q - 7'sd1;
            end
          end
        end
      end

      // Path ring, Blurry ring & Recency MRU stack updates
      if (t_en && (t_taken || t_is_br)) begin
        logic [7:0] p8;
        logic [7:0] b8;
        p8 = t_br_pc[7:0] ^ train_i.actual_target[8:1] ^ (t_taken ? 8'h5A : 8'h00);
        for (int i = PATH_LEN-1; i > 0; i--) begin
          path_ring_q[i] <= path_ring_q[i-1];
        end
        path_ring_q[0] <= p8;

        b8 = t_br_pc[11:4];
        if (b8 != last_blurry_q) begin
          last_blurry_q <= b8;
          for (int i = BLURRY_LEN-1; i > 0; i--) begin
            blurry_ring_q[i] <= blurry_ring_q[i-1];
          end
          blurry_ring_q[0] <= b8;
        end

        if (t_taken) begin
          logic [9:0] r10;
          int         pos;
          r10 = t_br_pc[9:0];
          pos = REC_DEPTH - 1;
          for (int i = REC_DEPTH-1; i >= 0; i--) begin
            if (recency_q[i] == r10) pos = i;
          end
          for (int i = REC_DEPTH-1; i > 0; i--) begin
            if (i <= pos) recency_q[i] <= recency_q[i-1];
          end
          recency_q[0] <= r10;
        end
      end
    end
  end

  // ==========================================================================
  // 10. Unreset Payload Arrays (uFTB, Main FTB, TAGE, Loop, ITTAGE, RAS, Snapshots, WRF RF)
  // ==========================================================================
  always_ff @(posedge clk_i) begin
    // ------------------------------------------------------------------------
    // 1. Live Whole-RF Digest Array Update (from wb_dig_i[0..1])
    // ------------------------------------------------------------------------
    if (CFG_RUNLTS) begin
      for (int p = 0; p < VELA_WB_DIG_PORTS; p++) begin
        if (wb_dig_i[p].valid && (wb_dig_i[p].arch_rd != {VELA_AREG_W{1'b0}})) begin
          wrf_dig_q[wb_dig_i[p].arch_rd] <= wb_dig_i[p].digest;
        end
      end
    end

    // ------------------------------------------------------------------------
    // 2. 32-Entry Snapshot Table Write (Indexed by exact 5-bit ftq_idx!)
    // ------------------------------------------------------------------------
    if (!flush_i && !(br_redir_i.valid && br_redir_i.mispred) &&
        (CFG_OVER_PIPE ? s3_valid_q : ftq_ready_i)) begin
      snap_ghr_q[s3_in.ftq_idx]       <= s3_in.entry_ghr;
      snap_phr_q[s3_in.ftq_idx]       <= s3_in.entry_phr;
      snap_ras_tos_q[s3_in.ftq_idx]   <= s3_in.entry_ras_tos;
      snap_s0_mp_idx_q[s3_in.ftq_idx] <= s3_s0_mp_idx;
      snap_s1_mp_idx_q[s3_in.ftq_idx] <= s3_s1_mp_idx;
      snap_s0_wseq_q[s3_in.ftq_idx]   <= s3_s0_wseq_idx;
      snap_s0_wabi_q[s3_in.ftq_idx]   <= s3_s0_wabi_idx;
      snap_s1_wseq_q[s3_in.ftq_idx]   <= s3_s1_wseq_idx;
      snap_s1_wabi_q[s3_in.ftq_idx]   <= s3_s1_wabi_idx;
    end

    // ------------------------------------------------------------------------
    // 3. RAS Payload Push (Mispredict Recovery > S3 Ovrd > S2 Ovrd > S1 Advance)
    // ------------------------------------------------------------------------
    if (!flush_i) begin
      if (br_redir_i.valid && br_redir_i.mispred) begin
        if ((br_redir_i.cfi_type == CFI_CALL) || (br_redir_i.cfi_type == CFI_ICALL)) begin
          logic [VELA_RAS_W-1:0] r_tos;
          r_tos = r_snap_ras_tos + {{(VELA_RAS_W-1){1'b0}}, 1'b1};
          ras_q[r_tos] <= r_br_pc +
                          (br_redir_i.is_rvc ? {{(VELA_PC_HW_W-1){1'b0}}, 1'b1}
                                             : {{(VELA_PC_HW_W-2){1'b0}}, 2'd2});
        end
      end else if (ifu_phantom_redir_i.valid) begin
        // No speculative RAS push on phantom recovery
      end else if (!CFG_OVER_PIPE) begin
        if (ftq_ready_i && s3_ras_do_push) ras_q[s3_ras_tos_next] <= s3_ras_push_val;
      end else if (s3_ovrd) begin
        if (s3_ras_do_push) ras_q[s3_ras_tos_next] <= s3_ras_push_val;
      end else if (s2_ovrd) begin
        if (s2_ras_do_push) ras_q[s2_ras_tos_next] <= s2_ras_push_val;
      end else if (ftq_ready_i) begin
        if (s1_ras_do_push) ras_q[s1_ras_tos_next] <= s1_ras_push_val;
      end
    end

    // ------------------------------------------------------------------------
    // 4. uFTB Payload Update (2-Slot Isomorphic + Fast 2-bit Counter + S2 Refill)
    // ------------------------------------------------------------------------
    if (CFG_UFTB_SA) begin
      // M18 T2A: 4-Way Set-Associative SRAM-Mappable uFTB (16b tag)
      if (t_btb_do_write) begin
        uftb_sa_entry_t nxt_s;
        if (t_uftb_hit) begin
          nxt_s = uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way];
          if (nxt_s.s0_valid && (nxt_s.s0_off == t_abs_off)) begin
            nxt_s.s0_rvc  = train_i.slot_is_rvc[0];
            nxt_s.s0_type = t_cfi_type;
            nxt_s.s0_tgt  = train_i.actual_target;
            nxt_s.s0_ctr  = sat2_upd(nxt_s.s0_ctr, t_taken);
          end else if (nxt_s.s1_valid && (nxt_s.s1_off == t_abs_off)) begin
            nxt_s.s1_rvc  = train_i.slot_is_rvc[0];
            nxt_s.s1_type = t_cfi_type;
            nxt_s.s1_tgt  = train_i.actual_target;
            nxt_s.s1_ctr  = sat2_upd(nxt_s.s1_ctr, t_taken);
          end else if (!nxt_s.s0_valid) begin
            nxt_s.s0_valid = 1'b1;
            nxt_s.s0_off   = t_abs_off;
            nxt_s.s0_rvc   = train_i.slot_is_rvc[0];
            nxt_s.s0_type  = t_cfi_type;
            nxt_s.s0_tgt   = train_i.actual_target;
            nxt_s.s0_ctr   = 2'b10;
          end else if (t_abs_off < nxt_s.s0_off) begin
            nxt_s.s1_valid = 1'b1;
            nxt_s.s1_off   = nxt_s.s0_off;
            nxt_s.s1_rvc   = nxt_s.s0_rvc;
            nxt_s.s1_type  = nxt_s.s0_type;
            nxt_s.s1_tgt   = nxt_s.s0_tgt;
            nxt_s.s1_ctr   = nxt_s.s0_ctr;
            nxt_s.s0_valid = 1'b1;
            nxt_s.s0_off   = t_abs_off;
            nxt_s.s0_rvc   = train_i.slot_is_rvc[0];
            nxt_s.s0_type  = t_cfi_type;
            nxt_s.s0_tgt   = train_i.actual_target;
            nxt_s.s0_ctr   = 2'b10;
          end else begin
            nxt_s.s1_valid = 1'b1;
            nxt_s.s1_off   = t_abs_off;
            nxt_s.s1_rvc   = train_i.slot_is_rvc[0];
            nxt_s.s1_type  = t_cfi_type;
            nxt_s.s1_tgt   = train_i.actual_target;
            nxt_s.s1_ctr   = 2'b10;
          end
        end else begin
          nxt_s          = '0;
          nxt_s.tag      = t_uftb_tag;
          nxt_s.s0_valid = 1'b1;
          nxt_s.s0_off   = t_abs_off;
          nxt_s.s0_rvc   = train_i.slot_is_rvc[0];
          nxt_s.s0_type  = t_cfi_type;
          nxt_s.s0_tgt   = train_i.actual_target;
          nxt_s.s0_ctr   = 2'b10;
          nxt_s.s1_valid = 1'b0;
        end
        uftb_sa_data_q[t_uftb_set][t_uftb_sa_wr_way] <= nxt_s;
      end else if (CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                   !s3_ovrd && s2_valid_q && s2_btb_hit && !s2_reg_q.s1_hit &&
                   (!CFG_UFTB_FIX || !CFG_SILENT_GHR || s2_taken_any)) begin
        logic [UFTB_SA_SET_W-1:0] ref_set;
        logic [1:0]               ref_way;
        uftb_sa_entry_t           ref_s;
        ref_set        = calc_uftb_set(s2_in_pc);
        ref_way        = plru4_victim(uftb_sa_valid_q[ref_set], uftb_sa_plru_q[ref_set]);
        ref_s          = '0;
        ref_s.tag      = calc_uftb_tag(s2_in_pc);
        ref_s.s0_valid = s2_btb_e.s0_valid;
        ref_s.s0_off   = s2_btb_e.s0_off;
        ref_s.s0_rvc   = s2_btb_e.s0_rvc;
        ref_s.s0_type  = s2_btb_e.s0_type;
        ref_s.s0_tgt   = s2_btb_e.s0_tgt;
        ref_s.s0_ctr   = s2_s0_taken ? 2'b10 : 2'b01;
        ref_s.s1_valid = s2_btb_e.s1_valid;
        ref_s.s1_off   = s2_btb_e.s1_off;
        ref_s.s1_rvc   = s2_btb_e.s1_rvc;
        ref_s.s1_type  = s2_btb_e.s1_type;
        ref_s.s1_tgt   = s2_btb_e.s1_tgt;
        ref_s.s1_ctr   = s2_s1_taken ? 2'b10 : 2'b01;
        uftb_sa_data_q[ref_set][ref_way] <= ref_s;
      end else if (CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                   !s3_ovrd && s2_ovrd && s2_btb_hit && s2_reg_q.s1_hit &&
                   uftb_sa_valid_q[calc_uftb_set(s2_in_pc)][s2_reg_q.s1_uftb_idx[1:0]] &&
                   (uftb_sa_data_q[calc_uftb_set(s2_in_pc)][s2_reg_q.s1_uftb_idx[1:0]].tag == calc_uftb_tag(s2_in_pc))) begin
        logic [UFTB_SA_SET_W-1:0] syn_set;
        logic [1:0]               syn_way;
        uftb_sa_entry_t           syn_s;
        syn_set        = calc_uftb_set(s2_in_pc);
        syn_way        = s2_reg_q.s1_uftb_idx[1:0];
        syn_s          = uftb_sa_data_q[syn_set][syn_way];
        syn_s.s0_valid = s2_btb_e.s0_valid;
        syn_s.s0_off   = s2_btb_e.s0_off;
        syn_s.s0_rvc   = s2_btb_e.s0_rvc;
        syn_s.s0_type  = s2_btb_e.s0_type;
        syn_s.s0_tgt   = s2_btb_e.s0_tgt;
        syn_s.s0_ctr   = s2_s0_taken ? 2'b10 : 2'b01;
        syn_s.s1_valid = s2_btb_e.s1_valid;
        syn_s.s1_off   = s2_btb_e.s1_off;
        syn_s.s1_rvc   = s2_btb_e.s1_rvc;
        syn_s.s1_type  = s2_btb_e.s1_type;
        syn_s.s1_tgt   = s2_btb_e.s1_tgt;
        syn_s.s1_ctr   = s2_s1_taken ? 2'b10 : 2'b01;
        uftb_sa_data_q[syn_set][syn_way] <= syn_s;
      end else if (CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                   s3_ovrd && s3_reg_q.s1_hit &&
                   uftb_sa_valid_q[calc_uftb_set(s3_in.start_pc)][s3_reg_q.s1_uftb_idx[1:0]] &&
                   (uftb_sa_data_q[calc_uftb_set(s3_in.start_pc)][s3_reg_q.s1_uftb_idx[1:0]].tag == calc_uftb_tag(s3_in.start_pc))) begin
        logic [UFTB_SA_SET_W-1:0] s3_set;
        logic [1:0]               s3_way;
        s3_set = calc_uftb_set(s3_in.start_pc);
        s3_way = s3_reg_q.s1_uftb_idx[1:0];
        if (s3_in.s0_elig && ((s3_in.s0_type == CFI_IND) || (s3_in.s0_type == CFI_ICALL))) begin
          uftb_sa_data_q[s3_set][s3_way].s0_tgt <= s3_s0_tgt;
        end
        if (s3_in.s1_elig && ((s3_in.s1_type == CFI_IND) || (s3_in.s1_type == CFI_ICALL))) begin
          uftb_sa_data_q[s3_set][s3_way].s1_tgt <= s3_s1_tgt;
        end
      end else if (t_en && t_is_br && !t_taken && t_uftb_hit) begin
        if (uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s0_valid &&
            (uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s0_off == t_abs_off)) begin
          uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s0_ctr <= sat2_upd(uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s0_ctr, 1'b0);
        end else if (uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s1_valid &&
                     (uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s1_off == t_abs_off)) begin
          uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s1_ctr <= sat2_upd(uftb_sa_data_q[t_uftb_set][t_uftb_sa_hit_way].s1_ctr, 1'b0);
        end
      end
    end else if (t_btb_do_write) begin
      uftb_entry_t nxt_u;
      if (t_uftb_hit) begin
        nxt_u = uftb_data_q[t_uftb_hit_idx];
        if (nxt_u.s0_valid && (nxt_u.s0_off == t_abs_off)) begin
          nxt_u.s0_rvc  = train_i.slot_is_rvc[0];
          nxt_u.s0_type = t_cfi_type;
          nxt_u.s0_tgt  = train_i.actual_target;
          nxt_u.s0_ctr  = sat2_upd(nxt_u.s0_ctr, t_taken);
        end else if (nxt_u.s1_valid && (nxt_u.s1_off == t_abs_off)) begin
          nxt_u.s1_rvc  = train_i.slot_is_rvc[0];
          nxt_u.s1_type = t_cfi_type;
          nxt_u.s1_tgt  = train_i.actual_target;
          nxt_u.s1_ctr  = sat2_upd(nxt_u.s1_ctr, t_taken);
        end else if (!nxt_u.s0_valid) begin
          nxt_u.s0_valid = 1'b1;
          nxt_u.s0_off   = t_abs_off;
          nxt_u.s0_rvc   = train_i.slot_is_rvc[0];
          nxt_u.s0_type  = t_cfi_type;
          nxt_u.s0_tgt   = train_i.actual_target;
          nxt_u.s0_ctr   = 2'b10;
        end else if (t_abs_off < nxt_u.s0_off) begin
          nxt_u.s1_valid = 1'b1;
          nxt_u.s1_off   = nxt_u.s0_off;
          nxt_u.s1_rvc   = nxt_u.s0_rvc;
          nxt_u.s1_type  = nxt_u.s0_type;
          nxt_u.s1_tgt   = nxt_u.s0_tgt;
          nxt_u.s1_ctr   = nxt_u.s0_ctr;
          nxt_u.s0_valid = 1'b1;
          nxt_u.s0_off   = t_abs_off;
          nxt_u.s0_rvc   = train_i.slot_is_rvc[0];
          nxt_u.s0_type  = t_cfi_type;
          nxt_u.s0_tgt   = train_i.actual_target;
          nxt_u.s0_ctr   = 2'b10;
        end else begin
          nxt_u.s1_valid = 1'b1;
          nxt_u.s1_off   = t_abs_off;
          nxt_u.s1_rvc   = train_i.slot_is_rvc[0];
          nxt_u.s1_type  = t_cfi_type;
          nxt_u.s1_tgt   = train_i.actual_target;
          nxt_u.s1_ctr   = 2'b10;
        end
      end else begin
        nxt_u          = '0;
        nxt_u.blk_tag  = t_blk_tag;
        nxt_u.s0_valid = 1'b1;
        nxt_u.s0_off   = t_abs_off;
        nxt_u.s0_rvc   = train_i.slot_is_rvc[0];
        nxt_u.s0_type  = t_cfi_type;
        nxt_u.s0_tgt   = train_i.actual_target;
        nxt_u.s0_ctr   = 2'b10;
        nxt_u.s1_valid = 1'b0;
      end
      uftb_data_q[t_uftb_wr_idx] <= nxt_u;
    end else if (CFG_UFTB_FIX && CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                 !s3_ovrd && s2_valid_q && s2_btb_hit && !s2_reg_q.s1_hit &&
                 (!CFG_SILENT_GHR || s2_taken_any)) begin
      // M18 T1B: Unstarved taken-only S2 -> uFTB refill
      logic [UFTB_IDX_W-1:0] ref_idx;
      uftb_entry_t           ref_u;
      ref_idx        = plru_uftb_victim(uftb_valid_q, uftb_plru_q);
      ref_u          = '0;
      ref_u.blk_tag  = calc_blk_tag(s2_in_pc);
      ref_u.s0_valid = s2_btb_e.s0_valid;
      ref_u.s0_off   = s2_btb_e.s0_off;
      ref_u.s0_rvc   = s2_btb_e.s0_rvc;
      ref_u.s0_type  = s2_btb_e.s0_type;
      ref_u.s0_tgt   = s2_btb_e.s0_tgt;
      ref_u.s0_ctr   = s2_s0_taken ? 2'b10 : 2'b01;
      ref_u.s1_valid = s2_btb_e.s1_valid;
      ref_u.s1_off   = s2_btb_e.s1_off;
      ref_u.s1_rvc   = s2_btb_e.s1_rvc;
      ref_u.s1_type  = s2_btb_e.s1_type;
      ref_u.s1_tgt   = s2_btb_e.s1_tgt;
      ref_u.s1_ctr   = s2_s1_taken ? 2'b10 : 2'b01;
      uftb_data_q[ref_idx] <= ref_u;
    end else if (CFG_UFTB_FIX && CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                 !s3_ovrd && s2_ovrd && s2_btb_hit && s2_reg_q.s1_hit &&
                 uftb_valid_q[s2_reg_q.s1_uftb_idx] &&
                 (uftb_data_q[s2_reg_q.s1_uftb_idx].blk_tag == calc_blk_tag(s2_in_pc))) begin
      // M18 T1B: Unstarved, tag-verified S2 -> uFTB immediate direction sync
      uftb_entry_t sync_u;
      sync_u          = uftb_data_q[s2_reg_q.s1_uftb_idx];
      sync_u.s0_valid = s2_btb_e.s0_valid;
      sync_u.s0_off   = s2_btb_e.s0_off;
      sync_u.s0_rvc   = s2_btb_e.s0_rvc;
      sync_u.s0_type  = s2_btb_e.s0_type;
      sync_u.s0_tgt   = s2_btb_e.s0_tgt;
      sync_u.s0_ctr   = s2_s0_taken ? 2'b10 : 2'b01;
      sync_u.s1_valid = s2_btb_e.s1_valid;
      sync_u.s1_off   = s2_btb_e.s1_off;
      sync_u.s1_rvc   = s2_btb_e.s1_rvc;
      sync_u.s1_type  = s2_btb_e.s1_type;
      sync_u.s1_tgt   = s2_btb_e.s1_tgt;
      sync_u.s1_ctr   = s2_s1_taken ? 2'b10 : 2'b01;
      uftb_data_q[s2_reg_q.s1_uftb_idx] <= sync_u;
    end else if (CFG_UFTB_FIX && CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                 s3_ovrd && s3_reg_q.s1_hit &&
                 uftb_valid_q[s3_reg_q.s1_uftb_idx] &&
                 (uftb_data_q[s3_reg_q.s1_uftb_idx].blk_tag == calc_blk_tag(s3_in.start_pc))) begin
      // M18 T1B: Tag-verified S3 -> uFTB indirect-target sync ONLY (eliminates S1<->S2<->S3 branch ping-pong!)
      if (s3_in.s0_elig && ((s3_in.s0_type == CFI_IND) || (s3_in.s0_type == CFI_ICALL))) begin
        uftb_data_q[s3_reg_q.s1_uftb_idx].s0_tgt <= s3_s0_tgt;
      end
      if (s3_in.s1_elig && ((s3_in.s1_type == CFI_IND) || (s3_in.s1_type == CFI_ICALL))) begin
        uftb_data_q[s3_reg_q.s1_uftb_idx].s1_tgt <= s3_s1_tgt;
      end
    end else if (t_en && t_is_br && !t_taken && t_uftb_hit) begin
      if (uftb_data_q[t_uftb_hit_idx].s0_valid && (uftb_data_q[t_uftb_hit_idx].s0_off == t_abs_off)) begin
        uftb_data_q[t_uftb_hit_idx].s0_ctr <= sat2_upd(uftb_data_q[t_uftb_hit_idx].s0_ctr, 1'b0);
      end else if (uftb_data_q[t_uftb_hit_idx].s1_valid && (uftb_data_q[t_uftb_hit_idx].s1_off == t_abs_off)) begin
        uftb_data_q[t_uftb_hit_idx].s1_ctr <= sat2_upd(uftb_data_q[t_uftb_hit_idx].s1_ctr, 1'b0);
      end
    end else if (!CFG_UFTB_FIX && CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                 s3_ovrd && s3_reg_q.s1_hit) begin
      // Dynamic S3 -> uFTB counter & indirect-target sync (legacy)
      if (s3_in.s0_elig) begin
        if (s3_in.s0_type == CFI_BR) begin
          uftb_data_q[s3_reg_q.s1_uftb_idx].s0_ctr <= s3_s0_taken ? 2'b10 : 2'b01;
        end else if ((s3_in.s0_type == CFI_IND) || (s3_in.s0_type == CFI_ICALL)) begin
          uftb_data_q[s3_reg_q.s1_uftb_idx].s0_tgt <= s3_s0_tgt;
        end
      end
      if (s3_in.s1_elig) begin
        if (s3_in.s1_type == CFI_BR) begin
          uftb_data_q[s3_reg_q.s1_uftb_idx].s1_ctr <= s3_s1_taken ? 2'b10 : 2'b01;
        end else if ((s3_in.s1_type == CFI_IND) || (s3_in.s1_type == CFI_ICALL)) begin
          uftb_data_q[s3_reg_q.s1_uftb_idx].s1_tgt <= s3_s1_tgt;
        end
      end
    end else if (!CFG_UFTB_FIX && CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                 !s3_ovrd && s2_valid_q && s2_btb_hit && !s2_reg_q.s1_hit) begin
      logic [UFTB_IDX_W-1:0] ref_idx;
      uftb_entry_t           ref_u;
      ref_idx        = plru_uftb_victim(uftb_valid_q, uftb_plru_q);
      ref_u          = '0;
      ref_u.blk_tag  = calc_blk_tag(s2_in_pc);
      ref_u.s0_valid = s2_btb_e.s0_valid;
      ref_u.s0_off   = s2_btb_e.s0_off;
      ref_u.s0_rvc   = s2_btb_e.s0_rvc;
      ref_u.s0_type  = s2_btb_e.s0_type;
      ref_u.s0_tgt   = s2_btb_e.s0_tgt;
      ref_u.s0_ctr   = s2_s0_taken ? 2'b10 : 2'b01;
      ref_u.s1_valid = s2_btb_e.s1_valid;
      ref_u.s1_off   = s2_btb_e.s1_off;
      ref_u.s1_rvc   = s2_btb_e.s1_rvc;
      ref_u.s1_type  = s2_btb_e.s1_type;
      ref_u.s1_tgt   = s2_btb_e.s1_tgt;
      ref_u.s1_ctr   = s2_s1_taken ? 2'b10 : 2'b01;
      uftb_data_q[ref_idx] <= ref_u;
    end else if (!CFG_UFTB_FIX && CFG_OVER_PIPE && !flush_i && !(br_redir_i.valid && br_redir_i.mispred) && !ifu_phantom_redir_i.valid &&
                 !s3_ovrd && s2_ovrd && s2_btb_hit && s2_reg_q.s1_hit) begin
      // Dynamic S2 -> uFTB sync when Main FTB / TAGE overrides an existing uFTB hit
      uftb_entry_t sync_u;
      sync_u          = uftb_data_q[s2_reg_q.s1_uftb_idx];
      sync_u.s0_valid = s2_btb_e.s0_valid;
      sync_u.s0_off   = s2_btb_e.s0_off;
      sync_u.s0_rvc   = s2_btb_e.s0_rvc;
      sync_u.s0_type  = s2_btb_e.s0_type;
      sync_u.s0_tgt   = s2_btb_e.s0_tgt;
      sync_u.s0_ctr   = s2_s0_taken ? 2'b10 : 2'b01;
      sync_u.s1_valid = s2_btb_e.s1_valid;
      sync_u.s1_off   = s2_btb_e.s1_off;
      sync_u.s1_rvc   = s2_btb_e.s1_rvc;
      sync_u.s1_type  = s2_btb_e.s1_type;
      sync_u.s1_tgt   = s2_btb_e.s1_tgt;
      sync_u.s1_ctr   = s2_s1_taken ? 2'b10 : 2'b01;
      uftb_data_q[s2_reg_q.s1_uftb_idx] <= sync_u;
    end

    // ------------------------------------------------------------------------
    // 5. 1024-Entry 4-Way 2-Slot Main FTB Payload Update
    // ------------------------------------------------------------------------
    if (t_btb_do_write) begin
      ftb_payload_t nxt_e;
      if (t_btb_hit) begin
        nxt_e = btb_data_q[t_btb_set][t_btb_hit_way];
        if (nxt_e.s0_valid && (nxt_e.s0_off == t_abs_off)) begin
          nxt_e.s0_rvc  = train_i.slot_is_rvc[0];
          nxt_e.s0_type = t_cfi_type;
          nxt_e.s0_tgt  = train_i.actual_target;
        end else if (nxt_e.s1_valid && (nxt_e.s1_off == t_abs_off)) begin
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
          nxt_e.s1_valid = 1'b1;
          nxt_e.s1_off   = t_abs_off;
          nxt_e.s1_rvc   = train_i.slot_is_rvc[0];
          nxt_e.s1_type  = t_cfi_type;
          nxt_e.s1_tgt   = train_i.actual_target;
        end
      end else begin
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
    // 6. 6/8-Table Geometric TAGE Payload Update (Provider, Useful, Alloc, Scrub)
    // ------------------------------------------------------------------------
    if (t_en && t_is_br) begin
      // Periodic useful scrub every 256 conditional branches
      if (tage_br_cnt_q == 8'hFF) begin
        if (CFG_VAL_AWARE) begin
          if (tage_t0_q[tage_scrub_row_q].u != 2'd0) tage_t0_q[tage_scrub_row_q].u <= tage_t0_q[tage_scrub_row_q].u - 2'd1;
          if (tage_t1_q[tage_scrub_row_q].u != 2'd0) tage_t1_q[tage_scrub_row_q].u <= tage_t1_q[tage_scrub_row_q].u - 2'd1;
          if (tage_t2_q[tage_scrub_row_q].u != 2'd0) tage_t2_q[tage_scrub_row_q].u <= tage_t2_q[tage_scrub_row_q].u - 2'd1;
          if (tage_t3_q[tage_scrub_row_q].u != 2'd0) tage_t3_q[tage_scrub_row_q].u <= tage_t3_q[tage_scrub_row_q].u - 2'd1;
          if (tage_t4_q[tage_scrub_row_q].u != 2'd0) tage_t4_q[tage_scrub_row_q].u <= tage_t4_q[tage_scrub_row_q].u - 2'd1;
          if (tage_t5_q[tage_scrub_row_q].u != 2'd0) tage_t5_q[tage_scrub_row_q].u <= tage_t5_q[tage_scrub_row_q].u - 2'd1;
          if (CFG_TAGE_BIG && (tage_t6_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u != 2'd0))
            tage_t6_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u <=
              tage_t6_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u - 2'd1;
          if (CFG_TAGE_BIG && (tage_t7_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u != 2'd0))
            tage_t7_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u <=
              tage_t7_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u - 2'd1;
        end else begin
          tage_t0_q[tage_scrub_row_q].u <= 2'd0;
          tage_t1_q[tage_scrub_row_q].u <= 2'd0;
          tage_t2_q[tage_scrub_row_q].u <= 2'd0;
          tage_t3_q[tage_scrub_row_q].u <= 2'd0;
          tage_t4_q[tage_scrub_row_q].u <= 2'd0;
          tage_t5_q[tage_scrub_row_q].u <= 2'd0;
          if (CFG_TAGE_BIG) begin
            tage_t6_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u <= 2'd0;
            tage_t7_q[tage_scrub_row_q[TAGE_EXT_W-1:0]].u <= 2'd0;
          end
        end
      end

      // Provider counter & useful update
      if ((t_prov_bank == 4'd1) && tage_valid_q[0][t_t_idx[0]] && (tage_t0_q[t_t_idx[0]].tag == t_t_tag[0])) begin
        tage_t0_q[t_t_idx[0]].ctr <= sat3_upd(tage_t0_q[t_t_idx[0]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken)) tage_t0_q[t_t_idx[0]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)           tage_t0_q[t_t_idx[0]].u <= sat2_upd(tage_t0_q[t_t_idx[0]].u, (t_prov_dir == t_taken));
      end else if ((t_prov_bank == 4'd2) && tage_valid_q[1][t_t_idx[1]] && (tage_t1_q[t_t_idx[1]].tag == t_t_tag[1])) begin
        tage_t1_q[t_t_idx[1]].ctr <= sat3_upd(tage_t1_q[t_t_idx[1]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken)) tage_t1_q[t_t_idx[1]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)           tage_t1_q[t_t_idx[1]].u <= sat2_upd(tage_t1_q[t_t_idx[1]].u, (t_prov_dir == t_taken));
      end else if ((t_prov_bank == 4'd3) && tage_valid_q[2][t_t_idx[2]] && (tage_t2_q[t_t_idx[2]].tag == t_t_tag[2])) begin
        tage_t2_q[t_t_idx[2]].ctr <= sat3_upd(tage_t2_q[t_t_idx[2]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken)) tage_t2_q[t_t_idx[2]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)           tage_t2_q[t_t_idx[2]].u <= sat2_upd(tage_t2_q[t_t_idx[2]].u, (t_prov_dir == t_taken));
      end else if ((t_prov_bank == 4'd4) && tage_valid_q[3][t_t_idx[3]] && (tage_t3_q[t_t_idx[3]].tag == t_t_tag[3])) begin
        tage_t3_q[t_t_idx[3]].ctr <= sat3_upd(tage_t3_q[t_t_idx[3]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken)) tage_t3_q[t_t_idx[3]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)           tage_t3_q[t_t_idx[3]].u <= sat2_upd(tage_t3_q[t_t_idx[3]].u, (t_prov_dir == t_taken));
      end else if ((t_prov_bank == 4'd5) && tage_valid_q[4][t_t_idx[4]] && (tage_t4_q[t_t_idx[4]].tag == t_t_tag[4])) begin
        tage_t4_q[t_t_idx[4]].ctr <= sat3_upd(tage_t4_q[t_t_idx[4]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken)) tage_t4_q[t_t_idx[4]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)           tage_t4_q[t_t_idx[4]].u <= sat2_upd(tage_t4_q[t_t_idx[4]].u, (t_prov_dir == t_taken));
      end else if ((t_prov_bank == 4'd6) && tage_valid_q[5][t_t_idx[5]] && (tage_t5_q[t_t_idx[5]].tag == t_t_tag[5])) begin
        tage_t5_q[t_t_idx[5]].ctr <= sat3_upd(tage_t5_q[t_t_idx[5]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken)) tage_t5_q[t_t_idx[5]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)           tage_t5_q[t_t_idx[5]].u <= sat2_upd(tage_t5_q[t_t_idx[5]].u, (t_prov_dir == t_taken));
      end else if (CFG_TAGE_BIG && (t_prov_bank == 4'd7) && tage_valid_q[6][t_t_idx[6]] &&
                   (tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].tag == t_t_tag[6])) begin
        tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].ctr <=
          sat3_upd(tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken))
          tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)
          tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u <=
            sat2_upd(tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u, (t_prov_dir == t_taken));
      end else if (CFG_TAGE_BIG && (t_prov_bank == 4'd8) && tage_valid_q[7][t_t_idx[7]] &&
                   (tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].tag == t_t_tag[7])) begin
        tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].ctr <=
          sat3_upd(tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].ctr, t_taken);
        if (t_heavy_mis && (t_prov_dir != t_taken))
          tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u <= 2'd0;
        else if (t_prov_dir != t_alt_dir)
          tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u <=
            sat2_upd(tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u, (t_prov_dir == t_taken));
      end

      // Allocation or useful decrement on TAGE mispredict
      if (t_tage_alloc_bank == 4'd1) begin
        tage_t0_q[t_t_idx[0]].tag <= t_t_tag[0];
        tage_t0_q[t_t_idx[0]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t0_q[t_t_idx[0]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (t_tage_alloc_bank == 4'd2) begin
        tage_t1_q[t_t_idx[1]].tag <= t_t_tag[1];
        tage_t1_q[t_t_idx[1]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t1_q[t_t_idx[1]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (t_tage_alloc_bank == 4'd3) begin
        tage_t2_q[t_t_idx[2]].tag <= t_t_tag[2];
        tage_t2_q[t_t_idx[2]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t2_q[t_t_idx[2]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (t_tage_alloc_bank == 4'd4) begin
        tage_t3_q[t_t_idx[3]].tag <= t_t_tag[3];
        tage_t3_q[t_t_idx[3]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t3_q[t_t_idx[3]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (t_tage_alloc_bank == 4'd5) begin
        tage_t4_q[t_t_idx[4]].tag <= t_t_tag[4];
        tage_t4_q[t_t_idx[4]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t4_q[t_t_idx[4]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (t_tage_alloc_bank == 4'd6) begin
        tage_t5_q[t_t_idx[5]].tag <= t_t_tag[5];
        tage_t5_q[t_t_idx[5]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t5_q[t_t_idx[5]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (CFG_TAGE_BIG && (t_tage_alloc_bank == 4'd7)) begin
        tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].tag <= t_t_tag[6];
        tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (CFG_TAGE_BIG && (t_tage_alloc_bank == 4'd8)) begin
        tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].tag <= t_t_tag[7];
        tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].ctr <= t_taken ? 3'd4 : 3'd3;
        tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u   <= t_heavy_mis ? 2'd1 : 2'd0;
      end else if (t_tage_dec_u_all) begin
        if ((t_prov_bank < 4'd1) && tage_valid_q[0][t_t_idx[0]] && (tage_t0_q[t_t_idx[0]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t0_q[t_t_idx[0]].u == 2'd1)))
          tage_t0_q[t_t_idx[0]].u <= tage_t0_q[t_t_idx[0]].u - 2'd1;
        if ((t_prov_bank < 4'd2) && tage_valid_q[1][t_t_idx[1]] && (tage_t1_q[t_t_idx[1]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t1_q[t_t_idx[1]].u == 2'd1)))
          tage_t1_q[t_t_idx[1]].u <= tage_t1_q[t_t_idx[1]].u - 2'd1;
        if ((t_prov_bank < 4'd3) && tage_valid_q[2][t_t_idx[2]] && (tage_t2_q[t_t_idx[2]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t2_q[t_t_idx[2]].u == 2'd1)))
          tage_t2_q[t_t_idx[2]].u <= tage_t2_q[t_t_idx[2]].u - 2'd1;
        if (CFG_LONG_TAGE && (t_prov_bank < 4'd4) && tage_valid_q[3][t_t_idx[3]] && (tage_t3_q[t_t_idx[3]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t3_q[t_t_idx[3]].u == 2'd1)))
          tage_t3_q[t_t_idx[3]].u <= tage_t3_q[t_t_idx[3]].u - 2'd1;
        if (CFG_LONG_TAGE && (t_prov_bank < 4'd5) && tage_valid_q[4][t_t_idx[4]] && (tage_t4_q[t_t_idx[4]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t4_q[t_t_idx[4]].u == 2'd1)))
          tage_t4_q[t_t_idx[4]].u <= tage_t4_q[t_t_idx[4]].u - 2'd1;
        if (CFG_LONG_TAGE && (t_prov_bank < 4'd6) && tage_valid_q[5][t_t_idx[5]] && (tage_t5_q[t_t_idx[5]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t5_q[t_t_idx[5]].u == 2'd1)))
          tage_t5_q[t_t_idx[5]].u <= tage_t5_q[t_t_idx[5]].u - 2'd1;
        if (CFG_TAGE_BIG && CFG_LONG_TAGE && (t_prov_bank < 4'd7) && tage_valid_q[6][t_t_idx[6]] &&
            (tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u == 2'd1)))
          tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u <=
            tage_t6_q[t_t_idx[6][TAGE_EXT_W-1:0]].u - 2'd1;
        if (CFG_TAGE_BIG && CFG_LONG_TAGE && (t_prov_bank < 4'd8) && tage_valid_q[7][t_t_idx[7]] &&
            (tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u != 2'd0) &&
            (!CFG_VAL_AWARE || t_heavy_mis || (tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u == 2'd1)))
          tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u <=
            tage_t7_q[t_t_idx[7][TAGE_EXT_W-1:0]].u - 2'd1;
      end
    end

    // ------------------------------------------------------------------------
    // 7. 32-Entry Loop Predictor Payload Update & Speculative Resync
    // ------------------------------------------------------------------------
    begin
      logic [7:0] next_tr_iter;
      logic       do_loop_resync;

      next_tr_iter   = loop_train_iter_q[t_loop_idx];
      do_loop_resync = flush_i || (br_redir_i.valid && br_redir_i.mispred) || ifu_phantom_redir_i.valid;

      if (!do_loop_resync && (CFG_OVER_PIPE ? s2_valid_q : ftq_ready_i) && !s3_ovrd) begin
        if (s2_s0_is_br && s2_s0_loop_hit) begin
          if (s2_s0_taken) begin
            loop_spec_iter_q[s2_s0_loop_idx] <= (loop_spec_iter_q[s2_s0_loop_idx] == 8'hFF)
                                                ? 8'hFF
                                                : (loop_spec_iter_q[s2_s0_loop_idx] + 8'd1);
          end else begin
            loop_spec_iter_q[s2_s0_loop_idx] <= 8'd0;
          end
        end
        if (!s2_s0_taken && s2_s1_is_br && s2_s1_loop_hit) begin
          if (s2_s1_taken) begin
            loop_spec_iter_q[s2_s1_loop_idx] <= (loop_spec_iter_q[s2_s1_loop_idx] == 8'hFF)
                                                ? 8'hFF
                                                : (loop_spec_iter_q[s2_s1_loop_idx] + 8'd1);
          end else begin
            loop_spec_iter_q[s2_s1_loop_idx] <= 8'd0;
          end
        end
      end

      if (t_en && t_is_br) begin
        if (t_loop_hit) begin
          if (t_taken) begin
            if (((loop_conf_q[t_loop_idx] == 2'b11) && (loop_trip_q[t_loop_idx] != 8'd0) &&
                 (loop_train_iter_q[t_loop_idx] == loop_trip_q[t_loop_idx])) ||
                (loop_train_iter_q[t_loop_idx] == 8'hFF)) begin
              next_tr_iter             = 8'd0;
              loop_trip_q[t_loop_idx] <= 8'd0;
              loop_conf_q[t_loop_idx] <= 2'd0;
            end else begin
              next_tr_iter             = loop_train_iter_q[t_loop_idx] + 8'd1;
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
    // 8. 4-Table Geometric ITTAGE Payload Update (Provider Useful + Allocation)
    // ------------------------------------------------------------------------
    if (CFG_ITTAGE && t_en && t_is_ind) begin
      // Update provider entry
      if ((t_itt_prov == 3'd1) && itt_valid_q[0][t_it_idx[0]] && (itt_t0_q[t_it_idx[0]].tag == t_it_tag[0])) begin
        if (!t_mispred) begin
          itt_t0_q[t_it_idx[0]].u <= sat2_upd(itt_t0_q[t_it_idx[0]].u, 1'b1);
        end else if (itt_t0_q[t_it_idx[0]].u == 2'd0) begin
          itt_t0_q[t_it_idx[0]].tgt <= train_i.actual_target;
        end else begin
          itt_t0_q[t_it_idx[0]].u <= itt_t0_q[t_it_idx[0]].u - 2'd1;
        end
      end else if ((t_itt_prov == 3'd2) && itt_valid_q[1][t_it_idx[1]] && (itt_t1_q[t_it_idx[1]].tag == t_it_tag[1])) begin
        if (!t_mispred) begin
          itt_t1_q[t_it_idx[1]].u <= sat2_upd(itt_t1_q[t_it_idx[1]].u, 1'b1);
        end else if (itt_t1_q[t_it_idx[1]].u == 2'd0) begin
          itt_t1_q[t_it_idx[1]].tgt <= train_i.actual_target;
        end else begin
          itt_t1_q[t_it_idx[1]].u <= itt_t1_q[t_it_idx[1]].u - 2'd1;
        end
      end else if ((t_itt_prov == 3'd3) && itt_valid_q[2][t_it_idx[2]] && (itt_t2_q[t_it_idx[2]].tag == t_it_tag[2])) begin
        if (!t_mispred) begin
          itt_t2_q[t_it_idx[2]].u <= sat2_upd(itt_t2_q[t_it_idx[2]].u, 1'b1);
        end else if (itt_t2_q[t_it_idx[2]].u == 2'd0) begin
          itt_t2_q[t_it_idx[2]].tgt <= train_i.actual_target;
        end else begin
          itt_t2_q[t_it_idx[2]].u <= itt_t2_q[t_it_idx[2]].u - 2'd1;
        end
      end else if ((t_itt_prov == 3'd4) && itt_valid_q[3][t_it_idx[3]] && (itt_t3_q[t_it_idx[3]].tag == t_it_tag[3])) begin
        if (!t_mispred) begin
          itt_t3_q[t_it_idx[3]].u <= sat2_upd(itt_t3_q[t_it_idx[3]].u, 1'b1);
        end else if (itt_t3_q[t_it_idx[3]].u == 2'd0) begin
          itt_t3_q[t_it_idx[3]].tgt <= train_i.actual_target;
        end else begin
          itt_t3_q[t_it_idx[3]].u <= itt_t3_q[t_it_idx[3]].u - 2'd1;
        end
      end else if (CFG_ITTAGE_BIG && (t_itt_prov == 3'd5) && itt_valid_q[4][t_it_idx[4]] &&
                   (itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].tag == t_it_tag[4])) begin
        if (!t_mispred) begin
          itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u <=
            sat2_upd(itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u, 1'b1);
        end else if (itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u == 2'd0) begin
          itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].tgt <= train_i.actual_target;
        end else begin
          itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u <=
            itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u - 2'd1;
        end
      end else if (CFG_ITTAGE_BIG && (t_itt_prov == 3'd6) && itt_valid_q[5][t_it_idx[5]] &&
                   (itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].tag == t_it_tag[5])) begin
        if (!t_mispred) begin
          itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u <=
            sat2_upd(itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u, 1'b1);
        end else if (itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u == 2'd0) begin
          itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].tgt <= train_i.actual_target;
        end else begin
          itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u <=
            itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u - 2'd1;
        end
      end

      // Allocate into longer ITTAGE table on miss or mispredict
      if (t_it_alloc_bank == 3'd1) begin
        itt_t0_q[t_it_idx[0]].tag <= t_it_tag[0];
        itt_t0_q[t_it_idx[0]].tgt <= train_i.actual_target;
        itt_t0_q[t_it_idx[0]].u   <= 2'd0;
      end else if (t_it_alloc_bank == 3'd2) begin
        itt_t1_q[t_it_idx[1]].tag <= t_it_tag[1];
        itt_t1_q[t_it_idx[1]].tgt <= train_i.actual_target;
        itt_t1_q[t_it_idx[1]].u   <= 2'd0;
      end else if (t_it_alloc_bank == 3'd3) begin
        itt_t2_q[t_it_idx[2]].tag <= t_it_tag[2];
        itt_t2_q[t_it_idx[2]].tgt <= train_i.actual_target;
        itt_t2_q[t_it_idx[2]].u   <= 2'd0;
      end else if (t_it_alloc_bank == 3'd4) begin
        itt_t3_q[t_it_idx[3]].tag <= t_it_tag[3];
        itt_t3_q[t_it_idx[3]].tgt <= train_i.actual_target;
        itt_t3_q[t_it_idx[3]].u   <= 2'd0;
      end else if (CFG_ITTAGE_BIG && (t_it_alloc_bank == 3'd5)) begin
        itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].tag <= t_it_tag[4];
        itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].tgt <= train_i.actual_target;
        itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u   <= 2'd0;
      end else if (CFG_ITTAGE_BIG && (t_it_alloc_bank == 3'd6)) begin
        itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].tag <= t_it_tag[5];
        itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].tgt <= train_i.actual_target;
        itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u   <= 2'd0;
      end else if (t_it_dec_u_all) begin
        if ((t_itt_prov < 3'd1) && itt_valid_q[0][t_it_idx[0]] && (itt_t0_q[t_it_idx[0]].u != 2'd0))
          itt_t0_q[t_it_idx[0]].u <= itt_t0_q[t_it_idx[0]].u - 2'd1;
        if ((t_itt_prov < 3'd2) && itt_valid_q[1][t_it_idx[1]] && (itt_t1_q[t_it_idx[1]].u != 2'd0))
          itt_t1_q[t_it_idx[1]].u <= itt_t1_q[t_it_idx[1]].u - 2'd1;
        if ((t_itt_prov < 3'd3) && itt_valid_q[2][t_it_idx[2]] && (itt_t2_q[t_it_idx[2]].u != 2'd0))
          itt_t2_q[t_it_idx[2]].u <= itt_t2_q[t_it_idx[2]].u - 2'd1;
        if ((t_itt_prov < 3'd4) && itt_valid_q[3][t_it_idx[3]] && (itt_t3_q[t_it_idx[3]].u != 2'd0))
          itt_t3_q[t_it_idx[3]].u <= itt_t3_q[t_it_idx[3]].u - 2'd1;
        if (CFG_ITTAGE_BIG && (t_itt_prov < 3'd5) && itt_valid_q[4][t_it_idx[4]] &&
            (itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u != 2'd0))
          itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u <=
            itt_t4_q[t_it_idx[4][ITT_EXT_W-1:0]].u - 2'd1;
        if (CFG_ITTAGE_BIG && (t_itt_prov < 3'd6) && itt_valid_q[5][t_it_idx[5]] &&
            (itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u != 2'd0))
          itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u <=
            itt_t5_q[t_it_idx[5][ITT_EXT_W-1:0]].u - 2'd1;
      end
    end
    // ------------------------------------------------------------------------
    // 9. Unreset MP-Perceptron, Whole-RF RUNLTS & LHT Payload Updates
    // ------------------------------------------------------------------------
    if (t_en && t_is_br) begin
      logic [14:0] cur_lht;
      cur_lht = lht_valid_q[t_br_pc[7:0]] ? lht_q[t_br_pc[7:0]][14:0] : 15'd0;
      lht_q[t_br_pc[7:0]] <= {cur_lht, t_taken};

      if (t_sgd_do_upd) begin
        if (CFG_MP_PERC) begin
          for (int k = 0; k < MP_NT; k++) begin
            logic signed [5:0] cur_mw;
            cur_mw = mp_valid_q[k][t_mp_idx[k]] ? mp_w_q[k][t_mp_idx[k]] : 6'sd0;
            mp_w_q[k][t_mp_idx[k]] <= sat_s6_upd(cur_mw, t_taken);
          end
        end
        if (CFG_RUNLTS) begin
          if (t_wrf_avail[0]) begin
            logic signed [5:0] cur_sw;
            cur_sw = wrf_seq_valid_q[t_wseq_idx] ? sc_wrf_seq_q[t_wseq_idx] : 6'sd0;
            sc_wrf_seq_q[t_wseq_idx] <= sat_s6_upd(cur_sw, t_taken);
          end
          if (t_wrf_avail[1]) begin
            logic signed [5:0] cur_aw;
            cur_aw = wrf_abi_valid_q[t_wabi_idx] ? sc_wrf_abi_q[t_wabi_idx] : 6'sd0;
            sc_wrf_abi_q[t_wabi_idx] <= sat_s6_upd(cur_aw, t_taken);
          end
        end
      end
    end
  end

  wire unused_bpu_v2_ok = (^flush_pc_i[63:VELA_VADDR_W]) ^ flush_pc_i[0] ^
                          (^br_redir_i) ^ (^ifu_phantom_redir_i) ^ (^redir_meta_i) ^ (^redir_start_pc_i) ^ (^snap_ptr_q) ^
                          (^t_snap_ras_tos) ^ (^train_i) ^ train_heavy_mispred_i ^ (^wb_dig_i) ^
                          (^s2_btb_e.tag) ^ (^s1_uftb_e.blk_tag) ^ (^wrf_valid_q) ^
                          (^s1_ghr_next) ^ (^use_alt_on_na_q) ^ (^use_alt_tbl_q[0]) ^
                          (^uftb_valid_q) ^ (^uftb_plru_q) ^ (^uftb_sa_valid_q[0]) ^ (^uftb_sa_plru_q[0]) ^
                          (^s2_s0_t_idx) ^ (^s2_s1_t_idx) ^ (^s2_s0_t_tag) ^ (^s2_s1_t_tag) ^
                          (^s3_s0_it_idx) ^ (^s3_s1_it_idx) ^ (^s3_s0_it_tag) ^ (^s3_s1_it_tag) ^
                          (^t_t_idx) ^ (^t_t_tag) ^ (^t_it_idx) ^ (^t_it_tag) ^
                          (^s2_reg_q) ^ (^s3_reg_q) ^ (^s3_in);
endmodule

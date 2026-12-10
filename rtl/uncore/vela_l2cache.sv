// SPDX-License-Identifier: MIT
// Vela-RV64 Coherence-Ready Unified L2 Cache (256 KB 8-Way Default)
//   - Scalable Geometry: SETS x WAYS x 64B (default 512 x 8 x 64B = 256 KB)
//   - 4-Entry Non-Blocking Out-of-Order MSHRs (hit-under-miss, concurrent fills)
//   - Exact 128-bit Burst Bus Protocol matching vela_bus_xbar / vela_dcache / tb_soc_diff:
//       * 4-beat Read      (we=0, burst=1): DC (IDs 0..7) or IC (ID 8) -> 4 beats, rlast=(b==3)
//       * 1-beat PTW Read  (we=0, burst=0): PTW (ID 9) -> 1 beat at addr[5:4], rlast=1
//       * 4-beat Writeback (we=1, burst=1): DC dirty victim / FENCE.I (posted-write, no rsp ack)
//   - Coherence-Ready MESI (I/S/E/M) + Per-Way L1 Snoop Filter {l1_d_pres, l1_i_pres}
//     + External Snoop/Probe FSM (SNOOP_TO_N / SNOOP_TO_B / SNOOP_COPYBACK -> l1_backinv_o)
//   - DRRIP Replacement Policy (CFG_L2_DRRIP=1: 2b RRPV + 10b Set-Dueling PSEL SRRIP vs BIP,
//     single-cycle exact aging; CFG_L2_DRRIP=0: 7b 8-Way Tree-PLRU)
//   - Best-Offset Hardware Prefetcher (CFG_L2_BOP=1: Michaud HPCA'16, 64-entry RR table,
//     12 candidate offsets, adaptive throttling, strict 4 KiB page & RAM-only guard)
//   - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09)

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_l2cache #(
  parameter int SETS            = 512,  // 512 sets x 8 ways x 64B = 256 KB default (scalable 128KB..1MB)
  parameter int WAYS            = 8,
  parameter int MSHR_NUM        = 4,    // 4 concurrent non-blocking L2 MSHRs
  parameter int LINE_BYTES      = VELA_LINE_BYTES,
  parameter int HIT_LAT         = 4,    // Configurable realistic L2 hit latency (cycles before beat 0)
  parameter bit CFG_L2_DRRIP    = 1'b1, // 1=DRRIP (2b RRPV + Set-Dueling PSEL: SRRIP vs BIP); 0=Tree-PLRU
  parameter bit CFG_L2_BOP      = 1'b1, // 1=Best-Offset Hardware Prefetcher (page-bounded, RAM-only)
  parameter bit CFG_L2_BOP_V2   = 1'b1  // 1=M15 Timely BOP v2 (Fill-Time RR, 16 Offsets/2x Score, 4-PQ, Zero-HOL Promote)
) (
  input  logic                  clk_i,
  input  logic                  rst_ni,

  // Upstream Core Tile Port (from vela_bus_xbar: DC IDs 0..7, IC ID 8, PTW ID 9)
  input  mem_burst_req_t        cpu_req_i,
  output logic                  cpu_req_ready_o,
  output mem_burst_rsp_t        cpu_rsp_o,

  // Downstream Memory / L3 / Coherent Interconnect Port (128-bit 4-beat burst)
  output mem_burst_req_t        mem_req_o,
  input  logic                  mem_req_ready_i,
  input  mem_burst_rsp_t        mem_rsp_i,

  // Coherence-Ready External Snoop / Probe Port (TileLink-C / ACE compatible)
  input  l2_snoop_req_t         snoop_req_i,
  output logic                  snoop_req_ready_o,
  output l2_snoop_rsp_t         snoop_rsp_o,
  output l1_backinv_t           l1_backinv_o,

  // Performance Counters
  output logic [31:0]           cnt_l2_hit_o,
  output logic [31:0]           cnt_l2_miss_o,
  output logic [31:0]           cnt_l2_wb_o,
  output logic [31:0]           cnt_l2_pref_o,
  output logic [31:0]           cnt_l2_pref_hit_o
);

  // ==========================================================================
  // 1. Derived Geometry & Constants
  // ==========================================================================
  localparam int LINE_OFF_W  = $clog2(LINE_BYTES);
  localparam int IDX_W       = (SETS > 1) ? $clog2(SETS) : 1;
  localparam int WAY_W       = (WAYS > 1) ? $clog2(WAYS) : 1;
  localparam int TAG_W       = VELA_PADDR_W - IDX_W - LINE_OFF_W;
  localparam int LINE_ADDR_W = VELA_PADDR_W - LINE_OFF_W;
  localparam int BEATS       = LINE_BYTES / (VELA_BUS_DATA_W / 8);
  localparam int BEAT_W      = (BEATS > 1) ? $clog2(BEATS) : 1;
  localparam int DATA_DEPTH  = SETS * BEATS;
  localparam int DATA_AW     = IDX_W + BEAT_W;
  localparam int MSHR_W      = (MSHR_NUM > 1) ? $clog2(MSHR_NUM) : 1;
  localparam int MSHR_CNT_W  = $clog2(MSHR_NUM + 1);
  localparam logic [BEAT_W-1:0] LAST_BEAT = BEATS[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1};
  localparam logic [3:0]        HIT_LAT_CNT_INIT = (HIT_LAT >= 4) ? (HIT_LAT[3:0] - 4'd2) : 4'd2;

  // BOP Constants (Michaud HPCA'16: V1 64-entry direct RR / 12 offsets; V2 128-entry XOR-hashed RR / 16 offsets / 2x score)
  localparam int BOP_OFF_NUM   = 16;
  localparam int BOP_RR_BITS   = 7;
  localparam int BOP_RR_SIZE   = 128;
  localparam int BOP_RR_TAG_W  = 16;
  localparam int BOP_PQ_DEPTH  = 4;
  localparam int BOP_DEG2_MIN_FREE_INT = (MSHR_NUM >= 6) ? 4 : 3;
  localparam logic [MSHR_CNT_W-1:0] BOP_DEG2_MIN_FREE = BOP_DEG2_MIN_FREE_INT[MSHR_CNT_W-1:0];
  localparam logic [6:0] BOP_MAX_ROUNDS = CFG_L2_BOP_V2 ? 7'd32 : 7'd64;
  localparam logic [4:0] BOP_SCORE_MAX  = CFG_L2_BOP_V2 ? 5'd12 : 5'd20;
  localparam logic [4:0] BOP_SCORE_BAD  = 5'd4;

  // ==========================================================================
  // 2. Helper Functions (Address Decoding, Tree-PLRU, BOP Offset Encoding)
  // ==========================================================================
  function automatic logic is_addr_ram(input logic [VELA_PADDR_W-1:0] pa);
    is_addr_ram = (pa >= SOC_RAM_BASE) && (pa <= SOC_RAM_END);
  endfunction

  function automatic logic is_addr_bootrom(input logic [VELA_PADDR_W-1:0] pa);
    is_addr_bootrom = (pa >= SOC_BOOTROM_BASE) && (pa <= SOC_BOOTROM_END);
  endfunction

  function automatic logic is_ic_id(input logic [3:0] id);
    is_ic_id = (id == 4'd8) || (id == 4'd10) || (id == 4'd11) || (id == 4'd12);
  endfunction

  function automatic logic [6:0] plru_update_8(
    input logic [6:0] cur,
    input logic [2:0] way
  );
    logic [6:0] nxt;
    nxt    = cur;
    nxt[0] = ~way[2];
    if (!way[2]) begin
      nxt[1] = ~way[1];
      if (!way[1]) nxt[3] = ~way[0];
      else         nxt[4] = ~way[0];
    end else begin
      nxt[2] = ~way[1];
      if (!way[1]) nxt[5] = ~way[0];
      else         nxt[6] = ~way[0];
    end
    plru_update_8 = nxt;
  endfunction

  // Sign-magnitude encoding for 16 BOP candidate offsets:
  //   0:+1, 1:+2, 2:+3, 3:+4, 4:+6, 5:+8, 6:-1, 7:-2, 8:-3, 9:-4,
  //   10:+5, 11:+10, 12:+12, 13:+16, 14:-6, 15:-8
  // Returns {is_neg, mag[4:0]}
  function automatic logic [5:0] bop_cand_off(input logic [3:0] idx);
    logic [5:0] res;
    case (idx)
      4'd0:    res = {1'b0, 5'd1};
      4'd1:    res = {1'b0, 5'd2};
      4'd2:    res = {1'b0, 5'd3};
      4'd3:    res = {1'b0, 5'd4};
      4'd4:    res = {1'b0, 5'd6};
      4'd5:    res = {1'b0, 5'd8};
      4'd6:    res = {1'b1, 5'd1};
      4'd7:    res = {1'b1, 5'd2};
      4'd8:    res = {1'b1, 5'd3};
      4'd9:    res = {1'b1, 5'd4};
      4'd10:   res = {1'b0, 5'd5};
      4'd11:   res = {1'b0, 5'd10};
      4'd12:   res = {1'b0, 5'd12};
      4'd13:   res = {1'b0, 5'd16};
      4'd14:   res = {1'b1, 5'd6};
      4'd15:   res = {1'b1, 5'd8};
      default: res = {1'b0, 5'd0};
    endcase
    bop_cand_off = res;
  endfunction

  function automatic logic [LINE_ADDR_W-1:0] line_add_off(
    input logic [LINE_ADDR_W-1:0] base_line,
    input logic                   neg,
    input logic [4:0]             mag
  );
    logic [LINE_ADDR_W-1:0] ext_mag;
    ext_mag = {{(LINE_ADDR_W-5){1'b0}}, mag};
    if (neg) line_add_off = base_line - ext_mag;
    else     line_add_off = base_line + ext_mag;
  endfunction

  function automatic logic line_sub_off_same_page(
    input logic [5:0] line_in_page,
    input logic       neg,
    input logic [4:0] mag
  );
    logic [6:0] sum_in_pg;
    sum_in_pg = {1'b0, line_in_page} + {2'd0, mag};
    if (neg) begin
      line_sub_off_same_page = (line_in_page >= {1'b0, mag});
    end else begin
      line_sub_off_same_page = (sum_in_pg < 7'd64);
    end
  endfunction

  // Bijective XOR-folded 128-entry RR table hash under CFG_L2_BOP_V2 (eliminates power-of-2 multi-stream aliasing!)
  function automatic logic [BOP_RR_BITS-1:0] bop_rr_idx(input logic [19:0] ln_lo);
    if (CFG_L2_BOP_V2) begin
      bop_rr_idx = ln_lo[6:0] ^ ln_lo[13:7] ^ {1'b0, ln_lo[19:14]};
    end else begin
      bop_rr_idx = {1'b0, ln_lo[5:0]};
    end
  endfunction

  function automatic logic [BOP_RR_TAG_W-1:0] bop_rr_tag(input logic [16:0] ln_mid);
    if (CFG_L2_BOP_V2) begin
      bop_rr_tag = ln_mid[16:1];
    end else begin
      bop_rr_tag = ln_mid[15:0];
    end
  endfunction

  function automatic logic is_srrip_leader(input logic [IDX_W-1:0] s);
    if (IDX_W >= 4) is_srrip_leader = (s[3:0] == 4'd0);
    else            is_srrip_leader = (s == {IDX_W{1'b0}});
  endfunction

  function automatic logic is_bip_leader(input logic [IDX_W-1:0] s);
    if (IDX_W >= 4) is_bip_leader = (s[3:0] == 4'd1);
    else            is_bip_leader = (s == {{(IDX_W-1){1'b0}}, 1'b1});
  endfunction

  // ==========================================================================
  // 3. State Encodings & Structs
  // ==========================================================================
  typedef enum logic [2:0] {
    MSHR_FREE    = 3'd0,
    MSHR_WB_WAIT = 3'd1,
    MSHR_WB_BUSY = 3'd2,
    MSHR_RD_REQ  = 3'd3,
    MSHR_RD_WAIT = 3'd4,
    MSHR_INSTALL = 3'd5
  } l2_mshr_state_e;

  typedef struct packed {
    logic [2:0]          state;
    logic [IDX_W-1:0]    set_idx;
    logic [TAG_W-1:0]    tag;
    logic [WAY_W-1:0]    way;
    logic [3:0]          req_id;
    logic                burst;
    logic [BEAT_W-1:0]   qword;
    logic                is_pref;
    logic                is_rfo_wb;
    logic                is_bootrom;
    logic                wb_pending;
    logic [TAG_W-1:0]    wb_tag;
    logic [BEAT_W-1:0]   beat_cnt;
    logic                err;
  } l2_mshr_entry_t;

  typedef enum logic [1:0] {
    S1_NONE   = 2'd0,
    S1_CPU_RD = 2'd1,
    S1_WB_IN  = 2'd2,
    S1_PREF   = 2'd3
  } s1_kind_e;

  typedef enum logic [1:0] {
    EV_IDLE    = 2'd0,
    EV_CAPTURE = 2'd1,
    EV_SEND    = 2'd2
  } ev_state_e;

  typedef enum logic [2:0] {
    SNP_IDLE      = 3'd0,
    SNP_LOOKUP    = 3'd1,
    SNP_RSP_ACK   = 3'd2,
    SNP_DATA_RD   = 3'd3,
    SNP_DATA_SEND = 3'd4
  } snp_state_e;

  // ==========================================================================
  // 4. Registers & Arrays
  // ==========================================================================
  // Resettable packed valid/touched masks (1-cycle instant reset, zero BLKLOOPINIT, lean physical)
  logic [SETS-1:0][WAYS-1:0] valid_q;
  logic [SETS-1:0]           set_touched_q;

  // Unreset per-set metadata arrays (always gated by valid_q / set_touched_q -> zero X-prop)
  logic [WAYS*2-1:0]     mesi_q      [0:SETS-1]; // 2b MESI per way
  logic [WAYS-1:0]       l1_i_pres_q [0:SETS-1]; // L1 I$ snoop filter presence
  logic [WAYS-1:0]       l1_d_pres_q [0:SETS-1]; // L1 D$ snoop filter presence
  logic [WAYS-1:0]       pref_flag_q [0:SETS-1]; // Prefetched line awaiting first demand hit
  logic [WAYS*2-1:0]     rrpv_q      [0:SETS-1]; // 2b DRRIP RRPV per way
  logic [6:0]            plru_q      [0:SETS-1]; // 7b 8-way Tree-PLRU
  logic [WAY_W-1:0]      rr_q        [0:SETS-1]; // Round-robin fallback if WAYS != 8

  // DRRIP Set-Dueling PSEL & BIP counter
  logic [9:0]            psel_q;
  logic [4:0]            bip_cnt_q;

  // S1 Pipeline Registers (shared by CPU Demand Read, WB-In Resolve, BOP Prefetch Check)
  logic                  s1_valid_q;
  s1_kind_e              s1_kind_q;
  logic [VELA_PADDR_W-1:0] s1_paddr_q;
  logic [3:0]            s1_id_q;
  logic                  s1_burst_q;

  // Incoming 4-Beat CPU Writeback Capture & Write-Into-L2 Engine
  logic                  wb_in_active_q;   // Collecting beats 0..3 from cpu_req_i
  logic                  wb_in_pending_q;  // Full 64B collected, waiting for S0->S1 lookup
  logic [VELA_PADDR_W-1:0] wb_in_addr_q;
  logic [BEAT_W-1:0]     wb_in_beat_q;
  logic [63:0]           wb_in_strb_q;
  logic [511:0]          wb_in_data_q;     // Unreset 64B writeback buffer

  logic                  wb_wait_ev_q;     // Waiting for EV_CAPTURE to finish before writing victim way
  logic                  wb_wr_active_q;   // Writing 4 beats of wb_in_data_q into L2 data_mem
  logic                  wb_wr_is_miss_q;  // 1=write tag too, 0=hit merge
  logic [IDX_W-1:0]      wb_wr_set_q;
  logic [WAY_W-1:0]      wb_wr_way_q;
  logic [TAG_W-1:0]      wb_wr_tag_q;
  logic [BEAT_W-1:0]     wb_wr_beat_q;

  // Partial-Writeback RFO strobe tracking (max 1 active partial-WB RFO MSHR)
  logic                  rfo_active_q;
  logic [63:0]           rfo_strb_q;

  // 4-Entry MSHR Table & Unreset 64B Fill Buffers
  l2_mshr_entry_t        mshr_q      [0:MSHR_NUM-1];
  logic [511:0]          mshr_data_q [0:MSHR_NUM-1]; // Unreset
  // Downstream Burst RAM valid/ready stability lock (prevents eviction or lower-MSHR preemption on !ready)
  logic                  mem_rd_lock_q;
  logic [MSHR_W-1:0]     mem_rd_lock_idx_q;

  // MSHR Install Engine (4-beat write into L2 data_mem + tag_mem)
  logic                  inst_active_q;
  logic [MSHR_W-1:0]     inst_mshr_q;
  logic [BEAT_W-1:0]     inst_beat_q;

  // Hit Data Capture Engine & Unified CPU Response Streamer
  logic                  hit_cap_active_q;
  logic [IDX_W-1:0]      hit_cap_set_q;
  logic [WAY_W-1:0]      hit_cap_way_q;
  logic                  hit_cap_burst_q;
  logic [BEAT_W-1:0]     hit_cap_qword_q;
  logic [2:0]            hit_cap_cnt_q;

  logic                  rsp_active_q;
  logic [3:0]            rsp_id_q;
  logic                  rsp_burst_q;
  logic [BEAT_W-1:0]     rsp_qword_q;
  logic [BEAT_W-1:0]     rsp_beat_q;
  logic                  rsp_err_q;
  logic [3:0]            rsp_lat_cnt_q;
  logic [511:0]          rsp_line_q;       // Unreset 64B response buffer

  // Shared Downstream Dirty-Victim Eviction Engine (MSHR or Full-WB Miss)
  ev_state_e             ev_st_q;
  logic                  ev_from_wb_q;
  logic [MSHR_W-1:0]     ev_mshr_q;
  logic [IDX_W-1:0]      ev_set_q;
  logic [WAY_W-1:0]      ev_way_q;
  logic [TAG_W-1:0]      ev_tag_q;
  logic [2:0]            ev_cap_cnt_q;
  logic [BEAT_W-1:0]     ev_beat_q;
  logic [511:0]          ev_buf_q;         // Unreset 64B eviction buffer

  // External Coherence Snoop / Probe FSM
  snp_state_e            snp_st_q;
  logic [1:0]            snp_op_q;
  logic [VELA_PADDR_W-1:0] snp_paddr_q;
  logic [3:0]            snp_id_q;
  logic                  snp_hit_q;
  logic [WAY_W-1:0]      snp_way_q;
  logic [BEAT_W-1:0]     snp_beat_q;
  l1_backinv_t           backinv_q;

  // Best-Offset Prefetcher (BOP / M15 BOP v2) State
  logic [BOP_RR_SIZE-1:0]  bop_rr_valid_q;
  logic [BOP_RR_TAG_W-1:0] bop_rr_tag_q   [0:BOP_RR_SIZE-1]; // Unreset
  logic [4:0]              bop_score_q    [0:BOP_OFF_NUM-1];
  logic [3:0]              bop_test_idx_q;
  logic [6:0]              bop_round_q;
  logic                    bop_best_valid_q;
  logic                    bop_best_neg_q;
  logic [4:0]              bop_best_mag_q;
  logic [4:0]              bop_best_score_q;
  logic [BOP_PQ_DEPTH-1:0] bop_pq_valid_q;
  logic [LINE_ADDR_W-1:0]  bop_pq_line_q  [0:BOP_PQ_DEPTH-1];
  logic [1:0]              bop_pq_head_q;
  logic [1:0]              bop_pq_tail_q;
  logic [2:0]              bop_pq_cnt_q;

  // Performance Counters
  logic [31:0]           cnt_hit_q;
  logic [31:0]           cnt_miss_q;
  logic [31:0]           cnt_wb_q;
  logic [31:0]           cnt_pref_q;
  logic [31:0]           cnt_pref_hit_q;

  assign cnt_l2_hit_o      = cnt_hit_q;
  assign cnt_l2_miss_o     = cnt_miss_q;
  assign cnt_l2_wb_o       = cnt_wb_q;
  assign cnt_l2_pref_o     = cnt_pref_q;
  assign cnt_l2_pref_hit_o = cnt_pref_hit_q;
  assign l1_backinv_o      = backinv_q;

  // ==========================================================================
  // 5. Address Decoding & MSHR / Hazard Scans
  // ==========================================================================
  logic [LINE_ADDR_W-1:0] cpu_req_line_c;
  logic [LINE_ADDR_W-1:0] wb_in_line_c;
  logic [LINE_ADDR_W-1:0] snp_req_line_c;
  logic [LINE_ADDR_W-1:0] ev_line_c;

  assign cpu_req_line_c = cpu_req_i.addr[VELA_PADDR_W-1:LINE_OFF_W];
  assign wb_in_line_c   = wb_in_addr_q[VELA_PADDR_W-1:LINE_OFF_W];
  assign snp_req_line_c = snoop_req_i.paddr[VELA_PADDR_W-1:LINE_OFF_W];
  assign ev_line_c      = {ev_tag_q, ev_set_q};

  logic [IDX_W-1:0]       s1_set_c;
  logic [TAG_W-1:0]       s1_tag_c;
  logic [BEAT_W-1:0]      s1_qword_c;
  logic [LINE_ADDR_W-1:0] s1_line_c;
  logic                   s1_is_ram_c;
  logic                   s1_is_bootrom_c;
  logic                   s1_is_cacheable_c;

  assign s1_set_c          = s1_paddr_q[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign s1_tag_c          = s1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W + IDX_W];
  assign s1_qword_c        = s1_paddr_q[LINE_OFF_W - 1 : 4];
  assign s1_line_c         = s1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign s1_is_ram_c       = is_addr_ram(s1_paddr_q);
  assign s1_is_bootrom_c   = is_addr_bootrom(s1_paddr_q);
  assign s1_is_cacheable_c = s1_is_ram_c || s1_is_bootrom_c;

  logic [IDX_W-1:0]       snp_set_c;
  logic [TAG_W-1:0]       snp_tag_c;
  assign snp_set_c = snp_paddr_q[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign snp_tag_c = snp_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W + IDX_W];

  // Scan MSHRs for free slots, state picks, line hazards, and per-set way reservations
  logic                    any_mshr_free_c;
  logic [MSHR_W-1:0]       free_mshr_idx_c;
  logic [MSHR_CNT_W-1:0]   free_mshr_cnt_c;

  logic                    any_mshr_wb_wait_c;
  logic [MSHR_W-1:0]       wb_wait_mshr_idx_c;
  l2_mshr_entry_t          wb_wait_mshr_c;

  logic                    any_mshr_rd_req_c;
  logic [MSHR_W-1:0]       rd_req_mshr_idx_c;
  l2_mshr_entry_t          rd_req_mshr_c;

  logic                    any_mshr_inst_c;
  logic [MSHR_W-1:0]       inst_pick_idx_c;
  l2_mshr_entry_t          inst_pick_mshr_c;

  l2_mshr_entry_t          inst_cur_mshr_c;
  logic [511:0]            inst_cur_line_c;

  logic                    cpu_line_hazard_c;
  logic                    cpu_other_hazard_c;
  logic                    cpu_pref_match_c;
  logic [MSHR_W-1:0]       cpu_pref_match_idx_c;
  logic                    wb_line_hazard_c;
  logic                    snp_line_hazard_c;
  logic                    pref_line_hazard_c;
  logic [WAYS-1:0]         s1_way_reserved_c;

  logic                    bop_pq_head_v_c;
  logic [LINE_ADDR_W-1:0]  bop_pq_head_line_c;
  assign bop_pq_head_v_c    = (bop_pq_cnt_q != 3'd0);
  assign bop_pq_head_line_c = bop_pq_line_q[bop_pq_head_q];

  always_comb begin
    logic wb_wait_is_dem;
    logic rd_req_is_dem;
    logic inst_pick_is_dem;

    any_mshr_free_c    = 1'b0;
    free_mshr_idx_c    = {MSHR_W{1'b0}};
    free_mshr_cnt_c    = {MSHR_CNT_W{1'b0}};

    any_mshr_wb_wait_c = 1'b0;
    wb_wait_is_dem     = 1'b0;
    wb_wait_mshr_idx_c = {MSHR_W{1'b0}};
    wb_wait_mshr_c     = '0;

    any_mshr_rd_req_c  = 1'b0;
    rd_req_is_dem      = 1'b0;
    rd_req_mshr_idx_c  = {MSHR_W{1'b0}};
    rd_req_mshr_c      = '0;

    any_mshr_inst_c    = 1'b0;
    inst_pick_is_dem   = 1'b0;
    inst_pick_idx_c    = {MSHR_W{1'b0}};
    inst_pick_mshr_c   = '0;

    inst_cur_mshr_c    = '0;
    inst_cur_line_c    = 512'd0;

    cpu_line_hazard_c    = 1'b0;
    cpu_other_hazard_c   = 1'b0;
    cpu_pref_match_c     = 1'b0;
    cpu_pref_match_idx_c = {MSHR_W{1'b0}};
    wb_line_hazard_c     = 1'b0;
    snp_line_hazard_c    = 1'b0;
    pref_line_hazard_c   = 1'b0;
    s1_way_reserved_c    = {WAYS{1'b0}};

    if (ev_st_q != EV_IDLE) begin
      if (ev_line_c == cpu_req_line_c)     begin cpu_line_hazard_c = 1'b1; cpu_other_hazard_c = 1'b1; end
      if (ev_line_c == wb_in_line_c)       wb_line_hazard_c   = 1'b1;
      if (ev_line_c == snp_req_line_c)     snp_line_hazard_c  = 1'b1;
      if (ev_line_c == bop_pq_head_line_c) pref_line_hazard_c = 1'b1;
      if (ev_set_q  == s1_set_c)           s1_way_reserved_c[ev_way_q] = 1'b1;
    end

    if (s1_valid_q && (s1_line_c == cpu_req_line_c)) begin
      cpu_other_hazard_c = 1'b1;
    end
    if (s1_valid_q && (s1_line_c == bop_pq_head_line_c)) begin
      pref_line_hazard_c = 1'b1;
    end
    if (wb_in_pending_q && (wb_in_line_c == cpu_req_line_c)) begin
      cpu_other_hazard_c = 1'b1;
    end
    if (wb_in_pending_q && (wb_in_line_c == bop_pq_head_line_c)) begin
      pref_line_hazard_c = 1'b1;
    end
    if (wb_wr_active_q && ({wb_wr_tag_q, wb_wr_set_q} == cpu_req_line_c)) begin
      cpu_other_hazard_c = 1'b1;
    end

    for (int m = 0; m < MSHR_NUM; m++) begin
      if (mshr_q[m].state == MSHR_FREE) begin
        free_mshr_cnt_c = free_mshr_cnt_c + {{(MSHR_CNT_W-1){1'b0}}, 1'b1};
        if (!any_mshr_free_c) begin
          any_mshr_free_c = 1'b1;
          free_mshr_idx_c = m[MSHR_W-1:0];
        end
      end else begin
        if ({mshr_q[m].tag, mshr_q[m].set_idx} == cpu_req_line_c) begin
          cpu_line_hazard_c = 1'b1;
          if (mshr_q[m].is_pref && !mshr_q[m].is_rfo_wb && (mshr_q[m].state != MSHR_INSTALL)) begin
            if (!cpu_pref_match_c) begin
              cpu_pref_match_c     = 1'b1;
              cpu_pref_match_idx_c = m[MSHR_W-1:0];
            end
          end else begin
            cpu_other_hazard_c = 1'b1;
          end
        end
        if ({mshr_q[m].tag, mshr_q[m].set_idx} == wb_in_line_c)       wb_line_hazard_c   = 1'b1;
        if ({mshr_q[m].tag, mshr_q[m].set_idx} == snp_req_line_c)     snp_line_hazard_c  = 1'b1;
        if ({mshr_q[m].tag, mshr_q[m].set_idx} == bop_pq_head_line_c) pref_line_hazard_c = 1'b1;

        if (mshr_q[m].wb_pending) begin
          if ({mshr_q[m].wb_tag, mshr_q[m].set_idx} == cpu_req_line_c)     begin cpu_line_hazard_c = 1'b1; cpu_other_hazard_c = 1'b1; end
          if ({mshr_q[m].wb_tag, mshr_q[m].set_idx} == wb_in_line_c)       wb_line_hazard_c   = 1'b1;
          if ({mshr_q[m].wb_tag, mshr_q[m].set_idx} == snp_req_line_c)     snp_line_hazard_c  = 1'b1;
          if ({mshr_q[m].wb_tag, mshr_q[m].set_idx} == bop_pq_head_line_c) pref_line_hazard_c = 1'b1;
        end

        if (mshr_q[m].set_idx == s1_set_c) begin
          s1_way_reserved_c[mshr_q[m].way] = 1'b1;
        end
      end

      // Demand-first MSHR arbitration under CFG_L2_BOP_V2 (strictly beats prefetch MSHRs)
      if (mshr_q[m].state == MSHR_WB_WAIT) begin
        if (!any_mshr_wb_wait_c || (CFG_L2_BOP_V2 && !wb_wait_is_dem && !mshr_q[m].is_pref)) begin
          any_mshr_wb_wait_c = 1'b1;
          wb_wait_is_dem     = !mshr_q[m].is_pref;
          wb_wait_mshr_idx_c = m[MSHR_W-1:0];
          wb_wait_mshr_c     = mshr_q[m];
        end
      end

      if (mshr_q[m].state == MSHR_RD_REQ) begin
        if (!any_mshr_rd_req_c || (CFG_L2_BOP_V2 && !rd_req_is_dem && !mshr_q[m].is_pref)) begin
          any_mshr_rd_req_c = 1'b1;
          rd_req_is_dem     = !mshr_q[m].is_pref;
          rd_req_mshr_idx_c = m[MSHR_W-1:0];
          rd_req_mshr_c     = mshr_q[m];
        end
      end

      // Pick installable MSHR (demand reads require !rsp_active_q; demand strictly beats pref/RFO)
      if (mshr_q[m].state == MSHR_INSTALL) begin
        if (mshr_q[m].is_pref || mshr_q[m].is_rfo_wb || !rsp_active_q) begin
          logic is_dem_m;
          is_dem_m = !mshr_q[m].is_pref && !mshr_q[m].is_rfo_wb;
          if (!any_mshr_inst_c || (CFG_L2_BOP_V2 && !inst_pick_is_dem && is_dem_m)) begin
            any_mshr_inst_c  = 1'b1;
            inst_pick_is_dem = is_dem_m;
            inst_pick_idx_c  = m[MSHR_W-1:0];
            inst_pick_mshr_c = mshr_q[m];
          end
        end
      end

      if (inst_mshr_q == m[MSHR_W-1:0]) begin
        inst_cur_mshr_c = mshr_q[m];
        inst_cur_line_c = mshr_data_q[m];
      end
    end
  end

  // ==========================================================================
  // 6. Central Array Arbitration (Guarantees Zero Tag/Data Port Conflicts)
  // ==========================================================================
  logic array_busy_no_s1_c;
  logic array_busy_c;
  logic snp_start_c;
  logic inst_start_c;
  logic ev_start_mshr_c;
  logic wb_s0_start_c;
  logic cpu_rd_s0_start_c;
  logic pref_s0_start_c;
  logic s1_stalled_miss_c;

  // Array is busy whenever any pipeline/install/capture/snoop stage owns tag_mem or data_mem
  assign array_busy_no_s1_c = hit_cap_active_q || inst_active_q ||
                              wb_wait_ev_q || wb_wr_active_q ||
                              (ev_st_q == EV_CAPTURE) || (snp_st_q != SNP_IDLE);
  assign array_busy_c       = s1_valid_q || array_busy_no_s1_c;

  // Strict priority for launching a new array operation when !array_busy_c:
  //   1. External Snoop Probe (unless a multi-beat CPU writeback is mid-burst or pending)
  //   2. MSHR Fill Install (drains completed DRAM refills; allowed under s1_stalled_miss_c!)
  //   3. MSHR Dirty Victim Eviction Capture (unblocks pending MSHR refills; allowed under s1_stalled_miss_c!)
  //   4. Pending CPU Writeback Lookup (wb_in_pending_q)
  //   5. New CPU Demand Read
  //   6. Background BOP Prefetch Tag Check (requires >= 2 free MSHRs)
  assign snp_start_c     = !array_busy_c && snoop_req_i.valid &&
                           !wb_in_active_q && !wb_in_pending_q && !snp_line_hazard_c;

  // wb_s0_start_c / cpu_can_accept_rd_c / pref_s0_start_c require !array_busy_c (=> !s1_valid_q)
  // and yield to any pending MSHR install or eviction (avoids combinational loop through s1_stalled_miss_c).
  logic mshr_drain_pend_c;
  assign mshr_drain_pend_c = (any_mshr_inst_c &&
                              (!rsp_active_q || inst_pick_mshr_c.is_pref || inst_pick_mshr_c.is_rfo_wb)) ||
                             ((ev_st_q == EV_IDLE) && any_mshr_wb_wait_c);

  assign wb_s0_start_c   = !array_busy_c && !snp_start_c && !mshr_drain_pend_c &&
                           wb_in_pending_q && !wb_line_hazard_c;

  // CPU request ready:
  //   - Mid-burst writeback: always ready to finish beats 1..3 immediately!
  //   - New writeback beat 0: ready whenever !wb_in_pending_q && !wb_wait_ev_q && !wb_wr_active_q && !snoop_req_i.valid
  //   - New demand read: ready when array is free (normal S0) OR Zero-HOL Prefetch-to-Demand Promotion!
  logic cpu_can_accept_wb0_c;
  logic cpu_can_accept_rd_c;
  logic cpu_pref_promote_ok_c;
  logic cpu_pref_promote_fire_c;

  assign cpu_can_accept_wb0_c = !wb_in_active_q && !wb_in_pending_q &&
                                !(s1_valid_q && (s1_kind_q == S1_WB_IN)) &&
                                !wb_wait_ev_q && !wb_wr_active_q && !snoop_req_i.valid;

  assign cpu_can_accept_rd_c  = !array_busy_c && !snoop_req_i.valid && !mshr_drain_pend_c &&
                                !wb_in_active_q && !wb_in_pending_q &&
                                !rsp_active_q && !cpu_line_hazard_c;

  assign cpu_pref_promote_ok_c   = CFG_L2_BOP_V2 && !wb_in_active_q && !snoop_req_i.valid &&
                                   (snp_st_q == SNP_IDLE) && cpu_pref_match_c &&
                                   !cpu_other_hazard_c && is_addr_ram(cpu_req_i.addr);

  assign cpu_req_ready_o         = wb_in_active_q ? 1'b1
                                 : (cpu_req_i.we ? cpu_can_accept_wb0_c : (cpu_can_accept_rd_c || cpu_pref_promote_ok_c));

  assign cpu_rd_s0_start_c       = cpu_req_i.valid && !cpu_req_i.we && cpu_can_accept_rd_c;
  assign cpu_pref_promote_fire_c = cpu_req_i.valid && !cpu_req_i.we && cpu_pref_promote_ok_c;

  assign pref_s0_start_c   = CFG_L2_BOP && !array_busy_c && !snoop_req_i.valid &&
                             !mshr_drain_pend_c &&
                             !wb_in_active_q && !wb_in_pending_q &&
                             !(cpu_req_i.valid && !cpu_req_i.we) &&
                             bop_pq_head_v_c && !pref_line_hazard_c &&
                             (free_mshr_cnt_c >= {{(MSHR_CNT_W-2){1'b0}}, 2'd2});

  assign snoop_req_ready_o = snp_start_c;

  // ==========================================================================
  // 7. Per-Way Synchronous 1D Tag & Data Arrays (Unreset for Fast Sim / SRAM)
  // ==========================================================================
  logic [WAYS-1:0][TAG_W-1:0] tag_rdata_c;
  logic [WAYS-1:0][127:0]     data_rdata_c;

  logic                       tag_rd_fire_c;
  logic [IDX_W-1:0]           tag_rd_set_c;
  logic                       inst_tag_wr_fire_c;
  logic                       wb_tag_wr_fire_c;

  assign tag_rd_fire_c      = snp_start_c || wb_s0_start_c || cpu_rd_s0_start_c || pref_s0_start_c;
  assign tag_rd_set_c       = snp_start_c       ? snoop_req_i.paddr[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W]
                            : wb_s0_start_c     ? wb_in_addr_q[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W]
                            : cpu_rd_s0_start_c ? cpu_req_i.addr[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W]
                            : bop_pq_head_line_c[IDX_W-1:0];

  assign inst_tag_wr_fire_c = inst_active_q && (inst_beat_q == LAST_BEAT);
  assign wb_tag_wr_fire_c   = wb_wr_active_q && wb_wr_is_miss_q && (wb_wr_beat_q == LAST_BEAT);

  logic                       hit_cap_rd_fire_c;
  logic [BEAT_W-1:0]          hit_cap_rd_beat_c;
  logic                       ev_cap_rd_fire_c;
  logic                       snp_data_rd_fire_c;
  logic [BEAT_W-1:0]          snp_data_rd_beat_c;

  assign hit_cap_rd_fire_c  = hit_cap_active_q &&
                              (hit_cap_burst_q ? (hit_cap_cnt_q < 3'd4) : (hit_cap_cnt_q == 3'd0));
  assign hit_cap_rd_beat_c  = hit_cap_burst_q ? hit_cap_cnt_q[BEAT_W-1:0] : hit_cap_qword_q;
  assign ev_cap_rd_fire_c   = (ev_st_q == EV_CAPTURE) && (ev_cap_cnt_q < 3'd4);
  assign snp_data_rd_fire_c = (snp_st_q == SNP_DATA_RD) ||
                              ((snp_st_q == SNP_DATA_SEND) && (snp_beat_q != LAST_BEAT));
  assign snp_data_rd_beat_c = (snp_st_q == SNP_DATA_RD)
                              ? {BEAT_W{1'b0}}
                              : (snp_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1});

  logic [127:0] inst_wr_beat_c;
  logic [127:0] wb_wr_beat_data_c;
  logic [15:0]  wb_wr_beat_strb_c;
  assign inst_wr_beat_c    = inst_cur_line_c[{inst_beat_q, 7'b0} +: 128];
  assign wb_wr_beat_data_c = wb_in_data_q[{wb_wr_beat_q, 7'b0} +: 128];
  assign wb_wr_beat_strb_c = wb_in_strb_q[{wb_wr_beat_q, 4'b0} +: 16];

  genvar gw;
  generate
    for (gw = 0; gw < WAYS; gw = gw + 1) begin : gen_l2_ways
      logic [TAG_W-1:0]   tag_mem  [0:SETS-1];
      logic [127:0]       data_mem [0:DATA_DEPTH-1];
      logic [TAG_W-1:0]   tag_q;
      logic [127:0]       data_q;

      logic               way_tag_we;
      logic [IDX_W-1:0]   way_tag_waddr;
      logic [TAG_W-1:0]   way_tag_wdata;

      logic               way_data_en;
      logic               way_data_we;
      logic [DATA_AW-1:0] way_data_addr;
      logic [127:0]       way_data_wdata;
      logic [15:0]        way_data_wstrb;

      always_comb begin
        way_tag_we    = 1'b0;
        way_tag_waddr = {IDX_W{1'b0}};
        way_tag_wdata = {TAG_W{1'b0}};
        if (inst_tag_wr_fire_c && (inst_cur_mshr_c.way == gw[WAY_W-1:0])) begin
          way_tag_we    = 1'b1;
          way_tag_waddr = inst_cur_mshr_c.set_idx;
          way_tag_wdata = inst_cur_mshr_c.tag;
        end else if (wb_tag_wr_fire_c && (wb_wr_way_q == gw[WAY_W-1:0])) begin
          way_tag_we    = 1'b1;
          way_tag_waddr = wb_wr_set_q;
          way_tag_wdata = wb_wr_tag_q;
        end
      end

      always_comb begin
        way_data_en    = 1'b0;
        way_data_we    = 1'b0;
        way_data_addr  = {DATA_AW{1'b0}};
        way_data_wdata = 128'd0;
        way_data_wstrb = 16'h0000;

        if (inst_active_q && (inst_cur_mshr_c.way == gw[WAY_W-1:0])) begin
          way_data_en    = 1'b1;
          way_data_we    = 1'b1;
          way_data_addr  = {inst_cur_mshr_c.set_idx, inst_beat_q};
          way_data_wdata = inst_wr_beat_c;
          way_data_wstrb = 16'hFFFF;
        end else if (wb_wr_active_q && (wb_wr_way_q == gw[WAY_W-1:0])) begin
          way_data_en    = 1'b1;
          way_data_we    = 1'b1;
          way_data_addr  = {wb_wr_set_q, wb_wr_beat_q};
          way_data_wdata = wb_wr_beat_data_c;
          way_data_wstrb = wb_wr_beat_strb_c;
        end else if (hit_cap_rd_fire_c && (hit_cap_way_q == gw[WAY_W-1:0])) begin
          way_data_en    = 1'b1;
          way_data_we    = 1'b0;
          way_data_addr  = {hit_cap_set_q, hit_cap_rd_beat_c};
        end else if (ev_cap_rd_fire_c && (ev_way_q == gw[WAY_W-1:0])) begin
          way_data_en    = 1'b1;
          way_data_we    = 1'b0;
          way_data_addr  = {ev_set_q, ev_cap_cnt_q[BEAT_W-1:0]};
        end else if (snp_data_rd_fire_c && (snp_way_q == gw[WAY_W-1:0])) begin
          way_data_en    = 1'b1;
          way_data_we    = 1'b0;
          way_data_addr  = {snp_set_c, snp_data_rd_beat_c};
        end
      end

      always_ff @(posedge clk_i) begin
        if (way_tag_we) begin
          tag_mem[way_tag_waddr] <= way_tag_wdata;
          if (s1_valid_q && (way_tag_waddr == s1_set_c)) begin
            tag_q <= way_tag_wdata;
          end
        end else if (tag_rd_fire_c) begin
          tag_q <= tag_mem[tag_rd_set_c];
        end
      end

      always_ff @(posedge clk_i) begin
        if (way_data_en) begin
          if (way_data_we) begin
            for (int b = 0; b < 16; b++) begin
              if (way_data_wstrb[b]) begin
                data_mem[way_data_addr][b*8 +: 8] <= way_data_wdata[b*8 +: 8];
              end
            end
          end else begin
            data_q <= data_mem[way_data_addr];
          end
        end
      end

      assign tag_rdata_c[gw]  = tag_q;
      assign data_rdata_c[gw] = data_q;
    end
  endgenerate

  // ==========================================================================
  // 8. S1 Tag Match, Snoop Tag Match & DRRIP / Tree-PLRU Victim Selection
  // ==========================================================================
  logic             s1_hit_c;
  logic [WAY_W-1:0] s1_hit_way_c;
  logic [1:0]       s1_hit_mesi_c;
  logic             s1_hit_pref_c;

  always_comb begin
    logic [1:0] w_mesi;
    s1_hit_c      = 1'b0;
    s1_hit_way_c  = {WAY_W{1'b0}};
    s1_hit_mesi_c = L2_MESI_I;
    s1_hit_pref_c = 1'b0;
    if (s1_valid_q && s1_is_cacheable_c) begin
      for (int w = 0; w < WAYS; w++) begin
        w_mesi = valid_q[s1_set_c][w] ? mesi_q[s1_set_c][w*2 +: 2] : L2_MESI_I;
        if ((w_mesi != L2_MESI_I) && (tag_rdata_c[w] == s1_tag_c)) begin
          s1_hit_c      = 1'b1;
          s1_hit_way_c  = w[WAY_W-1:0];
          s1_hit_mesi_c = w_mesi;
          s1_hit_pref_c = pref_flag_q[s1_set_c][w];
        end
      end
    end
  end

  // Snoop Tag Match (valid in SNP_LOOKUP)
  logic             snp_hit_c;
  logic [WAY_W-1:0] snp_hit_way_c;
  logic [1:0]       snp_hit_mesi_c;
  logic             snp_hit_i_pres_c;
  logic             snp_hit_d_pres_c;

  always_comb begin
    logic [1:0] w_mesi;
    snp_hit_c        = 1'b0;
    snp_hit_way_c    = {WAY_W{1'b0}};
    snp_hit_mesi_c   = L2_MESI_I;
    snp_hit_i_pres_c = 1'b0;
    snp_hit_d_pres_c = 1'b0;
    if (snp_st_q == SNP_LOOKUP) begin
      for (int w = 0; w < WAYS; w++) begin
        w_mesi = valid_q[snp_set_c][w] ? mesi_q[snp_set_c][w*2 +: 2] : L2_MESI_I;
        if ((w_mesi != L2_MESI_I) && (tag_rdata_c[w] == snp_tag_c)) begin
          snp_hit_c        = 1'b1;
          snp_hit_way_c    = w[WAY_W-1:0];
          snp_hit_mesi_c   = w_mesi;
          snp_hit_i_pres_c = l1_i_pres_q[snp_set_c][w];
          snp_hit_d_pres_c = l1_d_pres_q[snp_set_c][w];
        end
      end
    end
  end

  // Victim Selection for S1 Miss (DRRIP single-cycle aging or Tree-PLRU)
  logic             s1_any_way_avail_c;
  logic             s1_found_inv_c;
  logic [WAY_W-1:0] s1_victim_way_c;
  logic             s1_victim_dirty_c;
  logic [TAG_W-1:0] s1_victim_tag_c;
  logic [1:0]       s1_drrip_age_delta_c;

  always_comb begin
    logic             found_inv;
    logic [WAY_W-1:0] inv_way;
    logic             found_rrpv;
    logic [1:0]       max_rrpv;
    logic [WAY_W-1:0] rrpv_way;
    logic [WAY_W-1:0] plru_pref;
    logic             found_unres;
    logic [WAY_W-1:0] unres_way;
    logic [1:0]       w_mesi;
    logic [1:0]       w_rrpv;
    logic [6:0]       p;
    logic [2:0]       pv;
    logic [WAY_W-1:0] cand;

    s1_any_way_avail_c = |(~s1_way_reserved_c);

    // 1. Prefer invalid unreserved way
    found_inv = 1'b0;
    inv_way   = {WAY_W{1'b0}};
    for (int w = 0; w < WAYS; w++) begin
      w_mesi = valid_q[s1_set_c][w] ? mesi_q[s1_set_c][w*2 +: 2] : L2_MESI_I;
      if (!found_inv && (w_mesi == L2_MESI_I) && !s1_way_reserved_c[w]) begin
        found_inv = 1'b1;
        inv_way   = w[WAY_W-1:0];
      end
    end

    // 2. DRRIP: find first unreserved way with max RRPV (exact 1-cycle aging delta = 3 - max_rrpv)
    found_rrpv = 1'b0;
    max_rrpv   = 2'd0;
    rrpv_way   = {WAY_W{1'b0}};
    for (int w = 0; w < WAYS; w++) begin
      w_rrpv = valid_q[s1_set_c][w] ? rrpv_q[s1_set_c][w*2 +: 2] : 2'd3;
      if (!s1_way_reserved_c[w]) begin
        if (!found_rrpv || (w_rrpv > max_rrpv)) begin
          found_rrpv = 1'b1;
          max_rrpv   = w_rrpv;
          rrpv_way   = w[WAY_W-1:0];
        end
      end
    end

    // 3. Tree-PLRU (WAYS==8) or Round-Robin fallback
    p  = set_touched_q[s1_set_c] ? plru_q[s1_set_c] : 7'd0;
    pv = 3'd0;
    if (WAYS == 8) begin
      pv[2]     = p[0];
      pv[1]     = pv[2] ? p[2] : p[1];
      pv[0]     = pv[2] ? (pv[1] ? p[6] : p[5]) : (pv[1] ? p[4] : p[3]);
      plru_pref = pv[WAY_W-1:0];
    end else begin
      plru_pref = set_touched_q[s1_set_c] ? rr_q[s1_set_c] : {WAY_W{1'b0}};
    end

    found_unres = 1'b0;
    unres_way   = plru_pref;
    for (int k = 0; k < WAYS; k++) begin
      cand = plru_pref + k[WAY_W-1:0];
      if (!found_unres && !s1_way_reserved_c[cand]) begin
        found_unres = 1'b1;
        unres_way   = cand;
      end
    end

    s1_found_inv_c       = found_inv;
    s1_drrip_age_delta_c = found_inv ? 2'd0 : (2'd3 - max_rrpv);
    s1_victim_way_c      = found_inv ? inv_way : (CFG_L2_DRRIP ? rrpv_way : unres_way);
    s1_victim_dirty_c    = valid_q[s1_set_c][s1_victim_way_c] &&
                           (mesi_q[s1_set_c][s1_victim_way_c*2 +: 2] == L2_MESI_M);
    s1_victim_tag_c      = tag_rdata_c[s1_victim_way_c];
  end

  // Helper 3-bit way indices for Tree-PLRU update
  logic [2:0] s1_hit_way3_c;
  logic [2:0] inst_way3_c;
  logic [2:0] wb_wr_way3_c;
  always_comb begin
    s1_hit_way3_c = 3'd0;
    inst_way3_c   = 3'd0;
    wb_wr_way3_c  = 3'd0;
    if (WAY_W >= 3) begin
      s1_hit_way3_c = s1_hit_way_c[2:0];
      inst_way3_c   = inst_cur_mshr_c.way[2:0];
      wb_wr_way3_c  = wb_wr_way_q[2:0];
    end else begin
      s1_hit_way3_c[WAY_W-1:0] = s1_hit_way_c;
      inst_way3_c[WAY_W-1:0]   = inst_cur_mshr_c.way;
      wb_wr_way3_c[WAY_W-1:0]  = wb_wr_way_q;
    end
  end

  // ==========================================================================
  // 9. BOP Training, Fill-Time Timely RR Insertion & Candidate Prefetch Queue
  // ==========================================================================
  logic                   bop_s1_train_fire_c;
  logic                   bop_prom_train_fire_c;
  logic                   bop_train_fire_c;
  logic [LINE_ADDR_W-1:0] bop_train_line_c;
  logic [3:0]             bop_test_idx0_c;
  logic [3:0]             bop_test_idx1_c;
  logic [5:0]             bop_cur_cand0_c;
  logic [5:0]             bop_cur_cand1_c;
  logic                   bop_cand0_neg_c;
  logic [4:0]             bop_cand0_mag_c;
  logic                   bop_cand1_neg_c;
  logic [4:0]             bop_cand1_mag_c;
  logic [LINE_ADDR_W-1:0] bop_test_line0_c;
  logic [LINE_ADDR_W-1:0] bop_test_line1_c;
  logic [BOP_RR_BITS-1:0] bop_test_rr_idx0_c;
  logic [BOP_RR_TAG_W-1:0] bop_test_rr_tag0_c;
  logic [BOP_RR_BITS-1:0] bop_test_rr_idx1_c;
  logic [BOP_RR_TAG_W-1:0] bop_test_rr_tag1_c;
  logic                   bop_rr_hit0_c;
  logic                   bop_rr_hit1_c;

  // True Michaud HPCA'16 Delayed Fill-Time RR Table Insertion (CFG_L2_BOP_V2)
  logic                   bop_rr_wr_fire_c;
  logic [LINE_ADDR_W-1:0] bop_rr_wr_line_c;
  logic [LINE_ADDR_W-1:0] inst_fill_line_c;

  // Trigger BOP training on Demand L2 Miss (RAM only) OR First Hit to Prefetched Line
  // (plus Zero-HOL Promotion under CFG_L2_BOP_V2; filters out PTW id=9, keeps D$ and I$)
  logic s1_cpu_rd_miss_alloc_c;
  logic s1_cpu_rd_hit_c;
  logic s1_wb_full_strb_c;
  logic s1_wb_full_miss_alloc_c;
  logic s1_wb_rfo_miss_alloc_c;
  logic s1_pref_alloc_c;
  logic s1_any_victim_alloc_c;
  logic wb_wr_done_c;
  logic inst_done_c;
  logic snp_lookup_hit_c;

  logic s1_can_resolve_c;
  assign s1_can_resolve_c        = s1_valid_q && !inst_active_q && (ev_st_q != EV_CAPTURE);
  assign s1_wb_full_strb_c       = (&wb_in_strb_q);
  assign s1_cpu_rd_hit_c         = s1_can_resolve_c && (s1_kind_q == S1_CPU_RD) && s1_is_cacheable_c && s1_hit_c;
  assign s1_cpu_rd_miss_alloc_c  = s1_can_resolve_c && (s1_kind_q == S1_CPU_RD) && s1_is_cacheable_c &&
                                   !s1_hit_c && any_mshr_free_c && s1_any_way_avail_c;
  assign s1_wb_full_miss_alloc_c = s1_can_resolve_c && (s1_kind_q == S1_WB_IN) && s1_is_ram_c && !s1_hit_c &&
                                   s1_wb_full_strb_c && s1_any_way_avail_c &&
                                   (!s1_victim_dirty_c || (ev_st_q == EV_IDLE));
  assign s1_wb_rfo_miss_alloc_c  = s1_can_resolve_c && (s1_kind_q == S1_WB_IN) && s1_is_ram_c && !s1_hit_c &&
                                   !s1_wb_full_strb_c && any_mshr_free_c && s1_any_way_avail_c && !rfo_active_q;
  assign s1_pref_alloc_c         = CFG_L2_BOP && s1_can_resolve_c && (s1_kind_q == S1_PREF) && s1_is_ram_c &&
                                   !s1_hit_c && (free_mshr_cnt_c >= {{(MSHR_CNT_W-2){1'b0}}, 2'd2}) &&
                                   s1_any_way_avail_c;
  assign s1_any_victim_alloc_c   = s1_cpu_rd_miss_alloc_c || s1_wb_full_miss_alloc_c ||
                                   s1_wb_rfo_miss_alloc_c || s1_pref_alloc_c;

  // Break circular deadlock: when S1 is stalled waiting for an MSHR or unreserved way,
  // allow completed MSHRs to install and dirty-victim evictions to capture & drain!
  assign s1_stalled_miss_c = s1_valid_q && !s1_hit_c && (
                               ((s1_kind_q == S1_CPU_RD) && s1_is_cacheable_c && !(any_mshr_free_c && s1_any_way_avail_c)) ||
                               ((s1_kind_q == S1_WB_IN)  && s1_is_ram_c       && !s1_wb_full_miss_alloc_c && !s1_wb_rfo_miss_alloc_c)
                             );
  assign inst_start_c      = !array_busy_no_s1_c && (!s1_valid_q || s1_stalled_miss_c) &&
                             !snp_start_c && any_mshr_inst_c &&
                             (!rsp_active_q || inst_pick_mshr_c.is_pref || inst_pick_mshr_c.is_rfo_wb);
  assign ev_start_mshr_c   = !array_busy_no_s1_c && (!s1_valid_q || s1_stalled_miss_c) &&
                             !snp_start_c && !any_mshr_inst_c && (ev_st_q == EV_IDLE) && any_mshr_wb_wait_c;
  assign wb_wr_done_c            = wb_wr_active_q && (wb_wr_beat_q == LAST_BEAT);
  assign inst_done_c             = inst_active_q  && (inst_beat_q  == LAST_BEAT);
  assign snp_lookup_hit_c        = (snp_st_q == SNP_LOOKUP) && snp_hit_c && (snp_op_q != SNOOP_NONE);

  assign bop_s1_train_fire_c   = CFG_L2_BOP && s1_is_ram_c &&
                                 (s1_cpu_rd_miss_alloc_c || (s1_cpu_rd_hit_c && s1_hit_pref_c)) &&
                                 (!CFG_L2_BOP_V2 || (s1_id_q != 4'd9));
  assign bop_prom_train_fire_c = CFG_L2_BOP && CFG_L2_BOP_V2 &&
                                 cpu_pref_promote_fire_c && (cpu_req_i.id != 4'd9);
  assign bop_train_fire_c      = bop_s1_train_fire_c || bop_prom_train_fire_c;
  assign bop_train_line_c      = bop_s1_train_fire_c ? s1_line_c : cpu_req_line_c;

  assign inst_fill_line_c      = {inst_cur_mshr_c.tag, inst_cur_mshr_c.set_idx};
  assign bop_rr_wr_fire_c      = CFG_L2_BOP_V2
                               ? (CFG_L2_BOP && inst_done_c && !inst_cur_mshr_c.is_rfo_wb &&
                                  !inst_cur_mshr_c.is_bootrom &&
                                  (inst_cur_mshr_c.is_pref || (inst_cur_mshr_c.req_id != 4'd9)))
                               : (CFG_L2_BOP && bop_train_fire_c);
  assign bop_rr_wr_line_c      = CFG_L2_BOP_V2
                               ? ((inst_cur_mshr_c.is_pref && bop_best_valid_q)
                                  ? line_add_off(inst_fill_line_c, ~bop_best_neg_q, bop_best_mag_q)
                                  : inst_fill_line_c)
                               : bop_train_line_c;

  assign bop_test_idx0_c    = bop_test_idx_q;
  assign bop_test_idx1_c    = bop_test_idx_q | 4'd1;
  assign bop_cur_cand0_c    = bop_cand_off(bop_test_idx0_c);
  assign bop_cur_cand1_c    = bop_cand_off(bop_test_idx1_c);
  assign bop_cand0_neg_c    = bop_cur_cand0_c[5];
  assign bop_cand0_mag_c    = bop_cur_cand0_c[4:0];
  assign bop_cand1_neg_c    = bop_cur_cand1_c[5];
  assign bop_cand1_mag_c    = bop_cur_cand1_c[4:0];
  // Check RR for (cur_line - offset): invert neg bit when subtracting offset
  assign bop_test_line0_c   = line_add_off(bop_train_line_c, ~bop_cand0_neg_c, bop_cand0_mag_c);
  assign bop_test_line1_c   = line_add_off(bop_train_line_c, ~bop_cand1_neg_c, bop_cand1_mag_c);
  assign bop_test_rr_idx0_c = bop_rr_idx(bop_test_line0_c[19:0]);
  assign bop_test_rr_tag0_c = bop_rr_tag(bop_test_line0_c[22:6]);
  assign bop_test_rr_idx1_c = bop_rr_idx(bop_test_line1_c[19:0]);
  assign bop_test_rr_tag1_c = bop_rr_tag(bop_test_line1_c[22:6]);
  assign bop_rr_hit0_c      = bop_rr_valid_q[bop_test_rr_idx0_c]
                            ? (bop_rr_tag_q[bop_test_rr_idx0_c] == bop_test_rr_tag0_c)
                            : 1'b0;
  assign bop_rr_hit1_c      = (CFG_L2_BOP_V2 && bop_rr_valid_q[bop_test_rr_idx1_c])
                            ? (bop_rr_tag_q[bop_test_rr_idx1_c] == bop_test_rr_tag1_c)
                            : 1'b0;

  // Next prefetch target computation (Degree-1 + Adaptive Degree-2, strict 4 KiB page + RAM-only + Dedup)
  logic                   bop_gen_pref_ok_c;
  logic [LINE_ADDR_W-1:0] bop_gen_pref1_line_c;
  logic [VELA_PADDR_W-1:0]  bop_gen_pref1_pa_c;
  logic                   bop_gen_pref2_ok_c;
  logic [LINE_ADDR_W-1:0] bop_gen_pref2_line_c;
  logic [VELA_PADDR_W-1:0]  bop_gen_pref2_pa_c;
  logic                   bop_gen1_dup_c;
  logic                   bop_gen2_dup_c;
  logic                   bop_pq_pop_c;

  assign bop_gen_pref1_line_c = line_add_off(bop_train_line_c, bop_best_neg_q, bop_best_mag_q);
  assign bop_gen_pref1_pa_c   = {bop_gen_pref1_line_c, {LINE_OFF_W{1'b0}}};
  assign bop_gen_pref_ok_c    = bop_train_fire_c && bop_best_valid_q &&
                                line_sub_off_same_page(bop_train_line_c[5:0], bop_best_neg_q, bop_best_mag_q) &&
                                is_addr_ram(bop_gen_pref1_pa_c);

  assign bop_gen_pref2_line_c = line_add_off(bop_gen_pref1_line_c, bop_best_neg_q, bop_best_mag_q);
  assign bop_gen_pref2_pa_c   = {bop_gen_pref2_line_c, {LINE_OFF_W{1'b0}}};
  assign bop_gen_pref2_ok_c   = CFG_L2_BOP_V2 && bop_gen_pref_ok_c &&
                                (bop_best_score_q >= 5'd9) &&
                                (free_mshr_cnt_c >= BOP_DEG2_MIN_FREE) &&
                                line_sub_off_same_page(bop_gen_pref1_line_c[5:0], bop_best_neg_q, bop_best_mag_q) &&
                                is_addr_ram(bop_gen_pref2_pa_c);

  assign bop_pq_pop_c = pref_s0_start_c || (CFG_L2_BOP_V2 && bop_pq_head_v_c && pref_line_hazard_c);

  always_comb begin
    bop_gen1_dup_c = 1'b0;
    bop_gen2_dup_c = 1'b0;
    if (CFG_L2_BOP_V2) begin
      for (int p = 0; p < BOP_PQ_DEPTH; p++) begin
        if (bop_pq_valid_q[p] && !(bop_pq_pop_c && (bop_pq_head_q == p[1:0]))) begin
          if (bop_pq_line_q[p] == bop_gen_pref1_line_c) bop_gen1_dup_c = 1'b1;
          if (bop_pq_line_q[p] == bop_gen_pref2_line_c) bop_gen2_dup_c = 1'b1;
        end
      end
      for (int m = 0; m < MSHR_NUM; m++) begin
        if (mshr_q[m].state != MSHR_FREE) begin
          if ({mshr_q[m].tag, mshr_q[m].set_idx} == bop_gen_pref1_line_c) bop_gen1_dup_c = 1'b1;
          if ({mshr_q[m].tag, mshr_q[m].set_idx} == bop_gen_pref2_line_c) bop_gen2_dup_c = 1'b1;
        end
      end
      if (ev_st_q != EV_IDLE) begin
        if (ev_line_c == bop_gen_pref1_line_c) bop_gen1_dup_c = 1'b1;
        if (ev_line_c == bop_gen_pref2_line_c) bop_gen2_dup_c = 1'b1;
      end
    end
  end

  // ==========================================================================
  // 10. Output Drivers: cpu_rsp_o, mem_req_o, snoop_rsp_o
  // ==========================================================================
  // Upstream CPU Response (glitch-free, strictly uninterrupted 4-beat or 1-beat stream)
  logic rsp_emit_fire_c;
  logic [BEAT_W-1:0] rsp_emit_idx_c;

  assign rsp_emit_fire_c = rsp_active_q && (rsp_lat_cnt_q == 4'd0);
  assign rsp_emit_idx_c  = rsp_burst_q ? rsp_beat_q : rsp_qword_q;

  always_comb begin
    cpu_rsp_o = '0;
    if (rsp_emit_fire_c) begin
      cpu_rsp_o.valid = 1'b1;
      cpu_rsp_o.id    = rsp_id_q;
      cpu_rsp_o.rdata = rsp_err_q ? 128'd0 : rsp_line_q[{rsp_emit_idx_c, 7'b0} +: 128];
      cpu_rsp_o.rlast = rsp_burst_q ? (rsp_beat_q == LAST_BEAT) : 1'b1;
      cpu_rsp_o.err   = rsp_err_q;
    end
  end

  // Downstream Burst RAM Request (valid/ready locked against eviction or lower-MSHR preemption)
  logic               active_rd_v_c;
  logic [MSHR_W-1:0]  active_rd_idx_c;
  l2_mshr_entry_t     active_rd_mshr_c;
  logic [3:0]         rd_req_id_4b_c;
  always_comb begin
    active_rd_v_c    = mem_rd_lock_q ? 1'b1 : any_mshr_rd_req_c;
    active_rd_idx_c  = mem_rd_lock_q ? mem_rd_lock_idx_q : rd_req_mshr_idx_c;
    active_rd_mshr_c = mem_rd_lock_q ? mshr_q[mem_rd_lock_idx_q] : rd_req_mshr_c;
    rd_req_id_4b_c   = 4'd0;
    rd_req_id_4b_c[MSHR_W-1:0] = active_rd_idx_c;
  end

  always_comb begin
    mem_req_o = '0;
    if ((ev_st_q == EV_SEND) && !mem_rd_lock_q) begin
      mem_req_o.valid = 1'b1;
      mem_req_o.we    = 1'b1;
      mem_req_o.burst = 1'b1;
      mem_req_o.id    = 4'd15;
      mem_req_o.addr  = {ev_tag_q, ev_set_q, ev_beat_q, 4'b0000};
      mem_req_o.wdata = ev_buf_q[{ev_beat_q, 7'b0} +: 128];
      mem_req_o.wstrb = 16'hFFFF;
      mem_req_o.wlast = (ev_beat_q == LAST_BEAT);
    end else if (active_rd_v_c) begin
      mem_req_o.valid = 1'b1;
      mem_req_o.we    = 1'b0;
      mem_req_o.burst = 1'b1;
      mem_req_o.id    = rd_req_id_4b_c;
      mem_req_o.addr  = {active_rd_mshr_c.tag, active_rd_mshr_c.set_idx, {LINE_OFF_W{1'b0}}};
      mem_req_o.wdata = {VELA_BUS_DATA_W{1'b0}};
      mem_req_o.wstrb = {VELA_BUS_STRB_W{1'b0}};
      mem_req_o.wlast = 1'b0;
    end
  end

  // External Coherence Snoop Response
  always_comb begin
    snoop_rsp_o = '0;
    if (snp_st_q == SNP_RSP_ACK) begin
      snoop_rsp_o.valid    = 1'b1;
      snoop_rsp_o.id       = snp_id_q;
      snoop_rsp_o.hit      = snp_hit_q;
      snoop_rsp_o.has_data = 1'b0;
      snoop_rsp_o.rdata    = 128'd0;
      snoop_rsp_o.rlast    = 1'b1;
    end else if (snp_st_q == SNP_DATA_SEND) begin
      snoop_rsp_o.valid    = 1'b1;
      snoop_rsp_o.id       = snp_id_q;
      snoop_rsp_o.hit      = 1'b1;
      snoop_rsp_o.has_data = 1'b1;
      snoop_rsp_o.rdata    = data_rdata_c[snp_way_q];
      snoop_rsp_o.rlast    = (snp_beat_q == LAST_BEAT);
    end
  end

  // ==========================================================================
  // 11. Unreset Large Data Buffers (WB-In, Evict-Out, MSHR Fill, Response, BOP RR Tag)
  // ==========================================================================
  always_ff @(posedge clk_i) begin
    // A. Capture incoming CPU writeback beats (4-beat burst or 1-beat write)
    if (cpu_req_i.valid && cpu_req_ready_o && (wb_in_active_q || cpu_req_i.we)) begin
      logic [BEAT_W-1:0] in_b;
      in_b = wb_in_active_q ? wb_in_beat_q : cpu_req_i.addr[LINE_OFF_W-1:4];
      wb_in_data_q[{in_b, 7'b0} +: 128] <= cpu_req_i.wdata;
    end

    // B. Capture 4 beats of dirty victim line during EV_CAPTURE (1-cycle synchronous read)
    if ((ev_st_q == EV_CAPTURE) && (ev_cap_cnt_q >= 3'd1) && (ev_cap_cnt_q <= 3'd4)) begin
      logic [BEAT_W-1:0] cap_b;
      cap_b = ev_cap_cnt_q[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1};
      ev_buf_q[{cap_b, 7'b0} +: 128] <= data_rdata_c[ev_way_q];
    end

    // C. Capture hit read beats into rsp_line_q, OR load entire MSHR fill line on install start
    if (hit_cap_active_q) begin
      if (hit_cap_burst_q) begin
        if ((hit_cap_cnt_q >= 3'd1) && (hit_cap_cnt_q <= 3'd4)) begin
          logic [BEAT_W-1:0] hb;
          hb = hit_cap_cnt_q[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1};
          rsp_line_q[{hb, 7'b0} +: 128] <= data_rdata_c[hit_cap_way_q];
        end
      end else if (hit_cap_cnt_q == 3'd1) begin
        rsp_line_q[{hit_cap_qword_q, 7'b0} +: 128] <= data_rdata_c[hit_cap_way_q];
      end
    end else if (inst_start_c && !inst_pick_mshr_c.is_pref && !inst_pick_mshr_c.is_rfo_wb &&
                 !inst_pick_mshr_c.err) begin
      rsp_line_q <= mshr_data_q[inst_pick_idx_c];
    end

    // D. Copy partial-WB data into MSHR buffer on partial-WB RFO allocation,
    //    and collect downstream mem_rsp_i refill beats (merging RFO partial bytes on the fly)
    if (s1_valid_q && (s1_kind_q == S1_WB_IN) && s1_is_ram_c && !s1_hit_c && !s1_wb_full_strb_c &&
        any_mshr_free_c && s1_any_way_avail_c && !rfo_active_q) begin
      mshr_data_q[free_mshr_idx_c] <= wb_in_data_q;
    end

    if (mem_rsp_i.valid) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if ((mshr_q[m].state == MSHR_RD_WAIT) && (mem_rsp_i.id == m[3:0])) begin
          logic [127:0] merged_beat;
          logic [127:0] rfo_beat;
          logic [15:0]  beat_strb;
          merged_beat = mem_rsp_i.rdata;
          rfo_beat    = mshr_data_q[m][{mshr_q[m].beat_cnt, 7'b0} +: 128];
          if (mshr_q[m].is_rfo_wb) begin
            beat_strb = rfo_strb_q[{mshr_q[m].beat_cnt, 4'b0} +: 16];
            for (int b = 0; b < 16; b++) begin
              if (beat_strb[b]) begin
                merged_beat[b*8 +: 8] = rfo_beat[b*8 +: 8];
              end
            end
          end
          mshr_data_q[m][{mshr_q[m].beat_cnt, 7'b0} +: 128] <= merged_beat;
        end
      end
    end

    // E. BOP RR Table Tag Write (unreset; Delayed Fill-Time under CFG_L2_BOP_V2)
    if (bop_rr_wr_fire_c) begin
      bop_rr_tag_q[bop_rr_idx(bop_rr_wr_line_c[19:0])] <= bop_rr_tag(bop_rr_wr_line_c[22:6]);
    end

    // F. Unreset Per-Set Metadata Arrays (always gated by valid_q / set_touched_q)
    if (s1_cpu_rd_hit_c) begin
      logic use_bip_ph;
      if (is_ic_id(s1_id_q)) begin
        l1_i_pres_q[s1_set_c][s1_hit_way_c] <= 1'b1;
      end else if (s1_id_q[3] == 1'b0) begin
        l1_d_pres_q[s1_set_c][s1_hit_way_c] <= 1'b1;
      end
      if (s1_hit_pref_c) begin
        pref_flag_q[s1_set_c][s1_hit_way_c] <= 1'b0;
      end
      if (CFG_L2_DRRIP) begin
        if (s1_hit_pref_c) begin
          // Prefetch-Aware DRRIP (PACMan): first demand touch of a prefetched line is an insertion,
          // NOT temporal reuse; keep streaming prefetches from polluting RRPV=0 hot lines!
          use_bip_ph = is_bip_leader(s1_set_c) || (!is_srrip_leader(s1_set_c) && psel_q[9]);
          rrpv_q[s1_set_c][s1_hit_way_c*2 +: 2] <= use_bip_ph ? ((bip_cnt_q == 5'd0) ? 2'd2 : 2'd3) : 2'd2;
        end else begin
          rrpv_q[s1_set_c][s1_hit_way_c*2 +: 2] <= 2'd0;
        end
      end else if (WAYS == 8) begin
        plru_q[s1_set_c] <= plru_update_8(set_touched_q[s1_set_c] ? plru_q[s1_set_c] : 7'd0, s1_hit_way3_c);
      end
    end

    if (s1_any_victim_alloc_c) begin
      mesi_q[s1_set_c][s1_victim_way_c*2 +: 2] <= L2_MESI_I;
      l1_i_pres_q[s1_set_c][s1_victim_way_c]   <= 1'b0;
      l1_d_pres_q[s1_set_c][s1_victim_way_c]   <= 1'b0;
      pref_flag_q[s1_set_c][s1_victim_way_c]   <= 1'b0;
      if (CFG_L2_DRRIP && !s1_found_inv_c && (s1_drrip_age_delta_c != 2'd0)) begin
        for (int w = 0; w < WAYS; w++) begin
          if (w[WAY_W-1:0] != s1_victim_way_c) begin
            logic [1:0] cur_r;
            logic [2:0] aged;
            cur_r = valid_q[s1_set_c][w] ? rrpv_q[s1_set_c][w*2 +: 2] : 2'd3;
            aged  = {1'b0, cur_r} + {1'b0, s1_drrip_age_delta_c};
            rrpv_q[s1_set_c][w*2 +: 2] <= (aged > 3'd3) ? 2'd3 : aged[1:0];
          end
        end
      end
    end

    if (wb_wr_done_c) begin
      logic [6:0]       cur_plru_wb;
      logic [WAY_W-1:0] cur_rr_wb;
      logic             use_bip_wb;
      cur_plru_wb = set_touched_q[wb_wr_set_q] ? plru_q[wb_wr_set_q] : 7'd0;
      cur_rr_wb   = set_touched_q[wb_wr_set_q] ? rr_q[wb_wr_set_q]   : {WAY_W{1'b0}};

      mesi_q[wb_wr_set_q][wb_wr_way_q*2 +: 2] <= L2_MESI_M;
      pref_flag_q[wb_wr_set_q][wb_wr_way_q]   <= 1'b0;
      if (wb_wr_is_miss_q) begin
        l1_i_pres_q[wb_wr_set_q][wb_wr_way_q] <= 1'b0;
        l1_d_pres_q[wb_wr_set_q][wb_wr_way_q] <= 1'b0;
      end

      if (CFG_L2_DRRIP) begin
        if (!wb_wr_is_miss_q) begin
          rrpv_q[wb_wr_set_q][wb_wr_way_q*2 +: 2] <= 2'd0;
        end else begin
          use_bip_wb = is_bip_leader(wb_wr_set_q) ||
                       (!is_srrip_leader(wb_wr_set_q) && psel_q[9]);
          if (use_bip_wb) begin
            rrpv_q[wb_wr_set_q][wb_wr_way_q*2 +: 2] <= (bip_cnt_q == 5'd0) ? 2'd2 : 2'd3;
          end else begin
            rrpv_q[wb_wr_set_q][wb_wr_way_q*2 +: 2] <= 2'd2;
          end
        end
      end else if (WAYS == 8) begin
        plru_q[wb_wr_set_q] <= plru_update_8(cur_plru_wb, wb_wr_way3_c);
      end else if (wb_wr_is_miss_q) begin
        rr_q[wb_wr_set_q] <= (cur_rr_wb == (WAYS[WAY_W-1:0] - {{(WAY_W-1){1'b0}}, 1'b1}))
                             ? {WAY_W{1'b0}}
                             : (cur_rr_wb + {{(WAY_W-1){1'b0}}, 1'b1});
      end
    end

    if (inst_done_c) begin
      logic [1:0]       new_mesi;
      logic [1:0]       new_rrpv;
      logic             use_bip;
      logic [6:0]       cur_plru_in;
      logic [WAY_W-1:0] cur_rr_in;
      cur_plru_in = set_touched_q[inst_cur_mshr_c.set_idx] ? plru_q[inst_cur_mshr_c.set_idx] : 7'd0;
      cur_rr_in   = set_touched_q[inst_cur_mshr_c.set_idx] ? rr_q[inst_cur_mshr_c.set_idx]   : {WAY_W{1'b0}};

      new_mesi = inst_cur_mshr_c.is_rfo_wb  ? L2_MESI_M
               : inst_cur_mshr_c.is_bootrom ? L2_MESI_S
               : L2_MESI_E;
      mesi_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way*2 +: 2] <= new_mesi;

      l1_i_pres_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way] <=
        (!inst_cur_mshr_c.is_pref && !inst_cur_mshr_c.is_rfo_wb && is_ic_id(inst_cur_mshr_c.req_id));
      l1_d_pres_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way] <=
        (!inst_cur_mshr_c.is_pref && !inst_cur_mshr_c.is_rfo_wb && (inst_cur_mshr_c.req_id[3] == 1'b0));
      pref_flag_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way] <= inst_cur_mshr_c.is_pref;

      if (CFG_L2_DRRIP) begin
        if (inst_cur_mshr_c.is_pref) begin
          new_rrpv = 2'd3;
        end else begin
          use_bip = is_bip_leader(inst_cur_mshr_c.set_idx) ||
                    (!is_srrip_leader(inst_cur_mshr_c.set_idx) && psel_q[9]);
          new_rrpv = use_bip ? ((bip_cnt_q == 5'd0) ? 2'd2 : 2'd3) : 2'd2;
        end
        rrpv_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way*2 +: 2] <= new_rrpv;
      end else if (WAYS == 8) begin
        if (!inst_cur_mshr_c.is_pref) begin
          plru_q[inst_cur_mshr_c.set_idx] <= plru_update_8(cur_plru_in, inst_way3_c);
        end else if (!set_touched_q[inst_cur_mshr_c.set_idx]) begin
          plru_q[inst_cur_mshr_c.set_idx] <= 7'd0;
        end
      end else begin
        rr_q[inst_cur_mshr_c.set_idx] <=
          (cur_rr_in == (WAYS[WAY_W-1:0] - {{(WAY_W-1){1'b0}}, 1'b1}))
          ? {WAY_W{1'b0}}
          : (cur_rr_in + {{(WAY_W-1){1'b0}}, 1'b1});
      end
    end

    if (snp_lookup_hit_c) begin
      case (snp_op_q)
        SNOOP_TO_N: begin
          mesi_q[snp_set_c][snp_hit_way_c*2 +: 2] <= L2_MESI_I;
          l1_i_pres_q[snp_set_c][snp_hit_way_c]   <= 1'b0;
          l1_d_pres_q[snp_set_c][snp_hit_way_c]   <= 1'b0;
          pref_flag_q[snp_set_c][snp_hit_way_c]   <= 1'b0;
        end
        SNOOP_TO_B: begin
          if ((snp_hit_mesi_c == L2_MESI_M) || (snp_hit_mesi_c == L2_MESI_E)) begin
            mesi_q[snp_set_c][snp_hit_way_c*2 +: 2] <= L2_MESI_S;
          end
          l1_d_pres_q[snp_set_c][snp_hit_way_c] <= 1'b0;
        end
        SNOOP_COPYBACK: begin
          if (snp_hit_mesi_c == L2_MESI_M) begin
            mesi_q[snp_set_c][snp_hit_way_c*2 +: 2] <= L2_MESI_E;
          end
        end
        default: begin end
      endcase
    end
  end

  // ==========================================================================
  // 12. Main Sequential Control Logic
  // ==========================================================================
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_q          <= '0;
      set_touched_q    <= {SETS{1'b0}};
      psel_q           <= 10'd512;
      bip_cnt_q        <= 5'd0;

      s1_valid_q       <= 1'b0;
      s1_kind_q        <= S1_NONE;
      s1_paddr_q       <= {VELA_PADDR_W{1'b0}};
      s1_id_q          <= 4'd0;
      s1_burst_q       <= 1'b0;

      wb_in_active_q    <= 1'b0;
      wb_in_pending_q   <= 1'b0;
      mem_rd_lock_q     <= 1'b0;
      mem_rd_lock_idx_q <= {MSHR_W{1'b0}};
      wb_in_addr_q     <= {VELA_PADDR_W{1'b0}};
      wb_in_beat_q     <= {BEAT_W{1'b0}};
      wb_in_strb_q     <= 64'd0;

      wb_wait_ev_q     <= 1'b0;
      wb_wr_active_q   <= 1'b0;
      wb_wr_is_miss_q  <= 1'b0;
      wb_wr_set_q      <= {IDX_W{1'b0}};
      wb_wr_way_q      <= {WAY_W{1'b0}};
      wb_wr_tag_q      <= {TAG_W{1'b0}};
      wb_wr_beat_q     <= {BEAT_W{1'b0}};

      rfo_active_q     <= 1'b0;
      rfo_strb_q       <= 64'd0;

      for (int m = 0; m < MSHR_NUM; m++) begin
        mshr_q[m] <= '0;
      end

      inst_active_q    <= 1'b0;
      inst_mshr_q      <= {MSHR_W{1'b0}};
      inst_beat_q      <= {BEAT_W{1'b0}};

      hit_cap_active_q <= 1'b0;
      hit_cap_set_q    <= {IDX_W{1'b0}};
      hit_cap_way_q    <= {WAY_W{1'b0}};
      hit_cap_burst_q  <= 1'b0;
      hit_cap_qword_q  <= {BEAT_W{1'b0}};
      hit_cap_cnt_q    <= 3'd0;

      rsp_active_q     <= 1'b0;
      rsp_id_q         <= 4'd0;
      rsp_burst_q      <= 1'b0;
      rsp_qword_q      <= {BEAT_W{1'b0}};
      rsp_beat_q       <= {BEAT_W{1'b0}};
      rsp_err_q        <= 1'b0;
      rsp_lat_cnt_q    <= 4'd0;

      ev_st_q          <= EV_IDLE;
      ev_from_wb_q     <= 1'b0;
      ev_mshr_q        <= {MSHR_W{1'b0}};
      ev_set_q         <= {IDX_W{1'b0}};
      ev_way_q         <= {WAY_W{1'b0}};
      ev_tag_q         <= {TAG_W{1'b0}};
      ev_cap_cnt_q     <= 3'd0;
      ev_beat_q        <= {BEAT_W{1'b0}};

      snp_st_q         <= SNP_IDLE;
      snp_op_q         <= SNOOP_NONE;
      snp_paddr_q      <= {VELA_PADDR_W{1'b0}};
      snp_id_q         <= 4'd0;
      snp_hit_q        <= 1'b0;
      snp_way_q        <= {WAY_W{1'b0}};
      snp_beat_q       <= {BEAT_W{1'b0}};
      backinv_q        <= '0;

      bop_rr_valid_q   <= {BOP_RR_SIZE{1'b0}};
      for (int i = 0; i < BOP_OFF_NUM; i++) begin
        bop_score_q[i] <= 5'd0;
      end
      bop_test_idx_q   <= 4'd0;
      bop_round_q      <= 7'd0;
      bop_best_valid_q <= 1'b0;
      bop_best_neg_q   <= 1'b0;
      bop_best_mag_q   <= 5'd0;
      bop_best_score_q <= 5'd0;
      bop_pq_valid_q   <= {BOP_PQ_DEPTH{1'b0}};
      for (int p = 0; p < BOP_PQ_DEPTH; p++) begin
        bop_pq_line_q[p] <= {LINE_ADDR_W{1'b0}};
      end
      bop_pq_head_q    <= 2'd0;
      bop_pq_tail_q    <= 2'd0;
      bop_pq_cnt_q     <= 3'd0;

      cnt_hit_q        <= 32'd0;
      cnt_miss_q       <= 32'd0;
      cnt_wb_q         <= 32'd0;
      cnt_pref_q       <= 32'd0;
      cnt_pref_hit_q   <= 32'd0;
    end else begin
      // Default: back-invalidation is a 1-cycle pulse
      backinv_q <= '0;

      // ----------------------------------------------------------------------
      // A. Incoming CPU Writeback Collector (4-Beat Burst or 1-Beat Write)
      // ----------------------------------------------------------------------
      if (wb_in_active_q) begin
        if (cpu_req_i.valid) begin
          wb_in_strb_q[{wb_in_beat_q, 4'b0} +: 16] <= cpu_req_i.wstrb;
          if (cpu_req_i.wlast || (wb_in_beat_q == LAST_BEAT)) begin
            wb_in_active_q  <= 1'b0;
            wb_in_pending_q <= is_addr_ram(wb_in_addr_q);
            wb_in_beat_q    <= {BEAT_W{1'b0}};
          end else begin
            wb_in_beat_q <= wb_in_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
          end
        end
      end else if (cpu_req_i.valid && cpu_req_i.we && cpu_can_accept_wb0_c) begin
        logic [BEAT_W-1:0] b0;
        b0 = cpu_req_i.addr[LINE_OFF_W-1:4];
        wb_in_addr_q <= {cpu_req_i.addr[VELA_PADDR_W-1:LINE_OFF_W], {LINE_OFF_W{1'b0}}};
        wb_in_strb_q <= 64'd0;
        wb_in_strb_q[{b0, 4'b0} +: 16] <= cpu_req_i.wstrb;
        if (!cpu_req_i.burst || cpu_req_i.wlast) begin
          wb_in_active_q  <= 1'b0;
          wb_in_pending_q <= is_addr_ram(cpu_req_i.addr);
          wb_in_beat_q    <= {BEAT_W{1'b0}};
        end else begin
          wb_in_active_q <= 1'b1;
          wb_in_beat_q   <= {{(BEAT_W-1){1'b0}}, 1'b1};
        end
      end

      // ----------------------------------------------------------------------
      // B. S0 Launch (Tag Read) -> S1 Pipeline Register
      // ----------------------------------------------------------------------
      if (wb_s0_start_c) begin
        s1_valid_q      <= 1'b1;
        s1_kind_q       <= S1_WB_IN;
        s1_paddr_q      <= wb_in_addr_q;
        s1_id_q         <= 4'd0;
        s1_burst_q      <= 1'b1;
        wb_in_pending_q <= 1'b0;
      end else if (cpu_rd_s0_start_c) begin
        s1_valid_q      <= 1'b1;
        s1_kind_q       <= S1_CPU_RD;
        s1_paddr_q      <= cpu_req_i.addr;
        s1_id_q         <= cpu_req_i.id;
        s1_burst_q      <= cpu_req_i.burst;
      end else if (pref_s0_start_c) begin
        s1_valid_q      <= 1'b1;
        s1_kind_q       <= S1_PREF;
        s1_paddr_q      <= {bop_pq_head_line_c, {LINE_OFF_W{1'b0}}};
        s1_id_q         <= 4'd0;
        s1_burst_q      <= 1'b1;
      end

      // Zero-HOL Prefetch-to-Demand Promotion (CFG_L2_BOP_V2):
      // Convert matching in-flight BOP prefetch MSHR directly into demand read without stalling CPU!
      if (cpu_pref_promote_fire_c) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (cpu_pref_match_idx_c == m[MSHR_W-1:0]) begin
            mshr_q[m].is_pref <= 1'b0;
            mshr_q[m].req_id  <= cpu_req_i.id;
            mshr_q[m].burst   <= cpu_req_i.burst;
            mshr_q[m].qword   <= cpu_req_i.addr[LINE_OFF_W-1:4];
          end
        end
        cnt_hit_q      <= cnt_hit_q + 32'd1;
        cnt_pref_hit_q <= cnt_pref_hit_q + 32'd1;
      end

      // ----------------------------------------------------------------------
      // C. S1 Resolution (Demand Read / WB-In / BOP Prefetch)
      // ----------------------------------------------------------------------
      if (s1_can_resolve_c) begin
        case (s1_kind_q)
          S1_CPU_RD: begin
            if (!s1_is_cacheable_c) begin
              // Uncacheable / out-of-range read error
              s1_valid_q    <= 1'b0;
              rsp_active_q  <= 1'b1;
              rsp_id_q      <= s1_id_q;
              rsp_burst_q   <= s1_burst_q;
              rsp_qword_q   <= s1_qword_c;
              rsp_beat_q    <= {BEAT_W{1'b0}};
              rsp_err_q     <= 1'b1;
              rsp_lat_cnt_q <= 4'd0;
            end else if (s1_hit_c) begin
              // L2 Demand Read HIT
              s1_valid_q <= 1'b0;
              cnt_hit_q  <= cnt_hit_q + 32'd1;

              // First demand hit to a prefetched line -> increment cnt_l2_pref_hit_o & advance BIP counter
              if (s1_hit_pref_c) begin
                cnt_pref_hit_q <= cnt_pref_hit_q + 32'd1;
                if (CFG_L2_DRRIP) begin
                  logic use_bip_ph_c;
                  use_bip_ph_c = is_bip_leader(s1_set_c) || (!is_srrip_leader(s1_set_c) && psel_q[9]);
                  if (use_bip_ph_c) begin
                    bip_cnt_q <= bip_cnt_q + 5'd1;
                  end
                end
              end

              if (!CFG_L2_DRRIP && (WAYS == 8)) begin
                set_touched_q[s1_set_c] <= 1'b1;
              end

              // Launch Data Capture + Hit Latency Countdown Response
              hit_cap_active_q <= 1'b1;
              hit_cap_set_q    <= s1_set_c;
              hit_cap_way_q    <= s1_hit_way_c;
              hit_cap_burst_q  <= s1_burst_q;
              hit_cap_qword_q  <= s1_qword_c;
              hit_cap_cnt_q    <= 3'd0;

              rsp_active_q     <= 1'b1;
              rsp_id_q         <= s1_id_q;
              rsp_burst_q      <= s1_burst_q;
              rsp_qword_q      <= s1_qword_c;
              rsp_beat_q       <= {BEAT_W{1'b0}};
              rsp_err_q        <= 1'b0;
              rsp_lat_cnt_q    <= HIT_LAT_CNT_INIT;
            end else if (any_mshr_free_c && s1_any_way_avail_c) begin
              // L2 Demand Read MISS -> Allocate MSHR
              s1_valid_q <= 1'b0;
              cnt_miss_q <= cnt_miss_q + 32'd1;

              // Invalidate victim slot immediately
              valid_q[s1_set_c][s1_victim_way_c] <= 1'b0;

              // DRRIP Set-Dueling PSEL update
              if (CFG_L2_DRRIP) begin
                if (is_srrip_leader(s1_set_c)) begin
                  if (psel_q != 10'd1023) psel_q <= psel_q + 10'd1;
                end else if (is_bip_leader(s1_set_c)) begin
                  if (psel_q != 10'd0)    psel_q <= psel_q - 10'd1;
                end
              end

              for (int m = 0; m < MSHR_NUM; m++) begin
                if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
                  mshr_q[m].state      <= s1_victim_dirty_c ? MSHR_WB_WAIT : MSHR_RD_REQ;
                  mshr_q[m].set_idx    <= s1_set_c;
                  mshr_q[m].tag        <= s1_tag_c;
                  mshr_q[m].way        <= s1_victim_way_c;
                  mshr_q[m].req_id     <= s1_id_q;
                  mshr_q[m].burst      <= s1_burst_q;
                  mshr_q[m].qword      <= s1_qword_c;
                  mshr_q[m].is_pref    <= 1'b0;
                  mshr_q[m].is_rfo_wb  <= 1'b0;
                  mshr_q[m].is_bootrom <= s1_is_bootrom_c;
                  mshr_q[m].wb_pending <= s1_victim_dirty_c;
                  mshr_q[m].wb_tag     <= s1_victim_tag_c;
                  mshr_q[m].beat_cnt   <= {BEAT_W{1'b0}};
                  mshr_q[m].err        <= 1'b0;
                end
              end
            end
          end

          S1_WB_IN: begin
            if (!s1_is_ram_c) begin
              s1_valid_q <= 1'b0;
            end else if (s1_hit_c) begin
              // Writeback HIT in L2 -> merge bytes into existing way & mark L2_MESI_M
              s1_valid_q      <= 1'b0;
              wb_wr_active_q  <= 1'b1;
              wb_wr_is_miss_q <= 1'b0;
              wb_wr_set_q     <= s1_set_c;
              wb_wr_way_q     <= s1_hit_way_c;
              wb_wr_tag_q     <= s1_tag_c;
              wb_wr_beat_q    <= {BEAT_W{1'b0}};
            end else if (s1_wb_full_strb_c) begin
              // Full-Line 64B Writeback MISS -> directly allocate victim (evicting if dirty)
              if (s1_any_way_avail_c && (!s1_victim_dirty_c || (ev_st_q == EV_IDLE))) begin
                s1_valid_q <= 1'b0;
                valid_q[s1_set_c][s1_victim_way_c] <= 1'b0;

                wb_wr_is_miss_q <= 1'b1;
                wb_wr_set_q     <= s1_set_c;
                wb_wr_way_q     <= s1_victim_way_c;
                wb_wr_tag_q     <= s1_tag_c;
                wb_wr_beat_q    <= {BEAT_W{1'b0}};

                if (s1_victim_dirty_c) begin
                  // Evict dirty victim first via EV_CAPTURE -> EV_SEND, then install WB line
                  ev_st_q      <= EV_CAPTURE;
                  ev_from_wb_q <= 1'b1;
                  ev_mshr_q    <= {MSHR_W{1'b0}};
                  ev_set_q     <= s1_set_c;
                  ev_way_q     <= s1_victim_way_c;
                  ev_tag_q     <= s1_victim_tag_c;
                  ev_cap_cnt_q <= 3'd0;
                  wb_wait_ev_q <= 1'b1;
                end else begin
                  wb_wr_active_q <= 1'b1;
                end
              end
            end else begin
              // Partial-Strobe Writeback MISS -> Read-For-Ownership MSHR
              if (any_mshr_free_c && s1_any_way_avail_c && !rfo_active_q) begin
                s1_valid_q   <= 1'b0;
                rfo_active_q <= 1'b1;
                rfo_strb_q   <= wb_in_strb_q;
                valid_q[s1_set_c][s1_victim_way_c] <= 1'b0;

                for (int m = 0; m < MSHR_NUM; m++) begin
                  if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
                    mshr_q[m].state      <= s1_victim_dirty_c ? MSHR_WB_WAIT : MSHR_RD_REQ;
                    mshr_q[m].set_idx    <= s1_set_c;
                    mshr_q[m].tag        <= s1_tag_c;
                    mshr_q[m].way        <= s1_victim_way_c;
                    mshr_q[m].req_id     <= 4'd0;
                    mshr_q[m].burst      <= 1'b1;
                    mshr_q[m].qword      <= {BEAT_W{1'b0}};
                    mshr_q[m].is_pref    <= 1'b0;
                    mshr_q[m].is_rfo_wb  <= 1'b1;
                    mshr_q[m].is_bootrom <= 1'b0;
                    mshr_q[m].wb_pending <= s1_victim_dirty_c;
                    mshr_q[m].wb_tag     <= s1_victim_tag_c;
                    mshr_q[m].beat_cnt   <= {BEAT_W{1'b0}};
                    mshr_q[m].err        <= 1'b0;
                  end
                end
              end
            end
          end

          S1_PREF: begin
            // Background BOP Prefetch Tag Check
            s1_valid_q <= 1'b0;
            if (CFG_L2_BOP && s1_is_ram_c && !s1_hit_c &&
                (free_mshr_cnt_c >= {{(MSHR_CNT_W-2){1'b0}}, 2'd2}) && s1_any_way_avail_c) begin
              cnt_pref_q <= cnt_pref_q + 32'd1;
              valid_q[s1_set_c][s1_victim_way_c] <= 1'b0;

              for (int m = 0; m < MSHR_NUM; m++) begin
                if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
                  mshr_q[m].state      <= s1_victim_dirty_c ? MSHR_WB_WAIT : MSHR_RD_REQ;
                  mshr_q[m].set_idx    <= s1_set_c;
                  mshr_q[m].tag        <= s1_tag_c;
                  mshr_q[m].way        <= s1_victim_way_c;
                  mshr_q[m].req_id     <= 4'd0;
                  mshr_q[m].burst      <= 1'b1;
                  mshr_q[m].qword      <= {BEAT_W{1'b0}};
                  mshr_q[m].is_pref    <= 1'b1;
                  mshr_q[m].is_rfo_wb  <= 1'b0;
                  mshr_q[m].is_bootrom <= 1'b0;
                  mshr_q[m].wb_pending <= s1_victim_dirty_c;
                  mshr_q[m].wb_tag     <= s1_victim_tag_c;
                  mshr_q[m].beat_cnt   <= {BEAT_W{1'b0}};
                  mshr_q[m].err        <= 1'b0;
                end
              end
            end
          end

          default: s1_valid_q <= 1'b0;
        endcase
      end

      // ----------------------------------------------------------------------
      // D. Writeback-In 4-Beat Data/Tag Write Engine
      // ----------------------------------------------------------------------
      if (wb_wr_active_q) begin
        if (wb_wr_beat_q == LAST_BEAT) begin
          wb_wr_active_q <= 1'b0;
          wb_wr_beat_q   <= {BEAT_W{1'b0}};
          valid_q[wb_wr_set_q][wb_wr_way_q] <= 1'b1;
          set_touched_q[wb_wr_set_q]        <= 1'b1;

          if (CFG_L2_DRRIP && wb_wr_is_miss_q) begin
            logic use_bip_wb;
            use_bip_wb = is_bip_leader(wb_wr_set_q) ||
                         (!is_srrip_leader(wb_wr_set_q) && psel_q[9]);
            if (use_bip_wb) begin
              bip_cnt_q <= bip_cnt_q + 5'd1;
            end
          end
        end else begin
          wb_wr_beat_q <= wb_wr_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
        end
      end

      // ----------------------------------------------------------------------
      // E. Hit Data Capture & Unified CPU Response Streamer
      // ----------------------------------------------------------------------
      if (hit_cap_active_q) begin
        if (hit_cap_burst_q) begin
          if (hit_cap_cnt_q == 3'd4) begin
            hit_cap_active_q <= 1'b0;
            hit_cap_cnt_q    <= 3'd0;
          end else begin
            hit_cap_cnt_q <= hit_cap_cnt_q + 3'd1;
          end
        end else begin
          if (hit_cap_cnt_q == 3'd1) begin
            hit_cap_active_q <= 1'b0;
            hit_cap_cnt_q    <= 3'd0;
          end else begin
            hit_cap_cnt_q <= hit_cap_cnt_q + 3'd1;
          end
        end
      end

      if (rsp_active_q) begin
        if (rsp_lat_cnt_q != 4'd0) begin
          rsp_lat_cnt_q <= rsp_lat_cnt_q - 4'd1;
        end else if (!rsp_burst_q || (rsp_beat_q == LAST_BEAT)) begin
          rsp_active_q <= 1'b0;
          rsp_beat_q   <= {BEAT_W{1'b0}};
        end else begin
          rsp_beat_q <= rsp_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
        end
      end

      // ----------------------------------------------------------------------
      // F. Downstream Burst RAM Issue & Out-of-Order Beat Collection
      // ----------------------------------------------------------------------
      if (mem_rd_lock_q) begin
        if (mem_req_ready_i) begin
          mem_rd_lock_q <= 1'b0;
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (mem_rd_lock_idx_q == m[MSHR_W-1:0]) begin
              mshr_q[m].state    <= MSHR_RD_WAIT;
              mshr_q[m].beat_cnt <= {BEAT_W{1'b0}};
            end
          end
        end
      end else if ((ev_st_q != EV_SEND) && any_mshr_rd_req_c) begin
        if (mem_req_ready_i) begin
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (rd_req_mshr_idx_c == m[MSHR_W-1:0]) begin
              mshr_q[m].state    <= MSHR_RD_WAIT;
              mshr_q[m].beat_cnt <= {BEAT_W{1'b0}};
            end
          end
        end else begin
          mem_rd_lock_q     <= 1'b1;
          mem_rd_lock_idx_q <= rd_req_mshr_idx_c;
        end
      end

      if (mem_rsp_i.valid) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if ((mshr_q[m].state == MSHR_RD_WAIT) && (mem_rsp_i.id == m[3:0])) begin
            if (mem_rsp_i.err) begin
              mshr_q[m].err <= 1'b1;
            end
            if (mem_rsp_i.rlast || (mshr_q[m].beat_cnt == LAST_BEAT)) begin
              mshr_q[m].state    <= MSHR_INSTALL;
              mshr_q[m].beat_cnt <= {BEAT_W{1'b0}};
            end else begin
              mshr_q[m].beat_cnt <= mshr_q[m].beat_cnt + {{(BEAT_W-1){1'b0}}, 1'b1};
            end
          end
        end
      end

      // ----------------------------------------------------------------------
      // G. MSHR Fill Install Engine (4-Beat Write + Simultaneous CPU Response)
      // ----------------------------------------------------------------------
      if (inst_active_q) begin
        if (inst_beat_q == LAST_BEAT) begin
          valid_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way] <= 1'b1;
          set_touched_q[inst_cur_mshr_c.set_idx]                <= 1'b1;

          if (CFG_L2_DRRIP && !inst_cur_mshr_c.is_pref) begin
            logic use_bip;
            use_bip = is_bip_leader(inst_cur_mshr_c.set_idx) ||
                      (!is_srrip_leader(inst_cur_mshr_c.set_idx) && psel_q[9]);
            if (use_bip) begin
              bip_cnt_q <= bip_cnt_q + 5'd1;
            end
          end

          if (inst_cur_mshr_c.is_rfo_wb) begin
            rfo_active_q <= 1'b0;
          end

          for (int m = 0; m < MSHR_NUM; m++) begin
            if (inst_mshr_q == m[MSHR_W-1:0]) begin
              mshr_q[m].state <= MSHR_FREE;
            end
          end
          inst_active_q <= 1'b0;
          inst_beat_q   <= {BEAT_W{1'b0}};
        end else begin
          inst_beat_q <= inst_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
        end
      end else if (inst_start_c) begin
        if (inst_pick_mshr_c.err) begin
          // Refill error: do not install corrupted line, free MSHR, return error to demand CPU req
          if (!inst_pick_mshr_c.is_pref && !inst_pick_mshr_c.is_rfo_wb) begin
            rsp_active_q  <= 1'b1;
            rsp_id_q      <= inst_pick_mshr_c.req_id;
            rsp_burst_q   <= inst_pick_mshr_c.burst;
            rsp_qword_q   <= inst_pick_mshr_c.qword;
            rsp_beat_q    <= {BEAT_W{1'b0}};
            rsp_err_q     <= 1'b1;
            rsp_lat_cnt_q <= 4'd0;
          end
          if (inst_pick_mshr_c.is_rfo_wb) begin
            rfo_active_q <= 1'b0;
          end
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (inst_pick_idx_c == m[MSHR_W-1:0]) begin
              mshr_q[m].state <= MSHR_FREE;
            end
          end
        end else begin
          inst_active_q <= 1'b1;
          inst_mshr_q   <= inst_pick_idx_c;
          inst_beat_q   <= {BEAT_W{1'b0}};
          if (!inst_pick_mshr_c.is_pref && !inst_pick_mshr_c.is_rfo_wb) begin
            rsp_active_q  <= 1'b1;
            rsp_id_q      <= inst_pick_mshr_c.req_id;
            rsp_burst_q   <= inst_pick_mshr_c.burst;
            rsp_qword_q   <= inst_pick_mshr_c.qword;
            rsp_beat_q    <= {BEAT_W{1'b0}};
            rsp_err_q     <= 1'b0;
            rsp_lat_cnt_q <= 4'd0;
          end
        end
      end

      // ----------------------------------------------------------------------
      // H. Shared Downstream Dirty-Victim Eviction Engine
      // ----------------------------------------------------------------------
      case (ev_st_q)
        EV_IDLE: begin
          if (ev_start_mshr_c) begin
            ev_st_q      <= EV_CAPTURE;
            ev_from_wb_q <= 1'b0;
            ev_mshr_q    <= wb_wait_mshr_idx_c;
            ev_set_q     <= wb_wait_mshr_c.set_idx;
            ev_way_q     <= wb_wait_mshr_c.way;
            ev_tag_q     <= wb_wait_mshr_c.wb_tag;
            ev_cap_cnt_q <= 3'd0;
            for (int m = 0; m < MSHR_NUM; m++) begin
              if (wb_wait_mshr_idx_c == m[MSHR_W-1:0]) begin
                mshr_q[m].state <= MSHR_WB_BUSY;
              end
            end
          end
        end

        EV_CAPTURE: begin
          if (ev_cap_cnt_q == 3'd4) begin
            ev_st_q   <= EV_SEND;
            ev_beat_q <= {BEAT_W{1'b0}};
            cnt_wb_q  <= cnt_wb_q + 32'd1;
            if (ev_from_wb_q && wb_wait_ev_q) begin
              wb_wait_ev_q   <= 1'b0;
              wb_wr_active_q <= 1'b1;
            end
          end else begin
            ev_cap_cnt_q <= ev_cap_cnt_q + 3'd1;
          end
        end

        EV_SEND: begin
          if (mem_req_ready_i && !mem_rd_lock_q) begin
            if (ev_beat_q == LAST_BEAT) begin
              ev_st_q   <= EV_IDLE;
              ev_beat_q <= {BEAT_W{1'b0}};
              if (!ev_from_wb_q) begin
                for (int m = 0; m < MSHR_NUM; m++) begin
                  if (ev_mshr_q == m[MSHR_W-1:0]) begin
                    mshr_q[m].wb_pending <= 1'b0;
                    mshr_q[m].state      <= MSHR_RD_REQ;
                  end
                end
              end
            end else begin
              ev_beat_q <= ev_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
            end
          end
        end

        default: ev_st_q <= EV_IDLE;
      endcase

      // ----------------------------------------------------------------------
      // I. Coherence-Ready External Snoop / Probe FSM
      // ----------------------------------------------------------------------
      case (snp_st_q)
        SNP_IDLE: begin
          if (snp_start_c) begin
            snp_st_q    <= SNP_LOOKUP;
            snp_op_q    <= snoop_req_i.op;
            snp_paddr_q <= {snoop_req_i.paddr[VELA_PADDR_W-1:LINE_OFF_W], {LINE_OFF_W{1'b0}}};
            snp_id_q    <= snoop_req_i.id;
            snp_hit_q   <= 1'b0;
            snp_way_q   <= {WAY_W{1'b0}};
            snp_beat_q  <= {BEAT_W{1'b0}};
          end
        end

        SNP_LOOKUP: begin
          if (!snp_hit_c || (snp_op_q == SNOOP_NONE)) begin
            // Snoop MISS -> 1-beat ack, ZERO L1 back-invalidation (snoop filter saves L1 tag BW!)
            snp_hit_q <= 1'b0;
            snp_st_q  <= SNP_RSP_ACK;
          end else begin
            logic is_dirty;
            is_dirty  = (snp_hit_mesi_c == L2_MESI_M);
            snp_hit_q <= 1'b1;
            snp_way_q <= snp_hit_way_c;

            case (snp_op_q)
              SNOOP_TO_N: begin
                valid_q[snp_set_c][snp_hit_way_c] <= 1'b0;
                if (snp_hit_i_pres_c || snp_hit_d_pres_c) begin
                  backinv_q.valid  <= 1'b1;
                  backinv_q.inv_ic <= snp_hit_i_pres_c;
                  backinv_q.inv_dc <= snp_hit_d_pres_c;
                  backinv_q.paddr  <= snp_paddr_q;
                end
              end

              SNOOP_TO_B: begin
                if (snp_hit_d_pres_c) begin
                  backinv_q.valid  <= 1'b1;
                  backinv_q.inv_ic <= 1'b0;
                  backinv_q.inv_dc <= 1'b1;
                  backinv_q.paddr  <= snp_paddr_q;
                end
              end

              SNOOP_COPYBACK: begin
                // MESI M -> E handled in unreset metadata block; no L1 back-invalidation
              end

              default: begin end
            endcase

            if (is_dirty) begin
              snp_st_q   <= SNP_DATA_RD;
              snp_beat_q <= {BEAT_W{1'b0}};
            end else begin
              snp_st_q   <= SNP_RSP_ACK;
            end
          end
        end

        SNP_RSP_ACK: begin
          snp_st_q <= SNP_IDLE;
        end

        SNP_DATA_RD: begin
          snp_st_q   <= SNP_DATA_SEND;
          snp_beat_q <= {BEAT_W{1'b0}};
        end

        SNP_DATA_SEND: begin
          if (snp_beat_q == LAST_BEAT) begin
            snp_st_q   <= SNP_IDLE;
            snp_beat_q <= {BEAT_W{1'b0}};
          end else begin
            snp_beat_q <= snp_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
          end
        end

        default: snp_st_q <= SNP_IDLE;
      endcase

      // ----------------------------------------------------------------------
      // J. Best-Offset Hardware Prefetcher (BOP / M15 Timely BOP v2)
      // ----------------------------------------------------------------------
      // 1. RR Table Valid Write (Fill-Time under CFG_L2_BOP_V2; Train-Time under V1)
      if (bop_rr_wr_fire_c) begin
        bop_rr_valid_q[bop_rr_idx(bop_rr_wr_line_c[19:0])] <= 1'b1;
      end

      // 2. Parallel 2-Offset Scoring & Adaptive Offset Selection
      if (CFG_L2_BOP && bop_train_fire_c) begin
        logic [4:0] cur_sc0_next;
        logic [4:0] cur_sc1_next;
        logic       hit_max_sc;
        logic       end_of_round;
        logic       end_of_phase;
        logic [4:0] max_sc;
        logic [3:0] max_idx;
        logic [5:0] best_enc;

        cur_sc0_next = bop_score_q[bop_test_idx0_c] + (bop_rr_hit0_c ? 5'd1 : 5'd0);
        cur_sc1_next = bop_score_q[bop_test_idx1_c] + (bop_rr_hit1_c ? 5'd1 : 5'd0);
        hit_max_sc   = (bop_rr_hit0_c && (cur_sc0_next >= BOP_SCORE_MAX)) ||
                       (CFG_L2_BOP_V2 && bop_rr_hit1_c && (cur_sc1_next >= BOP_SCORE_MAX));
        end_of_round = CFG_L2_BOP_V2 ? (bop_test_idx_q == 4'd14) : (bop_test_idx_q == 4'd11);
        end_of_phase = hit_max_sc || (end_of_round && ((bop_round_q + 7'd1) >= BOP_MAX_ROUNDS));

        if (end_of_phase) begin
          // Pick highest-scoring offset (with cur_sc0_next/cur_sc1_next accounted for)
          max_sc  = 5'd0;
          max_idx = 4'd0;
          for (int i = 0; i < BOP_OFF_NUM; i++) begin
            logic [4:0] sc_i;
            if (CFG_L2_BOP_V2 || (i < 12)) begin
              if (i[3:0] == bop_test_idx0_c) begin
                sc_i = cur_sc0_next;
              end else if (CFG_L2_BOP_V2 && (i[3:0] == bop_test_idx1_c)) begin
                sc_i = cur_sc1_next;
              end else begin
                sc_i = bop_score_q[i];
              end
              if (sc_i > max_sc) begin
                max_sc  = sc_i;
                max_idx = i[3:0];
              end
            end
            bop_score_q[i] <= 5'd0;
          end

          best_enc = bop_cand_off(max_idx);
          if (max_sc >= BOP_SCORE_BAD) begin
            bop_best_valid_q <= 1'b1;
            bop_best_neg_q   <= best_enc[5];
            bop_best_mag_q   <= best_enc[4:0];
            bop_best_score_q <= max_sc;
          end else begin
            // Adaptive bad-prefetch throttling: disable prefetcher when max_sc < 4
            bop_best_valid_q <= 1'b0;
            bop_best_neg_q   <= 1'b0;
            bop_best_mag_q   <= 5'd0;
            bop_best_score_q <= 5'd0;
          end

          bop_test_idx_q <= 4'd0;
          bop_round_q    <= 7'd0;
        end else begin
          if (bop_rr_hit0_c) begin
            bop_score_q[bop_test_idx0_c] <= cur_sc0_next;
          end
          if (CFG_L2_BOP_V2 && bop_rr_hit1_c) begin
            bop_score_q[bop_test_idx1_c] <= cur_sc1_next;
          end
          if (end_of_round) begin
            bop_test_idx_q <= 4'd0;
            bop_round_q    <= bop_round_q + 7'd1;
          end else begin
            bop_test_idx_q <= bop_test_idx_q + (CFG_L2_BOP_V2 ? 4'd2 : 4'd1);
          end
        end
      end

      // 3. 4-Entry Deduplicated L2 Prefetch Queue (Pop on S0 Launch or Auto-Drop; Push Deg-1/Deg-2)
      if (CFG_L2_BOP) begin
        if (CFG_L2_BOP_V2) begin
          logic [2:0] cnt_after_pop;
          logic       push1_ok;
          logic       push2_ok;
          logic [1:0] tail0;
          logic [1:0] tail1;

          cnt_after_pop = bop_pq_cnt_q - {2'd0, bop_pq_pop_c};
          if (bop_pq_pop_c) begin
            bop_pq_valid_q[bop_pq_head_q] <= 1'b0;
            bop_pq_head_q                 <= bop_pq_head_q + 2'd1;
          end

          push1_ok = bop_gen_pref_ok_c && !bop_gen1_dup_c && (cnt_after_pop < 3'd4);
          push2_ok = bop_gen_pref2_ok_c && !bop_gen2_dup_c &&
                     ((cnt_after_pop + {2'd0, push1_ok}) < 3'd4);
          tail0    = bop_pq_tail_q;
          tail1    = bop_pq_tail_q + {1'b0, push1_ok};

          if (push1_ok) begin
            bop_pq_valid_q[tail0] <= 1'b1;
            bop_pq_line_q[tail0]  <= bop_gen_pref1_line_c;
          end
          if (push2_ok) begin
            bop_pq_valid_q[tail1] <= 1'b1;
            bop_pq_line_q[tail1]  <= bop_gen_pref2_line_c;
          end
          if (push1_ok || push2_ok) begin
            bop_pq_tail_q <= bop_pq_tail_q + {1'b0, push1_ok} + {1'b0, push2_ok};
          end
          if (bop_pq_pop_c || push1_ok || push2_ok) begin
            bop_pq_cnt_q <= cnt_after_pop + {2'd0, push1_ok} + {2'd0, push2_ok};
          end
        end else begin
          // Legacy V1 1-entry overwrite buffer
          if (pref_s0_start_c) begin
            bop_pq_valid_q[0] <= 1'b0;
            bop_pq_cnt_q      <= 3'd0;
          end
          if (bop_gen_pref_ok_c) begin
            bop_pq_valid_q[0] <= 1'b1;
            bop_pq_line_q[0]  <= bop_gen_pref1_line_c;
            bop_pq_head_q     <= 2'd0;
            bop_pq_tail_q     <= 2'd1;
            bop_pq_cnt_q      <= 3'd1;
          end
        end
      end
    end
  end

  wire unused_l2_ok = (^cpu_req_i.addr[3:0]) ^ (^s1_paddr_q[3:0]) ^ (^snoop_req_i.paddr[5:0]) ^
                      (^snp_paddr_q[5:0]) ^ (^wb_in_addr_q[5:0]) ^ (^s1_hit_mesi_c) ^
                      (^wb_wait_mshr_c) ^ (^rd_req_mshr_c) ^ (^active_rd_mshr_c) ^ (^inst_pick_mshr_c) ^ (^inst_cur_mshr_c) ^
                      (^bop_test_line0_c[LINE_ADDR_W-1:BOP_RR_BITS+BOP_RR_TAG_W]) ^
                      (^bop_test_line1_c[LINE_ADDR_W-1:BOP_RR_BITS+BOP_RR_TAG_W]) ^
                      (^bop_rr_wr_line_c[LINE_ADDR_W-1:BOP_RR_BITS+BOP_RR_TAG_W]);
endmodule

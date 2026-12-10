// SPDX-License-Identifier: MIT
// Vela-RV64 64 KB 8-Way True VIPT Non-Blocking 4-MSHR CWF L1 Instruction Cache (M15)
// - True VIPT 128 Sets x 8 Ways x 64B: S0 uses VA[12:6] + full 28-bit PA[39:12] physical tag
// - 1-cycle hit latency, 1-fetch/cycle back-to-back hit throughput, zero-extra-SRAM 2-bank unaligned 16B fetch
// - M15 True Decoupled FDIP v2 + 4-MSHR Non-Blocking Cache-Fill Architecture:
//     * 4 concurrent I$ MSHRs (slots 0..3 -> Bus IDs 8, 10, 11, 12):
//       1 slot strictly reserved for Demand Fetch, up to 3 concurrent FDIP prefetches (4x Instruction MLP)
//     * Critical-Word-First (CWF) early wakeup: delivers 128-bit (aligned or unaligned) fetch block
//       on the exact beat required (2-3 cycles lower L1I miss penalty) while background beats drain
//     * 2-cycle parallel Even+Odd bank direct L1I installation (both demand & FDIP prefetches fill L1I directly)
//     * Real L1I Tag Deduplication: probes actual 8-way tag_mem on idle S0 cycles or zero-bubble IBuf-slack
//       steals (backed by 32-entry hot-line filter) -> eliminates blind-fire L2 traffic on hot loops
//     * MSHR Hit-Merge & Buffer-Hit Bypass: demand hits on in-flight/installing FDIP prefetches merge cleanly
//     * Flush cancels all unissued IM_RD_REQ slots immediately to eliminate wrong-path bus traffic
//     * Dual-color L2 snoop-filter back-invalidate & clean FENCE.I invalidation
// - clean Clean (Verilator 4.028 -Wall, Verilator -> Verilator, simulation 2018.09)

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_icache #(
  parameter int SETS                = VELA_ICACHE_SETS,
  parameter int WAYS                = VELA_ICACHE_WAYS,
  parameter int LINE_BYTES          = VELA_LINE_BYTES,
  parameter bit CFG_ICACHE_PREF     = 1'b0,
  parameter bit CFG_ICACHE_FDIP     = 1'b1,
  parameter bit CFG_FDIP_V2         = 1'b1,
  parameter bit CFG_UNALIGNED_FETCH = 1'b1,
  parameter int MSHR_NUM            = 4
) (
  input  logic                      clk_i,
  input  logic                      rst_ni,
  input  logic                      flush_i,
  input  logic                      fencei_valid_i,

  // CPU Demand Fetch Request (True VIPT: VA[12:4] set/qword + PA[39:12] tag)
  input  logic                      req_valid_i,
  input  logic [VELA_XLEN-1:0]        req_vaddr_i,
  input  logic [VELA_PADDR_W-1:0]     req_paddr_i,
  output logic                      req_ready_o,

  // CPU Demand Fetch Response (128-bit quadword, aligned or unaligned)
  output logic                      rsp_valid_o,
  output logic [127:0]              rsp_data_o,
  output logic                      rsp_err_o,

  // FDIP v2 Lookahead Prefetch Port (I-TLB Port-1 translated & X-perm checked in core)
  input  logic                      fdip_pref_valid_i,
  input  logic [VELA_PADDR_W-1:0]     fdip_pref_paddr_i,
  input  logic                      fdip_pref_va_color_i,
  input  logic                      fdip_can_steal_i,
  output logic                      fdip_pop_o,

  // Coherence-Ready L2 Snoop-Filter Back-Invalidate Hook
  input  logic                      backinv_valid_i,
  input  logic [VELA_PADDR_W-1:0]     backinv_paddr_i,

  // 128-bit 4-Beat Burst Refill Port (4 concurrent IDs 0..3 -> xbar maps to 8,10,11,12)
  output mem_burst_req_t            mem_req_o,
  input  logic                      mem_req_ready_i,
  input  mem_burst_rsp_t            mem_rsp_i,

  // Performance Counters
  output logic [31:0]               cnt_hit_o,
  output logic [31:0]               cnt_miss_o,
  output logic [31:0]               cnt_pref_hit_o
);
  localparam int LINE_OFF_W  = $clog2(LINE_BYTES);
  localparam int LINE_ADDR_W = VELA_PADDR_W - LINE_OFF_W;
  localparam int IDX_W       = (SETS > 1) ? $clog2(SETS) : 1;
  localparam int WAY_W       = (WAYS > 1) ? $clog2(WAYS) : 1;
  localparam int PAGE_IDX_W  = (IDX_W > (12 - LINE_OFF_W)) ? (12 - LINE_OFF_W) : IDX_W;
  localparam bit HAS_COLOR   = (IDX_W > PAGE_IDX_W);
  localparam logic [IDX_W-1:0] COLOR_FLIP_MASK =
      HAS_COLOR ? ({{(IDX_W-1){1'b0}}, 1'b1} << PAGE_IDX_W) : {IDX_W{1'b0}};
  localparam int TAG_W       = VELA_PADDR_W - PAGE_IDX_W - LINE_OFF_W; // 28-bit full PPN
  localparam int BEATS       = LINE_BYTES / (VELA_BUS_DATA_W / 8);     // 4
  localparam int BEAT_W      = (BEATS > 1) ? $clog2(BEATS) : 1;      // 2
  localparam int BANK_DEPTH  = SETS * (BEATS / 2);                   // 256
  localparam int BANK_AW     = IDX_W + 1;                            // 8
  localparam int MSHR_W      = (MSHR_NUM > 1) ? $clog2(MSHR_NUM) : 1;// 2
  localparam int MSHR_CNT_W  = $clog2(MSHR_NUM + 1);                 // 3
  localparam int RECENT_NUM  = 32;
  localparam int RECENT_W    = 5;
  localparam logic [BEAT_W-1:0] LAST_BEAT = BEATS[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1};

  typedef enum logic [1:0] {
    IM_FREE    = 2'd0,
    IM_RD_REQ  = 2'd1,
    IM_RD_WAIT = 2'd2,
    IM_INSTALL = 2'd3
  } ic_mshr_st_e;

  typedef struct packed {
    ic_mshr_st_e            state;
    logic                   is_demand;
    logic                   was_pref;
    logic                   flushed;
    logic                   inv_on_fill;
    logic                   cwf_sent;
    logic                   err;
    logic [LINE_ADDR_W-1:0] line;
    logic [IDX_W-1:0]       set_idx;
    logic [BEAT_W-1:0]      qword;
    logic [2:0]             hw_off;
    logic [BEAT_W-1:0]      beat_cnt;
  } ic_mshr_t;

  // --------------------------------------------------------------------------
  // 1. State Registers & Unreset Data Buffers
  // --------------------------------------------------------------------------
  ic_mshr_t                mshr_q      [0:MSHR_NUM-1];
  logic [511:0]            mshr_data_q [0:MSHR_NUM-1]; // Unreset 4 x 64B line buffers

  // Demand outstanding tracker (IFU issues 1 demand at a time)
  logic                    dem_wait_q;
  logic [MSHR_W-1:0]       dem_mshr_q;

  // Registered CWF / Error / Live-Merge Refill Response
  logic                    refill_rsp_valid_q;
  logic [127:0]            refill_rsp_data_q;
  logic                    refill_rsp_err_q;

  // 2-Cycle Parallel Even+Odd Bank Line Install FSM
  logic                    inst_active_q;
  logic                    inst_phase_q;    // 0: beats 0+1; 1: beats 2+3 + tag commit
  logic [MSHR_W-1:0]       inst_mshr_q;
  logic [WAY_W-1:0]        inst_way_q;
  logic                    inst_abort_q;

  // S1 Pipeline Registers (shared by Demand Fetch & FDIP Real-Tag Probe)
  logic                    s1_valid_q;
  logic                    s1_is_demand_q;
  logic [VELA_PADDR_W-1:0]   s1_paddr_q;
  logic [IDX_W-1:0]        s1_set_q;
  logic [BEAT_W-1:0]       s1_qword_q;
  logic [2:0]              s1_hw_off_q;

  // FDIP Starvation Counter for Zero-Bubble IBuf-Slack Steal
  logic [1:0]              fdip_age_q;

  // 2D Packed Metadata Arrays (1-line reset / FENCE.I across 128+ sets)
  logic [SETS-1:0][WAYS-1:0]  valid_q;
  logic [SETS-1:0][WAYS-1:0]  pref_way_q; // Tracks unused FDIP fills for accurate cnt_pref_hit_o
  logic [SETS-1:0][6:0]       plru_q;
  logic [SETS-1:0][WAY_W-1:0] rr_q;

  // 32-Entry Hot-Line Filter (0-cycle S0 drop for tight loops, backed by real tag probe!)
  logic [RECENT_NUM-1:0]   recent_valid_q;
  logic [RECENT_W-1:0]     recent_ptr_q;
  logic [LINE_ADDR_W-1:0]  recent_line_q [0:RECENT_NUM-1]; // Unreset payload

  // Performance Counters
  logic [31:0]             cnt_hit_q;
  logic [31:0]             cnt_miss_q;
  logic [31:0]             cnt_pref_hit_q;
  assign cnt_hit_o      = cnt_hit_q;
  assign cnt_miss_o     = cnt_miss_q;
  assign cnt_pref_hit_o = cnt_pref_hit_q;

  // --------------------------------------------------------------------------
  // 2. Helper Functions
  // --------------------------------------------------------------------------
  function automatic logic [127:0] extract_unaligned_128(
    input logic [127:0] lo_qw,
    input logic [127:0] hi_qw,
    input logic [2:0]   hw_off
  );
    logic [255:0] wide;
    wide = {hi_qw, lo_qw};
    if (CFG_UNALIGNED_FETCH) begin
      extract_unaligned_128 = wide[{1'b0, hw_off, 4'b0000} +: 128];
    end else begin
      extract_unaligned_128 = lo_qw;
    end
  endfunction

  function automatic logic [127:0] extract_line512_128(
    input logic [511:0] line512,
    input logic [1:0]   qw,
    input logic [2:0]   hw_off
  );
    logic [127:0] lo_q, hi_q;
    case (qw)
      2'd0:    begin lo_q = line512[127:0];   hi_q = line512[255:128]; end
      2'd1:    begin lo_q = line512[255:128]; hi_q = line512[383:256]; end
      2'd2:    begin lo_q = line512[383:256]; hi_q = line512[511:384]; end
      default: begin lo_q = line512[511:384]; hi_q = 128'd0;           end
    endcase
    extract_line512_128 = extract_unaligned_128(lo_q, hi_q, hw_off);
  endfunction

  function automatic logic [511:0] merge_beat_512(
    input logic [511:0] cur_line,
    input logic [1:0]   beat,
    input logic [127:0] beat_data
  );
    logic [511:0] res;
    res = cur_line;
    case (beat)
      2'd0:    res[127:0]   = beat_data;
      2'd1:    res[255:128] = beat_data;
      2'd2:    res[383:256] = beat_data;
      default: res[511:384] = beat_data;
    endcase
    merge_beat_512 = res;
  endfunction

  function automatic logic [1:0] calc_cwf_beat(
    input logic [1:0] qw,
    input logic [2:0] hw_off
  );
    if (CFG_UNALIGNED_FETCH && (hw_off != 3'd0) && (qw < 2'd3)) begin
      calc_cwf_beat = qw + 2'd1;
    end else begin
      calc_cwf_beat = qw;
    end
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

  function automatic logic [WAY_W-1:0] pick_victim_way(
    input logic [WAYS-1:0]  set_valid,
    input logic [WAYS-1:0]  set_pref,
    input logic [6:0]       set_plru,
    input logic [WAY_W-1:0] set_rr
  );
    logic             found_inv;
    logic [WAY_W-1:0] inv_way;
    logic [WAY_W-1:0] repl_way;
    found_inv = 1'b0;
    inv_way   = {WAY_W{1'b0}};
    for (int w = 0; w < WAYS; w++) begin
      if (!found_inv && !set_valid[w]) begin
        found_inv = 1'b1;
        inv_way   = w[WAY_W-1:0];
      end
    end
    if (WAYS == 8) begin
      logic [2:0] pv;
      pv[2] = set_plru[0];
      pv[1] = pv[2] ? set_plru[2] : set_plru[1];
      pv[0] = pv[2] ? (pv[1] ? set_plru[6] : set_plru[5]) : (pv[1] ? set_plru[4] : set_plru[3]);
      repl_way = pv[WAY_W-1:0];
    end else begin
      repl_way = set_rr;
    end
    // Unused pref hint reserved for future policy extension
    pick_victim_way = found_inv ? inv_way : (repl_way | ({WAY_W{1'b0}} & {WAY_W{^set_pref}}));
  endfunction

  // --------------------------------------------------------------------------
  // 3. Decoded Addresses (S0 Demand, S0 FDIP, S1, Backinv)
  // --------------------------------------------------------------------------
  logic [IDX_W-1:0]        s0_dem_set_c;
  logic [BEAT_W-1:0]       s0_dem_qword_c;
  logic [2:0]              s0_dem_hw_off_c;
  logic [LINE_ADDR_W-1:0]  s0_dem_line_c;
  logic [BANK_AW-1:0]      s0_dem_even_addr_c;
  logic [BANK_AW-1:0]      s0_dem_odd_addr_c;

  assign s0_dem_set_c       = req_vaddr_i[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign s0_dem_qword_c     = req_vaddr_i[LINE_OFF_W - 1 : 4];
  assign s0_dem_hw_off_c    = req_vaddr_i[3:1];
  assign s0_dem_line_c      = req_paddr_i[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign s0_dem_even_addr_c = {s0_dem_set_c, (s0_dem_qword_c != 2'd0)};
  assign s0_dem_odd_addr_c  = {s0_dem_set_c, s0_dem_qword_c[1]};

  logic [LINE_ADDR_W-1:0]  fdip_line_c;
  logic [IDX_W-1:0]        fdip_set_c;
  logic                    fdip_in_ram_c;
  assign fdip_line_c   = fdip_pref_paddr_i[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign fdip_set_c    = HAS_COLOR
                         ? {fdip_pref_va_color_i, fdip_pref_paddr_i[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W]}
                         : fdip_pref_paddr_i[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign fdip_in_ram_c = (fdip_pref_paddr_i >= SOC_RAM_BASE) && (fdip_pref_paddr_i <= SOC_RAM_END);

  logic [TAG_W-1:0]        s1_tag_c;
  logic [LINE_ADDR_W-1:0]  s1_line_c;
  logic                    s1_cacheable_c;
  logic [BEAT_W-1:0]       s1_cwf_beat_c;
  assign s1_tag_c       = s1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W + PAGE_IDX_W];
  assign s1_line_c      = s1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign s1_cacheable_c = ((s1_paddr_q >= SOC_RAM_BASE) && (s1_paddr_q <= SOC_RAM_END)) ||
                          ((s1_paddr_q >= SOC_BOOTROM_BASE) && (s1_paddr_q <= SOC_BOOTROM_END));
  assign s1_cwf_beat_c  = calc_cwf_beat(s1_qword_q, s1_hw_off_q);

  logic [LINE_ADDR_W-1:0]  backinv_line_c;
  logic [IDX_W-1:0]        backinv_set_c;
  logic [IDX_W-1:0]        backinv_alt_set_c;
  logic [PAGE_IDX_W-1:0]   backinv_pset_c;
  assign backinv_line_c    = backinv_paddr_i[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign backinv_set_c     = backinv_paddr_i[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign backinv_alt_set_c = backinv_set_c ^ COLOR_FLIP_MASK;
  assign backinv_pset_c    = backinv_paddr_i[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W];

  // --------------------------------------------------------------------------
  // 4. MSHR Status Scans (Free Count, Demand-First Bus/Install Priority, S1/FDIP Match)
  // --------------------------------------------------------------------------
  logic                    any_mshr_free_c;
  logic [MSHR_CNT_W-1:0]   free_mshr_cnt_c;
  logic [MSHR_W-1:0]       free_mshr_idx_c;

  logic                    any_rd_req_c;
  logic [MSHR_W-1:0]       rd_req_idx_c;
  ic_mshr_t                rd_req_mshr_c;

  logic                    any_inst_c;
  logic [MSHR_W-1:0]       inst_pick_idx_c;
  ic_mshr_t                inst_pick_mshr_c;

  ic_mshr_t                inst_cur_mshr_c;
  logic [511:0]            inst_cur_line_c;

  logic                    fdip_in_mshr_c;
  logic                    s1_mshr_any_c;
  logic                    s1_mshr_stale_c;
  logic                    s1_mshr_ready_hit_c;
  logic                    s1_mshr_merge_c;
  logic [MSHR_W-1:0]       s1_mshr_idx_c;
  logic [511:0]            s1_mshr_data_c;
  logic                    s1_mshr_was_pref_c;

  always_comb begin
    logic found_dem_rd, found_pref_rd;
    logic [MSHR_W-1:0] dem_rd_idx, pref_rd_idx;
    logic found_dem_inst, found_pref_inst;
    logic [MSHR_W-1:0] dem_inst_idx, pref_inst_idx;

    any_mshr_free_c    = 1'b0;
    free_mshr_cnt_c    = {MSHR_CNT_W{1'b0}};
    free_mshr_idx_c    = {MSHR_W{1'b0}};

    found_dem_rd       = 1'b0;
    found_pref_rd      = 1'b0;
    dem_rd_idx         = {MSHR_W{1'b0}};
    pref_rd_idx        = {MSHR_W{1'b0}};

    found_dem_inst     = 1'b0;
    found_pref_inst    = 1'b0;
    dem_inst_idx       = {MSHR_W{1'b0}};
    pref_inst_idx      = {MSHR_W{1'b0}};

    inst_cur_mshr_c    = '0;
    inst_cur_line_c    = 512'd0;

    fdip_in_mshr_c     = 1'b0;
    s1_mshr_any_c      = 1'b0;
    s1_mshr_stale_c    = 1'b0;
    s1_mshr_ready_hit_c= 1'b0;
    s1_mshr_merge_c    = 1'b0;
    s1_mshr_idx_c      = {MSHR_W{1'b0}};
    s1_mshr_data_c     = 512'd0;
    s1_mshr_was_pref_c = 1'b0;

    for (int m = 0; m < MSHR_NUM; m++) begin
      if (mshr_q[m].state == IM_FREE) begin
        free_mshr_cnt_c = free_mshr_cnt_c + {{(MSHR_CNT_W-1){1'b0}}, 1'b1};
        if (!any_mshr_free_c) begin
          any_mshr_free_c = 1'b1;
          free_mshr_idx_c = m[MSHR_W-1:0];
        end
      end else begin
        // Check FDIP dedup against all active MSHRs (match PA line & VIPT set)
        if ((mshr_q[m].line == fdip_line_c) && (mshr_q[m].set_idx == fdip_set_c)) begin
          fdip_in_mshr_c = 1'b1;
        end

        // Check S1 match against active MSHRs (same PA line; for demand hit-bypass/merge require same VIPT set or valid data)
        if ((mshr_q[m].line == s1_line_c) && (mshr_q[m].set_idx == s1_set_q)) begin
          s1_mshr_any_c = 1'b1;
          if (mshr_q[m].inv_on_fill || mshr_q[m].err) begin
            s1_mshr_stale_c = 1'b1;
          end else if (!s1_mshr_ready_hit_c && !s1_mshr_merge_c) begin
            s1_mshr_idx_c      = m[MSHR_W-1:0];
            s1_mshr_data_c     = mshr_data_q[m];
            s1_mshr_was_pref_c = mshr_q[m].was_pref;
            if ((mshr_q[m].state == IM_INSTALL) ||
                ((mshr_q[m].state == IM_RD_WAIT) && (mshr_q[m].beat_cnt > s1_cwf_beat_c))) begin
              s1_mshr_ready_hit_c = 1'b1;
            end else begin
              s1_mshr_merge_c = 1'b1;
            end
          end
        end

        // Demand-first priority for bus read requests
        if (mshr_q[m].state == IM_RD_REQ) begin
          if (mshr_q[m].is_demand && !found_dem_rd) begin
            found_dem_rd = 1'b1;
            dem_rd_idx   = m[MSHR_W-1:0];
          end else if (!mshr_q[m].is_demand && !found_pref_rd) begin
            found_pref_rd = 1'b1;
            pref_rd_idx   = m[MSHR_W-1:0];
          end
        end

        // Demand-first priority for 2-cycle L1I installation
        if (mshr_q[m].state == IM_INSTALL) begin
          if (mshr_q[m].is_demand && !found_dem_inst) begin
            found_dem_inst = 1'b1;
            dem_inst_idx   = m[MSHR_W-1:0];
          end else if (!mshr_q[m].is_demand && !found_pref_inst) begin
            found_pref_inst = 1'b1;
            pref_inst_idx   = m[MSHR_W-1:0];
          end
        end
      end

      if (inst_mshr_q == m[MSHR_W-1:0]) begin
        inst_cur_mshr_c = mshr_q[m];
        inst_cur_line_c = mshr_data_q[m];
      end
    end

    any_rd_req_c  = found_dem_rd || found_pref_rd;
    rd_req_idx_c  = found_dem_rd ? dem_rd_idx : pref_rd_idx;
    rd_req_mshr_c = mshr_q[rd_req_idx_c];

    any_inst_c       = found_dem_inst || found_pref_inst;
    inst_pick_idx_c  = found_dem_inst ? dem_inst_idx : pref_inst_idx;
    inst_pick_mshr_c = mshr_q[inst_pick_idx_c];
  end

  // --------------------------------------------------------------------------
  // 5. Synchronous 8-Way Tag & 2-Bank (Even/Odd 16B) Data Arrays
  // --------------------------------------------------------------------------
  logic [WAYS-1:0][TAG_W-1:0] tag_rdata_c;
  logic [WAYS-1:0][127:0]     data_even_rdata_c;
  logic [WAYS-1:0][127:0]     data_odd_rdata_c;

  logic                       s0_dem_fire_c;
  logic                       s0_fdip_probe_fire_c;
  logic                       s0_any_rd_fire_c;
  logic [IDX_W-1:0]           s0_rd_set_c;
  logic [TAG_W-1:0]           inst_tag_c;
  logic [127:0]               inst_even_wdata_c;
  logic [127:0]               inst_odd_wdata_c;
  logic                       inst_wr_ok_c;
  logic                       inst_start_c;

  assign inst_tag_c        = inst_cur_mshr_c.line[LINE_ADDR_W-1 : PAGE_IDX_W];
  assign inst_even_wdata_c = inst_phase_q ? inst_cur_line_c[383:256] : inst_cur_line_c[127:0];
  assign inst_odd_wdata_c  = inst_phase_q ? inst_cur_line_c[511:384] : inst_cur_line_c[255:128];
  assign inst_wr_ok_c      = inst_active_q && !inst_abort_q && !fencei_valid_i &&
                             !(backinv_valid_i && (inst_cur_mshr_c.set_idx[PAGE_IDX_W-1:0] == backinv_pset_c));
  assign s0_any_rd_fire_c  = s0_dem_fire_c || s0_fdip_probe_fire_c;
  assign s0_rd_set_c       = s0_dem_fire_c ? s0_dem_set_c : fdip_set_c;

  genvar gw;
  generate
    for (gw = 0; gw < WAYS; gw = gw + 1) begin : gen_ic_ways
      logic [TAG_W-1:0]   tag_mem       [0:SETS-1];
      logic [127:0]       data_even_mem [0:BANK_DEPTH-1];
      logic [127:0]       data_odd_mem  [0:BANK_DEPTH-1];
      logic [TAG_W-1:0]   tag_q;
      logic [127:0]       data_even_q;
      logic [127:0]       data_odd_q;

      logic               way_tag_we;
      logic               way_data_we;
      logic [IDX_W-1:0]   way_tag_addr;
      logic [BANK_AW-1:0] way_even_addr;
      logic [BANK_AW-1:0] way_odd_addr;

      assign way_tag_we    = inst_wr_ok_c && inst_phase_q && (inst_way_q == gw[WAY_W-1:0]);
      assign way_data_we   = inst_wr_ok_c && (inst_way_q == gw[WAY_W-1:0]);
      assign way_tag_addr  = way_tag_we  ? inst_cur_mshr_c.set_idx : s0_rd_set_c;
      assign way_even_addr = way_data_we ? {inst_cur_mshr_c.set_idx, inst_phase_q} : s0_dem_even_addr_c;
      assign way_odd_addr  = way_data_we ? {inst_cur_mshr_c.set_idx, inst_phase_q} : s0_dem_odd_addr_c;

      always_ff @(posedge clk_i) begin
        if (way_tag_we) begin
          tag_mem[way_tag_addr] <= inst_tag_c;
        end else if (s0_any_rd_fire_c) begin
          tag_q <= tag_mem[way_tag_addr];
        end
      end

      always_ff @(posedge clk_i) begin
        if (way_data_we) begin
          data_even_mem[way_even_addr] <= inst_even_wdata_c;
        end else if (s0_dem_fire_c) begin
          data_even_q <= data_even_mem[way_even_addr];
        end
      end

      always_ff @(posedge clk_i) begin
        if (way_data_we) begin
          data_odd_mem[way_odd_addr] <= inst_odd_wdata_c;
        end else if (s0_dem_fire_c) begin
          data_odd_q <= data_odd_mem[way_odd_addr];
        end
      end

      assign tag_rdata_c[gw]       = tag_q;
      assign data_even_rdata_c[gw] = data_even_q;
      assign data_odd_rdata_c[gw]  = data_odd_q;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // 6. S1 Tag Match (8-Way L1I Hit + MSHR Buffer Hit + Demand Miss / FDIP Alloc)
  // --------------------------------------------------------------------------
  logic             s1_cache_hit_c;
  logic [WAY_W-1:0] s1_hit_way_c;
  logic [127:0]     s1_cache_hit_data_c;
  logic             s1_dem_hit_c;
  logic [127:0]     s1_dem_hit_data_c;
  logic             s1_dem_miss_c;
  logic             s1_dem_need_alloc_c;
  logic             s1_dem_can_merge_c;
  logic             s1_dem_can_alloc_c;
  logic             s1_dem_miss_stall_c;
  logic             s1_fdip_alloc_c;

  always_comb begin
    logic [127:0] hit_even, hit_odd, hit_lo, hit_hi;
    s1_cache_hit_c = 1'b0;
    s1_hit_way_c   = {WAY_W{1'b0}};
    hit_even       = 128'd0;
    hit_odd        = 128'd0;
    if (s1_valid_q && s1_cacheable_c && !fencei_valid_i &&
        !(backinv_valid_i && (s1_set_q[PAGE_IDX_W-1:0] == backinv_pset_c))) begin
      for (int w = 0; w < WAYS; w++) begin
        if (valid_q[s1_set_q][w] && (tag_rdata_c[w] == s1_tag_c)) begin
          s1_cache_hit_c = 1'b1;
          s1_hit_way_c   = w[WAY_W-1:0];
          hit_even       = data_even_rdata_c[w];
          hit_odd        = data_odd_rdata_c[w];
        end
      end
    end
    case (s1_qword_q)
      2'd0:    begin hit_lo = hit_even; hit_hi = hit_odd;  end
      2'd1:    begin hit_lo = hit_odd;  hit_hi = hit_even; end
      2'd2:    begin hit_lo = hit_even; hit_hi = hit_odd;  end
      default: begin hit_lo = hit_odd;  hit_hi = 128'd0;   end
    endcase
    s1_cache_hit_data_c = extract_unaligned_128(hit_lo, hit_hi, s1_hw_off_q);
  end

  assign s1_dem_hit_c        = s1_valid_q && s1_is_demand_q && s1_cacheable_c && !fencei_valid_i &&
                               !(backinv_valid_i && (s1_set_q[PAGE_IDX_W-1:0] == backinv_pset_c)) &&
                               (s1_cache_hit_c || s1_mshr_ready_hit_c);
  assign s1_dem_hit_data_c   = s1_cache_hit_c ? s1_cache_hit_data_c
                                              : extract_line512_128(s1_mshr_data_c, s1_qword_q, s1_hw_off_q);
  assign s1_dem_miss_c       = s1_valid_q && s1_is_demand_q && s1_cacheable_c && !flush_i &&
                               !fencei_valid_i && !s1_dem_hit_c &&
                               !(backinv_valid_i && (s1_set_q[PAGE_IDX_W-1:0] == backinv_pset_c));
  assign s1_dem_can_merge_c  = s1_dem_miss_c && s1_mshr_merge_c && !s1_mshr_stale_c;
  assign s1_dem_need_alloc_c = s1_dem_miss_c && !s1_mshr_any_c;
  assign s1_dem_can_alloc_c  = s1_dem_need_alloc_c && any_mshr_free_c;
  // Stall S0 demand acceptance only if S1 has an unresolved demand miss waiting for MSHR free/drain
  assign s1_dem_miss_stall_c = s1_valid_q && s1_is_demand_q && s1_cacheable_c && !s1_dem_hit_c;

  // S1 FDIP Real-Tag Probe Miss -> Allocate Background Prefetch MSHR (leaves >= 1 MSHR free for Demand!)
  assign s1_fdip_alloc_c     = CFG_ICACHE_FDIP && CFG_FDIP_V2 &&
                               s1_valid_q && !s1_is_demand_q && s1_cacheable_c &&
                               !flush_i && !fencei_valid_i &&
                               !(backinv_valid_i && (s1_set_q[PAGE_IDX_W-1:0] == backinv_pset_c)) &&
                               !s1_cache_hit_c && !s1_mshr_any_c &&
                               (free_mshr_cnt_c >= {{(MSHR_CNT_W-2){1'b0}}, 2'd2});

  // --------------------------------------------------------------------------
  // 7. 32-Entry Hot-Line Filter & FDIP Zero-Blind-Fire Arbitration
  // --------------------------------------------------------------------------
  logic                   rec_ins_en_c;
  logic [LINE_ADDR_W-1:0] rec_ins_line_c;
  logic                   rec_ins_dup_c;
  logic                   fdip_in_recent_c;
  logic                   fdip_fast_drop_c;
  logic                   fdip_want_probe_c;
  logic                   fdip_steal_c;

  assign rec_ins_en_c   = CFG_ICACHE_FDIP && !fencei_valid_i && !flush_i && (
                            (inst_wr_ok_c && inst_phase_q) ||
                            (s1_valid_q && s1_cache_hit_c)
                          );
  assign rec_ins_line_c = (inst_wr_ok_c && inst_phase_q) ? inst_cur_mshr_c.line : s1_line_c;

  always_comb begin
    rec_ins_dup_c    = 1'b0;
    fdip_in_recent_c = 1'b0;
    for (int r = 0; r < RECENT_NUM; r++) begin
      if (recent_valid_q[r]) begin
        if (recent_line_q[r] == rec_ins_line_c) begin
          rec_ins_dup_c = 1'b1;
        end
        if (recent_line_q[r] == fdip_line_c) begin
          fdip_in_recent_c = 1'b1;
        end
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (rec_ins_en_c && !rec_ins_dup_c) begin
      recent_line_q[recent_ptr_q] <= rec_ins_line_c;
    end
  end

  // Fast 0-cycle drop if FDIP candidate is already hot, in-flight in MSHR, or in S1
  // (strictly independent of req_valid_i/req_paddr_i so req_ready_o has zero valid/ready coupling!)
  logic fdip_s0_dup_c;
  assign fdip_s0_dup_c     = s0_dem_fire_c && (s0_dem_line_c == fdip_line_c) && (s0_dem_set_c == fdip_set_c);
  assign fdip_fast_drop_c  = CFG_ICACHE_FDIP && CFG_FDIP_V2 && fdip_pref_valid_i &&
                             !flush_i && !fencei_valid_i && (
                               !fdip_in_ram_c ||
                               fdip_in_recent_c ||
                               fdip_in_mshr_c ||
                               (s1_valid_q && (s1_line_c == fdip_line_c) && (s1_set_q == fdip_set_c)) ||
                               (backinv_valid_i && (backinv_line_c == fdip_line_c))
                             );

  assign fdip_want_probe_c = CFG_ICACHE_FDIP && CFG_FDIP_V2 && fdip_pref_valid_i &&
                             !fdip_fast_drop_c && !flush_i && !fencei_valid_i && !backinv_valid_i &&
                             (free_mshr_cnt_c >= {{(MSHR_CNT_W-2){1'b0}}, 2'd2});

  // Zero-bubble IBuf-slack S0 steal (only when IBuf has >= 8 buffered insns and FDIP waited >= 2 cycles)
  assign fdip_steal_c      = fdip_want_probe_c && fdip_can_steal_i && (fdip_age_q >= 2'd2);

  // Install Start (strictly independent of req_valid_i -> zero valid/ready comb loop!)
  assign inst_start_c      = !inst_active_q && !fencei_valid_i && !backinv_valid_i && any_inst_c;

  // Demand S0 Ready (strictly independent of req_valid_i!)
  assign req_ready_o       = !inst_active_q && !inst_start_c && !fencei_valid_i && !backinv_valid_i &&
                             !flush_i && !dem_wait_q && !s1_dem_miss_stall_c && !fdip_steal_c;
  assign s0_dem_fire_c     = req_valid_i && req_ready_o;

  // FDIP S0 Real-Tag Probe fires whenever S0 is not taken by install or demand fetch
  assign s0_fdip_probe_fire_c = fdip_want_probe_c && !inst_active_q && !inst_start_c &&
                                !s1_dem_miss_stall_c && !s0_dem_fire_c;

  assign fdip_pop_o        = fdip_fast_drop_c || fdip_s0_dup_c || s0_fdip_probe_fire_c;

  // --------------------------------------------------------------------------
  // 8. Demand Fetch Response & Bus Request Outputs
  // --------------------------------------------------------------------------
  always_comb begin
    rsp_valid_o = 1'b0;
    rsp_data_o  = 128'd0;
    rsp_err_o   = 1'b0;
    if (!flush_i) begin
      if (refill_rsp_valid_q) begin
        rsp_valid_o = 1'b1;
        rsp_data_o  = refill_rsp_data_q;
        rsp_err_o   = refill_rsp_err_q;
      end else if (s1_valid_q && s1_is_demand_q && !fencei_valid_i) begin
        if (!s1_cacheable_c) begin
          rsp_valid_o = 1'b1;
          rsp_data_o  = 128'd0;
          rsp_err_o   = 1'b1;
        end else if (s1_dem_hit_c) begin
          rsp_valid_o = 1'b1;
          rsp_data_o  = s1_dem_hit_data_c;
          rsp_err_o   = 1'b0;
        end
      end
    end
  end

  always_comb begin
    mem_req_o = '0;
    if (any_rd_req_c && !flush_i && !fencei_valid_i) begin
      mem_req_o.valid = 1'b1;
      mem_req_o.we    = 1'b0;
      mem_req_o.burst = 1'b1;
      mem_req_o.id    = {{(4-MSHR_W){1'b0}}, rd_req_idx_c};
      mem_req_o.addr  = {rd_req_mshr_c.line, {LINE_OFF_W{1'b0}}};
      mem_req_o.wdata = {VELA_BUS_DATA_W{1'b0}};
      mem_req_o.wstrb = {VELA_BUS_STRB_W{1'b0}};
      mem_req_o.wlast = 1'b0;
    end
  end

  // Unreset MSHR 512-bit Line Buffers Update on Incoming Bus Beats
  always_ff @(posedge clk_i) begin
    if (mem_rsp_i.valid) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if ((mshr_q[m].state == IM_RD_WAIT) && (mem_rsp_i.id[MSHR_W-1:0] == m[MSHR_W-1:0])) begin
          mshr_data_q[m][{mshr_q[m].beat_cnt, 7'b0} +: 128] <= mem_rsp_i.rdata;
        end
      end
    end
  end

  // Helper 3-bit way indices for Tree-PLRU
  logic [2:0] s1_hit_way3_c;
  logic [2:0] inst_way3_c;
  always_comb begin
    s1_hit_way3_c = 3'd0;
    inst_way3_c   = 3'd0;
    if (WAY_W >= 3) begin
      s1_hit_way3_c = s1_hit_way_c[2:0];
      inst_way3_c   = inst_way_q[2:0];
    end else begin
      s1_hit_way3_c[WAY_W-1:0] = s1_hit_way_c;
      inst_way3_c[WAY_W-1:0]   = inst_way_q;
    end
  end

  // --------------------------------------------------------------------------
  // 9. Sequential Control, MSHR Lifecycle, CWF Wakeup & Coherence FSM
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        mshr_q[m] <= '0;
      end
      dem_wait_q         <= 1'b0;
      dem_mshr_q         <= {MSHR_W{1'b0}};
      refill_rsp_valid_q <= 1'b0;
      refill_rsp_data_q  <= 128'd0;
      refill_rsp_err_q   <= 1'b0;
      inst_active_q      <= 1'b0;
      inst_phase_q       <= 1'b0;
      inst_mshr_q        <= {MSHR_W{1'b0}};
      inst_way_q         <= {WAY_W{1'b0}};
      inst_abort_q       <= 1'b0;
      s1_valid_q         <= 1'b0;
      s1_is_demand_q     <= 1'b0;
      s1_paddr_q         <= {VELA_PADDR_W{1'b0}};
      s1_set_q           <= {IDX_W{1'b0}};
      s1_qword_q         <= {BEAT_W{1'b0}};
      s1_hw_off_q        <= 3'd0;
      fdip_age_q         <= 2'd0;
      valid_q            <= '0;
      pref_way_q         <= '0;
      plru_q             <= '0;
      rr_q               <= '0;
      recent_valid_q     <= {RECENT_NUM{1'b0}};
      recent_ptr_q       <= {RECENT_W{1'b0}};
      cnt_hit_q          <= 32'd0;
      cnt_miss_q         <= 32'd0;
      cnt_pref_hit_q     <= 32'd0;
    end else begin
      refill_rsp_valid_q <= 1'b0;

      // Update hot-line ring pointer
      if (rec_ins_en_c && !rec_ins_dup_c) begin
        recent_valid_q[recent_ptr_q] <= 1'b1;
        recent_ptr_q                 <= recent_ptr_q + {{(RECENT_W-1){1'b0}}, 1'b1};
      end

      // Update FDIP starvation age counter
      if (!fdip_want_probe_c || s0_fdip_probe_fire_c || flush_i || fencei_valid_i) begin
        fdip_age_q <= 2'd0;
      end else if (fdip_age_q != 2'd3) begin
        fdip_age_q <= fdip_age_q + 2'd1;
      end

      // ----------------------------------------------------------------------
      // A. Bus Read Issue (Demand-First Priority across 4 MSHRs)
      // ----------------------------------------------------------------------
      if (any_rd_req_c && !flush_i && !fencei_valid_i && mem_req_ready_i) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (rd_req_idx_c == m[MSHR_W-1:0]) begin
            mshr_q[m].state    <= IM_RD_WAIT;
            mshr_q[m].beat_cnt <= {BEAT_W{1'b0}};
          end
        end
      end

      // ----------------------------------------------------------------------
      // B. Bus Beat Collection & Critical-Word-First (CWF) Early Wakeup
      // ----------------------------------------------------------------------
      if (mem_rsp_i.valid) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if ((mshr_q[m].state == IM_RD_WAIT) && (mem_rsp_i.id[MSHR_W-1:0] == m[MSHR_W-1:0])) begin
            logic [511:0] live_line;
            logic         beat_err;
            logic         is_last;
            logic [1:0]   cwf_b;
            logic         do_inv;

            live_line = merge_beat_512(mshr_data_q[m], mshr_q[m].beat_cnt, mem_rsp_i.rdata);
            beat_err  = mshr_q[m].err || mem_rsp_i.err;
            is_last   = mem_rsp_i.rlast || (mshr_q[m].beat_cnt == LAST_BEAT);
            cwf_b     = calc_cwf_beat(mshr_q[m].qword, mshr_q[m].hw_off);
            do_inv    = mshr_q[m].inv_on_fill || fencei_valid_i ||
                        (backinv_valid_i && (mshr_q[m].set_idx[PAGE_IDX_W-1:0] == backinv_pset_c));

            if (mem_rsp_i.err) begin
              mshr_q[m].err <= 1'b1;
            end

            // Critical-Word-First wakeup for Demand MSHR (2-3 cycles lower miss penalty!)
            if (mshr_q[m].is_demand && !mshr_q[m].cwf_sent && !mshr_q[m].flushed && !flush_i) begin
              if (!beat_err && (mshr_q[m].beat_cnt == cwf_b)) begin
                refill_rsp_valid_q <= 1'b1;
                refill_rsp_data_q  <= extract_line512_128(live_line, mshr_q[m].qword, mshr_q[m].hw_off);
                refill_rsp_err_q   <= 1'b0;
                mshr_q[m].cwf_sent <= 1'b1;
                dem_wait_q         <= 1'b0;
              end else if (is_last) begin
                refill_rsp_valid_q <= 1'b1;
                refill_rsp_data_q  <= extract_line512_128(live_line, mshr_q[m].qword, mshr_q[m].hw_off);
                refill_rsp_err_q   <= beat_err;
                mshr_q[m].cwf_sent <= 1'b1;
                dem_wait_q         <= 1'b0;
              end
            end

            if (is_last) begin
              if (!do_inv && !beat_err) begin
                mshr_q[m].state <= IM_INSTALL;
              end else begin
                mshr_q[m].state <= IM_FREE;
              end
              mshr_q[m].beat_cnt <= {BEAT_W{1'b0}};
            end else begin
              mshr_q[m].beat_cnt <= mshr_q[m].beat_cnt + {{(BEAT_W-1){1'b0}}, 1'b1};
            end
          end
        end
      end

      // ----------------------------------------------------------------------
      // C. 2-Cycle Parallel Even+Odd Bank Line Installation (Demand & FDIP)
      // ----------------------------------------------------------------------
      if (inst_active_q) begin
        if (fencei_valid_i ||
            (backinv_valid_i && (inst_cur_mshr_c.set_idx[PAGE_IDX_W-1:0] == backinv_pset_c))) begin
          inst_abort_q <= 1'b1;
        end
        if (inst_phase_q) begin
          if (inst_wr_ok_c) begin
            valid_q[inst_cur_mshr_c.set_idx][inst_way_q]    <= 1'b1;
            pref_way_q[inst_cur_mshr_c.set_idx][inst_way_q] <= inst_cur_mshr_c.was_pref;
            if (WAYS == 8) begin
              // Prefetch-aware PLRU: only promote demand fills to MRU; keep pure prefetches replaceable
              if (!inst_cur_mshr_c.was_pref) begin
                plru_q[inst_cur_mshr_c.set_idx] <= plru_update_8(plru_q[inst_cur_mshr_c.set_idx], inst_way3_c);
              end
            end else begin
              rr_q[inst_cur_mshr_c.set_idx] <=
                (rr_q[inst_cur_mshr_c.set_idx] == (WAYS[WAY_W-1:0] - {{(WAY_W-1){1'b0}}, 1'b1}))
                ? {WAY_W{1'b0}}
                : (rr_q[inst_cur_mshr_c.set_idx] + {{(WAY_W-1){1'b0}}, 1'b1});
            end
          end
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (inst_mshr_q == m[MSHR_W-1:0]) begin
              mshr_q[m].state <= IM_FREE;
            end
          end
          inst_active_q <= 1'b0;
          inst_phase_q  <= 1'b0;
          inst_abort_q  <= 1'b0;
        end else begin
          inst_phase_q <= 1'b1;
        end
      end else if (inst_start_c) begin
        logic [WAY_W-1:0] vway;
        vway = pick_victim_way(valid_q[inst_pick_mshr_c.set_idx],
                               pref_way_q[inst_pick_mshr_c.set_idx],
                               plru_q[inst_pick_mshr_c.set_idx],
                               rr_q[inst_pick_mshr_c.set_idx]);
        valid_q[inst_pick_mshr_c.set_idx][vway]    <= 1'b0;
        pref_way_q[inst_pick_mshr_c.set_idx][vway] <= 1'b0;
        inst_active_q <= 1'b1;
        inst_phase_q  <= 1'b0;
        inst_mshr_q   <= inst_pick_idx_c;
        inst_way_q    <= vway;
        inst_abort_q  <= 1'b0;
      end

      // ----------------------------------------------------------------------
      // D. S1 Resolution (Demand Hit / MSHR Merge / Demand Alloc / FDIP Alloc)
      // ----------------------------------------------------------------------
      if (flush_i) begin
        s1_valid_q <= 1'b0;
        dem_wait_q <= 1'b0;
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (mshr_q[m].state == IM_RD_REQ) begin
            // Cancel all unissued bus requests (demand & wrong-path FDIP) immediately!
            mshr_q[m].state <= IM_FREE;
          end else if (mshr_q[m].state == IM_RD_WAIT) begin
            if (mshr_q[m].is_demand) begin
              mshr_q[m].flushed   <= 1'b1;
              mshr_q[m].is_demand <= 1'b0;
            end
          end
        end
      end else begin
        // 1. S1 Demand Hit accounting & PLRU update
        if (s1_valid_q && s1_is_demand_q && s1_dem_hit_c) begin
          cnt_hit_q <= cnt_hit_q + 32'd1;
          if (s1_cache_hit_c) begin
            if (pref_way_q[s1_set_q][s1_hit_way_c]) begin
              cnt_pref_hit_q                       <= cnt_pref_hit_q + 32'd1;
              pref_way_q[s1_set_q][s1_hit_way_c]   <= 1'b0;
            end
            if (WAYS == 8) begin
              plru_q[s1_set_q] <= plru_update_8(plru_q[s1_set_q], s1_hit_way3_c);
            end
          end else if (s1_mshr_ready_hit_c) begin
            if (s1_mshr_was_pref_c) begin
              cnt_pref_hit_q <= cnt_pref_hit_q + 32'd1;
              for (int m = 0; m < MSHR_NUM; m++) begin
                if (s1_mshr_idx_c == m[MSHR_W-1:0]) begin
                  mshr_q[m].was_pref <= 1'b0;
                end
              end
            end
          end
        end

        // 2. S1 Demand Hit-Merge into In-Flight Prefetch MSHR
        if (s1_dem_can_merge_c) begin
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (s1_mshr_idx_c == m[MSHR_W-1:0]) begin
              logic m_live_hit;
              m_live_hit = (mshr_q[m].state == IM_RD_WAIT) && mem_rsp_i.valid &&
                           (mem_rsp_i.id[MSHR_W-1:0] == m[MSHR_W-1:0]) &&
                           (mshr_q[m].beat_cnt >= s1_cwf_beat_c);
              cnt_hit_q <= cnt_hit_q + 32'd1;
              if (mshr_q[m].was_pref) begin
                cnt_pref_hit_q     <= cnt_pref_hit_q + 32'd1;
                mshr_q[m].was_pref <= 1'b0;
              end
              if (m_live_hit) begin
                // Critical beat is arriving on THIS exact cycle: serve immediately!
                logic [511:0] merge_line;
                merge_line = merge_beat_512(mshr_data_q[m], mshr_q[m].beat_cnt, mem_rsp_i.rdata);
                refill_rsp_valid_q <= 1'b1;
                refill_rsp_data_q  <= extract_line512_128(merge_line, s1_qword_q, s1_hw_off_q);
                refill_rsp_err_q   <= mshr_q[m].err || mem_rsp_i.err;
                mshr_q[m].is_demand <= 1'b1;
                mshr_q[m].cwf_sent  <= 1'b1;
                mshr_q[m].flushed   <= 1'b0;
                dem_wait_q          <= 1'b0;
              end else begin
                // Promote in-flight prefetch MSHR to demand waiter
                mshr_q[m].is_demand <= 1'b1;
                mshr_q[m].flushed   <= 1'b0;
                mshr_q[m].cwf_sent  <= 1'b0;
                mshr_q[m].qword     <= s1_qword_q;
                mshr_q[m].hw_off    <= s1_hw_off_q;
                dem_wait_q          <= 1'b1;
                dem_mshr_q          <= m[MSHR_W-1:0];
              end
            end
          end
        end else if (s1_dem_can_alloc_c) begin
          // 3. S1 Demand True Miss -> Allocate MSHR
          cnt_miss_q <= cnt_miss_q + 32'd1;
          dem_wait_q <= 1'b1;
          dem_mshr_q <= free_mshr_idx_c;
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
              mshr_q[m].state       <= IM_RD_REQ;
              mshr_q[m].is_demand   <= 1'b1;
              mshr_q[m].was_pref    <= 1'b0;
              mshr_q[m].flushed     <= 1'b0;
              mshr_q[m].inv_on_fill <= 1'b0;
              mshr_q[m].cwf_sent    <= 1'b0;
              mshr_q[m].err         <= 1'b0;
              mshr_q[m].line        <= s1_line_c;
              mshr_q[m].set_idx     <= s1_set_q;
              mshr_q[m].qword       <= s1_qword_q;
              mshr_q[m].hw_off      <= s1_hw_off_q;
              mshr_q[m].beat_cnt    <= {BEAT_W{1'b0}};
            end
          end
        end else if (s1_fdip_alloc_c) begin
          // 4. S1 FDIP Real-Tag Probe Miss -> Allocate Background Prefetch MSHR
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
              mshr_q[m].state       <= IM_RD_REQ;
              mshr_q[m].is_demand   <= 1'b0;
              mshr_q[m].was_pref    <= 1'b1;
              mshr_q[m].flushed     <= 1'b0;
              mshr_q[m].inv_on_fill <= 1'b0;
              mshr_q[m].cwf_sent    <= 1'b0;
              mshr_q[m].err         <= 1'b0;
              mshr_q[m].line        <= s1_line_c;
              mshr_q[m].set_idx     <= s1_set_q;
              mshr_q[m].qword       <= 2'd0;
              mshr_q[m].hw_off      <= 3'd0;
              mshr_q[m].beat_cnt    <= {BEAT_W{1'b0}};
            end
          end
        end

        // 5. Advance S0 -> S1 (preserve S1 if demand miss stalled awaiting stale MSHR drain)
        if (s1_dem_miss_stall_c && !s1_dem_can_merge_c && !s1_dem_can_alloc_c) begin
          s1_valid_q <= 1'b1;
        end else if (s0_dem_fire_c) begin
          s1_valid_q     <= 1'b1;
          s1_is_demand_q <= 1'b1;
          s1_paddr_q     <= req_paddr_i;
          s1_set_q       <= s0_dem_set_c;
          s1_qword_q     <= s0_dem_qword_c;
          s1_hw_off_q    <= s0_dem_hw_off_c;
        end else if (s0_fdip_probe_fire_c) begin
          s1_valid_q     <= 1'b1;
          s1_is_demand_q <= 1'b0;
          s1_paddr_q     <= fdip_pref_paddr_i;
          s1_set_q       <= fdip_set_c;
          s1_qword_q     <= 2'd0;
          s1_hw_off_q    <= 3'd0;
        end else begin
          s1_valid_q <= 1'b0;
        end
      end

      // ----------------------------------------------------------------------
      // E. FENCE.I & L2 Snoop-Filter Dual-Color Back-Invalidate
      // ----------------------------------------------------------------------
      if (fencei_valid_i) begin
        valid_q        <= '0;
        pref_way_q     <= '0;
        recent_valid_q <= {RECENT_NUM{1'b0}};
        recent_ptr_q   <= {RECENT_W{1'b0}};
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (mshr_q[m].state == IM_RD_REQ) begin
            mshr_q[m].state <= IM_FREE;
          end else if (mshr_q[m].state == IM_RD_WAIT) begin
            mshr_q[m].inv_on_fill <= 1'b1;
          end else if (mshr_q[m].state == IM_INSTALL) begin
            if (!(inst_active_q && (inst_mshr_q == m[MSHR_W-1:0]))) begin
              mshr_q[m].state <= IM_FREE;
            end
          end
        end
      end

      if (backinv_valid_i) begin
        valid_q[backinv_set_c]        <= {WAYS{1'b0}};
        valid_q[backinv_alt_set_c]    <= {WAYS{1'b0}};
        pref_way_q[backinv_set_c]     <= {WAYS{1'b0}};
        pref_way_q[backinv_alt_set_c] <= {WAYS{1'b0}};
        for (int r = 0; r < RECENT_NUM; r++) begin
          if (recent_line_q[r][PAGE_IDX_W-1:0] == backinv_pset_c) begin
            recent_valid_q[r] <= 1'b0;
          end
        end
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (mshr_q[m].set_idx[PAGE_IDX_W-1:0] == backinv_pset_c) begin
            if (mshr_q[m].state == IM_RD_WAIT) begin
              mshr_q[m].inv_on_fill <= 1'b1;
            end else if (mshr_q[m].state == IM_INSTALL) begin
              if (!(inst_active_q && (inst_mshr_q == m[MSHR_W-1:0]))) begin
                mshr_q[m].state <= IM_FREE;
              end
            end
          end
        end
      end
    end
  end

  wire unused_ic_ok = CFG_ICACHE_PREF ^ (^req_vaddr_i[VELA_XLEN-1:LINE_OFF_W+IDX_W]) ^ (^req_vaddr_i[3:0]) ^
                      (^s1_paddr_q[LINE_OFF_W+PAGE_IDX_W-1:0]) ^ (^fdip_pref_paddr_i) ^
                      (^backinv_paddr_i) ^ (^dem_mshr_q) ^ (^mem_rsp_i.id[3:MSHR_W]) ^ fdip_pref_va_color_i ^
                      (^rd_req_mshr_c) ^ (^inst_pick_mshr_c) ^ (^inst_cur_mshr_c);
endmodule

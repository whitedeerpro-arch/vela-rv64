// SPDX-License-Identifier: MIT
// Vela-RV64 32 KB 8-Way VIPT Write-Back Non-Blocking L1 Data Cache
// - Geometry: 64 Sets x 8 Ways x 64B Line = 32 KB (PA[11:6] == VA[11:6], zero VIPT aliasing)
// - Parameterized MSHR_NUM (supports 1, 2, 4, 8 for non-blocking ablation sweeps)
// - 1-cycle hit response (read & write hit, marks dirty on write)
// - Non-blocking hit-under-miss & up to MSHR_NUM concurrent misses to distinct cache lines
// - 4-beat 128-bit burst writeback for dirty victims + 4-beat burst refill (id = mshr_idx[3:0])
// - Direct uncached MMIO forwarding (CLINT/PLIC/UART/Timer/SysCon) via mmio_req_o / mmio_rsp_i
// - Cacheable RAM (RW) + BootROM (RO, write returns error), plus clean fence_flush_i dirty writeback
// - clean Clean (Verilator 4.028 -Wall, tooling -> Verilator, simulation 2018.09)

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_dcache #(
  parameter int SETS              = VELA_DCACHE_SETS,
  parameter int WAYS              = VELA_DCACHE_WAYS,
  parameter int MSHR_NUM          = VELA_DCACHE_MSHR_NUM,
  parameter int LINE_BYTES        = VELA_LINE_BYTES,
  parameter bit CFG_MSHR_COALESCE = 1'b0,
  parameter bit CFG_PIPE_ST_DRAIN = 1'b1,
  parameter bit CFG_L1D_8BANK_XOR = 1'b1,
  parameter bit CFG_BERTI_V6      = 1'b1,
  parameter bit CFG_DC_FAST_FILL  = 1'b1,
  parameter bit CFG_WC_MSHR       = 1'b1
) (
  input  logic                      clk_i,
  input  logic                      rst_ni,
  input  logic                      flush_i,
  input  logic                      fence_flush_i,

  // CPU Request Port 0 (Read / Write / AMO / MMIO)
  input  logic                      req_valid_i,
  input  logic                      req_we_i,
  input  logic                      req_va_color_i, // VA[12] for 64KB True VIPT S0 set indexing
  input  logic [VELA_PADDR_W-1:0]     req_paddr_i,
  input  logic [63:0]               req_wdata_i,
  input  logic [7:0]                req_wstrb_i,
  input  logic [VELA_DC_TAG_W-1:0]    req_tag_i,
  output logic                      req_ready_o,

  // CPU Response Port 0 (1-Cycle Hit / MSHR Refill / MMIO Response)
  output logic                      rsp_valid_o,
  output logic [63:0]               rsp_rdata_o,
  output logic [VELA_DC_TAG_W-1:0]    rsp_tag_o,
  output logic                      rsp_err_o,

  // CPU Request Port 1 (Read-Only Cacheable Load Port, 8-Bank XOR Interleaved + Same-DW Broadcast)
  input  logic                      req1_valid_i,
  input  logic                      req1_va_color_i, // VA[12] for 64KB True VIPT S0 set indexing
  input  logic [VELA_PADDR_W-1:0]     req1_paddr_i,
  input  logic [VELA_DC_TAG_W-1:0]    req1_tag_i,
  output logic                      req1_ready_o,

  // CPU Response Port 1 (1-Cycle Parallel Hit Response; misses allocate MSHR & return on Port 0)
  output logic                      rsp1_valid_o,
  output logic [63:0]               rsp1_rdata_o,
  output logic [VELA_DC_TAG_W-1:0]    rsp1_tag_o,
  output logic                      rsp1_err_o,

  // 128-bit 4-Beat Burst RAM Port
  output mem_burst_req_t            mem_req_o,
  input  logic                      mem_req_ready_i,
  input  mem_burst_rsp_t            mem_rsp_i,

  // 64-bit Uncached MMIO Port
  output mmio_req_t                 mmio_req_o,
  input  logic                      mmio_req_ready_i,
  input  mmio_rsp_t                 mmio_rsp_i,

  // Coherence-Ready L2 Snoop-Filter Back-Invalidate Hook
  input  logic                      backinv_valid_i,
  input  logic [VELA_PADDR_W-1:0]     backinv_paddr_i,

  // Performance Counters & Coherence Status
  output logic                      flushing_o,
  output logic                      mshr_pref_ok_o,
  // Berti v6 Closed-Loop Prefetch Feedback Pulses (4 x 1-bit)
  output logic                      dem_miss_o,
  output logic                      pref_useful_o,
  output logic                      pref_doa_o,
  output logic                      pref_red_o,
  output logic [31:0]               cnt_hit_o,
  output logic [31:0]               cnt_miss_o,
  output logic [31:0]               cnt_wb_o,
  output logic [31:0]               cnt_coalesce_o
);
  localparam int LINE_OFF_W = $clog2(LINE_BYTES);
  localparam int IDX_W      = (SETS > 1) ? $clog2(SETS) : 1;
  localparam int PAGE_IDX_W = (IDX_W > (12 - LINE_OFF_W)) ? (12 - LINE_OFF_W) : IDX_W;
  localparam int PAGE_SETS  = (1 << PAGE_IDX_W);
  localparam bit HAS_COLOR  = (IDX_W > PAGE_IDX_W);
  localparam logic [IDX_W-1:0] COLOR_FLIP_MASK =
      HAS_COLOR ? ({{(IDX_W-1){1'b0}}, 1'b1} << PAGE_IDX_W) : {IDX_W{1'b0}};
  localparam int WAY_W      = (WAYS > 1) ? $clog2(WAYS) : 1;
  localparam int TAG_W      = VELA_PADDR_W - PAGE_IDX_W - LINE_OFF_W; // Full PPN (28b) for 64KB True VIPT
  localparam int LINE_ADDR_W = VELA_PADDR_W - LINE_OFF_W;
  localparam int BEATS      = LINE_BYTES / (VELA_BUS_DATA_W / 8);
  localparam int BEAT_W     = (BEATS > 1) ? $clog2(BEATS) : 1;
  localparam int BANK_DEPTH = SETS * 2;
  localparam int BANK_AW    = IDX_W + 1;
  localparam int MSHR_W     = (MSHR_NUM > 1) ? $clog2(MSHR_NUM) : 1;
  localparam int COALESCE_W = 3;
  localparam bit FAST_8B_FILL = CFG_L1D_8BANK_XOR && CFG_DC_FAST_FILL;

  // --------------------------------------------------------------------------
  // 1. State Encodings & Struct Definitions
  // --------------------------------------------------------------------------
  typedef enum logic [2:0] {
    MSHR_FREE       = 3'd0,
    MSHR_WB_WAIT    = 3'd1,
    MSHR_WB_BUSY    = 3'd2,
    MSHR_RD_REQ     = 3'd3,
    MSHR_RD_WAIT    = 3'd4,
    MSHR_INSTALL    = 3'd5,
    MSHR_ALIAS_WAIT = 3'd6, // 64KB True VIPT: probe opposite-color set for synonym
    MSHR_ALIAS_BUSY = 3'd7  // 1-cycle synchronous tag check in progress
  } mshr_state_e;

  typedef struct packed {
    logic [2:0]          state;
    logic [IDX_W-1:0]    set_idx;
    logic [TAG_W-1:0]    tag;
    logic [WAY_W-1:0]    way;
    logic                we;
    logic [2:0]          dword;      // paddr[5:3]
    logic [63:0]         wdata;
    logic [7:0]          wstrb;
    logic [VELA_DC_TAG_W-1:0] req_tag;
    logic                wb_pending;
    logic [TAG_W-1:0]    wb_tag;
    logic                alias_done; // 1 once opposite-color synonym check/eviction completes
    logic [BEAT_W-1:0]   beat_cnt;
    logic                err;
    logic                flushed;
    logic                cwf_sent;
  } mshr_entry_t;

  // Flat packed secondary read waiter payload (3 slots per MSHR, clean safe)
  typedef struct packed {
    logic [2:0]          dw0;
    logic [VELA_DC_TAG_W-1:0] tag0;
    logic [2:0]          dw1;
    logic [VELA_DC_TAG_W-1:0] tag1;
    logic [2:0]          dw2;
    logic [VELA_DC_TAG_W-1:0] tag2;
  } mshr_sec_pay_t;

  typedef enum logic [1:0] {
    WB_IDLE    = 2'd0,
    WB_CAPTURE = 2'd1,
    WB_SEND    = 2'd2
  } wb_state_e;

  typedef enum logic [1:0] {
    FL_IDLE     = 2'd0,
    FL_SCAN     = 2'd1,
    FL_TAG_WAIT = 2'd2,
    FL_WB_WAIT  = 2'd3
  } flush_state_e;

  typedef enum logic [1:0] {
    MMIO_IDLE = 2'd0,
    MMIO_REQ  = 2'd1,
    MMIO_WAIT = 2'd2,
    MMIO_RSP  = 2'd3
  } mmio_state_e;

  // --------------------------------------------------------------------------
  // 2. Registers & Control Arrays
  // --------------------------------------------------------------------------
  // Metadata arrays (2D packed for clean 1-line async reset across 128+ sets)
  logic [SETS-1:0][WAYS-1:0]  valid_q;
  logic [SETS-1:0][WAYS-1:0]  dirty_q;
  logic [SETS-1:0][WAYS-1:0]  pref_q;
  logic [SETS-1:0][6:0]       plru_q;
  logic [SETS-1:0][WAY_W-1:0] rr_q;

  // S1 Pipeline Registers (Port 0 & Port 1)
  logic                    s1_valid_q;
  logic                    s1_we_q;
  logic                    s1_va_color_q;
  logic [VELA_PADDR_W-1:0]   s1_paddr_q;
  logic [63:0]             s1_wdata_q;
  logic [7:0]              s1_wstrb_q;
  logic [VELA_DC_TAG_W-1:0]  s1_req_tag_q;

  logic                    s1_p1_valid_q;
  logic                    s1_p1_va_color_q;
  logic [VELA_PADDR_W-1:0]   s1_p1_paddr_q;
  logic [VELA_DC_TAG_W-1:0]  s1_p1_req_tag_q;

  // 1-Bit Color VIPT Opposite-Color Synonym Probe Pipeline + 64-Bit Exact Miscolor Page-Set Filter
  logic                    alias_chk_q;
  logic [MSHR_W-1:0]       alias_mshr_q;
  logic [PAGE_SETS-1:0]    miscolor_pset_q; // Bit[pset]=1 iff any VA[12]!=PA[12] line ever entered pset

  // MSHR Table, Secondary Read Coalescing Tables, Write-Combining Buffers & Unreset 64B Line Buffers
  mshr_entry_t             mshr_q          [0:MSHR_NUM-1];
  logic [COALESCE_W-1:0]   mshr_sec_v_q    [0:MSHR_NUM-1];
  logic [COALESCE_W-1:0]   mshr_sec_fl_q   [0:MSHR_NUM-1];
  mshr_sec_pay_t           mshr_sec_pay_q  [0:MSHR_NUM-1]; // Unreset payload
  logic [511:0]            mshr_data_q     [0:MSHR_NUM-1]; // Unreset 64B line buffer
  logic [511:0]            mshr_wc_data_q  [0:MSHR_NUM-1]; // Unreset 64B write-combine buffer
  logic [63:0]             mshr_wc_mask_q  [0:MSHR_NUM-1]; // Per-byte write-combine valid mask
  logic                    s1_wc_valid_q;                  // 1-cycle secondary write-combine ack
  logic [VELA_DC_TAG_W-1:0]  s1_wc_tag_q;

  // MSHR Install Engine
  logic                    inst_active_q;
  logic [MSHR_W-1:0]       inst_mshr_q;
  logic [BEAT_W-1:0]       inst_beat_q;
  logic                    mshr_rsp_valid_q;
  logic                    mshr_rsp_we_q;
  logic [63:0]             mshr_rsp_rdata_q;
  logic [VELA_DC_TAG_W-1:0]  mshr_rsp_tag_q;
  logic                    mshr_rsp_err_q;

  // Shared 64B Writeback Engine (serves MSHR dirty evictions & fence_flush_i)
  wb_state_e               wb_st_q;
  logic                    wb_from_flush_q;
  logic [MSHR_W-1:0]       wb_mshr_q;
  logic [IDX_W-1:0]        wb_set_q;
  logic [WAY_W-1:0]        wb_way_q;
  logic [TAG_W-1:0]        wb_tag_q;
  logic [2:0]              wb_cap_cnt_q;
  logic [BEAT_W-1:0]       wb_beat_q;
  logic [511:0]            wb_buf_q;

  // Dirty-Line Fence Flush Scanner
  logic                    flush_req_q;
  flush_state_e            fl_st_q;
  logic [IDX_W-1:0]        fl_set_q;
  logic [WAY_W-1:0]        fl_way_q;

  // Uncached MMIO Channel FSM
  mmio_state_e             mmio_st_q;
  logic                    mmio_we_q;
  logic [VELA_PADDR_W-1:0]   mmio_addr_q;
  logic [63:0]             mmio_wdata_q;
  logic [7:0]              mmio_wstrb_q;
  logic [VELA_DC_TAG_W-1:0]  mmio_tag_q;
  logic                    mmio_flushed_q;
  logic [63:0]             mmio_rdata_q;
  logic                    mmio_err_q;

  // Performance Counters
  logic [31:0]             cnt_hit_q;
  logic [31:0]             cnt_miss_q;
  logic [31:0]             cnt_wb_q;
  logic [31:0]             cnt_coalesce_q;
  assign cnt_hit_o      = cnt_hit_q;
  assign cnt_miss_o     = cnt_miss_q;
  assign cnt_wb_o       = cnt_wb_q;
  assign cnt_coalesce_o = cnt_coalesce_q;

  // --------------------------------------------------------------------------
  // 3. Address Decoding & Helper Functions
  // --------------------------------------------------------------------------
  logic                    s0_is_ram_c;
  logic                    s0_is_bootrom_c;
  logic                    s0_is_cacheable_c;
  logic [IDX_W-1:0]        s0_set_c;
  logic [TAG_W-1:0]        s0_tag_c;
  logic [2:0]              s0_bank_c;

  // True VIPT Set Index (VA[12] + PA[11:6]) & Physical Line Reconstruction Helpers
  function automatic logic [IDX_W-1:0] make_vipt_set(
    input logic [PAGE_IDX_W-1:0] pset,
    input logic                  va_col
  );
    logic [IDX_W-1:0] s;
    s = {IDX_W{1'b0}};
    s[PAGE_IDX_W-1:0] = pset;
    if (HAS_COLOR) begin
      s[IDX_W-1] = va_col;
    end
    make_vipt_set = s;
  endfunction

  function automatic logic [LINE_ADDR_W-1:0] make_line_addr(
    input logic [TAG_W-1:0]      t,
    input logic [PAGE_IDX_W-1:0] pset
  );
    make_line_addr = {t, pset};
  endfunction

  // True VIPT 8-Bank XOR Hash (uses ONLY VA/page-offset bits VA[12:3]; ZERO TLB PA dependency in S0!)
  function automatic logic [2:0] calc_bank8_xor(
    input logic [2:0]       dw,
    input logic [IDX_W-1:0] set_i
  );
    logic [2:0] s_lo, s_hi, s_col;
    s_lo  = 3'd0;
    s_hi  = 3'd0;
    s_col = 3'd0;
    for (int i = 0; i < 3; i++) begin
      if (i < PAGE_IDX_W)       s_lo[i] = set_i[i];
      if ((i + 3) < PAGE_IDX_W) s_hi[i] = set_i[i + 3];
    end
    if (HAS_COLOR) begin
      s_col = {2'b00, set_i[IDX_W-1]};
    end
    calc_bank8_xor = dw ^ s_lo ^ s_hi ^ s_col;
  endfunction

  assign s0_is_ram_c       = (req_paddr_i >= SOC_RAM_BASE) && (req_paddr_i <= SOC_RAM_END);
  assign s0_is_bootrom_c   = (req_paddr_i >= SOC_BOOTROM_BASE) && (req_paddr_i <= SOC_BOOTROM_END);
  assign s0_is_cacheable_c = s0_is_ram_c || s0_is_bootrom_c;
  assign s0_set_c          = make_vipt_set(req_paddr_i[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W], req_va_color_i);
  assign s0_tag_c          = req_paddr_i[VELA_PADDR_W - 1 : LINE_OFF_W + PAGE_IDX_W];
  assign s0_bank_c         = CFG_L1D_8BANK_XOR
                             ? calc_bank8_xor(req_paddr_i[5:3], s0_set_c)
                             : {1'b0, req_paddr_i[4:3]};

  logic                    s0_p1_is_ram_c;
  logic                    s0_p1_is_bootrom_c;
  logic                    s0_p1_is_cacheable_c;
  logic [IDX_W-1:0]        s0_p1_set_c;
  logic [TAG_W-1:0]        s0_p1_tag_c;
  logic [2:0]              s0_p1_bank_c;

  assign s0_p1_is_ram_c       = (req1_paddr_i >= SOC_RAM_BASE) && (req1_paddr_i <= SOC_RAM_END);
  assign s0_p1_is_bootrom_c   = (req1_paddr_i >= SOC_BOOTROM_BASE) && (req1_paddr_i <= SOC_BOOTROM_END);
  assign s0_p1_is_cacheable_c = s0_p1_is_ram_c || s0_p1_is_bootrom_c;
  assign s0_p1_set_c          = make_vipt_set(req1_paddr_i[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W], req1_va_color_i);
  assign s0_p1_tag_c          = req1_paddr_i[VELA_PADDR_W - 1 : LINE_OFF_W + PAGE_IDX_W];
  assign s0_p1_bank_c         = CFG_L1D_8BANK_XOR
                                ? calc_bank8_xor(req1_paddr_i[5:3], s0_p1_set_c)
                                : {1'b0, req1_paddr_i[4:3]};

  logic                    s1_is_ram_c;
  logic                    s1_is_bootrom_c;
  logic                    s1_is_cacheable_c;
  logic                    s1_ro_err_c;
  logic [IDX_W-1:0]        s1_set_c;
  logic [TAG_W-1:0]        s1_tag_c;
  logic [2:0]              s1_bank_c;

  assign s1_is_ram_c       = (s1_paddr_q >= SOC_RAM_BASE) && (s1_paddr_q <= SOC_RAM_END);
  assign s1_is_bootrom_c   = (s1_paddr_q >= SOC_BOOTROM_BASE) && (s1_paddr_q <= SOC_BOOTROM_END);
  assign s1_is_cacheable_c = s1_is_ram_c || s1_is_bootrom_c;
  assign s1_ro_err_c       = s1_is_bootrom_c && s1_we_q;
  assign s1_set_c          = make_vipt_set(s1_paddr_q[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W], s1_va_color_q);
  assign s1_tag_c          = s1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W + PAGE_IDX_W];
  assign s1_bank_c         = CFG_L1D_8BANK_XOR
                             ? calc_bank8_xor(s1_paddr_q[5:3], s1_set_c)
                             : {1'b0, s1_paddr_q[4:3]};

  logic [IDX_W-1:0]        s1_p1_set_c;
  logic [TAG_W-1:0]        s1_p1_tag_c;
  logic [2:0]              s1_p1_bank_c;
  assign s1_p1_set_c       = make_vipt_set(s1_p1_paddr_q[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W], s1_p1_va_color_q);
  assign s1_p1_tag_c       = s1_p1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W + PAGE_IDX_W];
  assign s1_p1_bank_c      = CFG_L1D_8BANK_XOR
                             ? calc_bank8_xor(s1_p1_paddr_q[5:3], s1_p1_set_c)
                             : {1'b0, s1_p1_paddr_q[4:3]};

  logic [IDX_W-1:0]        backinv_set_c;
  logic [IDX_W-1:0]        backinv_alt_set_c;
  logic [PAGE_IDX_W-1:0]   backinv_pset_c;
  assign backinv_set_c     = backinv_paddr_i[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign backinv_alt_set_c = backinv_set_c ^ COLOR_FLIP_MASK;
  assign backinv_pset_c    = backinv_paddr_i[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W];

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

  // --------------------------------------------------------------------------
  // 4. MSHR Status Scans & Selection
  // --------------------------------------------------------------------------
  logic                    all_mshr_free_c;
  logic                    any_mshr_free_c;
  logic [3:0]              free_mshr_cnt_c;
  logic [MSHR_W-1:0]       free_mshr_idx_c;

  logic                    any_mshr_wb_wait_c;
  logic [MSHR_W-1:0]       wb_wait_mshr_idx_c;
  mshr_entry_t             wb_wait_mshr_c;

  logic                    any_mshr_alias_wait_c;
  logic [MSHR_W-1:0]       alias_wait_mshr_idx_c;
  mshr_entry_t             alias_wait_mshr_c;
  mshr_entry_t             alias_chk_mshr_c;

  logic                    any_mshr_rd_req_c;
  logic [MSHR_W-1:0]       rd_req_mshr_idx_c;
  mshr_entry_t             rd_req_mshr_c;

  logic                    any_mshr_install_c;
  logic [MSHR_W-1:0]       inst_pick_mshr_idx_c;
  mshr_entry_t             inst_pick_mshr_c;

  mshr_entry_t             inst_cur_mshr_c;
  logic [511:0]            inst_cur_line_c;
  logic [COALESCE_W-1:0]   inst_cur_sec_v_c;
  logic [COALESCE_W-1:0]   inst_cur_sec_fl_c;
  mshr_sec_pay_t           inst_cur_sec_pay_c;

  logic                    s0_mshr_hazard_c;
  logic                    s0_coalesce_hit_c;
  logic [MSHR_W-1:0]       s0_coalesce_mshr_c;
  logic [1:0]              s0_coalesce_slot_c;
  logic                    s0_p1_mshr_hazard_c;
  logic                    s0_p1_coalesce_hit_c;
  logic [MSHR_W-1:0]       s0_p1_coalesce_mshr_c;
  logic [1:0]              s0_p1_coalesce_slot_c;
  logic                    s0_wc_hit_c;
  logic [MSHR_W-1:0]       s0_wc_mshr_c;
  logic [WAYS-1:0]         s1_way_reserved_c;
  logic [WAYS-1:0]         s1_p1_way_reserved_c;

  always_comb begin
    logic found_dem_wb, found_pref_wb;
    logic [MSHR_W-1:0] dem_wb_idx, pref_wb_idx;
    logic found_dem_al, found_pref_al;
    logic [MSHR_W-1:0] dem_al_idx, pref_al_idx;
    logic found_dem_rd, found_pref_rd;
    logic [MSHR_W-1:0] dem_rd_idx, pref_rd_idx;
    logic found_dem_in, found_pref_in;
    logic [MSHR_W-1:0] dem_in_idx, pref_in_idx;

    all_mshr_free_c      = 1'b1;
    any_mshr_free_c      = 1'b0;
    free_mshr_cnt_c      = 4'd0;
    free_mshr_idx_c      = {MSHR_W{1'b0}};

    found_dem_wb         = 1'b0; found_pref_wb = 1'b0;
    dem_wb_idx           = {MSHR_W{1'b0}}; pref_wb_idx = {MSHR_W{1'b0}};
    found_dem_al         = 1'b0; found_pref_al = 1'b0;
    dem_al_idx           = {MSHR_W{1'b0}}; pref_al_idx = {MSHR_W{1'b0}};
    found_dem_rd         = 1'b0; found_pref_rd = 1'b0;
    dem_rd_idx           = {MSHR_W{1'b0}}; pref_rd_idx = {MSHR_W{1'b0}};
    found_dem_in         = 1'b0; found_pref_in = 1'b0;
    dem_in_idx           = {MSHR_W{1'b0}}; pref_in_idx = {MSHR_W{1'b0}};

    alias_chk_mshr_c     = '0;

    inst_cur_mshr_c      = '0;
    inst_cur_line_c      = 512'd0;
    inst_cur_sec_v_c     = {COALESCE_W{1'b0}};
    inst_cur_sec_fl_c    = {COALESCE_W{1'b0}};
    inst_cur_sec_pay_c   = '0;

    s1_way_reserved_c      = {WAYS{1'b0}};
    s1_p1_way_reserved_c   = {WAYS{1'b0}};

    for (int m = 0; m < MSHR_NUM; m++) begin
      if (mshr_q[m].state != MSHR_FREE) begin
        all_mshr_free_c = 1'b0;

        // Reserve active MSHR's {set, way} so another concurrent miss to same set picks a distinct way
        if (mshr_q[m].set_idx == s1_set_c) begin
          s1_way_reserved_c[mshr_q[m].way] = 1'b1;
        end
        if (mshr_q[m].set_idx == s1_p1_set_c) begin
          s1_p1_way_reserved_c[mshr_q[m].way] = 1'b1;
        end
      end else begin
        free_mshr_cnt_c = free_mshr_cnt_c + 4'd1;
        if (!any_mshr_free_c) begin
          any_mshr_free_c = 1'b1;
          free_mshr_idx_c = m[MSHR_W-1:0];
        end
      end

      if (mshr_q[m].state == MSHR_WB_WAIT) begin
        logic m_is_dem_wb;
        m_is_dem_wb = mshr_q[m].we || (mshr_q[m].req_tag != VELA_DC_TAG_PREF) ||
                      (mshr_sec_v_q[m] != {COALESCE_W{1'b0}});
        if (m_is_dem_wb && !found_dem_wb) begin
          found_dem_wb = 1'b1; dem_wb_idx = m[MSHR_W-1:0];
        end else if (!m_is_dem_wb && !found_pref_wb) begin
          found_pref_wb = 1'b1; pref_wb_idx = m[MSHR_W-1:0];
        end
      end

      if (mshr_q[m].state == MSHR_ALIAS_WAIT) begin
        logic m_is_dem_al;
        m_is_dem_al = mshr_q[m].we || (mshr_q[m].req_tag != VELA_DC_TAG_PREF) ||
                      (mshr_sec_v_q[m] != {COALESCE_W{1'b0}});
        if (m_is_dem_al && !found_dem_al) begin
          found_dem_al = 1'b1; dem_al_idx = m[MSHR_W-1:0];
        end else if (!m_is_dem_al && !found_pref_al) begin
          found_pref_al = 1'b1; pref_al_idx = m[MSHR_W-1:0];
        end
      end

      if (alias_mshr_q == m[MSHR_W-1:0]) begin
        alias_chk_mshr_c = mshr_q[m];
      end

      if (mshr_q[m].state == MSHR_RD_REQ) begin
        logic rd_wb_conflict;
        logic m_is_dem_rd;
        m_is_dem_rd = mshr_q[m].we || (mshr_q[m].req_tag != VELA_DC_TAG_PREF) ||
                      (mshr_sec_v_q[m] != {COALESCE_W{1'b0}});
        rd_wb_conflict = (wb_st_q != WB_IDLE) &&
                         (make_line_addr(wb_tag_q, wb_set_q[PAGE_IDX_W-1:0]) ==
                          make_line_addr(mshr_q[m].tag, mshr_q[m].set_idx[PAGE_IDX_W-1:0]));
        for (int k = 0; k < MSHR_NUM; k++) begin
          if ((mshr_q[k].state != MSHR_FREE) && mshr_q[k].wb_pending &&
              (make_line_addr(mshr_q[k].wb_tag, mshr_q[k].set_idx[PAGE_IDX_W-1:0]) ==
               make_line_addr(mshr_q[m].tag, mshr_q[m].set_idx[PAGE_IDX_W-1:0]))) begin
            rd_wb_conflict = 1'b1;
          end
        end
        if (!rd_wb_conflict) begin
          if (m_is_dem_rd && !found_dem_rd) begin
            found_dem_rd = 1'b1; dem_rd_idx = m[MSHR_W-1:0];
          end else if (!m_is_dem_rd && !found_pref_rd) begin
            found_pref_rd = 1'b1; pref_rd_idx = m[MSHR_W-1:0];
          end
        end
      end

      if (mshr_q[m].state == MSHR_INSTALL) begin
        logic m_is_dem_in;
        m_is_dem_in = mshr_q[m].we || (mshr_q[m].req_tag != VELA_DC_TAG_PREF) ||
                      (mshr_sec_v_q[m] != {COALESCE_W{1'b0}});
        if (m_is_dem_in && !found_dem_in) begin
          found_dem_in = 1'b1; dem_in_idx = m[MSHR_W-1:0];
        end else if (!m_is_dem_in && !found_pref_in) begin
          found_pref_in = 1'b1; pref_in_idx = m[MSHR_W-1:0];
        end
      end

      if (inst_mshr_q == m[MSHR_W-1:0]) begin
        inst_cur_mshr_c    = mshr_q[m];
        for (int b = 0; b < 64; b++) begin
          inst_cur_line_c[b*8 +: 8] = (CFG_WC_MSHR && mshr_q[m].we && mshr_wc_mask_q[m][b])
                                      ? mshr_wc_data_q[m][b*8 +: 8]
                                      : mshr_data_q[m][b*8 +: 8];
        end
        inst_cur_sec_v_c   = mshr_sec_v_q[m];
        inst_cur_sec_fl_c  = mshr_sec_fl_q[m];
        inst_cur_sec_pay_c = mshr_sec_pay_q[m];
      end
    end

    any_mshr_wb_wait_c    = found_dem_wb || found_pref_wb;
    wb_wait_mshr_idx_c    = (CFG_DC_FAST_FILL && found_dem_wb) ? dem_wb_idx : (found_pref_wb ? pref_wb_idx : dem_wb_idx);
    wb_wait_mshr_c        = mshr_q[wb_wait_mshr_idx_c];

    any_mshr_alias_wait_c = found_dem_al || found_pref_al;
    alias_wait_mshr_idx_c = (CFG_DC_FAST_FILL && found_dem_al) ? dem_al_idx : (found_pref_al ? pref_al_idx : dem_al_idx);
    alias_wait_mshr_c     = mshr_q[alias_wait_mshr_idx_c];

    any_mshr_rd_req_c     = found_dem_rd || found_pref_rd;
    rd_req_mshr_idx_c     = (CFG_DC_FAST_FILL && found_dem_rd) ? dem_rd_idx : (found_pref_rd ? pref_rd_idx : dem_rd_idx);
    rd_req_mshr_c         = mshr_q[rd_req_mshr_idx_c];

    any_mshr_install_c    = found_dem_in || found_pref_in;
    inst_pick_mshr_idx_c  = (CFG_DC_FAST_FILL && found_dem_in) ? dem_in_idx : (found_pref_in ? pref_in_idx : dem_in_idx);
    inst_pick_mshr_c      = mshr_q[inst_pick_mshr_idx_c];

    // Also reserve (wb_set_q, wb_way_q) while WB_CAPTURE is reading it (critical for dirty alias WB!)
    if (wb_st_q == WB_CAPTURE) begin
      if (wb_set_q == s1_set_c)    s1_way_reserved_c[wb_way_q]    = 1'b1;
      if (wb_set_q == s1_p1_set_c) s1_p1_way_reserved_c[wb_way_q] = 1'b1;
    end
  end

  // Separate S0 Port 0 & Port 1 MSHR hazard / read-coalesce / write-combine check (zero false UNOPTFLAT loop!)
  always_comb begin
    s0_mshr_hazard_c       = 1'b0;
    s0_coalesce_hit_c      = 1'b0;
    s0_coalesce_mshr_c     = {MSHR_W{1'b0}};
    s0_coalesce_slot_c     = 2'd0;
    s0_wc_hit_c            = 1'b0;
    s0_wc_mshr_c           = {MSHR_W{1'b0}};
    s0_p1_mshr_hazard_c    = 1'b0;
    s0_p1_coalesce_hit_c   = 1'b0;
    s0_p1_coalesce_mshr_c  = {MSHR_W{1'b0}};
    s0_p1_coalesce_slot_c  = 2'd0;

    for (int m = 0; m < MSHR_NUM; m++) begin
      if (mshr_q[m].state != MSHR_FREE) begin
        // S0 Port 0 line hazard vs secondary write-combining / read coalescing (full PA match across colors!)
        if (make_line_addr(mshr_q[m].tag, mshr_q[m].set_idx[PAGE_IDX_W-1:0]) == req_paddr_i[VELA_PADDR_W-1:LINE_OFF_W]) begin
          if (CFG_WC_MSHR && req_we_i && s0_is_cacheable_c && mshr_q[m].we && !mshr_q[m].flushed &&
              (mshr_q[m].set_idx == s0_set_c) &&
              ((mshr_q[m].state == MSHR_WB_WAIT)    || (mshr_q[m].state == MSHR_WB_BUSY) ||
               (mshr_q[m].state == MSHR_ALIAS_WAIT) || (mshr_q[m].state == MSHR_ALIAS_BUSY) ||
               (mshr_q[m].state == MSHR_RD_REQ)     || (mshr_q[m].state == MSHR_RD_WAIT)) &&
              !s0_wc_hit_c) begin
            s0_wc_hit_c  = 1'b1;
            s0_wc_mshr_c = m[MSHR_W-1:0];
          end else if (CFG_MSHR_COALESCE && !req_we_i && (req_tag_i != VELA_DC_TAG_PREF) && !mshr_q[m].we && !mshr_q[m].flushed &&
              ((mshr_q[m].state == MSHR_WB_WAIT)    || (mshr_q[m].state == MSHR_WB_BUSY) ||
               (mshr_q[m].state == MSHR_ALIAS_WAIT) || (mshr_q[m].state == MSHR_ALIAS_BUSY) ||
               (mshr_q[m].state == MSHR_RD_REQ)     || (mshr_q[m].state == MSHR_RD_WAIT)) &&
              (mshr_sec_v_q[m] != {COALESCE_W{1'b1}}) && !s0_coalesce_hit_c) begin
            s0_coalesce_hit_c  = 1'b1;
            s0_coalesce_mshr_c = m[MSHR_W-1:0];
            if (!mshr_sec_v_q[m][0])      s0_coalesce_slot_c = 2'd0;
            else if (!mshr_sec_v_q[m][1]) s0_coalesce_slot_c = 2'd1;
            else                          s0_coalesce_slot_c = 2'd2;
          end else begin
            s0_mshr_hazard_c = 1'b1;
          end
        end
        if (mshr_q[m].wb_pending &&
            (make_line_addr(mshr_q[m].wb_tag, mshr_q[m].set_idx[PAGE_IDX_W-1:0]) == req_paddr_i[VELA_PADDR_W-1:LINE_OFF_W])) begin
          s0_mshr_hazard_c = 1'b1;
        end

        // S0 Port 1 line hazard vs secondary read coalescing on active read MSHR (full PA match across colors!)
        if (make_line_addr(mshr_q[m].tag, mshr_q[m].set_idx[PAGE_IDX_W-1:0]) == req1_paddr_i[VELA_PADDR_W-1:LINE_OFF_W]) begin
          if (CFG_MSHR_COALESCE && !mshr_q[m].we && !mshr_q[m].flushed &&
              ((mshr_q[m].state == MSHR_WB_WAIT)    || (mshr_q[m].state == MSHR_WB_BUSY) ||
               (mshr_q[m].state == MSHR_ALIAS_WAIT) || (mshr_q[m].state == MSHR_ALIAS_BUSY) ||
               (mshr_q[m].state == MSHR_RD_REQ)     || (mshr_q[m].state == MSHR_RD_WAIT)) &&
              (mshr_sec_v_q[m] != {COALESCE_W{1'b1}}) && !s0_p1_coalesce_hit_c) begin
            s0_p1_coalesce_hit_c  = 1'b1;
            s0_p1_coalesce_mshr_c = m[MSHR_W-1:0];
            if (!mshr_sec_v_q[m][0])      s0_p1_coalesce_slot_c = 2'd0;
            else if (!mshr_sec_v_q[m][1]) s0_p1_coalesce_slot_c = 2'd1;
            else                          s0_p1_coalesce_slot_c = 2'd2;
          end else begin
            s0_p1_mshr_hazard_c = 1'b1;
          end
        end
        if (mshr_q[m].wb_pending &&
            (make_line_addr(mshr_q[m].wb_tag, mshr_q[m].set_idx[PAGE_IDX_W-1:0]) == req1_paddr_i[VELA_PADDR_W-1:LINE_OFF_W])) begin
          s0_p1_mshr_hazard_c = 1'b1;
        end
      end
    end
  end

  // Dirty-set skipping priority scan for fence_flush_i (0 wasted cycles on clean sets!)
  logic             fl_any_dirty_c;
  logic [IDX_W-1:0] fl_dirty_set_c;
  logic [WAY_W-1:0] fl_dirty_way_c;
  always_comb begin
    fl_any_dirty_c = 1'b0;
    fl_dirty_set_c = {IDX_W{1'b0}};
    fl_dirty_way_c = {WAY_W{1'b0}};
    for (int s = 0; s < SETS; s++) begin
      if (!fl_any_dirty_c && ((valid_q[s] & dirty_q[s]) != {WAYS{1'b0}})) begin
        fl_any_dirty_c = 1'b1;
        fl_dirty_set_c = s[IDX_W-1:0];
        for (int w = 0; w < WAYS; w++) begin
          if (valid_q[s][w] && dirty_q[s][w]) begin
            fl_dirty_way_c = w[WAY_W-1:0];
          end
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // 5. Per-Way Synchronous 4-Bank Single-Port 64-bit Data & 2R1W Tag Arrays
  //    (Bank = PA[4:3]: Zero dual-port data SRAM; 2 parallel loads on diff banks
  //     or same-dword broadcast hit in 1 cycle!)
  // --------------------------------------------------------------------------
  logic                    s0_coalesce_fire_c;
  logic                    s0_wc_fire_c;
  logic                    s0_cache_fire_c;
  logic                    s0_mmio_fire_c;
  logic                    s0_p1_coalesce_fire_c;
  logic                    s0_p1_cache_fire_c;
  logic                    p1_same_dw_c;
  logic                    p1_bank_conflict_c;

  logic                    s1_hit_c;
  logic [WAY_W-1:0]        s1_hit_way_c;
  logic [63:0]             s1_hit_rdata_c;
  logic                    s1_wr_hit_fire_c;

  logic                    s1_p1_hit_c;
  logic [WAY_W-1:0]        s1_p1_hit_way_c;
  logic [63:0]             s1_p1_hit_rdata_c;

  logic                    inst_data_wr_fire_c;
  logic                    inst_tag_wr_fire_c;
  logic                    wb_cap_rd_fire_c;
  logic                    fl_tag_rd_fire_c;
  logic                    alias_rd_fire_c;
  logic [IDX_W-1:0]        alias_wait_alt_set_c;
  logic [IDX_W-1:0]        alias_chk_alt_set_c;

  logic [WAYS-1:0][TAG_W-1:0] tag_rdata_c;
  logic [WAYS-1:0][TAG_W-1:0] tag1_rdata_c;
  logic [WAYS-1:0][TAG_W-1:0] alias_tag_rdata_c;
  logic [WAYS-1:0][63:0]      data_rdata0_c;
  logic [WAYS-1:0][63:0]      data_rdata1_c;
  logic [WAYS-1:0][127:0]     wb_rdata_c;
  logic [WAYS-1:0][511:0]     wb_line_rdata_c;

  logic [BEAT_W-1:0]          inst_last_beat_c;
  always_comb begin
    if (FAST_8B_FILL) begin
      if (inst_cur_mshr_c.we || !CFG_MSHR_COALESCE) inst_last_beat_c = 2'd0;
      else if (inst_cur_sec_v_c[2])                 inst_last_beat_c = 2'd3;
      else if (inst_cur_sec_v_c[1])                 inst_last_beat_c = 2'd2;
      else if (inst_cur_sec_v_c[0])                 inst_last_beat_c = 2'd1;
      else                                          inst_last_beat_c = 2'd0;
    end else begin
      inst_last_beat_c = BEATS[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1};
    end
  end

  assign inst_data_wr_fire_c  = inst_active_q && !inst_cur_mshr_c.err &&
                                (!FAST_8B_FILL || (inst_beat_q == {BEAT_W{1'b0}}));
  assign inst_tag_wr_fire_c   = inst_active_q && !inst_cur_mshr_c.err &&
                                (inst_beat_q == inst_last_beat_c);
  assign wb_cap_rd_fire_c     = (wb_st_q == WB_CAPTURE) &&
                                (FAST_8B_FILL ? (wb_cap_cnt_q == 3'd0) : (wb_cap_cnt_q < 3'd4));
  assign fl_tag_rd_fire_c     = (fl_st_q == FL_SCAN) && fl_any_dirty_c;
  assign alias_wait_alt_set_c = alias_wait_mshr_c.set_idx ^ COLOR_FLIP_MASK;
  assign alias_chk_alt_set_c  = alias_chk_mshr_c.set_idx  ^ COLOR_FLIP_MASK;

  logic [127:0] inst_wr_beat_c;
  assign inst_wr_beat_c = inst_cur_line_c[{inst_beat_q, 7'b0} +: 128];

  logic wb_cap_odd_c;
  assign wb_cap_odd_c = (wb_cap_cnt_q[1:0] == 2'd2) || (wb_cap_cnt_q[1:0] == 2'd0); // cap_idx = wb_cap_cnt_q-1 odd!

  // 8-Bank XOR-hashed line permutation masks (True VIPT: depends ONLY on set_idx!)
  logic [2:0] inst_xor_c;
  logic [2:0] wb_xor_c;
  logic [1:0] wb_cap_prev_beat_c;
  logic [2:0] wb_cap_lo_bank_c;
  logic [2:0] wb_cap_hi_bank_c;
  assign inst_xor_c         = calc_bank8_xor(3'd0, inst_cur_mshr_c.set_idx);
  assign wb_xor_c           = calc_bank8_xor(3'd0, wb_set_q);
  assign wb_cap_prev_beat_c = wb_cap_cnt_q[1:0] - 2'd1;
  assign wb_cap_lo_bank_c   = {wb_cap_prev_beat_c, 1'b0} ^ wb_xor_c;
  assign wb_cap_hi_bank_c   = {wb_cap_prev_beat_c, 1'b1} ^ wb_xor_c;

  genvar gw, gb;
  generate
    for (gw = 0; gw < WAYS; gw = gw + 1) begin : gen_dc_ways
      logic [TAG_W-1:0]   tag_mem [0:SETS-1];
      logic [TAG_W-1:0]   tag_q;
      logic [TAG_W-1:0]   tag1_q;
      logic [TAG_W-1:0]   alias_tag_q;

      logic               way_tag_we;
      logic               way_tag_rd;
      logic [IDX_W-1:0]   way_tag_addr;

      assign way_tag_we   = inst_tag_wr_fire_c && (inst_cur_mshr_c.way == gw[WAY_W-1:0]);
      assign way_tag_rd   = s0_cache_fire_c || (fl_tag_rd_fire_c && (fl_dirty_way_c == gw[WAY_W-1:0]));
      assign way_tag_addr = way_tag_we ? inst_cur_mshr_c.set_idx
                                       : (alias_rd_fire_c ? alias_wait_alt_set_c
                                                          : (fl_tag_rd_fire_c ? fl_dirty_set_c : s0_set_c));

      always_ff @(posedge clk_i) begin
        if (way_tag_we) begin
          tag_mem[way_tag_addr] <= inst_cur_mshr_c.tag;
          // Snoop-update S1 tag registers if stalled on the same set
          if (s1_valid_q && (inst_cur_mshr_c.set_idx == s1_set_c)) begin
            tag_q <= inst_cur_mshr_c.tag;
          end
          if (s1_p1_valid_q && (inst_cur_mshr_c.set_idx == s1_p1_set_c)) begin
            tag1_q <= inst_cur_mshr_c.tag;
          end
        end else begin
          if (alias_rd_fire_c) begin
            alias_tag_q <= tag_mem[way_tag_addr];
          end else if (way_tag_rd) begin
            tag_q <= tag_mem[way_tag_addr];
          end
          if (s0_p1_cache_fire_c) begin
            tag1_q <= tag_mem[s0_p1_set_c];
          end
        end
      end

      if (CFG_L1D_8BANK_XOR) begin : gen_banks_8xor
        // 8 single-port 64-bit banks per way (64 sets deep, same 32KB total SRAM!)
        // Bank = PA[5:3] ^ PA[8:6] ^ PA[14:12] ^ PA[17:15]: breaks 32B/64B/4KB/16KB/32KB SoA resonance
        logic [7:0][63:0] bank8_q;
        for (gb = 0; gb < 8; gb = gb + 1) begin : gen_b8
          logic [63:0]      bank_mem [0:SETS-1];
          logic             b_en;
          logic             b_we;
          logic [IDX_W-1:0] b_addr;
          logic [63:0]      b_wdata;
          logic [7:0]       b_wstrb;
          logic [63:0]      b_rdata_q;
          logic [2:0]       gb_unx_inst_c;
          logic [1:0]       gb_unx_wb_hi_c;

          assign gb_unx_inst_c  = gb[2:0] ^ inst_xor_c;
          assign gb_unx_wb_hi_c = gb[2:1] ^ wb_xor_c[2:1];

          always_comb begin
            b_en    = 1'b0;
            b_we    = 1'b0;
            b_addr  = {IDX_W{1'b0}};
            b_wdata = 64'd0;
            b_wstrb = 8'h00;

            if (s1_wr_hit_fire_c && (s1_hit_way_c == gw[WAY_W-1:0]) && (s1_bank_c == gb[2:0])) begin
              b_en    = 1'b1;
              b_we    = 1'b1;
              b_addr  = s1_set_c;
              b_wdata = s1_wdata_q;
              b_wstrb = s1_wstrb_q;
            end else if (inst_data_wr_fire_c && (inst_cur_mshr_c.way == gw[WAY_W-1:0]) &&
                         (FAST_8B_FILL || (gb_unx_inst_c[2:1] == inst_beat_q))) begin
              b_en    = 1'b1;
              b_we    = 1'b1;
              b_addr  = inst_cur_mshr_c.set_idx;
              b_wdata = FAST_8B_FILL
                        ? inst_cur_line_c[{gb_unx_inst_c, 6'b0} +: 64]
                        : (gb_unx_inst_c[0] ? inst_wr_beat_c[127:64] : inst_wr_beat_c[63:0]);
              b_wstrb = 8'hFF;
            end else if (wb_cap_rd_fire_c && (wb_way_q == gw[WAY_W-1:0]) &&
                         (FAST_8B_FILL || (gb_unx_wb_hi_c == wb_cap_cnt_q[1:0]))) begin
              b_en    = 1'b1;
              b_we    = 1'b0;
              b_addr  = wb_set_q;
            end else if (s0_cache_fire_c && !(CFG_PIPE_ST_DRAIN && req_we_i) && (s0_bank_c == gb[2:0])) begin
              b_en    = 1'b1;
              b_we    = 1'b0;
              b_addr  = s0_set_c;
            end else if (s0_p1_cache_fire_c && !p1_same_dw_c && (s0_p1_bank_c == gb[2:0])) begin
              b_en    = 1'b1;
              b_we    = 1'b0;
              b_addr  = s0_p1_set_c;
            end
          end

          always_ff @(posedge clk_i) begin
            if (b_en) begin
              if (b_we) begin
                for (int k = 0; k < 8; k++) begin
                  if (b_wstrb[k]) begin
                    bank_mem[b_addr][k*8 +: 8] <= b_wdata[k*8 +: 8];
                  end
                end
              end else begin
                b_rdata_q <= bank_mem[b_addr];
              end
            end
          end

          assign bank8_q[gb] = b_rdata_q;
        end

        assign data_rdata0_c[gw] = bank8_q[s1_bank_c];
        assign data_rdata1_c[gw] = bank8_q[s1_p1_bank_c];
        assign wb_rdata_c[gw]    = {bank8_q[wb_cap_hi_bank_c], bank8_q[wb_cap_lo_bank_c]};
        always_comb begin
          logic [2:0] b_idx;
          for (int dw = 0; dw < 8; dw++) begin
            b_idx = dw[2:0] ^ wb_xor_c;
            wb_line_rdata_c[gw][{dw[2:0], 6'b0} +: 64] = bank8_q[b_idx];
          end
        end
      end else begin : gen_banks_4
        logic [3:0][63:0] bank_q;
        for (gb = 0; gb < 4; gb = gb + 1) begin : gen_banks
          logic [63:0]         bank_mem [0:BANK_DEPTH-1];
          logic                b_en;
          logic                b_we;
          logic [BANK_AW-1:0]  b_addr;
          logic [63:0]         b_wdata;
          logic [7:0]          b_wstrb;
          logic [63:0]         b_rdata_q;

          always_comb begin
            b_en    = 1'b0;
            b_we    = 1'b0;
            b_addr  = {BANK_AW{1'b0}};
            b_wdata = 64'd0;
            b_wstrb = 8'h00;

            if (s1_wr_hit_fire_c && (s1_hit_way_c == gw[WAY_W-1:0]) && (s1_bank_c[1:0] == gb[1:0])) begin
              b_en    = 1'b1;
              b_we    = 1'b1;
              b_addr  = {s1_set_c, s1_paddr_q[5]};
              b_wdata = s1_wdata_q;
              b_wstrb = s1_wstrb_q;
            end else if (inst_data_wr_fire_c && (inst_cur_mshr_c.way == gw[WAY_W-1:0]) && (inst_beat_q[0] == gb[1])) begin
              b_en    = 1'b1;
              b_we    = 1'b1;
              b_addr  = {inst_cur_mshr_c.set_idx, inst_beat_q[1]};
              b_wdata = gb[0] ? inst_wr_beat_c[127:64] : inst_wr_beat_c[63:0];
              b_wstrb = 8'hFF;
            end else if (wb_cap_rd_fire_c && (wb_way_q == gw[WAY_W-1:0]) && (wb_cap_cnt_q[0] == gb[1])) begin
              b_en    = 1'b1;
              b_we    = 1'b0;
              b_addr  = {wb_set_q, wb_cap_cnt_q[1]};
            end else if (s0_cache_fire_c && !(CFG_PIPE_ST_DRAIN && req_we_i) && (s0_bank_c[1:0] == gb[1:0])) begin
              b_en    = 1'b1;
              b_we    = 1'b0;
              b_addr  = {s0_set_c, req_paddr_i[5]};
            end else if (s0_p1_cache_fire_c && !p1_same_dw_c && (s0_p1_bank_c[1:0] == gb[1:0])) begin
              b_en    = 1'b1;
              b_we    = 1'b0;
              b_addr  = {s0_p1_set_c, req1_paddr_i[5]};
            end
          end

          always_ff @(posedge clk_i) begin
            if (b_en) begin
              if (b_we) begin
                for (int k = 0; k < 8; k++) begin
                  if (b_wstrb[k]) begin
                    bank_mem[b_addr][k*8 +: 8] <= b_wdata[k*8 +: 8];
                  end
                end
              end else begin
                b_rdata_q <= bank_mem[b_addr];
              end
            end
          end

          assign bank_q[gb] = b_rdata_q;
        end

        assign data_rdata0_c[gw]   = bank_q[s1_bank_c[1:0]];
        assign data_rdata1_c[gw]   = bank_q[s1_p1_bank_c[1:0]];
        assign wb_rdata_c[gw]      = wb_cap_odd_c ? {bank_q[3], bank_q[2]} : {bank_q[1], bank_q[0]};
        assign wb_line_rdata_c[gw] = 512'd0;
      end

      assign tag_rdata_c[gw]       = tag_q;
      assign tag1_rdata_c[gw]      = tag1_q;
      assign alias_tag_rdata_c[gw] = alias_tag_q;
    end
  endgenerate

  // Opposite-Color VIPT Synonym Match Resolution (1-cycle after alias_rd_fire_c)
  logic             alias_hit_c;
  logic [WAY_W-1:0] alias_hit_way_c;
  logic             alias_hit_dirty_c;
  always_comb begin
    alias_hit_c       = 1'b0;
    alias_hit_way_c   = {WAY_W{1'b0}};
    alias_hit_dirty_c = 1'b0;
    if (HAS_COLOR && alias_chk_q) begin
      for (int w = 0; w < WAYS; w++) begin
        if (valid_q[alias_chk_alt_set_c][w] && (alias_tag_rdata_c[w] == alias_chk_mshr_c.tag)) begin
          alias_hit_c       = 1'b1;
          alias_hit_way_c   = w[WAY_W-1:0];
          alias_hit_dirty_c = dirty_q[alias_chk_alt_set_c][w];
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // 6. S1 Tag Compare (Port 0 & Port 1), Victim Selection & Handshake Control
  // --------------------------------------------------------------------------
  always_comb begin
    s1_hit_c       = 1'b0;
    s1_hit_way_c   = {WAY_W{1'b0}};
    s1_hit_rdata_c = 64'd0;
    if (s1_valid_q && s1_is_cacheable_c && !s1_ro_err_c) begin
      for (int w = 0; w < WAYS; w++) begin
        if (valid_q[s1_set_c][w] && (tag_rdata_c[w] == s1_tag_c) &&
            !(backinv_valid_i && (s1_set_c[PAGE_IDX_W-1:0] == backinv_pset_c) && !dirty_q[s1_set_c][w])) begin
          s1_hit_c       = 1'b1;
          s1_hit_way_c   = w[WAY_W-1:0];
          s1_hit_rdata_c = data_rdata0_c[w];
        end
      end
    end
  end

  always_comb begin
    s1_p1_hit_c       = 1'b0;
    s1_p1_hit_way_c   = {WAY_W{1'b0}};
    s1_p1_hit_rdata_c = 64'd0;
    if (s1_p1_valid_q) begin
      for (int w = 0; w < WAYS; w++) begin
        if (valid_q[s1_p1_set_c][w] && (tag1_rdata_c[w] == s1_p1_tag_c) &&
            !(backinv_valid_i && (s1_p1_set_c[PAGE_IDX_W-1:0] == backinv_pset_c) && !dirty_q[s1_p1_set_c][w])) begin
          s1_p1_hit_c       = 1'b1;
          s1_p1_hit_way_c   = w[WAY_W-1:0];
          s1_p1_hit_rdata_c = data_rdata1_c[w];
        end
      end
    end
  end

  assign s1_wr_hit_fire_c = s1_valid_q && s1_hit_c && s1_we_q && s1_is_ram_c;

  // Victim Way Selection for S1 Miss (excluding ways reserved by active MSHRs or opposite-port S1 hit in same set)
  logic [WAYS-1:0]  s1_eff_way_reserved_c;
  logic [WAYS-1:0]  s1_p1_eff_way_reserved_c;
  always_comb begin
    s1_eff_way_reserved_c    = s1_way_reserved_c;
    s1_p1_eff_way_reserved_c = s1_p1_way_reserved_c;
    if (s1_p1_valid_q && s1_p1_hit_c && (s1_p1_set_c == s1_set_c)) begin
      s1_eff_way_reserved_c[s1_p1_hit_way_c] = 1'b1;
    end
    if (s1_valid_q && s1_hit_c && (s1_set_c == s1_p1_set_c)) begin
      s1_p1_eff_way_reserved_c[s1_hit_way_c] = 1'b1;
    end
  end

  logic             s1_any_way_avail_c;
  logic [WAY_W-1:0] s1_victim_way_c;
  logic             s1_victim_dirty_c;
  logic [TAG_W-1:0] s1_victim_tag_c;

  always_comb begin
    logic             found_inv;
    logic [WAY_W-1:0] inv_way;
    logic [WAY_W-1:0] pref_way;
    logic             found_unres;
    logic [WAY_W-1:0] unres_way;

    s1_any_way_avail_c = |(~s1_eff_way_reserved_c);
    found_inv          = 1'b0;
    inv_way            = {WAY_W{1'b0}};
    for (int w = 0; w < WAYS; w++) begin
      if (!found_inv && !valid_q[s1_set_c][w] && !s1_eff_way_reserved_c[w]) begin
        found_inv = 1'b1;
        inv_way   = w[WAY_W-1:0];
      end
    end

    if (WAYS == 8) begin
      logic [6:0] p;
      logic [2:0] pv;
      p     = plru_q[s1_set_c];
      pv[2] = p[0];
      pv[1] = pv[2] ? p[2] : p[1];
      pv[0] = pv[2] ? (pv[1] ? p[6] : p[5]) : (pv[1] ? p[4] : p[3]);
      pref_way = pv[WAY_W-1:0];
    end else begin
      pref_way = rr_q[s1_set_c];
    end

    found_unres = 1'b0;
    unres_way   = pref_way;
    for (int k = 0; k < WAYS; k++) begin
      logic [WAY_W-1:0] cand;
      cand = pref_way + k[WAY_W-1:0];
      if (!found_unres && !s1_eff_way_reserved_c[cand]) begin
        found_unres = 1'b1;
        unres_way   = cand;
      end
    end

    s1_victim_way_c   = found_inv ? inv_way : unres_way;
    s1_victim_dirty_c = valid_q[s1_set_c][s1_victim_way_c] && dirty_q[s1_set_c][s1_victim_way_c];
    s1_victim_tag_c   = tag_rdata_c[s1_victim_way_c];
  end

  // Victim Way Selection for S1 Port 1 Miss
  logic             s1_p1_any_way_avail_c;
  logic [WAY_W-1:0] s1_p1_victim_way_c;
  logic             s1_p1_victim_dirty_c;
  logic [TAG_W-1:0] s1_p1_victim_tag_c;

  always_comb begin
    logic             found_inv;
    logic [WAY_W-1:0] inv_way;
    logic [WAY_W-1:0] pref_way;
    logic             found_unres;
    logic [WAY_W-1:0] unres_way;

    s1_p1_any_way_avail_c = |(~s1_p1_eff_way_reserved_c);
    found_inv             = 1'b0;
    inv_way               = {WAY_W{1'b0}};
    for (int w = 0; w < WAYS; w++) begin
      if (!found_inv && !valid_q[s1_p1_set_c][w] && !s1_p1_eff_way_reserved_c[w]) begin
        found_inv = 1'b1;
        inv_way   = w[WAY_W-1:0];
      end
    end

    if (WAYS == 8) begin
      logic [6:0] p;
      logic [2:0] pv;
      p     = plru_q[s1_p1_set_c];
      pv[2] = p[0];
      pv[1] = pv[2] ? p[2] : p[1];
      pv[0] = pv[2] ? (pv[1] ? p[6] : p[5]) : (pv[1] ? p[4] : p[3]);
      pref_way = pv[WAY_W-1:0];
    end else begin
      pref_way = rr_q[s1_p1_set_c];
    end

    found_unres = 1'b0;
    unres_way   = pref_way;
    for (int k = 0; k < WAYS; k++) begin
      logic [WAY_W-1:0] cand;
      cand = pref_way + k[WAY_W-1:0];
      if (!found_unres && !s1_p1_eff_way_reserved_c[cand]) begin
        found_unres = 1'b1;
        unres_way   = cand;
      end
    end

    s1_p1_victim_way_c   = found_inv ? inv_way : unres_way;
    s1_p1_victim_dirty_c = valid_q[s1_p1_set_c][s1_p1_victim_way_c] && dirty_q[s1_p1_set_c][s1_p1_victim_way_c];
    s1_p1_victim_tag_c   = tag1_rdata_c[s1_p1_victim_way_c];
  end

  // S1 classification (Port 0 & Port 1)
  logic s1_is_miss_c;
  logic s1_can_alloc_mshr_c;
  logic s1_stalled_miss_c;
  logic s1_rsp_fire_c;
  logic s1_blocks_s0_c;
  logic array_busy_c;

  logic s1_p1_is_miss_c;
  logic s1_p1_same_line_p0_miss_c;
  logic s1_p1_can_alloc_mshr_c;
  logic s1_p1_stalled_miss_c;
  logic s1_p1_rsp_fire_c;
  logic s1_p1_blocks_s0_c;
  logic s0_p1_line_vs_p0_haz_c;

  logic s1_wr_hit_blocks_s0_c;
  logic s1_pref_drop_c;
  assign s1_is_miss_c          = s1_valid_q && s1_is_cacheable_c && !s1_ro_err_c && !s1_hit_c;
  // Berti v6: never stall Port 0 behind MSHR/way exhaustion for a speculative prefetch (keep dirty victims allowed for write streams!)
  assign s1_pref_drop_c        = CFG_BERTI_V6 && s1_is_miss_c && (s1_req_tag_q == VELA_DC_TAG_PREF) &&
                                 (!any_mshr_free_c || !s1_any_way_avail_c);
  assign s1_can_alloc_mshr_c   = s1_is_miss_c && !s1_pref_drop_c && any_mshr_free_c &&
                                 s1_any_way_avail_c && !alias_chk_q && !(flush_i && !s1_we_q);
  assign s1_stalled_miss_c     = s1_is_miss_c && !s1_pref_drop_c &&
                                 !(any_mshr_free_c && s1_any_way_avail_c && !alias_chk_q);
  assign s1_rsp_fire_c         = (s1_valid_q && (s1_hit_c || s1_ro_err_c) && !(flush_i && !s1_we_q)) ||
                                 s1_wc_valid_q;
  assign s1_wr_hit_blocks_s0_c = s1_valid_q && s1_hit_c && s1_we_q &&
                                 (!CFG_PIPE_ST_DRAIN ||
                                  (s0_is_cacheable_c && !req_we_i &&
                                   ((s0_bank_c == s1_bank_c) ||
                                    (req_paddr_i[VELA_PADDR_W-1:LINE_OFF_W] == s1_paddr_q[VELA_PADDR_W-1:LINE_OFF_W]))));
  assign s1_blocks_s0_c        = s1_valid_q && !s1_ro_err_c && !s1_pref_drop_c && (!s1_hit_c || s1_wr_hit_blocks_s0_c);

  assign s1_p1_is_miss_c           = s1_p1_valid_q && !s1_p1_hit_c;
  assign s1_p1_same_line_p0_miss_c = s1_p1_is_miss_c && s1_can_alloc_mshr_c && !s1_we_q &&
                                     CFG_MSHR_COALESCE && !flush_i &&
                                     (!HAS_COLOR || (s1_p1_va_color_q == s1_va_color_q)) &&
                                     (s1_p1_paddr_q[VELA_PADDR_W-1:LINE_OFF_W] == s1_paddr_q[VELA_PADDR_W-1:LINE_OFF_W]);
  assign s1_p1_can_alloc_mshr_c    = s1_p1_is_miss_c && !s1_can_alloc_mshr_c &&
                                     !(s1_valid_q && s1_is_miss_c &&
                                       (s1_p1_paddr_q[VELA_PADDR_W-1:LINE_OFF_W] == s1_paddr_q[VELA_PADDR_W-1:LINE_OFF_W])) &&
                                     any_mshr_free_c && s1_p1_any_way_avail_c && !alias_chk_q && !flush_i;
  assign s1_p1_stalled_miss_c      = s1_p1_is_miss_c && !s1_p1_same_line_p0_miss_c && !s1_p1_can_alloc_mshr_c;
  assign s1_p1_rsp_fire_c          = s1_p1_valid_q && s1_p1_hit_c && !flush_i;
  assign s1_p1_blocks_s0_c         = s1_p1_valid_q && !s1_p1_hit_c;

  // Exact 1-bit VIPT miscolor filter (0 extra cycles on non-aliased misses; 100% exact on synonyms!)
  logic s1_miscolor_c;
  logic s1_need_alias_c;
  logic s1_p1_miscolor_c;
  logic s1_p1_need_alias_c;
  assign s1_miscolor_c      = HAS_COLOR && (s1_va_color_q != s1_tag_c[0]);
  assign s1_need_alias_c    = HAS_COLOR && (s1_miscolor_c || miscolor_pset_q[s1_set_c[PAGE_IDX_W-1:0]]);
  assign s1_p1_miscolor_c   = HAS_COLOR && (s1_p1_va_color_q != s1_p1_tag_c[0]);
  assign s1_p1_need_alias_c = HAS_COLOR && (s1_p1_miscolor_c || miscolor_pset_q[s1_p1_set_c[PAGE_IDX_W-1:0]]);

  // Launch 1-cycle opposite-color synonym tag probe only when tag/data arrays & S1 misses are quiescent
  assign alias_rd_fire_c = HAS_COLOR && any_mshr_alias_wait_c && !alias_chk_q &&
                           !inst_active_q && !any_mshr_install_c && !mshr_rsp_valid_q &&
                           (wb_st_q == WB_IDLE) && (fl_st_q == FL_IDLE) &&
                           !s1_wr_hit_fire_c && !s1_can_alloc_mshr_c && !s1_p1_can_alloc_mshr_c &&
                           !backinv_valid_i;

  assign array_busy_c = inst_active_q || any_mshr_install_c || mshr_rsp_valid_q ||
                        alias_chk_q || (HAS_COLOR && any_mshr_alias_wait_c) ||
                        (wb_st_q == WB_CAPTURE) ||
                        ((wb_st_q == WB_IDLE) && any_mshr_wb_wait_c) ||
                        flush_req_q || (fl_st_q != FL_IDLE) || fence_flush_i ||
                        (mmio_st_q == MMIO_RSP);

  // Block S0 on Port 0 for any same page-set access while Port 1 S1 is missing
  // (protects Port 1's missing line, opposite-color synonym, and any dirty victim being evicted)
  logic s0_p0_line_vs_p1_haz_c;
  assign s0_p0_line_vs_p1_haz_c = s0_is_cacheable_c && s1_p1_valid_q && !s1_p1_hit_c &&
                                  (s0_set_c[PAGE_IDX_W-1:0] == s1_p1_set_c[PAGE_IDX_W-1:0]);

  assign flushing_o         = flush_req_q || (fl_st_q != FL_IDLE) || (wb_st_q != WB_IDLE) || fence_flush_i;
  assign mshr_pref_ok_o     = CFG_BERTI_V6
                              ? ((MSHR_NUM >= 8) ? (free_mshr_cnt_c >= 4'd3) :
                                 (MSHR_NUM >= 4) ? (free_mshr_cnt_c >= 4'd2) : any_mshr_free_c)
                              : ((MSHR_NUM >= 4) ? (free_mshr_cnt_c >= 4'd2) : any_mshr_free_c);
  assign req_ready_o        = !s1_blocks_s0_c && !array_busy_c && !backinv_valid_i &&
                              !(s0_is_cacheable_c && s0_mshr_hazard_c) &&
                              !s0_p0_line_vs_p1_haz_c &&
                              !(!s0_is_cacheable_c && (mmio_st_q != MMIO_IDLE)) &&
                              !(flush_i && !req_we_i);
  assign s0_coalesce_fire_c = CFG_MSHR_COALESCE && req_valid_i && req_ready_o &&
                              s0_is_cacheable_c && !req_we_i && s0_coalesce_hit_c;
  assign s0_wc_fire_c       = CFG_WC_MSHR && req_valid_i && req_ready_o &&
                              s0_is_cacheable_c && req_we_i && s0_wc_hit_c;
  assign s0_cache_fire_c    = req_valid_i && req_ready_o && s0_is_cacheable_c &&
                              !s0_coalesce_fire_c && !s0_wc_fire_c;
  assign s0_mmio_fire_c     = req_valid_i && req_ready_o && !s0_is_cacheable_c;

  // Port 1 bank conflict & line hazards against Port 0
  assign p1_same_dw_c           = s0_cache_fire_c && !req_we_i &&
                                  (!HAS_COLOR || (req1_va_color_i == req_va_color_i)) &&
                                  (req1_paddr_i[VELA_PADDR_W-1:3] == req_paddr_i[VELA_PADDR_W-1:3]);
  assign p1_bank_conflict_c     = (s0_cache_fire_c && !(CFG_PIPE_ST_DRAIN && req_we_i) &&
                                   (s0_p1_bank_c == s0_bank_c) && !p1_same_dw_c) ||
                                  (s1_wr_hit_fire_c && (s0_p1_bank_c == s1_bank_c));
  assign s0_p1_line_vs_p0_haz_c = (s0_cache_fire_c && (req_we_i || (HAS_COLOR && (req1_va_color_i != req_va_color_i))) &&
                                   (req1_paddr_i[VELA_PADDR_W-1:LINE_OFF_W] == req_paddr_i[VELA_PADDR_W-1:LINE_OFF_W])) ||
                                  (s1_valid_q && s1_we_q &&
                                   (req1_paddr_i[VELA_PADDR_W-1:LINE_OFF_W] == s1_paddr_q[VELA_PADDR_W-1:LINE_OFF_W])) ||
                                  (s1_valid_q && s1_is_miss_c && (s0_p1_set_c[PAGE_IDX_W-1:0] == s1_set_c[PAGE_IDX_W-1:0])) ||
                                  (s0_coalesce_fire_c && s0_p1_coalesce_hit_c &&
                                   (s0_coalesce_mshr_c == s0_p1_coalesce_mshr_c));
  assign req1_ready_o           = !s1_p1_blocks_s0_c && !array_busy_c && !backinv_valid_i &&
                                  s0_p1_is_cacheable_c && !s0_p1_mshr_hazard_c &&
                                  !p1_bank_conflict_c && !s0_p1_line_vs_p0_haz_c && !flush_i;
  assign s0_p1_coalesce_fire_c  = CFG_MSHR_COALESCE && req1_valid_i && req1_ready_o && s0_p1_coalesce_hit_c;
  assign s0_p1_cache_fire_c     = req1_valid_i && req1_ready_o && !s0_p1_coalesce_fire_c;

  // Berti v6 Closed-Loop Prefetch Feedback Pulses (4 x 1-bit)
  logic s1_p0_pref_hit_c;
  logic s1_p1_pref_hit_c;
  logic s0_p0_coal_pf_first_c;
  logic s0_p1_coal_pf_first_c;
  logic s1_p0_evict_doa_c;
  logic s1_p1_evict_doa_c;
  logic s1_p0_pref_red_c;
  logic s1_dem_miss_c;

  assign s1_p0_pref_hit_c      = s1_valid_q && s1_hit_c && !(flush_i && !s1_we_q) &&
                                 (s1_req_tag_q != VELA_DC_TAG_PREF) && pref_q[s1_set_c][s1_hit_way_c];
  assign s1_p1_pref_hit_c      = s1_p1_valid_q && s1_p1_hit_c && !flush_i &&
                                 pref_q[s1_p1_set_c][s1_p1_hit_way_c];
  assign s0_p0_coal_pf_first_c = s0_coalesce_fire_c && (mshr_q[s0_coalesce_mshr_c].req_tag == VELA_DC_TAG_PREF) &&
                                 (mshr_sec_v_q[s0_coalesce_mshr_c] == {COALESCE_W{1'b0}});
  assign s0_p1_coal_pf_first_c = s0_p1_coalesce_fire_c && (mshr_q[s0_p1_coalesce_mshr_c].req_tag == VELA_DC_TAG_PREF) &&
                                 (mshr_sec_v_q[s0_p1_coalesce_mshr_c] == {COALESCE_W{1'b0}});
  assign s1_p0_evict_doa_c     = s1_can_alloc_mshr_c && valid_q[s1_set_c][s1_victim_way_c] &&
                                 pref_q[s1_set_c][s1_victim_way_c];
  assign s1_p1_evict_doa_c     = s1_p1_can_alloc_mshr_c && valid_q[s1_p1_set_c][s1_p1_victim_way_c] &&
                                 pref_q[s1_p1_set_c][s1_p1_victim_way_c];
  assign s1_p0_pref_red_c      = s1_valid_q && s1_hit_c && (s1_req_tag_q == VELA_DC_TAG_PREF) && !flush_i;
  assign s1_dem_miss_c         = (s1_can_alloc_mshr_c && (s1_req_tag_q != VELA_DC_TAG_PREF)) || s1_p1_can_alloc_mshr_c;

  assign dem_miss_o            = CFG_BERTI_V6 && s1_dem_miss_c;
  assign pref_useful_o         = CFG_BERTI_V6 &&
                                 (s1_p0_pref_hit_c || s1_p1_pref_hit_c || s0_p0_coal_pf_first_c || s0_p1_coal_pf_first_c);
  assign pref_doa_o            = CFG_BERTI_V6 && (s1_p0_evict_doa_c || s1_p1_evict_doa_c);
  assign pref_red_o            = CFG_BERTI_V6 && s1_p0_pref_red_c;

  // 3-bit PLRU way index helpers (safe for any WAY_W)
  logic [2:0] s1_hit_way3_c;
  logic [2:0] s1_p1_hit_way3_c;
  logic [2:0] inst_way3_c;
  always_comb begin
    s1_hit_way3_c    = 3'd0;
    s1_p1_hit_way3_c = 3'd0;
    inst_way3_c      = 3'd0;
    if (WAY_W >= 3) begin
      s1_hit_way3_c    = s1_hit_way_c[2:0];
      s1_p1_hit_way3_c = s1_p1_hit_way_c[2:0];
      inst_way3_c      = inst_cur_mshr_c.way[2:0];
    end else begin
      s1_hit_way3_c[WAY_W-1:0]    = s1_hit_way_c;
      s1_p1_hit_way3_c[WAY_W-1:0] = s1_p1_hit_way_c;
      inst_way3_c[WAY_W-1:0]      = inst_cur_mshr_c.way;
    end
  end

  // 4-bit Transaction ID helpers (safe for MSHR_NUM = 1, 2, 4, 8)
  logic [3:0] wb_id_4b_c;
  logic [3:0] rd_req_id_4b_c;
  always_comb begin
    wb_id_4b_c     = 4'd0;
    rd_req_id_4b_c = 4'd0;
    wb_id_4b_c[MSHR_W-1:0]     = wb_mshr_q;
    rd_req_id_4b_c[MSHR_W-1:0] = rd_req_mshr_idx_c;
  end

  // --------------------------------------------------------------------------
  // 7. Output Drivers: CPU Response, Burst RAM Bus, Uncached MMIO Bus
  // --------------------------------------------------------------------------
  logic mmio_rsp_fire_c;
  assign mmio_rsp_fire_c = (mmio_st_q == MMIO_RSP) && !(flush_i && !mmio_we_q) &&
                           !s1_rsp_fire_c && !mshr_rsp_valid_q;

  always_comb begin
    rsp_valid_o = 1'b0;
    rsp_rdata_o = 64'd0;
    rsp_tag_o   = {VELA_DC_TAG_W{1'b0}};
    rsp_err_o   = 1'b0;

    if (s1_wc_valid_q) begin
      rsp_valid_o = 1'b1;
      rsp_rdata_o = 64'd0;
      rsp_tag_o   = s1_wc_tag_q;
      rsp_err_o   = 1'b0;
    end else if (s1_rsp_fire_c) begin
      rsp_valid_o = 1'b1;
      rsp_rdata_o = (s1_ro_err_c || s1_we_q) ? 64'd0 : s1_hit_rdata_c;
      rsp_tag_o   = s1_req_tag_q;
      rsp_err_o   = s1_ro_err_c;
    end else if (mshr_rsp_valid_q) begin
      rsp_valid_o = 1'b1;
      rsp_rdata_o = mshr_rsp_rdata_q;
      rsp_tag_o   = mshr_rsp_tag_q;
      rsp_err_o   = mshr_rsp_err_q;
    end else if (mmio_rsp_fire_c) begin
      rsp_valid_o = 1'b1;
      rsp_rdata_o = mmio_we_q ? 64'd0 : mmio_rdata_q;
      rsp_tag_o   = mmio_tag_q;
      rsp_err_o   = mmio_err_q;
    end
  end

  // Port 1 1-Cycle Hit Response Output (completely independent of Port 0 rsp_valid_o!)
  assign rsp1_valid_o = s1_p1_rsp_fire_c;
  assign rsp1_rdata_o = s1_p1_hit_rdata_c;
  assign rsp1_tag_o   = s1_p1_req_tag_q;
  assign rsp1_err_o   = 1'b0;

  // Burst RAM Request Mux (Writeback 4-beat burst has locked priority over MSHR reads)
  always_comb begin
    mem_req_o = '0;
    if (wb_st_q == WB_SEND) begin
      mem_req_o.valid = 1'b1;
      mem_req_o.we    = 1'b1;
      mem_req_o.burst = 1'b1;
      mem_req_o.id    = wb_from_flush_q ? 4'd0 : wb_id_4b_c;
      mem_req_o.addr  = {make_line_addr(wb_tag_q, wb_set_q[PAGE_IDX_W-1:0]), wb_beat_q, 4'b0000};
      mem_req_o.wdata = wb_buf_q[{wb_beat_q, 7'b0} +: 128];
      mem_req_o.wstrb = 16'hFFFF;
      mem_req_o.wlast = (wb_beat_q == (BEATS[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1}));
    end else if (any_mshr_rd_req_c) begin
      mem_req_o.valid = 1'b1;
      mem_req_o.we    = 1'b0;
      mem_req_o.burst = 1'b1;
      mem_req_o.id    = rd_req_id_4b_c;
      mem_req_o.addr  = {make_line_addr(rd_req_mshr_c.tag, rd_req_mshr_c.set_idx[PAGE_IDX_W-1:0]), {LINE_OFF_W{1'b0}}};
      mem_req_o.wdata = {VELA_BUS_DATA_W{1'b0}};
      mem_req_o.wstrb = {VELA_BUS_STRB_W{1'b0}};
      mem_req_o.wlast = 1'b0;
    end
  end

  // Uncached MMIO Request Output
  always_comb begin
    mmio_req_o = '0;
    if ((mmio_st_q == MMIO_REQ) && !(flush_i && !mmio_we_q)) begin
      mmio_req_o.valid = 1'b1;
      mmio_req_o.we    = mmio_we_q;
      mmio_req_o.addr  = mmio_addr_q;
      mmio_req_o.wdata = mmio_wdata_q;
      mmio_req_o.wstrb = mmio_wstrb_q;
    end
  end

  // --------------------------------------------------------------------------
  // 8. Unreset Data Buffers (MSHR 64B Refill Buffers & Shared 64B WB Buffer)
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i) begin
    // Capture victim line during WB_CAPTURE (1-cycle 8-bank parallel when FAST_8B_FILL, else 4-beat)
    if (FAST_8B_FILL) begin
      if ((wb_st_q == WB_CAPTURE) && (wb_cap_cnt_q == 3'd1)) begin
        wb_buf_q <= wb_line_rdata_c[wb_way_q];
      end
    end else if ((wb_st_q == WB_CAPTURE) && (wb_cap_cnt_q >= 3'd1) && (wb_cap_cnt_q <= 3'd4)) begin
      logic [1:0] cap_idx;
      cap_idx = wb_cap_cnt_q[1:0] - 2'd1;
      wb_buf_q[{cap_idx, 7'b0} +: 128] <= wb_rdata_c[wb_way_q];
    end

    // Collect burst refill beats into matching MSHR buffer (merging write-miss bytes on the fly)
    if (mem_rsp_i.valid) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if ((mshr_q[m].state == MSHR_RD_WAIT) && (mem_rsp_i.id == m[3:0])) begin
          logic [127:0] merged_beat;
          merged_beat = mem_rsp_i.rdata;
          if (!CFG_WC_MSHR && mshr_q[m].we && (mshr_q[m].beat_cnt == mshr_q[m].dword[2:1])) begin
            for (int b = 0; b < 8; b++) begin
              if (mshr_q[m].wstrb[b]) begin
                if (mshr_q[m].dword[0]) begin
                  merged_beat[64 + b*8 +: 8] = mshr_q[m].wdata[b*8 +: 8];
                end else begin
                  merged_beat[b*8 +: 8] = mshr_q[m].wdata[b*8 +: 8];
                end
              end
            end
          end
          mshr_data_q[m][{mshr_q[m].beat_cnt, 7'b0} +: 128] <= merged_beat;
        end
      end
    end

    // Record secondary coalesced read waiter payload (Port 0 S0, Port 1 S0, or same-line dual miss)
    if (s0_coalesce_fire_c) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if (s0_coalesce_mshr_c == m[MSHR_W-1:0]) begin
          case (s0_coalesce_slot_c)
            2'd0: begin
              mshr_sec_pay_q[m].dw0  <= req_paddr_i[5:3];
              mshr_sec_pay_q[m].tag0 <= req_tag_i;
            end
            2'd1: begin
              mshr_sec_pay_q[m].dw1  <= req_paddr_i[5:3];
              mshr_sec_pay_q[m].tag1 <= req_tag_i;
            end
            default: begin
              mshr_sec_pay_q[m].dw2  <= req_paddr_i[5:3];
              mshr_sec_pay_q[m].tag2 <= req_tag_i;
            end
          endcase
        end
      end
    end
    if (s0_p1_coalesce_fire_c) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if (s0_p1_coalesce_mshr_c == m[MSHR_W-1:0]) begin
          case (s0_p1_coalesce_slot_c)
            2'd0: begin
              mshr_sec_pay_q[m].dw0  <= req1_paddr_i[5:3];
              mshr_sec_pay_q[m].tag0 <= req1_tag_i;
            end
            2'd1: begin
              mshr_sec_pay_q[m].dw1  <= req1_paddr_i[5:3];
              mshr_sec_pay_q[m].tag1 <= req1_tag_i;
            end
            default: begin
              mshr_sec_pay_q[m].dw2  <= req1_paddr_i[5:3];
              mshr_sec_pay_q[m].tag2 <= req1_tag_i;
            end
          endcase
        end
      end
    end
    if (s1_p1_same_line_p0_miss_c) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
          mshr_sec_pay_q[m].dw0  <= s1_p1_paddr_q[5:3];
          mshr_sec_pay_q[m].tag0 <= s1_p1_req_tag_q;
        end
      end
    end

    // Write-Combining 64B Payload: seed on primary write miss, byte-merge on secondary write-combine
    if (CFG_WC_MSHR && s1_can_alloc_mshr_c && s1_we_q) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
          for (int dw = 0; dw < 8; dw++) begin
            if (s1_paddr_q[5:3] == dw[2:0]) begin
              mshr_wc_data_q[m][dw*64 +: 64] <= s1_wdata_q;
            end
          end
        end
      end
    end
    if (s0_wc_fire_c) begin
      for (int m = 0; m < MSHR_NUM; m++) begin
        if (s0_wc_mshr_c == m[MSHR_W-1:0]) begin
          for (int dw = 0; dw < 8; dw++) begin
            if (req_paddr_i[5:3] == dw[2:0]) begin
              for (int b = 0; b < 8; b++) begin
                if (req_wstrb_i[b]) begin
                  mshr_wc_data_q[m][dw*64 + b*8 +: 8] <= req_wdata_i[b*8 +: 8];
                end
              end
            end
          end
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // 9. Main Sequential Control Logic
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_q <= '0;
      dirty_q <= '0;
      pref_q  <= '0;
      plru_q  <= '0;
      rr_q    <= '0;
      for (int m = 0; m < MSHR_NUM; m++) begin
        mshr_q[m]         <= '0;
        mshr_sec_v_q[m]   <= {COALESCE_W{1'b0}};
        mshr_sec_fl_q[m]  <= {COALESCE_W{1'b0}};
        mshr_wc_mask_q[m] <= 64'd0;
      end
      s1_wc_valid_q    <= 1'b0;
      s1_wc_tag_q      <= {VELA_DC_TAG_W{1'b0}};
      s1_valid_q       <= 1'b0;
      s1_we_q          <= 1'b0;
      s1_va_color_q    <= 1'b0;
      s1_paddr_q       <= {VELA_PADDR_W{1'b0}};
      s1_wdata_q       <= 64'd0;
      s1_wstrb_q       <= 8'd0;
      s1_req_tag_q     <= {VELA_DC_TAG_W{1'b0}};
      s1_p1_valid_q    <= 1'b0;
      s1_p1_va_color_q <= 1'b0;
      s1_p1_paddr_q    <= {VELA_PADDR_W{1'b0}};
      s1_p1_req_tag_q  <= {VELA_DC_TAG_W{1'b0}};
      alias_chk_q      <= 1'b0;
      alias_mshr_q     <= {MSHR_W{1'b0}};
      miscolor_pset_q  <= {PAGE_SETS{1'b0}};

      inst_active_q    <= 1'b0;
      inst_mshr_q      <= {MSHR_W{1'b0}};
      inst_beat_q      <= {BEAT_W{1'b0}};
      mshr_rsp_valid_q <= 1'b0;
      mshr_rsp_we_q    <= 1'b0;
      mshr_rsp_rdata_q <= 64'd0;
      mshr_rsp_tag_q   <= {VELA_DC_TAG_W{1'b0}};
      mshr_rsp_err_q   <= 1'b0;

      wb_st_q          <= WB_IDLE;
      wb_from_flush_q  <= 1'b0;
      wb_mshr_q        <= {MSHR_W{1'b0}};
      wb_set_q         <= {IDX_W{1'b0}};
      wb_way_q         <= {WAY_W{1'b0}};
      wb_tag_q         <= {TAG_W{1'b0}};
      wb_cap_cnt_q     <= 3'd0;
      wb_beat_q        <= {BEAT_W{1'b0}};

      flush_req_q      <= 1'b0;
      fl_st_q          <= FL_IDLE;
      fl_set_q         <= {IDX_W{1'b0}};
      fl_way_q         <= {WAY_W{1'b0}};

      mmio_st_q        <= MMIO_IDLE;
      mmio_we_q        <= 1'b0;
      mmio_addr_q      <= {VELA_PADDR_W{1'b0}};
      mmio_wdata_q     <= 64'd0;
      mmio_wstrb_q     <= 8'd0;
      mmio_tag_q       <= {VELA_DC_TAG_W{1'b0}};
      mmio_flushed_q   <= 1'b0;
      mmio_rdata_q     <= 64'd0;
      mmio_err_q       <= 1'b0;

      cnt_hit_q        <= 32'd0;
      cnt_miss_q       <= 32'd0;
      cnt_wb_q         <= 32'd0;
      cnt_coalesce_q   <= 32'd0;
    end else begin
      if (mshr_rsp_valid_q && (!s1_rsp_fire_c || (flush_i && !mshr_rsp_we_q))) begin
        mshr_rsp_valid_q <= 1'b0;
      end

      // Latch fence_flush_i request
      if (fence_flush_i) begin
        flush_req_q <= 1'b1;
      end

      // Mark active speculative READ MSHRs & all coalesced read waiters as flushed on flush_i
      if (flush_i) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if ((mshr_q[m].state != MSHR_FREE) && !mshr_q[m].we) begin
            mshr_q[m].flushed <= 1'b1;
            mshr_sec_fl_q[m]  <= {COALESCE_W{1'b1}};
          end
        end
      end

      // Secondary-Miss Read Coalescing & Write-Combining into active MSHR (Port 0 & Port 1)
      s1_wc_valid_q <= s0_wc_fire_c;
      if (s0_wc_fire_c) begin
        s1_wc_tag_q <= req_tag_i;
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (s0_wc_mshr_c == m[MSHR_W-1:0]) begin
            for (int dw = 0; dw < 8; dw++) begin
              if (req_paddr_i[5:3] == dw[2:0]) begin
                mshr_wc_mask_q[m][dw*8 +: 8] <= mshr_wc_mask_q[m][dw*8 +: 8] | req_wstrb_i;
              end
            end
          end
        end
      end
      if (s0_coalesce_fire_c || s0_p1_coalesce_fire_c || s1_p1_same_line_p0_miss_c || s0_wc_fire_c) begin
        cnt_coalesce_q <= cnt_coalesce_q +
                          {31'd0, s0_coalesce_fire_c} +
                          {31'd0, s0_p1_coalesce_fire_c} +
                          {31'd0, s1_p1_same_line_p0_miss_c} +
                          {31'd0, s0_wc_fire_c};
      end
      if (s0_coalesce_fire_c) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (s0_coalesce_mshr_c == m[MSHR_W-1:0]) begin
            if (CFG_DC_FAST_FILL && (mshr_q[m].req_tag == VELA_DC_TAG_PREF) && !mshr_q[m].we &&
                (mshr_sec_v_q[m] == {COALESCE_W{1'b0}})) begin
              // Prefetch-to-Demand Primary Promotion: instant Demand priority + CWF + 1-cycle fill!
              mshr_q[m].req_tag  <= req_tag_i;
              mshr_q[m].dword    <= req_paddr_i[5:3];
              mshr_q[m].flushed  <= 1'b0;
              mshr_q[m].cwf_sent <= 1'b0;
            end else begin
              mshr_sec_v_q[m][s0_coalesce_slot_c]  <= 1'b1;
              mshr_sec_fl_q[m][s0_coalesce_slot_c] <= 1'b0;
            end
          end
        end
      end
      if (s0_p1_coalesce_fire_c) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (s0_p1_coalesce_mshr_c == m[MSHR_W-1:0]) begin
            if (CFG_DC_FAST_FILL && (mshr_q[m].req_tag == VELA_DC_TAG_PREF) && !mshr_q[m].we &&
                (mshr_sec_v_q[m] == {COALESCE_W{1'b0}}) &&
                !(s0_coalesce_fire_c && (s0_coalesce_mshr_c == m[MSHR_W-1:0]))) begin
              mshr_q[m].req_tag  <= req1_tag_i;
              mshr_q[m].dword    <= req1_paddr_i[5:3];
              mshr_q[m].flushed  <= 1'b0;
              mshr_q[m].cwf_sent <= 1'b0;
            end else begin
              mshr_sec_v_q[m][s0_p1_coalesce_slot_c]  <= 1'b1;
              mshr_sec_fl_q[m][s0_p1_coalesce_slot_c] <= 1'b0;
            end
          end
        end
      end

      // Dual-Port Hit Counter (0, +1, or +2 hits/cycle!)
      if ((s1_valid_q && s1_hit_c && !(flush_i && !s1_we_q)) || s1_p1_rsp_fire_c) begin
        cnt_hit_q <= cnt_hit_q +
                     {31'd0, (s1_valid_q && s1_hit_c && !(flush_i && !s1_we_q))} +
                     {31'd0, s1_p1_rsp_fire_c};
      end

      // ----------------------------------------------------------------------
      // A. S1 Resolution & S0 -> S1 Pipeline Advance (Port 0)
      // ----------------------------------------------------------------------
      if (s1_valid_q && flush_i && !s1_we_q) begin
        // Speculative read in S1 squashed by flush_i
        s1_valid_q <= 1'b0;
      end else if (s1_valid_q && s1_hit_c) begin
        // S1 Cacheable Hit (Read or Write)
        if (s1_we_q) begin
          dirty_q[s1_set_c][s1_hit_way_c] <= 1'b1;
        end
        if (CFG_BERTI_V6 && (s1_req_tag_q != VELA_DC_TAG_PREF)) begin
          pref_q[s1_set_c][s1_hit_way_c] <= 1'b0;
        end
        if (WAYS == 8) begin
          plru_q[s1_set_c] <= plru_update_8(plru_q[s1_set_c], s1_hit_way3_c);
        end
        if (s0_cache_fire_c) begin
          s1_valid_q    <= 1'b1;
          s1_we_q       <= req_we_i;
          s1_va_color_q <= req_va_color_i;
          s1_paddr_q    <= req_paddr_i;
          s1_wdata_q    <= req_wdata_i;
          s1_wstrb_q    <= req_wstrb_i;
          s1_req_tag_q  <= req_tag_i;
        end else begin
          s1_valid_q <= 1'b0;
        end
      end else if (s1_valid_q && s1_ro_err_c) begin
        // S1 BootROM Write Access Fault
        if (s0_cache_fire_c) begin
          s1_valid_q    <= 1'b1;
          s1_we_q       <= req_we_i;
          s1_va_color_q <= req_va_color_i;
          s1_paddr_q    <= req_paddr_i;
          s1_wdata_q    <= req_wdata_i;
          s1_wstrb_q    <= req_wstrb_i;
          s1_req_tag_q  <= req_tag_i;
        end else begin
          s1_valid_q <= 1'b0;
        end
      end else if (s1_pref_drop_c) begin
        // Berti v6: Drop speculative prefetch when MSHRs tight or dirty victim under pressure
        if (s0_cache_fire_c) begin
          s1_valid_q    <= 1'b1;
          s1_we_q       <= req_we_i;
          s1_va_color_q <= req_va_color_i;
          s1_paddr_q    <= req_paddr_i;
          s1_wdata_q    <= req_wdata_i;
          s1_wstrb_q    <= req_wstrb_i;
          s1_req_tag_q  <= req_tag_i;
        end else begin
          s1_valid_q <= 1'b0;
        end
      end else if (s1_can_alloc_mshr_c) begin
        // S1 Miss -> Allocate Free MSHR & Invalidate Victim Slot Immediately
        valid_q[s1_set_c][s1_victim_way_c] <= 1'b0;
        dirty_q[s1_set_c][s1_victim_way_c] <= 1'b0;
        pref_q[s1_set_c][s1_victim_way_c]  <= 1'b0;
        if (s1_miscolor_c) begin
          miscolor_pset_q[s1_set_c[PAGE_IDX_W-1:0]] <= 1'b1;
        end
        cnt_miss_q <= cnt_miss_q + 32'd1;

        for (int m = 0; m < MSHR_NUM; m++) begin
          if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
            mshr_q[m].state      <= s1_victim_dirty_c ? MSHR_WB_WAIT
                                                      : (s1_need_alias_c ? MSHR_ALIAS_WAIT : MSHR_RD_REQ);
            mshr_q[m].set_idx    <= s1_set_c;
            mshr_q[m].tag        <= s1_tag_c;
            mshr_q[m].way        <= s1_victim_way_c;
            mshr_q[m].we         <= s1_we_q;
            mshr_q[m].dword      <= s1_paddr_q[5:3];
            mshr_q[m].wdata      <= s1_wdata_q;
            mshr_q[m].wstrb      <= s1_wstrb_q;
            mshr_q[m].req_tag    <= s1_req_tag_q;
            mshr_q[m].wb_pending <= s1_victim_dirty_c;
            mshr_q[m].wb_tag     <= s1_victim_tag_c;
            mshr_q[m].alias_done <= (!s1_victim_dirty_c && !s1_need_alias_c);
            mshr_q[m].beat_cnt   <= {BEAT_W{1'b0}};
            mshr_q[m].err        <= 1'b0;
            mshr_q[m].flushed    <= 1'b0;
            mshr_q[m].cwf_sent   <= 1'b0;
            mshr_sec_v_q[m]      <= s1_p1_same_line_p0_miss_c ? {{(COALESCE_W-1){1'b0}}, 1'b1} : {COALESCE_W{1'b0}};
            mshr_sec_fl_q[m]     <= {COALESCE_W{1'b0}};
            if (CFG_WC_MSHR && s1_we_q) begin
              mshr_wc_mask_q[m]  <= ({{56{1'b0}}, s1_wstrb_q} << {s1_paddr_q[5:3], 3'b000});
            end else begin
              mshr_wc_mask_q[m]  <= 64'd0;
            end
          end
        end
        s1_valid_q <= 1'b0;
      end else if (!s1_valid_q) begin
        // S1 Empty -> Accept S0 Cacheable Request
        if (s0_cache_fire_c) begin
          s1_valid_q    <= 1'b1;
          s1_we_q       <= req_we_i;
          s1_va_color_q <= req_va_color_i;
          s1_paddr_q    <= req_paddr_i;
          s1_wdata_q    <= req_wdata_i;
          s1_wstrb_q    <= req_wstrb_i;
          s1_req_tag_q  <= req_tag_i;
        end
      end

      // ----------------------------------------------------------------------
      // A2. S1 Resolution & S0 -> S1 Pipeline Advance (Port 1 Read-Only)
      // ----------------------------------------------------------------------
      if (s1_p1_valid_q && flush_i) begin
        s1_p1_valid_q <= 1'b0;
      end else if (s1_p1_valid_q && s1_p1_hit_c) begin
        if (CFG_BERTI_V6) begin
          pref_q[s1_p1_set_c][s1_p1_hit_way_c] <= 1'b0;
        end
        if ((WAYS == 8) && !(s1_valid_q && s1_hit_c && (s1_set_c == s1_p1_set_c))) begin
          plru_q[s1_p1_set_c] <= plru_update_8(plru_q[s1_p1_set_c], s1_p1_hit_way3_c);
        end
        if (s0_p1_cache_fire_c) begin
          s1_p1_valid_q    <= 1'b1;
          s1_p1_va_color_q <= req1_va_color_i;
          s1_p1_paddr_q    <= req1_paddr_i;
          s1_p1_req_tag_q  <= req1_tag_i;
        end else begin
          s1_p1_valid_q <= 1'b0;
        end
      end else if (s1_p1_same_line_p0_miss_c) begin
        // Already coalesced into Port 0's newly allocated MSHR slot 0 above!
        s1_p1_valid_q <= 1'b0;
      end else if (s1_p1_can_alloc_mshr_c) begin
        valid_q[s1_p1_set_c][s1_p1_victim_way_c] <= 1'b0;
        dirty_q[s1_p1_set_c][s1_p1_victim_way_c] <= 1'b0;
        pref_q[s1_p1_set_c][s1_p1_victim_way_c]  <= 1'b0;
        if (s1_p1_miscolor_c) begin
          miscolor_pset_q[s1_p1_set_c[PAGE_IDX_W-1:0]] <= 1'b1;
        end
        cnt_miss_q <= cnt_miss_q + 32'd1;

        for (int m = 0; m < MSHR_NUM; m++) begin
          if (free_mshr_idx_c == m[MSHR_W-1:0]) begin
            mshr_q[m].state      <= s1_p1_victim_dirty_c ? MSHR_WB_WAIT
                                                         : (s1_p1_need_alias_c ? MSHR_ALIAS_WAIT : MSHR_RD_REQ);
            mshr_q[m].set_idx    <= s1_p1_set_c;
            mshr_q[m].tag        <= s1_p1_tag_c;
            mshr_q[m].way        <= s1_p1_victim_way_c;
            mshr_q[m].we         <= 1'b0;
            mshr_q[m].dword      <= s1_p1_paddr_q[5:3];
            mshr_q[m].wdata      <= 64'd0;
            mshr_q[m].wstrb      <= 8'd0;
            mshr_q[m].req_tag    <= s1_p1_req_tag_q;
            mshr_q[m].wb_pending <= s1_p1_victim_dirty_c;
            mshr_q[m].wb_tag     <= s1_p1_victim_tag_c;
            mshr_q[m].alias_done <= (!s1_p1_victim_dirty_c && !s1_p1_need_alias_c);
            mshr_q[m].beat_cnt   <= {BEAT_W{1'b0}};
            mshr_q[m].err        <= 1'b0;
            mshr_q[m].flushed    <= 1'b0;
            mshr_q[m].cwf_sent   <= 1'b0;
            mshr_sec_v_q[m]      <= {COALESCE_W{1'b0}};
            mshr_sec_fl_q[m]     <= {COALESCE_W{1'b0}};
            mshr_wc_mask_q[m]    <= 64'd0;
          end
        end
        s1_p1_valid_q <= 1'b0;
      end else if (!s1_p1_valid_q) begin
        if (s0_p1_cache_fire_c) begin
          s1_p1_valid_q    <= 1'b1;
          s1_p1_va_color_q <= req1_va_color_i;
          s1_p1_paddr_q    <= req1_paddr_i;
          s1_p1_req_tag_q  <= req1_tag_i;
        end
      end

      // ----------------------------------------------------------------------
      // B. Burst Bus Read Issue & Beat Collection (Multi-MSHR Concurrent)
      // ----------------------------------------------------------------------
      if ((wb_st_q != WB_SEND) && any_mshr_rd_req_c && mem_req_ready_i) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (rd_req_mshr_idx_c == m[MSHR_W-1:0]) begin
            mshr_q[m].state    <= MSHR_RD_WAIT;
            mshr_q[m].beat_cnt <= {BEAT_W{1'b0}};
          end
        end
      end

      if (mem_rsp_i.valid) begin
        for (int m = 0; m < MSHR_NUM; m++) begin
          if ((mshr_q[m].state == MSHR_RD_WAIT) && (mem_rsp_i.id == m[3:0])) begin
            if (mem_rsp_i.err) begin
              mshr_q[m].err <= 1'b1;
            end
            // Critical-Word-First (CWF) Early Demand Load Wakeup (3-5 cycles lower L1D miss latency!)
            if (CFG_DC_FAST_FILL && !mshr_q[m].we && (mshr_q[m].req_tag != VELA_DC_TAG_PREF) &&
                !mshr_q[m].cwf_sent && !mshr_q[m].flushed && !flush_i &&
                !mshr_q[m].err && !mem_rsp_i.err && !inst_active_q && !mshr_rsp_valid_q &&
                (mshr_q[m].beat_cnt == mshr_q[m].dword[2:1])) begin
              mshr_rsp_valid_q   <= 1'b1;
              mshr_rsp_we_q      <= 1'b0;
              mshr_rsp_rdata_q   <= mshr_q[m].dword[0] ? mem_rsp_i.rdata[127:64] : mem_rsp_i.rdata[63:0];
              mshr_rsp_tag_q     <= mshr_q[m].req_tag;
              mshr_rsp_err_q     <= 1'b0;
              mshr_q[m].cwf_sent <= 1'b1;
            end
            if (mem_rsp_i.rlast ||
                (mshr_q[m].beat_cnt == (BEATS[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1}))) begin
              mshr_q[m].state    <= MSHR_INSTALL;
              mshr_q[m].beat_cnt <= {BEAT_W{1'b0}};
            end else begin
              mshr_q[m].beat_cnt <= mshr_q[m].beat_cnt + {{(BEAT_W-1){1'b0}}, 1'b1};
            end
          end
        end
      end

      // ----------------------------------------------------------------------
      // C. MSHR Install Engine (1-Cycle 8-Bank Parallel Install when FAST_8B_FILL!)
      // ----------------------------------------------------------------------
      if (inst_active_q) begin
        // Emit Read primary on beat 0 (skip if CWF already delivered or pure prefetch!) and coalesced waiters
        if (!inst_cur_mshr_c.we) begin
          if (inst_beat_q == {BEAT_W{1'b0}}) begin
            if (!(CFG_DC_FAST_FILL && (inst_cur_mshr_c.cwf_sent || (inst_cur_mshr_c.req_tag == VELA_DC_TAG_PREF)))) begin
              mshr_rsp_valid_q <= !(inst_cur_mshr_c.flushed || flush_i);
              mshr_rsp_we_q    <= 1'b0;
              mshr_rsp_rdata_q <= inst_cur_mshr_c.err
                                  ? 64'd0
                                  : inst_cur_line_c[{inst_cur_mshr_c.dword, 6'b0} +: 64];
              mshr_rsp_tag_q   <= inst_cur_mshr_c.req_tag;
              mshr_rsp_err_q   <= inst_cur_mshr_c.err;
            end
          end else if (CFG_MSHR_COALESCE && (inst_beat_q == {{(BEAT_W-1){1'b0}}, 1'b1}) &&
                       inst_cur_sec_v_c[0]) begin
            mshr_rsp_valid_q <= !(inst_cur_sec_fl_c[0] || flush_i);
            mshr_rsp_we_q    <= 1'b0;
            mshr_rsp_rdata_q <= inst_cur_mshr_c.err
                                ? 64'd0
                                : inst_cur_line_c[{inst_cur_sec_pay_c.dw0, 6'b0} +: 64];
            mshr_rsp_tag_q   <= inst_cur_sec_pay_c.tag0;
            mshr_rsp_err_q   <= inst_cur_mshr_c.err;
          end else if (CFG_MSHR_COALESCE && (inst_beat_q == 2'd2) &&
                       inst_cur_sec_v_c[1]) begin
            mshr_rsp_valid_q <= !(inst_cur_sec_fl_c[1] || flush_i);
            mshr_rsp_we_q    <= 1'b0;
            mshr_rsp_rdata_q <= inst_cur_mshr_c.err
                                ? 64'd0
                                : inst_cur_line_c[{inst_cur_sec_pay_c.dw1, 6'b0} +: 64];
            mshr_rsp_tag_q   <= inst_cur_sec_pay_c.tag1;
            mshr_rsp_err_q   <= inst_cur_mshr_c.err;
          end
        end

        if (inst_beat_q == inst_last_beat_c) begin
          logic is_pure_pref_inst;
          is_pure_pref_inst = (inst_cur_mshr_c.req_tag == VELA_DC_TAG_PREF) &&
                              !inst_cur_mshr_c.we && (inst_cur_sec_v_c == {COALESCE_W{1'b0}});
          if (!inst_cur_mshr_c.err) begin
            if (!(backinv_valid_i && !inst_cur_mshr_c.we &&
                  (inst_cur_mshr_c.set_idx[PAGE_IDX_W-1:0] == backinv_pset_c))) begin
              valid_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way] <= 1'b1;
              pref_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way]  <= CFG_BERTI_V6 && is_pure_pref_inst;
            end
            dirty_q[inst_cur_mshr_c.set_idx][inst_cur_mshr_c.way] <= inst_cur_mshr_c.we;
            if (WAYS == 8) begin
              // Prefetch-aware PLRU: do not promote speculative pure prefetches to MRU until first demand hit!
              if (!(CFG_DC_FAST_FILL && is_pure_pref_inst)) begin
                plru_q[inst_cur_mshr_c.set_idx] <= plru_update_8(plru_q[inst_cur_mshr_c.set_idx], inst_way3_c);
              end
            end else begin
              rr_q[inst_cur_mshr_c.set_idx] <=
                (rr_q[inst_cur_mshr_c.set_idx] == (WAYS[WAY_W-1:0] - {{(WAY_W-1){1'b0}}, 1'b1}))
                ? {WAY_W{1'b0}}
                : (rr_q[inst_cur_mshr_c.set_idx] + {{(WAY_W-1){1'b0}}, 1'b1});
            end
          end

          if (inst_cur_mshr_c.we) begin
            mshr_rsp_valid_q <= !inst_cur_mshr_c.flushed;
            mshr_rsp_we_q    <= 1'b1;
            mshr_rsp_rdata_q <= 64'd0;
            mshr_rsp_tag_q   <= inst_cur_mshr_c.req_tag;
            mshr_rsp_err_q   <= inst_cur_mshr_c.err;
          end else if (CFG_MSHR_COALESCE && inst_cur_sec_v_c[2]) begin
            mshr_rsp_valid_q <= !(inst_cur_sec_fl_c[2] || flush_i);
            mshr_rsp_we_q    <= 1'b0;
            mshr_rsp_rdata_q <= inst_cur_mshr_c.err
                                ? 64'd0
                                : inst_cur_line_c[{inst_cur_sec_pay_c.dw2, 6'b0} +: 64];
            mshr_rsp_tag_q   <= inst_cur_sec_pay_c.tag2;
            mshr_rsp_err_q   <= inst_cur_mshr_c.err;
          end

          for (int m = 0; m < MSHR_NUM; m++) begin
            if (inst_mshr_q == m[MSHR_W-1:0]) begin
              mshr_q[m].state   <= MSHR_FREE;
              mshr_sec_v_q[m]   <= {COALESCE_W{1'b0}};
              mshr_sec_fl_q[m]  <= {COALESCE_W{1'b0}};
              mshr_wc_mask_q[m] <= 64'd0;
            end
          end
          inst_active_q <= 1'b0;
          inst_beat_q   <= {BEAT_W{1'b0}};
        end else begin
          inst_beat_q <= inst_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
        end
      end else if (any_mshr_install_c && !mshr_rsp_valid_q && !alias_chk_q && !alias_rd_fire_c &&
                   (wb_st_q != WB_CAPTURE) && (fl_st_q == FL_IDLE) &&
                   (!s1_valid_q || s1_stalled_miss_c) && (!s1_p1_valid_q || s1_p1_stalled_miss_c)) begin
        // Run 4-beat install/drain for both clean refills and error refills (drains coalesced waiters!)
        inst_active_q <= 1'b1;
        inst_mshr_q   <= inst_pick_mshr_idx_c;
        inst_beat_q   <= {BEAT_W{1'b0}};
      end

      // Coherence-Ready L2 Snoop-Filter Back-Invalidate Hook (invalidate clean lines in BOTH VA colors)
      if (backinv_valid_i) begin
        for (int w = 0; w < WAYS; w++) begin
          if (valid_q[backinv_set_c][w] && !dirty_q[backinv_set_c][w]) begin
            valid_q[backinv_set_c][w] <= 1'b0;
            pref_q[backinv_set_c][w]  <= 1'b0;
          end
          if (HAS_COLOR && valid_q[backinv_alt_set_c][w] && !dirty_q[backinv_alt_set_c][w]) begin
            valid_q[backinv_alt_set_c][w] <= 1'b0;
            pref_q[backinv_alt_set_c][w]  <= 1'b0;
          end
        end
      end

      // ----------------------------------------------------------------------
      // D. Shared Writeback Engine & 1-Bit Color VIPT Synonym Probe FSM
      // ----------------------------------------------------------------------
      if (alias_rd_fire_c) begin
        alias_chk_q  <= 1'b1;
        alias_mshr_q <= alias_wait_mshr_idx_c;
        for (int m = 0; m < MSHR_NUM; m++) begin
          if (alias_wait_mshr_idx_c == m[MSHR_W-1:0]) begin
            mshr_q[m].state <= MSHR_ALIAS_BUSY;
          end
        end
      end else if (alias_chk_q) begin
        alias_chk_q <= 1'b0;
        if (alias_hit_c) begin
          valid_q[alias_chk_alt_set_c][alias_hit_way_c] <= 1'b0;
          dirty_q[alias_chk_alt_set_c][alias_hit_way_c] <= 1'b0;
          pref_q[alias_chk_alt_set_c][alias_hit_way_c]  <= 1'b0;
          if (alias_hit_dirty_c) begin
            // Dirty opposite-color synonym -> writeback cleanly to L2/RAM before refilling new color!
            wb_st_q         <= WB_CAPTURE;
            wb_from_flush_q <= 1'b0;
            wb_mshr_q       <= alias_mshr_q;
            wb_set_q        <= alias_chk_alt_set_c;
            wb_way_q        <= alias_hit_way_c;
            wb_tag_q        <= alias_chk_mshr_c.tag;
            wb_cap_cnt_q    <= 3'd0;
            for (int m = 0; m < MSHR_NUM; m++) begin
              if (alias_mshr_q == m[MSHR_W-1:0]) begin
                mshr_q[m].alias_done <= 1'b1;
                mshr_q[m].wb_pending <= 1'b1;
                mshr_q[m].wb_tag     <= alias_chk_mshr_c.tag;
                mshr_q[m].state      <= MSHR_WB_BUSY;
              end
            end
          end else begin
            for (int m = 0; m < MSHR_NUM; m++) begin
              if (alias_mshr_q == m[MSHR_W-1:0]) begin
                mshr_q[m].alias_done <= 1'b1;
                mshr_q[m].state      <= MSHR_RD_REQ;
              end
            end
          end
        end else begin
          for (int m = 0; m < MSHR_NUM; m++) begin
            if (alias_mshr_q == m[MSHR_W-1:0]) begin
              mshr_q[m].alias_done <= 1'b1;
              mshr_q[m].state      <= MSHR_RD_REQ;
            end
          end
        end
      end

      case (wb_st_q)
        WB_IDLE: begin
          // Start MSHR dirty victim capture when array is idle and no install/alias-probe has priority
          if (any_mshr_wb_wait_c && !inst_active_q && !any_mshr_install_c &&
              !alias_chk_q && !alias_rd_fire_c &&
              (fl_st_q == FL_IDLE) && (!s1_valid_q || s1_stalled_miss_c) &&
              (!s1_p1_valid_q || s1_p1_stalled_miss_c)) begin
            wb_st_q         <= WB_CAPTURE;
            wb_from_flush_q <= 1'b0;
            wb_mshr_q       <= wb_wait_mshr_idx_c;
            wb_set_q        <= wb_wait_mshr_c.set_idx;
            wb_way_q        <= wb_wait_mshr_c.way;
            wb_tag_q        <= wb_wait_mshr_c.wb_tag;
            wb_cap_cnt_q    <= 3'd0;
            for (int m = 0; m < MSHR_NUM; m++) begin
              if (wb_wait_mshr_idx_c == m[MSHR_W-1:0]) begin
                mshr_q[m].state <= MSHR_WB_BUSY;
              end
            end
          end
        end

        WB_CAPTURE: begin
          if (wb_cap_cnt_q == (FAST_8B_FILL ? 3'd1 : 3'd4)) begin
            wb_st_q   <= WB_SEND;
            wb_beat_q <= {BEAT_W{1'b0}};
            cnt_wb_q  <= cnt_wb_q + 32'd1;
          end else begin
            wb_cap_cnt_q <= wb_cap_cnt_q + 3'd1;
          end
        end

        WB_SEND: begin
          if (mem_req_ready_i) begin
            if (wb_beat_q == (BEATS[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1})) begin
              wb_st_q <= WB_IDLE;
              if (!wb_from_flush_q) begin
                for (int m = 0; m < MSHR_NUM; m++) begin
                  if (wb_mshr_q == m[MSHR_W-1:0]) begin
                    logic wb_need_alias;
                    wb_need_alias = HAS_COLOR && !mshr_q[m].alias_done &&
                                    ((mshr_q[m].set_idx[IDX_W-1] != mshr_q[m].tag[0]) ||
                                     miscolor_pset_q[mshr_q[m].set_idx[PAGE_IDX_W-1:0]]);
                    mshr_q[m].wb_pending <= 1'b0;
                    if (wb_need_alias) begin
                      mshr_q[m].state <= MSHR_ALIAS_WAIT;
                    end else begin
                      mshr_q[m].alias_done <= 1'b1;
                      mshr_q[m].state      <= MSHR_RD_REQ;
                    end
                  end
                end
              end
            end else begin
              wb_beat_q <= wb_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
            end
          end
        end

        default: wb_st_q <= WB_IDLE;
      endcase

      // ----------------------------------------------------------------------
      // E. Dirty-Line Flush Scanner (fence_flush_i)
      // ----------------------------------------------------------------------
      case (fl_st_q)
        FL_IDLE: begin
          if (flush_req_q && !s1_valid_q && !s1_p1_valid_q && !inst_active_q && all_mshr_free_c &&
              !alias_chk_q && (wb_st_q == WB_IDLE) && (mmio_st_q == MMIO_IDLE)) begin
            fl_st_q  <= FL_SCAN;
            fl_set_q <= {IDX_W{1'b0}};
          end
        end

        FL_SCAN: begin
          if (fl_any_dirty_c) begin
            fl_set_q <= fl_dirty_set_c;
            fl_way_q <= fl_dirty_way_c;
            fl_st_q  <= FL_TAG_WAIT;
          end else begin
            fl_st_q     <= FL_IDLE;
            flush_req_q <= 1'b0;
          end
        end

        FL_TAG_WAIT: begin
          // Tag read completed -> launch Writeback Engine & clear dirty bit
          dirty_q[fl_set_q][fl_way_q] <= 1'b0;
          wb_st_q         <= WB_CAPTURE;
          wb_from_flush_q <= 1'b1;
          wb_mshr_q       <= {MSHR_W{1'b0}};
          wb_set_q        <= fl_set_q;
          wb_way_q        <= fl_way_q;
          wb_tag_q        <= tag_rdata_c[fl_way_q];
          wb_cap_cnt_q    <= 3'd0;
          fl_st_q         <= FL_WB_WAIT;
        end

        FL_WB_WAIT: begin
          if (wb_st_q == WB_IDLE) begin
            fl_st_q <= FL_SCAN;
          end
        end

        default: fl_st_q <= FL_IDLE;
      endcase

      // ----------------------------------------------------------------------
      // F. Uncached MMIO Channel FSM
      // ----------------------------------------------------------------------
      case (mmio_st_q)
        MMIO_IDLE: begin
          if (s0_mmio_fire_c) begin
            mmio_st_q      <= MMIO_REQ;
            mmio_we_q      <= req_we_i;
            mmio_addr_q    <= req_paddr_i;
            mmio_wdata_q   <= req_wdata_i;
            mmio_wstrb_q   <= req_wstrb_i;
            mmio_tag_q     <= req_tag_i;
            mmio_flushed_q <= 1'b0;
          end
        end

        MMIO_REQ: begin
          if (flush_i && !mmio_we_q) begin
            mmio_st_q <= MMIO_IDLE;
          end else if (mmio_req_ready_i) begin
            mmio_st_q <= MMIO_WAIT;
          end
        end

        MMIO_WAIT: begin
          if (flush_i && !mmio_we_q) begin
            mmio_flushed_q <= 1'b1;
          end
          if (mmio_rsp_i.valid) begin
            if (mmio_flushed_q || (flush_i && !mmio_we_q)) begin
              mmio_st_q <= MMIO_IDLE;
            end else begin
              mmio_rdata_q <= mmio_rsp_i.rdata;
              mmio_err_q   <= mmio_rsp_i.err;
              mmio_st_q    <= MMIO_RSP;
            end
          end
        end

        MMIO_RSP: begin
          if ((flush_i && !mmio_we_q) || mmio_rsp_fire_c) begin
            mmio_st_q <= MMIO_IDLE;
          end
        end

        default: mmio_st_q <= MMIO_IDLE;
      endcase
    end
  end

  wire unused_dc_ok = (^req_paddr_i[2:0]) ^ (^s1_paddr_q[2:0]) ^ (^req1_paddr_i[2:0]) ^
                      (^s1_p1_paddr_q[2:0]) ^ (^backinv_paddr_i) ^
                      (^s0_tag_c) ^ (^s0_p1_tag_c) ^ (^s1_p1_bank_c) ^ (^inst_xor_c) ^ (^wb_xor_c) ^
                      (^wb_cap_lo_bank_c) ^ (^wb_cap_hi_bank_c) ^ wb_cap_odd_c ^
                      (^wb_wait_mshr_c) ^ (^rd_req_mshr_c) ^ (^inst_pick_mshr_c) ^
                      (^inst_cur_mshr_c) ^ (^inst_cur_sec_v_c) ^ (^inst_cur_sec_fl_c) ^
                      (^inst_cur_sec_pay_c) ^ (^alias_wait_mshr_c) ^ (^alias_chk_mshr_c) ^
                      (^alias_tag_rdata_c) ^ (^wb_rdata_c) ^ (^wb_line_rdata_c) ^ (^inst_wr_beat_c);
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 32 KB 8-Way VIPT L1 Instruction Cache (64 Sets x 8 Ways x 64B Line)
// - Zero VIPT page-aliasing: VA[11:6] set index + PA[39:12] physical tag
// - 1-cycle hit latency, 1-fetch/cycle back-to-back hit throughput
// - Toggleable Next-Line Instruction Stream Buffer (ISB) Prefetcher (CFG_ICACHE_PREF):
//     * 1-line (64B) physical-address-tagged ISB for 1-cycle sequential next-line hits
//     * Same-4KiB-page & RAM-range guarded (zero Sv39 cross-page violation)
//     * Non-blocking background prefetch while CPU hits in L1 I$
//     * Hit-merge on in-flight prefetch + clean FENCE.I invalidation
// - 4-beat 128-bit burst refill over mem_burst_req_t / mem_burst_rsp_t
// - Cacheable RAM + BootROM support, FENCE.I full invalidation, Tree-PLRU / RR replacement
// - Clean Verilator-verified SystemVerilog RTL.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_icache #(
  parameter int SETS                = VELA_ICACHE_SETS,
  parameter int WAYS                = VELA_ICACHE_WAYS,
  parameter int LINE_BYTES          = VELA_LINE_BYTES,
  parameter bit CFG_ICACHE_PREF     = 1'b1,
  parameter bit CFG_ICACHE_FDIP     = 1'b0,
  parameter bit CFG_UNALIGNED_FETCH = 1'b0
) (
  input  logic                      clk_i,
  input  logic                      rst_ni,
  input  logic                      flush_i,
  input  logic                      fencei_valid_i,

  // CPU Fetch Request (VIPT: VA[11:4] index/qword + PA[39:12] tag)
  input  logic                      req_valid_i,
  input  logic [VELA_XLEN-1:0]        req_vaddr_i,
  input  logic [VELA_PADDR_W-1:0]     req_paddr_i,
  output logic                      req_ready_o,

  // CPU Fetch Response (128-bit quadword)
  output logic                      rsp_valid_o,
  output logic [127:0]              rsp_data_o,
  output logic                      rsp_err_o,

  // FDIP Lookahead Prefetch Port (I-TLB translated & X-permission checked in core)
  input  logic                      fdip_pref_valid_i,
  input  logic [VELA_PADDR_W-1:0]     fdip_pref_paddr_i,

  // Coherence-Ready L2 Snoop-Filter Back-Invalidate Hook
  input  logic                      backinv_valid_i,
  input  logic [VELA_PADDR_W-1:0]     backinv_paddr_i,

  // 128-bit 4-Beat Burst Refill Port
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
  localparam int TAG_W       = VELA_PADDR_W - PAGE_IDX_W - LINE_OFF_W; // Full PPN when 64KB True VIPT
  localparam int BEATS       = LINE_BYTES / (VELA_BUS_DATA_W / 8);
  localparam int BEAT_W      = (BEATS > 1) ? $clog2(BEATS) : 1;
  localparam int DATA_DEPTH  = SETS * BEATS;
  localparam int DATA_AW     = IDX_W + BEAT_W;
  localparam int BANK_DEPTH  = SETS * (BEATS / 2);
  localparam int BANK_AW     = IDX_W + 1;
  localparam bit PREF_EN     = CFG_ICACHE_PREF || CFG_ICACHE_FDIP;
  localparam int RECENT_NUM  = 16;
  localparam int RECENT_W    = 4;

  typedef enum logic [1:0] {
    IC_IDLE        = 2'd0,
    IC_WAIT_PREF   = 2'd1,
    IC_REFILL_REQ  = 2'd2,
    IC_REFILL_WAIT = 2'd3
  } ic_state_e;

  typedef enum logic [1:0] {
    PREF_IDLE = 2'd0,
    PREF_REQ  = 2'd1,
    PREF_WAIT = 2'd2
  } pref_state_e;

  // Demand Refill FSM & Tracking
  ic_state_e               st_q;
  logic [VELA_PADDR_W-1:0]   miss_paddr_q;
  logic [IDX_W-1:0]        miss_set_q;
  logic [BEAT_W-1:0]       miss_qword_q;
  logic [2:0]              miss_hw_off_q;
  logic [WAY_W-1:0]        victim_way_q;
  logic [BEAT_W-1:0]       beat_cnt_q;
  logic [127:0]            refill_qword_q;
  logic [127:0]            refill_qword_hi_q;
  logic                    refill_err_q;
  logic                    refill_flushed_q;
  logic                    fencei_during_refill_q;

  // Registered Refill / Prefetch-Merge Completion Response
  logic                    refill_rsp_valid_q;
  logic [127:0]            refill_rsp_data_q;
  logic                    refill_rsp_err_q;

  // Next-Line Instruction Stream Buffer (ISB) Prefetcher State
  pref_state_e             pref_st_q;
  logic [LINE_ADDR_W-1:0]  pref_paddr_q;
  logic [BEAT_W-1:0]       pref_beat_q;
  logic                    pref_err_q;
  logic                    pref_fencei_q;
  logic                    isb_valid_q;
  logic [LINE_ADDR_W-1:0]  isb_paddr_q;
  logic [511:0]            isb_data_q; // Unreset 64B stream buffer

  // S1 Pipeline Registers
  logic                    s1_valid_q;
  logic [VELA_PADDR_W-1:0]   s1_paddr_q;
  logic [IDX_W-1:0]        s1_set_q;
  logic [BEAT_W-1:0]       s1_qword_q;
  logic [2:0]              s1_hw_off_q;

  // Metadata Arrays (2D packed for clean 1-line async reset / FENCE.I across 128+ sets)
  logic [SETS-1:0][WAYS-1:0]  valid_q;
  logic [SETS-1:0][6:0]       plru_q;
  logic [SETS-1:0][WAY_W-1:0] rr_q;

  // 16-Entry Recently-Hit/Filled Line Filter for FDIP (prevents redundant bus fetches on hot loops)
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

  // S0 Decoded VIPT Index, Quadword & Halfword Offset (Zero-Extra-Storage Even/Odd Bank Fetch)
  logic [IDX_W-1:0]        s0_set_c;
  logic [BEAT_W-1:0]       s0_qword_c;
  logic [2:0]              s0_hw_off_c;
  logic [BANK_AW-1:0]      s0_even_addr_c;
  logic [BANK_AW-1:0]      s0_odd_addr_c;
  logic                    s0_fire_c;
  assign s0_set_c       = req_vaddr_i[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign s0_qword_c     = req_vaddr_i[LINE_OFF_W - 1 : 4];
  assign s0_hw_off_c    = req_vaddr_i[3:1];
  assign s0_even_addr_c = {s0_set_c, (s0_qword_c != 2'd0)};
  assign s0_odd_addr_c  = {s0_set_c, s0_qword_c[1]};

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
      2'd0: begin lo_q = line512[127:0];   hi_q = line512[255:128]; end
      2'd1: begin lo_q = line512[255:128]; hi_q = line512[383:256]; end
      2'd2: begin lo_q = line512[383:256]; hi_q = line512[511:384]; end
      default: begin lo_q = line512[511:384]; hi_q = 128'd0; end
    endcase
    extract_line512_128 = extract_unaligned_128(lo_q, hi_q, hw_off);
  endfunction

  // S1 Decoded Tag, Line Address & Cacheability (True VIPT: Tag covers full PA[39:12] incl. PA[12])
  logic [TAG_W-1:0]        s1_tag_c;
  logic [LINE_ADDR_W-1:0]  s1_line_c;
  logic                    s1_cacheable_c;
  assign s1_tag_c       = s1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W + PAGE_IDX_W];
  assign s1_line_c      = s1_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign s1_cacheable_c = ((s1_paddr_q >= SOC_RAM_BASE) && (s1_paddr_q <= SOC_RAM_END)) ||
                          ((s1_paddr_q >= SOC_BOOTROM_BASE) && (s1_paddr_q <= SOC_BOOTROM_END));

  // Back-Invalidate & FDIP Decoded Addresses (Invalidate both VA colors for L2 PA back-invalidate)
  logic [LINE_ADDR_W-1:0]  backinv_line_c;
  logic [IDX_W-1:0]        backinv_set_c;
  logic [IDX_W-1:0]        backinv_alt_set_c;
  logic [PAGE_IDX_W-1:0]   backinv_pset_c;
  logic [LINE_ADDR_W-1:0]  fdip_line_c;
  logic                    fdip_in_ram_c;
  assign backinv_line_c    = backinv_paddr_i[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign backinv_set_c     = backinv_paddr_i[LINE_OFF_W + IDX_W - 1 : LINE_OFF_W];
  assign backinv_alt_set_c = backinv_set_c ^ COLOR_FLIP_MASK;
  assign backinv_pset_c    = backinv_paddr_i[LINE_OFF_W + PAGE_IDX_W - 1 : LINE_OFF_W];
  assign fdip_line_c       = fdip_pref_paddr_i[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign fdip_in_ram_c     = (fdip_pref_paddr_i >= SOC_RAM_BASE) && (fdip_pref_paddr_i <= SOC_RAM_END);

  // Refill & Prefetch Beat Control
  logic [TAG_W-1:0]        miss_tag_c;
  logic [LINE_ADDR_W-1:0]  miss_line_c;
  logic                    refill_beat_fire_c;
  logic                    refill_last_beat_c;
  logic                    refill_install_ok_c;
  logic                    pref_beat_fire_c;
  logic                    pref_last_beat_c;
  logic                    pref_install_ok_c;
  logic [BEAT_W-1:0]       last_beat_val_c;

  assign last_beat_val_c     = BEATS[BEAT_W-1:0] - {{(BEAT_W-1){1'b0}}, 1'b1};
  assign miss_tag_c          = miss_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W + PAGE_IDX_W];
  assign miss_line_c         = miss_paddr_q[VELA_PADDR_W - 1 : LINE_OFF_W];
  assign refill_beat_fire_c  = (st_q == IC_REFILL_WAIT) && mem_rsp_i.valid && (mem_rsp_i.id == 4'd0);
  assign refill_last_beat_c  = refill_beat_fire_c && (mem_rsp_i.rlast || (beat_cnt_q == last_beat_val_c));
  assign refill_install_ok_c = refill_last_beat_c && !(refill_err_q || mem_rsp_i.err) &&
                               !(fencei_during_refill_q || fencei_valid_i) &&
                               !(backinv_valid_i && (miss_set_q[PAGE_IDX_W-1:0] == backinv_pset_c));

  assign pref_beat_fire_c    = PREF_EN && (pref_st_q == PREF_WAIT) &&
                               mem_rsp_i.valid && (mem_rsp_i.id == 4'd0);
  assign pref_last_beat_c    = pref_beat_fire_c && (mem_rsp_i.rlast || (pref_beat_q == last_beat_val_c));
  assign pref_install_ok_c   = pref_last_beat_c && !(pref_err_q || mem_rsp_i.err) &&
                               !(pref_fencei_q || fencei_valid_i) &&
                               !(backinv_valid_i && (pref_paddr_q == backinv_line_c));

  // Per-Way Synchronous 1D Tag & 2-Bank (Even/Odd 16B) Data Arrays (32 KB total capacity)
  logic [WAYS-1:0][TAG_W-1:0] tag_rdata_c;
  logic [WAYS-1:0][127:0]     data_even_rdata_c;
  logic [WAYS-1:0][127:0]     data_odd_rdata_c;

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
      logic               way_even_we;
      logic               way_odd_we;
      logic [IDX_W-1:0]   way_tag_addr;
      logic [BANK_AW-1:0] way_even_addr;
      logic [BANK_AW-1:0] way_odd_addr;

      assign way_tag_we    = refill_install_ok_c && (victim_way_q == gw[WAY_W-1:0]);
      assign way_even_we   = refill_beat_fire_c  && (victim_way_q == gw[WAY_W-1:0]) && !beat_cnt_q[0];
      assign way_odd_we    = refill_beat_fire_c  && (victim_way_q == gw[WAY_W-1:0]) &&  beat_cnt_q[0];
      assign way_tag_addr  = way_tag_we  ? miss_set_q : s0_set_c;
      assign way_even_addr = way_even_we ? {miss_set_q, beat_cnt_q[1]} : s0_even_addr_c;
      assign way_odd_addr  = way_odd_we  ? {miss_set_q, beat_cnt_q[1]} : s0_odd_addr_c;

      always_ff @(posedge clk_i) begin
        if (way_tag_we) begin
          tag_mem[way_tag_addr] <= miss_tag_c;
        end else if (s0_fire_c) begin
          tag_q <= tag_mem[way_tag_addr];
        end
      end

      always_ff @(posedge clk_i) begin
        if (way_even_we) begin
          data_even_mem[way_even_addr] <= mem_rsp_i.rdata;
        end else if (s0_fire_c) begin
          data_even_q <= data_even_mem[way_even_addr];
        end
      end

      always_ff @(posedge clk_i) begin
        if (way_odd_we) begin
          data_odd_mem[way_odd_addr] <= mem_rsp_i.rdata;
        end else if (s0_fire_c) begin
          data_odd_q <= data_odd_mem[way_odd_addr];
        end
      end

      assign tag_rdata_c[gw]       = tag_q;
      assign data_even_rdata_c[gw] = data_even_q;
      assign data_odd_rdata_c[gw]  = data_odd_q;
    end
  endgenerate

  // Unreset 64B ISB Data Buffer Update
  always_ff @(posedge clk_i) begin
    if (pref_beat_fire_c) begin
      isb_data_q[{pref_beat_q, 7'b0} +: 128] <= mem_rsp_i.rdata;
    end
  end

  // S1 Tag Match (8-Way Cache Hit + 1-Line ISB Hit)
  logic             s1_cache_hit_c;
  logic [WAY_W-1:0] s1_hit_way_c;
  logic [127:0]     s1_cache_hit_data_c;
  logic             s1_isb_hit_c;
  logic             s1_any_hit_c;
  logic [127:0]     s1_hit_data_c;
  logic             s1_demand_miss_c;

  always_comb begin
    logic [127:0] hit_even, hit_odd, hit_lo, hit_hi;
    s1_cache_hit_c      = 1'b0;
    s1_hit_way_c        = {WAY_W{1'b0}};
    hit_even            = 128'd0;
    hit_odd             = 128'd0;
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

  assign s1_isb_hit_c     = PREF_EN && s1_valid_q && s1_cacheable_c && !fencei_valid_i &&
                            !(backinv_valid_i && (isb_paddr_q == backinv_line_c)) &&
                            !s1_cache_hit_c && isb_valid_q && (isb_paddr_q == s1_line_c);
  assign s1_any_hit_c     = s1_cache_hit_c || s1_isb_hit_c;
  assign s1_hit_data_c    = s1_cache_hit_c ? s1_cache_hit_data_c
                                           : extract_line512_128(isb_data_q, s1_qword_q, s1_hw_off_q);
  assign s1_demand_miss_c = (st_q == IC_IDLE) && !flush_i && s1_valid_q && s1_cacheable_c && !s1_any_hit_c;

  // 16-Entry Recently-Hit/Filled Line Filter Lookup & FDIP Eligibility
  logic                   rec_ins_en_c;
  logic [LINE_ADDR_W-1:0] rec_ins_line_c;
  logic                   rec_ins_dup_c;
  logic                   fdip_in_recent_c;
  logic                   fdip_trig_c;

  assign rec_ins_en_c   = CFG_ICACHE_FDIP && !fencei_valid_i && (
                            refill_install_ok_c ||
                            ((st_q == IC_IDLE) && !flush_i && s1_valid_q && s1_cache_hit_c)
                          );
  assign rec_ins_line_c = refill_install_ok_c ? miss_line_c : s1_line_c;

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

  assign fdip_trig_c = CFG_ICACHE_FDIP && (st_q == IC_IDLE) && (pref_st_q == PREF_IDLE) &&
                       !fencei_valid_i && !flush_i && !s1_demand_miss_c &&
                       fdip_pref_valid_i && fdip_in_ram_c &&
                       !(isb_valid_q && (isb_paddr_q == fdip_line_c)) &&
                       !(s1_valid_q && (s1_line_c == fdip_line_c)) &&
                       !(s0_fire_c && (req_paddr_i[VELA_PADDR_W-1:LINE_OFF_W] == fdip_line_c)) &&
                       !fdip_in_recent_c &&
                       !(backinv_valid_i && (backinv_line_c == fdip_line_c));

  always_ff @(posedge clk_i) begin
    if (rec_ins_en_c && !rec_ins_dup_c) begin
      recent_line_q[recent_ptr_q] <= rec_ins_line_c;
    end
  end

  // Victim Way Selection (Prefer invalid way; otherwise 8-Way Tree-PLRU or Round-Robin)
  logic [WAY_W-1:0] s1_victim_way_c;
  always_comb begin
    logic             found_inv;
    logic [WAY_W-1:0] inv_way;
    logic [WAY_W-1:0] repl_way;

    found_inv = 1'b0;
    inv_way   = {WAY_W{1'b0}};
    for (int w = 0; w < WAYS; w++) begin
      if (!found_inv && !valid_q[s1_set_q][w]) begin
        found_inv = 1'b1;
        inv_way   = w[WAY_W-1:0];
      end
    end

    if (WAYS == 8) begin
      logic [6:0] p;
      logic [2:0] pv;
      p     = plru_q[s1_set_q];
      pv[2] = p[0];
      pv[1] = pv[2] ? p[2] : p[1];
      pv[0] = pv[2] ? (pv[1] ? p[6] : p[5]) : (pv[1] ? p[4] : p[3]);
      repl_way = pv[WAY_W-1:0];
    end else begin
      repl_way = rr_q[s1_set_q];
    end

    s1_victim_way_c = found_inv ? inv_way : repl_way;
  end

  // Helper: Compute Next 7-bit Tree-PLRU State on Access to Way w[2:0]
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

  // Helper: Check if Next-Line Prefetch stays in same 4 KiB page, inside cacheable RAM,
  // and is not already resident in the ISB.
  function automatic logic pref_next_eligible(
    input logic [LINE_ADDR_W-1:0] cur_line,
    input logic                   cur_isb_v,
    input logic [LINE_ADDR_W-1:0] cur_isb_line
  );
    logic [LINE_ADDR_W-1:0] nxt_line;
    logic [VELA_PADDR_W-1:0]  nxt_pa;
    logic                   same_page;
    logic                   in_ram;
    logic                   dup_isb;

    nxt_line  = cur_line + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};
    nxt_pa    = {nxt_line, {LINE_OFF_W{1'b0}}};
    same_page = (nxt_line[LINE_ADDR_W-1 : 12-LINE_OFF_W] == cur_line[LINE_ADDR_W-1 : 12-LINE_OFF_W]);
    in_ram    = (nxt_pa >= SOC_RAM_BASE) && (nxt_pa <= SOC_RAM_END);
    dup_isb   = cur_isb_v && (cur_isb_line == nxt_line);
    pref_next_eligible = CFG_ICACHE_PREF && same_page && in_ram && !dup_isb;
  endfunction

  logic [2:0] s1_hit_way3_c;
  logic [2:0] victim_way3_c;
  always_comb begin
    s1_hit_way3_c = 3'd0;
    victim_way3_c = 3'd0;
    if (WAY_W >= 3) begin
      s1_hit_way3_c = s1_hit_way_c[2:0];
      victim_way3_c = victim_way_q[2:0];
    end else begin
      s1_hit_way3_c[WAY_W-1:0] = s1_hit_way_c;
      victim_way3_c[WAY_W-1:0] = victim_way_q;
    end
  end

  // Ready & Handshake (CPU hits proceed at full speed even while ISB prefetch is in flight!)
  assign req_ready_o = (st_q == IC_IDLE) && !fencei_valid_i && !backinv_valid_i && !flush_i &&
                       (!s1_valid_q || s1_any_hit_c || !s1_cacheable_c);
  assign s0_fire_c   = req_valid_i && req_ready_o;

  // CPU Fetch Response Output
  always_comb begin
    rsp_valid_o = 1'b0;
    rsp_data_o  = 128'd0;
    rsp_err_o   = 1'b0;

    if (!flush_i) begin
      if (refill_rsp_valid_q) begin
        rsp_valid_o = 1'b1;
        rsp_data_o  = refill_rsp_data_q;
        rsp_err_o   = refill_rsp_err_q;
      end else if (s1_valid_q && !fencei_valid_i) begin
        if (!s1_cacheable_c) begin
          rsp_valid_o = 1'b1;
          rsp_data_o  = 128'd0;
          rsp_err_o   = 1'b1;
        end else if (s1_any_hit_c) begin
          rsp_valid_o = 1'b1;
          rsp_data_o  = s1_hit_data_c;
          rsp_err_o   = 1'b0;
        end
      end
    end
  end

  // Burst Memory Read Request Output (Demand refill has strict priority over background ISB prefetch)
  logic pref_req_fire_c;
  assign pref_req_fire_c = PREF_EN && (st_q == IC_IDLE) && (pref_st_q == PREF_REQ) &&
                           !s1_demand_miss_c && !fencei_valid_i &&
                           !(backinv_valid_i && (pref_paddr_q == backinv_line_c));

  always_comb begin
    mem_req_o = '0;
    if ((st_q == IC_REFILL_REQ) && !flush_i) begin
      mem_req_o.valid = 1'b1;
      mem_req_o.we    = 1'b0;
      mem_req_o.burst = 1'b1;
      mem_req_o.id    = 4'd0;
      mem_req_o.addr  = {miss_paddr_q[VELA_PADDR_W-1:LINE_OFF_W], {LINE_OFF_W{1'b0}}};
      mem_req_o.wdata = {VELA_BUS_DATA_W{1'b0}};
      mem_req_o.wstrb = {VELA_BUS_STRB_W{1'b0}};
      mem_req_o.wlast = 1'b0;
    end else if (pref_req_fire_c) begin
      mem_req_o.valid = 1'b1;
      mem_req_o.we    = 1'b0;
      mem_req_o.burst = 1'b1;
      mem_req_o.id    = 4'd0;
      mem_req_o.addr  = {pref_paddr_q, {LINE_OFF_W{1'b0}}};
      mem_req_o.wdata = {VELA_BUS_DATA_W{1'b0}};
      mem_req_o.wstrb = {VELA_BUS_STRB_W{1'b0}};
      mem_req_o.wlast = 1'b0;
    end
  end

  // Complete ISB line combining latched beats + final arriving beat
  logic [511:0] pref_full_isb_c;
  always_comb begin
    pref_full_isb_c = isb_data_q;
    pref_full_isb_c[{pref_beat_q, 7'b0} +: 128] = mem_rsp_i.rdata;
  end

  // Sequential Control & Metadata Updates
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_q                   <= IC_IDLE;
      s1_valid_q             <= 1'b0;
      s1_paddr_q             <= {VELA_PADDR_W{1'b0}};
      s1_set_q               <= {IDX_W{1'b0}};
      s1_qword_q             <= {BEAT_W{1'b0}};
      s1_hw_off_q            <= 3'd0;
      miss_paddr_q           <= {VELA_PADDR_W{1'b0}};
      miss_set_q             <= {IDX_W{1'b0}};
      miss_qword_q           <= {BEAT_W{1'b0}};
      miss_hw_off_q          <= 3'd0;
      victim_way_q           <= {WAY_W{1'b0}};
      beat_cnt_q             <= {BEAT_W{1'b0}};
      refill_qword_q         <= 128'd0;
      refill_qword_hi_q      <= 128'd0;
      refill_err_q           <= 1'b0;
      refill_flushed_q       <= 1'b0;
      fencei_during_refill_q <= 1'b0;
      refill_rsp_valid_q     <= 1'b0;
      refill_rsp_data_q      <= 128'd0;
      refill_rsp_err_q       <= 1'b0;
      pref_st_q              <= PREF_IDLE;
      pref_paddr_q           <= {LINE_ADDR_W{1'b0}};
      pref_beat_q            <= {BEAT_W{1'b0}};
      pref_err_q             <= 1'b0;
      pref_fencei_q          <= 1'b0;
      isb_valid_q            <= 1'b0;
      isb_paddr_q            <= {LINE_ADDR_W{1'b0}};
      recent_valid_q         <= {RECENT_NUM{1'b0}};
      recent_ptr_q           <= {RECENT_W{1'b0}};
      cnt_hit_q              <= 32'd0;
      cnt_miss_q             <= 32'd0;
      cnt_pref_hit_q         <= 32'd0;
      valid_q <= '0;
      plru_q  <= '0;
      rr_q    <= '0;
    end else begin
      refill_rsp_valid_q <= 1'b0;

      // Recently-hit/filled line ring update (for FDIP hot-loop filter)
      if (rec_ins_en_c && !rec_ins_dup_c) begin
        recent_valid_q[recent_ptr_q] <= 1'b1;
        recent_ptr_q                 <= recent_ptr_q + {{(RECENT_W-1){1'b0}}, 1'b1};
      end

      // FENCE.I invalidates all L1 lines, ISB, and FDIP hot-line filter immediately
      if (fencei_valid_i) begin
        valid_q        <= '0;
        isb_valid_q    <= 1'b0;
        recent_valid_q <= {RECENT_NUM{1'b0}};
        recent_ptr_q   <= {RECENT_W{1'b0}};
        if (st_q != IC_IDLE) begin
          fencei_during_refill_q <= 1'b1;
        end
        if (pref_st_q == PREF_REQ) begin
          pref_st_q <= PREF_IDLE;
        end else if (pref_st_q == PREF_WAIT) begin
          pref_fencei_q <= 1'b1;
        end
      end

      // ----------------------------------------------------------------------
      // Background ISB Prefetcher FSM (shared by Next-Line and FDIP)
      // ----------------------------------------------------------------------
      if (PREF_EN) begin
        case (pref_st_q)
          PREF_REQ: begin
            if (fencei_valid_i || s1_demand_miss_c || (st_q != IC_IDLE) ||
                (backinv_valid_i && (pref_paddr_q == backinv_line_c))) begin
              // Cancel unissued prefetch immediately if demand miss, FENCE.I, or back-invalidate arrives
              pref_st_q <= PREF_IDLE;
            end else if (mem_req_ready_i) begin
              // Prefetch accepted on bus -> invalidate old ISB before overwriting isb_data_q
              isb_valid_q   <= 1'b0;
              pref_st_q     <= PREF_WAIT;
              pref_beat_q   <= {BEAT_W{1'b0}};
              pref_err_q    <= 1'b0;
              pref_fencei_q <= 1'b0;
            end
          end

          PREF_WAIT: begin
            if (pref_beat_fire_c) begin
              if (mem_rsp_i.err) begin
                pref_err_q <= 1'b1;
              end
              if (pref_last_beat_c) begin
                if (pref_install_ok_c) begin
                  isb_valid_q <= 1'b1;
                  isb_paddr_q <= pref_paddr_q;
                end
                pref_st_q <= PREF_IDLE;
              end else begin
                pref_beat_q <= pref_beat_q + {{(BEAT_W-1){1'b0}}, 1'b1};
              end
            end
          end

          default: ;
        endcase
      end

      // ----------------------------------------------------------------------
      // Demand Fetch & Refill FSM
      // ----------------------------------------------------------------------
      case (st_q)
        IC_IDLE: begin
          if (flush_i) begin
            s1_valid_q <= 1'b0;
          end else if (s1_demand_miss_c) begin
            s1_valid_q             <= 1'b0;
            miss_paddr_q           <= s1_paddr_q;
            miss_set_q             <= s1_set_q;
            miss_qword_q           <= s1_qword_q;
            miss_hw_off_q          <= s1_hw_off_q;
            victim_way_q           <= s1_victim_way_c;
            beat_cnt_q             <= {BEAT_W{1'b0}};
            refill_qword_hi_q      <= 128'd0;
            refill_err_q           <= 1'b0;
            refill_flushed_q       <= 1'b0;
            fencei_during_refill_q <= 1'b0;

            if (PREF_EN && (pref_st_q == PREF_WAIT) && !pref_last_beat_c) begin
              // Wait for in-flight ISB prefetch to drain cleanly (and hit-merge if same line!)
              st_q <= IC_WAIT_PREF;
            end else if (PREF_EN && (pref_st_q == PREF_WAIT) && pref_last_beat_c &&
                         pref_install_ok_c && (pref_paddr_q == s1_line_c)) begin
              // Prefetch completed on this exact cycle for our missing line: hit-merge immediately!
              cnt_hit_q          <= cnt_hit_q + 32'd1;
              cnt_pref_hit_q     <= cnt_pref_hit_q + 32'd1;
              refill_rsp_valid_q <= 1'b1;
              refill_rsp_data_q  <= extract_line512_128(pref_full_isb_c, s1_qword_q, s1_hw_off_q);
              refill_rsp_err_q   <= 1'b0;
              st_q               <= IC_IDLE;
            end else begin
              // Invalidate victim way immediately & launch demand burst refill
              valid_q[s1_set_q][s1_victim_way_c] <= 1'b0;
              st_q       <= IC_REFILL_REQ;
              cnt_miss_q <= cnt_miss_q + 32'd1;
            end
          end else begin
            // S1 Hit Update (L1 Cache Hit or ISB Hit)
            if (s1_valid_q && s1_any_hit_c && !fencei_valid_i) begin
              cnt_hit_q <= cnt_hit_q + 32'd1;
              if (s1_isb_hit_c) begin
                cnt_pref_hit_q <= cnt_pref_hit_q + 32'd1;
              end
              if (s1_cache_hit_c && (WAYS == 8)) begin
                plru_q[s1_set_q] <= plru_update_8(plru_q[s1_set_q], s1_hit_way3_c);
              end
            end

            // Prefetch Trigger: FDIP lookahead (priority) or Next-Line ISB stream continuation
            if (fdip_trig_c) begin
              pref_st_q    <= PREF_REQ;
              pref_paddr_q <= fdip_line_c;
            end else if (s1_valid_q && s1_isb_hit_c && !fencei_valid_i &&
                         (s1_qword_q == last_beat_val_c) && (pref_st_q == PREF_IDLE) &&
                         pref_next_eligible(isb_paddr_q, isb_valid_q, isb_paddr_q)) begin
              pref_st_q    <= PREF_REQ;
              pref_paddr_q <= isb_paddr_q + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};
            end

            // Advance S0 -> S1
            if (s0_fire_c) begin
              s1_valid_q  <= 1'b1;
              s1_paddr_q  <= req_paddr_i;
              s1_set_q    <= s0_set_c;
              s1_qword_q  <= s0_qword_c;
              s1_hw_off_q <= s0_hw_off_c;
            end else begin
              s1_valid_q <= 1'b0;
            end
          end
        end

        IC_WAIT_PREF: begin
          if (flush_i) begin
            refill_flushed_q <= 1'b1;
          end
          if (pref_last_beat_c) begin
            if (pref_install_ok_c &&
                (pref_paddr_q == miss_line_c)) begin
              // In-flight prefetch matched our demand miss! Serve directly from completed ISB!
              cnt_hit_q          <= cnt_hit_q + 32'd1;
              cnt_pref_hit_q     <= cnt_pref_hit_q + 32'd1;
              refill_rsp_valid_q <= !(flush_i || refill_flushed_q);
              refill_rsp_data_q  <= extract_line512_128(pref_full_isb_c, miss_qword_q, miss_hw_off_q);
              refill_rsp_err_q   <= 1'b0;
              st_q               <= IC_IDLE;
            end else if (flush_i || refill_flushed_q) begin
              st_q <= IC_IDLE;
            end else begin
              // Prefetch was for a different line (or errored) -> now launch demand burst refill
              valid_q[miss_set_q][victim_way_q] <= 1'b0;
              st_q                   <= IC_REFILL_REQ;
              fencei_during_refill_q <= 1'b0;
              cnt_miss_q             <= cnt_miss_q + 32'd1;
            end
          end
        end

        IC_REFILL_REQ: begin
          if (flush_i) begin
            // Request not yet accepted on bus (gated by !flush_i) -> abort cleanly
            st_q <= IC_IDLE;
          end else if (mem_req_ready_i) begin
            st_q       <= IC_REFILL_WAIT;
            beat_cnt_q <= {BEAT_W{1'b0}};
          end
        end

        IC_REFILL_WAIT: begin
          if (flush_i) begin
            refill_flushed_q <= 1'b1;
          end
          if (refill_beat_fire_c) begin
            logic [127:0] fin_lo_c, fin_hi_c;
            fin_lo_c = (beat_cnt_q == miss_qword_q) ? mem_rsp_i.rdata : refill_qword_q;
            fin_hi_c = ((miss_qword_q < 2'd3) && (beat_cnt_q == (miss_qword_q + 2'd1)))
                       ? mem_rsp_i.rdata : refill_qword_hi_q;
            if (beat_cnt_q == miss_qword_q) begin
              refill_qword_q <= mem_rsp_i.rdata;
            end
            if ((miss_qword_q < 2'd3) && (beat_cnt_q == (miss_qword_q + 2'd1))) begin
              refill_qword_hi_q <= mem_rsp_i.rdata;
            end
            if (mem_rsp_i.err) begin
              refill_err_q <= 1'b1;
            end
            if (refill_last_beat_c) begin
              if (refill_install_ok_c) begin
                valid_q[miss_set_q][victim_way_q] <= 1'b1;
                if (WAYS == 8) begin
                  plru_q[miss_set_q] <= plru_update_8(plru_q[miss_set_q], victim_way3_c);
                end else begin
                  rr_q[miss_set_q] <= (rr_q[miss_set_q] == WAYS[WAY_W-1:0] - {{(WAY_W-1){1'b0}}, 1'b1})
                                      ? {WAY_W{1'b0}}
                                      : (rr_q[miss_set_q] + {{(WAY_W-1){1'b0}}, 1'b1});
                end
                // Trigger Next-Line ISB Prefetch for L + 64B (same 4 KiB page & RAM-only)
                if (pref_next_eligible(miss_line_c, isb_valid_q, isb_paddr_q)) begin
                  pref_st_q    <= PREF_REQ;
                  pref_paddr_q <= miss_line_c + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};
                end
              end
              refill_rsp_valid_q <= !(flush_i || refill_flushed_q);
              refill_rsp_data_q  <= extract_unaligned_128(fin_lo_c, fin_hi_c, miss_hw_off_q);
              refill_rsp_err_q   <= refill_err_q || mem_rsp_i.err;
              st_q               <= IC_IDLE;
            end else begin
              beat_cnt_q <= beat_cnt_q + {{(BEAT_W-1){1'b0}}, 1'b1};
            end
          end
        end

        default: st_q <= IC_IDLE;
      endcase

      // Coherence-Ready L2 Snoop-Filter Back-Invalidate Hook (both VA colors for 64KB True VIPT)
      if (backinv_valid_i) begin
        valid_q[backinv_set_c]     <= {WAYS{1'b0}};
        valid_q[backinv_alt_set_c] <= {WAYS{1'b0}};
        if (isb_valid_q && (isb_paddr_q == backinv_line_c)) begin
          isb_valid_q <= 1'b0;
        end
        if ((st_q != IC_IDLE) && (miss_set_q[PAGE_IDX_W-1:0] == backinv_pset_c)) begin
          fencei_during_refill_q <= 1'b1;
        end
        if ((pref_st_q == PREF_WAIT) && (pref_paddr_q == backinv_line_c)) begin
          pref_fencei_q <= 1'b1;
        end
        for (int r = 0; r < RECENT_NUM; r++) begin
          if (recent_line_q[r][PAGE_IDX_W-1:0] == backinv_pset_c) begin
            recent_valid_q[r] <= 1'b0;
          end
        end
      end
    end
  end

  wire unused_ic_ok = (^req_vaddr_i[VELA_XLEN-1:LINE_OFF_W+IDX_W]) ^ (^req_vaddr_i[3:0]) ^
                      (^s1_paddr_q[LINE_OFF_W+PAGE_IDX_W-1:0]) ^ (^miss_paddr_q[LINE_OFF_W-1:0]) ^
                      (^isb_paddr_q) ^ (^pref_paddr_q) ^
                      (^fdip_pref_paddr_i) ^ (^backinv_paddr_i);
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 M2 Coherent Non-Blocking Sv39 MemBlock
// - 32-entry FA Sv39 D-TLB + 128-entry 4W Unified L2 STLB + 3-level Sv39 Hardware PTW
//   (shared via arbiter with Frontend 16-entry I-TLB)
// - 32 KB 8-Way VIPT Write-Back Non-Blocking L1 D$ with parameterized MSHR (1/2/4/8)
// - 24-LQ / 16-SQ circular queues with exact Physical-Address 64-bit STLF & RV64A (LR/SC/AMO)
// - Architectural Research Switches:
//     CFG_DCACHE_MSHR : Number of non-blocking L1 D$ MSHRs (1, 2, 4, 8)
//     CFG_MEM_SPEC_LD : Speculative Load bypass over unresolved older Stores +
//                       256x2-bit Store-Wait Table MDP + exact ROB-head violation replay
//     CFG_STLF_FAST   : Zero-wait 1-cycle Pure-STLF Load hit bypassing L1 D$
//     CFG_DCACHE_PREF : 16-entry PC-indexed Hardware Stride Prefetcher

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_memblock #(
  parameter int CFG_DCACHE_MSHR   = VELA_DCACHE_MSHR_NUM,
  parameter bit CFG_MEM_SPEC_LD   = 1'b1,
  parameter bit CFG_STLF_FAST     = 1'b1,
  parameter bit CFG_DCACHE_PREF   = 1'b1,
  parameter bit CFG_STA_STD_SPLIT = 1'b0,
  parameter bit CFG_LD_PRIO_DRAIN = 1'b0,
  parameter bit CFG_MSHR_COALESCE = 1'b0,
  parameter bit CFG_PIPE_ST_DRAIN = 1'b1,
  parameter bit CFG_L1D_BERTI     = 1'b1,
  parameter bit CFG_L1D_8BANK_XOR = 1'b1,
  parameter bit CFG_BERTI_V6          = 1'b1,
  parameter bit CFG_BERTI_V7          = 1'b1,
  parameter bit CFG_DC_FAST_FILL      = 1'b1,
  parameter bit CFG_NONBLOCK_ST_DRAIN = 1'b1,
  parameter bit CFG_WC_MSHR           = 1'b1,
  parameter bit CFG_PTW_PWC           = 1'b1,
  parameter bit CFG_STORE_SETS        = 1'b1
) (
  input  logic                                clk_i,
  input  logic                                rst_ni,
  input  logic                                flush_i,
  input  trap_flush_t                         trap_flush_i,
  input  br_redir_t                           br_redir_i,
  input  csr_live_t                           csr_live_i,

  // Allocation from Rename (up to VELA_DISPATCH_W lanes)
  input  mem_alloc_t [VELA_DISPATCH_W-1:0]      alloc_i,
  output logic [VELA_LQ_W:0]                    lq_free_o,
  output logic [VELA_LQ_W-1:0]                  lq_tail_o,
  output logic [VELA_SQ_W:0]                    sq_free_o,
  output logic [VELA_SQ_W-1:0]                  sq_tail_o,

  // Issue from IQ_MEM (Port 4: AGU0) + exact Load/Store PC from FTQ
  input  mem_issue_t                          issue_i,
  input  logic [VELA_XLEN-1:0]                  issue_pc_i,
  output logic                                issue_ready_o,

  // Issue from IQ_MEM1 (Port 8: AGU1 Load-Only) + exact Load PC from FTQ
  input  mem_issue_t                          issue1_i,
  input  logic [VELA_XLEN-1:0]                  issue1_pc_i,
  output logic                                issue1_ready_o,

  // M17D1 Dedicated Store-Data-Only (STD) Channel (zero AGU0/AGU1/CDB contention!)
  input  mem_std_t                            mem_std_i,
  output logic                                std_done_valid_o,
  output logic [VELA_ROB_W-1:0]                 std_done_rob_idx_o,

  // ROB Commit / Barrier / Speculative Replay Handshake
  input  logic [VELA_ROB_W-1:0]                 rob_head_i,
  input  logic                                commit_store_i,
  input  logic [2:0]                          commit_store_cnt_i,
  input  logic [VELA_SQ_W-1:0]                  commit_sq_idx_i,
  input  logic                                commit_load_i,
  input  logic [2:0]                          commit_load_cnt_i,
  input  logic                                mem_replay_i,
  input  logic [VELA_XLEN-1:0]                  mem_replay_pc_i,
  output logic                                sq_empty_o,
  output logic                                mem_viol_valid_o,
  output logic [VELA_ROB_W-1:0]                 mem_viol_rob_idx_o,

  // CDB Writeback Channels (Port 4: Load0/Store/AMO/MSHR; Port 8: Load1 Parallel Hit/STLF)
  output cdb_wb_t                             wb_o,
  output cdb_wb_t                             wb1_o,

  // Coherent Vector LSU Channel (VPU-128 -> Shared Sv39/Sv39x4 D-TLB+PTW + 64KB VIPT L1D + 512KB L2)
  input  vmem_req_t                           vmem_req_i,
  output logic                                vmem_req_ready_o,
  output vmem_rsp_t                           vmem_rsp_o,

  // Shared STLB/PTW Service Port for Frontend 16-entry I-TLB (Sv39 + Sv39x4)
  input  logic                                itlb_miss_valid_i,
  input  logic                                itlb_miss_bypass_stlb_i,
  input  logic                                itlb_miss_v_mode_i,
  input  logic                                itlb_miss_s1_bare_i,
  input  logic                                itlb_miss_s2_bare_i,
  input  logic [VELA_VMID_W-1:0]                itlb_miss_vmid_i,
  input  logic [VELA_XLEN-1:0]                  itlb_miss_vaddr_i,
  input  logic [VELA_ASID_W-1:0]                itlb_miss_asid_i,
  output logic                                itlb_refill_valid_o,
  output logic                                itlb_refill_fault_o,
  output logic                                itlb_refill_guest_fault_o,
  output logic                                itlb_refill_access_fault_o,
  output logic [VELA_GPA_W-1:0]                 itlb_refill_gpa_o,
  output logic                                itlb_refill_v_mode_o,
  output logic                                itlb_refill_s1_bare_o,
  output logic                                itlb_refill_s2_bare_o,
  output logic [VELA_VMID_W-1:0]                itlb_refill_vmid_o,
  output logic [VELA_GVPN_W-1:0]                itlb_refill_vpn_o,
  output logic [VELA_ASID_W-1:0]                itlb_refill_asid_o,
  output logic [VELA_PPN_W-1:0]                 itlb_refill_ppn_o,
  output logic [7:0]                          itlb_refill_flags_o,
  output logic [3:0]                          itlb_refill_g_flags_o,
  output logic [1:0]                          itlb_refill_pg_size_o,

  // Coherence status to Frontend I$ & L2 Snoop-Filter Back-Invalidate Hook
  output logic                                dc_flushing_o,
  input  logic                                dc_backinv_valid_i,
  input  logic [VELA_PADDR_W-1:0]               dc_backinv_paddr_i,

  // External Bus Ports (to vela_bus_xbar)
  output mem_burst_req_t                      dc_mem_req_o,
  input  logic                                dc_mem_req_ready_i,
  input  mem_burst_rsp_t                      dc_mem_rsp_i,

  output mmio_req_t                           mmio_req_o,
  input  logic                                mmio_req_ready_i,
  input  mmio_rsp_t                           mmio_rsp_i,

  output logic                                ptw_mem_req_valid_o,
  output logic [VELA_PADDR_W-1:0]               ptw_mem_req_paddr_o,
  input  logic                                ptw_mem_req_ready_i,
  input  logic                                ptw_mem_rsp_valid_i,
  input  logic [63:0]                         ptw_mem_rsp_rdata_i,
  input  logic                                ptw_mem_rsp_err_i,

  // Hardware Performance Counters
  output logic [31:0]                         cnt_dc_hit_o,
  output logic [31:0]                         cnt_dc_miss_o,
  output logic [31:0]                         cnt_dc_wb_o,
  output logic [31:0]                         cnt_dc_coalesce_o,
  output logic [31:0]                         cnt_mem_viol_o,
  output logic [31:0]                         cnt_stlf_fast_o,
  output logic [31:0]                         cnt_pref_issued_o
);
  // --------------------------------------------------------------------------
  // 0. Tag Constants & Helpers
  // --------------------------------------------------------------------------
  localparam logic [VELA_DC_TAG_W-1:0] TAG_ST_DRAIN = VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0];
  localparam logic [VELA_DC_TAG_W-1:0] TAG_LR_LOAD  = VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0] + {{(VELA_DC_TAG_W-1){1'b0}}, 1'b1};
  localparam logic [VELA_DC_TAG_W-1:0] TAG_AMO_RD   = VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0] + {{(VELA_DC_TAG_W-2){1'b0}}, 2'd2};
  localparam logic [VELA_DC_TAG_W-1:0] TAG_AMO_WR   = VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0] + {{(VELA_DC_TAG_W-2){1'b0}}, 2'd3};
  localparam logic [VELA_DC_TAG_W-1:0] TAG_VPU        = VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0] + {{(VELA_DC_TAG_W-3){1'b0}}, 3'd4};
  localparam int ST_NB_SLOTS                        = 8;
  localparam int ST_NB_W                            = 3;
  localparam int ST_LINE_W                          = VELA_PADDR_W - VELA_LINE_OFF_W;
  localparam logic [VELA_DC_TAG_W-1:0] TAG_ST_NB_BASE = VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0] + {{(VELA_DC_TAG_W-5){1'b0}}, 5'd16};
  localparam logic [VELA_DC_TAG_W-1:0] TAG_PREFETCH   = VELA_DC_TAG_PREF;

  function automatic logic is_addr_mmio(input logic [VELA_PADDR_W-1:0] pa);
    logic in_ram, in_rom;
    in_ram = (pa >= SOC_RAM_BASE[VELA_PADDR_W-1:0])     && (pa <= SOC_RAM_END[VELA_PADDR_W-1:0]);
    in_rom = (pa >= SOC_BOOTROM_BASE[VELA_PADDR_W-1:0]) && (pa <= SOC_BOOTROM_END[VELA_PADDR_W-1:0]);
    is_addr_mmio = !(in_ram || in_rom);
  endfunction

  function automatic logic is_addr_ram(input logic [VELA_PADDR_W-1:0] pa);
    is_addr_ram = (pa >= SOC_RAM_BASE[VELA_PADDR_W-1:0]) && (pa <= SOC_RAM_END[VELA_PADDR_W-1:0]);
  endfunction

  function automatic logic [VELA_LQ_W-1:0] lq_add(input logic [VELA_LQ_W-1:0] base, input logic [VELA_LQ_W-1:0] off);
    logic [VELA_LQ_W:0] s;
    s = {1'b0, base} + {1'b0, off};
    if (s >= VELA_LQ_ENTRIES[VELA_LQ_W:0]) lq_add = s[VELA_LQ_W-1:0] - VELA_LQ_ENTRIES[VELA_LQ_W-1:0];
    else                               lq_add = s[VELA_LQ_W-1:0];
  endfunction

  function automatic logic [63:0] format_load_data(
    input logic [5:0]  op,
    input logic        is_w32,
    input logic [2:0]  off,
    input logic [63:0] dw
  );
    logic [63:0] sh;
    sh = dw >> {off, 3'b000};
    case (op)
      LSU_LB,  LSU_HLV_B:               format_load_data = {{56{sh[7]}},  sh[7:0]};
      LSU_LH,  LSU_HLV_H:               format_load_data = {{48{sh[15]}}, sh[15:0]};
      LSU_LW,  LSU_HLV_W:               format_load_data = {{32{sh[31]}}, sh[31:0]};
      LSU_LD,  LSU_HLV_D:               format_load_data = sh;
      LSU_LBU, LSU_HLV_BU:              format_load_data = {56'd0, sh[7:0]};
      LSU_LHU, LSU_HLV_HU, LSU_HLVX_HU: format_load_data = {48'd0, sh[15:0]};
      LSU_LWU, LSU_HLV_WU, LSU_HLVX_WU: format_load_data = {32'd0, sh[31:0]};
      LSU_FLW:                          format_load_data = {32'hFFFF_FFFF, sh[31:0]};
      LSU_FLD:                          format_load_data = sh;
      LSU_LR,
      LSU_AMO:                          format_load_data = is_w32 ? {{32{sh[31]}}, sh[31:0]} : sh;
      default:                          format_load_data = sh;
    endcase
  endfunction

  function automatic logic [63:0] compute_amo(
    input logic [3:0]  aop,
    input logic        is_w32,
    input logic [63:0] old_v,
    input logic [63:0] src_v
  );
    logic [63:0] a, b, r;
    a = is_w32 ? {{32{old_v[31]}}, old_v[31:0]} : old_v;
    b = is_w32 ? {{32{src_v[31]}}, src_v[31:0]} : src_v;
    case (aop)
      AMO_SWAP: r = b;
      AMO_ADD:  r = a + b;
      AMO_XOR:  r = a ^ b;
      AMO_AND:  r = a & b;
      AMO_OR:   r = a | b;
      AMO_MIN:  r = ($signed(a) < $signed(b)) ? a : b;
      AMO_MAX:  r = ($signed(a) > $signed(b)) ? a : b;
      AMO_MINU: r = (is_w32 ? (old_v[31:0] < src_v[31:0]) : (old_v < src_v)) ? a : b;
      AMO_MAXU: r = (is_w32 ? (old_v[31:0] > src_v[31:0]) : (old_v > src_v)) ? a : b;
      default:  r = b;
    endcase
    compute_amo = r;
  endfunction

  // --------------------------------------------------------------------------
  // 1. Store Queue (SQ: 16 entries) & Load Queue (LQ: 24 entries)
  // --------------------------------------------------------------------------
  typedef struct packed {
    logic [VELA_PADDR_W-1:0]   paddr;     // 8-byte aligned physical address {pa[39:3], 3'b0}
    logic                    va_color;  // VA[12] color bit for 64KB True VIPT store-drain hit
    logic [2:0]              ea_off;    // Byte offset within dword (for STD-only wdata shift)
    logic [63:0]             wdata;
    logic [7:0]              wstrb;
    logic                    fault;     // Deferred STA-only fault (emitted on STD completion)
    logic [4:0]              exc_code;
    logic [VELA_XLEN-1:0]      exc_tval;
    logic [VELA_GPA_W-3:0]     exc_tval2;
    logic [VELA_BR_MASK_W-1:0] br_dep_mask;
  } sq_payload_t;

  logic [VELA_SQ_ENTRIES-1:0] sq_valid_q;
  logic [VELA_SQ_ENTRIES-1:0] sq_addr_v_q;
  logic [VELA_SQ_ENTRIES-1:0] sq_data_v_q;
  logic [VELA_SQ_ENTRIES-1:0] sq_comm_q;
  sq_payload_t              sq_pay_q [0:VELA_SQ_ENTRIES-1];
  logic [VELA_SQ_W:0]         sq_head_q;
  logic [VELA_SQ_W:0]         sq_tail_q;

  typedef struct packed {
    logic [VELA_ROB_W-1:0]     rob_idx;
    logic [VELA_AREG_W-1:0]    arch_rd;
    logic [VELA_PRF_W-1:0]     pd;
    logic                    rd_en;
    logic [1:0]              rd_dom;
    logic [5:0]              lsu_op;
    logic                    is_word32;
    logic [VELA_SQ_W-1:0]      sq_idx;      // SQ tail snapshot at rename (for violation check)
    logic [VELA_XLEN-1:0]      ea;
    logic [VELA_PADDR_W-1:0]   paddr;       // 8-byte aligned physical address
    logic [7:0]              ld_bmask;    // Byte mask read by this load
    logic [7:0]              stlf_mask;
    logic [63:0]             stlf_data;
    logic [VELA_BR_MASK_W-1:0] br_dep_mask;
  } lq_payload_t;

  logic [VELA_LQ_ENTRIES-1:0] lq_valid_q;    // Allocated & uncommitted
  logic [VELA_LQ_ENTRIES-1:0] lq_issued_q;   // Address resolved & issued (for violation check)
  logic [VELA_LQ_ENTRIES-1:0] lq_inflight_q; // Outstanding in L1 D$ (waiting for dc_rsp)
  logic [VELA_LQ_ENTRIES-1:0] lq_killed_q;   // Squashed while in-flight in L1 D$
  lq_payload_t              lq_pay_q [0:VELA_LQ_ENTRIES-1];
  logic [VELA_LQ_W-1:0]       lq_head_q;
  logic [VELA_LQ_W-1:0]       lq_tail_q;
  logic [VELA_LQ_W:0]         lq_cnt_q;

  // Reservation set for LR/SC (tracked on physical address!)
  logic                     lr_valid_q;
  logic [VELA_PADDR_W-1:0]    lr_paddr_q;

  // 256 x 2-bit Store-Wait Table MDP (Legacy) + Classic Store Sets (256x6b SSIT + 32x7b LFST)
  logic [255:0][1:0]        mdp_cnt_q;
  logic [13:0]              mdp_decay_cnt_q;

  localparam int SS_SSID_N = 32;
  localparam int SS_SSID_W = 5;
  logic [255:0]             ssit_v_q;
  logic [SS_SSID_W-1:0]     ssit_id_q   [0:255];
  logic [SS_SSID_W-1:0]     ssit_alloc_q;
  logic [15:0]              ssit_clr_cnt_q;
  logic [SS_SSID_N-1:0]                lfst_v_q;
  logic [SS_SSID_N-1:0][VELA_SQ_W-1:0]   lfst_sq_q;
  logic [VELA_SQ_ENTRIES-1:0] sq_ssid_v_q;
  logic [SS_SSID_W-1:0]     sq_ssid_q   [0:VELA_SQ_ENTRIES-1];
  logic [7:0]               sq_pc_idx_q [0:VELA_SQ_ENTRIES-1];
  logic [VELA_LQ_ENTRIES-1:0] lq_dep_v_q;
  logic [VELA_SQ_W-1:0]       lq_dep_sq_q [0:VELA_LQ_ENTRIES-1];
  logic [7:0]               lq_pc_idx_q [0:VELA_LQ_ENTRIES-1];

  // 16-entry PC-indexed Hardware Stride Prefetcher
  logic [15:0]              pref_valid_q;
  logic [VELA_PADDR_W-1:0]    pref_last_pa_q [0:15];
  logic signed [11:0]       pref_stride_q  [0:15];
  logic [15:0][1:0]         pref_conf_q;
  logic                     pref_pend_valid_q;
  logic [VELA_PADDR_W-1:0]    pref_pend_pa_q;

  // Queue credits: reserve 1 sentinel SQ slot (max 31 live) so ld.sq_idx == sq_head[4:0]
  // unambiguously means older_dist == 0 (never wraps to 32 when store+load share a bundle).
  localparam logic [VELA_SQ_W:0] SQ_MAX_USABLE = VELA_SQ_ENTRIES[VELA_SQ_W:0] - {{VELA_SQ_W{1'b0}}, 1'b1};
  logic [VELA_SQ_W:0] sq_used;
  assign sq_used   = sq_tail_q - sq_head_q;
  assign sq_free_o = (sq_used >= SQ_MAX_USABLE) ? {(VELA_SQ_W+1){1'b0}} : (SQ_MAX_USABLE - sq_used);
  assign sq_tail_o = sq_tail_q[VELA_SQ_W-1:0];

  assign lq_free_o = VELA_LQ_ENTRIES[VELA_LQ_W:0] - lq_cnt_q;
  assign lq_tail_o = lq_tail_q;

  // --------------------------------------------------------------------------
  // 2. Effective Address Computation (3:2 CSA Front-End + 64-bit Kogge-Stone Adder)
  // --------------------------------------------------------------------------
  logic [VELA_XLEN-1:0] imm_sext;
  logic [VELA_XLEN-1:0] agu_idx_u, agu_idx_sh, agu_csa_s, agu_csa_c;
  logic [VELA_XLEN-2:0] agu_csa_maj;
  logic [VELA_XLEN-1:0] agu_op_a, agu_op_b;
  logic [VELA_XLEN-1:0] ea_agu_c;
  logic [VELA_XLEN-1:0] ea_c;
  logic               unused_ea_cout;

  // Coherent Vector LSU control state (shares Port 0 D-TLB/STLB/PTW + L1 D$ at ROB head!)
  logic               vmem_wait_dc_q;
  logic [2:0]         vmem_off_q;
  logic               vmem_we_q;
  logic [VELA_XLEN-1:0] vmem_va_q;
  vmem_rsp_t          vmem_fault_rsp_q;
  logic               vmem_active_c;
  logic [7:0]         vmem_wstrb_c;
  logic [63:0]        vmem_wdata_c;
  logic               vmem_can_fire_c;
  logic               vmem_send_dc_c;
  assign vmem_active_c = VELA_ENABLE_RVV && vmem_req_i.valid && !vmem_wait_dc_q && !vmem_fault_rsp_q.valid && !flush_i;

  always_comb begin
    logic [2:0] voff;
    voff = vmem_req_i.vaddr[2:0];
    unique case (vmem_req_i.size)
      2'd0: begin vmem_wstrb_c = 8'h01 << voff; vmem_wdata_c = {56'd0, vmem_req_i.wdata[7:0]}  << {voff, 3'b000}; end
      2'd1: begin vmem_wstrb_c = 8'h03 << voff; vmem_wdata_c = {48'd0, vmem_req_i.wdata[15:0]} << {voff, 3'b000}; end
      2'd2: begin vmem_wstrb_c = 8'h0F << voff; vmem_wdata_c = {32'd0, vmem_req_i.wdata[31:0]} << {voff, 3'b000}; end
      2'd3: begin vmem_wstrb_c = 8'hFF;         vmem_wdata_c = vmem_req_i.wdata; end
    endcase
  end

  assign imm_sext    = {{(VELA_XLEN-32){issue_i.imm[31]}}, issue_i.imm};
  assign agu_idx_u   = issue_i.agu_uw ? {32'd0, issue_i.store_val[31:0]} : issue_i.store_val;
  assign agu_idx_sh  = agu_idx_u << issue_i.agu_shamt;
  assign agu_csa_s   = issue_i.base_val ^ agu_idx_sh ^ imm_sext;
  assign agu_csa_maj = (issue_i.base_val[VELA_XLEN-2:0] & agu_idx_sh[VELA_XLEN-2:0]) |
                       (issue_i.base_val[VELA_XLEN-2:0] & imm_sext[VELA_XLEN-2:0])   |
                       (agu_idx_sh[VELA_XLEN-2:0]       & imm_sext[VELA_XLEN-2:0]);
  assign agu_csa_c   = {agu_csa_maj, 1'b0};
  assign agu_op_a   = (issue_i.agu_mode == 2'd1) ? agu_csa_s :
                      (issue_i.agu_mode == 2'd2) ? issue_pc_i :
                      (issue_i.agu_mode == 2'd3) ? {VELA_XLEN{1'b0}} : issue_i.base_val;
  assign agu_op_b   = (issue_i.agu_mode == 2'd1) ? agu_csa_c : imm_sext;

  vela_prefix_adder #(.WIDTH(VELA_XLEN)) u_agu_add (
    .a_i    (agu_op_a),
    .b_i    (agu_op_b),
    .cin_i  (1'b0),
    .sum_o  (ea_agu_c),
    .cout_o (unused_ea_cout)
  );
  assign ea_c = vmem_active_c ? vmem_req_i.vaddr : ea_agu_c;

  logic        issue_is_hlv;
  logic        issue_is_hlvx;
  logic        issue_is_hsv;
  logic        issue_is_normal_st;
  logic        issue_is_sta_only_c;
  logic        issue_is_std_only_c;
  logic        issue_is_normal_ld;
  logic        issue_is_lr;
  logic        issue_is_sc;
  logic        issue_is_amo;
  logic        issue_is_write_perm;

  assign issue_is_hlv        = !vmem_active_c && VELA_ENABLE_H && (issue_i.lsu_op >= LSU_HLV_B) && (issue_i.lsu_op <= LSU_HLVX_WU);
  assign issue_is_hlvx       = !vmem_active_c && VELA_ENABLE_H && ((issue_i.lsu_op == LSU_HLVX_HU) || (issue_i.lsu_op == LSU_HLVX_WU));
  assign issue_is_hsv        = !vmem_active_c && VELA_ENABLE_H && (issue_i.lsu_op >= LSU_HSV_B) && (issue_i.lsu_op <= LSU_HSV_D);
  assign issue_is_normal_st  = (issue_i.lsu_op == LSU_SB)  || (issue_i.lsu_op == LSU_SH) ||
                               (issue_i.lsu_op == LSU_SW)  || (issue_i.lsu_op == LSU_SD) ||
                               (issue_i.lsu_op == LSU_FSW) || (issue_i.lsu_op == LSU_FSD) ||
                               issue_is_hsv;
  assign issue_is_sta_only_c = !vmem_active_c && CFG_STA_STD_SPLIT && issue_is_normal_st && issue_i.is_sta_only;
  assign issue_is_std_only_c = !vmem_active_c && CFG_STA_STD_SPLIT && issue_is_normal_st && issue_i.is_std_only;
  assign issue_is_normal_ld  = (issue_i.lsu_op == LSU_LB)  || (issue_i.lsu_op == LSU_LH)  ||
                               (issue_i.lsu_op == LSU_LW)  || (issue_i.lsu_op == LSU_LD)  ||
                               (issue_i.lsu_op == LSU_LBU) || (issue_i.lsu_op == LSU_LHU) ||
                               (issue_i.lsu_op == LSU_LWU) || (issue_i.lsu_op == LSU_FLW) ||
                               (issue_i.lsu_op == LSU_FLD) || issue_is_hlv;
  assign issue_is_lr         = (issue_i.lsu_op == LSU_LR);
  assign issue_is_sc         = (issue_i.lsu_op == LSU_SC);
  assign issue_is_amo        = (issue_i.lsu_op == LSU_AMO);
  assign issue_is_write_perm = vmem_active_c ? vmem_req_i.we : (issue_is_normal_st || issue_is_sc || issue_is_amo);

  logic        misaligned_c;
  logic [7:0]  st_wstrb_c;
  logic [63:0] st_wdata_c;
  logic [7:0]  ld_bmask_c;
  logic [2:0]  ea_off;
  logic [2:0]  st_data_off_c;
  assign ea_off        = ea_c[2:0];
  assign st_data_off_c = issue_is_std_only_c ? sq_pay_q[issue_i.sq_idx].ea_off : ea_off;

  always_comb begin
    misaligned_c = 1'b0;
    st_wstrb_c   = 8'h00;
    st_wdata_c   = 64'd0;
    ld_bmask_c   = 8'h00;

    case (issue_i.lsu_op)
      LSU_LB, LSU_LBU, LSU_HLV_B, LSU_HLV_BU: begin
        misaligned_c = 1'b0;      ld_bmask_c = 8'h01 << ea_off;
      end
      LSU_LH, LSU_LHU, LSU_HLV_H, LSU_HLV_HU, LSU_HLVX_HU: begin
        misaligned_c = ea_c[0];   ld_bmask_c = 8'h03 << ea_off;
      end
      LSU_LW, LSU_LWU, LSU_FLW, LSU_HLV_W, LSU_HLV_WU, LSU_HLVX_WU: begin
        misaligned_c = |ea_c[1:0]; ld_bmask_c = 8'h0F << ea_off;
      end
      LSU_LD, LSU_FLD, LSU_HLV_D: begin
        misaligned_c = |ea_c[2:0]; ld_bmask_c = 8'hFF;
      end
      LSU_SB, LSU_HSV_B: begin
        misaligned_c = 1'b0;
        st_wstrb_c   = 8'h01 << ea_off;
        st_wdata_c   = {56'd0, issue_i.store_val[7:0]} << {st_data_off_c, 3'b000};
      end
      LSU_SH, LSU_HSV_H: begin
        misaligned_c = ea_c[0];
        st_wstrb_c   = 8'h03 << ea_off;
        st_wdata_c   = {48'd0, issue_i.store_val[15:0]} << {st_data_off_c, 3'b000};
      end
      LSU_SW, LSU_FSW, LSU_HSV_W: begin
        misaligned_c = |ea_c[1:0];
        st_wstrb_c   = 8'h0F << ea_off;
        st_wdata_c   = {32'd0, issue_i.store_val[31:0]} << {st_data_off_c, 3'b000};
      end
      LSU_SD, LSU_FSD, LSU_HSV_D: begin
        misaligned_c = |ea_c[2:0];
        st_wstrb_c   = 8'hFF;
        st_wdata_c   = issue_i.store_val;
      end
      LSU_LR, LSU_SC, LSU_AMO: begin
        misaligned_c = issue_i.is_word32 ? (|ea_c[1:0]) : (|ea_c[2:0]);
        st_wstrb_c   = issue_i.is_word32 ? (8'h0F << ea_off) : 8'hFF;
        ld_bmask_c   = st_wstrb_c;
        st_wdata_c   = issue_i.is_word32 ? ({32'd0, issue_i.store_val[31:0]} << {ea_off, 3'b000})
                                         : issue_i.store_val;
      end
      default: misaligned_c = 1'b0;
    endcase
    if (vmem_active_c) begin
      misaligned_c = 1'b0; // VPU splits 8B-crossing unaligned elements into clean sub-beats!
    end
  end

  // --------------------------------------------------------------------------
  // 2b. AGU1 Effective Address Computation & Alignment (Symmetric Dual-AGU CSA)
  // --------------------------------------------------------------------------
  logic [VELA_XLEN-1:0] imm1_sext;
  logic [VELA_XLEN-1:0] agu1_idx_u, agu1_idx_sh, agu1_csa_s, agu1_csa_c;
  logic [VELA_XLEN-2:0] agu1_csa_maj;
  logic [VELA_XLEN-1:0] agu1_op_a, agu1_op_b;
  logic [VELA_XLEN-1:0] ea1_c;
  logic               unused_ea1_cout;
  assign imm1_sext    = {{(VELA_XLEN-32){issue1_i.imm[31]}}, issue1_i.imm};
  assign agu1_idx_u   = issue1_i.agu_uw ? {32'd0, issue1_i.store_val[31:0]} : issue1_i.store_val;
  assign agu1_idx_sh  = agu1_idx_u << issue1_i.agu_shamt;
  assign agu1_csa_s   = issue1_i.base_val ^ agu1_idx_sh ^ imm1_sext;
  assign agu1_csa_maj = (issue1_i.base_val[VELA_XLEN-2:0] & agu1_idx_sh[VELA_XLEN-2:0]) |
                        (issue1_i.base_val[VELA_XLEN-2:0] & imm1_sext[VELA_XLEN-2:0])   |
                        (agu1_idx_sh[VELA_XLEN-2:0]       & imm1_sext[VELA_XLEN-2:0]);
  assign agu1_csa_c   = {agu1_csa_maj, 1'b0};
  assign agu1_op_a    = (issue1_i.agu_mode == 2'd1) ? agu1_csa_s :
                        (issue1_i.agu_mode == 2'd2) ? issue1_pc_i :
                        (issue1_i.agu_mode == 2'd3) ? {VELA_XLEN{1'b0}} : issue1_i.base_val;
  assign agu1_op_b    = (issue1_i.agu_mode == 2'd1) ? agu1_csa_c : imm1_sext;

  vela_prefix_adder #(.WIDTH(VELA_XLEN)) u_agu1_add (
    .a_i    (agu1_op_a),
    .b_i    (agu1_op_b),
    .cin_i  (1'b0),
    .sum_o  (ea1_c),
    .cout_o (unused_ea1_cout)
  );

  logic       misaligned1_c;
  logic [7:0] ld1_bmask_c;
  logic [2:0] ea1_off;
  assign ea1_off = ea1_c[2:0];

  always_comb begin
    misaligned1_c = 1'b0;
    ld1_bmask_c   = 8'h00;
    case (issue1_i.lsu_op)
      LSU_LB, LSU_LBU:          begin misaligned1_c = 1'b0;        ld1_bmask_c = 8'h01 << ea1_off; end
      LSU_LH, LSU_LHU:          begin misaligned1_c = ea1_c[0];    ld1_bmask_c = 8'h03 << ea1_off; end
      LSU_LW, LSU_LWU, LSU_FLW: begin misaligned1_c = |ea1_c[1:0]; ld1_bmask_c = 8'h0F << ea1_off; end
      LSU_LD, LSU_FLD:          begin misaligned1_c = |ea1_c[2:0]; ld1_bmask_c = 8'hFF; end
      default:                  begin misaligned1_c = 1'b0;        ld1_bmask_c = 8'h00; end
    endcase
  end

  // --------------------------------------------------------------------------
  // 3. Sv39 & Sv39x4 (H v1.0) Translation: 32D-TLB + 128-STLB + Shared 2D PTW
  // --------------------------------------------------------------------------
  // Port 0 effective virtualization context (handles V=1, HLV/HLVX/HSV, and MPRV+MPV)
  logic                 use_mprv_c;
  logic                 eff_v_mode_c;
  logic [1:0]           eff_priv_c;
  logic [VELA_XLEN-1:0]   eff_satp_c;
  logic                 s1_bare_c;
  logic                 s2_bare_c;
  logic                 vm_en_c;
  logic [VELA_ASID_W-1:0] cur_asid_c;
  logic [VELA_VMID_W-1:0] cur_vmid_c;
  logic                 eff_sum_c;
  logic                 eff_s1_mxr_c;
  logic                 va_canonical_c;
  logic                 addr_in_range_c;
  logic [VELA_GVPN_W-1:0] ea_gvpn_c;

  assign use_mprv_c      = (csr_live_i.priv == PRIV_M) && csr_live_i.mprv && !issue_is_hlv && !issue_is_hsv;
  assign eff_v_mode_c    = VELA_ENABLE_H && (csr_live_i.v_mode || issue_is_hlv || issue_is_hsv ||
                                           (use_mprv_c && (csr_live_i.mpp != PRIV_M) && csr_live_i.mpv));
  assign eff_priv_c      = (issue_is_hlv || issue_is_hsv) ? (csr_live_i.spvp ? PRIV_S : PRIV_U)
                                                          : (use_mprv_c ? csr_live_i.mpp : csr_live_i.priv);
  assign eff_satp_c      = eff_v_mode_c ? csr_live_i.vsatp : csr_live_i.satp;
  assign s1_bare_c       = (eff_satp_c[63:60] != 4'd8) || (!eff_v_mode_c && (eff_priv_c == PRIV_M));
  assign s2_bare_c       = !eff_v_mode_c || (csr_live_i.hgatp[63:60] != 4'd8);
  assign vm_en_c         = eff_v_mode_c ? (!s1_bare_c || !s2_bare_c) : !s1_bare_c;
  assign cur_asid_c      = eff_satp_c[59:44];
  assign cur_vmid_c      = csr_live_i.hgatp[57:44];
  assign eff_sum_c       = eff_v_mode_c ? csr_live_i.vs_sum : csr_live_i.sum;
  assign eff_s1_mxr_c    = eff_v_mode_c ? (csr_live_i.m_mxr || csr_live_i.vs_mxr) : csr_live_i.m_mxr;
  assign va_canonical_c  = (ea_c[63:38] == 26'd0) || (ea_c[63:38] == 26'h3FF_FFFF);
  assign addr_in_range_c = s1_bare_c ? (ea_c[63:VELA_GPA_W] == 23'd0) : va_canonical_c;
  assign ea_gvpn_c       = s1_bare_c ? ea_c[VELA_GPA_W-1:12] : {2'b00, ea_c[38:12]};

  // Port 1 (AGU1 Load-Only) effective virtualization context (never HLV/HSV)
  logic                 use_mprv1_c;
  logic                 eff1_v_mode_c;
  logic [1:0]           eff1_priv_c;
  logic [VELA_XLEN-1:0]   eff1_satp_c;
  logic                 s1_bare1_c;
  logic                 s2_bare1_c;
  logic                 vm1_en_c;
  logic [VELA_ASID_W-1:0] cur1_asid_c;
  logic                 eff1_sum_c;
  logic                 eff1_s1_mxr_c;
  logic                 va1_canonical_c;
  logic                 addr1_in_range_c;
  logic [VELA_GVPN_W-1:0] ea1_gvpn_c;

  assign use_mprv1_c      = (csr_live_i.priv == PRIV_M) && csr_live_i.mprv;
  assign eff1_v_mode_c    = VELA_ENABLE_H && (csr_live_i.v_mode ||
                                            (use_mprv1_c && (csr_live_i.mpp != PRIV_M) && csr_live_i.mpv));
  assign eff1_priv_c      = use_mprv1_c ? csr_live_i.mpp : csr_live_i.priv;
  assign eff1_satp_c      = eff1_v_mode_c ? csr_live_i.vsatp : csr_live_i.satp;
  assign s1_bare1_c       = (eff1_satp_c[63:60] != 4'd8) || (!eff1_v_mode_c && (eff1_priv_c == PRIV_M));
  assign s2_bare1_c       = !eff1_v_mode_c || (csr_live_i.hgatp[63:60] != 4'd8);
  assign vm1_en_c         = eff1_v_mode_c ? (!s1_bare1_c || !s2_bare1_c) : !s1_bare1_c;
  assign cur1_asid_c      = eff1_satp_c[59:44];
  assign eff1_sum_c       = eff1_v_mode_c ? csr_live_i.vs_sum : csr_live_i.sum;
  assign eff1_s1_mxr_c    = eff1_v_mode_c ? (csr_live_i.m_mxr || csr_live_i.vs_mxr) : csr_live_i.m_mxr;
  assign va1_canonical_c  = (ea1_c[63:38] == 26'd0) || (ea1_c[63:38] == 26'h3FF_FFFF);
  assign addr1_in_range_c = s1_bare1_c ? (ea1_c[63:VELA_GPA_W] == 23'd0) : va1_canonical_c;
  assign ea1_gvpn_c       = s1_bare1_c ? ea1_c[VELA_GPA_W-1:12] : {2'b00, ea1_c[38:12]};

  logic                 dtlb_hit;
  logic [VELA_PPN_W-1:0]  dtlb_ppn;
  logic [7:0]           dtlb_flags;
  logic [3:0]           dtlb_g_flags;
  logic [1:0]           dtlb_pg_size;

  logic                 dtlb1_hit;
  logic [VELA_PPN_W-1:0]  dtlb1_ppn;
  logic [7:0]           dtlb1_flags;
  logic [3:0]           dtlb1_g_flags;
  logic [1:0]           dtlb1_pg_size;

  logic                 dtlb_refill_v;
  logic                 dtlb_refill_v_mode;
  logic                 dtlb_refill_s1_bare;
  logic                 dtlb_refill_s2_bare;
  logic [VELA_VMID_W-1:0] dtlb_refill_vmid;
  logic [VELA_GVPN_W-1:0] dtlb_refill_vpn;
  logic [VELA_ASID_W-1:0] dtlb_refill_asid;
  logic [VELA_PPN_W-1:0]  dtlb_refill_ppn;
  logic [7:0]           dtlb_refill_flags;
  logic [3:0]           dtlb_refill_g_flags;
  logic [1:0]           dtlb_refill_pg_size;

  vela_tlb #(
    .ENTRIES (VELA_DTLB_ENTRIES),
    .IDX_W   ($clog2(VELA_DTLB_ENTRIES))
  ) u_dtlb (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .sfence_valid_i   (trap_flush_i.sfence_valid),
    .sfence_scope_i   (trap_flush_i.sfence_scope),
    .sfence_v_mode_i  (trap_flush_i.sfence_v_mode),
    .sfence_vmid_i    (trap_flush_i.sfence_vmid),
    .sfence_asid_i    (trap_flush_i.sfence_asid),
    .sfence_vpn_i     (trap_flush_i.sfence_vpn),
    .req_valid_i      ((vmem_active_c || (issue_i.valid && !issue_is_std_only_c)) && vm_en_c && addr_in_range_c && !misaligned_c),
    .req_v_mode_i     (eff_v_mode_c),
    .req_s1_bare_i    (s1_bare_c),
    .req_s2_bare_i    (s2_bare_c),
    .req_vmid_i       (cur_vmid_c),
    .req_vpn_i        (ea_gvpn_c),
    .req_asid_i       (cur_asid_c),
    .hit_o            (dtlb_hit),
    .hit_ppn_o        (dtlb_ppn),
    .hit_flags_o      (dtlb_flags),
    .hit_g_flags_o    (dtlb_g_flags),
    .hit_pg_size_o    (dtlb_pg_size),
    .req1_valid_i     (issue1_i.valid && vm1_en_c && addr1_in_range_c && !misaligned1_c),
    .req1_v_mode_i    (eff1_v_mode_c),
    .req1_s1_bare_i   (s1_bare1_c),
    .req1_s2_bare_i   (s2_bare1_c),
    .req1_vmid_i      (cur_vmid_c),
    .req1_vpn_i       (ea1_gvpn_c),
    .req1_asid_i      (cur1_asid_c),
    .hit1_o           (dtlb1_hit),
    .hit1_ppn_o       (dtlb1_ppn),
    .hit1_flags_o     (dtlb1_flags),
    .hit1_g_flags_o   (dtlb1_g_flags),
    .hit1_pg_size_o   (dtlb1_pg_size),
    .refill_valid_i   (dtlb_refill_v),
    .refill_v_mode_i  (dtlb_refill_v_mode),
    .refill_s1_bare_i (dtlb_refill_s1_bare),
    .refill_s2_bare_i (dtlb_refill_s2_bare),
    .refill_vmid_i    (dtlb_refill_vmid),
    .refill_vpn_i     (dtlb_refill_vpn),
    .refill_asid_i    (dtlb_refill_asid),
    .refill_ppn_i     (dtlb_refill_ppn),
    .refill_flags_i   (dtlb_refill_flags),
    .refill_g_flags_i (dtlb_refill_g_flags),
    .refill_pg_size_i (dtlb_refill_pg_size)
  );

  // Unified L2 STLB (128-entry 4W + 4-entry superpage cache)
  logic                 stlb_req_v;
  logic                 stlb_req_v_mode;
  logic                 stlb_req_s1_bare;
  logic                 stlb_req_s2_bare;
  logic [VELA_VMID_W-1:0] stlb_req_vmid;
  logic [VELA_GVPN_W-1:0] stlb_req_vpn;
  logic [VELA_ASID_W-1:0] stlb_req_asid;
  logic                 stlb_hit;
  logic [VELA_PPN_W-1:0]  stlb_ppn;
  logic [7:0]           stlb_flags;
  logic [3:0]           stlb_g_flags;
  logic [1:0]           stlb_pg_size;

  logic                 stlb_refill_v;
  logic                 stlb_refill_v_mode;
  logic                 stlb_refill_s1_bare;
  logic                 stlb_refill_s2_bare;
  logic [VELA_VMID_W-1:0] stlb_refill_vmid;
  logic [VELA_GVPN_W-1:0] stlb_refill_vpn;
  logic [VELA_ASID_W-1:0] stlb_refill_asid;
  logic [VELA_PPN_W-1:0]  stlb_refill_ppn;
  logic [7:0]           stlb_refill_flags;
  logic [3:0]           stlb_refill_g_flags;
  logic [1:0]           stlb_refill_pg_size;

  vela_stlb u_stlb (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .sfence_valid_i   (trap_flush_i.sfence_valid),
    .sfence_scope_i   (trap_flush_i.sfence_scope),
    .sfence_v_mode_i  (trap_flush_i.sfence_v_mode),
    .sfence_vmid_i    (trap_flush_i.sfence_vmid),
    .sfence_asid_i    (trap_flush_i.sfence_asid),
    .sfence_vpn_i     (trap_flush_i.sfence_vpn),
    .req_valid_i      (stlb_req_v),
    .req_v_mode_i     (stlb_req_v_mode),
    .req_s1_bare_i    (stlb_req_s1_bare),
    .req_s2_bare_i    (stlb_req_s2_bare),
    .req_vmid_i       (stlb_req_vmid),
    .req_vpn_i        (stlb_req_vpn),
    .req_asid_i       (stlb_req_asid),
    .hit_o            (stlb_hit),
    .hit_ppn_o        (stlb_ppn),
    .hit_flags_o      (stlb_flags),
    .hit_g_flags_o    (stlb_g_flags),
    .hit_pg_size_o    (stlb_pg_size),
    .refill_valid_i   (stlb_refill_v),
    .refill_v_mode_i  (stlb_refill_v_mode),
    .refill_s1_bare_i (stlb_refill_s1_bare),
    .refill_s2_bare_i (stlb_refill_s2_bare),
    .refill_vmid_i    (stlb_refill_vmid),
    .refill_vpn_i     (stlb_refill_vpn),
    .refill_asid_i    (stlb_refill_asid),
    .refill_ppn_i     (stlb_refill_ppn),
    .refill_flags_i   (stlb_refill_flags),
    .refill_g_flags_i (stlb_refill_g_flags),
    .refill_pg_size_i (stlb_refill_pg_size)
  );

  // Sv39 & Sv39x4 2D Hardware PTW
  ptw_req_t ptw_req_c;
  logic     ptw_req_ready;
  ptw_rsp_t ptw_rsp;
  logic     dc_flushing;
  assign dc_flushing_o = dc_flushing;

  vela_ptw_sv39 #(
    .CFG_PTW_PWC (CFG_PTW_PWC)
  ) u_ptw (
    .clk_i           (clk_i),
    .rst_ni          (rst_ni),
    .flush_i         (flush_i),
    .sfence_valid_i  (trap_flush_i.sfence_valid),
    .sfence_scope_i  (trap_flush_i.sfence_scope),
    .sfence_v_mode_i (trap_flush_i.sfence_v_mode),
    .req_i           (ptw_req_c),
    .req_ready_o     (ptw_req_ready),
    .rsp_o           (ptw_rsp),
    .mem_req_valid_o (ptw_mem_req_valid_o),
    .mem_req_paddr_o (ptw_mem_req_paddr_o),
    .mem_req_ready_i (ptw_mem_req_ready_i),
    .mem_rsp_valid_i (ptw_mem_rsp_valid_i),
    .mem_rsp_rdata_i (ptw_mem_rsp_rdata_i),
    .mem_rsp_err_i   (ptw_mem_rsp_err_i)
  );

  // Track latched D-PTW fault for the stalled issue op
  logic                 ptw_dfault_valid_q;
  logic                 ptw_dfault_guest_q;
  logic                 ptw_dfault_access_q;
  logic [VELA_GPA_W-1:0]  ptw_dfault_gpa_q;
  logic [VELA_ROB_W-1:0]  ptw_dfault_rob_q;
  logic [VELA_XLEN-1:0]   ptw_dfault_va_q;

  // Track which requester owns active PTW walk
  logic                 ptw_busy_q;
  logic                 ptw_is_itlb_q;
  logic                 ptw_v_mode_q;
  logic                 ptw_s1_bare_q;
  logic                 ptw_s2_bare_q;
  logic [VELA_VMID_W-1:0] ptw_vmid_q;
  logic [VELA_GVPN_W-1:0] ptw_vpn_q;
  logic [VELA_ASID_W-1:0] ptw_asid_q;
  logic [VELA_ROB_W-1:0]  ptw_rob_q;
  logic [VELA_XLEN-1:0]   ptw_va_q;

  logic issue_killed_now;
  logic issue1_killed_now;
  assign issue_killed_now  = br_redir_i.valid && br_redir_i.mispred &&
                             ((issue_i.br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});
  assign issue1_killed_now = br_redir_i.valid && br_redir_i.mispred &&
                             ((issue1_i.br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});

  // Port 0 & Port 1 Stage-1 / Stage-2 TLB hit permission checks
  // If Stage-1 passes but Stage-2 fails on a cached entry, force direct PTW re-walk to recover exact fault_gpa!
  logic dtlb_s1_ok_c, dtlb_s2_ok_c, dtlb_s2_rewalk_c;
  always_comb begin
    dtlb_s1_ok_c = 1'b1;
    dtlb_s2_ok_c = 1'b1;
    if (!s1_bare_c) begin
      logic fl_r, fl_w, fl_x, fl_u, fl_a, fl_d;
      fl_r = dtlb_flags[1];
      fl_w = dtlb_flags[2];
      fl_x = dtlb_flags[3];
      fl_u = dtlb_flags[4];
      fl_a = dtlb_flags[6];
      fl_d = dtlb_flags[7];
      dtlb_s1_ok_c = fl_a;
      if (issue_is_hlvx) begin
        if (!fl_x) dtlb_s1_ok_c = 1'b0;
      end else if (issue_is_write_perm) begin
        if (!fl_w || !fl_d) dtlb_s1_ok_c = 1'b0;
      end else begin
        if (!(fl_r || (eff_s1_mxr_c && fl_x))) dtlb_s1_ok_c = 1'b0;
      end
      if ((eff_priv_c == PRIV_U) && !fl_u)                dtlb_s1_ok_c = 1'b0;
      if ((eff_priv_c == PRIV_S) &&  fl_u && !eff_sum_c)  dtlb_s1_ok_c = 1'b0;
    end
    if (eff_v_mode_c && !s2_bare_c) begin
      if (issue_is_hlvx) begin
        dtlb_s2_ok_c = dtlb_g_flags[2];
      end else if (issue_is_write_perm) begin
        dtlb_s2_ok_c = dtlb_g_flags[1] && dtlb_g_flags[3];
      end else begin
        dtlb_s2_ok_c = dtlb_g_flags[0] || (csr_live_i.m_mxr && dtlb_g_flags[2]);
      end
    end
    dtlb_s2_rewalk_c = dtlb_hit && eff_v_mode_c && !s2_bare_c && dtlb_s1_ok_c && !dtlb_s2_ok_c;
  end

  logic dtlb1_s1_ok_c, dtlb1_s2_ok_c, dtlb1_s2_rewalk_c;
  always_comb begin
    dtlb1_s1_ok_c = 1'b1;
    dtlb1_s2_ok_c = 1'b1;
    if (!s1_bare1_c) begin
      logic fl1_r, fl1_x, fl1_u, fl1_a;
      fl1_r = dtlb1_flags[1];
      fl1_x = dtlb1_flags[3];
      fl1_u = dtlb1_flags[4];
      fl1_a = dtlb1_flags[6];
      dtlb1_s1_ok_c = fl1_a && (fl1_r || (eff1_s1_mxr_c && fl1_x));
      if ((eff1_priv_c == PRIV_U) && !fl1_u)                dtlb1_s1_ok_c = 1'b0;
      if ((eff1_priv_c == PRIV_S) &&  fl1_u && !eff1_sum_c) dtlb1_s1_ok_c = 1'b0;
    end
    if (eff1_v_mode_c && !s2_bare1_c) begin
      dtlb1_s2_ok_c = dtlb1_g_flags[0] || (csr_live_i.m_mxr && dtlb1_g_flags[2]);
    end
    dtlb1_s2_rewalk_c = dtlb1_hit && eff1_v_mode_c && !s2_bare1_c && dtlb1_s1_ok_c && !dtlb1_s2_ok_c;
  end

  logic dtlb_need_walk_c;
  logic dtlb_has_latched_fault_c;
  assign dtlb_has_latched_fault_c = ptw_dfault_valid_q &&
                                    (ptw_dfault_rob_q == (vmem_active_c ? rob_head_i : issue_i.rob_idx)) &&
                                    (ptw_dfault_va_q == ea_c);
  assign dtlb_need_walk_c = (vmem_active_c || (issue_i.valid && !issue_is_std_only_c && !issue_killed_now)) &&
                            !flush_i && !misaligned_c &&
                            vm_en_c && addr_in_range_c && (!dtlb_hit || dtlb_s2_rewalk_c) && !dtlb_has_latched_fault_c;

  logic dtlb1_need_walk_c;
  logic dtlb1_has_latched_fault_c;
  assign dtlb1_has_latched_fault_c = ptw_dfault_valid_q && (ptw_dfault_rob_q == issue1_i.rob_idx) &&
                                     (ptw_dfault_va_q == ea1_c);
  assign dtlb1_need_walk_c = issue1_i.valid && !flush_i && !issue1_killed_now && !misaligned1_c &&
                             vm1_en_c && addr1_in_range_c && (!dtlb1_hit || dtlb1_s2_rewalk_c) && !dtlb1_has_latched_fault_c;

  // STLB + PTW Arbiter (D-TLB0 > D-TLB1 > I-TLB; blocked while D$ flushes dirty PTEs)
  logic arb_sel_dtlb_c;
  logic arb_sel_dtlb1_c;
  logic arb_sel_itlb_c;
  logic stlb_bypass_c;
  logic [VELA_GVPN_W-1:0] itlb_miss_gvpn_c;
  assign arb_sel_dtlb_c   = dtlb_need_walk_c && !ptw_busy_q;
  assign arb_sel_dtlb1_c  = !arb_sel_dtlb_c && dtlb1_need_walk_c && !ptw_busy_q;
  assign arb_sel_itlb_c   = !arb_sel_dtlb_c && !arb_sel_dtlb1_c && itlb_miss_valid_i && !ptw_busy_q && !flush_i;
  assign stlb_bypass_c    = (arb_sel_dtlb_c  && dtlb_s2_rewalk_c) ||
                            (arb_sel_dtlb1_c && dtlb1_s2_rewalk_c) ||
                            (arb_sel_itlb_c  && itlb_miss_bypass_stlb_i);
  assign itlb_miss_gvpn_c = itlb_miss_s1_bare_i ? itlb_miss_vaddr_i[VELA_GPA_W-1:12]
                                                : {2'b00, itlb_miss_vaddr_i[38:12]};

  always_comb begin
    stlb_req_v       = 1'b0;
    stlb_req_v_mode  = 1'b0;
    stlb_req_s1_bare = 1'b0;
    stlb_req_s2_bare = 1'b1;
    stlb_req_vmid    = {VELA_VMID_W{1'b0}};
    stlb_req_vpn     = {VELA_GVPN_W{1'b0}};
    stlb_req_asid    = {VELA_ASID_W{1'b0}};
    if (!stlb_bypass_c) begin
      if (arb_sel_dtlb_c) begin
        stlb_req_v       = 1'b1;
        stlb_req_v_mode  = eff_v_mode_c;
        stlb_req_s1_bare = s1_bare_c;
        stlb_req_s2_bare = s2_bare_c;
        stlb_req_vmid    = cur_vmid_c;
        stlb_req_vpn     = ea_gvpn_c;
        stlb_req_asid    = cur_asid_c;
      end else if (arb_sel_dtlb1_c) begin
        stlb_req_v       = 1'b1;
        stlb_req_v_mode  = eff1_v_mode_c;
        stlb_req_s1_bare = s1_bare1_c;
        stlb_req_s2_bare = s2_bare1_c;
        stlb_req_vmid    = cur_vmid_c;
        stlb_req_vpn     = ea1_gvpn_c;
        stlb_req_asid    = cur1_asid_c;
      end else if (arb_sel_itlb_c) begin
        stlb_req_v       = 1'b1;
        stlb_req_v_mode  = itlb_miss_v_mode_i;
        stlb_req_s1_bare = itlb_miss_s1_bare_i;
        stlb_req_s2_bare = itlb_miss_s2_bare_i;
        stlb_req_vmid    = itlb_miss_vmid_i;
        stlb_req_vpn     = itlb_miss_gvpn_c;
        stlb_req_asid    = itlb_miss_asid_i;
      end
    end
  end

  always_comb begin
    // Launch PTW if STLB missed (or bypassed for S2 fault re-walk) and D$ dirty flush is complete
    ptw_req_c = '0;
    if (!dc_flushing && ptw_req_ready && !ptw_busy_q && !flush_i) begin
      if (arb_sel_dtlb_c && !stlb_hit) begin
        ptw_req_c.valid        = 1'b1;
        ptw_req_c.is_data      = 1'b1;
        ptw_req_c.is_store     = issue_is_write_perm;
        ptw_req_c.is_exec_hlvx = issue_is_hlvx;
        ptw_req_c.v_mode       = eff_v_mode_c;
        ptw_req_c.eff_priv     = eff_priv_c;
        ptw_req_c.s1_sum       = eff_sum_c;
        ptw_req_c.s1_mxr       = eff_s1_mxr_c;
        ptw_req_c.m_mxr        = csr_live_i.m_mxr;
        ptw_req_c.vaddr        = {ea_gvpn_c, ea_c[11:0]};
        ptw_req_c.root_ppn     = eff_satp_c[43:0];
        ptw_req_c.hgatp_ppn    = csr_live_i.hgatp[43:0];
        ptw_req_c.s1_bare      = s1_bare_c;
        ptw_req_c.s2_bare      = s2_bare_c;
      end else if (arb_sel_dtlb1_c && !stlb_hit) begin
        ptw_req_c.valid        = 1'b1;
        ptw_req_c.is_data      = 1'b1;
        ptw_req_c.is_store     = 1'b0;
        ptw_req_c.is_exec_hlvx = 1'b0;
        ptw_req_c.v_mode       = eff1_v_mode_c;
        ptw_req_c.eff_priv     = eff1_priv_c;
        ptw_req_c.s1_sum       = eff1_sum_c;
        ptw_req_c.s1_mxr       = eff1_s1_mxr_c;
        ptw_req_c.m_mxr        = csr_live_i.m_mxr;
        ptw_req_c.vaddr        = {ea1_gvpn_c, ea1_c[11:0]};
        ptw_req_c.root_ppn     = eff1_satp_c[43:0];
        ptw_req_c.hgatp_ppn    = csr_live_i.hgatp[43:0];
        ptw_req_c.s1_bare      = s1_bare1_c;
        ptw_req_c.s2_bare      = s2_bare1_c;
      end else if (arb_sel_itlb_c && !stlb_hit) begin
        ptw_req_c.valid        = 1'b1;
        ptw_req_c.is_data      = 1'b0;
        ptw_req_c.is_store     = 1'b0;
        ptw_req_c.is_exec_hlvx = 1'b0;
        ptw_req_c.v_mode       = itlb_miss_v_mode_i;
        ptw_req_c.eff_priv     = csr_live_i.priv;
        ptw_req_c.s1_sum       = 1'b0;
        ptw_req_c.s1_mxr       = 1'b0;
        ptw_req_c.m_mxr        = csr_live_i.m_mxr;
        ptw_req_c.vaddr        = {itlb_miss_gvpn_c, itlb_miss_vaddr_i[11:0]};
        ptw_req_c.root_ppn     = csr_live_i.satp[43:0];
        ptw_req_c.hgatp_ppn    = csr_live_i.hgatp[43:0];
        ptw_req_c.s1_bare      = itlb_miss_s1_bare_i;
        ptw_req_c.s2_bare      = itlb_miss_s2_bare_i;
      end
    end

    // Refill D-TLB / I-TLB / STLB from STLB hit or PTW completion
    dtlb_refill_v       = 1'b0;
    dtlb_refill_v_mode  = 1'b0;
    dtlb_refill_s1_bare = 1'b0;
    dtlb_refill_s2_bare = 1'b1;
    dtlb_refill_vmid    = {VELA_VMID_W{1'b0}};
    dtlb_refill_vpn     = {VELA_GVPN_W{1'b0}};
    dtlb_refill_asid    = {VELA_ASID_W{1'b0}};
    dtlb_refill_ppn     = {VELA_PPN_W{1'b0}};
    dtlb_refill_flags   = 8'd0;
    dtlb_refill_g_flags = 4'b1111;
    dtlb_refill_pg_size = PG_4K;

    stlb_refill_v       = 1'b0;
    stlb_refill_v_mode  = 1'b0;
    stlb_refill_s1_bare = 1'b0;
    stlb_refill_s2_bare = 1'b1;
    stlb_refill_vmid    = {VELA_VMID_W{1'b0}};
    stlb_refill_vpn     = {VELA_GVPN_W{1'b0}};
    stlb_refill_asid    = {VELA_ASID_W{1'b0}};
    stlb_refill_ppn     = {VELA_PPN_W{1'b0}};
    stlb_refill_flags   = 8'd0;
    stlb_refill_g_flags = 4'b1111;
    stlb_refill_pg_size = PG_4K;

    itlb_refill_valid_o        = 1'b0;
    itlb_refill_fault_o        = 1'b0;
    itlb_refill_guest_fault_o  = 1'b0;
    itlb_refill_access_fault_o = 1'b0;
    itlb_refill_gpa_o          = {VELA_GPA_W{1'b0}};
    itlb_refill_v_mode_o       = 1'b0;
    itlb_refill_s1_bare_o      = 1'b0;
    itlb_refill_s2_bare_o      = 1'b1;
    itlb_refill_vmid_o         = {VELA_VMID_W{1'b0}};
    itlb_refill_vpn_o          = {VELA_GVPN_W{1'b0}};
    itlb_refill_asid_o         = {VELA_ASID_W{1'b0}};
    itlb_refill_ppn_o          = {VELA_PPN_W{1'b0}};
    itlb_refill_flags_o        = 8'd0;
    itlb_refill_g_flags_o      = 4'b1111;
    itlb_refill_pg_size_o      = PG_4K;

    if (ptw_rsp.valid && !flush_i) begin
      logic ptw_any_fault;
      ptw_any_fault = ptw_rsp.fault || ptw_rsp.guest_fault || ptw_rsp.access_fault;
      if (!ptw_any_fault) begin
        stlb_refill_v       = 1'b1;
        stlb_refill_v_mode  = ptw_v_mode_q;
        stlb_refill_s1_bare = ptw_s1_bare_q;
        stlb_refill_s2_bare = ptw_s2_bare_q;
        stlb_refill_vmid    = ptw_vmid_q;
        stlb_refill_vpn     = ptw_vpn_q;
        stlb_refill_asid    = ptw_asid_q;
        stlb_refill_ppn     = ptw_rsp.ppn;
        stlb_refill_flags   = ptw_rsp.pte_flags;
        stlb_refill_g_flags = ptw_rsp.g_flags;
        stlb_refill_pg_size = ptw_rsp.pg_size;
      end
      if (ptw_is_itlb_q) begin
        itlb_refill_valid_o        = 1'b1;
        itlb_refill_fault_o        = ptw_any_fault;
        itlb_refill_guest_fault_o  = ptw_rsp.guest_fault;
        itlb_refill_access_fault_o = ptw_rsp.access_fault;
        itlb_refill_gpa_o          = ptw_rsp.fault_gpa;
        itlb_refill_v_mode_o       = ptw_v_mode_q;
        itlb_refill_s1_bare_o      = ptw_s1_bare_q;
        itlb_refill_s2_bare_o      = ptw_s2_bare_q;
        itlb_refill_vmid_o         = ptw_vmid_q;
        itlb_refill_vpn_o          = ptw_vpn_q;
        itlb_refill_asid_o         = ptw_asid_q;
        itlb_refill_ppn_o          = ptw_rsp.ppn;
        itlb_refill_flags_o        = ptw_rsp.pte_flags;
        itlb_refill_g_flags_o      = ptw_rsp.g_flags;
        itlb_refill_pg_size_o      = ptw_rsp.pg_size;
      end else if (!ptw_any_fault) begin
        dtlb_refill_v       = 1'b1;
        dtlb_refill_v_mode  = ptw_v_mode_q;
        dtlb_refill_s1_bare = ptw_s1_bare_q;
        dtlb_refill_s2_bare = ptw_s2_bare_q;
        dtlb_refill_vmid    = ptw_vmid_q;
        dtlb_refill_vpn     = ptw_vpn_q;
        dtlb_refill_asid    = ptw_asid_q;
        dtlb_refill_ppn     = ptw_rsp.ppn;
        dtlb_refill_flags   = ptw_rsp.pte_flags;
        dtlb_refill_g_flags = ptw_rsp.g_flags;
        dtlb_refill_pg_size = ptw_rsp.pg_size;
      end
    end else if (arb_sel_dtlb_c && stlb_hit) begin
      dtlb_refill_v       = 1'b1;
      dtlb_refill_v_mode  = eff_v_mode_c;
      dtlb_refill_s1_bare = s1_bare_c;
      dtlb_refill_s2_bare = s2_bare_c;
      dtlb_refill_vmid    = cur_vmid_c;
      dtlb_refill_vpn     = ea_gvpn_c;
      dtlb_refill_asid    = cur_asid_c;
      dtlb_refill_ppn     = stlb_ppn;
      dtlb_refill_flags   = stlb_flags;
      dtlb_refill_g_flags = stlb_g_flags;
      dtlb_refill_pg_size = stlb_pg_size;
    end else if (arb_sel_dtlb1_c && stlb_hit) begin
      dtlb_refill_v       = 1'b1;
      dtlb_refill_v_mode  = eff1_v_mode_c;
      dtlb_refill_s1_bare = s1_bare1_c;
      dtlb_refill_s2_bare = s2_bare1_c;
      dtlb_refill_vmid    = cur_vmid_c;
      dtlb_refill_vpn     = ea1_gvpn_c;
      dtlb_refill_asid    = cur1_asid_c;
      dtlb_refill_ppn     = stlb_ppn;
      dtlb_refill_flags   = stlb_flags;
      dtlb_refill_g_flags = stlb_g_flags;
      dtlb_refill_pg_size = stlb_pg_size;
    end else if (arb_sel_itlb_c && stlb_hit) begin
      itlb_refill_valid_o        = 1'b1;
      itlb_refill_fault_o        = 1'b0;
      itlb_refill_guest_fault_o  = 1'b0;
      itlb_refill_access_fault_o = 1'b0;
      itlb_refill_v_mode_o       = itlb_miss_v_mode_i;
      itlb_refill_s1_bare_o      = itlb_miss_s1_bare_i;
      itlb_refill_s2_bare_o      = itlb_miss_s2_bare_i;
      itlb_refill_vmid_o         = itlb_miss_vmid_i;
      itlb_refill_vpn_o          = itlb_miss_gvpn_c;
      itlb_refill_asid_o         = itlb_miss_asid_i;
      itlb_refill_ppn_o          = stlb_ppn;
      itlb_refill_flags_o        = stlb_flags;
      itlb_refill_g_flags_o      = stlb_g_flags;
      itlb_refill_pg_size_o      = stlb_pg_size;
    end
  end

  // Assemble translated physical address & check Sv39 / Sv39x4 permissions (Port 0)
  logic                  trans_ready_c;
  logic                  trans_fault_c;
  logic [4:0]            trans_exc_code_c;
  logic [VELA_GPA_W-3:0]   trans_exc_tval2_c;
  logic [VELA_PADDR_W-1:0] trans_paddr_c;

  always_comb begin
    trans_ready_c     = 1'b0;
    trans_fault_c     = 1'b0;
    trans_exc_code_c  = issue_is_write_perm ? EXC_STORE_PAGE_FAULT : EXC_LOAD_PAGE_FAULT;
    trans_exc_tval2_c = {(VELA_GPA_W-2){1'b0}};
    trans_paddr_c     = ea_c[VELA_PADDR_W-1:0];

    if (issue_is_std_only_c) begin
      // STD-only phase: address & fault already resolved during STA phase (no D-TLB needed!)
      trans_ready_c = 1'b1;
      trans_fault_c = 1'b0;
    end else if (misaligned_c) begin
      trans_ready_c    = 1'b1;
      trans_fault_c    = 1'b1;
      trans_exc_code_c = issue_is_write_perm ? EXC_STORE_MISALIGNED : EXC_LOAD_MISALIGNED;
    end else if (!vm_en_c) begin
      // Bare mode: verify PA fits in 40-bit physical address space
      trans_ready_c = 1'b1;
      if (|ea_c[63:VELA_PADDR_W]) begin
        trans_fault_c    = 1'b1;
        trans_exc_code_c = issue_is_write_perm ? EXC_STORE_ACCESS_FAULT : EXC_LOAD_ACCESS_FAULT;
      end else begin
        trans_paddr_c = ea_c[VELA_PADDR_W-1:0];
      end
    end else if (!addr_in_range_c) begin
      trans_ready_c = 1'b1;
      trans_fault_c = 1'b1;
      if (s1_bare_c) begin
        // Stage-1 Bare + Stage-2 Sv39x4: GPA[63:41] != 0 -> Guest-Page Fault
        trans_exc_code_c  = issue_is_write_perm ? EXC_STORE_GUEST_PF : EXC_LOAD_GUEST_PF;
        trans_exc_tval2_c = {(VELA_GPA_W-2){1'b0}};
      end else begin
        trans_exc_code_c  = issue_is_write_perm ? EXC_STORE_PAGE_FAULT : EXC_LOAD_PAGE_FAULT;
      end
    end else if (dtlb_has_latched_fault_c) begin
      trans_ready_c = 1'b1;
      trans_fault_c = 1'b1;
      if (ptw_dfault_access_q) begin
        trans_exc_code_c = issue_is_write_perm ? EXC_STORE_ACCESS_FAULT : EXC_LOAD_ACCESS_FAULT;
      end else if (ptw_dfault_guest_q) begin
        trans_exc_code_c  = issue_is_write_perm ? EXC_STORE_GUEST_PF : EXC_LOAD_GUEST_PF;
        trans_exc_tval2_c = ptw_dfault_gpa_q[VELA_GPA_W-1:2];
      end else begin
        trans_exc_code_c = issue_is_write_perm ? EXC_STORE_PAGE_FAULT : EXC_LOAD_PAGE_FAULT;
      end
    end else if (dtlb_hit && !dtlb_s2_rewalk_c) begin
      trans_ready_c = 1'b1;
      if (!dtlb_s1_ok_c) begin
        trans_fault_c    = 1'b1;
        trans_exc_code_c = issue_is_write_perm ? EXC_STORE_PAGE_FAULT : EXC_LOAD_PAGE_FAULT;
      end else begin
        case (dtlb_pg_size)
          PG_1G:   trans_paddr_c = {dtlb_ppn[27:18], ea_c[29:0]};
          PG_2M:   trans_paddr_c = {dtlb_ppn[27:9],  ea_c[20:0]};
          default: trans_paddr_c = {dtlb_ppn[27:0],  ea_c[11:0]};
        endcase
      end
    end
  end

  logic trans_is_mmio_c;
  assign trans_is_mmio_c = is_addr_mmio(trans_paddr_c);

  // Port 1 (AGU1 Load-Only) Sv39 / Sv39x4 Translation & Permission Check
  logic                  trans1_ready_c;
  logic                  trans1_fault_c;
  logic [4:0]            trans1_exc_code_c;
  logic [VELA_GPA_W-3:0]   trans1_exc_tval2_c;
  logic [VELA_PADDR_W-1:0] trans1_paddr_c;
  logic                  trans1_is_mmio_c;

  always_comb begin
    trans1_ready_c     = 1'b0;
    trans1_fault_c     = 1'b0;
    trans1_exc_code_c  = EXC_LOAD_PAGE_FAULT;
    trans1_exc_tval2_c = {(VELA_GPA_W-2){1'b0}};
    trans1_paddr_c     = ea1_c[VELA_PADDR_W-1:0];

    if (misaligned1_c) begin
      trans1_ready_c    = 1'b1;
      trans1_fault_c    = 1'b1;
      trans1_exc_code_c = EXC_LOAD_MISALIGNED;
    end else if (!vm1_en_c) begin
      trans1_ready_c = 1'b1;
      if (|ea1_c[63:VELA_PADDR_W]) begin
        trans1_fault_c    = 1'b1;
        trans1_exc_code_c = EXC_LOAD_ACCESS_FAULT;
      end else begin
        trans1_paddr_c = ea1_c[VELA_PADDR_W-1:0];
      end
    end else if (!addr1_in_range_c) begin
      trans1_ready_c = 1'b1;
      trans1_fault_c = 1'b1;
      if (s1_bare1_c) begin
        trans1_exc_code_c  = EXC_LOAD_GUEST_PF;
        trans1_exc_tval2_c = {(VELA_GPA_W-2){1'b0}};
      end else begin
        trans1_exc_code_c  = EXC_LOAD_PAGE_FAULT;
      end
    end else if (dtlb1_has_latched_fault_c) begin
      trans1_ready_c = 1'b1;
      trans1_fault_c = 1'b1;
      if (ptw_dfault_access_q) begin
        trans1_exc_code_c = EXC_LOAD_ACCESS_FAULT;
      end else if (ptw_dfault_guest_q) begin
        trans1_exc_code_c  = EXC_LOAD_GUEST_PF;
        trans1_exc_tval2_c = ptw_dfault_gpa_q[VELA_GPA_W-1:2];
      end else begin
        trans1_exc_code_c = EXC_LOAD_PAGE_FAULT;
      end
    end else if (dtlb1_hit && !dtlb1_s2_rewalk_c) begin
      trans1_ready_c = 1'b1;
      if (!dtlb1_s1_ok_c) begin
        trans1_fault_c    = 1'b1;
        trans1_exc_code_c = EXC_LOAD_PAGE_FAULT;
      end else begin
        case (dtlb1_pg_size)
          PG_1G:   trans1_paddr_c = {dtlb1_ppn[27:18], ea1_c[29:0]};
          PG_2M:   trans1_paddr_c = {dtlb1_ppn[27:9],  ea1_c[20:0]};
          default: trans1_paddr_c = {dtlb1_ppn[27:0],  ea1_c[11:0]};
        endcase
      end
    end
  end
  assign trans1_is_mmio_c = is_addr_mmio(trans1_paddr_c);

  // --------------------------------------------------------------------------
  // 4. Physical-Address STLF, MDP Speculative Load Check & Violation Detector
  // --------------------------------------------------------------------------
  logic        older_st_unresolved_c;
  logic        older_st_addr_hit_nodata_c;
  logic [7:0]  stlf_mask_c;
  logic [7:0]  stlf_nodata_mask_c;
  logic [63:0] stlf_data_c;
  logic        stlf_full_hit_c;
  logic        mdp_predict_wait_c;
  logic        ld_must_wait_st_c;

  assign mdp_predict_wait_c = CFG_MEM_SPEC_LD ? mdp_cnt_q[issue_pc_i[9:2]][1] : 1'b1;

  always_comb begin
    logic [VELA_SQ_W:0]      ld_sq_limit;
    logic [VELA_SQ_W:0]      older_dist;
    logic [VELA_PADDR_W-1:0] dw_paddr;

    older_st_unresolved_c      = 1'b0;
    older_st_addr_hit_nodata_c = 1'b0;
    stlf_mask_c                = 8'h00;
    stlf_nodata_mask_c         = 8'h00;
    stlf_data_c                = 64'd0;
    dw_paddr                   = {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};

    if (issue_i.sq_idx >= sq_head_q[VELA_SQ_W-1:0]) begin
      ld_sq_limit = {sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end else begin
      ld_sq_limit = {~sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end
    older_dist = ld_sq_limit - sq_head_q;

    for (int off = 0; off < VELA_SQ_ENTRIES; off++) begin
      if (off[VELA_SQ_W:0] < older_dist) begin
        logic [VELA_SQ_W-1:0] ptr;
        ptr = sq_head_q[VELA_SQ_W-1:0] + off[VELA_SQ_W-1:0];
        if (sq_valid_q[ptr]) begin
          if (!sq_addr_v_q[ptr]) begin
            older_st_unresolved_c = 1'b1;
          end else if (!sq_pay_q[ptr].fault && (sq_pay_q[ptr].paddr == dw_paddr)) begin
            if (!sq_data_v_q[ptr]) begin
              for (int b = 0; b < 8; b++) begin
                if (sq_pay_q[ptr].wstrb[b]) begin
                  stlf_nodata_mask_c[b] = 1'b1;
                  stlf_mask_c[b]        = 1'b0;
                end
              end
            end else begin
              for (int b = 0; b < 8; b++) begin
                if (sq_pay_q[ptr].wstrb[b]) begin
                  stlf_nodata_mask_c[b] = 1'b0;
                  stlf_mask_c[b]        = 1'b1;
                  stlf_data_c[8*b +: 8] = sq_pay_q[ptr].wdata[8*b +: 8];
                end
              end
            end
          end
        end
      end
    end

    older_st_addr_hit_nodata_c = ((stlf_nodata_mask_c & ld_bmask_c) != 8'h00);

    // Classic Store Sets (SSIT+LFST): wait ONLY for our specific predicted producer SQ entry
    begin
      logic                 ss_wait0;
      logic [VELA_SQ_W-1:0]   dep0_sq;
      logic [VELA_SQ_W:0]     dep0_pos;
      dep0_sq = lq_dep_sq_q[issue_i.lq_idx];
      if (dep0_sq >= sq_head_q[VELA_SQ_W-1:0]) dep0_pos = {sq_head_q[VELA_SQ_W], dep0_sq};
      else                                   dep0_pos = {~sq_head_q[VELA_SQ_W], dep0_sq};
      ss_wait0 = CFG_STORE_SETS && lq_dep_v_q[issue_i.lq_idx] &&
                 sq_valid_q[dep0_sq] && !sq_addr_v_q[dep0_sq] &&
                 ((dep0_pos - sq_head_q) < older_dist);

      // Pure-STLF fast bypass when all requested bytes are covered & no blocking unresolved older store!
      stlf_full_hit_c = CFG_STLF_FAST && !older_st_addr_hit_nodata_c && !trans_is_mmio_c &&
                        ((CFG_MEM_SPEC_LD && CFG_STORE_SETS) ? !ss_wait0 : !older_st_unresolved_c) &&
                        ((stlf_mask_c & ld_bmask_c) == ld_bmask_c) && (ld_bmask_c != 8'h00);

      // Wait for older stores if:
      //  - An older STA-resolved store overlaps our bytes and its STD data is not ready yet, OR
      //  - Store Sets predicts an exact unresolved producer store (or MMIO sees any unresolved older store), OR
      //  - Legacy mode: any unresolved older store AND (conservative mode, MDP predicts wait, or MMIO)
      ld_must_wait_st_c = older_st_addr_hit_nodata_c ||
                          ((CFG_MEM_SPEC_LD && CFG_STORE_SETS)
                           ? (ss_wait0 || (older_st_unresolved_c && trans_is_mmio_c))
                           : (older_st_unresolved_c && (!CFG_MEM_SPEC_LD || mdp_predict_wait_c || trans_is_mmio_c)));
    end
  end

  // Parallel SQ STLF + MDP Check for AGU1 (Port 1 Load-Only) + Same-Cycle AGU0 Older-Store Hazard Guard
  logic        older_st1_unresolved_c;
  logic        older_st1_addr_hit_nodata_c;
  logic [7:0]  stlf1_mask_c;
  logic [7:0]  stlf1_nodata_mask_c;
  logic [63:0] stlf1_data_c;
  logic        stlf1_full_hit_c;
  logic        mdp1_predict_wait_c;
  logic        ld1_must_wait_st_c;
  logic        agu1_blocked_by_st0_c;

  assign mdp1_predict_wait_c = CFG_MEM_SPEC_LD ? mdp_cnt_q[issue1_pc_i[9:2]][1] : 1'b1;

  always_comb begin
    logic [VELA_SQ_W:0]      ld1_sq_limit;
    logic [VELA_SQ_W:0]      older1_dist;
    logic [VELA_SQ_W:0]      st0_pos_chk;
    logic [VELA_PADDR_W-1:0] dw1_paddr;

    older_st1_unresolved_c      = 1'b0;
    older_st1_addr_hit_nodata_c = 1'b0;
    stlf1_mask_c                = 8'h00;
    stlf1_nodata_mask_c         = 8'h00;
    stlf1_data_c                = 64'd0;
    dw1_paddr                   = {trans1_paddr_c[VELA_PADDR_W-1:3], 3'b000};

    if (issue1_i.sq_idx >= sq_head_q[VELA_SQ_W-1:0]) begin
      ld1_sq_limit = {sq_head_q[VELA_SQ_W], issue1_i.sq_idx};
    end else begin
      ld1_sq_limit = {~sq_head_q[VELA_SQ_W], issue1_i.sq_idx};
    end
    older1_dist = ld1_sq_limit - sq_head_q;

    if (issue_i.sq_idx >= sq_head_q[VELA_SQ_W-1:0]) begin
      st0_pos_chk = {sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end else begin
      st0_pos_chk = {~sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end

    // Exact PA-matched 1-cycle ordering guard (M17D1 v2): if AGU0 fires an older Store on
    // this exact cycle, ONLY replay AGU1 when AGU0's PA is unresolved (!trans_ready_c) or
    // overlaps the exact same 8B dword! Non-aliasing Store(AGU0) + Load(AGU1) fire together!
    agu1_blocked_by_st0_c = issue_i.valid && !flush_i && !issue_killed_now &&
                            issue_is_normal_st && !issue_is_std_only_c &&
                            (older1_dist > (st0_pos_chk - sq_head_q)) &&
                            (!trans_ready_c ||
                             (trans_paddr_c[VELA_PADDR_W-1:3] == trans1_paddr_c[VELA_PADDR_W-1:3]));

    for (int off = 0; off < VELA_SQ_ENTRIES; off++) begin
      if (off[VELA_SQ_W:0] < older1_dist) begin
        logic [VELA_SQ_W-1:0] ptr;
        ptr = sq_head_q[VELA_SQ_W-1:0] + off[VELA_SQ_W-1:0];
        if (sq_valid_q[ptr]) begin
          if (!sq_addr_v_q[ptr]) begin
            older_st1_unresolved_c = 1'b1;
          end else if (!sq_pay_q[ptr].fault && (sq_pay_q[ptr].paddr == dw1_paddr)) begin
            if (!sq_data_v_q[ptr]) begin
              for (int b = 0; b < 8; b++) begin
                if (sq_pay_q[ptr].wstrb[b]) begin
                  stlf1_nodata_mask_c[b] = 1'b1;
                  stlf1_mask_c[b]        = 1'b0;
                end
              end
            end else begin
              for (int b = 0; b < 8; b++) begin
                if (sq_pay_q[ptr].wstrb[b]) begin
                  stlf1_nodata_mask_c[b] = 1'b0;
                  stlf1_mask_c[b]        = 1'b1;
                  stlf1_data_c[8*b +: 8] = sq_pay_q[ptr].wdata[8*b +: 8];
                end
              end
            end
          end
        end
      end
    end

    older_st1_addr_hit_nodata_c = ((stlf1_nodata_mask_c & ld1_bmask_c) != 8'h00);
    begin
      logic                 ss_wait1;
      logic [VELA_SQ_W-1:0]   dep1_sq;
      logic [VELA_SQ_W:0]     dep1_pos;
      dep1_sq = lq_dep_sq_q[issue1_i.lq_idx];
      if (dep1_sq >= sq_head_q[VELA_SQ_W-1:0]) dep1_pos = {sq_head_q[VELA_SQ_W], dep1_sq};
      else                                   dep1_pos = {~sq_head_q[VELA_SQ_W], dep1_sq};
      ss_wait1 = CFG_STORE_SETS && lq_dep_v_q[issue1_i.lq_idx] &&
                 sq_valid_q[dep1_sq] && !sq_addr_v_q[dep1_sq] &&
                 ((dep1_pos - sq_head_q) < older1_dist);

      stlf1_full_hit_c = CFG_STLF_FAST && !older_st1_addr_hit_nodata_c &&
                         !trans1_is_mmio_c && !agu1_blocked_by_st0_c &&
                         ((CFG_MEM_SPEC_LD && CFG_STORE_SETS) ? !ss_wait1 : !older_st1_unresolved_c) &&
                         ((stlf1_mask_c & ld1_bmask_c) == ld1_bmask_c) && (ld1_bmask_c != 8'h00);
      ld1_must_wait_st_c = agu1_blocked_by_st0_c || older_st1_addr_hit_nodata_c ||
                           ((CFG_MEM_SPEC_LD && CFG_STORE_SETS)
                            ? (ss_wait1 || (older_st1_unresolved_c && trans1_is_mmio_c))
                            : (older_st1_unresolved_c && (!CFG_MEM_SPEC_LD || mdp1_predict_wait_c || trans1_is_mmio_c)));
    end
  end

  // Memory-Order Violation Detection on normal Store or Vector Store address resolution:
  // Scan all valid & already-issued younger Loads in program order (oldest first!).
  logic                st_viol_found_c;
  logic [VELA_ROB_W-1:0] st_viol_rob_idx_c;
  logic [VELA_LQ_W-1:0]  st_viol_lq_idx_c;

  always_comb begin
    logic [VELA_SQ_W:0]      st_pos;
    logic [VELA_PADDR_W-1:0] st_dw_pa;
    logic [7:0]            chk_wstrb;
    logic                  is_vstore_chk;

    st_viol_found_c   = 1'b0;
    st_viol_rob_idx_c = {VELA_ROB_W{1'b0}};
    st_viol_lq_idx_c  = {VELA_LQ_W{1'b0}};
    st_dw_pa          = {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
    is_vstore_chk     = vmem_active_c && vmem_req_i.we;
    chk_wstrb         = is_vstore_chk ? vmem_wstrb_c : st_wstrb_c;

    if (issue_i.sq_idx >= sq_head_q[VELA_SQ_W-1:0]) begin
      st_pos = {sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end else begin
      st_pos = {~sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end

    if (CFG_MEM_SPEC_LD && trans_ready_c && !trans_fault_c &&
        (is_vstore_chk ||
         (issue_i.valid && !vmem_active_c &&
          ((issue_is_normal_st && !issue_is_std_only_c) ||
           (issue_is_sc && lr_valid_q && (lr_paddr_q == trans_paddr_c)) ||
           issue_is_amo)))) begin
      for (int off = 0; off < VELA_LQ_ENTRIES; off++) begin
        if (!st_viol_found_c && ({1'b0, off[VELA_LQ_W-1:0]} < lq_cnt_q)) begin
          logic [VELA_LQ_W-1:0] li;
          logic [VELA_SQ_W:0]   ld_sq_pos;
          li = lq_add(lq_head_q, off[VELA_LQ_W-1:0]);
          if (lq_valid_q[li] && lq_issued_q[li]) begin
            if (lq_pay_q[li].sq_idx >= sq_head_q[VELA_SQ_W-1:0]) begin
              ld_sq_pos = {sq_head_q[VELA_SQ_W], lq_pay_q[li].sq_idx};
            end else begin
              ld_sq_pos = {~sq_head_q[VELA_SQ_W], lq_pay_q[li].sq_idx};
            end
            // Load is strictly younger than this Store (ALL LQ loads are younger than ROB-head vector store!)
            if ((is_vstore_chk || ((ld_sq_pos - sq_head_q) > (st_pos - sq_head_q))) &&
                (lq_pay_q[li].paddr == st_dw_pa) &&
                ((lq_pay_q[li].ld_bmask & chk_wstrb) != 8'h00)) begin
              st_viol_found_c   = 1'b1;
              st_viol_rob_idx_c = lq_pay_q[li].rob_idx;
              st_viol_lq_idx_c  = li;
            end
          end
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // 5. 32 KB 8-Way VIPT Non-Blocking 4-Bank Dual-Port L1 Data Cache
  // --------------------------------------------------------------------------
  logic                  dc_req_valid_c;
  logic                  dc_req_we_c;
  logic                  dc_req_va_color_c;
  logic [VELA_PADDR_W-1:0] dc_req_paddr_c;
  logic [63:0]           dc_req_wdata_c;
  logic [7:0]            dc_req_wstrb_c;
  logic [VELA_DC_TAG_W-1:0] dc_req_tag_c;
  logic                  dc_req_ready;

  logic                  dc_rsp_valid;
  logic [63:0]           dc_rsp_rdata;
  logic [VELA_DC_TAG_W-1:0] dc_rsp_tag;
  logic                  dc_rsp_err;

  logic                  dc_req1_valid_c;
  logic                  dc_req1_va_color_c;
  logic [VELA_PADDR_W-1:0] dc_req1_paddr_c;
  logic [VELA_DC_TAG_W-1:0] dc_req1_tag_c;
  logic                  dc_req1_ready;

  logic                  dc_rsp1_valid;
  logic [63:0]           dc_rsp1_rdata;
  logic [VELA_DC_TAG_W-1:0] dc_rsp1_tag;
  logic                  dc_rsp1_err;
  logic                  dc_mshr_pref_ok;
  logic                  dc_dem_miss;
  logic                  dc_pref_useful;
  logic                  dc_pref_doa;
  logic                  dc_pref_red;
  logic                  berti_pref_valid;
  logic [VELA_PADDR_W-1:0] berti_pref_paddr;
  logic                  berti_pref_vc;

  vela_dcache #(
    .SETS              (VELA_DCACHE_SETS),
    .WAYS              (VELA_DCACHE_WAYS),
    .MSHR_NUM          (CFG_DCACHE_MSHR),
    .LINE_BYTES        (VELA_LINE_BYTES),
    .CFG_MSHR_COALESCE (CFG_MSHR_COALESCE),
    .CFG_PIPE_ST_DRAIN (CFG_PIPE_ST_DRAIN),
    .CFG_L1D_8BANK_XOR (CFG_L1D_8BANK_XOR),
    .CFG_BERTI_V6      (CFG_BERTI_V6),
    .CFG_DC_FAST_FILL  (CFG_DC_FAST_FILL),
    .CFG_WC_MSHR       (CFG_WC_MSHR)
  ) u_dcache (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .flush_i          (flush_i),
    .fence_flush_i    (trap_flush_i.fencei_valid || trap_flush_i.sfence_valid),
    .req_valid_i      (dc_req_valid_c),
    .req_we_i         (dc_req_we_c),
    .req_va_color_i   (dc_req_va_color_c),
    .req_paddr_i      (dc_req_paddr_c),
    .req_wdata_i      (dc_req_wdata_c),
    .req_wstrb_i      (dc_req_wstrb_c),
    .req_tag_i        (dc_req_tag_c),
    .req_ready_o      (dc_req_ready),
    .rsp_valid_o      (dc_rsp_valid),
    .rsp_rdata_o      (dc_rsp_rdata),
    .rsp_tag_o        (dc_rsp_tag),
    .rsp_err_o        (dc_rsp_err),
    .req1_valid_i     (dc_req1_valid_c),
    .req1_va_color_i  (dc_req1_va_color_c),
    .req1_paddr_i     (dc_req1_paddr_c),
    .req1_tag_i       (dc_req1_tag_c),
    .req1_ready_o     (dc_req1_ready),
    .rsp1_valid_o     (dc_rsp1_valid),
    .rsp1_rdata_o     (dc_rsp1_rdata),
    .rsp1_tag_o       (dc_rsp1_tag),
    .rsp1_err_o       (dc_rsp1_err),
    .mem_req_o        (dc_mem_req_o),
    .mem_req_ready_i  (dc_mem_req_ready_i),
    .mem_rsp_i        (dc_mem_rsp_i),
    .mmio_req_o       (mmio_req_o),
    .mmio_req_ready_i (mmio_req_ready_i),
    .mmio_rsp_i       (mmio_rsp_i),
    .backinv_valid_i  (dc_backinv_valid_i),
    .backinv_paddr_i  (dc_backinv_paddr_i),
    .flushing_o       (dc_flushing),
    .mshr_pref_ok_o   (dc_mshr_pref_ok),
    .dem_miss_o       (dc_dem_miss),
    .pref_useful_o    (dc_pref_useful),
    .pref_doa_o       (dc_pref_doa),
    .pref_red_o       (dc_pref_red),
    .cnt_hit_o        (cnt_dc_hit_o),
    .cnt_miss_o       (cnt_dc_miss_o),
    .cnt_wb_o         (cnt_dc_wb_o),
    .cnt_coalesce_o   (cnt_dc_coalesce_o)
  );

  // --------------------------------------------------------------------------
  // 6. Store Drain, Atomic (LR/SC/AMO), Non-Blocking Load & Prefetch Arbiter
  // --------------------------------------------------------------------------
  typedef enum logic [1:0] {
    AMO_IDLE   = 2'd0,
    AMO_WAIT_R = 2'd1,
    AMO_SEND_W = 2'd2,
    AMO_WAIT_W = 2'd3
  } amo_state_e;

  amo_state_e            amo_st_q;
  mem_issue_t            amo_op_q;
  logic [VELA_XLEN-1:0]    amo_ea_q;
  logic [VELA_PADDR_W-1:0] amo_pa_q;
  logic [63:0]           amo_old_val_q;
  logic [63:0]           amo_new_wdata_q;
  logic [7:0]            amo_new_wstrb_q;
  logic                  amo_is_lr_q;

  logic                        st_drain_busy_q;
  logic [VELA_SQ_W:0]            sq_drain_ptr_q;
  logic [VELA_SQ_ENTRIES-1:0]    sq_done_q;
  logic [ST_NB_SLOTS-1:0]      st_nb_busy_q;
  logic                        st_nb_mmio_q;
  logic [VELA_SQ_W-1:0]          st_nb_sq_idx_q [0:ST_NB_SLOTS-1];
  logic [ST_LINE_W-1:0]        st_nb_line_q   [0:ST_NB_SLOTS-1];

  // Immediate WB buffers (Port 0 & Port 1: hold Fault/Pure-STLF/Store WB if dc_rsp wins CDB)
  logic                     imm_wb_valid_q;
  cdb_wb_t                  imm_wb_q;
  logic [VELA_BR_MASK_W-1:0]  imm_wb_bmask_q;

  logic                     imm_wb1_valid_q;
  cdb_wb_t                  imm_wb1_q;
  logic [VELA_BR_MASK_W-1:0]  imm_wb1_bmask_q;

  logic                      st_any_inflight_c;
  assign st_any_inflight_c = CFG_NONBLOCK_ST_DRAIN
                             ? (st_nb_busy_q != {ST_NB_SLOTS{1'b0}})
                             : st_drain_busy_q;

  // sq_empty_o: no committed stores still draining AND no active store drain in D$
  always_comb begin
    logic any_comm;
    any_comm = st_any_inflight_c || (CFG_NONBLOCK_ST_DRAIN && (sq_head_q != sq_drain_ptr_q));
    for (int i = 0; i < VELA_SQ_ENTRIES; i++) begin
      if (sq_valid_q[i] && sq_comm_q[i]) any_comm = 1'b1;
    end
    sq_empty_o = !any_comm;
  end

  // Load-Priority + SQ High-Watermark Store Drain (CFG_LD_PRIO_DRAIN)
  localparam int SQ_HIGH_WM = (VELA_SQ_ENTRIES * 5) / 8;
  logic sq_drain_urgent_c;
  assign sq_drain_urgent_c = (sq_used >= SQ_HIGH_WM[VELA_SQ_W:0]) || vmem_active_c ||
                             (issue_i.valid && (issue_is_lr || issue_is_sc || issue_is_amo || issue_i.is_serial));

  // Non-Blocking 8-Slot Store Drain Scoreboard (matches 8 L1D MSHRs; reserves 2 MSHRs for demand loads unless urgent)
  logic                      st_nb_rsp_hit_c;
  logic [VELA_DC_TAG_W-1:0]    st_nb_rsp_diff_c;
  logic [ST_NB_W-1:0]        st_nb_rsp_slot_c;
  logic [ST_NB_SLOTS-1:0]    st_nb_busy_eff_c;
  logic [ST_NB_W:0]          st_nb_busy_cnt_c;
  logic                      st_nb_has_free_c;
  logic [ST_NB_W-1:0]        st_nb_alloc_slot_c;
  logic                      st_nb_line_haz_c;
  logic                      st_nb_is_mmio_c;
  logic                      st_nb_ready_c;

  assign st_nb_rsp_hit_c  = CFG_NONBLOCK_ST_DRAIN && dc_rsp_valid &&
                            (dc_rsp_tag >= TAG_ST_NB_BASE) &&
                            (dc_rsp_tag < (TAG_ST_NB_BASE + {{(VELA_DC_TAG_W-4){1'b0}}, 4'd8}));
  assign st_nb_rsp_diff_c = dc_rsp_tag - TAG_ST_NB_BASE;
  assign st_nb_rsp_slot_c = st_nb_rsp_diff_c[ST_NB_W-1:0];
  assign st_nb_busy_eff_c = st_nb_busy_q &
                            ~(st_nb_rsp_hit_c ? ({{(ST_NB_SLOTS-1){1'b0}}, 1'b1} << st_nb_rsp_slot_c)
                                              : {ST_NB_SLOTS{1'b0}});

  always_comb begin
    logic [VELA_SQ_W-1:0]   nb_idx;
    logic [ST_LINE_W-1:0] nb_line;
    logic [ST_NB_W:0]     bcnt;
    logic                 found_free;
    logic [ST_NB_W-1:0]   free_s;
    logic                 lhaz;

    nb_idx          = sq_drain_ptr_q[VELA_SQ_W-1:0];
    nb_line         = sq_pay_q[nb_idx].paddr[VELA_PADDR_W-1:VELA_LINE_OFF_W];
    st_nb_is_mmio_c = !is_addr_ram(sq_pay_q[nb_idx].paddr);

    bcnt       = {(ST_NB_W+1){1'b0}};
    found_free = 1'b0;
    free_s     = {ST_NB_W{1'b0}};
    lhaz       = 1'b0;
    for (int s = 0; s < ST_NB_SLOTS; s++) begin
      if (st_nb_busy_eff_c[s]) begin
        bcnt = bcnt + {{ST_NB_W{1'b0}}, 1'b1};
        if (st_nb_line_q[s] == nb_line) begin
          lhaz = 1'b1;
        end
      end else if (!found_free) begin
        found_free = 1'b1;
        free_s     = s[ST_NB_W-1:0];
      end
    end

    st_nb_busy_cnt_c   = bcnt;
    st_nb_has_free_c   = found_free && (bcnt < ((sq_drain_urgent_c || (CFG_WC_MSHR && lhaz)) ? 4'd8 : 4'd6));
    st_nb_alloc_slot_c = free_s;
    st_nb_line_haz_c   = lhaz;
    st_nb_ready_c      = !flush_i && !st_nb_mmio_q && st_nb_has_free_c &&
                         (sq_drain_ptr_q != sq_tail_q) &&
                         sq_valid_q[nb_idx] &&
                         sq_comm_q[nb_idx] &&
                         sq_addr_v_q[nb_idx] &&
                         sq_data_v_q[nb_idx] &&
                         (!st_nb_line_haz_c || (CFG_WC_MSHR && !st_nb_is_mmio_c)) &&
                         (!st_nb_is_mmio_c || (st_nb_busy_q == {ST_NB_SLOTS{1'b0}}));
  end

  logic                    st_drain_done_now_c;
  logic [VELA_SQ_W:0]        st_drain_ptr_c;
  logic [VELA_DC_TAG_W-1:0]  st_drain_tag_c;
  logic                    head_store_ready_c;

  assign st_drain_done_now_c = !CFG_NONBLOCK_ST_DRAIN && CFG_PIPE_ST_DRAIN && st_drain_busy_q &&
                               dc_rsp_valid && (dc_rsp_tag == TAG_ST_DRAIN);
  assign st_drain_ptr_c      = CFG_NONBLOCK_ST_DRAIN
                               ? sq_drain_ptr_q
                               : (st_drain_done_now_c
                                  ? (sq_head_q + {{VELA_SQ_W{1'b0}}, 1'b1})
                                  : sq_head_q);
  assign st_drain_tag_c      = CFG_NONBLOCK_ST_DRAIN
                               ? (TAG_ST_NB_BASE + {{(VELA_DC_TAG_W-ST_NB_W){1'b0}}, st_nb_alloc_slot_c})
                               : TAG_ST_DRAIN;
  assign head_store_ready_c  = CFG_NONBLOCK_ST_DRAIN
                               ? st_nb_ready_c
                               : (!flush_i && (!st_drain_busy_q || st_drain_done_now_c) &&
                                  (st_drain_ptr_c != sq_tail_q) &&
                                  sq_valid_q[st_drain_ptr_c[VELA_SQ_W-1:0]] &&
                                  sq_comm_q[st_drain_ptr_c[VELA_SQ_W-1:0]] &&
                                  sq_addr_v_q[st_drain_ptr_c[VELA_SQ_W-1:0]] &&
                                  sq_data_v_q[st_drain_ptr_c[VELA_SQ_W-1:0]]);

  // Does current issue need D$ access vs immediate WB?
  logic issue_needs_imm_wb_c;
  logic issue_needs_dcache_ld_c;
  logic issue_mmio_ld_blocked_c;
  logic issue_can_fire_c;

  assign issue_mmio_ld_blocked_c = issue_is_normal_ld && trans_is_mmio_c &&
                                   ((issue_i.rob_idx != rob_head_i) || !sq_empty_o);

  assign issue_needs_imm_wb_c = trans_fault_c ||
                                ((!issue_is_sta_only_c) && (
                                  issue_is_normal_st ||
                                  (issue_is_normal_ld && stlf_full_hit_c) ||
                                  (issue_is_sc && !(lr_valid_q && (lr_paddr_q == trans_paddr_c)))
                                ));

  assign issue_needs_dcache_ld_c = !trans_fault_c && issue_is_normal_ld && !stlf_full_hit_c;

  logic demand_ld_wants_dc_c;
  logic st_drain_beats_ld_c;

  assign demand_ld_wants_dc_c = issue_i.valid && !flush_i && !issue_killed_now && trans_ready_c &&
                                issue_needs_dcache_ld_c && (amo_st_q == AMO_IDLE) &&
                                !ld_must_wait_st_c && !issue_mmio_ld_blocked_c &&
                                !lq_inflight_q[issue_i.lq_idx];
  assign st_drain_beats_ld_c  = head_store_ready_c &&
                                (!CFG_LD_PRIO_DRAIN || sq_drain_urgent_c || !demand_ld_wants_dc_c);

  logic imm_wb_killed_now_c, imm_wb_emitted_c;
  logic imm_wb1_killed_now_c, imm_wb1_emitted_c;

  always_comb begin
    issue_can_fire_c = 1'b0;
    if (issue_i.valid && !vmem_active_c && !vmem_wait_dc_q && !flush_i && !issue_killed_now && trans_ready_c) begin
      if (issue_is_sta_only_c && !trans_fault_c) begin
        // Non-faulting STA-only never uses D$ or imm_wb; ROB completion happens on STD!
        issue_can_fire_c = (amo_st_q == AMO_IDLE);
      end else if (issue_needs_imm_wb_c) begin
        // Immediate WB ops can fire back-to-back (1.0 op/cyc) whenever imm_wb_valid_q is empty
        // OR draining/squashing on this exact cycle!
        if ((!imm_wb_valid_q || imm_wb_emitted_c || imm_wb_killed_now_c) && (amo_st_q == AMO_IDLE)) begin
          if (issue_is_normal_ld) begin
            issue_can_fire_c = !ld_must_wait_st_c && !issue_mmio_ld_blocked_c &&
                               !lq_inflight_q[issue_i.lq_idx];
          end else begin
            issue_can_fire_c = 1'b1;
          end
        end
      end else if (issue_needs_dcache_ld_c) begin
        // Non-blocking Load: can fire whenever AMO idle, no overriding store drain, LQ slot not in-flight, and D$ ready!
        if ((amo_st_q == AMO_IDLE) && !st_drain_beats_ld_c &&
            !ld_must_wait_st_c && !issue_mmio_ld_blocked_c &&
            !lq_inflight_q[issue_i.lq_idx]) begin
          issue_can_fire_c = dc_req_ready;
        end
      end else begin
        // Serialized LR / SC-success / AMO: wait for AMO idle, all committed stores drained, and D$ ready
        if ((amo_st_q == AMO_IDLE) && !head_store_ready_c && !st_any_inflight_c &&
            (!CFG_NONBLOCK_ST_DRAIN || (sq_head_q == sq_drain_ptr_q)) &&
            (lq_inflight_q == {VELA_LQ_ENTRIES{1'b0}})) begin
          issue_can_fire_c = dc_req_ready;
        end
      end
    end
  end

  assign issue_ready_o = issue_can_fire_c;

  // Port 1 (AGU1 Load-Only) Issue Eligibility & D$ Port 1 Drive
  logic issue1_needs_imm_wb_c;
  logic issue1_needs_dcache_ld_c;
  logic issue1_mmio_ld_blocked_c;
  logic issue1_wants_p0_mmio_c;
  logic issue1_can_fire_c;
  logic dc_send_demand1_c;
  logic dc_send_p1_mmio_c;
  logic p0_dc_busy_c;

  assign issue1_mmio_ld_blocked_c = trans1_is_mmio_c && ((issue1_i.rob_idx != rob_head_i) || !sq_empty_o);
  assign issue1_needs_imm_wb_c    = trans1_fault_c || stlf1_full_hit_c;
  assign issue1_needs_dcache_ld_c = !trans1_fault_c && !stlf1_full_hit_c;

  assign p0_dc_busy_c = vmem_active_c || vmem_wait_dc_q || (amo_st_q == AMO_SEND_W) || st_drain_beats_ld_c ||
                        (issue_i.valid && !flush_i && !issue_killed_now && trans_ready_c &&
                         !issue_is_sta_only_c && !issue_needs_imm_wb_c && (amo_st_q == AMO_IDLE) &&
                         ((issue_needs_dcache_ld_c && !ld_must_wait_st_c && !issue_mmio_ld_blocked_c &&
                           !lq_inflight_q[issue_i.lq_idx]) ||
                          ((issue_is_lr || issue_is_amo ||
                            (issue_is_sc && lr_valid_q && (lr_paddr_q == trans_paddr_c))) &&
                           (lq_inflight_q == {VELA_LQ_ENTRIES{1'b0}}))));

  assign issue1_wants_p0_mmio_c = issue1_i.valid && !flush_i && !issue1_killed_now && trans1_ready_c &&
                                  issue1_needs_dcache_ld_c && trans1_is_mmio_c &&
                                  (amo_st_q == AMO_IDLE) && !ld1_must_wait_st_c && !issue1_mmio_ld_blocked_c &&
                                  !lq_inflight_q[issue1_i.lq_idx] && !p0_dc_busy_c;

  // Drive L1 D$ Request Port 1 (Cacheable Read-Only Loads; MMIO falls back to Port 0 at ROB head)
  always_comb begin
    dc_req1_valid_c    = 1'b0;
    dc_req1_va_color_c = 1'b0;
    dc_req1_paddr_c    = {VELA_PADDR_W{1'b0}};
    dc_req1_tag_c      = {VELA_DC_TAG_W{1'b0}};
    dc_send_demand1_c  = 1'b0;
    issue1_can_fire_c  = 1'b0;

    if (issue1_i.valid && !flush_i && !issue1_killed_now && trans1_ready_c &&
        (amo_st_q == AMO_IDLE) && !(issue_i.valid && (issue_is_lr || issue_is_sc || issue_is_amo))) begin
      if (issue1_needs_imm_wb_c) begin
        if (!imm_wb1_valid_q || imm_wb1_emitted_c || imm_wb1_killed_now_c) begin
          issue1_can_fire_c = trans1_fault_c || (!ld1_must_wait_st_c && !lq_inflight_q[issue1_i.lq_idx]);
        end
      end else if (trans1_is_mmio_c) begin
        if (issue1_wants_p0_mmio_c) begin
          issue1_can_fire_c = dc_req_ready;
        end
      end else if (!ld1_must_wait_st_c && !lq_inflight_q[issue1_i.lq_idx]) begin
        dc_req1_valid_c    = 1'b1;
        dc_req1_va_color_c = ea1_c[12];
        dc_req1_paddr_c    = {trans1_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        dc_req1_tag_c      = {1'b0, issue1_i.lq_idx};
        dc_send_demand1_c  = dc_req1_ready;
        issue1_can_fire_c  = dc_req1_ready;
      end
    end
  end

  assign issue1_ready_o = issue1_can_fire_c;

  // Coherent Vector LSU Eligibility & Response Mux (shares Port 0 D-TLB/PTW + L1 D$!)
  logic vmem_wants_dc_c;
  assign vmem_wants_dc_c  = vmem_active_c && trans_ready_c && !trans_fault_c &&
                            (amo_st_q == AMO_IDLE) && !head_store_ready_c && !st_any_inflight_c &&
                            (!CFG_NONBLOCK_ST_DRAIN || (sq_head_q == sq_drain_ptr_q)) &&
                            (!vmem_req_i.we || (lq_inflight_q == {VELA_LQ_ENTRIES{1'b0}}));
  assign vmem_can_fire_c  = (vmem_active_c && trans_ready_c && trans_fault_c) || vmem_send_dc_c;
  assign vmem_req_ready_o = vmem_can_fire_c;

  always_comb begin
    vmem_rsp_o = '0;
    if (vmem_fault_rsp_q.valid && !flush_i) begin
      vmem_rsp_o = vmem_fault_rsp_q;
    end else if (dc_rsp_valid && (dc_rsp_tag == TAG_VPU) && vmem_wait_dc_q && !flush_i) begin
      vmem_rsp_o.valid     = 1'b1;
      vmem_rsp_o.rdata     = dc_rsp_rdata >> {vmem_off_q, 3'b000};
      vmem_rsp_o.exc_valid = dc_rsp_err;
      vmem_rsp_o.exc_code  = vmem_we_q ? EXC_STORE_ACCESS_FAULT : EXC_LOAD_ACCESS_FAULT;
      vmem_rsp_o.exc_tval  = vmem_va_q;
      vmem_rsp_o.exc_tval2 = 64'd0;
    end
  end

  // Drive L1 D$ Request Port 0 (Priority: 1. AMO Write, 2. Store Drain [unless Load-Priority yields], 2b. Vector LSU, 3. Demand Issue0, 4. Port1 MMIO Load, 5. Fallback Store Drain, 6. Stride Prefetch)
  logic dc_send_amo_w_c;
  logic dc_send_st_drain_c;
  logic dc_send_demand_c;
  logic dc_send_pref_c;

  always_comb begin
    dc_req_valid_c     = 1'b0;
    dc_req_we_c        = 1'b0;
    dc_req_va_color_c  = 1'b0;
    dc_req_paddr_c     = {VELA_PADDR_W{1'b0}};
    dc_req_wdata_c     = 64'd0;
    dc_req_wstrb_c     = 8'h00;
    dc_req_tag_c       = {VELA_DC_TAG_W{1'b0}};
    dc_send_amo_w_c    = 1'b0;
    dc_send_st_drain_c = 1'b0;
    vmem_send_dc_c     = 1'b0;
    dc_send_demand_c   = 1'b0;
    dc_send_p1_mmio_c  = 1'b0;
    dc_send_pref_c     = 1'b0;

    if (amo_st_q == AMO_SEND_W) begin
      dc_req_valid_c    = 1'b1;
      dc_req_we_c       = 1'b1;
      dc_req_va_color_c = amo_ea_q[12];
      dc_req_paddr_c    = {amo_pa_q[VELA_PADDR_W-1:3], 3'b000};
      dc_req_wdata_c    = amo_new_wdata_q;
      dc_req_wstrb_c    = amo_new_wstrb_q;
      dc_req_tag_c      = TAG_AMO_WR;
      dc_send_amo_w_c   = dc_req_ready;
    end else if (st_drain_beats_ld_c) begin
      dc_req_valid_c     = 1'b1;
      dc_req_we_c        = 1'b1;
      dc_req_va_color_c  = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].va_color;
      dc_req_paddr_c     = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].paddr;
      dc_req_wdata_c     = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].wdata;
      dc_req_wstrb_c     = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].wstrb;
      dc_req_tag_c       = st_drain_tag_c;
      dc_send_st_drain_c = dc_req_ready;
    end else if (vmem_wants_dc_c) begin
      dc_req_valid_c    = 1'b1;
      dc_req_we_c       = vmem_req_i.we;
      dc_req_va_color_c = vmem_req_i.vaddr[12];
      dc_req_paddr_c    = {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
      dc_req_wdata_c    = vmem_wdata_c;
      dc_req_wstrb_c    = vmem_wstrb_c;
      dc_req_tag_c      = TAG_VPU;
      vmem_send_dc_c    = dc_req_ready;
    end else if (p0_dc_busy_c && !vmem_active_c && !vmem_wait_dc_q) begin
      if (issue_needs_dcache_ld_c && !ld_must_wait_st_c && !issue_mmio_ld_blocked_c &&
          !lq_inflight_q[issue_i.lq_idx]) begin
        dc_req_valid_c    = 1'b1;
        dc_req_we_c       = 1'b0;
        dc_req_va_color_c = ea_c[12];
        dc_req_paddr_c    = {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        dc_req_tag_c      = {1'b0, issue_i.lq_idx};
        dc_send_demand_c  = dc_req_ready;
      end else if ((issue_is_lr || issue_is_amo) && (lq_inflight_q == {VELA_LQ_ENTRIES{1'b0}})) begin
        dc_req_valid_c    = 1'b1;
        dc_req_we_c       = 1'b0;
        dc_req_va_color_c = ea_c[12];
        dc_req_paddr_c    = {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        dc_req_tag_c      = issue_is_lr ? TAG_LR_LOAD : TAG_AMO_RD;
        dc_send_demand_c  = dc_req_ready;
      end else if (issue_is_sc && lr_valid_q && (lr_paddr_q == trans_paddr_c) &&
                   (lq_inflight_q == {VELA_LQ_ENTRIES{1'b0}})) begin
        dc_req_valid_c    = 1'b1;
        dc_req_we_c       = 1'b1;
        dc_req_va_color_c = ea_c[12];
        dc_req_paddr_c    = {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        dc_req_wdata_c    = st_wdata_c;
        dc_req_wstrb_c    = st_wstrb_c;
        dc_req_tag_c      = TAG_AMO_WR;
        dc_send_demand_c  = dc_req_ready;
      end
    end else if (issue1_wants_p0_mmio_c) begin
      dc_req_valid_c    = 1'b1;
      dc_req_we_c       = 1'b0;
      dc_req_va_color_c = ea1_c[12];
      dc_req_paddr_c    = {trans1_paddr_c[VELA_PADDR_W-1:3], 3'b000};
      dc_req_tag_c      = {1'b0, issue1_i.lq_idx};
      dc_send_p1_mmio_c = dc_req_ready;
    end else if (head_store_ready_c) begin
      dc_req_valid_c     = 1'b1;
      dc_req_we_c        = 1'b1;
      dc_req_va_color_c  = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].va_color;
      dc_req_paddr_c     = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].paddr;
      dc_req_wdata_c     = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].wdata;
      dc_req_wstrb_c     = sq_pay_q[st_drain_ptr_c[VELA_SQ_W-1:0]].wstrb;
      dc_req_tag_c       = st_drain_tag_c;
      dc_send_st_drain_c = dc_req_ready;
    end else if (CFG_DCACHE_PREF && !flush_i && !dc_flushing &&
                 (CFG_L1D_BERTI ? berti_pref_valid : (pref_pend_valid_q && dc_mshr_pref_ok))) begin
      dc_req_valid_c    = 1'b1;
      dc_req_we_c       = 1'b0;
      dc_req_paddr_c    = CFG_L1D_BERTI ? berti_pref_paddr : {pref_pend_pa_q[VELA_PADDR_W-1:3], 3'b000};
      dc_req_va_color_c = CFG_L1D_BERTI ? berti_pref_vc : dc_req_paddr_c[12];
      dc_req_tag_c      = TAG_PREFETCH;
      dc_send_pref_c    = dc_req_ready;
    end
  end

  // Berti-Style Timely Local-Delta L1D Hardware Prefetcher (v7: VA-color safe + Dual-LSU fair RR!)
  logic                  berti_rr_q;
  logic                  berti_ld0_tr_c;
  logic                  berti_ld1_tr_c;
  logic                  berti_st0_tr_c;
  logic                  berti_train_v_c;
  logic [VELA_XLEN-1:0]    berti_train_pc_c;
  logic [VELA_PADDR_W-1:0] berti_train_pa_c;
  logic                  berti_train_vc_c;

  always_comb begin
    berti_ld0_tr_c   = issue_can_fire_c && !trans_fault_c && issue_is_normal_ld && is_addr_ram(trans_paddr_c);
    berti_ld1_tr_c   = issue1_can_fire_c && !trans1_fault_c && is_addr_ram(trans1_paddr_c);
    berti_st0_tr_c   = issue_can_fire_c && !trans_fault_c && issue_is_normal_st && is_addr_ram(trans_paddr_c);
    berti_train_v_c  = 1'b0;
    berti_train_pc_c = {VELA_XLEN{1'b0}};
    berti_train_pa_c = {VELA_PADDR_W{1'b0}};
    berti_train_vc_c = 1'b0;
    if (berti_ld0_tr_c && berti_ld1_tr_c && CFG_BERTI_V7) begin
      berti_train_v_c  = 1'b1;
      berti_train_pc_c = berti_rr_q ? issue1_pc_i   : issue_pc_i;
      berti_train_pa_c = berti_rr_q ? trans1_paddr_c : trans_paddr_c;
      berti_train_vc_c = berti_rr_q ? ea1_c[12]     : ea_c[12];
    end else if (berti_ld0_tr_c) begin
      berti_train_v_c  = 1'b1;
      berti_train_pc_c = issue_pc_i;
      berti_train_pa_c = trans_paddr_c;
      berti_train_vc_c = ea_c[12];
    end else if (berti_ld1_tr_c) begin
      berti_train_v_c  = 1'b1;
      berti_train_pc_c = issue1_pc_i;
      berti_train_pa_c = trans1_paddr_c;
      berti_train_vc_c = ea1_c[12];
    end else if (berti_st0_tr_c) begin
      berti_train_v_c  = 1'b1;
      berti_train_pc_c = issue_pc_i;
      berti_train_pa_c = trans_paddr_c;
      berti_train_vc_c = ea_c[12];
    end
  end

  generate
    if (CFG_DCACHE_PREF && CFG_L1D_BERTI) begin : gen_l1d_berti
      vela_l1d_berti #(
        .LINE_BYTES   (VELA_LINE_BYTES),
        .CFG_BERTI_V6 (CFG_BERTI_V6),
        .CFG_BERTI_V7 (CFG_BERTI_V7)
      ) u_berti (
        .clk_i            (clk_i),
        .rst_ni           (rst_ni),
        .flush_i          (flush_i),
        .fence_flush_i    (trap_flush_i.fencei_valid || trap_flush_i.sfence_valid),
        .train_valid_i    (berti_train_v_c),
        .train_pc_i       (berti_train_pc_c),
        .train_paddr_i    (berti_train_pa_c),
        .train_va_color_i (berti_train_vc_c),
        .dem_miss_i       (dc_dem_miss),
        .pref_useful_i    (dc_pref_useful),
        .pref_doa_i       (dc_pref_doa),
        .pref_red_i       (dc_pref_red),
        .mshr_pref_ok_i   (dc_mshr_pref_ok),
        .pref_valid_o     (berti_pref_valid),
        .pref_paddr_o     (berti_pref_paddr),
        .pref_va_color_o  (berti_pref_vc),
        .pref_ready_i     (dc_send_pref_c)
      );
    end else begin : gen_no_berti
      assign berti_pref_valid = 1'b0;
      assign berti_pref_paddr = {VELA_PADDR_W{1'b0}};
      assign berti_pref_vc    = 1'b0;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // 7. Lossless CDB Writeback Arbiter (dc_rsp has priority; imm_wb_q holds if needed)
  // --------------------------------------------------------------------------
  logic    dc_rsp_is_ld_c;
  logic    dc_rsp_is_live_ld_c;
  logic    dc_rsp_drives_wb_c;
  cdb_wb_t dc_wb_c;

  assign dc_rsp_is_ld_c      = dc_rsp_valid && (dc_rsp_tag < VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0]);
  assign dc_rsp_is_live_ld_c = dc_rsp_is_ld_c && !lq_killed_q[dc_rsp_tag[VELA_LQ_W-1:0]] &&
                               lq_inflight_q[dc_rsp_tag[VELA_LQ_W-1:0]] && !flush_i &&
                               !(br_redir_i.valid && br_redir_i.mispred &&
                                 ((lq_pay_q[dc_rsp_tag[VELA_LQ_W-1:0]].br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));

  always_comb begin
    dc_rsp_drives_wb_c = 1'b0;
    dc_wb_c            = '0;

    if (dc_rsp_is_live_ld_c) begin
      logic [VELA_LQ_W-1:0] li;
      logic [63:0]        merged_dw;
      li = dc_rsp_tag[VELA_LQ_W-1:0];
      for (int b = 0; b < 8; b++) begin
        merged_dw[8*b +: 8] = lq_pay_q[li].stlf_mask[b] ? lq_pay_q[li].stlf_data[8*b +: 8]
                                                        : dc_rsp_rdata[8*b +: 8];
      end
      dc_rsp_drives_wb_c = 1'b1;
      dc_wb_c.valid      = 1'b1;
      dc_wb_c.rob_idx    = lq_pay_q[li].rob_idx;
      dc_wb_c.rd_en      = lq_pay_q[li].rd_en && !dc_rsp_err;
      dc_wb_c.rd_dom     = lq_pay_q[li].rd_dom;
      dc_wb_c.arch_rd    = lq_pay_q[li].arch_rd;
      dc_wb_c.pd         = lq_pay_q[li].pd;
      dc_wb_c.data       = format_load_data(lq_pay_q[li].lsu_op, lq_pay_q[li].is_word32,
                                            lq_pay_q[li].ea[2:0], merged_dw);
      dc_wb_c.exc_valid  = dc_rsp_err;
      dc_wb_c.exc_code   = EXC_LOAD_ACCESS_FAULT;
      dc_wb_c.exc_tval   = lq_pay_q[li].ea;
    end else if (dc_rsp_valid && (dc_rsp_tag == TAG_LR_LOAD) && (amo_st_q == AMO_WAIT_R) && !flush_i) begin
      dc_rsp_drives_wb_c = 1'b1;
      dc_wb_c.valid      = 1'b1;
      dc_wb_c.rob_idx    = amo_op_q.rob_idx;
      dc_wb_c.rd_en      = amo_op_q.rd_en && !dc_rsp_err;
      dc_wb_c.rd_dom     = amo_op_q.rd_dom;
      dc_wb_c.arch_rd    = amo_op_q.arch_rd;
      dc_wb_c.pd         = amo_op_q.pd;
      dc_wb_c.data       = format_load_data(LSU_LR, amo_op_q.is_word32, amo_ea_q[2:0], dc_rsp_rdata);
      dc_wb_c.exc_valid  = dc_rsp_err;
      dc_wb_c.exc_code   = EXC_LOAD_ACCESS_FAULT;
      dc_wb_c.exc_tval   = amo_ea_q;
    end else if (dc_rsp_valid && (dc_rsp_tag == TAG_AMO_RD) && (amo_st_q == AMO_WAIT_R) && dc_rsp_err && !flush_i) begin
      dc_rsp_drives_wb_c = 1'b1;
      dc_wb_c.valid      = 1'b1;
      dc_wb_c.rob_idx    = amo_op_q.rob_idx;
      dc_wb_c.exc_valid  = 1'b1;
      dc_wb_c.exc_code   = EXC_STORE_ACCESS_FAULT;
      dc_wb_c.exc_tval   = amo_ea_q;
    end else if (dc_rsp_valid && (dc_rsp_tag == TAG_AMO_WR) && (amo_st_q == AMO_WAIT_W) && !flush_i) begin
      dc_rsp_drives_wb_c = 1'b1;
      dc_wb_c.valid      = 1'b1;
      dc_wb_c.rob_idx    = amo_op_q.rob_idx;
      dc_wb_c.rd_en      = amo_op_q.rd_en && !dc_rsp_err;
      dc_wb_c.rd_dom     = amo_op_q.rd_dom;
      dc_wb_c.arch_rd    = amo_op_q.arch_rd;
      dc_wb_c.pd         = amo_op_q.pd;
      dc_wb_c.data       = amo_old_val_q;
      dc_wb_c.exc_valid  = dc_rsp_err;
      dc_wb_c.exc_code   = EXC_STORE_ACCESS_FAULT;
      dc_wb_c.exc_tval   = amo_ea_q;
    end
  end

  assign imm_wb_killed_now_c = flush_i ||
                               (br_redir_i.valid && br_redir_i.mispred &&
                                ((imm_wb_bmask_q & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));

  assign imm_wb_emitted_c = imm_wb_valid_q && !imm_wb_killed_now_c && !dc_rsp_drives_wb_c;

  always_comb begin
    if (dc_rsp_drives_wb_c) begin
      wb_o = dc_wb_c;
    end else if (imm_wb_emitted_c) begin
      wb_o = imm_wb_q;
    end else begin
      wb_o = '0;
    end
  end

  // Port 1 (AGU1 Load-Only) Lossless CDB Writeback Arbiter (CDB[8])
  logic    dc_rsp1_is_ld_c;
  logic    dc_rsp1_is_live_ld_c;
  cdb_wb_t dc_wb1_c;

  assign dc_rsp1_is_ld_c      = dc_rsp1_valid && (dc_rsp1_tag < VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0]);
  assign dc_rsp1_is_live_ld_c = dc_rsp1_is_ld_c && !lq_killed_q[dc_rsp1_tag[VELA_LQ_W-1:0]] &&
                                lq_inflight_q[dc_rsp1_tag[VELA_LQ_W-1:0]] && !flush_i &&
                                !(br_redir_i.valid && br_redir_i.mispred &&
                                  ((lq_pay_q[dc_rsp1_tag[VELA_LQ_W-1:0]].br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));

  always_comb begin
    dc_wb1_c = '0;
    if (dc_rsp1_is_live_ld_c) begin
      logic [VELA_LQ_W-1:0] li1;
      logic [63:0]        merged_dw1;
      li1 = dc_rsp1_tag[VELA_LQ_W-1:0];
      for (int b = 0; b < 8; b++) begin
        merged_dw1[8*b +: 8] = lq_pay_q[li1].stlf_mask[b] ? lq_pay_q[li1].stlf_data[8*b +: 8]
                                                          : dc_rsp1_rdata[8*b +: 8];
      end
      dc_wb1_c.valid     = 1'b1;
      dc_wb1_c.rob_idx   = lq_pay_q[li1].rob_idx;
      dc_wb1_c.rd_en     = lq_pay_q[li1].rd_en && !dc_rsp1_err;
      dc_wb1_c.rd_dom    = lq_pay_q[li1].rd_dom;
      dc_wb1_c.arch_rd   = lq_pay_q[li1].arch_rd;
      dc_wb1_c.pd        = lq_pay_q[li1].pd;
      dc_wb1_c.data      = format_load_data(lq_pay_q[li1].lsu_op, lq_pay_q[li1].is_word32,
                                            lq_pay_q[li1].ea[2:0], merged_dw1);
      dc_wb1_c.exc_valid = dc_rsp1_err;
      dc_wb1_c.exc_code  = EXC_LOAD_ACCESS_FAULT;
      dc_wb1_c.exc_tval  = lq_pay_q[li1].ea;
    end
  end

  assign imm_wb1_killed_now_c = flush_i ||
                                (br_redir_i.valid && br_redir_i.mispred &&
                                 ((imm_wb1_bmask_q & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));

  assign imm_wb1_emitted_c = imm_wb1_valid_q && !imm_wb1_killed_now_c && !dc_rsp1_is_live_ld_c;

  always_comb begin
    if (dc_rsp1_is_live_ld_c) begin
      wb1_o = dc_wb1_c;
    end else if (imm_wb1_emitted_c) begin
      wb1_o = imm_wb1_q;
    end else begin
      wb1_o = '0;
    end
  end

  // Violation output registered pulse
  logic                mem_viol_valid_q;
  logic [VELA_ROB_W-1:0] mem_viol_rob_idx_q;
  assign mem_viol_valid_o   = mem_viol_valid_q;
  assign mem_viol_rob_idx_o = mem_viol_rob_idx_q;

  // Perf counters
  logic [31:0] cnt_mem_viol_q;
  logic [31:0] cnt_stlf_fast_q;
  logic [31:0] cnt_pref_issued_q;
  assign cnt_mem_viol_o    = cnt_mem_viol_q;
  assign cnt_stlf_fast_o   = cnt_stlf_fast_q;
  assign cnt_pref_issued_o = cnt_pref_issued_q;

  // --------------------------------------------------------------------------
  // 7b. Store Sets (SSIT + LFST) Combinational Dispatch Chaining & Updates
  // --------------------------------------------------------------------------
  logic                                  ss_st_addr_res_c;
  logic                                  ss_viol_train_c;
  logic [SS_SSID_N-1:0]                  ss_lfst_v_d;
  logic [SS_SSID_N-1:0][VELA_SQ_W-1:0]     ss_lfst_sq_d;
  logic [VELA_DISPATCH_W-1:0]              ss_disp_ld_v_c;
  logic [VELA_DISPATCH_W-1:0][VELA_SQ_W-1:0] ss_disp_ld_sq_c;
  logic [VELA_DISPATCH_W-1:0]              ss_disp_st_v_c;
  logic [VELA_DISPATCH_W-1:0][SS_SSID_W-1:0] ss_disp_st_id_c;

  assign ss_st_addr_res_c = CFG_MEM_SPEC_LD && CFG_STORE_SETS &&
                            issue_can_fire_c && !trans_fault_c &&
                            (issue_is_normal_st || issue_is_sta_only_c) && !issue_is_std_only_c;
  assign ss_viol_train_c  = ss_st_addr_res_c && st_viol_found_c;

  always_comb begin
    logic [VELA_SQ_W:0] st_cur;
    ss_lfst_v_d  = lfst_v_q;
    ss_lfst_sq_d = lfst_sq_q;
    ss_disp_ld_v_c  = {VELA_DISPATCH_W{1'b0}};
    ss_disp_ld_sq_c = '0;
    ss_disp_st_v_c  = {VELA_DISPATCH_W{1'b0}};
    ss_disp_st_id_c = '0;

    // Clear LFST entry when its tracked Store resolves its address
    if (ss_st_addr_res_c && sq_ssid_v_q[issue_i.sq_idx]) begin
      logic [SS_SSID_W-1:0] res_id;
      res_id = sq_ssid_q[issue_i.sq_idx];
      if (ss_lfst_v_d[res_id] && (ss_lfst_sq_d[res_id] == issue_i.sq_idx)) begin
        ss_lfst_v_d[res_id] = 1'b0;
      end
    end

    // In-order 4-wide dispatch SSIT lookup + intra-bundle LFST chaining
    st_cur = sq_tail_q;
    if (CFG_MEM_SPEC_LD && CFG_STORE_SETS && !flush_i && !(br_redir_i.valid && br_redir_i.mispred)) begin
      for (int d = 0; d < VELA_DISPATCH_W; d++) begin
        if (alloc_i[d].valid && alloc_i[d].is_load) begin
          logic                 lv;
          logic [SS_SSID_W-1:0] lid;
          lv  = ssit_v_q[alloc_i[d].pc_idx];
          lid = ssit_id_q[alloc_i[d].pc_idx];
          if (lv && ss_lfst_v_d[lid]) begin
            ss_disp_ld_v_c[d]  = 1'b1;
            ss_disp_ld_sq_c[d] = ss_lfst_sq_d[lid];
          end
        end
        if (alloc_i[d].valid && alloc_i[d].is_store) begin
          logic                 sv;
          logic [SS_SSID_W-1:0] sid;
          sv  = ssit_v_q[alloc_i[d].pc_idx];
          sid = ssit_id_q[alloc_i[d].pc_idx];
          ss_disp_st_v_c[d]  = sv;
          ss_disp_st_id_c[d] = sid;
          if (sv) begin
            ss_lfst_v_d[sid]  = 1'b1;
            ss_lfst_sq_d[sid] = st_cur[VELA_SQ_W-1:0];
          end
          st_cur = st_cur + {{VELA_SQ_W{1'b0}}, 1'b1};
        end
      end
    end
  end

  // Store Sets Sequential Control (Resettable valid/alloc/clear state)
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ssit_v_q       <= 256'd0;
      ssit_alloc_q   <= {SS_SSID_W{1'b0}};
      ssit_clr_cnt_q <= 16'd0;
      lfst_v_q       <= {SS_SSID_N{1'b0}};
      sq_ssid_v_q    <= {VELA_SQ_ENTRIES{1'b0}};
      lq_dep_v_q     <= {VELA_LQ_ENTRIES{1'b0}};
    end else if (CFG_MEM_SPEC_LD && CFG_STORE_SETS) begin
      ssit_clr_cnt_q <= ssit_clr_cnt_q + 16'd1;
      if (ssit_clr_cnt_q == 16'hFFFF) begin
        ssit_v_q <= 256'd0;
        lfst_v_q <= {SS_SSID_N{1'b0}};
      end else begin
        if (flush_i || (br_redir_i.valid && br_redir_i.mispred)) begin
          lfst_v_q <= {SS_SSID_N{1'b0}};
        end else begin
          lfst_v_q <= ss_lfst_v_d;
        end

        // Exact (Store PC, Load PC) Chrysos & Emer SSIT training on violation
        if (ss_viol_train_c && !flush_i) begin
          logic [7:0]           v_st_pc, v_ld_pc;
          logic                 st_v, ld_v;
          v_st_pc = sq_pc_idx_q[issue_i.sq_idx];
          v_ld_pc = lq_pc_idx_q[st_viol_lq_idx_c];
          st_v    = ssit_v_q[v_st_pc];
          ld_v    = ssit_v_q[v_ld_pc];
          if (!st_v && !ld_v) begin
            ssit_v_q[v_st_pc] <= 1'b1;
            ssit_v_q[v_ld_pc] <= 1'b1;
            ssit_alloc_q      <= ssit_alloc_q + {{(SS_SSID_W-1){1'b0}}, 1'b1};
          end else if (!st_v) begin
            ssit_v_q[v_st_pc] <= 1'b1;
          end else if (!ld_v) begin
            ssit_v_q[v_ld_pc] <= 1'b1;
          end
        end
      end

      // Per-LQ dep_v & Per-SQ ssid_v dispatch stamping
      if (!flush_i && !(br_redir_i.valid && br_redir_i.mispred)) begin
        logic [VELA_LQ_W-1:0] lt_ss;
        logic [VELA_SQ_W:0]   st_ss;
        lt_ss = lq_tail_q;
        st_ss = sq_tail_q;
        for (int d = 0; d < VELA_DISPATCH_W; d++) begin
          if (alloc_i[d].valid && alloc_i[d].is_load) begin
            lq_dep_v_q[lt_ss] <= ss_disp_ld_v_c[d];
            lt_ss = lq_add(lt_ss, {{(VELA_LQ_W-1){1'b0}}, 1'b1});
          end
          if (alloc_i[d].valid && alloc_i[d].is_store) begin
            sq_ssid_v_q[st_ss[VELA_SQ_W-1:0]] <= ss_disp_st_v_c[d];
            st_ss = st_ss + {{VELA_SQ_W{1'b0}}, 1'b1};
          end
        end
      end
    end
  end

  // Store Sets Unreset Payload Arrays (SSIT IDs, LFST SQ pointers, LQ/SQ PC indices)
  always_ff @(posedge clk_i) begin
    if (CFG_MEM_SPEC_LD && CFG_STORE_SETS) begin
      if (!flush_i && !(br_redir_i.valid && br_redir_i.mispred)) begin
        logic [VELA_LQ_W-1:0] lt_ss;
        logic [VELA_SQ_W:0]   st_ss;
        lfst_sq_q <= ss_lfst_sq_d;
        lt_ss = lq_tail_q;
        st_ss = sq_tail_q;
        for (int d = 0; d < VELA_DISPATCH_W; d++) begin
          if (alloc_i[d].valid && alloc_i[d].is_load) begin
            lq_pc_idx_q[lt_ss] <= alloc_i[d].pc_idx;
            lq_dep_sq_q[lt_ss] <= ss_disp_ld_sq_c[d];
            lt_ss = lq_add(lt_ss, {{(VELA_LQ_W-1){1'b0}}, 1'b1});
          end
          if (alloc_i[d].valid && alloc_i[d].is_store) begin
            sq_pc_idx_q[st_ss[VELA_SQ_W-1:0]] <= alloc_i[d].pc_idx;
            sq_ssid_q[st_ss[VELA_SQ_W-1:0]]   <= ss_disp_st_id_c[d];
            st_ss = st_ss + {{VELA_SQ_W{1'b0}}, 1'b1};
          end
        end
      end

      if (ss_viol_train_c && !flush_i && (ssit_clr_cnt_q != 16'hFFFF)) begin
        logic [7:0]           v_st_pc, v_ld_pc;
        logic                 st_v, ld_v;
        logic [SS_SSID_W-1:0] st_id, ld_id;
        v_st_pc = sq_pc_idx_q[issue_i.sq_idx];
        v_ld_pc = lq_pc_idx_q[st_viol_lq_idx_c];
        st_v    = ssit_v_q[v_st_pc];
        ld_v    = ssit_v_q[v_ld_pc];
        st_id   = ssit_id_q[v_st_pc];
        ld_id   = ssit_id_q[v_ld_pc];
        if (!st_v && !ld_v) begin
          ssit_id_q[v_st_pc] <= ssit_alloc_q;
          ssit_id_q[v_ld_pc] <= ssit_alloc_q;
        end else if (!st_v) begin
          ssit_id_q[v_st_pc] <= ld_id;
        end else if (!ld_v) begin
          ssit_id_q[v_ld_pc] <= st_id;
        end else if (st_id < ld_id) begin
          ssit_id_q[v_ld_pc] <= st_id;
        end else if (ld_id < st_id) begin
          ssit_id_q[v_st_pc] <= ld_id;
        end
      end
    end
  end

  // Dedicated STD-only Channel (M17D1): zero AGU0/AGU1/CDB contention
  logic                        std_killed_now_c;
  logic                        std_fire_c;
  logic [63:0]                 std_wdata_c;
  logic                        std_done_valid_q;
  logic [VELA_ROB_W-1:0]         std_done_rob_idx_q;
  logic [VELA_BR_MASK_W-1:0]     std_done_bmask_q;

  assign std_killed_now_c   = br_redir_i.valid && br_redir_i.mispred &&
                              ((mem_std_i.br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}});
  assign std_fire_c         = CFG_STA_STD_SPLIT && mem_std_i.valid && !flush_i && !std_killed_now_c;
  assign std_wdata_c        = mem_std_i.store_val << {sq_pay_q[mem_std_i.sq_idx].ea_off, 3'b000};
  assign std_done_valid_o   = std_done_valid_q && !flush_i &&
                              !(br_redir_i.valid && br_redir_i.mispred &&
                                ((std_done_bmask_q & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}));
  assign std_done_rob_idx_o = std_done_rob_idx_q;

  // --------------------------------------------------------------------------
  // 8. Sequential Control & State Updates (Resettable Control Only)
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sq_valid_q          <= {VELA_SQ_ENTRIES{1'b0}};
      sq_addr_v_q         <= {VELA_SQ_ENTRIES{1'b0}};
      sq_data_v_q         <= {VELA_SQ_ENTRIES{1'b0}};
      sq_comm_q           <= {VELA_SQ_ENTRIES{1'b0}};
      sq_head_q           <= {(VELA_SQ_W+1){1'b0}};
      sq_tail_q           <= {(VELA_SQ_W+1){1'b0}};
      lq_valid_q          <= {VELA_LQ_ENTRIES{1'b0}};
      lq_issued_q         <= {VELA_LQ_ENTRIES{1'b0}};
      lq_inflight_q       <= {VELA_LQ_ENTRIES{1'b0}};
      lq_killed_q         <= {VELA_LQ_ENTRIES{1'b0}};
      lq_head_q           <= {VELA_LQ_W{1'b0}};
      lq_tail_q           <= {VELA_LQ_W{1'b0}};
      lq_cnt_q            <= {(VELA_LQ_W+1){1'b0}};
      lr_valid_q          <= 1'b0;
      lr_paddr_q          <= {VELA_PADDR_W{1'b0}};
      mdp_cnt_q           <= '0;
      mdp_decay_cnt_q     <= 14'd0;
      pref_valid_q        <= 16'd0;
      pref_conf_q         <= '0;
      pref_pend_valid_q   <= 1'b0;
      ptw_busy_q          <= 1'b0;
      ptw_is_itlb_q       <= 1'b0;
      ptw_dfault_valid_q  <= 1'b0;
      ptw_dfault_guest_q  <= 1'b0;
      ptw_dfault_access_q <= 1'b0;
      amo_st_q            <= AMO_IDLE;
      amo_is_lr_q         <= 1'b0;
      st_drain_busy_q     <= 1'b0;
      sq_drain_ptr_q      <= {(VELA_SQ_W+1){1'b0}};
      sq_done_q           <= {VELA_SQ_ENTRIES{1'b0}};
      st_nb_busy_q        <= {ST_NB_SLOTS{1'b0}};
      st_nb_mmio_q        <= 1'b0;
      imm_wb_valid_q      <= 1'b0;
      imm_wb_bmask_q      <= {VELA_BR_MASK_W{1'b0}};
      imm_wb1_valid_q     <= 1'b0;
      imm_wb1_bmask_q     <= {VELA_BR_MASK_W{1'b0}};
      std_done_valid_q    <= 1'b0;
      std_done_rob_idx_q  <= {VELA_ROB_W{1'b0}};
      std_done_bmask_q    <= {VELA_BR_MASK_W{1'b0}};
      mem_viol_valid_q    <= 1'b0;
      mem_viol_rob_idx_q  <= {VELA_ROB_W{1'b0}};
      cnt_mem_viol_q      <= 32'd0;
      cnt_stlf_fast_q     <= 32'd0;
      cnt_pref_issued_q   <= 32'd0;
      berti_rr_q          <= 1'b0;
      vmem_wait_dc_q      <= 1'b0;
      vmem_off_q          <= 3'd0;
      vmem_we_q           <= 1'b0;
      vmem_va_q           <= 64'd0;
      vmem_fault_rsp_q    <= '0;
    end else begin
      logic [VELA_SQ_W:0]         next_sq_head;
      logic [VELA_SQ_W:0]         next_sq_drain;
      logic [VELA_SQ_W:0]         next_sq_tail;
      logic [VELA_LQ_W-1:0]       next_lq_head;
      logic [VELA_LQ_W-1:0]       next_lq_tail;
      logic [VELA_LQ_W:0]         next_lq_cnt;
      logic [VELA_SQ_ENTRIES-1:0] next_sq_valid;
      logic [VELA_SQ_ENTRIES-1:0] next_sq_addr_v;
      logic [VELA_SQ_ENTRIES-1:0] next_sq_data_v;
      logic [VELA_SQ_ENTRIES-1:0] next_sq_comm;
      logic [VELA_SQ_ENTRIES-1:0] next_sq_done;
      logic [ST_NB_SLOTS-1:0]   next_st_nb_busy;
      logic [VELA_LQ_ENTRIES-1:0] next_lq_valid;
      logic [VELA_LQ_ENTRIES-1:0] next_lq_issued;
      logic [VELA_LQ_ENTRIES-1:0] next_lq_inflight;
      logic [VELA_LQ_ENTRIES-1:0] next_lq_killed;

      next_sq_head     = sq_head_q;
      next_sq_drain    = sq_drain_ptr_q;
      next_sq_tail     = sq_tail_q;
      next_lq_head     = lq_head_q;
      next_lq_tail     = lq_tail_q;
      next_lq_cnt      = lq_cnt_q;
      next_sq_valid    = sq_valid_q;
      next_sq_addr_v   = sq_addr_v_q;
      next_sq_data_v   = sq_data_v_q;
      next_sq_comm     = sq_comm_q;
      next_sq_done     = sq_done_q;
      next_st_nb_busy  = st_nb_busy_q;
      next_lq_valid    = lq_valid_q;
      next_lq_issued   = lq_issued_q;
      next_lq_inflight = lq_inflight_q;
      next_lq_killed   = lq_killed_q;

      mem_viol_valid_q <= 1'b0;
      std_done_valid_q <= 1'b0;
      vmem_fault_rsp_q <= '0;

      // Clear imm_wb / imm_wb1 if emitted or squashed; clear resolved non-mispred branch bit before Step 6
      if (imm_wb_emitted_c || imm_wb_killed_now_c) begin
        imm_wb_valid_q <= 1'b0;
      end else if (br_redir_i.valid && !br_redir_i.mispred) begin
        imm_wb_bmask_q <= imm_wb_bmask_q & ~br_redir_i.clear_mask;
      end
      if (imm_wb1_emitted_c || imm_wb1_killed_now_c) begin
        imm_wb1_valid_q <= 1'b0;
      end else if (br_redir_i.valid && !br_redir_i.mispred) begin
        imm_wb1_bmask_q <= imm_wb1_bmask_q & ~br_redir_i.clear_mask;
      end

      // Periodic MDP saturation decay (every 16,384 cycles) so transient aliases don't stick forever
      mdp_decay_cnt_q <= mdp_decay_cnt_q + 14'd1;
      if (mdp_decay_cnt_q == 14'h3FFF) begin
        for (int m = 0; m < 256; m++) begin
          if (mdp_cnt_q[m] != 2'd0) mdp_cnt_q[m] <= mdp_cnt_q[m] - 2'd1;
        end
      end
      // Train MDP on ROB-head Memory-Order Violation replay (1-strike fast-learn: jump immediately
      // to saturated 2'b11 = Wait on first violation so tight aliasing loops never pay repeat flushes!)
      if (CFG_MEM_SPEC_LD && mem_replay_i) begin
        logic [7:0] midx;
        midx = mem_replay_pc_i[9:2];
        mdp_cnt_q[midx] <= 2'b11;
      end

      // PTW state tracking
      if (flush_i) begin
        ptw_busy_q         <= 1'b0;
        ptw_dfault_valid_q <= 1'b0;
      end else begin
        if (ptw_req_c.valid && ptw_req_ready) begin
          ptw_busy_q    <= 1'b1;
          ptw_is_itlb_q <= !ptw_req_c.is_data;
        end
        if (ptw_rsp.valid) begin
          ptw_busy_q <= 1'b0;
          if (!ptw_is_itlb_q && (ptw_rsp.fault || ptw_rsp.guest_fault || ptw_rsp.access_fault)) begin
            ptw_dfault_valid_q  <= 1'b1;
            ptw_dfault_guest_q  <= ptw_rsp.guest_fault;
            ptw_dfault_access_q <= ptw_rsp.access_fault;
          end
        end
        if ((br_redir_i.valid && br_redir_i.mispred) ||
            (issue_can_fire_c  && dtlb_has_latched_fault_c) ||
            (issue1_can_fire_c && dtlb1_has_latched_fault_c) ||
            (vmem_can_fire_c   && dtlb_has_latched_fault_c)) begin
          ptw_dfault_valid_q <= 1'b0;
        end
      end

      /* verilator lint_off BLKSEQ */
      // 1. Mark committed stores from ROB head (up to VELA_COMMIT_W/cycle, always applies even on flush)
      if (commit_store_i) begin
        for (int k = 0; k < VELA_COMMIT_W; k++) begin
          if (k[2:0] < commit_store_cnt_i) begin
            logic [VELA_SQ_W-1:0] cs_idx;
            cs_idx = commit_sq_idx_i + {{(VELA_SQ_W-3){1'b0}}, k[2:0]};
            next_sq_comm[cs_idx] = 1'b1;
          end
        end
      end

      // 2. Retire committed loads from LQ head
      if (commit_load_i && !flush_i) begin
        for (int k = 0; k < VELA_COMMIT_W; k++) begin
          if (k[2:0] < commit_load_cnt_i) begin
            logic [VELA_LQ_W-1:0] rh;
            rh = lq_add(next_lq_head, {{(VELA_LQ_W-3){1'b0}}, k[2:0]});
            next_lq_valid[rh]  = 1'b0;
            next_lq_issued[rh] = 1'b0;
          end
        end
        next_lq_head = lq_add(next_lq_head, {{(VELA_LQ_W-3){1'b0}}, commit_load_cnt_i});
        if (next_lq_cnt >= {{(VELA_LQ_W-2){1'b0}}, commit_load_cnt_i}) begin
          next_lq_cnt = next_lq_cnt - {{(VELA_LQ_W-2){1'b0}}, commit_load_cnt_i};
        end else begin
          next_lq_cnt = {(VELA_LQ_W+1){1'b0}};
        end
      end

      // 3. Process D$ response completions (Port 0 + Port 1 parallel hits)
      if (dc_rsp_valid) begin
        if (CFG_NONBLOCK_ST_DRAIN && st_nb_rsp_hit_c) begin
          next_st_nb_busy[st_nb_rsp_slot_c]          = 1'b0;
          next_sq_done[st_nb_sq_idx_q[st_nb_rsp_slot_c]] = 1'b1;
          st_nb_mmio_q <= 1'b0;
        end else if (!CFG_NONBLOCK_ST_DRAIN && (dc_rsp_tag == TAG_ST_DRAIN)) begin
          st_drain_busy_q <= 1'b0;
          next_sq_valid[sq_head_q[VELA_SQ_W-1:0]] = 1'b0;
          next_sq_comm[sq_head_q[VELA_SQ_W-1:0]]  = 1'b0;
          next_sq_head = next_sq_head + {{VELA_SQ_W{1'b0}}, 1'b1};
        end else if (dc_rsp_tag < VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0]) begin
          next_lq_inflight[dc_rsp_tag[VELA_LQ_W-1:0]] = 1'b0;
          next_lq_killed[dc_rsp_tag[VELA_LQ_W-1:0]]   = 1'b0;
        end else if ((dc_rsp_tag == TAG_LR_LOAD) && (amo_st_q == AMO_WAIT_R)) begin
          amo_st_q <= AMO_IDLE;
        end else if ((dc_rsp_tag == TAG_AMO_RD) && (amo_st_q == AMO_WAIT_R)) begin
          if (dc_rsp_err) amo_st_q <= AMO_IDLE;
          else            amo_st_q <= AMO_SEND_W;
        end else if ((dc_rsp_tag == TAG_AMO_WR) && (amo_st_q == AMO_WAIT_W)) begin
          amo_st_q <= AMO_IDLE;
        end else if (dc_rsp_tag == TAG_VPU) begin
          vmem_wait_dc_q <= 1'b0;
        end
      end
      if (dc_rsp1_valid && (dc_rsp1_tag < VELA_LQ_ENTRIES[VELA_DC_TAG_W-1:0])) begin
        next_lq_inflight[dc_rsp1_tag[VELA_LQ_W-1:0]] = 1'b0;
        next_lq_killed[dc_rsp1_tag[VELA_LQ_W-1:0]]   = 1'b0;
      end

      // 4. Global Flush vs Branch Squash & Rename Allocation
      if (flush_i) begin
        logic [VELA_SQ_W:0] keep_tail;
        logic [VELA_SQ_W:0] cur_used;
        keep_tail = next_sq_head;
        cur_used  = next_sq_tail - next_sq_head;
        for (int off = 0; off < VELA_SQ_ENTRIES; off++) begin
          if (off[VELA_SQ_W:0] < cur_used) begin
            logic [VELA_SQ_W:0] p;
            p = next_sq_head + off[VELA_SQ_W:0];
            if (next_sq_comm[p[VELA_SQ_W-1:0]]) begin
              keep_tail = p + {{VELA_SQ_W{1'b0}}, 1'b1};
            end else begin
              next_sq_valid[p[VELA_SQ_W-1:0]] = 1'b0;
            end
          end
        end
        next_sq_tail     = keep_tail;
        next_lq_valid    = {VELA_LQ_ENTRIES{1'b0}};
        next_lq_issued   = {VELA_LQ_ENTRIES{1'b0}};
        next_lq_inflight = {VELA_LQ_ENTRIES{1'b0}}; // u_dcache flushes all read MSHRs on flush_i!
        next_lq_killed   = {VELA_LQ_ENTRIES{1'b0}};
        next_lq_head     = {VELA_LQ_W{1'b0}};
        next_lq_tail     = {VELA_LQ_W{1'b0}};
        next_lq_cnt      = {(VELA_LQ_W+1){1'b0}};
        lr_valid_q      <= 1'b0;
        amo_st_q        <= AMO_IDLE;
        vmem_wait_dc_q  <= 1'b0;
        pref_pend_valid_q <= 1'b0;
      end else begin
        // Branch resolution squash on SQ & LQ
        if (br_redir_i.valid && br_redir_i.mispred) begin
          logic [VELA_SQ_W:0]   keep_sq_tail;
          logic [VELA_SQ_W:0]   cur_sq_used;
          logic [VELA_LQ_W-1:0] keep_lq_tail;
          logic [VELA_LQ_W:0]   keep_lq_cnt;

          keep_sq_tail = next_sq_head;
          cur_sq_used  = next_sq_tail - next_sq_head;
          for (int off = 0; off < VELA_SQ_ENTRIES; off++) begin
            if (off[VELA_SQ_W:0] < cur_sq_used) begin
              logic [VELA_SQ_W:0] p;
              p = next_sq_head + off[VELA_SQ_W:0];
              if ((sq_pay_q[p[VELA_SQ_W-1:0]].br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}) begin
                next_sq_valid[p[VELA_SQ_W-1:0]] = 1'b0;
              end else begin
                keep_sq_tail = p + {{VELA_SQ_W{1'b0}}, 1'b1};
              end
            end
          end
          next_sq_tail = keep_sq_tail;

          keep_lq_tail = next_lq_head;
          keep_lq_cnt  = {(VELA_LQ_W+1){1'b0}};
          for (int off = 0; off < VELA_LQ_ENTRIES; off++) begin
            if ({1'b0, off[VELA_LQ_W-1:0]} < next_lq_cnt) begin
              logic [VELA_LQ_W-1:0] lp;
              lp = lq_add(next_lq_head, off[VELA_LQ_W-1:0]);
              if ((lq_pay_q[lp].br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}) begin
                next_lq_valid[lp]  = 1'b0;
                next_lq_issued[lp] = 1'b0;
                if (next_lq_inflight[lp]) begin
                  next_lq_killed[lp] = 1'b1;
                end
              end else begin
                keep_lq_tail = lq_add(lp, {{(VELA_LQ_W-1){1'b0}}, 1'b1});
                keep_lq_cnt  = {1'b0, off[VELA_LQ_W-1:0]} + {{VELA_LQ_W{1'b0}}, 1'b1};
              end
            end
          end
          next_lq_tail = keep_lq_tail;
          next_lq_cnt  = keep_lq_cnt;
        end else begin
          // Rename allocation into LQ & SQ
          for (int d = 0; d < VELA_DISPATCH_W; d++) begin
            if (alloc_i[d].valid && alloc_i[d].is_load) begin
              logic [VELA_LQ_W-1:0] li;
              li = next_lq_tail;
              next_lq_valid[li]  = 1'b1;
              next_lq_issued[li] = 1'b0;
              next_lq_tail       = lq_add(next_lq_tail, {{(VELA_LQ_W-1){1'b0}}, 1'b1});
              next_lq_cnt        = next_lq_cnt + {{VELA_LQ_W{1'b0}}, 1'b1};
            end
            if (alloc_i[d].valid && alloc_i[d].is_store) begin
              logic [VELA_SQ_W-1:0] si;
              si = next_sq_tail[VELA_SQ_W-1:0];
              next_sq_valid[si]  = 1'b1;
              next_sq_addr_v[si] = 1'b0;
              next_sq_data_v[si] = 1'b0;
              next_sq_comm[si]   = 1'b0;
              next_sq_done[si]   = 1'b0;
              next_sq_tail       = next_sq_tail + {{VELA_SQ_W{1'b0}}, 1'b1};
            end
          end
        end

        // 5. Launch D$ actions
        if (dc_send_amo_w_c) begin
          amo_st_q <= AMO_WAIT_W;
        end else if (dc_send_st_drain_c) begin
          if (CFG_NONBLOCK_ST_DRAIN) begin
            next_st_nb_busy[st_nb_alloc_slot_c] = 1'b1;
            next_sq_drain = next_sq_drain + {{VELA_SQ_W{1'b0}}, 1'b1};
            if (st_nb_is_mmio_c) begin
              st_nb_mmio_q <= 1'b1;
            end
          end else begin
            st_drain_busy_q <= 1'b1;
          end
          lr_valid_q <= 1'b0;
        end else if (vmem_send_dc_c) begin
          vmem_wait_dc_q <= 1'b1;
          vmem_off_q     <= vmem_req_i.vaddr[2:0];
          vmem_we_q      <= vmem_req_i.we;
          vmem_va_q      <= vmem_req_i.vaddr;
          if (vmem_req_i.we) begin
            lr_valid_q <= 1'b0;
            if (st_viol_found_c) begin
              mem_viol_valid_q   <= 1'b1;
              mem_viol_rob_idx_q <= st_viol_rob_idx_c;
              cnt_mem_viol_q     <= cnt_mem_viol_q + 32'd1;
            end
          end
        end else if (dc_send_pref_c) begin
          pref_pend_valid_q <= 1'b0;
          cnt_pref_issued_q <= cnt_pref_issued_q + 32'd1;
        end

        if (CFG_BERTI_V7 && berti_ld0_tr_c && berti_ld1_tr_c) begin
          berti_rr_q <= ~berti_rr_q;
        end

        // 5b. Vector LSU immediate translation fault response
        if (vmem_can_fire_c && trans_fault_c) begin
          vmem_fault_rsp_q.valid     <= 1'b1;
          vmem_fault_rsp_q.exc_valid <= 1'b1;
          vmem_fault_rsp_q.exc_code  <= trans_exc_code_c;
          vmem_fault_rsp_q.exc_tval  <= ea_c;
          vmem_fault_rsp_q.exc_tval2 <= {{(VELA_XLEN - (VELA_GPA_W - 2)){1'b0}}, trans_exc_tval2_c};
        end

        // 6. Demand Issue Handling
        if (issue_can_fire_c) begin
          if (issue_is_sta_only_c && !trans_fault_c) begin
            next_sq_addr_v[issue_i.sq_idx] = 1'b1;
            if (st_viol_found_c) begin
              mem_viol_valid_q   <= 1'b1;
              mem_viol_rob_idx_q <= st_viol_rob_idx_c;
              cnt_mem_viol_q     <= cnt_mem_viol_q + 32'd1;
            end
          end else if (trans_fault_c) begin
            if (issue_is_sta_only_c) begin
              next_sq_addr_v[issue_i.sq_idx] = 1'b1;
            end
            imm_wb_valid_q <= 1'b1;
            imm_wb_bmask_q <= br_redir_i.valid
                              ? (issue_i.br_dep_mask & ~br_redir_i.clear_mask)
                              : issue_i.br_dep_mask;
          end else if (issue_is_std_only_c) begin
            next_sq_data_v[issue_i.sq_idx] = 1'b1;
            imm_wb_valid_q <= 1'b1;
            imm_wb_bmask_q <= br_redir_i.valid
                              ? (issue_i.br_dep_mask & ~br_redir_i.clear_mask)
                              : issue_i.br_dep_mask;
          end else if (issue_is_normal_st) begin
            next_sq_addr_v[issue_i.sq_idx] = 1'b1;
            next_sq_data_v[issue_i.sq_idx] = 1'b1;
            imm_wb_valid_q <= 1'b1;
            imm_wb_bmask_q <= br_redir_i.valid
                              ? (issue_i.br_dep_mask & ~br_redir_i.clear_mask)
                              : issue_i.br_dep_mask;
            if (st_viol_found_c) begin
              mem_viol_valid_q   <= 1'b1;
              mem_viol_rob_idx_q <= st_viol_rob_idx_c;
              cnt_mem_viol_q     <= cnt_mem_viol_q + 32'd1;
            end
          end else if (issue_is_normal_ld) begin
            next_lq_issued[issue_i.lq_idx] = 1'b1;
            if (stlf_full_hit_c) begin
              imm_wb_valid_q  <= 1'b1;
              imm_wb_bmask_q  <= br_redir_i.valid
                                 ? (issue_i.br_dep_mask & ~br_redir_i.clear_mask)
                                 : issue_i.br_dep_mask;
              cnt_stlf_fast_q <= cnt_stlf_fast_q + 32'd1;
            end else if (dc_send_demand_c) begin
              next_lq_inflight[issue_i.lq_idx] = 1'b1;
              next_lq_killed[issue_i.lq_idx]   = 1'b0;
            end

            // Train 16-entry PC-indexed Hardware Stride Prefetcher (cacheable RAM only)
            // Legacy 16-entry stride prefetcher (active only when CFG_L1D_BERTI == 0)
            if (CFG_DCACHE_PREF && !CFG_L1D_BERTI && is_addr_ram(trans_paddr_c)) begin
              logic [3:0] pidx;
              logic signed [VELA_PADDR_W:0] diff_s;
              logic signed [11:0]         cur_stride;
              logic                       stride_small;
              pidx         = issue_pc_i[5:2];
              diff_s       = $signed({1'b0, trans_paddr_c}) - $signed({1'b0, pref_last_pa_q[pidx]});
              cur_stride   = diff_s[11:0];
              stride_small = (diff_s >= -41'sd1024) && (diff_s <= 41'sd1024) && (diff_s != 41'sd0);

              if (pref_valid_q[pidx] && stride_small && (cur_stride == pref_stride_q[pidx])) begin
                if (pref_conf_q[pidx] != 2'b11) begin
                  pref_conf_q[pidx] <= pref_conf_q[pidx] + 2'd1;
                end
                if (pref_conf_q[pidx] >= 2'd1) begin
                  logic [VELA_PADDR_W-1:0] nxt_pa;
                  nxt_pa = trans_paddr_c + {{(VELA_PADDR_W-12){cur_stride[11]}}, cur_stride};
                  // Stay within same 4 KiB page (zero TLB violation) and cacheable RAM, different cache line
                  if ((nxt_pa[VELA_PADDR_W-1:12] == trans_paddr_c[VELA_PADDR_W-1:12]) &&
                      (nxt_pa[11:6] != trans_paddr_c[11:6]) && is_addr_ram(nxt_pa)) begin
                    pref_pend_valid_q <= 1'b1;
                  end
                end
              end else begin
                pref_valid_q[pidx] <= 1'b1;
                pref_conf_q[pidx]  <= 2'd0;
              end
            end
          end else if (issue_is_lr && dc_send_demand_c) begin
            lr_valid_q  <= 1'b1;
            lr_paddr_q  <= trans_paddr_c;
            amo_st_q    <= AMO_WAIT_R;
            amo_is_lr_q <= 1'b1;
          end else if (issue_is_sc) begin
            next_sq_valid[issue_i.sq_idx]  = 1'b0;
            next_sq_addr_v[issue_i.sq_idx] = 1'b1;
            next_sq_data_v[issue_i.sq_idx] = 1'b1;
            lr_valid_q <= 1'b0;
            if (lr_valid_q && (lr_paddr_q == trans_paddr_c) && dc_send_demand_c) begin
              amo_st_q    <= AMO_WAIT_W;
              amo_is_lr_q <= 1'b0;
              if (st_viol_found_c) begin
                mem_viol_valid_q   <= 1'b1;
                mem_viol_rob_idx_q <= st_viol_rob_idx_c;
                cnt_mem_viol_q     <= cnt_mem_viol_q + 32'd1;
              end
            end else begin
              imm_wb_valid_q <= 1'b1;
              imm_wb_bmask_q <= {VELA_BR_MASK_W{1'b0}};
            end
          end else if (issue_is_amo && dc_send_demand_c) begin
            next_sq_valid[issue_i.sq_idx]  = 1'b0;
            next_sq_addr_v[issue_i.sq_idx] = 1'b1;
            next_sq_data_v[issue_i.sq_idx] = 1'b1;
            lr_valid_q  <= 1'b0;
            amo_st_q    <= AMO_WAIT_R;
            amo_is_lr_q <= 1'b0;
            if (st_viol_found_c) begin
              mem_viol_valid_q   <= 1'b1;
              mem_viol_rob_idx_q <= st_viol_rob_idx_c;
              cnt_mem_viol_q     <= cnt_mem_viol_q + 32'd1;
            end
          end
        end
        // 6b. Port 1 (AGU1 Load-Only) Concurrent Demand Issue Handling
        if (issue1_can_fire_c) begin
          if (trans1_fault_c) begin
            imm_wb1_valid_q <= 1'b1;
            imm_wb1_bmask_q <= br_redir_i.valid
                               ? (issue1_i.br_dep_mask & ~br_redir_i.clear_mask)
                               : issue1_i.br_dep_mask;
          end else begin
            next_lq_issued[issue1_i.lq_idx] = 1'b1;
            if (stlf1_full_hit_c) begin
              imm_wb1_valid_q <= 1'b1;
              imm_wb1_bmask_q <= br_redir_i.valid
                                 ? (issue1_i.br_dep_mask & ~br_redir_i.clear_mask)
                                 : issue1_i.br_dep_mask;
              if (!(issue_can_fire_c && issue_is_normal_ld && !trans_fault_c && stlf_full_hit_c)) begin
                cnt_stlf_fast_q <= cnt_stlf_fast_q + 32'd1;
              end else begin
                cnt_stlf_fast_q <= cnt_stlf_fast_q + 32'd2;
              end
            end else if (dc_send_demand1_c || dc_send_p1_mmio_c) begin
              next_lq_inflight[issue1_i.lq_idx] = 1'b1;
              next_lq_killed[issue1_i.lq_idx]   = 1'b0;
            end

            // Train legacy Stride Prefetcher from Port 1 when CFG_L1D_BERTI == 0
            if (CFG_DCACHE_PREF && !CFG_L1D_BERTI && is_addr_ram(trans1_paddr_c) &&
                !(issue_can_fire_c && !trans_fault_c && issue_is_normal_ld && is_addr_ram(trans_paddr_c))) begin
              logic [3:0] pidx1;
              logic signed [VELA_PADDR_W:0] diff1_s;
              logic signed [11:0]         cur1_stride;
              logic                       stride1_small;
              pidx1         = issue1_pc_i[5:2];
              diff1_s       = $signed({1'b0, trans1_paddr_c}) - $signed({1'b0, pref_last_pa_q[pidx1]});
              cur1_stride   = diff1_s[11:0];
              stride1_small = (diff1_s >= -41'sd1024) && (diff1_s <= 41'sd1024) && (diff1_s != 41'sd0);
              if (pref_valid_q[pidx1] && stride1_small && (cur1_stride == pref_stride_q[pidx1])) begin
                if (pref_conf_q[pidx1] != 2'b11) begin
                  pref_conf_q[pidx1] <= pref_conf_q[pidx1] + 2'd1;
                end
                if (pref_conf_q[pidx1] >= 2'd1) begin
                  logic [VELA_PADDR_W-1:0] nxt1_pa;
                  nxt1_pa = trans1_paddr_c + {{(VELA_PADDR_W-12){cur1_stride[11]}}, cur1_stride};
                  if ((nxt1_pa[VELA_PADDR_W-1:12] == trans1_paddr_c[VELA_PADDR_W-1:12]) &&
                      (nxt1_pa[11:6] != trans1_paddr_c[11:6]) && is_addr_ram(nxt1_pa)) begin
                    pref_pend_valid_q <= 1'b1;
                  end
                end
              end else begin
                pref_valid_q[pidx1] <= 1'b1;
                pref_conf_q[pidx1]  <= 2'd0;
              end
            end
          end
        end
        // 6c. Dedicated STD-only Channel (M17D1: zero AGU0/AGU1/CDB contention)
        if (std_fire_c && !sq_pay_q[mem_std_i.sq_idx].fault) begin
          next_sq_data_v[mem_std_i.sq_idx] = 1'b1;
          std_done_valid_q                 <= 1'b1;
          std_done_rob_idx_q               <= mem_std_i.rob_idx;
          std_done_bmask_q                 <= br_redir_i.valid
                                              ? (mem_std_i.br_dep_mask & ~br_redir_i.clear_mask)
                                              : mem_std_i.br_dep_mask;
        end
      end

      // (imm_wb_bmask_q resolved-branch clearing is performed above Step 6 so new issues always win)

      // Advance sq_drain past already-cleared SC/AMO slots & reclaim up to 4 completed entries from sq_head
      if (CFG_NONBLOCK_ST_DRAIN) begin
        if ((next_sq_drain != next_sq_tail) &&
            !next_sq_valid[next_sq_drain[VELA_SQ_W-1:0]] &&
            next_sq_comm[next_sq_drain[VELA_SQ_W-1:0]]) begin
          next_sq_done[next_sq_drain[VELA_SQ_W-1:0]] = 1'b1;
          next_sq_drain = next_sq_drain + {{VELA_SQ_W{1'b0}}, 1'b1};
        end
        for (int r = 0; r < 4; r++) begin
          if ((next_sq_head != next_sq_drain) && next_sq_done[next_sq_head[VELA_SQ_W-1:0]]) begin
            next_sq_valid[next_sq_head[VELA_SQ_W-1:0]] = 1'b0;
            next_sq_comm[next_sq_head[VELA_SQ_W-1:0]]  = 1'b0;
            next_sq_done[next_sq_head[VELA_SQ_W-1:0]]  = 1'b0;
            next_sq_head = next_sq_head + {{VELA_SQ_W{1'b0}}, 1'b1};
          end
        end
      end else if (!st_drain_busy_q && (sq_head_q != sq_tail_q) &&
                   !next_sq_valid[sq_head_q[VELA_SQ_W-1:0]] &&
                   next_sq_comm[sq_head_q[VELA_SQ_W-1:0]]) begin
        next_sq_comm[sq_head_q[VELA_SQ_W-1:0]] = 1'b0;
        next_sq_head = next_sq_head + {{VELA_SQ_W{1'b0}}, 1'b1};
      end

      /* verilator lint_on BLKSEQ */
      sq_valid_q     <= next_sq_valid;
      sq_addr_v_q    <= next_sq_addr_v;
      sq_data_v_q    <= next_sq_data_v;
      sq_comm_q      <= next_sq_comm;
      sq_done_q      <= next_sq_done;
      sq_head_q      <= next_sq_head;
      sq_drain_ptr_q <= next_sq_drain;
      sq_tail_q      <= next_sq_tail;
      st_nb_busy_q   <= next_st_nb_busy;
      lq_valid_q    <= next_lq_valid;
      lq_issued_q   <= next_lq_issued;
      lq_inflight_q <= next_lq_inflight;
      lq_killed_q   <= next_lq_killed;
      lq_head_q     <= next_lq_head;
      lq_tail_q     <= next_lq_tail;
      lq_cnt_q      <= next_lq_cnt;
    end
  end

  // --------------------------------------------------------------------------
  // 9. Unreset Payload Arrays (Clean compact DFF Mapping, Zero tooling Async Warnings)
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i) begin
    // PTW metadata capture
    if (ptw_req_c.valid && ptw_req_ready && !flush_i) begin
      ptw_v_mode_q  <= ptw_req_c.v_mode;
      ptw_s1_bare_q <= ptw_req_c.s1_bare;
      ptw_s2_bare_q <= ptw_req_c.s2_bare;
      ptw_vmid_q    <= ptw_req_c.is_data ? cur_vmid_c : itlb_miss_vmid_i;
      ptw_vpn_q     <= ptw_req_c.vaddr[VELA_GPA_W-1:12];
      ptw_asid_q    <= ptw_req_c.is_data ? (arb_sel_dtlb1_c ? cur1_asid_c : cur_asid_c) : itlb_miss_asid_i;
      ptw_rob_q     <= arb_sel_dtlb1_c ? issue1_i.rob_idx : (vmem_active_c ? rob_head_i : issue_i.rob_idx);
      ptw_va_q      <= ptw_req_c.is_data ? (arb_sel_dtlb1_c ? ea1_c : ea_c) : itlb_miss_vaddr_i;
    end
    if (ptw_rsp.valid && !ptw_is_itlb_q && (ptw_rsp.fault || ptw_rsp.guest_fault || ptw_rsp.access_fault)) begin
      ptw_dfault_rob_q <= ptw_rob_q;
      ptw_dfault_va_q  <= ptw_va_q;
      ptw_dfault_gpa_q <= ptw_rsp.fault_gpa;
    end

    // Clear resolved branch mask bits in SQ & LQ payloads (Dual-BRU clear_mask safe)
    if (br_redir_i.valid && (br_redir_i.clear_mask != {VELA_BR_MASK_W{1'b0}})) begin
      for (int i = 0; i < VELA_SQ_ENTRIES; i++) begin
        sq_pay_q[i].br_dep_mask <= sq_pay_q[i].br_dep_mask & ~br_redir_i.clear_mask;
      end
      for (int i = 0; i < VELA_LQ_ENTRIES; i++) begin
        lq_pay_q[i].br_dep_mask <= lq_pay_q[i].br_dep_mask & ~br_redir_i.clear_mask;
      end
    end

    // Rename allocation payload (branch mask capture)
    if (!flush_i && !(br_redir_i.valid && br_redir_i.mispred)) begin
      logic [VELA_LQ_W-1:0] lt_p;
      logic [VELA_SQ_W:0]   st_p;
      lt_p = lq_tail_q;
      st_p = sq_tail_q;
      for (int d = 0; d < VELA_DISPATCH_W; d++) begin
        if (alloc_i[d].valid && alloc_i[d].is_load) begin
          lq_pay_q[lt_p].br_dep_mask <= alloc_i[d].br_dep_mask;
          lq_pay_q[lt_p].rob_idx     <= alloc_i[d].rob_idx;
          lt_p = lq_add(lt_p, {{(VELA_LQ_W-1){1'b0}}, 1'b1});
        end
        if (alloc_i[d].valid && alloc_i[d].is_store) begin
          sq_pay_q[st_p[VELA_SQ_W-1:0]].br_dep_mask <= alloc_i[d].br_dep_mask;
          st_p = st_p + {{VELA_SQ_W{1'b0}}, 1'b1};
        end
      end
    end

    // Demand issue payload writes
    if (issue_can_fire_c) begin
      if (issue_is_sta_only_c && !trans_fault_c) begin
        sq_pay_q[issue_i.sq_idx].paddr     <= {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        sq_pay_q[issue_i.sq_idx].va_color  <= ea_c[12];
        sq_pay_q[issue_i.sq_idx].ea_off    <= ea_c[2:0];
        sq_pay_q[issue_i.sq_idx].wstrb     <= st_wstrb_c;
        sq_pay_q[issue_i.sq_idx].fault     <= 1'b0;
        sq_pay_q[issue_i.sq_idx].exc_code  <= EXC_NONE;
        sq_pay_q[issue_i.sq_idx].exc_tval  <= {VELA_XLEN{1'b0}};
        sq_pay_q[issue_i.sq_idx].exc_tval2 <= {(VELA_GPA_W-2){1'b0}};
      end else if (trans_fault_c) begin
        if (issue_is_sta_only_c) begin
          sq_pay_q[issue_i.sq_idx].fault   <= 1'b1;
        end
        imm_wb_q           <= '0;
        imm_wb_q.valid     <= 1'b1;
        imm_wb_q.rob_idx   <= issue_i.rob_idx;
        imm_wb_q.exc_valid <= 1'b1;
        imm_wb_q.exc_code  <= trans_exc_code_c;
        imm_wb_q.exc_tval  <= ea_c;
        imm_wb_q.exc_tval2 <= {{(VELA_XLEN - (VELA_GPA_W - 2)){1'b0}}, trans_exc_tval2_c};
      end else if (issue_is_std_only_c) begin
        sq_pay_q[issue_i.sq_idx].wdata <= st_wdata_c;
        imm_wb_q           <= '0;
        imm_wb_q.valid     <= 1'b1;
        imm_wb_q.rob_idx   <= issue_i.rob_idx;
        imm_wb_q.exc_valid <= sq_pay_q[issue_i.sq_idx].fault;
        imm_wb_q.exc_code  <= sq_pay_q[issue_i.sq_idx].exc_code;
        imm_wb_q.exc_tval  <= sq_pay_q[issue_i.sq_idx].exc_tval;
        imm_wb_q.exc_tval2 <= {{(VELA_XLEN - (VELA_GPA_W - 2)){1'b0}}, sq_pay_q[issue_i.sq_idx].exc_tval2};
      end else if (issue_is_normal_st) begin
        sq_pay_q[issue_i.sq_idx].paddr     <= {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        sq_pay_q[issue_i.sq_idx].va_color  <= ea_c[12];
        sq_pay_q[issue_i.sq_idx].ea_off    <= ea_c[2:0];
        sq_pay_q[issue_i.sq_idx].wdata     <= st_wdata_c;
        sq_pay_q[issue_i.sq_idx].wstrb     <= st_wstrb_c;
        sq_pay_q[issue_i.sq_idx].fault     <= 1'b0;
        sq_pay_q[issue_i.sq_idx].exc_code  <= EXC_NONE;
        sq_pay_q[issue_i.sq_idx].exc_tval  <= {VELA_XLEN{1'b0}};
        sq_pay_q[issue_i.sq_idx].exc_tval2 <= {(VELA_GPA_W-2){1'b0}};
        imm_wb_q         <= '0;
        imm_wb_q.valid   <= 1'b1;
        imm_wb_q.rob_idx <= issue_i.rob_idx;
      end else if (issue_is_normal_ld) begin
        lq_pay_q[issue_i.lq_idx].rob_idx   <= issue_i.rob_idx;
        lq_pay_q[issue_i.lq_idx].arch_rd   <= issue_i.arch_rd;
        lq_pay_q[issue_i.lq_idx].pd        <= issue_i.pd;
        lq_pay_q[issue_i.lq_idx].rd_en     <= issue_i.rd_en;
        lq_pay_q[issue_i.lq_idx].rd_dom    <= issue_i.rd_dom;
        lq_pay_q[issue_i.lq_idx].lsu_op    <= issue_i.lsu_op;
        lq_pay_q[issue_i.lq_idx].is_word32 <= issue_i.is_word32;
        lq_pay_q[issue_i.lq_idx].sq_idx    <= issue_i.sq_idx;
        lq_pay_q[issue_i.lq_idx].ea        <= ea_c;
        lq_pay_q[issue_i.lq_idx].paddr     <= {trans_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        lq_pay_q[issue_i.lq_idx].ld_bmask  <= ld_bmask_c;
        lq_pay_q[issue_i.lq_idx].stlf_mask <= stlf_mask_c;
        lq_pay_q[issue_i.lq_idx].stlf_data <= stlf_data_c;

        if (stlf_full_hit_c) begin
          imm_wb_q         <= '0;
          imm_wb_q.valid   <= 1'b1;
          imm_wb_q.rob_idx <= issue_i.rob_idx;
          imm_wb_q.rd_en   <= issue_i.rd_en;
          imm_wb_q.rd_dom  <= issue_i.rd_dom;
          imm_wb_q.arch_rd <= issue_i.arch_rd;
          imm_wb_q.pd       <= issue_i.pd;
          imm_wb_q.data     <= format_load_data(issue_i.lsu_op, issue_i.is_word32, ea_c[2:0], stlf_data_c);
`ifndef VELA_NO_RVFI
          imm_wb_q.exc_tval <= ea_c;
`endif
        end

        // Legacy stride prefetcher table payload update
        if (CFG_DCACHE_PREF && !CFG_L1D_BERTI && is_addr_ram(trans_paddr_c)) begin
          logic [3:0] pidx;
          logic signed [VELA_PADDR_W:0] diff_s;
          logic signed [11:0]         cur_stride;
          logic                       stride_small;
          pidx         = issue_pc_i[5:2];
          diff_s       = $signed({1'b0, trans_paddr_c}) - $signed({1'b0, pref_last_pa_q[pidx]});
          cur_stride   = diff_s[11:0];
          stride_small = (diff_s >= -41'sd1024) && (diff_s <= 41'sd1024) && (diff_s != 41'sd0);
          pref_last_pa_q[pidx] <= trans_paddr_c;
          if (stride_small) begin
            pref_stride_q[pidx] <= cur_stride;
            if (pref_valid_q[pidx] && (cur_stride == pref_stride_q[pidx]) && (pref_conf_q[pidx] >= 2'd1)) begin
              pref_pend_pa_q <= trans_paddr_c + {{(VELA_PADDR_W-12){cur_stride[11]}}, cur_stride};
            end
          end
        end
      end else if (issue_is_lr || issue_is_amo) begin
        amo_op_q <= issue_i;
        amo_ea_q <= ea_c;
        amo_pa_q <= trans_paddr_c;
      end else if (issue_is_sc) begin
        if (lr_valid_q && (lr_paddr_q == trans_paddr_c)) begin
          amo_op_q      <= issue_i;
          amo_ea_q      <= ea_c;
          amo_pa_q      <= trans_paddr_c;
          amo_old_val_q <= 64'd0; // SC success returns 0
        end else begin
          imm_wb_q         <= '0;
          imm_wb_q.valid   <= 1'b1;
          imm_wb_q.rob_idx <= issue_i.rob_idx;
          imm_wb_q.rd_en   <= issue_i.rd_en;
          imm_wb_q.rd_dom  <= issue_i.rd_dom;
          imm_wb_q.arch_rd <= issue_i.arch_rd;
          imm_wb_q.pd      <= issue_i.pd;
          imm_wb_q.data    <= 64'd1; // SC failure returns 1
        end
      end
    end

    // Port 1 (AGU1 Load-Only) Demand Issue Payload Writes (distinct lq_idx from Port 0!)
    if (issue1_can_fire_c) begin
      if (trans1_fault_c) begin
        imm_wb1_q           <= '0;
        imm_wb1_q.valid     <= 1'b1;
        imm_wb1_q.rob_idx   <= issue1_i.rob_idx;
        imm_wb1_q.exc_valid <= 1'b1;
        imm_wb1_q.exc_code  <= trans1_exc_code_c;
        imm_wb1_q.exc_tval  <= ea1_c;
        imm_wb1_q.exc_tval2 <= {{(VELA_XLEN - (VELA_GPA_W - 2)){1'b0}}, trans1_exc_tval2_c};
      end else begin
        lq_pay_q[issue1_i.lq_idx].rob_idx   <= issue1_i.rob_idx;
        lq_pay_q[issue1_i.lq_idx].arch_rd   <= issue1_i.arch_rd;
        lq_pay_q[issue1_i.lq_idx].pd        <= issue1_i.pd;
        lq_pay_q[issue1_i.lq_idx].rd_en     <= issue1_i.rd_en;
        lq_pay_q[issue1_i.lq_idx].rd_dom    <= issue1_i.rd_dom;
        lq_pay_q[issue1_i.lq_idx].lsu_op    <= issue1_i.lsu_op;
        lq_pay_q[issue1_i.lq_idx].is_word32 <= issue1_i.is_word32;
        lq_pay_q[issue1_i.lq_idx].sq_idx    <= issue1_i.sq_idx;
        lq_pay_q[issue1_i.lq_idx].ea        <= ea1_c;
        lq_pay_q[issue1_i.lq_idx].paddr     <= {trans1_paddr_c[VELA_PADDR_W-1:3], 3'b000};
        lq_pay_q[issue1_i.lq_idx].ld_bmask  <= ld1_bmask_c;
        lq_pay_q[issue1_i.lq_idx].stlf_mask <= stlf1_mask_c;
        lq_pay_q[issue1_i.lq_idx].stlf_data <= stlf1_data_c;

        if (stlf1_full_hit_c) begin
          imm_wb1_q         <= '0;
          imm_wb1_q.valid   <= 1'b1;
          imm_wb1_q.rob_idx <= issue1_i.rob_idx;
          imm_wb1_q.rd_en   <= issue1_i.rd_en;
          imm_wb1_q.rd_dom  <= issue1_i.rd_dom;
          imm_wb1_q.arch_rd <= issue1_i.arch_rd;
          imm_wb1_q.pd       <= issue1_i.pd;
          imm_wb1_q.data     <= format_load_data(issue1_i.lsu_op, issue1_i.is_word32, ea1_c[2:0], stlf1_data_c);
`ifndef VELA_NO_RVFI
          imm_wb1_q.exc_tval <= ea1_c;
`endif
        end

        if (CFG_DCACHE_PREF && !CFG_L1D_BERTI && is_addr_ram(trans1_paddr_c) &&
            !(issue_can_fire_c && !trans_fault_c && issue_is_normal_ld && is_addr_ram(trans_paddr_c))) begin
          logic [3:0] pidx1;
          logic signed [VELA_PADDR_W:0] diff1_s;
          logic signed [11:0]         cur1_stride;
          logic                       stride1_small;
          pidx1         = issue1_pc_i[5:2];
          diff1_s       = $signed({1'b0, trans1_paddr_c}) - $signed({1'b0, pref_last_pa_q[pidx1]});
          cur1_stride   = diff1_s[11:0];
          stride1_small = (diff1_s >= -41'sd1024) && (diff1_s <= 41'sd1024) && (diff1_s != 41'sd0);
          pref_last_pa_q[pidx1] <= trans1_paddr_c;
          if (stride1_small) begin
            pref_stride_q[pidx1] <= cur1_stride;
            if (pref_valid_q[pidx1] && (cur1_stride == pref_stride_q[pidx1]) && (pref_conf_q[pidx1] >= 2'd1)) begin
              pref_pend_pa_q <= trans1_paddr_c + {{(VELA_PADDR_W-12){cur1_stride[11]}}, cur1_stride};
            end
          end
        end
      end
    end

    // Dedicated STD-only payload write (disjoint sq_idx from AGU0 STA-only by construction)
    if (std_fire_c && !sq_pay_q[mem_std_i.sq_idx].fault) begin
      sq_pay_q[mem_std_i.sq_idx].wdata <= std_wdata_c;
    end

    // Capture Non-Blocking Store Drain scoreboard metadata on launch
    if (CFG_NONBLOCK_ST_DRAIN && dc_send_st_drain_c) begin
      st_nb_sq_idx_q[st_nb_alloc_slot_c] <= sq_drain_ptr_q[VELA_SQ_W-1:0];
      st_nb_line_q[st_nb_alloc_slot_c]   <= sq_pay_q[sq_drain_ptr_q[VELA_SQ_W-1:0]].paddr[VELA_PADDR_W-1:VELA_LINE_OFF_W];
    end

    // Capture AMO read result & compute writeback dword
    if (dc_rsp_valid && (dc_rsp_tag == TAG_AMO_RD) && (amo_st_q == AMO_WAIT_R) && !dc_rsp_err) begin
      logic [63:0] old_v, new_v;
      old_v = format_load_data(LSU_AMO, amo_op_q.is_word32, amo_ea_q[2:0], dc_rsp_rdata);
      new_v = compute_amo(amo_op_q.amo_op, amo_op_q.is_word32, old_v, amo_op_q.store_val);
      amo_old_val_q   <= old_v;
      amo_new_wdata_q <= amo_op_q.is_word32 ? ({32'd0, new_v[31:0]} << {amo_ea_q[2:0], 3'b000}) : new_v;
      amo_new_wstrb_q <= amo_op_q.is_word32 ? (8'h0F << amo_ea_q[2:0]) : 8'hFF;
    end
  end

  wire unused_mb2_ok = unused_ea_cout ^ unused_ea1_cout ^ (^br_redir_i) ^ (^trap_flush_i) ^ (^csr_live_i) ^
                       (^issue_pc_i) ^ (^issue1_pc_i) ^ (^issue1_i) ^ (^mem_replay_pc_i) ^ (^itlb_miss_vaddr_i) ^
                       amo_is_lr_q ^ (^amo_op_q) ^ (^pref_pend_pa_q[2:0]) ^ (^dtlb_flags) ^ (^dtlb1_flags) ^
                       (^dtlb_g_flags) ^ (^dtlb1_g_flags) ^ (^ptw_dfault_gpa_q[1:0]) ^
                       (^ptw_rsp) ^ (^amo_pa_q[2:0]) ^ (^st_nb_rsp_diff_c) ^ (^st_nb_busy_cnt_c);
endmodule

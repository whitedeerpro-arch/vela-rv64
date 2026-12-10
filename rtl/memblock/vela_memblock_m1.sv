// SPDX-License-Identifier: MIT
// Vela-RV64 M1 Coherent 64-bit MemBlock (24-LQ / 16-SQ + Byte-Granular 64b STLF + RV64A)
// - Full RV64I Loads/Stores (LB/LH/LW/LD/LBU/LHU/LWU/SB/SH/SW/SD)
// - Full RV64A Atomics (LR/SC/AMO.{W,D}) with reservation set & serialized execution
// - Byte-granular 64-bit Store-to-Load Forwarding (STLF) from older SQ entries
// - 1-cycle speculative branch-mask squash + ROB-head committed store drain
// - Plugs seamlessly into M2 32 KB 8-Way VIPT L1 D$ + Sv39 MMU via clean 64-bit memory port

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_mem_defs.svh"

module vela_memblock_m1 (
  input  logic                                clk_i,
  input  logic                                rst_ni,
  input  logic                                flush_i,
  input  br_redir_t                           br_redir_i,

  // Allocation from Rename (up to VELA_DISPATCH_W lanes)
  input  mem_alloc_t [VELA_DISPATCH_W-1:0]      alloc_i,
  output logic [VELA_LQ_W:0]                    lq_free_o,
  output logic [VELA_LQ_W-1:0]                  lq_tail_o,
  output logic [VELA_SQ_W:0]                    sq_free_o,
  output logic [VELA_SQ_W-1:0]                  sq_tail_o,

  // Issue from IQ_MEM (Port 4: AGU0)
  input  mem_issue_t                          issue_i,
  output logic                                issue_ready_o,

  // ROB Commit / Barrier Handshake
  input  logic                                commit_store_i,
  input  logic [2:0]                          commit_store_cnt_i,
  input  logic [VELA_SQ_W-1:0]                  commit_sq_idx_i,
  input  logic                                commit_load_i,
  input  logic [2:0]                          commit_load_cnt_i,
  output logic                                sq_empty_o,

  // CDB Writeback Channel (Load / Store / AMO completion)
  output cdb_wb_t                             wb_o,

  // Coherent Vector LSU Channel (VPU-128 -> Direct 64-bit Memory Port)
  input  vmem_req_t                           vmem_req_i,
  output logic                                vmem_req_ready_o,
  output vmem_rsp_t                           vmem_rsp_o,

  // 64-bit Data Memory Port (M1 direct RAM/MMIO; M2 L1 D$ + Sv39 MMU)
  output logic                                dmem_req_valid_o,
  output logic                                dmem_req_we_o,
  output logic [VELA_XLEN-1:0]                  dmem_req_addr_o,
  output logic [VELA_XLEN-1:0]                  dmem_req_wdata_o,
  output logic [7:0]                          dmem_req_wstrb_o,
  input  logic                                dmem_rsp_valid_i,
  input  logic [VELA_XLEN-1:0]                  dmem_rsp_rdata_i,
  input  logic                                dmem_rsp_err_i
);
  // --------------------------------------------------------------------------
  // 1. Store Queue (SQ, 16 entries, power-of-2 circular queue)
  // --------------------------------------------------------------------------
  typedef struct packed {
    logic [VELA_XLEN-1:0]      addr;      // 8-byte aligned dword address {va[63:3], 3'b0}
    logic [VELA_XLEN-1:0]      wdata;     // Shifted into 64-bit lane
    logic [7:0]              wstrb;     // Byte write enables
    logic [VELA_BR_MASK_W-1:0] br_dep_mask;
  } sq_entry_t;

  logic [VELA_SQ_ENTRIES-1:0] sq_valid_q;
  logic [VELA_SQ_ENTRIES-1:0] sq_exec_q;
  logic [VELA_SQ_ENTRIES-1:0] sq_comm_q;
  sq_entry_t                sq_q [0:VELA_SQ_ENTRIES-1];
  logic [VELA_SQ_W:0]      sq_head_q;   // Next committed store to drain to D-Mem
  logic [VELA_SQ_W:0]      sq_tail_q;   // Next speculative store to allocate

  // Load Queue occupancy tracker (24 entries)
  logic [VELA_LQ_W-1:0]    lq_tail_q;
  logic [VELA_LQ_W:0]      lq_cnt_q;

  // Reservation set for LR/SC
  logic                  lr_valid_q;
  logic [VELA_XLEN-1:0]    lr_addr_q;

  // Compute SQ free count (reserve 1 sentinel slot to prevent 32-entry older_dist wrap) & sq_empty
  localparam logic [VELA_SQ_W:0] SQ_MAX_USABLE = VELA_SQ_ENTRIES[VELA_SQ_W:0] - {{VELA_SQ_W{1'b0}}, 1'b1};
  logic [VELA_SQ_W:0] sq_used;
  assign sq_used   = sq_tail_q - sq_head_q;
  assign sq_free_o = (sq_used >= SQ_MAX_USABLE) ? {(VELA_SQ_W+1){1'b0}} : (SQ_MAX_USABLE - sq_used);
  assign sq_tail_o = sq_tail_q[VELA_SQ_W-1:0];

  assign lq_free_o = VELA_LQ_ENTRIES[VELA_LQ_W:0] - lq_cnt_q;
  assign lq_tail_o = lq_tail_q;

  // sq_empty_o: no committed stores still draining in SQ
  assign sq_empty_o = ((sq_valid_q & sq_comm_q) == {VELA_SQ_ENTRIES{1'b0}});

  // --------------------------------------------------------------------------
  // 2. Effective Address Computation (64-bit Kogge-Stone Adder) & Alignment Check
  // --------------------------------------------------------------------------
  logic [VELA_XLEN-1:0] imm_sext;
  logic [VELA_XLEN-1:0] ea_c;
  logic               unused_ea_cout;

  assign imm_sext = {{(VELA_XLEN-32){issue_i.imm[31]}}, issue_i.imm};

  vela_prefix_adder #(.WIDTH(VELA_XLEN)) u_agu_add (
    .a_i    (issue_i.base_val),
    .b_i    (imm_sext),
    .cin_i  (1'b0),
    .sum_o  (ea_c),
    .cout_o (unused_ea_cout)
  );

  logic        misaligned_c;
  logic [7:0]  st_wstrb_c;
  logic [63:0] st_wdata_c;
  logic [2:0]  ea_off;
  assign ea_off = ea_c[2:0];

  always_comb begin
    misaligned_c = 1'b0;
    st_wstrb_c   = 8'h00;
    st_wdata_c   = 64'd0;

    case (issue_i.lsu_op)
      LSU_LB, LSU_LBU: misaligned_c = 1'b0;
      LSU_LH, LSU_LHU: misaligned_c = ea_c[0];
      LSU_LW, LSU_LWU, LSU_FLW: misaligned_c = |ea_c[1:0];
      LSU_LD, LSU_FLD:          misaligned_c = |ea_c[2:0];
      LSU_SB: begin
        misaligned_c = 1'b0;
        st_wstrb_c   = 8'h01 << ea_off;
        st_wdata_c   = {56'd0, issue_i.store_val[7:0]} << {ea_off, 3'b000};
      end
      LSU_SH: begin
        misaligned_c = ea_c[0];
        st_wstrb_c   = 8'h03 << ea_off;
        st_wdata_c   = {48'd0, issue_i.store_val[15:0]} << {ea_off, 3'b000};
      end
      LSU_SW, LSU_FSW: begin
        misaligned_c = |ea_c[1:0];
        st_wstrb_c   = 8'h0F << ea_off;
        st_wdata_c   = {32'd0, issue_i.store_val[31:0]} << {ea_off, 3'b000};
      end
      LSU_SD, LSU_FSD: begin
        misaligned_c = |ea_c[2:0];
        st_wstrb_c   = 8'hFF;
        st_wdata_c   = issue_i.store_val;
      end
      LSU_LR, LSU_SC, LSU_AMO: begin
        misaligned_c = issue_i.is_word32 ? (|ea_c[1:0]) : (|ea_c[2:0]);
        st_wstrb_c   = issue_i.is_word32 ? (8'h0F << ea_off) : 8'hFF;
        st_wdata_c   = issue_i.is_word32 ? ({32'd0, issue_i.store_val[31:0]} << {ea_off, 3'b000})
                                         : issue_i.store_val;
      end
      default: misaligned_c = 1'b0;
    endcase
  end

  // --------------------------------------------------------------------------
  // 3. Load STLF / Older-Store Dependency Check
  // --------------------------------------------------------------------------
  // For a Load with sq_idx == S (the SQ tail at the time the Load was renamed),
  // all SQ entries from sq_head_q up to S-1 are strictly older than this Load!
  logic        older_st_unresolved;
  logic [7:0]  stlf_mask_c;
  logic [63:0] stlf_data_c;

  always_comb begin
    logic [VELA_SQ_W:0]   ld_sq_limit;
    logic [VELA_XLEN-1:0] dw_addr;

    older_st_unresolved = 1'b0;
    stlf_mask_c         = 8'h00;
    stlf_data_c         = 64'd0;
    dw_addr             = {ea_c[VELA_XLEN-1:3], 3'b000};

    // Reconstruct wrap bit for issue_i.sq_idx relative to sq_head_q
    if (issue_i.sq_idx >= sq_head_q[VELA_SQ_W-1:0]) begin
      ld_sq_limit = {sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end else begin
      ld_sq_limit = {~sq_head_q[VELA_SQ_W], issue_i.sq_idx};
    end

    // Scan strictly older stores in program order (oldest -> youngest) using wrap-safe modular distance
    begin
      logic [VELA_SQ_W:0] older_dist;
      older_dist = ld_sq_limit - sq_head_q;
      for (int off = 0; off < VELA_SQ_ENTRIES; off++) begin
        if (off[VELA_SQ_W:0] < older_dist) begin
          logic [VELA_SQ_W-1:0] ptr;
          ptr = sq_head_q[VELA_SQ_W-1:0] + off[VELA_SQ_W-1:0];
          if (sq_valid_q[ptr]) begin
            if (!sq_exec_q[ptr]) begin
              older_st_unresolved = 1'b1;
            end else if (sq_q[ptr].addr == dw_addr) begin
              for (int b = 0; b < 8; b++) begin
                if (sq_q[ptr].wstrb[b]) begin
                  stlf_mask_c[b]        = 1'b1;
                  stlf_data_c[8*b +: 8] = sq_q[ptr].wdata[8*b +: 8];
                end
              end
            end
          end
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // 4. Unified Memory FSM (Handles Committed Store Drain, Load, LR, SC, AMO)
  // --------------------------------------------------------------------------
  typedef enum logic [2:0] {
    MS_IDLE      = 3'd0,
    MS_LOAD_RSP  = 3'd1,
    MS_AMO_RD    = 3'd2,
    MS_AMO_WR    = 3'd3,
    MS_ST_DRAIN  = 3'd4,
    MS_VPU_RSP   = 3'd5
  } mem_state_e;

  mem_state_e              mst_q;
  logic [2:0]              vmem_off_q;
  logic                    vmem_we_q;
  logic [VELA_XLEN-1:0]      vmem_va_q;
  logic                    vmem_fire_c;
  logic [7:0]              vmem_wstrb_c;
  logic [63:0]             vmem_wdata_c;
  mem_issue_t              act_op_q;
  logic [VELA_XLEN-1:0]      act_ea_q;
  logic [7:0]              act_stlf_mask_q;
  logic [63:0]             act_stlf_data_q;
  logic [63:0]             amo_old_val_q;
  logic [63:0]             amo_new_wdata_q;
  logic [7:0]              amo_wstrb_q;

  // Immediate combinational writeback for non-faulting Stores / SC-fail / Misaligned faults
  logic                    imm_wb_valid_q;
  cdb_wb_t                 imm_wb_q;

  // Can we drain head committed store?
  logic head_store_ready;
  assign head_store_ready = (sq_head_q != sq_tail_q) &&
                            sq_valid_q[sq_head_q[VELA_SQ_W-1:0]] &&
                            sq_comm_q[sq_head_q[VELA_SQ_W-1:0]] &&
                            sq_exec_q[sq_head_q[VELA_SQ_W-1:0]];

  // Accept new issue when IDLE, not draining a store, and (if load) older stores have addresses resolved
  logic issue_is_normal_st;
  logic issue_is_normal_ld;
  logic issue_is_lr;
  logic issue_is_sc;
  logic issue_is_amo;

  assign issue_is_normal_st = (issue_i.lsu_op == LSU_SB)  || (issue_i.lsu_op == LSU_SH) ||
                              (issue_i.lsu_op == LSU_SW)  || (issue_i.lsu_op == LSU_SD) ||
                              (issue_i.lsu_op == LSU_FSW) || (issue_i.lsu_op == LSU_FSD);
  assign issue_is_normal_ld = (issue_i.lsu_op == LSU_LB)  || (issue_i.lsu_op == LSU_LH)  ||
                              (issue_i.lsu_op == LSU_LW)  || (issue_i.lsu_op == LSU_LD)  ||
                              (issue_i.lsu_op == LSU_LBU) || (issue_i.lsu_op == LSU_LHU) ||
                              (issue_i.lsu_op == LSU_LWU) || (issue_i.lsu_op == LSU_FLW) ||
                              (issue_i.lsu_op == LSU_FLD);
  assign issue_is_lr        = (issue_i.lsu_op == LSU_LR);
  assign issue_is_sc        = (issue_i.lsu_op == LSU_SC);
  assign issue_is_amo       = (issue_i.lsu_op == LSU_AMO);

  assign vmem_fire_c      = VELA_ENABLE_RVV && (mst_q == MS_IDLE) && !head_store_ready && vmem_req_i.valid && !flush_i;
  assign vmem_req_ready_o = vmem_fire_c;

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

  assign issue_ready_o = (mst_q == MS_IDLE) && !head_store_ready && !vmem_fire_c && !imm_wb_valid_q &&
                         !(issue_i.valid && issue_is_normal_ld && older_st_unresolved);

  // Extract & sign/zero-extend loaded value from merged 64-bit dword
  function automatic logic [63:0] format_load_data(
    input logic [5:0]  op,
    input logic        is_w32,
    input logic [2:0]  off,
    input logic [63:0] dw
  );
    logic [63:0] sh;
    sh = dw >> {off, 3'b000};
    case (op)
      LSU_LB:  format_load_data = {{56{sh[7]}},  sh[7:0]};
      LSU_LH:  format_load_data = {{48{sh[15]}}, sh[15:0]};
      LSU_LW:  format_load_data = {{32{sh[31]}}, sh[31:0]};
      LSU_LD:  format_load_data = sh;
      LSU_LBU: format_load_data = {56'd0, sh[7:0]};
      LSU_LHU: format_load_data = {48'd0, sh[15:0]};
      LSU_LWU: format_load_data = {32'd0, sh[31:0]};
      LSU_FLW: format_load_data = {32'hFFFF_FFFF, sh[31:0]};
      LSU_FLD: format_load_data = sh;
      LSU_LR,
      LSU_AMO: format_load_data = is_w32 ? {{32{sh[31]}}, sh[31:0]} : sh;
      default: format_load_data = sh;
    endcase
  endfunction

  // AMO ALU computation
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

  // D-Mem Request Generation
  always_comb begin
    dmem_req_valid_o = 1'b0;
    dmem_req_we_o    = 1'b0;
    dmem_req_addr_o  = 64'd0;
    dmem_req_wdata_o = 64'd0;
    dmem_req_wstrb_o = 8'h00;

    if (mst_q == MS_IDLE) begin
      if (head_store_ready) begin
        dmem_req_valid_o = 1'b1;
        dmem_req_we_o    = 1'b1;
        dmem_req_addr_o  = sq_q[sq_head_q[VELA_SQ_W-1:0]].addr;
        dmem_req_wdata_o = sq_q[sq_head_q[VELA_SQ_W-1:0]].wdata;
        dmem_req_wstrb_o = sq_q[sq_head_q[VELA_SQ_W-1:0]].wstrb;
      end else if (vmem_fire_c) begin
        dmem_req_valid_o = 1'b1;
        dmem_req_we_o    = vmem_req_i.we;
        dmem_req_addr_o  = {vmem_req_i.vaddr[VELA_XLEN-1:3], 3'b000};
        dmem_req_wdata_o = vmem_wdata_c;
        dmem_req_wstrb_o = vmem_wstrb_c;
      end else if (issue_i.valid && issue_ready_o && !flush_i &&
                   !(br_redir_i.valid && br_redir_i.mispred &&
                     ((issue_i.br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}})) &&
                   !misaligned_c) begin
        if (issue_is_normal_ld || issue_is_lr || issue_is_amo) begin
          dmem_req_valid_o = 1'b1;
          dmem_req_we_o    = 1'b0;
          dmem_req_addr_o  = {ea_c[VELA_XLEN-1:3], 3'b000};
        end else if (issue_is_sc && lr_valid_q && (lr_addr_q == ea_c)) begin
          dmem_req_valid_o = 1'b1;
          dmem_req_we_o    = 1'b1;
          dmem_req_addr_o  = {ea_c[VELA_XLEN-1:3], 3'b000};
          dmem_req_wdata_o = st_wdata_c;
          dmem_req_wstrb_o = st_wstrb_c;
        end
      end
    end else if ((mst_q == MS_AMO_RD) && dmem_rsp_valid_i && !dmem_rsp_err_i) begin
      logic [63:0] old_val, new_val;
      old_val = format_load_data(LSU_AMO, act_op_q.is_word32, act_ea_q[2:0], dmem_rsp_rdata_i);
      new_val = compute_amo(act_op_q.amo_op, act_op_q.is_word32, old_val, act_op_q.store_val);
      dmem_req_valid_o = 1'b1;
      dmem_req_we_o    = 1'b1;
      dmem_req_addr_o  = {act_ea_q[VELA_XLEN-1:3], 3'b000};
      dmem_req_wdata_o = act_op_q.is_word32 ? ({32'd0, new_val[31:0]} << {act_ea_q[2:0], 3'b000}) : new_val;
      dmem_req_wstrb_o = act_op_q.is_word32 ? (8'h0F << act_ea_q[2:0]) : 8'hFF;
    end
  end

  // Vector LSU Response Output
  always_comb begin
    vmem_rsp_o = '0;
    if ((mst_q == MS_VPU_RSP) && dmem_rsp_valid_i && !flush_i) begin
      vmem_rsp_o.valid     = 1'b1;
      vmem_rsp_o.rdata     = dmem_rsp_rdata_i >> {vmem_off_q, 3'b000};
      vmem_rsp_o.exc_valid = dmem_rsp_err_i;
      vmem_rsp_o.exc_code  = vmem_we_q ? EXC_STORE_ACCESS_FAULT : EXC_LOAD_ACCESS_FAULT;
      vmem_rsp_o.exc_tval  = vmem_va_q;
    end
  end

  // Writeback Output Mux
  always_comb begin
    wb_o = '0;
    if (imm_wb_valid_q) begin
      wb_o = imm_wb_q;
    end else if ((mst_q == MS_LOAD_RSP) && dmem_rsp_valid_i) begin
      logic [63:0] merged_dw;
      for (int b = 0; b < 8; b++) begin
        merged_dw[8*b +: 8] = act_stlf_mask_q[b] ? act_stlf_data_q[8*b +: 8]
                                                 : dmem_rsp_rdata_i[8*b +: 8];
      end
      wb_o.valid     = 1'b1;
      wb_o.rob_idx   = act_op_q.rob_idx;
      wb_o.rd_en     = act_op_q.rd_en && !dmem_rsp_err_i;
      wb_o.rd_dom    = act_op_q.rd_dom;
      wb_o.pd        = act_op_q.pd;
      wb_o.data      = format_load_data(act_op_q.lsu_op, act_op_q.is_word32, act_ea_q[2:0], merged_dw);
      wb_o.exc_valid = dmem_rsp_err_i;
      wb_o.exc_code  = EXC_LOAD_ACCESS_FAULT;
      wb_o.exc_tval  = act_ea_q;
    end else if ((mst_q == MS_AMO_RD) && dmem_rsp_valid_i && dmem_rsp_err_i) begin
      wb_o.valid     = 1'b1;
      wb_o.rob_idx   = act_op_q.rob_idx;
      wb_o.exc_valid = 1'b1;
      wb_o.exc_code  = EXC_STORE_ACCESS_FAULT;
      wb_o.exc_tval  = act_ea_q;
    end else if ((mst_q == MS_AMO_WR) && dmem_rsp_valid_i) begin
      wb_o.valid     = 1'b1;
      wb_o.rob_idx   = act_op_q.rob_idx;
      wb_o.rd_en     = act_op_q.rd_en && !dmem_rsp_err_i;
      wb_o.rd_dom    = act_op_q.rd_dom;
      wb_o.pd        = act_op_q.pd;
      wb_o.data      = amo_old_val_q;
      wb_o.exc_valid = dmem_rsp_err_i;
      wb_o.exc_code  = EXC_STORE_ACCESS_FAULT;
      wb_o.exc_tval  = act_ea_q;
    end
  end

  // Helper: wrap LQ index modulo VELA_LQ_ENTRIES (24)
  function automatic logic [VELA_LQ_W-1:0] lq_add(input logic [VELA_LQ_W-1:0] base, input logic [2:0] off);
    logic [VELA_LQ_W:0] s;
    s = {1'b0, base} + {{(VELA_LQ_W-2){1'b0}}, off};
    if (s >= VELA_LQ_ENTRIES[VELA_LQ_W:0]) lq_add = s[VELA_LQ_W-1:0] - VELA_LQ_ENTRIES[VELA_LQ_W-1:0];
    else                               lq_add = s[VELA_LQ_W-1:0];
  endfunction

  // Sequential SQ / LQ / FSM Control Updates (flat bit-vectors -> clean tooling RTL coding)
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sq_valid_q      <= {VELA_SQ_ENTRIES{1'b0}};
      sq_exec_q       <= {VELA_SQ_ENTRIES{1'b0}};
      sq_comm_q       <= {VELA_SQ_ENTRIES{1'b0}};
      sq_head_q       <= {(VELA_SQ_W+1){1'b0}};
      sq_tail_q       <= {(VELA_SQ_W+1){1'b0}};
      lq_tail_q       <= {VELA_LQ_W{1'b0}};
      lq_cnt_q        <= {(VELA_LQ_W+1){1'b0}};
      lr_valid_q      <= 1'b0;
      lr_addr_q       <= 64'd0;
      mst_q           <= MS_IDLE;
      vmem_off_q      <= 3'd0;
      vmem_we_q       <= 1'b0;
      vmem_va_q       <= 64'd0;
      imm_wb_valid_q  <= 1'b0;
      imm_wb_q        <= '0;
      act_op_q        <= '0;
      act_ea_q        <= 64'd0;
      act_stlf_mask_q <= 8'h00;
      act_stlf_data_q <= 64'd0;
      amo_old_val_q   <= 64'd0;
      amo_new_wdata_q <= 64'd0;
      amo_wstrb_q     <= 8'h00;
    end else begin
      logic [VELA_SQ_ENTRIES-1:0] next_sq_valid;
      logic [VELA_SQ_ENTRIES-1:0] next_sq_exec;
      logic [VELA_SQ_ENTRIES-1:0] next_sq_comm;
      logic [VELA_SQ_W:0]         next_sq_head;
      logic [VELA_SQ_W:0]         next_sq_tail;
      logic [2:0]               ld_alloc_cnt;
      logic [2:0]               st_alloc_cnt;

      /* verilator lint_off BLKSEQ */
      next_sq_valid   = sq_valid_q;
      next_sq_exec    = sq_exec_q;
      next_sq_comm    = sq_comm_q;
      next_sq_head    = sq_head_q;
      next_sq_tail    = sq_tail_q;
      imm_wb_valid_q <= 1'b0;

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

      // 2. SQ/LQ flush & branch squash (wrap-safe modular distance)
      if (flush_i) begin
        logic [VELA_SQ_W:0] keep_tail;
        logic [VELA_SQ_W:0] cur_used;
        keep_tail = sq_head_q;
        cur_used  = sq_tail_q - sq_head_q;
        for (int off = 0; off < VELA_SQ_ENTRIES; off++) begin
          if (off[VELA_SQ_W:0] < cur_used) begin
            logic [VELA_SQ_W:0] p;
            p = sq_head_q + off[VELA_SQ_W:0];
            if (next_sq_comm[p[VELA_SQ_W-1:0]]) begin
              keep_tail = p + {{VELA_SQ_W{1'b0}}, 1'b1};
            end else begin
              next_sq_valid[p[VELA_SQ_W-1:0]] = 1'b0;
            end
          end
        end
        next_sq_tail = keep_tail;
        lq_cnt_q    <= {(VELA_LQ_W+1){1'b0}};
        lq_tail_q   <= {VELA_LQ_W{1'b0}};
        lr_valid_q  <= 1'b0;
        if (mst_q != MS_ST_DRAIN) mst_q <= MS_IDLE;
      end else begin
        // Branch resolution squash / clear on SQ
        if (br_redir_i.valid) begin
          if (br_redir_i.mispred) begin
            logic [VELA_SQ_W:0] keep_tail;
            logic [VELA_SQ_W:0] cur_used;
            keep_tail = sq_head_q;
            cur_used  = sq_tail_q - sq_head_q;
            for (int off = 0; off < VELA_SQ_ENTRIES; off++) begin
              if (off[VELA_SQ_W:0] < cur_used) begin
                logic [VELA_SQ_W:0] p;
                p = sq_head_q + off[VELA_SQ_W:0];
                if ((sq_q[p[VELA_SQ_W-1:0]].br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}) begin
                  next_sq_valid[p[VELA_SQ_W-1:0]] = 1'b0;
                end else begin
                  keep_tail = p + {{VELA_SQ_W{1'b0}}, 1'b1};
                end
              end
            end
            next_sq_tail = keep_tail;
            // Conservative LQ count recovery on mispredict (reset counter safely; LQ is capacity-only in M1)
            lq_cnt_q  <= {(VELA_LQ_W+1){1'b0}};
            if ((mst_q == MS_LOAD_RSP) &&
                ((act_op_q.br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}})) begin
              mst_q <= MS_IDLE;
            end
          end else begin
            act_op_q.br_dep_mask <= act_op_q.br_dep_mask & ~br_redir_i.chkpt_mask;
          end
        end

        // 3. Allocate new LQ / SQ entries from Rename
        ld_alloc_cnt = 3'd0;
        st_alloc_cnt = 3'd0;
        if (!(br_redir_i.valid && br_redir_i.mispred)) begin
          for (int d = 0; d < VELA_DISPATCH_W; d++) begin
            if (alloc_i[d].valid && alloc_i[d].is_load) begin
              ld_alloc_cnt = ld_alloc_cnt + 3'd1;
            end
            if (alloc_i[d].valid && alloc_i[d].is_store) begin
              logic [VELA_SQ_W-1:0] si;
              si = next_sq_tail[VELA_SQ_W-1:0];
              next_sq_valid[si] = 1'b1;
              next_sq_exec[si]  = 1'b0;
              next_sq_comm[si]  = 1'b0;
              next_sq_tail      = next_sq_tail + {{VELA_SQ_W{1'b0}}, 1'b1};
              st_alloc_cnt      = st_alloc_cnt + 3'd1;
            end
          end
          lq_tail_q <= lq_add(lq_tail_q, ld_alloc_cnt);
          begin
            logic [VELA_LQ_W:0] c_sub;
            c_sub = (commit_load_i && (lq_cnt_q >= {{(VELA_LQ_W-2){1'b0}}, commit_load_cnt_i}))
                    ? (lq_cnt_q - {{(VELA_LQ_W-2){1'b0}}, commit_load_cnt_i})
                    : lq_cnt_q;
            lq_cnt_q <= c_sub + {{(VELA_LQ_W-2){1'b0}}, ld_alloc_cnt};
          end
        end
      end

      // 4. Memory Execution FSM
      case (mst_q)
        MS_IDLE: begin
          if (head_store_ready) begin
            // Invalidate LR reservation if committed store hits same address (or conservatively on any store)
            lr_valid_q <= 1'b0;
            mst_q      <= MS_ST_DRAIN;
          end else if (vmem_fire_c) begin
            if (vmem_req_i.we) lr_valid_q <= 1'b0;
            vmem_off_q <= vmem_req_i.vaddr[2:0];
            vmem_we_q  <= vmem_req_i.we;
            vmem_va_q  <= vmem_req_i.vaddr;
            mst_q      <= MS_VPU_RSP;
          end else if (!flush_i && issue_i.valid && issue_ready_o &&
                       !(br_redir_i.valid && br_redir_i.mispred &&
                         ((issue_i.br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}}))) begin
            act_op_q        <= issue_i;
            act_ea_q        <= ea_c;
            act_stlf_mask_q <= stlf_mask_c;
            act_stlf_data_q <= stlf_data_c;

            if (misaligned_c) begin
              imm_wb_valid_q     <= 1'b1;
              imm_wb_q           <= '0;
              imm_wb_q.valid     <= 1'b1;
              imm_wb_q.rob_idx   <= issue_i.rob_idx;
              imm_wb_q.exc_valid <= 1'b1;
              imm_wb_q.exc_code  <= issue_i.is_store ? EXC_STORE_MISALIGNED : EXC_LOAD_MISALIGNED;
              imm_wb_q.exc_tval  <= ea_c;
            end else if (issue_is_normal_st) begin
              // Store populates SQ and marks ROB entry done immediately!
              next_sq_exec[issue_i.sq_idx] = 1'b1;
              imm_wb_valid_q              <= 1'b1;
              imm_wb_q                    <= '0;
              imm_wb_q.valid              <= 1'b1;
              imm_wb_q.rob_idx            <= issue_i.rob_idx;
            end else if (issue_is_normal_ld) begin
              mst_q <= MS_LOAD_RSP;
            end else if (issue_is_lr) begin
              lr_valid_q <= 1'b1;
              lr_addr_q  <= ea_c;
              mst_q      <= MS_LOAD_RSP;
            end else if (issue_is_sc) begin
              // SC executes at ROB head (sq_empty) so no SQ drain needed!
              next_sq_valid[issue_i.sq_idx] = 1'b0; // SC writes directly, not via SQ drain
              next_sq_exec[issue_i.sq_idx]  = 1'b1;
              if (lr_valid_q && (lr_addr_q == ea_c)) begin
                lr_valid_q    <= 1'b0;
                amo_old_val_q <= 64'd0; // SC success returns 0
                mst_q         <= MS_AMO_WR;
              end else begin
                lr_valid_q       <= 1'b0;
                imm_wb_valid_q   <= 1'b1;
                imm_wb_q         <= '0;
                imm_wb_q.valid   <= 1'b1;
                imm_wb_q.rob_idx <= issue_i.rob_idx;
                imm_wb_q.rd_en   <= issue_i.rd_en;
                imm_wb_q.rd_dom  <= issue_i.rd_dom;
                imm_wb_q.pd      <= issue_i.pd;
                imm_wb_q.data    <= 64'd1; // SC failure returns 1
              end
            end else if (issue_is_amo) begin
              next_sq_valid[issue_i.sq_idx] = 1'b0; // AMO executes directly at ROB head
              next_sq_exec[issue_i.sq_idx]  = 1'b1;
              lr_valid_q <= 1'b0;
              mst_q      <= MS_AMO_RD;
            end
          end
        end

        MS_LOAD_RSP: begin
          if (dmem_rsp_valid_i) begin
            mst_q <= MS_IDLE;
          end
        end

        MS_AMO_RD: begin
          if (dmem_rsp_valid_i) begin
            if (dmem_rsp_err_i) begin
              mst_q <= MS_IDLE;
            end else begin
              amo_old_val_q <= format_load_data(LSU_AMO, act_op_q.is_word32, act_ea_q[2:0], dmem_rsp_rdata_i);
              mst_q         <= MS_AMO_WR;
            end
          end
        end

        MS_AMO_WR: begin
          if (dmem_rsp_valid_i) begin
            mst_q <= MS_IDLE;
          end
        end

        MS_ST_DRAIN: begin
          if (dmem_rsp_valid_i) begin
            next_sq_valid[sq_head_q[VELA_SQ_W-1:0]] = 1'b0;
            next_sq_comm[sq_head_q[VELA_SQ_W-1:0]]  = 1'b0;
            next_sq_head = sq_head_q + {{VELA_SQ_W{1'b0}}, 1'b1};
            mst_q       <= MS_IDLE;
          end
        end

        MS_VPU_RSP: begin
          if (dmem_rsp_valid_i || flush_i) begin
            mst_q <= MS_IDLE;
          end
        end

        default: mst_q <= MS_IDLE;
      endcase

      // Also advance sq_head past any SC/AMO slot that already cleared valid on commit
      // (MUST compare sq_head_q != sq_tail_q, NOT next_sq_tail, to avoid skipping brand-new allocs!)
      if ((mst_q != MS_ST_DRAIN) && (sq_head_q != sq_tail_q) &&
          !sq_valid_q[sq_head_q[VELA_SQ_W-1:0]] &&
          next_sq_comm[sq_head_q[VELA_SQ_W-1:0]]) begin
        next_sq_comm[sq_head_q[VELA_SQ_W-1:0]] = 1'b0;
        next_sq_head = sq_head_q + {{VELA_SQ_W{1'b0}}, 1'b1};
      end

      sq_valid_q <= next_sq_valid;
      sq_exec_q  <= next_sq_exec;
      sq_comm_q  <= next_sq_comm;
      sq_head_q  <= next_sq_head;
      sq_tail_q  <= next_sq_tail;
      /* verilator lint_on BLKSEQ */
    end
  end

  // Unreset SQ Payload Array (zero async reset fanout, fast tooling RTL coding)
  always_ff @(posedge clk_i) begin
    if (!flush_i && br_redir_i.valid && !br_redir_i.mispred) begin
      for (int i = 0; i < VELA_SQ_ENTRIES; i++) begin
        sq_q[i].br_dep_mask <= sq_q[i].br_dep_mask & ~br_redir_i.chkpt_mask;
      end
    end
    if (!flush_i && !(br_redir_i.valid && br_redir_i.mispred)) begin
      logic [VELA_SQ_W:0] st_p;
      st_p = sq_tail_q;
      for (int d = 0; d < VELA_DISPATCH_W; d++) begin
        if (alloc_i[d].valid && alloc_i[d].is_store) begin
          sq_q[st_p[VELA_SQ_W-1:0]].br_dep_mask <= alloc_i[d].br_dep_mask;
          st_p = st_p + {{VELA_SQ_W{1'b0}}, 1'b1};
        end
      end
    end
    if ((mst_q == MS_IDLE) && !head_store_ready && !flush_i && issue_i.valid && issue_ready_o &&
        !(br_redir_i.valid && br_redir_i.mispred &&
          ((issue_i.br_dep_mask & br_redir_i.chkpt_mask) != {VELA_BR_MASK_W{1'b0}})) &&
        !misaligned_c && issue_is_normal_st) begin
      sq_q[issue_i.sq_idx].addr  <= {ea_c[VELA_XLEN-1:3], 3'b000};
      sq_q[issue_i.sq_idx].wdata <= st_wdata_c;
      sq_q[issue_i.sq_idx].wstrb <= st_wstrb_c;
    end
  end

  wire unused_mb_ok = unused_ea_cout ^ (^br_redir_i) ^ (^amo_new_wdata_q) ^ (^amo_wstrb_q) ^ (^act_op_q) ^ (^alloc_i);
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 Uncore Interconnect:
//   Part A: 128-bit Burst RAM Arbiter (3 Masters: D$, I$, Sv39 PTW -> 1 Burst RAM)
//           Transaction ID map (zero collision across 8 DC MSHRs + 4 IC MSHRs + PTW):
//             - DC  : {1'b0, dc_req_i.id[2:0]} (IDs 0..7)
//             - IC  : slot 0->8, 1->10, 2->11, 3->12 (up to 4 concurrent I$ MSHRs!)
//             - PTW : 4'd9 (1-beat 128b read; extracts 64b PTE via paddr[3])
//           Holds write-burst lock across multi-beat writes until wlast accepted.
//   Part B: 64-bit MMIO Crossbar (CPU -> CLINT / PLIC / UART0 / SYSCON)
//           Address-range decoded via SOC_*_BASE..END; returns err=1 on unmapped.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_bus_xbar (
  input  logic                  clk_i,
  input  logic                  rst_ni,

  // ==========================================================================
  // Part A: 128-bit Burst RAM Arbiter (IC / DC / PTW -> RAM)
  // ==========================================================================
  // Master 0: L1 I$ Burst Port
  input  mem_burst_req_t        ic_req_i,
  output logic                  ic_req_ready_o,
  output mem_burst_rsp_t        ic_rsp_o,

  // Master 1: L1 D$ Burst Port (up to 8 concurrent MSHR IDs 0..7)
  input  mem_burst_req_t        dc_req_i,
  output logic                  dc_req_ready_o,
  output mem_burst_rsp_t        dc_rsp_o,

  // Master 2: Sv39 PTW 64-bit Read Port (converted to 1-beat 128b RAM read)
  input  logic                  ptw_req_valid_i,
  input  logic [VELA_PADDR_W-1:0] ptw_req_paddr_i,
  output logic                  ptw_req_ready_o,
  output logic                  ptw_rsp_valid_o,
  output logic [63:0]           ptw_rsp_rdata_o,
  output logic                  ptw_rsp_err_o,

  // Downstream Unified 128-bit Burst RAM Port
  output mem_burst_req_t        ram_req_o,
  input  logic                  ram_req_ready_i,
  input  mem_burst_rsp_t        ram_rsp_i,

  // ==========================================================================
  // Part B: 64-bit MMIO Crossbar (CPU -> CLINT / PLIC / UART / SYSCON)
  // ==========================================================================
  input  mmio_req_t             cpu_mmio_req_i,
  output mmio_rsp_t             cpu_mmio_rsp_o,

  output mmio_req_t             clint_req_o,
  input  mmio_rsp_t             clint_rsp_i,

  output mmio_req_t             plic_req_o,
  input  mmio_rsp_t             plic_rsp_i,

  output mmio_req_t             uart_req_o,
  input  mmio_rsp_t             uart_rsp_i,

  output mmio_req_t             syscon_req_o,
  input  mmio_rsp_t             syscon_rsp_i
);
  // ==========================================================================
  // Part A Implementation: 3-Master Round-Robin Burst RAM Arbiter
  // ==========================================================================
  localparam logic [1:0] M_DC   = 2'd0;
  localparam logic [1:0] M_IC   = 2'd1;
  localparam logic [1:0] M_PTW  = 2'd2;
  localparam logic [1:0] M_NONE = 2'd3;

  localparam logic [3:0] ID_IC0 = 4'd8;
  localparam logic [3:0] ID_PTW = 4'd9;
  localparam logic [3:0] ID_IC1 = 4'd10;
  localparam logic [3:0] ID_IC2 = 4'd11;
  localparam logic [3:0] ID_IC3 = 4'd12;

  function automatic logic [3:0] ic_slot_to_bus_id(input logic [1:0] slot);
    case (slot)
      2'd0:    ic_slot_to_bus_id = ID_IC0;
      2'd1:    ic_slot_to_bus_id = ID_IC1;
      2'd2:    ic_slot_to_bus_id = ID_IC2;
      default: ic_slot_to_bus_id = ID_IC3;
    endcase
  endfunction

  function automatic logic is_bus_ic_id(input logic [3:0] id);
    is_bus_ic_id = (id == ID_IC0) || (id == ID_IC1) || (id == ID_IC2) || (id == ID_IC3);
  endfunction

  function automatic logic [1:0] bus_id_to_ic_slot(input logic [3:0] id);
    case (id)
      ID_IC0:  bus_id_to_ic_slot = 2'd0;
      ID_IC1:  bus_id_to_ic_slot = 2'd1;
      ID_IC2:  bus_id_to_ic_slot = 2'd2;
      default: bus_id_to_ic_slot = 2'd3;
    endcase
  endfunction

  logic [1:0] rr_ptr_q;         // Round-robin priority pointer (0=DC, 1=IC, 2=PTW)
  logic       wr_lock_q;        // Locked during multi-beat write burst
  logic [1:0] wr_lock_master_q;

  // Per-slot ID tracking for 4 concurrent IC MSHRs (IDs 8,10,11,12) & single PTW (ID 9)
  logic [3:0] ic_inflight_q;
  logic [3:0] ic_is_burst_q;

  logic       ptw_inflight_q;
  logic       ptw_word_sel_q;   // ptw_req_paddr_i[3]: 0 -> [63:0], 1 -> [127:64]

  logic       dc_v;
  logic       ic_v;
  logic       ptw_v;
  logic [1:0] grant_sel;
  logic [1:0] ic_req_slot_c;

  assign ic_req_slot_c = ic_req_i.id[1:0];
  assign dc_v          = dc_req_i.valid;
  assign ic_v          = ic_req_i.valid && !ic_inflight_q[ic_req_slot_c];
  assign ptw_v         = ptw_req_valid_i && !ptw_inflight_q;

  // Arbitration selection (respects active multi-beat write-burst lock)
  always_comb begin
    grant_sel = M_NONE;
    if (wr_lock_q) begin
      if ((wr_lock_master_q == M_DC) && dc_req_i.valid) begin
        grant_sel = M_DC;
      end else if ((wr_lock_master_q == M_IC) && ic_req_i.valid) begin
        grant_sel = M_IC;
      end
    end else begin
      case (rr_ptr_q)
        M_DC: begin
          if      (dc_v)  grant_sel = M_DC;
          else if (ic_v)  grant_sel = M_IC;
          else if (ptw_v) grant_sel = M_PTW;
        end
        M_IC: begin
          if      (ic_v)  grant_sel = M_IC;
          else if (ptw_v) grant_sel = M_PTW;
          else if (dc_v)  grant_sel = M_DC;
        end
        default: begin // M_PTW
          if      (ptw_v) grant_sel = M_PTW;
          else if (dc_v)  grant_sel = M_DC;
          else if (ic_v)  grant_sel = M_IC;
        end
      endcase
    end
  end

  // Forward selected master request to RAM with collision-free 4-bit ID
  always_comb begin
    ram_req_o      = '0;
    dc_req_ready_o = 1'b0;
    ic_req_ready_o = 1'b0;
    ptw_req_ready_o = 1'b0;

    case (grant_sel)
      M_DC: begin
        ram_req_o      = dc_req_i;
        ram_req_o.id   = {1'b0, dc_req_i.id[2:0]};
        dc_req_ready_o = ram_req_ready_i;
      end
      M_IC: begin
        ram_req_o      = ic_req_i;
        ram_req_o.id   = ic_slot_to_bus_id(ic_req_slot_c);
        ic_req_ready_o = ram_req_ready_i;
      end
      M_PTW: begin
        ram_req_o.valid = 1'b1;
        ram_req_o.we    = 1'b0;
        ram_req_o.burst = 1'b0;
        ram_req_o.id    = ID_PTW;
        ram_req_o.addr  = {ptw_req_paddr_i[VELA_PADDR_W-1:4], 4'b0000};
        ram_req_o.wdata = {VELA_BUS_DATA_W{1'b0}};
        ram_req_o.wstrb = {VELA_BUS_STRB_W{1'b0}};
        ram_req_o.wlast = 1'b0;
        ptw_req_ready_o = ram_req_ready_i;
      end
      default: begin
        // Idle
      end
    endcase
  end

  // Response Demux by 4-bit Transaction ID
  logic       rsp_is_dc;
  logic       rsp_is_ic;
  logic       rsp_is_ptw;
  logic [1:0] rsp_ic_slot_c;

  assign rsp_is_dc     = ram_rsp_i.valid && (ram_rsp_i.id[3] == 1'b0);
  assign rsp_is_ic     = ram_rsp_i.valid && is_bus_ic_id(ram_rsp_i.id);
  assign rsp_is_ptw    = ram_rsp_i.valid && (ram_rsp_i.id == ID_PTW);
  assign rsp_ic_slot_c = bus_id_to_ic_slot(ram_rsp_i.id);

  always_comb begin
    dc_rsp_o        = '0;
    ic_rsp_o        = '0;
    ptw_rsp_valid_o = 1'b0;
    ptw_rsp_rdata_o = 64'd0;
    ptw_rsp_err_o   = 1'b0;

    if (rsp_is_dc) begin
      dc_rsp_o    = ram_rsp_i;
      dc_rsp_o.id = {1'b0, ram_rsp_i.id[2:0]};
    end else if (rsp_is_ic) begin
      ic_rsp_o    = ram_rsp_i;
      ic_rsp_o.id = {2'b00, rsp_ic_slot_c};
    end else if (rsp_is_ptw) begin
      ptw_rsp_valid_o = 1'b1;
      ptw_rsp_rdata_o = ptw_word_sel_q ? ram_rsp_i.rdata[127:64] : ram_rsp_i.rdata[63:0];
      ptw_rsp_err_o   = ram_rsp_i.err;
    end
  end

  // Sequential Arbiter & In-Flight Tracking State
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rr_ptr_q         <= M_DC;
      wr_lock_q        <= 1'b0;
      wr_lock_master_q <= M_DC;
      ic_inflight_q    <= 4'b0000;
      ic_is_burst_q    <= 4'b0000;
      ptw_inflight_q   <= 1'b0;
      ptw_word_sel_q   <= 1'b0;
    end else begin
      // Clear IC / PTW in-flight trackers upon final response beat
      if (rsp_is_ic && (ram_rsp_i.rlast || !ic_is_burst_q[rsp_ic_slot_c])) begin
        ic_inflight_q[rsp_ic_slot_c] <= 1'b0;
      end
      if (rsp_is_ptw) begin
        ptw_inflight_q <= 1'b0;
      end

      // Update arbiter state on accepted request beat
      if (ram_req_o.valid && ram_req_ready_i) begin
        if (ram_req_o.we && ram_req_o.burst) begin
          if (ram_req_o.wlast) begin
            wr_lock_q <= 1'b0;
            rr_ptr_q  <= (grant_sel == M_PTW) ? M_DC : (grant_sel + 2'd1);
          end else begin
            wr_lock_q        <= 1'b1;
            wr_lock_master_q <= grant_sel;
          end
        end else begin
          wr_lock_q <= 1'b0;
          rr_ptr_q  <= (grant_sel == M_PTW) ? M_DC : (grant_sel + 2'd1);
        end

        // Track IC read/write response per MSHR slot
        if ((grant_sel == M_IC) && (!ram_req_o.we || !ram_req_o.burst || ram_req_o.wlast)) begin
          ic_inflight_q[ic_req_slot_c] <= 1'b1;
          ic_is_burst_q[ic_req_slot_c] <= ram_req_o.burst && !ram_req_o.we;
        end

        // Track PTW 1-beat read & 64-bit word selector
        if (grant_sel == M_PTW) begin
          ptw_inflight_q <= 1'b1;
          ptw_word_sel_q <= ptw_req_paddr_i[3];
        end
      end
    end
  end

  // ==========================================================================
  // Part B Implementation: 64-bit MMIO Crossbar
  // ==========================================================================
  logic hit_clint;
  logic hit_plic;
  logic hit_uart;
  logic hit_syscon;
  logic hit_any;
  logic mmio_unmapped_q;

  assign hit_clint  = (cpu_mmio_req_i.addr >= SOC_CLINT_BASE)  && (cpu_mmio_req_i.addr <= SOC_CLINT_END);
  assign hit_plic   = (cpu_mmio_req_i.addr >= SOC_PLIC_BASE)   && (cpu_mmio_req_i.addr <= SOC_PLIC_END);
  assign hit_uart   = (cpu_mmio_req_i.addr >= SOC_UART0_BASE)  && (cpu_mmio_req_i.addr <= SOC_UART0_END);
  assign hit_syscon = (cpu_mmio_req_i.addr >= SOC_SYSCON_BASE) && (cpu_mmio_req_i.addr <= SOC_SYSCON_END);
  assign hit_any    = hit_clint || hit_plic || hit_uart || hit_syscon;

  always_comb begin
    clint_req_o       = cpu_mmio_req_i;
    clint_req_o.valid = cpu_mmio_req_i.valid && hit_clint;

    plic_req_o        = cpu_mmio_req_i;
    plic_req_o.valid  = cpu_mmio_req_i.valid && hit_plic;

    uart_req_o        = cpu_mmio_req_i;
    uart_req_o.valid  = cpu_mmio_req_i.valid && hit_uart;

    syscon_req_o      = cpu_mmio_req_i;
    syscon_req_o.valid = cpu_mmio_req_i.valid && hit_syscon;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mmio_unmapped_q <= 1'b0;
    end else begin
      mmio_unmapped_q <= cpu_mmio_req_i.valid && !hit_any;
    end
  end

  always_comb begin
    cpu_mmio_rsp_o = '0;
    if (mmio_unmapped_q) begin
      cpu_mmio_rsp_o.valid = 1'b1;
      cpu_mmio_rsp_o.rdata = {VELA_XLEN{1'b0}};
      cpu_mmio_rsp_o.err   = 1'b1;
    end else if (clint_rsp_i.valid) begin
      cpu_mmio_rsp_o = clint_rsp_i;
    end else if (plic_rsp_i.valid) begin
      cpu_mmio_rsp_o = plic_rsp_i;
    end else if (uart_rsp_i.valid) begin
      cpu_mmio_rsp_o = uart_rsp_i;
    end else if (syscon_rsp_i.valid) begin
      cpu_mmio_rsp_o = syscon_rsp_i;
    end
  end

  wire unused_xbar_ok = dc_req_i.id[3] ^ (^ic_req_i.id[3:2]) ^ (^ptw_req_paddr_i[2:0]);
endmodule

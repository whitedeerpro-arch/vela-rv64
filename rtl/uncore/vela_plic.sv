// SPDX-License-Identifier: MIT
// Vela-RV64 RISC-V Platform-Level Interrupt Controller (PLIC v1.0)
// QEMU riscv64 virt compatible (SOC_PLIC_BASE = 0x0C00_0000):
//   - 15 external interrupt sources: irq_src_i[15:1] (source 0 reserved = 0)
//   - Priority registers (3-bit, 0..7): 0x000004 .. 0x00003C
//   - Pending bits (RO):                0x001000
//   - Enable bits (M-ctx0 / S-ctx1):    0x002000 / 0x002080
//   - Threshold & Claim/Complete:
//       M-ctx0: 0x200000 / 0x200004
//       S-ctx1: 0x201000 / 0x201004
// Supports 64-bit lane-aligned MMIO bus (32-bit low/high word pairs per 8B dword).

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_plic (
  input  logic                clk_i,
  input  logic                rst_ni,

  // 64-bit MMIO Slave Port
  input  mmio_req_t           req_i,
  output mmio_rsp_t           rsp_o,

  // External Interrupt Sources (1..15; source 0 reserved)
  input  logic [15:1]         irq_src_i,

  // Context 0 (M-mode) & Context 1 (S-mode) External Interrupt Outputs
  output logic                irq_meip_o,
  output logic                irq_seip_o
);
  localparam int PLIC_NUM_SRC = 16; // 0 reserved, 1..15 active
  localparam int PLIC_PRIO_W  = 3;  // Priority 0..7

  // Per-source priority (index 0 unused/zero, 1..15 writable)
  logic [PLIC_NUM_SRC-1:0][PLIC_PRIO_W-1:0] prio_q;

  // Gateway state: pending & claimed bitmasks (bit 0 always 0)
  logic [PLIC_NUM_SRC-1:0] pending_q;
  logic [PLIC_NUM_SRC-1:0] claimed_q;

  // Per-context enable masks (bit 0 always 0)
  logic [PLIC_NUM_SRC-1:0] enable_m_q;
  logic [PLIC_NUM_SRC-1:0] enable_s_q;

  // Per-context priority thresholds (0..7)
  logic [PLIC_PRIO_W-1:0]  thresh_m_q;
  logic [PLIC_PRIO_W-1:0]  thresh_s_q;

  mmio_rsp_t               rsp_q;
  assign rsp_o = rsp_q;

  // --------------------------------------------------------------------------
  // Priority Arbitration for Context 0 (M) & Context 1 (S)
  // Highest priority > threshold wins; ties broken by lowest source ID.
  // --------------------------------------------------------------------------
  logic [3:0] claim_id_m;
  logic [3:0] claim_id_s;

  always_comb begin
    logic [PLIC_PRIO_W-1:0] best_p_m;
    logic [PLIC_PRIO_W-1:0] best_p_s;

    best_p_m   = thresh_m_q;
    claim_id_m = 4'd0;
    best_p_s   = thresh_s_q;
    claim_id_s = 4'd0;

    for (int s = 1; s < PLIC_NUM_SRC; s++) begin
      if (pending_q[s] && enable_m_q[s] && (prio_q[s] > best_p_m)) begin
        best_p_m   = prio_q[s];
        claim_id_m = s[3:0];
      end
      if (pending_q[s] && enable_s_q[s] && (prio_q[s] > best_p_s)) begin
        best_p_s   = prio_q[s];
        claim_id_s = s[3:0];
      end
    end
  end

  assign irq_meip_o = (claim_id_m != 4'd0);
  assign irq_seip_o = (claim_id_s != 4'd0);

  // --------------------------------------------------------------------------
  // MMIO Address Decode (26-bit offset within 64 MiB PLIC aperture)
  // --------------------------------------------------------------------------
  logic [25:0] off;
  logic [25:0] dw_off;
  logic        wr_lo;
  logic        wr_hi;
  logic        claim_m_rd;
  logic        claim_s_rd;
  logic [31:0] rdata_lo;
  logic [31:0] rdata_hi;

  assign off    = req_i.addr[25:0];
  assign dw_off = {req_i.addr[25:3], 3'b000};
  assign wr_lo  = |req_i.wstrb[3:0];
  assign wr_hi  = |req_i.wstrb[7:4];

  // Claim read triggers only when upper word (+0x4) is read
  assign claim_m_rd = req_i.valid && !req_i.we &&
                      ((off == 26'h200004) || ((dw_off == 26'h200000) && (|req_i.wstrb[7:4])));
  assign claim_s_rd = req_i.valid && !req_i.we &&
                      ((off == 26'h201004) || ((dw_off == 26'h201000) && (|req_i.wstrb[7:4])));

  // Combinational read mux for 8-byte aligned low/high 32-bit register pair
  always_comb begin
    rdata_lo = 32'd0;
    rdata_hi = 32'd0;

    if (dw_off[25:6] == 20'd0) begin
      // Priority registers 0x000000 .. 0x00003C (sources 0..15)
      logic [3:0] src_lo;
      logic [3:0] src_hi;
      src_lo = {dw_off[5:3], 1'b0};
      src_hi = {dw_off[5:3], 1'b1};
      rdata_lo = (src_lo == 4'd0) ? 32'd0 : {{(32-PLIC_PRIO_W){1'b0}}, prio_q[src_lo]};
      rdata_hi = {{(32-PLIC_PRIO_W){1'b0}}, prio_q[src_hi]};
    end else if (dw_off == 26'h001000) begin
      rdata_lo = {16'd0, pending_q[15:1], 1'b0};
      rdata_hi = 32'd0;
    end else if (dw_off == 26'h002000) begin
      rdata_lo = {16'd0, enable_m_q[15:1], 1'b0};
      rdata_hi = 32'd0;
    end else if (dw_off == 26'h002080) begin
      rdata_lo = {16'd0, enable_s_q[15:1], 1'b0};
      rdata_hi = 32'd0;
    end else if (dw_off == 26'h200000) begin
      rdata_lo = {{(32-PLIC_PRIO_W){1'b0}}, thresh_m_q};
      rdata_hi = {28'd0, claim_id_m};
    end else if (dw_off == 26'h201000) begin
      rdata_lo = {{(32-PLIC_PRIO_W){1'b0}}, thresh_s_q};
      rdata_hi = {28'd0, claim_id_s};
    end
  end

  // --------------------------------------------------------------------------
  // Sequential State Update (Gateway + MMIO Register Writes + Claim/Complete)
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      prio_q     <= '0;
      pending_q  <= '0;
      claimed_q  <= '0;
      enable_m_q <= '0;
      enable_s_q <= '0;
      thresh_m_q <= '0;
      thresh_s_q <= '0;
      rsp_q      <= '0;
    end else begin
      // 1. Interrupt Gateways: latch pending when source active and not claimed
      pending_q[0] <= 1'b0;
      claimed_q[0] <= 1'b0;
      for (int s = 1; s < PLIC_NUM_SRC; s++) begin
        if (irq_src_i[s] && !claimed_q[s]) begin
          pending_q[s] <= 1'b1;
        end
      end

      // 2. Default MMIO response
      rsp_q       <= '0;
      rsp_q.valid <= req_i.valid;
      rsp_q.err   <= 1'b0;

      if (req_i.valid) begin
        if (req_i.we) begin
          // Priority registers 0x000000 .. 0x00003C
          if (dw_off[25:6] == 20'd0) begin
            logic [3:0] src_lo;
            logic [3:0] src_hi;
            src_lo = {dw_off[5:3], 1'b0};
            src_hi = {dw_off[5:3], 1'b1};
            if (wr_lo && (src_lo != 4'd0) && req_i.wstrb[0]) begin
              prio_q[src_lo] <= req_i.wdata[PLIC_PRIO_W-1:0];
            end
            if (wr_hi && req_i.wstrb[4]) begin
              prio_q[src_hi] <= req_i.wdata[32 +: PLIC_PRIO_W];
            end
          end else if (dw_off == 26'h002000) begin
            // M-mode Context 0 Enable
            if (req_i.wstrb[0]) enable_m_q[7:1]  <= req_i.wdata[7:1];
            if (req_i.wstrb[1]) enable_m_q[15:8] <= req_i.wdata[15:8];
            enable_m_q[0] <= 1'b0;
          end else if (dw_off == 26'h002080) begin
            // S-mode Context 1 Enable
            if (req_i.wstrb[0]) enable_s_q[7:1]  <= req_i.wdata[7:1];
            if (req_i.wstrb[1]) enable_s_q[15:8] <= req_i.wdata[15:8];
            enable_s_q[0] <= 1'b0;
          end else if (dw_off == 26'h200000) begin
            // M-mode Context 0 Threshold (+0x0) & Complete (+0x4)
            if (wr_lo && req_i.wstrb[0]) begin
              thresh_m_q <= req_i.wdata[PLIC_PRIO_W-1:0];
            end
            if (wr_hi) begin
              logic [31:0] comp_id;
              comp_id = req_i.wdata[63:32];
              if ((comp_id[31:4] == 28'd0) && (comp_id[3:0] != 4'd0) &&
                  enable_m_q[comp_id[3:0]]) begin
                claimed_q[comp_id[3:0]] <= 1'b0;
              end
            end
          end else if (dw_off == 26'h201000) begin
            // S-mode Context 1 Threshold (+0x0) & Complete (+0x4)
            if (wr_lo && req_i.wstrb[0]) begin
              thresh_s_q <= req_i.wdata[PLIC_PRIO_W-1:0];
            end
            if (wr_hi) begin
              logic [31:0] comp_id;
              comp_id = req_i.wdata[63:32];
              if ((comp_id[31:4] == 28'd0) && (comp_id[3:0] != 4'd0) &&
                  enable_s_q[comp_id[3:0]]) begin
                claimed_q[comp_id[3:0]] <= 1'b0;
              end
            end
          end
        end else begin
          // Read response (64-bit lane-aligned pair)
          rsp_q.rdata <= {rdata_hi, rdata_lo};

          // Claim side-effect (overrides gateway set for the claimed source)
          if (claim_m_rd && (claim_id_m != 4'd0)) begin
            pending_q[claim_id_m] <= 1'b0;
            claimed_q[claim_id_m] <= 1'b1;
          end else if (claim_s_rd && (claim_id_s != 4'd0)) begin
            pending_q[claim_id_s] <= 1'b0;
            claimed_q[claim_id_s] <= 1'b1;
          end
        end
      end
    end
  end

  wire unused_plic_ok = (^req_i.addr[VELA_PADDR_W-1:26]) ^ (^req_i.wdata[31:16]) ^ (^req_i.wstrb);
endmodule

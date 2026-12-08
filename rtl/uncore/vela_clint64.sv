// SPDX-License-Identifier: MIT
// Vela-RV64 64-bit Core-Local Interruptor (CLINT)
// QEMU riscv64 virt compatible (SOC_CLINT_BASE = 0x0200_0000):
//   - 0x0000: msip     (bit 0 RW, software interrupt)
//   - 0x4000: mtimecmp (64-bit RW, byte-strobed 32b/64b writes; resets to all-1s)
//   - 0xBFF8: mtime    (64-bit free-running counter, byte-strobed writable)

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_clint64 (
  input  logic                clk_i,
  input  logic                rst_ni,

  // 64-bit MMIO Slave Port
  input  mmio_req_t           req_i,
  output mmio_rsp_t           rsp_o,

  // Interrupts & Architectural Time Output
  output logic                irq_msip_o,
  output logic                irq_mtip_o,
  output logic [VELA_XLEN-1:0]  mtime_o
);
  localparam logic [15:0] OFF_MSIP     = 16'h0000;
  localparam logic [15:0] OFF_MTIMECMP = 16'h4000;
  localparam logic [15:0] OFF_MTIME    = 16'hBFF8;

  logic                msip_q;
  logic [VELA_XLEN-1:0]  mtimecmp_q;
  logic [VELA_XLEN-1:0]  mtime_q;
  mmio_rsp_t           rsp_q;

  logic [15:0]         dw_off;
  assign dw_off = {req_i.addr[15:3], 3'b000};

  assign rsp_o      = rsp_q;
  assign irq_msip_o = msip_q;
  assign irq_mtip_o = (mtime_q >= mtimecmp_q);
  assign mtime_o    = mtime_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      msip_q     <= 1'b0;
      mtimecmp_q <= {VELA_XLEN{1'b1}};
      mtime_q    <= {VELA_XLEN{1'b0}};
      rsp_q      <= '0;
    end else begin
      // Free-running 64-bit mtime counter (overridden if written below)
      mtime_q <= mtime_q + {{(VELA_XLEN-1){1'b0}}, 1'b1};

      // Default response
      rsp_q       <= '0;
      rsp_q.valid <= req_i.valid;
      rsp_q.err   <= 1'b0;

      if (req_i.valid) begin
        if (req_i.we) begin
          case (dw_off)
            OFF_MSIP: begin
              if (req_i.wstrb[0]) begin
                msip_q <= req_i.wdata[0];
              end
            end
            OFF_MTIMECMP: begin
              for (int b = 0; b < (VELA_XLEN / 8); b++) begin
                if (req_i.wstrb[b]) begin
                  mtimecmp_q[8*b +: 8] <= req_i.wdata[8*b +: 8];
                end
              end
            end
            OFF_MTIME: begin
              for (int b = 0; b < (VELA_XLEN / 8); b++) begin
                if (req_i.wstrb[b]) begin
                  mtime_q[8*b +: 8] <= req_i.wdata[8*b +: 8];
                end else begin
                  mtime_q[8*b +: 8] <= mtime_q[8*b +: 8];
                end
              end
            end
            default: begin
              // Unimplemented CLINT offsets: ignore write, no bus error
            end
          endcase
        end else begin
          case (dw_off)
            OFF_MSIP:     rsp_q.rdata <= {{(VELA_XLEN-1){1'b0}}, msip_q};
            OFF_MTIMECMP: rsp_q.rdata <= mtimecmp_q;
            OFF_MTIME:    rsp_q.rdata <= mtime_q;
            default:      rsp_q.rdata <= {VELA_XLEN{1'b0}};
          endcase
        end
      end
    end
  end

  wire unused_clint_ok = (^req_i.addr[VELA_PADDR_W-1:16]) ^ (^req_i.addr[2:0]);
endmodule

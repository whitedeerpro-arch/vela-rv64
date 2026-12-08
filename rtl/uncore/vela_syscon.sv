// SPDX-License-Identifier: MIT
// Vela-RV64 64-bit System Control / Test Finisher (SYSCON)
// Mapped at SOC_SYSCON_BASE (0x1000_2000 .. 0x1000_2FFF):
//   - Offset 0x000 (RW): Any byte-strobed write latches halt_o = 1 and exit_code_o[63:0].

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_syscon (
  input  logic                clk_i,
  input  logic                rst_ni,

  // 64-bit MMIO Slave Port
  input  mmio_req_t           req_i,
  output mmio_rsp_t           rsp_o,

  // Simulation / SoC Halt & Exit Status
  output logic                halt_o,
  output logic [VELA_XLEN-1:0]  exit_code_o
);
  logic                halt_q;
  logic [VELA_XLEN-1:0]  exit_code_q;
  mmio_rsp_t           rsp_q;

  logic                hit_ctrl;
  assign hit_ctrl    = (req_i.addr[11:3] == 9'd0);

  assign rsp_o       = rsp_q;
  assign halt_o      = halt_q;
  assign exit_code_o = exit_code_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      halt_q      <= 1'b0;
      exit_code_q <= {VELA_XLEN{1'b0}};
      rsp_q       <= '0;
    end else begin
      rsp_q       <= '0;
      rsp_q.valid <= req_i.valid;
      rsp_q.err   <= 1'b0;

      if (req_i.valid) begin
        if (req_i.we) begin
          if (hit_ctrl && (|req_i.wstrb)) begin
            halt_q <= 1'b1;
            for (int b = 0; b < (VELA_XLEN / 8); b++) begin
              if (req_i.wstrb[b]) begin
                exit_code_q[8*b +: 8] <= req_i.wdata[8*b +: 8];
              end
            end
          end
        end else begin
          rsp_q.rdata <= hit_ctrl ? exit_code_q : {VELA_XLEN{1'b0}};
        end
      end
    end
  end

  wire unused_syscon_ok = (^req_i.addr[VELA_PADDR_W-1:12]) ^ (^req_i.addr[2:0]);
endmodule

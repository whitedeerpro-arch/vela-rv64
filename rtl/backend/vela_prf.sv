// SPDX-License-Identifier: MIT
// Vela-RV64 128 x 64-bit Integer Physical Register File (PRF)
// Unreset register array for compact compact DFF mapping, hardwired p0 == 0,
// full same-cycle write-to-read bypass across all WPORTS.

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_prf #(
  parameter int RPORTS   = 10,
  parameter int WPORTS   = VELA_CDB_W,
  parameter int ENTRIES  = VELA_PRF_ENTRIES,
  parameter bit ZERO_REG = 1'b1
) (
  input  logic                                    clk_i,
  input  logic [RPORTS-1:0][VELA_PRF_W-1:0]         raddr_i,
  output logic [RPORTS-1:0][VELA_XLEN-1:0]          rdata_o,

  input  logic [WPORTS-1:0]                       we_i,
  input  logic [WPORTS-1:0][VELA_PRF_W-1:0]         waddr_i,
  input  logic [WPORTS-1:0][VELA_XLEN-1:0]          wdata_i
);
  localparam int IDX_W = $clog2(ENTRIES);
  logic [VELA_XLEN-1:0] regs_q [0:ENTRIES-1];

  always_ff @(posedge clk_i) begin
    for (int w = 0; w < WPORTS; w++) begin
      if (we_i[w] && (!ZERO_REG || (waddr_i[w] != {VELA_PRF_W{1'b0}}))) begin
        regs_q[waddr_i[w][IDX_W-1:0]] <= wdata_i[w];
      end
    end
  end

  always_comb begin
    for (int r = 0; r < RPORTS; r++) begin
      if (ZERO_REG && (raddr_i[r] == {VELA_PRF_W{1'b0}})) begin
        rdata_o[r] = {VELA_XLEN{1'b0}};
      end else begin
        rdata_o[r] = regs_q[raddr_i[r][IDX_W-1:0]];
        for (int w = 0; w < WPORTS; w++) begin
          if (we_i[w] && (waddr_i[w] == raddr_i[r])) begin
            rdata_o[r] = wdata_i[w];
          end
        end
      end
    end
  end
endmodule

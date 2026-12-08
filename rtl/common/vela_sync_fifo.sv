// SPDX-License-Identifier: MIT
// Vela-RV64 Parameterized Synchronous FIFO with Flush

`timescale 1ns/1ps

module vela_sync_fifo #(
  parameter int DATA_W = 64,
  parameter int DEPTH  = 16,
  parameter int PTR_W  = 4
) (
  input  logic               clk_i,
  input  logic               rst_ni,
  input  logic               flush_i,
  input  logic               push_i,
  input  logic [DATA_W-1:0]  wdata_i,
  output logic               full_o,
  input  logic               pop_i,
  output logic [DATA_W-1:0]  rdata_o,
  output logic               empty_o,
  output logic [PTR_W:0]     count_o
);
  logic [DATA_W-1:0] mem_q [0:DEPTH-1];
  logic [PTR_W:0]    rd_ptr_q;
  logic [PTR_W:0]    wr_ptr_q;

  logic do_push;
  logic do_pop;

  assign empty_o = (rd_ptr_q == wr_ptr_q);
  assign full_o  = (rd_ptr_q[PTR_W] != wr_ptr_q[PTR_W]) &&
                   (rd_ptr_q[PTR_W-1:0] == wr_ptr_q[PTR_W-1:0]);
  assign count_o = wr_ptr_q - rd_ptr_q;
  assign rdata_o = mem_q[rd_ptr_q[PTR_W-1:0]];

  assign do_push = push_i && !full_o;
  assign do_pop  = pop_i  && !empty_o;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_ptr_q <= {(PTR_W+1){1'b0}};
      wr_ptr_q <= {(PTR_W+1){1'b0}};
    end else if (flush_i) begin
      rd_ptr_q <= {(PTR_W+1){1'b0}};
      wr_ptr_q <= {(PTR_W+1){1'b0}};
    end else begin
      if (do_push) wr_ptr_q <= wr_ptr_q + {{PTR_W{1'b0}}, 1'b1};
      if (do_pop)  rd_ptr_q <= rd_ptr_q + {{PTR_W{1'b0}}, 1'b1};
    end
  end

  always_ff @(posedge clk_i) begin
    if (do_push) begin
      mem_q[wr_ptr_q[PTR_W-1:0]] <= wdata_i;
    end
  end
endmodule

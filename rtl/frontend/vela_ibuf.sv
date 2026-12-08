// SPDX-License-Identifier: MIT
// Vela-RV64 Superscalar Instruction Buffer (IBuf, parameterized ENQ_W & depth)
// Enqueues up to ENQ_W compacted packets/cycle from IFU (4 or 8), dequeues up to
// VELA_DECODE_W packets/cycle to Decode/Rename with 1-cycle flush/mispredict clear.

`timescale 1ns/1ps
`include "vela_defs.svh"

module vela_ibuf #(
  parameter int ENQ_W           = VELA_FETCH_W,
  parameter int PTR_W           = 4,
  parameter int DEQ_FEED_W      = VELA_DECODE_W,
  parameter bit CFG_IBUF_BYPASS = 1'b1
) (
  input  logic                                clk_i,
  input  logic                                rst_ni,
  input  logic                                flush_i,
  input  logic                                br_mispred_i,

  // IFU -> IBuf (must be compacted from slot 0 upward)
  input  if_ibuf_pkt_t [ENQ_W-1:0]            enq_pkt_i,
  output logic [PTR_W:0]                      free_cnt_o,

  // IBuf -> Decode/Rename (up to DEQ_FEED_W raw packets for Macro-Op Fusion)
  output if_ibuf_pkt_t [DEQ_FEED_W-1:0]       deq_pkt_o,
  input  logic                                deq_fire_i,
  input  logic [2:0]                          deq_pop_cnt_i
);
  localparam int ENTRIES   = (1 << PTR_W);
  localparam int ENQ_IDX_W = (ENQ_W > 1) ? $clog2(ENQ_W) : 1;

  if_ibuf_pkt_t mem_q [0:ENTRIES-1];
  logic [PTR_W:0] head_q;
  logic [PTR_W:0] tail_q;

  logic [PTR_W:0] used_cnt;
  logic [3:0]     enq_cnt;
  logic [2:0]     avail_deq_cnt;
  logic [2:0]     eff_pop_cnt;
  logic           bypass_ok_c;

  assign used_cnt    = tail_q - head_q;
  assign free_cnt_o  = ENTRIES[PTR_W:0] - used_cnt;
  assign bypass_ok_c = CFG_IBUF_BYPASS && !flush_i && !br_mispred_i;

  always_comb begin
    enq_cnt = 4'd0;
    for (int i = 0; i < ENQ_W; i++) begin
      if (enq_pkt_i[i].valid) enq_cnt = enq_cnt + 4'd1;
    end

    avail_deq_cnt = 3'd0;
    for (int i = 0; i < DEQ_FEED_W; i++) begin
      if (used_cnt > i[PTR_W:0]) begin
        logic [PTR_W-1:0] ridx;
        ridx          = head_q[PTR_W-1:0] + i[PTR_W-1:0];
        deq_pkt_o[i]  = mem_q[ridx];
        avail_deq_cnt = avail_deq_cnt + 3'd1;
      end else if (bypass_ok_c) begin
        logic [PTR_W:0] enq_off;
        enq_off = i[PTR_W:0] - used_cnt;
        if ((enq_off < ENQ_W[PTR_W:0]) && enq_pkt_i[enq_off[ENQ_IDX_W-1:0]].valid) begin
          deq_pkt_o[i]  = enq_pkt_i[enq_off[ENQ_IDX_W-1:0]];
          avail_deq_cnt = avail_deq_cnt + 3'd1;
        end else begin
          deq_pkt_o[i]  = '0;
        end
      end else begin
        deq_pkt_o[i] = '0;
      end
    end
  end

  assign eff_pop_cnt = (deq_pop_cnt_i <= avail_deq_cnt) ? deq_pop_cnt_i : avail_deq_cnt;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      head_q <= {(PTR_W+1){1'b0}};
      tail_q <= {(PTR_W+1){1'b0}};
    end else if (flush_i || br_mispred_i) begin
      head_q <= {(PTR_W+1){1'b0}};
      tail_q <= {(PTR_W+1){1'b0}};
    end else begin
      if (deq_fire_i && (eff_pop_cnt != 3'd0)) begin
        head_q <= head_q + {{(PTR_W-2){1'b0}}, eff_pop_cnt};
      end
      if (enq_cnt != 4'd0) begin
        tail_q <= tail_q + {{(PTR_W-3){1'b0}}, enq_cnt};
      end
    end
  end

  // Direct O(1)-depth write indexing (relies on compacted enq_pkt_i[0..enq_cnt-1])
  always_ff @(posedge clk_i) begin
    if (!flush_i && !br_mispred_i) begin
      for (int i = 0; i < ENQ_W; i++) begin
        if (enq_pkt_i[i].valid) begin
          logic [PTR_W-1:0] widx;
          widx        = tail_q[PTR_W-1:0] + i[PTR_W-1:0];
          mem_q[widx] <= enq_pkt_i[i];
        end
      end
    end
  end

`ifndef VELA_NO_RVFI
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      // No checks during reset
    end else if (!flush_i && !br_mispred_i) begin
      for (int i = 1; i < ENQ_W; i++) begin
        if (enq_pkt_i[i].valid && !enq_pkt_i[i-1].valid) begin
          $error("vela_ibuf: non-compacted enq_pkt_i at slot %0d", i);
        end
      end
    end
  end
`endif
endmodule

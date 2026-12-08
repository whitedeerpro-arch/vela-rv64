// SPDX-License-Identifier: MIT
// Vela-RV64 Generic O(log2 N) Tree Leading-Zero Counter
//
//   cnt_o  = number of leading zeros of in_i (counted from the MSB), valid when !zero_o
//   zero_o = (in_i == 0)
//
// Balanced binary tree of (valid, count) nodes: a node's count is {0, cnt_hi} when its
// upper half holds a one, else {1, cnt_lo}. Non power-of-two widths are padded with
// zeros below the LSB (does not change the count of a non-zero input).

`timescale 1ns/1ps

module vela_lzc #(
  parameter int WIDTH = 64,
  parameter int CNT_W = (WIDTH <= 1) ? 1 : $clog2(WIDTH + 1)
) (
  input  logic [WIDTH-1:0] in_i,
  output logic [CNT_W-1:0] cnt_o,
  output logic             zero_o
);
  localparam int LG = (WIDTH <= 1) ? 1 : $clog2(WIDTH);
  localparam int NP = 1 << LG;

  always_comb begin
    logic [NP-1:0]         v_c, v_n;
    logic [NP-1:0][LG-1:0] c_c, c_n;
    v_c = {NP{1'b0}};
    c_c = '0;
    for (int i = 0; i < NP; i++) begin
      if (i >= NP - WIDTH) v_c[i] = in_i[i - (NP - WIDTH)];
    end
    v_n = v_c;
    c_n = c_c;
    for (int l = 0; l < LG; l++) begin
      v_n = {NP{1'b0}};
      c_n = '0;
      for (int j = 0; j < (NP >> (l + 1)); j++) begin
        v_n[j] = v_c[2*j+1] | v_c[2*j];
        for (int b = 0; b < LG; b++) begin
          if (b < l)       c_n[j][b] = v_c[2*j+1] ? c_c[2*j+1][b] : c_c[2*j][b];
          else if (b == l) c_n[j][b] = ~v_c[2*j+1];
        end
      end
      v_c = v_n;
      c_c = c_n;
    end
    zero_o = ~v_c[0];
    cnt_o  = '0;
    cnt_o[LG-1:0] = c_c[0];
  end

endmodule

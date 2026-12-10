// SPDX-License-Identifier: MIT
// Vela-RV64 Generic Wallace-Style 3:2 Carry-Save Reduction Tree
//
// Reduces N_IN rows (W bits each, modulo 2^W) to N_OUT rows using layers of full-width
// 3:2 counters (every complete triple of rows -> sum row + carry row << 1; leftover rows
// pass through). Constant/zero bits are folded by RTL coding, so sparse partial-product
// matrices (e.g. Booth rows) cost only the populated columns. Depth = ceil(log1.5(N_IN/N_OUT)).
// Rows are packed into one vector: row r occupies rows_i[r*W +: W].

`timescale 1ns/1ps

module vela_csa_tree #(
  parameter int N_IN  = 8,
  parameter int N_OUT = 2,
  parameter int W     = 64
) (
  input  logic [N_IN*W-1:0]  rows_i,
  output logic [N_OUT*W-1:0] rows_o
);
  // Row count after `lvl` reduction layers
  function automatic int rows_after(input int lvl);
    int n;
    n = N_IN;
    for (int k = 0; k < 64; k++) begin
      if (k < lvl && n > N_OUT) n = 2 * (n / 3) + (n % 3);
    end
    return n;
  endfunction

  function automatic int num_levels();
    int n, lv;
    n  = N_IN;
    lv = 0;
    for (int k = 0; k < 64; k++) begin
      if (n > N_OUT) begin
        n  = 2 * (n / 3) + (n % 3);
        lv = lv + 1;
      end
    end
    return lv;
  endfunction

  localparam int LEVELS = num_levels();

  always_comb begin
    logic [N_IN-1:0][W-1:0] cur, nxt;
    int n;
    for (int r = 0; r < N_IN; r++) cur[r] = rows_i[r*W +: W];
    for (int l = 0; l < LEVELS; l++) begin
      n   = rows_after(l);
      nxt = '0;
      for (int g = 0; g < N_IN / 3; g++) begin
        if (3 * g + 2 < n) begin
          nxt[2*g]   = cur[3*g] ^ cur[3*g+1] ^ cur[3*g+2];
          nxt[2*g+1] = ((cur[3*g] & cur[3*g+1]) | (cur[3*g] & cur[3*g+2]) |
                        (cur[3*g+1] & cur[3*g+2])) << 1;
        end
      end
      for (int r = 0; r < 2; r++) begin
        if (r < (n % 3)) nxt[2*(n/3) + r] = cur[3*(n/3) + r];
      end
      cur = nxt;
    end
    for (int r = 0; r < N_OUT; r++) rows_o[r*W +: W] = cur[r];
  end

endmodule

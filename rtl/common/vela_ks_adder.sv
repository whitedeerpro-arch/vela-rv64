// SPDX-License-Identifier: MIT
// Vela-RV64 Generic Compound Kogge-Stone Adder (any WIDTH)
//
//   sum0_o = a_i + b_i          (carry-in 0), cout0_o its carry-out
//   sum1_o = a_i + b_i + 1      (carry-in 1), cout1_o its carry-out
//
// A single O(log2 N) prefix tree produces BOTH results (compound adder), which the
// FPU uses for: two's-complement negation-free magnitude select (x+~y vs x+~y+1),
// rounding increment pre-computation and carry-select upper halves.
// Written as constant-bound loops over local vectors so that tooling -> tooling/ABC keeps the
// log-depth prefix structure (behavioral `+` maps to a ripple chain on this flow).

`timescale 1ns/1ps

module vela_ks_adder #(
  parameter int WIDTH = 64
) (
  input  logic [WIDTH-1:0] a_i,
  input  logic [WIDTH-1:0] b_i,
  output logic [WIDTH-1:0] sum0_o,
  output logic [WIDTH-1:0] sum1_o,
  output logic             cout0_o,
  output logic             cout1_o
);
  localparam int LG = (WIDTH <= 1) ? 1 : $clog2(WIDTH);

  logic [WIDTH-1:0] p0;
  logic [WIDTH-1:0] gg; // group generate  G[i:0]
  logic [WIDTH-1:0] pp; // group propagate P[i:0]

  always_comb begin
    logic [WIDTH-1:0] g_c, p_c, g_n, p_n;
    p0  = a_i ^ b_i;
    g_c = a_i & b_i;
    p_c = p0;
    for (int l = 0; l < LG; l++) begin
      for (int i = 0; i < WIDTH; i++) begin
        if (i >= (1 << l)) begin
          g_n[i] = g_c[i] | (p_c[i] & g_c[i - (1 << l)]);
          p_n[i] = p_c[i] & p_c[i - (1 << l)];
        end else begin
          g_n[i] = g_c[i];
          p_n[i] = p_c[i];
        end
      end
      g_c = g_n;
      p_c = p_n;
    end
    gg = g_c;
    pp = p_c;
  end

  always_comb begin
    for (int i = 0; i < WIDTH; i++) begin
      if (i == 0) begin
        sum0_o[i] = p0[i];
        sum1_o[i] = ~p0[i];
      end else begin
        sum0_o[i] = p0[i] ^ gg[i-1];
        sum1_o[i] = p0[i] ^ (gg[i-1] | pp[i-1]);
      end
    end
  end

  assign cout0_o = gg[WIDTH-1];
  assign cout1_o = gg[WIDTH-1] | pp[WIDTH-1];

endmodule

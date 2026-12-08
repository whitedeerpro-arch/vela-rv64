// SPDX-License-Identifier: MIT
// Vela-RV64 Unsigned N x N Radix-4 Booth Multiplier Front-End (+ partial CSA reduction)
//
//   Sum of the NOUT output rows == a_i * b_i  (mod 2^PW)
//
// - Radix-4 (modified) Booth recoding of b_i into ND = floor(N/2)+1 digits in {-2..+2}
//   (the zero-extended top digit is never negative, so no correction row is needed).
// - Each partial product is emitted in the sign-extension-free form {~s, x[N:0]} at offset
//   2i; the deferred two's-complement "+1" of a negative row is injected into the empty LSB
//   slot of the next row, and all the "-2^(N+1+2i)" sign-extension constants are folded
//   into ONE constant row -> ND + 1 rows total (28 rows for N=53).
// - The rows are reduced by a Wallace 3:2 tree down to NOUT rows (NOUT=2 gives the classic
//   carry-save product; larger NOUT lets the caller cut the tree with a pipeline register).
// NOTE: the carry-save rows only satisfy the sum modulo 2^PW. A consumer that merges them
// with wider data must apply a carry-out correction (see vela_fpu_fma, F3).

`timescale 1ns/1ps

module vela_booth_mul #(
  parameter int N    = 53,
  parameter int PW   = 2 * N + 2,
  parameter int NOUT = 2
) (
  input  logic [N-1:0]       a_i,
  input  logic [N-1:0]       b_i,
  output logic [NOUT*PW-1:0] rows_o
);
  localparam int ND    = N / 2 + 1;  // Booth digits
  localparam int NROWS = ND + 1;     // + constant row

  logic [NROWS*PW-1:0] pp_rows;

  always_comb begin
    logic [N+2:0]   bx;       // {0.., b, 0} : bx[k+1] = b[k], bx[0] = b[-1] = 0
    logic [ND-1:0]  neg;
    logic [N:0]     mag;      // |digit| * a  (N+1 bits)
    logic [N+1:0]   prow;     // {~s, x[N:0]}
    logic [PW-1:0]  row;
    logic [PW-1:0]  cst;
    logic [PW-1:0]  one;
    logic           b_hi, b_mid, b_lo, d_one, d_two;

    bx  = '0;
    bx[N:1] = b_i;
    one = {{(PW-1){1'b0}}, 1'b1};
    cst = '0;
    neg = '0;
    pp_rows = '0;

    for (int i = 0; i < ND; i++) begin
      b_hi  = bx[2*i+2];
      b_mid = bx[2*i+1];
      b_lo  = bx[2*i];
      d_one = b_mid ^ b_lo;
      d_two = (b_hi & ~b_mid & ~b_lo) | (~b_hi & b_mid & b_lo);
      neg[i] = b_hi & ~(b_mid & b_lo);
      mag = ({(N+1){d_one}} & {1'b0, a_i}) | ({(N+1){d_two}} & {a_i, 1'b0});
      prow = {~neg[i], (neg[i] ? ~mag : mag)};
      row = '0;
      row[2*i +: (N+2)] = prow;
      if (i > 0) row[2*i-2] = neg[i-1];
      pp_rows[i*PW +: PW] = row;
      cst = cst - (one << (N + 1 + 2 * i));
    end
    pp_rows[ND*PW +: PW] = cst;
  end

  vela_csa_tree #(
    .N_IN  (NROWS),
    .N_OUT (NOUT),
    .W     (PW)
  ) u_tree (
    .rows_i (pp_rows),
    .rows_o (rows_o)
  );

endmodule

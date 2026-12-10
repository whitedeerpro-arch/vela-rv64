// SPDX-License-Identifier: MIT
// Vela-RV64 Parameterized Age-Matrix Oldest-Ready Selector
// age_i[i][j] == 1 means entry i is strictly older than entry j.

`timescale 1ns/1ps

module vela_age_select #(
  parameter int ENTRIES = 16,
  parameter int IDX_W   = 4
) (
  input  logic [ENTRIES-1:0]              ready_i,
  input  logic [ENTRIES-1:0][ENTRIES-1:0] age_i,
  output logic                            valid_o,
  output logic [ENTRIES-1:0]              grant_oh_o,
  output logic [IDX_W-1:0]                grant_idx_o
);
  logic [ENTRIES-1:0]              older_ready_exists;
  logic [ENTRIES-1:0][ENTRIES-1:0] older_mask;

  always_comb begin
    for (int i = 0; i < ENTRIES; i++) begin
      for (int j = 0; j < ENTRIES; j++) begin
        older_mask[i][j] = (j != i) ? (ready_i[j] & age_i[j][i]) : 1'b0;
      end
      older_ready_exists[i] = |older_mask[i];
      grant_oh_o[i]         = ready_i[i] & ~older_ready_exists[i];
    end
    valid_o = |grant_oh_o;
    for (int b = 0; b < IDX_W; b++) begin
      logic [ENTRIES-1:0] bit_mask;
      for (int i = 0; i < ENTRIES; i++) begin
        bit_mask[i] = i[b] ? grant_oh_o[i] : 1'b0;
      end
      grant_idx_o[b] = |bit_mask;
    end
  end
endmodule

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
  logic [ENTRIES-1:0] older_ready_exists;

  always_comb begin
    valid_o     = 1'b0;
    grant_oh_o  = {ENTRIES{1'b0}};
    grant_idx_o = {IDX_W{1'b0}};
    for (int i = 0; i < ENTRIES; i++) begin
      older_ready_exists[i] = 1'b0;
      for (int j = 0; j < ENTRIES; j++) begin
        if ((j != i) && ready_i[j] && age_i[j][i]) begin
          older_ready_exists[i] = 1'b1;
        end
      end
      grant_oh_o[i] = ready_i[i] & ~older_ready_exists[i];
    end
    for (int i = 0; i < ENTRIES; i++) begin
      if (grant_oh_o[i]) begin
        valid_o     = 1'b1;
        grant_idx_o = i[IDX_W-1:0];
      end
    end
  end
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 NS16550A-Compatible UART (1-Byte Register Spacing)
// QEMU riscv64 virt compatible (SOC_UART0_BASE = 0x1000_0000):
//   - 0: THR (WO, DLAB=0) / RBR (RO, DLAB=0) / DLL (RW, DLAB=1)
//   - 1: IER (RW, DLAB=0) / DLM (RW, DLAB=1)
//   - 2: IIR (RO) / FCR (WO)
//   - 3: LCR (RW, bit 7 = DLAB)
//   - 4: MCR (RW, bit 4 = LOOP)
//   - 5: LSR (RO, DR=bit0, THRE=bit5=1, TEMT=bit6=1)
//   - 6: MSR (RO)
//   - 7: SCR (RW)
// Exposes 1-cycle host console TX pulse (tx_valid_o/tx_byte_o), RX push
// (rx_valid_i/rx_byte_i) into a 16-byte RX FIFO, and level-sensitive irq_o.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"
`include "vela_mem_defs.svh"

module vela_uart16550 (
  input  logic                clk_i,
  input  logic                rst_ni,

  // 64-bit MMIO Slave Port (1-byte register spacing packed in 64-bit lanes)
  input  mmio_req_t           req_i,
  output mmio_rsp_t           rsp_o,

  // Host / Simulation Console TX & RX Streams
  output logic                tx_valid_o,
  output logic [7:0]          tx_byte_o,
  input  logic                rx_valid_i,
  input  logic [7:0]          rx_byte_i,

  // Interrupt Output (to PLIC SOC_IRQ_UART0)
  output logic                irq_o
);
  localparam int RX_FIFO_DEPTH = 16;
  localparam int RX_PTR_W      = 4;

  // 16550A Register State
  logic [7:0]  dll_q;
  logic [7:0]  dlm_q;
  logic [3:0]  ier_q;
  logic        fcr_fifo_en_q;
  logic [7:0]  lcr_q;
  logic [4:0]  mcr_q;
  logic [7:0]  scr_q;
  logic        thre_ip_q;

  // 16-byte RX FIFO
  logic [7:0]           rx_fifo_q [0:RX_FIFO_DEPTH-1];
  logic [RX_PTR_W-1:0]  rx_head_q;
  logic [RX_PTR_W-1:0]  rx_tail_q;
  logic [RX_PTR_W:0]    rx_cnt_q;

  // Registered Outputs
  mmio_rsp_t   rsp_q;
  logic        tx_valid_q;
  logic [7:0]  tx_byte_q;

  assign rsp_o      = rsp_q;
  assign tx_valid_o = tx_valid_q;
  assign tx_byte_o  = tx_byte_q;

  // Status & Interrupt Computation
  logic        lcr_dlab;
  logic        rx_not_empty;
  logic        rx_full;
  logic        irq_rx_pend;
  logic        irq_tx_pend;
  logic [7:0]  iir_val;
  logic [7:0]  lsr_val;
  logic [7:0]  msr_val;
  logic [7:0]  rbr_byte;

  assign lcr_dlab     = lcr_q[7];
  assign rx_not_empty = (rx_cnt_q != {(RX_PTR_W+1){1'b0}});
  assign rx_full      = (rx_cnt_q == RX_FIFO_DEPTH[RX_PTR_W:0]);
  assign irq_rx_pend  = ier_q[0] && rx_not_empty;
  assign irq_tx_pend  = ier_q[1] && thre_ip_q;
  assign irq_o        = irq_rx_pend || irq_tx_pend;

  assign rbr_byte = rx_not_empty ? rx_fifo_q[rx_head_q] : 8'h00;
  assign lsr_val  = {1'b0, 1'b1, 1'b1, 4'b0000, rx_not_empty};
  assign msr_val  = mcr_q[4] ? {mcr_q[3], mcr_q[2], mcr_q[0], mcr_q[1], 4'b0000} : 8'hB0;

  always_comb begin
    logic [3:0] iir_id;
    if (irq_rx_pend) begin
      iir_id = 4'b0100; // Received Data Available
    end else if (irq_tx_pend) begin
      iir_id = 4'b0010; // THR Empty
    end else begin
      iir_id = 4'b0001; // No interrupt pending
    end
    iir_val = {fcr_fifo_en_q, fcr_fifo_en_q, 2'b00, iir_id};
  end

  // Address & Side-Effect Decode (offsets 0..7 live in dword 0: addr[7:3] == 0)
  logic        in_reg_window;
  logic [2:0]  reg_off;
  logic        rbr_rd;
  logic        iir_rd;
  logic        thr_wr;
  logic        loop_push;

  assign in_reg_window = (req_i.addr[7:3] == 5'd0);
  assign reg_off       = req_i.addr[2:0];

  // RBR read pop: byte 0 read when DLAB == 0
  assign rbr_rd = req_i.valid && !req_i.we && in_reg_window && !lcr_dlab &&
                  (reg_off == 3'd0) && ((req_i.wstrb == 8'h00) || req_i.wstrb[0]);

  // IIR read: clears THRE pending when THRE is the reported interrupt
  assign iir_rd = req_i.valid && !req_i.we && in_reg_window &&
                  ((reg_off == 3'd2) || ((reg_off == 3'd0) && req_i.wstrb[2]));

  // THR write: byte 0 write when DLAB == 0
  assign thr_wr    = req_i.valid && req_i.we && in_reg_window && !lcr_dlab && req_i.wstrb[0];
  assign loop_push = thr_wr && mcr_q[4];

  // Packed 64-bit read response (each register placed in its exact byte lane 0..7)
  logic [63:0] rd_word;
  assign rd_word = {
    scr_q,
    msr_val,
    lsr_val,
    {3'b000, mcr_q},
    lcr_q,
    iir_val,
    lcr_dlab ? dlm_q : {4'b0000, ier_q},
    lcr_dlab ? dll_q : rbr_byte
  };

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      dll_q         <= 8'h00;
      dlm_q         <= 8'h00;
      ier_q         <= 4'h0;
      fcr_fifo_en_q <= 1'b0;
      lcr_q         <= 8'h00;
      mcr_q         <= 5'h00;
      scr_q         <= 8'h00;
      thre_ip_q     <= 1'b1;
      rx_head_q     <= {RX_PTR_W{1'b0}};
      rx_tail_q     <= {RX_PTR_W{1'b0}};
      rx_cnt_q      <= {(RX_PTR_W+1){1'b0}};
      rsp_q         <= '0;
      tx_valid_q    <= 1'b0;
      tx_byte_q     <= 8'h00;
    end else begin
      logic        do_rx_reset;
      logic        do_rx_pop;
      logic        do_rx_push;
      logic [7:0]  rx_push_byte;

      // Default 1-cycle TX pulse deasserted
      tx_valid_q <= 1'b0;

      // Default MMIO response
      rsp_q       <= '0;
      rsp_q.valid <= req_i.valid;
      rsp_q.err   <= 1'b0;

      do_rx_reset  = req_i.valid && req_i.we && in_reg_window && req_i.wstrb[2] && req_i.wdata[17];
      do_rx_pop    = rbr_rd && rx_not_empty && !do_rx_reset;
      do_rx_push   = !do_rx_reset && (loop_push || (!mcr_q[4] && rx_valid_i)) && (!rx_full || do_rx_pop);
      rx_push_byte = loop_push ? req_i.wdata[7:0] : rx_byte_i;

      // RX FIFO Update
      if (do_rx_reset) begin
        rx_head_q <= {RX_PTR_W{1'b0}};
        rx_tail_q <= {RX_PTR_W{1'b0}};
        rx_cnt_q  <= {(RX_PTR_W+1){1'b0}};
      end else begin
        if (do_rx_push) begin
          rx_fifo_q[rx_tail_q] <= rx_push_byte;
          rx_tail_q            <= rx_tail_q + {{(RX_PTR_W-1){1'b0}}, 1'b1};
        end
        if (do_rx_pop) begin
          rx_head_q <= rx_head_q + {{(RX_PTR_W-1){1'b0}}, 1'b1};
        end
        if (do_rx_push && !do_rx_pop) begin
          rx_cnt_q <= rx_cnt_q + {{RX_PTR_W{1'b0}}, 1'b1};
        end else if (!do_rx_push && do_rx_pop) begin
          rx_cnt_q <= rx_cnt_q - {{RX_PTR_W{1'b0}}, 1'b1};
        end
      end

      // MMIO Read / Write Handling
      if (req_i.valid) begin
        if (req_i.we) begin
          if (in_reg_window) begin
            // Byte 0: DLL (DLAB=1) or THR (DLAB=0)
            if (req_i.wstrb[0]) begin
              if (lcr_dlab) begin
                dll_q <= req_i.wdata[7:0];
              end else begin
                if (!mcr_q[4]) begin
                  tx_valid_q <= 1'b1;
                  tx_byte_q  <= req_i.wdata[7:0];
                end
                thre_ip_q <= 1'b1;
              end
            end

            // Byte 1: DLM (DLAB=1) or IER (DLAB=0)
            if (req_i.wstrb[1]) begin
              if (lcr_dlab) begin
                dlm_q <= req_i.wdata[15:8];
              end else begin
                ier_q <= req_i.wdata[11:8];
                if (req_i.wdata[9]) begin
                  thre_ip_q <= 1'b1;
                end
              end
            end

            // Byte 2: FCR (WO)
            if (req_i.wstrb[2]) begin
              fcr_fifo_en_q <= req_i.wdata[16];
            end

            // Byte 3: LCR (RW)
            if (req_i.wstrb[3]) begin
              lcr_q <= req_i.wdata[31:24];
            end

            // Byte 4: MCR (RW)
            if (req_i.wstrb[4]) begin
              mcr_q <= req_i.wdata[36:32];
            end

            // Byte 5 (LSR) & Byte 6 (MSR) are RO

            // Byte 7: SCR (RW)
            if (req_i.wstrb[7]) begin
              scr_q <= req_i.wdata[63:56];
            end
          end
        end else begin
          rsp_q.rdata <= in_reg_window ? rd_word : {VELA_XLEN{1'b0}};
          if (iir_rd && !irq_rx_pend && irq_tx_pend) begin
            thre_ip_q <= 1'b0;
          end
        end
      end
    end
  end

  wire unused_uart_ok = (^req_i.addr[VELA_PADDR_W-1:8]) ^ (^req_i.wdata[55:37]) ^
                        (^req_i.wdata[23:18]) ^ (^req_i.wstrb[6:5]);
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 64-bit Privileged v1.12 + Hypervisor v1.0 (H) CSR File & Trap Controller
// Supports RV64 M/HS/U/VS/VU, Sv39 + Sv39x4 (satp/vsatp/hgatp), transparent V=1
// s* <-> vs* CSR aliasing, 3-level trap/interrupt delegation (M -> HS -> VS),
// Virtual Instruction (cause=22) vs Illegal Instruction (cause=2) priority,
// Zkr (seed + mseccfg), RV64FD FPU CSRs, and RVV hooks.

`timescale 1ns/1ps
`include "vela_defs.svh"
`include "vela_csr_defs.svh"

module vela_csr64 (
  input  logic                    clk_i,
  input  logic                    rst_ni,

  // External interrupts & CLINT mtime
  input  logic                    irq_meip_i,
  input  logic                    irq_mtip_i,
  input  logic                    irq_msip_i,
  input  logic                    irq_seip_i,
  input  logic [63:0]             mtime_i,

  // Commit-time CSR instruction execution (ROB head serialized)
  input  logic                    csr_valid_i,
  input  logic [2:0]              csr_funct3_i,
  input  logic [11:0]             csr_addr_i,
  input  logic [VELA_XLEN-1:0]      csr_wdata_i,
  input  logic                    csr_rs1_zero_i,
  output logic [VELA_XLEN-1:0]      csr_rdata_o,
  output logic                    csr_illegal_o,
  output logic                    csr_virt_insn_o,

  // Commit-time trap / interrupt / MRET / SRET / counters / accrued fflags
  input  logic [2:0]              commit_cnt_i,   // 0..VELA_COMMIT_W retired non-trap insns
  input  logic                    fflags_we_i,
  input  logic [4:0]              fflags_or_i,
  input  logic                    fp_dirty_i,
  input  logic                    vec_dirty_i,
  // RVV 1.0 VPU-128 CSR update pulses (ROB-head non-speculative)
  input  logic                    vtype_we_i,
  input  logic [VELA_XLEN-1:0]      vtype_wdata_i,
  input  logic                    vl_we_i,
  input  logic [VELA_XLEN-1:0]      vl_wdata_i,
  input  logic                    vstart_we_i,
  input  logic [VELA_XLEN-1:0]      vstart_wdata_i,
  input  logic                    vxsat_we_i,
  input  logic                    vxsat_wdata_i,
  input  logic                    trap_valid_i,
  input  logic                    trap_is_intr_i,
  input  logic [4:0]              trap_cause_i,
  input  logic [VELA_XLEN-1:0]      trap_pc_i,
  input  logic [VELA_XLEN-1:0]      trap_tval_i,
  input  logic [VELA_XLEN-1:0]      trap_tval2_i,
  input  logic                    trap_gva_i,
  input  logic                    mret_valid_i,
  input  logic                    sret_valid_i,

  // Resolved trap/return PC & live CSR broadcast
  output logic [VELA_XLEN-1:0]      trap_target_pc_o,
  output csr_live_t               csr_live_o
);
  // Architectural privilege & virtualization state (M / HS / U / VS / VU)
  logic [1:0]  priv_q;
  logic        v_mode_q;

  // Machine CSRs
  logic [63:0] mstatus_q;
  logic [63:0] medeleg_q;
  logic [63:0] mideleg_q;
  logic [63:0] mie_q;
  logic [63:0] mtvec_q;
  logic [63:0] mcounteren_q;
  logic [63:0] menvcfg_q;
  logic [63:0] mcountinhibit_q;
  logic [63:0] mscratch_q;
  logic [63:0] mepc_q;
  logic [63:0] mcause_q;
  logic [63:0] mtval_q;
  logic [63:0] mtinst_q;
  logic [63:0] mtval2_q;
  logic [63:0] mip_sw_q;
  logic [63:0] mseccfg_q;
  logic [63:0] mcycle_q;
  logic [63:0] minstret_q;
  logic [63:0] pmpcfg0_q, pmpcfg2_q;
  logic [63:0] pmpaddr_q [0:15];

  // Supervisor (HS) CSRs
  logic [63:0] stvec_q;
  logic [63:0] scounteren_q;
  logic [63:0] senvcfg_q;
  logic [63:0] sscratch_q;
  logic [63:0] sepc_q;
  logic [63:0] scause_q;
  logic [63:0] stval_q;
  logic [63:0] satp_q;

  // Hypervisor (H v1.0) CSRs
  logic [63:0] hstatus_q;
  logic [63:0] hedeleg_q;
  logic [63:0] hideleg_q;
  logic [63:0] htimedelta_q;
  logic [63:0] hcounteren_q;
  logic [63:0] henvcfg_q;
  logic [63:0] htval_q;
  logic [63:0] hvip_q;
  logic [63:0] htinst_q;
  logic [63:0] hgatp_q;

  // Virtual Supervisor (VS) CSRs
  logic [63:0] vsstatus_q;
  logic [63:0] vstvec_q;
  logic [63:0] vsscratch_q;
  logic [63:0] vsepc_q;
  logic [63:0] vscause_q;
  logic [63:0] vstval_q;
  logic [63:0] vsatp_q;

  // FP & Zkr CSRs
  logic [7:0]  fcsr_q;       // {frm[2:0], fflags[4:0]}
  logic [31:0] seed_lfsr_q;  // Deterministic hardware entropy source for Zkr SEED CSR

  // Preserved V CSR placeholders
  logic [63:0] vtype_q, vl_q, vstart_q;
  logic [2:0]  vcsr_q;       // {vxrm[1:0], vxsat}

  // --------------------------------------------------------------------------
  // Live MIP / MSTATUS / VSSTATUS / HSTATUS Composition
  // --------------------------------------------------------------------------
  logic [63:0] mip_live;
  always_comb begin
    mip_live = mip_sw_q | (VELA_ENABLE_H ? (hvip_q & IRQ_VS_MASK) : 64'd0);
    mip_live[IRQ_MEI_BIT] = irq_meip_i;
    mip_live[IRQ_MTI_BIT] = irq_mtip_i;
    mip_live[IRQ_MSI_BIT] = irq_msip_i;
    mip_live[IRQ_SEI_BIT] = mip_sw_q[IRQ_SEI_BIT] | irq_seip_i;
  end

  logic [63:0] mstatus_live;
  logic        sd_bit;
  assign sd_bit = (mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b11) ||
                  (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b11);
  assign mstatus_live = (mstatus_q & ~64'h8000_000F_0000_0000) | MSTATUS_XL_FIXED |
                        {sd_bit, 63'd0};

  logic [63:0] vsstatus_live;
  logic        vs_sd_bit;
  assign vs_sd_bit = (vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b11) ||
                     (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b11);
  assign vsstatus_live = (vsstatus_q & SSTATUS_WR_MASK) | 64'h0000_0002_0000_0000 |
                         {vs_sd_bit, 63'd0};

  logic [63:0] hstatus_live;
  assign hstatus_live = (hstatus_q & HSTATUS_WR_MASK) | HSTATUS_XL_FIXED;

  // VSIE / VSIP bit-shifted views (bits [9,5,1] <-> [10,6,2] masked by hideleg)
  logic [63:0] vsie_view, vsip_view;
  always_comb begin
    vsie_view = 64'd0;
    vsip_view = 64'd0;
    vsie_view[IRQ_SEI_BIT] = mie_q[IRQ_VSEI_BIT]    & hideleg_q[IRQ_VSEI_BIT];
    vsie_view[IRQ_STI_BIT] = mie_q[IRQ_VSTI_BIT]    & hideleg_q[IRQ_VSTI_BIT];
    vsie_view[IRQ_SSI_BIT] = mie_q[IRQ_VSSI_BIT]    & hideleg_q[IRQ_VSSI_BIT];
    vsip_view[IRQ_SEI_BIT] = mip_live[IRQ_VSEI_BIT] & hideleg_q[IRQ_VSEI_BIT];
    vsip_view[IRQ_STI_BIT] = mip_live[IRQ_VSTI_BIT] & hideleg_q[IRQ_VSTI_BIT];
    vsip_view[IRQ_SSI_BIT] = mip_live[IRQ_VSSI_BIT] & hideleg_q[IRQ_VSSI_BIT];
  end

  // --------------------------------------------------------------------------
  // 3-Level Pending Interrupt Priority Arbitration (Priv v1.12 + H v1.0 §9.4.5)
  // --------------------------------------------------------------------------
  logic [63:0] m_pend_irqs;
  logic [63:0] hs_pend_irqs;
  logic [63:0] vs_pend_irqs;
  logic        m_irq_en;
  logic        hs_irq_en;
  logic        vs_irq_en;
  logic        irq_pending_c;
  logic [3:0]  irq_cause_c;
  logic [1:0]  irq_target_c; // 2'd3 = M, 2'd1 = HS, 2'd2 = VS

  assign m_irq_en     = (priv_q < PRIV_M) || mstatus_q[MSTATUS_MIE_BIT];
  assign hs_irq_en    = v_mode_q || (priv_q < PRIV_S) ||
                        ((priv_q == PRIV_S) && mstatus_q[MSTATUS_SIE_BIT]);
  assign vs_irq_en    = VELA_ENABLE_H && v_mode_q &&
                        ((priv_q == PRIV_U) || vsstatus_q[MSTATUS_SIE_BIT]);
  assign m_pend_irqs  = mip_live & mie_q & ~mideleg_q;
  assign hs_pend_irqs = mip_live & mie_q & mideleg_q & ~(VELA_ENABLE_H ? hideleg_q : 64'd0);
  assign vs_pend_irqs = VELA_ENABLE_H ? (mip_live & mie_q & mideleg_q & hideleg_q) : 64'd0;

  always_comb begin
    irq_pending_c = 1'b0;
    irq_cause_c   = 4'd0;
    irq_target_c  = 2'd3;

    if (m_irq_en && (m_pend_irqs != 64'd0)) begin
      irq_pending_c = 1'b1;
      irq_target_c  = 2'd3;
      if      (m_pend_irqs[IRQ_MEI_BIT])  irq_cause_c = 4'd11;
      else if (m_pend_irqs[IRQ_MSI_BIT])  irq_cause_c = 4'd3;
      else if (m_pend_irqs[IRQ_MTI_BIT])  irq_cause_c = 4'd7;
      else if (m_pend_irqs[IRQ_SEI_BIT])  irq_cause_c = 4'd9;
      else if (m_pend_irqs[IRQ_SSI_BIT])  irq_cause_c = 4'd1;
      else if (m_pend_irqs[IRQ_STI_BIT])  irq_cause_c = 4'd5;
      else if (m_pend_irqs[IRQ_SGEI_BIT]) irq_cause_c = 4'd12;
      else if (m_pend_irqs[IRQ_VSEI_BIT]) irq_cause_c = 4'd10;
      else if (m_pend_irqs[IRQ_VSSI_BIT]) irq_cause_c = 4'd2;
      else if (m_pend_irqs[IRQ_VSTI_BIT]) irq_cause_c = 4'd6;
    end else if (hs_irq_en && (hs_pend_irqs != 64'd0)) begin
      irq_pending_c = 1'b1;
      irq_target_c  = 2'd1;
      if      (hs_pend_irqs[IRQ_SEI_BIT])  irq_cause_c = 4'd9;
      else if (hs_pend_irqs[IRQ_SSI_BIT])  irq_cause_c = 4'd1;
      else if (hs_pend_irqs[IRQ_STI_BIT])  irq_cause_c = 4'd5;
      else if (hs_pend_irqs[IRQ_SGEI_BIT]) irq_cause_c = 4'd12;
      else if (hs_pend_irqs[IRQ_VSEI_BIT]) irq_cause_c = 4'd10;
      else if (hs_pend_irqs[IRQ_VSSI_BIT]) irq_cause_c = 4'd2;
      else if (hs_pend_irqs[IRQ_VSTI_BIT]) irq_cause_c = 4'd6;
    end else if (vs_irq_en && (vs_pend_irqs != 64'd0)) begin
      irq_pending_c = 1'b1;
      irq_target_c  = 2'd2;
      if      (vs_pend_irqs[IRQ_VSEI_BIT]) irq_cause_c = 4'd10;
      else if (vs_pend_irqs[IRQ_VSSI_BIT]) irq_cause_c = 4'd2;
      else if (vs_pend_irqs[IRQ_VSTI_BIT]) irq_cause_c = 4'd6;
    end
  end

  // --------------------------------------------------------------------------
  // CSR Read & Write Legality Check (Illegal vs Virtual Instruction)
  // --------------------------------------------------------------------------
  logic        csr_is_write;
  logic [1:0]  csr_priv_grp;
  logic        csr_is_ro;
  logic [63:0] csr_old_val;
  logic [63:0] csr_new_val;
  logic        csr_addr_valid;
  logic        csr_ill_fail;
  logic        csr_virt_fail;

  assign csr_priv_grp = csr_addr_i[9:8];
  assign csr_is_ro    = (csr_addr_i[11:10] == 2'b11);
  // CSRRW/CSRRWI always write; CSRRS/CSRRC/CSRRSI/CSRRCI write only if rs1/uimm != 0
  assign csr_is_write = (csr_funct3_i[1:0] == 2'b01) || !csr_rs1_zero_i;

  always_comb begin
    csr_old_val    = 64'd0;
    csr_addr_valid = 1'b1;
    csr_ill_fail   = 1'b0;
    csr_virt_fail  = 1'b0;

    // Step A: Address recognition & value read (with V=1 s* -> vs* aliasing)
    case (csr_addr_i)
      // Machine RO info
      CSR_MVENDORID:     csr_old_val = 64'h0000_0000_0000_0000;
      CSR_MARCHID:       csr_old_val = 64'h0000_0000_564C_0001; // "VL" v1
      CSR_MIMPID:        csr_old_val = 64'h0000_0000_0001_0000;
      CSR_MHARTID:       csr_old_val = 64'h0000_0000_0000_0000;
      CSR_MCONFIGPTR:    csr_old_val = 64'h0000_0000_0000_0000;

      // Machine RW
      CSR_MSTATUS:       csr_old_val = mstatus_live;
      CSR_MISA:          csr_old_val = MISA_RV64GCBKHVSU;
      CSR_MEDELEG:       csr_old_val = medeleg_q;
      CSR_MIDELEG:       csr_old_val = mideleg_q;
      CSR_MIE:           csr_old_val = mie_q;
      CSR_MTVEC:         csr_old_val = mtvec_q;
      CSR_MCOUNTEREN:    csr_old_val = mcounteren_q;
      CSR_MENVCFG:       csr_old_val = menvcfg_q;
      CSR_MCOUNTINHIBIT: csr_old_val = mcountinhibit_q;
      CSR_MSCRATCH:      csr_old_val = mscratch_q;
      CSR_MEPC:          csr_old_val = mepc_q;
      CSR_MCAUSE:        csr_old_val = mcause_q;
      CSR_MTVAL:         csr_old_val = mtval_q;
      CSR_MIP:           csr_old_val = mip_live;
      CSR_MTINST:        if (VELA_ENABLE_H) csr_old_val = mtinst_q; else csr_addr_valid = 1'b0;
      CSR_MTVAL2:        if (VELA_ENABLE_H) csr_old_val = mtval2_q; else csr_addr_valid = 1'b0;
      CSR_MSECCFG:       csr_old_val = mseccfg_q;
      CSR_PMPCFG0:       csr_old_val = pmpcfg0_q;
      CSR_PMPCFG2:       csr_old_val = pmpcfg2_q;
      CSR_MCYCLE:        csr_old_val = mcycle_q;
      CSR_MINSTRET:      csr_old_val = minstret_q;

      // Supervisor (HS when V=0; transparently aliased to VS when V=1)
      CSR_SSTATUS:       csr_old_val = (VELA_ENABLE_H && v_mode_q)
                                       ? vsstatus_live
                                       : (mstatus_live & (SSTATUS_WR_MASK | 64'h8000_0003_0000_0000));
      CSR_SIE:           csr_old_val = (VELA_ENABLE_H && v_mode_q)
                                       ? vsie_view
                                       : (mie_q & mideleg_q & ~(VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0));
      CSR_STVEC:         csr_old_val = (VELA_ENABLE_H && v_mode_q) ? vstvec_q    : stvec_q;
      CSR_SCOUNTEREN:    csr_old_val = scounteren_q;
      CSR_SENVCFG:       csr_old_val = senvcfg_q;
      CSR_SSCRATCH:      csr_old_val = (VELA_ENABLE_H && v_mode_q) ? vsscratch_q : sscratch_q;
      CSR_SEPC:          csr_old_val = (VELA_ENABLE_H && v_mode_q) ? vsepc_q     : sepc_q;
      CSR_SCAUSE:        csr_old_val = (VELA_ENABLE_H && v_mode_q) ? vscause_q   : scause_q;
      CSR_STVAL:         csr_old_val = (VELA_ENABLE_H && v_mode_q) ? vstval_q    : stval_q;
      CSR_SIP:           csr_old_val = (VELA_ENABLE_H && v_mode_q)
                                       ? vsip_view
                                       : (mip_live & mideleg_q & ~(VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0));
      CSR_SATP: begin
        if (VELA_ENABLE_H && v_mode_q) begin
          if ((priv_q == PRIV_S) && hstatus_q[HSTATUS_VTVM_BIT]) begin
            csr_virt_fail = 1'b1;
          end
          csr_old_val = vsatp_q;
        end else begin
          if ((priv_q == PRIV_S) && mstatus_q[MSTATUS_TVM_BIT]) begin
            csr_ill_fail = 1'b1;
          end
          csr_old_val = satp_q;
        end
      end

      // Hypervisor (HS/M only; accessing in V=1 raises Virtual Instruction!)
      CSR_HSTATUS:    if (VELA_ENABLE_H) csr_old_val = hstatus_live;               else csr_addr_valid = 1'b0;
      CSR_HEDELEG:    if (VELA_ENABLE_H) csr_old_val = hedeleg_q;                  else csr_addr_valid = 1'b0;
      CSR_HIDELEG:    if (VELA_ENABLE_H) csr_old_val = hideleg_q;                  else csr_addr_valid = 1'b0;
      CSR_HIE:        if (VELA_ENABLE_H) csr_old_val = mie_q & IRQ_VS_MASK;        else csr_addr_valid = 1'b0;
      CSR_HTIMEDELTA: if (VELA_ENABLE_H) csr_old_val = htimedelta_q;               else csr_addr_valid = 1'b0;
      CSR_HCOUNTEREN: if (VELA_ENABLE_H) csr_old_val = hcounteren_q;               else csr_addr_valid = 1'b0;
      CSR_HGEIE:      if (VELA_ENABLE_H) csr_old_val = 64'd0;                      else csr_addr_valid = 1'b0;
      CSR_HENVCFG:    if (VELA_ENABLE_H) csr_old_val = henvcfg_q;                  else csr_addr_valid = 1'b0;
      CSR_HTVAL:      if (VELA_ENABLE_H) csr_old_val = htval_q;                    else csr_addr_valid = 1'b0;
      CSR_HIP:        if (VELA_ENABLE_H) csr_old_val = mip_live & IRQ_VS_MASK;     else csr_addr_valid = 1'b0;
      CSR_HVIP:       if (VELA_ENABLE_H) csr_old_val = hvip_q & IRQ_VS_MASK;       else csr_addr_valid = 1'b0;
      CSR_HTINST:     if (VELA_ENABLE_H) csr_old_val = htinst_q;                   else csr_addr_valid = 1'b0;
      CSR_HGATP: begin
        if (!VELA_ENABLE_H) begin
          csr_addr_valid = 1'b0;
        end else begin
          if (!v_mode_q && (priv_q == PRIV_S) && mstatus_q[MSTATUS_TVM_BIT]) begin
            csr_ill_fail = 1'b1;
          end
          csr_old_val = hgatp_q;
        end
      end
      CSR_HGEIP:      if (VELA_ENABLE_H) csr_old_val = 64'd0;                      else csr_addr_valid = 1'b0;

      // Virtual Supervisor Direct CSRs (HS/M only; accessing in V=1 raises Virtual Instruction!)
      CSR_VSSTATUS:   if (VELA_ENABLE_H) csr_old_val = vsstatus_live;              else csr_addr_valid = 1'b0;
      CSR_VSIE:       if (VELA_ENABLE_H) csr_old_val = vsie_view;                  else csr_addr_valid = 1'b0;
      CSR_VSTVEC:     if (VELA_ENABLE_H) csr_old_val = vstvec_q;                   else csr_addr_valid = 1'b0;
      CSR_VSSCRATCH:  if (VELA_ENABLE_H) csr_old_val = vsscratch_q;                else csr_addr_valid = 1'b0;
      CSR_VSEPC:      if (VELA_ENABLE_H) csr_old_val = vsepc_q;                    else csr_addr_valid = 1'b0;
      CSR_VSCAUSE:    if (VELA_ENABLE_H) csr_old_val = vscause_q;                  else csr_addr_valid = 1'b0;
      CSR_VSTVAL:     if (VELA_ENABLE_H) csr_old_val = vstval_q;                   else csr_addr_valid = 1'b0;
      CSR_VSIP:       if (VELA_ENABLE_H) csr_old_val = vsip_view;                  else csr_addr_valid = 1'b0;
      CSR_VSATP:      if (VELA_ENABLE_H) csr_old_val = vsatp_q;                    else csr_addr_valid = 1'b0;

      // Zkr SEED CSR (MUST be a write instruction; checked against mseccfg.sseed/useed)
      CSR_SEED: begin
        if (!VELA_ENABLE_K) begin
          csr_addr_valid = 1'b0;
        end else begin
          if (!csr_is_write) begin
            csr_ill_fail = 1'b1;
          end
          if (VELA_ENABLE_H && v_mode_q) begin
            if (((priv_q == PRIV_S) && !mseccfg_q[MSECCFG_SSEED_BIT]) ||
                ((priv_q == PRIV_U) && !mseccfg_q[MSECCFG_USEED_BIT])) begin
              csr_ill_fail = 1'b1;
            end else begin
              csr_virt_fail = 1'b1;
            end
          end else begin
            if ((priv_q == PRIV_S) && !mseccfg_q[MSECCFG_SSEED_BIT]) csr_ill_fail = 1'b1;
            if ((priv_q == PRIV_U) && !mseccfg_q[MSECCFG_USEED_BIT]) csr_ill_fail = 1'b1;
          end
          csr_old_val = {32'd0, 2'b10, 14'd0, seed_lfsr_q[15:0]};
        end
      end

      // FPU CSRs (active when VELA_ENABLE_FPU == 1)
      CSR_FFLAGS: begin
        if (!VELA_ENABLE_FPU || (mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = {59'd0, fcsr_q[4:0]};
      end
      CSR_FRM: begin
        if (!VELA_ENABLE_FPU || (mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = {61'd0, fcsr_q[7:5]};
      end
      CSR_FCSR: begin
        if (!VELA_ENABLE_FPU || (mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = {56'd0, fcsr_q};
      end

      // RVV 1.0 Vector CSRs (active when VELA_ENABLE_RVV == 1)
      CSR_VSTART: begin
        if (!VELA_ENABLE_RVV || (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = vstart_q;
      end
      CSR_VXSAT: begin
        if (!VELA_ENABLE_RVV || (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = {63'd0, vcsr_q[0]};
      end
      CSR_VXRM: begin
        if (!VELA_ENABLE_RVV || (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = {62'd0, vcsr_q[2:1]};
      end
      CSR_VCSR: begin
        if (!VELA_ENABLE_RVV || (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = {61'd0, vcsr_q};
      end
      CSR_VL: begin
        if (!VELA_ENABLE_RVV || (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = vl_q;
      end
      CSR_VTYPE: begin
        if (!VELA_ENABLE_RVV || (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = vtype_q;
      end
      CSR_VLENB: begin
        if (!VELA_ENABLE_RVV || (mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_ill_fail = 1'b1;
        end else if (VELA_ENABLE_H && v_mode_q && (vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] == 2'b00)) begin
          csr_virt_fail = 1'b1;
        end
        csr_old_val = {32'd0, VELA_VLENB[31:0]};
      end

      // User Counters (mcounteren -> hcounteren [V=1] -> scounteren [U/VU])
      CSR_CYCLE: begin
        if (priv_q != PRIV_M) begin
          if (!mcounteren_q[0]) begin
            csr_ill_fail = 1'b1;
          end else if (VELA_ENABLE_H && v_mode_q) begin
            if (!hcounteren_q[0] || ((priv_q == PRIV_U) && !scounteren_q[0])) csr_virt_fail = 1'b1;
          end else if ((priv_q == PRIV_U) && !scounteren_q[0]) begin
            csr_ill_fail = 1'b1;
          end
        end
        csr_old_val = mcycle_q;
      end
      CSR_TIME: begin
        if (priv_q != PRIV_M) begin
          if (!mcounteren_q[1]) begin
            csr_ill_fail = 1'b1;
          end else if (VELA_ENABLE_H && v_mode_q) begin
            if (!hcounteren_q[1] || ((priv_q == PRIV_U) && !scounteren_q[1])) csr_virt_fail = 1'b1;
          end else if ((priv_q == PRIV_U) && !scounteren_q[1]) begin
            csr_ill_fail = 1'b1;
          end
        end
        csr_old_val = (VELA_ENABLE_H && v_mode_q) ? (mtime_i + htimedelta_q) : mtime_i;
      end
      CSR_INSTRET: begin
        if (priv_q != PRIV_M) begin
          if (!mcounteren_q[2]) begin
            csr_ill_fail = 1'b1;
          end else if (VELA_ENABLE_H && v_mode_q) begin
            if (!hcounteren_q[2] || ((priv_q == PRIV_U) && !scounteren_q[2])) csr_virt_fail = 1'b1;
          end else if ((priv_q == PRIV_U) && !scounteren_q[2]) begin
            csr_ill_fail = 1'b1;
          end
        end
        csr_old_val = minstret_q;
      end

      default: begin
        if ((csr_addr_i >= CSR_PMPADDR0) && (csr_addr_i <= CSR_PMPADDR15)) begin
          csr_old_val = pmpaddr_q[csr_addr_i[3:0]];
        end else begin
          csr_addr_valid = 1'b0;
        end
      end
    endcase

    // Step B: Privilege level & RO write legality (H v1.0 §9.5 priority)
    if (!csr_addr_valid) begin
      csr_ill_fail = 1'b1;
    end else begin
      case (csr_priv_grp)
        2'b11: begin // Machine CSRs: always Illegal if priv != M
          if (priv_q != PRIV_M) csr_ill_fail = 1'b1;
        end
        2'b10: begin // Hypervisor / VS CSRs (0x6xx, 0x2xx, 0xE12)
          if (VELA_ENABLE_H && v_mode_q) begin
            csr_virt_fail = 1'b1;
          end else if (priv_q == PRIV_U) begin
            csr_ill_fail = 1'b1;
          end
        end
        2'b01: begin // Supervisor CSRs (0x1xx)
          if (priv_q == PRIV_U) begin
            if (VELA_ENABLE_H && v_mode_q) csr_virt_fail = 1'b1;
            else                         csr_ill_fail  = 1'b1;
          end
        end
        default: ; // User CSRs (0x0xx, 0xCxx) checked individually above
      endcase

      // Read-only CSR write attempt ALWAYS raises Illegal Instruction (cause=2), even in V=1
      if (csr_is_ro && csr_is_write) begin
        csr_ill_fail = 1'b1;
      end
    end

    case (csr_funct3_i[1:0])
      2'b01:   csr_new_val = csr_wdata_i;
      2'b10:   csr_new_val = csr_old_val | csr_wdata_i;
      2'b11:   csr_new_val = csr_old_val & ~csr_wdata_i;
      default: csr_new_val = csr_old_val;
    endcase
  end

  assign csr_rdata_o     = csr_old_val;
  // Illegal takes priority over Virtual Instruction per RISC-V H Spec
  assign csr_illegal_o   = csr_valid_i && csr_ill_fail;
  assign csr_virt_insn_o = csr_valid_i && !csr_ill_fail && csr_virt_fail;

  // --------------------------------------------------------------------------
  // 3-Level Trap Delegation Decision (M -> HS -> VS)
  // --------------------------------------------------------------------------
  logic [1:0] trap_target_c; // 2'd3 = M, 2'd1 = HS, 2'd2 = VS
  logic [4:0] vs_cause_c;

  always_comb begin
    logic deleg_hs, deleg_vs;
    if (priv_q == PRIV_M) begin
      deleg_hs = 1'b0;
      deleg_vs = 1'b0;
    end else if (trap_is_intr_i) begin
      deleg_hs = (trap_cause_i < 5'd16) ? mideleg_q[{2'b00, trap_cause_i[3:0]}] : 1'b0;
      deleg_vs = VELA_ENABLE_H && v_mode_q && deleg_hs &&
                 ((trap_cause_i < 5'd16) ? hideleg_q[{2'b00, trap_cause_i[3:0]}] : 1'b0);
    end else begin
      deleg_hs = medeleg_q[{1'b0, trap_cause_i}];
      deleg_vs = VELA_ENABLE_H && v_mode_q && deleg_hs && hedeleg_q[{1'b0, trap_cause_i}];
    end

    if (deleg_vs)      trap_target_c = 2'd2; // VS
    else if (deleg_hs) trap_target_c = 2'd1; // HS
    else               trap_target_c = 2'd3; // M

    // When a VS interrupt traps to VS-mode, map cause 10->9, 6->5, 2->1
    if (trap_is_intr_i) begin
      case (trap_cause_i)
        5'd10:   vs_cause_c = 5'd9;
        5'd6:    vs_cause_c = 5'd5;
        5'd2:    vs_cause_c = 5'd1;
        default: vs_cause_c = trap_cause_i;
      endcase
    end else begin
      vs_cause_c = trap_cause_i;
    end
  end

  // Next PC calculation for Trap / MRET / SRET
  always_comb begin
    logic [63:0] tvec_sel;
    logic [63:0] tvec_base;
    logic [4:0]  vec_cause;
    if (trap_target_c == 2'd2) begin
      tvec_sel  = vstvec_q;
      vec_cause = vs_cause_c;
    end else if (trap_target_c == 2'd1) begin
      tvec_sel  = stvec_q;
      vec_cause = trap_cause_i;
    end else begin
      tvec_sel  = mtvec_q;
      vec_cause = trap_cause_i;
    end
    tvec_base = {tvec_sel[63:2], 2'b00};

    if (trap_valid_i) begin
      if (trap_is_intr_i && (tvec_sel[1:0] == 2'b01)) begin
        trap_target_pc_o = tvec_base + {57'd0, vec_cause, 2'b00};
      end else begin
        trap_target_pc_o = tvec_base;
      end
    end else if (mret_valid_i) begin
      trap_target_pc_o = mepc_q;
    end else if (sret_valid_i) begin
      trap_target_pc_o = (VELA_ENABLE_H && v_mode_q) ? vsepc_q : sepc_q;
    end else begin
      trap_target_pc_o = 64'd0;
    end
  end

  // --------------------------------------------------------------------------
  // Sequential CSR State Updates
  // --------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      priv_q          <= PRIV_M;
      v_mode_q        <= 1'b0;
      mstatus_q       <= MSTATUS_XL_FIXED;
      medeleg_q       <= 64'd0;
      mideleg_q       <= VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0; // H v1.0 §9.4.1: bits [10,6,2] RO-1
      mie_q           <= 64'd0;
      mtvec_q         <= 64'd0;
      mcounteren_q    <= 64'd0;
      menvcfg_q       <= 64'd0;
      mcountinhibit_q <= 64'd0;
      mscratch_q      <= 64'd0;
      mepc_q          <= 64'd0;
      mcause_q        <= 64'd0;
      mtval_q         <= 64'd0;
      mtinst_q        <= 64'd0;
      mtval2_q        <= 64'd0;
      mip_sw_q        <= 64'd0;
      mseccfg_q       <= 64'd0;
      mcycle_q        <= 64'd0;
      minstret_q      <= 64'd0;
      pmpcfg0_q       <= 64'd0;
      pmpcfg2_q       <= 64'd0;
      for (int i = 0; i < 16; i++) begin
        pmpaddr_q[i]  <= 64'd0;
      end
      stvec_q         <= 64'd0;
      scounteren_q    <= 64'd0;
      senvcfg_q       <= 64'd0;
      sscratch_q      <= 64'd0;
      sepc_q          <= 64'd0;
      scause_q        <= 64'd0;
      stval_q         <= 64'd0;
      satp_q          <= 64'd0;
      hstatus_q       <= HSTATUS_XL_FIXED;
      hedeleg_q       <= 64'd0;
      hideleg_q       <= 64'd0;
      htimedelta_q    <= 64'd0;
      hcounteren_q    <= 64'd0;
      henvcfg_q       <= 64'd0;
      htval_q         <= 64'd0;
      hvip_q          <= 64'd0;
      htinst_q        <= 64'd0;
      hgatp_q         <= 64'd0;
      vsstatus_q      <= 64'h0000_0002_0000_0000; // UXL=2 fixed
      vstvec_q        <= 64'd0;
      vsscratch_q     <= 64'd0;
      vsepc_q         <= 64'd0;
      vscause_q       <= 64'd0;
      vstval_q        <= 64'd0;
      vsatp_q         <= 64'd0;
      fcsr_q          <= 8'd0;
      seed_lfsr_q     <= 32'hACE1_564C;
      vtype_q         <= 64'h8000_0000_0000_0000;
      vl_q            <= 64'd0;
      vstart_q        <= 64'd0;
      vcsr_q          <= 3'd0;
    end else begin
      // Free-running counters (subject to mcountinhibit)
      if (!mcountinhibit_q[0]) begin
        mcycle_q <= mcycle_q + 64'd1;
      end
      if (!mcountinhibit_q[2] && (commit_cnt_i != 3'd0)) begin
        minstret_q <= minstret_q + {61'd0, commit_cnt_i};
      end

      // Galois LFSR advance for Zkr SEED CSR
      if (VELA_ENABLE_K && csr_valid_i && !csr_illegal_o && !csr_virt_insn_o && (csr_addr_i == CSR_SEED)) begin
        seed_lfsr_q <= {seed_lfsr_q[30:0],
                        seed_lfsr_q[31] ^ seed_lfsr_q[21] ^ seed_lfsr_q[1] ^ seed_lfsr_q[0]};
      end

      // Accrued FP flags / FS & VS dirtying (in V=1, dirtying FP sets BOTH mstatus.FS & vsstatus.FS)
      if (VELA_ENABLE_FPU && fflags_we_i) begin
        fcsr_q[4:0] <= fcsr_q[4:0] | fflags_or_i;
      end
      if (VELA_ENABLE_FPU && fp_dirty_i) begin
        mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
        if (VELA_ENABLE_H && v_mode_q) begin
          vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
        end
      end
      if (VELA_ENABLE_RVV && vec_dirty_i) begin
        mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
        if (VELA_ENABLE_H && v_mode_q) begin
          vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
        end
      end
      if (VELA_ENABLE_RVV) begin
        if (vtype_we_i)  vtype_q   <= vtype_wdata_i;
        if (vl_we_i)     vl_q      <= vl_wdata_i;
        if (vstart_we_i) vstart_q  <= {56'd0, vstart_wdata_i[7:0]};
        if (vxsat_we_i)  vcsr_q[0] <= vcsr_q[0] | vxsat_wdata_i;
      end

      // Priority 1: Trap / Interrupt entry
      if (trap_valid_i) begin
        if (trap_target_c == 2'd2) begin
          // Trap to VS-mode (stays in V=1)
          priv_q                       <= PRIV_S;
          v_mode_q                     <= 1'b1;
          vsepc_q                      <= trap_pc_i;
          vscause_q                    <= {trap_is_intr_i, 58'd0, vs_cause_c};
          vstval_q                     <= trap_tval_i;
          vsstatus_q[MSTATUS_SPIE_BIT] <= vsstatus_q[MSTATUS_SIE_BIT];
          vsstatus_q[MSTATUS_SIE_BIT]  <= 1'b0;
          vsstatus_q[MSTATUS_SPP_BIT]  <= priv_q[0];
        end else if (trap_target_c == 2'd1) begin
          // Trap to HS-mode (clears V=0, captures SPV/SPVP/GVA/htval)
          priv_q                      <= PRIV_S;
          v_mode_q                    <= 1'b0;
          sepc_q                      <= trap_pc_i;
          scause_q                    <= {trap_is_intr_i, 58'd0, trap_cause_i};
          stval_q                     <= trap_tval_i;
          mstatus_q[MSTATUS_SPIE_BIT] <= mstatus_q[MSTATUS_SIE_BIT];
          mstatus_q[MSTATUS_SIE_BIT]  <= 1'b0;
          mstatus_q[MSTATUS_SPP_BIT]  <= priv_q[0];
          if (VELA_ENABLE_H) begin
            hstatus_q[HSTATUS_SPV_BIT] <= v_mode_q;
            if (v_mode_q) begin
              hstatus_q[HSTATUS_SPVP_BIT] <= priv_q[0];
            end
            hstatus_q[HSTATUS_GVA_BIT] <= trap_gva_i;
            htval_q                    <= trap_tval2_i;
            htinst_q                   <= 64'd0;
          end
        end else begin
          // Trap to M-mode (clears V=0, captures MPV/GVA/mtval2)
          priv_q                                  <= PRIV_M;
          v_mode_q                                <= 1'b0;
          mepc_q                                  <= trap_pc_i;
          mcause_q                                <= {trap_is_intr_i, 58'd0, trap_cause_i};
          mtval_q                                 <= trap_tval_i;
          mstatus_q[MSTATUS_MPIE_BIT]             <= mstatus_q[MSTATUS_MIE_BIT];
          mstatus_q[MSTATUS_MIE_BIT]              <= 1'b0;
          mstatus_q[MSTATUS_MPP_HI:MSTATUS_MPP_LO] <= priv_q;
          if (VELA_ENABLE_H) begin
            mstatus_q[MSTATUS_MPV_BIT] <= v_mode_q;
            mstatus_q[MSTATUS_GVA_BIT] <= trap_gva_i;
            mtval2_q                   <= trap_tval2_i;
            mtinst_q                   <= 64'd0;
          end
        end
      end else if (mret_valid_i) begin
        logic [1:0] next_priv;
        next_priv = mstatus_q[MSTATUS_MPP_HI:MSTATUS_MPP_LO];
        if (next_priv == 2'b10) next_priv = PRIV_U;
        priv_q                                  <= next_priv;
        if (VELA_ENABLE_H) begin
          v_mode_q                   <= (next_priv != PRIV_M) ? mstatus_q[MSTATUS_MPV_BIT] : 1'b0;
          mstatus_q[MSTATUS_MPV_BIT] <= 1'b0;
        end
        mstatus_q[MSTATUS_MIE_BIT]              <= mstatus_q[MSTATUS_MPIE_BIT];
        mstatus_q[MSTATUS_MPIE_BIT]             <= 1'b1;
        mstatus_q[MSTATUS_MPP_HI:MSTATUS_MPP_LO] <= PRIV_U;
        if (next_priv != PRIV_M) begin
          mstatus_q[MSTATUS_MPRV_BIT] <= 1'b0;
        end
      end else if (sret_valid_i) begin
        if (VELA_ENABLE_H && v_mode_q) begin
          // VS-mode SRET: restores from vsstatus, stays in V=1
          priv_q                       <= vsstatus_q[MSTATUS_SPP_BIT] ? PRIV_S : PRIV_U;
          vsstatus_q[MSTATUS_SIE_BIT]  <= vsstatus_q[MSTATUS_SPIE_BIT];
          vsstatus_q[MSTATUS_SPIE_BIT] <= 1'b1;
          vsstatus_q[MSTATUS_SPP_BIT]  <= 1'b0;
        end else begin
          // HS-mode / M-mode SRET: restores V from hstatus.SPV, priv from mstatus.SPP
          priv_q                      <= mstatus_q[MSTATUS_SPP_BIT] ? PRIV_S : PRIV_U;
          if (VELA_ENABLE_H) begin
            v_mode_q                   <= hstatus_q[HSTATUS_SPV_BIT];
            hstatus_q[HSTATUS_SPV_BIT] <= 1'b0;
          end
          mstatus_q[MSTATUS_SIE_BIT]  <= mstatus_q[MSTATUS_SPIE_BIT];
          mstatus_q[MSTATUS_SPIE_BIT] <= 1'b1;
          mstatus_q[MSTATUS_SPP_BIT]  <= 1'b0;
          mstatus_q[MSTATUS_MPRV_BIT] <= 1'b0;
        end
      end else if (csr_valid_i && !csr_illegal_o && !csr_virt_insn_o && csr_is_write) begin
        case (csr_addr_i)
          // Machine CSR writes
          CSR_MSTATUS: begin
            logic [63:0] masked_ms;
            masked_ms = (mstatus_q & ~MSTATUS_WR_MASK) | (csr_new_val & MSTATUS_WR_MASK);
            if (masked_ms[MSTATUS_MPP_HI:MSTATUS_MPP_LO] == 2'b10) begin
              masked_ms[MSTATUS_MPP_HI:MSTATUS_MPP_LO] = mstatus_q[MSTATUS_MPP_HI:MSTATUS_MPP_LO];
            end
            mstatus_q <= masked_ms;
          end
          CSR_MEDELEG:       medeleg_q       <= csr_new_val & MEDELEG_WR_MASK;
          CSR_MIDELEG:       mideleg_q       <= (csr_new_val & MIDELEG_WR_MASK) | (VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0);
          CSR_MIE:           mie_q           <= csr_new_val & MIE_WR_MASK;
          CSR_MTVEC:         mtvec_q         <= {csr_new_val[63:2], (csr_new_val[1:0] == 2'b01) ? 2'b01 : 2'b00};
          CSR_MCOUNTEREN:    mcounteren_q    <= {32'd0, csr_new_val[31:0]};
          CSR_MENVCFG:       menvcfg_q       <= csr_new_val;
          CSR_MCOUNTINHIBIT: mcountinhibit_q <= {32'd0, csr_new_val[31:0]} & 64'h5;
          CSR_MSCRATCH:      mscratch_q      <= csr_new_val;
          CSR_MEPC:          mepc_q          <= {csr_new_val[63:1], 1'b0};
          CSR_MCAUSE:        mcause_q        <= csr_new_val;
          CSR_MTVAL:         mtval_q         <= csr_new_val;
          CSR_MTINST:        if (VELA_ENABLE_H) mtinst_q <= csr_new_val;
          CSR_MTVAL2:        if (VELA_ENABLE_H) mtval2_q <= csr_new_val;
          CSR_MIP: begin
            mip_sw_q <= (mip_sw_q & ~64'h222) | (csr_new_val & 64'h222);
            if (VELA_ENABLE_H) begin
              // Writing mip[10,6,2] updates software-controlled hvip[10,6,2]
              hvip_q <= (hvip_q & ~IRQ_VS_MASK) | (csr_new_val & IRQ_VS_MASK);
            end
          end
          CSR_MSECCFG:       mseccfg_q       <= csr_new_val & 64'h0000_0000_0000_0300;
          CSR_PMPCFG0:       pmpcfg0_q       <= csr_new_val;
          CSR_PMPCFG2:       pmpcfg2_q       <= csr_new_val;
          CSR_MCYCLE:        mcycle_q        <= csr_new_val;
          CSR_MINSTRET:      minstret_q      <= csr_new_val;

          // Supervisor CSR writes (transparently aliased to VS when V=1)
          CSR_SSTATUS: begin
            if (VELA_ENABLE_H && v_mode_q) begin
              vsstatus_q <= (vsstatus_q & ~SSTATUS_WR_MASK) | (csr_new_val & SSTATUS_WR_MASK);
            end else begin
              mstatus_q  <= (mstatus_q  & ~SSTATUS_WR_MASK) | (csr_new_val & SSTATUS_WR_MASK);
            end
          end
          CSR_SIE: begin
            if (VELA_ENABLE_H && v_mode_q) begin
              if (hideleg_q[IRQ_VSEI_BIT]) mie_q[IRQ_VSEI_BIT] <= csr_new_val[IRQ_SEI_BIT];
              if (hideleg_q[IRQ_VSTI_BIT]) mie_q[IRQ_VSTI_BIT] <= csr_new_val[IRQ_STI_BIT];
              if (hideleg_q[IRQ_VSSI_BIT]) mie_q[IRQ_VSSI_BIT] <= csr_new_val[IRQ_SSI_BIT];
            end else begin
              logic [63:0] hs_sie_mask;
              hs_sie_mask = mideleg_q & MIE_WR_MASK & ~(VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0);
              mie_q <= (mie_q & ~hs_sie_mask) | (csr_new_val & hs_sie_mask);
            end
          end
          CSR_STVEC: begin
            if (VELA_ENABLE_H && v_mode_q) vstvec_q <= {csr_new_val[63:2], (csr_new_val[1:0] == 2'b01) ? 2'b01 : 2'b00};
            else                         stvec_q  <= {csr_new_val[63:2], (csr_new_val[1:0] == 2'b01) ? 2'b01 : 2'b00};
          end
          CSR_SCOUNTEREN:    scounteren_q <= {32'd0, csr_new_val[31:0]};
          CSR_SENVCFG:       senvcfg_q    <= csr_new_val;
          CSR_SSCRATCH:      if (VELA_ENABLE_H && v_mode_q) vsscratch_q <= csr_new_val; else sscratch_q <= csr_new_val;
          CSR_SEPC:          if (VELA_ENABLE_H && v_mode_q) vsepc_q <= {csr_new_val[63:1], 1'b0}; else sepc_q <= {csr_new_val[63:1], 1'b0};
          CSR_SCAUSE:        if (VELA_ENABLE_H && v_mode_q) vscause_q <= csr_new_val; else scause_q <= csr_new_val;
          CSR_STVAL:         if (VELA_ENABLE_H && v_mode_q) vstval_q  <= csr_new_val; else stval_q  <= csr_new_val;
          CSR_SIP: begin
            if (VELA_ENABLE_H && v_mode_q) begin
              if (hideleg_q[IRQ_VSSI_BIT]) hvip_q[IRQ_VSSI_BIT] <= csr_new_val[IRQ_SSI_BIT];
            end else begin
              mip_sw_q <= (mip_sw_q & ~(mideleg_q & 64'h2)) | (csr_new_val & mideleg_q & 64'h2);
            end
          end
          CSR_SATP: begin
            if ((csr_new_val[63:60] == SATP_MODE_BARE) || (csr_new_val[63:60] == SATP_MODE_SV39)) begin
              if (VELA_ENABLE_H && v_mode_q) vsatp_q <= csr_new_val;
              else                         satp_q  <= csr_new_val;
            end
          end

          // Hypervisor CSR writes (HS/M only)
          CSR_HSTATUS:    if (VELA_ENABLE_H) hstatus_q    <= (hstatus_q & ~HSTATUS_WR_MASK) | (csr_new_val & HSTATUS_WR_MASK);
          CSR_HEDELEG:    if (VELA_ENABLE_H) hedeleg_q    <= csr_new_val & HEDELEG_WR_MASK;
          CSR_HIDELEG:    if (VELA_ENABLE_H) hideleg_q    <= csr_new_val & HIDELEG_WR_MASK;
          CSR_HIE:        if (VELA_ENABLE_H) mie_q        <= (mie_q & ~IRQ_VS_MASK) | (csr_new_val & IRQ_VS_MASK);
          CSR_HTIMEDELTA: if (VELA_ENABLE_H) htimedelta_q <= csr_new_val;
          CSR_HCOUNTEREN: if (VELA_ENABLE_H) hcounteren_q <= {32'd0, csr_new_val[31:0]};
          CSR_HENVCFG:    if (VELA_ENABLE_H) henvcfg_q    <= csr_new_val;
          CSR_HTVAL:      if (VELA_ENABLE_H) htval_q      <= csr_new_val;
          CSR_HIP:        if (VELA_ENABLE_H) hvip_q[IRQ_VSSI_BIT] <= csr_new_val[IRQ_VSSI_BIT];
          CSR_HVIP:       if (VELA_ENABLE_H) hvip_q       <= csr_new_val & IRQ_VS_MASK;
          CSR_HTINST:     if (VELA_ENABLE_H) htinst_q     <= csr_new_val;
          CSR_HGATP: begin
            if (VELA_ENABLE_H &&
                ((csr_new_val[63:60] == HGATP_MODE_BARE) || (csr_new_val[63:60] == HGATP_MODE_SV39X4))) begin
              // WARL: bits [59:58]=0; when MODE==Sv39x4, PPN[1:0] must be 0 (16 KiB aligned root)
              if (csr_new_val[63:60] == HGATP_MODE_SV39X4) begin
                hgatp_q <= {csr_new_val[63:60], 2'b00, csr_new_val[57:2], 2'b00};
              end else begin
                hgatp_q <= {csr_new_val[63:60], 2'b00, csr_new_val[57:0]};
              end
            end
          end

          // Direct VS CSR writes (HS/M only)
          CSR_VSSTATUS:  if (VELA_ENABLE_H) vsstatus_q  <= (vsstatus_q & ~SSTATUS_WR_MASK) | (csr_new_val & SSTATUS_WR_MASK);
          CSR_VSIE: begin
            if (VELA_ENABLE_H) begin
              if (hideleg_q[IRQ_VSEI_BIT]) mie_q[IRQ_VSEI_BIT] <= csr_new_val[IRQ_SEI_BIT];
              if (hideleg_q[IRQ_VSTI_BIT]) mie_q[IRQ_VSTI_BIT] <= csr_new_val[IRQ_STI_BIT];
              if (hideleg_q[IRQ_VSSI_BIT]) mie_q[IRQ_VSSI_BIT] <= csr_new_val[IRQ_SSI_BIT];
            end
          end
          CSR_VSTVEC:    if (VELA_ENABLE_H) vstvec_q    <= {csr_new_val[63:2], (csr_new_val[1:0] == 2'b01) ? 2'b01 : 2'b00};
          CSR_VSSCRATCH: if (VELA_ENABLE_H) vsscratch_q <= csr_new_val;
          CSR_VSEPC:     if (VELA_ENABLE_H) vsepc_q     <= {csr_new_val[63:1], 1'b0};
          CSR_VSCAUSE:   if (VELA_ENABLE_H) vscause_q   <= csr_new_val;
          CSR_VSTVAL:    if (VELA_ENABLE_H) vstval_q    <= csr_new_val;
          CSR_VSIP: begin
            if (VELA_ENABLE_H && hideleg_q[IRQ_VSSI_BIT]) begin
              hvip_q[IRQ_VSSI_BIT] <= csr_new_val[IRQ_SSI_BIT];
            end
          end
          CSR_VSATP: begin
            if (VELA_ENABLE_H &&
                ((csr_new_val[63:60] == SATP_MODE_BARE) || (csr_new_val[63:60] == SATP_MODE_SV39))) begin
              vsatp_q <= csr_new_val;
            end
          end

          // FP CSR writes
          CSR_FFLAGS: begin
            if (VELA_ENABLE_FPU) begin
              fcsr_q[4:0] <= csr_new_val[4:0];
              mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
              if (VELA_ENABLE_H && v_mode_q) vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
            end
          end
          CSR_FRM: begin
            if (VELA_ENABLE_FPU) begin
              fcsr_q[7:5] <= csr_new_val[2:0];
              mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
              if (VELA_ENABLE_H && v_mode_q) vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
            end
          end
          CSR_FCSR: begin
            if (VELA_ENABLE_FPU) begin
              fcsr_q <= csr_new_val[7:0];
              mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
              if (VELA_ENABLE_H && v_mode_q) vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO] <= 2'b11;
            end
          end

          // RVV 1.0 Vector CSR writes
          CSR_VSTART: begin
            if (VELA_ENABLE_RVV) begin
              vstart_q <= {56'd0, csr_new_val[7:0]};
              mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
              if (VELA_ENABLE_H && v_mode_q) vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
            end
          end
          CSR_VXSAT: begin
            if (VELA_ENABLE_RVV) begin
              vcsr_q[0] <= csr_new_val[0];
              mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
              if (VELA_ENABLE_H && v_mode_q) vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
            end
          end
          CSR_VXRM: begin
            if (VELA_ENABLE_RVV) begin
              vcsr_q[2:1] <= csr_new_val[1:0];
              mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
              if (VELA_ENABLE_H && v_mode_q) vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
            end
          end
          CSR_VCSR: begin
            if (VELA_ENABLE_RVV) begin
              vcsr_q <= csr_new_val[2:0];
              mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
              if (VELA_ENABLE_H && v_mode_q) vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO] <= 2'b11;
            end
          end

          default: begin
            if ((csr_addr_i >= CSR_PMPADDR0) && (csr_addr_i <= CSR_PMPADDR15)) begin
              pmpaddr_q[csr_addr_i[3:0]] <= csr_new_val;
            end
          end
        endcase
      end
    end
  end

  // --------------------------------------------------------------------------
  // Live CSR State Broadcast
  // --------------------------------------------------------------------------
  always_comb begin
    csr_live_o = '0;
    csr_live_o.priv        = priv_q;
    csr_live_o.v_mode      = VELA_ENABLE_H ? v_mode_q : 1'b0;
    csr_live_o.satp        = (VELA_ENABLE_H && v_mode_q) ? vsatp_q : satp_q;
    csr_live_o.vsatp       = vsatp_q;
    csr_live_o.hgatp       = hgatp_q;
    csr_live_o.mprv        = mstatus_q[MSTATUS_MPRV_BIT];
    csr_live_o.mpp         = mstatus_q[MSTATUS_MPP_HI:MSTATUS_MPP_LO];
    csr_live_o.mpv         = mstatus_q[MSTATUS_MPV_BIT];
    csr_live_o.sum         = (VELA_ENABLE_H && v_mode_q) ? vsstatus_q[MSTATUS_SUM_BIT] : mstatus_q[MSTATUS_SUM_BIT];
    csr_live_o.mxr         = (VELA_ENABLE_H && v_mode_q) ? (mstatus_q[MSTATUS_MXR_BIT] | vsstatus_q[MSTATUS_MXR_BIT]) : mstatus_q[MSTATUS_MXR_BIT];
    csr_live_o.vs_sum      = vsstatus_q[MSTATUS_SUM_BIT];
    csr_live_o.vs_mxr      = vsstatus_q[MSTATUS_MXR_BIT];
    csr_live_o.m_mxr       = mstatus_q[MSTATUS_MXR_BIT];
    csr_live_o.tvm         = mstatus_q[MSTATUS_TVM_BIT];
    csr_live_o.tw          = mstatus_q[MSTATUS_TW_BIT];
    csr_live_o.tsr         = mstatus_q[MSTATUS_TSR_BIT];
    csr_live_o.vtvm        = hstatus_q[HSTATUS_VTVM_BIT];
    csr_live_o.vtw         = hstatus_q[HSTATUS_VTW_BIT];
    csr_live_o.vtsr        = hstatus_q[HSTATUS_VTSR_BIT];
    csr_live_o.hu          = hstatus_q[HSTATUS_HU_BIT];
    csr_live_o.spvp        = hstatus_q[HSTATUS_SPVP_BIT];
    csr_live_o.fs          = mstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO];
    csr_live_o.vs_fs       = vsstatus_q[MSTATUS_FS_HI:MSTATUS_FS_LO];
    csr_live_o.vs          = mstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO];
    csr_live_o.vs_vs       = vsstatus_q[MSTATUS_VS_HI:MSTATUS_VS_LO];
    csr_live_o.frm         = fcsr_q[7:5];
    csr_live_o.vtype       = vtype_q;
    csr_live_o.vl          = vl_q;
    csr_live_o.vstart      = vstart_q;
    csr_live_o.vxrm        = vcsr_q[2:1];
    csr_live_o.irq_pending = irq_pending_c;
    csr_live_o.irq_cause   = irq_cause_c;
    csr_live_o.irq_target  = irq_target_c;
  end

  wire unused_csr_ok = csr_funct3_i[2] ^ vcsr_q[0] ^ (^vstart_wdata_i[63:8]);
endmodule

// SPDX-License-Identifier: MIT
// Vela-RV64 RV64GCBKHV Privileged v1.12 + H v1.0 + F/D + V + Zkr CSR Definitions
// SoC Physical Memory Map aligned to QEMU riscv64 virt (VELA_PADDR_W = 40).

`ifndef VELA_CSR_DEFS_SVH
`define VELA_CSR_DEFS_SVH

`include "vela_defs.svh"

// ============================================================================
// 1. SoC Physical Memory Map (QEMU riscv64 virt aligned, VELA_PADDR_W = 40)
// ============================================================================
localparam logic [VELA_PADDR_W-1:0] SOC_BOOTROM_BASE  = 40'h00_0000_1000;
localparam logic [VELA_PADDR_W-1:0] SOC_BOOTROM_END   = 40'h00_0000_FFFF;
localparam logic [VELA_XLEN-1:0]    SOC_RESET_PC      = 64'h0000_0000_0000_1000;

localparam logic [VELA_PADDR_W-1:0] SOC_CLINT_BASE    = 40'h00_0200_0000;
localparam logic [VELA_PADDR_W-1:0] SOC_CLINT_END     = 40'h00_0200_FFFF;

localparam logic [VELA_PADDR_W-1:0] SOC_PLIC_BASE     = 40'h00_0C00_0000;
localparam logic [VELA_PADDR_W-1:0] SOC_PLIC_END      = 40'h00_0FFF_FFFF;

localparam logic [VELA_PADDR_W-1:0] SOC_UART0_BASE    = 40'h00_1000_0000;
localparam logic [VELA_PADDR_W-1:0] SOC_UART0_END     = 40'h00_1000_00FF;

localparam logic [VELA_PADDR_W-1:0] SOC_APBTIMER_BASE = 40'h00_1000_1000;
localparam logic [VELA_PADDR_W-1:0] SOC_APBTIMER_END  = 40'h00_1000_1FFF;

localparam logic [VELA_PADDR_W-1:0] SOC_SYSCON_BASE   = 40'h00_1000_2000;
localparam logic [VELA_PADDR_W-1:0] SOC_SYSCON_END    = 40'h00_1000_2FFF;

localparam logic [VELA_PADDR_W-1:0] SOC_RAM_BASE      = 40'h00_8000_0000;
localparam logic [VELA_PADDR_W-1:0] SOC_RAM_END       = 40'h02_7FFF_FFFF; // 8 GiB physical RAM window

localparam int SOC_IRQ_UART0    = 10;
localparam int SOC_IRQ_APBTIMER = 11;

// ============================================================================
// 2. Machine-Mode CSR Addresses (RV64 Privileged v1.12 + H v1.0 + Zkr)
// ============================================================================
localparam logic [11:0] CSR_MVENDORID     = 12'hF11;
localparam logic [11:0] CSR_MARCHID       = 12'hF12;
localparam logic [11:0] CSR_MIMPID        = 12'hF13;
localparam logic [11:0] CSR_MHARTID       = 12'hF14;
localparam logic [11:0] CSR_MCONFIGPTR    = 12'hF15;

localparam logic [11:0] CSR_MSTATUS       = 12'h300;
localparam logic [11:0] CSR_MISA          = 12'h301;
localparam logic [11:0] CSR_MEDELEG       = 12'h302;
localparam logic [11:0] CSR_MIDELEG       = 12'h303;
localparam logic [11:0] CSR_MIE           = 12'h304;
localparam logic [11:0] CSR_MTVEC         = 12'h305;
localparam logic [11:0] CSR_MCOUNTEREN    = 12'h306;
localparam logic [11:0] CSR_MENVCFG       = 12'h30A;

localparam logic [11:0] CSR_MCOUNTINHIBIT = 12'h320;
localparam logic [11:0] CSR_MSCRATCH      = 12'h340;
localparam logic [11:0] CSR_MEPC          = 12'h341;
localparam logic [11:0] CSR_MCAUSE        = 12'h342;
localparam logic [11:0] CSR_MTVAL         = 12'h343;
localparam logic [11:0] CSR_MIP           = 12'h344;
localparam logic [11:0] CSR_MTINST        = 12'h34A; // H v1.0: Machine Trap Instruction
localparam logic [11:0] CSR_MTVAL2        = 12'h34B; // H v1.0: Machine Bad Guest Physical Address

// Zkr Machine Security Configuration CSR (sseed[9], useed[8])
localparam logic [11:0] CSR_MSECCFG       = 12'h747;
localparam int MSECCFG_USEED_BIT          = 8;
localparam int MSECCFG_SSEED_BIT          = 9;

// PMP CSRs (RV64: pmpcfg0/2 even indices only; pmpaddr0..15)
localparam logic [11:0] CSR_PMPCFG0       = 12'h3A0;
localparam logic [11:0] CSR_PMPCFG2       = 12'h3A2;
localparam logic [11:0] CSR_PMPADDR0      = 12'h3B0;
localparam logic [11:0] CSR_PMPADDR15     = 12'h3BF;

// Machine 64-bit Counters (no *H registers on RV64)
localparam logic [11:0] CSR_MCYCLE        = 12'hB00;
localparam logic [11:0] CSR_MINSTRET      = 12'hB02;

// ============================================================================
// 3. Supervisor (HS) CSR Addresses
// ============================================================================
localparam logic [11:0] CSR_SSTATUS       = 12'h100;
localparam logic [11:0] CSR_SIE           = 12'h104;
localparam logic [11:0] CSR_STVEC         = 12'h105;
localparam logic [11:0] CSR_SCOUNTEREN    = 12'h106;
localparam logic [11:0] CSR_SENVCFG       = 12'h10A;
localparam logic [11:0] CSR_SSCRATCH      = 12'h140;
localparam logic [11:0] CSR_SEPC          = 12'h141;
localparam logic [11:0] CSR_SCAUSE        = 12'h142;
localparam logic [11:0] CSR_STVAL         = 12'h143;
localparam logic [11:0] CSR_SIP           = 12'h144;
localparam logic [11:0] CSR_SATP          = 12'h180;

// ============================================================================
// 4. Hypervisor (H v1.0) & Virtual Supervisor (VS) CSR Addresses
// ============================================================================
localparam logic [11:0] CSR_HSTATUS       = 12'h600;
localparam logic [11:0] CSR_HEDELEG       = 12'h602;
localparam logic [11:0] CSR_HIDELEG       = 12'h603;
localparam logic [11:0] CSR_HIE           = 12'h604;
localparam logic [11:0] CSR_HTIMEDELTA    = 12'h605;
localparam logic [11:0] CSR_HCOUNTEREN    = 12'h606;
localparam logic [11:0] CSR_HGEIE         = 12'h607;
localparam logic [11:0] CSR_HENVCFG       = 12'h60A;
localparam logic [11:0] CSR_HTVAL         = 12'h643;
localparam logic [11:0] CSR_HIP           = 12'h644;
localparam logic [11:0] CSR_HVIP          = 12'h645;
localparam logic [11:0] CSR_HTINST        = 12'h64A;
localparam logic [11:0] CSR_HGATP         = 12'h680;
localparam logic [11:0] CSR_HGEIP         = 12'hE12;

localparam logic [11:0] CSR_VSSTATUS      = 12'h200;
localparam logic [11:0] CSR_VSIE          = 12'h204;
localparam logic [11:0] CSR_VSTVEC        = 12'h205;
localparam logic [11:0] CSR_VSSCRATCH     = 12'h240;
localparam logic [11:0] CSR_VSEPC         = 12'h241;
localparam logic [11:0] CSR_VSCAUSE       = 12'h242;
localparam logic [11:0] CSR_VSTVAL        = 12'h243;
localparam logic [11:0] CSR_VSIP          = 12'h244;
localparam logic [11:0] CSR_VSATP         = 12'h280;

// ============================================================================
// 5. User-Mode FP (F/D), RVV 1.0 (V), Zkr (SEED) & Counters
// ============================================================================
localparam logic [11:0] CSR_FFLAGS        = 12'h001; // Active RV64FD
localparam logic [11:0] CSR_FRM           = 12'h002; // Active RV64FD
localparam logic [11:0] CSR_FCSR          = 12'h003; // Active RV64FD
localparam logic [11:0] CSR_SEED          = 12'h015; // Active Zkr entropy source (RW-only!)

localparam logic [11:0] CSR_VSTART        = 12'h008; // Active RVV 1.0
localparam logic [11:0] CSR_VXSAT         = 12'h009; // Active RVV 1.0
localparam logic [11:0] CSR_VXRM          = 12'h00A; // Active RVV 1.0
localparam logic [11:0] CSR_VCSR          = 12'h00F; // Active RVV 1.0
localparam logic [11:0] CSR_VL            = 12'hC20; // Active RVV 1.0 (RO)
localparam logic [11:0] CSR_VTYPE         = 12'hC21; // Active RVV 1.0 (RO)
localparam logic [11:0] CSR_VLENB         = 12'hC22; // Active RVV 1.0 (RO = VELA_VLENB = 16)

localparam logic [11:0] CSR_CYCLE         = 12'hC00;
localparam logic [11:0] CSR_TIME          = 12'hC01;
localparam logic [11:0] CSR_INSTRET       = 12'hC02;

// ============================================================================
// 6. RV64 Bitfield Masks, HSTATUS, SATP/HGATP & MISA
// ============================================================================
localparam int MSTATUS_SIE_BIT  = 1;
localparam int MSTATUS_MIE_BIT  = 3;
localparam int MSTATUS_SPIE_BIT = 5;
localparam int MSTATUS_MPIE_BIT = 7;
localparam int MSTATUS_SPP_BIT  = 8;
localparam int MSTATUS_VS_LO    = 9;
localparam int MSTATUS_VS_HI    = 10;
localparam int MSTATUS_MPP_LO   = 11;
localparam int MSTATUS_MPP_HI   = 12;
localparam int MSTATUS_FS_LO    = 13;
localparam int MSTATUS_FS_HI    = 14;
localparam int MSTATUS_MPRV_BIT = 17;
localparam int MSTATUS_SUM_BIT  = 18;
localparam int MSTATUS_MXR_BIT  = 19;
localparam int MSTATUS_TVM_BIT  = 20;
localparam int MSTATUS_TW_BIT   = 21;
localparam int MSTATUS_TSR_BIT  = 22;
localparam int MSTATUS_UXL_LO   = 32;
localparam int MSTATUS_UXL_HI   = 33;
localparam int MSTATUS_SXL_LO   = 34;
localparam int MSTATUS_SXL_HI   = 35;
localparam int MSTATUS_GVA_BIT  = 38; // H v1.0
localparam int MSTATUS_MPV_BIT  = 39; // H v1.0
localparam int MSTATUS_SD_BIT   = 63;

// HSTATUS bit positions (H v1.0)
localparam int HSTATUS_VSBE_BIT = 5;
localparam int HSTATUS_GVA_BIT  = 6;
localparam int HSTATUS_SPV_BIT  = 7;
localparam int HSTATUS_SPVP_BIT = 8;
localparam int HSTATUS_HU_BIT   = 9;
localparam int HSTATUS_VGEIN_LO = 12;
localparam int HSTATUS_VGEIN_HI = 17;
localparam int HSTATUS_VTVM_BIT = 20;
localparam int HSTATUS_VTW_BIT  = 21;
localparam int HSTATUS_VTSR_BIT = 22;
localparam int HSTATUS_VSXL_LO  = 32;
localparam int HSTATUS_VSXL_HI  = 33;

// Fixed XLEN bits (UXL=2, SXL=2; HSTATUS.VSXL=2)
localparam logic [63:0] MSTATUS_XL_FIXED  = 64'h0000_000A_0000_0000;
localparam logic [63:0] HSTATUS_XL_FIXED  = 64'h0000_0002_0000_0000;

// Writable masks incorporating FS[14:13], VS[10:9], GVA[38], MPV[39]
localparam logic [63:0] SSTATUS_WR_MASK   = 64'h0000_0000_000C_0122
                                          | (VELA_ENABLE_FPU ? 64'h0000_0000_0000_6000 : 64'd0)
                                          | (VELA_ENABLE_RVV ? 64'h0000_0000_0000_0600 : 64'd0);
localparam logic [63:0] MSTATUS_WR_MASK   = 64'h0000_0000_007E_19AA
                                          | (VELA_ENABLE_FPU ? 64'h0000_0000_0000_6000 : 64'd0)
                                          | (VELA_ENABLE_RVV ? 64'h0000_0000_0000_0600 : 64'd0)
                                          | (VELA_ENABLE_H   ? 64'h0000_00C0_0000_0000 : 64'd0);
localparam logic [63:0] HSTATUS_WR_MASK   = 64'h0000_0000_0070_03C0; // VTSR|VTW|VTVM|HU|SPVP|SPV|GVA

// SATP / VSATP / HGATP MODE encodings (RV64)
localparam logic [3:0] SATP_MODE_BARE   = 4'd0;
localparam logic [3:0] SATP_MODE_SV39   = 4'd8;
localparam logic [3:0] HGATP_MODE_BARE  = 4'd0;
localparam logic [3:0] HGATP_MODE_SV39X4 = 4'd8;

// Interrupt bit positions in mip/mie/mideleg/hip/hie/hvip/hideleg
localparam int IRQ_SSI_BIT  = 1;
localparam int IRQ_VSSI_BIT = 2;  // H v1.0
localparam int IRQ_MSI_BIT  = 3;
localparam int IRQ_STI_BIT  = 5;
localparam int IRQ_VSTI_BIT = 6;  // H v1.0
localparam int IRQ_MTI_BIT  = 7;
localparam int IRQ_SEI_BIT  = 9;
localparam int IRQ_VSEI_BIT = 10; // H v1.0
localparam int IRQ_MEI_BIT  = 11;
localparam int IRQ_SGEI_BIT = 12; // H v1.0

localparam logic [63:0] IRQ_VS_MASK      = 64'h0000_0000_0000_0444; // VSEI(10)|VSTI(6)|VSSI(2)
localparam logic [63:0] MIP_SW_WR_MASK   = 64'h0000_0000_0000_0222 | (VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0);
localparam logic [63:0] MIE_WR_MASK      = 64'h0000_0000_0000_0AAA | (VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0);
localparam logic [63:0] MIDELEG_WR_MASK  = 64'h0000_0000_0000_0222 | (VELA_ENABLE_H ? IRQ_VS_MASK : 64'd0);
localparam logic [63:0] HIDELEG_WR_MASK  = 64'h0000_0000_0000_0444; // Only VSSI/VSTI/VSEI delegable to VS
localparam logic [63:0] MEDELEG_WR_MASK  = VELA_ENABLE_H ? 64'h0000_0000_00F0_B7FF : 64'h0000_0000_0000_B3FF;
localparam logic [63:0] HEDELEG_WR_MASK  = 64'h0000_0000_0000_B1FF; // Excludes ECALL_HS(9)/VS(10)/M(11) & GPF(20..23)

// MISA: MXL=2 ([63:62]=2'b10) | V(21) | U(20) | S(18) | M(12) | I(8) | H(7) | F(5) | D(3) | C(2) | B(1) | A(0)
// Note: Scalar Crypto (K: Zkn/Zks/Zkr/Zkt) has no MISA letter bit; reported in DT/ISA string.
localparam logic [63:0] MISA_BASE_RV64IMASU = 64'h8000_0000_0014_1101;
localparam logic [63:0] MISA_FD_MASK        = 64'h0000_0000_0000_0028; // F(5) | D(3)
localparam logic [63:0] MISA_C_MASK         = 64'h0000_0000_0000_0004; // C(2)
localparam logic [63:0] MISA_B_MASK         = 64'h0000_0000_0000_0002; // B(1)
localparam logic [63:0] MISA_H_MASK         = 64'h0000_0000_0000_0080; // H(7)
localparam logic [63:0] MISA_V_MASK         = 64'h0000_0000_0020_0000; // V(21)

localparam logic [63:0] MISA_RV64GCBKHVSU = MISA_BASE_RV64IMASU
                                          | (VELA_ENABLE_FPU ? MISA_FD_MASK : 64'd0)
                                          | (VELA_ENABLE_RVC ? MISA_C_MASK  : 64'd0)
                                          | (VELA_ENABLE_B   ? MISA_B_MASK  : 64'd0)
                                          | (VELA_ENABLE_H   ? MISA_H_MASK  : 64'd0)
                                          | (VELA_ENABLE_RVV ? MISA_V_MASK  : 64'd0);

`endif // VELA_CSR_DEFS_SVH

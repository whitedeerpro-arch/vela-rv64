// SPDX-License-Identifier: MIT
// Vela-RV64 Memory, Translation (Sv39), Cache (64B Line) & Bus Contracts
// Flat packed structs for clean SystemVerilog RTL.

`ifndef VELA_MEM_DEFS_SVH
`define VELA_MEM_DEFS_SVH

`include "vela_defs.svh"

// ============================================================================
// 1. Sv39 & Sv39x4 (H v1.0 Two-Stage) Page Table Walker Request / Response
// ============================================================================
localparam int VELA_VPN_W  = VELA_VADDR_W - 12; // 27 bits: VPN[2]=9b, VPN[1]=9b, VPN[0]=9b
localparam int VELA_GVPN_W = VELA_GPA_W - 12;   // 29 bits: Sv39x4 GPA[40:12] (VPN[2]=11b)
localparam int VELA_PPN_W  = VELA_PADDR_W - 12; // 28 bits (for 40-bit PA; satp.PPN is 44b)

typedef enum logic [1:0] {
  PG_4K = 2'd0,  // Level-0 leaf (4 KiB)
  PG_2M = 2'd1,  // Level-1 superpage (2 MiB)
  PG_1G = 2'd2   // Level-2 gigapage (1 GiB)
} sv39_pg_size_e;

typedef struct packed {
  logic                  valid;
  logic                  is_data;      // 0 = iTLB miss, 1 = dTLB miss
  logic                  is_store;     // For access/guest-PF permission & D-bit checks
  logic                  is_exec_hlvx; // 1 for HLVX.* execute-only check (ignores MXR)
  logic                  v_mode;       // 1 = two-stage VS/VU or HLV/HSV translation
  logic [1:0]            eff_priv;     // Effective Stage-1 priv (PRIV_U or PRIV_S)
  logic                  s1_sum;       // Effective Stage-1 SUM (vsstatus.SUM when v_mode)
  logic                  s1_mxr;       // Effective Stage-1 MXR (mstatus.MXR | vsstatus.MXR when v_mode)
  logic                  m_mxr;        // Host mstatus.MXR (for Stage-2 G-stage read!)
  logic [VELA_GPA_W-1:0]   vaddr;        // 41-bit: {2'b00, VA[38:0]} when !s1_bare, or GPA[40:0] when s1_bare
  logic [43:0]           root_ppn;     // Stage-1 satp/vsatp PPN[43:0]
  logic [43:0]           hgatp_ppn;    // Stage-2 hgatp PPN[43:0] (16 KiB aligned root)
  logic                  s1_bare;      // Stage-1 Bare (vsatp.MODE == 0)
  logic                  s2_bare;      // Stage-2 Bare (hgatp.MODE == 0)
} ptw_req_t;

typedef struct packed {
  logic                  valid;
  logic                  is_data;
  logic [VELA_GVPN_W-1:0]  vpn;          // 29-bit GVPN (vaddr[40:12])
  logic [VELA_PPN_W-1:0]   ppn;          // Final translated Host PA[39:12]
  logic [1:0]            pg_size;      // sv39_pg_size_e (4K / 2M / 1G)
  logic [7:0]            pte_flags;    // Stage-1 {D, A, G, U, X, W, R, V}
  logic [3:0]            g_flags;      // Stage-2 {D, X, W, R} (4'b1111 when !v_mode or s2_bare)
  logic                  fault;        // Stage-1 Page fault
  logic                  guest_fault;  // Stage-2 Guest-Page fault (H v1.0)
  logic                  access_fault; // Physical access/range fault
  logic [VELA_GPA_W-1:0]   fault_gpa;    // Failing GPA[40:0] for htval/mtval2
} ptw_rsp_t;

// ============================================================================
// 2. Physical Burst RAM Bus (128-bit, 4-beat = 64B Cache Line Refill & Writeback)
// ============================================================================
localparam int VELA_BUS_DATA_W = 128;
localparam int VELA_BUS_STRB_W = VELA_BUS_DATA_W / 8;

typedef struct packed {
  logic                     valid;
  logic                     we;       // 0 = read, 1 = write
  logic                     burst;    // 1 = 4-beat 64B line burst, 0 = single beat
  logic [3:0]               id;       // Transaction ID (supports MSHR / out-of-order fill)
  logic [VELA_PADDR_W-1:0]    addr;     // Byte address
  logic [VELA_BUS_DATA_W-1:0] wdata;
  logic [VELA_BUS_STRB_W-1:0] wstrb;
  logic                     wlast;
} mem_burst_req_t;

typedef struct packed {
  logic                     valid;
  logic [3:0]               id;
  logic [VELA_BUS_DATA_W-1:0] rdata;
  logic                     rlast;
  logic                     err;
} mem_burst_rsp_t;

// ============================================================================
// 3. 64-bit Uncached MMIO Channel (CPU MemBlock -> CLINT/PLIC/UART/Timer/SysCon)
// ============================================================================
typedef struct packed {
  logic                   valid;
  logic                   we;
  logic [VELA_PADDR_W-1:0]  addr;
  logic [VELA_XLEN-1:0]     wdata;
  logic [VELA_XLEN/8-1:0]   wstrb;
} mmio_req_t;

typedef struct packed {
  logic                   valid;
  logic [VELA_XLEN-1:0]     rdata;
  logic                   err;
} mmio_rsp_t;

// ============================================================================
// 4. Backend -> MemBlock Dual-Port Issue & VELA_RENAME_W-Wide Allocation
// ============================================================================
localparam int VELA_DC_TAG_W = VELA_LQ_W + 1; // 7 bits for 64-entry LQ (0..63 loads, 64..127 special/prefetch)
localparam logic [VELA_DC_TAG_W-1:0] VELA_DC_TAG_PREF = {VELA_DC_TAG_W{1'b1}}; // Max tag = hardware prefetch

typedef struct packed {
  logic                    valid;
  logic [5:0]              lsu_op;      // lsu_op_e (supports Int + FP FLW/FLD/FSW/FSD + LR/SC/AMO)
  logic [3:0]              amo_op;      // amo_op_e
  logic                    is_word32;   // 1 = .W atomic/LR/SC, 0 = .D
  logic                    is_store;
  logic                    is_load;
  logic                    is_serial;
  logic [1:0]              rd_dom;      // reg_domain_e (REG_DOM_INT or REG_DOM_FP)
  logic [VELA_XLEN-1:0]      base_val;    // rs1 (Int GPR)
  logic [VELA_XLEN-1:0]      store_val;   // rs2 (Int GPR or FP FPR for FSW/FSD)
  logic [31:0]             imm;
  logic [VELA_ROB_W-1:0]     rob_idx;
  logic [VELA_AREG_W-1:0]    arch_rd;     // Architectural rd for Whole-RF RUNLTS digest
  logic [VELA_PRF_W-1:0]     pd;
  logic                    rd_en;
  logic                    is_sta_only; // STA/STD split: 1 = Store Address phase only (no data yet)
  logic                    is_std_only; // STA/STD split: 1 = Store Data phase only (addr already in SQ)
  logic [VELA_LQ_W-1:0]      lq_idx;
  logic [VELA_SQ_W-1:0]      sq_idx;
  logic [VELA_BR_MASK_W-1:0] br_dep_mask;
  // M11 Track 2: Speculative 3:2 CSA Scaled-Indexed & PC-Rel/Hi20 AGU Mode
  logic [1:0]              agu_mode;    // 0=base+imm, 1=CSA(base,idx<<shamt,imm), 2=PC+imm, 3=0+imm
  logic [1:0]              agu_shamt;   // 0..3 for ADD / SH1ADD / SH2ADD / SH3ADD
  logic                    agu_uw;      // 1 = zero-extend idx[31:0] (.UW Zba ops)
} mem_issue_t;

// M17D1: Dedicated Zero-AGU-Contention Store-Data-Only (STD) Channel
typedef struct packed {
  logic                    valid;
  logic [VELA_XLEN-1:0]      store_val;   // rs2 (Int GPR or FP FPR for FSW/FSD)
  logic [VELA_ROB_W-1:0]     rob_idx;
  logic [VELA_SQ_W-1:0]      sq_idx;
  logic [VELA_BR_MASK_W-1:0] br_dep_mask;
} mem_std_t;

typedef struct packed {
  logic                    valid;
  logic                    is_load;
  logic                    is_store;
  logic [VELA_ROB_W-1:0]     rob_idx;
  logic [VELA_BR_MASK_W-1:0] br_dep_mask;
  logic [7:0]              pc_idx;      // PC[9:2] for Store Sets (SSIT+LFST)
} mem_alloc_t;

// ============================================================================
// 5. Coherence-Ready L2 MESI & External Snoop/Probe Contracts (TileLink-C/ACE)
//    Prepared for future multi-core multi-core cluster integration.
// ============================================================================
typedef enum logic [1:0] {
  L2_MESI_I = 2'd0,  // Invalid
  L2_MESI_S = 2'd1,  // Shared (Clean)
  L2_MESI_E = 2'd2,  // Exclusive (Clean)
  L2_MESI_M = 2'd3   // Modified (Dirty)
} l2_mesi_e;

typedef enum logic [1:0] {
  SNOOP_NONE     = 2'd0,
  SNOOP_TO_N     = 2'd1,  // Invalidate line (return dirty data if M)
  SNOOP_TO_B     = 2'd2,  // Downgrade M/E -> S (return dirty data if M)
  SNOOP_COPYBACK = 2'd3   // Clean copyback without invalidation (M -> E/S)
} l2_snoop_op_e;

typedef struct packed {
  logic                    valid;
  logic [1:0]              op;      // l2_snoop_op_e
  logic [VELA_PADDR_W-1:0]   paddr;   // 64B cache-line physical address
  logic [3:0]              id;
} l2_snoop_req_t;

typedef struct packed {
  logic                    valid;
  logic [3:0]              id;
  logic                    hit;
  logic                    has_data; // 1 if returning dirty 64B line (4 beats of 128b)
  logic [127:0]            rdata;
  logic                    rlast;
} l2_snoop_rsp_t;

typedef struct packed {
  logic                    valid;
  logic                    inv_ic;  // 1 if L1 I$ snoop filter indicates presence
  logic                    inv_dc;  // 1 if L1 D$ snoop filter indicates presence
  logic [VELA_PADDR_W-1:0]   paddr;
} l1_backinv_t;

// ============================================================================
// 5. Coherent Vector LSU Channel (vela_vpu128 <-> vela_memblock)
// ============================================================================
typedef struct packed {
  logic                    valid;
  logic                    we;      // 0 = vector load beat, 1 = vector store beat
  logic [VELA_XLEN-1:0]      vaddr;   // Virtual address (translated via Sv39/Sv39x4 D-TLB+PTW)
  logic [1:0]              size;    // 0=1B, 1=2B, 2=4B, 3=8B
  logic [63:0]             wdata;   // Low-aligned element/beat write data
} vmem_req_t;

typedef struct packed {
  logic                    valid;
  logic [63:0]             rdata;   // Low-aligned element/beat read data
  logic                    exc_valid;
  logic [4:0]              exc_code;
  logic [VELA_XLEN-1:0]      exc_tval;
  logic [VELA_XLEN-1:0]      exc_tval2;
} vmem_rsp_t;

`endif // VELA_MEM_DEFS_SVH

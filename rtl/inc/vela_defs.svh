// SPDX-License-Identifier: MIT
// Vela-RV64 Global Architectural Definitions & Inter-Domain Packed Structs
// Target ISA: RV64GCBKHV (RV64IMAFDC_Zicsr_Zifencei + B[Zba/Zbb/Zbc/Zbs]
//             + K[Zkn/Zks/Zkr/Zkt] + H[Hypervisor v1.0, Sv39x4] + V[RVV 1.0, VLEN=128])
//             + Priv v1.12 (M/HS/U/VS/VU + Sv39)
//
// RTL coding compatibility contract (STRICTLY ENFORCED):
//   - Verilator 4.028 (`--lint-only -Wall`)
//   - Clean Verilator-ready SystemVerilog (`--lint-only -Wall`)
//   - Verilator (`-sverilog`)
// Rules:
//   - File-scope localparam / typedef enum / typedef struct packed ONLY (no SV package/import).
//   - No SV interface/modport, no unpacked array ports, no PARAM'(expr) casts, no '{...} patterns.
//   - Guard all $fatal/$error/assertions with `ifndef VELA_NO_RVFI.
//   - TRUE PARAMETERIZATION: All RTL modules MUST derive widths from VELA_* localparams below.

`ifndef VELA_DEFS_SVH
`define VELA_DEFS_SVH

// ============================================================================
// 1. Global ISA, Feature Flags & Width Parameters (Full RV64GCBKHV + Sv39/Sv39x4)
// ============================================================================
localparam int VELA_XLEN            = 64;
localparam int VELA_VADDR_W         = 39;   // Sv39 canonical VA (bit 38 sign-extends to [63:39])
localparam int VELA_GPA_W           = 41;   // Sv39x4 Guest Physical Address (41-bit GPA)
localparam int VELA_PADDR_W         = 40;   // 1 TiB host physical address space
localparam int VELA_PC_HW_W         = VELA_VADDR_W - 1; // Halfword-aligned PC[38:1] = 38 bits
localparam int VELA_ASID_W          = 16;   // Full Sv39 16-bit ASID
localparam int VELA_VMID_W          = 14;   // Full Sv39x4 14-bit VMID

// ISA Extension Feature Flags (All RV64GCBKHV interfaces frozen; staged activation)
// M1A Bring-up: RV64IMAC + B + K active; F/D (G), H (Hypervisor), V (RVV 1.0) interfaces preserved
localparam bit VELA_ENABLE_RVC      = 1'b1; // C: RV64GC compressed (Zca + Zcd)
localparam bit VELA_ENABLE_B        = 1'b1; // B: Zba + Zbb + Zbc + Zbs
localparam bit VELA_ENABLE_K        = 1'b1; // K: Zkn + Zks + Zkr + Zkt
localparam bit VELA_ENABLE_FPU      = 1'b1; // G(FD): IEEE-754 SP/DP FPU (M5A active -> full RV64GCBK)
localparam bit VELA_ENABLE_ZICOND   = 1'b1; // Zicond: Conditional Zero Ops (czero.eqz / czero.nez, M8-D)
localparam bit VELA_ENABLE_H        = 1'b1; // H: Hypervisor v1.0 (M9 active -> full RV64GCBKH_Zicond)
localparam bit VELA_ENABLE_RVV      = 1'b1; // V: RVV 1.0 VLEN=128 (M14B active -> full RV64GCBKHV_Zicond)
localparam int VELA_VLEN            = 128;  // Vector Register Length (bits)
localparam int VELA_ELEN            = 64;   // Maximum Vector Element Width (bits)
localparam int VELA_VLENB           = VELA_VLEN / 8; // 16 bytes per vector register
localparam int VELA_VL_W            = 8;    // Covers vl up to 128 (VLEN=128, SEW=8, LMUL=8 -> max vl=128)

// ============================================================================
// 2. Superscalar Pipeline Widths (4-Wide Default; Parameterized for 2/4/6-Wide)
// ============================================================================
localparam int VELA_W               = 4;    // Master pipeline width (4-Wide default, scalable to 6)
localparam int VELA_FETCH_W         = VELA_W; // Up to 4 insns/cycle into IBuffer
localparam int VELA_FETCH_BYTES     = 16;   // 16B fetch window (8 halfwords -> 4x32b or 8x16b)
localparam int VELA_FETCH_HW_NUM    = VELA_FETCH_BYTES / 2; // 8 halfwords
localparam int VELA_FETCH_OFF_W     = 3;    // $clog2(VELA_FETCH_HW_NUM) = 3 bits (0..7)
localparam int VELA_DECODE_W        = VELA_W;
localparam int VELA_RENAME_W        = VELA_W;
localparam int VELA_DISPATCH_W      = VELA_W;
localparam int VELA_COMMIT_W        = VELA_W;

// Issue / Execute / Writeback Topology (9 Execution Ports: 4 Int/BKU/MDU/CSR + 2 Mem + 2 FP + 1 Vec)
// Port0: ALU0 + BRU0
// Port1: ALU1 + BRU1 + MDU + BKU (RV64B + RV64K)
// Port2: ALU2 + CSR/SYS (incl. H/V CSRs & HFENCE)
// Port3: ALU3
// Port4: AGU0 (LD0 / FP-LD / HLV)
// Port5: AGU1 (ST / LD1 / FP-ST / HSV)
// Port6: FPU0 (FMA / FADD / FMUL / FSGNJ / FMINMAX / FCMP / FCVT / FMV)
// Port7: FPU1 (FDIV / FSQRT)
// Port8: VPU0 (RVV 1.0 128-bit Vector Engine + Vector LSU)
localparam int VELA_INT_ISSUE_W     = 4;
localparam int VELA_MEM_ISSUE_W     = 2;
localparam int VELA_FP_ISSUE_W      = VELA_ENABLE_FPU ? 2 : 0;
localparam int VELA_VEC_ISSUE_W     = VELA_ENABLE_RVV ? 1 : 0;
localparam int VELA_ISSUE_PORTS     = VELA_INT_ISSUE_W + VELA_MEM_ISSUE_W + VELA_FP_ISSUE_W + VELA_VEC_ISSUE_W;
localparam int VELA_CDB_W           = VELA_ISSUE_PORTS + 1; // +1 dedicated Mem1 (AGU1 Load1) writeback channel

// ============================================================================
// 3. Dual-Domain Scalar PRF (Int + FP), Decoupled VRF, Checkpoints & Queues
// ============================================================================
localparam int VELA_ARCH_REGS       = 32;
localparam int VELA_AREG_W          = 5;

localparam int VELA_PRF_ENTRIES     = 224;  // Integer Physical Register File (x0..x31 + 192 rename regs)
localparam int VELA_PRF_W           = 8;
localparam int VELA_FPRF_ENTRIES    = 160;  // FP Physical Register File (f0..f31, NaN-boxed 64-bit)
localparam int VELA_FPRF_W          = 8;    // Shares 8-bit tag width with Int PRF for uniform IQ/CDB
localparam int VELA_VREG_ENTRIES    = 32;   // Architectural Vector Register File (32 x 128-bit in VPU)

localparam int VELA_BR_CHKPT_NUM    = 32;   // 32 speculative branch checkpoints (matched to 64-FTQ / 192-ROB)
localparam int VELA_BR_MASK_W       = 32;
localparam int VELA_BR_ID_W         = 5;

localparam int VELA_FTQ_ENTRIES     = 64;
localparam int VELA_FTQ_W           = 6;
localparam int VELA_IBUF_ENTRIES    = 16;
localparam int VELA_ROB_ENTRIES     = 192;
localparam int VELA_ROB_W           = 8;    // Covers up to 192 ROB entries
localparam int VELA_IQ_ENTRIES      = 24;   // Per split IQ bank
localparam int VELA_IQ_W            = 5;
localparam int VELA_LQ_ENTRIES      = 64;
localparam int VELA_LQ_W            = 6;
localparam int VELA_SQ_ENTRIES      = 64;
localparam int VELA_SQ_W            = 6;

// ============================================================================
// 4. Cache & TLB Geometry (64 KB 8-Way True VIPT + 1-Bit Color Anti-Aliasing, 64B Line)
// ============================================================================
localparam int VELA_LINE_BYTES      = 64;
localparam int VELA_LINE_OFF_W      = 6;
localparam int VELA_ICACHE_SETS     = 128;
localparam int VELA_ICACHE_IDX_W    = 7;
localparam int VELA_ICACHE_WAYS     = 8;    // 128 sets x 8 ways x 64B = 64 KB True VIPT (1-bit color)
localparam int VELA_DCACHE_SETS     = 128;
localparam int VELA_DCACHE_IDX_W    = 7;
localparam int VELA_DCACHE_WAYS     = 8;    // 128 sets x 8 ways x 64B = 64 KB True VIPT + 1-bit color anti-alias
localparam int VELA_DCACHE_MSHR_NUM = 8;    // Non-blocking L1 D$ MSHRs (matched 1:1 to 8 L2 MSHRs)
localparam int VELA_ITLB_ENTRIES    = 32;
localparam int VELA_DTLB_ENTRIES    = 64;
localparam int VELA_STLB_ENTRIES    = 256;  // Unified L2 Shared TLB (64 sets x 4 ways, ASID + VMID tagged)

// ============================================================================
// 5. Frontier Hybrid BPU Parameters (TAGE-MP-RUNLTS + 2-Slot FTB, ~64 KB)
// ============================================================================
localparam int VELA_FTB_SLOTS       = 2;    // Up to 2 branch slots per 16B fetch block
localparam int VELA_GHR_W           = 320;  // Matches 6-table TAGE longest history (320)
localparam int VELA_PHR_W           = 32;   // Path history bits
localparam int VELA_RAS_DEPTH       = 32;
localparam int VELA_RAS_W           = 5;
localparam int VELA_BPU_META_W      = 128;  // Packed TAGE + MP-Perceptron + RUNLTS + ITTAGE train meta
localparam int VELA_WB_DIG_PORTS    = 2;    // Flopped writeback digest lanes for Whole-RF RUNLTS
localparam int VELA_WB_DIG_W        = 12;   // Compressed low-entropy data digest width

// ============================================================================
// 6. Privilege Modes, Exceptions (5-bit for H v1.0), Domains & Fence Scopes
// ============================================================================
typedef enum logic [1:0] {
  PRIV_U = 2'b00,  // U-mode (V=0) or VU-mode (V=1)
  PRIV_S = 2'b01,  // HS-mode (V=0) or VS-mode (V=1)
  PRIV_M = 2'b11   // M-mode (V always 0)
} priv_mode_e;

typedef enum logic [1:0] {
  REG_DOM_INT  = 2'd0,  // x0..x31
  REG_DOM_FP   = 2'd1,  // f0..f31 (RV64FD)
  REG_DOM_VEC  = 2'd2,  // v0..v31 (RVV 1.0)
  REG_DOM_NONE = 2'd3
} reg_domain_e;

// 5-bit Exception Codes (Privileged v1.12 + Hypervisor v1.0)
typedef enum logic [4:0] {
  EXC_INSN_MISALIGNED    = 5'd0,
  EXC_INSN_ACCESS_FAULT  = 5'd1,
  EXC_ILLEGAL_INSN       = 5'd2,
  EXC_BREAKPOINT         = 5'd3,
  EXC_LOAD_MISALIGNED    = 5'd4,
  EXC_LOAD_ACCESS_FAULT  = 5'd5,
  EXC_STORE_MISALIGNED   = 5'd6,
  EXC_STORE_ACCESS_FAULT = 5'd7,
  EXC_ECALL_U            = 5'd8,
  EXC_ECALL_S            = 5'd9,   // HS-mode ECALL
  EXC_ECALL_VS           = 5'd10,  // VS-mode ECALL (H v1.0)
  EXC_ECALL_M            = 5'd11,
  EXC_INSN_PAGE_FAULT    = 5'd12,
  EXC_LOAD_PAGE_FAULT    = 5'd13,
  EXC_STORE_PAGE_FAULT   = 5'd15,
  EXC_INSN_GUEST_PF      = 5'd20,  // Instruction Guest-Page Fault (H v1.0)
  EXC_LOAD_GUEST_PF      = 5'd21,  // Load Guest-Page Fault (H v1.0)
  EXC_VIRTUAL_INSN       = 5'd22,  // Virtual Instruction Exception (H v1.0)
  EXC_STORE_GUEST_PF     = 5'd23   // Store/AMO Guest-Page Fault (H v1.0)
} exc_code_e;

localparam logic [4:0] EXC_NONE = 5'd0;

typedef enum logic [2:0] {
  SFENCE_ALL        = 3'd0,
  SFENCE_ASID       = 3'd1,
  SFENCE_VADDR      = 3'd2,
  SFENCE_VADDR_ASID = 3'd3,
  HFENCE_VVMA_ALL   = 3'd4,
  HFENCE_VVMA_SPEC  = 3'd5,
  HFENCE_GVMA_ALL   = 3'd6,
  HFENCE_GVMA_SPEC  = 3'd7
} sfence_scope_e;

// ============================================================================
// 7. Frontier BPU / FTQ / 4-Wide Frontend Contracts (2-Slot FTB)
// ============================================================================
typedef enum logic [2:0] {
  CFI_NONE   = 3'd0,
  CFI_BR     = 3'd1,
  CFI_JAL    = 3'd2,
  CFI_CALL   = 3'd3,
  CFI_RET    = 3'd4,
  CFI_IND    = 3'd5,  // Non-return indirect JALR (ITTAGE)
  CFI_ICALL  = 3'd6   // Indirect JALR call (RAS push + ITTAGE)
} cfi_type_e;

typedef struct packed {
  logic                        valid;
  logic [VELA_FETCH_OFF_W-1:0]   offset;      // Halfword offset (0..7) in 16B fetch window
  logic                        is_rvc;
  logic [2:0]                  cfi_type;    // cfi_type_e
  logic                        pred_taken;
  logic [VELA_PC_HW_W-1:0]       pred_target; // Target PC[38:1]
} bpu_slot_t;

typedef struct packed {
  logic                        valid;
  logic [VELA_PC_HW_W-1:0]       start_pc;    // Halfword-aligned block start PC[38:1]
  logic [VELA_FETCH_OFF_W-1:0]   fall_off;    // Block fall-through halfword length (1..8 encoded as len-1)
  bpu_slot_t [VELA_FTB_SLOTS-1:0] slots;      // Slot 0: first branch; Slot 1: tail branch/jump
  logic                        taken_any;   // 1 if slot0 or slot1 predicted taken
  logic                        taken_slot;  // 0 = slot0 taken, 1 = slot1 taken
  logic                        low_conf;    // 1 if branch prediction confidence is low (guides IQ priority)
  logic [VELA_PC_HW_W-1:0]       next_pc;     // Resolved next-block PC[38:1]
  logic [VELA_RAS_W-1:0]         ras_tos;
  logic [VELA_PC_HW_W-1:0]       ras_top_val;
  logic [VELA_BPU_META_W-1:0]    meta;        // TAGE + MP-Perceptron + RUNLTS + ITTAGE train meta
} bpu_pred_t;

// M3 3-Stage Overriding BPU -> FTQ/IFU in-place patch & rewind packet
typedef struct packed {
  logic                        valid;       // 1 = S2 or S3 disagrees with S1/S2 -> patch FTQ[ftq_idx] & rewind tail
  logic                        is_s3;       // 1 = S3 override (+2c), 0 = S2 override (+1c)
  logic [VELA_FTQ_W-1:0]         ftq_idx;     // Target FTQ entry index allocated at S1
  bpu_pred_t                   pred;        // Corrected prediction payload
} bpu_ovrd_t;

// M3 S3 final metadata & low_conf completion writeback to FTQ/IFU (orthogonal to S2 override!)
typedef struct packed {
  logic                        valid;       // 1 = S3 completed for ftq_idx (even when !s3_ovrd)
  logic [VELA_FTQ_W-1:0]         ftq_idx;     // Target FTQ entry index
  logic                        low_conf;    // Final S3 low-confidence bit
  logic [VELA_BPU_META_W-1:0]    meta;        // Final S3 128-bit training metadata
} bpu_s3_meta_t;

// M18 IFU Predecode Phantom-Branch Guard -> FTQ & BPU fast 1-cycle recovery packet
typedef struct packed {
  logic                        valid;       // 1 = IFU caught pred_taken on non-CFI / misaligned / wrong-length slot
  logic [VELA_FTQ_W-1:0]         ftq_idx;     // Offending FTQ entry index
  logic [VELA_PC_HW_W-1:0]       start_pc;    // Offending block start_pc[38:1] (for uFTB/FTB invalidation)
  logic [VELA_PC_HW_W-1:0]       fall_pc;     // True sequential fall-through next-block PC[38:1]
} ifu_phantom_redir_t;

typedef struct packed {
  logic [VELA_PC_HW_W-1:0]       start_pc;
  logic                        cfi_valid;
  logic [VELA_FETCH_OFF_W-1:0]   cfi_offset;
  logic                        cfi_is_rvc;
  logic                        pred_taken;
  logic                        cfi_low_conf;
  logic [VELA_PC_HW_W-1:0]       ras_top_val;
} ftq_ifu_req_t;

typedef struct packed {
  logic                        valid;
  logic [VELA_PC_HW_W-1:0]       start_pc;
  logic [VELA_FTB_SLOTS-1:0]     slot_valid;
  logic [VELA_FTB_SLOTS-1:0][VELA_FETCH_OFF_W-1:0] slot_offset;
  logic [VELA_FTB_SLOTS-1:0]     slot_is_rvc;
  logic [VELA_FTB_SLOTS-1:0][2:0] slot_cfi_type;
  logic [VELA_FTB_SLOTS-1:0]     slot_actual_taken;
  logic [VELA_FTB_SLOTS-1:0]     slot_mispred;
  logic [VELA_PC_HW_W-1:0]       actual_target;
  logic [VELA_BPU_META_W-1:0]    meta;
} bpu_train_t;

typedef struct packed {
  logic                        valid;
  logic                        is_load;
  logic [VELA_AREG_W-1:0]        arch_rd;
  logic [VELA_WB_DIG_W-1:0]      digest;
} bpu_wb_dig_t;

typedef struct packed {
  logic                        valid;
  logic [31:0]                 inst;        // Raw 32b or zero-extended 16b RVC
  logic                        is_rvc;
  logic [VELA_FTQ_W-1:0]         ftq_idx;
  logic [VELA_FETCH_OFF_W-1:0]   ftq_offset;  // Halfword offset (0..7) from FTQ start_pc
  logic                        is_ftq_end;  // Final instruction of this FTQ block
  logic                        pred_taken;
  logic                        pred_low_conf;
  logic                        exc_valid;
  logic [4:0]                  exc_code;    // 5-bit exc_code_e (incl. Guest PF)
  logic                        exc_hi_half; // 1 if fault hit upper half of cross-page 32b insn
  logic [VELA_GPA_W-3:0]         exc_tval2;   // H v1.0: Guest PF GPA[40:2] for htval/mtval2
} if_ibuf_pkt_t;

// ============================================================================
// 8. Execution Units & Micro-Op Types (Full RV64GCBKHV)
// ============================================================================
typedef enum logic [2:0] {
  IQ_SEL_INT0 = 3'd0,  // ALU0 + BRU0
  IQ_SEL_INT1 = 3'd1,  // ALU1 + BRU1 + MDU + BKU (RV64B/K)
  IQ_SEL_INT2 = 3'd2,  // ALU2 + CSR/SYS (incl. H/V CSRs & HFENCE)
  IQ_SEL_MEM  = 3'd3,  // Dual-Issue AGU0(LD0/FP-LD/HLV) + AGU1(ST/LD1/FP-ST/HSV)
  IQ_SEL_FP   = 3'd4,  // Dual-Issue FPU0(FMA/ALU/CMP/CVT/MV) + FPU1(FDIV/FSQRT)
  IQ_SEL_VEC  = 3'd5,  // RVV 1.0 Vector Engine + Vector LSU (commit-ordered)
  IQ_SEL_INT3 = 3'd6,  // ALU3 independent integer port
  IQ_SEL_MEM1 = 3'd7   // Dedicated AGU1 Load-Only Pipe (LD1 / FP-LD1)
} iq_sel_e;

typedef enum logic [3:0] {
  FU_ALU     = 4'd0,
  FU_BRU     = 4'd1,
  FU_MDU     = 4'd2,
  FU_LSU     = 4'd3,
  FU_CSR     = 4'd4,
  FU_SYS     = 4'd5,
  FU_BKU     = 4'd6,   // RV64B (Zba/Zbb/Zbc/Zbs) + RV64K (Zkn/Zks/Zkt)
  FU_FPU     = 4'd7,   // RV64FD (IEEE-754 SP/DP FPU)
  FU_VEC     = 4'd8,   // RVV 1.0 Vector ALU/MAC/FP/Mask/Permute/vsetvl
  FU_VEC_LSU = 4'd9    // RVV 1.0 Vector Load/Store
} fu_cat_e;

typedef enum logic [5:0] {
  ALU_ADD   = 6'd0,
  ALU_SUB   = 6'd1,
  ALU_SLL   = 6'd2,
  ALU_SLT   = 6'd3,
  ALU_SLTU  = 6'd4,
  ALU_XOR   = 6'd5,
  ALU_SRL   = 6'd6,
  ALU_SRA   = 6'd7,
  ALU_OR    = 6'd8,
  ALU_AND   = 6'd9,
  ALU_LUI       = 6'd10,
  ALU_AUIPC     = 6'd11,
  ALU_CZERO_EQZ = 6'd12, // Zicond: rd = (rs2 == 0) ? 0 : rs1
  ALU_CZERO_NEZ = 6'd13  // Zicond: rd = (rs2 != 0) ? 0 : rs1
} alu_op_e;

typedef enum logic [5:0] {
  BRU_BEQ       = 6'd0,
  BRU_BNE       = 6'd1,
  BRU_BLT       = 6'd2,
  BRU_BGE       = 6'd3,
  BRU_BLTU      = 6'd4,
  BRU_BGEU      = 6'd5,
  BRU_JAL       = 6'd6,
  BRU_JALR      = 6'd7,
  BRU_CALL      = 6'd8,
  BRU_JALR_CALL = 6'd9,
  BRU_RET       = 6'd10
} bru_op_e;

typedef enum logic [5:0] {
  MDU_MUL    = 6'd0,
  MDU_MULH   = 6'd1,
  MDU_MULHSU = 6'd2,
  MDU_MULHU  = 6'd3,
  MDU_DIV    = 6'd4,
  MDU_DIVU   = 6'd5,
  MDU_REM    = 6'd6,
  MDU_REMU   = 6'd7
} mdu_op_e;

// RV64B (Zba/Zbb/Zbc/Zbs) + RV64K (Zbkb/Zbkc/Zbkx/Zknd/Zkne/Zknh/Zksed/Zksh) Sub-Ops
typedef enum logic [5:0] {
  // Zba (is_word32 selects *.UW variants for SH*ADD)
  BKU_ADD_UW     = 6'd0,
  BKU_SH1ADD     = 6'd1,
  BKU_SH2ADD     = 6'd2,
  BKU_SH3ADD     = 6'd3,
  BKU_SLLI_UW    = 6'd4,
  // Zbb (is_word32 selects *W variants for CLZ/CTZ/CPOP/ROL/ROR)
  BKU_ANDN       = 6'd5,
  BKU_ORN        = 6'd6,
  BKU_XNOR       = 6'd7,
  BKU_CLZ        = 6'd8,
  BKU_CTZ        = 6'd9,
  BKU_CPOP       = 6'd10,
  BKU_MAX        = 6'd11,
  BKU_MAXU       = 6'd12,
  BKU_MIN        = 6'd13,
  BKU_MINU       = 6'd14,
  BKU_SEXT_B     = 6'd15,
  BKU_SEXT_H     = 6'd16,
  BKU_ZEXT_H     = 6'd17,
  BKU_ROL        = 6'd18,
  BKU_ROR        = 6'd19,
  BKU_ORC_B      = 6'd20,
  BKU_REV8       = 6'd21,
  // Zbs (use_imm selects immediate shamt vs rs2)
  BKU_BCLR       = 6'd22,
  BKU_BEXT       = 6'd23,
  BKU_BINV       = 6'd24,
  BKU_BSET       = 6'd25,
  // Zbc + Zbkc (carry-less multiply)
  BKU_CLMUL      = 6'd26,
  BKU_CLMULH     = 6'd27,
  BKU_CLMULR     = 6'd28,
  // Zbkb (is_word32 selects PACKW vs PACK)
  BKU_PACK       = 6'd29,
  BKU_PACKH      = 6'd30,
  BKU_BREV8      = 6'd31,
  // Zbkx (crossbar permutations)
  BKU_XPERM4     = 6'd32,
  BKU_XPERM8     = 6'd33,
  // Zknd + Zkne (RV64 AES-128/256)
  BKU_AES64DS    = 6'd34,
  BKU_AES64DSM   = 6'd35,
  BKU_AES64ES    = 6'd36,
  BKU_AES64ESM   = 6'd37,
  BKU_AES64IM    = 6'd38,
  BKU_AES64KS1I  = 6'd39,  // rnum in imm[3:0]
  BKU_AES64KS2   = 6'd40,
  // Zknh (SHA-256 & SHA-512)
  BKU_SHA256SIG0 = 6'd41,
  BKU_SHA256SIG1 = 6'd42,
  BKU_SHA256SUM0 = 6'd43,
  BKU_SHA256SUM1 = 6'd44,
  BKU_SHA512SIG0 = 6'd45,
  BKU_SHA512SIG1 = 6'd46,
  BKU_SHA512SUM0 = 6'd47,
  BKU_SHA512SUM1 = 6'd48,
  // Zksed (SM4, bs in imm[1:0])
  BKU_SM4ED      = 6'd49,
  BKU_SM4KS      = 6'd50,
  // Zksh (SM3)
  BKU_SM3P0      = 6'd51,
  BKU_SM3P1      = 6'd52
} bku_op_e;

// RV64FD (IEEE-754 Single & Double Precision) Sub-Ops
// is_word32 = 1 -> Single-Precision (.S, NaN-boxed), 0 -> Double-Precision (.D)
// amo_op[2:0] carries the instruction's rounding mode rm[2:0]
typedef enum logic [5:0] {
  FPU_ADD      = 6'd0,
  FPU_SUB      = 6'd1,
  FPU_MUL      = 6'd2,
  FPU_DIV      = 6'd3,
  FPU_SQRT     = 6'd4,
  FPU_FMADD    = 6'd5,
  FPU_FMSUB    = 6'd6,
  FPU_FNMSUB   = 6'd7,
  FPU_FNMADD   = 6'd8,
  FPU_SGNJ     = 6'd9,
  FPU_SGNJN    = 6'd10,
  FPU_SGNJX    = 6'd11,
  FPU_MIN      = 6'd12,
  FPU_MAX      = 6'd13,
  FPU_FEQ      = 6'd14,
  FPU_FLT      = 6'd15,
  FPU_FLE      = 6'd16,
  FPU_CLASS    = 6'd17,
  FPU_CVT_F2W  = 6'd18,
  FPU_CVT_F2WU = 6'd19,
  FPU_CVT_F2L  = 6'd20,
  FPU_CVT_F2LU = 6'd21,
  FPU_CVT_W2F  = 6'd22,
  FPU_CVT_WU2F = 6'd23,
  FPU_CVT_L2F  = 6'd24,
  FPU_CVT_LU2F = 6'd25,
  FPU_CVT_S2D  = 6'd26,
  FPU_CVT_D2S  = 6'd27,
  FPU_MV_X2F   = 6'd28,  // FMV.W.X / FMV.D.X
  FPU_MV_F2X   = 6'd29   // FMV.X.W / FMV.X.D
} fpu_op_e;

// RV64GH Load/Store/AMO sub-operations (Int + FP + Hypervisor HLV/HLVX/HSV + LR/SC/AMO)
typedef enum logic [5:0] {
  LSU_LB      = 6'd0,
  LSU_LH      = 6'd1,
  LSU_LW      = 6'd2,
  LSU_LD      = 6'd3,
  LSU_LBU     = 6'd4,
  LSU_LHU     = 6'd5,
  LSU_LWU     = 6'd6,
  LSU_SB      = 6'd7,
  LSU_SH      = 6'd8,
  LSU_SW      = 6'd9,
  LSU_SD      = 6'd10,
  LSU_LR      = 6'd11,  // is_word32 distinguishes LR.W vs LR.D
  LSU_SC      = 6'd12,  // is_word32 distinguishes SC.W vs SC.D
  LSU_AMO     = 6'd13,  // is_word32 distinguishes AMO*.W vs AMO*.D
  LSU_FLW     = 6'd14,  // 32-bit FP load with canonical NaN-boxing
  LSU_FLD     = 6'd15,  // 64-bit FP load
  LSU_FSW     = 6'd16,  // 32-bit FP store
  LSU_FSD     = 6'd17,  // 64-bit FP store
  // Hypervisor Virtual-Machine Load/Store (H v1.0)
  LSU_HLV_B   = 6'd18,
  LSU_HLV_BU  = 6'd19,
  LSU_HLV_H   = 6'd20,
  LSU_HLV_HU  = 6'd21,
  LSU_HLV_W   = 6'd22,
  LSU_HLV_WU  = 6'd23,
  LSU_HLV_D   = 6'd24,
  LSU_HLVX_HU = 6'd25,
  LSU_HLVX_WU = 6'd26,
  LSU_HSV_B   = 6'd27,
  LSU_HSV_H   = 6'd28,
  LSU_HSV_W   = 6'd29,
  LSU_HSV_D   = 6'd30
} lsu_op_e;

typedef enum logic [3:0] {
  AMO_SWAP  = 4'd0,
  AMO_ADD   = 4'd1,
  AMO_XOR   = 4'd2,
  AMO_AND   = 4'd3,
  AMO_OR    = 4'd4,
  AMO_MIN   = 4'd5,
  AMO_MAX   = 4'd6,
  AMO_MINU  = 4'd7,
  AMO_MAXU  = 4'd8
} amo_op_e;

typedef enum logic [5:0] {
  SYS_NONE        = 6'd0,
  SYS_CSR         = 6'd1,
  SYS_ECALL       = 6'd2,
  SYS_EBREAK      = 6'd3,
  SYS_MRET        = 6'd4,
  SYS_SRET        = 6'd5,
  SYS_WFI         = 6'd6,
  SYS_FENCE_SYNC  = 6'd7,
  SYS_FENCE_I     = 6'd8,
  SYS_SFENCE_VMA  = 6'd9,
  SYS_HFENCE_VVMA = 6'd10, // H v1.0: Virtual-Machine Stage-1 TLB Fence
  SYS_HFENCE_GVMA = 6'd11  // H v1.0: Guest-Physical Stage-2 TLB Fence
} sys_op_e;

// RVV 1.0 High-Level Dispatch Category (detailed encoding passed via raw_inst to VPU)
typedef enum logic [5:0] {
  VEC_VSETVLI  = 6'd0,
  VEC_VSETIVLI = 6'd1,
  VEC_VSETVL   = 6'd2,
  VEC_OPI      = 6'd3,   // OPIVV / OPIVX / OPIVI
  VEC_OPM      = 6'd4,   // OPMVV / OPMVX
  VEC_OPF      = 6'd5,   // OPFVV / OPFVF
  VEC_LOAD     = 6'd6,   // Unit-stride / strided / indexed / whole-reg vector load
  VEC_STORE    = 6'd7    // Unit-stride / strided / indexed / whole-reg vector store
} vec_op_e;

// Macro-Op & Operator-Algebra Fusion Encoding (M6/M7 + M11)
typedef enum logic [2:0] {
  FUSE_NONE       = 3'd0,
  FUSE_AUIPC_ADDI = 3'd1,
  FUSE_LUI_ADDI   = 3'd2,
  FUSE_ADDI_BR    = 3'd3,
  FUSE_CSA_AGU_LD = 3'd4, // M11 Track 2: SH{1,2,3}ADD/ADD[.UW] + LD (3:2 CSA Scaled-AGU)
  FUSE_AUIPC_LD   = 3'd5, // M11 Track 2: AUIPC + LD (0R1W PC-rel AGU)
  FUSE_LUI_LD     = 3'd6, // M11 Track 2: LUI   + LD (0R1W Abs-Hi20 AGU)
  FUSE_DFG_ALU    = 3'd7  // M12 Track 2: 2->1 Adjacent Self-Clobbering Pure-ALU Compression
} fuse_type_e;

// M11 Track 3: Low-Confidence Short-Hammock Control-Flow-to-Dataflow Operator
typedef enum logic [1:0] {
  HAM_NONE     = 2'd0,
  HAM_CMP_PRED = 2'd1, // Condition -> 1-bit Predicate File P_RF[pid] (zero mispredict)
  HAM_SPEC_ALU = 2'd2, // Speculative unconditional body ALU uop (internal, 0 RVFI)
  HAM_SELECT   = 2'd3  // 2R1W Select: P_RF[pid] ? old_rd : (imm or tmp)
} ham_op_e;

// M11 Track 4 (CFG_OP_DFG_FUSION): Rename-Stage Incremental DFG Operator-Graph Collapse
typedef enum logic [2:0] {
  DFG_NONE     = 3'd0,
  DFG_SH_ALU   = 3'd1, // 1-cycle Shift + ALU (op(other, shift(ps1, shamt)))
  DFG_ALU3_IMM = 3'd2, // 1-cycle 3-input compound ALU ((ps1 op1 ps2) op2 imm) or ((ps1 op1 imm) op2 ps2)
  DFG_CSA_LD   = 3'd3, // Symmetric Dual-AGU Base + (Idx<<k) + Imm Load Bypass (INT & FP)
  DFG_ALU_BR   = 3'd4  // Non-adjacent ALU -> Bcc 1-cycle bypass on u_alu0 + u_bru0
} dfg_op_e;

// Decoded Micro-Op (Decode -> Rename; VELA_DECODE_W lanes)
typedef struct packed {
  logic                        valid;
  logic [2:0]                  iq_sel;      // iq_sel_e
  logic                        any_alu;     // Eligible for dynamic INT0/INT1/INT2 balancing
  logic [3:0]                  fu_cat;      // fu_cat_e
  logic [5:0]                  sub_op;      // alu/bru/mdu/bku/fpu/lsu/sys/vec_op_e
  logic [3:0]                  amo_op;      // amo_op_e / FP rm[2:0] / CSR funct3[2:0]
  logic                        is_word32;   // RV64 *W 32-bit flag or FP single-precision (.S) flag
  logic                        rs1_en;
  logic [1:0]                  rs1_dom;     // reg_domain_e
  logic [VELA_AREG_W-1:0]        rs1;
  logic                        rs2_en;
  logic [1:0]                  rs2_dom;     // reg_domain_e
  logic [VELA_AREG_W-1:0]        rs2;
  logic                        rs3_en;      // Active for FMA (FP rs3)
  logic [1:0]                  rs3_dom;     // reg_domain_e
  logic [VELA_AREG_W-1:0]        rs3;
  logic                        rd_en;
  logic [1:0]                  rd_dom;      // reg_domain_e
  logic [VELA_AREG_W-1:0]        rd;
  logic                        use_imm;
  logic [31:0]                 imm;         // Sign-extended to VELA_XLEN at EX/AGU; raw_inst for VPU
  logic                        is_store;
  logic                        is_load;
  logic                        is_branch;
  logic                        is_rvc;
  logic                        is_serial;
  logic                        pred_taken;
  logic                        pred_low_conf;
  logic [VELA_FTQ_W-1:0]         ftq_idx;
  logic [VELA_FETCH_OFF_W-1:0]   ftq_offset;
  logic                        is_ftq_end;
  logic                        exc_valid;
  logic [4:0]                  exc_code;    // 5-bit exc_code_e
  logic                        exc_hi_half;
  logic [VELA_GPA_W-3:0]         exc_tval2;   // H v1.0: Guest PF GPA[40:2]
  logic [2:0]                  fused_type;  // fuse_type_e
  logic                        fused_is_rvc;
  logic                        fused_ftq_end2;
  logic [19:0]                 fused_hi20;  // AUIPC/LUI hi20, ADDI imm12[11:0], or CSA-AGU {uw,shamt}
  logic [31:0]                 fused_raw_inst;
  logic [1:0]                  ham_op;      // ham_op_e (M11 Track 3)
  logic                        ham_use_imm; // 1 = 2->2 direct imm select (no HAM_SPEC_ALU)
  logic                        ham_prev_spec; // 1 = 2->3 select consuming preceding HAM_SPEC_ALU
  logic [2:0]                  dfg_op;      // dfg_op_e (M12 Track 2: Decode FUSE_DFG_ALU op)
  logic [31:0]                 raw_inst;
} dec_uop_t;

// Renamed Micro-Op (Rename/Dispatch -> ROB / IQ / LQ / SQ; VELA_DISPATCH_W lanes)
typedef struct packed {
  logic                        valid;
  logic [2:0]                  iq_sel;
  logic [3:0]                  fu_cat;
  logic [5:0]                  sub_op;
  logic [3:0]                  amo_op;
  logic                        is_word32;
  logic                        rs1_en;
  logic [1:0]                  rs1_dom;
  logic [VELA_PRF_W-1:0]         ps1;
  logic                        rs1_rdy;
  logic                        rs2_en;
  logic [1:0]                  rs2_dom;
  logic [VELA_PRF_W-1:0]         ps2;
  logic                        rs2_rdy;
  logic                        rs3_en;
  logic [1:0]                  rs3_dom;
  logic [VELA_PRF_W-1:0]         ps3;
  logic                        rs3_rdy;
  logic                        rd_en;
  logic [1:0]                  rd_dom;
  logic [VELA_AREG_W-1:0]        arch_rd;
  logic [VELA_PRF_W-1:0]         pd;
  logic [VELA_PRF_W-1:0]         old_pd;
  logic                        use_imm;
  logic [31:0]                 imm;
  logic [VELA_ROB_W-1:0]         rob_idx;
  logic [VELA_LQ_W-1:0]          lq_idx;
  logic [VELA_SQ_W-1:0]          sq_idx;
  logic [VELA_BR_MASK_W-1:0]     br_dep_mask;
  logic                        alloc_chkpt;
  logic [VELA_BR_ID_W-1:0]       chkpt_id;
  logic                        is_store;
  logic                        is_load;
  logic                        is_branch;
  logic                        is_rvc;
  logic                        is_serial;
  logic                        pred_taken;
  logic                        pred_low_conf;
  logic                        is_crit;
  logic [VELA_FTQ_W-1:0]         ftq_idx;
  logic [VELA_FETCH_OFF_W-1:0]   ftq_offset;
  logic                        is_ftq_end;
  logic                        exc_valid;
  logic [4:0]                  exc_code;
  logic                        exc_hi_half;
  logic [VELA_GPA_W-3:0]         exc_tval2;
  logic                        is_zero_idiom;
  logic                        is_move_elim;
  logic                        is_aff_elim;      // M11 Track 1: 0-cycle affine translation (delta in fused_hi20[11:0])
  logic                        is_internal_sync; // M11 Track 1/3: internal uop (0 minstret, 0 RVFI, 0 FTQ pop)
  logic                        aff_br_en;        // M11 Track 1: standalone Bcc absorbing affine delta in u_bru0 CSA
  logic [1:0]                  ham_op;           // M11 Track 3: ham_op_e
  logic                        ham_use_imm;      // M11 Track 3: 2->2 imm select
  logic [2:0]                  ham_pid;          // M11 Track 3: 3-bit Predicate File slot (0..7)
  logic                        ham_pred_rdy;     // M11 Track 3: live P_RF ready bit at dispatch
  logic [2:0]                  dfg_op;           // M11 Track 4: dfg_op_e (aux payload in fused_hi20[19:0])
  logic                        is_dfg_pin;       // M12 Track 1: consumer holds 1 dfg_pin_pd_q FIFO slot until commit
  logic [2:0]                  fused_type;
  logic                        fused_is_rvc;
  logic                        fused_ftq_end2;
  logic [19:0]                 fused_hi20;
  logic [31:0]                 fused_raw_inst;
  logic [31:0]                 raw_inst;
} rn_uop_t;

// ============================================================================
// 9. Writeback, Redirect, Flush & RVFI Observation Contracts (RV64GCBKHV)
// ============================================================================
typedef struct packed {
  logic                        valid;
  logic [VELA_ROB_W-1:0]         rob_idx;
  logic                        rd_en;
  logic [1:0]                  rd_dom;      // REG_DOM_INT / REG_DOM_FP / REG_DOM_VEC / NONE
  logic [VELA_AREG_W-1:0]        arch_rd;     // Architectural rd (for Whole-RF RUNLTS writeback digest)
  logic [VELA_PRF_W-1:0]         pd;
  logic [VELA_XLEN-1:0]          data;
  logic [4:0]                  fflags;      // IEEE-754 accrued exception flags {NV,DZ,OF,UF,NX}
  logic                        fflags_en;   // 1 if FP/Vec-FP instruction may accrue fflags
  logic                        vxsat;       // RVV fixed-point saturation flag
  logic                        vec_dirty;   // 1 if VRF or vector CSR modified (sets mstatus.VS=Dirty)
  logic                        exc_valid;
  logic [4:0]                  exc_code;    // 5-bit exc_code_e
  logic [VELA_XLEN-1:0]          exc_tval;
  logic [VELA_XLEN-1:0]          exc_tval2;   // Guest physical address >> 2 for Guest PF (H v1.0)
} cdb_wb_t;

// 1-Cycle Branch Resolution & Misprediction Broadcast
typedef struct packed {
  logic                        valid;
  logic                        mispred;
  logic [VELA_BR_ID_W-1:0]       chkpt_id;
  logic [VELA_BR_MASK_W-1:0]     chkpt_mask;
  logic [VELA_BR_MASK_W-1:0]     clear_mask;  // Non-mispredicted checkpoints resolved this cycle (Dual-BRU safe)
  logic [VELA_ROB_W-1:0]         rob_idx;
  logic [VELA_FTQ_W-1:0]         ftq_idx;
  logic [VELA_FETCH_OFF_W-1:0]   ftq_offset;
  logic                        is_rvc;
  logic [2:0]                  cfi_type;
  logic                        actual_taken;
  logic [VELA_XLEN-1:0]          target_pc;   // Full canonical 64-bit corrected next PC
} br_redir_t;

// Global ROB-Head Commit Flush / Trap / Fence Broadcast (Sv39 + Sv39x4)
typedef struct packed {
  logic                        flush_valid;
  logic [VELA_XLEN-1:0]          flush_pc;
  logic                        sfence_valid;
  logic [2:0]                  sfence_scope; // sfence_scope_e (SFENCE.VMA / HFENCE.VVMA / HFENCE.GVMA)
  logic                        sfence_v_mode;// H v1.0: 0 = host V=0 TLB, 1 = guest V=1 TLB
  logic [VELA_VMID_W-1:0]        sfence_vmid;  // H v1.0: target VMID for HFENCE.VVMA/GVMA or VS SFENCE
  logic [VELA_ASID_W-1:0]        sfence_asid;  // ASID (for SFENCE/HFENCE.VVMA)
  logic [VELA_GPA_W-13:0]        sfence_vpn;   // Up to 29-bit GPA VPN for Sv39x4
  logic                        fencei_valid;
} trap_flush_t;

// Live Architectural CSR State Broadcast (M/HS/U/VS/VU + F/D + H + V)
typedef struct packed {
  logic [1:0]                  priv;        // priv_mode_e
  logic                        v_mode;      // H v1.0: 0 = M/HS/U, 1 = VS/VU
  logic [VELA_XLEN-1:0]          satp;        // Active Stage-1 SATP (satp if V=0, vsatp if V=1)
  logic [VELA_XLEN-1:0]          vsatp;       // H v1.0: VS-mode SATP (for HLV/HSV in HS-mode)
  logic [VELA_XLEN-1:0]          hgatp;       // H v1.0: Stage-2 Guest Physical ATP (Sv39x4)
  logic                        mprv;
  logic [1:0]                  mpp;
  logic                        mpv;         // H v1.0: mstatus.MPV
  logic                        sum;         // Active SUM (mstatus.SUM if V=0, vsstatus.SUM if V=1)
  logic                        mxr;         // Active MXR (mstatus.MXR | vsstatus.MXR if V=1)
  logic                        vs_sum;      // H v1.0: vsstatus.SUM (for HLV/HSV in V=0)
  logic                        vs_mxr;      // H v1.0: vsstatus.MXR (for HLV/HSV in V=0)
  logic                        m_mxr;       // H v1.0: host mstatus.MXR (for Stage-2 G-stage read)
  logic                        tvm;
  logic                        tw;
  logic                        tsr;
  logic                        vtvm;        // H v1.0: hstatus.VTVM
  logic                        vtw;         // H v1.0: hstatus.VTW
  logic                        vtsr;        // H v1.0: hstatus.VTSR
  logic                        hu;          // H v1.0: hstatus.HU (U-mode HLV/HSV enable)
  logic                        spvp;        // H v1.0: hstatus.SPVP (effective priv for HLV/HSV)
  logic [1:0]                  fs;          // Host mstatus.FS
  logic [1:0]                  vs_fs;       // H v1.0: vsstatus.FS (for V=1 Virtual Insn check)
  logic [1:0]                  vs;          // Host mstatus.VS
  logic [1:0]                  vs_vs;       // H v1.0: vsstatus.VS (for V=1 Virtual Insn check)
  logic [2:0]                  frm;         // fcsr.frm[2:0]
  logic [VELA_XLEN-1:0]          vtype;       // RVV 1.0 vtype
  logic [VELA_XLEN-1:0]          vl;          // RVV 1.0 vl
  logic [VELA_XLEN-1:0]          vstart;      // RVV 1.0 vstart
  logic [1:0]                  vxrm;        // RVV 1.0 vxrm
  logic                        irq_pending;
  logic [3:0]                  irq_cause;
  logic [1:0]                  irq_target;  // 2'd3=M, 2'd1=HS, 2'd2=VS
} csr_live_t;

// RVFI (RISC-V Formal Interface) 64-bit Per-Commit-Slot Observation Packet (RV64GCBKHV)
typedef struct packed {
  logic                        valid;
  logic [63:0]                 order;
  logic [31:0]                 insn;
  logic                        trap;
  logic                        intr;
  logic [1:0]                  mode;
  logic                        v_mode;      // H v1.0 virtualization mode at retire
  logic [VELA_AREG_W-1:0]        rs1_addr;
  logic [VELA_AREG_W-1:0]        rs2_addr;
  logic [VELA_XLEN-1:0]          rs1_rdata;
  logic [VELA_XLEN-1:0]          rs2_rdata;
  logic [1:0]                  rd_dom;      // REG_DOM_INT / REG_DOM_FP / REG_DOM_VEC / REG_DOM_NONE
  logic [VELA_AREG_W-1:0]        rd_addr;
  logic [VELA_XLEN-1:0]          rd_wdata;
  logic [4:0]                  fflags;
  logic [VELA_XLEN-1:0]          pc_rdata;
  logic [VELA_XLEN-1:0]          pc_wdata;
  logic [VELA_XLEN-1:0]          mem_addr;
  logic [VELA_XLEN/8-1:0]        mem_rmask;
  logic [VELA_XLEN/8-1:0]        mem_wmask;
  logic [VELA_XLEN-1:0]          mem_rdata;
  logic [VELA_XLEN-1:0]          mem_wdata;
} rvfi_pkt_t;

`endif // VELA_DEFS_SVH

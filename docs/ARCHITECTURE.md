# Vela-RV64 Microarchitecture Reference

This document provides a complete architectural and microarchitectural specification of the **Vela-RV64** out-of-order RISC-V processor core (`vela_core_m2`) and reference SoC (`vela_soc_top`). All cross-module data structures and architectural constants are centrally frozen in `rtl/inc/vela_defs.svh`, `rtl/inc/vela_csr_defs.svh`, and `rtl/inc/vela_mem_defs.svh`.

---

## 1. Instruction Set Architecture & Address Spaces

Vela-RV64 implements the complete **`RV64GCBKHV_Zicond`** instruction set and **RISC-V Privileged Architecture v1.12**:

| Domain | Extensions / Specification | Architectural Details |
|---|---|---|
| Base & Integer | `RV64I`, `M`, `A`, `Zicsr`, `Zifencei` | 64-bit integer pipeline, 32 GPRs (`x0..x31`), full `LR/SC.{W,D}` and `AMO*.{W,D}` |
| Compressed | `C` (`Zca`, `Zcd`) | 16-bit compressed instructions including `C.FLD/FSD/FLDSP/FSDSP` |
| Conditional Ops | `Zicond` | Branchless `czero.eqz` and `czero.nez` on all 4 integer ALUs |
| Floating-Point | `F`, `D` (`RV64FD`) | IEEE-754-2008 single-precision (canonical NaN-boxed) & double-precision, 5 rounding modes, 32 FPRs (`f0..f31`) |
| Bitmanip | `B` (`Zba`, `Zbb`, `Zbc`, `Zbs`) | Address generation, bit count/rotate/minmax/sign-ext, carry-less multiply, single-bit ops |
| Scalar Crypto | `K` (`Zbkb`, `Zbkc`, `Zbkx`, `Zknd`, `Zkne`, `Zknh`, `Zksed`, `Zksh`, `Zkr`, `Zkt`) | AES-128/256, SHA-256/512, SM4, SM3, crossbar permutations, `seed` entropy CSR, data-independent latency |
| Hypervisor | `H v1.0` | 5 privilege states (`M/HS/U/VS/VU`), 25 H/VS CSRs, 13 `HLV/HLVX/HSV`, `HFENCE.VVMA/GVMA`, 2-stage `Sv39x4` |
| Vector | `V` (`RVV 1.0`, `VLEN=128`, `ELEN=64`) + `vdot4` | `32 × 128b` VRF, `SEW={8,16,32,64}`, `LMUL={1/8..8}`, `4×FP32`, `vdot4/vdot4u/vdot4su`, coherent Vector LSU, exact `vstart` |
| Address Widths | `XLEN=64`, `VADDR=39`, `GPA=41`, `PADDR=40` | Canonical `Sv39` VA, 41-bit `Sv39x4` GPA, `1 TiB` physical address space, `16b` ASID, `14b` VMID |

---

## 2. Pipeline Topology

Vela-RV64 is parameterized around master superscalar width **`VELA_W = 4`** (`4`-wide fetch, decode, rename, dispatch, and in-order commit):

```text
[B0] S1 uFTB + RAS (0-bubble fetch target)
[B1] S2 2-Slot FTB + Bimodal + 6T TAGE + Loop (+1c override)
[B2] S3 12-Table MP-Perceptron + Whole-RF RUNLTS + ITTAGE (+2c override)
  │
  ▼  32-entry FTQ (drives decoupled I$ FDIP prefetch)
[F0] I-TLB (32E) + 64 KB True VIPT L1 I$ Tag/Data access
[F1] 8-way compare + unaligned 16B within-64B line rotate/extract
[F2] RVC 1-level parallel gather (up to 8 insns/cyc) -> 32E IBuf (+ Partial-Merge Bypass)
  │
  ▼  6-in -> 4-uop lookahead window
[DE] 4W RVC64 Decomp + Full Decode + Macro-Op / CSA-AGU / Dead-Producer / Hammock Fusion
[RN1] 4W Dual-Domain RAT + O(W^2) Intra-Group RAW/WAW + Circular Freelist + 24 Br-Chkpt + Zero/Move Elim
[RN2] Depth-1 Parallel DFG-RAT v2 Cross-Cycle Incremental Graph Fusion (32E dfg_pin FIFO)
[DQ]  4-entry Elastic Decoupling Queue
[DP]  Parallel Sorting-Network Least-Occupied IQ Load-Balancer -> ROB / Split-IQ / LQ / SQ
  │
  ▼  2-stage pipelined issue + speculative early wakeup + 1-slot IQ replay
[IS0/IS1] Age-matrix wakeup & select across 7 Split IQs (24E each) + ROB-head IQ_VEC
[RF]  224×64 Int PRF + 160×64 FP PRF read + CDB bypass
[EX]  9 Execution Ports (4×Int/BRU/MDU/BKU/CSR, 2×CSA-AGU, 2×FPU, 1×VPU128)
[M0..M2] Dual D-TLB (64E) + 64 KB 8-Bank XOR True VIPT L1 D$ + Dual 64b STLF + 8-MSHR + Berti v6
[WB]  10-channel CDB writeback + 1-cycle branch misprediction recovery
[CM]  192-ROB 4-wide in-order commit, Freelist reclaim, precise traps, 4-wide RVFI observation
```

---

## 3. Frontend Subsystem

### 3.1 Zero-Startup-Bubble 3-Stage Overriding Frontier BPU (`vela_bpu_v2`)

The default `v2.0` predictor (`~174 KB` architectural storage; compact `~114 KB` option via `CFG_BPU_UFTB_SETS=64, CFG_BPU_FTB_SETS=1024`) predicts 16-byte fetch blocks with up to **2 branch slots per block** (`slot0`: conditional branch; `slot1`: tail branch/jump/indirect jump) to eliminate multi-branch fetch bubbles:

- **Stage 1 (`B0`, 0-bubble)**:
  - `512`-entry (`128 sets × 4 ways`, Tree-PLRU; `256`-entry compact) 4-way set-associative 2-slot **`uFTB`** with bijective XOR-folded set+16-bit tag hashing (`set = p[SET_W+2:3] ^ p[2:0]`, `tag = {p[2:0], p[SET_W+3 +: 13] ^ p[37:26]}`), replacing the legacy 64E FA CAM.
  - `32`-entry **Return Address Stack (`RAS`)** with speculative pointer checkpointing.
  - Issues fetch targets directly into the FTQ on cycle 0, eliminating redirect startup bubbles.
- **Stage 2 (`B1`, +1-cycle in-place override)**:
  - `8192`-entry (`2048 sets × 4 ways`, Tree-PLRU; `4096`-entry compact) 2-slot **Main FTB** with 16-bit bijective XOR-folded tags (zero aliasing across a 256 MB contiguous code window and uniform set utilization on aligned code).
  - `16384 × 2b` **Base Bimodal** predictor.
  - **8-Table Geometric `TAGE`** (`L = {4, 9, 18, 36, 72, 144, 240, 320}`, `2048` entries/table, 12-bit tags, 3-bit signed counters, 2-bit useful counters, 16-entry `use_alt_on_na` table, length-scaled PHR folding, PC salting, and zero-bubble Silent-GHR forwarding on NT S1/S2 GHR-only mismatches).
  - `64`-entry **Loop Predictor** with speculative iteration tracking and resync.
- **Stage 3 (`B2`, +2-cycle in-place override & final metadata completion)**:
  - **12-Table Multiperspective Hashed Perceptron (`MP-Perceptron`)**: `512 × 6b` signed weights per table, confidence-gated against strong TAGE predictions (`CFG_BPU_SC_GATE = 1`).
  - **Whole-RF `RUNLTS` Data-Aware Perspective**: Consumes low-width flopped writeback digests (`2 × 12b`) tapped from the CDB (zero extra PRF read ports) to maintain a live `32 × 12b` register-file digest + 4-write sequence hash + ABI register summary, indexing two `1024 × 6b` signed tables gated by `64 × 4b` per-PC confidence counters.
  - **Online Meta-Weighted SGD Fusion** and **6-Table Geometric `ITTAGE`** (`6 × 256` entries, `L = {0, 4, 12, 28, 64, 128}`, 12-bit tags, covering `CFI_IND` and `CFI_ICALL`).
  - **Low-Confidence Tagging**: Marks weak predictions (`pred_o.low_conf`) to guide backend issue priority (`CFG_CONF_PRIO`), FDIP throttling, and decode-stage hammock predication (`CFG_OP_HAMMOCK_PRED`).
- **Lossless Recovery**: A `64`-entry internal snapshot table (1:1 bijection with the 64-entry FTQ via `{meta[122], meta[4:0]}`) restores the full `320`-bit GHR, `24`-bit PHR, and `5`-bit RAS top-of-stack in a single cycle on misprediction, stage override, or IFU phantom-branch recovery.

### 3.2 FTQ, Unaligned Fetch, IFU Phantom-Branch Guard & Instruction Buffer (`vela_ftq`, `vela_ifu`, `vela_ibuf`)

- **Lean Split Fetch Target Queue (`64` entries)**: Splits `pc_q`, `ifu_q`, and `meta_q` to decouple BPU prediction from I$ fetch and drives **Decoupled `FDIP v2`** (`CFG_FDIP_V2 = 1`: independent 16-block lookahead pointer `pref_q`, line deduplication, low-confidence throttling, and dedicated I-TLB Port 1 translation).
- **IFU Predecode Phantom-Branch Guard**: Every 16B fetch line undergoes exact RV64GC 16b/32b CFI predecode in `vela_ifu`. If a partial-tag FTB/uFTB false hit predicts `pred_taken = 1` on a non-CFI instruction, an unaligned mid-instruction halfword, or a mismatched RVC/32b length, `vela_ifu` suppresses packet valid bits in parallel, patches the block in place to fall through, and emits `ifu_phantom_redir_t` for 1-cycle zero-backend-flush recovery plus immediate uFTB/Main FTB entry invalidation.
- **Unaligned 16-Byte Fetch (`CFG_UNALIGNED_FETCH = 1`) & `4-MSHR CWF` L1 I$**: Extracts any 16-byte aligned or unaligned window within a 64-byte cache line; L1 I$ supports `4` non-blocking MSHRs with Critical-Word-First early fill and parallel odd/even refills.
- **RVC Parallel Gather & IBuf Bypass**: Up to `8` instructions/cycle (`CFG_IFU_ENQ_W = 8`) are gathered across mixed 16-bit RVC / 32-bit instructions into a `32`-entry Instruction Buffer (`CFG_IBUF_PTR_W = 5`) with Partial-Merge Bypass (`CFG_IBUF_BYPASS = 1`).

---

## 4. Mid-End Subsystem

### 4.1 4-Wide Parallel Lookahead Decode & Fusion (`vela_decode`, `vela_rvc64_decomp`)

Each cycle, Decode inspects a `6`-instruction lookahead window from IBuf, expands compressed RVC instructions in parallel via `vela_rvc64_decomp`, and emits up to `4` micro-ops (`dec_uop_t`) using depth-2 lookahead fusion:

1. **Macro-Op Fusion (`CFG_MACRO_FUSION = 1`)**:
   - `AUIPC + ADDI` (`FUSE_AUIPC_ADDI`) and `LUI + ADDI/ADDIW` (`FUSE_LUI_ADDI`)
   - `ALU-Imm + Bcc` (all 6 branch conditions) and `ALU-RR + zero-compare Bcc` (`FUSE_ADDI_BR`) executed atomically on the fused `ALU0+BRU0` datapath
2. **Symmetric Dual-AGU 3:2 CSA Load Compression (`CFG_OP_CSA_AGU = 1`)**:
   - Collapses `SH{1,2,3}ADD / ADD[.UW] + Load` (`FUSE_CSA_AGU_LD`), `AUIPC + Load` (`FUSE_AUIPC_LD`), and `LUI + Load` (`FUSE_LUI_LD`) into a single scaled-indexed load micro-op (`agu_mode`, `agu_shamt`, `agu_uw`) with exact ROB-head scalar replay if a trap occurs.
3. **Adjacent Dead-Producer Pure-ALU Compression (`CFG_DFG_DEAD_ELIM = 1`)**:
   - Collapses adjacent self-clobbering two-instruction pure-ALU chains into a single `FUSE_DFG_ALU` micro-op runnable symmetrically on all 4 ALUs with zero ROB replay overhead.
4. **Low-Confidence Short-Hammock Predication (`CFG_OP_HAMMOCK_PRED = 1`)**:
   - Detects short conditional diamond/hammock idioms guarded by a low-confidence branch (`pred_low_conf`) and converts control flow into dataflow (`HAM_CMP_PRED -> [HAM_SPEC_ALU] -> HAM_SELECT`) using an 8-entry 1-bit Predicate File (`P_RF[0..7]`), eliminating branch misprediction flushes with zero changes to the BPU.

### 4.2 Balanced `RN1 | RN2` Rename & `DFG-RAT v2` (`vela_rename`)

Rename is pipelined into two balanced stages (`CFG_RN_DFG_PIPE = 1`; can be collapsed via `CFG_RN_DFG_PIPE = 0` to trade stage depth for `+0.82%` raw IPC):

- **Stage `RN1` (Core Renaming)**:
  - Dual-domain Speculative & Committed RATs (`32` Int + `32` FP) with full $O(W^2)$ intra-group RAW/WAW bypass.
  - Circular Freelists (`224` Int physical regs, `160` FP physical regs) and `24` branch checkpoints (`VELA_BR_CHKPT_NUM = 24`) providing single-cycle misprediction restoration.
  - **Zero-Idiom Elimination (`CFG_ZERO_IDIOM = 1`)**: Maps constant-zero idioms directly to `p0` with zero execution port usage.
  - **Commit-Only Move Elimination (`CFG_MOVE_ELIM = 1`)**: Eliminates register-to-register moves (including normalized `C.MV`) in zero cycles using commit-only reference counts (`arch_cnt_q`) on Int PRF entries.
- **Stage `RN2` (`DFG-RAT v2`, `CFG_OP_DFG_FUSION = 1`, `CFG_DFG_V2_SELFCLOB = 1`)**:
  - Maintains a `32`-entry Rename-stage incremental dependency-graph table (`DFG-RAT`) recording recent algebraic producers across cycles.
  - Uses a Depth-1 parallel bypass structure to collapse non-adjacent producer-consumer pairs into single-cycle compound micro-ops while strictly preserving **2R1W** PRF read port bounds:
    - `DFG_SH_ALU`: Shift + ALU (`op(other, shift(ps1, shamt))`)
    - `DFG_ALU3_IMM`: 3-input compound ALU (`(ps1 op1 ps2) op2 imm` or `(ps1 op1 imm) op2 ps2`, including `*W` and dual-immediate chains)
    - `DFG_CSA_LD`: Non-adjacent Base + `(Idx << k)` + Imm load (including transitive 3-op `SLLI(1..3) + ADD + Load` for Int & FP loads)
    - `DFG_ALU_BR`: Non-adjacent ALU -> `Bcc` fused execution on `ALU0+BRU0`
  - **Deferred Reclaim (`dfg_pin`)**: A `32`-entry `dfg_pin_pd_q` FIFO pins producer physical registers until the fusing consumer commits, safely unlocking self-clobbering RVC producer patterns (`c.slli r, k; c.add r, base; ld rd, off(r)`) with zero PRF lifetime hazards.

### 4.3 Elastic Decoupling Queue & Parallel Dispatch (`vela_dispatch_dp`)

A `4`-entry Decoupling Queue (`CFG_RN_DP_DECOUPLE = 1`, `CFG_DQ_DEPTH = 4`) absorbs backend resource backpressure between Rename and Dispatch. `vela_dispatch_dp` allocates ROB, LQ, SQ, and IQ slots in parallel and uses a 3-stage parallel sorting network (`CFG_RN_LEAST_OCC = 1`) to balance integer micro-ops across `IQ_INT0..3` and loads across `IQ_MEM / IQ_MEM1`.

---

## 5. Out-of-Order Execution Backend

### 5.1 Issue Queues, PRF, ROB & Execution Port Map

- **Reorder Buffer (`vela_rob`)**: `192` entries, up to `4`-wide in-order retirement (including **up to `4` stores committed/cycle**), precise trap/interrupt handling, dual-domain PRF reclaim, `mstatus.FS/VS` dirty tracking, `4`-slot non-speculative vector safety frontier (`vpu_safe_rob_o`), and `4`-wide RVFI observation port (`rvfi_o`).
- **Physical Register Files (`vela_prf`)**: `224 × 64b` Integer PRF + `160 × 64b` FP PRF (canonical NaN-boxed 64-bit representation).
- **Issue Queues (`vela_iq`, `vela_iq_mem2p`)**: `4 × 24E` symmetric Int IQs (`IQ_INT0..3`) + **Unified `40E` 2-Port Load/Store IQ (`vela_iq_mem2p`)** with Load-First bank-de-resonating dual selection and **zero-PRF-port dedicated STD channel** + `24E` FP IQ + commit-ordered `IQ_VEC`, all utilizing $O(\log N)$ parallel reduction trees (`vela_age_select`), `2`-stage pipelined issue (`CFG_PIPE_ISSUE = 2`) with speculative early wakeup & 1-slot IQ replay, `SERIAL_BARRIER` ordering, and anti-starvation low-confidence branch priority (`CFG_CONF_PRIO = 1`).

| Port | Issue Queue | Execution Units | CDB Channel |
|---|---|---|---|
| Port 0 | `IQ_INT0` (24E) | `ALU0` + fused `BRU0` (parallel 3:2 CSA + Kogge-Stone comparator) | `CDB[0]` |
| Port 1 | `IQ_INT1` (24E) | `ALU1` + optional `BRU1` + `MDU64` + `BKU64` | `CDB[1]` |
| Port 2 | `IQ_INT2` (24E) | `ALU2` + `CSR64` / System / `SFENCE` / `HFENCE` | `CDB[2]` |
| Port 3 | `IQ_INT3` (24E) | `ALU3` (independent integer ALU) | `CDB[3]` |
| Port 4 | `IQ_MEM` (24E) | `AGU0` (3:2 CSA: `LD0 / ST / AMO / FP-LD / FP-ST / HLV / HSV`) | `CDB[4]` |
| Port 5 | `IQ_MEM1` (24E) | `AGU1` (3:2 CSA: dedicated `LD1 / FP-LD1` port) | `CDB[9]` |
| Port 6 | `IQ_FP` (24E) | `FPU0` (`1c` Fast, `3c` Far/Close FADD, `3c` FCVT, `5c` pipelined FMA) | `CDB[6]` / `CDB[7]` |
| Port 7 | `IQ_FP` (24E) | `FPU1` (non-blocking dual-stage Radix-4 SRT `FDIV/FSQRT`) | Decoupled `ds_pend_q` |
| Port 8 | `IQ_VEC` | `VPU128` (in-core Fixed-128b RVV 1.0 + `vdot4` + Vector LSU) | `CDB[8]` |

### 5.2 Integer, MDU, BKU & Modular Dual-Domain FPU

- **`vela_alu64` & `vela_bru64`**: 64-bit Kogge-Stone prefix adders, single shared barrel shifter, `Zicond` conditional zero, and fused `ALU0->BRU0` resolution with 1-cycle misprediction broadcast.
- **`vela_mdu64`**: `3`-cycle Booth Radix-4 + CSA tree + split Kogge-Stone multiplier (`CFG_MUL_PIPE3 = 1`) and early-out parallel Radix-4 divider (`CFG_DIV_EARLY_OUT = 1`).
- **`vela_bku64`**: `1`-cycle tree-structured unit (`CFG_BKU_TREE = 1`) implementing all `RV64B` and `RV64K` operations (AES, SHA-256/512, SM4, SM3, CLMUL, XPERM) with constant data-independent execution latency (`Zkt`).
- **`vela_fpu64`**:
  - `vela_fpu_fast`: 1-cycle `FSGNJ`, `FMIN/FMAX`, `FEQ/FLT/FLE`, `FCLASS`, `FMV`.
  - `vela_fpu_fadd`: 3-cycle Far/Close dual-path IEEE-754 `FADD/FSUB`.
  - `vela_fpu_cvt`: 3-cycle Int <-> FP and SP <-> DP conversions.
  - `vela_fpu_fma`: 5-cycle fully pipelined (`1.0 op/cyc`) Booth-R4 + Wallace CSA + Kogge-Stone fused multiply-add (`FMADD/FMSUB/FNMSUB/FNMADD/FMUL`).
  - `vela_fdivsqrt_srt4`: Non-blocking dual-stage Radix-4 SRT divider & square-root (`10c` SP `FDIV.S/FSQRT.S`, `18c` DP `FDIV.D`, `17c` DP `FSQRT.D`).

### 5.3 Hypervisor `H v1.0` (`Sv39x4`)

`vela_csr64` and `vela_ptw_sv39` implement complete RISC-V Hypervisor `H v1.0`:
- 5 privilege levels (`M`, `HS`, `U`, `VS`, `VU`) tracked via `(priv, v_mode)` and propagated end-to-end through ROB and RVFI.
- All 25 H/VS CSRs (`hstatus`, `hedeleg`, `hideleg`, `hie`, `htimedelta`, `hcounteren`, `henvcfg`, `htval`, `hip`, `hvip`, `htinst`, `hgatp`, `vsstatus`, `vsie`, `vstvec`, `vsscratch`, `vsepc`, `vscause`, `vstval`, `vsip`, `vsatp`, `mtinst`, `mtval2`, etc.).
- Three-level trap/interrupt delegation with virtual interrupts (`VSEI`, `VSTI`, `VSSI`) and virtual time offset (`htimedelta`).
- All 13 `HLV/HLVX/HSV` virtual-machine load/store instructions plus `HFENCE.VVMA` and `HFENCE.GVMA` scoped TLB invalidations.

### 5.4 In-Core Fixed-128b Vector Engine (`vela_vpu128`)

Vela-RV64 adopts an **in-core Fixed-128b SIMD+Mask engine behind a thin RVV 1.0 shell** (`VLEN = 128`, `ELEN = 64`):

- **Architectural VRF**: `32 × 128b` vector register file (`3R + v0` mask read, `1W`) plus `8 × 128b` scratch registers.
- **Non-Speculative Zero-Bubble Streaming**: `vela_rob` exports a 4-slot non-speculative frontier (`vpu_safe_rob_o`) with atomic interrupt protection and a 1-cycle local `vtype/vl` bypass, achieving **`1.00 op/cyc`** back-to-back vector issue on `LMUL = 1` integer/mask/permute/dot-product ops.
- **Datapaths**:
  - `vela_vpu_alu128` + `vela_vpu_mul128`: Full 128-bit vector integer ALU, fixed-point saturation (`vxsat`), mask logical/population/find-first ops, 16×16 byte `vrgather`, and operator-algebra **`vdot4 / vdot4u / vdot4su`** 8-bit integer dot-product instructions.
  - `vela_vpu_fp128` (`4 × vela_vfp32_lane`): Native 4-lane parallel IEEE-754 `FP32` vector unit.
  - **Scalar `FPU64` Reuse**: `SEW = 64` FP64 vector ops and `vfdiv/vfsqrt` directly reuse the core's scalar `vela_fpu64` datapath, avoiding duplicate double-precision FMA and SRT dividers.
- **Coherent Vector LSU**: Directly shares `vela_memblock` Port 0 (`Sv39/Sv39x4` D-TLB/STLB/PTW + `64 KB` True VIPT L1 D$ + `512 KB` L2 + SQ drain + young-LQ conflict replay), supporting 8-byte unit-stride beats, unaligned, masked, whole-register, strided, indexed gather/scatter, segment (`nf = 1..7`), fault-only-first (`vle*ff`), and exact `vstart` trap resumption.

---

## 6. Memory Hierarchy & MMU

### 6.1 Dual-AGU Load/Store Unit (`vela_memblock`)

- **Queues**: `64`-entry Load Queue (`LQ`) and `64`-entry Store Queue (`SQ`) (`VELA_DC_TAG_W = 7`).
- **Dual-Port Execution (`CFG_DUAL_LSU = 1`)**: `AGU0` (`LD/ST/AMO/HLV/HSV`) and `AGU1` (dedicated `LD1/FP-LD1`), both equipped with 3:2 CSA scaled-indexed adders, dual D-TLB ports, dual 64-bit fast Store-to-Load Forwarding (`CFG_STLF_FAST = 1`), and dual speculative Load-Hit early wakeup (`CFG_SPEC_LD_WAKE = 1`) with same-cycle poison-free cancellation on miss/conflict.
- **Memory Disambiguation & Drain**: Classic **Store Sets MDP** (`CFG_STORE_SETS = 1`: `256 × 6b` SSIT + `32 × 7b` LFST + cyclic clear epoch + zero-FF 4×8b dispatch PC lookup in `vela_ftq`), **8-slot non-blocking store drain** (`CFG_NONBLOCK_ST_DRAIN = 1`: 6 steady-state / 8 high-watermark slots with strict same-line ordering and 4-store/cycle retire), **secondary write-combining across in-flight MSHRs** (`CFG_WC_MSHR = 1`), and Load-priority arbitration (`CFG_LD_PRIO_DRAIN = 1`).

### 6.2 64 KB True VIPT L1 I$ & L1 D$ with 1-Bit Color Anti-Aliasing (`vela_icache`, `vela_dcache`, `vela_l1d_berti`)

At `64 KB` (`128 sets × 8 ways × 64B line`), the 7-bit set index `VA[12:6]` crosses the 4 KiB page boundary by 1 color bit (`VA[12]`). Vela-RV64 resolves virtual synonyms cleanly in hardware using **Route-3 1-bit Color Anti-Aliasing**:

- **Zero-Overhead Common Case**: S0 indexes directly with `VA[12:6]` in parallel with TLB translation and compares the full 28-bit physical tag `PA[39:12]`. A 64-bit `miscolor_pset_q` bitmap tracks whether any line in a given page-offset index `PA[11:6]` has ever been allocated under a mismatched color (`VA[12] != PA[12]`). When `miscolor_pset_q[PA[11:6]] == 0`, no alternate-color probe is needed.
- **Automatic Synonym Coherency**: On a miss when `miscolor_pset_q` is set (or on an opposite-color hit), a compact hardware FSM probes the opposite color set `{!VA[12], PA[11:6]}`, cleanly invalidating or migrating dirty data before refill so virtual aliases remain 100% coherent under `Sv39` and `Sv39x4`.
- **Dirty-Set Skip Scan (`FL_SCAN`)**: Cache flush operations skip clean sets directly rather than scanning all 128×8 ways blindly.
- **L1 D$ Banking, MSHRs & Prefetching**:
  - **8-Bank XOR Interleaving (`CFG_L1D_8BANK_XOR = 1`)**: Pure-VA bank hashing (`VA[8:6] ^ VA[11:9]`) across 8 single-ported banks plus same-DW broadcast for dual-port load hits.
  - **8 Non-Blocking MSHRs (`VELA_DCACHE_MSHR_NUM = 8`)**: Supports hit-under-miss, miss-under-miss, same-line secondary miss coalescing (`CFG_MSHR_COALESCE = 1`), secondary write-combining (`CFG_WC_MSHR = 1`), 1-cycle 8-bank parallel fill/evict (`CFG_DC_FAST_FILL = 1`), CWF early wakeup, and prefetch-to-demand promotion.
  - **Closed-Loop `Berti v7` Prefetcher (`CFG_L1D_BERTI = 1`, `CFG_BERTI_V7 = 1`)**: VA-color-aware 32E PC / 16E PQ / 32E RPF local-delta prefetcher with dual-LSU training, Degree-4 issue, 4×1-bit closed-loop L1D feedback, hot-L1 quiet windows, and MSHR watermark gating.

### 6.3 512 KB Coherence-Ready Unified L2 Cache (`vela_l2cache`)

- **Geometry**: `512 KB` (`1024 sets × 8 ways × 64B line`, configurable `128 KB .. 1 MB` via `CFG_L2_SETS`), `4`-cycle hit latency (`CFG_L2_HIT_LAT = 4`), **`12` MSHRs** (`CFG_L2_MSHR_NUM = 12`, matched to `8` L1 D$ + `4` L1 I$).
- **Replacement & Prefetch**: Prefetch-Aware **`DRRIP`** (`CFG_L2_DRRIP = 1`) paired with **Timely `BOP v2`** (`CFG_L2_BOP_V2 = 1`: fill-completion RR updates, 128-entry bijective XOR-RR, 16-offset dual scoring, 4E deduplicated degree-2 PQ, and zero-HOL prefetch-to-demand promotion).
- **Coherence-Ready Hooks**: Per-line 2-bit **MESI** state, L1 I$/D$ snoop filter with back-invalidation port (`l1_backinv_o`), and an external snoop/probe request-response interface (`l2_snoop_req_t` / `l2_snoop_rsp_t`) ready for future multi-core coherence integration.

### 6.4 MMU & Two-Stage `Sv39 / Sv39x4` PTW with Hardware `PWC` (`vela_tlb`, `vela_stlb`, `vela_ptw_sv39`)

- `32`-entry I-TLB, `64`-entry dual-port D-TLB, and `256`-entry (`64 sets × 4 ways`) unified L2 Shared TLB (`vela_stlb`), all tagged with `16`-bit ASID + `14`-bit VMID and supporting `4 KiB`, `2 MiB`, and `1 GiB` pages.
- Hardware 3-level `Sv39` and two-dimensional nested `Sv39x4` page-table walker equipped with a **Dual-Stage Page Walk Cache (`CFG_PTW_PWC = 1`: `16E` Stage-1 + `16E` Stage-2)** with full ASID/VMID/V-mode tagging and exact `SFENCE.VMA / HFENCE.VVMA / HFENCE.GVMA` invalidation.

---

## 7. SoC Physical Memory Map & Parameterization

`vela_soc_top` integrates `vela_core_m2`, `vela_bus_xbar` (128-bit burst RAM arbiter + 64-bit MMIO crossbar), `vela_l2cache`, `vela_clint64`, `vela_plic`, `vela_uart16550`, and `vela_syscon`. The address map is aligned with QEMU `riscv64 virt`:

| Region | Base Address | End Address | Size / Description |
|---|---|---|---|
| **BootROM** | `0x00_0000_1000` | `0x00_0000_FFFF` | Reset PC = `0x1000`; holds trampoline + DTB/entry pointers |
| **CLINT** | `0x00_0200_0000` | `0x00_0200_FFFF` | `msip`, `mtimecmp`, `mtime` (`64`-bit) |
| **PLIC** | `0x00_0C00_0000` | `0x00_0FFF_FFFF` | `15` external IRQ sources (UART0 on IRQ `1` in DTB / `10` SoC param) |
| **UART16550** | `0x00_1000_0000` | `0x00_1000_00FF` | `ns16550a`-compatible console serial port |
| **APBTimer** | `0x00_1000_1000` | `0x00_1000_1FFF` | Reserved timer MMIO aperture |
| **SysCon** | `0x00_1000_2000` | `0x00_1000_2FFF` | `sifive,test0` compatible halt (`0x5555` = poweroff PASS, `0x7777` = reboot) |
| **DRAM** | `0x00_8000_0000` | `0x02_7FFF_FFFF` | **8 GiB** physical DRAM aperture (`VELA_PADDR_W = 40`), bounded at runtime by `--ram-mb` (up to `8192 MiB`) |

### External Interfaces on `vela_soc_top`

- **Memory Port (`ram_req_o`, `ram_req_ready_i`, `ram_rsp_i`)**: `128`-bit `4`-beat burst interface (`64B` cachelines) with `4`-bit transaction IDs supporting out-of-order MSHR refills and dirty writebacks.
- **UART Console**: Byte-stream TX/RX handshake (`uart_tx_valid_o/byte_o`, `uart_rx_valid_i/byte_i`).
- **Performance Counters**: 29 live `32`-bit hardware counters (`cnt_ic_*`, `cnt_dc_*`, `cnt_l2_*`, `cnt_br_*`, `cnt_mem_*`, `cnt_stlf_fast_o`, `cnt_pref_issued_o`, `cnt_fe_*`, `cnt_stall_*`, `cnt_s1_hit_o`, `cnt_s2/s3_ovrd_o`, `cnt_runlts_flip_o`).
- **4-Wide RVFI Port (`rvfi_o`)**: `4 × 652`-bit packed commit packets exposing `valid`, `order`, `insn`, `trap`, `intr`, `mode`, `v_mode`, `rd_dom`, `rd_addr`, `rd_wdata`, `fflags`, `pc_rdata`, `pc_wdata` for lockstep diff-testing and rolling-signature verification.

### Key Compile-Time Configuration Knobs

| Parameter | Location | Default | Purpose |
|---|---|---|---|
| `VELA_W` | `vela_defs.svh` | `4` | Master superscalar fetch/decode/rename/dispatch/commit width |
| `VELA_ENABLE_FPU / H / RVV / ZICOND` | `vela_defs.svh` | `1 / 1 / 1 / 1` | ISA extension enables (`RV64GCBKHV_Zicond`) |
| `CFG_BPU_64K` | `vela_soc_top.sv` | `1` | `1` = Flagship `~64 KB` BPU; `0` = Compact `~32 KB` BPU |
| `CFG_BPU_OVER_PIPE` | `vela_soc_top.sv` | `1` | `1` = Zero-startup-bubble 3-stage overriding; `0` = Ideal 1-cycle reference |
| `CFG_COMMIT_TRAIN / CFG_DUAL_BRU` | `vela_soc_top.sv` | `0 / 0` | Optional commit-time BPU training / dual BRU port switches |
| `CFG_OP_CSA_AGU / HAMMOCK_PRED / DFG_FUSION` | `vela_soc_top.sv` | `1 / 1 / 1` | Operator-algebra mid-end fusion engines |
| `CFG_DFG_V2_SELFCLOB / DEAD_ELIM / RN_DFG_PIPE` | `vela_soc_top.sv` | `1 / 1 / 1` | `DFG-RAT v2` self-clobbering, Decode `2->1` ALU compression, `RN1\|RN2` split |
| `CFG_L1D_8BANK_XOR / CFG_BERTI_V6` | `vela_soc_top.sv` | `1 / 1` | 8-bank XOR L1D banking & closed-loop 4-stage Berti prefetcher |
| `CFG_ENABLE_L2 / CFG_L2_SETS / CFG_L2_MSHR_NUM` | `vela_soc_top.sv` | `1 / 1024 / 8` | Unified L2 enable, set count (`1024` = `512 KB`), MSHR count |

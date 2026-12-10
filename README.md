<p align="center">
  <img src="docs/assets/vela-rv64-banner.svg" alt="Vela-RV64 — 4-Wide Out-of-Order RV64GCBKHV_Zicond Research Processor" width="100%">
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-blue.svg" alt="License: MIT"></a>
  <a href="docs/ARCHITECTURE.md"><img src="https://img.shields.io/badge/ISA-RV64GCBKHV__Zicond-10b981.svg" alt="ISA: RV64GCBKHV_Zicond"></a>
  <a href="docs/ARCHITECTURE.md"><img src="https://img.shields.io/badge/Core-4--Wide%20OoO%20(192--ROB)-6366f1.svg" alt="Core: 4-Wide OoO"></a>
  <a href="docs/QEMU_SPEC2006_GUIDE.md"><img src="https://img.shields.io/badge/Benchmarks-QEMU%20%7C%20Linux%206.6%20%7C%20SPEC2006-0ea5e9.svg" alt="Benchmarks: QEMU | Linux 6.6 | SPEC2006"></a>
</p>

**Vela-RV64** is an open-source, 4-wide parameterized **`RV64GCBKHV_Zicond`** out-of-order RISC-V research processor and Linux-capable SoC written in clean, Verilator-ready SystemVerilog.

> **中文简介**：**Vela-RV64 v2.0** 是一个面向微架构研究的开源 **64 位 4 发射乱序 RISC-V 处理器与全系统 SoC**（完整支持 **`RV64GCBKHV_Zicond`** 与特权架构 v1.12）。工程聚焦于**“不靠盲目堆宽、而是靠前沿微架构机制撬动单核效率”**的设计路线：集成了 **~174 KB 零启动气泡三级覆盖混合分支预测器**（`512E 4W SA uFTB` + `8192E 4W XOR-16b Main FTB` + `8×2K TAGE` + `16K Bimodal` + `6×256 ITTAGE` + `MP-Perceptron` + `Whole-RF RUNLTS`）、**IFU 预译码幽灵分支守卫**、真解耦 `FDIP v2` + `4-MSHR CWF` L1 I$、中端算子代数融合引擎（`DFG-RAT v2` + 对称 3:2 CSA 双 AGU + 低置信度短菱形谓词化）、均衡深度乱序双域后端（`192-ROB / 224-IntPRF / 160-FPPRF / 64-FTQ / 32-Chkpt / 统一 40E 双口 MEM IQ + 零 PRF 端口专用 STD / 64-LQ / 64-SQ` + `4-Store/cyc` 提交 + 经典 **Store Sets MDP**）、双阶 `Sv39/Sv39x4` 硬件 **PWC**、核内 128-bit `RVV 1.0 + vdot4` 向量引擎，以及带 1-bit 颜色硬件反别名的 64 KB 真 VIPT 一级缓存（`8-Bank XOR` + `8-MSHR` 写合并 + `8-Slot` 非阻塞写回 + `Berti v7`）+ 512 KB `12-MSHR` 一致性就绪二级缓存（`DRRIP` + `Timely BOP v2`）。全核支持 4 宽 RVFI 锁步差分、OpenSBI + Linux 6.6 真实启动，并内置开箱即用的 **QEMU/Linux、Spike/HTIF 与 SPEC2006 SimPoint/DRAMsim3** 评测框架。

### Why Vela-RV64?

Modern high-IPC processor studies often jump straight to 8-wide mega-cores with hundreds of execution resources. **Vela-RV64** explores a complementary research thesis: **how much single-thread efficiency and ISA breadth can a clean, disciplined 4-wide parameterized out-of-order core (`VELA_W = 4`, scalable via header parameters) achieve through architectural intelligence?**

- **Evidence-Driven Microarchitecture**: Every major mechanism in Vela-RV64 — from `TAGE-MP-RUNLTS` and `DFG-RAT v2` to `8-Bank XOR L1D` and closed-loop `Berti v6` — was validated through controlled single-variable RTL ablations under 4-wide RVFI lockstep (`diff_err = 0`), with both positive breakthroughs and negative (falsified) hypotheses documented openly in [docs/MICROARCH_STUDIES.md](docs/MICROARCH_STUDIES.md).
- **Real Full-System ISA Depth**: Rather than stopping at bare `RV64IM` or `RV64GC`, Vela-RV64 implements full **`RV64GCBKHV_Zicond`** (Bitmanip `B`, Scalar Crypto `K`, Hypervisor `H v1.0 / Sv39x4`, and `RVV 1.0 + vdot4`) end-to-end across RTL and its built-in C++17 golden reference ISS.
- **Reproducible Evaluation Out of the Box**: Ships with a unified Verilator SoC harness (`Vvela_soc_top`) supporting ELF64, `.bin/.gz/.zst` **NEMU/SimPoint GCPT** checkpoints, `--warmup-insts` / `--measure-insts` counter windows, `--nemu-trap`, write-back-safe `--tohost`, rolling RVFI signatures (`--rvfi-sig`), and optional **DRAMsim3** memory timing.

---

## Key Architectural Highlights

- **Full `RV64GCBKHV_Zicond` ISA & Privileged v1.12**:
  - `G` (`IMAFD_Zicsr_Zifencei`) + `C` (`Zca/Zcd`) + `Zicond` (`czero.eqz/nez`)
  - `B` (`Zba/Zbb/Zbc/Zbs`) + Scalar Crypto `K` (`Zbkb/Zbkc/Zbkx/Zknd/Zkne/Zknh/Zksed/Zksh/Zkr/Zkt`)
  - Hypervisor `H v1.0` (`M/HS/U/VS/VU`, 25 H/VS CSRs, 13 `HLV/HLVX/HSV`, `HFENCE.VVMA/GVMA`, 2-stage nested `Sv39x4`)
  - Vector `V` (`RVV 1.0`, `VLEN=128`, `ELEN=64`, native `4×FP32`, `vdot4/vdot4u/vdot4su`, coherent Vector LSU, exact `vstart` traps)
- **Zero-Startup-Bubble 3-Stage Overriding Frontier BPU (`~174 KB` default; compact `~114 KB` option) & IFU Phantom-Branch Guard**:
  - `S1 (0-bubble)`: `512`-entry (`128 sets × 4 ways`, 16b bijective XOR-folded tag) 2-slot **`uFTB`** + `32`-entry `RAS`
  - `S2 (+1c override)`: `8192`-entry (`2048 sets × 4 ways`, 16b bijective XOR-folded tag) 2-slot **`Main FTB`** + `16K×2b` Bimodal + **8-table geometric `TAGE`** (`L = {4, 9, 18, 36, 72, 144, 240, 320}`, `2048` entries/table, 12b tag, 16E `use_alt_on_na`, length-scaled PHR) + `64`-entry `Loop` + zero-bubble Silent-GHR forward
  - `S3 (+2c override)`: 12-table Multiperspective Hashed Perceptron (confidence-gated over strong TAGE) + Whole-RF `RUNLTS` data-aware channel + online SGD meta-fusion + **6-table geometric `ITTAGE`** (`6×256`, `L = {0, 4, 12, 28, 64, 128}`, 12b tag)
  - **IFU Predecode Phantom-Branch Guard**: Exact RV64GC 16b/32b CFI predecode catches any partial-tag false hit on non-CFI / misaligned / wrong-length slots in 1 cycle with zero backend flush and immediately invalidates the offending uFTB/FTB entry
- **Mid-End Operator-Algebra Fusion & Balanced `RN1 | RN2 -> DQ(4) -> DP`**:
  - `64`-entry lean split `FTQ` + decoupled **`FDIP v2`** (16-block lookahead + low-confidence throttling) + `4-MSHR` Critical-Word-First non-blocking `64 KB` VIPT L1 I$
  - Parallel 6-in -> 4-uop decode with RV64 Macro-Op Fusion, symmetric Dual-AGU 3:2 CSA load compression, adjacent dead-producer `2->1` ALU compression (`FUSE_DFG_ALU`), and zero-BPU-change short-hammock predication
  - `DFG-RAT v2` cross-cycle incremental dependency-graph collapse with 32-entry `dfg_pin` deferred reclaim, `32` branch checkpoints, zero-idiom & commit-only `MOVE_ELIM`
- **Deep Balanced Out-of-Order Execution (`9` Execution Ports / `10` CDB Lanes)**:
  - `192-ROB` (up to **4 stores committed/cycle**), `224×64` Int PRF, `160×64` FP PRF, `32` branch checkpoints (`1c` restore), `24E×4` Int IQs + **Unified `40E` 2-Port Load/Store IQ (`vela_iq_mem2p`) + Zero-PRF-Port Dedicated STD** + `24E` FP IQ + `IQ_VEC` (all with $O(\log N)$ parallel age-select trees), `64-LQ / 64-SQ`
  - `4× ALU64` (Kogge-Stone + `Zicond` + fused `ALU0+BRU0`), `MDU64` (3c Booth+CSA+KS MUL / early-out R4 DIV), 1-cycle tree `BKU64`, modular IEEE-754 `RV64FD` FPU (`5c FMA`, `3c Far/Close FADD`, `3c FCVT`, non-blocking dual-stage R4 SRT `FDIV/FSQRT`), in-core `VPU128`
- **Coherent-Ready Memory Hierarchy & Dual-Stage `PWC` Sv39/Sv39x4 MMU**:
  - `64 KB` 8-way True VIPT `L1 I$` (`4-MSHR CWF` + `FDIP v2`) + `64 KB` 8-way True VIPT `L1 D$` (1-bit VA color hardware anti-aliasing, `8-Bank XOR` + 1-cycle parallel fill/evict + CWF early wakeup, `8` MSHRs with **secondary write-combining**, **8-slot non-blocking store drain**, **Berti v7** VA-color-aware degree-4 prefetcher, dual-port `64b` STLF, classic **Store Sets MDP** [`256×6b SSIT + 32×7b LFST`])
  - `512 KB` 8-way **`12-MSHR`** unified L2 cache (matched to `8D + 4I`, 2-bit MESI + L1 Snoop Filter + external Snoop/Probe hook + Prefetch-Aware `DRRIP` + **Timely `BOP v2`** with 128E XOR-RR and zero-HOL demand promotion)
  - `32` I-TLB / `64` D-TLB / `256` 4-way unified L2 STLB (`16b ASID` + `14b VMID`) + 2-stage nested `Sv39/Sv39x4` PTW with **`16E` Stage-1 + `16E` Stage-2 Hardware Page Walk Cache (`PWC`)**
- **Full-System & Benchmarking Ready**:
  - QEMU `riscv64 virt`-aligned SoC (`CLINT`, `PLIC`, `UART16550`, `SysCon`, **8 GiB** physical DRAM aperture `0x00_8000_0000 .. 0x02_7FFF_FFFF`)
  - Built-in 4-wide RVFI lockstep diff-testing against C++17 `Rv64Iss`
  - Verified full RTL boot of unmodified **OpenSBI v1.3.1 + Linux 6.6.63 LTS + RV64 userspace `/init`** (`27.4M` retired instructions, `1.304 IPC`)
  - Turnkey **SPEC2006 SimPoint GCPT** (`.bin/.gz/.zst`), **ELF64 / `--tohost`**, rolling RVFI signature (`--rvfi-sig`), and optional **DRAMsim3** harness

---

## High-Level Architecture

```text
                       +---------------------------------------------------+
                       |      3-Stage Overriding 64 KB Frontier BPU        |
                       | S1: uFTB+RAS | S2: 2-Slot FTB+TAGE+Loop           |
                       | S3: 12-Tbl MP-Perceptron + Whole-RF RUNLTS + ITTAGE |
                       +-------------------------+-------------------------+
                                                 | 16B 2-Slot Fetch Blocks
                                                 v
                       +---------------------------------------------------+
                       |  32E FTQ -> Unaligned 16B IFU + 64KB True VIPT I$ |
                       |             32E I-TLB + FDIP -> 32E IBuf          |
                       +-------------------------+-------------------------+
                                                 | 6-in -> 4-uop
                                                 v
                       +---------------------------------------------------+
                       | 4W Decode (RVC64 + Macro-Op + CSA-AGU + Hammock)  |
                       |  -> Balanced RN1 | RN2 (DFG-RAT v2, 24-Chkpt)     |
                       |  -> Decoupled DQ(4) -> Parallel Sorting-Net DP    |
                       +-------------------------+-------------------------+
                                                 | 4W Dispatch
       +--------------------+--------------------+--------------------+--------------------+
       v                    v                    v                    v                    v
+--------------+     +--------------+     +--------------+     +--------------+     +--------------+
| IQ_INT0..3   |     | IQ_MEM /MEM1 |     |    IQ_FP     |     |    IQ_VEC    |     |   192-ROB    |
| (4 x 24E)    |     |   (2 x 24E)  |     |    (24E)     |     | (ROB-Head)   |     | 4W Commit &  |
+------+-------+     +------+-------+     +------+-------+     +------+-------+     | 4W RVFI Port |
       v                    v                    v                    v             +--------------+
+--------------+     +--------------+     +--------------+     +--------------+
| 224x64 IntRF |     | Dual 3:2 CSA |     | 160x64 FP RF |     | 32x128b VRF  |
| 4xALU  BRU0  |     | AGU0 + AGU1  |     | FPU0: FMA/   |     | VPU128: INT/ |
| MDU64  BKU64 |     | 64-LQ  64-SQ |     |  FADD/FCVT   |     |  Mask/vdot4/ |
| CSR64/Zicond |     | Dual STLF    |     | FPU1: SRT4   |     |  4xFP32 +    |
+--------------+     +------+-------+     |  FDIV/FSQRT  |     |  FPU64 Reuse |
                            |             +--------------+     +------+-------+
                            +--------------------+--------------------+
                                                 | Shared Coherent MemBlock Port
                                                 v
                       +---------------------------------------------------+
                       |  64D-TLB + 256-STLB + Sv39/Sv39x4 2-Stage PTW     |
                       |  64KB 8-Way True VIPT L1 D$ (8-Bank XOR, 8-MSHR,  |
                       |  1-bit Color Anti-Aliasing, 4-Stage Berti v6)     |
                       +-------------------------+-------------------------+
                                                 v
                       +---------------------------------------------------+
                       |  512KB 8-Way Unified L2 (8-MSHR, MESI, DRRIP+BOP) |
                       |  SoC Crossbar: CLINT | PLIC | UART16550 | SysCon  |
                       |  128-bit 4-Beat Burst DRAM Port (8 GiB Aperture)  |
                       +---------------------------------------------------+
```

---

## Core Microarchitecture Parameters

| Parameter / Structure | Default Configuration (`VELA_W = 4`) | Notes |
|---|---|---|
| ISA | `RV64GCBKHV_Zicond` | `XLEN=64`, `VADDR=39`, `GPA=41`, `PADDR=40`, `VLEN=128`, `ELEN=64` |
| Pipeline Width | `4`-wide Fetch / Decode / Rename / Dispatch / Commit | Parameterized via `VELA_W` (`rtl/inc/vela_defs.svh`) |
| BPU | `~174 KB` 3-Stage Overriding (`512E` uFTB / `8K` FTB / `8×2K` TAGE / `6×256` ITTAGE) | Compact `~114 KB` (`256E/4K`) via `CFG_BPU_UFTB_SETS=64 CFG_BPU_FTB_SETS=1024`; bijective XOR-16b tags |
| Fetch Frontend | `64E` Lean Split FTQ, `16B` unaligned fetch, `32E` IBuf, **IFU Phantom Guard** | `FDIP v2` (16-block lookahead) + `4-MSHR CWF` L1 I$; up to 8 insns/cyc RVC gather |
| Mid-End Pipeline | `DE -> RN1 \| RN2 -> DQ(4) -> DP` | `DFG-RAT v2` (`32E` `dfg_pin`), `32` branch checkpoints |
| Out-of-Order Window | `192` ROB (`4 ST/cyc`), `224` Int PRF, `160` FP PRF, `32×128b` VRF | `24E×4` Int IQ + **Unified `40E` 2P MEM IQ + Dedicated STD** + `24E` FP IQ + `IQ_VEC`; `64-LQ / 64-SQ` |
| Execution Ports | `9` issue ports / `10` CDB writeback channels | `4×Int/BRU/MDU/BKU/CSR + 2×AGU (+STD) + 2×FPU + 1×VPU128` |
| L1 I$ / L1 D$ | `64 KB` (`4-MSHR CWF`) / `64 KB` (`8-MSHR WC`, `8-Slot` NB-Drain) | True VIPT + 1-bit color anti-aliasing, `8-Bank XOR`, `Berti v7`, **Store Sets MDP** (`256×6b SSIT + 32×7b LFST`) |
| L2 Unified Cache | `512 KB`, `1024S × 8W`, `64B` line, **`12` MSHRs** (`8D + 4I`) | 4-cycle hit, 2-bit MESI + L1 snoop filter, `DRRIP` + **Timely `BOP v2`** (128E XOR-RR) |
| MMU / TLB | `32` I-TLB, `64` D-TLB, `256` 4-way L2 STLB, **`16E+16E` PWC** | `16b ASID` + `14b VMID`, 2-stage `Sv39 / Sv39x4` PTW with dual-stage Page Walk Cache |
| SoC Memory Map | BootROM `0x1000`, CLINT `0x0200_0000`, PLIC `0x0C00_0000`, UART `0x1000_0000`, SysCon `0x1000_2000`, DRAM `0x8000_0000` | `8 GiB` DRAM aperture (`0x00_8000_0000 .. 0x02_7FFF_FFFF`), bounded by `--ram-mb` |

---

## Repository Layout

```text
vela-rv64/
├── config/tools.mk              # Portable toolchain & optional DRAMsim3 build switches
├── Makefile                     # Lint, unit tests, CPU/SoC simulators, RVFI suites, audit
├── rtl/
│   ├── inc/                     # Frozen contracts: vela_defs.svh, vela_csr_defs.svh, vela_mem_defs.svh
│   ├── common/                  # Prefix/Kogge-Stone adders, Booth/CSA, age-select, LZC, FIFOs
│   ├── frontend/                # 64 KB 3-stage BPU v2, FTQ, unaligned IFU, 64 KB VIPT I$, IBuf
│   ├── midend/                  # RVC64 decomp, 4W Decode + fusion, RN1|RN2 DFG-RAT v2, DP
│   ├── backend/                 # Split IQs, PRF, ROB, ALU/BRU/MDU/BKU/CSR, FPU64, VPU128
│   ├── memblock/                # Sv39/Sv39x4 PTW, TLB/STLB, 64 KB 8-Bank VIPT D$, Berti v6, LSU
│   ├── uncore/                  # 512 KB MESI/DRRIP/BOP L2, bus crossbar, CLINT, PLIC, UART, SysCon
│   └── top/                     # vela_cpu_top.sv, vela_core_m2.sv, vela_soc_top.sv
├── dv/
│   ├── iss/                     # Built-in C++17 RV64GCBKHV_Zicond golden reference ISS
│   ├── unit/                    # Unit testbenches (BKU64, BPU v2, FDIV/FSQRT, FPU64, L2, VPU128)
│   ├── verilator/               # tb_cpu_diff.cpp & tb_soc_bench.cpp (RVFI + SPEC2006/QEMU/DRAMsim3)
│   └── tests/                   # Compliance, Sv39 Mini-OS, H v1.0, RVV 1.0, Dhrystone, Linpack, adversarial kernels
├── sw/bootrom/vela_rv64.dts     # Device Tree Source for OpenSBI + Linux 6.x boot
├── scripts/
│   ├── run_spec_simpoints.py    # Parallel SPEC2006 SimPoint GCPT batch runner & aggregator
│   └── check_public_release.py  # Automated public release hygiene & leak auditor
└── docs/
    ├── ARCHITECTURE.md          # Complete microarchitecture & SoC reference
    ├── MICROARCH_STUDIES.md     # Controlled architectural ablation findings (IPC / MPKI / stalls)
    └── QEMU_SPEC2006_GUIDE.md   # Guide for SPEC2006 SimPoints, QEMU/Linux boot, HTIF, DRAMsim3
```

---

## Quick Start

### Prerequisites

- **Verilator** (4.028+ or 5.x)
- **C++17 compiler** (`g++` or `clang++`) and GNU `make`
- **RISC-V 64-bit GCC toolchain** (`riscv64-unknown-elf-gcc` or `riscv64-linux-gnu-gcc`, auto-detected in `config/tools.mk`; override with `RISCV_PREFIX=...`)
- **Python 3.8+** (standard library only)
- Optional: `gzip` / `zstd` for compressed checkpoints, `dtc` for Device Tree compilation, and [DRAMsim3](https://github.com/umd-memsys/DRAMsim3) for cycle-accurate DRAM timing

### 1. Verilator RTL Lint

```bash
make lint-cpu
make lint-soc
```

### 2. Subsystem Unit Tests

```bash
make unit-bku        # RV64B + RV64K (AES-128, SHA-256/512, SM4, SM3) KATs
make unit-bpu-v2     # Zero-startup-bubble 3-stage 64 KB BPU v2 + GHR/ITTAGE/RUNLTS
make unit-fdivsqrt   # Dual-stage Radix-4 SRT FDIV/FSQRT stress
make unit-fpu64      # 460k-case IEEE-754 RV64FD torture test (64b + 5b fflags)
make unit-l2cache    # 512 KB MESI + Snoop + DRRIP + BOP coherence unit test
make unit-vpu128     # Fixed-128b RVV 1.0 + vdot4 + FPU64 reuse + Vector LSU unit test
```

### 3. Full-Core & Full-SoC 4-Wide RVFI Lockstep Diff-Testing

```bash
make test-m1         # 4W OoO RV64IMACBK CPU compliance + OoO/crypto stress
make test-m2         # Full SoC + Sv39 + 512 KB L2 lockstep RVFI suite (10 benchmarks)
make test-m3         # Harsh compliance + Dhrystone 2.1 + Sv39 multi-process Mini-OS
make test-fpu        # RV64FD compliance + DGEMM / SAXPY / NORM64 FP benchmark
make test-h          # Hypervisor v1.0 (H/VS CSRs, delegation, Sv39x4 nested guest)
make test-v          # RVV 1.0 compliance + commercial vector benchmark suite
```

### 4. Running Linux / QEMU Payloads & SPEC2006 SimPoints

```bash
# Build the SoC simulator (add USE_DRAMSIM3=1 DRAMSIM3_DIR=/path/to/DRAMsim3 if desired)
make sim-soc JOBS=2

# Boot an OpenSBI + Linux payload with DTB and live UART console
./build/sim_soc/Vvela_soc_top fw_payload.bin \
  --dtb vela_rv64.dtb --ram-mb 64 --ram-lat 20 --no-diff --uart-live

# Evaluate a SPEC2006 SimPoint GCPT slice (.bin / .gz / .zst)
./build/sim_soc/Vvela_soc_top 400.perlbench_slice0.zst \
  --no-diff --ram-mb 2048 --ram-lat 80 \
  --warmup-insts 20000000 --measure-insts 20000000 \
  --nemu-trap --json-out slice0.json

# Run a full SPEC2006 SimPoint batch in parallel
python3 scripts/run_spec_simpoints.py \
  --sim ./build/sim_soc/Vvela_soc_top \
  --ckpt-dir /path/to/gcpts --weights weights.json \
  --warmup-insts 20000000 --measure-insts 20000000 \
  --ram-mb 2048 --ram-lat 80 --jobs 4 --out-json spec2006_summary.json
```

See [docs/QEMU_SPEC2006_GUIDE.md](docs/QEMU_SPEC2006_GUIDE.md) for complete instructions on GCPT formats, weight schemas, `--tohost` ELF execution, RVFI rolling signature cross-checking, and DRAMsim3 integration.

### 5. Public Release Hygiene Audit

```bash
make audit
```

---

## Documentation

- **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)** — Detailed microarchitecture reference covering every pipeline stage, predictor table, fusion engine, execution unit, cache/TLB structure, SoC memory map, and compile-time parameter.
- **[docs/MICROARCH_STUDIES.md](docs/MICROARCH_STUDIES.md)** — Controlled architectural ablation studies (IPC, branch MPKI, cache MPKI, stall breakdowns, and negative results) that shaped Vela-RV64.
- **[docs/QEMU_SPEC2006_GUIDE.md](docs/QEMU_SPEC2006_GUIDE.md)** — Practical evaluator guide for SPEC2006 SimPoint GCPT checkpoints, QEMU/OpenSBI/Linux booting, Spike/HTIF ELF testing, RVFI rolling signatures, and DRAMsim3.

---

## License

Vela-RV64 is released under the **MIT License**. See [LICENSE](LICENSE) for details.

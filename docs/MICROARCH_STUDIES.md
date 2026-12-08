# Vela-RV64 Microarchitectural Research Studies & Ablations

This document summarizes the controlled single-variable RTL ablation studies that shaped **Vela-RV64**. Every architectural data point below was measured on full-core or full-SoC cycle-accurate RTL verified bit-for-bit via 4-wide RVFI lockstep diff-testing (`diff_err = 0`) against the golden `Rv64Iss` model. Both positive breakthroughs and negative (falsified) hypotheses are documented to support reproducible processor architecture research.

---

## 1. Evaluation Methodology

Architectural decisions were evaluated across a 28-run canonical workload matrix covering:
- **Standard low-latency suite (`Std10`, `ram_lat = 10`)**: `ooo_stress`, `crypto_bench`, `sv39_priv_test`, `m2_ablation_suite`, `bench_branch_control`, `bench_mdu_div_chain`, `bench_coremark_mini`, `bench_h2p_frontier`, `bench_dhrystone`, `m3_sv39_minios`, `bench_fp_linpack`, and `bench_l2_cache_stress`.
- **High-latency memory suite (`StdHi`, `ram_lat = 40 / 80`)**: Stressing L1/L2 MSHR occupancy, replacement policies, and prefetch accuracy under DDR4-class miss penalties.
- **Adversarial red-team suite (`Adv10` / `Adv40`, `ADV1..ADV6`)**: Six targeted microbenchmarks designed to expose pathologies in prefetchers (`ADV1` prefetch thrash, `ADV2` random pointer chasing), bank-conflict sensitivity (`ADV3`), critical-path starvation (`ADV4`), capacity streaming (`ADV5`), and fusion-heavy control flow (`ADV6`).
- **Specialized suites**: Hypervisor `Sv39x4` nested guest workloads, 6-phase `Sv39` cross-color VIPT alias stress (`test_sv39_vipt_alias`), cache-capacity stress (`bench_cap_a76_stress`), and GCC 15.2.0 `-O3` commercial RVV 1.0 + red-team gather/scatter kernels (`bench_rvv_commercial`).

Primary metrics are geometric-mean **IPC**, branch **MPKI** (mispredictions per 1,000 retired instructions), cache **MPKI**, and top-down stall breakdowns (`fe_empty`, `fe_partial`, `stall_rob`, `stall_iq_int`, `stall_iq_mem`, `stall_lq_sq`, `stall_fl_chk`).

---

## 2. Study 1: Zero-Startup-Bubble 3-Stage Overriding BPU (`TAGE-MP-RUNLTS`)

### 2.1 Recovering Ideal 1-Cycle IPC with a Realistic 3-Stage Predictor

A deep hybrid predictor (`2-slot FTB + 6-table 320-bit TAGE + Loop + 12-table MP-Perceptron + Whole-RF RUNLTS + 4-table ITTAGE`) requires multi-stage lookup. Naive pipelining introduces 2-cycle redirect bubbles. Vela-RV64 eliminates the startup bubble by issuing Stage-1 (`uFTB + RAS`) predictions straight into the FTQ on cycle 0 and applying in-place FTQ patching/rewinding only when Stage 2 (`+1c`) or Stage 3 (`+2c`) overrides an earlier stage.

Controlled 7-configuration × 9-benchmark ablation (`63` lockstep runs, `diff_err = 0`):

| Configuration | `GM9 IPC` | vs Ideal 1c | `bench_branch` | `coremark_mini` | `h2p_frontier` | Br Acc | Branch `MPKI` | Architectural Verdict |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `Ideal1c_26K_Exec` *(oracle)* | `1.2650` | `100.00%` | `1.617` | `1.692` | `2.380` | `96.30%` | `5.37` | Theoretical 1-cycle oracle |
| `ZB3S_26K_Exec` | `1.2514` | `98.92%` | `1.491` | `1.679` | `2.352` | `96.34%` | `5.30` | Zero-startup-bubble S1 eliminates 2c redirect bubble |
| `ZB3S_26K_Commit` | `1.2478` | `98.64%` | `1.488` | `1.655` | `2.347` | `95.94%` | `5.87` | Commit-time training adds update delay (`+0.57` MPKI) |
| **`ZB3S_64K_Exec` (Default)** | **`1.2530`** | **`99.05%`** | `1.499` | **`1.691`** | `2.355` | **`96.38%`** | **`5.24`** | **Recovers `99.05%` of ideal 1c (`99.94%` CoreMark) and beats 1c MPKI** |
| `ZB3S_64K_Commit` | `1.2506` | `98.86%` | `1.505` | `1.664` | `2.355` | `95.99%` | `5.80` | 64 KB softens delay, still behind execution-time training |
| `ZB3S_64K_DualBRU` | `1.2493` | `98.76%` | **`1.515`** | `1.688` | `2.332` | `96.30%` | `5.36` | Helps branch-dense loops (`+1.1%`), mild port contention overall |
| `ZB3S_64K_Commit_DualBRU` | `1.2511` | `98.90%` | **`1.518`** | `1.664` | `2.359` | `95.93%` | `5.89` | Retained as parameterized options (`CFG_COMMIT_TRAIN`, `CFG_DUAL_BRU`) |

### 2.2 Key Findings & Negative Results

- **Compact 32 KB vs Flagship 64 KB**: `CFG_BPU_64K = 0` (`~32 KB`) retains **`99.63%`** of `CFG_BPU_64K = 1` IPC on compact embedded kernels, while `64 KB` is locked as default for large-footprint OS and SPECint workloads.
- **Value-Aware TAGE Protection (`CFG_BPU_VAL_AWARE`) — Rejected**: Protecting high-cost mispredicted entries from TAGE replacement yielded **`-0.02%`** on `ALL28`. Because a 64 KB predictor is rarely capacity-starved, entry locking slowed adaptation across phase transitions.
- **16-Entry Loop Stream Detector (LSD) — Falsified & Rejected**: Bypassing the 64 KB BPU v2 with a compact LSD regressed IPC by **`-0.9%` to `-6.6%`** due to fetch-block fragmentation and reduced prediction horizon on nested loops.

---

## 3. Study 2: Frontend Unaligned Fetch, L1D Banking & Closed-Loop Prefetching

### 3.1 Unaligned 16B Fetch, Pipelined SQ Drain & Non-Blocking MSHRs

Enabling 2-bank within-64B-line **unaligned 16B fetch** (`CFG_UNALIGNED_FETCH`), **pipelined `1.0 ST/cyc` SQ drain** (`CFG_PIPE_ST_DRAIN`), **8 L1 D$ MSHRs** (`VELA_DCACHE_MSHR_NUM = 8`), and the **Berti** local-delta prefetcher delivered large gains across both low and high memory latencies:
- **Low latency (`ram_lat = 10`)**: `GM6 IPC +13.1%` (`bench_dhrystone` `+35.4%`, `fe_partial` dropped `-81.7%`; `bench_h2p_frontier` `+13.6%`; `bench_fp_linpack` `+14.3%`; `m2_ablation_suite` `+23.5%`; `bench_l2_cache_stress` `+24.3%`).
- **High latency (`ram_lat = 40 / 80`)**: `GM4` improved **`+30.1%` at `lat=40`** and **`+45.1%` at `lat=80`** (`m2_ablation_suite +67.9%`, `bench_l2_cache_stress +51.3%`).
- **Unified L2 Impact (`DRRIP + BOP`)**: At `ram_lat = 40 / 80`, the unified L2 improved 4-benchmark geomean by **`+24.3%` / `+38.1%`** (`bench_l2_cache_stress` **`+146.8% / 2.47×`** at `lat=80`), with Prefetch-Aware `DRRIP` retaining **`93.8%`** of a hot working set under streaming pressure (versus `0.0%` for Tree-PLRU) and `BOP` hitting up to `99.5%–99.9%` prefetch accuracy on structured streams.

### 3.2 Adversarial Memory Hardening (`8-Bank XOR L1D` + Closed-Loop `Berti v6`)

Under red-team stress (`ADV1..ADV6`), naive banking and open-loop prefetchers suffer severe bank conflicts and useless off-chip traffic:
- **Pure-VA `8-Bank XOR L1D` (`CFG_L1D_8BANK_XOR = 1`)**: Cut L1D bank conflicts by **`-51.9%` to `-93.1%`** across memory benchmarks, boosting `bench_fp_linpack` by **`+5.51% @L10 / +6.77% @L40`** (`1.906 / 1.688 IPC`) and `ADV1_PREF_THRASH` by **`+5.76% / +4.50%`**.
- **Closed-Loop `Berti v6` (`CFG_BERTI_V6 = 1`)**: Using 4×1-bit L1D feedback (`dem_miss`, `pref_useful`, `pref_doa`, `pref_red`), hot-L1 quiet windows, and MSHR watermarks:
  - Slashed dead-on-arrival (DOA) prefetches on random pointer chasing (`ADV2_RAND_PTR_CHASE`) from **`6,238 -> 46` (`-99.3%`)** and cut off-chip `L2Miss` traffic by **`-16.3% @L10 / -14.0% @L40`**.
  - Cut redundant hot-L1 probes by **`-61%` to `-96%`** (`ADV3: 6,280 -> 267`, `bench_fp_linpack: 438 -> 50`).
- **ROB-Head DFG Criticality Scheduling (`CFG_DFG_CRIT_V2`) — Rejected**: Adding ROB-head stall feedback to bias IQ selection produced only **`+0.01%`** across `ALL28` and was kept disabled by default.

---

## 4. Study 3: Operator-Algebra Fusion (`DFG-RAT v2`), 3:2 CSA Dual-AGU & Hammock Predication

### 4.1 4-Track Operator Fusion Ablation (`196` Lockstep Runs Across `28` Workloads)

Starting from the hardened baseline, four parameterized mid-end/backend operator-algebra tracks were evaluated individually and in combination:

| Track / Combination | Description | `OVERALL28` Geomean Δ | Notes |
|---|---|---:|---|
| `T1` (`CFG_AFFINE_RENAME`) | 0-cycle affine offset rename | `-0.027%` | **Disabled by default** (RUNLTS digest phase coupling) |
| `T2` (`CFG_OP_CSA_AGU`) | Symmetric Dual-AGU 3:2 CSA load compression | `+0.114%` *(AGU0 solo)* | Synergizes with `T3+T4` across both AGU ports |
| `T3` (`CFG_OP_HAMMOCK_PRED`) | Zero-BPU-change low-confidence short-hammock predication | **`+1.147%`** | Converts hard-to-predict diamonds into `P_RF` selects |
| `T4` (`CFG_OP_DFG_FUSION`) | Rename-stage 32E incremental `DFG-RAT` fusion (`2R1W`) | **`+1.690%`** | Collapses cross-cycle Shift+ALU, 3-in ALU, CSA-LD, ALU+BR |
| `T3 + T4` | Combined Hammock + `DFG-RAT` | **`+2.807%`** | **`98.3%`** orthogonal additivity |
| **Locked (`T2-Sym + T3 + T4`)** | All three active tracks | **`+2.909%`** | `Std10 +2.22% / StdHi +2.85% / Adv10 +3.71% / Adv40 +3.33%` |

Highlights from the locked fusion configuration:
- **`m3_sv39_minios`**: **`+18.68% @L10 / +15.69% @L40`** (`1.123 -> 1.333 IPC`), cutting branch mispredictions from `1,809` down to `217`.
- **`ADV6_FUSION_HEAVY_IF`**: **`+14.77% @L10 / +12.28% @L40`** (`2.178 -> 2.499 IPC`).
- **`ADV4_CRIT_STARVATION`**: **`+8.37% @L10 / +8.52% @L40`**.
- **Weighted Branch MPKI**: `Std10` fell **`-26.6%`** (`6.093 -> 4.471`); `All28` fell **`-18.0%`** (`6.394 -> 5.240`).

### 4.2 `DFG-RAT v2`, Dead-Producer Compression & Balanced `RN1 | RN2`

Static ELF profiling revealed that RVC two-address instructions frequently overwrite their own source register (`c.slli r, k; c.add r, base; ld rd, off(r)`), blocking naive `DFG-RAT` fusion due to physical register lifetime hazards. **`DFG-RAT v2`** solves this with:
1. **`CFG_DFG_V2_SELFCLOB = 1`**: A `dfg_pin` FIFO that defers reclaiming a fused producer's physical register until the consumer commits, plus transitive 3-op `SLLI(1..3) + ADD + Load` collapse.
2. **`CFG_DFG_DEAD_ELIM = 1`**: Decode-stage `2->1` adjacent dead-producer pure-ALU compression (`FUSE_DFG_ALU`), runnable symmetrically across all 4 ALUs with zero ROB replay.
3. **`CFG_RN_DFG_PIPE = 1`**: Splits Rename cleanly into `RN1` (core RAT/Freelist/checkpoints) and `RN2` (Depth-1 parallel `DFG-RAT v2`).

Controlled 4-configuration × 28-benchmark ablation (`112` lockstep runs):

| Configuration (vs `DFG-RAT v1`) | `Std10` Δ | `OVERALL28` Δ | Highlights |
|---|---:|---:|---|
| `SELFCLOB=1, PIPE=0` | `+1.699%` | `+0.559%` | `CoreMark +2.50%`, `H2P +13.37%` |
| `DEAD_ELIM=1, PIPE=0` | `+1.838%` | `+1.034%` | `Dhrystone +3.59%`, `H2P +16.42%`, `ADV6 +5.17%` |
| `SELFCLOB + DEAD, PIPE=0` | **`+2.126%`** | **`+0.903%`** | `H2P 3.101 IPC (+16.98%)`, `CoreMark 1.854`, `Dhrystone 2.976` |
| **Default (`SELFCLOB + DEAD + RN1\|RN2`)** | **`+1.190%`** | **`+0.075%`** | Pays `+1c` redirect depth yet still beats `v1`; `Dhrystone 3.021 IPC` (mispred `451 -> 87`), `H2P 3.056 IPC (+15.25%)`, **`Std10` MPKI `4.471 -> 4.029 (-9.9%)`** |

---

## 5. Study 4: Balanced Capacity Expansion & 64 KB True VIPT Anti-Aliasing

To evaluate whether the 4-wide pipeline was limited by in-core queueing versus cache/TLB footprint, capacity scaling was split into two strictly controlled stages:
- **Stage A (In-Core Queue & Window Balance)**: `ROB 128 -> 192`, `LQ/SQ 32/32 -> 64/64`, `IQ 16 -> 24/bank (168E)`, `Int/FP PRF 160/128 -> 224/160`, `Br-Chkpt 16 -> 24`, `dfg_pin 16 -> 32`, `DQ 2 -> 4`.
- **Stage B (Memory Hierarchy & Route-3 VIPT)**: `L1I/L1D 32 KB -> 64 KB (128S×8W)` True VIPT with 1-bit VA color anti-aliasing + `miscolor_pset_q` zero-overhead filter, `L2 256 KB / 4-MSHR -> 512 KB / 8-MSHR` (matched 8:8 to L1 D$), `TLB 16/32/128 -> 32/64/256`.

| Stage (vs 128-ROB / 32 KB L1 / 256 KB L2) | `Std10` Δ | `StdHi` Δ | `Adv10` Δ | `Adv40` Δ | `OVERALL28` Δ |
|---|---:|---:|---:|---:|---:|
| **Stage A (Core Window Only)** | `+3.114%` | `+7.343%` | `+2.047%` | `+4.306%` | **`+4.030%`** (`0.9848 -> 1.0245`) |
| **Stage A + B (Full Default)** | **`+4.075%`** | **`+10.984%`** | **`+11.362%`** | **`+20.580%`** | **`+10.490%`** (`0.9848 -> 1.0881`) |

Key single-workload observations:
- **Large Working-Set & High-Latency Breakthroughs**: `ADV2_RAND_PTR_CHASE @40` **`+74.99%`** (L2 misses `-65.8%`), `bench_cap_a76_stress @10/@40` **`+20.87% / +36.62%`** (L2 misses `-75.8%`), `ADV5 @40` **`+28.54%`**, `bench_l2_cache_stress @80` **`+19.51%`**, `m2_ablation_suite @80` **`+15.60%`**, `h_sv39x4_guest_test` **`+9.22%`**, and `bench_dhrystone` **`3.1034 IPC`** (`+2.74%`).
- **ROB Stalls Eliminated**: Stage A drove `stall_rob` to effectively `0%` across the standard suite while reducing `stall_iq_mem` sharply under 64-LQ/64-SQ overlap.
- **Honest VIPT Synonym Cost**: In `m3_sv39_minios`, opposite-color virtual synonyms between kernel page-zeroing and U-mode pages triggered `+332` true hardware anti-aliasing migrations (`Stage A 1.430 -> Stage A+B 1.382 IPC`), still yielding a net **`+4.47%`** improvement over the 32 KB baseline while guaranteeing 100% coherence on `test_sv39_vipt_alias`.

---

## 6. Study 5: In-Core Fixed-128b Vector Architecture & Red-Team Workload Findings

### 6.1 Why In-Core Fixed-128b + Thin RVV 1.0 Shell?

Architectural design-space exploration across 10 vector architecture points (`64b` serial, scalar reuse, `128b` in-core, `256b`/`512b` wide, and decoupled off-core coprocessors) established three core principles embodied in `vela_vpu128`:
1. **Short-Vector Utilization**: On typical 64-byte commercial payloads (JSON parsing, string/database filtering, small GEMV tiles), a `128`-bit vector unit achieves **`89.7%`** lane utilization versus **`59.1%`** on a `512`-bit vector unit.
2. **Tight In-Core Coherence**: Off-core decoupled vector coprocessors incur scalar-vector synchronization and memory-ordering round trips that degraded fine-grained database column filtering to **`0.58×`** of scalar execution. Sharing `vela_memblock` Port 0 directly keeps vector loads/stores fully coherent with the core's `64 KB` L1 D$, `512 KB` L2, and `Sv39/Sv39x4` MMU.
3. **Zero Scalar Regression**: Re-running the full scalar baseline with `vela_vpu128` integrated reproduced exact cycle counts (`289,517 == 289,517` cycles, **`0.000%`** deviation).

### 6.2 Verified Full-RTL Commercial RVV 1.0 Results (`GCC 15.2.0 -O3`, `diff_err = 0`)

| Kernel (`bench_rvv_commercial`) | Architectural Behavior | Measured Full-RTL Speedup (`@L10 / @L40`) |
|---|---|---|
| `k04_simdjson_scan` | 128b SIMD structural-character scan + mask extraction | **`2.07× / 2.02×`** (`16,463 -> 7,965` cycles) |
| `k06b_ai_gemv_vdot4` | Operator-algebra `vdot4` INT8 GEMV | **`1.59×`** vs 4W scalar / **`2.23×`** vs pure RVV 1.0 widening MAC (`4,384` vs `6,958 / 9,785` cyc) |
| `k07_ai_rmsnorm_smax` | Native `4×FP32` vector RMSNorm + Softmax | **`1.45× / 1.41×`** (`5,906 -> 4,063` cycles, `-14.77×` dynamic insts) |
| `k03b_aes128_bku64` | Scalar `RV64K` AES-128 block encryption (`BKU64`) | **`811` cycles** (`72.4×` vs table-based software AES) |
| **Red-Team: Indexed Histogram (`vluxei32`)** | Uniform & Zipf scatter-add with conflict detection | **`0.23× – 0.27×` (`3.65×–5.21×` slower than 4W scalar)** |
| **Red-Team: 64 KB Indirect Gather (`k10a`)** | Random `vluxei32` gather across 64 KB table | **`0.41×` (`2.46×` slower than 4W scalar: `18,563` vs `7,551` cyc)** |

**Key Red-Team Insight**: Serialized indexed vector gather/scatter beats lose the out-of-order memory-level parallelism of the scalar core's `64`-entry LQ and `8` concurrent L1/L2 MSHRs. Consequently, irregular pointer-heavy or conflict-prone histogram updates remain strictly faster on the 4-wide OoO scalar pipeline. Full-RTL profiling also pinpointed three high-leverage future vector extensions: `Zvkb` vector rotate (`vrol.vi` for ChaCha20), an 8-byte unaligned gather buffer for mixed-alignment `memcpy`, and a parallel bit-prefix network for `vcompress`.

---

## 7. Full-System Operating System Validation

On full-SoC RTL (`vela_soc_top`), Vela-RV64 boots an unmodified **OpenSBI v1.3.1** + **Linux 6.6.63 LTS** kernel (`Sv39` virtual memory, `SLUB`, `riscv-intc`, `sifive-plic`, `CLINT`, `devtmpfs`, `16550A UART`) and executes a static RV64 userspace `/init` (`PID 1`) to completion:
- **Total Retired Instructions**: **`27,408,627`**
- **Total Active Cycles**: **`21,012,096`**
- **End-to-End Boot IPC**: **`1.304`**
- **Companion Reference Verification**: Identical image verified through `SBI_SRST` -> SysCon `0x5555` clean shutdown on `Rv64Iss` (`27,579,562` instructions).

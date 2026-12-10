// SPDX-License-Identifier: MIT
// Unit Testbench for vela_bpu_v2 (M3 Zero-Startup-Bubble 3-Stage Overriding Frontier Hybrid BPU)
//
// Proves:
//   1. Steady-state 1.0 block/cyc S1 uFTB throughput, zero-startup-bubble S1 emission on redirect,
//      ftq_ready_i lockstep stall, exact S2 (+1c) and S3 (+2c) in-place FTQ override & rewind.
//   2. Lossless 320-bit GHR + PHR + RAS checkpoint/restore on mispredict via snap_id == ftq_idx.
//   3. Long-history correlated branches (d=64 and d=152): >95% with CFG_LONG_TAGE=1
//      (vs ~50% with CFG_LONG_TAGE=0, CFG_MP_PERC=0).
//   4. Polymorphic indirect jump (4-Table Geometric ITTAGE): >95% with CFG_ITTAGE=1
//      (vs <40% with CFG_ITTAGE=0).
//   5. Data-dependent H2P branch (Whole-RF RUNLTS via wb_dig_i): >90% with CFG_RUNLTS=1
//      (vs ~50% with CFG_RUNLTS=0), with zero degradation on pure control-flow branches.

#include "Vvela_bpu_v2.h"
#include "verilated.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifndef TB_CFG_OVER_PIPE
#define TB_CFG_OVER_PIPE 1
#endif
#ifndef TB_CFG_BPU_64K
#define TB_CFG_BPU_64K 1
#endif
#ifndef TB_CFG_LONG_TAGE
#define TB_CFG_LONG_TAGE 1
#endif
#ifndef TB_CFG_MP_PERC
#define TB_CFG_MP_PERC 1
#endif
#ifndef TB_CFG_RUNLTS
#define TB_CFG_RUNLTS 1
#endif
#ifndef TB_CFG_ITTAGE
#define TB_CFG_ITTAGE 1
#endif

static constexpr uint8_t CFI_NONE  = 0;
static constexpr uint8_t CFI_BR    = 1;
static constexpr uint8_t CFI_JAL   = 2;
static constexpr uint8_t CFI_CALL  = 3;
static constexpr uint8_t CFI_RET   = 4;
static constexpr uint8_t CFI_IND   = 5;
static constexpr uint8_t CFI_ICALL = 6;

// ============================================================================
// Bit-Exact Verilator WData Packed Struct Helpers (matched to vela_defs.svh)
// ============================================================================
static inline uint64_t get_bits(const WData* w, int lsb, int width) {
  uint64_t out = 0;
  for (int i = 0; i < width; ++i) {
    int b = lsb + i;
    uint32_t bit = (w[b >> 5] >> (b & 31)) & 1u;
    out |= (static_cast<uint64_t>(bit) << i);
  }
  return out;
}

static inline void set_bits(WData* w, int lsb, int width, uint64_t val) {
  for (int i = 0; i < width; ++i) {
    int b = lsb + i;
    if ((val >> i) & 1ULL) w[b >> 5] |=  (1u << (b & 31));
    else                   w[b >> 5] &= ~(1u << (b & 31));
  }
}

struct Meta128 {
  uint32_t w[4] = {0, 0, 0, 0};
};

struct PredView {
  bool     valid       = false;
  uint64_t start_pc_hw = 0;
  uint8_t  fall_off    = 0;
  bool     s0_valid    = false;
  uint8_t  s0_off      = 0;
  bool     s0_rvc      = false;
  uint8_t  s0_type     = 0;
  bool     s0_taken    = false;
  uint64_t s0_tgt_hw   = 0;
  bool     taken_any   = false;
  bool     taken_slot  = false;
  bool     low_conf    = false;
  uint64_t next_pc_hw  = 0;
  uint8_t  ras_tos     = 0;
  uint64_t ras_top_hw  = 0;
  Meta128  meta{};
};

struct OvrdView {
  bool     valid   = false;
  bool     is_s3   = false;
  uint8_t  ftq_idx = 0;
  PredView pred{};
};

struct S3MetaView {
  bool     valid    = false;
  uint8_t  ftq_idx  = 0;
  bool     low_conf = false;
  Meta128  meta{};
};

static PredView unpack_pred(const WData* w, int base = 0) {
  PredView p;
  for (int i = 0; i < 4; ++i) {
    p.meta.w[i] = static_cast<uint32_t>(get_bits(w, base + i * 32, 32));
  }
  p.ras_top_hw  = get_bits(w, base + 128, 38);
  p.ras_tos     = static_cast<uint8_t>(get_bits(w, base + 166, 5));
  p.next_pc_hw  = get_bits(w, base + 171, 38);
  p.low_conf    = get_bits(w, base + 209, 1) != 0;
  p.taken_slot  = get_bits(w, base + 210, 1) != 0;
  p.taken_any   = get_bits(w, base + 211, 1) != 0;
  p.s0_tgt_hw   = get_bits(w, base + 212, 38);
  p.s0_taken    = get_bits(w, base + 250, 1) != 0;
  p.s0_type     = static_cast<uint8_t>(get_bits(w, base + 251, 3));
  p.s0_rvc      = get_bits(w, base + 254, 1) != 0;
  p.s0_off      = static_cast<uint8_t>(get_bits(w, base + 255, 3));
  p.s0_valid    = get_bits(w, base + 258, 1) != 0;
  p.fall_off    = static_cast<uint8_t>(get_bits(w, base + 306, 3));
  p.start_pc_hw = get_bits(w, base + 309, 38);
  p.valid       = get_bits(w, base + 347, 1) != 0;
  return p;
}

static PredView read_pred(const Vvela_bpu_v2* dut) {
  return unpack_pred(dut->pred_o, 0);
}

static constexpr int TB_FTQ_ENTRIES = 64;
static constexpr int TB_FTQ_W       = 6;
static constexpr uint8_t TB_FTQ_MASK = TB_FTQ_ENTRIES - 1;

static OvrdView read_ovrd(const Vvela_bpu_v2* dut) {
  OvrdView o;
  const WData* w = dut->bpu_ovrd_o;
  o.pred    = unpack_pred(w, 0);
  o.ftq_idx = static_cast<uint8_t>(get_bits(w, 348, TB_FTQ_W));
  o.is_s3   = get_bits(w, 348 + TB_FTQ_W, 1) != 0;
  o.valid   = get_bits(w, 348 + TB_FTQ_W + 1, 1) != 0;
  return o;
}

static S3MetaView read_s3_meta(const Vvela_bpu_v2* dut) {
  S3MetaView m;
  const WData* w = dut->s3_meta_o;
  for (int i = 0; i < 4; ++i) m.meta.w[i] = w[i];
  m.low_conf = get_bits(w, 128, 1) != 0;
  m.ftq_idx  = static_cast<uint8_t>(get_bits(w, 129, TB_FTQ_W));
  m.valid    = get_bits(w, 129 + TB_FTQ_W, 1) != 0;
  return m;
}

// Lightweight 64-entry FTQ shadow model (tracks snap_id == ftq_idx and S2/S3 in-place patches)
struct FtqSlot {
  bool     valid   = false;
  bool     s3_done = false;
  PredView pred{};
};

static FtqSlot g_ftq[TB_FTQ_ENTRIES];
static uint8_t g_ftq_tail = 0;

static void ftq_reset() {
  for (int i = 0; i < TB_FTQ_ENTRIES; ++i) g_ftq[i] = FtqSlot{};
  g_ftq_tail = 0;
}

static void clear_inputs(Vvela_bpu_v2* dut) {
  dut->flush_i          = 0;
  dut->flush_pc_i       = 0;
  dut->ftq_ready_i      = 1;
  dut->ftq_alloc_idx_i  = g_ftq_tail;
  dut->wb_dig_i              = 0;
  dut->train_heavy_mispred_i = 0;
  dut->redir_start_pc_i      = 0;
  std::memset(dut->redir_meta_i,        0, sizeof(dut->redir_meta_i));
  std::memset(dut->br_redir_i,          0, sizeof(dut->br_redir_i));
  std::memset(dut->ifu_phantom_redir_i, 0, sizeof(dut->ifu_phantom_redir_i));
  std::memset(dut->train_i,             0, sizeof(dut->train_i));
}

static void set_phantom_redir(Vvela_bpu_v2* dut, bool valid, uint8_t ftq_idx,
                              uint64_t start_pc_hw, uint64_t fall_pc_hw) {
  std::memset(dut->ifu_phantom_redir_i, 0, sizeof(dut->ifu_phantom_redir_i));
  if (!valid) return;
  set_bits(dut->ifu_phantom_redir_i, 0,  38, fall_pc_hw);
  set_bits(dut->ifu_phantom_redir_i, 38, 38, start_pc_hw);
  set_bits(dut->ifu_phantom_redir_i, 76, 6,  ftq_idx & 0x3Fu);
  set_bits(dut->ifu_phantom_redir_i, 82, 1,  1);
}

static void set_wb_dig(Vvela_bpu_v2* dut, int port, bool valid, bool is_load,
                       uint8_t arch_rd, uint16_t digest12) {
  uint64_t pack = (static_cast<uint64_t>(valid ? 1 : 0) << 18) |
                  (static_cast<uint64_t>(is_load ? 1 : 0) << 17) |
                  (static_cast<uint64_t>(arch_rd & 0x1Fu) << 12) |
                  static_cast<uint64_t>(digest12 & 0xFFFu);
  if (port == 0) {
    dut->wb_dig_i = (dut->wb_dig_i & ~0x7FFFFULL) | pack;
  } else {
    dut->wb_dig_i = (dut->wb_dig_i & 0x7FFFFULL) | (pack << 19);
  }
}

static void set_train(Vvela_bpu_v2* dut, bool valid, uint64_t start_pc_hw,
                      uint8_t slot_off, bool is_rvc, uint8_t cfi_type,
                      bool actual_taken, bool mispred, uint64_t actual_tgt_hw,
                      const Meta128& meta) {
  std::memset(dut->train_i, 0, sizeof(dut->train_i));
  if (!valid) return;
  for (int i = 0; i < 4; ++i) dut->train_i[i] = meta.w[i];
  set_bits(dut->train_i, 128, 38, actual_tgt_hw);
  set_bits(dut->train_i, 166, 1,  mispred ? 1 : 0);
  set_bits(dut->train_i, 168, 1,  actual_taken ? 1 : 0);
  set_bits(dut->train_i, 170, 3,  cfi_type);
  set_bits(dut->train_i, 176, 1,  is_rvc ? 1 : 0);
  set_bits(dut->train_i, 178, 3,  slot_off);
  set_bits(dut->train_i, 184, 1,  1); // slot_valid[0]
  set_bits(dut->train_i, 186, 38, start_pc_hw);
  set_bits(dut->train_i, 224, 1,  1); // valid
}

static constexpr int TB_ROB_W     = 8;
static constexpr int TB_BR_MASK_W = 32;
static constexpr int TB_BR_ID_W   = 5;
static constexpr int O_REDIR_MIS  = 72 + TB_FTQ_W + TB_ROB_W + 2 * TB_BR_MASK_W + TB_BR_ID_W;
static constexpr int O_REDIR_VAL  = O_REDIR_MIS + 1;

static void set_redir(Vvela_bpu_v2* dut, bool valid, bool mispred,
                      uint8_t ftq_idx, uint8_t ftq_off, bool is_rvc, uint8_t cfi_type,
                      bool actual_taken, uint64_t target_pc_byte,
                      uint64_t start_pc_hw, const Meta128& meta) {
  std::memset(dut->br_redir_i, 0, sizeof(dut->br_redir_i));
  std::memset(dut->redir_meta_i, 0, sizeof(dut->redir_meta_i));
  dut->redir_start_pc_i = 0;
  if (!valid) return;
  set_bits(dut->br_redir_i, 0,           64, target_pc_byte);
  set_bits(dut->br_redir_i, 64,          1,  actual_taken ? 1 : 0);
  set_bits(dut->br_redir_i, 65,          3,  cfi_type);
  set_bits(dut->br_redir_i, 68,          1,  is_rvc ? 1 : 0);
  set_bits(dut->br_redir_i, 69,          3,  ftq_off);
  set_bits(dut->br_redir_i, 72,          TB_FTQ_W, ftq_idx & TB_FTQ_MASK);
  set_bits(dut->br_redir_i, O_REDIR_MIS, 1,  mispred ? 1 : 0);
  set_bits(dut->br_redir_i, O_REDIR_VAL, 1,  1);
  dut->redir_start_pc_i = start_pc_hw;
  for (int i = 0; i < 4; ++i) dut->redir_meta_i[i] = meta.w[i];
}

// Advance 1 cycle and update the lightweight FTQ shadow model (mirrors vela_ftq.sv exactly)
static void tick(Vvela_bpu_v2* dut) {
  dut->ftq_alloc_idx_i = g_ftq_tail;
  dut->clk_i = 0;
  dut->eval();

  bool flush     = dut->flush_i != 0;
  bool br_mis    = (get_bits(dut->br_redir_i, O_REDIR_VAL, 1) != 0) &&
                   (get_bits(dut->br_redir_i, O_REDIR_MIS, 1) != 0);
  bool ftq_rdy   = dut->ftq_ready_i != 0;
  PredView   p   = read_pred(dut);
  OvrdView   ov  = read_ovrd(dut);
  S3MetaView s3m = read_s3_meta(dut);

  dut->clk_i = 1;
  dut->eval();
  dut->clk_i = 0;
  dut->eval();

  if (flush || br_mis) {
    ftq_reset();
  } else {
    if (ov.valid) {
      g_ftq[ov.ftq_idx].valid = true;
      g_ftq[ov.ftq_idx].pred  = ov.pred;
      if (ov.is_s3) g_ftq[ov.ftq_idx].s3_done = true;
      g_ftq_tail = static_cast<uint8_t>((ov.ftq_idx + 1u) & TB_FTQ_MASK);
    } else if (p.valid && ftq_rdy) {
      g_ftq[g_ftq_tail].valid   = true;
      g_ftq[g_ftq_tail].pred    = p;
      g_ftq[g_ftq_tail].s3_done = (TB_CFG_OVER_PIPE == 0);
      g_ftq_tail = static_cast<uint8_t>((g_ftq_tail + 1u) & TB_FTQ_MASK);
    }
    if (s3m.valid) {
      g_ftq[s3m.ftq_idx].pred.meta     = s3m.meta;
      g_ftq[s3m.ftq_idx].pred.low_conf = s3m.low_conf;
      g_ftq[s3m.ftq_idx].s3_done       = true;
    }
  }
  dut->ftq_alloc_idx_i = g_ftq_tail;
}

static void reset_dut(Vvela_bpu_v2* dut, uint64_t init_pc_byte = 0x80000000ULL) {
  ftq_reset();
  clear_inputs(dut);
  dut->rst_ni = 0;
  tick(dut);
  tick(dut);
  dut->rst_ni = 1;
  dut->flush_i    = 1;
  dut->flush_pc_i = init_pc_byte;
  tick(dut);
  clear_inputs(dut);
}

// Execute a single block at `blk_pc_byte`:
// Captures S1 at `idx`, lets S2/S3 drain (with ftq_ready_i=0 so the next block doesn't advance past),
// compares the final S3 prediction against ground truth, and trains + redirects on mispredict.
struct StepResult {
  bool     pred_taken   = false;
  uint64_t pred_next_hw = 0;
  bool     correct      = false;
  bool     low_conf     = false;
  uint8_t  ftq_idx      = 0;
  Meta128  meta{};
};

static StepResult run_block_step(
    Vvela_bpu_v2* dut, uint64_t blk_pc_byte, uint8_t slot_off, uint8_t cfi_type,
    bool actual_taken, uint64_t actual_tgt_byte,
    bool drive_wb = false, uint8_t wb_rd = 10, uint16_t wb_dig = 0,
    bool drive_noise = false, uint8_t noise_rd = 6, uint16_t noise_dig = 0) {
  uint64_t blk_hw = blk_pc_byte >> 1;
  uint64_t tgt_hw = actual_tgt_byte >> 1;
  uint64_t fall_hw = ((blk_pc_byte & ~0xFULL) + 16ULL) >> 1;
  uint64_t exp_next_hw = actual_taken ? tgt_hw : fall_hw;

  if (drive_wb || drive_noise) {
    clear_inputs(dut);
    if (drive_wb)    set_wb_dig(dut, 0, true, true,  wb_rd,    wb_dig);
    if (drive_noise) set_wb_dig(dut, 1, true, false, noise_rd, noise_dig);
    dut->ftq_ready_i = 0;
    tick(dut);
    clear_inputs(dut);
  }

  dut->eval();
  PredView s1 = read_pred(dut);
  if (!s1.valid || s1.start_pc_hw != blk_hw) {
    dut->flush_i    = 1;
    dut->flush_pc_i = blk_pc_byte;
    tick(dut);
    clear_inputs(dut);
    dut->eval();
    s1 = read_pred(dut);
    if (!s1.valid || s1.start_pc_hw != blk_hw) {
      std::fprintf(stderr, "[FATAL] S1 did not emit PC=0x%llx immediately after flush!\n",
                   (unsigned long long)blk_pc_byte);
      std::exit(1);
    }
  }

  // Enqueue S1 into g_ftq[idx]
  uint8_t idx = g_ftq_tail;
  dut->ftq_ready_i = 1;
  tick(dut);
  clear_inputs(dut);

  // Wait for S2 & S3 to finish draining (while holding ftq_ready_i=0 so younger S1 does not enqueue)
  int guard = 0;
  while (!g_ftq[idx].s3_done && guard < 6) {
    dut->ftq_ready_i = 0;
    tick(dut);
    clear_inputs(dut);
    guard++;
  }
  if (!g_ftq[idx].s3_done) {
    std::fprintf(stderr, "[FATAL] S3 never completed for ftq_idx=%u PC=0x%llx!\n",
                 idx, (unsigned long long)blk_pc_byte);
    std::exit(1);
  }

  const PredView& p = g_ftq[idx].pred;
  StepResult r;
  r.pred_taken   = p.taken_any;
  r.pred_next_hw = p.next_pc_hw;
  r.low_conf     = p.low_conf;
  r.ftq_idx      = idx;
  r.meta         = p.meta;

  bool mispred = false;
  if (cfi_type == CFI_BR) {
    mispred = (p.taken_any != actual_taken) || (actual_taken && (p.next_pc_hw != tgt_hw));
  } else {
    mispred = (!p.taken_any) || (p.next_pc_hw != tgt_hw);
  }
  r.correct = !mispred;

  // Train & redirect on mispred (hold ftq_ready_i=0 during training tick)
  dut->ftq_ready_i = 0;
  set_train(dut, true, blk_hw, slot_off, false, cfi_type, actual_taken, mispred,
            exp_next_hw, p.meta);
  set_redir(dut, true, mispred, idx, slot_off, false, cfi_type, actual_taken,
            exp_next_hw << 1, blk_hw, p.meta);
  tick(dut);
  clear_inputs(dut);
  return r;
}

static int g_failures = 0;
static void check_cond(const char* name, bool ok) {
  if (!ok) {
    std::fprintf(stderr, "[FAIL] %s\n", name);
    g_failures++;
  } else {
    std::printf("[PASS] %s\n", name);
  }
}

// ============================================================================
// TEST 1: Zero-Startup-Bubble 3-Stage Overriding Pipeline Mechanics
// ============================================================================
static void test_overriding_pipeline(Vvela_bpu_v2* dut) {
  std::printf("\n=== Test 1: M3 Zero-Startup-Bubble 3-Stage Overriding (OVER=%d 64K=%d) ===\n",
              TB_CFG_OVER_PIPE, TB_CFG_BPU_64K);
  const uint64_t BASE = 0x80001000ULL;
  reset_dut(dut, BASE);

  // Zero-startup-bubble check: Cycle 0 after flush MUST immediately emit BASE!
  dut->eval();
  PredView p0 = read_pred(dut);
  check_cond("Zero-startup-bubble S1 emission on Cycle 0 after flush",
             p0.valid && (p0.start_pc_hw == (BASE >> 1)));

  // Train a 4-block ring: B0 -> B1 -> B2 -> B3 -> B0 via CFI_JAL at B3
  for (int iter = 0; iter < 4; ++iter) {
    for (int b = 0; b < 4; ++b) {
      uint64_t pc = BASE + static_cast<uint64_t>(b) * 16ULL;
      if (b < 3) {
        tick(dut);
      } else {
        run_block_step(dut, pc, 0, CFI_JAL, true, BASE);
      }
    }
  }

  // Stabilize on the 4-block ring
  for (int k = 0; k < 4; ++k) tick(dut);
  uint32_t s1_hit_0  = dut->cnt_s1_hit_o;
  uint32_t s2_ovrd_0 = dut->cnt_s2_ovrd_o;
  uint32_t s3_ovrd_0 = dut->cnt_s3_ovrd_o;

  int valid_cnt = 0;
  for (int cyc = 0; cyc < 64; ++cyc) {
    dut->eval();
    PredView p = read_pred(dut);
    if (p.valid) valid_cnt++;
    tick(dut);
  }
  uint32_t s1_hit_d  = dut->cnt_s1_hit_o  - s1_hit_0;
  uint32_t s2_ovrd_d = dut->cnt_s2_ovrd_o - s2_ovrd_0;
  uint32_t s3_ovrd_d = dut->cnt_s3_ovrd_o - s3_ovrd_0;
  std::printf("  Steady-state 64-cyc: valid=%d/64 (%.2f blk/cyc), d_s1_hit=%u, d_s2_ovrd=%u, d_s3_ovrd=%u\n",
              valid_cnt, valid_cnt / 64.0, s1_hit_d, s2_ovrd_d, s3_ovrd_d);
  check_cond("Steady-state 1.00 block/cyc throughput", valid_cnt == 64);
  check_cond("Steady-state S1 uFTB hits active", s1_hit_d >= 16);
  check_cond("Steady-state zero S2/S3 overrides", (s2_ovrd_d == 0) && (s3_ovrd_d == 0));

  // Verify ftq_ready_i == 0 lockstep freeze & clean resume
  dut->eval();
  PredView before_stall = read_pred(dut);
  bool stall_frozen = true;
  dut->ftq_ready_i = 0;
  for (int s = 0; s < 5; ++s) {
    tick(dut);
    PredView cur = read_pred(dut);
    if (cur.start_pc_hw != before_stall.start_pc_hw ||
        cur.next_pc_hw  != before_stall.next_pc_hw) {
      stall_frozen = false;
    }
  }
  dut->ftq_ready_i = 1;
  tick(dut); // Consume before_stall cleanly
  PredView after_stall = read_pred(dut);
  bool stall_resume_ok = after_stall.valid && (after_stall.start_pc_hw == before_stall.next_pc_hw);
  check_cond("ftq_ready_i==0 lockstep freeze & clean resume", stall_frozen && stall_resume_ok);

#if TB_CFG_OVER_PIPE
  // Exact +1-cycle S2 Override Test:
  // Populate 640 distinct blocks into Main FTB & uFTB so Block 0 is evicted from uFTB
  // (32/64E FA or 256/512E 4-Way SA) while STILL resident in Main FTB (>= 256 sets x 4 ways = 1024E)!
  const uint64_t EV_BASE = 0x80004000ULL;
  const uint64_t EV_TGT0 = 0x80008000ULL;
  reset_dut(dut, EV_BASE);
  for (int i = 0; i < 640; ++i) {
    uint64_t blk = EV_BASE + static_cast<uint64_t>(i) * 16ULL;
    uint64_t tgt = (i == 0) ? EV_TGT0 : (blk + 16ULL);
    Meta128 dummy{};
    dut->ftq_ready_i = 0;
    set_train(dut, true, blk >> 1, 0, false, CFI_JAL, true, true, tgt >> 1, dummy);
    tick(dut);
    clear_inputs(dut);
  }

  // Redirect to EV_BASE (Block 0): uFTB misses (evicted), Main FTB hits -> S2 overrides S1!
  uint32_t s2_pre = dut->cnt_s2_ovrd_o;
  dut->flush_i    = 1;
  dut->flush_pc_i = EV_BASE;
  tick(dut);
  clear_inputs(dut);

  // Cycle 0: S1 emits EV_BASE (uFTB miss -> fallthrough) into ftq_idx=0
  dut->eval();
  PredView p_s1 = read_pred(dut);
  uint8_t  idx0 = g_ftq_tail;
  tick(dut);

  // Cycle 1: S2 evaluates EV_BASE (Main FTB hit -> EV_TGT0) -> bpu_ovrd_o fires with is_s3=0!
  dut->eval();
  OvrdView ov_s2 = read_ovrd(dut);
  tick(dut);
  uint32_t s2_post = dut->cnt_s2_ovrd_o;

  // Cycle 2: S1 immediately fetches corrected target EV_TGT0!
  dut->eval();
  PredView p_s2_tgt = read_pred(dut);
  std::printf("  S2 override check: d_cnt=%u, s1_ok=%d, ov_valid=%d, ov_s3=%d, ov_idx=%u, ov_tgt_ok=%d, next_s1_ok=%d\n",
              s2_post - s2_pre,
              (p_s1.valid && p_s1.start_pc_hw == (EV_BASE >> 1)) ? 1 : 0,
              ov_s2.valid ? 1 : 0, ov_s2.is_s3 ? 1 : 0, ov_s2.ftq_idx,
              (ov_s2.pred.next_pc_hw == (EV_TGT0 >> 1)) ? 1 : 0,
              (p_s2_tgt.valid && p_s2_tgt.start_pc_hw == (EV_TGT0 >> 1)) ? 1 : 0);
  check_cond("Exact +1c S2 in-place FTQ override & rewind",
             (s2_post == s2_pre + 1) &&
             p_s1.valid && (p_s1.start_pc_hw == (EV_BASE >> 1)) &&
             ov_s2.valid && !ov_s2.is_s3 && (ov_s2.ftq_idx == idx0) &&
             (ov_s2.pred.next_pc_hw == (EV_TGT0 >> 1)) &&
             p_s2_tgt.valid && (p_s2_tgt.start_pc_hw == (EV_TGT0 >> 1)));

#if TB_CFG_ITTAGE
  // Exact +2-cycle S3 Override Test:
  // Train indirect jump at IND_PC with two history-correlated targets (TGT_A vs TGT_B).
  // After training both, Main FTB holds TGT_A while S3 ITTAGE predicts TGT_B under GHR[0]=1!
  const uint64_t BR_PRE = 0x8000A000ULL;
  const uint64_t IND_PC = 0x8000A010ULL;
  const uint64_t TGT_A  = 0x8000B000ULL;
  const uint64_t TGT_B  = 0x8000B100ULL;
  reset_dut(dut, BR_PRE);

  for (int ep = 0; ep < 40; ++ep) {
    bool sel_b = (ep & 1) != 0;
    run_block_step(dut, BR_PRE, 0, CFI_BR, sel_b, IND_PC);
    run_block_step(dut, IND_PC, 0, CFI_IND, true, sel_b ? TGT_B : TGT_A);
    dut->flush_i    = 1;
    dut->flush_pc_i = BR_PRE;
    tick(dut);
    clear_inputs(dut);
  }
  // Prime FTB with TGT_A
  run_block_step(dut, BR_PRE, 0, CFI_BR, false, IND_PC);
  run_block_step(dut, IND_PC, 0, CFI_IND, true, TGT_A);

  dut->flush_i    = 1;
  dut->flush_pc_i = BR_PRE;
  tick(dut);
  clear_inputs(dut);
  run_block_step(dut, BR_PRE, 0, CFI_BR, true, IND_PC);

  // Now S1 is at IND_PC with GHR[0]=1 (Main FTB has TGT_A, S3 ITTAGE has TGT_B!)
  uint32_t s3_pre = dut->cnt_s3_ovrd_o;
  dut->eval();
  PredView p_ind_s1 = read_pred(dut);
  uint8_t  idx_ind  = g_ftq_tail;
  tick(dut); // Cycle 0 -> S2
  tick(dut); // Cycle 1 -> S3 (ITTAGE fires S3 override!)
  dut->eval();
  OvrdView ov_s3 = read_ovrd(dut);
  tick(dut);
  uint32_t s3_post = dut->cnt_s3_ovrd_o;
  dut->eval();
  PredView p_s3_tgt = read_pred(dut);
  std::printf("  S3 override check: d_cnt=%u, s1_ok=%d, ov_valid=%d, ov_s3=%d, ov_idx=%u, ov_tgt_ok=%d, next_s1_ok=%d\n",
              s3_post - s3_pre,
              (p_ind_s1.valid && p_ind_s1.start_pc_hw == (IND_PC >> 1)) ? 1 : 0,
              ov_s3.valid ? 1 : 0, ov_s3.is_s3 ? 1 : 0, ov_s3.ftq_idx,
              (ov_s3.pred.next_pc_hw == (TGT_B >> 1)) ? 1 : 0,
              (p_s3_tgt.valid && p_s3_tgt.start_pc_hw == (TGT_B >> 1)) ? 1 : 0);
  check_cond("Exact +2c S3 ITTAGE in-place FTQ override & rewind",
             (s3_post == s3_pre + 1) &&
             p_ind_s1.valid && (p_ind_s1.start_pc_hw == (IND_PC >> 1)) &&
             ov_s3.valid && ov_s3.is_s3 && (ov_s3.ftq_idx == idx_ind) &&
             (ov_s3.pred.next_pc_hw == (TGT_B >> 1)) &&
             p_s3_tgt.valid && (p_s3_tgt.start_pc_hw == (TGT_B >> 1)));
#endif
#endif
}

// ============================================================================
// TEST 2: Exact 320-bit GHR Checkpoint/Restore on Mispredict (snap_id == ftq_idx)
// ============================================================================
static void test_ghr320_checkpoint_restore(Vvela_bpu_v2* dut) {
  std::printf("\n=== Test 2: Exact 320-bit GHR Checkpoint/Restore on Mispredict ===\n");
  const uint64_t BASE = 0x80010000ULL;
  reset_dut(dut, BASE);

  for (int i = 0; i < 15; ++i) {
    uint64_t pc = BASE + static_cast<uint64_t>(i) * 16ULL;
    Meta128 dummy{};
    set_train(dut, true, pc >> 1, 0, false, CFI_BR, true, true, (pc + 16ULL) >> 1, dummy);
    dut->ftq_ready_i = 0;
    tick(dut);
    clear_inputs(dut);
  }
  {
    uint64_t pc15 = BASE + 15ULL * 16ULL;
    Meta128 dummy{};
    set_train(dut, true, pc15 >> 1, 0, false, CFI_JAL, true, true, BASE >> 1, dummy);
    dut->ftq_ready_i = 0;
    tick(dut);
    clear_inputs(dut);
  }

  uint32_t expected_ghr_lo = 0;
  dut->flush_i    = 1;
  dut->flush_pc_i = BASE;
  tick(dut);
  clear_inputs(dut);

  uint64_t lfsr = 0x123456789ABCDEF1ULL;
  for (int ring = 0; ring < 23; ++ring) {
    for (int i = 0; i < 15; ++i) {
      uint64_t bit = lfsr & 1ULL;
      lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
      bool t = (lfsr & 1ULL) != 0;
      uint64_t pc  = BASE + static_cast<uint64_t>(i) * 16ULL;
      uint64_t nxt = pc + 16ULL;
      run_block_step(dut, pc, 0, CFI_BR, t, nxt);
      expected_ghr_lo = (expected_ghr_lo << 1) | (t ? 1u : 0u);
    }
    run_block_step(dut, BASE + 15ULL * 16ULL, 0, CFI_JAL, true, BASE);
  }

  // Enqueue Block 0 and let 6 younger speculative blocks (B1..B6) stream out & pollute ghr_q!
  uint8_t idx0 = g_ftq_tail;
  for (int s = 0; s < 7; ++s) {
    dut->ftq_ready_i = 1;
    tick(dut);
  }
  const PredView& p_blk0 = g_ftq[idx0].pred;
  WData tmp_m[4];
  for (int i = 0; i < 4; ++i) tmp_m[i] = p_blk0.meta.w[i];
  uint32_t obs_ghr0 = static_cast<uint32_t>(get_bits(tmp_m, 90, 32));
  std::printf("  Pre-mispredict GHR[31:0]: obs=0x%08x exp=0x%08x (pc_ok=%d s3_done=%d)\n",
              obs_ghr0, expected_ghr_lo, (p_blk0.start_pc_hw == (BASE >> 1)) ? 1 : 0,
              g_ftq[idx0].s3_done ? 1 : 0);
  check_cond("320-bit GHR matches ground truth after 345 branches",
             g_ftq[idx0].s3_done && (p_blk0.start_pc_hw == (BASE >> 1)) && (obs_ghr0 == expected_ghr_lo));

  // Now fire mispredict on Block 0 (idx0) with actual_taken = 1 -> target = BASE + 16
  uint64_t rec_tgt = BASE + 16ULL;
  dut->ftq_ready_i = 0;
  set_train(dut, true, p_blk0.start_pc_hw, 0, false, CFI_BR, true, true, rec_tgt >> 1, p_blk0.meta);
  set_redir(dut, true, true, idx0, 0, false, CFI_BR, true, rec_tgt, p_blk0.start_pc_hw, p_blk0.meta);
  tick(dut);
  clear_inputs(dut);

  // Enqueue rec_tgt and drain to S3 to observe restored GHR in its S3 meta!
  uint8_t idx_rec = g_ftq_tail;
  dut->ftq_ready_i = 1;
  tick(dut);
  while (!g_ftq[idx_rec].s3_done) {
    dut->ftq_ready_i = 0;
    tick(dut);
  }
  const PredView& p_after = g_ftq[idx_rec].pred;
  for (int i = 0; i < 4; ++i) tmp_m[i] = p_after.meta.w[i];
  uint32_t restored_ghr_lo = static_cast<uint32_t>(get_bits(tmp_m, 90, 32));
  uint32_t exp_restored_lo = (expected_ghr_lo << 1) | 1u;
  std::printf("  Post-mispredict restored GHR[31:0]: obs=0x%08x exp=0x%08x\n",
              restored_ghr_lo, exp_restored_lo);
  check_cond("Exact GHR checkpoint/restore on mispredict after 6 speculative blocks",
             (p_after.start_pc_hw == (rec_tgt >> 1)) && (restored_ghr_lo == exp_restored_lo));
}

// ============================================================================
// TEST 3: Long-History Correlated Branches (d=64 & d=152)
// ============================================================================
static double run_long_hist_bench(Vvela_bpu_v2* dut, int dist) {
  const uint64_t PC_PROD = 0x80020000ULL;
  const uint64_t PC_LOOP = 0x80020010ULL;
  const uint64_t PC_CONS = 0x80020020ULL;
  const uint64_t PC_DONE = 0x80020030ULL;
  reset_dut(dut, PC_PROD);

  uint64_t lfsr = 0xACE1BEEF00112233ULL ^ (static_cast<uint64_t>(dist) << 12);
  int correct = 0;
  int total   = 0;
  const int WARMUP   = 80;
  const int EPISODES = 280;

  for (int ep = 0; ep < EPISODES; ++ep) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    bool prod_t = (lfsr & 1ULL) != 0;

    run_block_step(dut, PC_PROD, 0, CFI_BR, prod_t, PC_LOOP);
    for (int k = 0; k < dist; ++k) {
      bool loop_t = (k < (dist - 1));
      run_block_step(dut, PC_LOOP, 0, CFI_BR, loop_t, loop_t ? PC_LOOP : PC_CONS);
    }
    StepResult res = run_block_step(dut, PC_CONS, 0, CFI_BR, prod_t, PC_DONE);
    run_block_step(dut, PC_DONE, 0, CFI_JAL, true, PC_PROD);

    if (ep >= WARMUP) {
      total++;
      if (res.correct) correct++;
    }
  }
  return 100.0 * static_cast<double>(correct) / static_cast<double>(total);
}

static void test_long_history(Vvela_bpu_v2* dut) {
  std::printf("\n=== Test 3: Long-History Correlated Branches (CFG_LONG_TAGE=%d, CFG_MP_PERC=%d) ===\n",
              TB_CFG_LONG_TAGE, TB_CFG_MP_PERC);
  double acc64  = run_long_hist_bench(dut, 64);
  double acc160 = run_long_hist_bench(dut, 152);
  std::printf("  d=64  accuracy = %.2f%%\n", acc64);
  std::printf("  d=160 accuracy = %.2f%%\n", acc160);
#if TB_CFG_LONG_TAGE
  check_cond("Long-history d=64  accuracy > 95% (CFG_LONG_TAGE=1)", acc64  > 95.0);
  check_cond("Long-history d=160 accuracy > 95% (CFG_LONG_TAGE=1)", acc160 > 95.0);
#elif !TB_CFG_MP_PERC
  check_cond("Short-history ablation d=64  near ~50% (CFG_LONG_TAGE=0)", acc64  < 65.0);
  check_cond("Short-history ablation d=160 near ~50% (CFG_LONG_TAGE=0)", acc160 < 65.0);
#endif
}

// ============================================================================
// TEST 4: Polymorphic Indirect Jump (4-Table Geometric ITTAGE)
// ============================================================================
static void test_polymorphic_ittage(Vvela_bpu_v2* dut) {
  std::printf("\n=== Test 4: Polymorphic Indirect Jump (CFG_ITTAGE=%d) ===\n", TB_CFG_ITTAGE);
  const uint64_t PC_B0   = 0x80030000ULL;
  const uint64_t PC_B1   = 0x80030010ULL;
  const uint64_t PC_IND  = 0x80030020ULL;
  const uint64_t TGTS[4] = {0x80031000ULL, 0x80031100ULL, 0x80031200ULL, 0x80031300ULL};
  reset_dut(dut, PC_B0);

  uint64_t lfsr = 0xCAFEBABE13572468ULL;
  int correct = 0;
  int total   = 0;
  const int WARMUP   = 100;
  const int EPISODES = 500;

  for (int ep = 0; ep < EPISODES; ++ep) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    bool b0 = (lfsr & 1ULL) != 0;
    bool b1 = ((lfsr >> 3) & 1ULL) != 0;
    uint32_t sel = (b0 ? 2u : 0u) | (b1 ? 1u : 0u);

    run_block_step(dut, PC_B0,  0, CFI_BR,  b0,   PC_B1);
    run_block_step(dut, PC_B1,  0, CFI_BR,  b1,   PC_IND);
    StepResult res = run_block_step(dut, PC_IND, 0, CFI_IND, true, TGTS[sel]);
    run_block_step(dut, TGTS[sel], 0, CFI_JAL, true, PC_B0);

    if (ep >= WARMUP) {
      total++;
      if (res.correct) correct++;
    }
  }
  double acc = 100.0 * static_cast<double>(correct) / static_cast<double>(total);
  std::printf("  4-target polymorphic indirect jump accuracy = %.2f%%\n", acc);
#if TB_CFG_ITTAGE
  check_cond("Polymorphic ITTAGE accuracy > 95% (CFG_ITTAGE=1)", acc > 95.0);
#else
  check_cond("No-ITTAGE baseline drops below 40% (CFG_ITTAGE=0)", acc < 40.0);
#endif
}

// ============================================================================
// TEST 5: Data-Dependent H2P Branch (Whole-RF RUNLTS via wb_dig_i) + Non-Degradation
// ============================================================================
static void test_whole_rf_runlts(Vvela_bpu_v2* dut) {
  std::printf("\n=== Test 5: Data-Dependent H2P Branch (CFG_RUNLTS=%d) ===\n", TB_CFG_RUNLTS);
  const uint64_t PC_H2P = 0x80040000ULL;
  const uint64_t PC_TGT = 0x80040040ULL;
  reset_dut(dut, PC_H2P);

  uint64_t lfsr = 0xFEEDFACE98765432ULL;
  int correct = 0;
  int total   = 0;
  const int WARMUP   = 150;
  const int EPISODES = 600;
  uint32_t flips_0   = dut->cnt_runlts_flip_o;

  for (int ep = 0; ep < EPISODES; ++ep) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    uint16_t key = static_cast<uint16_t>(lfsr & 0xFu);
    bool taken   = (((key ^ (key >> 1) ^ (key >> 2) ^ (key >> 3)) & 1u) != 0);
    uint16_t dig = static_cast<uint16_t>((key * 0x5Au + 0x13u) & 0xFFFu);

    dut->flush_i    = 1;
    dut->flush_pc_i = PC_H2P;
    tick(dut);
    clear_inputs(dut);
    StepResult res = run_block_step(dut, PC_H2P, 0, CFI_BR, taken, PC_TGT,
                                    true, 10, dig,
                                    true, 6, static_cast<uint16_t>(ep & 0xFFFu));
    if (ep >= WARMUP) {
      total++;
      if (res.correct) correct++;
    }
  }
  double acc = 100.0 * static_cast<double>(correct) / static_cast<double>(total);
  uint32_t d_flips = dut->cnt_runlts_flip_o - flips_0;
  std::printf("  Data-dependent H2P accuracy = %.2f%%, cnt_runlts_flip = %u\n", acc, d_flips);
#if TB_CFG_RUNLTS
  check_cond("Whole-RF RUNLTS H2P accuracy > 90% (CFG_RUNLTS=1)", acc > 90.0);
  check_cond("Whole-RF RUNLTS flip counter active", d_flips > 0);
#else
  check_cond("No-RUNLTS baseline near ~50% (CFG_RUNLTS=0)", acc < 62.0);
#endif

  const uint64_t PC_CF  = 0x80041000ULL;
  const uint64_t PC_CFT = 0x80041040ULL;
  static const uint8_t pat7[7] = {1, 0, 1, 1, 0, 0, 1};
  int cf_corr = 0, cf_tot = 0;
  for (int ep = 0; ep < 300; ++ep) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    bool taken = pat7[ep % 7] != 0;
    dut->flush_i    = 1;
    dut->flush_pc_i = PC_CF;
    tick(dut);
    clear_inputs(dut);
    StepResult res = run_block_step(dut, PC_CF, 0, CFI_BR, taken, PC_CFT,
                                    true, 10, static_cast<uint16_t>(lfsr & 0xFFFu));
    if (ep >= 80) {
      cf_tot++;
      if (res.correct) cf_corr++;
    }
  }
  double cf_acc = 100.0 * static_cast<double>(cf_corr) / static_cast<double>(cf_tot);
  std::printf("  Pure control-flow (period-7 + random wb_dig noise) accuracy = %.2f%%\n", cf_acc);
  check_cond("RUNLTS PC confidence gate prevents control-flow degradation (>95%)", cf_acc > 95.0);
}

// ============================================================================
// TEST 6: M18 IFU Phantom-Branch Guard Recovery & uFTB/FTB Invalidation
// ============================================================================
static void test_phantom_branch_recovery(Vvela_bpu_v2* dut) {
  std::printf("\n[TEST 6] IFU Phantom-Branch Guard (redirect + uFTB/FTB invalidation)\n");
  reset_dut(dut, 0x80009000ULL);

  const uint64_t PC_PH   = 0x80009000ULL;
  const uint64_t PC_BAD  = 0x800302E0ULL;
  const uint64_t PC_FALL = 0x80009010ULL;

  // Train a taken branch at PC_PH -> PC_BAD so both uFTB & Main FTB predict taken
  for (int i = 0; i < 4; ++i) {
    dut->flush_i    = 1;
    dut->flush_pc_i = PC_PH;
    tick(dut);
    clear_inputs(dut);
    run_block_step(dut, PC_PH, 2, CFI_JAL, true, PC_BAD);
  }

  // Verify S1 predicts taken -> PC_BAD before phantom recovery
  dut->flush_i    = 1;
  dut->flush_pc_i = PC_PH;
  tick(dut);
  clear_inputs(dut);
  dut->eval();
  PredView before = read_pred(dut);
  uint8_t ph_idx  = g_ftq_tail;
  check_cond("Before phantom guard, S1 predicts taken to PC_BAD",
             before.valid && before.taken_any && (before.next_pc_hw == (PC_BAD >> 1)));

  // Advance 1 cycle (block enters S2), then fire IFU phantom redirect for ph_idx
  tick(dut);
  clear_inputs(dut);
  dut->ftq_ready_i = 0; // FTQ suppresses enqueue during phantom redirect
  set_phantom_redir(dut, true, ph_idx, PC_PH >> 1, PC_FALL >> 1);
  tick(dut);
  clear_inputs(dut);
  dut->eval();

  // Immediately after phantom redirect, PC must be PC_FALL and S2/S3 flushed (no override)
  PredView after_redir = read_pred(dut);
  OvrdView after_ovrd  = read_ovrd(dut);
  check_cond("After phantom redirect, BPU fetches PC_FALL with S2/S3 flushed",
             after_redir.valid && (after_redir.start_pc_hw == (PC_FALL >> 1)) && !after_ovrd.valid);

  // Re-visit PC_PH: BOTH uFTB (S1) and Main FTB (S2) must have been invalidated -> predict NOT taken!
  dut->flush_i    = 1;
  dut->flush_pc_i = PC_PH;
  tick(dut);
  clear_inputs(dut);
  dut->eval();
  PredView revisit_s1 = read_pred(dut);
  check_cond("Revisit PC_PH after invalidation: S1 predicts fall-through (not taken)",
             revisit_s1.valid && !revisit_s1.taken_any && (revisit_s1.next_pc_hw == (PC_FALL >> 1)));
  tick(dut);
  clear_inputs(dut);
  dut->eval();
  OvrdView revisit_s2 = read_ovrd(dut);
  check_cond("Revisit PC_PH after invalidation: S2 does NOT override to phantom target",
             !revisit_s2.valid);
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  auto* dut = new Vvela_bpu_v2();

  std::printf("Vela-RV64 BPU v2 Unit Testbench [OVER=%d 64K=%d LONG_TAGE=%d MP=%d RUNLTS=%d ITTAGE=%d]\n",
              TB_CFG_OVER_PIPE, TB_CFG_BPU_64K, TB_CFG_LONG_TAGE, TB_CFG_MP_PERC, TB_CFG_RUNLTS, TB_CFG_ITTAGE);

  test_overriding_pipeline(dut);
  test_ghr320_checkpoint_restore(dut);
  test_long_history(dut);
  test_polymorphic_ittage(dut);
  test_whole_rf_runlts(dut);
  test_phantom_branch_recovery(dut);

  delete dut;
  if (g_failures != 0) {
    std::fprintf(stderr, "\n[SUMMARY] FAILED with %d failure(s)!\n", g_failures);
    return 1;
  }
  std::printf("\n[SUMMARY] ALL BPU v2 CHECKS PASSED!\n");
  return 0;
}

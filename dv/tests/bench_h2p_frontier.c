// SPDX-License-Identifier: MIT
// Vela-RV64 Frontier BPU v2 H2P Stress Benchmark (RV64IMACBK)
//
// Targets Post-M2 Frontier Hybrid BPU v2 (TAGE-MP-RUNLTS + 4T ITTAGE):
//   1. Long-History Correlated Branches (d=64 & d=150): defeats 3-table TAGE (L<=32),
//      solved at >95% by 6-table Geometric TAGE (L={6,16,36,80,160,320}).
//   2. Data-Dependent H2P Branches (uncorrelated load-value predicates): defeats pure
//      control-flow predictors, solved by Whole-RF RUNLTS writeback-digest perspective.
//   3. History-Correlated Polymorphic Indirect Dispatch (4-target FSM via JALR):
//      defeats PC-only BTB & 1-table indirect cache, solved by 4-table Geometric ITTAGE.
//   4. Inner-Loop-Correlated (IMLI) + Nested Constant-Trip Loops + Deep RAS Calls:
//      stresses Multiperspective Perceptron (IMLI/LHT/PATH/MODHIST), 32-entry Loop, RAS.
//
// Returns 0x5555 on self-check pass, or 0xBAD1..0xBAD4 on failure.

#include <stdint.h>

// Prevent compiler from turning real conditional branches into branchless cmov/snez
static inline void keep_branch(uint64_t* v) {
  __asm__ volatile("" : "+r"(*v));
}

// ============================================================================
// 1. Long-History Correlated Branches (d~64 & d~150 -> 6-Table TAGE L=80/160/320)
// ============================================================================
__attribute__((noinline))
static int test_long_hist_correlation(void) {
  uint64_t lfsr = 0xACE1BEEF43218765ULL;
  uint64_t acc  = 0x1122334455667788ULL;
  uint64_t ref  = 0x1122334455667788ULL;
  volatile uint32_t sep64  = 56u;
  volatile uint32_t sep150 = 140u;

  // Part A: Distance ~60 correlation (outside L=32, inside L=80)
  for (uint32_t ep = 0; ep < 96u; ep++) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    uint32_t prod = (uint32_t)(lfsr & 1ULL);

    // Producer branch (50/50 unbiased)
    if (prod) {
      acc += 0x101ULL;
      keep_branch(&acc);
    } else {
      acc ^= 0x202ULL;
      keep_branch(&acc);
    }

    // Deterministic inner loop shifting `prod` past GHR bit 32 into [56..64]
    uint64_t tmp = acc;
    for (uint32_t k = 0; k < sep64; k++) {
      tmp = (tmp + 17ULL) ^ (uint64_t)k;
      keep_branch(&tmp);
    }
    acc = tmp;

    // Consumer branch 100% correlated with `prod` at distance > 56
    if (prod) {
      acc = (acc << 1) ^ 0x3333ULL;
      keep_branch(&acc);
    } else {
      acc = (acc >> 1) + 0x4444ULL;
      keep_branch(&acc);
    }

    // Mathematical mirror
    ref = prod ? (ref + 0x101ULL) : (ref ^ 0x202ULL);
    for (uint32_t k = 0; k < 56u; k++) {
      ref = (ref + 17ULL) ^ (uint64_t)k;
    }
    ref = prod ? ((ref << 1) ^ 0x3333ULL) : ((ref >> 1) + 0x4444ULL);
  }

  // Part B: Distance ~144 correlation (outside L=80, inside L=160/320)
  for (uint32_t ep = 0; ep < 48u; ep++) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    uint32_t prod = (uint32_t)((lfsr >> 3) & 1ULL);

    if (prod) {
      acc += 0x505ULL;
      keep_branch(&acc);
    } else {
      acc ^= 0x606ULL;
      keep_branch(&acc);
    }

    uint64_t tmp = acc;
    for (uint32_t k = 0; k < sep150; k++) {
      tmp = (tmp + 29ULL) ^ (uint64_t)k;
      keep_branch(&tmp);
    }
    acc = tmp;

    if (prod) {
      acc += 0x7777ULL;
      keep_branch(&acc);
    } else {
      acc ^= 0x8888ULL;
      keep_branch(&acc);
    }

    ref = prod ? (ref + 0x505ULL) : (ref ^ 0x606ULL);
    for (uint32_t k = 0; k < 140u; k++) {
      ref = (ref + 29ULL) ^ (uint64_t)k;
    }
    ref = prod ? (ref + 0x7777ULL) : (ref ^ 0x8888ULL);
  }

  return (acc == ref);
}

// ============================================================================
// 2. Data-Dependent H2P Branches (Loaded Key Table -> Whole-RF RUNLTS)
// ============================================================================
static uint64_t g_h2p_keys[256];

__attribute__((noinline))
static uint64_t h2p_classify(uint64_t key, uint64_t acc) {
  // key arrives in a0 (x10); non-linear predicate uncorrelated with control history
  uint64_t pred = ((key ^ (key >> 2) ^ (key >> 5)) & 1ULL);
  if (pred) {
    acc = (acc + key) ^ 0xA5A5A5ULL;
    keep_branch(&acc);
  } else {
    acc = (acc - key) + 0x5A5A5AULL;
    keep_branch(&acc);
  }
  return acc;
}

__attribute__((noinline))
static int test_h2p_data_dependent(void) {
  // Populate 256-entry table with 16 distinct structured tokens in pseudo-random order
  static const uint64_t tok16[16] = {
    0x0013ULL, 0x006DULL, 0x00C7ULL, 0x0121ULL,
    0x017BULL, 0x01D5ULL, 0x022FULL, 0x0289ULL,
    0x02E3ULL, 0x033DULL, 0x0397ULL, 0x03F1ULL,
    0x044BULL, 0x04A5ULL, 0x04FFULL, 0x0559ULL
  };

  uint64_t lfsr = 0xFEEDFACE12345679ULL;
  for (uint32_t i = 0; i < 256u; i++) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    g_h2p_keys[i] = tok16[lfsr & 0xFULL];
  }

  uint64_t acc = 0x0F1E2D3C4B5A6978ULL;
  uint64_t ref = 0x0F1E2D3C4B5A6978ULL;
  volatile uint64_t* ptr = g_h2p_keys;

  for (uint32_t round = 0; round < 3u; round++) {
    for (uint32_t i = 0; i < 256u; i++) {
      uint64_t k = ptr[i];
      acc = h2p_classify(k, acc);
      uint64_t p = ((k ^ (k >> 2) ^ (k >> 5)) & 1ULL);
      ref = p ? ((ref + k) ^ 0xA5A5A5ULL) : ((ref - k) + 0x5A5A5AULL);
    }
  }

  return (acc == ref);
}

// ============================================================================
// 3. History-Correlated Polymorphic Indirect Dispatch (4-Table Geometric ITTAGE)
// ============================================================================
typedef uint64_t (*fsm_fn_t)(uint64_t, uint64_t);

__attribute__((noinline))
static uint64_t fsm_h0(uint64_t a, uint64_t b) { return (a + b) ^ 0x13579BDFULL; }
__attribute__((noinline))
static uint64_t fsm_h1(uint64_t a, uint64_t b) { return (a - b) + 0x2468ACE0ULL; }
__attribute__((noinline))
static uint64_t fsm_h2(uint64_t a, uint64_t b) { return (a ^ (b << 2)) + 0x369CF258ULL; }
__attribute__((noinline))
static uint64_t fsm_h3(uint64_t a, uint64_t b) { return ((a >> 3) + b) ^ 0x48C0F369ULL; }

__attribute__((noinline))
static int test_polymorphic_ittage(void) {
  static const fsm_fn_t handlers[4] = { fsm_h0, fsm_h1, fsm_h2, fsm_h3 };
  uint64_t lfsr = 0xCAFEBABE90ABCDEFULL;
  uint64_t acc  = 0x777788889999AAAAULL;
  uint64_t ref  = 0x777788889999AAAAULL;

  for (uint32_t i = 0; i < 200u; i++) {
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);
    uint32_t b0 = (uint32_t)(lfsr & 1ULL);
    uint32_t b1 = (uint32_t)((lfsr >> 4) & 1ULL);

    // Two conditional branches directly encode the 2-bit selector into GHR!
    uint64_t tag = 0;
    if (b0) {
      tag += 2ULL;
      keep_branch(&tag);
    } else {
      tag += 0ULL;
      keep_branch(&tag);
    }
    if (b1) {
      tag += 1ULL;
      keep_branch(&tag);
    } else {
      tag += 0ULL;
      keep_branch(&tag);
    }

    fsm_fn_t fn = handlers[tag & 3ULL];
    __asm__ volatile("" : "+r"(fn));
    uint64_t arg = (uint64_t)i * 37ULL + 11ULL;
    acc = fn(acc, arg);

    uint32_t sel = (b0 << 1) | b1;
    switch (sel) {
      case 0:  ref = (ref + arg) ^ 0x13579BDFULL; break;
      case 1:  ref = (ref - arg) + 0x2468ACE0ULL; break;
      case 2:  ref = (ref ^ (arg << 2)) + 0x369CF258ULL; break;
      default: ref = ((ref >> 3) + arg) ^ 0x48C0F369ULL; break;
    }
  }

  return (acc == ref);
}

// ============================================================================
// 4. IMLI Inner-Loop-Correlated Branch + Deep Call/Return (MP-Perceptron + RAS)
// ============================================================================
__attribute__((noinline))
static uint64_t ras_nest(uint32_t depth, uint64_t x) {
  if (depth == 0u) return x ^ 0xBEEFCAFEULL;
  uint64_t y = ras_nest(depth - 1u, (x + (uint64_t)depth * 13ULL) ^ 0x55ULL);
  return (y << 1) ^ (uint64_t)depth;
}

__attribute__((noinline))
static int test_imli_and_ras(void) {
  uint64_t acc = 0x24681357ACEF0123ULL;
  uint64_t ref = 0x24681357ACEF0123ULL;
  volatile uint32_t inner_n = 16u;

  // Inner branch depends on inner loop iteration index (IMLI perspective!)
  for (uint32_t outer = 0; outer < 40u; outer++) {
    for (uint32_t j = 0; j < inner_n; j++) {
      // Taken on j in {2, 5, 6, 9, 11, 14} -> irregular pattern keyed purely by IMLI count!
      uint32_t mask = (1u << 2) | (1u << 5) | (1u << 6) | (1u << 9) | (1u << 11) | (1u << 14);
      uint32_t take = (mask >> j) & 1u;
      if (take) {
        acc += (uint64_t)(outer * 19u + j * 7u + 3u);
        keep_branch(&acc);
      } else {
        acc ^= (uint64_t)(outer * 11u + j * 5u + 1u);
        keep_branch(&acc);
      }
      ref = take ? (ref + (uint64_t)(outer * 19u + j * 7u + 3u))
                 : (ref ^ (uint64_t)(outer * 11u + j * 5u + 1u));
    }
  }
  if (acc != ref) return 0;

  // Nested RAS stress (depth 12 x 16 rounds = 192 calls/returns)
  for (uint32_t r = 0; r < 16u; r++) {
    uint64_t got = ras_nest(12u, 0x1000ULL + (uint64_t)r * 23ULL);
    uint64_t cur = 0x1000ULL + (uint64_t)r * 23ULL;
    for (uint32_t d = 12u; d > 0u; d--) {
      cur = (cur + (uint64_t)d * 13ULL) ^ 0x55ULL;
    }
    cur ^= 0xBEEFCAFEULL;
    for (uint32_t d = 1u; d <= 12u; d++) {
      cur = (cur << 1) ^ (uint64_t)d;
    }
    if (got != cur) return 0;
  }
  return 1;
}

int main(void) {
  if (!test_long_hist_correlation()) return 0xBAD1;
  if (!test_h2p_data_dependent())    return 0xBAD2;
  if (!test_polymorphic_ittage())    return 0xBAD3;
  if (!test_imli_and_ras())          return 0xBAD4;
  return 0x5555;
}

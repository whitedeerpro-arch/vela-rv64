// SPDX-License-Identifier: MIT
// Vela-RV64 Control-Flow & Branch Predictor Stress Benchmark (RV64IMACBK)
//
// Targets Frontend BPU microarchitecture (~25k-35k instructions):
//   1. Correlated nested branches (history-dependent & period-11 patterns that fool
//      PC-only bimodal predictors while TAGE with GHR achieves near-100% accuracy)
//   2. Short & medium constant-trip loops (trip counts 7, 13, 19 -> Loop Predictor)
//   3. History-correlated function-pointer dispatch table (indirect JALR -> ITTAGE)
//      + bounded recursive call/return tree (depth <= 12 -> RAS checkpoint/restore)
//
// Returns 0x5555 on self-check pass, or 0xBAD1..0xBAD3 on failure.

#include <stdint.h>

// Force compiler to keep real conditional branches rather than cmov/snez tricks
static inline void keep_branch(uint64_t* v) {
  __asm__ volatile("" : "+r"(*v));
}

// ============================================================================
// 1. Correlated Nested Branches (GHR / TAGE Stress)
// ============================================================================
__attribute__((noinline))
static int test_correlated_branches(void) {
  static const uint8_t pat11[11] = {1, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0};

  uint64_t lfsr = 0xACE1BEEF12345678ULL;
  uint64_t acc  = 0x13579BDF2468ACE0ULL;
  uint64_t ref  = 0x13579BDF2468ACE0ULL;
  uint32_t prev_a = 0;
  uint32_t p_idx  = 0;

  for (uint32_t i = 0; i < 200; i++) {
    // 64-bit Galois LFSR step (50/50 unbiased bits -> PC-only bimodal gets ~50%)
    uint64_t bit = lfsr & 1ULL;
    lfsr = (lfsr >> 1) ^ (bit ? 0xD800000000000000ULL : 0ULL);

    uint32_t a = (uint32_t)(lfsr & 1ULL);
    uint32_t b = (uint32_t)((lfsr >> 5) & 1ULL);
    uint32_t c = a ^ b;
    uint32_t d = (prev_a == b) ? 1u : 0u;
    uint32_t p = pat11[p_idx];

    // Branch 1 & 2: independent 50/50 branches populating GHR
    if (a) {
      acc += 0x1111ULL;
      keep_branch(&acc);
    } else {
      acc ^= 0x2222ULL;
      keep_branch(&acc);
    }

    if (b) {
      acc += 0x3333ULL;
      keep_branch(&acc);
    } else {
      acc -= 0x4444ULL;
      keep_branch(&acc);
    }

    // Branch 3: perfectly correlated with (Branch 1 ^ Branch 2) via GHR!
    if (c) {
      acc = (acc << 1) ^ 0x5555ULL;
      keep_branch(&acc);
    } else {
      acc = (acc >> 1) + 0x6666ULL;
      keep_branch(&acc);
    }

    // Branch 4: correlated with previous iteration's `a` and current `b`
    if (d) {
      acc += (uint64_t)i * 7ULL;
      keep_branch(&acc);
    } else {
      acc ^= (uint64_t)i * 13ULL;
      keep_branch(&acc);
    }

    // Branch 5: period-11 repeating pattern (fools bimodal, learned by TAGE)
    if (p) {
      acc += 0x9E37ULL;
      keep_branch(&acc);
    } else {
      acc ^= 0x7F4AULL;
      keep_branch(&acc);
    }

    // Branchless-style mathematical mirror for independent self-check
    ref = a ? (ref + 0x1111ULL) : (ref ^ 0x2222ULL);
    ref = b ? (ref + 0x3333ULL) : (ref - 0x4444ULL);
    ref = c ? ((ref << 1) ^ 0x5555ULL) : ((ref >> 1) + 0x6666ULL);
    ref = d ? (ref + (uint64_t)i * 7ULL) : (ref ^ (uint64_t)i * 13ULL);
    ref = p ? (ref + 0x9E37ULL) : (ref ^ 0x7F4AULL);

    prev_a = a;
    p_idx++;
    if (p_idx == 11u) p_idx = 0;
  }

  return (acc == ref);
}

// ============================================================================
// 2. Constant-Trip Short & Medium Loops (Trip Counts 7, 13, 19 -> Loop Predictor)
// ============================================================================
__attribute__((noinline))
static uint64_t run_const_trip(uint64_t seed, uint32_t trips) {
  uint64_t x = seed;
  // Prevent full unrolling so the exact constant-trip loop branch executes
  for (uint32_t k = 0; k < trips; k++) {
    x = (x + 0x12345ULL) ^ (x >> 3) ^ (uint64_t)k;
    keep_branch(&x);
  }
  return x;
}

__attribute__((noinline))
static int test_loop_predictor(void) {
  uint64_t s7 = 1, s13 = 3, s19 = 5;
  volatile uint32_t t7 = 7, t13 = 13, t19 = 19;

  for (uint32_t outer = 0; outer < 20; outer++) {
    // Three distinct PCs with constant trip counts 7, 13, 19
    uint64_t a = s7;
    for (uint32_t k = 0; k < t7; k++) {
      a = (a + 0x12345ULL) ^ (a >> 3) ^ (uint64_t)k;
      keep_branch(&a);
    }
    s7 = a;

    uint64_t b = s13;
    for (uint32_t k = 0; k < t13; k++) {
      b = (b + 0x12345ULL) ^ (b >> 3) ^ (uint64_t)k;
      keep_branch(&b);
    }
    s13 = b;

    uint64_t c = s19;
    for (uint32_t k = 0; k < t19; k++) {
      c = (c + 0x12345ULL) ^ (c >> 3) ^ (uint64_t)k;
      keep_branch(&c);
    }
    s19 = c;
  }

  // Independent check using the shared helper
  uint64_t r7 = 1, r13 = 3, r19 = 5;
  for (uint32_t outer = 0; outer < 20; outer++) {
    r7  = run_const_trip(r7,  7);
    r13 = run_const_trip(r13, 13);
    r19 = run_const_trip(r19, 19);
  }

  return (s7 == r7) && (s13 == r13) && (s19 == r19);
}

// ============================================================================
// 3. Indirect JALR Dispatch Table (ITTAGE) + Recursive Call/Return (RAS)
// ============================================================================
typedef uint64_t (*dispatch_fn_t)(uint64_t, uint64_t);

__attribute__((noinline))
static uint64_t fn_op0(uint64_t a, uint64_t b) { return (a + b) ^ 0x11111111ULL; }
__attribute__((noinline))
static uint64_t fn_op1(uint64_t a, uint64_t b) { return (a - b) + 0x22222222ULL; }
__attribute__((noinline))
static uint64_t fn_op2(uint64_t a, uint64_t b) { return (a ^ (b << 3)) + 0x33333333ULL; }
__attribute__((noinline))
static uint64_t fn_op3(uint64_t a, uint64_t b) { return ((a >> 2) + b) ^ 0x44444444ULL; }

// Bounded binary-like recursive tree (depth <= 10 -> stresses RAS push/pop & recovery)
__attribute__((noinline))
static uint64_t ras_recurse(uint32_t depth, uint64_t val) {
  if (depth == 0) {
    return val ^ 0x5A5A5A5AULL;
  }
  uint64_t x = val + (uint64_t)depth * 17ULL;
  if ((x & 3ULL) == 0ULL) {
    x = ras_recurse(depth - 1, x ^ 0x101ULL);
  } else {
    x = ras_recurse(depth - 1, x + 0x203ULL);
  }
  // Extra branch on return path to trigger RAS checkpoint/restore on mispredicts
  if ((x ^ depth) & 1ULL) {
    x += 0x37ULL;
    keep_branch(&x);
  } else {
    x ^= 0x73ULL;
    keep_branch(&x);
  }
  return x;
}

__attribute__((noinline))
static int test_indirect_and_ras(void) {
  static const dispatch_fn_t table[4] = { fn_op0, fn_op1, fn_op2, fn_op3 };
  // Period-7 indirect target sequence: PC-only BTB misses every time, ITTAGE learns!
  static const uint8_t seq7[7] = { 0, 2, 1, 3, 0, 3, 2 };

  uint64_t acc = 0x0123456789ABCDEFULL;
  uint64_t ref = 0x0123456789ABCDEFULL;
  uint32_t idx = 0;

  for (uint32_t i = 0; i < 140; i++) {
    uint8_t sel = seq7[idx];
    // Indirect JALR through function pointer table
    dispatch_fn_t fp = table[sel];
    __asm__ volatile("" : "+r"(fp));
    acc = fp(acc, (uint64_t)i * 29ULL + 7ULL);

    // Direct switch mirror for independent verification
    uint64_t arg = (uint64_t)i * 29ULL + 7ULL;
    switch (sel) {
      case 0: ref = (ref + arg) ^ 0x11111111ULL; break;
      case 1: ref = (ref - arg) + 0x22222222ULL; break;
      case 2: ref = (ref ^ (arg << 3)) + 0x33333333ULL; break;
      default:ref = ((ref >> 2) + arg) ^ 0x44444444ULL; break;
    }

    idx++;
    if (idx == 7u) idx = 0;
  }
  if (acc != ref) return 0;

  // Deep call/return recursion (depth 10 x 24 calls = 240 nested calls/returns)
  uint64_t r_acc = 0;
  for (uint32_t k = 0; k < 24; k++) {
    uint64_t r1 = ras_recurse(10, 0x1000ULL + (uint64_t)k * 31ULL);
    // Iterative mirror of ras_recurse to prove exactness
    uint64_t st_x[11];
    uint64_t cur = 0x1000ULL + (uint64_t)k * 31ULL;
    for (uint32_t d = 10; d > 0; d--) {
      uint64_t nx = cur + (uint64_t)d * 17ULL;
      st_x[d] = nx;
      cur = ((nx & 3ULL) == 0ULL) ? (nx ^ 0x101ULL) : (nx + 0x203ULL);
    }
    uint64_t rv = cur ^ 0x5A5A5A5AULL;
    for (uint32_t d = 1; d <= 10; d++) {
      (void)st_x[d];
      rv = ((rv ^ d) & 1ULL) ? (rv + 0x37ULL) : (rv ^ 0x73ULL);
    }
    if (r1 != rv) return 0;
    r_acc ^= r1;
  }

  return (r_acc != 0);
}

int main(void) {
  if (!test_correlated_branches()) return 0xBAD1;
  if (!test_loop_predictor())      return 0xBAD2;
  if (!test_indirect_and_ras())    return 0xBAD3;
  return 0x5555;
}

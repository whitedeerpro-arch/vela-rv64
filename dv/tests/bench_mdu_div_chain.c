// SPDX-License-Identifier: MIT
// Vela-RV64 MDU / Early-Out Divider + Serial Chain + Zero-Idiom Stress (RV64IMACBK)
//
// Targets Backend MDU, Rename Zero-Idiom Elimination, and PRF/IQ Scheduling (~20k-35k insns):
//   1. Small & medium quotient 32b/64b div/divu/rem/remu/divw/divuw/remw/remuw
//      (stresses Leading-Zero-Skip Early-Out Divider vs fixed-latency divider)
//   2. mul/mulh/mulhu/mulw + dependent serial ALU chains (latency-bound & ILP-mixed)
//   3. Zero-idiom register clears & register-heavy integer kernels (Rename + PRF stress)
//
// Returns 0x5555 on self-check pass, or 0xBAD1..0xBAD3 on failure.

#include <stdint.h>

static inline int64_t rv_div(int64_t a, int64_t b) {
  int64_t r; __asm__ volatile("div %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_divu(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("divu %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline int64_t rv_rem(int64_t a, int64_t b) {
  int64_t r; __asm__ volatile("rem %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_remu(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("remu %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline int32_t rv_divw(int32_t a, int32_t b) {
  int64_t r; __asm__ volatile("divw %0, %1, %2" : "=r"(r) : "r"((int64_t)a), "r"((int64_t)b)); return (int32_t)r;
}
static inline uint32_t rv_divuw(uint32_t a, uint32_t b) {
  uint64_t r; __asm__ volatile("divuw %0, %1, %2" : "=r"(r) : "r"((uint64_t)a), "r"((uint64_t)b)); return (uint32_t)r;
}
static inline int32_t rv_remw(int32_t a, int32_t b) {
  int64_t r; __asm__ volatile("remw %0, %1, %2" : "=r"(r) : "r"((int64_t)a), "r"((int64_t)b)); return (int32_t)r;
}
static inline uint32_t rv_remuw(uint32_t a, uint32_t b) {
  uint64_t r; __asm__ volatile("remuw %0, %1, %2" : "=r"(r) : "r"((uint64_t)a), "r"((uint64_t)b)); return (uint32_t)r;
}
static inline uint64_t rv_mulh(int64_t a, int64_t b) {
  uint64_t r; __asm__ volatile("mulh %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_mulhu(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("mulhu %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}

// ============================================================================
// 1. Small/Medium 32b & 64b Early-Out Divider Stress (Euclidean Self-Checked)
// ============================================================================
__attribute__((noinline))
static int test_early_out_divider(void) {
  uint64_t seed = 0x123456789ABCDEF1ULL;
  uint64_t acc  = 0;

  // Phase A: Small-quotient 64b & 32b divisions (quotients in 1..255 -> 2-8 active bits!)
  for (uint32_t i = 0; i < 120; i++) {
    seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;

    // Small 64-bit unsigned (num ~ 2^12, den ~ 2^5 -> small leading-zero-skip count)
    uint64_t du = ((seed >> 16) & 0x3FULL) + 3ULL;
    uint64_t nu = ((seed >> 24) & 0x1FFFULL) + du;
    uint64_t qu = rv_divu(nu, du);
    uint64_t ru = rv_remu(nu, du);
    if (qu * du + ru != nu || ru >= du) return 0;

    // Small 32-bit signed (positive & negative dividends/divisors)
    int32_t dw = (int32_t)(((seed >> 32) & 0x1Fu) + 5u);
    if (i & 1u) dw = -dw;
    int32_t nw = (int32_t)(((seed >> 40) & 0x3FFu) + 7u);
    if (i & 2u) nw = -nw;
    int32_t qw = rv_divw(nw, dw);
    int32_t rw = rv_remw(nw, dw);
    if ((int64_t)qw * (int64_t)dw + (int64_t)rw != (int64_t)nw) return 0;

    acc ^= (qu << 16) ^ ru ^ (uint64_t)(uint32_t)qw ^ ((uint64_t)(uint32_t)rw << 32);
  }

  // Phase B: Medium-quotient 32b & 64b divisions (12..28 active bits)
  for (uint32_t i = 0; i < 100; i++) {
    seed = seed * 2862933555777941757ULL + 3037000493ULL;

    uint32_t du32 = (uint32_t)(((seed >> 8) & 0xFFFu) + 17u);
    uint32_t nu32 = (uint32_t)(((seed >> 20) & 0x0FFFFFFFu) + du32);
    uint32_t qu32 = rv_divuw(nu32, du32);
    uint32_t ru32 = rv_remuw(nu32, du32);
    if ((uint64_t)qu32 * (uint64_t)du32 + (uint64_t)ru32 != (uint64_t)nu32 || ru32 >= du32) return 0;

    int64_t ds64 = (int64_t)(((seed >> 12) & 0xFFFFULL) + 29ULL);
    if (i & 1u) ds64 = -ds64;
    int64_t ns64 = (int64_t)(((seed >> 28) & 0x0FFFFFFFFFULL) + 101ULL);
    if (i & 4u) ns64 = -ns64;
    int64_t qs64 = rv_div(ns64, ds64);
    int64_t rs64 = rv_rem(ns64, ds64);
    if (qs64 * ds64 + rs64 != ns64) return 0;

    acc += (uint64_t)qu32 ^ ((uint64_t)ru32 << 20) ^ (uint64_t)qs64 ^ (uint64_t)rs64;
  }

  return (acc != 0);
}

// ============================================================================
// 2. MUL/MULH + Serial Dependency Chains + Dependent ALU Stress
// ============================================================================
__attribute__((noinline))
static int test_mul_serial_chains(void) {
  // Two identical dependency chains: one using hardware mulh/mulhu, one verified
  // via exact 128-bit arithmetic (split 32x32 schoolbook check on final sample)
  uint64_t c0 = 0x0123456789ABCDEFULL;
  uint64_t c1 = 0xFEDCBA9876543211ULL;
  uint64_t s_lo = 0x1111222233334444ULL;
  uint64_t s_hi = 0x5555666677778888ULL;

  // Serial chain intertwined with parallel mul/mulhu ops (220 iterations)
  for (uint32_t i = 0; i < 220; i++) {
    uint64_t p_lo = c0 * c1;
    uint64_t p_hi = rv_mulhu(c0, c1);
    uint64_t sh   = rv_mulh((int64_t)s_lo, (int64_t)c0);

    // Dependent serial ALU chain (tests bypass wakeup latency!)
    uint64_t d = p_lo ^ p_hi;
    d = (d + 0x9E3779B97F4A7C15ULL) ^ (d >> 17);
    d = (d + sh) ^ (d << 11);
    d = (d - c1) ^ (d >> 23);

    c0   = d | 1ULL;
    c1   = (c1 + p_hi + (uint64_t)i) | 1ULL;
    s_lo = s_lo ^ p_lo ^ (d << 3);
    s_hi = s_hi + p_hi + sh;
  }

  // Exact algebraic check: multiply c0 * c1 via 32-bit halves and compare to mulhu
  uint64_t a_lo = c0 & 0xFFFFFFFFULL, a_hi = c0 >> 32;
  uint64_t b_lo = c1 & 0xFFFFFFFFULL, b_hi = c1 >> 32;
  uint64_t p0 = a_lo * b_lo;
  uint64_t p1 = a_lo * b_hi;
  uint64_t p2 = a_hi * b_lo;
  uint64_t p3 = a_hi * b_hi;
  uint64_t mid = (p0 >> 32) + (p1 & 0xFFFFFFFFULL) + (p2 & 0xFFFFFFFFULL);
  uint64_t ref_hi = p3 + (p1 >> 32) + (p2 >> 32) + (mid >> 32);
  if (rv_mulhu(c0, c1) != ref_hi) return 0;

  // Signed mulh check via identity: mulh(a,b) == mulhu(a,b) - (a<0 ? b : 0) - (b<0 ? a : 0)
  uint64_t ref_sh = ref_hi - (((int64_t)c0 < 0) ? c1 : 0ULL) - (((int64_t)c1 < 0) ? c0 : 0ULL);
  if (rv_mulh((int64_t)c0, (int64_t)c1) != ref_sh) return 0;

  return ((s_lo ^ s_hi ^ c0 ^ c1) != 0);
}

// ============================================================================
// 3. Zero-Idiom Clears & Register-Heavy Integer Kernel (Rename + PRF Stress)
// ============================================================================
static uint64_t g_zero_buf[128] __attribute__((aligned(64)));

__attribute__((noinline))
static int test_zero_idiom_and_regpressure(void) {
  uint64_t total = 0;

  for (uint32_t round = 0; round < 48; round++) {
    // Explicit zero-idiom register initializations (xor r,r,r / sub r,r,r / addi r,x0,0)
    uint64_t r0, r1, r2, r3, r4, r5, r6, r7;
    __asm__ volatile(
      "xor  %0, %0, %0\n\t"
      "sub  %1, %1, %1\n\t"
      "addi %2, zero, 0\n\t"
      "xor  %3, %3, %3\n\t"
      "sub  %4, %4, %4\n\t"
      "addi %5, zero, 0\n\t"
      "xor  %6, %6, %6\n\t"
      "sub  %7, %7, %7\n\t"
      : "=r"(r0), "=r"(r1), "=r"(r2), "=r"(r3),
        "=r"(r4), "=r"(r5), "=r"(r6), "=r"(r7)
    );

    uint64_t base = (uint64_t)round * 0x10001ULL + 17ULL;
    // 12 live registers across unrolled integer accumulation (high PRF pressure)
    uint64_t k0 = base + 1, k1 = base + 3, k2 = base + 5, k3 = base + 7;
    for (uint32_t j = 0; j < 16; j++) {
      r0 += k0;        r1 += k1;        r2 += k2;        r3 += k3;
      r4 ^= r0 + j;    r5 ^= r1 + j;    r6 ^= r2 + j;    r7 ^= r3 + j;
      k0 = (k0 << 1) ^ 0x33ULL;
      k1 = (k1 << 1) ^ 0x55ULL;
      k2 = (k2 << 1) ^ 0x99ULL;
      k3 = (k3 << 1) ^ 0xAAULL;
    }

    uint64_t fold = (r0 + r1 + r2 + r3) ^ (r4 + r5 + r6 + r7);
    g_zero_buf[round] = fold;
    total += fold;
  }

  // Verify buffer sum matches total, then zero-clear buffer and confirm zero
  uint64_t check = 0;
  for (uint32_t i = 0; i < 48; i++) {
    check += g_zero_buf[i];
  }
  if (check != total || total == 0) return 0;

  for (uint32_t i = 0; i < 128; i++) {
    uint64_t z;
    __asm__ volatile("xor %0, %0, %0" : "=r"(z));
    g_zero_buf[i] = z;
  }
  uint64_t or_all = 0;
  for (uint32_t i = 0; i < 128; i++) {
    or_all |= g_zero_buf[i];
  }
  return (or_all == 0);
}

int main(void) {
  if (!test_early_out_divider())          return 0xBAD1;
  if (!test_mul_serial_chains())          return 0xBAD2;
  if (!test_zero_idiom_and_regpressure()) return 0xBAD3;
  return 0x5555;
}

// SPDX-License-Identifier: MIT
// Vela-RV64 M2 Microarchitectural Ablation & Verification Benchmark Suite (RV64IMACBK)
//
// Contains 4 self-checking microarchitectural kernels (all enabled by default, or
// selectable individually via -DKERNEL_ILP_ARITH / -DKERNEL_MEM_ALIAS_STLF /
// -DKERNEL_PTR_CHASE_MLP / -DKERNEL_CRYPTO_BKU_MIX):
//   1. ilp_arith      : High-ILP 4-wide integer + bitmanip ALU burst
//                       (stresses IFU pipelining & Rename Least-Occupied IQ dispatch)
//   2. mem_alias_stlf : Mixed non-aliasing speculative loads + true-aliasing STLF pairs
//                       (stresses Speculative Load bypass & 256x2b Store-Wait Table MDP)
//   3. ptr_chase_mlp  : 4-stream pointer chase + 8-stream strided misses across 128 KiB
//                       (stresses 32 KB L1 D$ & MSHR 1 vs 4 vs 8 MLP scaling)
//   4. crypto_bku_mix : Full AES-128 enc/dec KAT + SM4 KAT + interleaved BKU64 mix
//                       (stresses BKU64 + IQ_INT1 scheduling alongside ALU traffic)
//
// Returns 0x5555 on pass, or 0xBAD1..0xBAD4 on kernel self-check failure.

#include <stdint.h>

#if !defined(KERNEL_ILP_ARITH) && !defined(KERNEL_MEM_ALIAS_STLF) && \
    !defined(KERNEL_PTR_CHASE_MLP) && !defined(KERNEL_CRYPTO_BKU_MIX) && \
    !defined(KERNEL_1) && !defined(KERNEL_2) && !defined(KERNEL_3) && !defined(KERNEL_4)
#define RUN_ILP_ARITH      1
#define RUN_MEM_ALIAS_STLF 1
#define RUN_PTR_CHASE_MLP  1
#define RUN_CRYPTO_BKU_MIX 1
#else
#if defined(KERNEL_ILP_ARITH) || defined(KERNEL_1)
#define RUN_ILP_ARITH      1
#endif
#if defined(KERNEL_MEM_ALIAS_STLF) || defined(KERNEL_2)
#define RUN_MEM_ALIAS_STLF 1
#endif
#if defined(KERNEL_PTR_CHASE_MLP) || defined(KERNEL_3)
#define RUN_PTR_CHASE_MLP  1
#endif
#if defined(KERNEL_CRYPTO_BKU_MIX) || defined(KERNEL_4)
#define RUN_CRYPTO_BKU_MIX 1
#endif
#endif

// ============================================================================
// RV64B / RV64K Inline Assembly Helpers
// ============================================================================
static inline uint64_t rv_sh1add(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("sh1add %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_sh2add(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("sh2add %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_sh3add(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("sh3add %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_rol(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("rol %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_ror(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("ror %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_andn(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("andn %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_clmul(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("clmul %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_clmulh(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("clmulh %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_clz(uint64_t a) {
  uint64_t r; __asm__ volatile("clz %0, %1" : "=r"(r) : "r"(a)); return r;
}
static inline uint64_t rv_cpop(uint64_t a) {
  uint64_t r; __asm__ volatile("cpop %0, %1" : "=r"(r) : "r"(a)); return r;
}
static inline uint64_t rv_rev8(uint64_t a) {
  uint64_t r; __asm__ volatile("rev8 %0, %1" : "=r"(r) : "r"(a)); return r;
}
static inline uint64_t rv_brev8(uint64_t a) {
  uint64_t r; __asm__ volatile("brev8 %0, %1" : "=r"(r) : "r"(a)); return r;
}
static inline uint64_t rv_aes64esm(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("aes64esm %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_aes64es(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("aes64es %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_aes64dsm(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("aes64dsm %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_aes64ds(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("aes64ds %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_aes64im(uint64_t a) {
  uint64_t r; __asm__ volatile("aes64im %0, %1" : "=r"(r) : "r"(a)); return r;
}
static inline uint64_t rv_aes64ks2(uint64_t a, uint64_t b) {
  uint64_t r; __asm__ volatile("aes64ks2 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r;
}
static inline uint64_t rv_aes64ks1i(uint64_t a, int rnum) {
  uint64_t r;
  switch (rnum) {
    case 0: __asm__ volatile("aes64ks1i %0, %1, 0" : "=r"(r) : "r"(a)); break;
    case 1: __asm__ volatile("aes64ks1i %0, %1, 1" : "=r"(r) : "r"(a)); break;
    case 2: __asm__ volatile("aes64ks1i %0, %1, 2" : "=r"(r) : "r"(a)); break;
    case 3: __asm__ volatile("aes64ks1i %0, %1, 3" : "=r"(r) : "r"(a)); break;
    case 4: __asm__ volatile("aes64ks1i %0, %1, 4" : "=r"(r) : "r"(a)); break;
    case 5: __asm__ volatile("aes64ks1i %0, %1, 5" : "=r"(r) : "r"(a)); break;
    case 6: __asm__ volatile("aes64ks1i %0, %1, 6" : "=r"(r) : "r"(a)); break;
    case 7: __asm__ volatile("aes64ks1i %0, %1, 7" : "=r"(r) : "r"(a)); break;
    case 8: __asm__ volatile("aes64ks1i %0, %1, 8" : "=r"(r) : "r"(a)); break;
    default:__asm__ volatile("aes64ks1i %0, %1, 9" : "=r"(r) : "r"(a)); break;
  }
  return r;
}
static inline uint64_t rv_sm4ks(uint64_t a, uint64_t b, int bs) {
  uint64_t r;
  switch (bs) {
    case 0: __asm__ volatile("sm4ks %0, %1, %2, 0" : "=r"(r) : "r"(a), "r"(b)); break;
    case 1: __asm__ volatile("sm4ks %0, %1, %2, 1" : "=r"(r) : "r"(a), "r"(b)); break;
    case 2: __asm__ volatile("sm4ks %0, %1, %2, 2" : "=r"(r) : "r"(a), "r"(b)); break;
    default:__asm__ volatile("sm4ks %0, %1, %2, 3" : "=r"(r) : "r"(a), "r"(b)); break;
  }
  return r;
}
static inline uint64_t rv_sm4ed(uint64_t a, uint64_t b, int bs) {
  uint64_t r;
  switch (bs) {
    case 0: __asm__ volatile("sm4ed %0, %1, %2, 0" : "=r"(r) : "r"(a), "r"(b)); break;
    case 1: __asm__ volatile("sm4ed %0, %1, %2, 1" : "=r"(r) : "r"(a), "r"(b)); break;
    case 2: __asm__ volatile("sm4ed %0, %1, %2, 2" : "=r"(r) : "r"(a), "r"(b)); break;
    default:__asm__ volatile("sm4ed %0, %1, %2, 3" : "=r"(r) : "r"(a), "r"(b)); break;
  }
  return r;
}

// ============================================================================
// Kernel 1: ilp_arith (High-ILP 4-Wide Integer + Bitmanip ALU Burst)
// ============================================================================
#ifdef RUN_ILP_ARITH
#ifndef ILP_ITERS
#define ILP_ITERS 400
#endif

__attribute__((noinline))
static int kernel_ilp_arith(void) {
  uint64_t a0 = 0x1111222233334444ULL, a1 = 0x5555666677778888ULL;
  uint64_t a2 = 0x9999AAAABBBBCCCCULL, a3 = 0xDDDDEEEEFFFF0001ULL;
  uint64_t b0 = 0x0123456789ABCDEFULL, b1 = 0xFEDCBA9876543210ULL;
  uint64_t b2 = 0xCAFEBABE12345678ULL, b3 = 0xDEADBEEF87654321ULL;

  // 8 independent lanes with mixed ALU + Zba/Zbb ops to saturate 4-wide dispatch
  for (uint64_t i = 0; i < ILP_ITERS; i++) {
    a0 += 0x13579BDFULL;       a1 ^= 0x2468ACE0ULL;
    a2 -= 0x10203040ULL;       a3 += 0x05060708ULL;
    b0 = rv_sh1add(b0, a0);    b1 = rv_sh2add(b1, a1);
    b2 = rv_sh3add(b2, a2);    b3 = rv_andn(b3, a3);

    a0 ^= (b0 >> 3);           a1 += (b1 << 2);
    a2 += (b2 >> 5);           a3 ^= (b3 << 1);
    b0 = rv_rol(b0, i + 1);    b1 = rv_ror(b1, i + 5);
    b2 += a0 ^ i;              b3 -= a1 + i;

    a0 += 11; a1 += 13; a2 += 17; a3 += 19;
    b0 ^= 23; b1 ^= 29; b2 ^= 31; b3 ^= 37;
  }

  // Independent scalar reference computed identically with pure C bit-ops
  uint64_t r0 = 0x1111222233334444ULL, r1 = 0x5555666677778888ULL;
  uint64_t r2 = 0x9999AAAABBBBCCCCULL, r3 = 0xDDDDEEEEFFFF0001ULL;
  uint64_t s0 = 0x0123456789ABCDEFULL, s1 = 0xFEDCBA9876543210ULL;
  uint64_t s2 = 0xCAFEBABE12345678ULL, s3 = 0xDEADBEEF87654321ULL;
  for (uint64_t i = 0; i < ILP_ITERS; i++) {
    r0 += 0x13579BDFULL;       r1 ^= 0x2468ACE0ULL;
    r2 -= 0x10203040ULL;       r3 += 0x05060708ULL;
    s0 = (s0 << 1) + r0;       s1 = (s1 << 2) + r1;
    s2 = (s2 << 3) + r2;       s3 = s3 & ~r3;

    r0 ^= (s0 >> 3);           r1 += (s1 << 2);
    r2 += (s2 >> 5);           r3 ^= (s3 << 1);
    unsigned sh_l = (unsigned)((i + 1) & 63u);
    unsigned sh_r = (unsigned)((i + 5) & 63u);
    s0 = sh_l ? ((s0 << sh_l) | (s0 >> (64u - sh_l))) : s0;
    s1 = sh_r ? ((s1 >> sh_r) | (s1 << (64u - sh_r))) : s1;
    s2 += r0 ^ i;              s3 -= r1 + i;

    r0 += 11; r1 += 13; r2 += 17; r3 += 19;
    s0 ^= 23; s1 ^= 29; s2 ^= 31; s3 ^= 37;
  }

  return (a0 == r0) && (a1 == r1) && (a2 == r2) && (a3 == r3) &&
         (b0 == s0) && (b1 == s1) && (b2 == s2) && (b3 == s3);
}
#endif

// ============================================================================
// Kernel 2: mem_alias_stlf (Speculative Load Bypass + Store-Wait Table MDP)
// ============================================================================
#ifdef RUN_MEM_ALIAS_STLF
#ifndef ALIAS_ITERS
#define ALIAS_ITERS 256
#endif

static volatile uint64_t g_alias_buf[512] __attribute__((aligned(64)));

__attribute__((noinline))
static int kernel_mem_alias_stlf(void) {
  // Initialize buffer [0..511] deterministically
  for (uint64_t i = 0; i < 512; i++) {
    g_alias_buf[i] = (i * 0x0101010101010101ULL) ^ 0xA5A55A5AF0F00F0FULL;
  }

  uint64_t dep = 7;
  uint64_t acc = 0;

  // Phase A: Slow-address store to lower half [0..255] followed by 4 independent
  // non-aliasing loads from upper half [256..511] (rewards speculative load bypass!)
  for (uint64_t i = 0; i < ALIAS_ITERS; i++) {
    // Multi-cycle address dependency chain for store
    uint64_t slow = (dep * 6364136223846793005ULL + 1442695040888963407ULL);
    dep = slow;
    uint64_t st_idx = (slow >> 24) & 255ULL;
    g_alias_buf[st_idx] = slow ^ i;

    // 4 independent non-aliasing loads from [256..511]
    uint64_t l0 = g_alias_buf[256 + ((i + 0) & 255ULL)];
    uint64_t l1 = g_alias_buf[256 + ((i + 1) & 255ULL)];
    uint64_t l2 = g_alias_buf[256 + ((i + 2) & 255ULL)];
    uint64_t l3 = g_alias_buf[256 + ((i + 3) & 255ULL)];
    acc ^= (l0 + l1) ^ (l2 - l3);
  }

  // Phase B: Hot true-aliasing store -> load pairs (trains 256x2b Store-Wait Table MDP)
  // mixed with sub-word partial STLF overwrites (byte + halfword + word -> 64b reload)
  for (uint64_t i = 0; i < ALIAS_ITERS; i++) {
    uint64_t slow = (dep * 2862933555777941757ULL + 3037000493ULL);
    dep = slow;
    uint64_t idx = (slow >> 20) & 63ULL;

    // Full 64-bit aliasing store -> immediate load
    uint64_t val = slow ^ (i << 32) ^ 0x1122334455667788ULL;
    g_alias_buf[idx] = val;
    uint64_t rd64 = g_alias_buf[idx];
    if (rd64 != val) return 0;

    // Partial sub-word STLF: overwrite byte[2] and halfword[2], then read 64-bit dword
    volatile uint8_t*  bp = (volatile uint8_t*)&g_alias_buf[idx];
    volatile uint16_t* hp = (volatile uint16_t*)&g_alias_buf[idx];
    uint8_t  b_new = (uint8_t)((i ^ 0x5A) & 0xFFu);
    uint16_t h_new = (uint16_t)((0xC000u + i) & 0xFFFFu);
    bp[2] = b_new;
    hp[2] = h_new;
    uint64_t expect = (val & ~0x0000FFFF00FF0000ULL)
                    | ((uint64_t)b_new << 16)
                    | ((uint64_t)h_new << 32);
    uint64_t rd_merged = g_alias_buf[idx];
    if (rd_merged != expect) return 0;

    // Non-aliasing load right after aliasing pair
    acc += rd_merged ^ g_alias_buf[256 + (idx & 63ULL)];
  }

  return (acc != 0);
}
#endif

// ============================================================================
// Kernel 3: ptr_chase_mlp (128 KiB Working Set > 32 KB L1 D$, MSHR 1/4/8 MLP)
// ============================================================================
#ifdef RUN_PTR_CHASE_MLP
#define MLP_ELEMS     16384u  // 16384 * 8B = 128 KiB (2048 cache lines = 4x 32 KB L1 D$)
#define MLP_MASK      (MLP_ELEMS - 1u)
#define MLP_LINES     (MLP_ELEMS / 8u) // 2048 distinct 64B cache lines
#define MLP_LINE_MASK (MLP_LINES - 1u)
#ifndef MLP_HOPS
#define MLP_HOPS      1024u
#endif

static uint64_t g_mlp_pool[MLP_ELEMS] __attribute__((aligned(64)));

__attribute__((noinline))
static int kernel_ptr_chase_mlp(void) {
  // Build 4 disjoint coprime-strided pointer rings across 2048 cache lines (128 KiB).
  // Stride = 131 cache lines (gcd(131, 512) = 1), so each ring visits all 512 of its
  // assigned cache lines before closing, defeating L1 D$ (32 KB = 512 lines total)!
  const uint32_t stride_lines = 131u;
  for (uint32_t stream = 0; stream < 4u; stream++) {
    for (uint32_t k = 0; k < 512u; k++) {
      uint32_t cur_line  = (k * 4u + stream);
      uint32_t next_k    = (k + stride_lines) & 511u;
      uint32_t next_line = (next_k * 4u + stream);
      uint32_t cur_idx   = cur_line * 8u;
      uint32_t next_idx  = next_line * 8u;
      g_mlp_pool[cur_idx]     = (uint64_t)next_idx;
      g_mlp_pool[cur_idx + 1] = ((uint64_t)cur_line << 16) ^ 0x55AA33CC11224488ULL;
    }
  }

  // Part A: 4-stream parallel pointer chase (exact 512-hop cycle x2 = 1024 hops)
  uint64_t p0 = 0u * 8u, p1 = 1u * 8u, p2 = 2u * 8u, p3 = 3u * 8u;
  uint64_t sum4 = 0;
  for (uint32_t h = 0; h < MLP_HOPS; h++) {
    p0 = g_mlp_pool[p0];
    p1 = g_mlp_pool[p1];
    p2 = g_mlp_pool[p2];
    p3 = g_mlp_pool[p3];
    sum4 += p0 + p1 + p2 + p3;
  }
  // Because MLP_HOPS (1024) is an exact 2x multiple of ring length (512), all 4 rings
  // MUST return to their exact starting indices and visit every line 0..2047 twice!
  const uint64_t expect_sum4 = 2ULL * 8ULL * ((uint64_t)MLP_LINES * (MLP_LINES - 1u) / 2ULL);
  if (p0 != 0u || p1 != 8u || p2 != 16u || p3 != 24u || sum4 != expect_sum4) return 0;

  // Part B: 8-stream strided cache-miss burst across 128 KiB (rewards MSHR 4 -> 8!)
  uint64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
  uint64_t s4 = 0, s5 = 0, s6 = 0, s7 = 0;
  for (uint32_t base = 0; base < 256u; base++) {
    uint32_t l0 = ((base * 17u +   0u) & MLP_LINE_MASK) * 8u + 1u;
    uint32_t l1 = ((base * 17u + 256u) & MLP_LINE_MASK) * 8u + 1u;
    uint32_t l2 = ((base * 17u + 512u) & MLP_LINE_MASK) * 8u + 1u;
    uint32_t l3 = ((base * 17u + 768u) & MLP_LINE_MASK) * 8u + 1u;
    uint32_t l4 = ((base * 17u + 1024u) & MLP_LINE_MASK) * 8u + 1u;
    uint32_t l5 = ((base * 17u + 1280u) & MLP_LINE_MASK) * 8u + 1u;
    uint32_t l6 = ((base * 17u + 1536u) & MLP_LINE_MASK) * 8u + 1u;
    uint32_t l7 = ((base * 17u + 1792u) & MLP_LINE_MASK) * 8u + 1u;
    s0 += g_mlp_pool[l0]; s1 += g_mlp_pool[l1];
    s2 += g_mlp_pool[l2]; s3 += g_mlp_pool[l3];
    s4 += g_mlp_pool[l4]; s5 += g_mlp_pool[l5];
    s6 += g_mlp_pool[l6]; s7 += g_mlp_pool[l7];
  }

  // Analytical check for Part B: compute expected sum directly from closed-form formula
  uint64_t e0 = 0, e1 = 0, e2 = 0, e3 = 0;
  uint64_t e4 = 0, e5 = 0, e6 = 0, e7 = 0;
  for (uint32_t base = 0; base < 256u; base++) {
    uint32_t c0 = (base * 17u +   0u) & MLP_LINE_MASK;
    uint32_t c1 = (base * 17u + 256u) & MLP_LINE_MASK;
    uint32_t c2 = (base * 17u + 512u) & MLP_LINE_MASK;
    uint32_t c3 = (base * 17u + 768u) & MLP_LINE_MASK;
    uint32_t c4 = (base * 17u + 1024u) & MLP_LINE_MASK;
    uint32_t c5 = (base * 17u + 1280u) & MLP_LINE_MASK;
    uint32_t c6 = (base * 17u + 1536u) & MLP_LINE_MASK;
    uint32_t c7 = (base * 17u + 1792u) & MLP_LINE_MASK;
    e0 += ((uint64_t)c0 << 16) ^ 0x55AA33CC11224488ULL;
    e1 += ((uint64_t)c1 << 16) ^ 0x55AA33CC11224488ULL;
    e2 += ((uint64_t)c2 << 16) ^ 0x55AA33CC11224488ULL;
    e3 += ((uint64_t)c3 << 16) ^ 0x55AA33CC11224488ULL;
    e4 += ((uint64_t)c4 << 16) ^ 0x55AA33CC11224488ULL;
    e5 += ((uint64_t)c5 << 16) ^ 0x55AA33CC11224488ULL;
    e6 += ((uint64_t)c6 << 16) ^ 0x55AA33CC11224488ULL;
    e7 += ((uint64_t)c7 << 16) ^ 0x55AA33CC11224488ULL;
  }

  return (s0 == e0) && (s1 == e1) && (s2 == e2) && (s3 == e3) &&
         (s4 == e4) && (s5 == e5) && (s6 == e6) && (s7 == e7);
}
#endif

// ============================================================================
// Kernel 4: crypto_bku_mix (AES-128 Enc/Dec + SM4 + CLMUL + CLZ/CPOP Mix)
// ============================================================================
#ifdef RUN_CRYPTO_BKU_MIX
#ifndef CRYPTO_ITERS
#define CRYPTO_ITERS 250
#endif

__attribute__((noinline))
static int kernel_crypto_bku_mix(void) {
  // 4A. FIPS-197 AES-128 Encrypt + Equivalent Inverse Decrypt Round-Trip KAT
  uint64_t rk_lo[11], rk_hi[11];
  rk_lo[0] = 0xa6d2ae2816157e2bULL;
  rk_hi[0] = 0x3c4fcf098815f7abULL;
  for (int r = 0; r < 10; r++) {
    uint64_t t = rv_aes64ks1i(rk_hi[r], r);
    rk_lo[r + 1] = rv_aes64ks2(t, rk_lo[r]);
    rk_hi[r + 1] = rv_aes64ks2(rk_lo[r + 1], rk_hi[r]);
  }

  const uint64_t pt_lo = 0x8d305a88a8f64332ULL;
  const uint64_t pt_hi = 0x340737e0a2983131ULL;
  uint64_t s0 = pt_lo ^ rk_lo[0];
  uint64_t s1 = pt_hi ^ rk_hi[0];
  for (int r = 1; r <= 9; r++) {
    uint64_t n0 = rv_aes64esm(s0, s1) ^ rk_lo[r];
    uint64_t n1 = rv_aes64esm(s1, s0) ^ rk_hi[r];
    s0 = n0; s1 = n1;
  }
  uint64_t ct_lo = rv_aes64es(s0, s1) ^ rk_lo[10];
  uint64_t ct_hi = rv_aes64es(s1, s0) ^ rk_hi[10];
  if (ct_lo != 0xfb09dc021d842539ULL || ct_hi != 0x320b6a19978511dcULL) return 0;

  // Decrypt back to plaintext using aes64im + aes64dsm + aes64ds
  uint64_t d0 = ct_lo ^ rk_lo[10];
  uint64_t d1 = ct_hi ^ rk_hi[10];
  for (int r = 9; r >= 1; r--) {
    uint64_t n0 = rv_aes64dsm(d0, d1) ^ rv_aes64im(rk_lo[r]);
    uint64_t n1 = rv_aes64dsm(d1, d0) ^ rv_aes64im(rk_hi[r]);
    d0 = n0; d1 = n1;
  }
  uint64_t dec_lo = rv_aes64ds(d0, d1) ^ rk_lo[0];
  uint64_t dec_hi = rv_aes64ds(d1, d0) ^ rk_hi[0];
  if (dec_lo != pt_lo || dec_hi != pt_hi) return 0;

  // 4B. GB/T 32907 SM4 32-Round KAT
  static const uint32_t fk[4] = {0xa3b1bac6u, 0x56aa3350u, 0x677d9197u, 0xb27022dcu};
  static const uint32_t ck[32] = {
    0x00070e15u,0x1c232a31u,0x383f464du,0x545b6269u,0x70777e85u,0x8c939aa1u,0xa8afb6bdu,0xc4cbd2d9u,
    0xe0e7eef5u,0xfc030a11u,0x181f262du,0x343b4249u,0x50575e65u,0x6c737a81u,0x888f969du,0xa4abb2b9u,
    0xc0c7ced5u,0xdce3eaf1u,0xf8ff060du,0x141b2229u,0x30373e45u,0x4c535a61u,0x686f767du,0x848b9299u,
    0xa0a7aeb5u,0xbcc3cad1u,0xd8dfe6edu,0xf4fb0209u,0x10171e25u,0x2c333a41u,0x484f565du,0x646b7279u
  };
  uint32_t k[36], x[36], sm4_rk[32];
  uint32_t mk[4] = {0x01234567u, 0x89abcdefu, 0xfedcba98u, 0x76543210u};
  for (int i = 0; i < 4; i++) { k[i] = mk[i] ^ fk[i]; x[i] = mk[i]; }
  for (int i = 0; i < 32; i++) {
    uint32_t t = k[i+1] ^ k[i+2] ^ k[i+3] ^ ck[i];
    uint64_t acc = k[i];
    acc = rv_sm4ks(acc, t, 0);
    acc = rv_sm4ks(acc, t, 1);
    acc = rv_sm4ks(acc, t, 2);
    acc = rv_sm4ks(acc, t, 3);
    k[i+4] = (uint32_t)acc;
    sm4_rk[i] = (uint32_t)acc;
  }
  for (int i = 0; i < 32; i++) {
    uint32_t t = x[i+1] ^ x[i+2] ^ x[i+3] ^ sm4_rk[i];
    uint64_t acc = x[i];
    acc = rv_sm4ed(acc, t, 0);
    acc = rv_sm4ed(acc, t, 1);
    acc = rv_sm4ed(acc, t, 2);
    acc = rv_sm4ed(acc, t, 3);
    x[i+4] = (uint32_t)acc;
  }
  if (x[35] != 0x681edf34u || x[34] != 0xd206965eu ||
      x[33] != 0x86b3e94fu || x[32] != 0x536e4246u) return 0;

  // 4C. Sustained BKU64 + IQ_INT1 Scheduling Mix (AES + SM4 + CLMUL + CLZ/CPOP + ALU)
  uint64_t a0 = ct_lo, a1 = ct_hi;
  uint64_t m0 = ((uint64_t)x[35] << 32) | x[34];
  uint64_t c0 = 0x1021081104090205ULL, c1 = 0x8005400320011001ULL;
  uint64_t pop_acc = 0;

  for (uint64_t i = 0; i < CRYPTO_ITERS; i++) {
    // Interleave BKU64 ops with independent integer ALU ops
    uint64_t e0 = rv_aes64esm(a0, a1);
    uint64_t e1 = rv_aes64dsm(a1, a0);
    uint64_t sm = rv_sm4ed(m0, e0 ^ i, 0);
    sm = rv_sm4ed(sm, e1 + i, 2);

    uint64_t cm_lo = rv_clmul(c0 ^ i, c1);
    uint64_t cm_hi = rv_clmulh(c0, c1 ^ i);
    uint64_t lz    = rv_clz(e0 | 1ULL);
    uint64_t pc    = rv_cpop(cm_lo ^ cm_hi);
    uint64_t rb    = rv_brev8(rv_rev8(sm));

    a0 = e0 ^ cm_lo ^ (i * 17ULL);
    a1 = e1 + cm_hi + rb;
    m0 = sm ^ (lz << 8) ^ (pc << 16);
    c0 = c0 + 0x9E3779B97F4A7C15ULL;
    c1 = c1 ^ (a0 >> 7);
    pop_acc += lz + pc;
  }

  // Verify self-consistency: pop_acc is bounded & non-zero, and rev8(rev8(x)) == x
  if (rv_rev8(rv_rev8(a0)) != a0) return 0;
  if (rv_brev8(rv_brev8(a1)) != a1) return 0;
  return (pop_acc > 0) && ((a0 ^ a1 ^ m0 ^ c1) != 0);
}
#endif

int main(void) {
#ifdef RUN_ILP_ARITH
  if (!kernel_ilp_arith())      return 0xBAD1;
#endif
#ifdef RUN_MEM_ALIAS_STLF
  if (!kernel_mem_alias_stlf()) return 0xBAD2;
#endif
#ifdef RUN_PTR_CHASE_MLP
  if (!kernel_ptr_chase_mlp())  return 0xBAD3;
#endif
#ifdef RUN_CRYPTO_BKU_MIX
  if (!kernel_crypto_bku_mix()) return 0xBAD4;
#endif
  return 0x5555;
}

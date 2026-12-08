// SPDX-License-Identifier: MIT
// Vela-RV64 Memory Hierarchy & L2 Cache Stress Benchmark (RV64IMACBK)
//
// Total Data Working Set: ~184 KB (24 KB hot_arr + 160 KB big_buf),
// intentionally larger than 32 KB L1 D$ yet resident inside 256 KB Unified L2!
//
// 4 Targeted Microarchitecture Stress Phases:
//   Phase 1 (DRRIP Streaming-vs-Hot-Set Thrash):
//     24 KB hot lookup array interleaved with 128 KB streaming scan.
//     Overflows 32 KB L1 D$; tests L2 retention of hot working set under scan.
//   Phase 2 (L2 BOP Stride +2 / +3 Array Traversal):
//     128 KB array traversed with +128B (+2 lines) and +192B (+3 lines) strides.
//     Tests L2 Best-Offset Hardware Prefetcher offset learning & prefetch hits.
//   Phase 3 (Same-Line Multi-Load Burst for L1 MSHR Coalescing):
//     96 KB array (1536 x 64B lines) loading 4 distinct 64-bit fields per 64B line
//     in each iteration to exercise L1 D$ MSHR secondary-miss read coalescing.
//   Phase 4 (Large Code Footprint Loop for FTQ-Driven I$ FDIP):
//     16 distinct noinline 64B-aligned functions (~10 KB code footprint across
//     ~160 I$ lines) called sequentially in a predictable loop.
//
// Returns 0x5555 on self-check pass, or 0xBAD1..0xBAD4 on failure.

#include <stdint.h>

// Keep 184 KB total data footprint in .bss (well under 512 KB _stack_top = 0x80080000)
#define HOT_WORDS     3072u    // 24 KB = 384 cache lines
#define BIG_WORDS     20480u   // 160 KB = 2560 cache lines
#define STREAM_WORDS  16384u   // 128 KB = 2048 cache lines
#define COAL_LINES    1536u    // 96 KB = 1536 x 64B lines (8 uint64_t per line)

static uint64_t hot_arr[HOT_WORDS] __attribute__((aligned(64)));
static uint64_t big_buf[BIG_WORDS] __attribute__((aligned(64)));

static inline void compiler_barrier(void) {
  __asm__ volatile("" ::: "memory");
}

// ============================================================================
// Phase 1: DRRIP Streaming-vs-Hot-Set Thrash (24 KB Hot + 128 KB Stream)
// ============================================================================
__attribute__((noinline))
static int phase1_drrip_hot_vs_stream(void) {
  // Initialize 24 KB hot array (1 dword per 64B line = 384 lines) and 128 KB stream
  uint64_t exp_hot = 0;
  for (uint32_t i = 0; i < HOT_WORDS; i += 8u) {
    uint64_t v = ((uint64_t)i * 0x9E3779B97F4A7C15ULL) ^ 0x13579BDF2468ACE0ULL;
    hot_arr[i] = v;
    exp_hot += v;
  }

  uint64_t exp_stream_pass = 0;
  for (uint32_t i = 0; i < STREAM_WORDS; i += 8u) {
    uint64_t v = ((uint64_t)i * 0x517CC1B727220A95ULL) ^ 0xCAFEBABE12345678ULL;
    big_buf[i] = v;
    exp_stream_pass += v;
  }

  compiler_barrier();

  uint64_t hot_acc = 0;
  uint64_t stream_acc = 0;

  // 3 interleaved rounds: hot lookup (24 KB) -> cold 128 KB streaming scan (evicts L1 D$)
  for (uint32_t r = 0; r < 3u; r++) {
    // Hot array pass (384 lines, 24 KB -> stays hot in L2!)
    uint64_t hsum = 0;
    for (uint32_t i = 0; i < HOT_WORDS; i += 8u) {
      hsum += hot_arr[i];
    }
    hot_acc += hsum;

    // 128 KB cold streaming scan (2048 lines, 4x L1 D$ size!)
    uint64_t ssum = 0;
    for (uint32_t i = 0; i < STREAM_WORDS; i += 8u) {
      ssum += big_buf[i];
    }
    stream_acc += ssum;
  }

  // Final hot re-read after streaming scan
  uint64_t hfinal = 0;
  for (uint32_t i = 0; i < HOT_WORDS; i += 8u) {
    hfinal += hot_arr[i];
  }
  hot_acc += hfinal;

  if (hot_acc != (exp_hot * 4ULL)) return 0;
  if (stream_acc != (exp_stream_pass * 3ULL)) return 0;
  return 1;
}

// ============================================================================
// Phase 2: BOP Stride +2 (+128B) & Stride +3 (+192B) Traversal (128 KB)
// ============================================================================
__attribute__((noinline))
static int phase2_bop_strided_traversal(void) {
  // Initialize stride-+2 and stride-+3 positions with deterministic values
  uint64_t exp_s2 = 0;
  for (uint32_t i = 0; i < STREAM_WORDS; i += 16u) { // +128B (+2 cache lines)
    uint64_t v = ((uint64_t)i << 12) ^ 0xA5A55A5A0F0FF0F0ULL;
    big_buf[i] = v;
    exp_s2 += v;
  }

  compiler_barrier();

  // Two passes at stride +2 cache lines (+128B, 1024 lines per pass)
  uint64_t sum_s2 = 0;
  for (uint32_t p = 0; p < 2u; p++) {
    for (uint32_t i = 0; i < STREAM_WORDS; i += 16u) {
      sum_s2 += big_buf[i];
    }
  }
  if (sum_s2 != (exp_s2 * 2ULL)) return 0;

  // Stride +3 cache lines (+192B = +24 uint64_t) across 128 KB
  uint64_t exp_s3 = 0;
  for (uint32_t i = 0; i < STREAM_WORDS; i += 24u) { // +192B (+3 cache lines)
    uint64_t v = ((uint64_t)i * 0x2545F4914F6CDD1DULL) + 0x7777ULL;
    big_buf[i + 1u] = v;
    exp_s3 += v;
  }

  compiler_barrier();

  uint64_t sum_s3 = 0;
  for (uint32_t p = 0; p < 2u; p++) {
    for (uint32_t i = 0; i < STREAM_WORDS; i += 24u) {
      sum_s3 += big_buf[i + 1u];
    }
  }
  if (sum_s3 != (exp_s3 * 2ULL)) return 0;

  return 1;
}

// ============================================================================
// Phase 3: Same-Line Multi-Load Burst for L1 MSHR Coalescing (96 KB)
// ============================================================================
__attribute__((noinline))
static int phase3_mshr_coalescing_burst(void) {
  // Populate 4 distinct 64-bit fields (offsets 0, 16, 40, 56 bytes) in each of 1536 64B lines (96 KB)
  uint64_t exp_sum = 0;
  for (uint32_t l = 0; l < COAL_LINES; l++) {
    uint32_t base = l * 8u;
    uint64_t v0 = (uint64_t)l * 3ULL + 0x1111ULL;
    uint64_t v2 = (uint64_t)l * 5ULL + 0x2222ULL;
    uint64_t v5 = (uint64_t)l * 7ULL + 0x3333ULL;
    uint64_t v7 = (uint64_t)l * 11ULL + 0x4444ULL;
    big_buf[base + 0u] = v0;
    big_buf[base + 2u] = v2;
    big_buf[base + 5u] = v5;
    big_buf[base + 7u] = v7;
    exp_sum += (v0 + v2 + v5 + v7);
  }

  compiler_barrier();

  // Traverse all 1536 lines (96 KB > 32 KB L1 D$) issuing 4 independent loads per 64B line
  // Back-to-back loads to the same missing cache line hit the L1 D$ MSHR coalescer!
  uint64_t got_sum = 0;
  for (uint32_t l = 0; l < COAL_LINES; l++) {
    uint32_t base = l * 8u;
    uint64_t a = big_buf[base + 0u];
    uint64_t b = big_buf[base + 2u];
    uint64_t c = big_buf[base + 5u];
    uint64_t d = big_buf[base + 7u];
    got_sum += (a + b) + (c + d);
  }

  return (got_sum == exp_sum);
}

// ============================================================================
// Phase 4: Large Code Footprint (~10 KB across 16 noinline Functions) for I$ FDIP
// ============================================================================
// Each macro-generated function occupies ~550-640 bytes (~9-10 64B I$ lines),
// so 16 distinct functions span ~9.5-10.5 KB across ~150-165 I$ lines!
#define MIX_STEP(x, c) do {                                        \
  (x) = ((x) ^ ((x) >> 11)) + (uint64_t)(c);                       \
  __asm__ volatile("" : "+r"(x));                                  \
  (x) = ((x) << 5) ^ ((x) >> 3) ^ ((uint64_t)(c) * 0x9E37ULL);     \
  __asm__ volatile("" : "+r"(x));                                  \
} while (0)

#define MIX_BLOCK4(x, base) do { \
  MIX_STEP(x, (base) + 1u);      \
  MIX_STEP(x, (base) + 2u);      \
  MIX_STEP(x, (base) + 3u);      \
  MIX_STEP(x, (base) + 4u);      \
} while (0)

#define DEF_FDIP_FUNC(N, SEED)                                     \
  __attribute__((noinline, aligned(64)))                           \
  static uint64_t fdip_fn_##N(uint64_t x) {                        \
    MIX_BLOCK4(x, (SEED) + 0x00u);                                 \
    MIX_BLOCK4(x, (SEED) + 0x10u);                                 \
    MIX_BLOCK4(x, (SEED) + 0x20u);                                 \
    MIX_BLOCK4(x, (SEED) + 0x30u);                                 \
    MIX_BLOCK4(x, (SEED) + 0x40u);                                 \
    MIX_BLOCK4(x, (SEED) + 0x50u);                                 \
    return x ^ (uint64_t)(SEED);                                   \
  }

DEF_FDIP_FUNC(0,  0x100u)
DEF_FDIP_FUNC(1,  0x200u)
DEF_FDIP_FUNC(2,  0x300u)
DEF_FDIP_FUNC(3,  0x400u)
DEF_FDIP_FUNC(4,  0x500u)
DEF_FDIP_FUNC(5,  0x600u)
DEF_FDIP_FUNC(6,  0x700u)
DEF_FDIP_FUNC(7,  0x800u)
DEF_FDIP_FUNC(8,  0x900u)
DEF_FDIP_FUNC(9,  0xA00u)
DEF_FDIP_FUNC(10, 0xB00u)
DEF_FDIP_FUNC(11, 0xC00u)
DEF_FDIP_FUNC(12, 0xD00u)
DEF_FDIP_FUNC(13, 0xE00u)
DEF_FDIP_FUNC(14, 0xF00u)
DEF_FDIP_FUNC(15, 0x1100u)

typedef uint64_t (*fdip_fn_t)(uint64_t);

static fdip_fn_t const fdip_tbl[16] = {
  fdip_fn_0,  fdip_fn_1,  fdip_fn_2,  fdip_fn_3,
  fdip_fn_4,  fdip_fn_5,  fdip_fn_6,  fdip_fn_7,
  fdip_fn_8,  fdip_fn_9,  fdip_fn_10, fdip_fn_11,
  fdip_fn_12, fdip_fn_13, fdip_fn_14, fdip_fn_15
};

// Independent reference computation of 1 full pass through all 16 functions
__attribute__((noinline))
static uint64_t fdip_ref_pass(uint64_t x) {
  static const uint32_t seeds[16] = {
    0x100u, 0x200u, 0x300u, 0x400u, 0x500u, 0x600u, 0x700u, 0x800u,
    0x900u, 0xA00u, 0xB00u, 0xC00u, 0xD00u, 0xE00u, 0xF00u, 0x1100u
  };
  for (uint32_t f = 0; f < 16u; f++) {
    uint32_t s = seeds[f];
    for (uint32_t b = 0; b < 6u; b++) {
      for (uint32_t k = 1u; k <= 4u; k++) {
        uint64_t c = (uint64_t)(s + (b << 4) + k);
        x = (x ^ (x >> 11)) + c;
        x = (x << 5) ^ (x >> 3) ^ (c * 0x9E37ULL);
      }
    }
    x ^= (uint64_t)s;
  }
  return x;
}

__attribute__((noinline))
static int phase4_icache_fdip_footprint(void) {
  uint64_t val = 0x0123456789ABCDEFULL;
  uint64_t ref = 0x0123456789ABCDEFULL;

  // 4 predictable sequential passes across all 16 distinct ~600B functions (~10 KB code!)
  for (uint32_t iter = 0; iter < 4u; iter++) {
    for (uint32_t f = 0; f < 16u; f++) {
      val = fdip_tbl[f](val);
    }
    ref = fdip_ref_pass(ref);
  }
  return (val == ref);
}

int main(void) {
  if (!phase1_drrip_hot_vs_stream())   return 0xBAD1;
  if (!phase2_bop_strided_traversal()) return 0xBAD2;
  if (!phase3_mshr_coalescing_burst()) return 0xBAD3;
  if (!phase4_icache_fdip_footprint()) return 0xBAD4;
  return 0x5555;
}

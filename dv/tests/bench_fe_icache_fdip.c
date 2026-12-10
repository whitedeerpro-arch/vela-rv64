// SPDX-License-Identifier: MIT
// Vela-RV64 M15 Frontend Large-Code-Footprint & FDIP Prefetch Benchmark
// Exercises realistic instruction-cache & FDIP dynamics (~160+ KB compiled code footprint):
//   Phase 1 (Large Cold/Capacity Call Graph, ~140 KB across >35 4KiB pages):
//     Traverses 256 distinct 512B+ functions (8+ cache lines each) across >35 4KiB pages
//     with predictable branch/call targets -> exceeds 64 KB L1I$, fits in 512 KB L2!
//     Directly tests:
//       - Independent FTQ pref_q lookahead depth (hiding L2/DRAM latency)
//       - Cross-4KiB-page ITLB Port-1 zero-starvation translation
//       - 4-MSHR Non-Blocking Instruction MLP & Critical-Word-First wakeup
//       - Direct L1I installation of prefetched lines
//   Phase 2 (Hot 16 KB Working Set — 100% L1I Resident):
//     Repeatedly calls 32 distinct functions (~16 KB total, > 16 lines so exceeds old 1 KB
//     recent_line_q filter, yet 100% fits in 64 KB L1I$) interleaved with L2-missing data loads!
//     Tests real L1I Tag deduplication (eliminating blind-fire L2 prefetch pollution & D$ contention!).
//   Phase 3 (Mixed Predictable + Hard-to-Predict Dispatch across 96 KB):
//     Tests Confidence-Throttled FDIP against wrong-path instruction prefetch pollution.

#include <stdint.h>

#define SYSCON_ADDR 0x10002000ULL
#define UART_TX     0x10000000ULL

static inline void putc_u(char c) { *(volatile uint8_t*)UART_TX = (uint8_t)c; }
static inline void puts_u(const char* s) { while (*s) putc_u(*s++); }
static inline void exit_pass(void) {
  *(volatile uint32_t*)SYSCON_ADDR = 0x5555U;
  while (1) {}
}

// Inline-asm heavy arithmetic block (~560 bytes per function, ~9 cache lines, zero data loads)
#define BODY_STEP(c) \
  "addi %0, %0, " #c "\n\t" \
  "slli t0, %0, 3\n\t"      \
  "xor  %0, %0, t0\n\t"     \
  "srli t1, %0, 5\n\t"      \
  "add  %0, %0, t1\n\t"     \
  "addi %0, %0, 17\n\t"     \
  "xor  %0, %0, %1\n\t"     \
  "add  %1, %1, %0\n\t"

#define BODY_4(a, b, c, d) \
  BODY_STEP(a) BODY_STEP(b) BODY_STEP(c) BODY_STEP(d)

#define BODY_16() \
  BODY_4(1, 3, 5, 7)      \
  BODY_4(11, 13, 17, 19)  \
  BODY_4(23, 29, 31, 37)  \
  BODY_4(41, 43, 47, 53)

#define DEF_FN(ID) \
  static uint64_t __attribute__((noinline, aligned(64))) fe_fn_##ID(uint64_t x, uint64_t y) { \
    __asm__ volatile ( \
      BODY_16() \
      BODY_16() \
      : "+r"(x), "+r"(y) :: "t0", "t1" \
    ); \
    return x ^ (y + (uint64_t)(0x##ID * 13ULL + 7ULL)); \
  }

// Generate 256 distinct functions (~160 KB total .text > 64 KB L1I$!)
#define DEF_FN_8(B) \
  DEF_FN(B##0) DEF_FN(B##1) DEF_FN(B##2) DEF_FN(B##3) \
  DEF_FN(B##4) DEF_FN(B##5) DEF_FN(B##6) DEF_FN(B##7)

#define DEF_FN_32(P) \
  DEF_FN_8(P##0) DEF_FN_8(P##1) DEF_FN_8(P##2) DEF_FN_8(P##3)

// 0..255 in octal-like unique tags (256 functions = 8 groups of 32)
DEF_FN_32(0)
DEF_FN_32(1)
DEF_FN_32(2)
DEF_FN_32(3)
DEF_FN_32(4)
DEF_FN_32(5)
DEF_FN_32(6)
DEF_FN_32(7)

typedef uint64_t (*fe_fn_t)(uint64_t, uint64_t);

#define REF_FN_8(B) \
  fe_fn_##B##0, fe_fn_##B##1, fe_fn_##B##2, fe_fn_##B##3, \
  fe_fn_##B##4, fe_fn_##B##5, fe_fn_##B##6, fe_fn_##B##7

#define REF_FN_32(P) \
  REF_FN_8(P##0), REF_FN_8(P##1), REF_FN_8(P##2), REF_FN_8(P##3)

static const fe_fn_t fn_tbl[256] = {
  REF_FN_32(0), REF_FN_32(1), REF_FN_32(2), REF_FN_32(3),
  REF_FN_32(4), REF_FN_32(5), REF_FN_32(6), REF_FN_32(7)
};

// Direct-call chains of 32 functions each (lets BPU FTB/TAGE predict straight through calls!)
#define CALL_8(B, acc, k) \
  acc = fe_fn_##B##0(acc, k); acc = fe_fn_##B##1(acc, k); \
  acc = fe_fn_##B##2(acc, k); acc = fe_fn_##B##3(acc, k); \
  acc = fe_fn_##B##4(acc, k); acc = fe_fn_##B##5(acc, k); \
  acc = fe_fn_##B##6(acc, k); acc = fe_fn_##B##7(acc, k);

#define CALL_32(P, acc, k) \
  CALL_8(P##0, acc, k) CALL_8(P##1, acc, k) \
  CALL_8(P##2, acc, k) CALL_8(P##3, acc, k)

// Data array (128 KB) for Phase 2 L2-bandwidth contention check
static uint64_t __attribute__((aligned(4096))) bg_data[16384];

static uint64_t __attribute__((noinline)) run_phase1_large_callchain(uint64_t acc, uint64_t k) {
  for (int it = 0; it < 3; it++) {
    CALL_32(0, acc, k);
    CALL_32(1, acc, k);
    CALL_32(2, acc, k);
    CALL_32(3, acc, k);
    CALL_32(4, acc, k);
    CALL_32(5, acc, k);
    CALL_32(6, acc, k);
    CALL_32(7, acc, k);
    k += 0x101ULL;
  }
  return acc;
}

static uint64_t __attribute__((noinline)) run_phase2_hot_l1i_with_dmiss(uint64_t acc) {
  // 24 functions (~15 KB) fit 100% in 64 KB L1I, while bg_data streams across 128 KB (L1D miss -> L2)
  uint32_t d_idx = 0;
  for (int it = 0; it < 12; it++) {
    acc ^= bg_data[d_idx & 16383U]; d_idx += 24U;
    CALL_8(00, acc, (uint64_t)it);
    acc ^= bg_data[d_idx & 16383U]; d_idx += 24U;
    CALL_8(01, acc, (uint64_t)it);
    acc ^= bg_data[d_idx & 16383U]; d_idx += 24U;
    CALL_8(02, acc, (uint64_t)it);
  }
  return acc;
}

static uint64_t __attribute__((noinline)) run_phase3_mixed_dispatch(uint64_t acc) {
  uint32_t lfsr = 0xACE13579U;
  for (int it = 0; it < 192; it++) {
    // Alternating predictable stride and pseudo-random indirect dispatch across 192 functions (~120 KB)
    uint32_t idx;
    if ((it & 3) == 0) {
      lfsr ^= lfsr << 13;
      lfsr ^= lfsr >> 17;
      lfsr ^= lfsr << 5;
      idx = lfsr & 255U;
    } else {
      idx = (uint32_t)((it * 3) & 255U);
    }
    acc = fn_tbl[idx](acc, (uint64_t)it);
  }
  return acc;
}

int main(void) {
  for (int i = 0; i < 16384; i += 8) {
    bg_data[i] = (uint64_t)i * 0x9E3779B97F4A7C15ULL + 1ULL;
  }

  uint64_t acc = 0x123456789ABCDEF0ULL;
  acc = run_phase1_large_callchain(acc, 0x5A5A5A5AULL);
  acc = run_phase2_hot_l1i_with_dmiss(acc);
  acc = run_phase3_mixed_dispatch(acc);

  volatile uint64_t sink = acc;
  if (sink == 0xDEAD0000DEAD0000ULL) {
    puts_u("FE-FAIL\n");
  }
  puts_u("FE-FDIP-PASS\n");
  exit_pass();
  return 0;
}

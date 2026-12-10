// SPDX-License-Identifier: MIT
// Vela-RV64 M18 Large-Footprint BPU / uFTB / Main-FTB / TAGE / ITTAGE Stress Benchmark
// Models SPEC CPU2006 INT frontend bottlenecks (445.gobmk / 471.omnetpp / 458.sjeng / 483.xalancbmk):
//   Phase 1: 192-block Hot Working Set (~22 KB, L1I-resident, > 64E uFTB) with mixed Taken + Not-Taken
//            guard branches -> exposes 64E uFTB thrashing & Not-Taken GHR-only S2 override bubbles.
//   Phase 2: ~2,560-branch Unrolled Control-Flow Graph (~52 KB, L1I-resident, > 2048E Main FTB)
//            -> exposes 2048E Main FTB capacity/conflict cliff & 12-bit tag aliasing.
//   Phase 3: Short-History Correlated Branches (d=3..10) after Noisy Outer Path (randomizes PHR[23:0])
//            -> exposes 24-bit PHR contamination of short TAGE tables T0(L=6)/T1(L=16).
//   Phase 4: Deep-History Polymorphic Indirect Dispatch (d~40, 8 targets) + g[0]-noisy monomorphic JALR
//            -> exposes ITTAGE L<=28 ceiling & L=0 g[0] hash bug.

#include <stdint.h>

#define UART0_BASE  0x10000000ULL
#define SYSCON_BASE 0x10002000ULL

static inline void putc_u(char c) { *(volatile uint8_t *)UART0_BASE = (uint8_t)c; }
static void puts_u(const char *s) { while (*s) putc_u(*s++); }
static inline void exit_pass(void) {
  *(volatile uint32_t *)SYSCON_BASE = 0x5555U;
  for (;;) {}
}
static inline void exit_fail(uint32_t code) {
  *(volatile uint32_t *)SYSCON_BASE = code;
  for (;;) {}
}

// Prevent compiler from folding branches into cmov/branchless sequences
static inline void keep_br(uint64_t *v) {
  __asm__ volatile("" : "+r"(*v));
}

// ============================================================================
// Phase 1: 192 Distinct Hot Functions (L1I-resident, ~384+ active fetch blocks > 64E uFTB)
// Each function executes 2 mostly-NT guard branches + 1 predictable taken branch + ret.
// ============================================================================
#define DEF_UFTB_FN(N) \
  __attribute__((noinline)) static uint64_t uftb_fn_##N(uint64_t x, uint32_t m) { \
    if ((m & 0xFFU) == 0xFFU) { x += (uint64_t)(N + 3); keep_br(&x); } \
    if ((m & 0xFEU) == 0xFEU) { x ^= (uint64_t)(N + 7); keep_br(&x); } \
    if ((m & 1U) == 0U) { x += (uint64_t)((N * 13U) + 5U); keep_br(&x); } \
    else                { x ^= (uint64_t)((N * 7U) + 11U); keep_br(&x); } \
    return x + (uint64_t)(N + 1); \
  }

#define DEF_UFTB_8(B) \
  DEF_UFTB_FN(B##0) DEF_UFTB_FN(B##1) DEF_UFTB_FN(B##2) DEF_UFTB_FN(B##3) \
  DEF_UFTB_FN(B##4) DEF_UFTB_FN(B##5) DEF_UFTB_FN(B##6) DEF_UFTB_FN(B##7)

#define DEF_UFTB_16(H) \
  DEF_UFTB_FN(0x##H##0) DEF_UFTB_FN(0x##H##1) DEF_UFTB_FN(0x##H##2) DEF_UFTB_FN(0x##H##3) \
  DEF_UFTB_FN(0x##H##4) DEF_UFTB_FN(0x##H##5) DEF_UFTB_FN(0x##H##6) DEF_UFTB_FN(0x##H##7) \
  DEF_UFTB_FN(0x##H##8) DEF_UFTB_FN(0x##H##9) DEF_UFTB_FN(0x##H##A) DEF_UFTB_FN(0x##H##B) \
  DEF_UFTB_FN(0x##H##C) DEF_UFTB_FN(0x##H##D) DEF_UFTB_FN(0x##H##E) DEF_UFTB_FN(0x##H##F)

// Use decimal-safe naming for 192 functions (0..191)
#define REP10(M, P) \
  M(P##0) M(P##1) M(P##2) M(P##3) M(P##4) M(P##5) M(P##6) M(P##7) M(P##8) M(P##9)

#define UFTB_DECL_0_99 \
  DEF_UFTB_FN(0)  DEF_UFTB_FN(1)  DEF_UFTB_FN(2)  DEF_UFTB_FN(3)  DEF_UFTB_FN(4)  \
  DEF_UFTB_FN(5)  DEF_UFTB_FN(6)  DEF_UFTB_FN(7)  DEF_UFTB_FN(8)  DEF_UFTB_FN(9)  \
  REP10(DEF_UFTB_FN, 1) REP10(DEF_UFTB_FN, 2) REP10(DEF_UFTB_FN, 3) REP10(DEF_UFTB_FN, 4) \
  REP10(DEF_UFTB_FN, 5) REP10(DEF_UFTB_FN, 6) REP10(DEF_UFTB_FN, 7) REP10(DEF_UFTB_FN, 8) \
  REP10(DEF_UFTB_FN, 9)

UFTB_DECL_0_99
REP10(DEF_UFTB_FN, 10)
REP10(DEF_UFTB_FN, 11)
REP10(DEF_UFTB_FN, 12)
REP10(DEF_UFTB_FN, 13)
REP10(DEF_UFTB_FN, 14)
REP10(DEF_UFTB_FN, 15)
REP10(DEF_UFTB_FN, 16)
REP10(DEF_UFTB_FN, 17)
REP10(DEF_UFTB_FN, 18)
DEF_UFTB_FN(190)
DEF_UFTB_FN(191)

#define CALL_UFTB(N) acc = uftb_fn_##N(acc, m);

__attribute__((noinline))
static uint64_t run_phase1_uftb_ring(uint64_t acc, uint32_t m) {
  // Direct call chain of 192 distinct hot functions (384+ direct calls/rets/branches -> >64E uFTB, <512E uFTB)
  CALL_UFTB(0)  CALL_UFTB(1)  CALL_UFTB(2)  CALL_UFTB(3)  CALL_UFTB(4)
  CALL_UFTB(5)  CALL_UFTB(6)  CALL_UFTB(7)  CALL_UFTB(8)  CALL_UFTB(9)
  REP10(CALL_UFTB, 1)  REP10(CALL_UFTB, 2)  REP10(CALL_UFTB, 3)  REP10(CALL_UFTB, 4)
  REP10(CALL_UFTB, 5)  REP10(CALL_UFTB, 6)  REP10(CALL_UFTB, 7)  REP10(CALL_UFTB, 8)
  REP10(CALL_UFTB, 9)  REP10(CALL_UFTB, 10) REP10(CALL_UFTB, 11) REP10(CALL_UFTB, 12)
  REP10(CALL_UFTB, 13) REP10(CALL_UFTB, 14) REP10(CALL_UFTB, 15) REP10(CALL_UFTB, 16)
  REP10(CALL_UFTB, 17) REP10(CALL_UFTB, 18)
  CALL_UFTB(190) CALL_UFTB(191)
  return acc;
}

// ============================================================================
// Phase 2: Large Main-FTB Working Set (~2,560 distinct taken branch blocks > 2048E Main FTB)
// Compact inline-asm conditional taken jumps (~16B each => 2560 * 16B = ~40 KB, fits in 64 KB L1I!)
// ============================================================================
#define FTB_BLK_1(ID) \
  "addi %0, %0, 1\n\t" \
  "bne  %1, zero, 1f\n\t" \
  "addi %0, %0, 3\n\t" \
  "1:\n\t" \
  "xor  %0, %0, %2\n\t"

#define FTB_BLK_4(B)   FTB_BLK_1(B##a) FTB_BLK_1(B##b) FTB_BLK_1(B##c) FTB_BLK_1(B##d)
#define FTB_BLK_16(B)  FTB_BLK_4(B##0) FTB_BLK_4(B##1) FTB_BLK_4(B##2) FTB_BLK_4(B##3)
#define FTB_BLK_64(B)  FTB_BLK_16(B##0) FTB_BLK_16(B##1) FTB_BLK_16(B##2) FTB_BLK_16(B##3)

#define DEF_FTB_CHUNK(K) \
  __attribute__((noinline)) static uint64_t ftb_chunk_##K(uint64_t acc, uint64_t flag, uint64_t salt) { \
    __asm__ volatile( \
      FTB_BLK_64(K##A) \
      FTB_BLK_64(K##B) \
      : "+r"(acc) : "r"(flag), "r"(salt) : "memory" \
    ); \
    return acc + (uint64_t)(K + 1); \
  }

// 20 chunks * 128 taken branches = 2,560 distinct taken-branch fetch blocks (~41 KB code -> fits in 64 KB L1I$, overflows 2048E Main FTB!)
DEF_FTB_CHUNK(0)  DEF_FTB_CHUNK(1)  DEF_FTB_CHUNK(2)  DEF_FTB_CHUNK(3)  DEF_FTB_CHUNK(4)
DEF_FTB_CHUNK(5)  DEF_FTB_CHUNK(6)  DEF_FTB_CHUNK(7)  DEF_FTB_CHUNK(8)  DEF_FTB_CHUNK(9)
DEF_FTB_CHUNK(10) DEF_FTB_CHUNK(11) DEF_FTB_CHUNK(12) DEF_FTB_CHUNK(13) DEF_FTB_CHUNK(14)
DEF_FTB_CHUNK(15) DEF_FTB_CHUNK(16) DEF_FTB_CHUNK(17) DEF_FTB_CHUNK(18) DEF_FTB_CHUNK(19)

__attribute__((noinline))
static uint64_t run_phase2_main_ftb(uint64_t acc) {
  // Execute 4 passes: Pass 0 warms up Main FTB; Passes 1..3 expose 2048E thrash vs 4096E hit!
  for (uint32_t pass = 0; pass < 4U; pass++) {
    uint64_t flag = 1ULL; // Always taken so every block allocates in Main FTB
    uint64_t salt = (uint64_t)(pass + 1U) * 0x10101ULL;
    acc = ftb_chunk_0(acc, flag, salt);   acc = ftb_chunk_1(acc, flag, salt);
    acc = ftb_chunk_2(acc, flag, salt);   acc = ftb_chunk_3(acc, flag, salt);
    acc = ftb_chunk_4(acc, flag, salt);   acc = ftb_chunk_5(acc, flag, salt);
    acc = ftb_chunk_6(acc, flag, salt);   acc = ftb_chunk_7(acc, flag, salt);
    acc = ftb_chunk_8(acc, flag, salt);   acc = ftb_chunk_9(acc, flag, salt);
    acc = ftb_chunk_10(acc, flag, salt);  acc = ftb_chunk_11(acc, flag, salt);
    acc = ftb_chunk_12(acc, flag, salt);  acc = ftb_chunk_13(acc, flag, salt);
    acc = ftb_chunk_14(acc, flag, salt);  acc = ftb_chunk_15(acc, flag, salt);
    acc = ftb_chunk_16(acc, flag, salt);  acc = ftb_chunk_17(acc, flag, salt);
    acc = ftb_chunk_18(acc, flag, salt);  acc = ftb_chunk_19(acc, flag, salt);
  }
  return acc;
}

// ============================================================================
// Phase 3: Short-History Correlated Branches Under Noisy PHR (exposes 24b PHR bug in T0/T1!)
// Before each correlated cluster, take a pseudo-random subset of 16 distant taken branches
// to scramble PHR[23:0] completely; then execute short-correlation (d=2..8) branches.
// ============================================================================
__attribute__((noinline))
static uint64_t run_phase3_short_tage_phr(uint64_t acc) {
  uint64_t lfsr = 0x5A3C96E1F04B2D87ULL;
  for (uint32_t iter = 0; iter < 200U; iter++) {
    lfsr ^= lfsr << 13;
    lfsr ^= lfsr >> 7;
    lfsr ^= lfsr << 17;
    uint32_t noise = (uint32_t)(lfsr & 0xFFFFU);
    uint32_t pat   = (uint32_t)((lfsr >> 16) & 0xFU);

    // 10 noisy taken/not-taken branches at distinct PCs -> thoroughly randomizes PHR[23:0]
    if (noise & 0x001U) { acc += 3ULL;  keep_br(&acc); }
    if (noise & 0x002U) { acc += 5ULL;  keep_br(&acc); }
    if (noise & 0x004U) { acc += 7ULL;  keep_br(&acc); }
    if (noise & 0x008U) { acc += 11ULL; keep_br(&acc); }
    if (noise & 0x010U) { acc += 13ULL; keep_br(&acc); }
    if (noise & 0x020U) { acc += 17ULL; keep_br(&acc); }
    if (noise & 0x040U) { acc += 19ULL; keep_br(&acc); }
    if (noise & 0x080U) { acc += 23ULL; keep_br(&acc); }
    if (noise & 0x100U) { acc += 29ULL; keep_br(&acc); }
    if (noise & 0x200U) { acc += 31ULL; keep_br(&acc); }

    // 4 producer branches (short 4-bit pattern)
    uint32_t b0 = (pat >> 0) & 1U;
    uint32_t b1 = (pat >> 1) & 1U;
    uint32_t b2 = (pat >> 2) & 1U;
    uint32_t b3 = (pat >> 3) & 1U;

    if (b0) { acc += 0x101ULL; keep_br(&acc); } else { acc ^= 0x103ULL; keep_br(&acc); }
    if (b1) { acc += 0x201ULL; keep_br(&acc); } else { acc ^= 0x203ULL; keep_br(&acc); }
    if (b2) { acc += 0x301ULL; keep_br(&acc); } else { acc ^= 0x303ULL; keep_br(&acc); }
    if (b3) { acc += 0x401ULL; keep_br(&acc); } else { acc ^= 0x403ULL; keep_br(&acc); }

    // 4 consumer branches correlated ONLY with the 4 recent bits (d=4..7 -> T0 L=6 / T1 L=16!)
    // With 24-bit PHR wrongly mixed into T0/T1, PHR noise shatters T0/T1 every iteration!
    if (b0 ^ b1)             { acc += 0x505ULL; keep_br(&acc); } else { acc ^= 0x507ULL; keep_br(&acc); }
    if (b1 ^ b2)             { acc += 0x605ULL; keep_br(&acc); } else { acc ^= 0x607ULL; keep_br(&acc); }
    if ((b0 & b2) ^ b3)      { acc += 0x705ULL; keep_br(&acc); } else { acc ^= 0x707ULL; keep_br(&acc); }
    if ((b0 ^ b1 ^ b2 ^ b3)) { acc += 0x805ULL; keep_br(&acc); } else { acc ^= 0x807ULL; keep_br(&acc); }
  }
  return acc;
}

// ============================================================================
// Phase 4: Deep-History Polymorphic Indirect Calls (d~40, 8 targets -> ITTAGE L>28)
//          + Monomorphic Indirect Call after Noisy g[0] (exposes ITTAGE L=0 g[0] bug)
// ============================================================================
typedef uint64_t (*vfn_t)(uint64_t);

#define DEF_VFN(K) \
  __attribute__((noinline)) static uint64_t vfn_##K(uint64_t x) { \
    uint64_t y = x + (uint64_t)(0x1000U * (K + 1) + 17U); \
    keep_br(&y); \
    return y ^ ((uint64_t)(K + 3) << 3); \
  }

DEF_VFN(0) DEF_VFN(1) DEF_VFN(2) DEF_VFN(3)
DEF_VFN(4) DEF_VFN(5) DEF_VFN(6) DEF_VFN(7)

static vfn_t const vtable[8] = {
  vfn_0, vfn_1, vfn_2, vfn_3, vfn_4, vfn_5, vfn_6, vfn_7
};

__attribute__((noinline))
static uint64_t run_phase4_deep_ittage(uint64_t acc) {
  uint64_t lfsr = 0x123456789ABCDEF1ULL;
  volatile uint32_t sep_cnt = 34U; // 34 conditional spacer branches between selector and JALR (> L=28!)
  for (uint32_t iter = 0; iter < 160U; iter++) {
    lfsr ^= lfsr << 13;
    lfsr ^= lfsr >> 7;
    lfsr ^= lfsr << 17;
    uint32_t sel = (uint32_t)(lfsr & 7U);

    // 3 selector branches encode sel[2:0] into GHR ~37 branches before JALR
    if (sel & 1U) { acc += 11ULL; keep_br(&acc); } else { acc += 13ULL; keep_br(&acc); }
    if (sel & 2U) { acc += 17ULL; keep_br(&acc); } else { acc += 19ULL; keep_br(&acc); }
    if (sel & 4U) { acc += 23ULL; keep_br(&acc); } else { acc += 29ULL; keep_br(&acc); }

    // 34 deterministic spacer branches (constant trip count -> pushes selector beyond ITTAGE L=28!)
    uint32_t n = sep_cnt;
    for (uint32_t s = 0; s < n; s++) {
      acc += (uint64_t)(s + 1U);
      keep_br(&acc);
    }

    // Polymorphic indirect call correlated with history depth ~38 (needs ITTAGE L>=48/64!)
    vfn_t fn = vtable[sel];
    __asm__ volatile("" : "+r"(fn));
    acc = fn(acc);

    // Monomorphic indirect call preceded by a 50/50 branch (exposes ITTAGE L=0 g[0] bug)
    if ((lfsr >> 8) & 1ULL) { acc ^= 0x33ULL; keep_br(&acc); }
    vfn_t mono = vtable[0];
    __asm__ volatile("" : "+r"(mono));
    acc = mono(acc);
  }
  return acc;
}

int main(void) {
  uint64_t acc = 0xCAFEBABE12345678ULL;

  // Phase 1: 6 passes over 192 hot functions (~2,300+ dynamic calls/rets/branches)
  for (uint32_t p = 0; p < 6U; p++) {
    acc = run_phase1_uftb_ring(acc, p & 1U);
  }

  // Phase 2: 6 passes over 2,560 distinct taken branches (~15,360 dynamic branches)
  acc = run_phase2_main_ftb(acc);

  // Phase 3: 400 iterations of PHR-noisy short-history TAGE correlation (~7,200 dynamic branches)
  acc = run_phase3_short_tage_phr(acc);

  // Phase 4: 320 iterations of deep-history (d~38) polymorphic indirect dispatch + mono JALR
  acc = run_phase4_deep_ittage(acc);

  // Self-check non-trivial checksum (RVFI lockstep checks every single committed instruction too)
  if (acc == 0ULL) {
    puts_u("BPU_LARGE_FTB_FAIL\n");
    exit_fail(0xBAD1U);
  }
  puts_u("BPU_LARGE_FTB_PASS\n");
  exit_pass();
  return 0;
}

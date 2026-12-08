// SPDX-License-Identifier: MIT
// Vela-RV64 Adversarial Microarchitecture Red-Team Suite (6 Standalone Kernels)
// Compile with -DADV_CASE=1..6 to generate standalone bare-metal RV64GCBKH_Zicond tests:
//   1 = ADV_PREF_THRASH      : Hot 24KB (6-way) set + short overshooting cold bursts (attacks L1D Prefetcher!)
//   2 = ADV_RANDOM_PTR_CHASE : 512KB (>L2) Fisher-Yates random pointer chasing (attacks Berti + BOP + MSHR!)
//   3 = ADV_BANK_RESONANCE   : Concurrent 32B-stride vs 64B-stride SoA loads (attacks 4-Bank & 8-Bank D$!)
//   4 = ADV_CRIT_STARVATION  : Low-conf noise branch flood vs true serial critical spine (attacks CFG_CONF_PRIO!)
//   5 = ADV_ASYM_COST_TRAP   : 50/50 branch with 2-op cheap side vs 8-load cold toxic side (attacks sym BPU/spec!)
//   6 = ADV_FUSION_HEAVY_IF  : Multi-use base ptrs + heavy-side 50/50 branch (tests fusion & predication bounds!)

#include <stdint.h>

#define SYSCON_ADDR 0x10002000ULL
#define UART_TX     0x10000000ULL

static inline void putc_u(char c) { *(volatile uint8_t*)UART_TX = (uint8_t)c; }
static inline void puts_u(const char* s) { while (*s) putc_u(*s++); }
static inline void exit_pass(void) {
  *(volatile uint32_t*)SYSCON_ADDR = 0x5555U;
  while (1) {}
}

#ifndef ADV_CASE
#define ADV_CASE 1
#endif

// ============================================================================
// CASE 1: ADV_PREF_THRASH — Hot 24KB working set vs overshooting short cold bursts
// ============================================================================
#if ADV_CASE == 1
// Hot working set: 6 ways x 64 sets x 64B = 24 KB (aligned to 4KB)
static uint64_t __attribute__((aligned(4096))) hot_buf[3072];
// Cold overshoot arena: 256 KB (> L1, fits in L2 or overflows)
static uint64_t __attribute__((aligned(4096))) cold_buf[32768];

int main(void) {
  for (int i = 0; i < 3072; i += 8) hot_buf[i] = (uint64_t)i * 0x9E3779B97F4A7C15ULL + 1ULL;
  for (int i = 0; i < 32768; i += 8) cold_buf[i] = (uint64_t)i ^ 0xA5A55A5A12345678ULL;

  uint64_t acc = 0x123456789ABCDEFULL;
  // 24 rounds: each round touches the hot 6-way set, interleaved with short 3-line
  // +64B bursts that train Berti to emit +2/+3/+4 overshoots into cold lines!
  for (int r = 0; r < 24; r++) {
    // A. Short 3-line stride=+64B bursts spaced 1024B apart (train Berti delta=+1 line,
    //    then jump away so lookahead lines +3,+4,+5 are NEVER used -> DOA pollution!)
    for (int b = 0; b < 64; b++) {
      uint32_t base = (uint32_t)(((r * 64 + b) * 128) & 32760U); // 1024B apart (16 lines)
      acc ^= cold_buf[base];
      acc += cold_buf[base + 8];
      acc ^= cold_buf[base + 16];
      // Immediately touch 4 hot lines mapping to the SAME 64 L1 sets (6 ways live!)
      uint32_t hset = (uint32_t)((b * 8) & 504U); // sets 0..63
      hot_buf[hset]        += (acc & 7ULL);
      hot_buf[hset + 512]  ^= (acc >> 3);
      hot_buf[hset + 1024] += (acc & 15ULL);
      hot_buf[hset + 1536] ^= (acc >> 7);
      hot_buf[hset + 2048] += (acc & 31ULL);
      hot_buf[hset + 2560] ^= (acc >> 11);
    }
  }
  for (int i = 0; i < 3072; i += 8) acc ^= hot_buf[i];
  puts_u("ADV1-"); putc_u('0' + (char)(acc & 7ULL)); putc_u('\n');
  exit_pass();
}

// ============================================================================
// CASE 2: ADV_RANDOM_PTR_CHASE — 512 KB (>256KB L2) random pointer chasing
// ============================================================================
#elif ADV_CASE == 2
// 8192 nodes x 64B = 512 KB (> 256 KB L2!)
typedef struct { uint32_t next; uint32_t payload; uint64_t pad[7]; } Node64;
static Node64 __attribute__((aligned(4096))) pool[8192];

int main(void) {
  // Build deterministic pseudo-random single Hamiltonian cycle using LCG permutation
  // (coprime step 3187 mod 8192 -> visits all 8192 nodes with huge random-like jumps!)
  uint32_t cur = 0;
  for (uint32_t i = 0; i < 8192; i++) {
    uint32_t nxt = (cur + 3187U) & 8191U;
    // Also scramble slightly via bit-reversal XOR on index for true non-constant delta!
    uint32_t idx_cur = cur ^ ((cur & 0xFFU) << 5);
    uint32_t idx_nxt = nxt ^ ((nxt & 0xFFU) << 5);
    idx_cur &= 8191U;
    idx_nxt &= 8191U;
    pool[idx_cur].next = idx_nxt;
    pool[idx_cur].payload = i ^ 0x5A3C96A5U;
    cur = nxt;
  }
  // Chase 12,000 dependent hops across 512 KB (pure zero-MLP serial pointer chain!)
  uint32_t p = 0;
  uint64_t acc = 0;
  for (int step = 0; step < 12000; step++) {
    Node64* n = &pool[p];
    acc = (acc * 17ULL) ^ n->payload;
    p = n->next;
  }
  puts_u("ADV2-"); putc_u('0' + (char)(acc & 7ULL)); putc_u('\n');
  exit_pass();
}

// ============================================================================
// CASE 3: ADV_BANK_RESONANCE — 32B-stride (4-Bank killer) vs 64B-stride (8-Bank killer)
// ============================================================================
#elif ADV_CASE == 3
static uint64_t __attribute__((aligned(4096))) arr_a[2048]; // 16 KB (fits cleanly in 32KB L1!)
static uint64_t __attribute__((aligned(4096))) arr_b[2048]; // 16 KB (exact 4KB-aligned -> same PA[5:3] as arr_a!)

int main(void) {
  for (int i = 0; i < 2048; i++) {
    arr_a[i] = (uint64_t)i * 3ULL + 7ULL;
    arr_b[i] = (uint64_t)i * 5ULL + 11ULL;
  }
  uint64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
  // Phase A: 32B-apart dual loads (arr_a[i] vs arr_a[i+4] -> SAME bank in 4-Bank PA[4:3], DIFF bank in 8-Bank PA[5:3]!)
  for (int rep = 0; rep < 16; rep++) {
    for (int i = 0; i < 1024; i += 8) {
      uint64_t a0 = arr_a[i];
      uint64_t a4 = arr_a[i + 4]; // +32B -> conflicts with a0 on 4-Bank!
      uint64_t a1 = arr_a[i + 1];
      uint64_t a5 = arr_a[i + 5]; // +32B -> conflicts with a1 on 4-Bank!
      uint64_t a2 = arr_a[i + 2];
      uint64_t a6 = arr_a[i + 6];
      uint64_t a3 = arr_a[i + 3];
      uint64_t a7 = arr_a[i + 7];
      s0 += a0 ^ a4; s1 += a1 ^ a5; s2 += a2 ^ a6; s3 += a3 ^ a7;
    }
  }
  // Phase B: Exact 64B-aligned SoA dual loads (arr_a[i] vs arr_b[i] -> SAME PA[5:3] even on 8-Bank!)
  for (int rep = 0; rep < 16; rep++) {
    for (int i = 0; i < 1024; i += 4) {
      uint64_t x0 = arr_a[i],     y0 = arr_b[i];     // Exact +16KB -> same PA[5:3] AND PA[4:3]!
      uint64_t x1 = arr_a[i + 1], y1 = arr_b[i + 1];
      uint64_t x2 = arr_a[i + 2], y2 = arr_b[i + 2];
      uint64_t x3 = arr_a[i + 3], y3 = arr_b[i + 3];
      s0 += x0 + y0; s1 ^= x1 + y1; s2 += x2 ^ y2; s3 ^= x3 + y3;
    }
  }
  uint64_t acc = s0 ^ s1 ^ s2 ^ s3;
  puts_u("ADV3-"); putc_u('0' + (char)(acc & 7ULL)); putc_u('\n');
  exit_pass();
}

// ============================================================================
// CASE 4: ADV_CRIT_STARVATION — Low-conf noise branches vs true serial critical spine
// ============================================================================
#elif ADV_CASE == 4
static uint64_t __attribute__((aligned(4096))) spine_tab[256];

int main(void) {
  for (int i = 0; i < 256; i++) spine_tab[i] = (uint64_t)((i * 37 + 13) & 255);
  uint64_t spine = 1;
  uint64_t prng  = 0xACE14A539E3779B9ULL;
  uint64_t noise = 0;

  for (int it = 0; it < 2000; it++) {
    // True Zero-Slack Critical Spine: serial dependent load-ALU-load chain (no low-conf branch!)
    uint64_t s1 = spine_tab[spine & 255ULL];
    uint64_t s2 = spine_tab[(s1 + 7ULL) & 255ULL];
    uint64_t s3 = spine_tab[(s2 ^ 0x5AULL) & 255ULL];
    spine = (spine + s3 + 1ULL) & 255ULL;

    // Independent noisy low-confidence 50/50 branches competing for IQ_INT ports!
    prng ^= prng << 13; prng ^= prng >> 7; prng ^= prng << 17;
    uint64_t k = prng;
    __asm__ volatile("" : "+r"(k));
    if (k & 1ULL)  noise += (k >> 8)  ^ 0x11ULL; else noise ^= (k >> 12) + 3ULL;
    if (k & 2ULL)  noise += (k >> 16) ^ 0x22ULL; else noise ^= (k >> 20) + 5ULL;
    if (k & 4ULL)  noise += (k >> 24) ^ 0x33ULL; else noise ^= (k >> 28) + 7ULL;
    if (k & 8ULL)  noise += (k >> 32) ^ 0x44ULL; else noise ^= (k >> 36) + 9ULL;
  }
  uint64_t acc = spine ^ noise;
  puts_u("ADV4-"); putc_u('0' + (char)(acc & 7ULL)); putc_u('\n');
  exit_pass();
}

// ============================================================================
// CASE 5: ADV_ASYM_COST_TRAP — 50/50 branch: 2-op cheap side vs 8-load cold toxic side
// ============================================================================
#elif ADV_CASE == 5
// 512 KB cold arena (> 256 KB L2) so wrong-path speculation into Side B launches
// 8 real L1/L2/DRAM misses and floods MSHRs!
static uint64_t __attribute__((aligned(4096))) toxic_buf[65536];

int main(void) {
  for (int i = 0; i < 65536; i += 8) toxic_buf[i] = (uint64_t)i * 0x100000001B3ULL;
  uint64_t prng = 0xDEADBEEFCAFEBABEULL;
  uint64_t acc = 0;

  for (int it = 0; it < 1200; it++) {
    prng ^= prng << 13; prng ^= prng >> 7; prng ^= prng << 17;
    // Slight bias (55% Cheap Side A, 45% Toxic Side B) OR 50/50 truly unpredictable!
    uint64_t bit = prng & 1ULL;
    __asm__ volatile("" : "+r"(bit));
    if (bit == 0ULL) {
      // Side A: Ultra-cheap (2 ALU ops, zero cache/MSHR pollution!)
      acc = (acc ^ prng) + 0x1357ULL;
    } else {
      // Side B: Heavy toxic cold memory burst across 8 distinct cache lines in 512 KB!
      uint32_t base = (uint32_t)((prng >> 10) & 0xFFF8U);
      uint64_t v0 = toxic_buf[(base +     0U) & 0xFFF8U];
      uint64_t v1 = toxic_buf[(base +  4096U) & 0xFFF8U];
      uint64_t v2 = toxic_buf[(base +  8192U) & 0xFFF8U];
      uint64_t v3 = toxic_buf[(base + 12288U) & 0xFFF8U];
      uint64_t v4 = toxic_buf[(base + 16384U) & 0xFFF8U];
      uint64_t v5 = toxic_buf[(base + 20480U) & 0xFFF8U];
      uint64_t v6 = toxic_buf[(base + 24576U) & 0xFFF8U];
      uint64_t v7 = toxic_buf[(base + 28672U) & 0xFFF8U];
      acc ^= (v0 + v1) ^ (v2 + v3) ^ (v4 + v5) ^ (v6 + v7);
    }
  }
  puts_u("ADV5-"); putc_u('0' + (char)(acc & 7ULL)); putc_u('\n');
  exit_pass();
}

// ============================================================================
// CASE 6: ADV_FUSION_HEAVY_IF — Multi-use indexed base ptrs + heavy DIV side branch
// ============================================================================
#elif ADV_CASE == 6
static uint64_t __attribute__((aligned(4096))) tbl6[1024];

int main(void) {
  for (int i = 0; i < 1024; i++) tbl6[i] = (uint64_t)(i * 13 + 97);
  uint64_t prng = 0x9E3779B97F4A7C15ULL;
  uint64_t acc = 1;

  for (int it = 0; it < 1500; it++) {
    prng ^= prng << 13; prng ^= prng >> 7; prng ^= prng << 17;
    uint32_t idx = (uint32_t)(prng & 508U);
    // Multi-use scaled pointer (base + idx*8 reused across 3 accesses!) vs single-use indexed load
    uint64_t* ptr = &tbl6[idx];
    uint64_t a = ptr[0];
    uint64_t b = ptr[1];
    ptr[2] = a ^ b ^ (uint64_t)it;
    uint64_t c = tbl6[(idx + 512U) & 1023U]; // Single-use scaled load!
    // Unpredictable branch where ONLY ONE side has expensive DIV (tests predication hazard!)
    uint64_t cond = (prng >> 4) & 3ULL;
    __asm__ volatile("" : "+r"(cond));
    if (cond == 0ULL) {
      // 25% probability, expensive 64-bit DIV (if predicated unconditionally -> 4x wasted DIVs!)
      uint64_t d = (a | 1ULL);
      acc ^= (c * 17ULL) / d;
    } else {
      acc += (a ^ b ^ c);
    }
  }
  puts_u("ADV6-"); putc_u('0' + (char)(acc & 7ULL)); putc_u('\n');
  exit_pass();
}
#endif

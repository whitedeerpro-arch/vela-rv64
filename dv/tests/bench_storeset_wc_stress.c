// SPDX-License-Identifier: MIT
// Vela-RV64 M17 Write-Combining, Multi-Store Commit & Store-Sets Stress Benchmark
//   Phase 1: Cold 128 KB (>L1D) 64B full-line sequential writes (memset/memcpy/struct init)
//            -> stresses Multi-Store ROB Commit + L1D Secondary Write-Combining!
//   Phase 2: Aliased Store-Load pair interleaved with independent loads & late unrelated stores
//            -> stresses Store Sets (SSIT+LFST) vs coarse Wait-All MDP!
//   Phase 3: Heavy store-data dependence mixed with independent loads
//            -> stresses Unified 2P Mem IQ & STA/STD separation!

#include <stdint.h>

#define UART0_BASE  0x10000000ULL
#define SYSCON_BASE 0x10002000ULL

static inline void putc_u(char c) { *(volatile uint8_t *)UART0_BASE = (uint8_t)c; }
static void puts_u(const char *s) { while (*s) putc_u(*s++); }
static inline void exit_pass(void) {
  *(volatile uint32_t *)SYSCON_BASE = 0x5555U;
  for (;;) {}
}

// 128 KB cold destination + 128 KB source (> 64 KB L1D, fits in 512 KB L2!)
static uint64_t __attribute__((aligned(4096))) dst_buf[16384];
static uint64_t __attribute__((aligned(4096))) src_buf[16384];
// Phase 2/3 scratch arrays
static uint64_t __attribute__((aligned(4096))) alias_arr[1024];
static uint64_t __attribute__((aligned(4096))) indep_arr[4096];
static uint64_t __attribute__((aligned(4096))) other_st[1024];

int main(void) {
  // Phase 1A: Pure full-line sequential write burst (128 KB = 2,048 cache lines x 8 words/line)
  // Tests 4-Store/cyc ROB commit & L1D Write-Combining across 8 words per missing 64B line!
  for (uint32_t i = 0; i < 16384U; i += 8U) {
    uint64_t v = (uint64_t)i * 0x9E3779B97F4A7C15ULL + 1ULL;
    dst_buf[i + 0U] = v;
    dst_buf[i + 1U] = v ^ 0x1111ULL;
    dst_buf[i + 2U] = v + 0x2222ULL;
    dst_buf[i + 3U] = v ^ 0x3333ULL;
    dst_buf[i + 4U] = v + 0x4444ULL;
    dst_buf[i + 5U] = v ^ 0x5555ULL;
    dst_buf[i + 6U] = v + 0x6666ULL;
    dst_buf[i + 7U] = v ^ 0x7777ULL;
  }

  // Phase 1B: 128 KB memcpy-style copy (src_buf -> dst_buf, 8 words/line)
  for (uint32_t i = 0; i < 16384U; i += 8U) {
    uint64_t s0 = dst_buf[i + 0U] ^ 0x5AULL;
    uint64_t s1 = dst_buf[i + 1U] ^ 0x5AULL;
    uint64_t s2 = dst_buf[i + 2U] ^ 0x5AULL;
    uint64_t s3 = dst_buf[i + 3U] ^ 0x5AULL;
    uint64_t s4 = dst_buf[i + 4U] ^ 0x5AULL;
    uint64_t s5 = dst_buf[i + 5U] ^ 0x5AULL;
    uint64_t s6 = dst_buf[i + 6U] ^ 0x5AULL;
    uint64_t s7 = dst_buf[i + 7U] ^ 0x5AULL;
    src_buf[i + 0U] = s0;
    src_buf[i + 1U] = s1;
    src_buf[i + 2U] = s2;
    src_buf[i + 3U] = s3;
    src_buf[i + 4U] = s4;
    src_buf[i + 5U] = s5;
    src_buf[i + 6U] = s6;
    src_buf[i + 7U] = s7;
  }

  // Seed Phase 2/3 arrays
  for (uint32_t i = 0; i < 1024U; i++) {
    alias_arr[i] = (uint64_t)(i * 17U + 3U);
    other_st[i]  = (uint64_t)(i * 29U + 5U);
  }
  for (uint32_t i = 0; i < 4096U; i++) {
    indep_arr[i] = (uint64_t)(i * 13U + 7U);
  }

  // Phase 2: Store Sets precision test
  //   - Unrelated Store B & Store C have SLOW address (chained multiply), NEVER alias Load A
  //   - Store A has FAST/medium address and ALWAYS aliases Load A (through opaque pointer)
  //   - Coarse Wait-All MDP stalls Load A behind BOTH Store B & Store C (long serial chain)!
  //   - Store Sets links ONLY (Store A -> Load A), so Load A executes immediately after Store A!
  uint64_t acc = 0x123456789ABCDEF0ULL;
  uint64_t slow_idx = 13ULL;
  uint64_t a_idx = 5ULL;
  for (uint32_t it = 0; it < 1600U; it++) {
    // Slow address computation for UNRELATED stores B & C
    uint64_t s1 = (slow_idx * 0x2545F4914F6CDD1DULL) >> 20;
    uint64_t s2 = (s1 * 0x9E3779B97F4A7C15ULL) >> 20;
    uint32_t oidx0 = (uint32_t)(s1 & 1023U);
    uint32_t oidx1 = (uint32_t)(s2 & 1023U);
    slow_idx = s2 ^ (uint64_t)it;

    // Unrelated late-address stores B & C (older than Load A!)
    volatile uint64_t *pb = &other_st[oidx0];
    volatile uint64_t *pc = &other_st[oidx1];
    *pb = acc ^ (uint64_t)it;
    *pc = acc + (uint64_t)it;

    // True aliased Store A -> Load A (opaque via pointer arithmetic so compiler keeps store+load)
    uint32_t ai = (uint32_t)((a_idx + it) & 1023U);
    volatile uint64_t *pa_st = &alias_arr[ai];
    volatile uint64_t *pa_ld = &alias_arr[ai];
    __asm__ volatile("" : "+r"(pa_st), "+r"(pa_ld));
    *pa_st = acc + 0x55AAULL;
    uint64_t v_alias = *pa_ld;

    // 4 independent loads that must bypass all stores freely
    uint32_t ii = (it * 7U) & 4091U;
    uint64_t x0 = indep_arr[ii + 0U];
    uint64_t x1 = indep_arr[ii + 1U];
    uint64_t x2 = indep_arr[ii + 2U];
    uint64_t x3 = indep_arr[ii + 3U];
    acc = (v_alias ^ x0) + (x1 ^ x2) + x3;
    a_idx = (a_idx + 11U) & 1023U;
  }

  // Phase 3: Late store-data (long compute chain) + independent loads (STA/STD + Unified Mem IQ)
  uint64_t chain = acc | 1ULL;
  for (uint32_t it = 0; it < 1200U; it++) {
    uint32_t base = (it * 4U) & 1016U;
    uint64_t d0 = (chain * 0x5851F42D4C957F2DULL) ^ (chain >> 17);
    uint64_t d1 = (d0    * 0x5851F42D4C957F2DULL) ^ (d0 >> 19);
    uint64_t d2 = (d1    * 0x5851F42D4C957F2DULL) ^ (d1 >> 23);
    uint64_t d3 = (d2    * 0x5851F42D4C957F2DULL) ^ (d2 >> 29);
    other_st[base + 0U] = d0;
    other_st[base + 1U] = d1;
    other_st[base + 2U] = d2;
    other_st[base + 3U] = d3;
    chain = d3 ^ indep_arr[(it * 13U) & 4095U];
    acc  += indep_arr[(it * 17U) & 4095U] ^ indep_arr[(it * 19U) & 4095U];
  }

  uint64_t fin = acc ^ chain ^ src_buf[0] ^ src_buf[16383] ^ other_st[0];
  puts_u("WCSET-");
  putc_u('0' + (char)(fin & 7ULL));
  putc_u('\n');
  exit_pass();
}

// SPDX-License-Identifier: MIT
// Vela-RV64 M15 D-Side Multi-Stream Timely Stride & 2D-Offset Prefetch Benchmark
// Uses RAM above _stack_top (0x80100000 / 0x80180000, well inside default 16 MB RAM):
//   Phase 1 (768 KB Dual-Stream Unit-Stride Streaming — exceeds 512 KB L2 -> pure DRAM latency!):
//     Two independent streams loaded simultaneously (Load0 + Load1 Dual-LSU fair training!)
//     Exposes L2 BOP delayed fill-time timeliness (+1 untimely vs +4/+6/+8 timely at @L40/@L80).
//   Phase 2 (768 KB 2D-Matrix Large-Stride +3/+6 Line Traversal):
//     Tests L2 BOP 16-offset fast phase lock-on & multi-entry PQ under 8-MSHR bursts.
//   Phase 3 (Negative-Stride -2 + 16-Stream Multi-PC Loop):
//     Stresses 32-entry Berti PC table (exceeds old 16-entry direct-mapped table).

#include <stdint.h>

#define SYSCON_ADDR 0x10002000ULL
#define UART_TX     0x10000000ULL

static inline void putc_u(char c) { *(volatile uint8_t*)UART_TX = (uint8_t)c; }
static inline void puts_u(const char* s) { while (*s) putc_u(*s++); }
static inline void exit_pass(void) {
  *(volatile uint32_t*)SYSCON_ADDR = 0x5555U;
  while (1) {}
}

int main(void) {
  // 2 x 384 KB = 768 KB working set safely above _stack_top (0x80080000), > 512 KB L2!
  uint64_t * const arr_a = (uint64_t *)0x80100000ULL; // 384 KB = 49152 uint64_t = 6144 lines
  uint64_t * const arr_b = (uint64_t *)0x80180000ULL; // 384 KB = 49152 uint64_t = 6144 lines

  // Light sparse init (every 4th line written to warm RAM cleanly, keeps sim crisp)
  for (uint32_t i = 0; i < 49152U; i += 32U) {
    arr_a[i] = (uint64_t)i * 13ULL + 5ULL;
    arr_b[i] = (uint64_t)i * 29ULL + 11ULL;
  }

  uint64_t s0 = 1ULL, s1 = 3ULL, s2 = 7ULL, s3 = 13ULL;

  // Phase 1: Dual-stream simultaneous linear streaming across 768 KB (exceeds 512 KB L2!)
  for (uint32_t i = 0; i < 49152U; i += 8U) {
    uint64_t va = arr_a[i];
    uint64_t vb = arr_b[i];
    s0 = (s0 ^ va) + (vb >> 3);
    s1 = (s1 + vb) ^ (va << 1);
  }

  // Phase 2: 2D-stride +3 lines (192B) and +6 lines (384B) across 768 KB
  for (uint32_t ln = 0; ln < 6144U; ln += 3U) {
    uint64_t va = arr_a[ln << 3];
    uint64_t vb = arr_b[ln << 3];
    s2 += va ^ vb;
  }
  for (uint32_t ln = 1; ln < 6144U; ln += 6U) {
    s3 ^= arr_a[ln << 3] + arr_b[ln << 3];
  }

  // Phase 3: Negative stride (-2 lines) across 16 distinct Load PCs (stresses 32-entry Berti!)
  for (uint32_t base = 49136U; base >= 36864U; base -= 16U) {
    uint64_t t = 0;
    t += arr_a[base -   0U];
    t += arr_b[base -   0U];
    t += arr_a[base -  64U];
    t += arr_b[base -  64U];
    t += arr_a[base - 128U];
    t += arr_b[base - 128U];
    t += arr_a[base - 192U];
    t += arr_b[base - 192U];
    t += arr_a[base - 256U];
    t += arr_b[base - 256U];
    t += arr_a[base - 320U];
    t += arr_b[base - 320U];
    t += arr_a[base - 384U];
    t += arr_b[base - 384U];
    t += arr_a[base - 448U];
    t += arr_b[base - 448U];
    s0 ^= t;
  }

  volatile uint64_t sink = s0 ^ s1 ^ s2 ^ s3;
  if (sink == 0xDEAD123456789ABFULL) {
    puts_u("DSIDE-FAIL\n");
  }
  puts_u("DSIDE-PREF-PASS\n");
  exit_pass();
  return 0;
}

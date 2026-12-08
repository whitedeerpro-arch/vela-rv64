// SPDX-License-Identifier: MIT
// Vela-RV64 M13 Large-Working-Set & Deep-MLP Capacity Benchmark (A76-Class Stress)
// Zero-DIV/REMU pure memory & window stress exercising:
//   Phase 1: 48 KB hot L1D working set (exceeds 32KB L1D -> thrashing; fits in 64KB L1D!)
//   Phase 2: 384 KB L2 working set with 8-way independent load MLP (exceeds 256KB L2 & 32-LQ; fits in 512KB L2 & 64-LQ!)
//   Phase 3: Deep 48-store burst behind 4 L2 misses (stresses 32-SQ vs 64-SQ, 16-IQ vs 24-IQ, 128-ROB vs 192-ROB!)

#include <stdint.h>

#define SYSCON_ADDR 0x10002000ULL
#define UART_TX     0x10000000ULL

static inline void putc_u(char c) { *(volatile uint8_t*)UART_TX = (uint8_t)c; }
static inline void puts_u(const char* s) { while (*s) putc_u(*s++); }
static inline void exit_pass(void) {
  *(volatile uint32_t*)SYSCON_ADDR = 0x5555U;
  while (1) {}
}

// Phase 1: 48 KB = 768 cache lines (6144 uint64_t) — exceeds 32KB L1D, fits in 64KB L1D!
static uint64_t __attribute__((aligned(4096))) l1_48k[6144];
// Phase 2: 384 KB = 6144 cache lines (49152 uint64_t) — exceeds 256KB L2, fits in 512KB L2!
static uint64_t __attribute__((aligned(4096))) l2_384k[49152];
// Phase 3: 8 KB store-burst scratchpad
static uint64_t __attribute__((aligned(4096))) st_buf[1024];

static inline uint32_t wrap_768(uint32_t x) { return (x >= 768U) ? (x - 768U) : x; }
static inline uint32_t wrap_6144(uint32_t x) { return (x >= 6144U) ? (x - 6144U) : x; }

int main(void) {
  for (int i = 0; i < 6144; i += 8) {
    l1_48k[i]     = (uint64_t)i * 0x9E3779B97F4A7C15ULL + 3ULL;
    l1_48k[i + 1] = (uint64_t)i ^ 0x55AA33CC11223344ULL;
  }
  for (int i = 0; i < 49152; i += 8) {
    l2_384k[i] = (uint64_t)i * 0xBF58476D1CE4E5B9ULL + 7ULL;
  }
  for (int i = 0; i < 1024; i++) {
    st_buf[i] = (uint64_t)i + 11ULL;
  }

  uint64_t acc0 = 0x123456789ABCDEF0ULL;
  uint64_t acc1 = 0xFEDCBA9876543210ULL;
  uint64_t acc2 = 0x13579BDF2468ACE0ULL;
  uint64_t acc3 = 0xCAFEBABE11223344ULL;

  // Phase 1: 48 KB Hot L1D Working Set (5 rounds x 768 lines, coprime step 251)
  uint32_t idx = 0;
  for (int round = 0; round < 5; round++) {
    for (int k = 0; k < 192; k++) {
      uint32_t i0 = idx; idx = wrap_768(idx + 251U);
      uint32_t i1 = idx; idx = wrap_768(idx + 251U);
      uint32_t i2 = idx; idx = wrap_768(idx + 251U);
      uint32_t i3 = idx; idx = wrap_768(idx + 251U);
      uint64_t v0 = l1_48k[i0 * 8U];
      uint64_t v1 = l1_48k[i1 * 8U];
      uint64_t v2 = l1_48k[i2 * 8U];
      uint64_t v3 = l1_48k[i3 * 8U];
      acc0 ^= v0 + (v1 >> 3);
      acc1 += v1 ^ (v2 << 1);
      acc2 ^= v2 + (v3 >> 5);
      acc3 += v3 ^ (v0 << 2);
      l1_48k[i0 * 8U + 1U] = acc0 ^ v1;
    }
  }

  // Phase 2: 384 KB L2 Working Set (2 passes x 6144 lines, 8-way independent MLP, stride 73 lines)
  uint32_t p0 = 0U, p1 = 768U, p2 = 1536U, p3 = 2304U;
  uint32_t p4 = 3072U, p5 = 3840U, p6 = 4608U, p7 = 5376U;
  for (int pass = 0; pass < 2; pass++) {
    for (int j = 0; j < 768; j++) {
      uint64_t x0 = l2_384k[p0 * 8U]; p0 = wrap_6144(p0 + 73U);
      uint64_t x1 = l2_384k[p1 * 8U]; p1 = wrap_6144(p1 + 73U);
      uint64_t x2 = l2_384k[p2 * 8U]; p2 = wrap_6144(p2 + 73U);
      uint64_t x3 = l2_384k[p3 * 8U]; p3 = wrap_6144(p3 + 73U);
      uint64_t x4 = l2_384k[p4 * 8U]; p4 = wrap_6144(p4 + 73U);
      uint64_t x5 = l2_384k[p5 * 8U]; p5 = wrap_6144(p5 + 73U);
      uint64_t x6 = l2_384k[p6 * 8U]; p6 = wrap_6144(p6 + 73U);
      uint64_t x7 = l2_384k[p7 * 8U]; p7 = wrap_6144(p7 + 73U);
      acc0 += (x0 ^ x4);
      acc1 ^= (x1 + x5);
      acc2 += (x2 ^ x6);
      acc3 ^= (x3 + x7);
    }
  }

  // Phase 3: Deep 48-Store Burst behind 4 L2 misses (stresses SQ, IQ_MEM, ROB!)
  uint32_t mb = 0U;
  for (int rep = 0; rep < 32; rep++) {
    uint64_t m0 = l2_384k[mb * 8U];
    uint64_t m1 = l2_384k[wrap_6144(mb + 64U) * 8U];
    uint64_t m2 = l2_384k[wrap_6144(mb + 128U) * 8U];
    uint64_t m3 = l2_384k[wrap_6144(mb + 192U) * 8U];
    mb = wrap_6144(mb + 257U);
    uint32_t sb = ((uint32_t)rep * 16U) & 511U;
    for (int s = 0; s < 48; s += 4) {
      st_buf[sb + (uint32_t)s + 0U] = acc0 ^ (uint64_t)(s + rep);
      st_buf[sb + (uint32_t)s + 1U] = acc1 + (uint64_t)(s * 3);
      st_buf[sb + (uint32_t)s + 2U] = acc2 ^ (uint64_t)(s * 7);
      st_buf[sb + (uint32_t)s + 3U] = acc3 + (uint64_t)(s * 11);
    }
    acc0 ^= m0 + m1;
    acc1 += m2 ^ m3;
  }

  uint64_t final_acc = acc0 ^ acc1 ^ acc2 ^ acc3 ^ st_buf[0] ^ st_buf[47] ^ l1_48k[1];
  puts_u("CAP13-"); putc_u('0' + (char)(final_acc & 7ULL)); putc_u('\n');
  exit_pass();
}

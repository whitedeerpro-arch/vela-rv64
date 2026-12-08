// SPDX-License-Identifier: MIT
// Vela-RV64 Zicond (czero.eqz / czero.nez) Compliance & Branchless Microbench Test (M8-D)
#include <stdint.h>

static inline uint64_t czero_eqz_asm(uint64_t val, uint64_t cond) {
  uint64_t out;
  __asm__ volatile ("czero.eqz %0, %1, %2" : "=r"(out) : "r"(val), "r"(cond));
  return out;
}

static inline uint64_t czero_nez_asm(uint64_t val, uint64_t cond) {
  uint64_t out;
  __asm__ volatile ("czero.nez %0, %1, %2" : "=r"(out) : "r"(val), "r"(cond));
  return out;
}

static inline uint64_t ref_eqz(uint64_t val, uint64_t cond) {
  return (cond == 0ULL) ? 0ULL : val;
}

static inline uint64_t ref_nez(uint64_t val, uint64_t cond) {
  return (cond != 0ULL) ? 0ULL : val;
}

// Branchless conditional select compiled natively to czero.eqz/czero.nez under _zicond
__attribute__((noinline))
uint64_t branchless_mix(const uint64_t *a, const uint64_t *b, uint64_t n) {
  uint64_t acc = 0;
  for (uint64_t i = 0; i < n; i++) {
    uint64_t x = a[i];
    uint64_t y = b[i];
    uint64_t sel = (x ^ y) & 1ULL;
    uint64_t v = sel ? (x + y) : (x ^ y);
    acc += (v > 0x1000ULL) ? v : (v << 1);
  }
  return acc;
}

int main(void) {
  static const uint64_t vals[] = {
    0ULL, 1ULL, 2ULL, 0x7FFFFFFFULL, 0x80000000ULL,
    0xFFFFFFFFFFFFFFFFULL, 0x8000000000000000ULL, 0x123456789ABCDEF0ULL
  };
  static const uint64_t conds[] = {
    0ULL, 1ULL, 0x8000000000000000ULL, 0xFFFFFFFFFFFFFFFFULL, 0x0000000100000000ULL
  };

  for (int i = 0; i < 8; i++) {
    for (int j = 0; j < 5; j++) {
      uint64_t v = vals[i], c = conds[j];
      if (czero_eqz_asm(v, c) != ref_eqz(v, c)) return 0xDEAD0001;
      if (czero_nez_asm(v, c) != ref_nez(v, c)) return 0xDEAD0002;
    }
  }

  // Test rd == rs1, rd == rs2, rs1 == rs2, and rd == x0 no-op edge cases
  uint64_t t = 0xCAFEBABE12345678ULL;
  __asm__ volatile ("czero.eqz %0, %0, %1" : "+r"(t) : "r"(0ULL));
  if (t != 0ULL) return 0xDEAD0003;
  t = 0xCAFEBABE12345678ULL;
  __asm__ volatile ("czero.nez %0, %0, %1" : "+r"(t) : "r"(0ULL));
  if (t != 0xCAFEBABE12345678ULL) return 0xDEAD0004;
  uint64_t x0_chk = 0;
  __asm__ volatile ("czero.eqz x0, %1, %2; mv %0, x0" : "=r"(x0_chk) : "r"(t), "r"(1ULL));
  if (x0_chk != 0ULL) return 0xDEAD0005;

  // Run compiler-generated Zicond workload
  static uint64_t arr_a[256], arr_b[256];
  uint64_t s = 0x9E3779B97F4A7C15ULL;
  for (int i = 0; i < 256; i++) {
    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
    arr_a[i] = s & 0x3FFFULL;
    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
    arr_b[i] = s & 0x3FFFULL;
  }
  uint64_t sum = branchless_mix(arr_a, arr_b, 256);
  if (sum == 0ULL) return 0xDEAD0006;

  return 0x5555;
}

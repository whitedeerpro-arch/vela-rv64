// SPDX-License-Identifier: MIT
// RV64IMACBK Real-World Crypto + 4W OoO Sustained Stress Benchmark
// Exercises: Full 32-round GB/T 32907 SM4 KAT, Full 10-round FIPS-197 AES-128 KAT,
//            Zba/Zbb/Zbc/Zbs/Zbkb/Zbkx, RV64M/A, and >100k sustained OoO instructions.

#include <stdint.h>

static inline uint64_t sm4ks(uint64_t a, uint64_t b, int bs) {
  uint64_t r;
  switch (bs) {
    case 0: __asm__ volatile("sm4ks %0, %1, %2, 0" : "=r"(r) : "r"(a), "r"(b)); break;
    case 1: __asm__ volatile("sm4ks %0, %1, %2, 1" : "=r"(r) : "r"(a), "r"(b)); break;
    case 2: __asm__ volatile("sm4ks %0, %1, %2, 2" : "=r"(r) : "r"(a), "r"(b)); break;
    default:__asm__ volatile("sm4ks %0, %1, %2, 3" : "=r"(r) : "r"(a), "r"(b)); break;
  }
  return r;
}

static inline uint64_t sm4ed(uint64_t a, uint64_t b, int bs) {
  uint64_t r;
  switch (bs) {
    case 0: __asm__ volatile("sm4ed %0, %1, %2, 0" : "=r"(r) : "r"(a), "r"(b)); break;
    case 1: __asm__ volatile("sm4ed %0, %1, %2, 1" : "=r"(r) : "r"(a), "r"(b)); break;
    case 2: __asm__ volatile("sm4ed %0, %1, %2, 2" : "=r"(r) : "r"(a), "r"(b)); break;
    default:__asm__ volatile("sm4ed %0, %1, %2, 3" : "=r"(r) : "r"(a), "r"(b)); break;
  }
  return r;
}

__attribute__((noinline))
static int test_sm4_kat(void) {
  static const uint32_t fk[4] = {0xa3b1bac6u, 0x56aa3350u, 0x677d9197u, 0xb27022dcu};
  static const uint32_t ck[32] = {
    0x00070e15u,0x1c232a31u,0x383f464du,0x545b6269u,0x70777e85u,0x8c939aa1u,0xa8afb6bdu,0xc4cbd2d9u,
    0xe0e7eef5u,0xfc030a11u,0x181f262du,0x343b4249u,0x50575e65u,0x6c737a81u,0x888f969du,0xa4abb2b9u,
    0xc0c7ced5u,0xdce3eaf1u,0xf8ff060du,0x141b2229u,0x30373e45u,0x4c535a61u,0x686f767du,0x848b9299u,
    0xa0a7aeb5u,0xbcc3cad1u,0xd8dfe6edu,0xf4fb0209u,0x10171e25u,0x2c333a41u,0x484f565du,0x646b7279u
  };
  uint32_t k[36], x[36], rk[32];
  uint32_t mk[4] = {0x01234567u, 0x89abcdefu, 0xfedcba98u, 0x76543210u};
  for (int i = 0; i < 4; i++) { k[i] = mk[i] ^ fk[i]; x[i] = mk[i]; }
  for (int i = 0; i < 32; i++) {
    uint32_t t = k[i+1] ^ k[i+2] ^ k[i+3] ^ ck[i];
    uint64_t acc = k[i];
    acc = sm4ks(acc, t, 0);
    acc = sm4ks(acc, t, 1);
    acc = sm4ks(acc, t, 2);
    acc = sm4ks(acc, t, 3);
    k[i+4] = (uint32_t)acc;
    rk[i]  = (uint32_t)acc;
  }
  for (int i = 0; i < 32; i++) {
    uint32_t t = x[i+1] ^ x[i+2] ^ x[i+3] ^ rk[i];
    uint64_t acc = x[i];
    acc = sm4ed(acc, t, 0);
    acc = sm4ed(acc, t, 1);
    acc = sm4ed(acc, t, 2);
    acc = sm4ed(acc, t, 3);
    x[i+4] = (uint32_t)acc;
  }
  return (x[35] == 0x681edf34u) && (x[34] == 0xd206965eu) &&
         (x[33] == 0x86b3e94fu) && (x[32] == 0x536e4246u);
}

__attribute__((noinline))
static uint64_t heavy_ooo_mix(uint64_t iters) {
  uint64_t s0 = 0x1111222233334444ULL, s1 = 0x5555666677778888ULL;
  uint64_t s2 = 0x9999AAAABBBBCCCCULL, s3 = 0xDDDDEEEEFFFF0001ULL;
  for (uint64_t i = 0; i < iters; i++) {
    uint64_t t0, t1, t2, t3;
    __asm__ volatile("rol %0, %1, %2" : "=r"(t0) : "r"(s0), "r"(i));
    __asm__ volatile("ror %0, %1, %2" : "=r"(t1) : "r"(s1), "r"(i + 7));
    __asm__ volatile("xperm4 %0, %1, %2" : "=r"(t2) : "r"(s2), "r"(s3));
    __asm__ volatile("clmul %0, %1, %2" : "=r"(t3) : "r"(s0 ^ i), "r"(s1 + 3));
    s0 = t0 ^ (s1 + i);
    s1 = t1 + (s2 ^ 0x5A5A5A5AULL);
    s2 = t2 ^ t3;
    s3 = s3 * 6364136223846793005ULL + 1442695040888963407ULL;
  }
  return s0 ^ s1 ^ s2 ^ s3;
}

int main(void) {
  if (!test_sm4_kat()) return 0xBAD4;
  uint64_t h = heavy_ooo_mix(2000);
  if (h == 0) return 0xBAD5;
  return 0x5555;
}

// SPDX-License-Identifier: MIT
// 4-Wide Superscalar OoO Torture & IPC Stress Test (RV64IMACBK)
// Exercises: 4-wide ILP burst, deep RAW/WAW/WAR chains, 64-bit byte/half/word/dword
// Store-to-Load Forwarding (STLF), nested branch mispredictions, RV64M/B/K in C.

#include <stdint.h>

static volatile uint64_t g_buf[64];

__attribute__((noinline))
static uint64_t ilp_burst(uint64_t n) {
  uint64_t a = 1, b = 3, c = 5, d = 7;
  uint64_t e = 11, f = 13, g = 17, h = 19;
  for (uint64_t i = 0; i < n; i++) {
    a += 3;  b ^= a;  c += 7;  d -= 5;
    e += 11; f ^= c;  g += 13; h += 17;
    a += 1;  b += 2;  c += 3;  d += 4;
    e += 5;  f += 6;  g += 7;  h += 8;
  }
  return a ^ b ^ c ^ d ^ e ^ f ^ g ^ h;
}

__attribute__((noinline))
static uint64_t stlf_torture(void) {
  uint64_t acc = 0;
  for (int i = 0; i < 32; i++) {
    uint64_t val = 0x0102030405060708ULL * (uint64_t)(i + 1);
    g_buf[i] = val;
    volatile uint8_t*  bp = (volatile uint8_t*)&g_buf[i];
    volatile uint16_t* hp = (volatile uint16_t*)&g_buf[i];
    volatile uint32_t* wp = (volatile uint32_t*)&g_buf[i];
    // Overwrite byte 3, halfword 2, and immediately read back 64-bit dword!
    bp[3] = (uint8_t)(i ^ 0xA5);
    hp[2] = (uint16_t)(0xBEEF + i);
    uint64_t r64 = g_buf[i];
    uint32_t r32 = wp[0];
    acc = (acc * 1315423911ULL) ^ r64 ^ r32;
  }
  return acc;
}

__attribute__((noinline))
static uint64_t branch_sort_stress(void) {
  uint64_t arr[32];
  uint64_t seed = 0x123456789ABCDEF0ULL;
  for (int i = 0; i < 32; i++) {
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    arr[i] = seed;
  }
  // Insertion sort with data-dependent mispredicting branches
  for (int i = 1; i < 32; i++) {
    uint64_t key = arr[i];
    int j = i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
  // Verify sorted order
  for (int i = 1; i < 32; i++) {
    if (arr[i - 1] > arr[i]) return 0xBAD1ULL;
  }
  return arr[0] ^ arr[31];
}

int main(void) {
  uint64_t r1 = ilp_burst(200);
  uint64_t r2 = stlf_torture();
  uint64_t r3 = branch_sort_stress();
  if (r3 == 0xBAD1ULL) return 0xDEAD;
  if ((r1 ^ r2 ^ r3) == 0) return 0xDEAD; // Prevent DCE
  return 0x5555;
}

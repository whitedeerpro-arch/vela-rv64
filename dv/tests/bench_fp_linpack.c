// SPDX-License-Identifier: MIT
// Vela-RV64 M5A RV64FD Floating-Point Benchmark (DGEMM + SAXPY + Norm/Div-Sqrt)
// Exercises real GCC -O2 -march=rv64imafdc... -mabi=lp64d code generation:
//   Kernel 1: 8x8 Double-Precision Matrix Multiply (DGEMM, 4-way unrolled FMADD.D)
//   Kernel 2: 256-Element Single-Precision SAXPY (FMADD.S + FLW/FSW NaN-boxing)
//   Kernel 3: 64-Element Vector Reciprocal-Sqrt Normalization (FSQRT.D + FDIV.D + FMADD.D)

#include <stdint.h>

#define UART0_BASE  0x10000000ULL
#define SYSCON_BASE 0x10002000ULL

static inline void uart_putc(char c) {
  *(volatile uint8_t *)UART0_BASE = (uint8_t)c;
}
static void uart_puts(const char *s) {
  while (*s) uart_putc(*s++);
}
static void uart_put_u64(uint64_t v) {
  char buf[24];
  int n = 0;
  if (v == 0) { uart_putc('0'); return; }
  while (v > 0) { buf[n++] = (char)('0' + (v % 10)); v /= 10; }
  while (n--) uart_putc(buf[n]);
}
static void uart_put_hex64(uint64_t v) {
  static const char hex[] = "0123456789abcdef";
  uart_puts("0x");
  for (int i = 60; i >= 0; i -= 4) uart_putc(hex[(v >> i) & 0xFULL]);
}
static inline uint64_t rdcycle(void) {
  uint64_t v;
  __asm__ volatile("csrr %0, mcycle" : "=r"(v));
  return v;
}
static inline uint64_t rdinstret(void) {
  uint64_t v;
  __asm__ volatile("csrr %0, minstret" : "=r"(v));
  return v;
}
static inline uint64_t d2u(double d) {
  union { double d; uint64_t u; } x;
  x.d = d;
  return x.u;
}
static inline uint32_t f2u(float f) {
  union { float f; uint32_t u; } x;
  x.f = f;
  return x.u;
}

static double matA[8][8];
static double matB[8][8];
static double matC[8][8];
static float  vecX[256];
static float  vecY[256];
static double vecD[64];

static __attribute__((noinline)) void run_dgemm_8x8(void) {
  for (int i = 0; i < 8; i++) {
    for (int j = 0; j < 8; j += 4) {
      double c0 = matC[i][j + 0];
      double c1 = matC[i][j + 1];
      double c2 = matC[i][j + 2];
      double c3 = matC[i][j + 3];
      for (int k = 0; k < 8; k++) {
        double a = matA[i][k];
        c0 += a * matB[k][j + 0];
        c1 += a * matB[k][j + 1];
        c2 += a * matB[k][j + 2];
        c3 += a * matB[k][j + 3];
      }
      matC[i][j + 0] = c0;
      matC[i][j + 1] = c1;
      matC[i][j + 2] = c2;
      matC[i][j + 3] = c3;
    }
  }
}

static __attribute__((noinline)) void run_saxpy_256(float alpha) {
  for (int i = 0; i < 256; i += 4) {
    vecY[i + 0] = alpha * vecX[i + 0] + vecY[i + 0];
    vecY[i + 1] = alpha * vecX[i + 1] + vecY[i + 1];
    vecY[i + 2] = alpha * vecX[i + 2] + vecY[i + 2];
    vecY[i + 3] = alpha * vecX[i + 3] + vecY[i + 3];
  }
}

static __attribute__((noinline)) double run_norm_64(void) {
  double sum_sq = 0.0;
  for (int i = 0; i < 64; i++) {
    sum_sq += vecD[i] * vecD[i];
  }
  double norm;
  __asm__ volatile("fsqrt.d %0, %1" : "=f"(norm) : "f"(sum_sq));
  double inv = 1.0 / norm;
  double check = 0.0;
  for (int i = 0; i < 64; i++) {
    vecD[i] *= inv;
    check += vecD[i] * vecD[i];
  }
  return check;
}

int main(void) {
  // Deterministic initialization (exact binary fractions + non-trivial values)
  for (int i = 0; i < 8; i++) {
    for (int j = 0; j < 8; j++) {
      matA[i][j] = (double)((i + 1) * 3 + (j + 1)) * 0.125;
      matB[i][j] = (double)((i + 2) * 5 - (j + 1)) * 0.0625;
      matC[i][j] = 0.0;
    }
  }
  for (int i = 0; i < 256; i++) {
    vecX[i] = (float)(i + 1) * 0.25f;
    vecY[i] = (float)(256 - i) * 0.5f;
  }
  for (int i = 0; i < 64; i++) {
    vecD[i] = (double)(i + 1) * 0.375;
  }

  // Kernel 1: 8x8 DGEMM (4 iterations = 2048 FMADD.D = 4096 DP FLOPs)
  uint64_t c0 = rdcycle(), i0 = rdinstret();
  for (int rep = 0; rep < 4; rep++) run_dgemm_8x8();
  uint64_t c1 = rdcycle(), i1 = rdinstret();

  // Kernel 2: 256-elem SAXPY (8 iterations = 2048 FMADD.S = 4096 SP FLOPs)
  uint64_t c2 = rdcycle(), i2 = rdinstret();
  for (int rep = 0; rep < 8; rep++) run_saxpy_256(1.375f);
  uint64_t c3 = rdcycle(), i3 = rdinstret();

  // Kernel 3: 64-elem Euclidean Norm (FSQRT.D + FDIV.D + FMADD.D)
  uint64_t c4 = rdcycle(), i4 = rdinstret();
  double norm_chk = run_norm_64();
  uint64_t c5 = rdcycle(), i5 = rdinstret();

  // Compute exact bit checksums
  uint64_t hash_d = 0;
  for (int i = 0; i < 8; i++)
    for (int j = 0; j < 8; j++)
      hash_d = (hash_d * 1315423911ULL) ^ d2u(matC[i][j]);

  uint64_t hash_s = 0;
  for (int i = 0; i < 256; i++)
    hash_s = (hash_s * 1315423911ULL) ^ (uint64_t)f2u(vecY[i]);

  // Verify mathematical invariants:
  // 1) DGEMM matC[0][0] > 10.0 and matC[7][7] > 10.0
  // 2) Normalized vector sum-of-squares |norm_chk - 1.0| < 1e-12
  double err = norm_chk - 1.0;
  if (err < 0.0) err = -err;
  int ok = (err < 1e-12) && (matC[0][0] > 10.0) && (matC[7][7] > 10.0) &&
           (vecY[0] > 100.0f) && (hash_d != 0) && (hash_s != 0);

  uart_puts("[M5A FP] DGEMM8x8x4: cyc="); uart_put_u64(c1 - c0);
  uart_puts(" inst="); uart_put_u64(i1 - i0);
  uart_puts(" hash="); uart_put_hex64(hash_d);
  uart_puts("\n[M5A FP] SAXPY256x8: cyc="); uart_put_u64(c3 - c2);
  uart_puts(" inst="); uart_put_u64(i3 - i2);
  uart_puts(" hash="); uart_put_hex64(hash_s);
  uart_puts("\n[M5A FP] NORM64:     cyc="); uart_put_u64(c5 - c4);
  uart_puts(" inst="); uart_put_u64(i5 - i4);
  uart_puts(" chk="); uart_put_hex64(d2u(norm_chk));
  uart_puts(ok ? "\n[M5A FP] FP-OK\n" : "\n[M5A FP] FP-FAIL\n");

  return ok ? 0x5555 : 0xDEAD;
}

// SPDX-License-Identifier: MIT
// Vela-RV64 M14B Real GCC 15.2.0 RVV 1.0 Commercial + Gather/Scatter Suite
// Runs on real Vvela_soc_top RTL (4W OoO + vela_vpu128 VLEN=128 + vdot4 + BKU64 + FPU64)
// with bit-exact lockstep RVFI Diff-Test (diff_err == 0) and exact dataset/checksum parity
// against dv/tests/bench_var_commercial.c (VAR0 Scalar Baseline).

#include <stdint.h>
#include <stddef.h>
#include <riscv_vector.h>

#define UART0_BASE  0x10000000ULL
#define SYSCON_BASE 0x10002000ULL

void *memset(void *dst, int c, size_t n) {
  volatile uint8_t *p = (volatile uint8_t *)dst;
  for (size_t i = 0; i < n; i++) p[i] = (uint8_t)c;
  return dst;
}
void *memcpy(void *dst, const void *src, size_t n) {
  uint8_t *d = (uint8_t *)dst;
  const uint8_t *s = (const uint8_t *)src;
  for (size_t i = 0; i < n; i++) d[i] = s[i];
  return dst;
}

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
  __asm__ volatile("csrr %0, mcycle" : "=r"(v) :: "memory");
  return v;
}
static inline uint64_t rdinstret(void) {
  uint64_t v;
  __asm__ volatile("csrr %0, minstret" : "=r"(v) :: "memory");
  return v;
}
static inline uint32_t f2u(float f) {
  union { float f; uint32_t u; } x;
  x.f = f;
  return x.u;
}

// ----------------------------------------------------------------------------
// Identical Static Datasets as bench_var_commercial.c (1:1 Checksum Parity)
// ----------------------------------------------------------------------------
static float    aud_in[288]   __attribute__((aligned(64)));
static float    aud_out[256]  __attribute__((aligned(64)));
static float    aud_taps[16]  __attribute__((aligned(64)));

static uint32_t cc_out[256]   __attribute__((aligned(64)));
static uint8_t  aes_buf[512]  __attribute__((aligned(64)));
static uint64_t aes_rk[22]    __attribute__((aligned(64)));

static uint8_t  json_buf[2048] __attribute__((aligned(64)));
static uint16_t json_idx[1024] __attribute__((aligned(64)));

static uint8_t  cpy_src[2048] __attribute__((aligned(64)));
static uint8_t  cpy_dst[2048] __attribute__((aligned(64)));

static int8_t   ai_w[16][256] __attribute__((aligned(64)));
static int8_t   ai_x[256]     __attribute__((aligned(64)));
static int32_t  ai_y[16]      __attribute__((aligned(64)));

static float    norm_x[256]   __attribute__((aligned(64)));
static float    norm_w[256]   __attribute__((aligned(64)));
static float    norm_y[256]   __attribute__((aligned(64)));

static int32_t  db_key[1024]  __attribute__((aligned(64)));
static int32_t  db_val[1024]  __attribute__((aligned(64)));
static int32_t  db_out[1024]  __attribute__((aligned(64)));

static uint8_t  hist_unif[2048]   __attribute__((aligned(64)));
static uint8_t  hist_zipf[2048]   __attribute__((aligned(64)));
static uint32_t hist_bins[4][256] __attribute__((aligned(64)));
static uint32_t hist_tag[256]     __attribute__((aligned(64)));

static uint32_t lut_64k[16384] __attribute__((aligned(64)));
static uint16_t lut_idx[1024]  __attribute__((aligned(64)));

// ----------------------------------------------------------------------------
// K01: Audio DSP — 4xFP32 RVV FIR + Scalar Stereo Biquad IIR
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k01_audio_fir_biquad_rvv(void) {
  size_t vl = __riscv_vsetvl_e32m4(16);
  for (int n = 0; n < 256; n += (int)vl) {
    vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, vl);
    for (int k = 0; k < 16; k++) {
      vfloat32m4_t vx = __riscv_vle32_v_f32m4(&aud_in[n + k], vl);
      acc = __riscv_vfmacc_vf_f32m4(acc, aud_taps[k], vx, vl);
    }
    __riscv_vse32_v_f32m4(&aud_out[n], acc, vl);
  }
  // Stereo Biquad IIR (tight depth-2 recurrence -> scalar FPU64)
  float lx1 = 0.0f, lx2 = 0.0f, ly1 = 0.0f, ly2 = 0.0f;
  float rx1 = 0.0f, rx2 = 0.0f, ry1 = 0.0f, ry2 = 0.0f;
  const float b0 = 0.25f, b1 = 0.50f, b2 = 0.25f, a1 = -0.35f, a2 = 0.12f;
  for (int n = 0; n < 256; n += 2) {
    float xl = aud_out[n];
    float xr = aud_out[n + 1];
    float yl = b0 * xl + b1 * lx1 + b2 * lx2 - a1 * ly1 - a2 * ly2;
    float yr = b0 * xr + b1 * rx1 + b2 * rx2 - a1 * ry1 - a2 * ry2;
    lx2 = lx1; lx1 = xl; ly2 = ly1; ly1 = yl;
    rx2 = rx1; rx1 = xr; ry2 = ry1; ry1 = yr;
    aud_out[n]     = yl;
    aud_out[n + 1] = yr;
  }
  return (uint64_t)f2u(aud_out[254]) ^ ((uint64_t)f2u(aud_out[255]) << 32);
}

// ----------------------------------------------------------------------------
// K02: ChaCha20 Stream Crypto — 4-Block Parallel 4x32b SIMD (zero cross-lane!)
// ----------------------------------------------------------------------------
#define VROTL32(v, n, vl) __riscv_vor_vv_u32m1( \
  __riscv_vsll_vx_u32m1((v), (n), (vl)), \
  __riscv_vsrl_vx_u32m1((v), (32 - (n)), (vl)), (vl))

#define VQR(a, b, c, d, vl) do { \
  (a) = __riscv_vadd_vv_u32m1((a), (b), (vl)); \
  (d) = __riscv_vxor_vv_u32m1((d), (a), (vl)); (d) = VROTL32((d), 16, (vl)); \
  (c) = __riscv_vadd_vv_u32m1((c), (d), (vl)); \
  (b) = __riscv_vxor_vv_u32m1((b), (c), (vl)); (b) = VROTL32((b), 12, (vl)); \
  (a) = __riscv_vadd_vv_u32m1((a), (b), (vl)); \
  (d) = __riscv_vxor_vv_u32m1((d), (a), (vl)); (d) = VROTL32((d),  8, (vl)); \
  (c) = __riscv_vadd_vv_u32m1((c), (d), (vl)); \
  (b) = __riscv_vxor_vv_u32m1((b), (c), (vl)); (b) = VROTL32((b),  7, (vl)); \
} while (0)

static __attribute__((noinline)) uint64_t k02_chacha20_rvv(void) {
  uint32_t key[16];
  for (int i = 0; i < 16; i++) key[i] = 0x61707865u + (uint32_t)i * 0x01020304u;
  uint64_t chk = 0;
  const size_t vl = __riscv_vsetvl_e32m1(4);
  static const uint32_t lane_off[4] = {0, 1, 2, 3};
  vuint32m1_t voff = __riscv_vle32_v_u32m1(lane_off, vl);

  for (uint32_t blk = 0; blk < 16; blk += 4) {
    vuint32m1_t x0  = __riscv_vmv_v_x_u32m1(key[0],  vl);
    vuint32m1_t x1  = __riscv_vmv_v_x_u32m1(key[1],  vl);
    vuint32m1_t x2  = __riscv_vmv_v_x_u32m1(key[2],  vl);
    vuint32m1_t x3  = __riscv_vmv_v_x_u32m1(key[3],  vl);
    vuint32m1_t x4  = __riscv_vmv_v_x_u32m1(key[4],  vl);
    vuint32m1_t x5  = __riscv_vmv_v_x_u32m1(key[5],  vl);
    vuint32m1_t x6  = __riscv_vmv_v_x_u32m1(key[6],  vl);
    vuint32m1_t x7  = __riscv_vmv_v_x_u32m1(key[7],  vl);
    vuint32m1_t x8  = __riscv_vmv_v_x_u32m1(key[8],  vl);
    vuint32m1_t x9  = __riscv_vmv_v_x_u32m1(key[9],  vl);
    vuint32m1_t x10 = __riscv_vmv_v_x_u32m1(key[10], vl);
    vuint32m1_t x11 = __riscv_vmv_v_x_u32m1(key[11], vl);
    vuint32m1_t ctr = __riscv_vadd_vx_u32m1(voff, blk, vl);
    vuint32m1_t x12 = ctr;
    vuint32m1_t x13 = __riscv_vmv_v_x_u32m1(key[13], vl);
    vuint32m1_t x14 = __riscv_vmv_v_x_u32m1(key[14], vl);
    vuint32m1_t x15 = __riscv_vmv_v_x_u32m1(key[15], vl);

    for (int r = 0; r < 10; r++) {
      VQR(x0, x4, x8,  x12, vl); VQR(x1, x5, x9,  x13, vl);
      VQR(x2, x6, x10, x14, vl); VQR(x3, x7, x11, x15, vl);
      VQR(x0, x5, x10, x15, vl); VQR(x1, x6, x11, x12, vl);
      VQR(x2, x7, x8,  x13, vl); VQR(x3, x4, x9,  x14, vl);
    }

    // Store 4 blocks (word 0..15) cleanly using unit-stride temp buffer -> cc_out
    uint32_t w0[4], w15[4];
    x0  = __riscv_vadd_vx_u32m1(x0,  key[0],  vl);
    x1  = __riscv_vadd_vx_u32m1(x1,  key[1],  vl);
    x2  = __riscv_vadd_vx_u32m1(x2,  key[2],  vl);
    x3  = __riscv_vadd_vx_u32m1(x3,  key[3],  vl);
    x4  = __riscv_vadd_vx_u32m1(x4,  key[4],  vl);
    x5  = __riscv_vadd_vx_u32m1(x5,  key[5],  vl);
    x6  = __riscv_vadd_vx_u32m1(x6,  key[6],  vl);
    x7  = __riscv_vadd_vx_u32m1(x7,  key[7],  vl);
    x8  = __riscv_vadd_vx_u32m1(x8,  key[8],  vl);
    x9  = __riscv_vadd_vx_u32m1(x9,  key[9],  vl);
    x10 = __riscv_vadd_vx_u32m1(x10, key[10], vl);
    x11 = __riscv_vadd_vx_u32m1(x11, key[11], vl);
    x12 = __riscv_vadd_vv_u32m1(x12, ctr,     vl);
    x13 = __riscv_vadd_vx_u32m1(x13, key[13], vl);
    x14 = __riscv_vadd_vx_u32m1(x14, key[14], vl);
    x15 = __riscv_vadd_vx_u32m1(x15, key[15], vl);

    uint32_t *o = &cc_out[blk * 16];
    __riscv_vse32_v_u32m1(o +  0, x0,  vl); __riscv_vse32_v_u32m1(o +  4, x1,  vl);
    __riscv_vse32_v_u32m1(o +  8, x2,  vl); __riscv_vse32_v_u32m1(o + 12, x3,  vl);
    __riscv_vse32_v_u32m1(o + 16, x4,  vl); __riscv_vse32_v_u32m1(o + 20, x5,  vl);
    __riscv_vse32_v_u32m1(o + 24, x6,  vl); __riscv_vse32_v_u32m1(o + 28, x7,  vl);
    __riscv_vse32_v_u32m1(o + 32, x8,  vl); __riscv_vse32_v_u32m1(o + 36, x9,  vl);
    __riscv_vse32_v_u32m1(o + 40, x10, vl); __riscv_vse32_v_u32m1(o + 44, x11, vl);
    __riscv_vse32_v_u32m1(o + 48, x12, vl); __riscv_vse32_v_u32m1(o + 52, x13, vl);
    __riscv_vse32_v_u32m1(o + 56, x14, vl); __riscv_vse32_v_u32m1(o + 60, x15, vl);
    __riscv_vse32_v_u32m1(w0,  x0,  vl);
    __riscv_vse32_v_u32m1(w15, x15, vl);
    for (int j = 0; j < 4; j++) chk ^= ((uint64_t)w0[j] << 32) | w15[j];
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K03b: AES-128 CTR — Native BKU64 Zkne (aes64esm/aes64es)
// ----------------------------------------------------------------------------
static inline uint64_t rv_aes64esm(uint64_t a, uint64_t b) {
  uint64_t r;
  __asm__("aes64esm %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}
static inline uint64_t rv_aes64es(uint64_t a, uint64_t b) {
  uint64_t r;
  __asm__("aes64es %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}
static __attribute__((noinline)) uint64_t k03b_aes128_bku64(void) {
  uint64_t chk = 0;
  const uint64_t *in64 = (const uint64_t *)aes_buf;
  for (int blk = 0; blk < 32; blk++) {
    uint64_t s0 = in64[2*blk]     ^ aes_rk[0];
    uint64_t s1 = in64[2*blk + 1] ^ aes_rk[1];
    for (int r = 1; r <= 9; r++) {
      uint64_t n0 = rv_aes64esm(s0, s1) ^ aes_rk[2*r];
      uint64_t n1 = rv_aes64esm(s1, s0) ^ aes_rk[2*r + 1];
      s0 = n0; s1 = n1;
    }
    uint64_t f0 = rv_aes64es(s0, s1) ^ aes_rk[20];
    uint64_t f1 = rv_aes64es(s1, s0) ^ aes_rk[21];
    chk ^= f0 ^ f1;
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K04: Server simdjson / UTF-8 Scanner (1-Cycle 16x16 vrgather Nibble LUT!)
//      Target structural chars: " (0x22), , (0x2C), : (0x3A), [ (0x5B),
//                               \ (0x5C), ] (0x5D), { (0x7B), } (0x7D)
// ----------------------------------------------------------------------------
static const uint8_t JSON_LO_LUT[16] __attribute__((aligned(16))) = {
  0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x04, 0x48, 0x12, 0xA0, 0x00, 0x00
};
static const uint8_t JSON_HI_LUT[16] __attribute__((aligned(16))) = {
  0x00, 0x00, 0x03, 0x04, 0x00, 0x38, 0x00, 0xC0,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static __attribute__((noinline)) uint64_t k04_simdjson_scan_rvv(void) {
  const size_t vl = __riscv_vsetvl_e8m1(16);
  vuint8m1_t v_lo_lut = __riscv_vle8_v_u8m1(JSON_LO_LUT, vl);
  vuint8m1_t v_hi_lut = __riscv_vle8_v_u8m1(JSON_HI_LUT, vl);
  int cnt = 0;
  int utf8_hi = 0;

  for (int i = 0; i < 2048; i += 16) {
    vuint8m1_t vc  = __riscv_vle8_v_u8m1(&json_buf[i], vl);
    vbool8_t   mhi = __riscv_vmsgtu_vx_u8m1_b8(vc, 0x7Fu, vl);
    utf8_hi += (int)__riscv_vcpop_m_b8(mhi, vl);

    vuint8m1_t lo = __riscv_vand_vx_u8m1(vc, 0x0Fu, vl);
    vuint8m1_t hi = __riscv_vsrl_vx_u8m1(vc, 4, vl);
    vuint8m1_t ml = __riscv_vrgather_vv_u8m1(v_lo_lut, lo, vl);
    vuint8m1_t mh = __riscv_vrgather_vv_u8m1(v_hi_lut, hi, vl);
    vuint8m1_t ma = __riscv_vand_vv_u8m1(ml, mh, vl);
    vbool8_t   ms = __riscv_vmsne_vx_u8m1_b8(ma, 0, vl);

    // Move 16-bit mask to scalar and unpack via BKU64 1-cycle CTZ!
    vuint16m1_t vm16 = __riscv_vreinterpret_v_b8_u16m1(ms);
    uint32_t bits = (uint32_t)__riscv_vmv_x_s_u16m1_u16(vm16);
    while (bits) {
      uint32_t tz = (uint32_t)__builtin_ctz(bits);
      json_idx[cnt++] = (uint16_t)(i + (int)tz);
      bits &= (bits - 1u);
    }
  }
  return ((uint64_t)cnt << 16) ^ (uint64_t)utf8_hi ^ json_idx[cnt > 0 ? cnt - 1 : 0];
}

// ----------------------------------------------------------------------------
// K05: Datacenter Mixed-Size memcpy — Branchless RVV vsetvl_e8m8 (Zero Tail!)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k05_memcpy_mixed_rvv(void) {
  static const uint16_t sizes[16] = {
    16, 24, 32, 20, 48, 64, 52, 28,
    36, 96, 128, 64, 192, 32, 256, 512
  };
  static const uint8_t offs[16] = {
    0, 3, 0, 5, 1, 0, 7, 2, 0, 4, 0, 3, 2, 0, 0, 1
  };
  uint64_t chk = 0;
  for (int rep = 0; rep < 4; rep++) {
    for (int k = 0; k < 16; k++) {
      size_t sz = sizes[k];
      int off = offs[k];
      uint8_t *d = &cpy_dst[off];
      const uint8_t *s = &cpy_src[off + ((k & 3) * 16)];
      uint8_t *dp = d;
      const uint8_t *sp = s;
      size_t n = sz;
      while (n > 0) {
        size_t vl = __riscv_vsetvl_e8m8(n);
        vuint8m8_t v = __riscv_vle8_v_u8m8(sp, vl);
        __riscv_vse8_v_u8m8(dp, v, vl);
        sp += vl; dp += vl; n -= vl;
      }
      chk += d[sz - 1] + d[0];
    }
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K06a: AI Quantized INT8 GEMV — Standard RVV 1.0 (vwmul + vwadd)
// K06b: AI Quantized INT8 GEMV — Operator-Algebra vdot4.vv (16 MACs/cycle!)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k06a_ai_int8_gemv_rvv(void) {
  uint64_t chk = 0;
  const size_t vl16 = __riscv_vsetvl_e8m1(16);
  const size_t vl4  = __riscv_vsetvl_e32m1(4);
  for (int row = 0; row < 16; row++) {
    const int8_t *w = ai_w[row];
    vint32m4_t vacc = __riscv_vmv_v_x_i32m4(0, vl16);
    for (int k = 0; k < 256; k += 16) {
      vint8m1_t  vw = __riscv_vle8_v_i8m1(&w[k], vl16);
      vint8m1_t  vx = __riscv_vle8_v_i8m1(&ai_x[k], vl16);
      vint16m2_t vp = __riscv_vwmul_vv_i16m2(vw, vx, vl16);
      vacc = __riscv_vwadd_wv_i32m4(vacc, vp, vl16);
    }
    vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, vl4);
    vint32m1_t vsum  = __riscv_vredsum_vs_i32m4_i32m1(vacc, vzero, vl16);
    int32_t sum = __riscv_vmv_x_s_i32m1_i32(vsum);
    ai_y[row] = sum;
    chk ^= (uint64_t)(uint32_t)sum + (uint64_t)row * 17u;
  }
  return chk;
}

static __attribute__((noinline)) uint64_t k06b_ai_int8_gemv_vdot4(void) {
  uint64_t chk = 0;
  for (int row = 0; row < 16; row++) {
    const int8_t *w = ai_w[row];
    const int8_t *x = ai_x;
    int32_t sum = 0;
    // Direct ASM inner loop: 16 INT8xINT8->INT32 MACs in ONE 1-cycle vdot4.vv!
    // Encoding: vdot4.vv v3, v2, v1 = 0xA220A1D7 (OPMVV f3=2, f6=0x28, vm=1, vs2=v2, vs1=v1, vd=v3)
    __asm__ volatile(
      "vsetivli zero, 4, e32, m1, ta, ma\n"
      "vmv.v.i  v3, 0\n"
      "vmv.v.i  v4, 0\n"
      "li       t0, 16\n"
      "1:\n"
      "vle32.v  v1, (%[wp])\n"
      "vle32.v  v2, (%[xp])\n"
      ".word    0xA220A1D7\n"
      "addi     %[wp], %[wp], 16\n"
      "addi     %[xp], %[xp], 16\n"
      "addi     t0, t0, -1\n"
      "bnez     t0, 1b\n"
      "vredsum.vs v4, v3, v4\n"
      "vmv.x.s  %[out], v4\n"
      : [wp] "+r"(w), [xp] "+r"(x), [out] "=r"(sum)
      :
      : "t0", "memory"
    );
    ai_y[row] = sum;
    chk ^= (uint64_t)(uint32_t)sum + (uint64_t)row * 17u;
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K07: AI Transformer FP32 RMSNorm + Softmax (4xFP32 Native VPU!)
// ----------------------------------------------------------------------------
static inline float fast_sqrtf(float x) {
  float r;
  __asm__("fsqrt.s %0, %1" : "=f"(r) : "f"(x));
  return r;
}

static __attribute__((noinline)) uint64_t k07_ai_rmsnorm_softmax_rvv(void) {
  const size_t vl16 = __riscv_vsetvl_e32m4(16);
  const size_t vl4  = __riscv_vsetvl_e32m1(4);

  // Pass 1: RMSNorm sum-sq
  vfloat32m4_t vss = __riscv_vfmv_v_f_f32m4(0.0f, vl16);
  for (int i = 0; i < 256; i += 16) {
    vfloat32m4_t vx = __riscv_vle32_v_f32m4(&norm_x[i], vl16);
    vss = __riscv_vfmacc_vv_f32m4(vss, vx, vx, vl16);
  }
  vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, vl4);
  float ss = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(vss, vzero, vl16));
  float inv_rms = 1.0f / fast_sqrtf(ss * (1.0f / 256.0f) + 1e-5f);

  // Scale + Max
  vfloat32m4_t vmx = __riscv_vfmv_v_f_f32m4(-1e30f, vl16);
  for (int i = 0; i < 256; i += 16) {
    vfloat32m4_t vx = __riscv_vle32_v_f32m4(&norm_x[i], vl16);
    vfloat32m4_t vw = __riscv_vle32_v_f32m4(&norm_w[i], vl16);
    vfloat32m4_t vy = __riscv_vfmul_vv_f32m4(__riscv_vfmul_vf_f32m4(vx, inv_rms, vl16), vw, vl16);
    __riscv_vse32_v_f32m4(&norm_y[i], vy, vl16);
    vmx = __riscv_vfmax_vv_f32m4(vmx, vy, vl16);
  }
  vfloat32m1_t vminf = __riscv_vfmv_v_f_f32m1(-1e30f, vl4);
  float mx = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredmax_vs_f32m4_f32m1(vmx, vminf, vl16));

  // Pass 2: Softmax 4-term Horner exp + sum
  vfloat32m4_t ves = __riscv_vfmv_v_f_f32m4(0.0f, vl16);
  for (int i = 0; i < 256; i += 16) {
    vfloat32m4_t vy = __riscv_vle32_v_f32m4(&norm_y[i], vl16);
    vfloat32m4_t vx = __riscv_vfmax_vf_f32m4(__riscv_vfsub_vf_f32m4(vy, mx, vl16), -8.0f, vl16);
    vfloat32m4_t vz = __riscv_vfmul_vf_f32m4(vx, 0.25f, vl16);
    vfloat32m4_t vp = __riscv_vfmadd_vf_f32m4(vz, 0.04166667f, __riscv_vfmv_v_f_f32m4(0.16666667f, vl16), vl16);
    vp = __riscv_vfmadd_vv_f32m4(vp, vz, __riscv_vfmv_v_f_f32m4(0.5f, vl16), vl16);
    vp = __riscv_vfmadd_vv_f32m4(vp, vz, __riscv_vfmv_v_f_f32m4(1.0f, vl16), vl16);
    vp = __riscv_vfmadd_vv_f32m4(vp, vz, __riscv_vfmv_v_f_f32m4(1.0f, vl16), vl16);
    vp = __riscv_vfmul_vv_f32m4(vp, vp, vl16);
    vp = __riscv_vfmul_vv_f32m4(vp, vp, vl16);
    __riscv_vse32_v_f32m4(&norm_y[i], vp, vl16);
    ves = __riscv_vfadd_vv_f32m4(ves, vp, vl16);
  }
  float esum = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(ves, vzero, vl16));
  float inv_sum = 1.0f / esum;
  for (int i = 0; i < 256; i += 16) {
    vfloat32m4_t vy = __riscv_vle32_v_f32m4(&norm_y[i], vl16);
    __riscv_vse32_v_f32m4(&norm_y[i], __riscv_vfmul_vf_f32m4(vy, inv_sum, vl16), vl16);
  }
  return ((uint64_t)f2u(norm_y[0]) << 32) ^ f2u(norm_y[127]);
}

// ----------------------------------------------------------------------------
// K08: Server Columnar DB Filter + Compaction (vcompress.vm + vcpop.m!)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k08_db_filter_pack_rvv(void) {
  const size_t vl = __riscv_vsetvl_e32m4(16);
  int out_n = 0;
  for (int i = 0; i < 1024; i += 16) {
    vint32m4_t vk = __riscv_vle32_v_i32m4(&db_key[i], vl);
    vbool8_t m1 = __riscv_vmsgt_vx_i32m4_b8(vk, 100, vl);
    vbool8_t m2 = __riscv_vmslt_vx_i32m4_b8(vk, 356, vl);
    vbool8_t m  = __riscv_vmand_mm_b8(m1, m2, vl);
    size_t c = __riscv_vcpop_m_b8(m, vl);
    if (c > 0) {
      vint32m4_t vv = __riscv_vle32_v_i32m4(&db_val[i], vl);
      vint32m4_t vp = __riscv_vcompress_vm_i32m4(vv, m, vl);
      __riscv_vse32_v_i32m4(&db_out[out_n], vp, c);
      out_n += (int)c;
    }
  }
  return ((uint64_t)out_n << 32) ^ (uint32_t)(out_n > 0 ? db_out[out_n - 1] : 0);
}

// ----------------------------------------------------------------------------
// K09: Gather/Scatter Red-Team — Live RTL Pure RVV 1.0 Write-ID-Read-Back
//      Histogram vs Scalar 4-Way Privatized Histogram!
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k09_hist_rvv_gs(const uint8_t *src) {
  const size_t vlz = __riscv_vsetvl_e32m4(16);
  vuint32m4_t vz = __riscv_vmv_v_x_u32m4(0, vlz);
  for (int i = 0; i < 256; i += 16) __riscv_vse32_v_u32m4(&hist_bins[0][i], vz, vlz);

  const size_t vl = __riscv_vsetvl_e32m1(4);
  static const uint32_t lane_ids[4] = {1, 2, 3, 4};
  vuint32m1_t vid = __riscv_vle32_v_u32m1(lane_ids, vl);

  for (int i = 0; i < 2048; i += 4) {
    vuint8mf4_t vb8  = __riscv_vle8_v_u8mf4(&src[i], vl);
    vuint32m1_t voff = __riscv_vsll_vx_u32m1(__riscv_vzext_vf4_u32m1(vb8, vl), 2, vl);
    vbool32_t rem = __riscv_vmset_m_b32(vl);
    while (__riscv_vcpop_m_b32(rem, vl) > 0) {
      // Write-ID-Read-Back conflict detection (standard pure RVV 1.0 histogram)
      __riscv_vsoxei32_v_u32m1_m(rem, hist_tag, voff, vid, vl);
      vuint32m1_t vrb = __riscv_vluxei32_v_u32m1_m(rem, hist_tag, voff, vl);
      vbool32_t win = __riscv_vmseq_vv_u32m1_b32_m(rem, vrb, vid, vl);
      vuint32m1_t cnt = __riscv_vluxei32_v_u32m1_m(win, hist_bins[0], voff, vl);
      cnt = __riscv_vadd_vx_u32m1_m(win, cnt, 1u, vl);
      __riscv_vsoxei32_v_u32m1_m(win, hist_bins[0], voff, cnt, vl);
      rem = __riscv_vmandn_mm_b32(rem, win, vl);
    }
  }
  uint64_t chk = 0;
  for (int i = 0; i < 256; i++) chk = (chk * 131u) ^ hist_bins[0][i];
  return chk;
}

static __attribute__((noinline)) uint64_t k09_hist_4way_priv_scalar(const uint8_t *src) {
  for (int w = 0; w < 4; w++)
    for (int i = 0; i < 256; i++) hist_bins[w][i] = 0;
  for (int i = 0; i < 2048; i += 4) {
    uint8_t b0 = src[i + 0], b1 = src[i + 1], b2 = src[i + 2], b3 = src[i + 3];
    hist_bins[0][b0]++; hist_bins[1][b1]++; hist_bins[2][b2]++; hist_bins[3][b3]++;
  }
  uint64_t chk = 0;
  for (int i = 0; i < 256; i++) {
    uint32_t s = hist_bins[0][i] + hist_bins[1][i] + hist_bins[2][i] + hist_bins[3][i];
    hist_bins[0][i] = s;
    chk = (chk * 131u) ^ s;
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K10a: 64 KB Indirect Gather LUT — RVV vluxei32.v vs Scalar 4W OoO!
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k10a_gather_lut_64k_rvv(void) {
  const size_t vl = __riscv_vsetvl_e32m2(8);
  vuint64m4_t vacc = __riscv_vmv_v_x_u64m4(0, vl);
  for (int i = 0; i < 1024; i += 8) {
    vuint16m1_t vidx16 = __riscv_vle16_v_u16m1(&lut_idx[i], vl);
    vuint32m2_t voff   = __riscv_vsll_vx_u32m2(__riscv_vzext_vf2_u32m2(vidx16, vl), 2, vl);
    vuint32m2_t vval   = __riscv_vluxei32_v_u32m2(lut_64k, voff, vl);
    vacc = __riscv_vwaddu_wv_u64m4(vacc, vval, vl);
  }
  vuint64m1_t vzero = __riscv_vmv_v_x_u64m1(0, 2);
  vuint64m1_t vsum  = __riscv_vredsum_vs_u64m4_u64m1(vacc, vzero, vl);
  return __riscv_vmv_x_s_u64m1_u64(vsum);
}

// ----------------------------------------------------------------------------
// Deterministic Input Initialization (100% IDENTICAL to bench_var_commercial.c)
// ----------------------------------------------------------------------------
static void init_all_data(void) {
  uint32_t rng = 0x12345678u;
  for (int i = 0; i < 16; i++) aud_taps[i] = 0.0625f * (float)((i & 3) + 1);
  for (int i = 0; i < 288; i++) aud_in[i] = (float)((i & 31) - 16) * 0.03125f;

  for (int i = 0; i < 22; i++) {
    rng = rng * 1664525u + 1013904223u;
    aes_rk[i] = ((uint64_t)rng << 32) | (rng ^ 0xa5a55a5au);
  }
  for (int i = 0; i < 512; i++) aes_buf[i] = (uint8_t)(i * 37u + 11u);

  static const char jtpl[] = "{\"id\":12345,\"name\":\"vela_rv64\",\"tags\":[\"rv64\",\"ooo\",\"vipt\"],\"ok\":true},";
  int tlen = (int)(sizeof(jtpl) - 1);
  for (int i = 0; i < 2048; i++) {
    json_buf[i] = (i % 61 == 0) ? (uint8_t)0xC3u : (uint8_t)jtpl[i % tlen];
  }
  for (int i = 0; i < 2048; i++) cpy_src[i] = (uint8_t)(i * 13u + 7u);

  for (int r = 0; r < 16; r++)
    for (int k = 0; k < 256; k++)
      ai_w[r][k] = (int8_t)(((r * 17 + k * 7) & 63) - 32);
  for (int k = 0; k < 256; k++) ai_x[k] = (int8_t)(((k * 11 + 5) & 63) - 32);

  for (int i = 0; i < 256; i++) {
    norm_x[i] = (float)((i & 31) - 15) * 0.125f;
    norm_w[i] = 0.75f + (float)(i & 7) * 0.0625f;
  }

  for (int i = 0; i < 1024; i++) {
    rng = rng * 1664525u + 1013904223u;
    db_key[i] = (int32_t)(rng & 1023u);
    db_val[i] = (int32_t)(i * 3 + 1);
  }

  for (int i = 0; i < 2048; i++) {
    rng = rng * 1664525u + 1013904223u;
    hist_unif[i] = (uint8_t)(rng >> 24);
    uint32_t r2 = (rng >> 16) & 255u;
    if (r2 < 102u)      hist_zipf[i] = (uint8_t)(r2 & 3u);
    else if (r2 < 179u) hist_zipf[i] = (uint8_t)(4u + (r2 % 12u));
    else                hist_zipf[i] = (uint8_t)(16u + (rng % 240u));
  }

  for (int i = 0; i < 16384; i++) lut_64k[i] = (uint32_t)(i * 2654435761u);
  for (int i = 0; i < 1024; i++) {
    rng = rng * 1664525u + 1013904223u;
    lut_idx[i] = (uint16_t)((rng >> 18) & 16383u);
  }
}

#define RUN_KERNEL(NAME, EXPR) do { \
  uint64_t _i0 = rdinstret(), _c0 = rdcycle(); \
  uint64_t _chk = (EXPR); \
  uint64_t _c1 = rdcycle(), _i1 = rdinstret(); \
  uart_puts("RVV "); uart_puts(NAME); \
  uart_puts(" inst="); uart_put_u64(_i1 - _i0); \
  uart_puts(" cyc=");  uart_put_u64(_c1 - _c0); \
  uart_puts(" chk=");  uart_put_hex64(_chk); \
  uart_puts("\n"); \
  tot_chk ^= _chk; \
} while (0)

int main(void) {
  init_all_data();
  uint64_t tot_chk = 0;

  RUN_KERNEL("k01_audio_fir_biquad", k01_audio_fir_biquad_rvv());
  RUN_KERNEL("k02_chacha20",         k02_chacha20_rvv());
  RUN_KERNEL("k03b_aes128_bku64",    k03b_aes128_bku64());
  RUN_KERNEL("k04_simdjson_scan",    k04_simdjson_scan_rvv());
  RUN_KERNEL("k05_memcpy_mixed",     k05_memcpy_mixed_rvv());
  uint64_t c6a, c6b;
  RUN_KERNEL("k06a_ai_gemv_rvv",     (c6a = k06a_ai_int8_gemv_rvv()));
  RUN_KERNEL("k06b_ai_gemv_vdot4",   (c6b = k06b_ai_int8_gemv_vdot4()));
  RUN_KERNEL("k07_ai_rmsnorm_smax",  k07_ai_rmsnorm_softmax_rvv());
  RUN_KERNEL("k08_db_filter_pack",   k08_db_filter_pack_rvv());
  uint64_t hu_v, hu_s, hz_v, hz_s;
  RUN_KERNEL("k09a_hist_unif_rvv",   (hu_v = k09_hist_rvv_gs(hist_unif)));
  RUN_KERNEL("k09b_hist_unif_4w",    (hu_s = k09_hist_4way_priv_scalar(hist_unif)));
  RUN_KERNEL("k09c_hist_zipf_rvv",   (hz_v = k09_hist_rvv_gs(hist_zipf)));
  RUN_KERNEL("k09d_hist_zipf_4w",    (hz_s = k09_hist_4way_priv_scalar(hist_zipf)));
  RUN_KERNEL("k10a_gather_lut_64k",  k10a_gather_lut_64k_rvv());

  if (c6a != c6b || hu_v != hu_s || hz_v != hz_s) {
    uart_puts("RVV-BENCH-CHECK-MISMATCH\n");
    *(volatile uint32_t *)SYSCON_BASE = 0x3333u;
    while (1) {}
  }

  uart_puts("RVV-BENCH-ALL-OK tot=");
  uart_put_hex64(tot_chk);
  uart_puts("\n");
  *(volatile uint32_t *)SYSCON_BASE = 0x5555u;
  while (1) {}
  return 0;
}

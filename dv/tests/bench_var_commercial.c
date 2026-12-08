// SPDX-License-Identifier: MIT
// Vela-RV64 M14 VAR Commercial & Gather/Scatter Scalar Baseline Suite
// Runs directly on Vvela_soc_top (Vela-RV64: 4W OoO + M11/M12 DFG-RAT +
// 64KB 8-Bank True VIPT L1D + 512KB L2 + 8:8 MSHR + BKU64 + FPU64) with
// lockstep RVFI Diff-Test (diff_err == 0).
//
// 10 Real Non-HPC Commercial & Red-Team Gather/Scatter Workloads:
//   K01: Audio DSP (16-tap FP32 FIR + Stereo Biquad IIR)
//   K02: ChaCha20 Stream Crypto (16 x 64B blocks, RV64B RORW)
//   K03: AES-128 CTR (Software S-Box vs Native BKU64 Zkne aes64es/esm)
//   K04: Server simdjson / UTF-8 Structural Scanner (2 KB)
//   K05: Datacenter Mixed-Size memcpy (16B..1024B realistic distribution)
//   K06: AI Quantized INT8 GEMV / DOT4 (16 x 256 -> INT32)
//   K07: AI Transformer FP32 RMSNorm + Softmax (256-dim)
//   K08: Server Columnar DB Filter + Compaction (1024 rows, ~25% sel)
//   K09: Histogram 256-bin (Uniform vs Zipfian; 1-Way vs 4-Way Privatized)
//   K10: Large Gather LUT (64 KB table) + Radix Sort Scatter (64 buckets)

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
static inline uint32_t f2u(float f) {
  union { float f; uint32_t u; } x;
  x.f = f;
  return x.u;
}

// ----------------------------------------------------------------------------
// Static Working Buffers (fits cleanly inside < 256 KB BSS before stack 0x80080000)
// ----------------------------------------------------------------------------
static float    aud_in[288];
static float    aud_out[256];
static float    aud_taps[16];

static uint32_t cc_out[256];       // 16 x 16 words = 1024B
static uint8_t  aes_buf[512];      // 32 x 16B blocks
static uint64_t aes_rk[22];        // 11 round keys (128b each = 2x64b)

static uint8_t  json_buf[2048];
static uint16_t json_idx[1024];

static uint8_t  cpy_src[2048] __attribute__((aligned(64)));
static uint8_t  cpy_dst[2048] __attribute__((aligned(64)));

static int8_t   ai_w[16][256] __attribute__((aligned(64)));
static int8_t   ai_x[256]     __attribute__((aligned(64)));
static int32_t  ai_y[16];

static float    norm_x[256]   __attribute__((aligned(64)));
static float    norm_w[256]   __attribute__((aligned(64)));
static float    norm_y[256]   __attribute__((aligned(64)));

static int32_t  db_key[1024]  __attribute__((aligned(64)));
static int32_t  db_val[1024]  __attribute__((aligned(64)));
static int32_t  db_out[1024]  __attribute__((aligned(64)));

static uint8_t  hist_unif[2048] __attribute__((aligned(64)));
static uint8_t  hist_zipf[2048] __attribute__((aligned(64)));
static uint32_t hist_bins[4][256] __attribute__((aligned(64)));

static uint32_t lut_64k[16384] __attribute__((aligned(64))); // 64 KB table
static uint16_t lut_idx[1024]  __attribute__((aligned(64)));
static uint32_t rdx_in[1024]   __attribute__((aligned(64)));
static uint32_t rdx_out[1024]  __attribute__((aligned(64)));
static uint32_t rdx_ptr[64]    __attribute__((aligned(64)));

static const uint8_t AES_SBOX[256] = {
  0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
  0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
  0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
  0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
  0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
  0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
  0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
  0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
  0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
  0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
  0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
  0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
  0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
  0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
  0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
  0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

// ----------------------------------------------------------------------------
// K01: Audio DSP (16-tap FP32 FIR + Stereo Biquad IIR)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k01_audio_fir_biquad(void) {
  // 16-tap FIR on 256 samples (4096 FP32 FMAs)
  for (int n = 0; n < 256; n += 4) {
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
    for (int k = 0; k < 16; k++) {
      float h = aud_taps[k];
      s0 += h * aud_in[n + k + 0];
      s1 += h * aud_in[n + k + 1];
      s2 += h * aud_in[n + k + 2];
      s3 += h * aud_in[n + k + 3];
    }
    aud_out[n + 0] = s0;
    aud_out[n + 1] = s1;
    aud_out[n + 2] = s2;
    aud_out[n + 3] = s3;
  }
  // Stereo Biquad IIR (tight loop-carried recurrence)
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
// K02: ChaCha20 Stream Crypto (16 x 64B = 1 KB, 20 rounds, RV64B RORW)
// ----------------------------------------------------------------------------
static inline uint32_t rotl32(uint32_t x, int n) {
  return (x << n) | (x >> (32 - n));
}
#define QR(a,b,c,d) do { \
  a += b; d ^= a; d = rotl32(d, 16); \
  c += d; b ^= c; b = rotl32(b, 12); \
  a += b; d ^= a; d = rotl32(d,  8); \
  c += d; b ^= c; b = rotl32(b,  7); \
} while (0)

static __attribute__((noinline)) uint64_t k02_chacha20(void) {
  uint32_t key[16];
  for (int i = 0; i < 16; i++) key[i] = 0x61707865u + (uint32_t)i * 0x01020304u;
  uint64_t chk = 0;
  for (uint32_t blk = 0; blk < 16; blk++) {
    uint32_t x0 = key[0],  x1 = key[1],  x2 = key[2],  x3 = key[3];
    uint32_t x4 = key[4],  x5 = key[5],  x6 = key[6],  x7 = key[7];
    uint32_t x8 = key[8],  x9 = key[9],  x10 = key[10], x11 = key[11];
    uint32_t x12 = blk,    x13 = key[13], x14 = key[14], x15 = key[15];
    for (int r = 0; r < 10; r++) {
      QR(x0, x4, x8,  x12); QR(x1, x5, x9,  x13);
      QR(x2, x6, x10, x14); QR(x3, x7, x11, x15);
      QR(x0, x5, x10, x15); QR(x1, x6, x11, x12);
      QR(x2, x7, x8,  x13); QR(x3, x4, x9,  x14);
    }
    uint32_t *o = &cc_out[blk * 16];
    o[0] = x0 + key[0];   o[1] = x1 + key[1];   o[2] = x2 + key[2];   o[3] = x3 + key[3];
    o[4] = x4 + key[4];   o[5] = x5 + key[5];   o[6] = x6 + key[6];   o[7] = x7 + key[7];
    o[8] = x8 + key[8];   o[9] = x9 + key[9];   o[10] = x10 + key[10]; o[11] = x11 + key[11];
    o[12] = x12 + blk;    o[13] = x13 + key[13]; o[14] = x14 + key[14]; o[15] = x15 + key[15];
    chk ^= ((uint64_t)o[0] << 32) | o[15];
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K03a: AES-128 CTR Software S-Box (32 blocks = 512B)
// K03b: AES-128 CTR Native Vela-RV64 BKU64 Zkne (aes64esm / aes64es)
// ----------------------------------------------------------------------------
static inline uint8_t xtime(uint8_t x) {
  return (uint8_t)((x << 1) ^ ((x & 0x80u) ? 0x1bu : 0x00u));
}

static __attribute__((noinline)) uint64_t k03a_aes128_sw(void) {
  uint64_t chk = 0;
  for (int blk = 0; blk < 32; blk++) {
    uint8_t s[16];
    for (int i = 0; i < 16; i++) s[i] = aes_buf[blk * 16 + i] ^ (uint8_t)(aes_rk[i >> 3] >> ((i & 7) * 8));
    for (int r = 1; r <= 10; r++) {
      uint8_t t[16];
      // SubBytes + ShiftRows
      t[0]  = AES_SBOX[s[0]];  t[1]  = AES_SBOX[s[5]];  t[2]  = AES_SBOX[s[10]]; t[3]  = AES_SBOX[s[15]];
      t[4]  = AES_SBOX[s[4]];  t[5]  = AES_SBOX[s[9]];  t[6]  = AES_SBOX[s[14]]; t[7]  = AES_SBOX[s[3]];
      t[8]  = AES_SBOX[s[8]];  t[9]  = AES_SBOX[s[13]]; t[10] = AES_SBOX[s[2]];  t[11] = AES_SBOX[s[7]];
      t[12] = AES_SBOX[s[12]]; t[13] = AES_SBOX[s[1]];  t[14] = AES_SBOX[s[6]];  t[15] = AES_SBOX[s[11]];
      if (r < 10) {
        for (int c = 0; c < 4; c++) {
          uint8_t a0 = t[4*c+0], a1 = t[4*c+1], a2 = t[4*c+2], a3 = t[4*c+3];
          uint8_t ax = a0 ^ a1 ^ a2 ^ a3;
          s[4*c+0] = a0 ^ ax ^ xtime(a0 ^ a1);
          s[4*c+1] = a1 ^ ax ^ xtime(a1 ^ a2);
          s[4*c+2] = a2 ^ ax ^ xtime(a2 ^ a3);
          s[4*c+3] = a3 ^ ax ^ xtime(a3 ^ a0);
        }
      } else {
        for (int i = 0; i < 16; i++) s[i] = t[i];
      }
      uint64_t k0 = aes_rk[2*r], k1 = aes_rk[2*r + 1];
      for (int i = 0; i < 8; i++) {
        s[i]     ^= (uint8_t)(k0 >> (8*i));
        s[i + 8] ^= (uint8_t)(k1 >> (8*i));
      }
    }
    chk ^= ((uint64_t)s[0] << 8) ^ s[15] ^ ((uint64_t)s[7] << 16);
  }
  return chk;
}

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
// K04: Server simdjson / UTF-8 Structural Scanner (2 KB)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k04_simdjson_scan(void) {
  int cnt = 0;
  int utf8_hi = 0;
  for (int i = 0; i < 2048; i++) {
    uint8_t c = json_buf[i];
    if (c >= 0x80u) utf8_hi++;
    if (c == '{' || c == '}' || c == '[' || c == ']' ||
        c == ':' || c == ',' || c == '"' || c == '\\') {
      json_idx[cnt++] = (uint16_t)i;
    }
  }
  return ((uint64_t)cnt << 16) ^ (uint64_t)utf8_hi ^ json_idx[cnt > 0 ? cnt - 1 : 0];
}

// ----------------------------------------------------------------------------
// K05: Datacenter Mixed-Size memcpy (64 realistic calls: 16B..512B, mixed align)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k05_memcpy_mixed(void) {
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
      int sz = sizes[k];
      int off = offs[k];
      uint8_t *d = &cpy_dst[off];
      const uint8_t *s = &cpy_src[off + ((k & 3) * 16)];
      // Aligned fast path if both 8B-aligned, else byte-safe
      if ((((uintptr_t)d | (uintptr_t)s) & 7u) == 0) {
        uint64_t *d64 = (uint64_t *)d;
        const uint64_t *s64 = (const uint64_t *)s;
        int w = sz >> 3;
        for (int i = 0; i < w; i++) d64[i] = s64[i];
        for (int i = w << 3; i < sz; i++) d[i] = s[i];
      } else {
        for (int i = 0; i < sz; i++) d[i] = s[i];
      }
      chk += d[sz - 1] + d[0];
    }
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K06: AI Quantized INT8 GEMV / DOT4 (16 x 256 -> INT32)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k06_ai_int8_gemv(void) {
  uint64_t chk = 0;
  for (int row = 0; row < 16; row++) {
    int32_t a0 = 0, a1 = 0, a2 = 0, a3 = 0;
    const int8_t *w = ai_w[row];
    for (int k = 0; k < 256; k += 4) {
      a0 += (int32_t)w[k + 0] * (int32_t)ai_x[k + 0];
      a1 += (int32_t)w[k + 1] * (int32_t)ai_x[k + 1];
      a2 += (int32_t)w[k + 2] * (int32_t)ai_x[k + 2];
      a3 += (int32_t)w[k + 3] * (int32_t)ai_x[k + 3];
    }
    int32_t sum = a0 + a1 + a2 + a3;
    ai_y[row] = sum;
    chk ^= (uint64_t)(uint32_t)sum + (uint64_t)row * 17u;
  }
  return chk;
}

// ----------------------------------------------------------------------------
// K07: AI Transformer FP32 RMSNorm + Softmax (256-dim)
// ----------------------------------------------------------------------------
static inline float fast_sqrtf(float x) {
  float r;
  __asm__("fsqrt.s %0, %1" : "=f"(r) : "f"(x));
  return r;
}
static inline float fast_exp_poly(float x) {
  // Clamp [-8, 0] and 4-term Horner poly for exp(x)
  if (x < -8.0f) x = -8.0f;
  float z = x * 0.25f;
  float p = 1.0f + z * (1.0f + z * (0.5f + z * (0.16666667f + z * 0.04166667f)));
  p = p * p;
  return p * p;
}

static __attribute__((noinline)) uint64_t k07_ai_rmsnorm_softmax(void) {
  // Pass 1: RMSNorm (sum-sq -> rsqrt -> scale)
  float ss0 = 0.0f, ss1 = 0.0f, ss2 = 0.0f, ss3 = 0.0f;
  for (int i = 0; i < 256; i += 4) {
    float x0 = norm_x[i], x1 = norm_x[i+1], x2 = norm_x[i+2], x3 = norm_x[i+3];
    ss0 += x0 * x0; ss1 += x1 * x1; ss2 += x2 * x2; ss3 += x3 * x3;
  }
  float inv_rms = 1.0f / fast_sqrtf(((ss0 + ss1) + (ss2 + ss3)) * (1.0f / 256.0f) + 1e-5f);
  float mx = -1e30f;
  for (int i = 0; i < 256; i++) {
    float v = norm_x[i] * inv_rms * norm_w[i];
    norm_y[i] = v;
    if (v > mx) mx = v;
  }
  // Pass 2: Softmax (exp(v - mx) -> sum -> normalize)
  float esum = 0.0f;
  for (int i = 0; i < 256; i++) {
    float e = fast_exp_poly(norm_y[i] - mx);
    norm_y[i] = e;
    esum += e;
  }
  float inv_sum = 1.0f / esum;
  for (int i = 0; i < 256; i += 4) {
    norm_y[i + 0] *= inv_sum;
    norm_y[i + 1] *= inv_sum;
    norm_y[i + 2] *= inv_sum;
    norm_y[i + 3] *= inv_sum;
  }
  return ((uint64_t)f2u(norm_y[0]) << 32) ^ f2u(norm_y[127]);
}

// ----------------------------------------------------------------------------
// K08: Server Columnar DB Filter + Compaction (1024 rows, ~25% selectivity)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k08_db_filter_pack(void) {
  int out_n = 0;
  for (int i = 0; i < 1024; i++) {
    int32_t k = db_key[i];
    if (k > 100 && k < 356) {
      db_out[out_n++] = db_val[i];
    }
  }
  return ((uint64_t)out_n << 32) ^ (uint32_t)(out_n > 0 ? db_out[out_n - 1] : 0);
}

// ----------------------------------------------------------------------------
// K09: Gather/Scatter Red-Team 1 — 256-Bin Histogram (Uniform & Zipfian)
//      Compares Scalar 1-Way vs Scalar 4-Way Privatized (exploits 8-Bank XOR!)
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k09_hist_1way(const uint8_t *src) {
  for (int i = 0; i < 256; i++) hist_bins[0][i] = 0;
  for (int i = 0; i < 2048; i++) {
    hist_bins[0][src[i]]++;
  }
  uint64_t chk = 0;
  for (int i = 0; i < 256; i++) chk = (chk * 131u) ^ hist_bins[0][i];
  return chk;
}

static __attribute__((noinline)) uint64_t k09_hist_4way_priv(const uint8_t *src) {
  for (int w = 0; w < 4; w++)
    for (int i = 0; i < 256; i++) hist_bins[w][i] = 0;
  for (int i = 0; i < 2048; i += 4) {
    uint8_t b0 = src[i + 0];
    uint8_t b1 = src[i + 1];
    uint8_t b2 = src[i + 2];
    uint8_t b3 = src[i + 3];
    hist_bins[0][b0]++;
    hist_bins[1][b1]++;
    hist_bins[2][b2]++;
    hist_bins[3][b3]++;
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
// K10: Gather/Scatter Red-Team 2 — 64 KB Indirect Gather + 64-Bucket Radix Scatter
// ----------------------------------------------------------------------------
static __attribute__((noinline)) uint64_t k10a_gather_lut_64k(void) {
  uint64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
  for (int i = 0; i < 1024; i += 4) {
    s0 += lut_64k[lut_idx[i + 0]];
    s1 += lut_64k[lut_idx[i + 1]];
    s2 += lut_64k[lut_idx[i + 2]];
    s3 += lut_64k[lut_idx[i + 3]];
  }
  return s0 + s1 + s2 + s3;
}

static __attribute__((noinline)) uint64_t k10b_radix_scatter(void) {
  uint32_t cnt[64];
  for (int b = 0; b < 64; b++) cnt[b] = 0;
  for (int i = 0; i < 1024; i++) cnt[rdx_in[i] & 63u]++;
  uint32_t off = 0;
  for (int b = 0; b < 64; b++) { rdx_ptr[b] = off; off += cnt[b]; }
  for (int i = 0; i < 1024; i++) {
    uint32_t v = rdx_in[i];
    uint32_t b = v & 63u;
    uint32_t p = rdx_ptr[b]++;
    rdx_out[p] = v;
  }
  uint64_t chk = 0;
  for (int i = 0; i < 1024; i += 16) chk ^= ((uint64_t)rdx_out[i] << (i & 31));
  return chk;
}

// ----------------------------------------------------------------------------
// Deterministic Input Initialization + Harness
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
    // Zipfian-like heavy skew: ~40% in top 4 bins, ~30% in next 12, ~30% across 240
    uint32_t r2 = (rng >> 16) & 255u;
    if (r2 < 102u)      hist_zipf[i] = (uint8_t)(r2 & 3u);
    else if (r2 < 179u) hist_zipf[i] = (uint8_t)(4u + (r2 % 12u));
    else                hist_zipf[i] = (uint8_t)(16u + (rng % 240u));
  }

  for (int i = 0; i < 16384; i++) lut_64k[i] = (uint32_t)(i * 2654435761u);
  for (int i = 0; i < 1024; i++) {
    rng = rng * 1664525u + 1013904223u;
    lut_idx[i] = (uint16_t)((rng >> 18) & 16383u);
    rdx_in[i]  = rng;
  }
}

#define RUN_KERNEL(NAME, EXPR) do { \
  uint64_t _i0 = rdinstret(), _c0 = rdcycle(); \
  uint64_t _chk = (EXPR); \
  uint64_t _c1 = rdcycle(), _i1 = rdinstret(); \
  uart_puts("VAR0 "); uart_puts(NAME); \
  uart_puts(" inst="); uart_put_u64(_i1 - _i0); \
  uart_puts(" cyc=");  uart_put_u64(_c1 - _c0); \
  uart_puts(" chk=");  uart_put_hex64(_chk); \
  uart_puts("\n"); \
  tot_chk ^= _chk; \
} while (0)

int main(void) {
  init_all_data();
  uint64_t tot_chk = 0;

  RUN_KERNEL("k01_audio_fir_biquad", k01_audio_fir_biquad());
  RUN_KERNEL("k02_chacha20",         k02_chacha20());
  RUN_KERNEL("k03a_aes128_sw",       k03a_aes128_sw());
  RUN_KERNEL("k03b_aes128_bku64",    k03b_aes128_bku64());
  RUN_KERNEL("k04_simdjson_scan",    k04_simdjson_scan());
  RUN_KERNEL("k05_memcpy_mixed",     k05_memcpy_mixed());
  RUN_KERNEL("k06_ai_int8_gemv",     k06_ai_int8_gemv());
  RUN_KERNEL("k07_ai_rmsnorm_smax",  k07_ai_rmsnorm_softmax());
  RUN_KERNEL("k08_db_filter_pack",   k08_db_filter_pack());
  uint64_t hu1, hu4, hz1, hz4;
  RUN_KERNEL("k09a_hist_unif_1w",    (hu1 = k09_hist_1way(hist_unif)));
  RUN_KERNEL("k09b_hist_unif_4w",    (hu4 = k09_hist_4way_priv(hist_unif)));
  RUN_KERNEL("k09c_hist_zipf_1w",    (hz1 = k09_hist_1way(hist_zipf)));
  RUN_KERNEL("k09d_hist_zipf_4w",    (hz4 = k09_hist_4way_priv(hist_zipf)));
  RUN_KERNEL("k10a_gather_lut_64k",  k10a_gather_lut_64k());
  RUN_KERNEL("k10b_radix_scatter",   k10b_radix_scatter());

  if (hu1 != hu4 || hz1 != hz4) {
    uart_puts("HIST-MISMATCH\n");
    *(volatile uint32_t *)SYSCON_BASE = 0x3333u;
    while (1) {}
  }

  uart_puts("VAR0-ALL-OK tot=");
  uart_put_hex64(tot_chk);
  uart_puts("\n");
  *(volatile uint32_t *)SYSCON_BASE = 0x5555u;
  while (1) {}
  return 0;
}

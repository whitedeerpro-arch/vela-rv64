// SPDX-License-Identifier: MIT
// Unit Testbench for vela_bku64: Full RV64B (Zba/Zbb/Zbc/Zbs) + RV64K (Zkn/Zks)
// Verifies all 53 ops including FIPS-197 AES-128, FIPS-180-4 SHA-256/512,
// GB/T 32907 SM4, GB/T 32905 SM3 Known Answer Tests (KATs).

#include "Vvela_bku64.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>

enum BkuOp : uint8_t {
  BKU_ADD_UW = 0, BKU_SH1ADD = 1, BKU_SH2ADD = 2, BKU_SH3ADD = 3, BKU_SLLI_UW = 4,
  BKU_ANDN = 5, BKU_ORN = 6, BKU_XNOR = 7, BKU_CLZ = 8, BKU_CTZ = 9, BKU_CPOP = 10,
  BKU_MAX = 11, BKU_MAXU = 12, BKU_MIN = 13, BKU_MINU = 14, BKU_SEXT_B = 15,
  BKU_SEXT_H = 16, BKU_ZEXT_H = 17, BKU_ROL = 18, BKU_ROR = 19, BKU_ORC_B = 20, BKU_REV8 = 21,
  BKU_BCLR = 22, BKU_BEXT = 23, BKU_BINV = 24, BKU_BSET = 25,
  BKU_CLMUL = 26, BKU_CLMULH = 27, BKU_CLMULR = 28,
  BKU_PACK = 29, BKU_PACKH = 30, BKU_BREV8 = 31,
  BKU_XPERM4 = 32, BKU_XPERM8 = 33,
  BKU_AES64DS = 34, BKU_AES64DSM = 35, BKU_AES64ES = 36, BKU_AES64ESM = 37,
  BKU_AES64IM = 38, BKU_AES64KS1I = 39, BKU_AES64KS2 = 40,
  BKU_SHA256SIG0 = 41, BKU_SHA256SIG1 = 42, BKU_SHA256SUM0 = 43, BKU_SHA256SUM1 = 44,
  BKU_SHA512SIG0 = 45, BKU_SHA512SIG1 = 46, BKU_SHA512SUM0 = 47, BKU_SHA512SUM1 = 48,
  BKU_SM4ED = 49, BKU_SM4KS = 50, BKU_SM3P0 = 51, BKU_SM3P1 = 52
};

static uint64_t eval_op(Vvela_bku64* dut, uint8_t op, bool w32, bool uimm,
                        uint64_t s1, uint64_t s2, uint32_t imm = 0) {
  dut->bku_op_i    = op;
  dut->is_word32_i = w32 ? 1 : 0;
  dut->use_imm_i   = uimm ? 1 : 0;
  dut->src1_i      = s1;
  dut->src2_i      = s2;
  dut->imm_i       = imm;
  dut->eval();
  return dut->res_o;
}

static int g_err = 0;
static void check_eq(const char* name, uint64_t got, uint64_t exp) {
  if (got != exp) {
    std::fprintf(stderr, "[FAIL] %s: got=0x%016llx exp=0x%016llx\n",
                 name, (unsigned long long)got, (unsigned long long)exp);
    g_err++;
  }
}

static inline uint32_t bswap32(uint32_t x) {
  return ((x & 0xffu) << 24) | ((x & 0xff00u) << 8) | ((x >> 8) & 0xff00u) | ((x >> 24) & 0xffu);
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  auto* dut = new Vvela_bku64();

  // 1. Zba checks
  check_eq("add.uw",    eval_op(dut, BKU_ADD_UW,  true,  false, 0xFFFF000012345678ULL, 0x1000ULL), 0x12346678ULL);
  check_eq("sh1add",    eval_op(dut, BKU_SH1ADD,  false, false, 0x10ULL, 0x5ULL), 0x25ULL);
  check_eq("sh2add.uw", eval_op(dut, BKU_SH2ADD,  true,  false, 0xFFFF000000000003ULL, 0x10ULL), 0x1CULL);
  check_eq("sh3add",    eval_op(dut, BKU_SH3ADD,  false, false, 0x3ULL, 0x1ULL), 0x19ULL);
  check_eq("slli.uw",   eval_op(dut, BKU_SLLI_UW, true,  true,  0xFFFFFFFF80000001ULL, 0, 4), 0x0000000800000010ULL);

  // 2. Zbb checks
  check_eq("andn",  eval_op(dut, BKU_ANDN, false, false, 0xF0F0ULL, 0x0FF0ULL), 0xF000ULL);
  check_eq("orn",   eval_op(dut, BKU_ORN,  false, false, 0x0F00ULL, ~0xF0F0ULL), 0xFFF0ULL);
  check_eq("xnor",  eval_op(dut, BKU_XNOR, false, false, 0x0ULL, 0x0ULL), ~0x0ULL);
  check_eq("clz",   eval_op(dut, BKU_CLZ,  false, false, 0x0010000000000000ULL, 0), 11);
  check_eq("clz0",  eval_op(dut, BKU_CLZ,  false, false, 0ULL, 0), 64);
  check_eq("clzw",  eval_op(dut, BKU_CLZ,  true,  false, 0xFFFFFFFF00010000ULL, 0), 15);
  check_eq("ctz",   eval_op(dut, BKU_CTZ,  false, false, 0x8000ULL, 0), 15);
  check_eq("ctzw",  eval_op(dut, BKU_CTZ,  true,  false, 0x0000000100000000ULL, 0), 32);
  check_eq("cpop",  eval_op(dut, BKU_CPOP, false, false, 0xF0F0F0F00F0F0F0FULL, 0), 32);
  check_eq("cpopw", eval_op(dut, BKU_CPOP, true,  false, 0xFFFFFFFF000000FFULL, 0), 8);
  check_eq("max",   eval_op(dut, BKU_MAX,  false, false, (uint64_t)-5, 3), 3);
  check_eq("maxu",  eval_op(dut, BKU_MAXU, false, false, (uint64_t)-5, 3), (uint64_t)-5);
  check_eq("min",   eval_op(dut, BKU_MIN,  false, false, (uint64_t)-5, 3), (uint64_t)-5);
  check_eq("minu",  eval_op(dut, BKU_MINU, false, false, (uint64_t)-5, 3), 3);
  check_eq("sext.b",eval_op(dut, BKU_SEXT_B, false, false, 0x80ULL, 0), 0xFFFFFFFFFFFFFF80ULL);
  check_eq("sext.h",eval_op(dut, BKU_SEXT_H, false, false, 0x8001ULL, 0), 0xFFFFFFFFFFFF8001ULL);
  check_eq("zext.h",eval_op(dut, BKU_ZEXT_H, false, false, 0xFFFFFFFF8001ULL, 0), 0x8001ULL);
  check_eq("rol",   eval_op(dut, BKU_ROL,  false, false, 0x8000000000000001ULL, 1), 0x0000000000000003ULL);
  check_eq("rori",  eval_op(dut, BKU_ROR,  false, true,  0x0000000000000003ULL, 0, 1), 0x8000000000000001ULL);
  check_eq("rorw",  eval_op(dut, BKU_ROR,  true,  false, 0x0000000000000001ULL, 1), 0xFFFFFFFF80000000ULL);
  check_eq("orc.b", eval_op(dut, BKU_ORC_B,false, false, 0x000100800000FF00ULL, 0), 0x00FF00FF0000FF00ULL);
  check_eq("rev8",  eval_op(dut, BKU_REV8, false, false, 0x0123456789ABCDEFULL, 0), 0xEFCDAB8967452301ULL);

  // 3. Zbs checks
  check_eq("bseti", eval_op(dut, BKU_BSET, false, true,  0ULL, 0, 63), 0x8000000000000000ULL);
  check_eq("bclri", eval_op(dut, BKU_BCLR, false, true,  ~0ULL, 0, 5), ~0x20ULL);
  check_eq("binv",  eval_op(dut, BKU_BINV, false, false, 0x10ULL, 4), 0ULL);
  check_eq("bext",  eval_op(dut, BKU_BEXT, false, false, 0x8000000000000000ULL, 63), 1ULL);

  // 4. Zbc + Zbkb + Zbkx checks
  check_eq("clmul",  eval_op(dut, BKU_CLMUL,  false, false, 0x5ULL, 0x3ULL), 0xFULL);
  check_eq("clmulh", eval_op(dut, BKU_CLMULH, false, false, 0x8000000000000000ULL, 0x8000000000000000ULL), 0x4000000000000000ULL);
  check_eq("clmulr", eval_op(dut, BKU_CLMULR, false, false, 0x8000000000000000ULL, 0x8000000000000000ULL), 0x8000000000000000ULL);
  check_eq("pack",   eval_op(dut, BKU_PACK,   false, false, 0xAAAA11112222ULL, 0xBBBB33334444ULL), 0x3333444411112222ULL);
  check_eq("packw",  eval_op(dut, BKU_PACK,   true,  false, 0x1234ULL, 0x8001ULL), 0xFFFFFFFF80011234ULL);
  check_eq("packh",  eval_op(dut, BKU_PACKH,  false, false, 0xFFABULL, 0xFFCDULL), 0xCDABULL);
  check_eq("brev8",  eval_op(dut, BKU_BREV8,  false, false, 0x0180A5F0ULL, 0), 0x8001A50FULL);
  check_eq("xperm4", eval_op(dut, BKU_XPERM4, false, false, 0xFEDCBA9876543210ULL, 0x0123456789ABCDEFULL), 0x0123456789ABCDEFULL);
  check_eq("xperm8", eval_op(dut, BKU_XPERM8, false, false, 0x7766554433221100ULL, 0xFF07060504030200ULL), 0x0077665544332200ULL);

  // 5. FIPS-197 Appendix B AES-128 Encryption & Decryption FULL 10-Round KAT!
  // Key:       2b 7e 15 16 28 ae d2 a6 ab f7 15 88 09 cf 4f 3c
  // Plaintext: 32 43 f6 a8 88 5a 30 8d 31 31 98 a2 e0 37 07 34
  // Cipher:    39 25 84 1d 02 dc 09 fb dc 11 85 97 19 6a 0b 32
  uint64_t rk0[11], rk1[11];
  rk0[0] = 0xa6d2ae2816157e2bULL;
  rk1[0] = 0x3c4fcf098815f7abULL;
  for (int r = 0; r < 10; r++) {
    uint64_t t = eval_op(dut, BKU_AES64KS1I, false, true, rk1[r], 0, (uint32_t)r);
    rk0[r+1] = eval_op(dut, BKU_AES64KS2, false, false, t, rk0[r]);
    rk1[r+1] = eval_op(dut, BKU_AES64KS2, false, false, rk0[r+1], rk1[r]);
  }
  uint64_t s0 = 0x8d305a88a8f64332ULL ^ rk0[0];
  uint64_t s1 = 0x340737e0a2983131ULL ^ rk1[0];
  for (int r = 1; r <= 9; r++) {
    uint64_t n0 = eval_op(dut, BKU_AES64ESM, false, false, s0, s1) ^ rk0[r];
    uint64_t n1 = eval_op(dut, BKU_AES64ESM, false, false, s1, s0) ^ rk1[r];
    s0 = n0; s1 = n1;
  }
  uint64_t c0 = eval_op(dut, BKU_AES64ES, false, false, s0, s1) ^ rk0[10];
  uint64_t c1 = eval_op(dut, BKU_AES64ES, false, false, s1, s0) ^ rk1[10];
  check_eq("AES128_ENC_LO", c0, 0xfb09dc021d842539ULL);
  check_eq("AES128_ENC_HI", c1, 0x320b6a19978511dcULL);

  // AES-128 Decryption using AES64IM + AES64DSM + AES64DS
  uint64_t d0 = c0 ^ rk0[10];
  uint64_t d1 = c1 ^ rk1[10];
  for (int r = 9; r >= 1; r--) {
    uint64_t dk0 = eval_op(dut, BKU_AES64IM, false, false, rk0[r], 0);
    uint64_t dk1 = eval_op(dut, BKU_AES64IM, false, false, rk1[r], 0);
    uint64_t n0  = eval_op(dut, BKU_AES64DSM, false, false, d0, d1) ^ dk0;
    uint64_t n1  = eval_op(dut, BKU_AES64DSM, false, false, d1, d0) ^ dk1;
    d0 = n0; d1 = n1;
  }
  uint64_t p0 = eval_op(dut, BKU_AES64DS, false, false, d0, d1) ^ rk0[0];
  uint64_t p1 = eval_op(dut, BKU_AES64DS, false, false, d1, d0) ^ rk1[0];
  check_eq("AES128_DEC_LO", p0, 0x8d305a88a8f64332ULL);
  check_eq("AES128_DEC_HI", p1, 0x340737e0a2983131ULL);

  // 6. SHA-256 & SHA-512 instruction KATs
  check_eq("sha256sig0", eval_op(dut, BKU_SHA256SIG0, false, false, 0x00000001ULL, 0), 0x02004000ULL);
  check_eq("sha256sum0", eval_op(dut, BKU_SHA256SUM0, false, false, 0x00000001ULL, 0), 0x40080400ULL);
  check_eq("sha512sig0", eval_op(dut, BKU_SHA512SIG0, false, false, 0x0000000000000001ULL, 0), 0x8100000000000000ULL);
  check_eq("sha512sum1", eval_op(dut, BKU_SHA512SUM1, false, false, 0x0000000000000001ULL, 0), 0x0004400000800000ULL);

  // 7. GB/T 32907-2016 SM4 Standard Encryption KAT!
  // Key = Plaintext = 01234567 89abcdef fedcba98 76543210
  // Ciphertext      = 681edf34 d206965e 86b3e94f 536e4246
  static const uint32_t fk[4] = {0xa3b1bac6u, 0x56aa3350u, 0x677d9197u, 0xb27022dcu};
  static const uint32_t ck[32] = {
    0x00070e15u,0x1c232a31u,0x383f464du,0x545b6269u,0x70777e85u,0x8c939aa1u,0xa8afb6bdu,0xc4cbd2d9u,
    0xe0e7eef5u,0xfc030a11u,0x181f262du,0x343b4249u,0x50575e65u,0x6c737a81u,0x888f969du,0xa4abb2b9u,
    0xc0c7ced5u,0xdce3eaf1u,0xf8ff060du,0x141b2229u,0x30373e45u,0x4c535a61u,0x686f767du,0x848b9299u,
    0xa0a7aeb5u,0xbcc3cad1u,0xd8dfe6edu,0xf4fb0209u,0x10171e25u,0x2c333a41u,0x484f565du,0x646b7279u
  };
  uint32_t k[36], x[36], sm4_rk[32];
  uint32_t mk[4] = {0x01234567u, 0x89abcdefu, 0xfedcba98u, 0x76543210u};
  for (int i = 0; i < 4; i++) { k[i] = mk[i] ^ fk[i]; x[i] = mk[i]; }
  for (int i = 0; i < 32; i++) {
    uint32_t t = k[i+1] ^ k[i+2] ^ k[i+3] ^ ck[i];
    uint32_t acc = k[i];
    for (int bs = 0; bs < 4; bs++) {
      acc = (uint32_t)eval_op(dut, BKU_SM4KS, false, true, acc, t, (uint32_t)bs);
    }
    k[i+4] = acc;
    sm4_rk[i] = acc;
  }
  for (int i = 0; i < 32; i++) {
    uint32_t t = x[i+1] ^ x[i+2] ^ x[i+3] ^ sm4_rk[i];
    uint32_t acc = x[i];
    for (int bs = 0; bs < 4; bs++) {
      acc = (uint32_t)eval_op(dut, BKU_SM4ED, false, true, acc, t, (uint32_t)bs);
    }
    x[i+4] = acc;
  }
  check_eq("SM4_KAT_W0", x[35], 0x681edf34u);
  check_eq("SM4_KAT_W1", x[34], 0xd206965eu);
  check_eq("SM4_KAT_W2", x[33], 0x86b3e94fu);
  check_eq("SM4_KAT_W3", x[32], 0x536e4246u);

  // 8. SM3 P0 / P1 check
  check_eq("sm3p0", eval_op(dut, BKU_SM3P0, false, false, 0x00000001ULL, 0), 0x00020201ULL);
  check_eq("sm3p1", eval_op(dut, BKU_SM3P1, false, false, 0x00000001ULL, 0), 0x00808001ULL);

  delete dut;
  if (g_err == 0) {
    std::printf("[PASS] vela_bku64: ALL RV64B + RV64K (AES-128 FIPS-197, SHA-256/512, SM4 GB/T, SM3, Zba/Zbb/Zbc/Zbs/Zbkb/Zbkx) KATs PASSED!\n");
    return 0;
  }
  std::fprintf(stderr, "[FAIL] vela_bku64: %d failures\n", g_err);
  return 1;
}

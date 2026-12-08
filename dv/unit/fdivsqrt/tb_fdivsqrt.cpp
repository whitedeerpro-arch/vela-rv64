// SPDX-License-Identifier: MIT
// Vela-RV64 unit test: vela_fdivsqrt_srt4 (radix-4 SRT FDIV/FSQRT, FPU1)
// Compares the pre-rounding tuple {sign, exp, sig (G/R exact, sticky boolean)}
// and the special-case outputs against an exact integer reference
// (unsigned __int128 long division / integer square root), checks the fixed
// latency per (op, format), kill behaviour, ignored starts and back-to-back ops.

#include "Vvela_fdivsqrt_srt4.h"
#include "verilated.h"

#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

typedef unsigned __int128 u128;

static Vvela_fdivsqrt_srt4* dut = nullptr;
static uint64_t g_cycles = 0;

static const int LAT_DIV_DP = 18, LAT_DIV_SP = 10, LAT_SQ_DP = 17, LAT_SQ_SP = 10;

static int expected_lat(bool sq, bool sp) {
  if (sq) return sp ? LAT_SQ_SP : LAT_SQ_DP;
  return sp ? LAT_DIV_SP : LAT_DIV_DP;
}

static void tick() {
  dut->clk_i = 0;
  dut->eval();
  dut->clk_i = 1;
  dut->eval();
  g_cycles++;
}

// ---------------------------------------------------------------- reference
enum { C_ZERO, C_FIN, C_INF, C_QNAN, C_SNAN };
struct Unp {
  int sign, cls;
  int e;        // unbiased exponent: value = M * 2^(e-52)
  uint64_t M;   // normalized, bit 52 set (finite nonzero)
};

static int msb64(uint64_t v) { return 63 - __builtin_clzll(v); }

static Unp unpack(uint64_t raw, bool sp) {
  Unp u{};
  if (sp) {
    uint32_t r = ((raw >> 32) == 0xFFFFFFFFull) ? (uint32_t)raw : 0x7FC00000u;
    u.sign = r >> 31;
    int ex = (r >> 23) & 0xFF;
    uint64_t f = r & 0x7FFFFF;
    if (ex == 0xFF) {
      u.cls = f == 0 ? C_INF : (((f >> 22) & 1) ? C_QNAN : C_SNAN);
    } else if (ex == 0) {
      if (f == 0) u.cls = C_ZERO;
      else {
        u.cls = C_FIN;
        int m = msb64(f);
        u.M = f << (52 - m);
        u.e = m - 149;
      }
    } else {
      u.cls = C_FIN;
      u.M = (1ull << 52) | (f << 29);
      u.e = ex - 127;
    }
  } else {
    u.sign = raw >> 63;
    int ex = (raw >> 52) & 0x7FF;
    uint64_t f = raw & ((1ull << 52) - 1);
    if (ex == 0x7FF) {
      u.cls = f == 0 ? C_INF : (((f >> 51) & 1) ? C_QNAN : C_SNAN);
    } else if (ex == 0) {
      if (f == 0) u.cls = C_ZERO;
      else {
        u.cls = C_FIN;
        int m = msb64(f);
        u.M = f << (52 - m);
        u.e = m - 1074;
      }
    } else {
      u.cls = C_FIN;
      u.M = (1ull << 52) | f;
      u.e = ex - 1023;
    }
  }
  return u;
}

struct Res {
  bool spec_v;
  uint64_t spec_data;
  int spec_flg;
  int sign, exp;
  uint64_t sig;  // 56-bit
};

static u128 isqrt128(u128 v) {
  u128 q = 0;
  for (int b = 63; b >= 0; b--) {
    u128 t = q | ((u128)1 << b);
    if (t * t <= v) q = t;
  }
  return q;
}

static Res reference(uint64_t a, uint64_t b, bool sq, bool sp) {
  Res r{};
  Unp A = unpack(a, sp), B = unpack(b, sp);
  const uint64_t QN = sp ? 0xFFFFFFFF7FC00000ull : 0x7FF8000000000000ull;
  auto inf = [&](int s) -> uint64_t {
    return sp ? (0xFFFFFFFF00000000ull | ((uint64_t)s << 31) | 0x7F800000ull)
              : (((uint64_t)s << 63) | 0x7FF0000000000000ull);
  };
  auto zero = [&](int s) -> uint64_t {
    return sp ? (0xFFFFFFFF00000000ull | ((uint64_t)s << 31)) : ((uint64_t)s << 63);
  };
  auto isnan = [](const Unp& u) { return u.cls == C_QNAN || u.cls == C_SNAN; };
  r.spec_v = true;
  if (!sq) {
    int s = A.sign ^ B.sign;
    if (isnan(A) || isnan(B)) {
      r.spec_data = QN;
      r.spec_flg = (A.cls == C_SNAN || B.cls == C_SNAN) ? 16 : 0;
      return r;
    }
    if ((A.cls == C_ZERO && B.cls == C_ZERO) || (A.cls == C_INF && B.cls == C_INF)) {
      r.spec_data = QN; r.spec_flg = 16; return r;
    }
    if (A.cls == C_INF) { r.spec_data = inf(s); return r; }
    if (B.cls == C_ZERO) { r.spec_data = inf(s); r.spec_flg = 8; return r; }
    if (A.cls == C_ZERO || B.cls == C_INF) { r.spec_data = zero(s); return r; }
  } else {
    if (isnan(A)) { r.spec_data = QN; r.spec_flg = A.cls == C_SNAN ? 16 : 0; return r; }
    if (A.cls == C_ZERO) { r.spec_data = zero(A.sign); return r; }
    if (A.sign) { r.spec_data = QN; r.spec_flg = 16; return r; }
    if (A.cls == C_INF) { r.spec_data = inf(0); return r; }
  }
  r.spec_v = false;
  const int emin = sp ? -126 : -1022;
  r.sign = sq ? A.sign : (A.sign ^ B.sign);
  uint64_t q;
  bool st;
  int E;
  if (!sq) {
    uint64_t num = A.M;
    E = A.e - B.e;
    if (A.M < B.M) { num <<= 1; E -= 1; }
    int sh = E < emin ? emin - E : 0;
    int K = 54 - sh;
    if (K >= 0) {
      u128 n = (u128)num << K;
      q = (uint64_t)(n / B.M);
      st = (n % B.M) != 0;
    } else if (-K >= 60) {
      q = 0; st = true;
    } else {
      u128 d = (u128)B.M << (-K);
      q = (uint64_t)((u128)num / d);
      st = ((u128)num % d) != 0;
    }
    r.exp = E < emin ? emin : E;
  } else {
    uint64_t num = A.M;
    if (A.e & 1) num <<= 1;
    E = A.e >> 1;  // floor
    if (E < emin) { fprintf(stderr, "ref: sqrt underflow?\n"); exit(2); }
    u128 v = (u128)num << 56;
    u128 s = isqrt128(v);
    q = (uint64_t)s;
    st = s * s != v;
    r.exp = E;
  }
  r.sig = (q << 1) | (st ? 1 : 0);
  return r;
}

// ---------------------------------------------------------------- compare
static bool same(const Res& d, const Res& r, bool sp) {
  if (d.spec_v != r.spec_v) return false;
  if (r.spec_v) return d.spec_data == r.spec_data && d.spec_flg == r.spec_flg;
  if (d.sign != r.sign || d.exp != r.exp) return false;
  if (sp) {
    uint64_t lo = (1ull << 30) - 1;
    return ((d.sig >> 30) == (r.sig >> 30)) && (((d.sig & lo) != 0) == ((r.sig & lo) != 0));
  }
  return d.sig == r.sig;
}

static Res read_dut() {
  Res d{};
  d.spec_v = dut->spec_v_o;
  d.spec_data = dut->spec_data_o;
  d.spec_flg = dut->spec_flg_o;
  d.sign = dut->sign_o;
  int e = dut->exp_o & 0x1FFF;
  d.exp = (e & 0x1000) ? e - 0x2000 : e;
  d.sig = dut->sig_o;
  return d;
}

static uint64_t n_ops = 0, n_bad = 0, n_spec = 0, n_denorm = 0, n_lat_bad = 0, n_kill = 0;
static uint64_t n_cat[2][2];

static void report_bad(uint64_t a, uint64_t b, bool sq, bool sp, const Res& d, const Res& r) {
  n_bad++;
  if (n_bad <= 20) {
    printf("MISMATCH %s.%s a=%016" PRIx64 " b=%016" PRIx64 "\n", sq ? "FSQRT" : "FDIV", sp ? "S" : "D", a, b);
    printf("   dut: spec=%d data=%016" PRIx64 " flg=%02x sign=%d exp=%d sig=%014" PRIx64 "\n",
           d.spec_v, d.spec_data, d.spec_flg, d.sign, d.exp, d.sig);
    printf("   ref: spec=%d data=%016" PRIx64 " flg=%02x sign=%d exp=%d sig=%014" PRIx64 "\n",
           r.spec_v, r.spec_data, r.spec_flg, r.sign, r.exp, r.sig);
  }
}

static void check(uint64_t a, uint64_t b, bool sq, bool sp) {
  Res d = read_dut();
  Res r = reference(a, b, sq, sp);
  n_ops++;
  n_cat[sq][sp]++;
  if (r.spec_v) n_spec++;
  else if (!(r.sig >> 55)) n_denorm++;
  // structural invariants on the DUT output
  if (!d.spec_v) {
    int emin = sp ? -126 : -1022;
    if (d.exp < emin || (d.exp > emin && !((d.sig >> 55) & 1))) {
      report_bad(a, b, sq, sp, d, r);
      return;
    }
  }
  if (!same(d, r, sp)) report_bad(a, b, sq, sp, d, r);
}

// Run one op (unit must be idle). kill_at > 0: assert kill_i in that cycle
// (cycles counted from the start cycle = 0) and verify the abort.
static void run_op(uint64_t a, uint64_t b, bool sq, bool sp, int kill_at = 0, bool noise = false) {
  if (!dut->ready_o) { printf("ERROR: not ready before start\n"); n_bad++; return; }
  dut->a_i = a; dut->b_i = b; dut->is_sqrt_i = sq; dut->is_sp_i = sp;
  dut->start_i = 1; dut->kill_i = 0;
  tick();
  dut->start_i = 0;
  int lat = expected_lat(sq, sp);
  for (int c = 1; c <= lat + 2; c++) {
    if (noise) {  // garbage start requests while busy must be ignored
      dut->start_i = (c & 1);
      dut->a_i = ((uint64_t)rand() << 32) ^ rand();
      dut->b_i = ((uint64_t)rand() << 32) ^ rand();
      dut->is_sqrt_i = rand() & 1;
      dut->is_sp_i = rand() & 1;
    }
    if (dut->done_o) {
      dut->start_i = 0;
      if (kill_at) { printf("ERROR: done after kill\n"); n_bad++; return; }
      if (c != lat) { n_lat_bad++; if (n_lat_bad < 10) printf("LATENCY %d != %d\n", c, lat); }
      if (!dut->ready_o) { printf("ERROR: ready_o low in done cycle\n"); n_bad++; }
      check(a, b, sq, sp);
      return;
    }
    if (dut->ready_o) {
      dut->start_i = 0;
      if (kill_at && c == kill_at + 1) { n_kill++; return; }
      printf("ERROR: ready_o high while busy (cycle %d)\n", c); n_bad++; return;
    }
    if (kill_at && c == kill_at) {
      dut->start_i = 0;
      dut->kill_i = 1;
      tick();
      dut->kill_i = 0;
      if (!dut->ready_o || dut->done_o) { printf("ERROR: kill did not return to idle\n"); n_bad++; return; }
      n_kill++;
      return;
    }
    if (noise && (c & 1)) dut->start_i = 1;
    tick();
    dut->start_i = 0;
  }
  printf("ERROR: no done_o (%s.%s a=%016" PRIx64 " b=%016" PRIx64 ")\n", sq ? "SQRT" : "DIV", sp ? "S" : "D", a, b);
  n_bad++;
}

// Back-to-back stream: next op starts in the done_o cycle of the previous one.
struct Op { uint64_t a, b; bool sq, sp; };
static void run_stream(const std::vector<Op>& ops) {
  size_t i = 0;
  if (ops.empty()) return;
  dut->kill_i = 0;
  while (!dut->ready_o) tick();
  Op cur = ops[0];
  dut->a_i = cur.a; dut->b_i = cur.b; dut->is_sqrt_i = cur.sq; dut->is_sp_i = cur.sp; dut->start_i = 1;
  tick();
  dut->start_i = 0;
  int c = 1;
  while (true) {
    if (dut->done_o) {
      if (c != expected_lat(cur.sq, cur.sp)) { n_lat_bad++; if (n_lat_bad < 10) printf("LATENCY(b2b) %d\n", c); }
      check(cur.a, cur.b, cur.sq, cur.sp);
      if (++i >= ops.size()) { tick(); return; }
      if (!dut->ready_o) { printf("ERROR: not ready in done cycle\n"); n_bad++; return; }
      cur = ops[i];
      dut->a_i = cur.a; dut->b_i = cur.b; dut->is_sqrt_i = cur.sq; dut->is_sp_i = cur.sp; dut->start_i = 1;
      tick();
      dut->start_i = 0;
      c = 1;
      continue;
    }
    if (c > 40) { printf("ERROR: stream hang\n"); n_bad++; return; }
    tick();
    c++;
  }
}

// ---------------------------------------------------------------- stimulus
static std::mt19937_64 rng(0x5EED2026ull);
static uint64_t r64() { return rng(); }
static uint64_t rbits(int n) { return n >= 64 ? r64() : (r64() & ((1ull << n) - 1)); }
static int rint(int lo, int hi) { return lo + (int)(r64() % (uint64_t)(hi - lo + 1)); }

static uint64_t mk_dp(int s, int ex, uint64_t f) { return ((uint64_t)s << 63) | ((uint64_t)ex << 52) | (f & ((1ull << 52) - 1)); }
static uint64_t mk_sp(int s, int ex, uint64_t f) {
  return 0xFFFFFFFF00000000ull | ((uint64_t)s << 31) | ((uint64_t)ex << 23) | (f & 0x7FFFFF);
}

static uint64_t frac_pattern(int fw) {
  switch (rint(0, 5)) {
    case 0: return rbits(fw);
    case 1: return rbits(rint(0, 6));                                     // near 1.0 (few low bits)
    case 2: return ((1ull << fw) - 1) ^ rbits(rint(0, 6));                // near 2.0
    case 3: return rbits(fw) & ~((1ull << rint(0, fw)) - 1);              // trailing zeros
    case 4: return rbits(fw) | ((1ull << rint(0, fw)) - 1);               // trailing ones
    default: return (1ull << rint(0, fw - 1)) | rbits(rint(0, 3));        // sparse
  }
}

static uint64_t gen_operand(bool sp, int mode) {
  const int fw = sp ? 23 : 52, emax = sp ? 255 : 2047, bias = sp ? 127 : 1023;
  int s = (int)(r64() & 1);
  int ex;
  uint64_t f;
  switch (mode) {
    case 0:  // uniform bits
      if (sp) return (r64() % 200 == 0) ? r64() : (0xFFFFFFFF00000000ull | rbits(32));
      return r64();
    case 1:  // near-1 significands, moderate exponents
      ex = bias + rint(-40, 40);
      f = frac_pattern(fw);
      break;
    case 2:  // extreme exponents incl. subnormals
      switch (rint(0, 3)) {
        case 0: ex = 0; break;
        case 1: ex = rint(1, 4); break;
        case 2: ex = rint(emax - 4, emax - 1); break;
        default: ex = rint(0, sp ? 30 : 80); break;
      }
      f = frac_pattern(fw);
      if (ex == 0 && f == 0) f = 1;
      break;
    default:  // any finite normal / subnormal
      ex = rint(0, emax - 1);
      f = frac_pattern(fw);
      break;
  }
  return sp ? mk_sp(s, ex, f) : mk_dp(s, ex, f);
}

// pick (a,b) so that the quotient exponent lands near emin / deep underflow / near overflow
static void gen_boundary_div(bool sp, uint64_t& a, uint64_t& b) {
  const int fw = sp ? 23 : 52, emax = sp ? 255 : 2047, bias = sp ? 127 : 1023;
  const int emin = 1 - bias;
  int target;
  switch (rint(0, 3)) {
    case 0: target = emin + rint(-3, 2); break;                     // emin boundary
    case 1: target = emin - rint(3, 60); break;                     // deep underflow (+ beyond)
    case 2: target = emin - rint(0, fw + 4); break;                 // across subnormal range
    default: target = (emax - 1 - bias) + rint(-2, 3); break;       // overflow range
  }
  int eb = rint(1, emax - 1);
  int ea = target + (eb - bias) + bias;
  if (ea < 1 || ea > emax - 1) {
    eb = (target < 0) ? emax - 1 - rint(0, 20) : rint(1, 20);
    ea = target + eb;
    if (ea < 1) ea = 1;
    if (ea > emax - 1) ea = emax - 1;
  }
  int sa = (int)(r64() & 1), sb = (int)(r64() & 1);
  uint64_t fa = frac_pattern(fw), fb = frac_pattern(fw);
  if (r64() & 1) fb = fa ^ rbits(rint(0, 3));   // quotient near 1 (cmp boundary)
  a = sp ? mk_sp(sa, ea, fa) : mk_dp(sa, ea, fa);
  b = sp ? mk_sp(sb, eb, fb) : mk_dp(sb, eb, fb);
  if (rint(0, 7) == 0) {  // subnormal dividend
    a = sp ? mk_sp(sa, 0, fa | 1) : mk_dp(sa, 0, fa | 1);
  }
}

static uint64_t dbl_bits(double d) { uint64_t u; memcpy(&u, &d, 8); return u; }
static uint64_t flt_bits(float f) { uint32_t u; memcpy(&u, &f, 4); return 0xFFFFFFFF00000000ull | u; }

// exact quotient: a = p*q, b = q (exactly representable), scaled
static void gen_exact_div(bool sp, uint64_t& a, uint64_t& b) {
  int w = sp ? 12 : 26;
  uint64_t p = rbits(w) | 1, q = rbits(w) | 1;
  if (r64() & 1) p >>= rint(0, w - 1);
  if (p == 0) p = 1;
  int sa = rint(-60, 60), sb = rint(-60, 60);
  if (sp) {
    a = flt_bits(ldexpf((float)(p * q), sa / 2) * ((r64() & 1) ? -1.f : 1.f));
    b = flt_bits(ldexpf((float)q, sb / 2));
  } else {
    a = dbl_bits(ldexp((double)(p * q), sa) * ((r64() & 1) ? -1.0 : 1.0));
    b = dbl_bits(ldexp((double)q, sb));
  }
}

static uint64_t gen_square(bool sp) {
  int w = sp ? 12 : 26;
  uint64_t m = rbits(w) | 1;
  if (r64() & 1) m >>= rint(0, w - 1);
  if (m == 0) m = 1;
  int sc = rint(-60, 60);
  if (sp) return flt_bits(ldexpf((float)(m * m), sc));
  return dbl_bits(ldexp((double)(m * m), sc));
}

static std::vector<uint64_t> corner_values(bool sp) {
  std::vector<uint64_t> v;
  if (sp) {
    uint32_t c[] = {0x00000000, 0x80000000, 0x7F800000, 0xFF800000, 0x7FC00000, 0xFFC00000, 0x7FA00000,
                    0xFF800001, 0x7FFFFFFF, 0x00000001, 0x80000001, 0x007FFFFF, 0x00400000, 0x00000002,
                    0x00800000, 0x80800000, 0x7F7FFFFF, 0xFF7FFFFF, 0x3F800000, 0xBF800000, 0x40000000,
                    0x3FC00000, 0x3FFFFFFF, 0x3F800001, 0x40800000, 0x40400000, 0x00800001, 0x7F000000};
    for (uint32_t x : c) v.push_back(0xFFFFFFFF00000000ull | x);
    v.push_back(0x000000003F800000ull);   // unboxed -> canonical qNaN
    v.push_back(0x7FFFFFFF3F800000ull);   // partially boxed -> canonical qNaN
    v.push_back(0xFFFFFFFE00000000ull);   // unboxed zero pattern
  } else {
    uint64_t c[] = {0x0000000000000000ull, 0x8000000000000000ull, 0x7FF0000000000000ull, 0xFFF0000000000000ull,
                    0x7FF8000000000000ull, 0xFFF8000000000001ull, 0x7FF0000000000001ull, 0x7FF4000000000000ull,
                    0xFFF7FFFFFFFFFFFFull, 0x0000000000000001ull, 0x8000000000000001ull, 0x000FFFFFFFFFFFFFull,
                    0x0008000000000000ull, 0x0000000000000002ull, 0x0010000000000000ull, 0x8010000000000000ull,
                    0x7FEFFFFFFFFFFFFFull, 0xFFEFFFFFFFFFFFFFull, 0x3FF0000000000000ull, 0xBFF0000000000000ull,
                    0x4000000000000000ull, 0x3FF8000000000000ull, 0x3FFFFFFFFFFFFFFFull, 0x3FF0000000000001ull,
                    0x4010000000000000ull, 0x4008000000000000ull, 0x0010000000000001ull, 0x7FE0000000000000ull,
                    0x3CA0000000000000ull, 0x0000000080000000ull};
    for (uint64_t x : c) v.push_back(x);
  }
  return v;
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  uint64_t n_random = 2400000;
  if (argc > 1 && argv[1][0] != '+') n_random = strtoull(argv[1], nullptr, 0);
  dut = new Vvela_fdivsqrt_srt4;
  dut->clk_i = 0; dut->rst_ni = 0; dut->kill_i = 0; dut->start_i = 0;
  dut->a_i = 0; dut->b_i = 0; dut->is_sqrt_i = 0; dut->is_sp_i = 0;
  dut->eval();
  for (int i = 0; i < 4; i++) tick();
  dut->rst_ni = 1;
  tick();

  // ---- 1. directed corners: all pairs (div) and all values (sqrt)
  for (int sp = 0; sp < 2; sp++) {
    auto cv = corner_values(sp);
    for (uint64_t a : cv) {
      run_op(a, 0, true, sp);
      for (uint64_t b : cv) run_op(a, b, false, sp);
    }
  }
  uint64_t n_dir = n_ops;
  printf("[directed corners] ops=%" PRIu64 " bad=%" PRIu64 "\n", n_dir, n_bad);

  // ---- 2. exact quotients / perfect squares / odd-even exponents / emin boundary
  for (int i = 0; i < 40000; i++) {
    bool sp = i & 1;
    uint64_t a, b;
    gen_exact_div(sp, a, b);
    run_op(a, b, false, sp);
    run_op(gen_square(sp), 0, true, sp);
    gen_boundary_div(sp, a, b);
    run_op(a, b, false, sp);
  }
  // sqrt over every exponent (odd/even, subnormal radicands)
  for (int sp = 0; sp < 2; sp++) {
    int emax = sp ? 255 : 2047, fw = sp ? 23 : 52;
    for (int ex = 0; ex < emax; ex++) {
      for (int k = 0; k < 4; k++) {
        uint64_t f = frac_pattern(fw);
        if (ex == 0 && f == 0) f = 1;
        run_op(sp ? mk_sp(0, ex, f) : mk_dp(0, ex, f), 0, true, sp);
      }
    }
  }
  printf("[structured] ops=%" PRIu64 " bad=%" PRIu64 "\n", n_ops - n_dir, n_bad);

  // ---- 3. kill mid-operation, ignored starts while busy
  uint64_t k0 = n_ops;
  for (int i = 0; i < 20000; i++) {
    bool sp = r64() & 1, sq = r64() & 1;
    uint64_t a = gen_operand(sp, rint(0, 3)), b = gen_operand(sp, rint(0, 3));
    if (sq) a &= sp ? ~0x80000000ull : ~0x8000000000000000ull;
    int lat = expected_lat(sq, sp);
    run_op(a, b, sq, sp, rint(1, lat - 1));        // abort at a random cycle
    run_op(a, b, sq, sp, 0, (i & 3) == 0);         // then the same op runs clean
  }
  // kill coincident with start: start ignored
  for (int i = 0; i < 100; i++) {
    dut->a_i = r64(); dut->b_i = r64(); dut->start_i = 1; dut->kill_i = 1;
    tick();
    dut->start_i = 0; dut->kill_i = 0;
    if (!dut->ready_o) { printf("ERROR: start honoured with kill\n"); n_bad++; }
    for (int c = 0; c < 20; c++) { tick(); if (dut->done_o) { printf("ERROR: spurious done\n"); n_bad++; } }
  }
  printf("[kill/noise] kills=%" PRIu64 " ops=%" PRIu64 " bad=%" PRIu64 "\n", n_kill, n_ops - k0, n_bad);

  // ---- 4. random, back-to-back streams
  uint64_t r0 = n_ops;
  std::vector<Op> batch;
  batch.reserve(1024);
  while (n_ops - r0 < n_random) {
    batch.clear();
    for (int i = 0; i < 1000; i++) {
      Op o;
      o.sp = r64() & 1;
      o.sq = (r64() % 3) == 0;
      int sel = rint(0, 9);
      if (sel <= 3) {
        o.a = gen_operand(o.sp, sel);
        o.b = gen_operand(o.sp, rint(0, 3));
      } else if (sel <= 6) {
        o.a = gen_operand(o.sp, rint(1, 3));
        o.b = gen_operand(o.sp, rint(1, 3));
      } else if (sel == 7) {
        gen_boundary_div(o.sp, o.a, o.b);
      } else if (sel == 8) {
        gen_exact_div(o.sp, o.a, o.b);
        if (o.sq) o.a = gen_square(o.sp);
      } else {
        o.a = gen_operand(o.sp, 2);
        o.b = gen_operand(o.sp, 2);
      }
      if (o.sq && (r64() % 8)) o.a &= o.sp ? ~0x80000000ull : ~0x8000000000000000ull;
      batch.push_back(o);
    }
    run_stream(batch);
  }
  printf("[random b2b] ops=%" PRIu64 " bad=%" PRIu64 "\n", n_ops - r0, n_bad);

  printf("---------------------------------------------------------------\n");
  printf("total ops=%" PRIu64 " (div.d=%" PRIu64 " div.s=%" PRIu64 " sqrt.d=%" PRIu64 " sqrt.s=%" PRIu64
         ") specials=%" PRIu64 " denormalized=%" PRIu64 " kills=%" PRIu64 " cycles=%" PRIu64 "\n",
         n_ops, n_cat[0][0], n_cat[0][1], n_cat[1][0], n_cat[1][1], n_spec, n_denorm, n_kill, g_cycles);
  printf("latency: FDIV.D=%d FDIV.S=%d FSQRT.D=%d FSQRT.S=%d (violations=%" PRIu64 ")\n",
         LAT_DIV_DP, LAT_DIV_SP, LAT_SQ_DP, LAT_SQ_SP, n_lat_bad);
  bool pass = (n_bad == 0 && n_lat_bad == 0);
  printf("%s: %" PRIu64 " mismatches\n", pass ? "PASS" : "FAIL", n_bad + n_lat_bad);
  dut->final();
  delete dut;
  return pass ? 0 : 1;
}

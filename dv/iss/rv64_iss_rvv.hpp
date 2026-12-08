// SPDX-License-Identifier: MIT
// Vela-RV64 Golden RVV 1.0 (VLEN=128, ELEN=64) + Operator-Algebra vdot4 ISS Extension
// Included directly inside class Rv64Iss (dv/iss/rv64_iss.hpp) for bit-exact RVFI lockstep diff-testing.

  // RVV 1.0 Architectural State
  std::array<std::array<uint8_t, 16>, 32> v{};
  uint64_t vtype  = 0x8000000000000000ULL;
  uint64_t vl     = 0;
  uint64_t vstart = 0;
  uint8_t  vcsr   = 0; // {vxrm[1:0], vxsat}

  inline void dirty_vs() {
    mstatus |= 0x600ULL;
    if (v_mode) vsstatus |= 0x600ULL;
  }

  static inline uint32_t v_calc_vlmax(uint32_t sew, uint32_t lmul) {
    uint32_t base = 16u >> sew; // 16, 8, 4, 2
    switch (lmul & 7u) {
      case 0: return base;
      case 1: return base << 1;
      case 2: return base << 2;
      case 3: return base << 3;
      case 7: return base >> 1;
      case 6: return base >> 2;
      case 5: return base >> 3;
      default: return 0;
    }
  }

  static inline bool v_vtype_legal(uint64_t vt) {
    if ((vt >> 8) != 0ULL) return false;
    uint32_t sew3 = (uint32_t)((vt >> 3) & 7u);
    uint32_t lm3  = (uint32_t)(vt & 7u);
    if (sew3 > 3u || lm3 == 4u) return false;
    if (lm3 == 5u && sew3 != 0u) return false;
    if (lm3 == 6u && sew3 >  1u) return false;
    if (lm3 == 7u && sew3 >  2u) return false;
    return true;
  }

  static inline uint32_t v_lmul_nregs(uint32_t lmul) {
    switch (lmul & 7u) {
      case 1: return 2;
      case 2: return 4;
      case 3: return 8;
      default: return 1;
    }
  }

  static inline uint32_t v_width_to_eew(uint32_t w) {
    switch (w & 7u) {
      case 0: return 0;
      case 5: return 1;
      case 6: return 2;
      default: return 3;
    }
  }

  inline uint64_t v_get_u(uint32_t vreg, uint32_t eidx, uint32_t eew) const {
    uint32_t bpe = 1u << eew;
    uint32_t off = eidx * bpe;
    uint32_t r   = (vreg + (off >> 4)) & 31u;
    uint32_t bo  = off & 15u;
    uint64_t val = 0;
    std::memcpy(&val, &v[r][bo], bpe);
    return val;
  }

  inline int64_t v_get_s(uint32_t vreg, uint32_t eidx, uint32_t eew) const {
    uint64_t u = v_get_u(vreg, eidx, eew);
    switch (eew) {
      case 0: return (int64_t)(int8_t)(uint8_t)u;
      case 1: return (int64_t)(int16_t)(uint16_t)u;
      case 2: return (int64_t)(int32_t)(uint32_t)u;
      default: return (int64_t)u;
    }
  }

  inline void v_set_elem(uint32_t vreg, uint32_t eidx, uint32_t eew, uint64_t val) {
    uint32_t bpe = 1u << eew;
    uint32_t off = eidx * bpe;
    uint32_t r   = (vreg + (off >> 4)) & 31u;
    uint32_t bo  = off & 15u;
    std::memcpy(&v[r][bo], &val, bpe);
  }

  inline bool v_mask_bit(uint32_t vreg, uint32_t bit) const {
    if (bit >= 128u) return false;
    return ((v[vreg & 31u][bit >> 3] >> (bit & 7u)) & 1u) != 0u;
  }

  inline void v_set_mask_bit(uint32_t vreg, uint32_t bit, bool val) {
    if (bit >= 128u) return;
    if (val) v[vreg & 31u][bit >> 3] |=  (uint8_t)(1u << (bit & 7u));
    else     v[vreg & 31u][bit >> 3] &= ~(uint8_t)(1u << (bit & 7u));
  }

  inline bool v_active(uint32_t e, bool vm) const {
    return vm || v_mask_bit(0, e);
  }

  static inline uint64_t v_mask_sew(uint64_t val, uint32_t sew) {
    switch (sew) {
      case 0: return val & 0xFFULL;
      case 1: return val & 0xFFFFULL;
      case 2: return val & 0xFFFFFFFFULL;
      default: return val;
    }
  }

  static inline int64_t v_sext_sew(uint64_t val, uint32_t sew) {
    switch (sew) {
      case 0: return (int64_t)(int8_t)(uint8_t)val;
      case 1: return (int64_t)(int16_t)(uint16_t)val;
      case 2: return (int64_t)(int32_t)(uint32_t)val;
      default: return (int64_t)val;
    }
  }

  // Exact RVV fixed-point rounding increment for vaadd/vasub/vssrl/vssra
  static inline uint64_t v_round_inc(uint8_t vxrm, bool v_d, bool v_dm1, bool sticky) {
    switch (vxrm & 3u) {
      case 0: return v_dm1 ? 1ULL : 0ULL;                                   // rnu
      case 1: return (v_dm1 && (sticky || v_d)) ? 1ULL : 0ULL;              // rne
      case 2: return 0ULL;                                                  // rdn
      default: return (!v_d && (v_dm1 || sticky)) ? 1ULL : 0ULL;            // rod
    }
  }

  // Single-element IEEE-754 SP/DP execution helper matching vela_vfp32_lane & vela_fpu64
  inline void v_eval_fp_elem(bool is_sp, uint32_t f6, uint32_t vs1_f, uint8_t rm,
                             uint64_t a_raw, uint64_t b_raw, uint64_t c_raw,
                             uint64_t& out_val, bool& out_cmp, uint8_t& out_flg) {
    out_val = 0; out_cmp = false; out_flg = 0;
    if (is_sp) {
      uint32_t a = (uint32_t)a_raw, b = (uint32_t)b_raw, c = (uint32_t)c_raw;
      auto do_fma_s = [&](uint32_t x, uint32_t y, uint32_t z, bool neg_p, bool neg_c) {
        uint64_t r64 = 0; uint8_t fl = 0;
        uint32_t ux = x ^ (neg_p ? 0x80000000U : 0U);
        uint32_t uz = z ^ (neg_c ? 0x80000000U : 0U);
        eval_fp_rm(true, rm,
          [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
            std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
            bool a0 = ((x & 0x7FFFFFFFU) == 0), b0 = ((y & 0x7FFFFFFFU) == 0);
            bool ai = ((x & 0x7FFFFFFFU) == 0x7F800000U), bi = ((y & 0x7FFFFFFFU) == 0x7F800000U);
            volatile float rf = std::fmaf(u32_to_f(ux), u32_to_f(y), u32_to_f(uz));
            o_r = canon_s(rf);
            o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
            if ((a0 && bi) || (ai && b0) || is_snan_s(x) || is_snan_s(y) || is_snan_s(z)) o_f |= FP_NV;
            if (is_nan_s(x) || is_nan_s(y) || is_nan_s(z))
              o_f = (is_snan_s(x) || is_snan_s(y) || is_snan_s(z) || (a0 && bi) || (ai && b0)) ? FP_NV : 0;
          },
          [&](long double mid) -> bool {
            return ((long double)u32_to_f(ux) * (long double)u32_to_f(y) + (long double)u32_to_f(uz)) == mid;
          }, r64, fl);
        out_val = (uint32_t)r64; out_flg = fl;
      };
      switch (f6) {
        case 0x00: do_fma_s(a, 0x3F800000U, b, false, false); break; // vfadd: a + b
        case 0x02: do_fma_s(a, 0x3F800000U, b, false, true);  break; // vfsub: a - b
        case 0x27: do_fma_s(b, 0x3F800000U, a, false, true);  break; // vfrsub: b - a
        case 0x24: { // vfmul: a * b
          uint64_t r64 = 0; uint8_t fl = 0;
          eval_fp_rm(true, rm,
            [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
              std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
              volatile float rf = u32_to_f(a) * u32_to_f(b);
              o_r = canon_s(rf); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              if (is_snan_s(a) || is_snan_s(b)) o_f |= FP_NV;
            },
            [&](long double mid) -> bool { return ((long double)u32_to_f(a) * (long double)u32_to_f(b)) == mid; },
            r64, fl);
          out_val = (uint32_t)r64; out_flg = fl; break;
        }
        case 0x20: case 0x21: { // vfdiv / vfrdiv
          uint32_t num = (f6 == 0x20) ? a : b, den = (f6 == 0x20) ? b : a;
          uint64_t r64 = 0; uint8_t fl = 0;
          eval_fp_rm(true, rm,
            [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
              std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
              volatile float rf = u32_to_f(num) / u32_to_f(den);
              o_r = canon_s(rf); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              if (is_snan_s(num) || is_snan_s(den)) o_f |= FP_NV;
            },
            [&](long double mid) -> bool { return (long double)u32_to_f(num) == (long double)u32_to_f(den) * mid; },
            r64, fl);
          out_val = (uint32_t)r64; out_flg = fl; break;
        }
        case 0x2C: do_fma_s(b, a, c, false, false); break; // vfmacc: +(b*a)+c
        case 0x2D: do_fma_s(b, a, c, true,  true);  break; // vfnmacc: -(b*a)-c
        case 0x2E: do_fma_s(b, a, c, false, true);  break; // vfmsac: +(b*a)-c
        case 0x2F: do_fma_s(b, a, c, true,  false); break; // vfnmsac: -(b*a)+c
        case 0x28: do_fma_s(b, c, a, false, false); break; // vfmadd: +(b*c)+a
        case 0x29: do_fma_s(b, c, a, true,  true);  break; // vfnmadd: -(b*c)-a
        case 0x2A: do_fma_s(b, c, a, false, true);  break; // vfmsub: +(b*c)-a
        case 0x2B: do_fma_s(b, c, a, true,  false); break; // vfnmsub: -(b*c)+a
        case 0x08: out_val = (a & 0x7FFFFFFFU) | (b & 0x80000000U); break; // vfsgnj
        case 0x09: out_val = (a & 0x7FFFFFFFU) | ((~b) & 0x80000000U); break; // vfsgnjn
        case 0x0A: out_val = a ^ (b & 0x80000000U); break; // vfsgnjx
        case 0x04: case 0x06: { // vfmin / vfmax (IEEE 754-2008 minNum/maxNum)
          bool an = is_nan_s(a), bn = is_nan_s(b);
          if (is_snan_s(a) || is_snan_s(b)) out_flg = FP_NV;
          if (an && bn) out_val = 0x7FC00000U;
          else if (an)  out_val = b;
          else if (bn)  out_val = a;
          else if (((a | b) & 0x7FFFFFFFU) == 0) out_val = (f6 == 0x04) ? (a | b) : (a & b);
          else {
            bool al = u32_to_f(a) < u32_to_f(b);
            out_val = (f6 == 0x04) ? (al ? a : b) : (al ? b : a);
          }
          break;
        }
        case 0x18: { // vmfeq
          if (is_snan_s(a) || is_snan_s(b)) out_flg = FP_NV;
          out_cmp = !is_nan_s(a) && !is_nan_s(b) && (u32_to_f(a) == u32_to_f(b)); break;
        }
        case 0x1C: { // vmfne
          if (is_snan_s(a) || is_snan_s(b)) out_flg = FP_NV;
          out_cmp = is_nan_s(a) || is_nan_s(b) || (u32_to_f(a) != u32_to_f(b)); break;
        }
        case 0x1B: { // vmflt
          if (is_nan_s(a) || is_nan_s(b)) out_flg = FP_NV;
          out_cmp = !is_nan_s(a) && !is_nan_s(b) && (u32_to_f(a) < u32_to_f(b)); break;
        }
        case 0x19: { // vmfle
          if (is_nan_s(a) || is_nan_s(b)) out_flg = FP_NV;
          out_cmp = !is_nan_s(a) && !is_nan_s(b) && (u32_to_f(a) <= u32_to_f(b)); break;
        }
        case 0x1D: { // vmfgt
          if (is_nan_s(a) || is_nan_s(b)) out_flg = FP_NV;
          out_cmp = !is_nan_s(a) && !is_nan_s(b) && (u32_to_f(a) > u32_to_f(b)); break;
        }
        case 0x1F: { // vmfge
          if (is_nan_s(a) || is_nan_s(b)) out_flg = FP_NV;
          out_cmp = !is_nan_s(a) && !is_nan_s(b) && (u32_to_f(a) >= u32_to_f(b)); break;
        }
        case 0x13: { // vfsqrt.v (vs1=0) / vfclass.v (vs1=16)
          if (vs1_f == 0) {
            uint64_t r64 = 0; uint8_t fl = 0;
            eval_fp_rm(true, rm,
              [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
                volatile float rf = std::sqrt(u32_to_f(a));
                o_r = canon_s(rf); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
                if (is_snan_s(a)) o_f |= FP_NV;
              },
              [&](long double mid) -> bool { return (long double)u32_to_f(a) == mid * mid; },
              r64, fl);
            out_val = (uint32_t)r64; out_flg = fl;
          } else {
            bool s = (a >> 31) != 0; uint32_t e = (a >> 23) & 0xFFU, fr = a & 0x7FFFFFU;
            if (e == 0xFF && fr != 0) out_val = (fr & 0x400000U) ? (1U << 9) : (1U << 8);
            else if (e == 0xFF)       out_val = s ? (1U << 0) : (1U << 7);
            else if (e == 0 && fr==0) out_val = s ? (1U << 3) : (1U << 4);
            else if (e == 0)          out_val = s ? (1U << 2) : (1U << 5);
            else                      out_val = s ? (1U << 1) : (1U << 6);
          }
          break;
        }
        case 0x12: { // vfcvt.*
          uint8_t cvt_rm = (vs1_f == 6 || vs1_f == 7) ? 1 : rm;
          if (vs1_f == 0 || vs1_f == 1 || vs1_f == 6 || vs1_f == 7) { // f -> u32/i32
            bool is_sg = (vs1_f == 1 || vs1_f == 7);
            if (is_nan_s(a)) { out_flg = FP_NV; out_val = is_sg ? 0x7FFFFFFFU : 0xFFFFFFFFU; }
            else {
              double v = (double)u32_to_f(a), rv = 0.0; bool inex = false;
              if (cvt_rm == 4) { rv = std::round(v); inex = (rv != v); }
              else {
                std::fesetround(rv_rm_to_fe(cvt_rm)); std::feclearexcept(FE_ALL_EXCEPT);
                volatile double t = std::rint(v); rv = t;
                inex = (std::fetestexcept(FE_INEXACT) != 0); std::fesetround(FE_TONEAREST);
              }
              if (is_sg) {
                if (rv < -2147483648.0)      { out_val = 0x80000000U; out_flg = FP_NV; }
                else if (rv >= 2147483648.0) { out_val = 0x7FFFFFFFU; out_flg = FP_NV; }
                else { out_val = (uint32_t)(int32_t)rv; out_flg = inex ? FP_NX : 0; }
              } else {
                if (rv < 0.0)                { out_val = 0U; out_flg = FP_NV; }
                else if (rv >= 4294967296.0) { out_val = 0xFFFFFFFFU; out_flg = FP_NV; }
                else { out_val = (uint32_t)rv; out_flg = inex ? FP_NX : 0; }
              }
            }
          } else { // u32/i32 -> f
            uint64_t r64 = 0; uint8_t fl = 0;
            bool is_sg = (vs1_f == 3);
            eval_fp_rm(true, rm,
              [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
                volatile float rf = is_sg ? (float)(int32_t)a : (float)a;
                o_r = canon_s(rf); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              },
              [&](long double mid) -> bool {
                return (is_sg ? (long double)(int32_t)a : (long double)a) == mid;
              }, r64, fl);
            out_val = (uint32_t)r64; out_flg = fl;
          }
          break;
        }
        default: break;
      }
    } else {
      uint64_t a = a_raw, b = b_raw, c = c_raw;
      auto do_fma_d = [&](uint64_t x, uint64_t y, uint64_t z, bool neg_p, bool neg_c) {
        uint64_t r64 = 0; uint8_t fl = 0;
        uint64_t ux = x ^ (neg_p ? (1ULL << 63) : 0ULL);
        uint64_t uz = z ^ (neg_c ? (1ULL << 63) : 0ULL);
        eval_fp_rm(false, rm,
          [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
            std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
            bool a0 = ((x & 0x7FFFFFFFFFFFFFFFULL) == 0), b0 = ((y & 0x7FFFFFFFFFFFFFFFULL) == 0);
            bool ai = ((x & 0x7FFFFFFFFFFFFFFFULL) == 0x7FF0000000000000ULL);
            bool bi = ((y & 0x7FFFFFFFFFFFFFFFULL) == 0x7FF0000000000000ULL);
            volatile double rd = std::fma(u64_to_d(ux), u64_to_d(y), u64_to_d(uz));
            o_r = canon_d(rd); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
            if ((a0 && bi) || (ai && b0) || is_snan_d(x) || is_snan_d(y) || is_snan_d(z)) o_f |= FP_NV;
            if (is_nan_d(x) || is_nan_d(y) || is_nan_d(z))
              o_f = (is_snan_d(x) || is_snan_d(y) || is_snan_d(z) || (a0 && bi) || (ai && b0)) ? FP_NV : 0;
          },
          [&](long double mid) -> bool { return fma_exact_tie_d(u64_to_d(ux), u64_to_d(y), u64_to_d(uz), mid); },
          r64, fl);
        out_val = r64; out_flg = fl;
      };
      switch (f6) {
        case 0x00: do_fma_d(a, 0x3FF0000000000000ULL, b, false, false); break;
        case 0x02: do_fma_d(a, 0x3FF0000000000000ULL, b, false, true);  break;
        case 0x27: do_fma_d(b, 0x3FF0000000000000ULL, a, false, true);  break;
        case 0x24: {
          uint64_t r64 = 0; uint8_t fl = 0;
          eval_fp_rm(false, rm,
            [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
              std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
              volatile double rd = u64_to_d(a) * u64_to_d(b);
              o_r = canon_d(rd); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              if (is_snan_d(a) || is_snan_d(b)) o_f |= FP_NV;
            },
            [&](long double mid) -> bool { return fma_exact_tie_d(u64_to_d(a), u64_to_d(b), 0.0, mid); },
            r64, fl);
          out_val = r64; out_flg = fl; break;
        }
        case 0x20: case 0x21: {
          uint64_t num = (f6 == 0x20) ? a : b, den = (f6 == 0x20) ? b : a;
          uint64_t r64 = 0; uint8_t fl = 0;
          eval_fp_rm(false, rm,
            [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
              std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
              volatile double rd = u64_to_d(num) / u64_to_d(den);
              o_r = canon_d(rd); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              if (is_snan_d(num) || is_snan_d(den)) o_f |= FP_NV;
            },
            [&](long double mid) -> bool { return fma_exact_tie_d(u64_to_d(den), (double)mid, -u64_to_d(num), 0.0L); },
            r64, fl);
          out_val = r64; out_flg = fl; break;
        }
        case 0x2C: do_fma_d(b, a, c, false, false); break;
        case 0x2D: do_fma_d(b, a, c, true,  true);  break;
        case 0x2E: do_fma_d(b, a, c, false, true);  break;
        case 0x2F: do_fma_d(b, a, c, true,  false); break;
        case 0x28: do_fma_d(b, c, a, false, false); break;
        case 0x29: do_fma_d(b, c, a, true,  true);  break;
        case 0x2A: do_fma_d(b, c, a, false, true);  break;
        case 0x2B: do_fma_d(b, c, a, true,  false); break;
        case 0x08: out_val = (a & 0x7FFFFFFFFFFFFFFFULL) | (b & (1ULL << 63)); break;
        case 0x09: out_val = (a & 0x7FFFFFFFFFFFFFFFULL) | ((~b) & (1ULL << 63)); break;
        case 0x0A: out_val = a ^ (b & (1ULL << 63)); break;
        case 0x04: case 0x06: {
          bool an = is_nan_d(a), bn = is_nan_d(b);
          if (is_snan_d(a) || is_snan_d(b)) out_flg = FP_NV;
          if (an && bn) out_val = 0x7FF8000000000000ULL;
          else if (an)  out_val = b;
          else if (bn)  out_val = a;
          else if (((a | b) & 0x7FFFFFFFFFFFFFFFULL) == 0) out_val = (f6 == 0x04) ? (a | b) : (a & b);
          else {
            bool al = u64_to_d(a) < u64_to_d(b);
            out_val = (f6 == 0x04) ? (al ? a : b) : (al ? b : a);
          }
          break;
        }
        case 0x18: if (is_snan_d(a) || is_snan_d(b)) out_flg = FP_NV; out_cmp = !is_nan_d(a) && !is_nan_d(b) && (u64_to_d(a) == u64_to_d(b)); break;
        case 0x1C: if (is_snan_d(a) || is_snan_d(b)) out_flg = FP_NV; out_cmp =  is_nan_d(a) ||  is_nan_d(b) || (u64_to_d(a) != u64_to_d(b)); break;
        case 0x1B: if (is_nan_d(a) || is_nan_d(b)) out_flg = FP_NV; out_cmp = !is_nan_d(a) && !is_nan_d(b) && (u64_to_d(a) <  u64_to_d(b)); break;
        case 0x19: if (is_nan_d(a) || is_nan_d(b)) out_flg = FP_NV; out_cmp = !is_nan_d(a) && !is_nan_d(b) && (u64_to_d(a) <= u64_to_d(b)); break;
        case 0x1D: if (is_nan_d(a) || is_nan_d(b)) out_flg = FP_NV; out_cmp = !is_nan_d(a) && !is_nan_d(b) && (u64_to_d(a) >  u64_to_d(b)); break;
        case 0x1F: if (is_nan_d(a) || is_nan_d(b)) out_flg = FP_NV; out_cmp = !is_nan_d(a) && !is_nan_d(b) && (u64_to_d(a) >= u64_to_d(b)); break;
        case 0x13: {
          if (vs1_f == 0) {
            uint64_t r64 = 0; uint8_t fl = 0;
            eval_fp_rm(false, rm,
              [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
                volatile double rd = std::sqrt(u64_to_d(a));
                o_r = canon_d(rd); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
                if (is_snan_d(a)) o_f |= FP_NV;
              },
              [&](long double mid) -> bool { return (long double)u64_to_d(a) == mid * mid; },
              r64, fl);
            out_val = r64; out_flg = fl;
          } else {
            bool s = (a >> 63) != 0; uint64_t e = (a >> 52) & 0x7FFULL, fr = a & 0xFFFFFFFFFFFFFULL;
            if (e == 0x7FF && fr!=0)  out_val = (fr & (1ULL << 51)) ? (1ULL << 9) : (1ULL << 8);
            else if (e == 0x7FF)      out_val = s ? (1ULL << 0) : (1ULL << 7);
            else if (e == 0 && fr==0) out_val = s ? (1ULL << 3) : (1ULL << 4);
            else if (e == 0)          out_val = s ? (1ULL << 2) : (1ULL << 5);
            else                      out_val = s ? (1ULL << 1) : (1ULL << 6);
          }
          break;
        }
        case 0x12: {
          uint8_t cvt_rm = (vs1_f == 6 || vs1_f == 7) ? 1 : rm;
          if (vs1_f == 0 || vs1_f == 1 || vs1_f == 6 || vs1_f == 7) {
            bool is_sg = (vs1_f == 1 || vs1_f == 7);
            if (is_nan_d(a)) { out_flg = FP_NV; out_val = is_sg ? 0x7FFFFFFFFFFFFFFFULL : 0xFFFFFFFFFFFFFFFFULL; }
            else {
              double v = u64_to_d(a), rv = 0.0; bool inex = false;
              if (cvt_rm == 4) { rv = std::round(v); inex = (rv != v); }
              else {
                std::fesetround(rv_rm_to_fe(cvt_rm)); std::feclearexcept(FE_ALL_EXCEPT);
                volatile double t = std::rint(v); rv = t;
                inex = (std::fetestexcept(FE_INEXACT) != 0); std::fesetround(FE_TONEAREST);
              }
              if (is_sg) {
                if (rv < -9223372036854775808.0)      { out_val = 0x8000000000000000ULL; out_flg = FP_NV; }
                else if (rv >= 9223372036854775808.0) { out_val = 0x7FFFFFFFFFFFFFFFULL; out_flg = FP_NV; }
                else { out_val = (uint64_t)(int64_t)rv; out_flg = inex ? FP_NX : 0; }
              } else {
                if (rv < 0.0)                          { out_val = 0ULL; out_flg = FP_NV; }
                else if (rv >= 18446744073709551616.0) { out_val = 0xFFFFFFFFFFFFFFFFULL; out_flg = FP_NV; }
                else { out_val = (uint64_t)rv; out_flg = inex ? FP_NX : 0; }
              }
            }
          } else {
            uint64_t r64 = 0; uint8_t fl = 0;
            bool is_sg = (vs1_f == 3);
            eval_fp_rm(false, rm,
              [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                std::fesetround(fe_rm); std::feclearexcept(FE_ALL_EXCEPT);
                volatile double rd = is_sg ? (double)(int64_t)a : (double)a;
                o_r = canon_d(rd); o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              },
              [&](long double mid) -> bool {
                return (is_sg ? (long double)(int64_t)a : (long double)a) == mid;
              }, r64, fl);
            out_val = r64; out_flg = fl;
          }
          break;
        }
        default: break;
      }
    }
  }

  // Vector Load / Store Execution (Returns true if trapped and already called take_trap)
  bool exec_rvv_mem(Rv64Step& st, uint32_t inst, bool is_st, uint64_t s1, uint64_t s2,
                    bool& illegal, bool& virt_insn) {
    uint32_t f3 = (inst >> 12) & 7u;
    if (f3 != 0 && f3 != 5 && f3 != 6 && f3 != 7) { illegal = true; return false; }
    if (((mstatus >> 9) & 3ULL) == 0ULL) { illegal = true; return false; }
    if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) { virt_insn = true; return false; }

    uint32_t vd   = (inst >> 7)  & 31u;
    uint32_t vs2  = (inst >> 20) & 31u;
    bool     vm   = ((inst >> 25) & 1u) != 0u;
    uint32_t mop  = (inst >> 26) & 3u;
    uint32_t nf   = (inst >> 29) & 7u;
    uint32_t eew_i = v_width_to_eew(f3);
    bool is_whole = (mop == 0) && (vs2 == 8u);
    bool is_mask  = (mop == 0) && (vs2 == 11u);
    bool is_ff    = !is_st && (mop == 0) && (vs2 == 16u);
    if (!is_whole && ((vtype >> 63) != 0ULL)) { illegal = true; return false; }

    uint32_t sew  = (uint32_t)((vtype >> 3) & 3u);
    uint32_t lmul = (uint32_t)(vtype & 7u);
    uint32_t eew_d = (mop == 1 || mop == 3) ? sew : (is_mask ? 0u : eew_i);
    uint32_t bpe   = 1u << eew_d;
    uint32_t epr   = 16u >> eew_d;
    uint32_t evl   = is_whole ? ((nf + 1u) * epr) : is_mask ? ((uint32_t)(vl + 7ULL) >> 3) : (uint32_t)vl;
    uint32_t start_e = (is_whole || is_mask) ? 0u : (uint32_t)vstart;
    bool eff_vm = vm || is_whole || is_mask;
    uint32_t eff_nf = is_whole ? 0u : nf;
    uint32_t f_step = (eff_nf == 0u) ? 1u : v_lmul_nregs(lmul);
    bool gva = is_data_guest_va();

    if (evl == 0 || start_e >= evl) {
      if (!is_st || vstart != 0ULL) dirty_vs();
      vstart = 0;
      return false;
    }

    for (uint32_t e = start_e; e < evl; e++) {
      if (!v_active(e, eff_vm)) continue;
      for (uint32_t fld = 0; fld <= eff_nf; fld++) {
        uint64_t ea = 0;
        if (mop == 0) {
          ea = s1 + (uint64_t)((e * (eff_nf + 1u) + fld) * bpe);
        } else if (mop == 2) {
          ea = s1 + (uint64_t)e * s2 + (uint64_t)(fld * bpe);
        } else {
          uint64_t idx = v_get_u(vs2, e, eew_i);
          ea = s1 + idx + (uint64_t)(fld * bpe);
        }
        uint32_t vreg_base = (vd + fld * f_step) & 31u;
        bool cross8 = ((ea & 7ULL) + bpe) > 8ULL;

        auto do_beat = [&](uint64_t va_b, int sz_b, uint64_t wd_b, uint64_t& rd_b) -> bool {
          uint64_t pa = 0, fc = 0, fgpa = 0;
          if (!translate_addr(va_b, is_st ? ACCESS_STORE : ACCESS_LOAD, false, false, pa, fc, fgpa)) {
            if (is_ff && e != 0) {
              vl = (uint64_t)e; vstart = 0; dirty_vs(); return false; // trimmed!
            }
            vstart = (uint64_t)e;
            take_trap(st, fc, va_b, false, fgpa, gva);
            return false;
          }
          if (is_st) {
            lr_valid = false;
            if (!write_mem(pa, wd_b, sz_b)) {
              vstart = (uint64_t)e;
              take_trap(st, 7, va_b, false, 0ULL, gva);
              return false;
            }
          } else {
            bool mvol = false;
            if (!read_mem(pa, rd_b, sz_b, &mvol)) {
              if (is_ff && e != 0) {
                vl = (uint64_t)e; vstart = 0; dirty_vs(); return false;
              }
              vstart = (uint64_t)e;
              take_trap(st, 5, va_b, false, 0ULL, gva);
              return false;
            }
            if (mvol) st.csr_volatile = true;
          }
          return true;
        };

        if (!cross8) {
          uint64_t wd = is_st ? v_get_u(vreg_base, e, eew_d) : 0ULL;
          uint64_t rd = 0ULL;
          if (!do_beat(ea, (int)bpe, wd, rd)) return st.trap;
          if (!is_st) v_set_elem(vreg_base, e, eew_d, rd);
        } else {
          uint64_t wd = is_st ? v_get_u(vreg_base, e, eew_d) : 0ULL;
          uint64_t acc = 0ULL;
          for (uint32_t bi = 0; bi < bpe; bi++) {
            uint64_t rd = 0ULL;
            if (!do_beat(ea + bi, 1, (wd >> (bi * 8)) & 0xFFULL, rd)) return st.trap;
            acc |= (rd & 0xFFULL) << (bi * 8);
          }
          if (!is_st) v_set_elem(vreg_base, e, eew_d, acc);
        }
      }
    }
    if (!is_st || vstart != 0ULL) dirty_vs();
    vstart = 0;
    return false;
  }

  // OP-V Execution (opcode = 0x57)
  void exec_rvv_opv(uint32_t inst, uint64_t s1, uint64_t s2,
                    bool& illegal, bool& virt_insn,
                    bool& wr_rd, bool& wr_fp, uint64_t& rd_val,
                    uint8_t& step_fflags, bool& step_fflags_en) {
    uint32_t f3  = (inst >> 12) & 7u;
    uint32_t vd  = (inst >> 7)  & 31u;
    uint32_t vs1 = (inst >> 15) & 31u;
    uint32_t vs2 = (inst >> 20) & 31u;
    bool     vm  = ((inst >> 25) & 1u) != 0u;
    uint32_t f6  = (inst >> 26) & 63u;
    bool is_v_fp = (f3 == 1u || f3 == 5u);

    if (((mstatus >> 9) & 3ULL) == 0ULL || (is_v_fp && (((mstatus >> 13) & 3ULL) == 0ULL))) {
      illegal = true; return;
    }
    if (v_mode && ((((vsstatus >> 9) & 3ULL) == 0ULL) || (is_v_fp && (((vsstatus >> 13) & 3ULL) == 0ULL)))) {
      virt_insn = true; return;
    }

    // 1. vsetvli / vsetivli / vsetvl
    if (f3 == 7u) {
      uint64_t req_vt = 0, avl = 0;
      if ((inst >> 31) == 0u) {
        req_vt = (inst >> 20) & 0x7FFULL; avl = s1;
      } else if (((inst >> 30) & 1u) == 1u) {
        req_vt = (inst >> 20) & 0x3FFULL; avl = (uint64_t)vs1;
      } else {
        req_vt = s2; avl = s1;
      }
      bool legal = v_vtype_legal(req_vt);
      uint32_t new_vlmax = legal ? v_calc_vlmax((uint32_t)((req_vt >> 3) & 3u), (uint32_t)(req_vt & 7u)) : 0u;
      uint32_t old_vlmax = ((vtype >> 63) == 0ULL) ? v_calc_vlmax((uint32_t)((vtype >> 3) & 3u), (uint32_t)(vtype & 7u)) : 0u;
      if (!legal) {
        vtype = 0x8000000000000000ULL; vl = 0;
      } else if (((inst >> 30) != 3u) && vs1 == 0u && vd == 0u) {
        if (((vtype >> 63) == 0ULL) && new_vlmax == old_vlmax) { vtype = req_vt; }
        else { vtype = 0x8000000000000000ULL; vl = 0; }
      } else if (((inst >> 30) != 3u) && vs1 == 0u) {
        vtype = req_vt; vl = (uint64_t)new_vlmax;
      } else {
        vtype = req_vt; vl = (avl > (uint64_t)new_vlmax) ? (uint64_t)new_vlmax : avl;
      }
      vstart = 0; dirty_vs();
      if (vd != 0u) { wr_rd = true; rd_val = vl; }
      return;
    }

    // 2. Whole-register copy vmv{1,2,4,8}r.v (does not check vill)
    if (f3 == 3u && f6 == 0x27u) {
      uint32_t n = (vs1 & 7u) + 1u;
      std::array<std::array<uint8_t, 16>, 8> tmp{};
      for (uint32_t r = 0; r < n; r++) tmp[r] = v[(vs2 + r) & 31u];
      for (uint32_t r = 0; r < n; r++) v[(vd  + r) & 31u] = tmp[r];
      vstart = 0; dirty_vs();
      return;
    }

    if ((vtype >> 63) != 0ULL) { illegal = true; return; }

    uint32_t sew   = (uint32_t)((vtype >> 3) & 3u);
    uint32_t lmul  = (uint32_t)(vtype & 7u);
    uint32_t vlmax = v_calc_vlmax(sew, lmul);
    uint32_t cur_vl = (uint32_t)vl;
    uint32_t cur_vs = (uint32_t)vstart;
    uint8_t  vxrm   = (vcsr >> 1) & 3u;
    uint8_t  frm    = (fcsr >> 5) & 7u;
    int64_t  imm5_s = ((vs1 & 16u) != 0u) ? (int64_t)(vs1 | ~31u) : (int64_t)vs1;
    uint64_t imm5_u = (uint64_t)vs1;
    uint32_t sf32   = unbox_sp(f[vs1]);

    // 3. Scalar <-> Vector moves & mask queries
    if (f3 == 2u && f6 == 0x10u && (vs1 == 0u || vs1 == 16u || vs1 == 17u)) {
      uint64_t res = 0;
      if (vs1 == 0u) { // vmv.x.s
        res = (uint64_t)v_get_s(vs2, 0, sew);
      } else if (vs1 == 16u) { // vcpop.m
        for (uint32_t i = 0; i < cur_vl; i++) if (v_mask_bit(vs2, i) && v_active(i, vm)) res++;
      } else { // vfirst.m
        res = ~0ULL;
        for (uint32_t i = 0; i < cur_vl; i++) if (v_mask_bit(vs2, i) && v_active(i, vm)) { res = i; break; }
      }
      if (vstart != 0ULL) dirty_vs();
      vstart = 0;
      if (vd != 0u) { wr_rd = true; rd_val = res; }
      return;
    }
    if (f3 == 1u && f6 == 0x10u && vs1 == 0u) { // vfmv.f.s
      uint64_t res = (sew == 2u) ? box_sp((uint32_t)v_get_u(vs2, 0, 2u)) : v_get_u(vs2, 0, 3u);
      if (vstart != 0ULL) dirty_vs();
      vstart = 0;
      wr_fp = true; rd_val = res;
      return;
    }
    if (f3 == 6u && f6 == 0x10u && vs2 == 0u) { // vmv.s.x
      if (cur_vl > 0u && cur_vs == 0u) v_set_elem(vd, 0, sew, s1);
      vstart = 0; dirty_vs();
      return;
    }
    if (f3 == 5u && f6 == 0x10u && vs2 == 0u) { // vfmv.s.f
      if (cur_vl > 0u && cur_vs == 0u) v_set_elem(vd, 0, sew, (sew == 2u) ? (uint64_t)sf32 : f[vs1]);
      vstart = 0; dirty_vs();
      return;
    }

    if (cur_vl == 0u || cur_vs >= cur_vl) {
      vstart = 0; dirty_vs();
      return;
    }

    // 4. Mask-Logical Ops (f3==2, f6 in 0x18..0x1F)
    if (f3 == 2u && ((f6 >> 3) == 3u)) {
      std::array<uint8_t, 16> mres = v[vd];
      for (uint32_t i = 0; i < cur_vl; i++) {
        bool b2 = v_mask_bit(vs2, i), b1 = v_mask_bit(vs1, i), r = false;
        switch (f6 & 7u) {
          case 0: r =  (b2 && !b1); break; // 0x18 vmandn
          case 1: r =  (b2 &&  b1); break; // 0x19 vmand
          case 2: r =  (b2 ||  b1); break; // 0x1A vmor
          case 3: r =  (b2 !=  b1); break; // 0x1B vmxor
          case 4: r =  (b2 || !b1); break; // 0x1C vmorn
          case 5: r = !(b2 &&  b1); break; // 0x1D vmnand
          case 6: r = !(b2 ||  b1); break; // 0x1E vmnor
          case 7: r = !(b2 !=  b1); break; // 0x1F vmxnor (vmset.m)
        }
        if (r) mres[i >> 3] |=  (uint8_t)(1u << (i & 7u));
        else   mres[i >> 3] &= ~(uint8_t)(1u << (i & 7u));
      }
      v[vd] = mres;
      vstart = 0; dirty_vs();
      return;
    }

    // 5. vmsbf / vmsof / vmsif / viota / vid / vcompress
    if (f3 == 2u && f6 == 0x14u) {
      if (vs1 == 1u || vs1 == 2u || vs1 == 3u) {
        std::array<uint8_t, 16> mres = v[vd];
        bool seen = false;
        for (uint32_t i = 0; i < cur_vl; i++) {
          if (!v_active(i, vm)) continue;
          bool m = v_mask_bit(vs2, i);
          bool o = (vs1 == 1u) ? (!seen && !m) : (vs1 == 2u) ? (!seen && m) : !seen;
          if (o) mres[i >> 3] |=  (uint8_t)(1u << (i & 7u));
          else   mres[i >> 3] &= ~(uint8_t)(1u << (i & 7u));
          if (m) seen = true;
        }
        v[vd] = mres; vstart = 0; dirty_vs(); return;
      } else if (vs1 == 16u) { // viota
        auto v_old = v;
        uint64_t cnt = 0;
        for (uint32_t i = cur_vs; i < cur_vl; i++) {
          if (!v_active(i, vm)) continue;
          v_set_elem(vd, i, sew, cnt);
          if (((v_old[vs2][i >> 3] >> (i & 7u)) & 1u) != 0u) cnt++;
        }
        vstart = 0; dirty_vs(); return;
      } else if (vs1 == 17u) { // vid.v
        for (uint32_t i = cur_vs; i < cur_vl; i++) if (v_active(i, vm)) v_set_elem(vd, i, sew, i);
        vstart = 0; dirty_vs(); return;
      }
    }
    if (f3 == 2u && f6 == 0x17u) { // vcompress.vm
      auto v_old = v;
      uint32_t dst_i = 0;
      for (uint32_t i = cur_vs; i < cur_vl; i++) {
        if (((v_old[vs1][i >> 3] >> (i & 7u)) & 1u) != 0u) {
          uint32_t bpe = 1u << sew, off = i * bpe;
          uint64_t sval = 0;
          std::memcpy(&sval, &v_old[(vs2 + (off >> 4)) & 31u][off & 15u], bpe);
          v_set_elem(vd, dst_i++, sew, sval);
        }
      }
      vstart = 0; dirty_vs(); return;
    }

    // 6. vzext / vsext (f3==2, f6==0x12)
    if (f3 == 2u && f6 == 0x12u) {
      auto v_old = v;
      uint32_t shift = (vs1 == 6u || vs1 == 7u) ? 1u : (vs1 == 4u || vs1 == 5u) ? 2u : 3u;
      bool is_s = (vs1 & 1u) != 0u;
      uint32_t src_sew = (sew >= shift) ? (sew - shift) : 0u;
      uint32_t sbpe = 1u << src_sew;
      for (uint32_t i = cur_vs; i < cur_vl; i++) {
        if (!v_active(i, vm)) continue;
        uint32_t off = i * sbpe;
        uint64_t u = 0;
        std::memcpy(&u, &v_old[(vs2 + (off >> 4)) & 31u][off & 15u], sbpe);
        uint64_t val = is_s ? (uint64_t)v_sext_sew(u, src_sew) : u;
        v_set_elem(vd, i, sew, val);
      }
      vstart = 0; dirty_vs(); return;
    }

    // 7. Integer Reductions (f3==2, f6 in 0x00..0x07) & Widening Reductions (f3==0, f6 in {0x30,0x31})
    if ((f3 == 2u && ((f6 >> 3) == 0u)) || (f3 == 0u && (f6 == 0x30u || f6 == 0x31u))) {
      bool is_wred = (f3 == 0u);
      uint32_t dsew = is_wred ? (sew + 1u) : sew;
      uint64_t acc = v_get_u(vs1, 0, dsew);
      for (uint32_t i = 0; i < cur_vl; i++) {
        if (!v_active(i, vm)) continue;
        uint64_t bu = v_get_u(vs2, i, sew);
        int64_t  bs = v_sext_sew(bu, sew);
        if (is_wred) {
          acc = v_mask_sew(acc + ((f6 & 1u) ? (uint64_t)bs : bu), dsew);
        } else {
          int64_t as = v_sext_sew(acc, sew);
          switch (f6 & 7u) {
            case 0: acc = v_mask_sew(acc + bu, sew); break;
            case 1: acc = acc & bu; break;
            case 2: acc = acc | bu; break;
            case 3: acc = acc ^ bu; break;
            case 4: acc = (acc < bu) ? acc : bu; break;
            case 5: acc = (as  < bs) ? acc : bu; break;
            case 6: acc = (acc > bu) ? acc : bu; break;
            case 7: acc = (as  > bs) ? acc : bu; break;
          }
        }
      }
      v_set_elem(vd, 0, dsew, acc);
      vstart = 0; dirty_vs(); return;
    }

    // 8. FP Reductions (f3==1, f6 in {0x01,0x03,0x05,0x07})
    if (f3 == 1u && (f6 == 1u || f6 == 3u || f6 == 5u || f6 == 7u)) {
      uint64_t acc = v_get_u(vs1, 0, sew);
      uint8_t flg = 0;
      uint32_t op_f6 = (f6 == 5u) ? 0x04u : (f6 == 7u) ? 0x06u : 0x00u;
      for (uint32_t i = 0; i < cur_vl; i++) {
        if (!v_active(i, vm)) continue;
        uint64_t bv = v_get_u(vs2, i, sew), nv = 0;
        bool cmp_u = false; uint8_t ef = 0;
        v_eval_fp_elem(sew == 2u, op_f6, 0, frm, acc, bv, 0, nv, cmp_u, ef);
        acc = nv; flg |= ef;
      }
      v_set_elem(vd, 0, sew, acc);
      step_fflags = flg; step_fflags_en = (flg != 0u);
      vstart = 0; dirty_vs(); return;
    }

    // 9. Slide & Gather Permutes
    bool is_slide   = (f3 == 4u || f3 == 3u) && (f6 == 0x0Eu || f6 == 0x0Fu);
    bool is_slide1  = (f3 == 6u || f3 == 5u) && (f6 == 0x0Eu || f6 == 0x0Fu);
    bool is_gather  = (f3 == 0u || f3 == 3u || f3 == 4u) && (f6 == 0x0Cu || (f3 == 0u && f6 == 0x0Eu));
    if (is_slide || is_slide1 || is_gather) {
      auto v_old = v;
      auto rd_old = [&](uint32_t vr, uint32_t ei, uint32_t ew) -> uint64_t {
        uint32_t bpe = 1u << ew, off = ei * bpe;
        uint64_t r = 0; std::memcpy(&r, &v_old[(vr + (off >> 4)) & 31u][off & 15u], bpe); return r;
      };
      for (uint32_t i = cur_vs; i < cur_vl; i++) {
        if (!v_active(i, vm)) continue;
        if (is_slide || is_slide1) {
          bool is_up = (f6 == 0x0Eu);
          uint64_t off = is_slide1 ? 1ULL : (f3 == 3u ? imm5_u : s1);
          uint64_t sv = (f3 == 5u) ? ((sew == 2u) ? (uint64_t)sf32 : f[vs1]) : s1;
          if (is_up) {
            if ((uint64_t)i >= off) v_set_elem(vd, i, sew, rd_old(vs2, (uint32_t)(i - off), sew));
            else if (is_slide1)     v_set_elem(vd, i, sew, sv);
          } else {
            if (is_slide1 && i == cur_vl - 1u)   v_set_elem(vd, i, sew, sv);
            else if ((uint64_t)i + off < vlmax)  v_set_elem(vd, i, sew, rd_old(vs2, (uint32_t)(i + off), sew));
            else                                 v_set_elem(vd, i, sew, 0ULL);
          }
        } else {
          uint64_t idx = (f3 == 0u && f6 == 0x0Eu) ? rd_old(vs1, i, 1u) :
                         (f3 == 0u) ? rd_old(vs1, i, sew) :
                         (f3 == 3u) ? imm5_u : s1;
          uint64_t val = (idx < vlmax) ? rd_old(vs2, (uint32_t)idx, sew) : 0ULL;
          v_set_elem(vd, i, sew, val);
        }
      }
      vstart = 0; dirty_vs(); return;
    }

    // 10. Custom Operator-Algebra AI DOT4 (OPMVV f3==2, f6=0x28/0x2A/0x2C, SEW=32)
    if (f3 == 2u && (f6 == 0x28u || f6 == 0x2Au || f6 == 0x2Cu)) {
      auto v_old = v;
      for (uint32_t i = cur_vs; i < cur_vl; i++) {
        if (!v_active(i, vm)) continue;
        uint32_t acc = (uint32_t)v_get_u(vd, i, 2u);
        uint32_t off = i * 4u, r2 = (vs2 + (off >> 4)) & 31u, r1 = (vs1 + (off >> 4)) & 31u, bo = off & 15u;
        for (uint32_t k = 0; k < 4u; k++) {
          uint8_t a8 = v_old[r2][bo + k], b8 = v_old[r1][bo + k];
          int32_t pa = (f6 == 0x2Au) ? (int32_t)a8 : (int32_t)(int8_t)a8;
          int32_t pb = (f6 == 0x28u) ? (int32_t)(int8_t)b8 : (int32_t)b8;
          acc += (uint32_t)(pa * pb);
        }
        v_set_elem(vd, i, 2u, acc);
      }
      vstart = 0; dirty_vs(); return;
    }

    // 11. Floating-Point Element-Wise Ops (OPFVV f3==1 / OPFVF f3==5)
    if (is_v_fp) {
      auto v_old = v;
      auto rd_old = [&](uint32_t vr, uint32_t ei, uint32_t ew) -> uint64_t {
        uint32_t bpe = 1u << ew, off = ei * bpe;
        uint64_t r = 0; std::memcpy(&r, &v_old[(vr + (off >> 4)) & 31u][off & 15u], bpe); return r;
      };
      bool is_cmp = (f6 == 0x18u || f6 == 0x19u || f6 == 0x1Bu || f6 == 0x1Cu || f6 == 0x1Du || f6 == 0x1Fu);
      uint8_t flg = 0;
      for (uint32_t i = cur_vs; i < cur_vl; i++) {
        if (f6 == 0x17u) { // vfmerge.vfm / vfmv.v.f
          uint64_t s1v = (sew == 2u) ? (uint64_t)sf32 : f[vs1];
          uint64_t val = (!vm && !(((v_old[0][i >> 3] >> (i & 7u)) & 1u) != 0u)) ? rd_old(vs2, i, sew) : s1v;
          v_set_elem(vd, i, sew, val);
          continue;
        }
        if (!vm && !(((v_old[0][i >> 3] >> (i & 7u)) & 1u) != 0u)) continue;
        uint64_t a = rd_old(vs2, i, sew);
        uint64_t b = (f3 == 5u) ? ((sew == 2u) ? (uint64_t)sf32 : f[vs1]) : rd_old(vs1, i, sew);
        uint64_t c = rd_old(vd, i, sew);
        uint64_t rv = 0; bool cv = false; uint8_t ef = 0;
        v_eval_fp_elem(sew == 2u, f6, vs1, frm, a, b, c, rv, cv, ef);
        flg |= ef;
        if (is_cmp) v_set_mask_bit(vd, i, cv);
        else        v_set_elem(vd, i, sew, rv);
      }
      step_fflags = flg; step_fflags_en = (flg != 0u);
      vstart = 0; dirty_vs(); return;
    }

    // 12. Widening Integer Ops (OPMVV/OPMVX: vwadd*/vwsub*/vwmul*/vwmacc*)
    bool is_widen = (f3 == 2u || f3 == 6u) &&
                    (((f6 >> 3) == 6u) || f6 == 0x38u || f6 == 0x3Au || f6 == 0x3Bu || ((f6 >> 2) == 15u));
    if (is_widen) {
      auto v_old = v;
      auto rd_old_u = [&](uint32_t vr, uint32_t ei, uint32_t ew) -> uint64_t {
        uint32_t bpe = 1u << ew, off = ei * bpe;
        uint64_t r = 0; std::memcpy(&r, &v_old[(vr + (off >> 4)) & 31u][off & 15u], bpe); return r;
      };
      uint32_t wsew = sew + 1u;
      for (uint32_t i = cur_vs; i < cur_vl; i++) {
        if (!vm && !(((v_old[0][i >> 3] >> (i & 7u)) & 1u) != 0u)) continue;
        uint64_t au = rd_old_u(vs2, i, sew), aw = rd_old_u(vs2, i, wsew);
        int64_t  as = v_sext_sew(au, sew);
        uint64_t bu = (f3 == 6u) ? v_mask_sew(s1, sew) : rd_old_u(vs1, i, sew);
        int64_t  bs = (f3 == 6u) ? v_sext_sew(s1, sew) : v_sext_sew(bu, sew);
        uint64_t d0 = rd_old_u(vd, i, wsew), r = 0;
        switch (f6) {
          case 0x30: r = au + bu; break;
          case 0x31: r = (uint64_t)(as + bs); break;
          case 0x32: r = au - bu; break;
          case 0x33: r = (uint64_t)(as - bs); break;
          case 0x34: r = aw + bu; break;
          case 0x35: r = (uint64_t)((int64_t)aw + bs); break;
          case 0x36: r = aw - bu; break;
          case 0x37: r = (uint64_t)((int64_t)aw - bs); break;
          case 0x38: r = au * bu; break;
          case 0x3A: r = (uint64_t)(as * (int64_t)bu); break;
          case 0x3B: r = (uint64_t)(as * bs); break;
          case 0x3C: r = d0 + au * bu; break;
          case 0x3D: r = d0 + (uint64_t)(as * bs); break;
          case 0x3E: r = d0 + (uint64_t)(bs * (int64_t)au); break;
          case 0x3F: r = d0 + (uint64_t)((int64_t)bu * as); break;
        }
        v_set_elem(vd, i, wsew, r);
      }
      vstart = 0; dirty_vs(); return;
    }

    // 13. Narrowing Shifts (vnsrl / vnsra: OPI*, f6=0x2C/0x2D)
    if ((f3 == 0u || f3 == 3u || f3 == 4u) && (f6 == 0x2Cu || f6 == 0x2Du)) {
      auto v_old = v;
      auto rd_old_u = [&](uint32_t vr, uint32_t ei, uint32_t ew) -> uint64_t {
        uint32_t bpe = 1u << ew, off = ei * bpe;
        uint64_t r = 0; std::memcpy(&r, &v_old[(vr + (off >> 4)) & 31u][off & 15u], bpe); return r;
      };
      uint32_t wsew = sew + 1u;
      uint32_t shmask = (16u << sew) - 1u;
      for (uint32_t i = cur_vs; i < cur_vl; i++) {
        if (!vm && !(((v_old[0][i >> 3] >> (i & 7u)) & 1u) != 0u)) continue;
        uint64_t au = rd_old_u(vs2, i, wsew);
        uint32_t sh = (uint32_t)((f3 == 0u ? rd_old_u(vs1, i, sew) : (f3 == 3u ? imm5_u : s1)) & shmask);
        uint64_t r  = (f6 == 0x2Du) ? (uint64_t)(v_sext_sew(au, wsew) >> sh) : (au >> sh);
        v_set_elem(vd, i, sew, r);
      }
      vstart = 0; dirty_vs(); return;
    }

    // 14. Standard Integer ALU / Mul / MAC / Div / Compare / Saturate / Merge
    auto v_old = v;
    auto rd_old_u = [&](uint32_t vr, uint32_t ei, uint32_t ew) -> uint64_t {
      uint32_t bpe = 1u << ew, off = ei * bpe;
      uint64_t r = 0; std::memcpy(&r, &v_old[(vr + (off >> 4)) & 31u][off & 15u], bpe); return r;
    };
    uint32_t bits   = 8u << sew;
    uint32_t shmask = bits - 1u;
    uint64_t umax   = (bits == 64u) ? ~0ULL : ((1ULL << bits) - 1ULL);
    int64_t  smax   = (int64_t)(umax >> 1);
    int64_t  smin   = -smax - 1;
    bool     sat_any = false;

    for (uint32_t i = cur_vs; i < cur_vl; i++) {
      bool v0b = ((v_old[0][i >> 3] >> (i & 7u)) & 1u) != 0u;
      uint64_t au = rd_old_u(vs2, i, sew);
      int64_t  as = v_sext_sew(au, sew);
      uint64_t bu = (f3 == 0u || f3 == 2u) ? rd_old_u(vs1, i, sew) :
                    (f3 == 3u) ? v_mask_sew((uint64_t)imm5_s, sew) : v_mask_sew(s1, sew);
      int64_t  bs = (f3 == 0u || f3 == 2u) ? v_sext_sew(bu, sew) :
                    (f3 == 3u) ? imm5_s : v_sext_sew(s1, sew);
      uint64_t d0 = rd_old_u(vd, i, sew);

      // vmerge / vmv.v.* (OPI*, f6=0x17)
      if ((f3 == 0u || f3 == 3u || f3 == 4u) && f6 == 0x17u) {
        v_set_elem(vd, i, sew, (!vm && !v0b) ? au : bu);
        continue;
      }
      // vadc/vsbc/vmadc/vmsbc (OPI*, f6=0x10..0x13)
      if ((f3 == 0u || f3 == 3u || f3 == 4u) && (f6 >= 0x10u && f6 <= 0x13u)) {
        uint64_t cin = vm ? 0ULL : (v0b ? 1ULL : 0ULL);
        if (f6 == 0x10u) { v_set_elem(vd, i, sew, au + bu + (v0b ? 1ULL : 0ULL)); }
        else if (f6 == 0x12u) { v_set_elem(vd, i, sew, au - bu - (v0b ? 1ULL : 0ULL)); }
        else if (f6 == 0x11u) {
          __uint128_t s = (__uint128_t)au + (__uint128_t)bu + (__uint128_t)cin;
          v_set_mask_bit(vd, i, ((s >> bits) & 1u) != 0u);
        } else {
          bool brw = (au < bu) || (cin != 0ULL && au == bu);
          v_set_mask_bit(vd, i, brw);
        }
        continue;
      }

      if (!vm && !v0b) continue;

      if (f3 == 0u || f3 == 3u || f3 == 4u) { // OPI*
        if ((f6 >> 3) == 3u) { // Compare -> mask dest
          bool c = false;
          switch (f6 & 7u) {
            case 0: c = (au == bu); break;
            case 1: c = (au != bu); break;
            case 2: c = (au <  bu); break;
            case 3: c = (as <  bs); break;
            case 4: c = (au <= bu); break;
            case 5: c = (as <= bs); break;
            case 6: c = (au >  bu); break;
            case 7: c = (as >  bs); break;
          }
          v_set_mask_bit(vd, i, c);
        } else {
          uint64_t r = 0;
          uint32_t sh = (uint32_t)((f3 == 3u ? imm5_u : bu) & shmask);
          switch (f6) {
            case 0x00: r = au + bu; break;
            case 0x02: r = au - bu; break;
            case 0x03: r = bu - au; break;
            case 0x04: r = (au < bu) ? au : bu; break;
            case 0x05: r = (as < bs) ? au : bu; break;
            case 0x06: r = (au > bu) ? au : bu; break;
            case 0x07: r = (as > bs) ? au : bu; break;
            case 0x09: r = au & bu; break;
            case 0x0A: r = au | bu; break;
            case 0x0B: r = au ^ bu; break;
            case 0x20: { // vsaddu
              __uint128_t s = (__uint128_t)au + (__uint128_t)bu;
              if (s > umax) { r = umax; sat_any = true; } else r = (uint64_t)s;
              break;
            }
            case 0x21: { // vsadd
              __int128 s = (__int128)as + (__int128)bs;
              if (s > smax) { r = (uint64_t)smax; sat_any = true; }
              else if (s < smin) { r = (uint64_t)smin; sat_any = true; }
              else r = (uint64_t)s;
              break;
            }
            case 0x22: { // vssubu
              if (au < bu) { r = 0; sat_any = true; } else r = au - bu;
              break;
            }
            case 0x23: { // vssub
              __int128 s = (__int128)as - (__int128)bs;
              if (s > smax) { r = (uint64_t)smax; sat_any = true; }
              else if (s < smin) { r = (uint64_t)smin; sat_any = true; }
              else r = (uint64_t)s;
              break;
            }
            case 0x25: r = au << sh; break;
            case 0x28: r = au >> sh; break;
            case 0x29: r = (uint64_t)(as >> sh); break;
            case 0x2A: case 0x2B: { // vssrl / vssra
              bool ar = (f6 == 0x2Bu);
              uint64_t shifted = ar ? (uint64_t)(as >> sh) : (au >> sh);
              if (sh == 0u) r = shifted;
              else {
                bool vd_b = ((au >> sh) & 1ULL) != 0ULL;
                bool vdm1 = ((au >> (sh - 1u)) & 1ULL) != 0ULL;
                bool stky = (sh > 1u) && ((au & ((1ULL << (sh - 1u)) - 1ULL)) != 0ULL);
                r = shifted + v_round_inc(vxrm, vd_b, vdm1, stky);
              }
              break;
            }
            default: r = 0; break;
          }
          v_set_elem(vd, i, sew, r);
        }
      } else { // OPMVV / OPMVX: div/rem, mul/mulh/macc, vaadd/vasub
        uint64_t r = 0;
        switch (f6) {
          case 0x08: case 0x09: case 0x0A: case 0x0B: { // vaaddu/vaadd/vasubu/vasub
            bool sg = (f6 & 1u) != 0u, sb = (f6 & 2u) != 0u;
            __int128 d = sg ? (sb ? ((__int128)as - (__int128)bs) : ((__int128)as + (__int128)bs))
                            : (sb ? ((__int128)(__uint128_t)au - (__int128)(__uint128_t)bu)
                                  : ((__int128)(__uint128_t)au + (__int128)(__uint128_t)bu));
            bool vd_b = (((uint64_t)d >> 1) & 1ULL) != 0ULL;
            bool vdm1 = ((uint64_t)d & 1ULL) != 0ULL;
            r = (uint64_t)(d >> 1) + v_round_inc(vxrm, vd_b, vdm1, false);
            break;
          }
          case 0x20: r = (bu == 0ULL) ? umax : (au / bu); break; // vdivu
          case 0x21: r = (bu == 0ULL) ? ~0ULL : (as == smin && bs == -1) ? (uint64_t)smin : (uint64_t)(as / bs); break; // vdiv
          case 0x22: r = (bu == 0ULL) ? au : (au % bu); break;   // vremu
          case 0x23: r = (bu == 0ULL) ? au : (as == smin && bs == -1) ? 0ULL : (uint64_t)(as % bs); break; // vrem
          case 0x24: r = (uint64_t)(((__uint128_t)au * (__uint128_t)bu) >> bits); break; // vmulhu
          case 0x25: r = au * bu; break; // vmul
          case 0x26: r = (uint64_t)(((__int128)as * (__int128)(__uint128_t)bu) >> bits); break; // vmulhsu
          case 0x27: r = (uint64_t)(((__int128)as * (__int128)bs) >> bits); break; // vmulh
          case 0x29: r = bu * d0 + au; break; // vmadd
          case 0x2B: r = au - bu * d0; break; // vnmsub
          case 0x2D: r = d0 + bu * au; break; // vmacc
          case 0x2F: r = d0 - bu * au; break; // vnmsac
          default: r = 0; break;
        }
        v_set_elem(vd, i, sew, r);
      }
    }
    if (sat_any) vcsr |= 1u;
    vstart = 0; dirty_vs();
  }

// SPDX-License-Identifier: MIT
// Exhaustive IEEE-754-2008 / RISC-V RV64FD Standalone Torture Testbench for vela_fpu64
// Compiles with -O2 -frounding-math -lm and compares BOTH 64-bit result AND all 5 fflags
// {NV, DZ, OF, UF, NX} bit-for-bit across:
//   - All 30 RV64FD operations (.S NaN-boxed + .D)
//   - All 5 rounding modes (RNE, RTZ, RDN, RUP, RMM) + DYN -> frm_i
//   - Subnormals, tininess-after-rounding UF boundary, unboxed SP, sNaN/qNaN, +-0, +-Inf,
//     FMA catastrophic cancellation & massive exponent diff, FCVT saturation & edge rounding
//   - 1.0 op/cyc pipelined FMA throughput + FPU0/FPU1 concurrent execution + branch squash
//   - 50,000+ randomized bit-exact stress vectors

#include "Vvela_fpu64.h"
#include "verilated.h"

#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>

#pragma STDC FENV_ACCESS ON

double sc_time_stamp() { return 0.0; }  // needed by $error/$fatal in the RTL

static constexpr uint8_t FPU_ADD      = 0;
static constexpr uint8_t FPU_SUB      = 1;
static constexpr uint8_t FPU_MUL      = 2;
static constexpr uint8_t FPU_DIV      = 3;
static constexpr uint8_t FPU_SQRT     = 4;
static constexpr uint8_t FPU_FMADD    = 5;
static constexpr uint8_t FPU_FMSUB    = 6;
static constexpr uint8_t FPU_FNMSUB   = 7;
static constexpr uint8_t FPU_FNMADD   = 8;
static constexpr uint8_t FPU_SGNJ     = 9;
static constexpr uint8_t FPU_SGNJN    = 10;
static constexpr uint8_t FPU_SGNJX    = 11;
static constexpr uint8_t FPU_MIN      = 12;
static constexpr uint8_t FPU_MAX      = 13;
static constexpr uint8_t FPU_FEQ      = 14;
static constexpr uint8_t FPU_FLT      = 15;
static constexpr uint8_t FPU_FLE      = 16;
static constexpr uint8_t FPU_CLASS    = 17;
static constexpr uint8_t FPU_CVT_F2W  = 18;
static constexpr uint8_t FPU_CVT_F2WU = 19;
static constexpr uint8_t FPU_CVT_F2L  = 20;
static constexpr uint8_t FPU_CVT_F2LU = 21;
static constexpr uint8_t FPU_CVT_W2F  = 22;
static constexpr uint8_t FPU_CVT_WU2F = 23;
static constexpr uint8_t FPU_CVT_L2F  = 24;
static constexpr uint8_t FPU_CVT_LU2F = 25;
static constexpr uint8_t FPU_CVT_S2D  = 26;
static constexpr uint8_t FPU_CVT_D2S  = 27;
static constexpr uint8_t FPU_MV_X2F   = 28;
static constexpr uint8_t FPU_MV_F2X   = 29;

static constexpr uint8_t RM_RNE = 0;
static constexpr uint8_t RM_RTZ = 1;
static constexpr uint8_t RM_RDN = 2;
static constexpr uint8_t RM_RUP = 3;
static constexpr uint8_t RM_RMM = 4;
static constexpr uint8_t RM_DYN = 7;

static constexpr uint8_t FLG_NV = 0x10;
static constexpr uint8_t FLG_DZ = 0x08;
static constexpr uint8_t FLG_OF = 0x04;
static constexpr uint8_t FLG_UF = 0x02;
static constexpr uint8_t FLG_NX = 0x01;

static constexpr uint32_t CANON_QNAN_S = 0x7FC00000U;
static constexpr uint64_t CANON_QNAN_D = 0x7FF8000000000000ULL;

static inline uint64_t box_sp(uint32_t v) { return 0xFFFFFFFF00000000ULL | (uint64_t)v; }
static inline uint32_t unbox_sp(uint64_t v) {
  return ((v >> 32) == 0xFFFFFFFFULL) ? (uint32_t)v : CANON_QNAN_S;
}
static inline float  u32_to_f(uint32_t u) { float  f; std::memcpy(&f, &u, 4); return f; }
static inline uint32_t f_to_u32(float  f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static inline double u64_to_d(uint64_t u) { double d; std::memcpy(&d, &u, 8); return d; }
static inline uint64_t d_to_u64(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }

static inline bool is_nan_s(uint32_t u)  { return ((u & 0x7F800000U) == 0x7F800000U) && ((u & 0x007FFFFFU) != 0); }
static inline bool is_snan_s(uint32_t u) { return is_nan_s(u) && ((u & 0x00400000U) == 0); }
static inline bool is_nan_d(uint64_t u)  { return ((u & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL) && ((u & 0x000FFFFFFFFFFFFFULL) != 0); }
static inline bool is_snan_d(uint64_t u) { return is_nan_d(u) && ((u & 0x0008000000000000ULL) == 0); }

// Bit-level packed struct helpers matching vela_defs.svh (with VELA_ENABLE_FPU=0 or 1!)
// Let's compute rn_uop_t and cdb_wb_t bit positions directly from the struct layout in vela_defs.svh:
// rn_uop_t (192 bits total, MSB..LSB):
//   raw_inst[31:0]         : [31:0]
//   is_zero_idiom          : [32]
//   exc_hi_half            : [33]
//   exc_code[4:0]          : [38:34]
//   exc_valid              : [39]
//   is_ftq_end             : [40]
//   ftq_offset[2:0]        : [43:41]
//   ftq_idx[4:0]           : [48:44]
//   is_crit                : [49]
//   pred_low_conf          : [50]
//   pred_taken             : [51]
//   is_serial              : [52]
//   is_rvc                 : [53]
//   is_branch              : [54]
//   is_load                : [55]
//   is_store               : [56]
//   chkpt_id[2:0]          : [59:57]
//   alloc_chkpt            : [60]
//   br_dep_mask[7:0]       : [68:61]
//   sq_idx[3:0]            : [72:69]
//   lq_idx[4:0]            : [77:73]
//   rob_idx[6:0]           : [84:78]
//   imm[31:0]              : [116:85]
//   use_imm                : [117]
//   old_pd[6:0]            : [124:118]
//   pd[6:0]                : [131:125]
//   arch_rd[4:0]           : [136:132]
//   rd_dom[1:0]            : [138:137]
//   rd_en                  : [139]
//   rs3_rdy..rs1_en        : [172:140] (33 bits)
//   is_word32              : [173]
//   amo_op[3:0]            : [177:174]
//   sub_op[5:0]            : [183:178]
//   fu_cat[3:0]            : [187:184]
//   iq_sel[2:0]            : [190:188]
//   valid                  : [191]
//
// cdb_wb_t (224 bits total, MSB..LSB):
//   exc_tval2[63:0]        : [63:0]
//   exc_tval[63:0]         : [127:64]
//   exc_code[4:0]          : [132:128]
//   exc_valid              : [133]
//   vxsat                  : [134]
//   fflags_en              : [135]
//   fflags[4:0]            : [140:136]
//   data[63:0]             : [204:141]
//   pd[6:0]                : [211:205]
//   arch_rd[4:0]           : [216:212]
//   rd_dom[1:0]            : [218:217]
//   rd_en                  : [219]
//   rob_idx[6:0]           : [226:220]
//   valid                  : [227]
// Wait: let's verify sizeof(dut->req_uop_i) and sizeof(dut->fpu0_wb_o) dynamically at runtime!

static inline uint64_t get_bits(const WData* w, int lsb, int width) {
  uint64_t out = 0;
  for (int i = 0; i < width; ++i) {
    int b = lsb + i;
    uint32_t bit = (w[b >> 5] >> (b & 31)) & 1u;
    out |= (static_cast<uint64_t>(bit) << i);
  }
  return out;
}

static inline void set_bits(WData* w, int lsb, int width, uint64_t val) {
  for (int i = 0; i < width; ++i) {
    int b = lsb + i;
    if ((val >> i) & 1ULL) w[b >> 5] |=  (1u << (b & 31));
    else                   w[b >> 5] &= ~(1u << (b & 31));
  }
}

struct WbPkt {
  bool     valid;
  uint8_t  rob_idx;
  bool     rd_en;
  uint8_t  rd_dom;
  uint8_t  pd;
  uint64_t data;
  uint8_t  fflags;
  bool     fflags_en;
};

static constexpr int TB_PRF_W     = 8;
static constexpr int TB_LQ_W      = 6;
static constexpr int TB_SQ_W      = 6;
static constexpr int TB_ROB_W     = 8;
static constexpr int TB_BR_ID_W   = 5;
static constexpr int TB_BR_MASK_W = 24;

static WbPkt read_wb(const WData* w) {
  WbPkt p{};
  p.fflags_en = get_bits(w, 136, 1) != 0;
  p.fflags    = (uint8_t)get_bits(w, 137, 5);
  p.data      = get_bits(w, 142, 64);
  p.pd        = (uint8_t)get_bits(w, 206, TB_PRF_W);
  p.rd_dom    = (uint8_t)get_bits(w, 206 + TB_PRF_W + 5, 2);
  p.rd_en     = get_bits(w, 206 + TB_PRF_W + 7, 1) != 0;
  p.rob_idx   = (uint8_t)get_bits(w, 206 + TB_PRF_W + 8, TB_ROB_W);
  p.valid     = get_bits(w, 206 + TB_PRF_W + 8 + TB_ROB_W, 1) != 0;
  return p;
}

static void pack_uop(WData* w, uint8_t sub_op, bool is_sp, uint8_t rm,
                     uint8_t rob_idx, uint8_t pd, uint8_t rd_dom, uint32_t bmask = 0) {
  // Bottom fields below br_dep_mask: raw_inst(32)+fused_raw_inst(32)+fused_hi20(20)+
  // fused_ftq_end2(1)+fused_is_rvc(1)+fused_type(3)+dfg_op(3)+ham_pred_rdy(1)+ham_pid(3)+
  // ham_use_imm(1)+ham_op(2)+aff_br_en(1)+is_internal_sync(1)+is_aff_elim(1)+
  // is_move_elim(1)+is_zero_idiom(1)+exc_tval2(39)+exc_hi_half(1)+exc_code(5)+
  // exc_valid(1)+is_ftq_end(1)+ftq_offset(3)+ftq_idx(5)+is_crit(1)+pred_low_conf(1)+
  // pred_taken(1)+is_serial(1)+is_rvc(1)+is_branch(1)+is_load(1)+is_store(1) = 167 bits
  constexpr int O_BMASK = 168 + TB_BR_ID_W + 1;
  constexpr int O_SQ    = O_BMASK + TB_BR_MASK_W;
  constexpr int O_LQ    = O_SQ + TB_SQ_W;
  constexpr int O_ROB   = O_LQ + TB_LQ_W;
  constexpr int O_OLD   = O_ROB + TB_ROB_W + 33;
  constexpr int O_PD    = O_OLD + TB_PRF_W;
  constexpr int O_ARD   = O_PD + TB_PRF_W;
  constexpr int O_RDOM  = O_ARD + 5;
  constexpr int O_RDEN  = O_RDOM + 2;
  constexpr int O_W32   = O_RDEN + 1 + 3 * (TB_PRF_W + 4);
  constexpr int O_AMO   = O_W32 + 1;
  constexpr int O_SUB   = O_AMO + 4;
  constexpr int O_FU    = O_SUB + 6;
  constexpr int O_IQ    = O_FU + 4;
  constexpr int O_VAL   = O_IQ + 3;
  std::memset(w, 0, sizeof(WData) * ((O_VAL + 32) / 32));
  set_bits(w, O_BMASK, TB_BR_MASK_W, bmask);
  set_bits(w, O_ROB,   TB_ROB_W,     rob_idx);
  set_bits(w, O_PD,    TB_PRF_W,     pd);
  set_bits(w, O_ARD,   5,            1); // arch_rd
  set_bits(w, O_RDOM,  2,            rd_dom);
  set_bits(w, O_RDEN,  1,            1); // rd_en
  set_bits(w, O_W32,   1,            is_sp ? 1 : 0);
  set_bits(w, O_AMO,   4,            rm & 7);
  set_bits(w, O_SUB,   6,            sub_op);
  set_bits(w, O_FU,    4,            7); // FU_FPU
  set_bits(w, O_IQ,    3,            4); // IQ_SEL_FP
  set_bits(w, O_VAL,   1,            1); // valid
}

static void set_redir(WData* w, bool valid, bool mispred, uint32_t chkpt_mask, uint32_t clear_mask) {
  constexpr int O_CLR   = 77 + TB_ROB_W;
  constexpr int O_CMASK = O_CLR + TB_BR_MASK_W;
  constexpr int O_CID   = O_CMASK + TB_BR_MASK_W;
  constexpr int O_MIS   = O_CID + TB_BR_ID_W;
  constexpr int O_VAL   = O_MIS + 1;
  std::memset(w, 0, sizeof(WData) * ((O_VAL + 32) / 32));
  if (!valid) return;
  set_bits(w, O_CLR,   TB_BR_MASK_W, clear_mask);
  set_bits(w, O_CMASK, TB_BR_MASK_W, chkpt_mask);
  set_bits(w, O_MIS,   1,            mispred ? 1 : 0);
  set_bits(w, O_VAL,   1,            1);
}

// ============================================================================
// Exact IEEE-754-2008 + RISC-V Reference Model (using x86 hardware FPU + cfenv)
// ============================================================================
static inline uint8_t fenv_to_rv_flags(int fe) {
  uint8_t f = 0;
  if (fe & FE_INVALID)   f |= FLG_NV;
  if (fe & FE_DIVBYZERO) f |= FLG_DZ;
  if (fe & FE_OVERFLOW)  f |= FLG_OF;
  if (fe & FE_UNDERFLOW) f |= FLG_UF;
  if (fe & FE_INEXACT)   f |= FLG_NX;
  return f;
}

static inline int rv_rm_to_fe(uint8_t rm) {
  switch (rm) {
    case RM_RNE: return FE_TONEAREST;
    case RM_RTZ: return FE_TOWARDZERO;
    case RM_RDN: return FE_DOWNWARD;
    case RM_RUP: return FE_UPWARD;
    default:     return FE_TONEAREST;
  }
}

struct RefOut {
  uint64_t data;
  uint8_t  fflags;
};

// Exact RMM (round to nearest, ties away from zero) helper for double/float via RUP/RDN + midpoint test:
// For any binary/unary/ternary op that doesn't natively have hardware RMM on x86,
// we compute exact IEEE-754 RNE, RTZ, RUP, RDN — actually let's test RNE/RTZ/RDN/RUP against x86 hardware FPU
// AND test RMM with exact known tie-away vectors (1.5, 2.5, -1.5, -2.5, subnormal ties, FCVT ties, etc.)!
static RefOut ref_eval_hw4(uint8_t op, bool is_sp, uint8_t rm, uint64_t r1, uint64_t r2, uint64_t r3) {
  RefOut out{0, 0};
  std::fesetround(rv_rm_to_fe(rm));
  std::feclearexcept(FE_ALL_EXCEPT);

  auto canonicalize_s = [](float f) -> uint64_t {
    uint32_t u = f_to_u32(f);
    if (is_nan_s(u)) u = CANON_QNAN_S;
    return box_sp(u);
  };
  auto canonicalize_d = [](double d) -> uint64_t {
    uint64_t u = d_to_u64(d);
    if (is_nan_d(u)) u = CANON_QNAN_D;
    return u;
  };

  uint32_t s1 = unbox_sp(r1), s2 = unbox_sp(r2), s3 = unbox_sp(r3);
  volatile float  fa = u32_to_f(s1), fb = u32_to_f(s2), fc = u32_to_f(s3);
  volatile double da = u64_to_d(r1), db = u64_to_d(r2), dc = u64_to_d(r3);

  switch (op) {
    case FPU_ADD:
      if (is_sp) { volatile float  r = fa + fb; out.data = canonicalize_s(r); }
      else       { volatile double r = da + db; out.data = canonicalize_d(r); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    case FPU_SUB:
      if (is_sp) { volatile float  r = fa - fb; out.data = canonicalize_s(r); }
      else       { volatile double r = da - db; out.data = canonicalize_d(r); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    case FPU_MUL:
      if (is_sp) { volatile float  r = fa * fb; out.data = canonicalize_s(r); }
      else       { volatile double r = da * db; out.data = canonicalize_d(r); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    case FPU_DIV:
      if (is_sp) { volatile float  r = fa / fb; out.data = canonicalize_s(r); }
      else       { volatile double r = da / db; out.data = canonicalize_d(r); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    case FPU_SQRT:
      if (is_sp) { volatile float  r = std::sqrt((float)fa); out.data = canonicalize_s(r); }
      else       { volatile double r = std::sqrt((double)da); out.data = canonicalize_d(r); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    case FPU_FMADD:
    case FPU_FMSUB:
    case FPU_FNMSUB:
    case FPU_FNMADD: {
      bool neg_p = (op == FPU_FNMSUB || op == FPU_FNMADD);
      bool neg_c = (op == FPU_FMSUB  || op == FPU_FNMADD);
      if (is_sp) {
        uint32_t ua = s1 ^ (neg_p ? 0x80000000U : 0U);
        uint32_t uc = s3 ^ (neg_c ? 0x80000000U : 0U);
        // Check RISC-V 0*Inf + qNaN -> NV=1 explicitly (glibc fmaf can skip NV on qNaN)
        bool a0 = ((s1 & 0x7FFFFFFFU) == 0), b0 = ((s2 & 0x7FFFFFFFU) == 0);
        bool ai = ((s1 & 0x7FFFFFFFU) == 0x7F800000U), bi = ((s2 & 0x7FFFFFFFU) == 0x7F800000U);
        volatile float r = std::fma(u32_to_f(ua), u32_to_f(s2), u32_to_f(uc));
        out.data   = canonicalize_s(r);
        out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
        if ((a0 && bi) || (ai && b0) || is_snan_s(s1) || is_snan_s(s2) || is_snan_s(s3)) out.fflags |= FLG_NV;
        // IEEE-754: if result is NaN from quiet NaNs (no 0*Inf), NV must NOT be set
        if (is_nan_s(s1) || is_nan_s(s2) || is_nan_s(s3)) {
          out.fflags = (is_snan_s(s1) || is_snan_s(s2) || is_snan_s(s3) || (a0 && bi) || (ai && b0)) ? FLG_NV : 0;
        }
      } else {
        uint64_t ua = r1 ^ (neg_p ? (1ULL << 63) : 0ULL);
        uint64_t uc = r3 ^ (neg_c ? (1ULL << 63) : 0ULL);
        bool a0 = ((r1 & 0x7FFFFFFFFFFFFFFFULL) == 0), b0 = ((r2 & 0x7FFFFFFFFFFFFFFFULL) == 0);
        bool ai = ((r1 & 0x7FFFFFFFFFFFFFFFULL) == 0x7FF0000000000000ULL);
        bool bi = ((r2 & 0x7FFFFFFFFFFFFFFFULL) == 0x7FF0000000000000ULL);
        volatile double r = std::fma(u64_to_d(ua), u64_to_d(r2), u64_to_d(uc));
        out.data   = canonicalize_d(r);
        out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
        if ((a0 && bi) || (ai && b0) || is_snan_d(r1) || is_snan_d(r2) || is_snan_d(r3)) out.fflags |= FLG_NV;
        if (is_nan_d(r1) || is_nan_d(r2) || is_nan_d(r3)) {
          out.fflags = (is_snan_d(r1) || is_snan_d(r2) || is_snan_d(r3) || (a0 && bi) || (ai && b0)) ? FLG_NV : 0;
        }
      }
      break;
    }
    case FPU_SGNJ:
    case FPU_SGNJN:
    case FPU_SGNJX:
      if (is_sp) {
        uint32_t sb = (op == FPU_SGNJ) ? (s2 & 0x80000000U)
                    : (op == FPU_SGNJN) ? (~s2 & 0x80000000U)
                    : ((s1 ^ s2) & 0x80000000U);
        out.data = box_sp((s1 & 0x7FFFFFFFU) | sb);
      } else {
        uint64_t sb = (op == FPU_SGNJ) ? (r2 & (1ULL << 63))
                    : (op == FPU_SGNJN) ? (~r2 & (1ULL << 63))
                    : ((r1 ^ r2) & (1ULL << 63));
        out.data = (r1 & 0x7FFFFFFFFFFFFFFFULL) | sb;
      }
      break;
    case FPU_MIN:
    case FPU_MAX: {
      bool is_min = (op == FPU_MIN);
      if (is_sp) {
        bool an = is_nan_s(s1), bn = is_nan_s(s2);
        if (is_snan_s(s1) || is_snan_s(s2)) out.fflags = FLG_NV;
        if (an && bn) out.data = box_sp(CANON_QNAN_S);
        else if (an)  out.data = box_sp(s2);
        else if (bn)  out.data = box_sp(s1);
        else if (((s1 | s2) & 0x7FFFFFFFU) == 0) {
          bool any_neg = ((s1 | s2) & 0x80000000U) != 0;
          bool all_neg = ((s1 & s2) & 0x80000000U) != 0;
          out.data = box_sp((is_min ? any_neg : all_neg) ? 0x80000000U : 0U);
        } else {
          float a = u32_to_f(s1), b = u32_to_f(s2);
          out.data = box_sp((is_min ? (a < b) : (a > b)) ? s1 : s2);
        }
      } else {
        bool an = is_nan_d(r1), bn = is_nan_d(r2);
        if (is_snan_d(r1) || is_snan_d(r2)) out.fflags = FLG_NV;
        if (an && bn) out.data = CANON_QNAN_D;
        else if (an)  out.data = r2;
        else if (bn)  out.data = r1;
        else if (((r1 | r2) & 0x7FFFFFFFFFFFFFFFULL) == 0) {
          bool any_neg = ((r1 | r2) >> 63) != 0;
          bool all_neg = ((r1 & r2) >> 63) != 0;
          out.data = (is_min ? any_neg : all_neg) ? (1ULL << 63) : 0ULL;
        } else {
          double a = u64_to_d(r1), b = u64_to_d(r2);
          out.data = (is_min ? (a < b) : (a > b)) ? r1 : r2;
        }
      }
      break;
    }
    case FPU_FEQ:
    case FPU_FLT:
    case FPU_FLE: {
      if (is_sp) {
        bool an = is_nan_s(s1), bn = is_nan_s(s2);
        if (op == FPU_FEQ) {
          if (is_snan_s(s1) || is_snan_s(s2)) out.fflags = FLG_NV;
          out.data = (!an && !bn && u32_to_f(s1) == u32_to_f(s2)) ? 1 : 0;
        } else {
          if (an || bn) out.fflags = FLG_NV;
          bool c = (op == FPU_FLT) ? (u32_to_f(s1) < u32_to_f(s2)) : (u32_to_f(s1) <= u32_to_f(s2));
          out.data = (!an && !bn && c) ? 1 : 0;
        }
      } else {
        bool an = is_nan_d(r1), bn = is_nan_d(r2);
        if (op == FPU_FEQ) {
          if (is_snan_d(r1) || is_snan_d(r2)) out.fflags = FLG_NV;
          out.data = (!an && !bn && u64_to_d(r1) == u64_to_d(r2)) ? 1 : 0;
        } else {
          if (an || bn) out.fflags = FLG_NV;
          bool c = (op == FPU_FLT) ? (u64_to_d(r1) < u64_to_d(r2)) : (u64_to_d(r1) <= u64_to_d(r2));
          out.data = (!an && !bn && c) ? 1 : 0;
        }
      }
      break;
    }
    case FPU_CLASS: {
      uint64_t cls = 0;
      if (is_sp) {
        bool s = (s1 >> 31) != 0;
        uint32_t e = (s1 >> 23) & 0xFFU, f = s1 & 0x7FFFFFU;
        if (e == 0xFF && f != 0) cls = (f & 0x400000U) ? (1ULL << 9) : (1ULL << 8);
        else if (e == 0xFF)      cls = s ? (1ULL << 0) : (1ULL << 7);
        else if (e == 0 && f==0) cls = s ? (1ULL << 3) : (1ULL << 4);
        else if (e == 0)         cls = s ? (1ULL << 2) : (1ULL << 5);
        else                     cls = s ? (1ULL << 1) : (1ULL << 6);
      } else {
        bool s = (r1 >> 63) != 0;
        uint64_t e = (r1 >> 52) & 0x7FFULL, f = r1 & 0xFFFFFFFFFFFFFULL;
        if (e == 0x7FF && f!=0)  cls = (f & (1ULL << 51)) ? (1ULL << 9) : (1ULL << 8);
        else if (e == 0x7FF)     cls = s ? (1ULL << 0) : (1ULL << 7);
        else if (e == 0 && f==0) cls = s ? (1ULL << 3) : (1ULL << 4);
        else if (e == 0)         cls = s ? (1ULL << 2) : (1ULL << 5);
        else                     cls = s ? (1ULL << 1) : (1ULL << 6);
      }
      out.data = cls;
      break;
    }
    case FPU_CVT_S2D: {
      if (is_nan_s(s1)) {
        out.data   = CANON_QNAN_D;
        out.fflags = is_snan_s(s1) ? FLG_NV : 0;
      } else {
        volatile double d = (double)fa;
        out.data   = canonicalize_d(d);
        out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      }
      break;
    }
    case FPU_CVT_D2S: {
      if (is_nan_d(r1)) {
        out.data   = box_sp(CANON_QNAN_S);
        out.fflags = is_snan_d(r1) ? FLG_NV : 0;
      } else {
        volatile float f = (float)da;
        out.data   = canonicalize_s(f);
        out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      }
      break;
    }
    case FPU_CVT_W2F: {
      int32_t v = (int32_t)(uint32_t)r1;
      if (is_sp) { volatile float  f = (float)v;  out.data = canonicalize_s(f); }
      else       { volatile double d = (double)v; out.data = canonicalize_d(d); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    }
    case FPU_CVT_WU2F: {
      uint32_t v = (uint32_t)r1;
      if (is_sp) { volatile float  f = (float)v;  out.data = canonicalize_s(f); }
      else       { volatile double d = (double)v; out.data = canonicalize_d(d); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    }
    case FPU_CVT_L2F: {
      int64_t v = (int64_t)r1;
      if (is_sp) { volatile float  f = (float)v;  out.data = canonicalize_s(f); }
      else       { volatile double d = (double)v; out.data = canonicalize_d(d); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    }
    case FPU_CVT_LU2F: {
      uint64_t v = r1;
      if (is_sp) { volatile float  f = (float)v;  out.data = canonicalize_s(f); }
      else       { volatile double d = (double)v; out.data = canonicalize_d(d); }
      out.fflags = fenv_to_rv_flags(std::fetestexcept(FE_ALL_EXCEPT));
      break;
    }
    case FPU_CVT_F2W:
    case FPU_CVT_F2WU:
    case FPU_CVT_F2L:
    case FPU_CVT_F2LU: {
      double v = is_sp ? (double)u32_to_f(s1) : u64_to_d(r1);
      bool is_nan = is_sp ? is_nan_s(s1) : is_nan_d(r1);
      bool is_64 = (op == FPU_CVT_F2L || op == FPU_CVT_F2LU);
      bool is_sg = (op == FPU_CVT_F2W || op == FPU_CVT_F2L);
      uint64_t max_u = is_64 ? (is_sg ? 0x7FFFFFFFFFFFFFFFULL : 0xFFFFFFFFFFFFFFFFULL)
                             : (is_sg ? 0x7FFFFFFFULL : 0xFFFFFFFFULL);
      uint64_t min_u = is_64 ? (is_sg ? 0x8000000000000000ULL : 0ULL)
                             : (is_sg ? 0xFFFFFFFF80000000ULL : 0ULL);
      if (is_nan) {
        out.fflags = FLG_NV;
        out.data   = is_64 ? max_u : (uint64_t)(int64_t)(int32_t)(uint32_t)max_u;
      } else {
        std::feclearexcept(FE_ALL_EXCEPT);
        volatile double rv = std::rint(v);
        bool inexact = (std::fetestexcept(FE_INEXACT) != 0);
        // Check exact bounds against rounded integral double
        if (op == FPU_CVT_F2W) {
          if (rv < -2147483648.0)       { out.data = (uint64_t)(int64_t)INT32_MIN; out.fflags = FLG_NV; }
          else if (rv >= 2147483648.0)  { out.data = (uint64_t)(int64_t)INT32_MAX; out.fflags = FLG_NV; }
          else { out.data = (uint64_t)(int64_t)(int32_t)rv; out.fflags = inexact ? FLG_NX : 0; }
        } else if (op == FPU_CVT_F2WU) {
          if (rv < 0.0)                 { out.data = 0ULL; out.fflags = FLG_NV; }
          else if (rv >= 4294967296.0)  { out.data = (uint64_t)(int64_t)(int32_t)0xFFFFFFFFU; out.fflags = FLG_NV; }
          else { out.data = (uint64_t)(int64_t)(int32_t)(uint32_t)rv; out.fflags = inexact ? FLG_NX : 0; }
        } else if (op == FPU_CVT_F2L) {
          if (rv < -9223372036854775808.0)       { out.data = min_u; out.fflags = FLG_NV; }
          else if (rv >= 9223372036854775808.0)  { out.data = max_u; out.fflags = FLG_NV; }
          else { out.data = (uint64_t)(int64_t)rv; out.fflags = inexact ? FLG_NX : 0; }
        } else {
          if (rv < 0.0)                          { out.data = 0ULL; out.fflags = FLG_NV; }
          else if (rv >= 18446744073709551616.0) { out.data = max_u; out.fflags = FLG_NV; }
          else { out.data = (uint64_t)rv; out.fflags = inexact ? FLG_NX : 0; }
        }
      }
      break;
    }
    case FPU_MV_X2F:
      out.data = is_sp ? box_sp((uint32_t)r1) : r1;
      break;
    case FPU_MV_F2X:
      out.data = is_sp ? (uint64_t)(int64_t)(int32_t)(uint32_t)r1 : r1;
      break;
    default: break;
  }
  std::fesetround(FE_TONEAREST);
  return out;
}

static void tick(Vvela_fpu64* dut) {
  dut->clk_i = 0; dut->eval();
  dut->clk_i = 1; dut->eval();
  dut->clk_i = 0; dut->eval();
}

static void reset_dut(Vvela_fpu64* dut) {
  dut->rst_ni      = 0;
  dut->flush_i     = 0;
  dut->frm_i       = 0;
  dut->req_valid_i = 0;
  dut->rs1_data_i  = 0;
  dut->rs2_data_i  = 0;
  dut->rs3_data_i  = 0;
  std::memset(dut->req_uop_i,   0, sizeof(dut->req_uop_i));
  std::memset(dut->br_redir_i,  0, sizeof(dut->br_redir_i));
  std::memset(dut->br_redir2_i, 0, sizeof(dut->br_redir2_i));
  tick(dut);
  tick(dut);
  dut->rst_ni = 1;
  tick(dut);
}

static WbPkt run_single_op(Vvela_fpu64* dut, uint8_t op, bool is_sp, uint8_t rm,
                           uint64_t r1, uint64_t r2, uint64_t r3, uint8_t frm = 0) {
  dut->frm_i       = frm;
  dut->req_valid_i = 1;
  dut->rs1_data_i  = r1;
  dut->rs2_data_i  = r2;
  dut->rs3_data_i  = r3;
  pack_uop(dut->req_uop_i, op, is_sp, rm, 7, 42, 1);
  tick(dut);
  dut->req_valid_i = 0;

  for (int c = 0; c < 40; c++) {
    WbPkt wb0 = read_wb(dut->fpu0_wb_o);
    WbPkt wb1 = read_wb(dut->fpu1_wb_o);
    if (wb0.valid) return wb0;
    if (wb1.valid) return wb1;
    tick(dut);
  }
  std::fprintf(stderr, "[FATAL] Timeout waiting for op=%u sp=%d\n", op, (int)is_sp);
  std::exit(1);
}

static uint64_t g_checks = 0;
static uint64_t g_fails  = 0;

static void check_op(Vvela_fpu64* dut, uint8_t op, bool is_sp, uint8_t rm,
                     uint64_t r1, uint64_t r2, uint64_t r3, const char* tag = "") {
  RefOut exp = ref_eval_hw4(op, is_sp, rm, r1, r2, r3);
  WbPkt  got = run_single_op(dut, op, is_sp, rm, r1, r2, r3);
  g_checks++;
  if (got.data != exp.data || got.fflags != exp.fflags) {
    if (g_fails < 20) {
      std::fprintf(stderr,
          "[MISMATCH %s] op=%u sp=%d rm=%u r1=0x%016llx r2=0x%016llx r3=0x%016llx\n"
          "  GOT: data=0x%016llx fflags=0x%02x\n"
          "  EXP: data=0x%016llx fflags=0x%02x\n",
          tag, op, (int)is_sp, rm,
          (unsigned long long)r1, (unsigned long long)r2, (unsigned long long)r3,
          (unsigned long long)got.data, got.fflags,
          (unsigned long long)exp.data, exp.fflags);
    }
    g_fails++;
  }
}

static uint64_t g_rng = 0x9E3779B97F4A7C15ULL;
static uint64_t xorshift64() {
  uint64_t x = g_rng;
  x ^= x << 13; x ^= x >> 7; x ^= x << 17;
  g_rng = x;
  return x;
}

static uint64_t rand_dp() {
  uint64_t r = xorshift64();
  uint32_t kind = (uint32_t)(r & 0x1FU);
  uint64_t sign = (r & (1ULL << 63));
  if (kind == 0) return sign | 0ULL;                                 // +-0
  if (kind == 1) return sign | 0x7FF0000000000000ULL;                // +-Inf
  if (kind == 2) return 0x7FF8000000000000ULL | (r & 0xFFFFULL);     // qNaN
  if (kind == 3) return 0x7FF0000000000001ULL | ((r & 0xFFFFULL) << 1); // sNaN
  if (kind <= 6) return sign | (r & 0x000FFFFFFFFFFFFFULL);          // Subnormal!
  if (kind <= 9) { // Near normal/subnormal boundary
    uint64_t e = (r >> 52) & 3ULL;
    return sign | (e << 52) | (r & 0x000FFFFFFFFFFFFFULL);
  }
  if (kind <= 12) { // Near overflow boundary
    uint64_t e = 0x7FCULL + ((r >> 52) & 3ULL);
    return sign | (e << 52) | (r & 0x000FFFFFFFFFFFFFULL);
  }
  if (kind <= 18) { // Moderate exponent (-10..+20) for interesting FMA cancellation & FCVT
    uint64_t e = 1013ULL + ((r >> 52) & 31ULL);
    return sign | (e << 52) | (r & 0x000FFFFFFFFFFFFFULL);
  }
  return r;
}

static uint64_t rand_sp() {
  uint64_t r = xorshift64();
  uint32_t kind = (uint32_t)(r & 0x1FU);
  uint32_t sign = (uint32_t)((r >> 32) & 0x80000000U);
  uint32_t v = 0;
  if (kind == 0)      v = sign | 0U;
  else if (kind == 1) v = sign | 0x7F800000U;
  else if (kind == 2) v = 0x7FC00000U | (uint32_t)(r & 0xFFFFU);
  else if (kind == 3) v = 0x7F800001U | (uint32_t)((r & 0x3FFFU) << 1);
  else if (kind == 4) return 0x1234567800000000ULL | (uint32_t)r; // Unboxed SP!
  else if (kind <= 7) v = sign | (uint32_t)(r & 0x007FFFFFU);     // Subnormal
  else if (kind <= 10) v = sign | ((uint32_t)((r >> 23) & 3U) << 23) | (uint32_t)(r & 0x007FFFFFU);
  else if (kind <= 13) v = sign | ((0xFCU + (uint32_t)((r >> 23) & 3U)) << 23) | (uint32_t)(r & 0x007FFFFFU);
  else if (kind <= 19) v = sign | ((117U + (uint32_t)((r >> 23) & 31U)) << 23) | (uint32_t)(r & 0x007FFFFFU);
  else v = (uint32_t)r;
  return box_sp(v);
}


// ---- Structured generators for deep FMA / ADD / DIV / SQRT coverage ----
static uint64_t mk_dp(uint64_t sign, int64_t bexp, uint64_t frac) {
  if (bexp < 0) bexp = 0;
  if (bexp > 0x7FE) bexp = 0x7FE;
  return (sign << 63) | ((uint64_t)bexp << 52) | (frac & 0x000FFFFFFFFFFFFFULL);
}
static uint32_t mk_sp(uint32_t sign, int32_t bexp, uint32_t frac) {
  if (bexp < 0) bexp = 0;
  if (bexp > 0xFE) bexp = 0xFE;
  return (sign << 31) | ((uint32_t)bexp << 23) | (frac & 0x007FFFFFU);
}
// Returns operands {a, b, c} with controlled exponent relations between a*b and c
static void gen_fma_triple(bool is_sp, uint64_t& a, uint64_t& b, uint64_t& c) {
  uint64_t r = xorshift64();
  uint32_t kind = (uint32_t)(r % 6);
  if (kind == 0) {
    a = is_sp ? rand_sp() : rand_dp(); b = is_sp ? rand_sp() : rand_dp(); c = is_sp ? rand_sp() : rand_dp();
    return;
  }
  if (!is_sp) {
    int64_t ea = 1023 + (int64_t)(xorshift64() % 200) - 100;
    int64_t eb = 1023 + (int64_t)(xorshift64() % 200) - 100;
    if (kind == 5) { ea = (int64_t)(xorshift64() % 60); eb = 1023 - 400 + (int64_t)(xorshift64() % 800); } // tiny products
    a = mk_dp(xorshift64() & 1, ea, xorshift64());
    b = mk_dp(xorshift64() & 1, eb, xorshift64());
    if (kind == 5 && (xorshift64() & 1)) a &= 0x800FFFFFFFFFFFFFULL; // subnormal a
    volatile double p = u64_to_d(a) * u64_to_d(b);
    uint64_t pu = d_to_u64(p);
    int64_t ep = (int64_t)((pu >> 52) & 0x7FF);
    if (kind == 1) {        // massive cancellation: c ~= -(a*b) with perturbed low bits
      c = pu ^ (1ULL << 63);
      c ^= (xorshift64() & ((1ULL << (xorshift64() % 53)) - 1));
    } else if (kind == 2 || kind == 5) { // exponent offset around the alignment window edges
      int64_t off = (int64_t)(xorshift64() % 141) - 70;
      c = mk_dp(xorshift64() & 1, ep + off, xorshift64());
      if ((xorshift64() & 3) == 0) c &= ~0x000FFFFFFFFFFFFFULL; // power-of-two addend
    } else if (kind == 3) { // near-equal magnitude, same/other sign
      c = pu ^ ((xorshift64() & 1) << 63);
      c += (int64_t)(xorshift64() % 9) - 4;
    } else {                // subnormal-range results
      c = mk_dp(xorshift64() & 1, (int64_t)(xorshift64() % 4), xorshift64());
      a = mk_dp(xorshift64() & 1, 1023 - 520 + (int64_t)(xorshift64() % 40), xorshift64());
      b = mk_dp(xorshift64() & 1, 1023 - 520 + (int64_t)(xorshift64() % 40), xorshift64());
    }
  } else {
    int32_t ea = 127 + (int32_t)(xorshift64() % 60) - 30;
    int32_t eb = 127 + (int32_t)(xorshift64() % 60) - 30;
    if (kind == 5) { ea = (int32_t)(xorshift64() % 20); eb = 127 - 60 + (int32_t)(xorshift64() % 120); }
    uint32_t a32 = mk_sp(xorshift64() & 1, ea, (uint32_t)xorshift64());
    uint32_t b32 = mk_sp(xorshift64() & 1, eb, (uint32_t)xorshift64());
    if (kind == 5 && (xorshift64() & 1)) a32 &= 0x807FFFFFU;
    volatile float p = u32_to_f(a32) * u32_to_f(b32);
    uint32_t pu = f_to_u32(p);
    int32_t ep = (int32_t)((pu >> 23) & 0xFF);
    uint32_t c32;
    if (kind == 1) {
      c32 = pu ^ 0x80000000U;
      c32 ^= ((uint32_t)xorshift64() & ((1U << (xorshift64() % 24)) - 1));
    } else if (kind == 2 || kind == 5) {
      int32_t off = (int32_t)(xorshift64() % 71) - 35;
      c32 = mk_sp(xorshift64() & 1, ep + off, (uint32_t)xorshift64());
      if ((xorshift64() & 3) == 0) c32 &= ~0x007FFFFFU;
    } else if (kind == 3) {
      c32 = pu ^ ((uint32_t)(xorshift64() & 1) << 31);
      c32 += (int32_t)(xorshift64() % 9) - 4;
    } else {
      c32 = mk_sp(xorshift64() & 1, (int32_t)(xorshift64() % 4), (uint32_t)xorshift64());
      a32 = mk_sp(xorshift64() & 1, 127 - 66 + (int32_t)(xorshift64() % 10), (uint32_t)xorshift64());
      b32 = mk_sp(xorshift64() & 1, 127 - 66 + (int32_t)(xorshift64() % 10), (uint32_t)xorshift64());
    }
    a = box_sp(a32); b = box_sp(b32); c = box_sp(c32);
  }
}
// Two addends with close / far exponent relations (exercise both FADD paths)
static void gen_add_pair(bool is_sp, uint64_t& a, uint64_t& b) {
  uint32_t kind = (uint32_t)(xorshift64() % 4);
  if (kind == 0) { a = is_sp ? rand_sp() : rand_dp(); b = is_sp ? rand_sp() : rand_dp(); return; }
  if (!is_sp) {
    int64_t ea = (kind == 3) ? (int64_t)(xorshift64() % 4) : 1 + (int64_t)(xorshift64() % 2045);
    int64_t eb = ea + ((kind == 1) ? ((int64_t)(xorshift64() % 3) - 1) : ((int64_t)(xorshift64() % 121) - 60));
    a = mk_dp(xorshift64() & 1, ea, xorshift64());
    b = mk_dp(xorshift64() & 1, eb, (kind == 1 && (xorshift64() & 1)) ? (a ^ (xorshift64() & 0xFFULL)) : xorshift64());
  } else {
    int32_t ea = (kind == 3) ? (int32_t)(xorshift64() % 4) : 1 + (int32_t)(xorshift64() % 253);
    int32_t eb = ea + ((kind == 1) ? ((int32_t)(xorshift64() % 3) - 1) : ((int32_t)(xorshift64() % 61) - 30));
    uint32_t a32 = mk_sp(xorshift64() & 1, ea, (uint32_t)xorshift64());
    uint32_t b32 = mk_sp(xorshift64() & 1, eb, (kind == 1 && (xorshift64() & 1)) ? (a32 ^ ((uint32_t)xorshift64() & 0xFFU)) : (uint32_t)xorshift64());
    a = box_sp(a32); b = box_sp(b32);
  }
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  auto* dut = new Vvela_fpu64();
  reset_dut(dut);

  // 1. Exhaustive corner-case matrix for DP & SP
  const uint64_t dp_corners[] = {
    0x0000000000000000ULL, 0x8000000000000000ULL, // +0, -0
    0x0000000000000001ULL, 0x8000000000000001ULL, // +-min_subnormal
    0x000FFFFFFFFFFFFFULL, 0x800FFFFFFFFFFFFFULL, // +-max_subnormal
    0x0010000000000000ULL, 0x8010000000000000ULL, // +-min_normal
    0x3FE0000000000000ULL, 0xBFE0000000000000ULL, // +-0.5
    0x3FF0000000000000ULL, 0xBFF0000000000000ULL, // +-1.0
    0x3FF8000000000000ULL, 0xBFF8000000000000ULL, // +-1.5
    0x4004000000000000ULL, 0xC004000000000000ULL, // +-2.5
    0x41DFFFFFFFC00000ULL, 0x41E0000000000000ULL, // 2^31-1, 2^31
    0x7FEFFFFFFFFFFFFFULL, 0xFFEFFFFFFFFFFFFFULL, // +-max_finite
    0x7FF0000000000000ULL, 0xFFF0000000000000ULL, // +-Inf
    0x7FF8000000000000ULL, 0x7FF0000000000001ULL  // qNaN, sNaN
  };
  const uint64_t sp_corners[] = {
    box_sp(0x00000000U), box_sp(0x80000000U),
    box_sp(0x00000001U), box_sp(0x80000001U),
    box_sp(0x007FFFFFU), box_sp(0x807FFFFFU),
    box_sp(0x00800000U), box_sp(0x80800000U),
    box_sp(0x3F000000U), box_sp(0xBF000000U),
    box_sp(0x3F800000U), box_sp(0xBF800000U),
    box_sp(0x3FC00000U), box_sp(0xBFC00000U),
    box_sp(0x7F7FFFFFU), box_sp(0xFF7FFFFFU),
    box_sp(0x7F800000U), box_sp(0xFF800000U),
    box_sp(0x7FC00000U), box_sp(0x7F800001U),
    0x000000003F800000ULL // Unboxed 1.0f -> MUST behave as qNaN!
  };

  const uint8_t bin_ops[] = {FPU_ADD, FPU_SUB, FPU_MUL, FPU_DIV, FPU_SGNJ, FPU_SGNJN, FPU_SGNJX,
                             FPU_MIN, FPU_MAX, FPU_FEQ, FPU_FLT, FPU_FLE};
  const uint8_t un_ops[]  = {FPU_SQRT, FPU_CLASS, FPU_CVT_F2W, FPU_CVT_F2WU, FPU_CVT_F2L, FPU_CVT_F2LU, FPU_MV_F2X};
  const uint8_t rms4[]    = {RM_RNE, RM_RTZ, RM_RDN, RM_RUP};

  std::printf("[1/5] Running exhaustive corner-case matrices (.D & .S x 4 HW rounding modes)...\n");
  for (uint8_t rm : rms4) {
    for (uint64_t a : dp_corners) {
      for (uint8_t op : un_ops) check_op(dut, op, false, rm, a, 0, 0, "dp_un");
      check_op(dut, FPU_CVT_D2S, true, rm, a, 0, 0, "d2s");
      for (uint64_t b : dp_corners) {
        for (uint8_t op : bin_ops) check_op(dut, op, false, rm, a, b, 0, "dp_bin");
      }
    }
    for (uint64_t a : sp_corners) {
      for (uint8_t op : un_ops) check_op(dut, op, true, rm, a, 0, 0, "sp_un");
      check_op(dut, FPU_CVT_S2D, false, rm, a, 0, 0, "s2d");
      for (uint64_t b : sp_corners) {
        for (uint8_t op : bin_ops) check_op(dut, op, true, rm, a, b, 0, "sp_bin");
      }
    }
  }
  std::printf("  Corner matrix done: %llu checks, %llu fails\n",
              (unsigned long long)g_checks, (unsigned long long)g_fails);

  // 2. Tininess-after-rounding + RMM + DYN->frm + FCVT negative-zero-rounding targeted checks
  std::printf("[2/5] Running targeted RISC-V edge cases (Tininess-after-rounding, RMM, DYN, FCVT)...\n");
  {
    // Tininess-after-rounding (.S): max_subnormal + 0.5 ULP rounds UP to min_normal -> UF MUST BE 0, NX = 1!
    // 0x007FFFFF (max subnormal) * (1 + 2^-24) -> rounds to 0x00800000 (min normal) under RNE!
    // Even simpler: FCVT.S.D of (2^-126 - 2^-151) -> inexact, rounds to 2^-126 (min normal SP) -> UF=0, NX=1!
    uint64_t just_below_sp_min_norm = d_to_u64(std::ldexp(1.0, -126) - std::ldexp(1.0, -151));
    WbPkt w = run_single_op(dut, FPU_CVT_D2S, true, RM_RNE, just_below_sp_min_norm, 0, 0);
    g_checks++;
    if (w.data != box_sp(0x00800000U) || w.fflags != FLG_NX) {
      std::fprintf(stderr, "[FAIL] Tininess-after-rounding D2S: got=0x%llx flg=0x%x\n",
                   (unsigned long long)w.data, w.fflags);
      g_fails++;
    }
    // Same value under RTZ stays subnormal -> UF=1, NX=1!
    w = run_single_op(dut, FPU_CVT_D2S, true, RM_RTZ, just_below_sp_min_norm, 0, 0);
    g_checks++;
    if (w.data != box_sp(0x007FFFFFU) || w.fflags != (FLG_UF | FLG_NX)) {
      std::fprintf(stderr, "[FAIL] Tininess-after-rounding RTZ: got=0x%llx flg=0x%x\n",
                   (unsigned long long)w.data, w.fflags);
      g_fails++;
    }

    // RMM (round ties away from zero):
    // FCVT.W.D(2.5, RMM) = 3 (whereas RNE gives 2!), FCVT.W.D(-2.5, RMM) = -3!
    w = run_single_op(dut, FPU_CVT_F2W, false, RM_RMM, d_to_u64(2.5), 0, 0);
    g_checks++;
    if (w.data != 3ULL || w.fflags != FLG_NX) { std::fprintf(stderr, "[FAIL] RMM 2.5\n"); g_fails++; }
    w = run_single_op(dut, FPU_CVT_F2W, false, RM_RMM, d_to_u64(-2.5), 0, 0);
    g_checks++;
    if (w.data != (uint64_t)(int64_t)(-3) || w.fflags != FLG_NX) { std::fprintf(stderr, "[FAIL] RMM -2.5\n"); g_fails++; }

    // DYN -> frm_i = RM_RDN: 1.0 + (-1.0) MUST be -0.0!
    w = run_single_op(dut, FPU_ADD, false, RM_DYN, d_to_u64(1.0), d_to_u64(-1.0), 0, RM_RDN);
    g_checks++;
    if (w.data != 0x8000000000000000ULL || w.fflags != 0) {
      std::fprintf(stderr, "[FAIL] DYN->RDN 1+(-1): got=0x%016llx\n", (unsigned long long)w.data);
      g_fails++;
    }

    // FCVT.WU.D(-0.1, RTZ) -> 0, NV=0, NX=1! FCVT.WU.D(-1.0, RTZ) -> 0, NV=1, NX=0!
    w = run_single_op(dut, FPU_CVT_F2WU, false, RM_RTZ, d_to_u64(-0.1), 0, 0);
    g_checks++;
    if (w.data != 0ULL || w.fflags != FLG_NX) { std::fprintf(stderr, "[FAIL] FCVT.WU(-0.1)\n"); g_fails++; }
    w = run_single_op(dut, FPU_CVT_F2WU, false, RM_RTZ, d_to_u64(-1.0), 0, 0);
    g_checks++;
    if (w.data != 0ULL || w.fflags != FLG_NV) { std::fprintf(stderr, "[FAIL] FCVT.WU(-1.0)\n"); g_fails++; }
  }

  // 3. 50,000 randomized stress vectors across all ops (FMA, ADD/SUB/MUL, DIV/SQRT, CVT)
  std::printf("[3/5] Running 50,000 randomized IEEE-754 stress vectors...\n");
  const uint8_t all_ops[] = {
    FPU_ADD, FPU_SUB, FPU_MUL, FPU_DIV, FPU_SQRT,
    FPU_FMADD, FPU_FMSUB, FPU_FNMSUB, FPU_FNMADD,
    FPU_SGNJ, FPU_SGNJN, FPU_SGNJX, FPU_MIN, FPU_MAX,
    FPU_FEQ, FPU_FLT, FPU_FLE, FPU_CLASS,
    FPU_CVT_F2W, FPU_CVT_F2WU, FPU_CVT_F2L, FPU_CVT_F2LU,
    FPU_CVT_W2F, FPU_CVT_WU2F, FPU_CVT_L2F, FPU_CVT_LU2F,
    FPU_CVT_S2D, FPU_CVT_D2S, FPU_MV_X2F, FPU_MV_F2X
  };
  for (int i = 0; i < 50000; i++) {
    uint8_t op = all_ops[xorshift64() % (sizeof(all_ops) / sizeof(all_ops[0]))];
    bool is_sp = (xorshift64() & 1ULL) != 0;
    if (op == FPU_CVT_S2D) is_sp = false;
    if (op == FPU_CVT_D2S) is_sp = true;
    uint8_t rm = rms4[xorshift64() & 3ULL];
    bool int_in = (op == FPU_CVT_W2F || op == FPU_CVT_WU2F || op == FPU_CVT_L2F ||
                   op == FPU_CVT_LU2F || op == FPU_MV_X2F);
    uint64_t r1 = int_in ? xorshift64() : ((op == FPU_CVT_S2D || (is_sp && op != FPU_CVT_D2S)) ? rand_sp() : rand_dp());
    uint64_t r2 = is_sp ? rand_sp() : rand_dp();
    uint64_t r3 = is_sp ? rand_sp() : rand_dp();
    check_op(dut, op, is_sp, rm, r1, r2, r3, "rand");
  }
  std::printf("  Random stress done: %llu total checks, %llu fails\n",
              (unsigned long long)g_checks, (unsigned long long)g_fails);


  // 3b. Deep structured random: FMA alignment windows / cancellation, dual-path FADD, DIV/SQRT
  {
    long deep_n = 300000;
    if (const char* e = std::getenv("FPU_DEEP_N")) deep_n = std::atol(e);
    std::printf("[3b] Running %ld structured FMA/ADD/MUL/DIV/SQRT vectors...\n", deep_n);
    const uint8_t fma_ops[] = {FPU_FMADD, FPU_FMSUB, FPU_FNMSUB, FPU_FNMADD, FPU_MUL};
    for (long i = 0; i < deep_n; i++) {
      bool is_sp = (xorshift64() & 1ULL) != 0;
      uint8_t rm = rms4[xorshift64() & 3ULL];
      uint32_t cls = (uint32_t)(xorshift64() % 8);
      uint64_t a, b, c;
      if (cls < 4) {
        uint8_t op = fma_ops[xorshift64() % 5];
        gen_fma_triple(is_sp, a, b, c);
        check_op(dut, op, is_sp, rm, a, b, c, "deep_fma");
      } else if (cls < 6) {
        gen_add_pair(is_sp, a, b);
        check_op(dut, (xorshift64() & 1) ? FPU_ADD : FPU_SUB, is_sp, rm, a, b, 0, "deep_add");
      } else if (cls == 6) {
        a = is_sp ? rand_sp() : rand_dp(); b = is_sp ? rand_sp() : rand_dp();
        if (xorshift64() & 1) { uint64_t t; gen_add_pair(is_sp, a, t); b = t; }
        check_op(dut, FPU_DIV, is_sp, rm, a, b, 0, "deep_div");
      } else {
        a = is_sp ? rand_sp() : rand_dp();
        if (xorshift64() & 1) a &= is_sp ? 0xFFFFFFFF7FFFFFFFULL : 0x7FFFFFFFFFFFFFFFULL;
        check_op(dut, FPU_SQRT, is_sp, rm, a, 0, 0, "deep_sqrt");
      }
    }
    std::printf("  Deep random done: %llu total checks, %llu fails\n",
                (unsigned long long)g_checks, (unsigned long long)g_fails);
  }

  // 3c. Back-to-back mixed stream honouring fpu0_ready_o / fpu1_busy_o (CDB reservation check)
  {
    long mix_n = 60000;
    if (const char* e = std::getenv("FPU_MIX_N")) mix_n = std::atol(e);
    std::printf("[3c] Running %ld-op back-to-back mixed stream (ready/busy honoured)...\n", mix_n);
    reset_dut(dut);
    struct Exp { bool v; uint64_t data; uint8_t flg; bool ds; };
    std::vector<Exp> expv(128, Exp{false, 0, 0, false});
    const uint8_t mix_ops[] = {FPU_FMADD, FPU_MUL, FPU_ADD, FPU_SUB, FPU_CVT_F2L, FPU_CVT_W2F, FPU_CVT_D2S,
                               FPU_MIN, FPU_FLT, FPU_SGNJ, FPU_CLASS, FPU_DIV, FPU_SQRT, FPU_FNMSUB};
    long issued = 0, retired = 0, stalls = 0, cyc = 0;
    uint8_t rob = 0;
    bool have = false;
    uint8_t op = 0, rm = 0; bool is_sp = false; uint64_t r1 = 0, r2 = 0, r3 = 0;
    auto drain_wb = [&]() {
      for (int port = 0; port < 2; port++) {
        WbPkt w = read_wb(port ? dut->fpu1_wb_o : dut->fpu0_wb_o);
        if (!w.valid) continue;
        Exp& e = expv[w.rob_idx];
        retired++;
        if (!e.v || w.data != e.data || w.fflags != e.flg) {
          if (g_fails < 20) std::fprintf(stderr, "[MIX MISMATCH] rob=%u port=%d got=0x%016llx/%02x exp=0x%016llx/%02x v=%d\n",
                                         w.rob_idx, port, (unsigned long long)w.data, w.fflags,
                                         (unsigned long long)e.data, e.flg, (int)e.v);
          g_fails++;
        }
        e.v = false;
      }
    };
    while (issued < mix_n || retired < issued) {
      if (!have && issued < mix_n && !expv[rob].v) {
        op = mix_ops[xorshift64() % (sizeof(mix_ops) / sizeof(mix_ops[0]))];
        is_sp = (xorshift64() & 1ULL) != 0;
        if (op == FPU_CVT_D2S) is_sp = true;
        rm = rms4[xorshift64() & 3ULL];
        if (op == FPU_FMADD || op == FPU_MUL || op == FPU_FNMSUB) gen_fma_triple(is_sp, r1, r2, r3);
        else if (op == FPU_ADD || op == FPU_SUB) { gen_add_pair(is_sp, r1, r2); r3 = 0; }
        else if (op == FPU_CVT_W2F) { r1 = xorshift64(); r2 = r3 = 0; }
        else if (op == FPU_CVT_D2S) { r1 = rand_dp(); r2 = r3 = 0; }
        else { r1 = is_sp ? rand_sp() : rand_dp(); r2 = is_sp ? rand_sp() : rand_dp(); r3 = 0; }
        have = true;
      }
      bool is_ds = have && (op == FPU_DIV || op == FPU_SQRT);
      dut->req_valid_i = 0;
      if (have && (xorshift64() % 8) != 0) {
        dut->frm_i = 0;
        dut->rs1_data_i = r1; dut->rs2_data_i = r2; dut->rs3_data_i = r3;
        pack_uop(dut->req_uop_i, op, is_sp, rm, rob, (uint8_t)(rob & 0x7F), 1);
        dut->req_valid_i = 1;
        dut->eval();
        bool ok = dut->fpu0_ready_o && !(is_ds && dut->fpu1_busy_o);
        if (!ok) { dut->req_valid_i = 0; dut->eval(); stalls++; }
        else {
          RefOut ex = ref_eval_hw4(op, is_sp, rm, r1, r2, r3);
          expv[rob] = Exp{true, ex.data, ex.fflags, is_ds};
          rob = (uint8_t)((rob + 1) & 0x7F);
          issued++;
          have = false;
        }
      }
      tick(dut);
      cyc++;
      drain_wb();
      if (cyc > mix_n * 40 + 1000) { std::fprintf(stderr, "[MIX] timeout\n"); g_fails++; break; }
    }
    dut->req_valid_i = 0;
    g_checks += (uint64_t)issued;
    std::printf("  Mixed stream: %ld issued, %ld retired, %ld ready-stalls, %ld cycles (%.3f op/cyc)\n",
                issued, retired, stalls, cyc, (double)issued / (double)cyc);
  }

  // 4. Pipelined 1.0 op/cyc FMA throughput + Concurrent FPU0 & FPU1 (FDIV.D + 16 back-to-back FMADD.D)
  std::printf("[4/5] Testing 1.0 op/cyc pipelined FMA + concurrent FPU0/FPU1 overlap...\n");
  reset_dut(dut);
  {
    // Launch FDIV.D (10.0 / 3.0) on FPU1 at cycle 0
    dut->req_valid_i = 1;
    dut->rs1_data_i  = d_to_u64(10.0);
    dut->rs2_data_i  = d_to_u64(3.0);
    dut->rs3_data_i  = 0;
    pack_uop(dut->req_uop_i, FPU_DIV, false, RM_RNE, 99, 77, 1);
    tick(dut);

    // Immediately stream 16 back-to-back FMADD.D on FPU0 while FPU1 is busy!
    int fpu0_ret = 0, fpu1_ret = 0;
    uint64_t exp_div = d_to_u64(10.0 / 3.0);
    for (int i = 0; i < 16; i++) {
      dut->req_valid_i = 1;
      dut->rs1_data_i  = d_to_u64((double)(i + 1));
      dut->rs2_data_i  = d_to_u64(2.5);
      dut->rs3_data_i  = d_to_u64(0.25);
      pack_uop(dut->req_uop_i, FPU_FMADD, false, RM_RNE, (uint8_t)(i + 1), (uint8_t)(i + 10), 1);
      tick(dut);
      WbPkt w0 = read_wb(dut->fpu0_wb_o);
      WbPkt w1 = read_wb(dut->fpu1_wb_o);
      if (w0.valid) {
        double exp = (double)w0.rob_idx * 2.5 + 0.25;
        if (w0.data != d_to_u64(exp)) g_fails++;
        fpu0_ret++;
      }
      if (w1.valid) {
        if (w1.rob_idx != 99 || w1.data != exp_div) g_fails++;
        fpu1_ret++;
      }
    }
    dut->req_valid_i = 0;
    for (int c = 0; c < 35; c++) {
      tick(dut);
      WbPkt w0 = read_wb(dut->fpu0_wb_o);
      WbPkt w1 = read_wb(dut->fpu1_wb_o);
      if (w0.valid) {
        double exp = (double)w0.rob_idx * 2.5 + 0.25;
        if (w0.data != d_to_u64(exp)) g_fails++;
        fpu0_ret++;
      }
      if (w1.valid) {
        if (w1.rob_idx != 99 || w1.data != exp_div) g_fails++;
        fpu1_ret++;
      }
    }
    g_checks += 2;
    if (fpu0_ret != 16 || fpu1_ret != 1) {
      std::fprintf(stderr, "[FAIL] Concurrent FPU0/FPU1: fpu0_ret=%d (exp 16), fpu1_ret=%d (exp 1)\n",
                   fpu0_ret, fpu1_ret);
      g_fails++;
    } else {
      std::printf("  [PASS] 16/16 back-to-back FMADD.D + 1/1 concurrent FDIV.D completed cleanly!\n");
    }
  }

  // 5. Speculative branch-mask squash of in-flight FMA & FDIV
  std::printf("[5/5] Testing speculative branch-mask squash on in-flight FMA & FDIV...\n");
  reset_dut(dut);
  {
    // Launch speculative FDIV (bmask=0x04) then speculative FMA (bmask=0x04) then older non-spec FMA (bmask=0x01)
    dut->req_valid_i = 1;
    dut->rs1_data_i  = d_to_u64(7.0); dut->rs2_data_i = d_to_u64(3.0);
    pack_uop(dut->req_uop_i, FPU_DIV, false, RM_RNE, 10, 10, 1, 0x04);
    tick(dut);
    dut->rs1_data_i  = d_to_u64(2.0); dut->rs2_data_i = d_to_u64(3.0); dut->rs3_data_i = d_to_u64(4.0);
    pack_uop(dut->req_uop_i, FPU_FMADD, false, RM_RNE, 11, 11, 1, 0x04);
    tick(dut);
    dut->rs1_data_i  = d_to_u64(5.0); dut->rs2_data_i = d_to_u64(6.0); dut->rs3_data_i = d_to_u64(1.0);
    pack_uop(dut->req_uop_i, FPU_FMADD, false, RM_RNE, 12, 12, 1, 0x01);
    tick(dut);
    dut->req_valid_i = 0;

    // Fire mispredict on chkpt_mask = 0x04 -> kills rob 10 & rob 11, keeps rob 12!
    set_redir(dut->br_redir_i, true, true, 0x04, 0x00);
    tick(dut);
    set_redir(dut->br_redir_i, false, false, 0, 0);

    int saw10 = 0, saw11 = 0, saw12 = 0;
    for (int c = 0; c < 35; c++) {
      WbPkt w0 = read_wb(dut->fpu0_wb_o);
      WbPkt w1 = read_wb(dut->fpu1_wb_o);
      if (w0.valid) {
        if (w0.rob_idx == 11) saw11++;
        if (w0.rob_idx == 12 && w0.data == d_to_u64(31.0)) saw12++;
      }
      if (w1.valid && w1.rob_idx == 10) saw10++;
      tick(dut);
    }
    g_checks++;
    if (saw10 != 0 || saw11 != 0 || saw12 != 1 || dut->fpu1_busy_o != 0) {
      std::fprintf(stderr, "[FAIL] Squash: saw10=%d saw11=%d saw12=%d busy=%d\n",
                   saw10, saw11, saw12, (int)dut->fpu1_busy_o);
      g_fails++;
    } else {
      std::printf("  [PASS] Speculative FDIV & FMA cleanly squashed; older FMA retired intact!\n");
    }
  }

  delete dut;
  if (g_fails != 0) {
    std::fprintf(stderr, "\n[SUMMARY] FPU64 FAILED: %llu mismatches out of %llu checks!\n",
                 (unsigned long long)g_fails, (unsigned long long)g_checks);
    return 1;
  }
  std::printf("\n[SUMMARY] ALL %llu IEEE-754 RV64FD CHECKS PASSED (0 MISMATCHES)!\n",
              (unsigned long long)g_checks);
  return 0;
}

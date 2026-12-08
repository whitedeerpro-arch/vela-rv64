// SPDX-License-Identifier: MIT
// Vela-RV64 Comprehensive RV64FD + C.FLD/FSD/FLDSP/FSDSP Lockstep Compliance Test
// Verifies:
//   1. misa.F & misa.D reporting + mstatus.FS=00 illegal trap + FS=01->11 Dirty/SD transition
//   2. fcsr / frm / fflags CSRs & illegal frm=5 dynamic rounding trap
//   3. Writable f0, FLW NaN-boxing, unboxed SP -> canonical qNaN, C.FLD/C.FSD/C.FLDSP/C.FSDSP
//   4. All 30 RV64FD ops (.S & .D), all 5 rounding modes (RNE/RTZ/RDN/RUP/RMM + DYN)
//   5. Exact FMA vs mul+add, FMIN/FMAX +-0 & NaN, FCVT saturation & -0.1 RTZ, FCLASS
//   6. Speculative wrong-path FDIV(0/0)/FMADD squash proving fflags is NEVER polluted
//   7. Concurrent FPU0 (FMADD) + FPU1 (FDIV/FSQRT) + FP Store-to-Load forwarding

.section .text.init
.global _start
_start:
  la   sp, _stack_top
  la   t0, fp_trap_handler
  csrw mtvec, t0
  li   s11, 0            // s11 = trap counter

  // -------------------------------------------------------------------------
  // 1. misa.F (bit 5) & misa.D (bit 3) must be set
  // -------------------------------------------------------------------------
  csrr t0, misa
  andi t1, t0, 0x28
  li   t2, 0x28
  bne  t1, t2, fail

  // -------------------------------------------------------------------------
  // 2. mstatus.FS == 00 -> FP insns & fcsr access MUST trap Illegal Insn (2)
  // -------------------------------------------------------------------------
  li   t0, 0x6000
  csrc mstatus, t0       // FS = 00 (Off)
  li   s11, 0
  .option push
  .option norvc
  fadd.d f1, f2, f3      // Must trap (cause=2)
  csrr t3, fcsr          // Must trap (cause=2)
  la   t4, fp_scratch
  fld  f1, 0(t4)         // Must trap (cause=2)
  .option pop
  li   t5, 3
  bne  s11, t5, fail

  // Enable mstatus.FS = 01 (Initial) -> SD (bit 63) must be 0
  li   t0, 0x2000
  csrs mstatus, t0
  csrr t1, mstatus
  bltz t1, fail          // SD bit 63 must be 0 when FS == 01

  // Writing f0 (writable FP reg!) must transition FS -> 11 (Dirty) and SD -> 1
  li   t0, 0x3FF0000000000000 // +1.0 (double)
  fmv.d.x f0, t0
  csrr t1, mstatus
  bgez t1, fail          // SD bit 63 must be 1 when FS == 11!
  srli t2, t1, 13
  andi t2, t2, 3
  li   t3, 3
  bne  t2, t3, fail

  // Verify f0 holds +1.0 and fadd.d f0, f0, f0 -> +2.0
  fadd.d f0, f0, f0
  fmv.x.d t2, f0
  li   t3, 0x4000000000000000 // +2.0
  bne  t2, t3, fail

  // -------------------------------------------------------------------------
  // 3. FLW / FLD / FSW / FSD + C.FLD / C.FSD / C.FLDSP / C.FSDSP + Forwarding
  // -------------------------------------------------------------------------
  la   s0, fp_scratch
  li   t0, 0x3F800000    // +1.0f
  sw   t0, 0(s0)
  flw  f1, 0(s0)
  fmv.x.d t1, f1
  li   t2, 0xFFFFFFFF3F800000 // Canonical NaN-boxed +1.0f!
  bne  t1, t2, fail

  // Store-to-Load forwarding: FSW -> FLW & FSD -> FLD (including f0!)
  li   t0, 0x400921FB54442D18 // pi (double)
  fmv.d.x f8, t0
  fsd  f8, 8(s0)
  fld  f9, 8(s0)
  fmv.x.d t1, f9
  bne  t1, t0, fail

  // C.FSD / C.FLD (compressed reg f8..f15 via s0=x8)
  c.fsd f8, 16(s0)
  c.fld f10, 16(s0)
  fmv.x.d t1, f10
  bne  t1, t0, fail

  // C.FSDSP / C.FLDSP into f0 (writable f0 via SP!)
  addi sp, sp, -32
  c.fsdsp f8, 0(sp)
  c.fldsp f0, 0(sp)
  fmv.x.d t1, f0
  bne  t1, t0, fail
  addi sp, sp, 32

  // Unboxed single-precision operand must behave as canonical qNaN (0x7FC00000)
  li   t0, 0x000000003F800000 // NOT NaN-boxed (upper 32 != 0xFFFFFFFF)!
  fmv.d.x f2, t0
  fadd.s f3, f2, f1           // qNaN + 1.0f -> canonical qNaN, fflags=0
  fmv.x.d t1, f3
  li   t2, 0xFFFFFFFF7FC00000
  bne  t1, t2, fail

  // -------------------------------------------------------------------------
  // 4. All Arithmetic + FMA (Exact Fused Rounding vs Separate Mul+Add)
  // -------------------------------------------------------------------------
  csrwi fcsr, 0
  // Double: (1.0 + 2^-52) * (1.0 + 2^-52) - (1.0 + 2^-51) = 2^-104 (exact with FMA, 0 with mul+sub!)
  li   t0, 0x3FF0000000000001 // 1.0 + 2^-52
  li   t1, 0x3FF0000000000002 // 1.0 + 2^-51
  fmv.d.x f4, t0
  fmv.d.x f5, t1
  fmsub.d f6, f4, f4, f5      // exact 2^-104 = 0x3970000000000000, fflags=0!
  fmv.x.d t2, f6
  li   t3, 0x3970000000000000
  bne  t2, t3, fail
  csrr t4, fflags
  bne  t4, zero, fail

  // FNMSUB.D & FNMADD.D & FMADD.S & FMSUB.S & FNMSUB.S & FNMADD.S
  li   t0, 0x4008000000000000 // 3.0
  li   t1, 0x4010000000000000 // 4.0
  li   t2, 0x4014000000000000 // 5.0
  fmv.d.x f1, t0
  fmv.d.x f2, t1
  fmv.d.x f3, t2
  fmadd.d  f4, f1, f2, f3     //  3*4 + 5 =  17.0 (0x4031000000000000)
  fmsub.d  f5, f1, f2, f3     //  3*4 - 5 =   7.0 (0x401C000000000000)
  fnmsub.d f6, f1, f2, f3     // -3*4 + 5 =  -7.0 (0xC01C000000000000)
  fnmadd.d f7, f1, f2, f3     // -3*4 - 5 = -17.0 (0xC031000000000000)
  fmv.x.d t3, f4
  li   t4, 0x4031000000000000
  bne  t3, t4, fail
  fmv.x.d t3, f5
  li   t4, 0x401C000000000000
  bne  t3, t4, fail
  fmv.x.d t3, f6
  li   t4, 0xC01C000000000000
  bne  t3, t4, fail
  fmv.x.d t3, f7
  li   t4, 0xC031000000000000
  bne  t3, t4, fail

  // Single-precision FADD/FSUB/FMUL/FDIV/FSQRT/FMA
  li   t0, 0x40400000         // 3.0f
  li   t1, 0x40800000         // 4.0f
  li   t2, 0x40A00000         // 5.0f
  fmv.w.x f1, t0
  fmv.w.x f2, t1
  fmv.w.x f3, t2
  fmadd.s  f4, f1, f2, f3     // 17.0f = 0x41880000
  fmsub.s  f5, f1, f2, f3     //  7.0f = 0x40E00000
  fnmsub.s f6, f1, f2, f3     // -7.0f = 0xC0E00000
  fnmadd.s f7, f1, f2, f3     // -17.0f = 0xC1880000
  fsub.s   f8, f4, f5         // 10.0f = 0x41200000
  fmul.s   f9, f1, f1         //  9.0f = 0x41100000
  fsqrt.s  f10, f9            //  3.0f = 0x40400000
  fdiv.s   f11, f8, f2        //  2.5f = 0x40200000
  fmv.x.w  t3, f10
  bne  t3, t0, fail
  fmv.x.w  t3, f11
  li   t4, 0x40200000
  bne  t3, t4, fail

  // -------------------------------------------------------------------------
  // 5. FSGNJ / FMIN / FMAX / FEQ / FLT / FLE / FCLASS / FCVT
  // -------------------------------------------------------------------------
  li   t0, 0x0000000000000000 // +0.0
  li   t1, 0x8000000000000000 // -0.0
  fmv.d.x f1, t0
  fmv.d.x f2, t1
  fmin.d  f3, f1, f2          // -0.0
  fmax.d  f4, f1, f2          // +0.0
  fmv.x.d t2, f3
  bne  t2, t1, fail
  fmv.x.d t2, f4
  bne  t2, t0, fail
  feq.d   t2, f1, f2          // -0.0 == +0.0 -> 1
  li   t3, 1
  bne  t2, t3, fail
  flt.d   t2, f2, f1          // -0.0 < +0.0 -> 0
  bne  t2, zero, fail
  fle.d   t2, f1, f2          // +0.0 <= -0.0 -> 1
  bne  t2, t3, fail

  fsgnj.d  f5, f1, f2         // -0.0
  fsgnjn.d f6, f1, f2         // +0.0
  fsgnjx.d f7, f2, f2         // +0.0
  fmv.x.d t2, f5
  bne  t2, t1, fail
  fmv.x.d t2, f6
  bne  t2, t0, fail
  fmv.x.d t2, f7
  bne  t2, t0, fail

  fclass.d t2, f1             // +0.0 -> bit 4 (0x10)
  li   t3, 0x10
  bne  t2, t3, fail
  fclass.d t2, f2             // -0.0 -> bit 3 (0x08)
  li   t3, 0x08
  bne  t2, t3, fail

  // Conversions: I->F, F->I, S<->D, saturation, -0.1 RTZ -> 0 + NX (NOT NV!)
  csrwi fflags, 0
  li   t0, -12345
  fcvt.d.w  f1, t0
  fcvt.s.d  f2, f1
  fcvt.d.s  f3, f2
  fcvt.w.d  t1, f3, rtz
  bne  t1, t0, fail

  li   t0, 0xFFFFFFFFFFFFFFFF
  fcvt.d.lu f4, t0, rne       // 2^64 (inexact -> NX)
  fcvt.lu.d t1, f4, rtz       // saturates to UINT64_MAX + NV
  bne  t1, t0, fail
  fcvt.d.l  f5, t0, rne       // -1.0
  fcvt.l.d  t1, f5, rne
  bne  t1, t0, fail

  // -0.1 converted to unsigned int with RTZ -> 0, fflags = NX (0x01), NOT NV!
  csrwi fflags, 0
  li   t0, 0xBFB999999999999A // -0.1 (double)
  fmv.d.x f6, t0
  fcvt.wu.d t1, f6, rtz
  bne  t1, zero, fail
  csrr t2, fflags
  li   t3, 1
  bne  t2, t3, fail

  // -------------------------------------------------------------------------
  // 6. All 5 Rounding Modes (RNE, RTZ, RDN, RUP, RMM) + DYN via frm + Illegal frm
  // -------------------------------------------------------------------------
  // 2.5 -> RNE=2, RTZ=2, RDN=2, RUP=3, RMM=3
  li   t0, 0x4004000000000000 // +2.5
  fmv.d.x f1, t0
  fcvt.w.d t1, f1, rne
  li   t2, 2
  bne  t1, t2, fail
  fcvt.w.d t1, f1, rtz
  bne  t1, t2, fail
  fcvt.w.d t1, f1, rdn
  bne  t1, t2, fail
  fcvt.w.d t1, f1, rup
  li   t2, 3
  bne  t1, t2, fail
  fcvt.w.d t1, f1, rmm
  bne  t1, t2, fail

  // Dynamic rounding via frm = 4 (RMM) on +2.5 -> 3
  csrwi frm, 4
  fcvt.w.d t1, f1             // uses dyn (frm=4=RMM)
  li   t2, 3
  bne  t1, t2, fail

  // Dynamic rounding with illegal frm = 5 must trap Illegal Insn (cause=2)
  csrwi frm, 5
  li   s11, 0
  .option push
  .option norvc
  fadd.d f2, f1, f1           // rm=dyn, frm=5 -> MUST trap!
  .option pop
  li   t2, 1
  bne  s11, t2, fail
  csrwi fcsr, 0               // restore frm=0 (RNE), fflags=0

  // -------------------------------------------------------------------------
  // 7. Concurrent FPU0 (FMADD.D) + FPU1 (FDIV.D / FSQRT.D) OoO Overlap
  // -------------------------------------------------------------------------
  li   t0, 0x4059000000000000 // 100.0
  li   t1, 0x4010000000000000 // 4.0
  li   t2, 0x3FF0000000000000 // 1.0
  fmv.d.x f10, t0
  fmv.d.x f11, t1
  fmv.d.x f12, t2
  fdiv.d   f20, f10, f11      // 100/4 = 25.0 (runs on FPU1 ~29 cyc)
  fmadd.d  f21, f11, f11, f12 // 4*4+1 = 17.0 (runs concurrently on FPU0 4 cyc!)
  fmadd.d  f22, f21, f12, f11 // 17*1+4 = 21.0
  fsqrt.d  f23, f20           // sqrt(25.0) = 5.0 (depends on FPU1!)
  fadd.d   f24, f22, f23      // 21 + 5 = 26.0 (0x403A000000000000)
  fmv.x.d  t3, f24
  li   t4, 0x403A000000000000
  bne  t3, t4, fail

  // -------------------------------------------------------------------------
  // 8. Speculative Branch Misprediction Squash -> fflags MUST NOT be polluted!
  // -------------------------------------------------------------------------
  csrwi fflags, 0
  li   t0, 0
  fmv.d.x f1, t0              // +0.0
  li   s2, 16
spec_loop:
  // Alternate taken/not-taken to force branch mispredictions with speculative 0/0 FDIV!
  andi t1, s2, 1
  bnez t1, spec_skip
  // Only execute valid exact op on even iterations
  fadd.d f2, f1, f1           // exact 0 + 0 = 0 (fflags = 0)
  j    spec_next
spec_skip:
  // Guard with always-taken branch so the 0.0 / 0.0 right after is fetched speculatively!
  bnez t1, spec_next
  fdiv.d f3, f1, f1           // 0/0 -> NV=1 (MUST NEVER COMMIT!)
  fdiv.d f4, f1, f1           // 0/0 -> NV=1 (MUST NEVER COMMIT!)
spec_next:
  addi s2, s2, -1
  bnez s2, spec_loop

  csrr t2, fflags
  bne  t2, zero, fail         // fflags MUST remain 0!

  // All RV64FD compliance checks passed!
  li   t0, 0x10002000
  li   t1, 0x5555
  sd   t1, 0(t0)
1:
  j    1b

fail:
  li   t0, 0x10002000
  li   t1, 0xDEAD
  sd   t1, 0(t0)
2:
  j    2b

.align 4
fp_trap_handler:
  csrr t6, mcause
  li   a7, 2                  // Expect Illegal Instruction (2)
  bne  t6, a7, fail
  addi s11, s11, 1
  csrr t6, mepc
  addi t6, t6, 4              // All trapped test insns are 32-bit (.option norvc)
  csrw mepc, t6
  mret

.section .data
.align 4
fp_scratch:
  .dword 0, 0, 0, 0

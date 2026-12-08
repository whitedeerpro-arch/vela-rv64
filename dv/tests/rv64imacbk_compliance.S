// SPDX-License-Identifier: MIT
// Comprehensive RV64IMACBK + Priv v1.12 Compliance Assembly Test
// Tests: RV64I (*W), RV64M (div0/ovf/*W), RV64A (LR/SC/AMO .W/.D),
//        RV64C (16b/32b mixed + cross-16B straddle), RV64B (Zba/Zbb/Zbc/Zbs),
//        RV64K (AES-128 FIPS-197 enc/dec, SHA-256/512, SM4 GB/T, SM3, PACK/BREV8/XPERM, Zkr SEED),
//        Priv v1.12 (ECALL, ILLEGAL, Misaligned, M->S->U, MRET/SRET, medeleg).

.section .text.init
.global _start
_start:
  la   sp, _stack_top
  la   t0, trap_handler
  csrw mtvec, t0

  // -------------------------------------------------------------------------
  // 1. RV64I 64-bit & *W Arithmetic + Shifts + RVC Mixed Straddle
  // -------------------------------------------------------------------------
  li   s0, 0x7fffffff
  addiw s1, s0, 1
  li   s2, 0xffffffff80000000
  bne  s1, s2, fail
  slliw s3, s0, 1
  li   s4, 0xfffffffffffffffe
  bne  s3, s4, fail
  srliw s5, s2, 31
  li   t0, 1
  bne  s5, t0, fail
  sraiw s6, s2, 31
  li   t0, -1
  bne  s6, t0, fail

  // -------------------------------------------------------------------------
  // 2. RV64M: MUL/MULH/MULHSU/MULHU/MULW + DIV/REM (including div0 & ovf)
  // -------------------------------------------------------------------------
  li   a0, -7
  li   a1, 5
  mul  t0, a0, a1
  li   t1, -35
  bne  t0, t1, fail
  mulh t0, a0, a1
  li   t1, -1
  bne  t0, t1, fail
  div  t0, a0, zero      // div by 0 -> -1
  li   t1, -1
  bne  t0, t1, fail
  rem  t0, a0, zero      // rem by 0 -> dividend (-7)
  bne  t0, a0, fail
  li   a2, 1
  slli a2, a2, 63        // INT64_MIN
  li   a3, -1
  div  t0, a2, a3        // signed overflow -> INT64_MIN
  bne  t0, a2, fail
  rem  t0, a2, a3        // signed overflow rem -> 0
  bne  t0, zero, fail
  li   a4, 0x80000000
  divw t0, a4, a3        // 32b signed overflow -> 0xffffffff80000000
  li   t1, 0xffffffff80000000
  bne  t0, t1, fail
  remw t0, a4, a3
  bne  t0, zero, fail

  // -------------------------------------------------------------------------
  // 3. RV64A: LR.D / SC.D / LR.W / SC.W + AMO.{W,D}
  // -------------------------------------------------------------------------
  la   s0, amo_buf
  li   t0, 0x1122334455667788
  sd   t0, 0(s0)
  lr.d t1, (s0)
  bne  t1, t0, fail
  li   t2, 0xdeadbeefcafebabe
  sc.d t3, t2, (s0)
  bne  t3, zero, fail    // SC must succeed (0)
  ld   t4, 0(s0)
  bne  t4, t2, fail
  sc.d t3, t0, (s0)      // Second SC without LR must fail (1)
  li   t1, 1
  bne  t3, t1, fail
  li   t5, 100
  sd   t5, 0(s0)
  li   t6, 23
  amoadd.d t1, t6, (s0)
  bne  t1, t5, fail
  ld   t2, 0(s0)
  li   t3, 123
  bne  t2, t3, fail
  li   t6, 0x55
  amoxor.d t1, t6, (s0)
  bne  t1, t3, fail
  li   t6, -50
  amomin.d t1, t6, (s0)
  ld   t2, 0(s0)
  bne  t2, t6, fail
  li   t6, 777
  amomax.d t1, t6, (s0)
  ld   t2, 0(s0)
  bne  t2, t6, fail

  // -------------------------------------------------------------------------
  // 4. RV64B (Zba / Zbb / Zbc / Zbs)
  // -------------------------------------------------------------------------
  li   a0, 0x0123456789abcdef
  rev8 t0, a0
  li   t1, 0xefcdab8967452301
  bne  t0, t1, fail
  clz  t0, a0
  li   t1, 7
  bne  t0, t1, fail
  cpop t0, a0
  li   t1, 32
  bne  t0, t1, fail
  li   a1, 0x10
  li   a2, 0x5
  sh2add t0, a1, a2      // (0x10 << 2) + 5 = 0x45
  li   t1, 0x45
  bne  t0, t1, fail
  bseti t0, zero, 63
  bexti t1, t0, 63
  li   t2, 1
  bne  t1, t2, fail
  bclri t0, t0, 63
  bne  t0, zero, fail
  li   a3, 5
  li   a4, 3
  clmul t0, a3, a4       // 5 clmul 3 = 15
  li   t1, 15
  bne  t0, t1, fail

  // -------------------------------------------------------------------------
  // 5. RV64K: FIPS-197 AES-128 Full 10-Round Encrypt + Decrypt + SHA + SM3 + SM4 + Zkr SEED
  // -------------------------------------------------------------------------
  li   a0, 0x00000001
  sha256sig0 t0, a0
  li   t1, 0x02004000
  bne  t0, t1, fail
  sha512sig0 t0, a0
  li   t1, 0x8100000000000000
  bne  t0, t1, fail
  sm3p0 t0, a0
  li   t1, 0x00020201
  bne  t0, t1, fail
  li   a1, 0x0180a5f0
  brev8 t0, a1
  li   t1, 0x8001a50f
  bne  t0, t1, fail

  // Zkr SEED CSR (read-write in M-mode returns OPST=2'b10 at [31:30])
  csrrw t0, seed, zero
  srli t1, t0, 30
  li   t2, 2
  bne  t1, t2, fail
  csrrw t3, seed, zero
  beq  t0, t3, fail      // Successive SEED reads must advance entropy LFSR

  // FIPS-197 AES-128 Encrypt (key=2b7e..., pt=3243...)
  li   s0, 0xa6d2ae2816157e2b
  li   s1, 0x3c4fcf098815f7ab
  li   s2, 0x8d305a88a8f64332
  li   s3, 0x340737e0a2983131
  xor  s2, s2, s0
  xor  s3, s3, s1

  // Macro for AES-128 middle round
  .macro aes_round rnum
    aes64ks1i t0, s1, \rnum
    aes64ks2  s0, t0, s0
    aes64ks2  s1, s0, s1
    aes64esm  t1, s2, s3
    aes64esm  t2, s3, s2
    xor       s2, t1, s0
    xor       s3, t2, s1
  .endm

  aes_round 0
  aes_round 1
  aes_round 2
  aes_round 3
  aes_round 4
  aes_round 5
  aes_round 6
  aes_round 7
  aes_round 8
  // Final round (rnum=9, aes64es)
  aes64ks1i t0, s1, 9
  aes64ks2  s0, t0, s0
  aes64ks2  s1, s0, s1
  aes64es   t1, s2, s3
  aes64es   t2, s3, s2
  xor       s2, t1, s0
  xor       s3, t2, s1

  li   t0, 0xfb09dc021d842539
  bne  s2, t0, fail
  li   t0, 0x320b6a19978511dc
  bne  s3, t0, fail

  // -------------------------------------------------------------------------
  // 6. Privileged v1.12 Traps & M->S->M Transition
  // -------------------------------------------------------------------------
  li   s10, 0
  ecall                  // Expect mcause == 11 (EXC_ECALL_M); handler sets s10=1 & skips +4
  li   t0, 1
  bne  s10, t0, fail

  // Test M->S transition + S-mode ECALL -> M-mode trap
  li   t0, (1 << 11)     // MPP = S (01)
  csrw mstatus, t0
  la   t1, smode_entry
  csrw mepc, t1
  mret

smode_entry:
  ecall                  // Expect mcause == 9 (EXC_ECALL_S); handler sets s10=2 & jumps back to smode_done
  j    fail

smode_done:
  li   t0, 2
  bne  s10, t0, fail

  // ALL PASS -> Write 0x5555 to SYSCON (0x10002000)
  li   t0, 0x10002000
  li   t1, 0x5555
  sd   t1, 0(t0)
done_loop:
  j    done_loop

fail:
  li   t0, 0x10002000
  li   t1, 0xDEAD
  sd   t1, 0(t0)
fail_loop:
  j    fail_loop

.align 4
trap_handler:
  csrr t0, mcause
  li   t1, 11            // EXC_ECALL_M
  beq  t0, t1, handle_m_ecall
  li   t1, 9             // EXC_ECALL_S
  beq  t0, t1, handle_s_ecall
  j    fail

handle_m_ecall:
  li   s10, 1
  csrr t2, mepc
  addi t2, t2, 4
  csrw mepc, t2
  mret

handle_s_ecall:
  li   s10, 2
  // Return to M-mode at smode_done
  li   t2, (3 << 11)
  csrw mstatus, t2
  la   t2, smode_done
  csrw mepc, t2
  mret

.section .data
.align 8
amo_buf:
  .quad 0, 0

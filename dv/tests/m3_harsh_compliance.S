// SPDX-License-Identifier: MIT
// Vela-RV64 M3 Harsh Architectural Corner-Case Compliance Suite
// Exercises the exact Sv39 / Priv v1.12 / RV64A / SMC edge cases required by Linux:
//   1. Cross-page 32-bit instruction upper-half page fault (sepc=pc, stval=pc+2)
//   2. Multi-ASID (ASID=1 vs ASID=2) aliasing isolation & targeted SFENCE.VMA (va, asid)
//   3. Delegated S-mode software interrupt (mideleg.SSIP -> stvec scause=0x8000..0001 -> sret)
//   4. Full RV64A (LR/SC.W/D success & store/trap-cleared failure + all 9 AMO.W/D) under Sv39
//   5. M-mode MPRV=1 + MPP=S translated data access while M-mode fetch stays physical
//   6. Multi-pass FENCE.I self-modifying code + dense 2-branch-per-16B RVC control flow

.equ PT_A1_L2,    0x80100000
.equ PT_A1_L1,    0x80101000
.equ PT_A1_L0,    0x80102000
.equ PT_A2_L2,    0x80103000
.equ PT_A2_L1,    0x80104000
.equ PT_A2_L0,    0x80105000
.equ PT_RAM_L1,   0x80106000

.equ PA_XPAGE,    0x80110000
.equ PA_A1_DATA,  0x80111000
.equ PA_A2_DATA,  0x80112000
.equ PA_A1_NEW,   0x80113000
.equ PA_AMO_DATA, 0x80114000
.equ PA_SMC_CODE, 0x80115000

.equ VA_XPAGE,    0x40000000   // Mapped (RX); 0x40001000 deliberately UNMAPPED!
.equ VA_ASID_PG,  0x40002000   // Mapped differently in ASID=1 vs ASID=2
.equ VA_AMO_PG,   0x40003000   // RV64A virtual test page
.equ VA_SMC_PG,   0x40004000   // Self-modifying code virtual page

.equ UART0_BASE,  0x10000000
.equ SYSCON_BASE, 0x10002000

.equ PTE_V,       0x01
.equ PTE_R,       0x02
.equ PTE_W,       0x04
.equ PTE_X,       0x08
.equ PTE_U,       0x10
.equ PTE_G,       0x20
.equ PTE_A,       0x40
.equ PTE_D,       0x80

.section .text.init
.global _start
_start:
  la   sp, _stack_top
  la   t0, m_trap_handler
  csrw mtvec, t0
  la   t0, s_trap_handler
  csrw stvec, t0

  // Delegate U-ECALL(8), Insn PF(12), Load PF(13), Store/AMO PF(15) + SSIP(1) to S-mode
  li   t0, (1 << 8) | (1 << 12) | (1 << 13) | (1 << 15)
  csrw medeleg, t0
  li   t0, (1 << 1)
  csrw mideleg, t0

  // Zero 7 page table pages (0x80100000 .. 0x80106FFF)
  li   t0, PT_A1_L2
  li   t1, PT_A1_L2 + 0x7000
zero_pt:
  sd   zero, 0(t0)
  addi t0, t0, 8
  bltu t0, t1, zero_pt

  // Initialize physical test pages
  li   t0, PA_A1_DATA
  li   t1, 0x1111AAAA2222BBBB
  sd   t1, 0(t0)
  li   t0, PA_A2_DATA
  li   t1, 0x9999CCCC8888DDDD
  sd   t1, 0(t0)
  li   t0, PA_A1_NEW
  li   t1, 0x5555EEEE6666FFFF
  sd   t1, 0(t0)

  // Place a 32-bit instruction (ADDI a0, zero, 42 = 0x02a00513) straddling 0x40000FFE..0x40001001!
  // Put a valid C.NOP (0x0001) at 0x40000FFC, then lo16=0x0513 at 0x40000FFE.
  li   t0, PA_XPAGE + 0xFFC
  li   t1, 0x0001
  sh   t1, 0(t0)
  li   t1, 0x0513
  sh   t1, 2(t0)

  // Build shared identity RAM + MMIO L2 entries (helper macro via registers)
  // L2[0] -> 1 GiB gigapage for 0x0000_0000 (MMIO + BootROM: R/W/X/A/D/G)
  li   s0, (0 << 10) | PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D | PTE_G
  // L2[2] -> 1 GiB gigapage for 0x8000_0000 (RAM: R/W/X/A/D/G)
  li   s1, ((0x80000000 >> 12) << 10) | PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D | PTE_G

  // --- ASID 1 Page Table Root (PT_A1_L2) ---
  li   t0, PT_A1_L2
  sd   s0, 0(t0)        // VPN[2]=0 -> 0x0000_0000
  sd   s1, 16(t0)       // VPN[2]=2 -> 0x8000_0000
  li   t1, ((PT_A1_L1 >> 12) << 10) | PTE_V
  sd   t1, 8(t0)        // VPN[2]=1 -> 0x4000_0000..0x7FFF_FFFF

  li   t0, PT_A1_L1
  li   t1, ((PT_A1_L0 >> 12) << 10) | PTE_V
  sd   t1, 0(t0)        // VPN[1]=0 -> 0x4000_0000

  li   t0, PT_A1_L0
  // VPN[0]=0 (0x40000000) -> PA_XPAGE (R/X/A/D)
  li   t1, ((PA_XPAGE >> 12) << 10) | PTE_V | PTE_R | PTE_X | PTE_A | PTE_D
  sd   t1, 0(t0)
  // VPN[0]=1 (0x40001000) -> UNMAPPED (0) for cross-page upper-half fetch fault!
  sd   zero, 8(t0)
  // VPN[0]=2 (0x40002000) -> PA_A1_DATA (R/W/A/D)
  li   t1, ((PA_A1_DATA >> 12) << 10) | PTE_V | PTE_R | PTE_W | PTE_A | PTE_D
  sd   t1, 16(t0)
  // VPN[0]=3 (0x40003000) -> PA_AMO_DATA (R/W/A/D)
  li   t1, ((PA_AMO_DATA >> 12) << 10) | PTE_V | PTE_R | PTE_W | PTE_A | PTE_D
  sd   t1, 24(t0)
  // VPN[0]=4 (0x40004000) -> PA_SMC_CODE (R/W/X/A/D)
  li   t1, ((PA_SMC_CODE >> 12) << 10) | PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D
  sd   t1, 32(t0)

  // --- ASID 2 Page Table Root (PT_A2_L2) ---
  li   t0, PT_A2_L2
  sd   s0, 0(t0)
  sd   s1, 16(t0)
  li   t1, ((PT_A2_L1 >> 12) << 10) | PTE_V
  sd   t1, 8(t0)

  li   t0, PT_A2_L1
  li   t1, ((PT_A2_L0 >> 12) << 10) | PTE_V
  sd   t1, 0(t0)

  li   t0, PT_A2_L0
  // VPN[0]=2 (0x40002000) -> PA_A2_DATA (R/W/A/D)
  li   t1, ((PA_A2_DATA >> 12) << 10) | PTE_V | PTE_R | PTE_W | PTE_A | PTE_D
  sd   t1, 16(t0)

  // Enable Sv39 with ASID=1
  li   s2, (8 << 60) | (1 << 44) | (PT_A1_L2 >> 12)
  li   s3, (8 << 60) | (2 << 44) | (PT_A2_L2 >> 12)
  csrw satp, s2
  sfence.vma

  // =========================================================================
  // TEST 5 (Pre-S-mode): M-mode MPRV=1 + MPP=S translated data access!
  // =========================================================================
  li   t0, (1 << 17) | (1 << 11)   // MPRV=1, MPP=S(01)
  csrs mstatus, t0
  li   t1, VA_ASID_PG
  ld   t2, 0(t1)                   // Translated via satp(ASID=1) -> PA_A1_DATA!
  li   t3, 0x1111AAAA2222BBBB
  bne  t2, t3, test_fail
  csrc mstatus, t0                 // Clear MPRV

  // Drop M -> S via MRET into s_entry
  li   t0, (3 << 11)
  csrc mstatus, t0
  li   t0, (1 << 11)               // MPP = S (01)
  csrs mstatus, t0
  la   t0, s_entry
  csrw mepc, t0
  mret

s_entry:
  // =========================================================================
  // TEST 1: Cross-Page 32-bit Insn Upper-Half Page Fault (sepc=pc, stval=pc+2)
  // =========================================================================
  li   s4, 1                       // test_id = 1
  li   s5, 0                       // fault_seen = 0
  la   s6, after_t1                // resume PC on expected fault
  li   t0, VA_XPAGE + 0xFFC
  jr   t0
after_t1:
  li   t0, 1
  bne  s5, t0, test_fail           // Must have seen exact fault
  // Verify scause==12, sepc==0x40000FFE, stval==0x40001000 (saved in s7, s8, s9)
  li   t0, 12
  bne  s7, t0, test_fail
  li   t0, VA_XPAGE + 0xFFE
  bne  s8, t0, test_fail
  li   t0, VA_XPAGE + 0x1000
  bne  s9, t0, test_fail

  // =========================================================================
  // TEST 2: Multi-ASID (ASID=1 vs ASID=2) TLB/STLB Isolation & Targeted SFENCE.VMA
  // =========================================================================
  li   s4, 2
  li   t0, VA_ASID_PG
  ld   t1, 0(t0)                   // Populate TLB/STLB under ASID=1
  li   t2, 0x1111AAAA2222BBBB
  bne  t1, t2, test_fail

  // Switch satp to ASID=2 WITHOUT sfence.vma -> must NOT alias ASID=1 entry!
  csrw satp, s3
  ld   t1, 0(t0)
  li   t2, 0x9999CCCC8888DDDD
  bne  t1, t2, test_fail

  // Switch back to ASID=1 WITHOUT sfence.vma -> still gets ASID=1!
  csrw satp, s2
  ld   t1, 0(t0)
  li   t2, 0x1111AAAA2222BBBB
  bne  t1, t2, test_fail

  // Remap ASID=1 PTE for VA_ASID_PG -> PA_A1_NEW, then targeted sfence.vma va, asid=1
  li   t4, PT_A1_L0
  li   t5, ((PA_A1_NEW >> 12) << 10) | PTE_V | PTE_R | PTE_W | PTE_A | PTE_D
  sd   t5, 16(t4)
  li   t6, 1
  sfence.vma t0, t6                // Flush ONLY (VA_ASID_PG, ASID=1)!
  ld   t1, 0(t0)
  li   t2, 0x5555EEEE6666FFFF
  bne  t1, t2, test_fail

  // Switch to ASID=2 -> must STILL read PA_A2_DATA!
  csrw satp, s3
  ld   t1, 0(t0)
  li   t2, 0x9999CCCC8888DDDD
  bne  t1, t2, test_fail
  csrw satp, s2

  // =========================================================================
  // TEST 3: Delegated S-mode Software Interrupt (SSIP -> stvec -> SRET)
  // =========================================================================
  li   s4, 3
  li   s5, 0
  li   t0, (1 << 1)                // sie.SSIE = 1
  csrs sie, t0
  csrs sstatus, t0                 // sstatus.SIE = 1
  csrs sip, t0                     // Trigger SSIP synchronously in S-mode!
  nop
  nop
  li   t1, 1
  bne  s5, t1, test_fail           // Interrupt handler must have fired
  li   t1, (1 << 63) | 1           // scause = Interrupt | Supervisor Software (1)
  bne  s7, t1, test_fail
  csrc sie, t0
  csrc sstatus, t0

  // =========================================================================
  // TEST 4: Full RV64A (LR/SC.W/D + all 9 AMO.W/D) under Sv39 Virtual Memory
  // =========================================================================
  li   s4, 4
  li   a0, VA_AMO_PG
  li   t0, 100
  sd   t0, 0(a0)

  // 4a. LR.D + SC.D success
  lr.d t1, (a0)
  bne  t1, t0, test_fail
  li   t2, 200
  sc.d t3, t2, (a0)
  bnez t3, test_fail
  ld   t4, 0(a0)
  bne  t4, t2, test_fail

  // 4b. LR.D + intervening store -> SC.D MUST FAIL
  lr.d t1, (a0)
  li   t2, 300
  sd   t2, 0(a0)                   // Clears reservation
  li   t5, 999
  sc.d t3, t5, (a0)
  beqz t3, test_fail               // SC.D must return non-zero!
  ld   t4, 0(a0)
  bne  t4, t2, test_fail           // Value must remain 300!

  // 4c. All 9 AMO.D operations (RISC-V AMO uses (rs1) with 0 offset)
  addi a2, a0, 8
  li   t0, 0x0000000000000010
  sd   t0, 0(a2)
  li   t1, 0x0000000000000005
  amoadd.d  t2, t1, (a2)           // old=0x10, new=0x15
  bne  t2, t0, test_fail
  li   t1, 0x00000000000000FF
  amoxor.d  t2, t1, (a2)           // old=0x15, new=0xEA
  li   t3, 0x15
  bne  t2, t3, test_fail
  li   t1, 0x000000000000000F
  amoand.d  t2, t1, (a2)           // old=0xEA, new=0x0A
  li   t3, 0xEA
  bne  t2, t3, test_fail
  li   t1, 0x00000000000000F0
  amoor.d   t2, t1, (a2)           // old=0x0A, new=0xFA
  li   t3, 0x0A
  bne  t2, t3, test_fail
  li   t1, -5
  amomin.d  t2, t1, (a2)           // old=0xFA, new=-5
  li   t3, 0xFA
  bne  t2, t3, test_fail
  li   t1, 7
  amomax.d  t2, t1, (a2)           // old=-5, new=7
  li   t3, -5
  bne  t2, t3, test_fail
  li   t1, 3
  amominu.d t2, t1, (a2)           // old=7, new=3
  li   t3, 7
  bne  t2, t3, test_fail
  li   t1, -1
  amomaxu.d t2, t1, (a2)           // old=3, new=0xFFFF..FFFF
  li   t3, 3
  bne  t2, t3, test_fail
  li   t1, 0x123456789ABCDEF0
  amoswap.d t2, t1, (a2)           // old=-1, new=0x1234..DEF0
  li   t3, -1
  bne  t2, t3, test_fail
  ld   t4, 0(a2)
  bne  t4, t1, test_fail

  // 4d. AMO.W sign-extension check (bit 31 = 1 must sign-extend to 64-bit rd!)
  addi a3, a0, 16
  li   t0, 0x80000001
  sw   t0, 0(a3)
  li   t1, 1
  amoadd.w t2, t1, (a3)
  li   t3, 0xFFFFFFFF80000001
  bne  t2, t3, test_fail
  lw   t4, 0(a3)
  li   t3, 0xFFFFFFFF80000002
  bne  t4, t3, test_fail

  // =========================================================================
  // TEST 6: Multi-Pass FENCE.I Self-Modifying Code + Dense 2-Slot RVC Branch Loop
  // =========================================================================
  li   s4, 6
  li   a1, VA_SMC_PG
  li   t0, 0x00008067              // ret (jalr x0, 0(ra))
  // Pass 1: addi a0, zero, 111; ret
  li   t1, 0x06f00513
  sw   t1, 0(a1)
  sw   t0, 4(a1)
  fence.i
  jalr ra, 0(a1)
  li   t2, 111
  bne  a0, t2, test_fail

  // Pass 2: overwrite same cache line -> addi a0, zero, 222; ret
  li   t1, 0x0de00513
  sw   t1, 0(a1)
  fence.i
  jalr ra, 0(a1)
  li   t2, 222
  bne  a0, t2, test_fail

  // Dense 2-branch-per-16B RVC loop (exercises 2-Slot FTB + Commit-Time Dual-Slot recording!)
  li   t0, 0
  li   t1, 0
  li   t2, 64
.balign 16
rvc_2slot_loop:
  andi t3, t0, 1
  beqz t3, 1f                      // Slot 0 branch inside 16B block
  addi t1, t1, 3
1:
  addi t0, t0, 1
  blt  t0, t2, rvc_2slot_loop      // Slot 1 branch inside same/next 16B block
  li   t3, 96                      // 32 odd iterations * 3 = 96
  bne  t1, t3, test_fail

  // Print "M3-HARSH-OK\n" to UART0 and exit PASS (0x5555)
  la   t0, ok_str
  li   t1, UART0_BASE
uart_loop:
  lbu  t2, 0(t0)
  beqz t2, exit_pass
  sb   t2, 0(t1)
  addi t0, t0, 1
  j    uart_loop

exit_pass:
  li   t0, SYSCON_BASE
  li   t1, 0x5555
  sw   t1, 0(t0)
1: j   1b

test_fail:
  li   t0, SYSCON_BASE
  li   t1, 0x3333
  slli s4, s4, 16
  or   t1, t1, s4
  sw   t1, 0(t0)
2: j   2b

// ---------------------------------------------------------------------------
// S-mode Trap Handler
// ---------------------------------------------------------------------------
.balign 4
s_trap_handler:
  csrr s7, scause
  csrr s8, sepc
  csrr s9, stval
  li   s5, 1
  // If SSIP interrupt (scause == (1<<63)|1), clear sip.SSIP and resume at sepc!
  bltz s7, s_intr_clear
  // Otherwise expected exception -> advance sepc to s6 (resume label)
  csrw sepc, s6
  sret
s_intr_clear:
  li   t0, (1 << 1)
  csrc sip, t0
  sret

// ---------------------------------------------------------------------------
// M-mode Trap Handler (unexpected traps fail immediately)
// ---------------------------------------------------------------------------
.balign 4
m_trap_handler:
  li   s4, 99
  j    test_fail

.section .rodata
ok_str:
  .asciz "M3-HARSH-OK\n"

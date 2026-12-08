// SPDX-License-Identifier: MIT
// Vela-RV64 M2 Sv39 3-Level Virtual Memory + M->S->U Privilege + SoC Test
// Exercises:
//   1. Sv39 3-level page table construction (1 GiB gigapage, 2 MiB superpage, 4 KiB pages)
//   2. satp (MODE=8, ASID=1) + SFENCE.VMA + M->S drop via MRET
//   3. 4 KiB virtual alias translation (0x4000_0000 -> 0x8011_0000)
//   4. 2 MiB superpage translation (0x4020_0000 -> 0x8040_0000, tested across offsets)
//   5. Read-only page (W=0) & Dirty=0 page (W=1, D=0) store page faults (scause=15)
//   6. SUM=0 load page fault (scause=13) vs SUM=1 access to U-mode page (0x4000_1000)
//   7. S->U drop via SRET, U-mode execution & data access on U-page, U-ECALL -> stvec (scause=8)
//   8. MXR=0 load page fault (scause=13) vs MXR=1 read of X-only page (0x4000_2000)
//   9. Non-canonical VA (0x0000_0040_0000_0000) load page fault delegated to stvec via medeleg
//  10. SFENCE.VMA dynamic remap of 0x4000_0000 -> 0x8011_1000
//  11. FENCE.I self-modifying code
//  12. UART0 ("M2-OK\n") + SYSCON exit (0x5555)

.equ PT_L2,       0x80100000
.equ PT_L1_VA40,  0x80101000
.equ PT_L0_VA40,  0x80102000
.equ PT_L1_RAM,   0x80103000

.equ PA_DATA_A,   0x80110000
.equ PA_DATA_B,   0x80111000
.equ PA_UPAGE,    0x80112000
.equ PA_XONLY,    0x80113000
.equ PA_RO_D0,    0x80114000
.equ PA_RW_D0,    0x80115000
.equ PA_SUPER2M,  0x80400000

.equ VA_ALIAS_4K, 0x40000000
.equ VA_UPAGE,    0x40001000
.equ VA_XONLY,    0x40002000
.equ VA_RO_D0,    0x40003000
.equ VA_RW_D0,    0x40004000
.equ VA_SUPER2M,  0x40200000

.equ UART0_BASE,  0x10000000
.equ SYSCON_BASE, 0x10002000

// PTE flag masks: D(7) A(6) G(5) U(4) X(3) W(2) R(1) V(0)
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

  // Delegate U-ECALL(8), Insn PF(12), Load PF(13), Store/AMO PF(15) to S-mode
  li   t0, (1 << 8) | (1 << 12) | (1 << 13) | (1 << 15)
  csrw medeleg, t0

  // -------------------------------------------------------------------------
  // 1. Zero 4 page table pages (0x80100000 .. 0x80103FFF)
  // -------------------------------------------------------------------------
  li   t0, PT_L2
  li   t1, PT_L2 + 0x4000
zero_pt_loop:
  sd   zero, 0(t0)
  addi t0, t0, 8
  bltu t0, t1, zero_pt_loop

  // -------------------------------------------------------------------------
  // 2. Initialize physical test pages with deterministic sentinels
  // -------------------------------------------------------------------------
  li   t0, PA_DATA_A
  li   t1, 0x1111222233334444
  sd   t1, 0(t0)

  li   t0, PA_DATA_B
  li   t1, 0xAAAABBBBCCCCDDDD
  sd   t1, 0(t0)

  // Copy 16-byte U-mode code snippet to PA_UPAGE + 0x000
  la   t0, umode_code_src
  li   t1, PA_UPAGE
  ld   t2, 0(t0)
  sd   t2, 0(t1)
  ld   t2, 8(t0)
  sd   t2, 8(t1)
  // Sentinel in PA_UPAGE + 0x100
  li   t2, 0x123456789ABCDEF0
  sd   t2, 0x100(t1)
  sd   zero, 0x108(t1)

  // Sentinel in X-only page (PA_XONLY)
  li   t0, PA_XONLY
  li   t1, 0xCAFEBABE0055AAFF
  sd   t1, 0(t0)

  // Sentinels in RO (D=0) and RW (D=0) pages
  li   t0, PA_RO_D0
  li   t1, 0x0F0E0D0C0B0A0908
  sd   t1, 0(t0)

  li   t0, PA_RW_D0
  li   t1, 0x8090A0B0C0D0E0F0
  sd   t1, 0(t0)

  // Sentinels in 2 MiB superpage physical backing (PA_SUPER2M = 0x80400000)
  li   t0, PA_SUPER2M
  li   t1, 0x5A5A12345A5A5678
  sd   t1, 0(t0)
  li   t2, 0x00123400
  add  t0, t0, t2
  li   t1, 0xDEADBEEF13572468
  sd   t1, 0(t0)
  sd   zero, 8(t0)

  // -------------------------------------------------------------------------
  // 3. Build Sv39 Page Tables
  // -------------------------------------------------------------------------
  // PT_L2[0] (VA 0x0000_0000..0x3FFF_FFFF): 1 GiB identity gigapage for MMIO/UART/SYSCON
  // PTE = (ppn=0 << 10) | D|A|W|R|V = 0xCF
  li   t0, PT_L2
  li   t1, (PTE_D | PTE_A | PTE_W | PTE_R | PTE_V)
  sd   t1, 0(t0)

  // PT_L2[1] (VA 0x4000_0000..0x7FFF_FFFF): non-leaf pointer -> PT_L1_VA40
  li   t1, (PT_L1_VA40 >> 12)
  slli t1, t1, 10
  ori  t1, t1, PTE_V
  sd   t1, 8(t0)

  // PT_L2[2] (VA 0x8000_0000..0xBFFF_FFFF): non-leaf pointer -> PT_L1_RAM
  li   t1, (PT_L1_RAM >> 12)
  slli t1, t1, 10
  ori  t1, t1, PTE_V
  sd   t1, 16(t0)

  // PT_L1_RAM[0] (VA 0x8000_0000..0x801F_FFFF): 2 MiB identity RWX superpage (code/stack/PTs)
  li   t0, PT_L1_RAM
  li   t1, (0x80000000 >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_D | PTE_A | PTE_X | PTE_W | PTE_R | PTE_V)
  sd   t1, 0(t0)

  // PT_L1_RAM[2] (VA 0x8040_0000..0x805F_FFFF): 2 MiB identity RW superpage (superpage backing)
  li   t1, (PA_SUPER2M >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_D | PTE_A | PTE_W | PTE_R | PTE_V)
  sd   t1, 16(t0)

  // PT_L1_VA40[0] (VA 0x4000_0000..0x401F_FFFF): non-leaf pointer -> PT_L0_VA40
  li   t0, PT_L1_VA40
  li   t1, (PT_L0_VA40 >> 12)
  slli t1, t1, 10
  ori  t1, t1, PTE_V
  sd   t1, 0(t0)

  // PT_L1_VA40[1] (VA 0x4020_0000..0x403F_FFFF): 2 MiB superpage alias -> PA_SUPER2M
  li   t1, (PA_SUPER2M >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_D | PTE_A | PTE_W | PTE_R | PTE_V)
  sd   t1, 8(t0)

  // PT_L0_VA40 entries (4 KiB leaves):
  li   t0, PT_L0_VA40

  // [0] VA_ALIAS_4K (0x4000_0000) -> PA_DATA_A, RW+A+D
  li   t1, (PA_DATA_A >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_D | PTE_A | PTE_W | PTE_R | PTE_V)
  sd   t1, 0(t0)

  // [1] VA_UPAGE (0x4000_1000) -> PA_UPAGE, RWX+U+A+D
  li   t1, (PA_UPAGE >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_D | PTE_A | PTE_U | PTE_X | PTE_W | PTE_R | PTE_V)
  sd   t1, 8(t0)

  // [2] VA_XONLY (0x4000_2000) -> PA_XONLY, X+A (R=0, W=0)
  li   t1, (PA_XONLY >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_A | PTE_X | PTE_V)
  sd   t1, 16(t0)

  // [3] VA_RO_D0 (0x4000_3000) -> PA_RO_D0, R+A (W=0, D=0)
  li   t1, (PA_RO_D0 >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_A | PTE_R | PTE_V)
  sd   t1, 24(t0)

  // [4] VA_RW_D0 (0x4000_4000) -> PA_RW_D0, R+W+A (D=0!)
  li   t1, (PA_RW_D0 >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_A | PTE_W | PTE_R | PTE_V)
  sd   t1, 32(t0)

  // -------------------------------------------------------------------------
  // 4. Enable Sv39 satp (MODE=8, ASID=1, PPN=PT_L2>>12), SFENCE.VMA, M->S MRET
  // -------------------------------------------------------------------------
  li   t0, 8
  slli t0, t0, 60        // MODE = Sv39 (8)
  li   t1, 1
  slli t1, t1, 44        // ASID = 1
  or   t0, t0, t1
  li   t2, (PT_L2 >> 12)
  or   t0, t0, t2
  csrw satp, t0
  sfence.vma zero, zero

  // Prepare trap-tracking registers
  li   s8,  0            // expected scause (0 = none)
  li   s9,  0            // expected stval
  li   s10, 0            // observed delegated trap count
  li   s11, 0            // resume PC

  // Drop M -> S via MRET (MPP = 01)
  li   t0, (1 << 11)
  csrw mstatus, t0
  la   t1, s_mode_main
  csrw mepc, t1
  mret

// ============================================================================
// Supervisor Mode Main Test Body (Sv39 Active!)
// ============================================================================
s_mode_main:
  // -------------------------------------------------------------------------
  // Test A: 4 KiB Virtual Alias Translation (0x4000_0000 -> PA_DATA_A)
  // -------------------------------------------------------------------------
  li   t0, VA_ALIAS_4K
  ld   t1, 0(t0)
  li   t2, 0x1111222233334444
  bne  t1, t2, test_fail_1

  li   t3, 0x2468ACE013579BDF
  sd   t3, 8(t0)
  li   t4, PA_DATA_A
  ld   t5, 8(t4)
  bne  t5, t3, test_fail_1

  // -------------------------------------------------------------------------
  // Test B: 2 MiB Superpage Translation (0x4020_0000 -> PA_SUPER2M)
  // -------------------------------------------------------------------------
  li   t0, VA_SUPER2M
  ld   t1, 0(t0)
  li   t2, 0x5A5A12345A5A5678
  bne  t1, t2, test_fail_2

  li   t3, 0x00123400
  add  t0, t0, t3        // VA 0x4032_3400 -> PA 0x8052_3400
  ld   t1, 0(t0)
  li   t2, 0xDEADBEEF13572468
  bne  t1, t2, test_fail_2

  li   t4, 0xFEDCBA9876543210
  sd   t4, 8(t0)
  li   t5, PA_SUPER2M
  add  t5, t5, t3
  ld   t6, 8(t5)
  bne  t6, t4, test_fail_2

  // -------------------------------------------------------------------------
  // Test C: Read-Only Page (W=0) & Dirty=0 Page (W=1, D=0) Store Page Faults
  // -------------------------------------------------------------------------
  // C1: Load from RO page succeeds
  li   t0, VA_RO_D0
  ld   t1, 0(t0)
  li   t2, 0x0F0E0D0C0B0A0908
  bne  t1, t2, test_fail_3

  // C2: Store to RO page MUST trap Store/AMO Page Fault (scause=15)
  li   s8, 15
  mv   s9, t0
  la   s11, after_ro_store_fault
  .option push
  .option norvc
  sd   t1, 0(t0)
  .option pop
  j    test_fail_3
after_ro_store_fault:
  li   t2, 1
  bne  s10, t2, test_fail_3

  // C3: Load from RW (D=0) page succeeds
  li   t0, VA_RW_D0
  ld   t1, 0(t0)
  li   t2, 0x8090A0B0C0D0E0F0
  bne  t1, t2, test_fail_3

  // C4: Store to RW (D=0) page MUST trap Store/AMO Page Fault (scause=15)
  li   s8, 15
  mv   s9, t0
  la   s11, after_d0_store_fault
  .option push
  .option norvc
  sd   t1, 0(t0)
  .option pop
  j    test_fail_3
after_d0_store_fault:
  li   t2, 2
  bne  s10, t2, test_fail_3

  // -------------------------------------------------------------------------
  // Test D: SUM=0 Trap vs SUM=1 Access on U-Mode Page (0x4000_1000)
  // -------------------------------------------------------------------------
  li   t0, VA_UPAGE + 0x100
  // Ensure SUM=0
  li   t1, (1 << 18)
  csrc sstatus, t1

  // D1: Load from U-page with SUM=0 MUST trap Load Page Fault (scause=13)
  li   s8, 13
  mv   s9, t0
  la   s11, after_sum0_fault
  .option push
  .option norvc
  ld   t2, 0(t0)
  .option pop
  j    test_fail_4
after_sum0_fault:
  li   t2, 3
  bne  s10, t2, test_fail_4

  // D2: Set SUM=1 and load from U-page -> MUST succeed
  li   t0, VA_UPAGE + 0x100
  li   t1, (1 << 18)
  csrs sstatus, t1
  ld   t2, 0(t0)
  li   t3, 0x123456789ABCDEF0
  bne  t2, t3, test_fail_4
  csrc sstatus, t1       // Restore SUM=0

  // -------------------------------------------------------------------------
  // Test E: Drop S -> U via SRET, execute on U-page, U-ECALL back to S-mode
  // -------------------------------------------------------------------------
  fence.i
  li   a0, VA_UPAGE + 0x100
  li   a1, 0
  li   s8, 8             // Expect EXC_ECALL_U (8)
  li   s9, 0             // stval = 0
  la   s11, after_umode_ecall

  li   t0, (1 << 8)
  csrc sstatus, t0       // SPP = 0 (U-mode)
  li   t0, VA_UPAGE
  csrw sepc, t0
  sret

after_umode_ecall:
  li   t2, 4
  bne  s10, t2, test_fail_5
  li   t3, 0x123456789ABCDF01
  bne  a1, t3, test_fail_5
  // Confirm U-mode store landed in PA_UPAGE + 0x108
  li   t0, PA_UPAGE + 0x108
  ld   t1, 0(t0)
  bne  t1, t3, test_fail_5

  // -------------------------------------------------------------------------
  // Test F: MXR=0 Trap vs MXR=1 Read of X-Only Page (0x4000_2000)
  // -------------------------------------------------------------------------
  li   t0, VA_XONLY
  li   t1, (1 << 19)
  csrc sstatus, t1       // Ensure MXR=0

  // F1: Load from X-only page with MXR=0 MUST trap Load Page Fault (scause=13)
  li   s8, 13
  mv   s9, t0
  la   s11, after_mxr0_fault
  .option push
  .option norvc
  ld   t2, 0(t0)
  .option pop
  j    test_fail_6
after_mxr0_fault:
  li   t2, 5
  bne  s10, t2, test_fail_6

  // F2: Set MXR=1 and load from X-only page -> MUST succeed
  li   t0, VA_XONLY
  li   t1, (1 << 19)
  csrs sstatus, t1
  ld   t2, 0(t0)
  li   t3, 0xCAFEBABE0055AAFF
  bne  t2, t3, test_fail_6
  csrc sstatus, t1       // Restore MXR=0

  // -------------------------------------------------------------------------
  // Test G: Non-Canonical VA (0x0000_0040_0000_0000) Load Page Fault -> stvec
  // -------------------------------------------------------------------------
  li   t0, 1
  slli t0, t0, 38        // 0x0000_0040_0000_0000 (bit 38=1, bits[63:39]=0)
  li   s8, 13
  mv   s9, t0
  la   s11, after_noncanon_fault
  .option push
  .option norvc
  ld   t2, 0(t0)
  .option pop
  j    test_fail_7
after_noncanon_fault:
  li   t2, 6
  bne  s10, t2, test_fail_7

  // -------------------------------------------------------------------------
  // Test H: SFENCE.VMA Dynamic Remap (0x4000_0000: PA_DATA_A -> PA_DATA_B)
  // -------------------------------------------------------------------------
  li   t0, PT_L0_VA40
  li   t1, (PA_DATA_B >> 12)
  slli t1, t1, 10
  ori  t1, t1, (PTE_D | PTE_A | PTE_W | PTE_R | PTE_V)
  sd   t1, 0(t0)
  li   t2, VA_ALIAS_4K
  sfence.vma t2, zero

  ld   t3, 0(t2)
  li   t4, 0xAAAABBBBCCCCDDDD
  bne  t3, t4, test_fail_8

  // -------------------------------------------------------------------------
  // Test I: FENCE.I Self-Modifying Code
  // -------------------------------------------------------------------------
  jal  ra, smc_target
  li   t0, 0x111
  bne  a0, t0, test_fail_9

  // Patch smc_target first word: addi a0, zero, 0x222 (0x22200513)
  la   t1, smc_target
  li   t2, 0x22200513
  sw   t2, 0(t1)
  fence.i

  jal  ra, smc_target
  li   t0, 0x222
  bne  a0, t0, test_fail_9

  // -------------------------------------------------------------------------
  // Test J: Print "M2-OK\n" to UART0 (0x1000_0000) & Exit 0x5555 via SYSCON
  // -------------------------------------------------------------------------
  la   s0, msg_ok
  li   s1, UART0_BASE
uart_loop:
  lbu  t0, 0(s0)
  beqz t0, uart_done
uart_wait:
  lbu  t1, 5(s1)         // LSR at +5
  andi t1, t1, 0x20      // THRE bit
  beqz t1, uart_wait
  sb   t0, 0(s1)         // THR at +0
  addi s0, s0, 1
  j    uart_loop
uart_done:
  li   t0, SYSCON_BASE
  li   t1, 0x5555
  sd   t1, 0(t0)
done_spin:
  j    done_spin

// ============================================================================
// Self-Modifying Code Target (Guaranteed 32-bit aligned instruction)
// ============================================================================
.align 2
.option push
.option norvc
smc_target:
  addi a0, zero, 0x111
  ret
.option pop

// ============================================================================
// Position-Independent U-Mode Routine (copied to PA_UPAGE)
// ============================================================================
.align 3
.option push
.option norvc
umode_code_src:
  ld   a1, 0(a0)
  addi a1, a1, 0x11
  sd   a1, 8(a0)
  ecall
.option pop

// ============================================================================
// Supervisor Trap Handler (Verifies delegated scause & stval)
// ============================================================================
.align 4
s_trap_handler:
  beqz s8, test_fail_trap
  csrr t0, scause
  bne  t0, s8, test_fail_trap
  csrr t1, stval
  bne  t1, s9, test_fail_trap

  addi s10, s10, 1
  li   s8, 0             // Disarm expected trap
  // If trap came from U-mode (scause == 8), force return to S-mode (SPP=1)
  li   t2, 8
  bne  t0, t2, 1f
  li   t2, (1 << 8)
  csrs sstatus, t2
1:
  csrw sepc, s11
  sret

// ============================================================================
// Machine Trap Handler (Unexpected traps fail immediately)
// ============================================================================
.align 4
m_trap_handler:
  li   t0, SYSCON_BASE
  li   t1, 0xDEAD00FF
  sd   t1, 0(t0)
m_trap_spin:
  j    m_trap_spin

// ============================================================================
// Distinct Failure Exit Codes for Rapid Diagnosis
// ============================================================================
test_fail_1:    li t1, 0xDEAD0001; j exit_fail
test_fail_2:    li t1, 0xDEAD0002; j exit_fail
test_fail_3:    li t1, 0xDEAD0003; j exit_fail
test_fail_4:    li t1, 0xDEAD0004; j exit_fail
test_fail_5:    li t1, 0xDEAD0005; j exit_fail
test_fail_6:    li t1, 0xDEAD0006; j exit_fail
test_fail_7:    li t1, 0xDEAD0007; j exit_fail
test_fail_8:    li t1, 0xDEAD0008; j exit_fail
test_fail_9:    li t1, 0xDEAD0009; j exit_fail
test_fail_trap: li t1, 0xDEAD00FE; j exit_fail

exit_fail:
  li   t0, SYSCON_BASE
  sd   t1, 0(t0)
fail_spin:
  j    fail_spin

.section .rodata
msg_ok:
  .asciz "M2-OK\n"

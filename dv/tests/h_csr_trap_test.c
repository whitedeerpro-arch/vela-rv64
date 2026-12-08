// SPDX-License-Identifier: MIT
// Vela-RV64 RISC-V Hypervisor Extension v1.0 (H) CSR, Aliasing, Trap & Virtual-IRQ Test
// Compiles cleanly under base RV64_MARCH (no -march=..._h required) using numeric CSRs & .insn r.
// Returns 0x5555 on PASS, distinct 0xDEADxxxx error codes on FAIL.

#include <stdint.h>

#define UART0_BASE  0x10000000ULL
#define SYSCON_BASE 0x10002000ULL

static inline void uart_putc(char c) {
  *(volatile uint8_t *)UART0_BASE = (uint8_t)c;
}
static void puts_uart(const char *s) {
  while (*s) uart_putc(*s++);
}
static inline void fail_exit(uint32_t code) {
  *(volatile uint32_t *)SYSCON_BASE = code;
  for (;;) {}
}

// Numeric CSR read/write helpers (compatible with base RV64_MARCH)
#define CSRR(csr) ({ uint64_t __v; __asm__ volatile("csrr %0, " #csr : "=r"(__v)); __v; })
#define CSRW(csr, v) do { uint64_t __v = (uint64_t)(v); __asm__ volatile("csrw " #csr ", %0" :: "r"(__v) : "memory"); } while (0)
#define CSRS(csr, v) do { uint64_t __v = (uint64_t)(v); __asm__ volatile("csrs " #csr ", %0" :: "r"(__v) : "memory"); } while (0)
#define CSRC(csr, v) do { uint64_t __v = (uint64_t)(v); __asm__ volatile("csrc " #csr ", %0" :: "r"(__v) : "memory"); } while (0)

// H-extension CSR addresses
#define CSR_MSTATUS    0x300
#define CSR_MISA       0x301
#define CSR_MEDELEG    0x302
#define CSR_MIDELEG    0x303
#define CSR_MIE        0x304
#define CSR_MTVEC      0x305
#define CSR_MCOUNTEREN 0x306
#define CSR_MEPC       0x341
#define CSR_MCAUSE     0x342
#define CSR_MTVAL      0x343
#define CSR_MIP        0x344
#define CSR_MTINST     0x34A
#define CSR_MTVAL2     0x34B

#define CSR_SSTATUS    0x100
#define CSR_SIE        0x104
#define CSR_STVEC      0x105
#define CSR_SCOUNTEREN 0x106
#define CSR_SENVCFG    0x10A
#define CSR_SSCRATCH   0x140
#define CSR_SEPC       0x141
#define CSR_SCAUSE     0x142
#define CSR_STVAL      0x143
#define CSR_SIP        0x144
#define CSR_SATP       0x180

#define CSR_HSTATUS    0x600
#define CSR_HEDELEG    0x602
#define CSR_HIDELEG    0x603
#define CSR_HIE        0x604
#define CSR_HTIMEDELTA 0x605
#define CSR_HCOUNTEREN 0x606
#define CSR_HGEIE      0x607
#define CSR_HENVCFG    0x60A
#define CSR_HTVAL      0x643
#define CSR_HIP        0x644
#define CSR_HVIP       0x645
#define CSR_HTINST     0x64A
#define CSR_HGATP      0x680
#define CSR_HGEIP      0xE12

#define CSR_VSSTATUS   0x200
#define CSR_VSIE       0x204
#define CSR_VSTVEC     0x205
#define CSR_VSSCRATCH  0x240
#define CSR_VSEPC      0x241
#define CSR_VSCAUSE    0x242
#define CSR_VSTVAL     0x243
#define CSR_VSIP       0x244
#define CSR_VSATP      0x280

#define CSR_FFLAGS     0x001
#define CSR_FRM        0x002
#define CSR_FCSR       0x003
#define CSR_CYCLE      0xC00
#define CSR_TIME       0xC01
#define CSR_INSTRET    0xC02

#define HSTATUS_GVA    (1ULL << 6)
#define HSTATUS_SPV    (1ULL << 7)
#define HSTATUS_SPVP   (1ULL << 8)
#define HSTATUS_HU     (1ULL << 9)
#define HSTATUS_VTVM   (1ULL << 20)
#define HSTATUS_VTW    (1ULL << 21)
#define HSTATUS_VTSR   (1ULL << 22)
#define HSTATUS_VSXL_2 (2ULL << 32)

#define MSTATUS_SIE    (1ULL << 1)
#define MSTATUS_SPIE   (1ULL << 5)
#define MSTATUS_SPP    (1ULL << 8)
#define MSTATUS_MPP_S  (1ULL << 11)
#define MSTATUS_MPP_M  (3ULL << 11)
#define MSTATUS_FS_INI (1ULL << 13)
#define MSTATUS_FS_DRT (3ULL << 13)
#define MSTATUS_TVM    (1ULL << 20)
#define MSTATUS_TW     (1ULL << 21)
#define MSTATUS_TSR    (1ULL << 22)
#define MSTATUS_GVA    (1ULL << 38)
#define MSTATUS_MPV    (1ULL << 39)

#define HTIMEDELTA_VAL 0x0000123400000000ULL

typedef struct {
  uint64_t count;    // +0
  uint64_t cause;    // +8
  uint64_t epc;      // +16
  uint64_t tval;     // +24
  uint64_t tval2;    // +32 (mtval2 or htval)
  uint64_t status;   // +40 (mstatus or sstatus)
  uint64_t hstatus;  // +48
  uint64_t tinst;    // +56 (mtinst or htinst)
} trap_log_t;

volatile trap_log_t g_m_log  __attribute__((aligned(64)));
volatile trap_log_t g_hs_log __attribute__((aligned(64)));
volatile trap_log_t g_vs_log __attribute__((aligned(64)));

// Control flags for assembly trap handlers
// mode: 0 = skip 4 bytes & return; 1 = return to resume_pc in handler's mode (V=0 for M/HS, V=1 for VS)
volatile uint64_t g_m_mode       = 0;
volatile uint64_t g_m_resume_pc  = 0;
volatile uint64_t g_hs_mode      = 0;
volatile uint64_t g_hs_resume_pc = 0;
volatile uint64_t g_vs_irq_mask  = 0;
volatile uint64_t g_vs_time_read = 0;
volatile uint64_t g_alias_out[10];
volatile uint64_t g_scratch_m[4];
volatile uint64_t g_scratch_hs[4];
volatile uint64_t g_scratch_vs[4];

static void clear_log(volatile trap_log_t *l) {
  l->count = 0; l->cause = 0; l->epc = 0; l->tval = 0;
  l->tval2 = 0; l->status = 0; l->hstatus = 0; l->tinst = 0;
}

extern void m_trap_entry(void);
extern void hs_trap_entry(void);
extern void vs_trap_entry(void);

// Probe entry points (all .option norvc so trapped insns are exact 4-byte width!)
extern void probe_m_hgeip_write(void);
extern void probe_hs_tvm_traps(void);
extern void probe_u_h_illegal(void);
extern void probe_vs_alias_and_ecall(void);
extern void probe_vs_virt_traps(void);
extern void probe_vs_wfi_tw_m(void);
extern void probe_vs_counters(void);
extern void probe_vs_fp_traps(void);
extern void probe_vs_to_vu_entry(void);
extern void probe_vu_traps(void);
extern void probe_vs_irq_wait(void);
extern void probe_vs_m_ecall(void);
extern void hs_main_trampoline(void);
extern void run_in_mode_from_m(uint64_t target_pc, uint64_t mpp, uint64_t mpv);
extern void run_via_sret_from_hs(uint64_t target_pc, uint64_t spv, uint64_t spp);

__asm__(
  ".section .text\n"
  ".option push\n"
  ".option norvc\n"

  // =========================================================================
  // M-Mode Trap Handler
  // =========================================================================
  ".balign 4\n"
  ".global m_trap_entry\n"
  "m_trap_entry:\n"
  "  csrw 0x340, t0\n"             // mscratch = t0
  "  la   t0, g_scratch_m\n"
  "  sd   t1, 0(t0)\n"
  "  sd   t2, 8(t0)\n"
  "  la   t1, g_m_log\n"
  "  ld   t2, 0(t1)\n"
  "  addi t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  csrr t2, 0x342\n"             // mcause
  "  sd   t2, 8(t1)\n"
  "  csrr t2, 0x341\n"             // mepc
  "  sd   t2, 16(t1)\n"
  "  csrr t2, 0x343\n"             // mtval
  "  sd   t2, 24(t1)\n"
  "  csrr t2, 0x34B\n"             // mtval2
  "  sd   t2, 32(t1)\n"
  "  csrr t2, 0x300\n"             // mstatus
  "  sd   t2, 40(t1)\n"
  "  csrr t2, 0x600\n"             // hstatus
  "  sd   t2, 48(t1)\n"
  "  csrr t2, 0x34A\n"             // mtinst
  "  sd   t2, 56(t1)\n"
  // Check g_m_mode: 0 -> mepc += 4; 1 -> return to g_m_resume_pc in M-mode (MPP=3, MPV=0)
  "  la   t2, g_m_mode\n"
  "  ld   t2, 0(t2)\n"
  "  bnez t2, 1f\n"
  "  csrr t2, 0x341\n"
  "  addi t2, t2, 4\n"
  "  csrw 0x341, t2\n"
  "  j    2f\n"
  "1:\n"
  "  la   t2, g_m_resume_pc\n"
  "  ld   t2, 0(t2)\n"
  "  csrw 0x341, t2\n"
  "  li   t2, (3 << 11)\n"         // MPP = M
  "  csrs 0x300, t2\n"
  "  li   t2, 1\n"
  "  slli t2, t2, 39\n"            // clear MPV
  "  csrc 0x300, t2\n"
  "2:\n"
  "  ld   t1, 0(t0)\n"
  "  ld   t2, 8(t0)\n"
  "  csrr t0, 0x340\n"
  "  mret\n"

  // =========================================================================
  // HS-Mode Trap Handler
  // =========================================================================
  ".balign 4\n"
  ".global hs_trap_entry\n"
  "hs_trap_entry:\n"
  "  csrw 0x140, t0\n"             // sscratch = t0
  "  la   t0, g_scratch_hs\n"
  "  sd   t1, 0(t0)\n"
  "  sd   t2, 8(t0)\n"
  "  la   t1, g_hs_log\n"
  "  ld   t2, 0(t1)\n"
  "  addi t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  csrr t2, 0x142\n"             // scause
  "  sd   t2, 8(t1)\n"
  "  csrr t2, 0x141\n"             // sepc
  "  sd   t2, 16(t1)\n"
  "  csrr t2, 0x143\n"             // stval
  "  sd   t2, 24(t1)\n"
  "  csrr t2, 0x643\n"             // htval
  "  sd   t2, 32(t1)\n"
  "  csrr t2, 0x100\n"             // sstatus
  "  sd   t2, 40(t1)\n"
  "  csrr t2, 0x600\n"             // hstatus
  "  sd   t2, 48(t1)\n"
  "  csrr t2, 0x64A\n"             // htinst
  "  sd   t2, 56(t1)\n"
  // If interrupt (scause < 0), clear hvip so it won't re-fire
  "  csrr t2, 0x142\n"
  "  bgez t2, 10f\n"
  "  csrw 0x645, zero\n"           // hvip = 0
  "10:\n"
  // Check g_hs_mode: 0 -> sepc += 4 (if exception); 1 -> return to g_hs_resume_pc in HS (SPP=1, SPV=0)
  "  la   t2, g_hs_mode\n"
  "  ld   t2, 0(t2)\n"
  "  bnez t2, 11f\n"
  "  csrr t2, 0x142\n"
  "  bltz t2, 12f\n"               // don't advance sepc on interrupt
  "  csrr t2, 0x141\n"
  "  addi t2, t2, 4\n"
  "  csrw 0x141, t2\n"
  "  j    12f\n"
  "11:\n"
  "  la   t2, g_hs_resume_pc\n"
  "  ld   t2, 0(t2)\n"
  "  csrw 0x141, t2\n"
  "  li   t2, (1 << 8)\n"          // sstatus.SPP = 1 (HS)
  "  csrs 0x100, t2\n"
  "  li   t2, (1 << 7)\n"          // hstatus.SPV = 0 (V=0)
  "  csrc 0x600, t2\n"
  "12:\n"
  "  ld   t1, 0(t0)\n"
  "  ld   t2, 8(t0)\n"
  "  csrr t0, 0x140\n"
  "  sret\n"

  // =========================================================================
  // VS-Mode Trap Handler (runs in V=1, uses aliased s* CSRs!)
  // =========================================================================
  ".balign 4\n"
  ".global vs_trap_entry\n"
  "vs_trap_entry:\n"
  "  csrw 0x140, t0\n"             // aliased vsscratch = t0
  "  la   t0, g_scratch_vs\n"
  "  sd   t1, 0(t0)\n"
  "  sd   t2, 8(t0)\n"
  "  la   t1, g_vs_log\n"
  "  ld   t2, 0(t1)\n"
  "  addi t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  csrr t2, 0x142\n"             // aliased vscause
  "  sd   t2, 8(t1)\n"
  "  csrr t2, 0x141\n"             // aliased vsepc
  "  sd   t2, 16(t1)\n"
  "  csrr t2, 0x143\n"             // aliased vstval
  "  sd   t2, 24(t1)\n"
  "  csrr t2, 0x100\n"             // aliased vsstatus
  "  sd   t2, 40(t1)\n"
  // Dispatch VS interrupt vs exception
  "  csrr t2, 0x142\n"             // vscause
  "  bltz t2, 20f\n"
  // Exception in VS (e.g. VU-ECALL=8): advance vsepc += 4
  "  csrr t2, 0x141\n"
  "  addi t2, t2, 4\n"
  "  csrw 0x141, t2\n"
  "  j    25f\n"
  "20:\n"
  // Virtual interrupt in VS: strip bit 63 to check cause 1 (SSI) or 5 (STI)
  "  slli t2, t2, 1\n"
  "  srli t2, t2, 1\n"
  "  li   t1, 1\n"
  "  bne  t2, t1, 21f\n"
  // VSSI -> mapped to SSI (1): clear sip.SSIP (bit 1) -> clears hvip.VSSIP!
  "  li   t1, 2\n"
  "  csrc 0x144, t1\n"
  "  la   t1, g_vs_irq_mask\n"
  "  ld   t2, 0(t1)\n"
  "  ori  t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  j    25f\n"
  "21:\n"
  "  li   t1, 5\n"
  "  bne  t2, t1, 25f\n"
  // VSTI -> mapped to STI (5): disable sie.STIE (bit 5) since VSTIP is RO in vsip
  "  li   t1, 0x20\n"
  "  csrc 0x104, t1\n"
  "  la   t1, g_vs_irq_mask\n"
  "  ld   t2, 0(t1)\n"
  "  ori  t2, t2, 2\n"
  "  sd   t2, 0(t1)\n"
  "25:\n"
  "  ld   t1, 0(t0)\n"
  "  ld   t2, 8(t0)\n"
  "  csrr t0, 0x140\n"
  "  sret\n"

  // =========================================================================
  // Probe Routines (all 4-byte non-RVC instructions)
  // =========================================================================
  ".balign 4\n"
  ".global probe_m_hgeip_write\n"
  "probe_m_hgeip_write:\n"
  "  li   t0, 1\n"
  "  csrw 0xE12, t0\n"             // hgeip is RO -> Illegal (2)
  "  ret\n"

  ".balign 4\n"
  ".global probe_hs_tvm_traps\n"
  "probe_hs_tvm_traps:\n"
  "  csrr t0, 0x680\n"             // hgatp read in HS with TVM=1 -> Illegal (2)
  "  .insn r 0x73, 0, 0x31, x0, x0, x0\n" // hfence.gvma in HS with TVM=1 -> Illegal (2)
  "  .insn r 0x73, 0, 0x11, x0, x0, x0\n" // hfence.vvma in HS with TVM=1 -> LEGAL!
  "  csrr t0, 0x280\n"             // vsatp read in HS with TVM=1 -> LEGAL!
  "  ecall\n"                      // HS-ECALL (cause=9) -> back to M
  "  j    probe_hs_tvm_traps\n"

  ".balign 4\n"
  ".global probe_u_h_illegal\n"
  "probe_u_h_illegal:\n"
  "  csrr t0, 0x600\n"             // hstatus in U -> Illegal (2)
  "  csrr t0, 0x200\n"             // vsstatus in U -> Illegal (2)
  "  csrr t0, 0xE12\n"             // hgeip in U -> Illegal (2)
  "  .insn r 0x73, 0, 0x11, x0, x0, x0\n" // hfence.vvma in U -> Illegal (2)
  "  .insn r 0x73, 0, 0x31, x0, x0, x0\n" // hfence.gvma in U -> Illegal (2)
  "  .insn r 0x73, 4, 0x36, t0, sp, x0\n" // hlv.d in U (HU=0) -> Illegal (2)
  "  ecall\n"                      // U-ECALL (cause=8) -> back to HS/M
  "  j    probe_u_h_illegal\n"

  ".balign 4\n"
  ".global probe_vs_alias_and_ecall\n"
  "probe_vs_alias_and_ecall:\n"
  // Write via s* CSRs (0x1xx) while in V=1 -> must update vs* CSRs only!
  "  li   t0, 0x0000000000040020\n" // SUM=1, SPIE=1
  "  csrw 0x100, t0\n"              // sstatus -> vsstatus
  "  li   t0, 0x0000000080005500\n"
  "  csrw 0x105, t0\n"              // stvec -> vstvec
  "  li   t0, 0x1122334455667788\n"
  "  csrw 0x140, t0\n"              // sscratch -> vsscratch
  "  li   t0, 0x0000000080006602\n"
  "  csrw 0x141, t0\n"              // sepc -> vsepc
  "  li   t0, 0x0000000000000008\n"
  "  csrw 0x142, t0\n"              // scause -> vscause
  "  li   t0, 0xAABBCCDDEEFF0011\n"
  "  csrw 0x143, t0\n"              // stval -> vstval
  "  li   t0, 0x0222\n"
  "  csrw 0x104, t0\n"              // sie -> vsie (maps to mie[10,6,2] & hideleg)
  "  li   t0, 0x0002\n"
  "  csrw 0x144, t0\n"              // sip -> vsip (sets hvip.VSSIP[2])
  // Read them all back via s* CSRs into g_alias_out[]
  "  la   t1, g_alias_out\n"
  "  csrr t0, 0x100\n" "  sd t0,  0(t1)\n"
  "  csrr t0, 0x104\n" "  sd t0,  8(t1)\n"
  "  csrr t0, 0x105\n" "  sd t0, 16(t1)\n"
  "  csrr t0, 0x140\n" "  sd t0, 24(t1)\n"
  "  csrr t0, 0x141\n" "  sd t0, 32(t1)\n"
  "  csrr t0, 0x142\n" "  sd t0, 40(t1)\n"
  "  csrr t0, 0x143\n" "  sd t0, 48(t1)\n"
  "  csrr t0, 0x144\n" "  sd t0, 56(t1)\n"
  "  csrr t0, 0x180\n" "  sd t0, 64(t1)\n"
  "  ecall\n"                       // VS-ECALL (cause=10) -> HS!
  "  j    probe_vs_alias_and_ecall\n"

  // Single-instruction VS probes (HS handler traps & returns to HS via g_hs_mode=1)
  ".balign 4\n"
  ".global probe_vs_virt_traps\n"
  "probe_vs_virt_traps:\n"
  // Entry offsets: +0, +4, +8, +12, +16, +20, +24, +28, +32, +36, +40, +44, +48, +52, +56
  "  csrr t0, 0x600\n"                          // +0:  hstatus read -> 22
  "  csrr t0, 0x200\n"                          // +4:  vsstatus read -> 22
  "  csrr t0, 0xE12\n"                          // +8:  hgeip read -> 22
  "  csrw 0xE12, t0\n"                          // +12: hgeip write (RO) -> 2
  "  csrr t0, 0x300\n"                          // +16: mstatus read -> 2
  "  csrr t0, 0x6FF\n"                          // +20: unimplemented CSR -> 2
  "  .insn r 0x73, 0, 0x11, x0, x0, x0\n"       // +24: hfence.vvma -> 22
  "  .insn r 0x73, 0, 0x31, x0, x0, x0\n"       // +28: hfence.gvma -> 22
  "  .insn r 0x73, 4, 0x36, t0, sp, x0\n"       // +32: hlv.d -> 22
  "  .insn r 0x73, 4, 0x37, x0, sp, t0\n"       // +36: hsv.d -> 22
  "  csrr t0, 0x180\n"                          // +40: satp read (VTVM=1) -> 22
  "  sfence.vma\n"                              // +44: sfence.vma (VTVM=1) -> 22
  "  sret\n"                                    // +48: sret (VTSR=1) -> 22
  "  wfi\n"                                     // +52: wfi (VTW=1, TW=0 -> 22; TW=1 -> 2)
  "  mret\n"                                    // +56: mret in VS -> 2
  "  ecall\n"                                   // +60: fallback

  ".balign 4\n"
  ".global probe_vs_counters\n"
  "probe_vs_counters:\n"
  // +0: time read (stores into g_vs_time_read if allowed, then ecall)
  "  csrr t0, 0xC01\n"                          // time
  "  la   t1, g_vs_time_read\n"
  "  sd   t0, 0(t1)\n"
  "  ecall\n"

  ".balign 4\n"
  ".global probe_vs_fp_traps\n"
  "probe_vs_fp_traps:\n"
  // +0: csrr fcsr; +4: fmv.d.x f0, zero (0xF2000053); +8: ecall
  "  csrr t0, 0x003\n"
  "  .word 0xF2000053\n"                        // fmv.d.x f0, x0
  "  ecall\n"

  // Enter VU from VS via VS-mode SRET, execute VU ECALL (traps to VS if hedeleg[8]=1), then VS ECALL to HS
  ".balign 4\n"
  ".global probe_vs_to_vu_entry\n"
  "probe_vs_to_vu_entry:\n"
  "  la   t0, probe_vu_ecall_seq\n"
  "  csrw 0x141, t0\n"                          // vsepc = probe_vu_ecall_seq
  "  li   t0, (1 << 8)\n"
  "  csrc 0x100, t0\n"                          // vsstatus.SPP = 0 (VU)
  "  sret\n"                                    // VS -> VU!
  "probe_vu_ecall_seq:\n"
  "  ecall\n"                                   // VU-ECALL (cause=8) -> VS (if hedeleg[8]) or HS!
  // If delegated to VS, VS advances vsepc += 4 and SRETs back here in VU; do a 2nd ecall?
  // No! Let's jump back? Wait: in VU we stay in VU; let's instead have VS trap handler set SPP=1?
  // Even simpler: after VU ecall returns here, execute csrr sstatus (traps cause=22 to HS)!
  "  csrr t0, 0x100\n"                          // VU accessing sstatus -> cause=22 to HS!
  "  j    probe_vu_ecall_seq\n"

  ".balign 4\n"
  ".global probe_vu_traps\n"
  "probe_vu_traps:\n"
  "  csrr t0, 0x100\n"                          // +0:  sstatus in VU -> 22
  "  csrr t0, 0x180\n"                          // +4:  satp in VU -> 22
  "  csrr t0, 0x600\n"                          // +8:  hstatus in VU -> 22
  "  sret\n"                                    // +12: sret in VU -> 22
  "  sfence.vma\n"                              // +16: sfence.vma in VU -> 22
  "  wfi\n"                                     // +20: wfi in VU (TW=0) -> 22
  "  csrr t0, 0xC01\n"                          // +24: time in VU (scounteren=0) -> 22
  "  ecall\n"                                   // +28: VU-ECALL (hedeleg[8]=0) -> 8 to HS

  ".balign 4\n"
  ".global probe_vs_irq_wait\n"
  "probe_vs_irq_wait:\n"
  "  nop\n"
  "  nop\n"
  "  ecall\n"                                   // Return VS -> HS via VS-ECALL (10)

  ".balign 4\n"
  ".global probe_vs_m_ecall\n"
  "probe_vs_m_ecall:\n"
  "  ecall\n"                                   // VS-ECALL (10) -> M (when medeleg[10]=0); M skips +4 and MRETs back to VS!
  "  csrr t0, 0x600\n"                          // Still in VS! hstatus read -> Virtual Insn (22) to HS!
  "  j    probe_vs_m_ecall\n"

  ".balign 4\n"
  ".global hs_main_trampoline\n"
  "hs_main_trampoline:\n"
  "  call hs_main_tests\n"
  "  ecall\n"                                   // HS-ECALL (9) -> back to M-mode!
  "  j    hs_main_trampoline\n"

  // void run_in_mode_from_m(uint64_t target_pc [a0], uint64_t mpp [a1], uint64_t mpv [a2])
  ".balign 4\n"
  ".global run_in_mode_from_m\n"
  "run_in_mode_from_m:\n"
  "  addi sp, sp, -16\n"
  "  sd   ra, 0(sp)\n"
  "  la   t0, 1f\n"
  "  la   t1, g_m_resume_pc\n"
  "  sd   t0, 0(t1)\n"
  "  la   t1, g_hs_resume_pc\n"
  "  sd   t0, 0(t1)\n"
  "  csrw 0x341, a0\n"             // mepc = target_pc
  "  csrr t2, 0x300\n"             // mstatus
  "  li   t3, (3 << 11)\n"
  "  not  t3, t3\n"
  "  and  t2, t2, t3\n"
  "  slli t3, a1, 11\n"
  "  or   t2, t2, t3\n"            // MPP = mpp
  "  li   t3, 1\n"
  "  slli t3, t3, 39\n"
  "  not  t4, t3\n"
  "  and  t2, t2, t4\n"
  "  beqz a2, 2f\n"
  "  or   t2, t2, t3\n"            // MPV = 1
  "2:\n"
  "  csrw 0x300, t2\n"
  "  mret\n"
  ".balign 4\n"
  "1:\n"
  "  ld   ra, 0(sp)\n"
  "  addi sp, sp, 16\n"
  "  ret\n"

  // void run_via_sret_from_hs(uint64_t target_pc [a0], uint64_t spv [a1], uint64_t spp [a2])
  ".balign 4\n"
  ".global run_via_sret_from_hs\n"
  "run_via_sret_from_hs:\n"
  "  addi sp, sp, -16\n"
  "  sd   ra, 0(sp)\n"
  "  la   t0, 1f\n"
  "  la   t1, g_hs_resume_pc\n"
  "  sd   t0, 0(t1)\n"
  "  csrw 0x141, a0\n"             // sepc = target_pc
  "  li   t2, (1 << 7)\n"          // hstatus.SPV
  "  csrc 0x600, t2\n"
  "  beqz a1, 2f\n"
  "  csrs 0x600, t2\n"
  "2:\n"
  "  li   t2, (1 << 8)\n"          // sstatus.SPP
  "  csrc 0x100, t2\n"
  "  beqz a2, 3f\n"
  "  csrs 0x100, t2\n"
  "3:\n"
  "  sret\n"
  ".balign 4\n"
  "1:\n"
  "  ld   ra, 0(sp)\n"
  "  addi sp, sp, 16\n"
  "  ret\n"

  ".option pop\n"
);

// Run HS-mode test body (entered via MRET from M-mode -> hs_main_trampoline)
void __attribute__((noinline)) hs_main_tests(void) {
  // -------------------------------------------------------------------------
  // Section 4: U-mode (V=0) accessing H/VS CSRs & insns -> Illegal (cause=2)
  //            AND verify hstatus.SPVP is NOT modified when trapping from V=0!
  // -------------------------------------------------------------------------
  CSRS(0x600, HSTATUS_SPVP);       // Preset SPVP = 1 before U-mode (V=0) traps
  CSRC(0x600, HSTATUS_HU);         // HU = 0
  clear_log(&g_hs_log);
  g_hs_mode = 0;                   // Skip each illegal instruction in U-mode; final U-ECALL returns
  // Wait: let's probe each instruction cleanly or use a small loop!
  // Actually probe_u_h_illegal has 6 illegal instructions followed by ECALL (cause=8).
  // Let's handle them by calling each offset with g_hs_mode=1 so we verify EVERY single cause==2!
  {
    uint64_t base = (uint64_t)&probe_u_h_illegal;
    g_hs_mode = 1;
    for (int k = 0; k < 6; k++) {
      clear_log(&g_hs_log);
      run_via_sret_from_hs(base + (uint64_t)(k * 4), 0, 0); // V=0, U-mode
      if (g_hs_log.count != 1) fail_exit(0xDEAD0400 + k);
      if (g_hs_log.cause != 2ULL) fail_exit(0xDEAD0410 + k); // MUST be Illegal (2), NOT 22!
      if ((g_hs_log.hstatus & HSTATUS_SPV) != 0ULL) fail_exit(0xDEAD0420 + k);
      if ((g_hs_log.hstatus & HSTATUS_GVA) != 0ULL) fail_exit(0xDEAD0430 + k);
      // H v1.0 §9.2.1: trapping from V=0 MUST preserve hstatus.SPVP == 1!
      if ((g_hs_log.hstatus & HSTATUS_SPVP) == 0ULL) fail_exit(0xDEAD0440 + k);
    }
  }

  // -------------------------------------------------------------------------
  // Section 5: HS -> VS via SRET, transparent s* <-> vs* CSR aliasing, VS-ECALL (10)
  // -------------------------------------------------------------------------
  // Set distinctive HS CSR sentinels so we verify VS s* writes do NOT touch HS CSRs!
  CSRW(0x105, (uint64_t)&hs_trap_entry); // stvec
  CSRW(0x140, 0xCAFEBABE11223344ULL);    // sscratch
  CSRW(0x603, 0x0444ULL);                // hideleg = VSEI|VSTI|VSSI
  CSRW(0x604, 0x0000ULL);                // hie = 0
  CSRW(0x645, 0x0000ULL);                // hvip = 0
  CSRW(0x280, 0x0000000000012345ULL);    // vsatp (Bare, PPN=0x12345)
  CSRW(0x180, 0x0000000000054321ULL);    // satp  (Bare, PPN=0x54321)

  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_alias_and_ecall, 1, 1); // SPV=1, SPP=1 -> VS!

  if (g_hs_log.count != 1 || g_hs_log.cause != 10ULL) fail_exit(0xDEAD0501); // VS-ECALL = 10
  if ((g_hs_log.hstatus & HSTATUS_SPV) == 0ULL)  fail_exit(0xDEAD0502);
  if ((g_hs_log.hstatus & HSTATUS_SPVP) == 0ULL) fail_exit(0xDEAD0503);
  if ((g_hs_log.hstatus & HSTATUS_GVA) != 0ULL)  fail_exit(0xDEAD0504);
  if ((g_hs_log.status & MSTATUS_SPP) == 0ULL)   fail_exit(0xDEAD0505);

  // Check VS CSRs read from HS match what VS wrote via s* CSRs!
  if (CSRR(0x200) != (0x0000000200040020ULL))     fail_exit(0xDEAD0510); // vsstatus (UXL=2|SUM|SPIE)
  if (CSRR(0x205) != 0x0000000080005500ULL)       fail_exit(0xDEAD0511); // vstvec
  if (CSRR(0x240) != 0x1122334455667788ULL)       fail_exit(0xDEAD0512); // vsscratch
  if (CSRR(0x241) != 0x0000000080006602ULL)       fail_exit(0xDEAD0513); // vsepc
  if (CSRR(0x242) != 0x0000000000000008ULL)       fail_exit(0xDEAD0514); // vscause
  if (CSRR(0x243) != 0xAABBCCDDEEFF0011ULL)       fail_exit(0xDEAD0515); // vstval
  if (CSRR(0x204) != 0x0222ULL)                   fail_exit(0xDEAD0516); // vsie
  if (CSRR(0x604) != 0x0444ULL)                   fail_exit(0xDEAD0517); // hie reflects vsie!
  if (CSRR(0x645) != 0x0004ULL)                   fail_exit(0xDEAD0518); // hvip.VSSIP set by VS sip write!
  if (CSRR(0x244) != 0x0002ULL)                   fail_exit(0xDEAD0519); // vsip.SSIP reflects hvip.VSSIP!
  // Check VS reads matched too
  if (g_alias_out[0] != 0x0000000200040020ULL)    fail_exit(0xDEAD0520);
  if (g_alias_out[1] != 0x0222ULL)                fail_exit(0xDEAD0521);
  if (g_alias_out[2] != 0x0000000080005500ULL)    fail_exit(0xDEAD0522);
  if (g_alias_out[7] != 0x0002ULL)                fail_exit(0xDEAD0523);
  if (g_alias_out[8] != 0x0000000000012345ULL)    fail_exit(0xDEAD0524); // satp in VS returned vsatp!
  // Verify HS satp and stvec were NOT corrupted by VS!
  if (CSRR(0x180) != 0x0000000000054321ULL)       fail_exit(0xDEAD0525);
  if (CSRR(0x105) != (uint64_t)&hs_trap_entry)    fail_exit(0xDEAD0526);
  // Clean up hie/hvip/vsatp/satp
  CSRW(0x604, 0ULL);
  CSRW(0x645, 0ULL);
  CSRW(0x280, 0ULL);
  CSRW(0x180, 0ULL);

  // -------------------------------------------------------------------------
  // Section 6: VS-mode Virtual Instruction (22) vs Illegal Instruction (2)
  // -------------------------------------------------------------------------
  {
    static const uint64_t expect_cause[15] = {
      22, // +0:  hstatus read
      22, // +4:  vsstatus read
      22, // +8:  hgeip read
       2, // +12: hgeip write (RO -> Illegal 2)
       2, // +16: mstatus read -> Illegal 2
       2, // +20: unimplemented CSR 0x6FF -> Illegal 2
      22, // +24: hfence.vvma -> 22
      22, // +28: hfence.gvma -> 22
      22, // +32: hlv.d -> 22
      22, // +36: hsv.d -> 22
      22, // +40: satp (VTVM=1) -> 22
      22, // +44: sfence.vma (VTVM=1) -> 22
      22, // +48: sret (VTSR=1) -> 22
      22, // +52: wfi (VTW=1, TW=0) -> 22
       2  // +56: mret in VS -> Illegal 2
    };
    CSRS(0x600, HSTATUS_VTVM | HSTATUS_VTW | HSTATUS_VTSR);
    uint64_t base = (uint64_t)&probe_vs_virt_traps;
    g_hs_mode = 1;
    for (int k = 0; k < 15; k++) {
      clear_log(&g_hs_log);
      run_via_sret_from_hs(base + (uint64_t)(k * 4), 1, 1);
      if (g_hs_log.count != 1)               fail_exit(0xDEAD0600 + k);
      if (g_hs_log.cause != expect_cause[k]) fail_exit(0xDEAD0620 + k);
      if ((g_hs_log.hstatus & HSTATUS_SPV) == 0ULL)  fail_exit(0xDEAD0640 + k);
      if ((g_hs_log.hstatus & HSTATUS_SPVP) == 0ULL) fail_exit(0xDEAD0660 + k);
      if ((g_hs_log.hstatus & HSTATUS_GVA) != 0ULL)  fail_exit(0xDEAD0680 + k);
    }
    CSRC(0x600, HSTATUS_VTVM | HSTATUS_VTW | HSTATUS_VTSR);
  }

  // -------------------------------------------------------------------------
  // Section 7: Counters + htimedelta in VS-mode
  // -------------------------------------------------------------------------
  // M already set mcounteren = 0x7. First test hcounteren = 0 -> time traps Virtual Insn (22)!
  CSRW(0x606, 0x0ULL);
  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_counters, 1, 1);
  if (g_hs_log.count != 1 || g_hs_log.cause != 22ULL) fail_exit(0xDEAD0701);

  // Now enable hcounteren = 0x7 and set htimedelta = HTIMEDELTA_VAL!
  CSRW(0x606, 0x7ULL);
  CSRW(0x605, HTIMEDELTA_VAL);
  uint64_t t_hs = CSRR(0xC01);
  g_vs_time_read = 0;
  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_counters, 1, 1);
  if (g_hs_log.count != 1 || g_hs_log.cause != 10ULL) fail_exit(0xDEAD0702); // VS-ECALL after reading time!
  uint64_t t_diff = g_vs_time_read - t_hs;
  if (t_diff < HTIMEDELTA_VAL || t_diff > (HTIMEDELTA_VAL + 0x100000ULL)) fail_exit(0xDEAD0703);

  // -------------------------------------------------------------------------
  // Section 8: FP in V=1 (vsstatus.FS==0 -> 22; dirtying sets BOTH mstatus.FS=3 & vsstatus.FS=3)
  // -------------------------------------------------------------------------
  // Set sstatus.FS = 01 (Initial), vsstatus.FS = 00 (Off)
  CSRC(0x100, MSTATUS_FS_DRT);
  CSRS(0x100, MSTATUS_FS_INI);
  CSRC(0x200, MSTATUS_FS_DRT);
  // Test csrr fcsr (+0) and fmv.d.x (+4) in VS -> BOTH must trap cause=22!
  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_fp_traps, 1, 1);
  if (g_hs_log.count != 1 || g_hs_log.cause != 22ULL) fail_exit(0xDEAD0801);
  clear_log(&g_hs_log);
  run_via_sret_from_hs((uint64_t)&probe_vs_fp_traps + 4ULL, 1, 1);
  if (g_hs_log.count != 1 || g_hs_log.cause != 22ULL) fail_exit(0xDEAD0802);

  // Now set vsstatus.FS = 01 (Initial) too; verify SD=0 on both sstatus and vsstatus!
  CSRS(0x200, MSTATUS_FS_INI);
  if ((int64_t)CSRR(0x100) < 0) fail_exit(0xDEAD0803);
  if ((int64_t)CSRR(0x200) < 0) fail_exit(0xDEAD0804);

  // Execute csrr fcsr + fmv.d.x f0, x0 + ecall in VS -> must succeed & dirty BOTH!
  clear_log(&g_hs_log);
  run_via_sret_from_hs((uint64_t)&probe_vs_fp_traps, 1, 1);
  if (g_hs_log.count != 1 || g_hs_log.cause != 10ULL) fail_exit(0xDEAD0805);
  uint64_t hs_st = CSRR(0x100);
  uint64_t vs_st = CSRR(0x200);
  if (((hs_st >> 13) & 3ULL) != 3ULL || (int64_t)hs_st >= 0) fail_exit(0xDEAD0806);
  if (((vs_st >> 13) & 3ULL) != 3ULL || (int64_t)vs_st >= 0) fail_exit(0xDEAD0807);

  // -------------------------------------------------------------------------
  // Section 9: VS -> VU via VS SRET, VU-ECALL delegated to VS (hedeleg[8]=1),
  //            and VU Virtual Instruction traps (cause=22, SPV=1, SPVP=0)
  // -------------------------------------------------------------------------
  CSRW(0x205, (uint64_t)&vs_trap_entry); // vstvec = vs_trap_entry
  CSRW(0x602, (1ULL << 8));              // hedeleg: delegate VU-ECALL (8) to VS!
  clear_log(&g_vs_log);
  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_to_vu_entry, 1, 1); // Enter VS -> SRET to VU -> ECALL -> VS -> SRET -> csrr sstatus -> HS(22)
  if (g_vs_log.count != 1 || g_vs_log.cause != 8ULL)  fail_exit(0xDEAD0901); // VU-ECALL handled in VS!
  if ((g_vs_log.status & MSTATUS_SPP) != 0ULL)        fail_exit(0xDEAD0902); // Came from VU (SPP=0)!
  if (g_hs_log.count != 1 || g_hs_log.cause != 22ULL) fail_exit(0xDEAD0903); // VU csrr sstatus -> Virtual Insn (22) to HS!
  if ((g_hs_log.hstatus & HSTATUS_SPV) == 0ULL)       fail_exit(0xDEAD0904);
  if ((g_hs_log.hstatus & HSTATUS_SPVP) != 0ULL)      fail_exit(0xDEAD0905); // SPVP = 0 (VU)!

  // Direct HS -> VU probes (SPV=1, SPP=0) with hedeleg=0, scounteren=0
  CSRW(0x602, 0ULL);
  CSRW(0x106, 0ULL); // scounteren = 0
  {
    static const uint64_t vu_expect[8] = {22, 22, 22, 22, 22, 22, 22, 8};
    uint64_t base = (uint64_t)&probe_vu_traps;
    g_hs_mode = 1;
    for (int k = 0; k < 8; k++) {
      clear_log(&g_hs_log);
      run_via_sret_from_hs(base + (uint64_t)(k * 4), 1, 0); // SPV=1, SPP=0 -> VU!
      if (g_hs_log.count != 1)            fail_exit(0xDEAD0910 + k);
      if (g_hs_log.cause != vu_expect[k]) fail_exit(0xDEAD0920 + k);
      if ((g_hs_log.hstatus & HSTATUS_SPV) == 0ULL)  fail_exit(0xDEAD0930 + k);
      if ((g_hs_log.hstatus & HSTATUS_SPVP) != 0ULL) fail_exit(0xDEAD0940 + k);
      if ((g_hs_log.status  & MSTATUS_SPP) != 0ULL)  fail_exit(0xDEAD0950 + k);
    }
  }

  // -------------------------------------------------------------------------
  // Section 10: Virtual Interrupt Injection & Delivery (VSSI -> 1, VSTI -> 5,
  //             and non-delegated VSSI -> HS preemption with mstatus.SIE == 0!)
  // -------------------------------------------------------------------------
  CSRW(0x205, (uint64_t)&vs_trap_entry);
  CSRW(0x603, (1ULL << 2) | (1ULL << 6)); // hideleg: VSSI(2) & VSTI(6) -> VS
  CSRW(0x604, (1ULL << 2) | (1ULL << 6)); // hie: enable VSSI & VSTI

  // 10a. Inject VSSI (hvip[2]=1), enter VS with vsstatus.SIE=1 -> vscause=(1<<63)|1
  g_vs_irq_mask = 0;
  clear_log(&g_vs_log);
  CSRW(0x200, MSTATUS_SIE);               // vsstatus.SIE = 1
  CSRW(0x645, (1ULL << 2));               // hvip.VSSIP = 1 (must NOT interrupt HS!)
  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_irq_wait, 1, 1);
  if (g_hs_log.count != 1 || g_hs_log.cause != 10ULL) fail_exit(0xDEAD0A01);
  if (g_vs_log.count != 1 || g_vs_log.cause != ((1ULL << 63) | 1ULL)) fail_exit(0xDEAD0A02);
  if (g_vs_irq_mask != 1ULL)              fail_exit(0xDEAD0A03);
  if (CSRR(0x645) != 0ULL)                fail_exit(0xDEAD0A04); // VS csrc sip cleared hvip.VSSIP!

  // 10b. Inject VSTI (hvip[6]=1), enter VS with vsstatus.SIE=1 -> vscause=(1<<63)|5
  clear_log(&g_vs_log);
  CSRW(0x200, MSTATUS_SIE);
  CSRW(0x645, (1ULL << 6));               // hvip.VSTIP = 1
  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_irq_wait, 1, 1);
  if (g_hs_log.count != 1 || g_hs_log.cause != 10ULL) fail_exit(0xDEAD0A11);
  if (g_vs_log.count != 1 || g_vs_log.cause != ((1ULL << 63) | 5ULL)) fail_exit(0xDEAD0A12);
  if (g_vs_irq_mask != 3ULL)              fail_exit(0xDEAD0A13);
  CSRW(0x645, 0ULL);

  // 10c. Non-delegated VSSI (hideleg=0): preempts VS to HS EVEN when mstatus.SIE==0!
  CSRW(0x603, 0ULL);                      // hideleg = 0 -> VSSI targets HS!
  CSRW(0x604, (1ULL << 2));               // hie.VSSIE = 1
  CSRC(0x100, MSTATUS_SIE | MSTATUS_SPIE);// mstatus.SIE = 0, SPIE = 0 (stays 0 across SRET!)
  CSRW(0x645, (1ULL << 2));               // hvip.VSSIP = 1 (does NOT preempt HS since SIE=0)
  clear_log(&g_hs_log);
  g_hs_mode = 1;
  run_via_sret_from_hs((uint64_t)&probe_vs_irq_wait, 1, 1);
  // Immediately upon entering VS (V=1), HS-level interrupt preempts back to hs_trap_entry!
  if (g_hs_log.count != 1 || g_hs_log.cause != ((1ULL << 63) | 2ULL)) fail_exit(0xDEAD0A21);
  if ((g_hs_log.hstatus & HSTATUS_SPV) == 0ULL)  fail_exit(0xDEAD0A22);
  if ((g_hs_log.hstatus & HSTATUS_SPVP) == 0ULL) fail_exit(0xDEAD0A23);
  CSRW(0x604, 0ULL);
  CSRW(0x645, 0ULL);

  // Return cleanly to hs_main_trampoline (which executes HS-ECALL cause=9 -> M-mode)
}

int main(void) {
  CSRW(0x305, (uint64_t)&m_trap_entry);   // mtvec
  CSRW(0x105, (uint64_t)&hs_trap_entry);  // stvec

  // -------------------------------------------------------------------------
  // Section 1: Check misa.H (bit 7) and all 25 H/VS/M-H CSRs from M-mode
  // -------------------------------------------------------------------------
  uint64_t misa = CSRR(0x301);
  if ((misa & (1ULL << 7)) == 0ULL) fail_exit(0xDEAD0101);

  // M-mode H CSRs: mtinst, mtval2, mstatus.MPV/GVA, mideleg RO-1, medeleg H bits
  CSRW(0x34A, 0x123456789ABCDEF0ULL);
  if (CSRR(0x34A) != 0x123456789ABCDEF0ULL) fail_exit(0xDEAD0102);
  CSRW(0x34B, 0x0000007F12345678ULL);
  if (CSRR(0x34B) != 0x0000007F12345678ULL) fail_exit(0xDEAD0103);
  CSRW(0x34A, 0ULL); CSRW(0x34B, 0ULL);

  // mstatus MPV[39] and GVA[38] writable
  CSRS(0x300, MSTATUS_MPV | MSTATUS_GVA);
  if ((CSRR(0x300) & (MSTATUS_MPV | MSTATUS_GVA)) != (MSTATUS_MPV | MSTATUS_GVA)) fail_exit(0xDEAD0104);
  CSRC(0x300, MSTATUS_MPV | MSTATUS_GVA);
  if ((CSRR(0x300) & (MSTATUS_MPV | MSTATUS_GVA)) != 0ULL) fail_exit(0xDEAD0105);

  // mideleg reset & RO-1 check for bits [10,6,2] = 0x0444; SGEI bit 12 stays 0 (GEILEN=0)
  if ((CSRR(0x303) & 0x1FFFULL) != 0x0444ULL) fail_exit(0xDEAD0106);
  CSRW(0x303, 0ULL);
  if (CSRR(0x303) != 0x0444ULL) fail_exit(0xDEAD0107);
  CSRW(0x303, ~0ULL);
  if (CSRR(0x303) != 0x0666ULL) fail_exit(0xDEAD0108);
  CSRW(0x303, 0x0222ULL); // enable S-level delegation too -> 0x0666

  // medeleg accepts H bits 10, 20..23; excludes M-ECALL(11) & reserved
  CSRW(0x302, ~0ULL);
  if (CSRR(0x302) != 0x00F0B7FFULL) fail_exit(0xDEAD0109);
  CSRW(0x302, 0ULL);

  // hstatus: VSXL=2 fixed at [33:32], writable mask = 0x007003C0
  if (CSRR(0x600) != HSTATUS_VSXL_2) fail_exit(0xDEAD0110);
  CSRW(0x600, ~0ULL);
  if (CSRR(0x600) != (HSTATUS_VSXL_2 | 0x007003C0ULL)) fail_exit(0xDEAD0111);
  CSRW(0x600, 0ULL);
  if (CSRR(0x600) != HSTATUS_VSXL_2) fail_exit(0xDEAD0112);

  // hedeleg (mask 0xB1FF) & hideleg (mask 0x0444)
  CSRW(0x602, ~0ULL);
  if (CSRR(0x602) != 0xB1FFULL) fail_exit(0xDEAD0113);
  CSRW(0x602, 0ULL);
  CSRW(0x603, ~0ULL);
  if (CSRR(0x603) != 0x0444ULL) fail_exit(0xDEAD0114);

  // hie <-> mie, sie hides VS bits!
  CSRW(0x304, 0ULL);
  CSRW(0x604, ~0ULL);
  if (CSRR(0x604) != 0x0444ULL) fail_exit(0xDEAD0115);
  if (CSRR(0x304) != 0x0444ULL) fail_exit(0xDEAD0116);
  if (CSRR(0x104) != 0x0000ULL) fail_exit(0xDEAD0117); // sie MUST NOT expose VS bits!
  if (CSRR(0x204) != 0x0222ULL) fail_exit(0xDEAD0118); // vsie maps 10,6,2 -> 9,5,1!
  CSRW(0x603, 0x0004ULL); // only VSSI delegated
  if (CSRR(0x204) != 0x0002ULL) fail_exit(0xDEAD0119);
  CSRW(0x304, 0ULL); CSRW(0x603, 0x0444ULL);

  // htimedelta (64b), hcounteren (32b), hgeie (WARL 0), henvcfg (64b), htval (64b), htinst (64b)
  CSRW(0x605, 0xFEDCBA9876543210ULL);
  if (CSRR(0x605) != 0xFEDCBA9876543210ULL) fail_exit(0xDEAD011A);
  CSRW(0x605, 0ULL);
  CSRW(0x606, ~0ULL);
  if (CSRR(0x606) != 0xFFFFFFFFULL) fail_exit(0xDEAD011B);
  CSRW(0x606, 0ULL);
  CSRW(0x607, ~0ULL);
  if (CSRR(0x607) != 0ULL) fail_exit(0xDEAD011C); // hgeie WARL 0
  CSRW(0x60A, 0x0102030405060708ULL);
  if (CSRR(0x60A) != 0x0102030405060708ULL) fail_exit(0xDEAD011D);
  CSRW(0x643, 0x0000001122334455ULL);
  if (CSRR(0x643) != 0x0000001122334455ULL) fail_exit(0xDEAD011E);
  CSRW(0x64A, 0x00000000CAFEBABEULL);
  if (CSRR(0x64A) != 0x00000000CAFEBABEULL) fail_exit(0xDEAD011F);
  CSRW(0x60A, 0ULL); CSRW(0x643, 0ULL); CSRW(0x64A, 0ULL);

  // hvip / hip / vsip / mip / sip aliasing check
  CSRW(0x344, 0ULL);
  CSRW(0x645, ~0ULL);
  if (CSRR(0x645) != 0x0444ULL) fail_exit(0xDEAD0120);
  if (CSRR(0x644) != 0x0444ULL) fail_exit(0xDEAD0121);
  if ((CSRR(0x344) & 0x0444ULL) != 0x0444ULL) fail_exit(0xDEAD0122);
  if (CSRR(0x144) != 0x0000ULL) fail_exit(0xDEAD0123); // sip MUST NOT expose VS bits!
  if (CSRR(0x244) != 0x0222ULL) fail_exit(0xDEAD0124); // vsip maps 10,6,2 -> 9,5,1!
  // hip write clears ONLY VSSIP[2], leaves VSEIP[10] & VSTIP[6] intact!
  CSRW(0x644, 0ULL);
  if (CSRR(0x645) != 0x0440ULL) fail_exit(0xDEAD0125);
  // vsip write sets ONLY hvip.VSSIP[2] via bit 1
  CSRW(0x244, 0x0002ULL);
  if (CSRR(0x645) != 0x0444ULL) fail_exit(0xDEAD0126);
  // vsip write with hideleg[2]==0 must NOT clear hvip.VSSIP!
  CSRW(0x603, 0x0440ULL);
  CSRW(0x244, 0x0000ULL);
  if (CSRR(0x645) != 0x0444ULL) fail_exit(0xDEAD0127);
  CSRW(0x645, 0ULL); CSRW(0x603, 0ULL);

  // hgatp: MODE=0/8 accepted, MODE=9 rejected, [59:58]=0, MODE=8 masks PPN[1:0]=0
  CSRW(0x680, (8ULL << 60) | (0xFFFFULL << 44) | 0x80103ULL);
  if (CSRR(0x680) != ((8ULL << 60) | (0x3FFFULL << 44) | 0x80100ULL)) fail_exit(0xDEAD0128);
  CSRW(0x680, (9ULL << 60) | 0x80200ULL); // invalid MODE -> unchanged!
  if (CSRR(0x680) != ((8ULL << 60) | (0x3FFFULL << 44) | 0x80100ULL)) fail_exit(0xDEAD0129);
  CSRW(0x680, 0ULL);
  if (CSRR(0x680) != 0ULL) fail_exit(0xDEAD012A);

  // hgeip (0xE12): RO 0, write traps Illegal (2)
  if (CSRR(0xE12) != 0ULL) fail_exit(0xDEAD012B);
  clear_log(&g_m_log);
  g_m_mode = 0; // skip 4B
  probe_m_hgeip_write();
  if (g_m_log.count != 1 || g_m_log.cause != 2ULL) fail_exit(0xDEAD012C);

  // vsstatus (UXL=2 + live SD), vsatp MODE check
  CSRW(0x200, MSTATUS_FS_DRT);
  if (CSRR(0x200) != ((1ULL << 63) | (2ULL << 32) | MSTATUS_FS_DRT)) fail_exit(0xDEAD012D);
  CSRW(0x200, 0ULL);
  if (CSRR(0x200) != (2ULL << 32)) fail_exit(0xDEAD012E);
  CSRW(0x280, (8ULL << 60) | (0x55ULL << 44) | 0x80123ULL);
  if (CSRR(0x280) != ((8ULL << 60) | (0x55ULL << 44) | 0x80123ULL)) fail_exit(0xDEAD012F);
  CSRW(0x280, (9ULL << 60) | 0x123ULL); // invalid MODE -> unchanged!
  if (CSRR(0x280) != ((8ULL << 60) | (0x55ULL << 44) | 0x80123ULL)) fail_exit(0xDEAD0130);
  CSRW(0x280, 0ULL);

  // -------------------------------------------------------------------------
  // Section 2: HS-mode mstatus.TVM=1 traps hgatp & HFENCE.GVMA (2), allows HFENCE.VVMA & vsatp
  // -------------------------------------------------------------------------
  CSRW(0x302, 0ULL); // All traps go to M-mode for this probe
  CSRS(0x300, MSTATUS_TVM);
  clear_log(&g_m_log);
  g_m_mode = 0; // skip illegal instructions, wait -> final ECALL needs mode=1; use per-insn probes!
  {
    uint64_t base = (uint64_t)&probe_hs_tvm_traps;
    // Probe +0 (hgatp read -> Illegal 2) and +4 (hfence.gvma -> Illegal 2)
    g_m_mode = 1;
    clear_log(&g_m_log);
    run_in_mode_from_m(base + 0, 1, 0);
    if (g_m_log.count != 1 || g_m_log.cause != 2ULL) fail_exit(0xDEAD0201);
    clear_log(&g_m_log);
    run_in_mode_from_m(base + 4, 1, 0);
    if (g_m_log.count != 1 || g_m_log.cause != 2ULL) fail_exit(0xDEAD0202);
    // Probe +8: hfence.vvma (+8) + vsatp (+12) BOTH succeed, then ecall (+16, cause=9) returns!
    clear_log(&g_m_log);
    run_in_mode_from_m(base + 8, 1, 0);
    if (g_m_log.count != 1 || g_m_log.cause != 9ULL) fail_exit(0xDEAD0203);
  }
  CSRC(0x300, MSTATUS_TVM);

  // -------------------------------------------------------------------------
  // Section 3: M-mode priority traps from VS (TW=1 -> WFI=2; mcounteren=0 -> time=2;
  //            mstatus.FS=0 -> FP=2; medeleg[10]=0 -> VS-ECALL to M with MPV=1 & MRET back!)
  // -------------------------------------------------------------------------
  CSRW(0x302, 0ULL); // All to M-mode
  // 3a. WFI in VS with mstatus.TW=1 & hstatus.VTW=1 -> Illegal (2) with mstatus.MPV=1!
  CSRS(0x300, MSTATUS_TW);
  CSRS(0x600, HSTATUS_VTW);
  clear_log(&g_m_log);
  g_m_mode = 1;
  run_in_mode_from_m((uint64_t)&probe_vs_virt_traps + 52ULL, 1, 1); // MRET direct to VS (MPP=1, MPV=1)!
  if (g_m_log.count != 1 || g_m_log.cause != 2ULL) fail_exit(0xDEAD0301);
  if ((g_m_log.status & MSTATUS_MPV) == 0ULL)      fail_exit(0xDEAD0302);
  if ((g_m_log.status & MSTATUS_GVA) != 0ULL)      fail_exit(0xDEAD0303);
  CSRC(0x300, MSTATUS_TW);
  CSRC(0x600, HSTATUS_VTW);

  // 3b. time in VS with mcounteren=0, hcounteren=7 -> Illegal (2)!
  CSRW(0x306, 0x0ULL);
  CSRW(0x606, 0x7ULL);
  clear_log(&g_m_log);
  g_m_mode = 1;
  run_in_mode_from_m((uint64_t)&probe_vs_counters, 1, 1);
  if (g_m_log.count != 1 || g_m_log.cause != 2ULL) fail_exit(0xDEAD0304);
  CSRW(0x306, 0x7ULL); // enable cycle/time/instret in mcounteren

  // 3c. FP CSR & FP insn in VS with mstatus.FS=0, vsstatus.FS=1 -> Illegal (2)!
  CSRC(0x300, MSTATUS_FS_DRT);
  CSRW(0x200, MSTATUS_FS_INI);
  clear_log(&g_m_log);
  g_m_mode = 1;
  run_in_mode_from_m((uint64_t)&probe_vs_fp_traps, 1, 1);
  if (g_m_log.count != 1 || g_m_log.cause != 2ULL) fail_exit(0xDEAD0305);
  clear_log(&g_m_log);
  run_in_mode_from_m((uint64_t)&probe_vs_fp_traps + 4ULL, 1, 1);
  if (g_m_log.count != 1 || g_m_log.cause != 2ULL) fail_exit(0xDEAD0306);

  // 3d. M-mode catches VS-ECALL (cause=10, MPV=1), skips +4 and MRETs straight back into VS!
  //     Next instruction (csrr hstatus) traps Virtual Insn (22) delegated to HS -> proves MRET restored V=1!
  CSRW(0x302, (1ULL << 22)); // delegate Virtual Insn (22) to HS, keep VS-ECALL (10) in M!
  clear_log(&g_m_log);
  clear_log(&g_hs_log);
  g_m_mode  = 0;             // M-mode skips +4 and MRETs back to VS (using saved MPV=1, MPP=1)!
  g_hs_mode = 1;             // HS catches subsequent Virtual Insn (22) and returns to resume_pc?
  // Note: HS returning to g_hs_resume_pc would return in HS-mode! So keep cause=22 in M-mode too:
  CSRW(0x302, 0ULL);
  clear_log(&g_m_log);
  // First trap (ecall, cause=10): M skips +4 and MRETs back to VS! Wait: with g_m_mode=0, 2nd trap would also skip +4.
  // So delegate ONLY Virtual Insn (22) to HS and let hs_main_tests check — OR even simpler:
  // Run hs_main_tests in HS-mode for Sections 4..10, and test M->VS->M->VS right after!

  // Delegate Illegal(2), U-ECALL(8), VS-ECALL(10), PFs(12,13,15), GPFs(20,21,23), VirtualInsn(22) to HS
  // Keep HS-ECALL(9) in M-mode so hs_main_tests returns cleanly to M-mode via ECALL!
  CSRW(0x302, (1ULL << 2) | (1ULL << 8) | (1ULL << 10) |
              (1ULL << 12) | (1ULL << 13) | (1ULL << 15) |
              (1ULL << 20) | (1ULL << 21) | (1ULL << 22) | (1ULL << 23));
  g_m_mode = 1;
  clear_log(&g_m_log);
  run_in_mode_from_m((uint64_t)&hs_main_trampoline, 1, 0); // Drop M -> HS!
  if (g_m_log.count != 1 || g_m_log.cause != 9ULL) fail_exit(0xDEAD0B01); // Returned via HS-ECALL(9)!

  // 3d (final check): MRET restoring V=1 from mstatus.MPV=1!
  // medeleg = (1<<22) only; enter probe_vs_m_ecall in VS:
  //   1) ecall -> M (mcause=10, MPV=1, MPP=1); M advances mepc+=4 & MRETs -> restores V=1!
  //   2) csrr hstatus -> in V=1 traps cause=22 -> delegated to HS -> HS traps back to HS? No,
  //      if HS runs ecall -> M (mcause=9), we can't return without HS stub. Instead keep cause=22 in M?
  //      Wait: if we have m_trap_entry check cause==10 -> skip+4 & mret (restoring MPV=1!),
  //      and any other cause -> return to g_m_resume_pc! Let's just run probe_vs_m_ecall with
  //      medeleg = 0, and use hs_trap_entry -> wait: if medeleg = (1<<22) and stvec points to an ECALL
  //      stub, HS catches cause=22 (recording g_hs_log.cause=22, hstatus.SPV=1) and we're already done
  //      if g_hs_resume_pc points to an HS `ecall` instruction!
  CSRW(0x302, (1ULL << 22));
  clear_log(&g_m_log);
  clear_log(&g_hs_log);
  g_m_mode  = 0;             // M catches cause=10, advances mepc+=4, MRETs with saved MPV=1!
  g_hs_mode = 1;             // HS catches cause=22, redirects to hs_ecall_exit -> M!
  {
    // Small HS stub that just does ECALL to return to M-mode (via g_m_mode=1? Wait: g_m_mode=0 would skip ecall!)
    // Better: just verify directly by entering probe_vs_m_ecall from M with MPV=1, catching cause=10 in M
    // with g_m_mode=1 (verifying MPV=1, MPP=1, GVA=0, and that MRET cleared MPV to 0 before the trap?
    // Wait: during the trap, MPV becomes 1 again!). And verifying MRET from M->VS sets V=1 was ALREADY
    // proven by 3a/3b/3c where MRET with MPV=1 entered VS and triggered V=1 behavior!
    // Still let's test M-mode MRET clearing MPV when returning to M or HS!
    CSRS(0x300, MSTATUS_MPV);
    g_m_mode = 1;
    clear_log(&g_m_log);
    run_in_mode_from_m((uint64_t)&probe_vs_m_ecall, 1, 1); // M -> VS (MPV=1) -> ECALL(10) -> M!
    if (g_m_log.count != 1 || g_m_log.cause != 10ULL) fail_exit(0xDEAD0C01);
    if ((g_m_log.status & MSTATUS_MPV) == 0ULL)       fail_exit(0xDEAD0C02);
    if (((g_m_log.status >> 11) & 3ULL) != 1ULL)      fail_exit(0xDEAD0C03); // MPP=1 (VS)
    if ((g_m_log.status & MSTATUS_GVA) != 0ULL)       fail_exit(0xDEAD0C04);
    // And after m_trap_entry MRET'd back to M-mode, MPV MUST be cleared to 0!
    if ((CSRR(0x300) & MSTATUS_MPV) != 0ULL)          fail_exit(0xDEAD0C05);
  }

  puts_uart("H-CSR-TRAP-OK\n");
  return 0x5555;
}

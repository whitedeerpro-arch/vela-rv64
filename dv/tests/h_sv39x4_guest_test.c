// SPDX-License-Identifier: MIT
// Vela-RV64 RISC-V H v1.0 Sv39x4 2-Stage Mini-Hypervisor, Guest VS/VU,
// Guest Page Fault (20/21/23), All 13 HLV/HLVX/HSV, and Multi-VMID/ASID HFENCE Test.
// Compiles cleanly under base RV64_MARCH (no -march=..._h required).
// Returns 0x5555 on PASS, distinct 0xDEADxxxx error codes on FAIL.

#include <stdint.h>

#define UART0_BASE  0x10000000ULL
#define SYSCON_BASE 0x10002000ULL

static inline void uart_putc(char c) { *(volatile uint8_t *)UART0_BASE = (uint8_t)c; }
static void puts_uart(const char *s) { while (*s) uart_putc(*s++); }
static inline void fail_exit(uint32_t code) {
  *(volatile uint32_t *)SYSCON_BASE = code;
  for (;;) {}
}

#define CSRR(csr) ({ uint64_t __v; __asm__ volatile("csrr %0, " #csr : "=r"(__v)); __v; })
#define CSRW(csr, v) do { uint64_t __v = (uint64_t)(v); __asm__ volatile("csrw " #csr ", %0" :: "r"(__v) : "memory"); } while (0)
#define CSRS(csr, v) do { uint64_t __v = (uint64_t)(v); __asm__ volatile("csrs " #csr ", %0" :: "r"(__v) : "memory"); } while (0)
#define CSRC(csr, v) do { uint64_t __v = (uint64_t)(v); __asm__ volatile("csrc " #csr ", %0" :: "r"(__v) : "memory"); } while (0)

#define PTE_V (1ULL << 0)
#define PTE_R (1ULL << 1)
#define PTE_W (1ULL << 2)
#define PTE_X (1ULL << 3)
#define PTE_U (1ULL << 4)
#define PTE_G (1ULL << 5)
#define PTE_A (1ULL << 6)
#define PTE_D (1ULL << 7)

#define HSTATUS_GVA  (1ULL << 6)
#define HSTATUS_SPV  (1ULL << 7)
#define HSTATUS_SPVP (1ULL << 8)
#define HSTATUS_HU   (1ULL << 9)
#define SSTATUS_SUM  (1ULL << 18)
#define SSTATUS_MXR  (1ULL << 19)

static inline uint64_t mk_pte(uint64_t pa, uint64_t flags) {
  return ((pa >> 12) << 10) | flags;
}

static inline void hfence_vvma_all(void) {
  __asm__ volatile(".insn r 0x73, 0, 0x11, x0, x0, x0" ::: "memory");
}
static inline void hfence_vvma(uint64_t va, uint64_t asid) {
  __asm__ volatile(".insn r 0x73, 0, 0x11, x0, %0, %1" :: "r"(va), "r"(asid) : "memory");
}
static inline void hfence_gvma_all(void) {
  __asm__ volatile(".insn r 0x73, 0, 0x31, x0, x0, x0" ::: "memory");
}
static inline void hfence_gvma(uint64_t gpa_sh2, uint64_t vmid) {
  __asm__ volatile(".insn r 0x73, 0, 0x31, x0, %0, %1" :: "r"(gpa_sh2), "r"(vmid) : "memory");
}

// All 13 Hypervisor Virtual-Machine Load/Store wrappers (base RV64_MARCH compatible)
static inline uint64_t hlv_b(uint64_t va)   { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x30, %0, %1, x0" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlv_bu(uint64_t va)  { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x30, %0, %1, x1" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlv_h(uint64_t va)   { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x32, %0, %1, x0" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlv_hu(uint64_t va)  { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x32, %0, %1, x1" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlvx_hu(uint64_t va) { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x32, %0, %1, x3" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlv_w(uint64_t va)   { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x34, %0, %1, x0" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlv_wu(uint64_t va)  { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x34, %0, %1, x1" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlvx_wu(uint64_t va) { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x34, %0, %1, x3" : "=r"(r) : "r"(va) : "memory"); return r; }
static inline uint64_t hlv_d(uint64_t va)   { uint64_t r; __asm__ volatile(".insn r 0x73, 4, 0x36, %0, %1, x0" : "=r"(r) : "r"(va) : "memory"); return r; }

static inline void hsv_b(uint64_t va, uint64_t v) { __asm__ volatile(".insn r 0x73, 4, 0x31, x0, %0, %1" :: "r"(va), "r"(v) : "memory"); }
static inline void hsv_h(uint64_t va, uint64_t v) { __asm__ volatile(".insn r 0x73, 4, 0x33, x0, %0, %1" :: "r"(va), "r"(v) : "memory"); }
static inline void hsv_w(uint64_t va, uint64_t v) { __asm__ volatile(".insn r 0x73, 4, 0x35, x0, %0, %1" :: "r"(va), "r"(v) : "memory"); }
static inline void hsv_d(uint64_t va, uint64_t v) { __asm__ volatile(".insn r 0x73, 4, 0x37, x0, %0, %1" :: "r"(va), "r"(v) : "memory"); }

// ============================================================================
// Host Physical Memory Layout (within 16 MiB RAM 0x8000_0000..0x80FF_FFFF)
// ============================================================================
#define S2_VM1_L2       0x80100000ULL  // 16 KiB aligned root table (PPN=0x80100)
#define S2_VM1_L1_CODE  0x80104000ULL
#define S2_VM1_L1_LOW   0x80105000ULL
#define S2_VM1_L0_DATA  0x80106000ULL
#define S2_VM1_L1_HIGH  0x80107000ULL
#define S2_VM1_L0_HIGH  0x80108000ULL

#define S2_VM2_L2       0x8010C000ULL  // 16 KiB aligned root table (PPN=0x8010C)
#define S2_VM2_L1_CODE  0x80110000ULL
#define S2_VM2_L1_LOW   0x80111000ULL
#define S2_VM2_L0_DATA  0x80112000ULL

#define HPA_G1_DATA0    0x80120000ULL
#define HPA_G1_S1_L2    0x80121000ULL
#define HPA_G1_S1_L1_C  0x80122000ULL
#define HPA_G1_S1_L1_D  0x80123000ULL
#define HPA_G1_S1_L0_D  0x80124000ULL
#define HPA_G1_XONLY    0x80125000ULL
#define HPA_G1_RO       0x80126000ULL
#define HPA_G1_NOEXEC   0x80128000ULL
#define HPA_G1_USTACK   0x80129000ULL
#define HPA_G1_UCODE    0x8012A000ULL
#define HPA_G1_HLV      0x8012B000ULL
#define HPA_G1_HIGH41   0x8012D000ULL
#define HPA_G1_REMAP    0x8012E000ULL
#define HPA_G1_S1_L0_A2 0x8012F000ULL
#define HPA_G1_S1_L2_A2 0x80130000ULL
#define HPA_G1_S1_L1_A2 0x80131000ULL
#define HPA_G1_ASID2_D  0x80132000ULL
#define HPA_G2_DATA0    0x80133000ULL
#define HPA_SUPER2M     0x80400000ULL

// Guest Physical Addresses (GPA)
#define GPA_DATA0       0x40000000ULL
#define GPA_S1_L2       0x40001000ULL
#define GPA_S1_L1_C     0x40002000ULL
#define GPA_S1_L1_D     0x40003000ULL
#define GPA_S1_L0_D     0x40004000ULL
#define GPA_XONLY       0x40005000ULL
#define GPA_RO          0x40006000ULL
#define GPA_UNMAPPED    0x40007000ULL  // Unmapped in Stage-2!
#define GPA_NOEXEC      0x40008000ULL  // RW, X=0 in Stage-2!
#define GPA_USTACK      0x40009000ULL
#define GPA_UCODE       0x4000A000ULL
#define GPA_HLV         0x4000B000ULL
#define GPA_BAD_S1PT    0x4000C000ULL  // Unmapped in Stage-2 (Stage-1 PTE fetch GPF)!
#define GPA_S1_L0_A2    0x4000D000ULL
#define GPA_S1_L2_A2    0x4000E000ULL
#define GPA_S1_L1_A2    0x4000F000ULL
#define GPA_ASID2_D     0x40010000ULL
#define GPA_HIGH41      0x10040000000ULL // 41-bit GPA (> 1 TiB, VPN2 = 0x401 = 1025!)
#define GPA_SUPER2M     0x80400000ULL

// Guest Virtual Addresses (GVA, VPN2=0, VPN1=0x100 -> 0x2000_0000)
#define GVA_DATA0       0x20000000ULL  // VS-only RW (U=0) -> GPA_DATA0
#define GVA_XONLY       0x20001000ULL  // X-only at BOTH S1 & S2 -> GPA_XONLY
#define GVA_S2_RO       0x20002000ULL  // RW at S1, RO at S2 -> Store GPF (23)
#define GVA_S2_UNMAP    0x20003000ULL  // RWX at S1, UNMAPPED at S2 -> Load/Insn GPF (21/20)
#define GVA_S1_UNMAP    0x20004000ULL  // UNMAPPED at S1 -> Stage-1 PF (13/15) delegated to VS!
#define GVA_USTACK      0x20005000ULL  // U=1 RW -> GPA_USTACK
#define GVA_UCODE       0x20006000ULL  // U=1 RX -> GPA_UCODE
#define GVA_HLV         0x20007000ULL  // U=1 RW -> GPA_HLV
#define GVA_HIGH41      0x20008000ULL  // VS RW -> GPA_HIGH41 (> 1 TiB!)
#define GVA_S2_NOEXEC   0x20009000ULL  // RWX at S1, X=0 at S2 -> Insn GPF (20) / HLVX GPF (21)
#define GVA_S2_XONLY_R  0x2000A000ULL  // R|X at S1, X-only at S2 -> tests mstatus.MXR vs vsstatus.MXR!
#define GVA_BAD_S1PT    0x20200000ULL  // VPN1=0x101 -> points to unmapped GPA_BAD_S1PT!
#define GVA_SUPER2M     0x80400000ULL  // 2M-on-2M nested superpage

typedef struct {
  uint64_t count;
  uint64_t cause;
  uint64_t epc;
  uint64_t tval;
  uint64_t htval;
  uint64_t htinst;
  uint64_t hstatus;
  uint64_t sstatus;
} trap_rec_t;

volatile trap_rec_t g_m_rec  __attribute__((aligned(64)));
volatile trap_rec_t g_hs_rec __attribute__((aligned(64)));
volatile trap_rec_t g_vs_rec __attribute__((aligned(64)));

volatile uint64_t g_m_resume_pc  = 0;
volatile uint64_t g_hs_mode      = 0; // 0 = skip 4B & return; 1 = return to g_hs_resume_pc in HS
volatile uint64_t g_hs_resume_pc = 0;
volatile uint64_t g_vs_resume_pc = 0;
volatile uint64_t g_vs_pf_count  = 0;
volatile uint64_t g_vu_ecall_val = 0;
volatile uint64_t g_guest_out    = 0;
volatile uint64_t g_u_hlv_out    = 0;
volatile uint64_t g_scratch_m[4];
volatile uint64_t g_scratch_hs[4];
volatile uint64_t g_scratch_vs[4];

static void zero_page(uint64_t pa) {
  volatile uint64_t *p = (volatile uint64_t *)pa;
  for (int i = 0; i < 512; i++) p[i] = 0;
}
static void clear_rec(volatile trap_rec_t *r) {
  r->count = 0; r->cause = 0; r->epc = 0; r->tval = 0;
  r->htval = 0; r->htinst = 0; r->hstatus = 0; r->sstatus = 0;
}

extern void m_trap_handler(void);
extern void hs_trap_handler(void);
extern void vs_trap_handler(void);
extern void run_hs_from_m(uint64_t fn_pc);
extern void run_guest_via_sret(uint64_t target_pc, uint64_t spv, uint64_t spp, uint64_t arg0);
extern void run_vu_from_vs(uint64_t vu_pc, uint64_t vu_sp);
extern void hs_hypervisor_trampoline(void);
extern void guest_vs_trampoline(void);
extern void guest_probe_store(void);
extern void guest_probe_load(void);
extern void guest_probe_read_val(void);
extern void vu_user_blob_start(void);
extern void vu_user_blob_end(void);
extern uint64_t hs_probe_hlv_fault(uint64_t va);
extern uint64_t hs_probe_hlvx_fault(uint64_t va);
extern void u_probe_hlv_hsv_ok(void);
extern void u_probe_hlv_illegal(void);

__asm__(
  ".section .text\n"
  ".option push\n"
  ".option norvc\n"

  // M-Mode Trap Handler (returns to g_m_resume_pc in M-mode)
  ".balign 4\n"
  ".global m_trap_handler\n"
  "m_trap_handler:\n"
  "  csrw 0x340, t0\n"
  "  la   t0, g_scratch_m\n"
  "  sd   t1, 0(t0)\n"
  "  sd   t2, 8(t0)\n"
  "  la   t1, g_m_rec\n"
  "  ld   t2, 0(t1)\n"
  "  addi t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  csrr t2, 0x342\n" "  sd t2,  8(t1)\n"
  "  csrr t2, 0x341\n" "  sd t2, 16(t1)\n"
  "  csrr t2, 0x343\n" "  sd t2, 24(t1)\n"
  "  csrr t2, 0x34B\n" "  sd t2, 32(t1)\n"
  "  la   t2, g_m_resume_pc\n"
  "  ld   t2, 0(t2)\n"
  "  csrw 0x341, t2\n"
  "  li   t2, (3 << 11)\n"
  "  csrs 0x300, t2\n"
  "  li   t2, 1\n"
  "  slli t2, t2, 39\n"
  "  csrc 0x300, t2\n"
  "  ld   t1, 0(t0)\n"
  "  ld   t2, 8(t0)\n"
  "  csrr t0, 0x340\n"
  "  mret\n"

  // HS-Mode Trap Handler
  ".balign 4\n"
  ".global hs_trap_handler\n"
  "hs_trap_handler:\n"
  "  csrw 0x140, t0\n"
  "  la   t0, g_scratch_hs\n"
  "  sd   t1, 0(t0)\n"
  "  sd   t2, 8(t0)\n"
  "  la   t1, g_hs_rec\n"
  "  ld   t2, 0(t1)\n"
  "  addi t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  csrr t2, 0x142\n" "  sd t2,  8(t1)\n" // scause
  "  csrr t2, 0x141\n" "  sd t2, 16(t1)\n" // sepc
  "  csrr t2, 0x143\n" "  sd t2, 24(t1)\n" // stval
  "  csrr t2, 0x643\n" "  sd t2, 32(t1)\n" // htval
  "  csrr t2, 0x64A\n" "  sd t2, 40(t1)\n" // htinst
  "  csrr t2, 0x600\n" "  sd t2, 48(t1)\n" // hstatus
  "  csrr t2, 0x100\n" "  sd t2, 56(t1)\n" // sstatus
  "  la   t2, g_hs_mode\n"
  "  ld   t2, 0(t2)\n"
  "  bnez t2, 1f\n"
  // mode == 0: skip faulting 4-byte instruction in place (e.g. HS-mode HLV fault probe!)
  "  csrr t2, 0x141\n"
  "  addi t2, t2, 4\n"
  "  csrw 0x141, t2\n"
  "  j    2f\n"
  "1:\n"
  // mode == 1: return to g_hs_resume_pc in HS-mode (SPP=1, SPV=0)
  "  la   t2, g_hs_resume_pc\n"
  "  ld   t2, 0(t2)\n"
  "  csrw 0x141, t2\n"
  "  li   t2, (1 << 8)\n"
  "  csrs 0x100, t2\n"
  "  li   t2, (1 << 7)\n"
  "  csrc 0x600, t2\n"
  "2:\n"
  "  ld   t1, 0(t0)\n"
  "  ld   t2, 8(t0)\n"
  "  csrr t0, 0x140\n"
  "  sret\n"

  // VS-Mode Trap Handler (handles Stage-1 PF=13/15 by skipping +4, VU-ECALL=8 by returning to VS!)
  ".balign 4\n"
  ".global vs_trap_handler\n"
  "vs_trap_handler:\n"
  "  csrw 0x140, t0\n"             // aliased vsscratch
  "  la   t0, g_scratch_vs\n"
  "  sd   t1, 0(t0)\n"
  "  sd   t2, 8(t0)\n"
  "  la   t1, g_vs_rec\n"
  "  ld   t2, 0(t1)\n"
  "  addi t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  csrr t2, 0x142\n" "  sd t2,  8(t1)\n" // vscause
  "  csrr t2, 0x141\n" "  sd t2, 16(t1)\n" // vsepc
  "  csrr t2, 0x143\n" "  sd t2, 24(t1)\n" // vstval
  "  csrr t2, 0x100\n" "  sd t2, 56(t1)\n" // vsstatus
  // If vscause == 8 (VU-ECALL): record a0 into g_vu_ecall_val and return to g_vs_resume_pc in VS (SPP=1)
  "  csrr t2, 0x142\n"
  "  li   t1, 8\n"
  "  bne  t2, t1, 10f\n"
  "  la   t1, g_vu_ecall_val\n"
  "  sd   a0, 0(t1)\n"
  "  la   t2, g_vs_resume_pc\n"
  "  ld   t2, 0(t2)\n"
  "  csrw 0x141, t2\n"
  "  li   t2, (1 << 8)\n"          // vsstatus.SPP = 1 (return to VS!)
  "  csrs 0x100, t2\n"
  "  j    11f\n"
  "10:\n"
  // Stage-1 Page Fault (13/15): increment g_vs_pf_count, advance vsepc += 4, resume faulting mode
  "  la   t1, g_vs_pf_count\n"
  "  ld   t2, 0(t1)\n"
  "  addi t2, t2, 1\n"
  "  sd   t2, 0(t1)\n"
  "  csrr t2, 0x141\n"
  "  addi t2, t2, 4\n"
  "  csrw 0x141, t2\n"
  "11:\n"
  "  ld   t1, 0(t0)\n"
  "  ld   t2, 8(t0)\n"
  "  csrr t0, 0x140\n"
  "  sret\n"

  // Drop M -> HS cleanly and return when HS executes ECALL
  ".balign 4\n"
  ".global hs_hypervisor_trampoline\n"
  "hs_hypervisor_trampoline:\n"
  "  call hs_hypervisor_main\n"
  "  ecall\n"
  "  j    hs_hypervisor_trampoline\n"

  ".balign 4\n"
  ".global run_hs_from_m\n"
  "run_hs_from_m:\n"
  "  addi sp, sp, -16\n"
  "  sd   ra, 0(sp)\n"
  "  la   t0, 1f\n"
  "  la   t1, g_m_resume_pc\n"
  "  sd   t0, 0(t1)\n"
  "  csrw 0x341, a0\n"
  "  csrr t2, 0x300\n"
  "  li   t3, (3 << 11)\n"
  "  not  t3, t3\n"
  "  and  t2, t2, t3\n"
  "  li   t3, (1 << 11)\n"          // MPP = HS (1)
  "  or   t2, t2, t3\n"
  "  csrw 0x300, t2\n"
  "  mret\n"
  ".balign 4\n"
  "1:\n"
  "  ld   ra, 0(sp)\n"
  "  addi sp, sp, 16\n"
  "  ret\n"

  // void run_guest_via_sret(uint64_t target_pc [a0], uint64_t spv [a1], uint64_t spp [a2], uint64_t arg0 [a3])
  ".balign 4\n"
  ".global run_guest_via_sret\n"
  "run_guest_via_sret:\n"
  "  addi sp, sp, -16\n"
  "  sd   ra, 0(sp)\n"
  "  la   t0, 1f\n"
  "  la   t1, g_hs_resume_pc\n"
  "  sd   t0, 0(t1)\n"
  "  csrw 0x141, a0\n"
  "  li   t2, (1 << 7)\n"
  "  csrc 0x600, t2\n"
  "  beqz a1, 2f\n"
  "  csrs 0x600, t2\n"
  "2:\n"
  "  li   t2, (1 << 8)\n"
  "  csrc 0x100, t2\n"
  "  beqz a2, 3f\n"
  "  csrs 0x100, t2\n"
  "3:\n"
  "  mv   a0, a3\n"                 // pass arg0 in a0 to guest probe!
  "  sret\n"
  ".balign 4\n"
  "1:\n"
  "  ld   ra, 0(sp)\n"
  "  addi sp, sp, 16\n"
  "  ret\n"

  // VS -> VU entry: saves VS sp/ra, sets VU sp=a1 & vsepc=a0, SRETs to VU; returns on VU ECALL!
  ".balign 4\n"
  ".global run_vu_from_vs\n"
  "run_vu_from_vs:\n"
  "  addi sp, sp, -32\n"
  "  sd   ra,  0(sp)\n"
  "  sd   s0,  8(sp)\n"
  "  la   t0, 1f\n"
  "  la   t1, g_vs_resume_pc\n"
  "  sd   t0, 0(t1)\n"
  "  mv   s0, sp\n"                 // preserve VS sp across VU execution in s0 (VU won't touch s0!)
  "  csrw 0x141, a0\n"              // vsepc = vu_pc
  "  li   t2, (1 << 8)\n"
  "  csrc 0x100, t2\n"              // vsstatus.SPP = 0 (VU)
  "  mv   sp, a1\n"                 // VU user stack pointer
  "  sret\n"
  ".balign 4\n"
  "1:\n"
  "  mv   sp, s0\n"
  "  ld   ra,  0(sp)\n"
  "  ld   s0,  8(sp)\n"
  "  addi sp, sp, 32\n"
  "  ret\n"

  // Guest VS main trampoline
  ".balign 4\n"
  ".global guest_vs_trampoline\n"
  "guest_vs_trampoline:\n"
  "  call guest_vs_main\n"
  "  ecall\n"                       // VS-ECALL (cause=10) -> HS!
  "  j    guest_vs_trampoline\n"

  // Guest probes (a0 = target GVA/GPA)
  ".balign 4\n"
  ".global guest_probe_store\n"
  "guest_probe_store:\n"
  "  li   t0, 0x12345678\n"
  "  sd   t0, 0(a0)\n"              // May trigger Store GPF (23)!
  "  ecall\n"

  ".balign 4\n"
  ".global guest_probe_load\n"
  "guest_probe_load:\n"
  "  ld   t0, 0(a0)\n"              // May trigger Load GPF (21)!
  "  la   t1, g_guest_out\n"
  "  sd   t0, 0(t1)\n"
  "  ecall\n"

  // Position-independent VU User Process Blob (copied to HPA_G1_UCODE, runs at GVA 0x2000_6000!)
  ".balign 4\n"
  ".global vu_user_blob_start\n"
  "vu_user_blob_start:\n"
  // Write/read VU user stack (0x2000_5F00)
  "  li   t0, 0x13572468\n"
  "  sd   t0, -8(sp)\n"
  "  ld   t1, -8(sp)\n"
  // Deliberately attempt load from VS-only U=0 page (0x2000_0000) -> Stage-1 Load PF (13) to VS!
  "  lui  t2, 0x20000\n"
  "  ld   t3, 0(t2)\n"              // Trapped by VS vs_trap_handler (increments g_vs_pf_count & skips +4)!
  // Compute return checksum in a0 = t1 ^ 0x5A5A5A5A and ECALL to VS!
  "  li   t2, 0x5A5A5A5A\n"
  "  xor  a0, t1, t2\n"
  "  ecall\n"                       // VU-ECALL (cause=8) -> VS!
  "  j    vu_user_blob_start\n"
  ".global vu_user_blob_end\n"
  "vu_user_blob_end:\n"

  // HS-mode single-instruction HLV / HLVX fault probes (g_hs_mode=0 skips +4 in place!)
  ".balign 4\n"
  ".global hs_probe_hlv_fault\n"
  "hs_probe_hlv_fault:\n"
  "  .insn r 0x73, 4, 0x34, a0, a0, x1\n" // hlv.wu a0, (a0)
  "  ret\n"

  ".balign 4\n"
  ".global hs_probe_hlvx_fault\n"
  "hs_probe_hlvx_fault:\n"
  "  .insn r 0x73, 4, 0x34, a0, a0, x3\n" // hlvx.wu a0, (a0)
  "  ret\n"

  // U-mode (V=0) probes for hstatus.HU=1 (succeeds) and hstatus.HU=0 (Illegal 2)
  ".balign 4\n"
  ".global u_probe_hlv_hsv_ok\n"
  "u_probe_hlv_hsv_ok:\n"
  // a0 = GVA_HLV (0x2000_7000, U=1 page!)
  "  li   t0, 0x0123456789ABCDEF\n"
  "  .insn r 0x73, 4, 0x37, x0, a0, t0\n" // hsv.d t0, (a0)
  "  .insn r 0x73, 4, 0x36, t1, a0, x0\n" // hlv.d t1, (a0)
  "  la   t2, g_u_hlv_out\n"
  "  sd   t1, 0(t2)\n"
  "  ecall\n"                             // U-ECALL (8) -> HS

  ".balign 4\n"
  ".global u_probe_hlv_illegal\n"
  "u_probe_hlv_illegal:\n"
  "  .insn r 0x73, 4, 0x36, t1, a0, x0\n" // hlv.d with HU=0 -> Illegal (2)
  "  ecall\n"

  ".option pop\n"
);

// ============================================================================
// Guest VS Kernel Main (executes in V=1, VS-mode with BOTH Stage-1 & Stage-2 active!)
// ============================================================================
void __attribute__((noinline)) guest_vs_main(void) {
  // 1. Verify 4 KiB 2-stage data translation (GVA_DATA0 -> GPA_DATA0 -> HPA_G1_DATA0)
  volatile uint64_t *d0 = (volatile uint64_t *)GVA_DATA0;
  if (d0[0] != 0x1111AAAA1111AAAAULL) fail_exit(0xDEAD1001);
  d0[1] = 0xCAFE0001CAFE0002ULL;
  if (d0[1] != 0xCAFE0001CAFE0002ULL) fail_exit(0xDEAD1002);

  // 2. Verify 2 MiB nested superpage (GVA_SUPER2M -> GPA_SUPER2M -> HPA_SUPER2M)
  volatile uint64_t *sp2m = (volatile uint64_t *)GVA_SUPER2M;
  if (sp2m[0] != 0x2200220022002200ULL) fail_exit(0xDEAD1003);
  sp2m[0x12340 / 8]  = 0x2211221122112211ULL;
  sp2m[0x1FFFF8 / 8] = 0x22FF22FF22FF22FFULL;
  if (sp2m[0x12340 / 8]  != 0x2211221122112211ULL) fail_exit(0xDEAD1004);
  if (sp2m[0x1FFFF8 / 8] != 0x22FF22FF22FF22FFULL) fail_exit(0xDEAD1005);

  // 3. Verify 41-bit >1 TiB GPA translation (GVA_HIGH41 -> GPA 0x100_4000_0000 -> HPA_G1_HIGH41)
  volatile uint64_t *hi41 = (volatile uint64_t *)GVA_HIGH41;
  if (hi41[0] != 0x41414141BEEFBEEFULL) fail_exit(0xDEAD1006);
  hi41[1] = 0x41414141CAFEBABEULL;
  if (hi41[1] != 0x41414141CAFEBABEULL) fail_exit(0xDEAD1007);

  // 4. Verify Stage-1 Page Faults (Load PF=13, Store PF=15) delegated directly to VS!
  g_vs_pf_count = 0;
  clear_rec(&g_vs_rec);
  __asm__ volatile(
    ".option push\n"
    ".option norvc\n"
    "ld t0, 0(%0)\n"        // Stage-1 Load PF (13) -> vs_trap_handler skips +4!
    ".option pop\n"
    :: "r"(GVA_S1_UNMAP) : "t0", "memory"
  );
  if (g_vs_pf_count != 1 || g_vs_rec.cause != 13ULL || g_vs_rec.tval != GVA_S1_UNMAP) {
    fail_exit(0xDEAD1008);
  }
  clear_rec(&g_vs_rec);
  __asm__ volatile(
    ".option push\n"
    ".option norvc\n"
    "sd zero, 8(%0)\n"      // Stage-1 Store PF (15) -> vs_trap_handler skips +4!
    ".option pop\n"
    :: "r"(GVA_S1_UNMAP) : "memory"
  );
  if (g_vs_pf_count != 2 || g_vs_rec.cause != 15ULL || g_vs_rec.tval != (GVA_S1_UNMAP + 8ULL)) {
    fail_exit(0xDEAD1009);
  }

  // 5. Launch VU User Process (2-stage translated VU code + VU stack + VU PF + VU ECALL!)
  g_vu_ecall_val = 0;
  g_vs_pf_count  = 0;
  clear_rec(&g_vs_rec);
  run_vu_from_vs(GVA_UCODE, GVA_USTACK + 0xF00ULL);
  if (g_vs_pf_count != 1) fail_exit(0xDEAD100A); // VU forbidden load from U=0 page trapped to VS!
  if (g_vs_rec.cause != 8ULL) fail_exit(0xDEAD100B); // Final trap was VU-ECALL (8)!
  if (g_vu_ecall_val != (0x13572468ULL ^ 0x5A5A5A5AULL)) fail_exit(0xDEAD100C);
}

// ============================================================================
// Setup Stage-2 Sv39x4 & Stage-1 Sv39 Page Tables (called in HS-mode, Bare)
// ============================================================================
static void setup_page_tables(void) {
  // Zero Stage-2 tables (VM1: 16K root + 5x4K; VM2: 16K root + 3x4K)
  for (uint64_t a = S2_VM1_L2; a < S2_VM1_L2 + 0x9000ULL; a += 4096ULL) zero_page(a);
  for (uint64_t a = S2_VM2_L2; a < S2_VM2_L2 + 0x7000ULL; a += 4096ULL) zero_page(a);
  // Zero backing & Stage-1 PT pages
  for (uint64_t a = HPA_G1_DATA0; a <= HPA_G2_DATA0; a += 4096ULL) zero_page(a);

  // Initialize backing data sentinels
  *(volatile uint64_t *)(HPA_G1_DATA0)     = 0x1111AAAA1111AAAAULL;
  *(volatile uint64_t *)(HPA_G1_ASID2_D)   = 0xAAAA2222AAAA2222ULL;
  *(volatile uint64_t *)(HPA_G2_DATA0)     = 0x2222BBBB2222BBBBULL;
  *(volatile uint64_t *)(HPA_G1_REMAP)     = 0x5555CCCC5555CCCCULL;
  *(volatile uint64_t *)(HPA_G1_HIGH41)    = 0x41414141BEEFBEEFULL;
  *(volatile uint64_t *)(HPA_G1_RO)        = 0x777788889999AAAAULL;
  *(volatile uint64_t *)(HPA_G1_NOEXEC)    = 0x0000001300000013ULL;
  *(volatile uint64_t *)(HPA_SUPER2M)      = 0x2200220022002200ULL;
  // Execute-only page contains known instruction words for HLVX.HU / HLVX.WU!
  *(volatile uint32_t *)(HPA_G1_XONLY + 0) = 0xDEADBEEFU;
  *(volatile uint32_t *)(HPA_G1_XONLY + 4) = 0xCAFEBABEU;

  // Copy VU User Process Blob to HPA_G1_UCODE
  uint64_t blob_sz = (uint64_t)&vu_user_blob_end - (uint64_t)&vu_user_blob_start;
  const uint32_t *src = (const uint32_t *)&vu_user_blob_start;
  volatile uint32_t *dst = (volatile uint32_t *)HPA_G1_UCODE;
  for (uint64_t i = 0; i < (blob_sz + 3ULL) / 4ULL; i++) dst[i] = src[i];
  __asm__ volatile("fence.i" ::: "memory");

  const uint64_t G_RWX = PTE_V | PTE_R | PTE_W | PTE_X | PTE_U | PTE_A | PTE_D;
  const uint64_t G_RW  = PTE_V | PTE_R | PTE_W | PTE_U | PTE_A | PTE_D;
  const uint64_t G_RO  = PTE_V | PTE_R | PTE_U | PTE_A;
  const uint64_t G_XO  = PTE_V | PTE_X | PTE_U | PTE_A;

  // --- VM1 Stage-2 Sv39x4 Page Table (16 KiB root at S2_VM1_L2) ---
  volatile uint64_t *vm1_l2     = (volatile uint64_t *)S2_VM1_L2;
  volatile uint64_t *vm1_l1_c   = (volatile uint64_t *)S2_VM1_L1_CODE;
  volatile uint64_t *vm1_l1_low = (volatile uint64_t *)S2_VM1_L1_LOW;
  volatile uint64_t *vm1_l0_dat = (volatile uint64_t *)S2_VM1_L0_DATA;
  volatile uint64_t *vm1_l1_hi  = (volatile uint64_t *)S2_VM1_L1_HIGH;
  volatile uint64_t *vm1_l0_hi  = (volatile uint64_t *)S2_VM1_L0_HIGH;

  // VPN2 = 2 (GPA 0x8000_0000..): 2 MiB superpages for code/stack (0x8000_0000) & superpage test (0x8040_0000)
  vm1_l2[2]   = mk_pte(S2_VM1_L1_CODE, PTE_V);
  vm1_l1_c[0] = mk_pte(0x80000000ULL, G_RWX); // 2 MiB superpage
  vm1_l1_c[2] = mk_pte(HPA_SUPER2M,   G_RW);  // 2 MiB superpage

  // VPN2 = 1 (GPA 0x4000_0000..): 4 KiB pages
  vm1_l2[1]      = mk_pte(S2_VM1_L1_LOW, PTE_V);
  vm1_l1_low[0]  = mk_pte(S2_VM1_L0_DATA, PTE_V);
  vm1_l0_dat[0]  = mk_pte(HPA_G1_DATA0,    G_RW);  // GPA 0x4000_0000
  vm1_l0_dat[1]  = mk_pte(HPA_G1_S1_L2,    G_RW);  // GPA 0x4000_1000
  vm1_l0_dat[2]  = mk_pte(HPA_G1_S1_L1_C,  G_RW);  // GPA 0x4000_2000
  vm1_l0_dat[3]  = mk_pte(HPA_G1_S1_L1_D,  G_RW);  // GPA 0x4000_3000
  vm1_l0_dat[4]  = mk_pte(HPA_G1_S1_L0_D,  G_RW);  // GPA 0x4000_4000
  vm1_l0_dat[5]  = mk_pte(HPA_G1_XONLY,    G_XO);  // GPA 0x4000_5000 (X-only!)
  vm1_l0_dat[6]  = mk_pte(HPA_G1_RO,       G_RO);  // GPA 0x4000_6000 (RO!)
  vm1_l0_dat[7]  = 0ULL;                           // GPA 0x4000_7000 (UNMAPPED!)
  vm1_l0_dat[8]  = mk_pte(HPA_G1_NOEXEC,   G_RW);  // GPA 0x4000_8000 (X=0!)
  vm1_l0_dat[9]  = mk_pte(HPA_G1_USTACK,   G_RW);  // GPA 0x4000_9000
  vm1_l0_dat[10] = mk_pte(HPA_G1_UCODE,    G_RWX); // GPA 0x4000_A000
  vm1_l0_dat[11] = mk_pte(HPA_G1_HLV,      G_RW);  // GPA 0x4000_B000
  vm1_l0_dat[12] = 0ULL;                           // GPA 0x4000_C000 (UNMAPPED S1 PT!)
  vm1_l0_dat[13] = mk_pte(HPA_G1_S1_L0_A2, G_RW);  // GPA 0x4000_D000
  vm1_l0_dat[14] = mk_pte(HPA_G1_S1_L2_A2, G_RW);  // GPA 0x4000_E000
  vm1_l0_dat[15] = mk_pte(HPA_G1_S1_L1_A2, G_RW);  // GPA 0x4000_F000
  vm1_l0_dat[16] = mk_pte(HPA_G1_ASID2_D,  G_RW);  // GPA 0x4001_0000

  // VPN2 = 0x401 = 1025 (41-bit GPA 0x100_4000_0000 > 1 TiB! Exercises 16 KiB Sv39x4 root!)
  vm1_l2[0x401]  = mk_pte(S2_VM1_L1_HIGH, PTE_V);
  vm1_l1_hi[0]   = mk_pte(S2_VM1_L0_HIGH, PTE_V);
  vm1_l0_hi[0]   = mk_pte(HPA_G1_HIGH41,  G_RW);

  // --- VM2 Stage-2 Sv39x4 Page Table (16 KiB root at S2_VM2_L2) ---
  volatile uint64_t *vm2_l2     = (volatile uint64_t *)S2_VM2_L2;
  volatile uint64_t *vm2_l1_c   = (volatile uint64_t *)S2_VM2_L1_CODE;
  volatile uint64_t *vm2_l1_low = (volatile uint64_t *)S2_VM2_L1_LOW;
  volatile uint64_t *vm2_l0_dat = (volatile uint64_t *)S2_VM2_L0_DATA;

  vm2_l2[2]     = mk_pte(S2_VM2_L1_CODE, PTE_V);
  vm2_l1_c[0]   = mk_pte(0x80000000ULL,  G_RWX);
  vm2_l2[1]     = mk_pte(S2_VM2_L1_LOW,  PTE_V);
  vm2_l1_low[0] = mk_pte(S2_VM2_L0_DATA, PTE_V);
  vm2_l0_dat[0] = mk_pte(HPA_G2_DATA0,   G_RW); // Same GPA 0x4000_0000 -> HPA_G2_DATA0!

  // --- VM1 Guest Stage-1 Sv39 Page Table (ASID=1, PPNs are GPAs!) ---
  const uint64_t S1_RWX = PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D;
  const uint64_t S1_RW  = PTE_V | PTE_R | PTE_W | PTE_A | PTE_D;
  const uint64_t S1_XO  = PTE_V | PTE_X | PTE_A;
  const uint64_t S1_RX  = PTE_V | PTE_R | PTE_X | PTE_A;
  const uint64_t S1_URW = PTE_V | PTE_R | PTE_W | PTE_U | PTE_A | PTE_D;
  const uint64_t S1_URX = PTE_V | PTE_R | PTE_X | PTE_U | PTE_A;

  volatile uint64_t *s1_l2   = (volatile uint64_t *)HPA_G1_S1_L2;
  volatile uint64_t *s1_l1_c = (volatile uint64_t *)HPA_G1_S1_L1_C;
  volatile uint64_t *s1_l1_d = (volatile uint64_t *)HPA_G1_S1_L1_D;
  volatile uint64_t *s1_l0_d = (volatile uint64_t *)HPA_G1_S1_L0_D;

  // Notice: ALL Stage-1 PTE PPNs hold GPAs (GPA_S1_L1_C, GPA_DATA0, etc.)!
  s1_l2[2]      = mk_pte(GPA_S1_L1_C,   PTE_V);
  s1_l1_c[0]    = mk_pte(0x80000000ULL, S1_RWX); // 2M VS code/stack superpage (U=0)
  s1_l1_c[2]    = mk_pte(GPA_SUPER2M,   S1_RW);  // 2M-on-2M nested superpage

  s1_l2[0]      = mk_pte(GPA_S1_L1_D,   PTE_V);
  s1_l1_d[0x100]= mk_pte(GPA_S1_L0_D,   PTE_V);  // GVA 0x2000_0000..0x201F_FFFF
  s1_l1_d[0x101]= mk_pte(GPA_BAD_S1PT,  PTE_V);  // GVA 0x2020_0000 -> unmapped S2 PT!

  s1_l0_d[0]    = mk_pte(GPA_DATA0,     S1_RW);  // GVA 0x2000_0000 (VS-only U=0)
  s1_l0_d[1]    = mk_pte(GPA_XONLY,     S1_XO);  // GVA 0x2000_1000 (X-only at S1 & S2!)
  s1_l0_d[2]    = mk_pte(GPA_RO,        S1_RW);  // GVA 0x2000_2000 (RW at S1, RO at S2!)
  s1_l0_d[3]    = mk_pte(GPA_UNMAPPED,  S1_RWX); // GVA 0x2000_3000 (RWX at S1, unmapped S2!)
  s1_l0_d[4]    = 0ULL;                          // GVA 0x2000_4000 (unmapped at S1!)
  s1_l0_d[5]    = mk_pte(GPA_USTACK,    S1_URW); // GVA 0x2000_5000 (VU stack, U=1)
  s1_l0_d[6]    = mk_pte(GPA_UCODE,     S1_URX); // GVA 0x2000_6000 (VU code, U=1)
  s1_l0_d[7]    = mk_pte(GPA_HLV,       S1_URW); // GVA 0x2000_7000 (U=1 HLV/HSV scratch)
  s1_l0_d[8]    = mk_pte(GPA_HIGH41,    S1_RW);  // GVA 0x2000_8000 (41-bit GPA > 1 TiB!)
  s1_l0_d[9]    = mk_pte(GPA_NOEXEC,    S1_RWX); // GVA 0x2000_9000 (RWX at S1, X=0 at S2!)
  s1_l0_d[10]   = mk_pte(GPA_XONLY,     S1_RX);  // GVA 0x2000_A000 (R|X at S1, X-only at S2!)

  // --- VM1 Guest Stage-1 Sv39 Page Table for ASID=2 (maps same GVA_DATA0 -> GPA_ASID2_D) ---
  volatile uint64_t *s1a2_l2   = (volatile uint64_t *)HPA_G1_S1_L2_A2;
  volatile uint64_t *s1a2_l1_d = (volatile uint64_t *)HPA_G1_S1_L1_A2;
  volatile uint64_t *s1a2_l0_d = (volatile uint64_t *)HPA_G1_S1_L0_A2;

  s1a2_l2[2]       = mk_pte(GPA_S1_L1_C,   PTE_V);
  s1a2_l2[0]       = mk_pte(GPA_S1_L1_A2,  PTE_V);
  s1a2_l1_d[0x100] = mk_pte(GPA_S1_L0_A2,  PTE_V);
  s1a2_l0_d[0]     = mk_pte(GPA_ASID2_D,   S1_RW); // Same GVA 0x2000_0000 -> GPA_ASID2_D!
}

// ============================================================================
// HS-Mode Mini-Hypervisor Main (runs in HS, V=0, satp=Bare)
// ============================================================================
void __attribute__((noinline)) hs_hypervisor_main(void) {
  setup_page_tables();

  const uint64_t HGATP_VM1 = (8ULL << 60) | (1ULL << 44) | (S2_VM1_L2 >> 12);
  const uint64_t HGATP_VM2 = (8ULL << 60) | (2ULL << 44) | (S2_VM2_L2 >> 12);
  const uint64_t VSATP_A1  = (8ULL << 60) | (1ULL << 44) | (GPA_S1_L2 >> 12);
  const uint64_t VSATP_A2  = (8ULL << 60) | (2ULL << 44) | (GPA_S1_L2_A2 >> 12);

  // Delegate VU-ECALL(8) and Stage-1 Page Faults (12, 13, 15) to VS-mode
  CSRW(0x602, (1ULL << 8) | (1ULL << 12) | (1ULL << 13) | (1ULL << 15));
  CSRW(0x205, (uint64_t)&vs_trap_handler);
  CSRW(0x680, HGATP_VM1);
  CSRW(0x280, VSATP_A1);
  hfence_gvma_all();
  hfence_vvma_all();

  // -------------------------------------------------------------------------
  // Phase 1: Boot VS Guest Kernel + 4K / 2M / 41-bit GPA + S1 PF + VU Process
  // -------------------------------------------------------------------------
  g_hs_mode = 1;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_vs_trampoline, 1, 1, 0);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 10ULL) fail_exit(0xDEAD2001); // Clean VS-ECALL(10)
  // Verify guest writes landed in the exact Host Physical Pages!
  if (*(volatile uint64_t *)(HPA_G1_DATA0 + 8)      != 0xCAFE0001CAFE0002ULL) fail_exit(0xDEAD2002);
  if (*(volatile uint64_t *)(HPA_SUPER2M + 0x12340) != 0x2211221122112211ULL) fail_exit(0xDEAD2003);
  if (*(volatile uint64_t *)(HPA_SUPER2M + 0x1FFFF8)!= 0x22FF22FF22FF22FFULL) fail_exit(0xDEAD2004);
  if (*(volatile uint64_t *)(HPA_G1_HIGH41 + 8)     != 0x41414141CAFEBABEULL) fail_exit(0xDEAD2005);

  // -------------------------------------------------------------------------
  // Phase 2: Stage-2 Guest Page Faults (20, 21, 23) + exact htval = GPA >> 2 & GVA = 1
  // -------------------------------------------------------------------------
  // 2a. Store Guest-Page Fault (cause=23) on Stage-2 RO page at offset +0x18
  g_hs_mode = 1;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_store, 1, 1, GVA_S2_RO + 0x18ULL);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 23ULL)               fail_exit(0xDEAD2101);
  if (g_hs_rec.tval  != (GVA_S2_RO + 0x18ULL))                      fail_exit(0xDEAD2102);
  if (g_hs_rec.htval != ((GPA_RO + 0x18ULL) >> 2))                  fail_exit(0xDEAD2103);
  if (g_hs_rec.htinst != 0ULL)                                      fail_exit(0xDEAD2104);
  if ((g_hs_rec.hstatus & (HSTATUS_GVA | HSTATUS_SPV | HSTATUS_SPVP)) !=
      (HSTATUS_GVA | HSTATUS_SPV | HSTATUS_SPVP))                   fail_exit(0xDEAD2105);

  // 2b. Load Guest-Page Fault (cause=21) on Stage-2 unmapped page at offset +0x20
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_S2_UNMAP + 0x20ULL);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 21ULL)               fail_exit(0xDEAD2111);
  if (g_hs_rec.tval  != (GVA_S2_UNMAP + 0x20ULL))                   fail_exit(0xDEAD2112);
  if (g_hs_rec.htval != ((GPA_UNMAPPED + 0x20ULL) >> 2))            fail_exit(0xDEAD2113);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)                     fail_exit(0xDEAD2114);

  // 2c. Instruction Guest-Page Fault (cause=20) on Stage-2 unmapped & Stage-2 X=0 pages
  clear_rec(&g_hs_rec);
  run_guest_via_sret(GVA_S2_UNMAP + 0x40ULL, 1, 1, 0);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 20ULL)               fail_exit(0xDEAD2121);
  if (g_hs_rec.tval  != (GVA_S2_UNMAP + 0x40ULL))                   fail_exit(0xDEAD2122);
  if (g_hs_rec.htval != ((GPA_UNMAPPED + 0x40ULL) >> 2))            fail_exit(0xDEAD2123);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)                     fail_exit(0xDEAD2124);

  clear_rec(&g_hs_rec);
  run_guest_via_sret(GVA_S2_NOEXEC + 0x04ULL, 1, 1, 0);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 20ULL)               fail_exit(0xDEAD2125);
  if (g_hs_rec.tval  != (GVA_S2_NOEXEC + 0x04ULL))                  fail_exit(0xDEAD2126);
  if (g_hs_rec.htval != ((GPA_NOEXEC + 0x04ULL) >> 2))              fail_exit(0xDEAD2127);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)                     fail_exit(0xDEAD2128);

  // 2d. Stage-1 PTE Fetch Guest-Page Fault (cause=21, htval = pte_gpa >> 2!)
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_BAD_S1PT + 0x3000ULL);
  // VPN0 = 3 -> pte_gpa = GPA_BAD_S1PT + 3 * 8 = 0x4000_C018!
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 21ULL)               fail_exit(0xDEAD2131);
  if (g_hs_rec.tval  != (GVA_BAD_S1PT + 0x3000ULL))                 fail_exit(0xDEAD2132);
  if (g_hs_rec.htval != ((GPA_BAD_S1PT + 24ULL) >> 2))              fail_exit(0xDEAD2133);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)                     fail_exit(0xDEAD2134);

  // 2e. vsstatus.MXR=1 MUST NOT bypass Stage-2 X-only (R=0), while mstatus.MXR=1 DOES!
  CSRS(0x200, SSTATUS_MXR);
  CSRC(0x100, SSTATUS_MXR);
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_S2_XONLY_R);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 21ULL)               fail_exit(0xDEAD2141);
  if (g_hs_rec.htval != (GPA_XONLY >> 2))                           fail_exit(0xDEAD2142);

  CSRC(0x200, SSTATUS_MXR);
  CSRS(0x100, SSTATUS_MXR);
  g_guest_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_S2_XONLY_R);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 10ULL)               fail_exit(0xDEAD2143);
  if (g_guest_out != 0xCAFEBABEDEADBEEFULL)                         fail_exit(0xDEAD2144);
  CSRC(0x100, SSTATUS_MXR);

  // -------------------------------------------------------------------------
  // Phase 3: All 13 HLV / HLVX / HSV Instructions (HS-mode & U-mode HU=1/0)
  // -------------------------------------------------------------------------
  // 3a. HS-mode HSV.{B,H,W,D} & HLV.{B,BU,H,HU,W,WU,D} on GVA_HLV (U=1 page)
  CSRS(0x600, HSTATUS_SPVP);  // SPVP = 1 (VS)
  CSRS(0x200, SSTATUS_SUM);   // vsstatus.SUM = 1 to access U=1 page as VS

  hsv_d(GVA_HLV + 0x00ULL, 0xFEDCBA9876543210ULL);
  hsv_w(GVA_HLV + 0x08ULL, 0x80000004ULL);
  hsv_h(GVA_HLV + 0x0CULL, 0x8002ULL);
  hsv_b(GVA_HLV + 0x0EULL, 0x81ULL);
  hsv_b(GVA_HLV + 0x0FULL, 0x7FULL);

  if (hlv_d (GVA_HLV + 0x00ULL) != 0xFEDCBA9876543210ULL) fail_exit(0xDEAD3001);
  if (hlv_w (GVA_HLV + 0x08ULL) != 0xFFFFFFFF80000004ULL) fail_exit(0xDEAD3002);
  if (hlv_wu(GVA_HLV + 0x08ULL) != 0x0000000080000004ULL) fail_exit(0xDEAD3003);
  if (hlv_h (GVA_HLV + 0x0CULL) != 0xFFFFFFFFFFFF8002ULL) fail_exit(0xDEAD3004);
  if (hlv_hu(GVA_HLV + 0x0CULL) != 0x0000000000008002ULL) fail_exit(0xDEAD3005);
  if (hlv_b (GVA_HLV + 0x0EULL) != 0xFFFFFFFFFFFFFF81ULL) fail_exit(0xDEAD3006);
  if (hlv_bu(GVA_HLV + 0x0EULL) != 0x0000000000000081ULL) fail_exit(0xDEAD3007);
  if (hlv_b (GVA_HLV + 0x0FULL) != 0x000000000000007FULL) fail_exit(0xDEAD3008);
  // Verify exact host physical bytes at HPA_G1_HLV
  if (*(volatile uint64_t *)(HPA_G1_HLV + 0) != 0xFEDCBA9876543210ULL) fail_exit(0xDEAD3009);
  if (*(volatile uint32_t *)(HPA_G1_HLV + 8) != 0x80000004U)           fail_exit(0xDEAD300A);
  if (*(volatile uint16_t *)(HPA_G1_HLV + 12)!= 0x8002U)               fail_exit(0xDEAD300B);
  if (*(volatile uint8_t  *)(HPA_G1_HLV + 14)!= 0x81U)                 fail_exit(0xDEAD300C);

  // 3b. HLVX.HU & HLVX.WU on execute-only page (X=1, R=0 at BOTH S1 & S2, MXR=0!)
  if (hlvx_hu(GVA_XONLY + 0ULL) != 0x000000000000BEEFULL) fail_exit(0xDEAD3011);
  if (hlvx_hu(GVA_XONLY + 2ULL) != 0x000000000000DEADULL) fail_exit(0xDEAD3012);
  if (hlvx_wu(GVA_XONLY + 0ULL) != 0x00000000DEADBEEFULL) fail_exit(0xDEAD3013);
  if (hlvx_wu(GVA_XONLY + 4ULL) != 0x00000000CAFEBABEULL) fail_exit(0xDEAD3014);

  // 3c. HLV.WU on execute-only page (MXR=0) -> Load PF (13) with GVA=1, SPV=0!
  g_hs_mode = 0; // skip 4B in place!
  clear_rec(&g_hs_rec);
  (void)hs_probe_hlv_fault(GVA_XONLY);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 13ULL)       fail_exit(0xDEAD3021);
  if (g_hs_rec.tval != GVA_XONLY)                           fail_exit(0xDEAD3022);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)             fail_exit(0xDEAD3023);
  if ((g_hs_rec.hstatus & HSTATUS_SPV) != 0ULL)             fail_exit(0xDEAD3024);

  // 3d. HLVX.WU on Stage-2 X=0 page (even with mstatus.MXR=1!) -> Load Guest PF (21) with htval!
  CSRS(0x100, SSTATUS_MXR);
  clear_rec(&g_hs_rec);
  (void)hs_probe_hlvx_fault(GVA_S2_NOEXEC);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 21ULL)       fail_exit(0xDEAD3031);
  if (g_hs_rec.htval != (GPA_NOEXEC >> 2))                  fail_exit(0xDEAD3032);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)             fail_exit(0xDEAD3033);
  CSRC(0x100, SSTATUS_MXR);

  // 3e. SPVP=0 (VU) on VS-only U=0 page -> Load PF (13); SPVP=1, SUM=0 on U=1 page -> Load PF (13)!
  CSRC(0x600, HSTATUS_SPVP); // SPVP = 0 (VU)
  clear_rec(&g_hs_rec);
  (void)hs_probe_hlv_fault(GVA_DATA0);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 13ULL)       fail_exit(0xDEAD3041);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)             fail_exit(0xDEAD3042);

  CSRS(0x600, HSTATUS_SPVP); // SPVP = 1 (VS)
  CSRC(0x200, SSTATUS_SUM);  // vsstatus.SUM = 0
  clear_rec(&g_hs_rec);
  (void)hs_probe_hlv_fault(GVA_HLV);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 13ULL)       fail_exit(0xDEAD3043);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) == 0ULL)             fail_exit(0xDEAD3044);

  // 3f. U-mode (V=0) HLV/HSV with hstatus.HU=1 (PASS) vs HU=0 (Illegal 2, GVA=0)
  CSRC(0x600, HSTATUS_SPVP); // SPVP = 0 (VU, accesses U=1 page GVA_HLV)
  CSRS(0x600, HSTATUS_HU);   // HU = 1 -> allow U-mode HLV/HSV!
  g_hs_mode = 1;
  g_u_hlv_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&u_probe_hlv_hsv_ok, 0, 0, GVA_HLV + 0x10ULL); // V=0, U-mode
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 8ULL)        fail_exit(0xDEAD3051); // U-ECALL(8)
  if (g_u_hlv_out != 0x0123456789ABCDEFULL)                 fail_exit(0xDEAD3052);
  if (*(volatile uint64_t *)(HPA_G1_HLV + 0x10ULL) != 0x0123456789ABCDEFULL) fail_exit(0xDEAD3053);

  CSRC(0x600, HSTATUS_HU);   // HU = 0 -> U-mode HLV traps Illegal (2) with GVA=0!
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&u_probe_hlv_illegal, 0, 0, GVA_HLV + 0x10ULL);
  if (g_hs_rec.count != 1 || g_hs_rec.cause != 2ULL)        fail_exit(0xDEAD3054);
  if ((g_hs_rec.hstatus & HSTATUS_GVA) != 0ULL)             fail_exit(0xDEAD3055);

  // -------------------------------------------------------------------------
  // Phase 4: Multi-ASID (1 vs 2), Multi-VMID (1 vs 2) & HFENCE.GVMA / HFENCE.VVMA
  // -------------------------------------------------------------------------
  // 4a. Multi-ASID isolation under VMID=1 (WITHOUT flushing between ASID=1 & ASID=2!)
  CSRW(0x680, HGATP_VM1);
  CSRW(0x280, VSATP_A1);
  g_hs_mode = 1;
  g_guest_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_DATA0);
  if (g_hs_rec.cause != 10ULL || g_guest_out != 0x1111AAAA1111AAAAULL) fail_exit(0xDEAD4001);

  CSRW(0x280, VSATP_A2); // Switch to ASID=2 without HFENCE!
  g_guest_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_DATA0);
  if (g_hs_rec.cause != 10ULL || g_guest_out != 0xAAAA2222AAAA2222ULL) fail_exit(0xDEAD4002);

  // 4b. Multi-VMID isolation (VMID=1 vs VMID=2, vsatp=Bare, same GPA 0x4000_0000!)
  CSRW(0x280, 0ULL); // Stage-1 Bare
  CSRW(0x680, HGATP_VM1);
  g_guest_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GPA_DATA0);
  if (g_hs_rec.cause != 10ULL || g_guest_out != 0x1111AAAA1111AAAAULL) fail_exit(0xDEAD4011);

  CSRW(0x680, HGATP_VM2); // Switch to VMID=2 without HFENCE!
  g_guest_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GPA_DATA0);
  if (g_hs_rec.cause != 10ULL || g_guest_out != 0x2222BBBB2222BBBBULL) fail_exit(0xDEAD4012);

  // 4c. Dynamic Stage-2 remap + HFENCE.GVMA (targeted + global)
  CSRW(0x680, HGATP_VM1);
  CSRW(0x280, VSATP_A1);
  volatile uint64_t *vm1_l0_dat = (volatile uint64_t *)S2_VM1_L0_DATA;
  vm1_l0_dat[0] = mk_pte(HPA_G1_REMAP, PTE_V | PTE_R | PTE_W | PTE_U | PTE_A | PTE_D);
  hfence_gvma(GPA_DATA0 >> 2, 1ULL); // Targeted HFENCE.GVMA (gpa>>2, vmid=1)
  g_guest_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_DATA0);
  if (g_hs_rec.cause != 10ULL || g_guest_out != 0x5555CCCC5555CCCCULL) fail_exit(0xDEAD4021);

  // 4d. Dynamic Stage-1 remap + HFENCE.VVMA (targeted + global)
  volatile uint64_t *s1_l0_d = (volatile uint64_t *)HPA_G1_S1_L0_D;
  s1_l0_d[0] = mk_pte(GPA_HIGH41, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D);
  hfence_vvma(GVA_DATA0, 1ULL); // Targeted HFENCE.VVMA (va, asid=1)
  g_guest_out = 0;
  clear_rec(&g_hs_rec);
  run_guest_via_sret((uint64_t)&guest_probe_load, 1, 1, GVA_DATA0);
  if (g_hs_rec.cause != 10ULL || g_guest_out != 0x41414141BEEFBEEFULL) fail_exit(0xDEAD4031);

  hfence_vvma_all();
  hfence_gvma_all();
}

int main(void) {
  CSRW(0x305, (uint64_t)&m_trap_handler);
  CSRW(0x105, (uint64_t)&hs_trap_handler);
  // Delegate Illegal(2), U-ECALL(8), VS-ECALL(10), S1 PFs(12,13,15), GPFs(20,21,23), VirtualInsn(22) to HS
  // Keep HS-ECALL(9) in M-mode so hs_hypervisor_trampoline returns cleanly to M!
  CSRW(0x302, (1ULL << 2) | (1ULL << 8) | (1ULL << 10) |
              (1ULL << 12) | (1ULL << 13) | (1ULL << 15) |
              (1ULL << 20) | (1ULL << 21) | (1ULL << 22) | (1ULL << 23));

  clear_rec(&g_m_rec);
  run_hs_from_m((uint64_t)&hs_hypervisor_trampoline);
  if (g_m_rec.count != 1 || g_m_rec.cause != 9ULL) fail_exit(0xDEAD9001);

  // Phase 5: M-mode MPRV=1 + MPP=S + MPV=1 performs 2-stage Sv39->Sv39x4 data load
  // while M-mode instruction fetch stays physical! (GVA_DATA0 currently maps -> GPA_HIGH41)
  {
    uint64_t mprv_val = 0;
    uint64_t ms_saved = CSRR(0x300);
    uint64_t ms_mprv  = (ms_saved & ~(3ULL << 11)) | (1ULL << 11) | (1ULL << 17) | (1ULL << 39);
    __asm__ volatile(
      "csrw 0x300, %1\n"
      "ld   %0, 0(%2)\n"
      "csrw 0x300, %3\n"
      : "=&r"(mprv_val)
      : "r"(ms_mprv), "r"(GVA_DATA0), "r"(ms_saved)
      : "memory"
    );
    if (mprv_val != 0x41414141BEEFBEEFULL) fail_exit(0xDEAD9002);
  }

  puts_uart("H-SV39X4-OK\n");
  return 0x5555;
}

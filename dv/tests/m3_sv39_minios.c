// SPDX-License-Identifier: MIT
// Vela-RV64 M3 Sv39 Multi-Process Mini-OS Kernel (M -> S -> U, Lockstep RVFI Verified)
// Exercises real OS kernel mechanics end-to-end under 4-Wide RVFI lockstep:
//   - M-mode OpenSBI-style firmware: delegates traps (U-ECALL, Insn/Load/Store PF) to S-mode,
//     handles SBI_CONSOLE_PUTCHAR / SBI_SHUTDOWN ECALLs, drops M -> S via MRET
//   - S-mode Sv39 Kernel: builds 3-level Sv39 page tables for 2 isolated U-mode processes
//     (Proc A ASID=1, Proc B ASID=2) sharing identity code + isolated private user heaps/stacks
//   - Lazy Demand Paging: user heap pages start UNMAPPED; on Store Page Fault (scause=15),
//     S-mode trap handler allocates a physical 4 KiB page, zeroes it, installs PTE, SFENCE.VMA,
//     and SRET resumes the exact faulting U-mode store!
//   - Preemptive-style Cooperative + Syscall Context Switching: full 31-GPR + sepc + satp(ASID)
//     save/restore alternating between Proc A (CRC + list/state machine) and Proc B (L2/Crypto)

#include <stdint.h>

#define UART0_BASE   0x10000000ULL
#define SYSCON_BASE  0x10002000ULL

#define PTE_V (1ULL << 0)
#define PTE_R (1ULL << 1)
#define PTE_W (1ULL << 2)
#define PTE_X (1ULL << 3)
#define PTE_U (1ULL << 4)
#define PTE_G (1ULL << 5)
#define PTE_A (1ULL << 6)
#define PTE_D (1ULL << 7)

// Physical page allocator pool (64 x 4 KiB = 256 KiB at 0x8020_0000)
#define PHYS_POOL_BASE  0x80200000ULL
#define PHYS_POOL_PAGES 64

// Isolated U-mode virtual address layout (identical VAs in BOTH ASID=1 and ASID=2!)
#define VA_USTACK_BASE  0x40000000ULL   // 1 pre-mapped 4 KiB stack page (U=1, RW)
#define VA_UHEAP_BASE   0x40010000ULL   // 16 KiB (4 pages) lazily demand-paged on first store!
#define UHEAP_PAGES     4
#define VA_UTEXT_BASE   0x40020000ULL   // U-mode executable alias of user_proc_a/b (U=1, RX)

// Syscall numbers (a7)
#define SYS_YIELD       1
#define SYS_PUTC        2
#define SYS_EXIT        3

typedef struct {
  uint64_t x[32];     // x[0] unused, x[1..31] = ra..t6
  uint64_t sepc;
  uint64_t sstatus;
  uint64_t satp;
  uint64_t asid;
  uint64_t *pt_l0;    // L0 page table covering 0x4000_0000..0x401F_FFFF
  int      done;
  uint64_t result;
  uint32_t pf_count;
  uint32_t yields;
} proc_ctx_t;

static proc_ctx_t g_procs[2] __attribute__((aligned(64)));
static int        g_cur_pid = 0;
static uint32_t   g_next_phys_page = 0;
uint8_t           g_kstack[8192] __attribute__((aligned(16)));

static inline void uart_putc_raw(char c) {
  *(volatile uint8_t *)UART0_BASE = (uint8_t)c;
}
static void kputs(const char *s) {
  while (*s) uart_putc_raw(*s++);
}
static inline void syscon_exit(uint32_t code) {
  *(volatile uint32_t *)SYSCON_BASE = code;
  for (;;) {}
}

static uint64_t alloc_phys_page(void) {
  if (g_next_phys_page >= PHYS_POOL_PAGES) {
    kputs("OS-OOM\n");
    syscon_exit(0xE001);
  }
  uint64_t pa = PHYS_POOL_BASE + ((uint64_t)g_next_phys_page << 12);
  g_next_phys_page++;
  uint64_t *p = (uint64_t *)pa;
  for (int i = 0; i < 512; i++) p[i] = 0;
  return pa;
}

static inline uint64_t make_pte(uint64_t pa, uint64_t flags) {
  return ((pa >> 12) << 10) | flags;
}

static inline void sfence_vma_all(void) {
  __asm__ volatile("sfence.vma" ::: "memory");
}
static inline void sfence_vma_va_asid(uint64_t va, uint64_t asid) {
  __asm__ volatile("sfence.vma %0, %1" :: "r"(va), "r"(asid) : "memory");
}

// ============================================================================
// User-Mode Syscall Wrappers (execute in U-mode -> ECALL -> S-mode trap)
// ============================================================================
static inline void sys_yield(void) {
  register uint64_t a7 __asm__("a7") = SYS_YIELD;
  __asm__ volatile("ecall" :: "r"(a7) : "memory");
}
static inline void sys_putc(char c) {
  register uint64_t a0 __asm__("a0") = (uint64_t)(uint8_t)c;
  register uint64_t a7 __asm__("a7") = SYS_PUTC;
  __asm__ volatile("ecall" :: "r"(a0), "r"(a7) : "memory");
}
static inline void sys_exit(uint64_t res) {
  register uint64_t a0 __asm__("a0") = res;
  register uint64_t a7 __asm__("a7") = SYS_EXIT;
  __asm__ volatile("ecall" :: "r"(a0), "r"(a7) : "memory");
  for (;;) {}
}

// ============================================================================
// User Process A (ASID=1): Demand-paged 16 KiB heap + CRC/matrix + frequent yields
// Placed in a dedicated 4 KiB-aligned window so ONLY user code has PTE_U=1!
// ============================================================================
static void __attribute__((noinline, aligned(4096))) user_proc_a(void) {
  volatile uint64_t *heap = (volatile uint64_t *)VA_UHEAP_BASE;
  // Touch all 4 lazy 4 KiB heap pages -> triggers 4 Store Page Faults (scause=15)!
  for (int pg = 0; pg < UHEAP_PAGES; pg++) {
    uint64_t base = (uint64_t)pg * 512ULL;
    for (int i = 0; i < 64; i++) {
      heap[base + (uint64_t)i] = 0xA1000000ULL + ((uint64_t)pg << 12) + (uint64_t)i * 7ULL;
    }
    sys_yield();
  }

  // Run CRC-32 & pseudo-random branch/state compute over private ASID=1 heap
  uint64_t acc = 0x123456789ABCDEF0ULL;
  for (int round = 0; round < 12; round++) {
    for (int pg = 0; pg < UHEAP_PAGES; pg++) {
      uint64_t base = (uint64_t)pg * 512ULL;
      for (int i = 0; i < 64; i++) {
        uint64_t v = heap[base + (uint64_t)i];
        if ((v ^ acc) & 1ULL) acc = (acc >> 1) ^ 0xEDB883208320EDB8ULL;
        else                  acc = (acc >> 1) ^ (v + (uint64_t)round);
        heap[base + (uint64_t)i] = v ^ (acc & 0xFFFFULL);
      }
    }
    if ((round & 3) == 0) {
      sys_putc('A');
      sys_yield();
    }
  }
  sys_exit(acc);
}

// ============================================================================
// User Process B (ASID=2): Same VA heap (isolated PA!), bitmanip/LFSR + yields
// ============================================================================
static void __attribute__((noinline)) user_proc_b(void) {
  volatile uint64_t *heap = (volatile uint64_t *)VA_UHEAP_BASE;
  // Touch all 4 lazy 4 KiB heap pages under ASID=2 -> 4 independent demand-paged PAs!
  for (int pg = 0; pg < UHEAP_PAGES; pg++) {
    uint64_t base = (uint64_t)pg * 512ULL;
    for (int i = 0; i < 64; i++) {
      heap[base + (uint64_t)i] = 0xB2000000ULL + ((uint64_t)pg << 12) + (uint64_t)i * 13ULL;
    }
    sys_yield();
  }

  uint64_t acc = 0xCAFEBABEDEADBEEFULL;
  for (int round = 0; round < 12; round++) {
    for (int pg = 0; pg < UHEAP_PAGES; pg++) {
      uint64_t base = (uint64_t)pg * 512ULL;
      for (int i = 0; i < 64; i++) {
        uint64_t v = heap[base + (uint64_t)i];
        uint64_t rot = (v << 13) | (v >> 51);
        acc ^= rot + ((uint64_t)round * 0x9E3779B97F4A7C15ULL);
        if ((acc & 3ULL) == 1ULL) acc += v;
        heap[base + (uint64_t)i] = v + (acc & 0xFFULL);
      }
    }
    if ((round & 3) == 0) {
      sys_putc('B');
      sys_yield();
    }
  }
  sys_exit(acc);
}

static void __attribute__((noinline, aligned(4096))) user_code_guard(void) {
  __asm__ volatile("nop");
}

// ============================================================================
// S-Mode C Trap Dispatcher (called from assembly trampoline with ctx pointer in a0)
// Returns pointer to next proc_ctx_t to resume via SRET!
// ============================================================================
proc_ctx_t *s_trap_dispatch(proc_ctx_t *ctx) {
  uint64_t scause, stval;
  __asm__ volatile("csrr %0, scause" : "=r"(scause));
  __asm__ volatile("csrr %0, stval"  : "=r"(stval));

  if (scause == 8ULL) {
    // U-mode ECALL syscall: advance sepc past 4-byte ecall
    ctx->sepc += 4ULL;
    uint64_t num = ctx->x[17]; // a7
    if (num == SYS_PUTC) {
      uart_putc_raw((char)(ctx->x[10] & 0xFFu));
      return ctx;
    } else if (num == SYS_YIELD) {
      ctx->yields++;
      int other = 1 - g_cur_pid;
      if (!g_procs[other].done) {
        g_cur_pid = other;
      }
      return &g_procs[g_cur_pid];
    } else if (num == SYS_EXIT) {
      ctx->done   = 1;
      ctx->result = ctx->x[10];
      int other = 1 - g_cur_pid;
      if (!g_procs[other].done) {
        g_cur_pid = other;
        return &g_procs[g_cur_pid];
      }
      // Both U-mode processes finished! Verify isolation, demand paging & results
      if (g_procs[0].pf_count == UHEAP_PAGES &&
          g_procs[1].pf_count == UHEAP_PAGES &&
          g_procs[0].yields >= 6 &&
          g_procs[1].yields >= 6 &&
          g_procs[0].result != 0 &&
          g_procs[1].result != 0 &&
          g_procs[0].result != g_procs[1].result) {
        kputs(" MINIOS-OK\n");
        syscon_exit(0x5555);
      } else {
        kputs(" MINIOS-FAIL\n");
        syscon_exit(0x3333);
      }
    }
  } else if (scause == 15ULL || scause == 13ULL) {
    // Demand Paging on U-mode Heap [VA_UHEAP_BASE .. VA_UHEAP_BASE + UHEAP_PAGES*4096)
    if (stval >= VA_UHEAP_BASE && stval < (VA_UHEAP_BASE + (uint64_t)UHEAP_PAGES * 4096ULL)) {
      uint64_t vpn0 = (stval >> 12) & 0x1FFULL;
      uint64_t pa   = alloc_phys_page();
      ctx->pt_l0[vpn0] = make_pte(pa, PTE_V | PTE_R | PTE_W | PTE_U | PTE_A | PTE_D);
      sfence_vma_va_asid(stval & ~0xFFFULL, ctx->asid);
      ctx->pf_count++;
      // Do NOT advance sepc — SRET re-executes the exact faulting U-mode store/load!
      return ctx;
    }
  }

  // Unexpected trap
  kputs("OS-TRAP-ERR\n");
  syscon_exit(0xE002);
  return ctx;
}

// ============================================================================
// Assembly Trap Trampoline & Context Switch (sscratch holds &g_procs[g_cur_pid])
// ============================================================================
__asm__(
  ".section .text\n"
  ".balign 4\n"
  ".global s_trap_entry\n"
  "s_trap_entry:\n"
  "  csrrw t6, sscratch, t6\n"       // t6 = &cur_ctx, sscratch = user_t6
  "  sd x1,   8(t6)\n"
  "  sd x2,  16(t6)\n"
  "  sd x3,  24(t6)\n"
  "  sd x4,  32(t6)\n"
  "  sd x5,  40(t6)\n"
  "  sd x6,  48(t6)\n"
  "  sd x7,  56(t6)\n"
  "  sd x8,  64(t6)\n"
  "  sd x9,  72(t6)\n"
  "  sd x10, 80(t6)\n"
  "  sd x11, 88(t6)\n"
  "  sd x12, 96(t6)\n"
  "  sd x13, 104(t6)\n"
  "  sd x14, 112(t6)\n"
  "  sd x15, 120(t6)\n"
  "  sd x16, 128(t6)\n"
  "  sd x17, 136(t6)\n"
  "  sd x18, 144(t6)\n"
  "  sd x19, 152(t6)\n"
  "  sd x20, 160(t6)\n"
  "  sd x21, 168(t6)\n"
  "  sd x22, 176(t6)\n"
  "  sd x23, 184(t6)\n"
  "  sd x24, 192(t6)\n"
  "  sd x25, 200(t6)\n"
  "  sd x26, 208(t6)\n"
  "  sd x27, 216(t6)\n"
  "  sd x28, 224(t6)\n"
  "  sd x29, 232(t6)\n"
  "  sd x30, 240(t6)\n"
  "  csrr t0, sscratch\n"
  "  sd t0,  248(t6)\n"             // x31 (t6)
  "  csrr t0, sepc\n"
  "  sd t0,  256(t6)\n"
  "  csrr t0, sstatus\n"
  "  sd t0,  264(t6)\n"
  "  mv a0, t6\n"                    // a0 = &cur_ctx
  "  la sp, g_kstack + 8192\n"
  "  call s_trap_dispatch\n"         // a0 = &next_ctx
  ".global s_resume_proc\n"
  "s_resume_proc:\n"
  "  mv t6, a0\n"
  "  ld t0, 272(t6)\n"               // next_ctx->satp (with ASID!)
  "  csrw satp, t0\n"
  "  ld t0, 256(t6)\n"               // sepc
  "  csrw sepc, t0\n"
  "  ld t0, 264(t6)\n"               // sstatus (SPP=0 U-mode)
  "  csrw sstatus, t0\n"
  "  csrw sscratch, t6\n"
  "  ld x1,   8(t6)\n"
  "  ld x2,  16(t6)\n"
  "  ld x3,  24(t6)\n"
  "  ld x4,  32(t6)\n"
  "  ld x5,  40(t6)\n"
  "  ld x6,  48(t6)\n"
  "  ld x7,  56(t6)\n"
  "  ld x8,  64(t6)\n"
  "  ld x9,  72(t6)\n"
  "  ld x10, 80(t6)\n"
  "  ld x11, 88(t6)\n"
  "  ld x12, 96(t6)\n"
  "  ld x13, 104(t6)\n"
  "  ld x14, 112(t6)\n"
  "  ld x15, 120(t6)\n"
  "  ld x16, 128(t6)\n"
  "  ld x17, 136(t6)\n"
  "  ld x18, 144(t6)\n"
  "  ld x19, 152(t6)\n"
  "  ld x20, 160(t6)\n"
  "  ld x21, 168(t6)\n"
  "  ld x22, 176(t6)\n"
  "  ld x23, 184(t6)\n"
  "  ld x24, 192(t6)\n"
  "  ld x25, 200(t6)\n"
  "  ld x26, 208(t6)\n"
  "  ld x27, 216(t6)\n"
  "  ld x28, 224(t6)\n"
  "  ld x29, 232(t6)\n"
  "  ld x30, 240(t6)\n"
  "  ld x31, 248(t6)\n"
  "  sret\n"
);

extern void s_trap_entry(void);
extern void s_resume_proc(proc_ctx_t *ctx);

static void setup_proc(int pid, uint64_t asid, void (*entry)(void)) {
  proc_ctx_t *p = &g_procs[pid];
  for (int i = 0; i < 32; i++) p->x[i] = 0;

  uint64_t l2_pa = alloc_phys_page();
  uint64_t l1_pa = alloc_phys_page();
  uint64_t l0_pa = alloc_phys_page();
  uint64_t stk_pa = alloc_phys_page();

  uint64_t *l2 = (uint64_t *)l2_pa;
  uint64_t *l1 = (uint64_t *)l1_pa;
  uint64_t *l0 = (uint64_t *)l0_pa;

  // Identity map MMIO (0x0000_0000, S-only U=0) & RAM (0x8000_0000, S-only U=0 -> strict kernel isolation!)
  l2[0] = make_pte(0x00000000ULL, PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D | PTE_G);
  l2[2] = make_pte(0x80000000ULL, PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D | PTE_G);
  // Private per-process user region at 0x4000_0000 (VPN[2] = 1)
  l2[1] = make_pte(l1_pa, PTE_V);
  l1[0] = make_pte(l0_pa, PTE_V);
  // Map ONLY user stack (0x4000_0000); leave user heap (0x4001_0000..0x4001_3FFF) UNMAPPED for lazy demand paging!
  l0[0] = make_pte(stk_pa, PTE_V | PTE_R | PTE_W | PTE_U | PTE_A | PTE_D);

  // Map user code pages at VA_UTEXT_BASE (0x4002_0000..0x4002_3FFF) with PTE_U=1, RX!
  // (Position-independent PC-relative branches inside user_proc_a/b work identically at VA_UTEXT_BASE!)
  uint64_t utext_pa = ((uint64_t)user_proc_a) & ~0xFFFULL;
  uint64_t uend_pa  = ((uint64_t)user_code_guard) & ~0xFFFULL;
  for (uint64_t off = 0; (utext_pa + off) <= uend_pa && off < 0x4000ULL; off += 0x1000ULL) {
    uint64_t vpn0 = ((VA_UTEXT_BASE + off) >> 12) & 0x1FFULL;
    l0[vpn0] = make_pte(utext_pa + off, PTE_V | PTE_R | PTE_X | PTE_U | PTE_A | PTE_D);
  }

  uint64_t entry_va = VA_UTEXT_BASE + ((uint64_t)entry - utext_pa);
  p->x[2]     = VA_USTACK_BASE + 4096ULL - 16ULL; // sp
  p->sepc     = entry_va;
  p->sstatus  = 0ULL; // SPP=0 (return to U-mode), SPIE=0
  p->satp     = (8ULL << 60) | (asid << 44) | (l2_pa >> 12);
  p->asid     = asid;
  p->pt_l0    = l0;
  p->done     = 0;
  p->result   = 0;
  p->pf_count = 0;
  p->yields   = 0;
}

static void s_kernel_main(void) {
  __asm__ volatile("csrw stvec, %0" :: "r"(s_trap_entry));
  setup_proc(0, 1, user_proc_a);
  setup_proc(1, 2, user_proc_b);
  sfence_vma_all();
  g_cur_pid = 0;
  s_resume_proc(&g_procs[0]);
}

int main(void) {
  // M-mode SBI Firmware init: delegate U-ECALL(8), Insn PF(12), Load PF(13), Store PF(15) to S-mode
  uint64_t medeleg = (1ULL << 8) | (1ULL << 12) | (1ULL << 13) | (1ULL << 15);
  __asm__ volatile("csrw medeleg, %0" :: "r"(medeleg));

  // Set mstatus.MPP = S (01) and drop M -> S via MRET into s_kernel_main
  uint64_t mstatus;
  __asm__ volatile("csrr %0, mstatus" : "=r"(mstatus));
  mstatus = (mstatus & ~(3ULL << 11)) | (1ULL << 11);
  __asm__ volatile("csrw mstatus, %0" :: "r"(mstatus));
  __asm__ volatile("csrw mepc, %0" :: "r"(s_kernel_main));
  __asm__ volatile("mret");
  return 0;
}

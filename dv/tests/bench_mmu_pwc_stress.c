// SPDX-License-Identifier: MIT
// Vela-RV64 M17 MMU Page-Walk Cache (PWC) & STLB Capacity Stress Benchmark
// Exercises Sv39 multi-page translation dynamics (1,024 x 4 KiB = 4 MiB mapped via 2 L0 tables):
//   Phase 1 (384-page working set): exceeds 256-STLB -> tests STLB 256->512 & PWC walk collapse
//   Phase 2 (768-page working set): exceeds 512-STLB -> pure PWC 3-level -> 1-level walk collapse
//   Phase 3 (Dual-ASID 320-page switching): tests ASID-tagged STLB & PWC retention without SFENCE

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

// Physical memory layout inside 16 MiB RAM (0x8000_0000..0x80FF_FFFF):
//   Page tables:  0x8030_0000 .. 0x8030_FFFF (64 KiB)
//   Data arena:   0x8040_0000 .. 0x807F_FFFF (4 MiB = 1,024 x 4 KiB pages)
#define PT_L2_A1     0x80300000ULL
#define PT_L1_A1     0x80301000ULL
#define PT_L0_A1_0   0x80302000ULL
#define PT_L0_A1_1   0x80303000ULL

#define PT_L2_A2     0x80304000ULL
#define PT_L1_A2     0x80305000ULL
#define PT_L0_A2_0   0x80306000ULL

#define DATA_PA_BASE 0x80400000ULL
#define DATA_VA_BASE 0x40000000ULL

static inline void putc_u(char c) { *(volatile uint8_t *)UART0_BASE = (uint8_t)c; }
static void puts_u(const char *s) { while (*s) putc_u(*s++); }
static inline void exit_code(uint32_t code) {
  *(volatile uint32_t *)SYSCON_BASE = code;
  for (;;) {}
}

static inline uint64_t mk_pte(uint64_t pa, uint64_t flags) {
  return ((pa >> 12) << 10) | flags;
}

static void zero_page(uint64_t pa) {
  uint64_t *p = (uint64_t *)pa;
  for (int i = 0; i < 512; i++) p[i] = 0ULL;
}

static uint64_t g_s_stack[512] __attribute__((aligned(16)));

static void __attribute__((noinline)) s_mode_main(void) {
  // Build ASID=1 Sv39 tables:
  //   0x0000_0000 (1G): MMIO (G|R|W|A|D)
  //   0x8000_0000 (1G): RAM/Code identity (G|R|W|X|A|D)
  //   0x4000_0000 .. 0x403F_FFFF (1024 x 4 KiB): RW data pages (non-global, ASID=1)
  zero_page(PT_L2_A1);
  zero_page(PT_L1_A1);
  zero_page(PT_L0_A1_0);
  zero_page(PT_L0_A1_1);

  uint64_t *l2_a1  = (uint64_t *)PT_L2_A1;
  uint64_t *l1_a1  = (uint64_t *)PT_L1_A1;
  uint64_t *l0_a10 = (uint64_t *)PT_L0_A1_0;
  uint64_t *l0_a11 = (uint64_t *)PT_L0_A1_1;

  l2_a1[0] = mk_pte(0x00000000ULL, PTE_V | PTE_R | PTE_W | PTE_G | PTE_A | PTE_D);
  l2_a1[2] = mk_pte(0x80000000ULL, PTE_V | PTE_R | PTE_W | PTE_X | PTE_G | PTE_A | PTE_D);
  l2_a1[1] = mk_pte(PT_L1_A1, PTE_V);
  l1_a1[0] = mk_pte(PT_L0_A1_0, PTE_V);
  l1_a1[1] = mk_pte(PT_L0_A1_1, PTE_V);

  for (uint32_t i = 0; i < 512U; i++) {
    uint64_t pa0 = DATA_PA_BASE + ((uint64_t)i << 12);
    uint64_t pa1 = DATA_PA_BASE + ((uint64_t)(i + 512U) << 12);
    l0_a10[i] = mk_pte(pa0, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D);
    l0_a11[i] = mk_pte(pa1, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D);
    // Seed 1 word per page directly via identity physical mapping before enabling Sv39
    *(volatile uint64_t *)pa0 = ((uint64_t)i * 0x9E3779B97F4A7C15ULL) ^ 0x1111222233334444ULL;
    *(volatile uint64_t *)pa1 = ((uint64_t)(i + 512U) * 0xBF58476D1CE4E5B9ULL) ^ 0x5555666677778888ULL;
  }

  // Build ASID=2 Sv39 tables (maps VA 0x4000_0000..0x4009_FFFF to pages 512..671)
  zero_page(PT_L2_A2);
  zero_page(PT_L1_A2);
  zero_page(PT_L0_A2_0);
  uint64_t *l2_a2  = (uint64_t *)PT_L2_A2;
  uint64_t *l1_a2  = (uint64_t *)PT_L1_A2;
  uint64_t *l0_a20 = (uint64_t *)PT_L0_A2_0;

  l2_a2[0] = mk_pte(0x00000000ULL, PTE_V | PTE_R | PTE_W | PTE_G | PTE_A | PTE_D);
  l2_a2[2] = mk_pte(0x80000000ULL, PTE_V | PTE_R | PTE_W | PTE_X | PTE_G | PTE_A | PTE_D);
  l2_a2[1] = mk_pte(PT_L1_A2, PTE_V);
  l1_a2[0] = mk_pte(PT_L0_A2_0, PTE_V);
  for (uint32_t i = 0; i < 256U; i++) {
    uint64_t pa = DATA_PA_BASE + ((uint64_t)(i + 512U) << 12);
    l0_a20[i] = mk_pte(pa, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D);
  }

  uint64_t satp_a1 = (8ULL << 60) | (1ULL << 44) | (PT_L2_A1 >> 12);
  uint64_t satp_a2 = (8ULL << 60) | (2ULL << 44) | (PT_L2_A2 >> 12);

  __asm__ volatile("csrw satp, %0\n\tsfence.vma" :: "r"(satp_a1) : "memory");

  uint64_t acc0 = 0x123456789ABCDEF0ULL;
  uint64_t acc1 = 0x0FEDCBA987654321ULL;
  volatile uint64_t *va_base = (volatile uint64_t *)DATA_VA_BASE;

  // Phase 1: 384-page working set (exceeds 256-STLB, fits in 512-STLB!)
  // Stride 137 pages mod 384 (gcd(137, 384)=1) x 4 rounds = 1,536 page hops
  uint32_t pg = 0U;
  for (int r = 0; r < 4; r++) {
    for (int k = 0; k < 384; k++) {
      uint64_t v = va_base[(uint64_t)pg << 9];
      acc0 ^= v + (uint64_t)k;
      va_base[((uint64_t)pg << 9) + 1U] = acc0 ^ (uint64_t)r;
      pg += 137U;
      if (pg >= 384U) pg -= 384U;
    }
  }

  // Phase 2: 768-page working set (exceeds BOTH 256 & 512 STLB -> pure PWC acceleration!)
  // Stride 251 pages mod 768 (gcd(251, 768)=1) x 3 rounds = 2,304 page hops across 2 L0 tables
  pg = 0U;
  for (int r = 0; r < 3; r++) {
    for (int k = 0; k < 768; k++) {
      uint64_t v = va_base[(uint64_t)pg << 9];
      acc1 += (v ^ (acc0 >> 7)) + 3ULL;
      pg += 251U;
      if (pg >= 768U) pg -= 768U;
    }
  }

  // Phase 3: Dual-ASID context alternation (ASID=1 160 pages <-> ASID=2 160 pages = 320 pages)
  // Switches satp without SFENCE.VMA -> tests ASID-tagged STLB & PWC!
  for (int r = 0; r < 4; r++) {
    __asm__ volatile("csrw satp, %0" :: "r"(satp_a1) : "memory");
    for (uint32_t i = 0; i < 160U; i++) {
      acc0 ^= va_base[(uint64_t)i << 9];
    }
    __asm__ volatile("csrw satp, %0" :: "r"(satp_a2) : "memory");
    for (uint32_t i = 0; i < 160U; i++) {
      acc1 += va_base[(uint64_t)i << 9];
    }
  }

  // Disable Sv39 cleanly before printing & exiting
  __asm__ volatile("csrw satp, zero\n\tsfence.vma" ::: "memory");
  uint64_t fin = acc0 ^ acc1;
  puts_u("MMUPWC-");
  putc_u('0' + (char)(fin & 7ULL));
  putc_u('\n');
  exit_code(0x5555U);
}

int main(void) {
  // Drop M-mode -> S-mode via MRET (mstatus.MPP = 01)
  uint64_t mstatus;
  __asm__ volatile("csrr %0, mstatus" : "=r"(mstatus));
  mstatus = (mstatus & ~(3ULL << 11)) | (1ULL << 11);
  __asm__ volatile(
    "csrw mstatus, %0\n\t"
    "csrw mepc, %1\n\t"
    "mv   sp, %2\n\t"
    "mret\n\t"
    :: "r"(mstatus), "r"((uint64_t)s_mode_main), "r"((uint64_t)&g_s_stack[510])
    : "memory"
  );
  return 0;
}

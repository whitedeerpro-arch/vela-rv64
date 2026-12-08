// SPDX-License-Identifier: MIT
// Vela-RV64 M13 Sv39 64 KB True VIPT 1-Bit Color Synonym Aliasing Stress Test
// Maps the EXACT SAME 4 KiB physical pages to opposite VA[12] color slots (VA[12]=0 vs VA[12]=1)
// and hammers L1D dirty alias writeback/migration, dual-port loads, STLF across synonyms,
// 64-store bursts, RV64A AMOs, and self-modifying code (FENCE.I) across opposite L1I colors.

#include <stdint.h>

#define UART0_BASE      0x10000000ULL
#define SYSCON_BASE     0x10002000ULL

#define PTE_V (1ULL << 0)
#define PTE_R (1ULL << 1)
#define PTE_W (1ULL << 2)
#define PTE_X (1ULL << 3)
#define PTE_G (1ULL << 5)
#define PTE_A (1ULL << 6)
#define PTE_D (1ULL << 7)

// Physical pages (in RAM, well above code/stack)
#define PT_L2_PA        0x80200000ULL
#define PT_L1_PA        0x80201000ULL
#define PT_L0_PA        0x80202000ULL
#define PHYS_DATA_PA    0x80210000ULL   // PA[12] == 0
#define PHYS_DATA2_PA   0x80211000ULL   // PA[12] == 1 (tests VA[12]==0 mapping PA[12]==1!)
#define PHYS_CODE_PA    0x80212000ULL   // Self-modifying code page
#define PHYS_EVICT_PA   0x80220000ULL   // 16 contiguous pages = 64 KB eviction pool

// Virtual alias addresses (VPN[2]=1 -> 0x4000_0000)
#define VA_DATA_C0      0x40000000ULL   // VA[12] = 0 -> PHYS_DATA_PA  (PA[12]=0)
#define VA_DATA_C1      0x40001000ULL   // VA[12] = 1 -> PHYS_DATA_PA  (PA[12]=0, OPPOSITE!)
#define VA_DATA2_C0     0x40002000ULL   // VA[12] = 0 -> PHYS_DATA2_PA (PA[12]=1, OPPOSITE!)
#define VA_DATA2_C1     0x40003000ULL   // VA[12] = 1 -> PHYS_DATA2_PA (PA[12]=1)
#define VA_CODE_C0      0x40004000ULL   // VA[12] = 0 -> PHYS_CODE_PA
#define VA_CODE_C1      0x40005000ULL   // VA[12] = 1 -> PHYS_CODE_PA
#define VA_EVICT_BASE   0x40010000ULL   // 16 pages = 64 KB eviction sweep

static inline void uart_putc(char c) {
  *(volatile uint8_t *)UART0_BASE = (uint8_t)c;
}
static void kputs(const char *s) {
  while (*s) uart_putc(*s++);
}
static inline void syscon_exit(uint32_t code) {
  *(volatile uint32_t *)SYSCON_BASE = code;
  for (;;) {}
}
static inline uint64_t make_pte(uint64_t pa, uint64_t flags) {
  return ((pa >> 12) << 10) | flags;
}
static void zero_page(uint64_t pa) {
  volatile uint64_t *p = (volatile uint64_t *)pa;
  for (int i = 0; i < 512; i++) p[i] = 0;
}

static void __attribute__((noinline)) s_alias_tests(void) {
  volatile uint64_t *c0  = (volatile uint64_t *)VA_DATA_C0;
  volatile uint64_t *c1  = (volatile uint64_t *)VA_DATA_C1;
  volatile uint64_t *d0  = (volatile uint64_t *)VA_DATA2_C0;
  volatile uint64_t *d1  = (volatile uint64_t *)VA_DATA2_C1;
  volatile uint64_t *ev  = (volatile uint64_t *)VA_EVICT_BASE;

  // Phase 1: Dirty store via VA_DATA_C0 (color 0), immediate load via VA_DATA_C1 (color 1)
  // Covers all 64 cache lines in the 4 KiB page!
  for (uint64_t line = 0; line < 64; line++) {
    uint64_t idx = line * 8ULL + (line & 7ULL);
    uint64_t val = 0x1111000000000000ULL ^ (line * 0x0101010101010101ULL);
    c0[idx] = val;
  }
  for (uint64_t line = 0; line < 64; line++) {
    uint64_t idx = line * 8ULL + (line & 7ULL);
    uint64_t exp = 0x1111000000000000ULL ^ (line * 0x0101010101010101ULL);
    if (c1[idx] != exp) syscon_exit(0xBAD1);
  }

  // Phase 2: Dirty store via VA_DATA_C1 (color 1), immediate load via VA_DATA_C0 (color 0)
  // Also test PA[12]==1 mapped under VA[12]==0 (d0) vs VA[12]==1 (d1)
  for (uint64_t line = 0; line < 64; line++) {
    uint64_t idx = line * 8ULL + ((line + 3ULL) & 7ULL);
    uint64_t v1  = 0x2222000000000000ULL + (line * 0x13579BDF2468ACE1ULL);
    uint64_t v2  = 0x3333000000000000ULL + (line * 0xFEDCBA9876543211ULL);
    c1[idx] = v1;
    d0[idx] = v2;
  }
  for (uint64_t line = 0; line < 64; line++) {
    uint64_t idx = line * 8ULL + ((line + 3ULL) & 7ULL);
    uint64_t e1  = 0x2222000000000000ULL + (line * 0x13579BDF2468ACE1ULL);
    uint64_t e2  = 0x3333000000000000ULL + (line * 0xFEDCBA9876543211ULL);
    if (c0[idx] != e1) syscon_exit(0xBAD2);
    if (d1[idx] != e2) syscon_exit(0xBAD2);
  }

  // Phase 3: Interleaved back-to-back Ping-Pong RMW & Dual-Port simultaneous synonym loads
  // Tests SQ drain color, STLF across opposite VA colors, and dual-port same-PA cross-color races
  uint64_t acc = 0;
  for (uint64_t i = 0; i < 128; i++) {
    uint64_t idx = (i * 5ULL) & 511ULL;
    uint64_t a = 0x5A5A0000ULL + i * 17ULL;
    c0[idx] = a;
    uint64_t r1 = c1[idx]; // Immediate cross-color load (hits STLF or triggers dirty alias WB!)
    if (r1 != a) syscon_exit(0xBAD3);
    c1[idx] = r1 + 0x100000001ULL;
    uint64_t r2 = c0[idx];
    uint64_t r3 = c1[idx]; // Dual-port back-to-back load to opposite colors of same line!
    if ((r2 != (a + 0x100000001ULL)) || (r3 != r2)) syscon_exit(0xBAD3);
    acc ^= r2;
  }

  // Phase 4: Byte-granular subword writes across opposite colors + 64 KB eviction sweep
  volatile uint8_t *b0 = (volatile uint8_t *)VA_DATA_C0;
  volatile uint8_t *b1 = (volatile uint8_t *)VA_DATA_C1;
  for (uint64_t i = 0; i < 256; i++) {
    b0[i * 16ULL + (i & 7ULL)] = (uint8_t)(i ^ 0xA5U);
  }
  // Sweep 64 KB eviction pool (1024 lines) to force dirty victims to L2 and back
  uint64_t ev_sum = 0;
  for (uint64_t i = 0; i < 1024; i++) {
    ev[i * 8ULL] = i * 31ULL + 7ULL;
    ev_sum += ev[i * 8ULL];
  }
  for (uint64_t i = 0; i < 256; i++) {
    if (b1[i * 16ULL + (i & 7ULL)] != (uint8_t)(i ^ 0xA5U)) syscon_exit(0xBAD4);
  }

  // Phase 5: RV64A Atomic (amoadd.d) via color 1 on dirty line written via color 0
  c0[16] = 1000ULL;
  uint64_t old_v = 0;
  uint64_t add_v = 42ULL;
  __asm__ volatile("amoadd.d %0, %2, (%1)"
                   : "=r"(old_v)
                   : "r"(&c1[16]), "r"(add_v)
                   : "memory");
  if ((old_v != 1000ULL) || (c0[16] != 1042ULL) || (c1[16] != 1042ULL)) {
    syscon_exit(0xBAD5);
  }

  // Phase 6: Self-Modifying Code across opposite 64 KB VIPT L1I colors!
  // Write `addi a0, a0, 7; ret` (0x00750513, 0x00008067) via VA_CODE_C0 -> fence.i -> execute via VA_CODE_C1
  volatile uint32_t *code0 = (volatile uint32_t *)VA_CODE_C0;
  volatile uint32_t *code1 = (volatile uint32_t *)VA_CODE_C1;
  typedef uint64_t (*fn_t)(uint64_t);
  fn_t fn0 = (fn_t)VA_CODE_C0;
  fn_t fn1 = (fn_t)VA_CODE_C1;

  code0[0] = 0x00750513U; // addi a0, a0, 7
  code0[1] = 0x00008067U; // jalr x0, 0(ra) (ret)
  __asm__ volatile("fence.i" ::: "memory");
  if (fn1(100ULL) != 107ULL) syscon_exit(0xBAD6);
  if (fn0(100ULL) != 107ULL) syscon_exit(0xBAD6);

  // Patch via VA_CODE_C1 (`addi a0, a0, 19; ret` = 0x01350513) -> fence.i -> execute via VA_CODE_C0!
  code1[0] = 0x01350513U; // addi a0, a0, 19
  code1[1] = 0x00008067U; // ret
  __asm__ volatile("fence.i" ::: "memory");
  if (fn0(100ULL) != 119ULL) syscon_exit(0xBAD6);
  if (fn1(100ULL) != 119ULL) syscon_exit(0xBAD6);

  if ((acc ^ ev_sum) == 0ULL) syscon_exit(0xBAD7); // Prevent dead-code elimination
  kputs("VIPT_ALIAS_PASS\n");
  syscon_exit(0x5555);
}

static void s_setup_and_run(void) {
  zero_page(PT_L2_PA);
  zero_page(PT_L1_PA);
  zero_page(PT_L0_PA);
  zero_page(PHYS_DATA_PA);
  zero_page(PHYS_DATA2_PA);
  zero_page(PHYS_CODE_PA);

  uint64_t *l2 = (uint64_t *)PT_L2_PA;
  uint64_t *l1 = (uint64_t *)PT_L1_PA;
  uint64_t *l0 = (uint64_t *)PT_L0_PA;

  uint64_t rwx = PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D | PTE_G;
  uint64_t rw  = PTE_V | PTE_R | PTE_W | PTE_A | PTE_D;

  // Identity 1 GiB gigapages for MMIO (0x0000_0000) and RAM (0x8000_0000)
  l2[0] = make_pte(0x00000000ULL, rwx);
  l2[2] = make_pte(0x80000000ULL, rwx);
  // 3-level Sv39 tree for 0x4000_0000 (VPN[2]=1, VPN[1]=0)
  l2[1] = make_pte(PT_L1_PA, PTE_V);
  l1[0] = make_pte(PT_L0_PA, PTE_V);

  // Opposite-color synonym mappings!
  l0[0] = make_pte(PHYS_DATA_PA,  rw);                       // VA_DATA_C0  (VA[12]=0 -> PA[12]=0)
  l0[1] = make_pte(PHYS_DATA_PA,  rw);                       // VA_DATA_C1  (VA[12]=1 -> PA[12]=0)
  l0[2] = make_pte(PHYS_DATA2_PA, rw);                       // VA_DATA2_C0 (VA[12]=0 -> PA[12]=1)
  l0[3] = make_pte(PHYS_DATA2_PA, rw);                       // VA_DATA2_C1 (VA[12]=1 -> PA[12]=1)
  l0[4] = make_pte(PHYS_CODE_PA,  PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D); // VA_CODE_C0
  l0[5] = make_pte(PHYS_CODE_PA,  PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D); // VA_CODE_C1

  // 16 contiguous pages at VA_EVICT_BASE (VPN[0] = 16..31)
  for (uint64_t p = 0; p < 16; p++) {
    l0[16 + p] = make_pte(PHYS_EVICT_PA + (p << 12), rw);
  }

  uint64_t satp = (8ULL << 60) | (1ULL << 44) | (PT_L2_PA >> 12);
  // Flush dirty page-table pages from L1D -> L2 before enabling Sv39 PTW!
  __asm__ volatile("sfence.vma\ncsrw satp, %0\nsfence.vma" :: "r"(satp) : "memory");
  s_alias_tests();
}

int main(void) {
  // Drop M -> S via MRET so Sv39 translation is active
  uint64_t mstatus;
  __asm__ volatile("csrr %0, mstatus" : "=r"(mstatus));
  mstatus = (mstatus & ~(3ULL << 11)) | (1ULL << 11);
  __asm__ volatile("csrw mstatus, %0" :: "r"(mstatus));
  __asm__ volatile("csrw mepc, %0" :: "r"(s_setup_and_run));
  __asm__ volatile("mret");
  return 0;
}

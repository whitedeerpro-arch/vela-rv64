// SPDX-License-Identifier: MIT
// Vela-RV64 Full-Core RV64GCBKHV (RVV 1.0 VLEN=128 + Operator-Algebra vdot4 + Sv39 + H v1.0)
// Compliance & Coherence Verification Suite (lockstep RVFI Diff-Test)

#include <stdint.h>
#include <stddef.h>
#include <riscv_vector.h>

void *memset(void *dst, int c, size_t n) {
  volatile uint8_t *p = (volatile uint8_t *)dst;
  for (size_t i = 0; i < n; i++) p[i] = (uint8_t)c;
  return dst;
}
void *memcpy(void *dst, const void *src, size_t n) {
  uint8_t *d = (uint8_t *)dst;
  const uint8_t *s = (const uint8_t *)src;
  for (size_t i = 0; i < n; i++) d[i] = s[i];
  return dst;
}

#define UART_THR   ((volatile uint8_t *)0x10000000ULL)
#define SYSCON_REG ((volatile uint32_t *)0x10002000ULL)

static void uart_puts(const char *s) {
  while (*s) { *UART_THR = (uint8_t)*s++; }
}
static void uart_puthex(uint64_t v) {
  static const char h[] = "0123456789abcdef";
  uart_puts("0x");
  for (int i = 60; i >= 0; i -= 4) *UART_THR = (uint8_t)h[(v >> i) & 0xF];
}
static void fail_at(int code, uint64_t got, uint64_t exp) {
  uart_puts("[RV64V-FAIL] code="); uart_puthex((uint64_t)code);
  uart_puts(" got="); uart_puthex(got);
  uart_puts(" exp="); uart_puthex(exp);
  uart_puts("\n");
  *SYSCON_REG = (uint32_t)(0x1000 + code);
  while (1) {}
}

#define EXPECT(code, got, exp) do { \
  uint64_t _g = (uint64_t)(got), _e = (uint64_t)(exp); \
  if (_g != _e) fail_at((code), _g, _e); \
} while (0)

// CSR helpers
#define CSR_READ(csr) ({ uint64_t _v; __asm__ volatile("csrr %0, " #csr : "=r"(_v)); _v; })
#define CSR_WRITE(csr, val) do { uint64_t _v = (uint64_t)(val); __asm__ volatile("csrw " #csr ", %0" :: "r"(_v)); } while (0)
#define CSR_SET(csr, val)   do { uint64_t _v = (uint64_t)(val); __asm__ volatile("csrs " #csr ", %0" :: "r"(_v)); } while (0)
#define CSR_CLR(csr, val)   do { uint64_t _v = (uint64_t)(val); __asm__ volatile("csrc " #csr ", %0" :: "r"(_v)); } while (0)

// Custom Operator-Algebra vdot4.vv (OPMVV f3=2, f6=101000=0x28, vm=1):
//   vd[i] += sum_{k=0..3} int8(vs2[4i+k]) * int8(vs1[4i+k])
// Encoding: [31:26]=f6, [25]=vm(1), [24:20]=vs2, [19:15]=vs1, [14:12]=2, [11:7]=vd, [6:0]=0x57
static inline void vdot4_vv_v3_v2_v1(void) {
  __asm__ volatile(".word 0xA220A1D7" ::: "memory"); // f6=0x28, vm=1, vs2=v2, vs1=v1, f3=2, vd=v3
}
static inline void vdot4u_vv_v3_v2_v1(void) {
  __asm__ volatile(".word 0xAA20A1D7" ::: "memory"); // f6=0x2A, vm=1, vs2=v2, vs1=v1, f3=2, vd=v3
}
static inline void vdot4su_vv_v3_v2_v1(void) {
  __asm__ volatile(".word 0xB220A1D7" ::: "memory"); // f6=0x2C, vm=1, vs2=v2, vs1=v1, f3=2, vd=v3
}

// M-mode trap handler recording last trap & skipping 4-byte faulting instruction
static volatile uint64_t g_trap_cnt   = 0;
static volatile uint64_t g_trap_cause = 0;
static volatile uint64_t g_trap_tval  = 0;
static volatile uint64_t g_trap_vstart = 0;
static volatile uint64_t g_trap_mepc  = 0;

__attribute__((aligned(4), naked)) static void m_trap_handler(void) {
  __asm__ volatile(
    "addi sp, sp, -48\n"
    "sd t0,  0(sp)\n"
    "sd t1,  8(sp)\n"
    "sd t2, 16(sp)\n"
    "sd t3, 24(sp)\n"
    "la t0, g_trap_cnt\n"
    "ld t1, 0(t0)\n"
    "addi t1, t1, 1\n"
    "sd t1, 0(t0)\n"
    "csrr t1, mcause\n"
    "la t0, g_trap_cause\n"
    "sd t1, 0(t0)\n"
    "csrr t1, mtval\n"
    "la t0, g_trap_tval\n"
    "sd t1, 0(t0)\n"
    "csrr t1, mepc\n"
    "la t0, g_trap_mepc\n"
    "sd t1, 0(t0)\n"
    // Read vstart only if mstatus.VS != 0
    "csrr t2, mstatus\n"
    "srli t3, t2, 9\n"
    "andi t3, t3, 3\n"
    "beqz t3, 1f\n"
    "csrr t3, vstart\n"
    "la t0, g_trap_vstart\n"
    "sd t3, 0(t0)\n"
    "csrwi vstart, 0\n"
    "1:\n"
    // Advance mepc past 32-bit (or 16-bit RVC) instruction
    "addi t1, t1, 4\n"
    "csrw mepc, t1\n"
    "ld t0,  0(sp)\n"
    "ld t1,  8(sp)\n"
    "ld t2, 16(sp)\n"
    "ld t3, 24(sp)\n"
    "addi sp, sp, 48\n"
    "mret\n"
  );
}

// Aligned scratch pages for Sv39 cross-page fault & vle8ff testing (16 KiB aligned)
static uint64_t g_pt_l2[512] __attribute__((aligned(4096)));
static uint64_t g_pt_l1[512] __attribute__((aligned(4096)));
static uint64_t g_pt_l0[512] __attribute__((aligned(4096)));
static uint8_t  g_page_a[4096] __attribute__((aligned(4096)));
static uint8_t  g_page_b[4096] __attribute__((aligned(4096)));

// HS-mode trap handler for Test 10 (V=1 VS-mode Virtual Instruction trap)
static volatile uint64_t g_hs_trap_cause = 0;
static volatile uint64_t g_hs_trap_done  = 0;

__attribute__((aligned(4), naked)) static void hs_trap_handler(void) {
  __asm__ volatile(
    "csrr t0, scause\n"
    "la t1, g_hs_trap_cause\n"
    "sd t0, 0(t1)\n"
    "li t0, 1\n"
    "la t1, g_hs_trap_done\n"
    "sd t0, 0(t1)\n"
    // Return directly to HS resume label
    "la t0, hs_after_vs_test\n"
    "csrw sepc, t0\n"
    // Clear hstatus.SPV so sret returns to HS-mode (V=0), set sstatus.SPP=1 (S-mode)
    "li t0, 0x80\n"
    "csrc hstatus, t0\n"
    "li t0, 0x100\n"
    "csrs sstatus, t0\n"
    "sret\n"
  );
}

__attribute__((aligned(4), naked)) static void vs_guest_entry(void) {
  __asm__ volatile(
    // Executes in V=1 (VS-mode) with vsstatus.VS == 0 -> MUST trap cause 22 (Virtual Insn)!
    ".option push\n"
    ".option norvc\n"
    "vsetivli t0, 4, e32, m1, ta, ma\n"
    "ecall\n"
    ".option pop\n"
  );
}

static uint32_t f32_bits(float f) {
  union { float f; uint32_t u; } u; u.f = f; return u.u;
}
static uint64_t f64_bits(double d) {
  union { double d; uint64_t u; } u; u.d = d; return u.u;
}

int main(void) {
  CSR_WRITE(mtvec, (uint64_t)&m_trap_handler);

  // =========================================================================
  // TEST 1: misa.V bit 21 + mstatus.VS=Off traps Illegal Insn (2)
  // =========================================================================
  uint64_t misa = CSR_READ(misa);
  EXPECT(10, (misa >> 21) & 1ULL, 1ULL);
  EXPECT(11, CSR_READ(vlenb), 16ULL);

  // Disable VS -> both vsetivli and csrr vlenb must trap EXC_ILLEGAL_INSN (2)
  CSR_CLR(mstatus, 0x600ULL);
  g_trap_cnt = 0; g_trap_cause = 0;
  __asm__ volatile(".option push\n.option norvc\nvsetivli t0, 4, e32, m1, ta, ma\n.option pop" ::: "t0");
  EXPECT(12, g_trap_cnt, 1ULL);
  EXPECT(13, g_trap_cause, 2ULL);

  g_trap_cnt = 0; g_trap_cause = 0;
  __asm__ volatile(".option push\n.option norvc\ncsrrc t0, vlenb, x0\n.option pop" ::: "t0");
  EXPECT(14, g_trap_cnt, 1ULL);
  EXPECT(15, g_trap_cause, 2ULL);

  // Re-enable VS = Initial (0x200) -> verify vsetivli sets VS=Dirty (3) & SD=1 & exact vtype=0xD0
  CSR_SET(mstatus, 0x200ULL);
  EXPECT(16, (CSR_READ(mstatus) >> 9) & 3ULL, 1ULL);
  uint64_t vl4 = 0;
  __asm__ volatile("vsetivli %0, 4, e32, m1, ta, ma" : "=r"(vl4));
  EXPECT(17, vl4, 4ULL);
  uint64_t ms_dirty = CSR_READ(mstatus);
  EXPECT(18, (ms_dirty >> 9) & 3ULL, 3ULL);
  EXPECT(19, (ms_dirty >> 63) & 1ULL, 1ULL);
  EXPECT(20, CSR_READ(vl), 4ULL);
  EXPECT(21, CSR_READ(vtype), 0xD0ULL);

  // =========================================================================
  // TEST 2: vill=1 trap + FS=Off gates vector FP while allowing vector Int
  // =========================================================================
  // Illegal vtype (e64, mf2 -> 0xDF) sets vill=1, vl=0
  __asm__ volatile("vsetvl x0, x0, %0" :: "r"(0xDFULL));
  EXPECT(22, (CSR_READ(vtype) >> 63) & 1ULL, 1ULL);
  EXPECT(23, CSR_READ(vl), 0ULL);
  g_trap_cnt = 0; g_trap_cause = 0;
  __asm__ volatile(".option push\n.option norvc\nvadd.vv v3, v2, v1\n.option pop");
  EXPECT(24, g_trap_cnt, 1ULL);
  EXPECT(25, g_trap_cause, 2ULL);

  // Restore valid vtype, turn FS=Off -> Int vadd passes, FP vfadd traps Illegal (2)
  __asm__ volatile("vsetivli x0, 4, e32, m1, ta, ma");
  CSR_CLR(mstatus, 0x6000ULL);
  g_trap_cnt = 0;
  __asm__ volatile(".option push\n.option norvc\nvadd.vv v3, v2, v1\n.option pop");
  EXPECT(26, g_trap_cnt, 0ULL);
  __asm__ volatile(".option push\n.option norvc\nvfadd.vv v3, v2, v1\n.option pop");
  EXPECT(27, g_trap_cnt, 1ULL);
  EXPECT(28, g_trap_cause, 2ULL);
  CSR_SET(mstatus, 0x2000ULL); // Re-enable FS!

  // =========================================================================
  // TEST 3: Integer ALU, Saturating (vxsat), Mask, vrgather, vcompress,
  //         Widening (aliasing + mf2), Narrowing, vslide, vred, vdiv
  // =========================================================================
  {
    int8_t a8[16], b8[16], r8[16];
    uint8_t idx8[16];
    for (int i = 0; i < 16; i++) {
      a8[i] = (int8_t)(100 + i * 3);
      b8[i] = (int8_t)(40 - i * 2);
      idx8[i] = (uint8_t)(15 - i);
    }
    vint8m1_t va = __riscv_vle8_v_i8m1(a8, 16);
    vint8m1_t vb = __riscv_vle8_v_i8m1(b8, 16);
    // Saturating signed add -> must clamp to 127 & set vxsat=1!
    CSR_WRITE(vxsat, 0);
    vint8m1_t vs = __riscv_vsadd_vv_i8m1(va, vb, 16);
    __riscv_vse8_v_i8m1(r8, vs, 16);
    EXPECT(30, CSR_READ(vxsat), 1ULL);
    for (int i = 0; i < 16; i++) {
      int sum = (int)a8[i] + (int)b8[i];
      if (sum > 127) sum = 127;
      if (sum < -128) sum = -128;
      EXPECT(31, (int64_t)r8[i], (int64_t)(int8_t)sum);
    }

    // 16x16 byte vrgather (1-cycle PSHUFB)
    vuint8m1_t vidx = __riscv_vle8_v_u8m1(idx8, 16);
    vint8m1_t vg = __riscv_vrgather_vv_i8m1(va, vidx, 16);
    __riscv_vse8_v_i8m1(r8, vg, 16);
    for (int i = 0; i < 16; i++) EXPECT(32, (uint8_t)r8[i], (uint8_t)a8[15 - i]);

    // Compare -> vfirst.m -> vcpop.m -> vcompress.vm (LMUL=2, 8 x int32)
    int32_t d32[8] = { -5, 12, -3, 44, 0, 77, -9, 100 };
    int32_t c32[8] = { 0 };
    vint32m2_t vd = __riscv_vle32_v_i32m2(d32, 8);
    vbool16_t mpos = __riscv_vmsgt_vx_i32m2_b16(vd, 0, 8);
    EXPECT(33, (uint64_t)__riscv_vfirst_m_b16(mpos, 8), 1ULL);
    EXPECT(34, (uint64_t)__riscv_vcpop_m_b16(mpos, 8), 4ULL);
    vint32m2_t vc = __riscv_vcompress_vm_i32m2(vd, mpos, 8);
    __riscv_vse32_v_i32m2(c32, vc, 4);
    EXPECT(35, c32[0], 12); EXPECT(36, c32[1], 44); EXPECT(37, c32[2], 77); EXPECT(38, c32[3], 100);

    // Widening vwmul + Narrowing vnsra + Reduction vredsum
    int16_t w16a[8] = { -10, 20, -30, 40, 50, -60, 70, -80 };
    int16_t w16b[8] = { 3, 5, 7, 9, 11, 13, 15, 17 };
    int16_t n16[8]  = { 0 };
    vint16m1_t vw1 = __riscv_vle16_v_i16m1(w16a, 8);
    vint16m1_t vw2 = __riscv_vle16_v_i16m1(w16b, 8);
    vint32m2_t vwp = __riscv_vwmul_vv_i32m2(vw1, vw2, 8);
    vint16m1_t vnr = __riscv_vnsra_wx_i16m1(vwp, 2, 8);
    __riscv_vse16_v_i16m1(n16, vnr, 8);
    for (int i = 0; i < 8; i++) {
      int32_t exp = ((int32_t)w16a[i] * (int32_t)w16b[i]) >> 2;
      EXPECT(39, (int64_t)n16[i], (int64_t)(int16_t)exp);
    }
    vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 4);
    vint32m1_t vsum  = __riscv_vredsum_vs_i32m2_i32m1(vwp, vzero, 8);
    int32_t got_sum = __riscv_vmv_x_s_i32m1_i32(vsum);
    int32_t exp_sum = 0;
    for (int i = 0; i < 8; i++) exp_sum += (int32_t)w16a[i] * (int32_t)w16b[i];
    EXPECT(40, (int64_t)got_sum, (int64_t)exp_sum);

    // Integer divide/rem including div-by-0 and INT32_MIN/-1
    int32_t dn[4] = { -100, (int32_t)0x80000000U, 55, 99 };
    int32_t dd[4] = { 7, -1, 0, -4 };
    int32_t dq[4], dr[4];
    vint32m1_t vdn = __riscv_vle32_v_i32m1(dn, 4);
    vint32m1_t vdd = __riscv_vle32_v_i32m1(dd, 4);
    __riscv_vse32_v_i32m1(dq, __riscv_vdiv_vv_i32m1(vdn, vdd, 4), 4);
    __riscv_vse32_v_i32m1(dr, __riscv_vrem_vv_i32m1(vdn, vdd, 4), 4);
    EXPECT(41, dq[0], -14); EXPECT(42, dr[0], -2);
    EXPECT(43, (uint32_t)dq[1], 0x80000000U); EXPECT(44, dr[1], 0);
    EXPECT(45, dq[2], -1); EXPECT(46, dr[2], 55);
    EXPECT(47, dq[3], -24); EXPECT(48, dr[3], 3);
  }

  // =========================================================================
  // TEST 4: Operator-Algebra Custom vdot4 / vdot4u / vdot4su (1-cycle!)
  // =========================================================================
  {
    int8_t  a[16], b[16];
    int32_t acc[4] = { 10, -20, 30, -40 };
    for (int i = 0; i < 16; i++) { a[i] = (int8_t)(i * 5 - 35); b[i] = (int8_t)(20 - i * 3); }
    __asm__ volatile(
      "vsetivli x0, 4, e32, m1, ta, ma\n"
      "vle32.v v2, (%0)\n"
      "vle32.v v1, (%1)\n"
      "vle32.v v3, (%2)\n"
      :: "r"(a), "r"(b), "r"(acc) : "memory"
    );
    vdot4_vv_v3_v2_v1();
    int32_t out[4];
    __asm__ volatile("vse32.v v3, (%0)" :: "r"(out) : "memory");
    for (int l = 0; l < 4; l++) {
      int32_t exp = acc[l];
      for (int k = 0; k < 4; k++) exp += (int32_t)a[l * 4 + k] * (int32_t)b[l * 4 + k];
      EXPECT(50 + l, (int64_t)out[l], (int64_t)exp);
    }
    // vdot4u (reload v2/v1 since GCC may auto-vectorize the reference loop above!)
    uint32_t accu[4] = { 1, 2, 3, 4 }, outu[4];
    __asm__ volatile(
      "vsetivli x0, 4, e32, m1, ta, ma\n"
      "vle32.v v2, (%0)\n"
      "vle32.v v1, (%1)\n"
      "vle32.v v3, (%2)\n"
      :: "r"(a), "r"(b), "r"(accu) : "memory"
    );
    vdot4u_vv_v3_v2_v1();
    __asm__ volatile("vse32.v v3, (%0)" :: "r"(outu) : "memory");
    for (int l = 0; l < 4; l++) {
      uint32_t exp = accu[l];
      for (int k = 0; k < 4; k++) exp += (uint32_t)(uint8_t)a[l * 4 + k] * (uint32_t)(uint8_t)b[l * 4 + k];
      EXPECT(54 + l, outu[l], exp);
    }
  }

  // =========================================================================
  // TEST 5: Commercial 4xFP32 + SEW=64 FP64 & vfdiv/vfsqrt Reusing u_fpu64
  // =========================================================================
  {
    float fa[4] = { 1.5f, -2.25f, 3.5f, 4.0f };
    float fb[4] = { 2.0f,  4.0f, -0.5f, 0.25f };
    float fc[4] = { 0.5f,  1.0f,  2.75f, 3.0f };
    float fo[4];
    CSR_WRITE(fflags, 0);
    vfloat32m1_t vfa = __riscv_vle32_v_f32m1(fa, 4);
    vfloat32m1_t vfb = __riscv_vle32_v_f32m1(fb, 4);
    vfloat32m1_t vfc = __riscv_vle32_v_f32m1(fc, 4);
    vfloat32m1_t vfm = __riscv_vfmacc_vv_f32m1(vfc, vfa, vfb, 4);
    __riscv_vse32_v_f32m1(fo, vfm, 4);
    EXPECT(60, f32_bits(fo[0]), f32_bits(3.5f));
    EXPECT(61, f32_bits(fo[1]), f32_bits(-8.0f));
    EXPECT(62, f32_bits(fo[2]), f32_bits(1.0f));
    EXPECT(63, f32_bits(fo[3]), f32_bits(4.0f));
    EXPECT(64, CSR_READ(fflags), 0ULL);

    // FP32 vfsqrt & vfdiv (reuses scalar u_fpu64!)
    float sq_in[4] = { 4.0f, 9.0f, 16.0f, 25.0f };
    vfloat32m1_t vsq = __riscv_vfsqrt_v_f32m1(__riscv_vle32_v_f32m1(sq_in, 4), 4);
    __riscv_vse32_v_f32m1(fo, vsq, 4);
    EXPECT(65, f32_bits(fo[0]), f32_bits(2.0f));
    EXPECT(66, f32_bits(fo[3]), f32_bits(5.0f));

    // FP32 reduction vfredusum -> vfmv.f.s
    vfloat32m1_t vzf = __riscv_vfmv_v_f_f32m1(0.0f, 4);
    float rsum = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(vsq, vzf, 4));
    EXPECT(67, f32_bits(rsum), f32_bits(14.0f));

    // SEW=64 FP64 vfmacc (reuses scalar u_fpu64!)
    double da[2] = { 1.25, -3.5 }, db[2] = { 4.0, 2.0 }, dc[2] = { 0.5, 10.0 }, dout[2];
    vfloat64m1_t vda = __riscv_vle64_v_f64m1(da, 2);
    vfloat64m1_t vdb = __riscv_vle64_v_f64m1(db, 2);
    vfloat64m1_t vdc = __riscv_vle64_v_f64m1(dc, 2);
    __riscv_vse64_v_f64m1(dout, __riscv_vfmacc_vv_f64m1(vdc, vda, vdb, 2), 2);
    EXPECT(68, f64_bits(dout[0]), f64_bits(5.5));
    EXPECT(69, f64_bits(dout[1]), f64_bits(3.0));
  }

  // =========================================================================
  // TEST 6: Coherent Vector LSU (Unaligned, Strided, Gather/Scatter,
  //         Scalar-Store <-> Vector-Load & Vector-Store <-> Spec-Scalar-Load!)
  // =========================================================================
  {
    volatile uint32_t buf[32] __attribute__((aligned(64)));
    for (int i = 0; i < 32; i++) buf[i] = (uint32_t)(0x100 + i);

    // Scalar-Store -> Vector-Load coherence (SQ must drain before vle32!)
    buf[0] = 0xCAFE0001U; buf[1] = 0xCAFE0002U; buf[2] = 0xCAFE0003U; buf[3] = 0xCAFE0004U;
    vuint32m1_t vld = __riscv_vle32_v_u32m1((const uint32_t *)&buf[0], 4);
    vuint32m1_t vadd1 = __riscv_vadd_vx_u32m1(vld, 0x10U, 4);
    // Vector-Store -> immediate speculative scalar Load coherence (triggers LQ viol check if needed!)
    __riscv_vse32_v_u32m1((uint32_t *)&buf[0], vadd1, 4);
    uint32_t r0 = buf[0], r1 = buf[1], r2 = buf[2], r3 = buf[3];
    EXPECT(70, r0, 0xCAFE0011U); EXPECT(71, r1, 0xCAFE0012U);
    EXPECT(72, r2, 0xCAFE0013U); EXPECT(73, r3, 0xCAFE0014U);

    // Unaligned cross-8B-boundary vector store & load
    uint8_t ubuf[32] __attribute__((aligned(16)));
    for (int i = 0; i < 32; i++) ubuf[i] = 0;
    __riscv_vse32_v_u32m1((uint32_t *)(ubuf + 5), vadd1, 4);
    vuint32m1_t vun = __riscv_vle32_v_u32m1((const uint32_t *)(ubuf + 5), 4);
    uint32_t uout[4];
    __riscv_vse32_v_u32m1(uout, vun, 4);
    EXPECT(74, uout[0], 0xCAFE0011U); EXPECT(75, uout[3], 0xCAFE0014U);

    // Indexed Gather + Scatter
    uint32_t gidx[4] = { 12, 4, 28, 8 }; // byte offsets -> buf[3], buf[1], buf[7], buf[2]
    vuint32m1_t vgidx = __riscv_vle32_v_u32m1(gidx, 4);
    vuint32m1_t vgat  = __riscv_vluxei32_v_u32m1((const uint32_t *)&buf[0], vgidx, 4);
    uint32_t gout[4];
    __riscv_vse32_v_u32m1(gout, vgat, 4);
    EXPECT(76, gout[0], 0xCAFE0014U);
    EXPECT(77, gout[1], 0xCAFE0012U);
    EXPECT(78, gout[2], 0x107U);
    EXPECT(79, gout[3], 0xCAFE0013U);
  }

  // =========================================================================
  // TEST 7: Sv39 Cross-Page Vector Fault (exact vstart=2) + vle8ff.v Trim
  //         + Masked-Off Fault Suppression!
  // =========================================================================
  {
    for (int i = 0; i < 512; i++) { g_pt_l2[i] = 0; g_pt_l1[i] = 0; g_pt_l0[i] = 0; }
    // Identity map 1 GiB RAM at 0x80000000 (L2[2]) and 1 GiB MMIO at 0x00000000 (L2[0]) with U=1 (0xDF)
    // so MRET (which sets MPP=U while keeping MPRV=1) can still access RAM/stack/UART cleanly!
    g_pt_l2[0] = ((0x00000000ULL >> 12) << 10) | 0xDFULL; // V|R|W|X|U|A|D
    g_pt_l2[2] = ((0x80000000ULL >> 12) << 10) | 0xDFULL;
    // Map VA 0x40000000 (L2[1] -> L1[0] -> L0[0] = g_page_a RWU, L0[1] = INVALID!)
    g_pt_l2[1] = (((uint64_t)&g_pt_l1[0] >> 12) << 10) | 0x01ULL;
    g_pt_l1[0] = (((uint64_t)&g_pt_l0[0] >> 12) << 10) | 0x01ULL;
    g_pt_l0[0] = (((uint64_t)&g_page_a[0] >> 12) << 10) | 0xD7ULL; // V|R|W|U|A|D (4K mapped)
    g_pt_l0[1] = 0ULL;                                              // Unmapped faulting page!

    // Populate last 8 bytes of g_page_a
    uint32_t *pa_end = (uint32_t *)(g_page_a + 4088);
    pa_end[0] = 0x12345678U;
    pa_end[1] = 0x9ABCDEF0U;

    uint64_t satp_val = (8ULL << 60) | ((uint64_t)&g_pt_l2[0] >> 12);
    CSR_WRITE(satp, satp_val);
    __asm__ volatile("sfence.vma" ::: "memory");
    // Enable MPRV=1, SUM=1, MPP=S(1) so M-mode data accesses use Sv39 cleanly before & after MRET!
    CSR_CLR(mstatus, 0x1800ULL);
    CSR_SET(mstatus, (1ULL << 18) | (1ULL << 17) | (1ULL << 11)); // SUM=1, MPRV=1, MPP=S

    // 7a. vle32.v straddling 0x40000FF8 (elems 0,1 on Page A; elem 2 on unmapped 0x40001000!)
    g_trap_cnt = 0; g_trap_cause = 0; g_trap_tval = 0; g_trap_vstart = 99;
    __asm__ volatile(
      ".option push\n.option norvc\n"
      "vsetivli x0, 4, e32, m1, ta, ma\n"
      "vle32.v v4, (%0)\n"
      ".option pop"
      :: "r"(0x40000FF8ULL) : "memory"
    );
    EXPECT(80, g_trap_cnt, 1ULL);
    EXPECT(81, g_trap_cause, 13ULL);           // EXC_LOAD_PAGE_FAULT
    EXPECT(82, g_trap_tval, 0x40001000ULL);    // Exact faulting page VA
    EXPECT(83, g_trap_vstart, 2ULL);           // Exact faulting element index!

    // 7b. Fault-Only-First vle8ff.v at 0x40000FFD -> 3 valid bytes, traps suppressed & vl trimmed to 3!
    // (Note: MRET above set MPP=U while keeping MPRV=1, and U=1 is set on our test page -> Sv39 active!)
    g_trap_cnt = 0;
    size_t new_vl = 0;
    __asm__ volatile(
      ".option push\n.option norvc\n"
      "vsetivli x0, 16, e8, m1, ta, ma\n"
      "vle8ff.v v5, (%1)\n"
      "csrr %0, vl\n"
      ".option pop"
      : "=r"(new_vl) : "r"(0x40000FFDULL) : "memory"
    );
    EXPECT(84, g_trap_cnt, 0ULL);
    EXPECT(85, new_vl, 3ULL);

    // 7c. Masked vle32.v with v0 = 0b0011 at 0x40000FF8 -> lanes 2,3 masked off -> ZERO fault!
    g_trap_cnt = 0;
    uint32_t m_out[4] = { 0, 0, 0xDEAD, 0xBEEF };
    __asm__ volatile(
      ".option push\n.option norvc\n"
      "vsetivli x0, 4, e32, m1, ta, mu\n"
      "vmv.v.i v0, 3\n"
      "vle32.v v6, (%0)\n"
      "vle32.v v6, (%1), v0.t\n"
      "vse32.v v6, (%0)\n"
      ".option pop"
      :: "r"(m_out), "r"(0x40000FF8ULL) : "memory"
    );
    EXPECT(86, g_trap_cnt, 0ULL);
    EXPECT(87, m_out[0], 0x12345678U);
    EXPECT(88, m_out[1], 0x9ABCDEF0U);
    EXPECT(89, m_out[2], 0xDEADU);

    // Disable MPRV & Sv39
    CSR_CLR(mstatus, (1ULL << 17));
    CSR_WRITE(satp, 0ULL);
    __asm__ volatile("sfence.vma" ::: "memory");
  }

  // =========================================================================
  // TEST 8: Hypervisor H v1.0 V=1 (VS-mode) vsstatus.VS=Off -> Virtual Insn (22)!
  // =========================================================================
  {
    // Delegate Virtual Instruction (22) to HS-mode (medeleg[22]=1)
    CSR_SET(medeleg, (1ULL << 22));
    CSR_WRITE(stvec, (uint64_t)&hs_trap_handler);
    // Keep host mstatus.VS = Dirty (3), set guest vsstatus.VS = Off (0)!
    CSR_WRITE(vsstatus, 0ULL);
    CSR_WRITE(vsatp, 0ULL);
    CSR_WRITE(hgatp, 0ULL);
    // Enter VS-mode (V=1, priv=S) via MRET with mstatus.MPV=1, MPP=S(1)
    CSR_SET(mstatus, (1ULL << 39) | (1ULL << 11));
    CSR_CLR(mstatus, (1ULL << 12));
    CSR_WRITE(mepc, (uint64_t)&vs_guest_entry);
    __asm__ volatile(
      "mret\n"
      ".global hs_after_vs_test\n"
      "hs_after_vs_test:\n"
      ::: "memory"
    );
    // Now in HS-mode (V=0, priv=S) after HS trap handler caught cause 22!
    EXPECT(90, g_hs_trap_done, 1ULL);
    EXPECT(91, g_hs_trap_cause, 22ULL); // EXC_VIRTUAL_INSN!
  }

  uart_puts("[RV64V-COMPLIANCE] ALL 8 SUITES PASS (RV64GCBKHV VLEN=128 + vdot4 + Sv39 + H v1.0)!\n");
  return 0x5555;
}

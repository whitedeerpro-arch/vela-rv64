.section .text.init
.global _start
_start:
  // Zero architectural Int + FP regs before entering C (unreset PRF starts undefined)
  li   x1,  0
  li   x3,  0
  li   x4,  0
  li   x5,  0
  li   x6,  0
  li   x7,  0
  li   x8,  0
  li   x9,  0
  li   x10, 0
  li   x11, 0
  li   x12, 0
  li   x13, 0
  li   x14, 0
  li   x15, 0
  li   x16, 0
  li   x17, 0
  li   x18, 0
  li   x19, 0
  li   x20, 0
  li   x21, 0
  li   x22, 0
  li   x23, 0
  li   x24, 0
  li   x25, 0
  li   x26, 0
  li   x27, 0
  li   x28, 0
  li   x29, 0
  li   x30, 0
  li   x31, 0
  la   sp, _stack_top
  li   t0, 0x2000        // mstatus.FS = 01 (Initial)
  csrs mstatus, t0
  csrwi fcsr, 0
  fmv.d.x f0,  x0
  fmv.d.x f1,  x0
  fmv.d.x f2,  x0
  fmv.d.x f3,  x0
  fmv.d.x f4,  x0
  fmv.d.x f5,  x0
  fmv.d.x f6,  x0
  fmv.d.x f7,  x0
  fmv.d.x f8,  x0
  fmv.d.x f9,  x0
  fmv.d.x f10, x0
  fmv.d.x f11, x0
  fmv.d.x f12, x0
  fmv.d.x f13, x0
  fmv.d.x f14, x0
  fmv.d.x f15, x0
  fmv.d.x f16, x0
  fmv.d.x f17, x0
  fmv.d.x f18, x0
  fmv.d.x f19, x0
  fmv.d.x f20, x0
  fmv.d.x f21, x0
  fmv.d.x f22, x0
  fmv.d.x f23, x0
  fmv.d.x f24, x0
  fmv.d.x f25, x0
  fmv.d.x f26, x0
  fmv.d.x f27, x0
  fmv.d.x f28, x0
  fmv.d.x f29, x0
  fmv.d.x f30, x0
  fmv.d.x f31, x0
  call main
  li   t0, 0x10002000
  sd   a0, 0(t0)
1:
  j    1b

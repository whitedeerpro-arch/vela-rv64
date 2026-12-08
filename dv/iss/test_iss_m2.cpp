// SPDX-License-Identifier: MIT
// Standalone Golden ISS Self-Test for Vela-RV64 M2 (Sv39 + SoC MMIO + M1/M2 Binaries)

#include "rv64_iss.hpp"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

static void put_pte(Rv64Iss& iss, uint64_t pa, uint64_t pte) {
  assert(pa >= Rv64Iss::RAM_BASE && pa + 8 <= Rv64Iss::RAM_BASE + iss.ram.size());
  std::memcpy(&iss.ram[pa - Rv64Iss::RAM_BASE], &pte, 8);
}

static void put_u16(Rv64Iss& iss, uint64_t pa, uint16_t v) {
  assert(pa >= Rv64Iss::RAM_BASE && pa + 2 <= Rv64Iss::RAM_BASE + iss.ram.size());
  std::memcpy(&iss.ram[pa - Rv64Iss::RAM_BASE], &v, 2);
}

static void test_sv39_unit_and_crosspage() {
  Rv64Iss iss(16 * 1024 * 1024);

  const uint64_t pt_l2 = 0x80100000ULL;
  const uint64_t pt_l1 = 0x80101000ULL;
  const uint64_t pt_l0 = 0x80102000ULL;

  // Enable Sv39, ASID=1, root=pt_l2, S-mode
  iss.satp = (8ULL << 60) | (1ULL << 44) | (pt_l2 >> 12);
  iss.priv = 1; // S-mode

  auto mk_ptr = [](uint64_t pa, uint64_t extra = 0) {
    return ((pa >> 12) << 10) | 0x01ULL | extra;
  };
  auto mk_leaf = [](uint64_t pa, uint64_t flags) {
    return ((pa >> 12) << 10) | flags;
  };

  // Setup valid tree: VPN[2]=1 -> pt_l1; VPN[1]=0 -> pt_l0
  put_pte(iss, pt_l2 + 1 * 8, mk_ptr(pt_l1));
  put_pte(iss, pt_l1 + 0 * 8, mk_ptr(pt_l0));

  uint64_t pa = 0, fc = 0;

  // 1. Canonical VA check
  assert(!iss.translate_sv39(0x0000004000000000ULL, Rv64Iss::ACCESS_LOAD, pa, fc));
  assert(fc == 13);
  assert(!iss.translate_sv39(0xFFFFFFBFFFFFFFFFULL, Rv64Iss::ACCESS_FETCH, pa, fc));
  assert(fc == 12);

  // 2. V == 0
  put_pte(iss, pt_l0 + 0 * 8, 0ULL);
  assert(!iss.translate_sv39(0x40000000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);

  // 3. W && !R
  put_pte(iss, pt_l0 + 0 * 8, mk_leaf(0x80200000ULL, 0xC5)); // D|A|W|V (R=0)
  assert(!iss.translate_sv39(0x40000000ULL, Rv64Iss::ACCESS_STORE, pa, fc) && fc == 15);

  // 4. Reserved bits [63:54] != 0
  put_pte(iss, pt_l0 + 0 * 8, mk_leaf(0x80200000ULL, 0xCF) | (1ULL << 54));
  assert(!iss.translate_sv39(0x40000000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);

  // 5. Non-leaf at lvl==0
  put_pte(iss, pt_l0 + 0 * 8, mk_ptr(0x80200000ULL));
  assert(!iss.translate_sv39(0x40000000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);

  // 6. Non-leaf with D/A/U set
  put_pte(iss, pt_l1 + 2 * 8, mk_ptr(pt_l0, 0x40)); // A=1 on non-leaf
  assert(!iss.translate_sv39(0x40400000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);
  put_pte(iss, pt_l1 + 2 * 8, mk_ptr(pt_l0, 0x80)); // D=1 on non-leaf
  assert(!iss.translate_sv39(0x40400000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);
  put_pte(iss, pt_l1 + 2 * 8, mk_ptr(pt_l0, 0x10)); // U=1 on non-leaf
  assert(!iss.translate_sv39(0x40400000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);

  // 7. Misaligned 1G gigapage (lvl=2, ppn[17:0] != 0)
  put_pte(iss, pt_l2 + 3 * 8, mk_leaf(0x80200000ULL, 0xCF));
  assert(!iss.translate_sv39(0xC0000000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);

  // 8. Misaligned 2M superpage (lvl=1, ppn[8:0] != 0)
  put_pte(iss, pt_l1 + 1 * 8, mk_leaf(0x80201000ULL, 0xCF));
  assert(!iss.translate_sv39(0x40200000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);

  // 9. Valid 2M superpage
  put_pte(iss, pt_l1 + 1 * 8, mk_leaf(0x80400000ULL, 0xCF));
  assert(iss.translate_sv39(0x40323456ULL, Rv64Iss::ACCESS_LOAD, pa, fc));
  assert(pa == 0x80523456ULL);

  // 10. A==0 and D==0 checks
  put_pte(iss, pt_l0 + 1 * 8, mk_leaf(0x80201000ULL, 0x07)); // W|R|V, A=0, D=0
  assert(!iss.translate_sv39(0x40001000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && fc == 13);
  put_pte(iss, pt_l0 + 1 * 8, mk_leaf(0x80201000ULL, 0x47)); // A|W|R|V, D=0
  assert(iss.translate_sv39(0x40001000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && pa == 0x80201000ULL);
  assert(!iss.translate_sv39(0x40001000ULL, Rv64Iss::ACCESS_STORE, pa, fc) && fc == 15);

  // 11. S-mode cannot fetch from U-mode page even with SUM=1
  put_pte(iss, pt_l0 + 2 * 8, mk_leaf(0x80202000ULL, 0xDF)); // D|A|U|X|W|R|V
  iss.mstatus |= (1ULL << 18); // SUM=1
  assert(iss.translate_sv39(0x40002000ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && pa == 0x80202000ULL);
  assert(!iss.translate_sv39(0x40002000ULL, Rv64Iss::ACCESS_FETCH, pa, fc) && fc == 12);
  iss.mstatus &= ~(1ULL << 18);

  // 12. MPRV=1 in M-mode translates data using MPP, while fetch stays physical
  iss.priv = 3;
  iss.mstatus = (iss.mstatus & ~0x1800ULL) | (1ULL << 11) | (1ULL << 17); // MPP=S, MPRV=1
  assert(iss.translate_sv39(0x40323456ULL, Rv64Iss::ACCESS_LOAD, pa, fc) && pa == 0x80523456ULL);
  assert(iss.translate_sv39(0x80000000ULL, Rv64Iss::ACCESS_FETCH, pa, fc) && pa == 0x80000000ULL);

  // 13. Cross-page 32-bit instruction fetch: lower 16b at 0x40003FFE valid (X=1),
  //     upper 16b at 0x40004000 unmapped -> trap cause=12, sepc=0x40003FFE, stval=0x40004000!
  iss.priv    = 1;
  iss.mstatus = 0x0000000A00000000ULL;
  iss.medeleg = (1ULL << 12);
  iss.stvec   = 0x40003000ULL;
  put_pte(iss, pt_l0 + 3 * 8, mk_leaf(0x80203000ULL, 0xCF)); // Page 3: D|A|X|W|R|V (U=0)
  put_pte(iss, pt_l0 + 4 * 8, 0ULL);                         // Page 4: Unmapped!
  // Put lower half of a 32-bit instruction (bits[1:0] == 2'b11, e.g. 0x0013) at 0x80203FFE
  put_u16(iss, 0x80203FFEULL, 0x0013u);
  iss.pc = 0x40003FFEULL;
  Rv64Step st = iss.step();
  assert(st.trap);
  assert(iss.scause == 12ULL);
  assert(iss.sepc   == 0x40003FFEULL);
  assert(iss.stval  == 0x40004000ULL);
  assert(iss.pc     == 0x40003000ULL);

  // 14. SoC MMIO smoke: CLINT (msip/mtimecmp/mtime volatile), PLIC, UART16550, SYSCON
  uint64_t val = 0;
  bool is_vol = false;
  assert(iss.write_mem(Rv64Iss::CLINT_BASE + 0x0, 1, 4));
  assert(iss.read_mem(Rv64Iss::CLINT_BASE + 0x0, val, 4, &is_vol) && val == 1 && !is_vol);
  assert(iss.write_mem(Rv64Iss::CLINT_BASE + 0x4000, 0x1122334455667788ULL, 8));
  assert(iss.read_mem(Rv64Iss::CLINT_BASE + 0x4000, val, 8, &is_vol) && val == 0x1122334455667788ULL && !is_vol);
  assert(iss.read_mem(Rv64Iss::CLINT_BASE + 0xBFF8, val, 8, &is_vol) && is_vol);

  assert(iss.write_mem(Rv64Iss::PLIC_BASE + 4 * 10, 5, 4));
  assert(iss.read_mem(Rv64Iss::PLIC_BASE + 4 * 10, val, 4) && val == 5);

  assert(iss.read_mem(Rv64Iss::UART0_BASE + 5, val, 1) && val == 0x60);
  assert(iss.write_mem(Rv64Iss::UART0_BASE + 0, 'H', 1));
  assert(iss.write_mem(Rv64Iss::UART0_BASE + 0, 'i', 1));
  assert(iss.uart_tx_buf == "Hi");

  assert(!iss.halted);
  assert(iss.write_mem(Rv64Iss::SYSCON_BASE, 0x5555, 8));
  assert(iss.halted && iss.exit_code == 0x5555);

  std::printf("[PASS] Sv39 unit + cross-page fetch + SoC MMIO self-tests\n");
}

static int run_binary(const std::string& path, const std::string& expect_uart, uint64_t max_steps) {
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    std::fprintf(stderr, "[FAIL] Cannot open %s\n", path.c_str());
    return 1;
  }
  size_t sz = (size_t)ifs.tellg();
  ifs.seekg(0);
  Rv64Iss iss(16 * 1024 * 1024);
  if (sz > iss.ram.size()) {
    std::fprintf(stderr, "[FAIL] Binary %s too large (%zu bytes)\n", path.c_str(), sz);
    return 1;
  }
  ifs.read(reinterpret_cast<char*>(iss.ram.data()), (std::streamsize)sz);

  uint64_t steps = 0;
  while (!iss.halted && steps < max_steps) {
    iss.step();
    steps++;
  }
  if (!iss.halted) {
    std::fprintf(stderr, "[FAIL] %s timed out after %llu steps (pc=0x%016llx)\n",
                 path.c_str(), (unsigned long long)steps, (unsigned long long)iss.pc);
    return 2;
  }
  if (iss.exit_code != 0x5555ULL) {
    std::fprintf(stderr,
                 "[FAIL] %s exit_code=0x%llx (expected 0x5555) after %llu steps "
                 "(priv=%u mcause=0x%llx mepc=0x%llx mtval=0x%llx scause=0x%llx sepc=0x%llx stval=0x%llx)\n",
                 path.c_str(), (unsigned long long)iss.exit_code, (unsigned long long)steps,
                 (unsigned)iss.priv,
                 (unsigned long long)iss.mcause, (unsigned long long)iss.mepc, (unsigned long long)iss.mtval,
                 (unsigned long long)iss.scause, (unsigned long long)iss.sepc, (unsigned long long)iss.stval);
    return 3;
  }
  if (!expect_uart.empty() && iss.uart_tx_buf != expect_uart) {
    std::fprintf(stderr, "[FAIL] %s uart_tx=\"%s\" (expected \"%s\")\n",
                 path.c_str(), iss.uart_tx_buf.c_str(), expect_uart.c_str());
    return 4;
  }
  std::printf("[PASS] %-42s exit=0x%llx steps=%llu uart=\"%s\"\n",
              path.c_str(), (unsigned long long)iss.exit_code,
              (unsigned long long)steps,
              iss.uart_tx_buf.empty() ? "" : iss.uart_tx_buf.substr(0, iss.uart_tx_buf.size() - (iss.uart_tx_buf.back() == '\n' ? 1 : 0)).c_str());
  return 0;
}

int main(int argc, char** argv) {
  test_sv39_unit_and_crosspage();
  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    std::string expect_uart;
    size_t colon = arg.find(':');
    if (colon != std::string::npos) {
      expect_uart = arg.substr(colon + 1);
      // Unescape \n
      size_t pos = 0;
      while ((pos = expect_uart.find("\\n", pos)) != std::string::npos) {
        expect_uart.replace(pos, 2, "\n");
        pos += 1;
      }
      arg = arg.substr(0, colon);
    }
    int rc = run_binary(arg, expect_uart, 5000000ULL);
    if (rc != 0) return rc;
  }
  return 0;
}

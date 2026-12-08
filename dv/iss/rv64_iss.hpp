// SPDX-License-Identifier: MIT
// Vela-RV64 Golden RV64GCBKH_Zicond + Sv39/Sv39x4 + Priv v1.12 + H v1.0 Reference ISS (C++17)
// Bit-exact architectural model for lockstep 4-Wide RVFI Diff-Testing.
// Supports: RV64I, M, A, F, D, C, B (Zba/Zbb/Zbc/Zbs), K (Zbkb/Zbkc/Zbkx/Zknd/Zkne/Zknh/Zksed/Zksh/Zkr),
//           H (Hypervisor v1.0, Sv39x4 2-Stage MMU, 25 H/VS CSRs, HFENCE, HLV/HLVX/HSV), Zicond,
//           Zicsr, Zifencei, Priv v1.12 M/HS/U/VS/VU, Sv39/Sv39x4, SoC MMIO (CLINT/PLIC/UART/SYSCON).

#pragma once
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#pragma STDC FENV_ACCESS ON

struct Rv64Step {
  uint64_t pc_rdata = 0;
  uint64_t pc_wdata = 0;
  uint32_t insn     = 0;
  bool     trap     = false;
  uint8_t  mode     = 3;
  bool     v_mode   = false;
  uint8_t  rd_dom   = 3; // 0=INT, 1=FP, 3=NONE
  uint8_t  rd_addr  = 0;
  uint64_t rd_wdata = 0;
  uint8_t  fflags   = 0;
  bool     csr_volatile = false; // mcycle/cycle/time/minstret/instret/seed differ from 1-IPC ISS
};

class Rv64Iss {
public:
  enum AccessType : uint8_t {
    ACCESS_FETCH = 0,
    ACCESS_LOAD  = 1,
    ACCESS_STORE = 2
  };

  static constexpr uint64_t BOOTROM_BASE  = 0x00001000ULL;
  static constexpr uint64_t CLINT_BASE    = 0x02000000ULL;
  static constexpr uint64_t CLINT_SIZE    = 0x00010000ULL;
  static constexpr uint64_t PLIC_BASE     = 0x0C000000ULL;
  static constexpr uint64_t PLIC_SIZE     = 0x04000000ULL;
  static constexpr uint64_t UART0_BASE    = 0x10000000ULL;
  static constexpr uint64_t UART0_SIZE    = 0x00000100ULL;
  static constexpr uint64_t APBTIMER_BASE = 0x10001000ULL;
  static constexpr uint64_t APBTIMER_SIZE = 0x00001000ULL;
  static constexpr uint64_t SYSCON_BASE   = 0x10002000ULL;
  static constexpr uint64_t SYSCON_SIZE   = 0x00001000ULL;
  static constexpr uint64_t RAM_BASE      = 0x80000000ULL;
  static constexpr int      PADDR_W       = 40;

  std::array<uint64_t, 32> x{};
  std::array<uint64_t, 32> f{};
  uint8_t  fcsr = 0; // {frm[2:0], fflags[4:0]}
  uint64_t pc = BOOTROM_BASE;
  uint8_t  priv = 3; // 3=M, 1=S, 0=U
  bool     v_mode = false; // H v1.0: 0=M/HS/U, 1=VS/VU

  // CSR Bitfield Masks (H v1.0 + Priv v1.12 + RVV 1.0)
  static constexpr uint64_t SSTATUS_WR_MASK = 0x00000000000C6722ULL; // incl. FS[14:13], VS[10:9]
  static constexpr uint64_t MSTATUS_WR_MASK = 0x000000C0007E7FAAULL; // incl. MPV[39], GVA[38], FS[14:13], VS[10:9]
  static constexpr uint64_t HSTATUS_WR_MASK = 0x00000000007003C0ULL; // VTSR|VTW|VTVM|HU|SPVP|SPV|GVA
  static constexpr uint64_t MEDELEG_WR_MASK = 0x0000000000F0B7FFULL; // bits 0..10,12,13,15,20..23
  static constexpr uint64_t MIDELEG_WR_MASK = 0x0000000000000666ULL; // S(9,5,1) RW + VS(10,6,2) RO-1
  static constexpr uint64_t IRQ_VS_MASK     = 0x0000000000000444ULL; // VSEI(10)|VSTI(6)|VSSI(2)
  static constexpr uint64_t MIE_WR_MASK     = 0x0000000000000EEEULL; // 0x0AAA | 0x0444 (GEILEN=0)
  static constexpr uint64_t HEDELEG_WR_MASK = 0x000000000000B1FFULL; // bits 0..8,12,13,15
  static constexpr uint64_t HIDELEG_WR_MASK = 0x0000000000000444ULL; // VSEI(10)|VSTI(6)|VSSI(2)

  // Machine CSRs
  uint64_t mstatus = 0x0000000A00000000ULL;
  uint64_t misa    = 0x80000000003411AFULL; // RV64IMAFDCBHVSU (GCBKHV)
  uint64_t medeleg = 0, mideleg = IRQ_VS_MASK, mie = 0, mtvec = 0;
  uint64_t mcounteren = 0, menvcfg = 0, mcountinhibit = 0;
  uint64_t mscratch = 0, mepc = 0, mcause = 0, mtval = 0, mip = 0;
  uint64_t mtinst = 0, mtval2 = 0;
  uint64_t mseccfg = 0, mcycle = 0, minstret = 0;
  uint64_t pmpcfg0 = 0, pmpcfg2 = 0;
  std::array<uint64_t, 16> pmpaddr{};

  // Supervisor (HS) CSRs
  uint64_t stvec = 0, scounteren = 0, senvcfg = 0;
  uint64_t sscratch = 0, sepc = 0, scause = 0, stval = 0, satp = 0;

  // Hypervisor (HS) CSRs (H v1.0)
  uint64_t hstatus = 0x0000000200000000ULL; // VSXL=2 at [33:32]
  uint64_t hedeleg = 0, hideleg = 0, htimedelta = 0, hcounteren = 0;
  uint64_t henvcfg = 0, htval = 0, hvip = 0, htinst = 0, hgatp = 0;

  // Virtual Supervisor (VS) CSRs (H v1.0)
  uint64_t vsstatus = 0x0000000200000000ULL; // UXL=2 at [33:32]
  uint64_t vstvec = 0, vsscratch = 0, vsepc = 0, vscause = 0, vstval = 0, vsatp = 0;

  uint32_t seed_lfsr = 0xACE1564CU;
  bool     lr_valid = false;
  uint64_t lr_addr  = 0;

  // SoC MMIO peripheral models
  uint32_t clint_msip     = 0;
  uint64_t clint_mtimecmp = ~0ULL;
  uint64_t clint_mtime    = 0;

  std::array<uint32_t, 32> plic_prio{};
  uint32_t plic_pending  = 0;
  uint32_t plic_en_m     = 0;
  uint32_t plic_en_s     = 0;
  uint32_t plic_thresh_m = 0;
  uint32_t plic_thresh_s = 0;

  uint8_t  uart_ier = 0, uart_lcr = 0, uart_mcr = 0, uart_scr = 0;
  uint8_t  uart_dll = 0, uart_dlm = 0;
  std::string uart_tx_buf;
  bool     uart_echo = false;

  bool     halted   = false;
  uint64_t exit_code = 0;

  std::vector<uint8_t> bootrom;
  std::vector<uint8_t> ram;

  explicit Rv64Iss(size_t ram_bytes = 16 * 1024 * 1024)
      : bootrom(4096, 0), ram(ram_bytes, 0) {
    // Default bootrom at 0x1000: addi t0, x0, 1; slli t0, t0, 31; jr t0
    write32_rom(0, 0x00100293U); // addi x5, x0, 1
    write32_rom(4, 0x01f29293U); // slli x5, x5, 31  -> 0x0000000080000000
    write32_rom(8, 0x00028067U); // jalr x0, 0(x5)
  }

  void write32_rom(size_t off, uint32_t v) {
    std::memcpy(&bootrom[off], &v, 4);
  }

  bool read_phys_mem(uint64_t addr, uint64_t& val, int bytes) const {
    val = 0;
    if (addr >= BOOTROM_BASE && addr + (uint64_t)bytes <= BOOTROM_BASE + bootrom.size()) {
      std::memcpy(&val, &bootrom[addr - BOOTROM_BASE], (size_t)bytes);
      return true;
    }
    if (addr >= RAM_BASE && addr + (uint64_t)bytes <= RAM_BASE + ram.size()) {
      std::memcpy(&val, &ram[addr - RAM_BASE], (size_t)bytes);
      return true;
    }
    return false;
  }

  static uint32_t read_subreg(uint64_t reg, uint64_t byte_off, int bytes) {
    uint64_t shifted = reg >> (8u * byte_off);
    uint64_t mask = (bytes >= 8) ? ~0ULL : ((1ULL << (8 * bytes)) - 1ULL);
    return (uint32_t)(shifted & mask);
  }

  static void write_subreg64(uint64_t& reg, uint64_t byte_off, uint64_t val, int bytes) {
    for (int i = 0; i < bytes; i++) {
      uint64_t pos = byte_off + (uint64_t)i;
      if (pos < 8) {
        uint64_t shift = 8u * pos;
        reg = (reg & ~(0xFFULL << shift)) | (((val >> (8 * i)) & 0xFFULL) << shift);
      }
    }
  }

  uint32_t plic_best_irq(uint32_t en, uint32_t thresh) const {
    uint32_t mask = plic_pending & en;
    uint32_t best_id = 0, best_p = thresh;
    for (uint32_t id = 1; id < 32; id++) {
      if (((mask >> id) & 1u) && (plic_prio[id] > best_p)) {
        best_p  = plic_prio[id];
        best_id = id;
      }
    }
    return best_id;
  }

  bool read_mem(uint64_t addr, uint64_t& val, int bytes, bool* is_volatile = nullptr) const {
    val = 0;
    if (is_volatile) *is_volatile = false;
    if (read_phys_mem(addr, val, bytes)) return true;

    // CLINT (0x0200_0000 .. 0x0200_FFFF)
    if (addr >= CLINT_BASE && addr + (uint64_t)bytes <= CLINT_BASE + CLINT_SIZE) {
      uint64_t off = addr - CLINT_BASE;
      if (off < 4) {
        val = read_subreg(clint_msip & 1u, off, bytes);
      } else if (off >= 0x4000 && off + (uint64_t)bytes <= 0x4008) {
        uint64_t shift = 8u * (off - 0x4000);
        uint64_t mask = (bytes >= 8) ? ~0ULL : ((1ULL << (8 * bytes)) - 1ULL);
        val = (clint_mtimecmp >> shift) & mask;
      } else if (off >= 0xBFF8 && off + (uint64_t)bytes <= 0xC000) {
        uint64_t shift = 8u * (off - 0xBFF8);
        uint64_t mask = (bytes >= 8) ? ~0ULL : ((1ULL << (8 * bytes)) - 1ULL);
        val = (clint_mtime >> shift) & mask;
        if (is_volatile) *is_volatile = true;
      } else {
        val = 0;
      }
      return true;
    }

    // PLIC (0x0C00_0000 .. 0x0FFF_FFFF)
    if (addr >= PLIC_BASE && addr + (uint64_t)bytes <= PLIC_BASE + PLIC_SIZE) {
      uint64_t off = addr - PLIC_BASE;
      uint32_t w = 0;
      if (off < 0x80 && (off & 3ULL) == 0) {
        uint32_t id = (uint32_t)(off >> 2);
        w = (id == 0) ? 0u : (plic_prio[id] & 7u);
      } else if (off == 0x1000) {
        w = plic_pending;
      } else if (off == 0x2000) {
        w = plic_en_m;
      } else if (off == 0x2080) {
        w = plic_en_s;
      } else if (off == 0x200000) {
        w = plic_thresh_m;
      } else if (off == 0x200004) {
        w = plic_best_irq(plic_en_m, plic_thresh_m);
      } else if (off == 0x201000) {
        w = plic_thresh_s;
      } else if (off == 0x201004) {
        w = plic_best_irq(plic_en_s, plic_thresh_s);
      }
      uint64_t mask = (bytes >= 8) ? ~0ULL : ((1ULL << (8 * bytes)) - 1ULL);
      val = (uint64_t)w & mask;
      return true;
    }

    // UART16550 (0x1000_0000 .. 0x1000_00FF)
    if (addr >= UART0_BASE && addr + (uint64_t)bytes <= UART0_BASE + UART0_SIZE) {
      uint64_t out = 0;
      for (int i = 0; i < bytes; i++) {
        uint64_t reg = (addr - UART0_BASE) + (uint64_t)i;
        uint8_t b = 0;
        switch (reg) {
          case 0: b = (uart_lcr & 0x80u) ? uart_dll : 0u; break;
          case 1: b = (uart_lcr & 0x80u) ? uart_dlm : uart_ier; break;
          case 2: b = 0x01u; break; // IIR: no interrupt pending
          case 3: b = uart_lcr; break;
          case 4: b = uart_mcr; break;
          case 5: b = 0x60u; break; // LSR: THRE (0x20) | TEMT (0x40)
          case 6: b = 0x00u; break; // MSR
          case 7: b = uart_scr; break;
          default: b = 0u; break;
        }
        out |= ((uint64_t)b << (8 * i));
      }
      val = out;
      return true;
    }

    // APB Timer (0x1000_1000 .. 0x1000_1FFF)
    if (addr >= APBTIMER_BASE && addr + (uint64_t)bytes <= APBTIMER_BASE + APBTIMER_SIZE) {
      val = 0;
      return true;
    }

    // SYSCON (0x1000_2000 .. 0x1000_2FFF)
    if (addr >= SYSCON_BASE && addr + (uint64_t)bytes <= SYSCON_BASE + SYSCON_SIZE) {
      val = 0;
      return true;
    }
    return false;
  }

  bool write_mem(uint64_t addr, uint64_t val, int bytes) {
    if (addr >= RAM_BASE && addr + (uint64_t)bytes <= RAM_BASE + ram.size()) {
      std::memcpy(&ram[addr - RAM_BASE], &val, (size_t)bytes);
      return true;
    }

    // CLINT (0x0200_0000 .. 0x0200_FFFF)
    if (addr >= CLINT_BASE && addr + (uint64_t)bytes <= CLINT_BASE + CLINT_SIZE) {
      uint64_t off = addr - CLINT_BASE;
      if (off < 4) {
        if (off == 0) clint_msip = (uint32_t)(val & 1ULL);
      } else if (off >= 0x4000 && off + (uint64_t)bytes <= 0x4008) {
        write_subreg64(clint_mtimecmp, off - 0x4000, val, bytes);
      } else if (off >= 0xBFF8 && off + (uint64_t)bytes <= 0xC000) {
        write_subreg64(clint_mtime, off - 0xBFF8, val, bytes);
      }
      return true;
    }

    // PLIC (0x0C00_0000 .. 0x0FFF_FFFF)
    if (addr >= PLIC_BASE && addr + (uint64_t)bytes <= PLIC_BASE + PLIC_SIZE) {
      uint64_t off = addr - PLIC_BASE;
      uint32_t w = (uint32_t)val;
      if (off < 0x80 && (off & 3ULL) == 0) {
        uint32_t id = (uint32_t)(off >> 2);
        if (id > 0) plic_prio[id] = w & 7u;
      } else if (off == 0x2000) {
        plic_en_m = w & ~1u;
      } else if (off == 0x2080) {
        plic_en_s = w & ~1u;
      } else if (off == 0x200000) {
        plic_thresh_m = w & 7u;
      } else if (off == 0x200004) {
        if (w > 0 && w < 32) plic_pending &= ~(1u << w);
      } else if (off == 0x201000) {
        plic_thresh_s = w & 7u;
      } else if (off == 0x201004) {
        if (w > 0 && w < 32) plic_pending &= ~(1u << w);
      }
      return true;
    }

    // UART16550 (0x1000_0000 .. 0x1000_00FF)
    if (addr >= UART0_BASE && addr + (uint64_t)bytes <= UART0_BASE + UART0_SIZE) {
      for (int i = 0; i < bytes; i++) {
        uint64_t reg = (addr - UART0_BASE) + (uint64_t)i;
        uint8_t b = (uint8_t)((val >> (8 * i)) & 0xFFu);
        switch (reg) {
          case 0:
            if (uart_lcr & 0x80u) {
              uart_dll = b;
            } else {
              char c = (char)b;
              uart_tx_buf.push_back(c);
              if (uart_echo) {
                std::fputc(c, stdout);
                std::fflush(stdout);
              }
            }
            break;
          case 1:
            if (uart_lcr & 0x80u) uart_dlm = b;
            else uart_ier = b & 0x0Fu;
            break;
          case 2: break; // FCR
          case 3: uart_lcr = b; break;
          case 4: uart_mcr = b; break;
          case 7: uart_scr = b; break;
          default: break;
        }
      }
      return true;
    }

    // APB Timer (0x1000_1000 .. 0x1000_1FFF)
    if (addr >= APBTIMER_BASE && addr + (uint64_t)bytes <= APBTIMER_BASE + APBTIMER_SIZE) {
      return true;
    }

    // SYSCON (0x1000_2000 .. 0x1000_2FFF)
    if (addr >= SYSCON_BASE && addr + (uint64_t)bytes <= SYSCON_BASE + SYSCON_SIZE) {
      if (addr == SYSCON_BASE) {
        uint64_t mask = (bytes >= 8) ? ~0ULL : ((1ULL << (8 * bytes)) - 1ULL);
        halted    = true;
        exit_code = val & mask;
      }
      return true;
    }
    return false;
  }

  // =========================================================================
  // Sv39 3-Level Virtual Memory Translation (RV64 Privileged v1.12 §4.4)
  // =========================================================================
  bool translate_sv39(uint64_t va, AccessType access_type,
                      uint64_t& pa, uint64_t& fault_cause) const {
    bool is_data = (access_type != ACCESS_FETCH);
    bool mprv    = (priv == 3) && (((mstatus >> 17) & 1ULL) != 0);
    uint8_t mpp  = (uint8_t)((mstatus >> 11) & 3ULL);
    if (mpp == 2) mpp = 0;
    uint8_t eff_priv = (is_data && mprv) ? mpp : priv;

    // Bare mode or effective M-mode bypasses Sv39 translation
    if (((satp >> 60) != 8ULL) || (eff_priv == 3)) {
      pa = va;
      return true;
    }

    const uint64_t pf_cause = (access_type == ACCESS_FETCH) ? 12ULL :
                              (access_type == ACCESS_LOAD)  ? 13ULL : 15ULL;
    const uint64_t af_cause = (access_type == ACCESS_FETCH) ? 1ULL :
                              (access_type == ACCESS_LOAD)  ? 5ULL : 7ULL;

    // Canonical 39-bit VA check: bits [63:38] must be all 0s or all 1s
    uint64_t top = va >> 38;
    if (top != 0ULL && top != 0x3FFFFFFULL) {
      fault_cause = pf_cause;
      return false;
    }

    uint64_t table_ppn = satp & ((1ULL << 44) - 1ULL);
    for (int lvl = 2; lvl >= 0; --lvl) {
      uint64_t vpn_idx = (va >> (12 + 9 * lvl)) & 0x1FFULL;
      uint64_t pte_pa  = (table_ppn << 12) | (vpn_idx << 3);

      // Physical address range check against PADDR_W (40 bits)
      if ((pte_pa >> PADDR_W) != 0ULL) {
        fault_cause = af_cause;
        return false;
      }

      uint64_t pte = 0;
      if (!read_phys_mem(pte_pa, pte, 8)) {
        fault_cause = af_cause;
        return false;
      }

      bool V = ((pte >> 0) & 1ULL) != 0;
      bool R = ((pte >> 1) & 1ULL) != 0;
      bool W = ((pte >> 2) & 1ULL) != 0;
      bool X = ((pte >> 3) & 1ULL) != 0;
      bool U = ((pte >> 4) & 1ULL) != 0;
      bool A = ((pte >> 6) & 1ULL) != 0;
      bool D = ((pte >> 7) & 1ULL) != 0;
      uint64_t pte_ppn = (pte >> 10) & ((1ULL << 44) - 1ULL);
      bool reserved_nz = (pte >> 54) != 0ULL;
      bool is_leaf     = R || X;

      // Invalid / malformed PTE checks
      if (!V || (W && !R) || reserved_nz) {
        fault_cause = pf_cause;
        return false;
      }

      if (!is_leaf) {
        // Non-leaf pointer: invalid at lvl==0 or if D/A/U is set
        if (lvl == 0 || D || A || U) {
          fault_cause = pf_cause;
          return false;
        }
        table_ppn = pte_ppn;
        continue;
      }

      // Leaf PTE: superpage alignment check
      if ((lvl == 2 && (pte_ppn & 0x3FFFFULL) != 0ULL) ||
          (lvl == 1 && (pte_ppn & 0x1FFULL) != 0ULL)) {
        fault_cause = pf_cause;
        return false;
      }

      // Privilege & U/SUM/MXR/R/W/X permission checks
      bool sum = ((mstatus >> 18) & 1ULL) != 0;
      bool mxr = ((mstatus >> 19) & 1ULL) != 0;

      if (eff_priv == 0) {
        if (!U) { fault_cause = pf_cause; return false; }
      } else { // eff_priv == 1 (S-mode)
        if (access_type == ACCESS_FETCH) {
          if (U) { fault_cause = pf_cause; return false; }
        } else {
          if (U && !sum) { fault_cause = pf_cause; return false; }
        }
      }

      if (access_type == ACCESS_FETCH) {
        if (!X) { fault_cause = pf_cause; return false; }
      } else if (access_type == ACCESS_LOAD) {
        if (!(R || (mxr && X))) { fault_cause = pf_cause; return false; }
      } else { // ACCESS_STORE
        if (!W) { fault_cause = pf_cause; return false; }
      }

      // Software-managed A/D bit enforcement
      if (!A || (access_type == ACCESS_STORE && !D)) {
        fault_cause = pf_cause;
        return false;
      }

      // Construct final translated physical address
      uint64_t leaf_ppn = pte_ppn;
      if (lvl == 2) {
        leaf_ppn = (pte_ppn & ~0x3FFFFULL) | ((va >> 12) & 0x3FFFFULL);
      } else if (lvl == 1) {
        leaf_ppn = (pte_ppn & ~0x1FFULL) | ((va >> 12) & 0x1FFULL);
      }
      if ((leaf_ppn >> (PADDR_W - 12)) != 0ULL) {
        fault_cause = af_cause;
        return false;
      }
      pa = (leaf_ppn << 12) | (va & 0xFFFULL);
      return true;
    }

    fault_cause = pf_cause;
    return false;
  }

  // =========================================================================
  // H v1.0 Stage-2 Sv39x4 Translation (GPA -> HPA, 41-bit GPA, 16 KiB Root)
  // g_access / g_hlvx specify the G-stage permission check; orig_access
  // determines the reported Guest Page Fault (20/21/23) or Access Fault (1/5/7).
  // =========================================================================
  bool translate_stage2_sv39x4(uint64_t gpa, AccessType g_access, bool g_hlvx,
                               AccessType orig_access, uint64_t& hpa,
                               uint64_t& fault_cause) const {
    const uint64_t gpf_cause = (orig_access == ACCESS_FETCH) ? 20ULL :
                               (orig_access == ACCESS_LOAD)  ? 21ULL : 23ULL;
    const uint64_t af_cause  = (orig_access == ACCESS_FETCH) ? 1ULL :
                               (orig_access == ACCESS_LOAD)  ? 5ULL : 7ULL;

    // Stage-2 Bare bypasses G-stage walk
    if ((hgatp >> 60) != 8ULL) {
      hpa = gpa;
      return true;
    }

    // Sv39x4 GPA must be a 41-bit unsigned address (bits [63:41] == 0)
    if ((gpa >> 41) != 0ULL) {
      fault_cause = gpf_cause;
      return false;
    }

    uint64_t table_ppn = hgatp & ((1ULL << 44) - 1ULL) & ~3ULL; // 16 KiB root aligned
    for (int lvl = 2; lvl >= 0; --lvl) {
      uint64_t vpn_idx = (lvl == 2) ? ((gpa >> 30) & 0x7FFULL)
                                    : ((gpa >> (12 + 9 * lvl)) & 0x1FFULL);
      uint64_t pte_hpa = (table_ppn << 12) | (vpn_idx << 3);

      if ((pte_hpa >> PADDR_W) != 0ULL) {
        fault_cause = af_cause;
        return false;
      }

      uint64_t pte = 0;
      if (!read_phys_mem(pte_hpa, pte, 8)) {
        fault_cause = af_cause;
        return false;
      }

      bool V = ((pte >> 0) & 1ULL) != 0;
      bool R = ((pte >> 1) & 1ULL) != 0;
      bool W = ((pte >> 2) & 1ULL) != 0;
      bool X = ((pte >> 3) & 1ULL) != 0;
      bool U = ((pte >> 4) & 1ULL) != 0;
      bool A = ((pte >> 6) & 1ULL) != 0;
      bool D = ((pte >> 7) & 1ULL) != 0;
      uint64_t pte_ppn = (pte >> 10) & ((1ULL << 44) - 1ULL);
      bool reserved_nz = (pte >> 54) != 0ULL;
      bool is_leaf     = R || X;

      if (!V || (W && !R) || reserved_nz) {
        fault_cause = gpf_cause;
        return false;
      }

      if (!is_leaf) {
        if (lvl == 0 || D || A || U) {
          fault_cause = gpf_cause;
          return false;
        }
        table_ppn = pte_ppn;
        continue;
      }

      // Leaf PTE superpage alignment check
      if ((lvl == 2 && (pte_ppn & 0x3FFFFULL) != 0ULL) ||
          (lvl == 1 && (pte_ppn & 0x1FFULL) != 0ULL)) {
        fault_cause = gpf_cause;
        return false;
      }

      // G-stage behaves as U-mode: U=1 required on all G-stage leaves
      if (!U) {
        fault_cause = gpf_cause;
        return false;
      }

      // G-stage R/W/X check (only mstatus.MXR applies to G-stage loads; ignored for FETCH & HLVX)
      bool m_mxr = ((mstatus >> 19) & 1ULL) != 0;
      if (g_access == ACCESS_FETCH || g_hlvx) {
        if (!X) { fault_cause = gpf_cause; return false; }
      } else if (g_access == ACCESS_LOAD) {
        if (!(R || (m_mxr && X))) { fault_cause = gpf_cause; return false; }
      } else { // ACCESS_STORE
        if (!W) { fault_cause = gpf_cause; return false; }
      }

      // Software-managed A/D bit enforcement
      if (!A || (g_access == ACCESS_STORE && !D)) {
        fault_cause = gpf_cause;
        return false;
      }

      uint64_t leaf_ppn = pte_ppn;
      if (lvl == 2) {
        leaf_ppn = (pte_ppn & ~0x3FFFFULL) | ((gpa >> 12) & 0x3FFFFULL);
      } else if (lvl == 1) {
        leaf_ppn = (pte_ppn & ~0x1FFULL) | ((gpa >> 12) & 0x1FFULL);
      }
      if ((leaf_ppn >> (PADDR_W - 12)) != 0ULL) {
        fault_cause = af_cause;
        return false;
      }
      hpa = (leaf_ppn << 12) | (gpa & 0xFFFULL);
      return true;
    }

    fault_cause = gpf_cause;
    return false;
  }

  // =========================================================================
  // H v1.0 Two-Stage Translation (VS-Stage Sv39 + G-Stage Sv39x4)
  // =========================================================================
  bool translate_two_stage(uint64_t gva, AccessType access_type, uint8_t eff_priv,
                           bool is_hlvx, uint64_t& hpa, uint64_t& fault_cause,
                           uint64_t& fault_gpa) const {
    fault_gpa = 0;
    const uint64_t pf_cause  = (access_type == ACCESS_FETCH) ? 12ULL :
                               (access_type == ACCESS_LOAD)  ? 13ULL : 15ULL;
    const uint64_t gpf_cause = (access_type == ACCESS_FETCH) ? 20ULL :
                               (access_type == ACCESS_LOAD)  ? 21ULL : 23ULL;
    const uint64_t af_cause  = (access_type == ACCESS_FETCH) ? 1ULL :
                               (access_type == ACCESS_LOAD)  ? 5ULL : 7ULL;
    static constexpr uint64_t GPA_MASK = (1ULL << 41) - 1ULL;

    // Stage-1 Bare: GPA = GVA, translate directly through Stage-2 Sv39x4
    if ((vsatp >> 60) != 8ULL) {
      if (!translate_stage2_sv39x4(gva, access_type, is_hlvx, access_type, hpa, fault_cause)) {
        if (fault_cause == gpf_cause) fault_gpa = gva & GPA_MASK;
        return false;
      }
      return true;
    }

    // Stage-1 Sv39: Canonical 39-bit GVA check -> Stage-1 Page Fault (12/13/15)
    uint64_t top = gva >> 38;
    if (top != 0ULL && top != 0x3FFFFFFULL) {
      fault_cause = pf_cause;
      return false;
    }

    uint64_t table_gppn = vsatp & ((1ULL << 44) - 1ULL);
    for (int lvl = 2; lvl >= 0; --lvl) {
      uint64_t vpn_idx = (gva >> (12 + 9 * lvl)) & 0x1FFULL;
      uint64_t pte_gpa = (table_gppn << 12) | (vpn_idx << 3);

      // Translate Stage-1 PTE GPA via Stage-2 (as G-stage Read; GPF reports orig_access cause & pte_gpa)
      uint64_t pte_hpa = 0;
      if (!translate_stage2_sv39x4(pte_gpa, ACCESS_LOAD, false, access_type, pte_hpa, fault_cause)) {
        if (fault_cause == gpf_cause) fault_gpa = pte_gpa & GPA_MASK;
        return false;
      }
      if ((pte_hpa >> PADDR_W) != 0ULL) {
        fault_cause = af_cause;
        return false;
      }

      uint64_t pte = 0;
      if (!read_phys_mem(pte_hpa, pte, 8)) {
        fault_cause = af_cause;
        return false;
      }

      bool V = ((pte >> 0) & 1ULL) != 0;
      bool R = ((pte >> 1) & 1ULL) != 0;
      bool W = ((pte >> 2) & 1ULL) != 0;
      bool X = ((pte >> 3) & 1ULL) != 0;
      bool U = ((pte >> 4) & 1ULL) != 0;
      bool A = ((pte >> 6) & 1ULL) != 0;
      bool D = ((pte >> 7) & 1ULL) != 0;
      uint64_t pte_gppn = (pte >> 10) & ((1ULL << 44) - 1ULL);
      bool reserved_nz  = (pte >> 54) != 0ULL;
      bool is_leaf      = R || X;

      if (!V || (W && !R) || reserved_nz) {
        fault_cause = pf_cause;
        return false;
      }

      if (!is_leaf) {
        if (lvl == 0 || D || A || U) {
          fault_cause = pf_cause;
          return false;
        }
        table_gppn = pte_gppn;
        continue;
      }

      // Stage-1 Leaf superpage alignment check
      if ((lvl == 2 && (pte_gppn & 0x3FFFFULL) != 0ULL) ||
          (lvl == 1 && (pte_gppn & 0x1FFULL) != 0ULL)) {
        fault_cause = pf_cause;
        return false;
      }

      // Stage-1 privilege & U/SUM/MXR/R/W/X checks
      bool vs_sum = ((vsstatus >> 18) & 1ULL) != 0;
      bool s1_mxr = (((vsstatus >> 19) | (mstatus >> 19)) & 1ULL) != 0;

      if (eff_priv == 0) { // VU
        if (!U) { fault_cause = pf_cause; return false; }
      } else { // VS (eff_priv == 1)
        if (access_type == ACCESS_FETCH) {
          if (U) { fault_cause = pf_cause; return false; }
        } else { // LOAD (incl. HLV & HLVX) or STORE (incl. HSV)
          if (U && !vs_sum) { fault_cause = pf_cause; return false; }
        }
      }

      if (access_type == ACCESS_FETCH || is_hlvx) {
        if (!X) { fault_cause = pf_cause; return false; }
      } else if (access_type == ACCESS_LOAD) {
        if (!(R || (s1_mxr && X))) { fault_cause = pf_cause; return false; }
      } else { // ACCESS_STORE
        if (!W) { fault_cause = pf_cause; return false; }
      }

      // Stage-1 software-managed A/D bit check
      if (!A || (access_type == ACCESS_STORE && !D)) {
        fault_cause = pf_cause;
        return false;
      }

      // Construct final Stage-1 GPA (including byte offset va[11:0] for exact fault_gpa)
      uint64_t leaf_gppn = pte_gppn;
      if (lvl == 2) {
        leaf_gppn = (pte_gppn & ~0x3FFFFULL) | ((gva >> 12) & 0x3FFFFULL);
      } else if (lvl == 1) {
        leaf_gppn = (pte_gppn & ~0x1FFULL) | ((gva >> 12) & 0x1FFULL);
      }
      uint64_t leaf_gpa = (leaf_gppn << 12) | (gva & 0xFFFULL);

      // Translate final leaf GPA -> HPA through Stage-2 Sv39x4
      if (!translate_stage2_sv39x4(leaf_gpa, access_type, is_hlvx, access_type, hpa, fault_cause)) {
        if (fault_cause == gpf_cause) fault_gpa = leaf_gpa & GPA_MASK;
        return false;
      }
      if ((hpa >> PADDR_W) != 0ULL) {
        fault_cause = af_cause;
        return false;
      }
      return true;
    }

    fault_cause = pf_cause;
    return false;
  }

  bool is_data_guest_va() const {
    if (v_mode) return true;
    bool mprv = (priv == 3) && (((mstatus >> 17) & 1ULL) != 0);
    uint8_t mpp = (uint8_t)((mstatus >> 11) & 3ULL);
    if (mpp == 2) mpp = 0;
    bool mpv = ((mstatus >> 39) & 1ULL) != 0;
    return mprv && (mpp != 3) && mpv;
  }

  // Unified address translation dispatcher (handles V=0 Sv39, V=1 2-stage, HLV/HLVX/HSV, MPRV+MPV)
  bool translate_addr(uint64_t va, AccessType access_type, bool is_hlv_hsv, bool is_hlvx,
                      uint64_t& pa, uint64_t& fault_cause, uint64_t& fault_gpa) const {
    fault_gpa = 0;
    if (is_hlv_hsv) {
      uint8_t spvp = (uint8_t)((hstatus >> 8) & 1ULL);
      return translate_two_stage(va, access_type, spvp, is_hlvx, pa, fault_cause, fault_gpa);
    }
    if (v_mode) {
      return translate_two_stage(va, access_type, priv, false, pa, fault_cause, fault_gpa);
    }
    if (access_type != ACCESS_FETCH && is_data_guest_va()) {
      uint8_t mpp = (uint8_t)((mstatus >> 11) & 3ULL);
      if (mpp == 2) mpp = 0;
      return translate_two_stage(va, access_type, mpp, false, pa, fault_cause, fault_gpa);
    }
    return translate_sv39(va, access_type, pa, fault_cause);
  }

  // =========================================================================
  // Crypto Helpers (FIPS-197 AES, GB/T 32907 SM4, Rotations)
  // =========================================================================
  static inline uint32_t ror32(uint32_t v, unsigned s) { s &= 31u; return s ? ((v >> s) | (v << (32u - s))) : v; }
  static inline uint32_t rol32(uint32_t v, unsigned s) { s &= 31u; return s ? ((v << s) | (v >> (32u - s))) : v; }
  static inline uint64_t ror64(uint64_t v, unsigned s) { s &= 63u; return s ? ((v >> s) | (v << (64u - s))) : v; }
  static inline uint64_t rol64(uint64_t v, unsigned s) { s &= 63u; return s ? ((v << s) | (v >> (64u - s))) : v; }
  static inline uint64_t sext32(uint32_t v) { return (uint64_t)(int64_t)(int32_t)v; }

  static uint8_t aes_sbox(uint8_t a) {
    static const uint8_t t[256] = {
      0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
      0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
      0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
      0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
      0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
      0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
      0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
      0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
      0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
      0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
      0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
      0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
      0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
      0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
      0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
      0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
    };
    return t[a];
  }
  static uint8_t aes_invsbox(uint8_t a) {
    static const uint8_t t[256] = {
      0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
      0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
      0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
      0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
      0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
      0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
      0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
      0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
      0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
      0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
      0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
      0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
      0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
      0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
      0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
      0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d
    };
    return t[a];
  }
  static uint8_t sm4_sbox(uint8_t a) {
    static const uint8_t t[256] = {
      0xd6,0x90,0xe9,0xfe,0xcc,0xe1,0x3d,0xb7,0x16,0xb6,0x14,0xc2,0x28,0xfb,0x2c,0x05,
      0x2b,0x67,0x9a,0x76,0x2a,0xbe,0x04,0xc3,0xaa,0x44,0x13,0x26,0x49,0x86,0x06,0x99,
      0x9c,0x42,0x50,0xf4,0x91,0xef,0x98,0x7a,0x33,0x54,0x0b,0x43,0xed,0xcf,0xac,0x62,
      0xe4,0xb3,0x1c,0xa9,0xc9,0x08,0xe8,0x95,0x80,0xdf,0x94,0xfa,0x75,0x8f,0x3f,0xa6,
      0x47,0x07,0xa7,0xfc,0xf3,0x73,0x17,0xba,0x83,0x59,0x3c,0x19,0xe6,0x85,0x4f,0xa8,
      0x68,0x6b,0x81,0xb2,0x71,0x64,0xda,0x8b,0xf8,0xeb,0x0f,0x4b,0x70,0x56,0x9d,0x35,
      0x1e,0x24,0x0e,0x5e,0x63,0x58,0xd1,0xa2,0x25,0x22,0x7c,0x3b,0x01,0x21,0x78,0x87,
      0xd4,0x00,0x46,0x57,0x9f,0xd3,0x27,0x52,0x4c,0x36,0x02,0xe7,0xa0,0xc4,0xc8,0x9e,
      0xea,0xbf,0x8a,0xd2,0x40,0xc7,0x38,0xb5,0xa3,0xf7,0xf2,0xce,0xf9,0x61,0x15,0xa1,
      0xe0,0xae,0x5d,0xa4,0x9b,0x34,0x1a,0x55,0xad,0x93,0x32,0x30,0xf5,0x8c,0xb1,0xe3,
      0x1d,0xf6,0xe2,0x2e,0x82,0x66,0xca,0x60,0xc0,0x29,0x23,0xab,0x0d,0x53,0x4e,0x6f,
      0xd5,0xdb,0x37,0x45,0xde,0xfd,0x8e,0x2f,0x03,0xff,0x6a,0x72,0x6d,0x6c,0x5b,0x51,
      0x8d,0x1b,0xaf,0x92,0xbb,0xdd,0xbc,0x7f,0x11,0xd9,0x5c,0x41,0x1f,0x10,0x5a,0xd8,
      0x0a,0xc1,0x31,0x88,0xa5,0xcd,0x7b,0xbd,0x2d,0x74,0xd0,0x12,0xb8,0xe5,0xb4,0xb0,
      0x89,0x69,0x97,0x4a,0x0c,0x96,0x77,0x7e,0x65,0xb9,0xf1,0x09,0xc5,0x6e,0xc6,0x84,
      0x18,0xf0,0x7d,0xec,0x3a,0xdc,0x4d,0x20,0x79,0xee,0x5f,0x3e,0xd7,0xcb,0x39,0x48
    };
    return t[a];
  }
  static inline uint8_t xt(uint8_t b) { return (uint8_t)((b << 1) ^ ((b & 0x80) ? 0x1b : 0)); }
  static uint32_t aes_mixcol(uint32_t c) {
    uint8_t s0 = c & 0xff, s1 = (c >> 8) & 0xff, s2 = (c >> 16) & 0xff, s3 = (c >> 24) & 0xff;
    uint8_t r0 = xt(s0) ^ (xt(s1)^s1) ^ s2 ^ s3;
    uint8_t r1 = s0 ^ xt(s1) ^ (xt(s2)^s2) ^ s3;
    uint8_t r2 = s0 ^ s1 ^ xt(s2) ^ (xt(s3)^s3);
    uint8_t r3 = (xt(s0)^s0) ^ s1 ^ s2 ^ xt(s3);
    return (uint32_t)r0 | ((uint32_t)r1<<8) | ((uint32_t)r2<<16) | ((uint32_t)r3<<24);
  }
  static uint8_t gmul(uint8_t a, uint8_t b) {
    uint8_t p = 0;
    for (int i = 0; i < 8; i++) { if (b & 1) p ^= a; a = xt(a); b >>= 1; }
    return p;
  }
  static uint32_t aes_invmixcol(uint32_t c) {
    uint8_t s0 = c & 0xff, s1 = (c >> 8) & 0xff, s2 = (c >> 16) & 0xff, s3 = (c >> 24) & 0xff;
    uint8_t r0 = gmul(s0,14)^gmul(s1,11)^gmul(s2,13)^gmul(s3,9);
    uint8_t r1 = gmul(s0,9)^gmul(s1,14)^gmul(s2,11)^gmul(s3,13);
    uint8_t r2 = gmul(s0,13)^gmul(s1,9)^gmul(s2,14)^gmul(s3,11);
    uint8_t r3 = gmul(s0,11)^gmul(s1,13)^gmul(s2,9)^gmul(s3,14);
    return (uint32_t)r0 | ((uint32_t)r1<<8) | ((uint32_t)r2<<16) | ((uint32_t)r3<<24);
  }

  // RV64C Decompressor
  static bool decomp_rvc64(uint16_t ci, uint32_t& out) {
    uint32_t op = ci & 3u, f3 = (ci >> 13) & 7u;
    uint32_t rdp = 8u + ((ci >> 2) & 7u), rs1p = 8u + ((ci >> 7) & 7u), rs2p = rdp;
    uint32_t rdf = (ci >> 7) & 31u, rs1f = rdf, rs2f = (ci >> 2) & 31u;
    uint32_t sh6 = (((ci >> 12) & 1u) << 5) | ((ci >> 2) & 31u);
    auto b = [&](int hi, int lo) -> uint32_t { return (ci >> lo) & ((1u << (hi - lo + 1)) - 1u); };
    auto sext = [](uint32_t v, int bits) -> uint32_t {
      uint32_t m = 1u << (bits - 1);
      return (v ^ m) - m;
    };
    if (op == 0) {
      if (f3 == 0) {
        uint32_t imm = (b(10,7)<<6)|(b(12,11)<<4)|(b(5,5)<<3)|(b(6,6)<<2);
        if (imm == 0) return false;
        out = (imm<<20)|(2u<<15)|(0u<<12)|(rdp<<7)|0x13u; return true;
      } else if (f3 == 1) {
        uint32_t imm = (b(6,5)<<6)|(b(12,10)<<3);
        out = (imm<<20)|(rs1p<<15)|(3u<<12)|(rdp<<7)|0x07u; return true;
      } else if (f3 == 2) {
        uint32_t imm = (b(5,5)<<6)|(b(12,10)<<3)|(b(6,6)<<2);
        out = (imm<<20)|(rs1p<<15)|(2u<<12)|(rdp<<7)|0x03u; return true;
      } else if (f3 == 3) {
        uint32_t imm = (b(6,5)<<6)|(b(12,10)<<3);
        out = (imm<<20)|(rs1p<<15)|(3u<<12)|(rdp<<7)|0x03u; return true;
      } else if (f3 == 5) {
        uint32_t imm = (b(6,5)<<6)|(b(12,10)<<3);
        out = ((imm>>5)<<25)|(rs2p<<20)|(rs1p<<15)|(3u<<12)|((imm&31u)<<7)|0x27u; return true;
      } else if (f3 == 6) {
        uint32_t imm = (b(5,5)<<6)|(b(12,10)<<3)|(b(6,6)<<2);
        out = ((imm>>5)<<25)|(rs2p<<20)|(rs1p<<15)|(2u<<12)|((imm&31u)<<7)|0x23u; return true;
      } else if (f3 == 7) {
        uint32_t imm = (b(6,5)<<6)|(b(12,10)<<3);
        out = ((imm>>5)<<25)|(rs2p<<20)|(rs1p<<15)|(3u<<12)|((imm&31u)<<7)|0x23u; return true;
      }
      return false;
    } else if (op == 1) {
      if (f3 == 0) {
        uint32_t imm = sext((b(12,12)<<5)|b(6,2), 6) & 0xfffu;
        out = (imm<<20)|(rdf<<15)|(0u<<12)|(rdf<<7)|0x13u; return true;
      } else if (f3 == 1) {
        if (rdf == 0) return false;
        uint32_t imm = sext((b(12,12)<<5)|b(6,2), 6) & 0xfffu;
        out = (imm<<20)|(rdf<<15)|(0u<<12)|(rdf<<7)|0x1bu; return true;
      } else if (f3 == 2) {
        uint32_t imm = sext((b(12,12)<<5)|b(6,2), 6) & 0xfffu;
        out = (imm<<20)|(0u<<15)|(0u<<12)|(rdf<<7)|0x13u; return true;
      } else if (f3 == 3) {
        if (rdf == 2) {
          uint32_t raw = (b(12,12)<<9)|(b(4,3)<<7)|(b(5,5)<<6)|(b(2,2)<<5)|(b(6,6)<<4);
          if (raw == 0) return false;
          uint32_t imm = sext(raw, 10) & 0xfffu;
          out = (imm<<20)|(2u<<15)|(0u<<12)|(2u<<7)|0x13u; return true;
        } else {
          uint32_t raw = (b(12,12)<<5)|b(6,2);
          if (raw == 0) return false;
          uint32_t imm = sext(raw, 6) & 0xfffffu;
          out = (imm<<12)|(rdf<<7)|0x37u; return true;
        }
      } else if (f3 == 4) {
        uint32_t sub = b(11,10);
        if (sub == 0) { out = (sh6<<20)|(rs1p<<15)|(5u<<12)|(rs1p<<7)|0x13u; return true; }
        if (sub == 1) { out = (0x10u<<26)|(sh6<<20)|(rs1p<<15)|(5u<<12)|(rs1p<<7)|0x13u; return true; }
        if (sub == 2) {
          uint32_t imm = sext((b(12,12)<<5)|b(6,2), 6) & 0xfffu;
          out = (imm<<20)|(rs1p<<15)|(7u<<12)|(rs1p<<7)|0x13u; return true;
        }
        uint32_t f2 = b(6,5);
        if (!b(12,12)) {
          if (f2 == 0) out = (0x20u<<25)|(rs2p<<20)|(rs1p<<15)|(0u<<12)|(rs1p<<7)|0x33u;
          else if (f2 == 1) out = (rs2p<<20)|(rs1p<<15)|(4u<<12)|(rs1p<<7)|0x33u;
          else if (f2 == 2) out = (rs2p<<20)|(rs1p<<15)|(6u<<12)|(rs1p<<7)|0x33u;
          else out = (rs2p<<20)|(rs1p<<15)|(7u<<12)|(rs1p<<7)|0x33u;
          return true;
        } else {
          if (f2 == 0) { out = (0x20u<<25)|(rs2p<<20)|(rs1p<<15)|(0u<<12)|(rs1p<<7)|0x3bu; return true; }
          if (f2 == 1) { out = (rs2p<<20)|(rs1p<<15)|(0u<<12)|(rs1p<<7)|0x3bu; return true; }
          return false;
        }
      } else if (f3 == 5) {
        uint32_t raw = (b(12,12)<<11)|(b(8,8)<<10)|(b(10,9)<<8)|(b(6,6)<<7)|(b(7,7)<<6)|
                       (b(2,2)<<5)|(b(11,11)<<4)|(b(5,3)<<1);
        uint32_t imm = sext(raw, 12);
        out = (((imm>>20)&1u)<<31)|(((imm>>1)&0x3ffu)<<21)|(((imm>>11)&1u)<<20)|(((imm>>12)&0xffu)<<12)|0x6fu;
        return true;
      } else if (f3 == 6 || f3 == 7) {
        uint32_t raw = (b(12,12)<<8)|(b(6,5)<<6)|(b(2,2)<<5)|(b(11,10)<<3)|(b(4,3)<<1);
        uint32_t imm = sext(raw, 9);
        out = (((imm>>12)&1u)<<31)|(((imm>>5)&0x3fu)<<25)|(0u<<20)|(rs1p<<15)|((f3==7?1u:0u)<<12)|
              (((imm>>1)&0xfu)<<8)|(((imm>>11)&1u)<<7)|0x63u;
        return true;
      }
      return false;
    } else if (op == 2) {
      if (f3 == 0) { out = (sh6<<20)|(rdf<<15)|(1u<<12)|(rdf<<7)|0x13u; return true; }
      if (f3 == 1) {
        uint32_t imm = (b(4,2)<<6)|(b(12,12)<<5)|(b(6,5)<<3);
        out = (imm<<20)|(2u<<15)|(3u<<12)|(rdf<<7)|0x07u; return true;
      }
      if (f3 == 2) {
        if (rdf == 0) return false;
        uint32_t imm = (b(3,2)<<6)|(b(12,12)<<5)|(b(6,4)<<2);
        out = (imm<<20)|(2u<<15)|(2u<<12)|(rdf<<7)|0x03u; return true;
      }
      if (f3 == 3) {
        if (rdf == 0) return false;
        uint32_t imm = (b(4,2)<<6)|(b(12,12)<<5)|(b(6,5)<<3);
        out = (imm<<20)|(2u<<15)|(3u<<12)|(rdf<<7)|0x03u; return true;
      }
      if (f3 == 4) {
        if (!b(12,12)) {
          if (rs2f == 0) {
            if (rs1f == 0) return false;
            out = (rs1f<<15)|0x67u; return true;
          }
          out = (rs2f<<20)|(0u<<15)|(rdf<<7)|0x33u; return true;
        } else {
          if (rs2f == 0) {
            if (rs1f == 0) { out = 0x00100073u; return true; }
            out = (rs1f<<15)|(1u<<7)|0x67u; return true;
          }
          out = (rs2f<<20)|(rdf<<15)|(rdf<<7)|0x33u; return true;
        }
      }
      if (f3 == 5) {
        uint32_t imm = (b(9,7)<<6)|(b(12,10)<<3);
        out = ((imm>>5)<<25)|(rs2f<<20)|(2u<<15)|(3u<<12)|((imm&31u)<<7)|0x27u; return true;
      }
      if (f3 == 6) {
        uint32_t imm = (b(8,7)<<6)|(b(12,9)<<2);
        out = ((imm>>5)<<25)|(rs2f<<20)|(2u<<15)|(2u<<12)|((imm&31u)<<7)|0x23u; return true;
      }
      if (f3 == 7) {
        uint32_t imm = (b(9,7)<<6)|(b(12,10)<<3);
        out = ((imm>>5)<<25)|(rs2f<<20)|(2u<<15)|(3u<<12)|((imm&31u)<<7)|0x23u; return true;
      }
      return false;
    }
    return false;
  }

  // =========================================================================
  // IEEE-754-2008 / RISC-V RV64FD Golden Reference Helpers
  // =========================================================================
  static constexpr uint8_t FP_NV = 0x10;
  static constexpr uint8_t FP_DZ = 0x08;
  static constexpr uint8_t FP_OF = 0x04;
  static constexpr uint8_t FP_UF = 0x02;
  static constexpr uint8_t FP_NX = 0x01;
  static constexpr uint32_t CANON_QNAN_S = 0x7FC00000U;
  static constexpr uint64_t CANON_QNAN_D = 0x7FF8000000000000ULL;

  static inline uint64_t box_sp(uint32_t v) { return 0xFFFFFFFF00000000ULL | (uint64_t)v; }
  static inline uint32_t unbox_sp(uint64_t v) {
    return ((v >> 32) == 0xFFFFFFFFULL) ? (uint32_t)v : CANON_QNAN_S;
  }
  static inline float  u32_to_f(uint32_t u) { float  f; std::memcpy(&f, &u, 4); return f; }
  static inline uint32_t f_to_u32(float  f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
  static inline double u64_to_d(uint64_t u) { double d; std::memcpy(&d, &u, 8); return d; }
  static inline uint64_t d_to_u64(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
  static inline bool is_nan_s(uint32_t u)  { return ((u & 0x7F800000U) == 0x7F800000U) && ((u & 0x007FFFFFU) != 0); }
  static inline bool is_snan_s(uint32_t u) { return is_nan_s(u) && ((u & 0x00400000U) == 0); }
  static inline bool is_nan_d(uint64_t u)  { return ((u & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL) && ((u & 0x000FFFFFFFFFFFFFULL) != 0); }
  static inline bool is_snan_d(uint64_t u) { return is_nan_d(u) && ((u & 0x0008000000000000ULL) == 0); }

  static inline uint8_t fenv_to_rv(int fe) {
    uint8_t fl = 0;
    if (fe & FE_INVALID)   fl |= FP_NV;
    if (fe & FE_DIVBYZERO) fl |= FP_DZ;
    if (fe & FE_OVERFLOW)  fl |= FP_OF;
    if (fe & FE_UNDERFLOW) fl |= FP_UF;
    if (fe & FE_INEXACT)   fl |= FP_NX;
    return fl;
  }

  static inline int rv_rm_to_fe(uint8_t rm) {
    switch (rm) {
      case 0: return FE_TONEAREST;
      case 1: return FE_TOWARDZERO;
      case 2: return FE_DOWNWARD;
      case 3: return FE_UPWARD;
      default: return FE_TONEAREST;
    }
  }

  static inline uint64_t canon_s(float f) {
    uint32_t u = f_to_u32(f);
    if (is_nan_s(u)) u = CANON_QNAN_S;
    return box_sp(u);
  }
  static inline uint64_t canon_d(double d) {
    uint64_t u = d_to_u64(d);
    if (is_nan_d(u)) u = CANON_QNAN_D;
    return u;
  }

  // Exact IEEE-754 RMM (round to nearest, ties away from zero) wrapper:
  // Evaluates fn(fe_rm) with FE_TONEAREST, FE_TOWARDZERO, and away-from-zero,
  // and calls is_tie(mid_ld) ONLY when RNE returned the even neighbor (r_z) of an inexact pair.
  template <typename EvalFn, typename TieFn>
  static void eval_fp_rm(bool is_sp, uint8_t rm, EvalFn&& eval_hw, TieFn&& is_exact_tie,
                         uint64_t& res, uint8_t& flg) {
    if (rm != 4) {
      eval_hw(rv_rm_to_fe(rm), res, flg);
      std::fesetround(FE_TONEAREST);
      return;
    }
    uint64_t r_n = 0, r_z = 0, r_a = 0;
    uint8_t  f_n = 0, f_z = 0, f_a = 0;
    eval_hw(FE_TONEAREST, r_n, f_n);
    bool is_nan = is_sp ? is_nan_s((uint32_t)r_n) : is_nan_d(r_n);
    if (is_nan || !(f_n & FP_NX)) {
      res = r_n; flg = f_n;
      std::fesetround(FE_TONEAREST);
      return;
    }
    bool neg = is_sp ? (((r_n >> 31) & 1ULL) != 0) : (((r_n >> 63) & 1ULL) != 0);
    eval_hw(FE_TOWARDZERO, r_z, f_z);
    eval_hw(neg ? FE_DOWNWARD : FE_UPWARD, r_a, f_a);
    std::fesetround(FE_TONEAREST);
    if (r_n == r_a || r_z == r_a || ((r_z & 1ULL) != 0)) {
      res = r_n; flg = f_n;
      return;
    }
    long double mid = is_sp
        ? 0.5L * ((long double)u32_to_f((uint32_t)r_z) + (long double)u32_to_f((uint32_t)r_a))
        : 0.5L * ((long double)u64_to_d(r_z) + (long double)u64_to_d(r_a));
    if (is_exact_tie(mid)) {
      res = r_a; flg = f_a;
    } else {
      res = r_n; flg = f_n;
    }
  }

  // Exact IEEE-754 FMA tie test in extended precision: returns true iff a*b + c == mid (exact)
  static bool fma_exact_tie_d(double a, double b, double c, long double mid) {
    // Error-free TwoProd using hardware FMA: a*b = p_hi + p_lo exactly (for normal non-underflow)
    std::fesetround(FE_TONEAREST);
    volatile double p_hi = a * b;
    volatile double p_lo = std::fma(a, b, -(double)p_hi);
    // Check in 80-bit long double: (p_hi + p_lo + c) vs mid
    long double sum = ((long double)(double)p_hi + (long double)c) + (long double)(double)p_lo;
    return (sum == mid);
  }

  uint64_t live_mstatus() const {
    uint64_t sd = ((((mstatus >> 13) & 3ULL) == 3ULL) || (((mstatus >> 9) & 3ULL) == 3ULL)) ? (1ULL << 63) : 0ULL;
    return (mstatus & ~0x8000000F00000000ULL) | 0x0000000A00000000ULL | sd;
  }

  uint64_t live_vsstatus() const {
    uint64_t sd = ((((vsstatus >> 13) & 3ULL) == 3ULL) || (((vsstatus >> 9) & 3ULL) == 3ULL)) ? (1ULL << 63) : 0ULL;
    return (vsstatus & SSTATUS_WR_MASK) | 0x0000000200000000ULL | sd;
  }

  uint64_t live_hstatus() const {
    return (hstatus & HSTATUS_WR_MASK) | 0x0000000200000000ULL;
  }

  void take_trap(Rv64Step& st, uint64_t cause, uint64_t tval,
                 bool is_intr = false, uint64_t fault_gpa = 0,
                 bool is_guest_va = false) {
    // Determine 3-level target: 3 = M, 1 = HS, 2 = VS
    uint8_t target = 3;
    if (priv < 3) {
      bool to_hs = is_intr ? (((mideleg >> cause) & 1ULL) != 0)
                           : (((medeleg >> cause) & 1ULL) != 0);
      if (to_hs) {
        bool to_vs = v_mode && (is_intr ? (((hideleg >> cause) & 1ULL) != 0)
                                        : (((hedeleg >> cause) & 1ULL) != 0));
        target = to_vs ? 2 : 1;
      }
    }

    bool is_gpf = !is_intr && (cause == 20ULL || cause == 21ULL || cause == 23ULL);
    bool is_gva_exc = !is_intr && (cause == 0ULL || cause == 1ULL || cause == 3ULL ||
                                   cause == 4ULL || cause == 5ULL || cause == 6ULL ||
                                   cause == 7ULL || cause == 12ULL || cause == 13ULL ||
                                   cause == 15ULL || is_gpf);
    bool gva_val = is_gva_exc && (v_mode || is_guest_va);

    if (target == 2) {
      // Trap delegated to VS-mode (only when v_mode == true)
      uint64_t vs_cause = is_intr ? (cause - 1ULL) : cause; // maps 10->9, 6->5, 2->1
      vsepc   = pc;
      vscause = (is_intr ? (1ULL << 63) : 0ULL) | vs_cause;
      vstval  = tval;
      uint64_t sie = (vsstatus >> 1) & 1ULL;
      vsstatus = (vsstatus & ~0x122ULL) | (sie << 5) | ((uint64_t)(priv & 1u) << 8);
      priv   = 1;
      v_mode = true;
      pc     = (vstvec & ~3ULL) + ((is_intr && (vstvec & 3ULL) == 1ULL) ? (vs_cause << 2) : 0ULL);
    } else if (target == 1) {
      // Trap delegated to HS-mode
      sepc   = pc;
      scause = (is_intr ? (1ULL << 63) : 0ULL) | cause;
      stval  = tval;
      htval  = is_gpf ? (fault_gpa >> 2) : 0ULL;
      htinst = 0ULL;
      uint64_t sie = (mstatus >> 1) & 1ULL;
      mstatus = (mstatus & ~0x122ULL) | (sie << 5) | ((uint64_t)(priv & 1u) << 8);
      // H v1.0 §9.2.1: SPVP is updated ONLY when trap came from V=1; unchanged when V=0
      hstatus = (hstatus & ~((1ULL << 7) | (1ULL << 6)))
              | ((uint64_t)(v_mode ? 1ULL : 0ULL) << 7)
              | ((uint64_t)(gva_val ? 1ULL : 0ULL) << 6);
      if (v_mode) {
        hstatus = (hstatus & ~(1ULL << 8)) | ((uint64_t)(priv & 1u) << 8);
      }
      priv   = 1;
      v_mode = false;
      pc     = (stvec & ~3ULL) + ((is_intr && (stvec & 3ULL) == 1ULL) ? (cause << 2) : 0ULL);
    } else {
      // Trap taken in M-mode
      mepc   = pc;
      mcause = (is_intr ? (1ULL << 63) : 0ULL) | cause;
      mtval  = tval;
      mtval2 = is_gpf ? (fault_gpa >> 2) : 0ULL;
      mtinst = 0ULL;
      uint64_t mie_b = (mstatus >> 3) & 1ULL;
      mstatus = (mstatus & ~0x000000C000001888ULL)
              | (mie_b << 7)
              | ((uint64_t)priv << 11)
              | ((uint64_t)(gva_val ? 1ULL : 0ULL) << 38)
              | ((uint64_t)(v_mode  ? 1ULL : 0ULL) << 39);
      priv   = 3;
      v_mode = false;
      pc     = (mtvec & ~3ULL) + ((is_intr && (mtvec & 3ULL) == 1ULL) ? (cause << 2) : 0ULL);
    }
    st.trap     = true;
    st.pc_wdata = pc;
    st.rd_dom   = 3;
    st.rd_addr  = 0;
    st.rd_wdata = 0;
    st.fflags   = 0;
  }

  static bool is_impl_csr(uint32_t addr) {
    if (addr >= 0x3B0 && addr <= 0x3BF) return true;
    switch (addr) {
      // M-mode
      case 0xF11: case 0xF12: case 0xF13: case 0xF14: case 0xF15:
      case 0x300: case 0x301: case 0x302: case 0x303: case 0x304: case 0x305:
      case 0x306: case 0x30A: case 0x320: case 0x340: case 0x341: case 0x342:
      case 0x343: case 0x344: case 0x34A: case 0x34B: case 0x747: case 0x3A0:
      case 0x3A2: case 0xB00: case 0xB02:
      // S-mode
      case 0x100: case 0x104: case 0x105: case 0x106: case 0x10A:
      case 0x140: case 0x141: case 0x142: case 0x143: case 0x144: case 0x180:
      // H-mode (14 CSRs)
      case 0x600: case 0x602: case 0x603: case 0x604: case 0x605: case 0x606:
      case 0x607: case 0x60A: case 0x643: case 0x644: case 0x645: case 0x64A:
      case 0x680: case 0xE12:
      // VS-mode (9 CSRs)
      case 0x200: case 0x204: case 0x205: case 0x240: case 0x241: case 0x242:
      case 0x243: case 0x244: case 0x280:
      // U-mode
      case 0x001: case 0x002: case 0x003: case 0x015:
      case 0x008: case 0x009: case 0x00A: case 0x00F:
      case 0xC20: case 0xC21: case 0xC22:
      case 0xC00: case 0xC01: case 0xC02:
        return true;
      default:
        return false;
    }
  }

  // Returns 0 on success, 2 on Illegal Instruction, 22 on Virtual Instruction
  uint64_t csr_exec(uint32_t f3, uint32_t addr, uint64_t wval, bool rs1_zero,
                    uint64_t& rval, bool& is_vol) {
    is_vol = false;
    if (!is_impl_csr(addr)) return 2ULL;

    uint8_t min_p = (addr >> 8) & 3u;
    bool is_ro = ((addr >> 10) & 3u) == 3u;
    bool is_wr = ((f3 & 3u) == 1u) || !rs1_zero;

    if (is_ro && is_wr) return 2ULL;
    if (min_p == 3u) {
      if (priv < 3u) return 2ULL;
    } else if (min_p == 2u) {
      if (v_mode) return 22ULL;
      if (priv < 1u) return 2ULL;
    } else if (min_p == 1u) {
      if (priv < 1u) return v_mode ? 22ULL : 2ULL;
    }

    uint64_t oldv = 0;
    switch (addr) {
      // Machine RO info
      case 0xF11: oldv = 0; break;
      case 0xF12: oldv = 0x564C0001ULL; break;
      case 0xF13: oldv = 0x00010000ULL; break;
      case 0xF14: oldv = 0; break;
      case 0xF15: oldv = 0; break;
      // Machine RW
      case 0x300: oldv = live_mstatus(); break;
      case 0x301: oldv = misa; break;
      case 0x302: oldv = medeleg; break;
      case 0x303: oldv = mideleg; break;
      case 0x304: oldv = mie; break;
      case 0x305: oldv = mtvec; break;
      case 0x306: oldv = mcounteren; break;
      case 0x30A: oldv = menvcfg; break;
      case 0x320: oldv = mcountinhibit; break;
      case 0x340: oldv = mscratch; break;
      case 0x341: oldv = mepc; break;
      case 0x342: oldv = mcause; break;
      case 0x343: oldv = mtval; break;
      case 0x344: oldv = live_mip(); break;
      case 0x34A: oldv = mtinst; break;
      case 0x34B: oldv = mtval2; break;
      case 0x747: oldv = mseccfg; break;
      case 0x3A0: oldv = pmpcfg0; break;
      case 0x3A2: oldv = pmpcfg2; break;
      case 0xB00: oldv = mcycle; is_vol = true; break;
      case 0xB02: oldv = minstret; is_vol = true; break;

      // Supervisor (HS when V=0; transparently aliased to VS when V=1)
      case 0x100:
        oldv = v_mode ? live_vsstatus() : (live_mstatus() & (SSTATUS_WR_MASK | 0x8000000300000000ULL));
        break;
      case 0x104:
        oldv = v_mode ? ((mie & hideleg & IRQ_VS_MASK) >> 1) : (mie & mideleg & 0x0222ULL);
        break;
      case 0x105: oldv = v_mode ? vstvec : stvec; break;
      case 0x106: oldv = scounteren; break;
      case 0x10A: oldv = senvcfg; break;
      case 0x140: oldv = v_mode ? vsscratch : sscratch; break;
      case 0x141: oldv = v_mode ? vsepc : sepc; break;
      case 0x142: oldv = v_mode ? vscause : scause; break;
      case 0x143: oldv = v_mode ? vstval : stval; break;
      case 0x144:
        oldv = v_mode ? ((live_mip() & hideleg & IRQ_VS_MASK) >> 1) : (live_mip() & mideleg & 0x0222ULL);
        break;
      case 0x180:
        if (!v_mode && priv == 1u && ((mstatus >> 20) & 1ULL)) return 2ULL;
        if ( v_mode && priv == 1u && ((hstatus >> 20) & 1ULL)) return 22ULL;
        oldv = v_mode ? vsatp : satp;
        break;

      // Hypervisor (HS-mode) CSRs
      case 0x600: oldv = live_hstatus(); break;
      case 0x602: oldv = hedeleg; break;
      case 0x603: oldv = hideleg; break;
      case 0x604: oldv = mie & IRQ_VS_MASK; break; // GEILEN=0 -> bit 12 RO-0
      case 0x605: oldv = htimedelta; break;
      case 0x606: oldv = hcounteren; break;
      case 0x607: oldv = 0ULL; break; // hgeie: GEILEN=0 -> WARL 0
      case 0x60A: oldv = henvcfg; break;
      case 0x643: oldv = htval; break;
      case 0x644: oldv = live_mip() & IRQ_VS_MASK; break; // hip
      case 0x645: oldv = hvip; break;
      case 0x64A: oldv = htinst; break;
      case 0x680:
        if (priv == 1u && ((mstatus >> 20) & 1ULL)) return 2ULL; // mstatus.TVM
        oldv = hgatp;
        break;
      case 0xE12: oldv = 0ULL; break; // hgeip (RO 0)

      // Virtual Supervisor (VS) CSRs (explicit access from M/HS)
      case 0x200: oldv = live_vsstatus(); break;
      case 0x204: oldv = (mie & hideleg & IRQ_VS_MASK) >> 1; break;
      case 0x205: oldv = vstvec; break;
      case 0x240: oldv = vsscratch; break;
      case 0x241: oldv = vsepc; break;
      case 0x242: oldv = vscause; break;
      case 0x243: oldv = vstval; break;
      case 0x244: oldv = (live_mip() & hideleg & IRQ_VS_MASK) >> 1; break;
      case 0x280: oldv = vsatp; break;

      // FP CSRs
      case 0x001: // fflags
        if (((mstatus >> 13) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 13) & 3ULL) == 0ULL)) return 22ULL;
        oldv = (uint64_t)(fcsr & 0x1Fu);
        break;
      case 0x002: // frm
        if (((mstatus >> 13) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 13) & 3ULL) == 0ULL)) return 22ULL;
        oldv = (uint64_t)((fcsr >> 5) & 7u);
        break;
      case 0x003: // fcsr
        if (((mstatus >> 13) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 13) & 3ULL) == 0ULL)) return 22ULL;
        oldv = (uint64_t)fcsr;
        break;

      // RVV 1.0 Vector CSRs
      case 0x008: // vstart
        if (((mstatus >> 9) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) return 22ULL;
        oldv = vstart;
        break;
      case 0x009: // vxsat
        if (((mstatus >> 9) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) return 22ULL;
        oldv = (uint64_t)(vcsr & 1u);
        break;
      case 0x00A: // vxrm
        if (((mstatus >> 9) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) return 22ULL;
        oldv = (uint64_t)((vcsr >> 1) & 3u);
        break;
      case 0x00F: // vcsr
        if (((mstatus >> 9) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) return 22ULL;
        oldv = (uint64_t)(vcsr & 7u);
        break;
      case 0xC20: // vl (RO)
        if (((mstatus >> 9) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) return 22ULL;
        oldv = vl;
        break;
      case 0xC21: // vtype (RO)
        if (((mstatus >> 9) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) return 22ULL;
        oldv = vtype;
        break;
      case 0xC22: // vlenb (RO = 16)
        if (((mstatus >> 9) & 3ULL) == 0ULL) return 2ULL;
        if (v_mode && (((vsstatus >> 9) & 3ULL) == 0ULL)) return 22ULL;
        oldv = 16ULL;
        break;

      // Zkr SEED
      case 0x015:
        if (!is_wr) return 2ULL;
        if (priv == 1u && !((mseccfg >> 9) & 1ULL)) return 2ULL;
        if (priv == 0u && !((mseccfg >> 8) & 1ULL)) return 2ULL;
        is_vol = true;
        oldv = (2ULL << 30) | (seed_lfsr & 0xFFFFULL);
        {
          uint32_t fb = ((seed_lfsr >> 31) ^ (seed_lfsr >> 21) ^ (seed_lfsr >> 1) ^ seed_lfsr) & 1u;
          seed_lfsr = (seed_lfsr << 1) | fb;
        }
        break;

      // User Counters (cycle=0, time=1, instret=2)
      case 0xC00:
      case 0xC01:
      case 0xC02: {
        uint32_t k = addr - 0xC00u;
        if (priv < 3u && !((mcounteren >> k) & 1ULL)) return 2ULL;
        if (v_mode) {
          if (!((hcounteren >> k) & 1ULL) || (priv == 0u && !((scounteren >> k) & 1ULL))) return 22ULL;
        } else {
          if (priv == 0u && !((scounteren >> k) & 1ULL)) return 2ULL;
        }
        is_vol = true;
        if (k == 0u)      oldv = mcycle;
        else if (k == 1u) oldv = v_mode ? (clint_mtime + htimedelta) : clint_mtime;
        else              oldv = minstret;
        break;
      }

      default:
        if (addr >= 0x3B0 && addr <= 0x3BF) oldv = pmpaddr[addr - 0x3B0];
        else return 2ULL;
    }

    rval = oldv;
    if (is_wr) {
      uint64_t nw = oldv;
      if ((f3 & 3u) == 1u) nw = wval;
      else if ((f3 & 3u) == 2u) nw = oldv | wval;
      else if ((f3 & 3u) == 3u) nw = oldv & ~wval;

      switch (addr) {
        case 0x300: {
          uint64_t cand = (mstatus & ~MSTATUS_WR_MASK) | (nw & MSTATUS_WR_MASK);
          if (((cand >> 11) & 3ULL) == 2ULL) cand = (cand & ~0x1800ULL) | (mstatus & 0x1800ULL);
          mstatus = cand;
          break;
        }
        case 0x302: medeleg = nw & MEDELEG_WR_MASK; break;
        case 0x303: mideleg = (nw & MIDELEG_WR_MASK) | IRQ_VS_MASK; break;
        case 0x304: mie = nw & MIE_WR_MASK; break;
        case 0x305: mtvec = (nw & ~3ULL) | (((nw & 3ULL) == 1ULL) ? 1ULL : 0ULL); break;
        case 0x306: mcounteren = nw & 0xFFFFFFFFULL; break;
        case 0x30A: menvcfg = nw; break;
        case 0x320: mcountinhibit = nw & 5ULL; break;
        case 0x340: mscratch = nw; break;
        case 0x341: mepc = nw & ~1ULL; break;
        case 0x342: mcause = nw; break;
        case 0x343: mtval = nw; break;
        case 0x344:
          mip  = (mip  & ~0x0222ULL) | (nw & 0x0222ULL);
          hvip = (hvip & ~IRQ_VS_MASK) | (nw & IRQ_VS_MASK);
          break;
        case 0x34A: mtinst = nw; break;
        case 0x34B: mtval2 = nw; break;
        case 0x747: mseccfg = nw & 0x300ULL; break;
        case 0x3A0: pmpcfg0 = nw; break;
        case 0x3A2: pmpcfg2 = nw; break;
        case 0xB00: mcycle = nw; break;
        case 0xB02: minstret = nw; break;

        // Supervisor (HS when V=0, aliased to VS when V=1)
        case 0x100:
          if (v_mode) vsstatus = (vsstatus & ~SSTATUS_WR_MASK) | (nw & SSTATUS_WR_MASK);
          else        mstatus  = (mstatus  & ~SSTATUS_WR_MASK) | (nw & SSTATUS_WR_MASK);
          break;
        case 0x104:
          if (v_mode) {
            uint64_t hm = hideleg & IRQ_VS_MASK;
            mie = (mie & ~hm) | (((nw & 0x0222ULL) << 1) & hm);
          } else {
            uint64_t sm = mideleg & 0x0222ULL;
            mie = (mie & ~sm) | (nw & sm);
          }
          break;
        case 0x105: {
          uint64_t tv = (nw & ~3ULL) | (((nw & 3ULL) == 1ULL) ? 1ULL : 0ULL);
          if (v_mode) vstvec = tv; else stvec = tv;
          break;
        }
        case 0x106: scounteren = nw & 0xFFFFFFFFULL; break;
        case 0x10A: senvcfg = nw; break;
        case 0x140: if (v_mode) vsscratch = nw; else sscratch = nw; break;
        case 0x141: if (v_mode) vsepc = nw & ~1ULL; else sepc = nw & ~1ULL; break;
        case 0x142: if (v_mode) vscause = nw; else scause = nw; break;
        case 0x143: if (v_mode) vstval = nw; else stval = nw; break;
        case 0x144:
          if (v_mode) {
            if (hideleg & 0x0004ULL) hvip = (hvip & ~0x0004ULL) | ((nw & 0x0002ULL) << 1);
          } else {
            mip = (mip & ~(mideleg & 2ULL)) | (nw & mideleg & 2ULL);
          }
          break;
        case 0x180:
          if ((nw >> 60) == 0ULL || (nw >> 60) == 8ULL) {
            if (v_mode) vsatp = nw; else satp = nw;
          }
          break;

        // Hypervisor (HS) CSRs
        case 0x600: hstatus = (hstatus & ~HSTATUS_WR_MASK) | (nw & HSTATUS_WR_MASK); break;
        case 0x602: hedeleg = nw & HEDELEG_WR_MASK; break;
        case 0x603: hideleg = nw & HIDELEG_WR_MASK; break;
        case 0x604: mie = (mie & ~IRQ_VS_MASK) | (nw & IRQ_VS_MASK); break;
        case 0x605: htimedelta = nw; break;
        case 0x606: hcounteren = nw & 0xFFFFFFFFULL; break;
        case 0x607: break; // hgeie WARL 0
        case 0x60A: henvcfg = nw; break;
        case 0x643: htval = nw; break;
        case 0x644: hvip = (hvip & ~0x0004ULL) | (nw & 0x0004ULL); break; // hip writes only hvip.VSSIP[2]
        case 0x645: hvip = nw & IRQ_VS_MASK; break;
        case 0x64A: htinst = nw; break;
        case 0x680: {
          uint64_t mode = nw >> 60;
          if (mode == 0ULL || mode == 8ULL) {
            uint64_t val = nw & ~0x0C00000000000000ULL; // clear [59:58], 14-bit VMID[57:44]
            if (mode == 8ULL) val &= ~3ULL;             // 16 KiB root PPN[1:0]=0
            hgatp = val;
          }
          break;
        }

        // Virtual Supervisor (VS) CSRs
        case 0x200: vsstatus = (vsstatus & ~SSTATUS_WR_MASK) | (nw & SSTATUS_WR_MASK); break;
        case 0x204: {
          uint64_t hm = hideleg & IRQ_VS_MASK;
          mie = (mie & ~hm) | (((nw & 0x0222ULL) << 1) & hm);
          break;
        }
        case 0x205: vstvec = (nw & ~3ULL) | (((nw & 3ULL) == 1ULL) ? 1ULL : 0ULL); break;
        case 0x240: vsscratch = nw; break;
        case 0x241: vsepc = nw & ~1ULL; break;
        case 0x242: vscause = nw; break;
        case 0x243: vstval = nw; break;
        case 0x244:
          if (hideleg & 0x0004ULL) hvip = (hvip & ~0x0004ULL) | ((nw & 0x0002ULL) << 1);
          break;
        case 0x280:
          if ((nw >> 60) == 0ULL || (nw >> 60) == 8ULL) vsatp = nw;
          break;

        // FP CSRs (dirtying FP in V=1 sets BOTH mstatus.FS=3 and vsstatus.FS=3)
        case 0x001:
          fcsr = (uint8_t)((fcsr & 0xE0u) | (nw & 0x1Fu));
          mstatus |= 0x6000ULL;
          if (v_mode) vsstatus |= 0x6000ULL;
          break;
        case 0x002:
          fcsr = (uint8_t)((fcsr & 0x1Fu) | ((nw & 7u) << 5));
          mstatus |= 0x6000ULL;
          if (v_mode) vsstatus |= 0x6000ULL;
          break;
        case 0x003:
          fcsr = (uint8_t)(nw & 0xFFu);
          mstatus |= 0x6000ULL;
          if (v_mode) vsstatus |= 0x6000ULL;
          break;
        // RVV 1.0 Vector CSR writes
        case 0x008: vstart = nw & 0xFFULL; dirty_vs(); break;
        case 0x009: vcsr = (uint8_t)((vcsr & 6u) | (nw & 1u)); dirty_vs(); break;
        case 0x00A: vcsr = (uint8_t)((vcsr & 1u) | ((nw & 3u) << 1)); dirty_vs(); break;
        case 0x00F: vcsr = (uint8_t)(nw & 7u); dirty_vs(); break;

        default:
          if (addr >= 0x3B0 && addr <= 0x3BF) pmpaddr[addr - 0x3B0] = nw;
          break;
      }
    }
    return 0ULL;
  }

  uint64_t live_mip() const {
    uint64_t m = (mip & 0x0222ULL) | (hvip & IRQ_VS_MASK);
    if (clint_mtime >= clint_mtimecmp) m |= (1ULL << 7);
    if (clint_msip & 1u)               m |= (1ULL << 3);
    return m;
  }

  bool check_pending_irq(uint64_t& irq_cause) const {
    uint64_t pend    = live_mip() & mie;
    uint64_t m_pend  = pend & ~mideleg;
    uint64_t hs_pend = pend &  mideleg & ~hideleg;
    uint64_t vs_pend = pend &  mideleg &  hideleg;

    bool m_en  = (priv < 3) || ((mstatus >> 3) & 1ULL);
    bool hs_en = v_mode || (priv == 0) || ((priv == 1) && ((mstatus >> 1) & 1ULL));
    bool vs_en = v_mode && ((priv == 0) || ((vsstatus >> 1) & 1ULL));

    static const uint64_t m_order[6]  = {11, 3, 7, 9, 1, 5};
    static const uint64_t hs_order[7] = {9, 1, 5, 12, 10, 2, 6};
    static const uint64_t vs_order[3] = {10, 2, 6};

    if (m_en && m_pend) {
      for (uint64_t c : m_order) if ((m_pend >> c) & 1ULL) { irq_cause = c; return true; }
    }
    if (hs_en && hs_pend) {
      for (uint64_t c : hs_order) if ((hs_pend >> c) & 1ULL) { irq_cause = c; return true; }
    }
    if (vs_en && vs_pend) {
      for (uint64_t c : vs_order) if ((vs_pend >> c) & 1ULL) { irq_cause = c; return true; }
    }
    return false;
  }

  Rv64Step step() {
    Rv64Step st{};
    st.pc_rdata = pc;
    st.mode     = priv;
    st.v_mode   = v_mode;
    mcycle++;
    clint_mtime++;

    uint64_t irq_c = 0;
    if (check_pending_irq(irq_c)) {
      take_trap(st, irq_c, 0, true);
      return st;
    }

    uint64_t pa_lo = 0, fc = 0, fgpa = 0;
    if (!translate_addr(pc, ACCESS_FETCH, false, false, pa_lo, fc, fgpa)) {
      take_trap(st, fc, pc, false, fgpa);
      return st;
    }
    uint64_t lo16 = 0, hi16 = 0;
    if (!read_phys_mem(pa_lo, lo16, 2)) {
      take_trap(st, 1, pc);
      return st;
    }
    bool is_rvc = ((lo16 & 3ULL) != 3ULL);
    uint32_t raw_inst = (uint32_t)lo16;
    uint32_t inst = 0;
    if (!is_rvc) {
      uint64_t pa_hi = pa_lo + 2ULL;
      if ((pc & 0xFFFULL) == 0xFFEULL) {
        if (!translate_addr(pc + 2ULL, ACCESS_FETCH, false, false, pa_hi, fc, fgpa)) {
          take_trap(st, fc, pc + 2ULL, false, fgpa);
          return st;
        }
      }
      if (!read_phys_mem(pa_hi, hi16, 2)) {
        take_trap(st, 1, pc + 2ULL);
        return st;
      }
      raw_inst = (uint32_t)(lo16 | (hi16 << 16));
      inst     = raw_inst;
    } else {
      if (!decomp_rvc64((uint16_t)lo16, inst)) {
        st.insn = raw_inst;
        take_trap(st, 2, raw_inst);
        return st;
      }
    }
    st.insn = raw_inst;

    uint32_t opc = inst & 0x7fu;
    uint32_t rd  = (inst >> 7) & 31u;
    uint32_t f3  = (inst >> 12) & 7u;
    uint32_t rs1 = (inst >> 15) & 31u;
    uint32_t rs2 = (inst >> 20) & 31u;
    uint32_t f7  = (inst >> 25) & 0x7fu;

    int64_t imm_i = (int64_t)(int32_t)inst >> 20;
    int64_t imm_s = (int64_t)((int32_t)(inst & 0xfe000000u) >> 20) | (int64_t)((inst >> 7) & 31u);
    int64_t imm_b = (int64_t)((int32_t)(inst & 0x80000000u) >> 19) |
                    (((inst >> 7) & 1u) << 11) | (((inst >> 25) & 0x3fu) << 5) | (((inst >> 8) & 0xfu) << 1);
    int64_t imm_u = (int64_t)(int32_t)(inst & 0xfffff000u);
    int64_t imm_j = (int64_t)((int32_t)(inst & 0x80000000u) >> 11) |
                    (inst & 0xff000u) | (((inst >> 20) & 1u) << 11) | (((inst >> 21) & 0x3ffu) << 1);

    uint64_t s1 = x[rs1], s2 = x[rs2];
    uint64_t next_pc = pc + (is_rvc ? 2ULL : 4ULL);
    bool wr_rd = false;
    bool wr_fp = false;
    uint64_t rd_val = 0;
    uint8_t step_fflags = 0;
    bool step_fflags_en = false;
    bool illegal = false;
    bool virt_insn = false;

    auto set_rd = [&](uint64_t v) { wr_rd = (rd != 0); rd_val = v; };
    auto set_fd = [&](uint64_t v) { wr_fp = true; rd_val = v; };
    bool fp_off_m  = (((mstatus >> 13) & 3ULL) == 0ULL);
    bool fp_off_vs = v_mode && (((vsstatus >> 13) & 3ULL) == 0ULL);
    auto resolve_rm = [&](uint32_t rm_f, uint8_t& eff) -> bool {
      if (rm_f <= 4u) { eff = (uint8_t)rm_f; return true; }
      if (rm_f == 7u) {
        uint8_t d = (fcsr >> 5) & 7u;
        if (d <= 4u) { eff = d; return true; }
      }
      return false;
    };

    switch (opc) {
      case 0x37: set_rd((uint64_t)imm_u); break; // LUI
      case 0x17: set_rd(pc + (uint64_t)imm_u); break; // AUIPC
      case 0x6F: set_rd(next_pc); next_pc = pc + (uint64_t)imm_j; break; // JAL
      case 0x67:
        if (f3 != 0) illegal = true;
        else { set_rd(next_pc); next_pc = (s1 + (uint64_t)imm_i) & ~1ULL; }
        break;
      case 0x63: {
        bool tk = false;
        switch (f3) {
          case 0: tk = (s1 == s2); break;
          case 1: tk = (s1 != s2); break;
          case 4: tk = ((int64_t)s1 < (int64_t)s2); break;
          case 5: tk = ((int64_t)s1 >= (int64_t)s2); break;
          case 6: tk = (s1 < s2); break;
          case 7: tk = (s1 >= s2); break;
          default: illegal = true; break;
        }
        if (!illegal && tk) next_pc = pc + (uint64_t)imm_b;
        break;
      }
      case 0x03: { // LOAD
        uint64_t va = s1 + (uint64_t)imm_i;
        if (f3 == 7) { illegal = true; break; }
        int sz = 1 << (f3 & 3u);
        bool gva = is_data_guest_va();
        if ((va & (uint64_t)(sz - 1)) != 0) {
          take_trap(st, 4, va, false, 0ULL, gva);
          return st;
        }
        uint64_t pa = 0, fc_l = 0, fgpa_l = 0;
        if (!translate_addr(va, ACCESS_LOAD, false, false, pa, fc_l, fgpa_l)) {
          take_trap(st, fc_l, va, false, fgpa_l, gva);
          return st;
        }
        uint64_t v = 0;
        bool mmio_vol = false;
        if (!read_mem(pa, v, sz, &mmio_vol)) { take_trap(st, 5, va, false, 0ULL, gva); return st; }
        if (mmio_vol) st.csr_volatile = true;
        switch (f3) {
          case 0: set_rd((uint64_t)(int64_t)(int8_t)v); break;
          case 1: set_rd((uint64_t)(int64_t)(int16_t)v); break;
          case 2: set_rd(sext32((uint32_t)v)); break;
          case 3: set_rd(v); break;
          case 4: set_rd(v & 0xFFULL); break;
          case 5: set_rd(v & 0xFFFFULL); break;
          case 6: set_rd(v & 0xFFFFFFFFULL); break;
        }
        break;
      }
      case 0x23: { // STORE
        uint64_t va = s1 + (uint64_t)imm_s;
        if (f3 > 3) { illegal = true; break; }
        int sz = 1 << f3;
        bool gva = is_data_guest_va();
        if ((va & (uint64_t)(sz - 1)) != 0) { take_trap(st, 6, va, false, 0ULL, gva); return st; }
        uint64_t pa = 0, fc_s = 0, fgpa_s = 0;
        if (!translate_addr(va, ACCESS_STORE, false, false, pa, fc_s, fgpa_s)) {
          take_trap(st, fc_s, va, false, fgpa_s, gva);
          return st;
        }
        lr_valid = false;
        if (!write_mem(pa, s2, sz)) { take_trap(st, 7, va, false, 0ULL, gva); return st; }
        break;
      }
      case 0x13: { // OP-IMM + B/K unary/imm
        uint32_t sh = (inst >> 20) & 63u;
        uint32_t i12 = (inst >> 20) & 0xfffu;
        switch (f3) {
          case 0: set_rd(s1 + (uint64_t)imm_i); break;
          case 2: set_rd((int64_t)s1 < imm_i ? 1ULL : 0ULL); break;
          case 3: set_rd(s1 < (uint64_t)imm_i ? 1ULL : 0ULL); break;
          case 4: set_rd(s1 ^ (uint64_t)imm_i); break;
          case 6: set_rd(s1 | (uint64_t)imm_i); break;
          case 7: set_rd(s1 & (uint64_t)imm_i); break;
          case 1:
            if ((inst >> 26) == 0x00u) set_rd(s1 << sh);
            else if ((inst >> 26) == 0x0Au) set_rd(s1 | (1ULL << sh));
            else if ((inst >> 26) == 0x12u) set_rd(s1 & ~(1ULL << sh));
            else if ((inst >> 26) == 0x1Au) set_rd(s1 ^ (1ULL << sh));
            else if (i12 == 0x600u) set_rd(s1 ? (uint64_t)__builtin_clzll(s1) : 64ULL);
            else if (i12 == 0x601u) set_rd(s1 ? (uint64_t)__builtin_ctzll(s1) : 64ULL);
            else if (i12 == 0x602u) set_rd((uint64_t)__builtin_popcountll(s1));
            else if (i12 == 0x604u) set_rd((uint64_t)(int64_t)(int8_t)s1);
            else if (i12 == 0x605u) set_rd((uint64_t)(int64_t)(int16_t)s1);
            else if ((i12 & 0xFF0u) == 0x310u && (i12 & 0xFu) <= 10u) {
              static const uint8_t rc[10] = {1,2,4,8,16,32,64,128,0x1b,0x36};
              uint32_t rnum = i12 & 0xFu;
              uint32_t w = (uint32_t)(s1 >> 32);
              if (rnum != 10u) w = ror32(w, 8);
              uint32_t sb = aes_sbox(w&0xff)|((uint32_t)aes_sbox((w>>8)&0xff)<<8)|
                            ((uint32_t)aes_sbox((w>>16)&0xff)<<16)|((uint32_t)aes_sbox(w>>24)<<24);
              if (rnum != 10u) sb ^= rc[rnum];
              set_rd(((uint64_t)sb << 32) | sb);
            } else if (i12 == 0x300u) {
              set_rd(((uint64_t)aes_invmixcol((uint32_t)(s1>>32))<<32) | aes_invmixcol((uint32_t)s1));
            } else if (i12 == 0x100u) { uint32_t w=s1; set_rd(sext32(ror32(w,2)^ror32(w,13)^ror32(w,22))); }
            else if (i12 == 0x101u) { uint32_t w=s1; set_rd(sext32(ror32(w,6)^ror32(w,11)^ror32(w,25))); }
            else if (i12 == 0x102u) { uint32_t w=s1; set_rd(sext32(ror32(w,7)^ror32(w,18)^(w>>3))); }
            else if (i12 == 0x103u) { uint32_t w=s1; set_rd(sext32(ror32(w,17)^ror32(w,19)^(w>>10))); }
            else if (i12 == 0x104u) set_rd(ror64(s1,28)^ror64(s1,34)^ror64(s1,39));
            else if (i12 == 0x105u) set_rd(ror64(s1,14)^ror64(s1,18)^ror64(s1,41));
            else if (i12 == 0x106u) set_rd(ror64(s1,1)^ror64(s1,8)^(s1>>7));
            else if (i12 == 0x107u) set_rd(ror64(s1,19)^ror64(s1,61)^(s1>>6));
            else if (i12 == 0x108u) { uint32_t w=s1; set_rd(sext32(w^rol32(w,9)^rol32(w,17))); }
            else if (i12 == 0x109u) { uint32_t w=s1; set_rd(sext32(w^rol32(w,15)^rol32(w,23))); }
            else illegal = true;
            break;
          case 5:
            if ((inst >> 26) == 0x00u) set_rd(s1 >> sh);
            else if ((inst >> 26) == 0x10u) set_rd((uint64_t)((int64_t)s1 >> sh));
            else if ((inst >> 26) == 0x18u) set_rd(ror64(s1, sh));
            else if ((inst >> 26) == 0x12u) set_rd((s1 >> sh) & 1ULL);
            else if (i12 == 0x287u) {
              uint64_t r = 0;
              for (int b = 0; b < 8; b++) if ((s1 >> (8*b)) & 0xFFu) r |= (0xFFULL << (8*b));
              set_rd(r);
            } else if (i12 == 0x6B8u) {
              set_rd(__builtin_bswap64(s1));
            } else if (i12 == 0x687u) {
              uint64_t r = 0;
              for (int b = 0; b < 8; b++) {
                uint8_t v = (s1 >> (8*b)) & 0xFFu, rv = 0;
                for (int k = 0; k < 8; k++) if (v & (1u<<k)) rv |= (1u<<(7-k));
                r |= ((uint64_t)rv << (8*b));
              }
              set_rd(r);
            } else illegal = true;
            break;
        }
        break;
      }
      case 0x1B: { // OP-IMM-32
        uint32_t sh5 = (inst >> 20) & 31u;
        uint32_t sh6 = (inst >> 20) & 63u;
        uint32_t i12 = (inst >> 20) & 0xfffu;
        if (f3 == 0) set_rd(sext32((uint32_t)s1 + (uint32_t)imm_i));
        else if (f3 == 1) {
          if (f7 == 0x00u) set_rd(sext32((uint32_t)s1 << sh5));
          else if ((inst >> 26) == 0x02u) set_rd(((uint64_t)(uint32_t)s1) << sh6);
          else if (i12 == 0x600u) set_rd((uint32_t)s1 ? (uint64_t)__builtin_clz((uint32_t)s1) : 32ULL);
          else if (i12 == 0x601u) set_rd((uint32_t)s1 ? (uint64_t)__builtin_ctz((uint32_t)s1) : 32ULL);
          else if (i12 == 0x602u) set_rd((uint64_t)__builtin_popcount((uint32_t)s1));
          else illegal = true;
        } else if (f3 == 5) {
          if (f7 == 0x00u) set_rd(sext32((uint32_t)s1 >> sh5));
          else if (f7 == 0x20u) set_rd(sext32((uint32_t)((int32_t)s1 >> sh5)));
          else if (f7 == 0x30u) set_rd(sext32(ror32((uint32_t)s1, sh5)));
          else illegal = true;
        } else illegal = true;
        break;
      }
      case 0x33: { // OP (RV64I + M + B + K)
        if (f7 == 0x00u) {
          switch (f3) {
            case 0: set_rd(s1 + s2); break;
            case 1: set_rd(s1 << (s2 & 63u)); break;
            case 2: set_rd((int64_t)s1 < (int64_t)s2 ? 1ULL : 0ULL); break;
            case 3: set_rd(s1 < s2 ? 1ULL : 0ULL); break;
            case 4: set_rd(s1 ^ s2); break;
            case 5: set_rd(s1 >> (s2 & 63u)); break;
            case 6: set_rd(s1 | s2); break;
            case 7: set_rd(s1 & s2); break;
          }
        } else if (f7 == 0x20u) {
          switch (f3) {
            case 0: set_rd(s1 - s2); break;
            case 5: set_rd((uint64_t)((int64_t)s1 >> (s2 & 63u))); break;
            case 4: set_rd(~(s1 ^ s2)); break;
            case 6: set_rd(s1 | ~s2); break;
            case 7: set_rd(s1 & ~s2); break;
            default: illegal = true; break;
          }
        } else if (f7 == 0x01u) { // RV64M
          switch (f3) {
            case 0: set_rd(s1 * s2); break;
            case 1: set_rd((uint64_t)(((__int128)(int64_t)s1 * (__int128)(int64_t)s2) >> 64)); break;
            case 2: set_rd((uint64_t)(((__int128)(int64_t)s1 * (unsigned __int128)s2) >> 64)); break;
            case 3: set_rd((uint64_t)(((unsigned __int128)s1 * (unsigned __int128)s2) >> 64)); break;
            case 4:
              if (s2 == 0) set_rd(~0ULL);
              else if (s1 == (1ULL<<63) && s2 == ~0ULL) set_rd(s1);
              else set_rd((uint64_t)((int64_t)s1 / (int64_t)s2));
              break;
            case 5: set_rd(s2 == 0 ? ~0ULL : (s1 / s2)); break;
            case 6:
              if (s2 == 0) set_rd(s1);
              else if (s1 == (1ULL<<63) && s2 == ~0ULL) set_rd(0);
              else set_rd((uint64_t)((int64_t)s1 % (int64_t)s2));
              break;
            case 7: set_rd(s2 == 0 ? s1 : (s1 % s2)); break;
          }
        } else if (f7 == 0x07u) { // Zicond (Conditional Zero Operations)
          if (f3 == 5)      set_rd((s2 == 0ULL) ? 0ULL : s1); // czero.eqz
          else if (f3 == 7) set_rd((s2 != 0ULL) ? 0ULL : s1); // czero.nez
          else              illegal = true;
        } else if (f7 == 0x05u) {
          unsigned __int128 p = 0;
          for (int i = 0; i < 64; i++) if ((s2 >> i) & 1ULL) p ^= ((unsigned __int128)s1 << i);
          switch (f3) {
            case 1: set_rd((uint64_t)p); break;
            case 2: set_rd((uint64_t)(p >> 63)); break;
            case 3: set_rd((uint64_t)(p >> 64)); break;
            case 4: set_rd((int64_t)s1 <= (int64_t)s2 ? s1 : s2); break;
            case 5: set_rd(s1 <= s2 ? s1 : s2); break;
            case 6: set_rd((int64_t)s1 >= (int64_t)s2 ? s1 : s2); break;
            case 7: set_rd(s1 >= s2 ? s1 : s2); break;
            default: illegal = true; break;
          }
        } else if (f7 == 0x10u) {
          if      (f3 == 2) set_rd((s1 << 1) + s2);
          else if (f3 == 4) set_rd((s1 << 2) + s2);
          else if (f3 == 6) set_rd((s1 << 3) + s2);
          else illegal = true;
        } else if (f7 == 0x30u) {
          if      (f3 == 1) set_rd(rol64(s1, s2 & 63u));
          else if (f3 == 5) set_rd(ror64(s1, s2 & 63u));
          else illegal = true;
        } else if (f7 == 0x14u && f3 == 1) set_rd(s1 | (1ULL << (s2 & 63u)));
        else if (f7 == 0x24u && f3 == 1) set_rd(s1 & ~(1ULL << (s2 & 63u)));
        else if (f7 == 0x24u && f3 == 5) set_rd((s1 >> (s2 & 63u)) & 1ULL);
        else if (f7 == 0x34u && f3 == 1) set_rd(s1 ^ (1ULL << (s2 & 63u)));
        else if (f7 == 0x04u && f3 == 4) set_rd((s1 & 0xFFFFFFFFULL) | ((s2 & 0xFFFFFFFFULL) << 32));
        else if (f7 == 0x04u && f3 == 7) set_rd((s1 & 0xFFULL) | ((s2 & 0xFFULL) << 8));
        else if (f7 == 0x14u && f3 == 2) {
          uint64_t r = 0;
          for (int i = 0; i < 16; i++) r |= (((s1 >> (4 * ((s2 >> (4*i)) & 0xFu))) & 0xFULL) << (4*i));
          set_rd(r);
        } else if (f7 == 0x14u && f3 == 4) {
          uint64_t r = 0;
          for (int i = 0; i < 8; i++) {
            uint8_t idx = (s2 >> (8*i)) & 0xFFu;
            if (idx < 8) r |= (((s1 >> (8*idx)) & 0xFFULL) << (8*i));
          }
          set_rd(r);
        } else if (f3 == 0 && (f7 == 0x19u || f7 == 0x1Bu || f7 == 0x1Du || f7 == 0x1Fu)) {
          uint8_t b[16];
          for (int i = 0; i < 8; i++) { b[i] = (s1 >> (8*i)) & 0xFFu; b[i+8] = (s2 >> (8*i)) & 0xFFu; }
          if (f7 == 0x19u || f7 == 0x1Bu) {
            uint32_t c0 = aes_sbox(b[0])|((uint32_t)aes_sbox(b[5])<<8)|((uint32_t)aes_sbox(b[10])<<16)|((uint32_t)aes_sbox(b[15])<<24);
            uint32_t c1 = aes_sbox(b[4])|((uint32_t)aes_sbox(b[9])<<8)|((uint32_t)aes_sbox(b[14])<<16)|((uint32_t)aes_sbox(b[3])<<24);
            if (f7 == 0x1Bu) { c0 = aes_mixcol(c0); c1 = aes_mixcol(c1); }
            set_rd(((uint64_t)c1 << 32) | c0);
          } else {
            uint32_t c0 = aes_invsbox(b[0])|((uint32_t)aes_invsbox(b[13])<<8)|((uint32_t)aes_invsbox(b[10])<<16)|((uint32_t)aes_invsbox(b[7])<<24);
            uint32_t c1 = aes_invsbox(b[4])|((uint32_t)aes_invsbox(b[1])<<8)|((uint32_t)aes_invsbox(b[14])<<16)|((uint32_t)aes_invsbox(b[11])<<24);
            if (f7 == 0x1Fu) { c0 = aes_invmixcol(c0); c1 = aes_invmixcol(c1); }
            set_rd(((uint64_t)c1 << 32) | c0);
          }
        } else if (f3 == 0 && f7 == 0x3Fu) {
          uint32_t w0 = (uint32_t)(s1 >> 32) ^ (uint32_t)s2;
          uint32_t w1 = w0 ^ (uint32_t)(s2 >> 32);
          set_rd(((uint64_t)w1 << 32) | w0);
        } else if (f3 == 0 && ((f7 & 0x1Fu) == 0x18u || (f7 & 0x1Fu) == 0x1Au)) {
          uint32_t bs = (f7 >> 5) & 3u;
          uint32_t sb = sm4_sbox((uint8_t)((s2 >> (8 * bs)) & 0xFFu));
          uint32_t l  = ((f7 & 0x1Fu) == 0x18u)
                        ? (sb ^ rol32(sb,2) ^ rol32(sb,10) ^ rol32(sb,18) ^ rol32(sb,24))
                        : (sb ^ rol32(sb,13) ^ rol32(sb,23));
          set_rd(sext32(rol32(l, 8 * bs) ^ (uint32_t)s1));
        } else illegal = true;
        break;
      }
      case 0x3B: { // OP-32
        uint32_t u1 = (uint32_t)s1, u2 = (uint32_t)s2;
        if (f7 == 0x00u) {
          if      (f3 == 0) set_rd(sext32(u1 + u2));
          else if (f3 == 1) set_rd(sext32(u1 << (u2 & 31u)));
          else if (f3 == 5) set_rd(sext32(u1 >> (u2 & 31u)));
          else illegal = true;
        } else if (f7 == 0x20u) {
          if      (f3 == 0) set_rd(sext32(u1 - u2));
          else if (f3 == 5) set_rd(sext32((uint32_t)((int32_t)u1 >> (u2 & 31u))));
          else illegal = true;
        } else if (f7 == 0x01u) {
          switch (f3) {
            case 0: set_rd(sext32(u1 * u2)); break;
            case 4:
              if (u2 == 0) set_rd(~0ULL);
              else if (u1 == 0x80000000u && u2 == 0xFFFFFFFFu) set_rd(sext32(u1));
              else set_rd(sext32((uint32_t)((int32_t)u1 / (int32_t)u2)));
              break;
            case 5: set_rd(u2 == 0 ? ~0ULL : sext32(u1 / u2)); break;
            case 6:
              if (u2 == 0) set_rd(sext32(u1));
              else if (u1 == 0x80000000u && u2 == 0xFFFFFFFFu) set_rd(0);
              else set_rd(sext32((uint32_t)((int32_t)u1 % (int32_t)u2)));
              break;
            case 7: set_rd(u2 == 0 ? sext32(u1) : sext32(u1 % u2)); break;
            default: illegal = true; break;
          }
        } else if (f7 == 0x04u && f3 == 0) set_rd((uint64_t)u1 + s2);
        else if (f7 == 0x10u && f3 == 2) set_rd(((uint64_t)u1 << 1) + s2);
        else if (f7 == 0x10u && f3 == 4) set_rd(((uint64_t)u1 << 2) + s2);
        else if (f7 == 0x10u && f3 == 6) set_rd(((uint64_t)u1 << 3) + s2);
        else if (f7 == 0x04u && f3 == 4) {
          if (rs2 == 0) set_rd(s1 & 0xFFFFULL); // zext.h
          else set_rd(sext32((u1 & 0xFFFFu) | ((u2 & 0xFFFFu) << 16))); // packw
        } else if (f7 == 0x30u && f3 == 1) set_rd(sext32(rol32(u1, u2 & 31u)));
        else if (f7 == 0x30u && f3 == 5) set_rd(sext32(ror32(u1, u2 & 31u)));
        else illegal = true;
        break;
      }
      case 0x2F: { // RV64A
        if (f3 != 2 && f3 != 3) { illegal = true; break; }
        bool w32 = (f3 == 2);
        int sz = w32 ? 4 : 8;
        uint32_t f5 = inst >> 27;
        if (f5 == 2 && rs2 != 0) { illegal = true; break; }
        if (f5 != 2 && f5 != 3 && f5 != 0x00 && f5 != 0x01 && f5 != 0x04 &&
            f5 != 0x08 && f5 != 0x0C && f5 != 0x10 && f5 != 0x14 && f5 != 0x18 && f5 != 0x1C) {
          illegal = true; break;
        }
        bool gva = is_data_guest_va();
        if ((s1 & (uint64_t)(sz - 1)) != 0) {
          take_trap(st, (f5 == 2) ? 4 : 6, s1, false, 0ULL, gva); return st;
        }
        uint64_t pa = 0, fc_a = 0, fgpa_a = 0;
        if (!translate_addr(s1, (f5 == 2) ? ACCESS_LOAD : ACCESS_STORE, false, false, pa, fc_a, fgpa_a)) {
          take_trap(st, fc_a, s1, false, fgpa_a, gva); return st;
        }
        if (f5 == 2) { // LR
          uint64_t v = 0;
          bool mmio_vol = false;
          if (!read_mem(pa, v, sz, &mmio_vol)) { take_trap(st, 5, s1, false, 0ULL, gva); return st; }
          if (mmio_vol) st.csr_volatile = true;
          lr_valid = true; lr_addr = pa;
          set_rd(w32 ? sext32((uint32_t)v) : v);
        } else if (f5 == 3) { // SC
          if (lr_valid && lr_addr == pa) {
            lr_valid = false;
            if (!write_mem(pa, s2, sz)) { take_trap(st, 7, s1, false, 0ULL, gva); return st; }
            set_rd(0);
          } else {
            lr_valid = false;
            set_rd(1);
          }
        } else {
          uint64_t oldv = 0;
          bool mmio_vol = false;
          if (!read_mem(pa, oldv, sz, &mmio_vol)) { take_trap(st, 7, s1, false, 0ULL, gva); return st; }
          if (mmio_vol) st.csr_volatile = true;
          uint64_t a = w32 ? sext32((uint32_t)oldv) : oldv;
          uint64_t b = w32 ? sext32((uint32_t)s2)   : s2;
          uint64_t nw = b;
          switch (f5) {
            case 0x01: nw = b; break;
            case 0x00: nw = a + b; break;
            case 0x04: nw = a ^ b; break;
            case 0x0C: nw = a & b; break;
            case 0x08: nw = a | b; break;
            case 0x10: nw = ((int64_t)a < (int64_t)b) ? a : b; break;
            case 0x14: nw = ((int64_t)a > (int64_t)b) ? a : b; break;
            case 0x18: nw = (w32 ? ((uint32_t)oldv < (uint32_t)s2) : (oldv < s2)) ? a : b; break;
            case 0x1C: nw = (w32 ? ((uint32_t)oldv > (uint32_t)s2) : (oldv > s2)) ? a : b; break;
            default: illegal = true; break;
          }
          if (!illegal) {
            lr_valid = false;
            if (!write_mem(pa, nw, sz)) { take_trap(st, 7, s1, false, 0ULL, gva); return st; }
            set_rd(a);
          }
        }
        break;
      }
      case 0x0F: // FENCE / FENCE.I
        if (f3 != 0 && f3 != 1) illegal = true;
        break;
      case 0x73: { // SYSTEM (Priv v1.12 + H v1.0)
        if (f3 == 0) {
          if (inst == 0x00000073u) { // ECALL
            uint64_t c = (priv == 3) ? 11ULL : ((priv == 1) ? (v_mode ? 10ULL : 9ULL) : 8ULL);
            take_trap(st, c, 0); return st;
          } else if (inst == 0x00100073u) { // EBREAK
            take_trap(st, 3, 0); return st;
          } else if (inst == 0x30200073u) { // MRET
            if (priv != 3) { illegal = true; break; }
            uint8_t mpp = (mstatus >> 11) & 3u;
            if (mpp == 2) mpp = 0;
            bool mpv = ((mstatus >> 39) & 1ULL) != 0;
            uint64_t mpie = (mstatus >> 7) & 1ULL;
            mstatus = (mstatus & ~0x0000008000001888ULL) | (mpie << 3) | (1ULL << 7);
            if (mpp != 3) {
              mstatus &= ~(1ULL << 17);
              v_mode = mpv;
            } else {
              v_mode = false;
            }
            priv = mpp; next_pc = mepc;
          } else if (inst == 0x10200073u) { // SRET
            if (v_mode) {
              if (priv == 0 || ((hstatus >> 22) & 1ULL)) { virt_insn = true; break; }
              uint8_t spp = (vsstatus >> 8) & 1u;
              uint64_t spie = (vsstatus >> 5) & 1ULL;
              vsstatus = (vsstatus & ~0x122ULL) | (spie << 1) | (1ULL << 5);
              priv = spp; next_pc = vsepc; // stays v_mode = true
            } else {
              if (priv == 0 || (priv == 1 && ((mstatus >> 22) & 1ULL))) { illegal = true; break; }
              uint8_t spp = (mstatus >> 8) & 1u;
              uint64_t spie = (mstatus >> 5) & 1ULL;
              bool spv = ((hstatus >> 7) & 1ULL) != 0;
              mstatus = (mstatus & ~0x20122ULL) | (spie << 1) | (1ULL << 5);
              hstatus &= ~(1ULL << 7); // clear hstatus.SPV
              v_mode = spv;
              priv = spp; next_pc = sepc;
            }
          } else if (inst == 0x10500073u) { // WFI
            if (v_mode) {
              if ((mstatus >> 21) & 1ULL) illegal = true;
              else if (((hstatus >> 21) & 1ULL) || priv == 0) virt_insn = true;
            } else {
              if (priv != 3 && ((mstatus >> 21) & 1ULL)) illegal = true;
            }
          } else if (f7 == 0x09u && rd == 0) { // SFENCE.VMA
            if (v_mode) {
              if (priv == 0 || ((hstatus >> 20) & 1ULL)) virt_insn = true;
            } else {
              if (priv == 0 || (priv == 1 && ((mstatus >> 20) & 1ULL))) illegal = true;
            }
          } else if (f7 == 0x11u && rd == 0) { // HFENCE.VVMA
            if (v_mode) virt_insn = true;
            else if (priv == 0) illegal = true;
          } else if (f7 == 0x31u && rd == 0) { // HFENCE.GVMA
            if (v_mode) virt_insn = true;
            else if (priv == 0 || (priv == 1 && ((mstatus >> 20) & 1ULL))) illegal = true;
          } else illegal = true;
        } else if (f3 == 4) { // Hypervisor Virtual-Machine Load/Store (HLV/HLVX/HSV)
          uint32_t imm12 = (inst >> 20) & 0xFFFu;
          bool is_hlv = false, is_hsv = false, is_hlvx = false, is_signed = false;
          int sz = 0;
          switch (imm12) {
            case 0x600u: is_hlv = true; sz = 1; is_signed = true;  break; // HLV.B
            case 0x601u: is_hlv = true; sz = 1; is_signed = false; break; // HLV.BU
            case 0x640u: is_hlv = true; sz = 2; is_signed = true;  break; // HLV.H
            case 0x641u: is_hlv = true; sz = 2; is_signed = false; break; // HLV.HU
            case 0x643u: is_hlv = true; is_hlvx = true; sz = 2; is_signed = false; break; // HLVX.HU
            case 0x680u: is_hlv = true; sz = 4; is_signed = true;  break; // HLV.W
            case 0x681u: is_hlv = true; sz = 4; is_signed = false; break; // HLV.WU
            case 0x683u: is_hlv = true; is_hlvx = true; sz = 4; is_signed = false; break; // HLVX.WU
            case 0x6C0u: is_hlv = true; sz = 8; is_signed = false; break; // HLV.D
            default:
              if (rd == 0) {
                if      (f7 == 0x31u) { is_hsv = true; sz = 1; } // HSV.B
                else if (f7 == 0x33u) { is_hsv = true; sz = 2; } // HSV.H
                else if (f7 == 0x35u) { is_hsv = true; sz = 4; } // HSV.W
                else if (f7 == 0x37u) { is_hsv = true; sz = 8; } // HSV.D
              }
              break;
          }
          if (!is_hlv && !is_hsv) { illegal = true; break; }
          if (v_mode) { virt_insn = true; break; }
          if (priv == 0 && !((hstatus >> 9) & 1ULL)) { illegal = true; break; }

          uint64_t va = s1;
          if ((va & (uint64_t)(sz - 1)) != 0) {
            take_trap(st, is_hsv ? 6ULL : 4ULL, va, false, 0ULL, true);
            return st;
          }
          uint64_t pa = 0, fc_h = 0, fgpa_h = 0;
          if (!translate_addr(va, is_hsv ? ACCESS_STORE : ACCESS_LOAD, true, is_hlvx, pa, fc_h, fgpa_h)) {
            take_trap(st, fc_h, va, false, fgpa_h, true);
            return st;
          }
          if (is_hlv) {
            uint64_t v = 0;
            bool mmio_vol = false;
            if (!read_mem(pa, v, sz, &mmio_vol)) {
              take_trap(st, 5ULL, va, false, 0ULL, true);
              return st;
            }
            if (mmio_vol) st.csr_volatile = true;
            if      (sz == 1) set_rd(is_signed ? (uint64_t)(int64_t)(int8_t)v  : (v & 0xFFULL));
            else if (sz == 2) set_rd(is_signed ? (uint64_t)(int64_t)(int16_t)v : (v & 0xFFFFULL));
            else if (sz == 4) set_rd(is_signed ? sext32((uint32_t)v)           : (v & 0xFFFFFFFFULL));
            else              set_rd(v);
          } else {
            lr_valid = false;
            if (!write_mem(pa, s2, sz)) {
              take_trap(st, 7ULL, va, false, 0ULL, true);
              return st;
            }
          }
        } else {
          uint64_t wval = (f3 & 4u) ? (uint64_t)rs1 : s1;
          uint64_t rval = 0;
          bool is_vol = false;
          uint64_t csr_exc = csr_exec(f3, (inst >> 20) & 0xfffu, wval, rs1 == 0, rval, is_vol);
          if (csr_exc == 2ULL) {
            illegal = true;
          } else if (csr_exc == 22ULL) {
            virt_insn = true;
          } else {
            st.csr_volatile = is_vol;
            set_rd(rval);
          }
        }
        break;
      }
      case 0x07: { // LOAD-FP (FLW / FLD) + Vector Loads (RVV 1.0)
        if (f3 != 2 && f3 != 3) {
          if (exec_rvv_mem(st, inst, false, s1, s2, illegal, virt_insn)) return st;
          break;
        }
        if (fp_off_m)  { illegal = true; break; }
        if (fp_off_vs) { virt_insn = true; break; }
        uint64_t va = s1 + (uint64_t)imm_i;
        int sz = (f3 == 2) ? 4 : 8;
        bool gva = is_data_guest_va();
        if ((va & (uint64_t)(sz - 1)) != 0) { take_trap(st, 4, va, false, 0ULL, gva); return st; }
        uint64_t pa = 0, fc_l = 0, fgpa_l = 0;
        if (!translate_addr(va, ACCESS_LOAD, false, false, pa, fc_l, fgpa_l)) {
          take_trap(st, fc_l, va, false, fgpa_l, gva); return st;
        }
        uint64_t v = 0;
        bool mmio_vol = false;
        if (!read_mem(pa, v, sz, &mmio_vol)) { take_trap(st, 5, va, false, 0ULL, gva); return st; }
        if (mmio_vol) st.csr_volatile = true;
        set_fd((f3 == 2) ? box_sp((uint32_t)v) : v);
        break;
      }
      case 0x27: { // STORE-FP (FSW / FSD) + Vector Stores (RVV 1.0)
        if (f3 != 2 && f3 != 3) {
          if (exec_rvv_mem(st, inst, true, s1, s2, illegal, virt_insn)) return st;
          break;
        }
        if (fp_off_m)  { illegal = true; break; }
        if (fp_off_vs) { virt_insn = true; break; }
        uint64_t va = s1 + (uint64_t)imm_s;
        int sz = (f3 == 2) ? 4 : 8;
        bool gva = is_data_guest_va();
        if ((va & (uint64_t)(sz - 1)) != 0) { take_trap(st, 6, va, false, 0ULL, gva); return st; }
        uint64_t pa = 0, fc_s = 0, fgpa_s = 0;
        if (!translate_addr(va, ACCESS_STORE, false, false, pa, fc_s, fgpa_s)) {
          take_trap(st, fc_s, va, false, fgpa_s, gva); return st;
        }
        lr_valid = false;
        if (!write_mem(pa, f[rs2], sz)) { take_trap(st, 7, va, false, 0ULL, gva); return st; }
        break;
      }
      case 0x43: case 0x47: case 0x4B: case 0x4F: { // FMADD / FMSUB / FNMSUB / FNMADD
        uint32_t fmt = (inst >> 25) & 3u;
        uint32_t rs3 = (inst >> 27) & 31u;
        uint8_t eff_rm = 0;
        if ((fmt != 0 && fmt != 1) || !resolve_rm(f3, eff_rm)) { illegal = true; break; }
        if (fp_off_m)  { illegal = true; break; }
        if (fp_off_vs) { virt_insn = true; break; }
        bool is_sp = (fmt == 0);
        bool neg_p = (opc == 0x4B || opc == 0x4F);
        bool neg_c = (opc == 0x47 || opc == 0x4F);
        uint64_t r1 = f[rs1], r2 = f[rs2], r3 = f[rs3];
        uint32_t sp1 = unbox_sp(r1), sp2 = unbox_sp(r2), sp3 = unbox_sp(r3);
        uint64_t res = 0; uint8_t flg = 0;
        eval_fp_rm(is_sp, eff_rm,
          [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
            std::fesetround(fe_rm);
            std::feclearexcept(FE_ALL_EXCEPT);
            if (is_sp) {
              uint32_t ua = sp1 ^ (neg_p ? 0x80000000U : 0U);
              uint32_t uc = sp3 ^ (neg_c ? 0x80000000U : 0U);
              bool a0 = ((sp1 & 0x7FFFFFFFU) == 0), b0 = ((sp2 & 0x7FFFFFFFU) == 0);
              bool ai = ((sp1 & 0x7FFFFFFFU) == 0x7F800000U), bi = ((sp2 & 0x7FFFFFFFU) == 0x7F800000U);
              volatile float r = std::fma(u32_to_f(ua), u32_to_f(sp2), u32_to_f(uc));
              o_r = canon_s(r);
              o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              if ((a0 && bi) || (ai && b0) || is_snan_s(sp1) || is_snan_s(sp2) || is_snan_s(sp3)) o_f |= FP_NV;
              if (is_nan_s(sp1) || is_nan_s(sp2) || is_nan_s(sp3)) {
                o_f = (is_snan_s(sp1) || is_snan_s(sp2) || is_snan_s(sp3) || (a0 && bi) || (ai && b0)) ? FP_NV : 0;
              }
            } else {
              uint64_t ua = r1 ^ (neg_p ? (1ULL << 63) : 0ULL);
              uint64_t uc = r3 ^ (neg_c ? (1ULL << 63) : 0ULL);
              bool a0 = ((r1 & 0x7FFFFFFFFFFFFFFFULL) == 0), b0 = ((r2 & 0x7FFFFFFFFFFFFFFFULL) == 0);
              bool ai = ((r1 & 0x7FFFFFFFFFFFFFFFULL) == 0x7FF0000000000000ULL);
              bool bi = ((r2 & 0x7FFFFFFFFFFFFFFFULL) == 0x7FF0000000000000ULL);
              volatile double r = std::fma(u64_to_d(ua), u64_to_d(r2), u64_to_d(uc));
              o_r = canon_d(r);
              o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              if ((a0 && bi) || (ai && b0) || is_snan_d(r1) || is_snan_d(r2) || is_snan_d(r3)) o_f |= FP_NV;
              if (is_nan_d(r1) || is_nan_d(r2) || is_nan_d(r3)) {
                o_f = (is_snan_d(r1) || is_snan_d(r2) || is_snan_d(r3) || (a0 && bi) || (ai && b0)) ? FP_NV : 0;
              }
            }
          },
          [&](long double mid) -> bool {
            if (is_sp) {
              double a = (double)u32_to_f(sp1 ^ (neg_p ? 0x80000000U : 0U));
              double b = (double)u32_to_f(sp2);
              double c = (double)u32_to_f(sp3 ^ (neg_c ? 0x80000000U : 0U));
              return ((long double)a * (long double)b + (long double)c) == mid;
            }
            return fma_exact_tie_d(u64_to_d(r1 ^ (neg_p ? (1ULL << 63) : 0ULL)),
                                   u64_to_d(r2),
                                   u64_to_d(r3 ^ (neg_c ? (1ULL << 63) : 0ULL)), mid);
          }, res, flg);
        set_fd(res);
        step_fflags = flg;
        step_fflags_en = true;
        break;
      }
      case 0x53: { // OP-FP (.S / .D)
        uint32_t fmt = f7 & 3u;
        uint32_t f5  = f7 >> 2;
        if (fmt != 0 && fmt != 1) { illegal = true; break; }
        if (fp_off_m)  { illegal = true; break; }
        if (fp_off_vs) { virt_insn = true; break; }
        bool is_sp = (fmt == 0);
        uint64_t r1 = f[rs1], r2 = f[rs2];
        uint32_t sp1 = unbox_sp(r1), sp2 = unbox_sp(r2);
        uint8_t eff_rm = 0;
        uint64_t res = 0; uint8_t flg = 0;

        switch (f5) {
          case 0x00: case 0x01: case 0x02: case 0x03: { // FADD / FSUB / FMUL / FDIV
            if (!resolve_rm(f3, eff_rm)) { illegal = true; break; }
            eval_fp_rm(is_sp, eff_rm,
              [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                std::fesetround(fe_rm);
                std::feclearexcept(FE_ALL_EXCEPT);
                if (is_sp) {
                  volatile float fa = u32_to_f(sp1), fb = u32_to_f(sp2), r = 0.0f;
                  if (f5 == 0) r = fa + fb;
                  else if (f5 == 1) r = fa - fb;
                  else if (f5 == 2) r = fa * fb;
                  else r = fa / fb;
                  o_r = canon_s(r);
                } else {
                  volatile double da = u64_to_d(r1), db = u64_to_d(r2), r = 0.0;
                  if (f5 == 0) r = da + db;
                  else if (f5 == 1) r = da - db;
                  else if (f5 == 2) r = da * db;
                  else r = da / db;
                  o_r = canon_d(r);
                }
                o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              },
              [&](long double mid) -> bool {
                long double la = is_sp ? (long double)u32_to_f(sp1) : (long double)u64_to_d(r1);
                long double lb = is_sp ? (long double)u32_to_f(sp2) : (long double)u64_to_d(r2);
                if (f5 == 0) return (la + lb) == mid;
                if (f5 == 1) return (la - lb) == mid;
                if (f5 == 2) return is_sp ? ((la * lb) == mid) : fma_exact_tie_d(u64_to_d(r1), u64_to_d(r2), 0.0, mid);
                // FDIV: a / b == mid <=> a == mid * b
                if (is_sp) return la == mid * lb;
                // Double exact tie check: mid has 54 bits, b has 53 bits; split mid = m_hi + m_lo
                double m_hi = (double)mid;
                double m_lo = (double)(mid - (long double)m_hi);
                return fma_exact_tie_d(m_hi, u64_to_d(r2), m_lo * u64_to_d(r2), la);
              }, res, flg);
            set_fd(res); step_fflags = flg; step_fflags_en = true;
            break;
          }
          case 0x0B: { // FSQRT
            if (rs2 != 0 || !resolve_rm(f3, eff_rm)) { illegal = true; break; }
            eval_fp_rm(is_sp, eff_rm,
              [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                std::fesetround(fe_rm);
                std::feclearexcept(FE_ALL_EXCEPT);
                if (is_sp) { volatile float  r = std::sqrt(u32_to_f(sp1)); o_r = canon_s(r); }
                else       { volatile double r = std::sqrt(u64_to_d(r1));  o_r = canon_d(r); }
                o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              },
              [&](long double) -> bool { return false; }, // IEEE-754 theorem: sqrt never hits an exact midpoint tie
              res, flg);
            set_fd(res); step_fflags = flg; step_fflags_en = true;
            break;
          }
          case 0x04: { // FSGNJ / FSGNJN / FSGNJX
            if (f3 > 2) { illegal = true; break; }
            if (is_sp) {
              uint32_t sb = (f3 == 0) ? (sp2 & 0x80000000U)
                          : (f3 == 1) ? (~sp2 & 0x80000000U)
                          : ((sp1 ^ sp2) & 0x80000000U);
              set_fd(box_sp((sp1 & 0x7FFFFFFFU) | sb));
            } else {
              uint64_t sb = (f3 == 0) ? (r2 & (1ULL << 63))
                          : (f3 == 1) ? (~r2 & (1ULL << 63))
                          : ((r1 ^ r2) & (1ULL << 63));
              set_fd((r1 & 0x7FFFFFFFFFFFFFFFULL) | sb);
            }
            break;
          }
          case 0x05: { // FMIN / FMAX
            if (f3 > 1) { illegal = true; break; }
            bool is_min = (f3 == 0);
            if (is_sp) {
              bool an = is_nan_s(sp1), bn = is_nan_s(sp2);
              if (is_snan_s(sp1) || is_snan_s(sp2)) flg = FP_NV;
              if (an && bn) res = box_sp(CANON_QNAN_S);
              else if (an)  res = box_sp(sp2);
              else if (bn)  res = box_sp(sp1);
              else if (((sp1 | sp2) & 0x7FFFFFFFU) == 0) {
                bool any_neg = ((sp1 | sp2) & 0x80000000U) != 0;
                bool all_neg = ((sp1 & sp2) & 0x80000000U) != 0;
                res = box_sp((is_min ? any_neg : all_neg) ? 0x80000000U : 0U);
              } else {
                float a = u32_to_f(sp1), b = u32_to_f(sp2);
                res = box_sp((is_min ? (a < b) : (a > b)) ? sp1 : sp2);
              }
            } else {
              bool an = is_nan_d(r1), bn = is_nan_d(r2);
              if (is_snan_d(r1) || is_snan_d(r2)) flg = FP_NV;
              if (an && bn) res = CANON_QNAN_D;
              else if (an)  res = r2;
              else if (bn)  res = r1;
              else if (((r1 | r2) & 0x7FFFFFFFFFFFFFFFULL) == 0) {
                bool any_neg = ((r1 | r2) >> 63) != 0;
                bool all_neg = ((r1 & r2) >> 63) != 0;
                res = (is_min ? any_neg : all_neg) ? (1ULL << 63) : 0ULL;
              } else {
                double a = u64_to_d(r1), b = u64_to_d(r2);
                res = (is_min ? (a < b) : (a > b)) ? r1 : r2;
              }
            }
            set_fd(res); step_fflags = flg; step_fflags_en = true;
            break;
          }
          case 0x08: { // FCVT.S.D (is_sp=1, rs2=1) / FCVT.D.S (is_sp=0, rs2=0)
            if (!resolve_rm(f3, eff_rm)) { illegal = true; break; }
            if (is_sp && rs2 == 1) {
              if (is_nan_d(r1)) {
                res = box_sp(CANON_QNAN_S);
                flg = is_snan_d(r1) ? FP_NV : 0;
              } else {
                eval_fp_rm(true, eff_rm,
                  [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                    std::fesetround(fe_rm);
                    std::feclearexcept(FE_ALL_EXCEPT);
                    volatile float f_out = (float)u64_to_d(r1);
                    o_r = canon_s(f_out);
                    o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
                  },
                  [&](long double mid) -> bool { return (long double)u64_to_d(r1) == mid; },
                  res, flg);
              }
              set_fd(res); step_fflags = flg; step_fflags_en = true;
            } else if (!is_sp && rs2 == 0) {
              if (is_nan_s(sp1)) {
                res = CANON_QNAN_D;
                flg = is_snan_s(sp1) ? FP_NV : 0;
              } else {
                std::fesetround(FE_TONEAREST);
                std::feclearexcept(FE_ALL_EXCEPT);
                volatile double d_out = (double)u32_to_f(sp1);
                res = canon_d(d_out);
                flg = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              }
              set_fd(res); step_fflags = flg; step_fflags_en = true;
            } else illegal = true;
            break;
          }
          case 0x14: { // FEQ / FLT / FLE (-> Int rd)
            if (f3 > 2) { illegal = true; break; }
            if (is_sp) {
              bool an = is_nan_s(sp1), bn = is_nan_s(sp2);
              if (f3 == 2) { // FEQ
                if (is_snan_s(sp1) || is_snan_s(sp2)) flg = FP_NV;
                res = (!an && !bn && u32_to_f(sp1) == u32_to_f(sp2)) ? 1ULL : 0ULL;
              } else {
                if (an || bn) flg = FP_NV;
                bool c = (f3 == 1) ? (u32_to_f(sp1) < u32_to_f(sp2)) : (u32_to_f(sp1) <= u32_to_f(sp2));
                res = (!an && !bn && c) ? 1ULL : 0ULL;
              }
            } else {
              bool an = is_nan_d(r1), bn = is_nan_d(r2);
              if (f3 == 2) { // FEQ
                if (is_snan_d(r1) || is_snan_d(r2)) flg = FP_NV;
                res = (!an && !bn && u64_to_d(r1) == u64_to_d(r2)) ? 1ULL : 0ULL;
              } else {
                if (an || bn) flg = FP_NV;
                bool c = (f3 == 1) ? (u64_to_d(r1) < u64_to_d(r2)) : (u64_to_d(r1) <= u64_to_d(r2));
                res = (!an && !bn && c) ? 1ULL : 0ULL;
              }
            }
            set_rd(res); step_fflags = flg; step_fflags_en = true;
            break;
          }
          case 0x18: { // FCVT.{W,WU,L,LU}.{S,D} (-> Int rd)
            if (rs2 > 3 || !resolve_rm(f3, eff_rm)) { illegal = true; break; }
            double v = is_sp ? (double)u32_to_f(sp1) : u64_to_d(r1);
            bool is_nan = is_sp ? is_nan_s(sp1) : is_nan_d(r1);
            bool is_64 = (rs2 >= 2);
            bool is_sg = ((rs2 & 1u) == 0);
            uint64_t max_u = is_64 ? (is_sg ? 0x7FFFFFFFFFFFFFFFULL : 0xFFFFFFFFFFFFFFFFULL)
                                   : (is_sg ? 0x7FFFFFFFULL : 0xFFFFFFFFULL);
            uint64_t min_u = is_64 ? (is_sg ? 0x8000000000000000ULL : 0ULL)
                                   : (is_sg ? 0xFFFFFFFF80000000ULL : 0ULL);
            if (is_nan) {
              flg = FP_NV;
              res = is_64 ? max_u : sext32((uint32_t)max_u);
            } else {
              double rv = 0.0;
              bool inexact = false;
              if (eff_rm == 4) {
                rv = std::round(v);
                inexact = (rv != v);
              } else {
                std::fesetround(rv_rm_to_fe(eff_rm));
                std::feclearexcept(FE_ALL_EXCEPT);
                volatile double tmp = std::rint(v);
                rv = tmp;
                inexact = (std::fetestexcept(FE_INEXACT) != 0);
                std::fesetround(FE_TONEAREST);
              }
              if (rs2 == 0) { // W
                if (rv < -2147483648.0)      { res = (uint64_t)(int64_t)INT32_MIN; flg = FP_NV; }
                else if (rv >= 2147483648.0) { res = (uint64_t)(int64_t)INT32_MAX; flg = FP_NV; }
                else { res = (uint64_t)(int64_t)(int32_t)rv; flg = inexact ? FP_NX : 0; }
              } else if (rs2 == 1) { // WU
                if (rv < 0.0)                { res = 0ULL; flg = FP_NV; }
                else if (rv >= 4294967296.0) { res = sext32(0xFFFFFFFFU); flg = FP_NV; }
                else { res = sext32((uint32_t)rv); flg = inexact ? FP_NX : 0; }
              } else if (rs2 == 2) { // L
                if (rv < -9223372036854775808.0)      { res = min_u; flg = FP_NV; }
                else if (rv >= 9223372036854775808.0) { res = max_u; flg = FP_NV; }
                else { res = (uint64_t)(int64_t)rv; flg = inexact ? FP_NX : 0; }
              } else { // LU
                if (rv < 0.0)                          { res = 0ULL; flg = FP_NV; }
                else if (rv >= 18446744073709551616.0) { res = max_u; flg = FP_NV; }
                else { res = (uint64_t)rv; flg = inexact ? FP_NX : 0; }
              }
            }
            set_rd(res); step_fflags = flg; step_fflags_en = true;
            break;
          }
          case 0x1A: { // FCVT.{S,D}.{W,WU,L,LU} (Int rs1 -> FP rd)
            if (rs2 > 3 || !resolve_rm(f3, eff_rm)) { illegal = true; break; }
            eval_fp_rm(is_sp, eff_rm,
              [&](int fe_rm, uint64_t& o_r, uint8_t& o_f) {
                std::fesetround(fe_rm);
                std::feclearexcept(FE_ALL_EXCEPT);
                if (is_sp) {
                  volatile float f_out = 0.0f;
                  if      (rs2 == 0) f_out = (float)(int32_t)(uint32_t)s1;
                  else if (rs2 == 1) f_out = (float)(uint32_t)s1;
                  else if (rs2 == 2) f_out = (float)(int64_t)s1;
                  else               f_out = (float)s1;
                  o_r = canon_s(f_out);
                } else {
                  volatile double d_out = 0.0;
                  if      (rs2 == 0) d_out = (double)(int32_t)(uint32_t)s1;
                  else if (rs2 == 1) d_out = (double)(uint32_t)s1;
                  else if (rs2 == 2) d_out = (double)(int64_t)s1;
                  else               d_out = (double)s1;
                  o_r = canon_d(d_out);
                }
                o_f = fenv_to_rv(std::fetestexcept(FE_ALL_EXCEPT));
              },
              [&](long double mid) -> bool {
                if (rs2 == 0) return (long double)(int32_t)(uint32_t)s1 == mid;
                if (rs2 == 1) return (long double)(uint32_t)s1 == mid;
                if (rs2 == 2) return (long double)(int64_t)s1 == mid;
                return (long double)s1 == mid;
              }, res, flg);
            set_fd(res); step_fflags = flg; step_fflags_en = true;
            break;
          }
          case 0x1C: { // FMV.X.{W,D} (f3=0) / FCLASS.{S,D} (f3=1)
            if (rs2 != 0 || (f3 != 0 && f3 != 1)) { illegal = true; break; }
            if (f3 == 0) {
              set_rd(is_sp ? sext32((uint32_t)r1) : r1);
            } else {
              uint64_t cls = 0;
              if (is_sp) {
                bool s = (sp1 >> 31) != 0;
                uint32_t e = (sp1 >> 23) & 0xFFU, fr = sp1 & 0x7FFFFFU;
                if (e == 0xFF && fr != 0) cls = (fr & 0x400000U) ? (1ULL << 9) : (1ULL << 8);
                else if (e == 0xFF)       cls = s ? (1ULL << 0) : (1ULL << 7);
                else if (e == 0 && fr==0) cls = s ? (1ULL << 3) : (1ULL << 4);
                else if (e == 0)          cls = s ? (1ULL << 2) : (1ULL << 5);
                else                      cls = s ? (1ULL << 1) : (1ULL << 6);
              } else {
                bool s = (r1 >> 63) != 0;
                uint64_t e = (r1 >> 52) & 0x7FFULL, fr = r1 & 0xFFFFFFFFFFFFFULL;
                if (e == 0x7FF && fr!=0)  cls = (fr & (1ULL << 51)) ? (1ULL << 9) : (1ULL << 8);
                else if (e == 0x7FF)      cls = s ? (1ULL << 0) : (1ULL << 7);
                else if (e == 0 && fr==0) cls = s ? (1ULL << 3) : (1ULL << 4);
                else if (e == 0)          cls = s ? (1ULL << 2) : (1ULL << 5);
                else                      cls = s ? (1ULL << 1) : (1ULL << 6);
              }
              set_rd(cls);
            }
            break;
          }
          case 0x1E: { // FMV.{W,D}.X (Int rs1 -> FP rd)
            if (rs2 != 0 || f3 != 0) { illegal = true; break; }
            set_fd(is_sp ? box_sp((uint32_t)s1) : s1);
            break;
          }
          default: illegal = true; break;
        }
        break;
      }
      case 0x57: { // OP-V (RVV 1.0 + Operator-Algebra vdot4)
        exec_rvv_opv(inst, s1, s2, illegal, virt_insn, wr_rd, wr_fp, rd_val, step_fflags, step_fflags_en);
        break;
      }
      default: illegal = true; break;
    }

    if (illegal || virt_insn) {
      take_trap(st, virt_insn ? 22ULL : 2ULL, raw_inst);
      return st;
    }

    if (wr_fp) {
      f[rd]       = rd_val;
      st.rd_dom   = 1;
      st.rd_addr  = (uint8_t)rd;
      st.rd_wdata = rd_val;
      mstatus    |= 0x6000ULL;
      if (v_mode) vsstatus |= 0x6000ULL;
    } else if (wr_rd) {
      x[rd]       = rd_val;
      st.rd_dom   = 0;
      st.rd_addr  = (uint8_t)rd;
      st.rd_wdata = rd_val;
    }
    if (step_fflags_en) {
      st.fflags = step_fflags;
      if (step_fflags != 0) {
        fcsr     = (uint8_t)((fcsr & 0xE0u) | ((fcsr | step_fflags) & 0x1Fu));
        mstatus |= 0x6000ULL;
        if (v_mode) vsstatus |= 0x6000ULL;
      }
    }
    x[0] = 0;
    pc   = next_pc;
    st.pc_wdata = next_pc;
    if (!(mcountinhibit & 4ULL)) minstret++;
    return st;
  }

#include "rv64_iss_rvv.hpp"
};

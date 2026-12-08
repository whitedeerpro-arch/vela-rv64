// SPDX-License-Identifier: MIT
// Vela-RV64 4-Wide OoO RV64IMACBK Lockstep RVFI Diff-Test Harness
// Drives vela_cpu_top with 128-bit I-Mem + 64-bit D-Mem, unpacks all 4 RVFI
// commit channels every cycle, and compares bit-for-bit against Rv64Iss.

#include "Vvela_cpu_top.h"
#include "verilated.h"
#include "../iss/rv64_iss.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

double sc_time_stamp() { return 0.0; }

// Unpack one 642-bit rvfi_pkt_t from Verilator WData (4 * 642 = 2568 bits)
// Layout in vela_defs.svh (MSB -> LSB):
//   valid(1), order(64), insn(32), trap(1), intr(1), mode(2), v_mode(1),
//   rs1_addr(5), rs2_addr(5), rs1_rdata(64), rs2_rdata(64),
//   rd_dom(2), rd_addr(5), rd_wdata(64), fflags(5),
//   pc_rdata(64), pc_wdata(64),
//   mem_addr(64), mem_rmask(8), mem_wmask(8), mem_rdata(64), mem_wdata(64)
// Total = 642 bits per lane!
static constexpr int RVFI_BITS = 642;

static inline uint64_t get_bits(const uint32_t* w, int bit_lo, int width) {
  uint64_t out = 0;
  for (int i = 0; i < width; i++) {
    int b = bit_lo + i;
    uint32_t bit = (w[b >> 5] >> (b & 31)) & 1u;
    out |= ((uint64_t)bit << i);
  }
  return out;
}

struct RtlRvfi {
  bool     valid;
  uint64_t order;
  uint32_t insn;
  bool     trap;
  bool     intr;
  uint8_t  mode;
  uint8_t  rd_dom;
  uint8_t  rd_addr;
  uint64_t rd_wdata;
  uint8_t  fflags;
  uint64_t pc_rdata;
  uint64_t pc_wdata;
};

static RtlRvfi unpack_rvfi(const uint32_t* raw, int lane) {
  int base = lane * RVFI_BITS;
  RtlRvfi p{};
  // mem_wdata(64):0, mem_rdata(64):64, mem_wmask(8):128, mem_rmask(8):136, mem_addr(64):144
  // pc_wdata(64):208, pc_rdata(64):272, fflags(5):336, rd_wdata(64):341, rd_addr(5):405, rd_dom(2):410
  // rs2_rdata(64):412, rs1_rdata(64):476, rs2_addr(5):540, rs1_addr(5):545
  // v_mode(1):550, mode(2):551, intr(1):553, trap(1):554, insn(32):555, order(64):587, valid(1):651?
  // Let's sum carefully from LSB = 0:
  //   0..63:    mem_wdata (64)
  //   64..127:  mem_rdata (64)
  //   128..135: mem_wmask (8)
  //   136..143: mem_rmask (8)
  //   144..207: mem_addr  (64)
  //   208..271: pc_wdata  (64)
  //   272..335: pc_rdata  (64)
  //   336..340: fflags    (5)
  //   341..404: rd_wdata  (64)
  //   405..409: rd_addr   (5)
  //   410..411: rd_dom    (2)
  //   412..475: rs2_rdata (64)
  //   476..539: rs1_rdata (64)
  //   540..544: rs2_addr  (5)
  //   545..549: rs1_addr  (5)
  //   550:      v_mode    (1)
  //   551..552: mode      (2)
  //   553:      intr      (1)
  //   554:      trap      (1)
  //   555..586: insn      (32)
  //   587..650: order     (64)
  //   651:      valid     (1)
  // Total = 652 bits!
  base = lane * 652;
  p.pc_wdata = get_bits(raw, base + 208, 64);
  p.pc_rdata = get_bits(raw, base + 272, 64);
  p.fflags   = (uint8_t)get_bits(raw, base + 336, 5);
  p.rd_wdata = get_bits(raw, base + 341, 64);
  p.rd_addr  = (uint8_t)get_bits(raw, base + 405, 5);
  p.rd_dom   = (uint8_t)get_bits(raw, base + 410, 2);
  p.mode     = (uint8_t)get_bits(raw, base + 551, 2);
  p.intr     = get_bits(raw, base + 553, 1) != 0;
  p.trap     = get_bits(raw, base + 554, 1) != 0;
  p.insn     = (uint32_t)get_bits(raw, base + 555, 32);
  p.order    = get_bits(raw, base + 587, 64);
  p.valid    = get_bits(raw, base + 651, 1) != 0;
  return p;
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  if (argc < 2) {
    std::fprintf(stderr, "Usage: %s <program.bin> [max_cycles]\n", argv[0]);
    return 1;
  }
  const std::string bin_path = argv[1];
  const uint64_t max_cycles  = (argc >= 3) ? std::strtoull(argv[2], nullptr, 10) : 2000000ULL;

  // Load binary into both RTL RAM and Golden ISS RAM
  std::ifstream ifs(bin_path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    std::fprintf(stderr, "[ERR] Cannot open %s\n", bin_path.c_str());
    return 1;
  }
  size_t fsize = (size_t)ifs.tellg();
  ifs.seekg(0);
  std::vector<uint8_t> prog(fsize);
  ifs.read(reinterpret_cast<char*>(prog.data()), (std::streamsize)fsize);

  Rv64Iss iss(16 * 1024 * 1024);
  std::memcpy(iss.ram.data(), prog.data(), fsize);

  // Separate RTL memory image (initialized identically to ISS!)
  std::vector<uint8_t> rtl_rom = iss.bootrom;
  std::vector<uint8_t> rtl_ram = iss.ram;

  auto* dut = new Vvela_cpu_top();
  dut->clk_i            = 0;
  dut->rst_ni           = 0;
  dut->irq_meip_i       = 0;
  dut->irq_mtip_i       = 0;
  dut->irq_msip_i       = 0;
  dut->irq_seip_i       = 0;
  dut->mtime_i          = 0;
  dut->imem_rsp_valid_i = 0;
  dut->imem_rsp_err_i   = 0;
  dut->dmem_rsp_valid_i = 0;
  dut->dmem_rsp_rdata_i = 0;
  dut->dmem_rsp_err_i   = 0;
  for (int i = 0; i < 4; i++) dut->imem_rsp_data_i[i] = 0;

  auto tick = [&]() {
    dut->clk_i = 1;
    dut->eval();
    dut->clk_i = 0;
    dut->eval();
  };

  for (int i = 0; i < 6; i++) tick();
  dut->rst_ni = 1;
  dut->eval();

  bool     rtl_halted = false;
  uint64_t rtl_exit   = 0;
  uint64_t total_inst = 0;
  uint64_t commit_hist[5] = {0, 0, 0, 0, 0};
  uint64_t stall_watch = 0;
  uint64_t cyc = 0;
  struct LogEnt { uint64_t cyc, pc, npc, rd_val; uint32_t insn; uint8_t rd; bool trap; };
  LogEnt ring[32]{};
  int ring_idx = 0;

  // Pending 1-cycle synchronous I-Mem & D-Mem responses
  bool     imem_pend = false, imem_err = false;
  uint32_t imem_line[4] = {0, 0, 0, 0};
  bool     dmem_pend = false, dmem_err = false;
  uint64_t dmem_rdata = 0;

  for (cyc = 0; cyc < max_cycles; cyc++) {
    dut->mtime_i = cyc;

    // Deliver previous cycle's synchronous memory responses
    dut->imem_rsp_valid_i = imem_pend ? 1 : 0;
    dut->imem_rsp_err_i   = imem_err  ? 1 : 0;
    for (int w = 0; w < 4; w++) dut->imem_rsp_data_i[w] = imem_line[w];

    dut->dmem_rsp_valid_i = dmem_pend ? 1 : 0;
    dut->dmem_rsp_rdata_i = dmem_rdata;
    dut->dmem_rsp_err_i   = dmem_err  ? 1 : 0;

    dut->eval();

    // Sample combinational requests & RVFI outputs BEFORE rising edge
    bool next_imem_pend = false, next_imem_err = false;
    uint32_t next_imem_line[4] = {0, 0, 0, 0};
    if (dut->imem_req_valid_o) {
      uint64_t a = dut->imem_req_addr_o & ~15ULL;
      next_imem_pend = true;
      if (a >= Rv64Iss::BOOTROM_BASE && a + 16 <= Rv64Iss::BOOTROM_BASE + rtl_rom.size()) {
        std::memcpy(next_imem_line, &rtl_rom[a - Rv64Iss::BOOTROM_BASE], 16);
      } else if (a >= Rv64Iss::RAM_BASE && a + 16 <= Rv64Iss::RAM_BASE + rtl_ram.size()) {
        std::memcpy(next_imem_line, &rtl_ram[a - Rv64Iss::RAM_BASE], 16);
      } else {
        next_imem_err = true;
      }
    }

    bool next_dmem_pend = false, next_dmem_err = false;
    uint64_t next_dmem_rdata = 0;
    if (dut->dmem_req_valid_o) {
      uint64_t a = dut->dmem_req_addr_o & ~7ULL;
      next_dmem_pend = true;
      if (dut->dmem_req_we_o) {
        if (a >= Rv64Iss::RAM_BASE && a + 8 <= Rv64Iss::RAM_BASE + rtl_ram.size()) {
          uint64_t wd = dut->dmem_req_wdata_o;
          uint8_t  ws = dut->dmem_req_wstrb_o;
          for (int b = 0; b < 8; b++) {
            if (ws & (1u << b)) rtl_ram[a - Rv64Iss::RAM_BASE + b] = (uint8_t)(wd >> (8 * b));
          }
        } else if (a == Rv64Iss::SYSCON_BASE) {
          rtl_halted = true;
          rtl_exit   = dut->dmem_req_wdata_o;
        } else {
          next_dmem_err = true;
        }
      } else {
        if (a >= Rv64Iss::BOOTROM_BASE && a + 8 <= Rv64Iss::BOOTROM_BASE + rtl_rom.size()) {
          std::memcpy(&next_dmem_rdata, &rtl_rom[a - Rv64Iss::BOOTROM_BASE], 8);
        } else if (a >= Rv64Iss::RAM_BASE && a + 8 <= Rv64Iss::RAM_BASE + rtl_ram.size()) {
          std::memcpy(&next_dmem_rdata, &rtl_ram[a - Rv64Iss::RAM_BASE], 8);
        } else if (a >= Rv64Iss::SYSCON_BASE && a < Rv64Iss::SYSCON_BASE + 0x1000) {
          next_dmem_rdata = 0;
        } else {
          next_dmem_err = true;
        }
      }
    }

    // Lockstep RVFI Diff-Test across all 4 commit lanes!
    int c_this = 0;
    for (int lane = 0; lane < 4; lane++) {
      RtlRvfi r = unpack_rvfi(dut->rvfi_o, lane);
      if (!r.valid) continue;
      c_this++;
      total_inst++;
      stall_watch = 0;

      Rv64Step g = iss.step();
      bool mismatch = false;
      if (r.pc_rdata != g.pc_rdata) mismatch = true;
      if (r.pc_wdata != g.pc_wdata) mismatch = true;
      if (r.trap     != g.trap)     mismatch = true;
      if (r.mode     != g.mode)     mismatch = true;
      if (!r.trap) {
        bool rtl_fp = (r.rd_dom == 1);
        bool iss_fp = (g.rd_dom == 1);
        if (rtl_fp != iss_fp) mismatch = true;
        if (r.rd_addr != g.rd_addr) mismatch = true;
        if (r.fflags  != g.fflags)  mismatch = true;
        if (!g.csr_volatile && (iss_fp || r.rd_addr != 0) && r.rd_wdata != g.rd_wdata) mismatch = true;
      }

      if (mismatch) {
        std::fprintf(stderr,
          "\n[DIFF FAIL] cyc=%llu lane=%d order=%llu\n"
          "  RTL: pc=0x%016llx -> 0x%016llx insn=0x%08x trap=%d mode=%d %c%d=0x%016llx fflags=0x%02x\n"
          "  ISS: pc=0x%016llx -> 0x%016llx insn=0x%08x trap=%d mode=%d %c%d=0x%016llx fflags=0x%02x\n",
          (unsigned long long)cyc, lane, (unsigned long long)r.order,
          (unsigned long long)r.pc_rdata, (unsigned long long)r.pc_wdata, r.insn,
          r.trap, r.mode, (r.rd_dom == 1 ? 'f' : 'x'), r.rd_addr, (unsigned long long)r.rd_wdata, r.fflags,
          (unsigned long long)g.pc_rdata, (unsigned long long)g.pc_wdata, g.insn,
          g.trap, g.mode, (g.rd_dom == 1 ? 'f' : 'x'), g.rd_addr, (unsigned long long)g.rd_wdata, g.fflags);
        for (int k = 16; k >= 1; k--) {
          if (ring_idx - k >= 0) {
            auto& e = ring[(ring_idx - k) & 31];
            std::fprintf(stderr, "  [-%02d] cyc=%llu pc=0x%llx -> 0x%llx insn=0x%08x trap=%d x%d=0x%llx\n",
                         k, (unsigned long long)e.cyc, (unsigned long long)e.pc, (unsigned long long)e.npc,
                         e.insn, e.trap, e.rd, (unsigned long long)e.rd_val);
          }
        }
        delete dut;
        return 2;
      }
      ring[ring_idx & 31] = {cyc, r.pc_rdata, r.pc_wdata, r.rd_wdata, r.insn, r.rd_addr, r.trap};
      ring_idx++;
    }
    commit_hist[c_this]++;
    if (c_this == 0) stall_watch++;
    if (stall_watch > 5000) {
      std::fprintf(stderr, "[DEADLOCK] No commit for 5000 cycles at cyc=%llu retired=%llu (ISS pc=0x%016llx)\n",
                   (unsigned long long)cyc, (unsigned long long)total_inst, (unsigned long long)iss.pc);
      for (int k = 16; k >= 1; k--) {
        if (ring_idx - k >= 0) {
          auto& e = ring[(ring_idx - k) & 31];
          std::fprintf(stderr, "  [-%02d] cyc=%llu pc=0x%llx -> 0x%llx insn=0x%08x trap=%d x%d=0x%llx\n",
                       k, (unsigned long long)e.cyc, (unsigned long long)e.pc, (unsigned long long)e.npc,
                       e.insn, e.trap, e.rd, (unsigned long long)e.rd_val);
        }
      }
      delete dut;
      return 3;
    }

    // Advance clock
    tick();

    imem_pend = next_imem_pend; imem_err = next_imem_err;
    for (int w = 0; w < 4; w++) imem_line[w] = next_imem_line[w];
    dmem_pend = next_dmem_pend; dmem_err = next_dmem_err;
    dmem_rdata = next_dmem_rdata;

    if (rtl_halted) break;
  }

  delete dut;
  if (!rtl_halted) {
    std::fprintf(stderr, "[TIMEOUT] Did not halt within %llu cycles (retired=%llu, ISS pc=0x%016llx)\n",
                 (unsigned long long)max_cycles, (unsigned long long)total_inst, (unsigned long long)iss.pc);
    for (int k = 16; k >= 1; k--) {
      if (ring_idx - k >= 0) {
        auto& e = ring[(ring_idx - k) & 31];
        std::fprintf(stderr, "  [-%02d] cyc=%llu pc=0x%llx -> 0x%llx insn=0x%08x trap=%d x%d=0x%llx\n",
                     k, (unsigned long long)e.cyc, (unsigned long long)e.pc, (unsigned long long)e.npc,
                     e.insn, e.trap, e.rd, (unsigned long long)e.rd_val);
      }
    }
    return 4;
  }

  double ipc = (cyc > 0) ? (double)total_inst / (double)cyc : 0.0;
  std::printf("[RVFI DIFF %s] bin=%s exit=0x%llx insts=%llu cyc=%llu IPC=%.3f "
              "commit_hist=[0:%llu, 1:%llu, 2:%llu, 3:%llu, 4:%llu] diff_err=0\n",
              (rtl_exit == 0x5555ULL) ? "PASS" : "FAIL_EXIT",
              bin_path.c_str(), (unsigned long long)rtl_exit,
              (unsigned long long)total_inst, (unsigned long long)cyc, ipc,
              (unsigned long long)commit_hist[0], (unsigned long long)commit_hist[1],
              (unsigned long long)commit_hist[2], (unsigned long long)commit_hist[3],
              (unsigned long long)commit_hist[4]);
  return (rtl_exit == 0x5555ULL) ? 0 : 5;
}

// SPDX-License-Identifier: MIT
// Vela-RV64 Full SoC Lockstep 4-Wide RVFI Diff-Test & SPEC2006/QEMU Benchmark Harness
//
// Features:
//   - Drives vela_soc_top with a multi-outstanding 128-bit 4-beat burst RAM/BootROM
//     controller (fixed latency or optional DRAMsim3 timing via -DUSE_DRAMSIM3).
//   - Auto-detects image format: raw .bin / GCPT checkpoints, .gz (gzip -dc),
//     .zst (zstd -dc), and ELF64 RISC-V binaries (PT_LOAD + optional e_entry/tohost).
//   - Full 64-bit RAM sizing up to 8192 MiB (8 GiB physical DRAM aperture).
//   - Configurable BootROM trampoline (--load-addr, --entry, --dtb) for OpenSBI,
//     Linux, QEMU baremetal payloads, and NEMU/SimPoint GCPT checkpoints.
//   - Exact warmup/measure performance counter snapshotting (--warmup-insts /
//     --measure-insts), NEMU GCPT trap (--nemu-trap), Spike/HTIF --tohost watchpoint,
//     periodic 64-bit FNV-1a RVFI rolling signature (--rvfi-sig), and JSON output
//     to stdout (--json) and/or file (--json-out).

#include "Vvela_soc_top.h"
#include "verilated.h"
#include "../iss/rv64_iss.hpp"

#ifdef USE_DRAMSIM3
#include "dramsim3.h"
#include <unordered_map>
#endif

#include <climits>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

static uint64_t g_sim_time = 0;
double sc_time_stamp() { return (double)g_sim_time; }

static constexpr uint64_t RAM_BASE_ADDR     = 0x80000000ULL;
static constexpr uint64_t BOOTROM_BASE_ADDR = 0x00001000ULL;
static constexpr uint64_t MAX_RAM_MB        = 8192ULL; // 8 GiB aperture: 0x8000_0000 .. 0x2_7FFF_FFFF
static constexpr uint32_t NEMU_TRAP_INSN    = 0x0000006bU;

static inline uint64_t get_bits(const uint32_t* w, int bit_lo, int width) {
  uint64_t out = 0;
  for (int i = 0; i < width; i++) {
    int b = bit_lo + i;
    uint32_t bit = (w[b >> 5] >> (b & 31)) & 1u;
    out |= ((uint64_t)bit << i);
  }
  return out;
}

static inline void set_bits(uint32_t* w, int bit_lo, int width, uint64_t val) {
  for (int i = 0; i < width; i++) {
    int b = bit_lo + i;
    if ((val >> i) & 1ULL) w[b >> 5] |=  (1u << (b & 31));
    else                   w[b >> 5] &= ~(1u << (b & 31));
  }
}

// ============================================================================
// Portable ELF64 Structures (RISC-V Little-Endian)
// ============================================================================
struct VelaElf64Ehdr {
  uint8_t  e_ident[16];
  uint16_t e_type;
  uint16_t e_machine;
  uint32_t e_version;
  uint64_t e_entry;
  uint64_t e_phoff;
  uint64_t e_shoff;
  uint32_t e_flags;
  uint16_t e_ehsize;
  uint16_t e_phentsize;
  uint16_t e_phnum;
  uint16_t e_shentsize;
  uint16_t e_shnum;
  uint16_t e_shstrndx;
};
static_assert(sizeof(VelaElf64Ehdr) == 64, "Elf64_Ehdr size mismatch");

struct VelaElf64Phdr {
  uint32_t p_type;
  uint32_t p_flags;
  uint64_t p_offset;
  uint64_t p_vaddr;
  uint64_t p_paddr;
  uint64_t p_filesz;
  uint64_t p_memsz;
  uint64_t p_align;
};
static_assert(sizeof(VelaElf64Phdr) == 56, "Elf64_Phdr size mismatch");

struct VelaElf64Shdr {
  uint32_t sh_name;
  uint32_t sh_type;
  uint64_t sh_flags;
  uint64_t sh_addr;
  uint64_t sh_offset;
  uint64_t sh_size;
  uint32_t sh_link;
  uint32_t sh_info;
  uint64_t sh_addralign;
  uint64_t sh_entsize;
};
static_assert(sizeof(VelaElf64Shdr) == 64, "Elf64_Shdr size mismatch");

struct VelaElf64Sym {
  uint32_t st_name;
  uint8_t  st_info;
  uint8_t  st_other;
  uint16_t st_shndx;
  uint64_t st_value;
  uint64_t st_size;
};
static_assert(sizeof(VelaElf64Sym) == 24, "Elf64_Sym size mismatch");

// ============================================================================
// RVFI Unpacking & Rolling FNV-1a Signature
// ============================================================================
struct RtlRvfi {
  bool     valid;
  uint64_t order;
  uint32_t insn;
  bool     trap;
  bool     intr;
  uint8_t  mode;
  bool     v_mode;
  uint8_t  rd_dom;
  uint8_t  rd_addr;
  uint64_t rd_wdata;
  uint8_t  fflags;
  uint64_t pc_rdata;
  uint64_t pc_wdata;
  uint64_t mem_addr;
  uint8_t  mem_wmask;
  uint64_t mem_wdata;
};

static RtlRvfi unpack_rvfi(const uint32_t* raw, int lane) {
  int base = lane * 652;
  RtlRvfi p{};
  p.mem_wdata = get_bits(raw, base + 0,   64);
  p.mem_wmask = (uint8_t)get_bits(raw, base + 128, 8);
  p.mem_addr  = get_bits(raw, base + 144, 64);
  p.pc_wdata  = get_bits(raw, base + 208, 64);
  p.pc_rdata  = get_bits(raw, base + 272, 64);
  p.fflags    = (uint8_t)get_bits(raw, base + 336, 5);
  p.rd_wdata  = get_bits(raw, base + 341, 64);
  p.rd_addr   = (uint8_t)get_bits(raw, base + 405, 5);
  p.rd_dom    = (uint8_t)get_bits(raw, base + 410, 2);
  p.v_mode    = get_bits(raw, base + 550, 1) != 0;
  p.mode      = (uint8_t)get_bits(raw, base + 551, 2);
  p.intr      = get_bits(raw, base + 553, 1) != 0;
  p.trap      = get_bits(raw, base + 554, 1) != 0;
  p.insn      = (uint32_t)get_bits(raw, base + 555, 32);
  p.order     = get_bits(raw, base + 587, 64);
  p.valid     = get_bits(raw, base + 651, 1) != 0;
  return p;
}

static inline void fnv1a_mix(uint64_t& h, const void* data, size_t n) {
  const uint8_t* p = static_cast<const uint8_t*>(data);
  for (size_t i = 0; i < n; i++) {
    h ^= (uint64_t)p[i];
    h *= 0x100000001b3ULL;
  }
}

static inline void rvfi_sig_update(uint64_t& sig, const RtlRvfi& rv) {
  uint8_t  rd_eff    = rv.trap ? 0 : rv.rd_addr;
  uint64_t wdata_eff = (rv.trap || rv.rd_dom == 3 || (rv.rd_dom == 0 && rv.rd_addr == 0))
                       ? 0ULL : rv.rd_wdata;
  fnv1a_mix(sig, &rv.pc_rdata, sizeof(rv.pc_rdata));
  fnv1a_mix(sig, &rv.insn,     sizeof(rv.insn));
  fnv1a_mix(sig, &rd_eff,      sizeof(rd_eff));
  fnv1a_mix(sig, &wdata_eff,   sizeof(wdata_eff));
}

// Instantaneous commit-time HTIF tohost store sniffer (works through WB L1D+L2 even under --no-diff)
static inline bool check_rvfi_tohost_store(
    const RtlRvfi& rv,
    const uint64_t shadow_gpr[32],
    uint64_t tohost_addr,
    uint64_t& val_out) {
  if (rv.trap) return false;
  uint32_t insn = rv.insn;
  uint32_t low2 = insn & 0x3u;
  uint64_t ea   = 0;
  uint64_t val  = 0;
  bool is_st    = false;

  if (low2 == 0x3u) {
    uint32_t op = insn & 0x7Fu;
    uint32_t f3 = (insn >> 12) & 0x7u;
    uint32_t rs1 = (insn >> 15) & 0x1Fu;
    uint32_t rs2 = (insn >> 20) & 0x1Fu;
    if (op == 0x23u && (f3 == 2u || f3 == 3u)) {
      int32_t imm12 = (int32_t)(((insn >> 25) << 5) | ((insn >> 7) & 0x1Fu));
      if (imm12 & 0x800) imm12 |= ~0xFFF;
      ea    = shadow_gpr[rs1] + (uint64_t)(int64_t)imm12;
      val   = (f3 == 2u) ? (shadow_gpr[rs2] & 0xFFFFFFFFULL) : shadow_gpr[rs2];
      is_st = true;
    } else if (op == 0x2Fu && (f3 == 2u || f3 == 3u) && ((insn >> 27) == 0x01u)) {
      // AMOSWAP.W / AMOSWAP.D
      ea    = shadow_gpr[rs1];
      val   = (f3 == 2u) ? (shadow_gpr[rs2] & 0xFFFFFFFFULL) : shadow_gpr[rs2];
      is_st = true;
    }
  } else {
    uint32_t f3 = (insn >> 13) & 0x7u;
    if (low2 == 0u && (f3 == 6u || f3 == 7u)) {
      // C.SW / C.SD
      uint32_t rs1 = 8u + ((insn >> 7) & 0x7u);
      uint32_t rs2 = 8u + ((insn >> 2) & 0x7u);
      uint64_t imm = (f3 == 6u)
          ? ((((insn >> 5) & 1u) << 6) | (((insn >> 10) & 7u) << 3) | (((insn >> 6) & 1u) << 2))
          : ((((insn >> 5) & 3u) << 6) | (((insn >> 10) & 7u) << 3));
      ea    = shadow_gpr[rs1] + imm;
      val   = (f3 == 6u) ? (shadow_gpr[rs2] & 0xFFFFFFFFULL) : shadow_gpr[rs2];
      is_st = true;
    } else if (low2 == 2u && (f3 == 6u || f3 == 7u)) {
      // C.SWSP / C.SDSP
      uint32_t rs2 = (insn >> 2) & 0x1Fu;
      uint64_t imm = (f3 == 6u)
          ? ((((insn >> 7) & 3u) << 6) | (((insn >> 9) & 0xFu) << 2))
          : ((((insn >> 7) & 7u) << 6) | (((insn >> 10) & 7u) << 3));
      ea    = shadow_gpr[2] + imm;
      val   = (f3 == 6u) ? (shadow_gpr[rs2] & 0xFFFFFFFFULL) : shadow_gpr[rs2];
      is_st = true;
    }
  }

  if (is_st && ea == tohost_addr && (val & 1ULL) != 0ULL) {
    val_out = val;
    return true;
  }
  return false;
}

// ============================================================================
// 64-Bit Rollover-Safe Hardware Performance Counter Tracker
// ============================================================================
struct PerfCounters {
  uint64_t insts        = 0;
  uint64_t cyc          = 0;
  uint64_t commit_4w    = 0;
  uint64_t ic_hit       = 0, ic_miss      = 0, ic_pref_hit  = 0;
  uint64_t dc_hit       = 0, dc_miss      = 0, dc_wb        = 0, dc_coalesce = 0;
  uint64_t l2_hit       = 0, l2_miss      = 0, l2_wb        = 0, l2_pref     = 0, l2_pref_hit = 0;
  uint64_t br_total     = 0, br_mispred   = 0;
  uint64_t mem_viol     = 0, mem_replay   = 0, stlf_fast    = 0, pref_issued = 0;
  uint64_t fe_empty     = 0, fe_partial   = 0;
  uint64_t stall_rob    = 0, stall_iq_int = 0, stall_iq_mem = 0, stall_lq_sq = 0, stall_fl_chk = 0;
  uint64_t s1_hit       = 0, s2_ovrd      = 0, s3_ovrd      = 0, runlts_flip = 0;
};

struct PerfTracker {
  PerfCounters acc{};
  uint32_t prev_ic_hit = 0, prev_ic_miss = 0, prev_ic_pref_hit = 0;
  uint32_t prev_dc_hit = 0, prev_dc_miss = 0, prev_dc_wb = 0, prev_dc_coalesce = 0;
  uint32_t prev_l2_hit = 0, prev_l2_miss = 0, prev_l2_wb = 0, prev_l2_pref = 0, prev_l2_pref_hit = 0;
  uint32_t prev_br_total = 0, prev_br_mispred = 0;
  uint32_t prev_mem_viol = 0, prev_mem_replay = 0, prev_stlf_fast = 0, prev_pref_issued = 0;
  uint32_t prev_fe_empty = 0, prev_fe_partial = 0;
  uint32_t prev_stall_rob = 0, prev_stall_iq_int = 0, prev_stall_iq_mem = 0;
  uint32_t prev_stall_lq_sq = 0, prev_stall_fl_chk = 0;
  uint32_t prev_s1_hit = 0, prev_s2_ovrd = 0, prev_s3_ovrd = 0, prev_runlts_flip = 0;

  static inline void accum(uint64_t& dst, uint32_t& prev, uint32_t cur) {
    dst += (uint64_t)(uint32_t)(cur - prev);
    prev = cur;
  }

  void sample(const Vvela_soc_top* dut, uint64_t insts, uint64_t cyc, uint64_t commit_4w) {
    acc.insts     = insts;
    acc.cyc       = cyc;
    acc.commit_4w = commit_4w;
    accum(acc.ic_hit,       prev_ic_hit,       dut->cnt_ic_hit_o);
    accum(acc.ic_miss,      prev_ic_miss,      dut->cnt_ic_miss_o);
    accum(acc.ic_pref_hit,  prev_ic_pref_hit,  dut->cnt_ic_pref_hit_o);
    accum(acc.dc_hit,       prev_dc_hit,       dut->cnt_dc_hit_o);
    accum(acc.dc_miss,      prev_dc_miss,      dut->cnt_dc_miss_o);
    accum(acc.dc_wb,        prev_dc_wb,        dut->cnt_dc_wb_o);
    accum(acc.dc_coalesce,  prev_dc_coalesce,  dut->cnt_dc_coalesce_o);
    accum(acc.l2_hit,       prev_l2_hit,       dut->cnt_l2_hit_o);
    accum(acc.l2_miss,      prev_l2_miss,      dut->cnt_l2_miss_o);
    accum(acc.l2_wb,        prev_l2_wb,        dut->cnt_l2_wb_o);
    accum(acc.l2_pref,      prev_l2_pref,      dut->cnt_l2_pref_o);
    accum(acc.l2_pref_hit,  prev_l2_pref_hit,  dut->cnt_l2_pref_hit_o);
    accum(acc.br_total,     prev_br_total,     dut->cnt_br_total_o);
    accum(acc.br_mispred,   prev_br_mispred,   dut->cnt_br_mispred_o);
    accum(acc.mem_viol,     prev_mem_viol,     dut->cnt_mem_viol_o);
    accum(acc.mem_replay,   prev_mem_replay,   dut->cnt_mem_replay_o);
    accum(acc.stlf_fast,    prev_stlf_fast,    dut->cnt_stlf_fast_o);
    accum(acc.pref_issued,  prev_pref_issued,  dut->cnt_pref_issued_o);
    accum(acc.fe_empty,     prev_fe_empty,     dut->cnt_fe_empty_o);
    accum(acc.fe_partial,   prev_fe_partial,   dut->cnt_fe_partial_o);
    accum(acc.stall_rob,    prev_stall_rob,    dut->cnt_stall_rob_o);
    accum(acc.stall_iq_int, prev_stall_iq_int, dut->cnt_stall_iq_int_o);
    accum(acc.stall_iq_mem, prev_stall_iq_mem, dut->cnt_stall_iq_mem_o);
    accum(acc.stall_lq_sq,  prev_stall_lq_sq,  dut->cnt_stall_lq_sq_o);
    accum(acc.stall_fl_chk, prev_stall_fl_chk, dut->cnt_stall_fl_chk_o);
    accum(acc.s1_hit,       prev_s1_hit,       dut->cnt_s1_hit_o);
    accum(acc.s2_ovrd,      prev_s2_ovrd,      dut->cnt_s2_ovrd_o);
    accum(acc.s3_ovrd,      prev_s3_ovrd,      dut->cnt_s3_ovrd_o);
    accum(acc.runlts_flip,  prev_runlts_flip,  dut->cnt_runlts_flip_o);
  }
};

static PerfCounters perf_delta(const PerfCounters& end, const PerfCounters& start) {
  PerfCounters d{};
  d.insts        = end.insts        - start.insts;
  d.cyc          = end.cyc          - start.cyc;
  d.commit_4w    = end.commit_4w    - start.commit_4w;
  d.ic_hit       = end.ic_hit       - start.ic_hit;
  d.ic_miss      = end.ic_miss      - start.ic_miss;
  d.ic_pref_hit  = end.ic_pref_hit  - start.ic_pref_hit;
  d.dc_hit       = end.dc_hit       - start.dc_hit;
  d.dc_miss      = end.dc_miss      - start.dc_miss;
  d.dc_wb        = end.dc_wb        - start.dc_wb;
  d.dc_coalesce  = end.dc_coalesce  - start.dc_coalesce;
  d.l2_hit       = end.l2_hit       - start.l2_hit;
  d.l2_miss      = end.l2_miss      - start.l2_miss;
  d.l2_wb        = end.l2_wb        - start.l2_wb;
  d.l2_pref      = end.l2_pref      - start.l2_pref;
  d.l2_pref_hit  = end.l2_pref_hit  - start.l2_pref_hit;
  d.br_total     = end.br_total     - start.br_total;
  d.br_mispred   = end.br_mispred   - start.br_mispred;
  d.mem_viol     = end.mem_viol     - start.mem_viol;
  d.mem_replay   = end.mem_replay   - start.mem_replay;
  d.stlf_fast    = end.stlf_fast    - start.stlf_fast;
  d.pref_issued  = end.pref_issued  - start.pref_issued;
  d.fe_empty     = end.fe_empty     - start.fe_empty;
  d.fe_partial   = end.fe_partial   - start.fe_partial;
  d.stall_rob    = end.stall_rob    - start.stall_rob;
  d.stall_iq_int = end.stall_iq_int - start.stall_iq_int;
  d.stall_iq_mem = end.stall_iq_mem - start.stall_iq_mem;
  d.stall_lq_sq  = end.stall_lq_sq  - start.stall_lq_sq;
  d.stall_fl_chk = end.stall_fl_chk - start.stall_fl_chk;
  d.s1_hit       = end.s1_hit       - start.s1_hit;
  d.s2_ovrd      = end.s2_ovrd      - start.s2_ovrd;
  d.s3_ovrd      = end.s3_ovrd      - start.s3_ovrd;
  d.runlts_flip  = end.runlts_flip  - start.runlts_flip;
  return d;
}

// ============================================================================
// Burst Memory Helpers & Image Loaders (Raw / .gz / .zst / ELF64)
// ============================================================================
struct BurstReadJob {
  uint8_t  id;
  uint64_t addr;
  int      beats_total;
  int      beat_sent;
  uint64_t ready_cyc;
};

static inline void read_mem128(
    const std::vector<uint8_t>& rom,
    const std::vector<uint8_t>& ram,
    uint64_t addr,
    uint64_t& lo,
    uint64_t& hi,
    bool& err) {
  addr &= ~0xFULL;
  lo = 0; hi = 0; err = false;
  uint64_t ram_sz = (uint64_t)ram.size();
  uint64_t rom_sz = (uint64_t)rom.size();
  if (addr >= RAM_BASE_ADDR && (addr - RAM_BASE_ADDR) + 16ULL <= ram_sz) {
    size_t off = (size_t)(addr - RAM_BASE_ADDR);
    std::memcpy(&lo, &ram[off],     8);
    std::memcpy(&hi, &ram[off + 8], 8);
  } else if (addr >= BOOTROM_BASE_ADDR && (addr - BOOTROM_BASE_ADDR) + 16ULL <= rom_sz) {
    size_t off = (size_t)(addr - BOOTROM_BASE_ADDR);
    std::memcpy(&lo, &rom[off],     8);
    std::memcpy(&hi, &rom[off + 8], 8);
  } else {
    err = true;
  }
}

static inline void write_mem128(
    std::vector<uint8_t>& ram,
    uint64_t addr,
    uint64_t lo,
    uint64_t hi,
    uint16_t wstrb) {
  addr &= ~0xFULL;
  uint64_t ram_sz = (uint64_t)ram.size();
  if (addr >= RAM_BASE_ADDR && (addr - RAM_BASE_ADDR) + 16ULL <= ram_sz) {
    size_t off = (size_t)(addr - RAM_BASE_ADDR);
    for (int b = 0; b < 8; b++) {
      if ((wstrb >> b) & 1u)       ram[off + b]     = (uint8_t)((lo >> (8 * b)) & 0xFFu);
      if ((wstrb >> (b + 8)) & 1u) ram[off + 8 + b] = (uint8_t)((hi >> (8 * b)) & 0xFFu);
    }
  }
}

static bool ends_with(const std::string& s, const std::string& suf) {
  return s.size() >= suf.size() && s.compare(s.size() - suf.size(), suf.size(), suf) == 0;
}

static std::string shell_single_quote(const std::string& s) {
  std::string out = "'";
  for (char c : s) {
    if (c == '\'') out += "'\\''";
    else           out += c;
  }
  out += "'";
  return out;
}

static bool read_stream_via_pipe(const std::string& cmd, std::vector<uint8_t>& out) {
  FILE* fp = popen(cmd.c_str(), "r");
  if (!fp) return false;
  out.clear();
  std::vector<uint8_t> chunk(1024 * 1024);
  for (;;) {
    size_t n = std::fread(chunk.data(), 1, chunk.size(), fp);
    if (n > 0) out.insert(out.end(), chunk.begin(), chunk.begin() + (std::ptrdiff_t)n);
    if (n < chunk.size()) {
      if (std::ferror(fp)) { pclose(fp); return false; }
      break;
    }
  }
  int rc = pclose(fp);
  return (rc == 0);
}

static bool load_image_bytes(const std::string& path, std::vector<uint8_t>& out, std::string& fmt) {
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs) {
    std::fprintf(stderr, "[ERR] Cannot open image %s\n", path.c_str());
    return false;
  }
  uint8_t magic[4] = {0, 0, 0, 0};
  ifs.read(reinterpret_cast<char*>(magic), 4);
  std::streamsize nread = ifs.gcount();
  ifs.close();

  bool is_gz  = (nread >= 2 && magic[0] == 0x1f && magic[1] == 0x8b) || ends_with(path, ".gz");
  bool is_zst = (nread >= 4 && magic[0] == 0x28 && magic[1] == 0xb5 &&
                 magic[2] == 0x2f && magic[3] == 0xfd) || ends_with(path, ".zst");

  if (is_gz) {
    fmt = "gzip";
    std::string cmd = "gzip -dc -- " + shell_single_quote(path);
    if (!read_stream_via_pipe(cmd, out)) {
      std::fprintf(stderr, "[ERR] Failed to decompress gzip image %s via gzip -dc\n", path.c_str());
      return false;
    }
    return true;
  }
  if (is_zst) {
    fmt = "zstd";
    std::string cmd = "zstd -dc -- " + shell_single_quote(path);
    if (!read_stream_via_pipe(cmd, out)) {
      std::fprintf(stderr, "[ERR] Failed to decompress zstd image %s via zstd -dc\n", path.c_str());
      return false;
    }
    return true;
  }

  fmt = "raw";
  std::ifstream rawfs(path, std::ios::binary | std::ios::ate);
  if (!rawfs) {
    std::fprintf(stderr, "[ERR] Cannot open image %s\n", path.c_str());
    return false;
  }
  std::streamoff fsize = rawfs.tellg();
  if (fsize < 0) return false;
  rawfs.seekg(0);
  out.resize((size_t)fsize);
  if (fsize > 0) rawfs.read(reinterpret_cast<char*>(out.data()), fsize);
  return true;
}

static bool is_elf64_image(const std::vector<uint8_t>& img) {
  return img.size() >= sizeof(VelaElf64Ehdr) &&
         img[0] == 0x7f && img[1] == 'E' && img[2] == 'L' && img[3] == 'F';
}

static bool load_elf64_into_ram(
    const std::vector<uint8_t>& img,
    std::vector<uint8_t>& ram,
    uint64_t& elf_entry_out,
    uint64_t& max_loaded_end_out,
    bool find_tohost,
    uint64_t& tohost_sym_out,
    bool& tohost_found_out) {
  VelaElf64Ehdr eh{};
  std::memcpy(&eh, img.data(), sizeof(eh));
  if (eh.e_ident[4] != 2 || eh.e_ident[5] != 1) {
    std::fprintf(stderr, "[ERR] ELF image must be 64-bit little-endian (ELFCLASS64/ELFDATA2LSB)\n");
    return false;
  }
  if (eh.e_machine != 243) {
    std::fprintf(stderr, "[ERR] ELF e_machine=%u is not RISC-V (243)\n", (unsigned)eh.e_machine);
    return false;
  }
  if (eh.e_phentsize < sizeof(VelaElf64Phdr)) {
    std::fprintf(stderr, "[ERR] Invalid ELF e_phentsize=%u\n", (unsigned)eh.e_phentsize);
    return false;
  }

  uint64_t ram_bytes = (uint64_t)ram.size();
  max_loaded_end_out = 0;
  int loaded_segs = 0;

  for (uint16_t i = 0; i < eh.e_phnum; i++) {
    uint64_t ph_off = eh.e_phoff + (uint64_t)i * (uint64_t)eh.e_phentsize;
    if (ph_off + sizeof(VelaElf64Phdr) > img.size()) {
      std::fprintf(stderr, "[ERR] ELF program header %u out of file bounds\n", (unsigned)i);
      return false;
    }
    VelaElf64Phdr ph{};
    std::memcpy(&ph, &img[(size_t)ph_off], sizeof(ph));
    if (ph.p_type != 1 /* PT_LOAD */ || ph.p_memsz == 0) continue;

    uint64_t paddr = ph.p_paddr;
    if (paddr < RAM_BASE_ADDR || (paddr - RAM_BASE_ADDR) >= ram_bytes) {
      if (ph.p_vaddr >= RAM_BASE_ADDR && (ph.p_vaddr - RAM_BASE_ADDR) < ram_bytes) {
        paddr = ph.p_vaddr;
      }
    }
    if (paddr < RAM_BASE_ADDR || ph.p_memsz > ram_bytes || (paddr - RAM_BASE_ADDR) > ram_bytes - ph.p_memsz) {
      std::fprintf(stderr,
                   "[ERR] ELF PT_LOAD[%u] paddr=0x%llx memsz=0x%llx exceeds RAM [0x%llx, +0x%llx)\n",
                   (unsigned)i, (unsigned long long)paddr, (unsigned long long)ph.p_memsz,
                   (unsigned long long)RAM_BASE_ADDR, (unsigned long long)ram_bytes);
      return false;
    }
    if (ph.p_filesz > ph.p_memsz || ph.p_offset > img.size() || ph.p_filesz > img.size() - ph.p_offset) {
      std::fprintf(stderr, "[ERR] ELF PT_LOAD[%u] file slice out of bounds\n", (unsigned)i);
      return false;
    }
    uint64_t ram_off = paddr - RAM_BASE_ADDR;
    if (ph.p_filesz > 0) {
      std::memcpy(&ram[(size_t)ram_off], &img[(size_t)ph.p_offset], (size_t)ph.p_filesz);
    }
    if (ph.p_memsz > ph.p_filesz) {
      std::memset(&ram[(size_t)(ram_off + ph.p_filesz)], 0, (size_t)(ph.p_memsz - ph.p_filesz));
    }
    if (ram_off + ph.p_memsz > max_loaded_end_out) max_loaded_end_out = ram_off + ph.p_memsz;
    loaded_segs++;
  }

  if (loaded_segs == 0) {
    std::fprintf(stderr, "[ERR] ELF image contains no PT_LOAD segments\n");
    return false;
  }
  elf_entry_out = eh.e_entry;

  tohost_found_out = false;
  if (find_tohost && eh.e_shoff != 0 && eh.e_shentsize >= sizeof(VelaElf64Shdr)) {
    for (uint16_t s = 0; s < eh.e_shnum; s++) {
      uint64_t sh_off = eh.e_shoff + (uint64_t)s * (uint64_t)eh.e_shentsize;
      if (sh_off + sizeof(VelaElf64Shdr) > img.size()) break;
      VelaElf64Shdr sh{};
      std::memcpy(&sh, &img[(size_t)sh_off], sizeof(sh));
      if (sh.sh_type != 2 /* SHT_SYMTAB */ || sh.sh_entsize < sizeof(VelaElf64Sym)) continue;
      if (sh.sh_link >= eh.e_shnum) continue;
      uint64_t str_sh_off = eh.e_shoff + (uint64_t)sh.sh_link * (uint64_t)eh.e_shentsize;
      if (str_sh_off + sizeof(VelaElf64Shdr) > img.size()) continue;
      VelaElf64Shdr str_sh{};
      std::memcpy(&str_sh, &img[(size_t)str_sh_off], sizeof(str_sh));
      if (str_sh.sh_offset > img.size() || str_sh.sh_size > img.size() - str_sh.sh_offset) continue;

      uint64_t nsyms = sh.sh_size / sh.sh_entsize;
      for (uint64_t k = 0; k < nsyms; k++) {
        uint64_t sym_off = sh.sh_offset + k * sh.sh_entsize;
        if (sym_off + sizeof(VelaElf64Sym) > img.size()) break;
        VelaElf64Sym sym{};
        std::memcpy(&sym, &img[(size_t)sym_off], sizeof(sym));
        if (sym.st_name >= str_sh.sh_size) continue;
        const char* nm = reinterpret_cast<const char*>(&img[(size_t)(str_sh.sh_offset + sym.st_name)]);
        size_t max_len = (size_t)(str_sh.sh_size - sym.st_name);
        if (max_len >= 7 && std::strncmp(nm, "tohost", max_len) == 0) {
          tohost_sym_out   = sym.st_value;
          tohost_found_out = true;
          return true;
        }
      }
    }
  }
  return true;
}

static std::string json_escape(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 16);
  for (char c : s) {
    if (c == '"')                       out += "\\\"";
    else if (c == '\\')                 out += "\\\\";
    else if (c == '\n')                 out += "\\n";
    else if (c == '\r')                 out += "\\r";
    else if (c == '\t')                 out += "\\t";
    else if ((unsigned char)c >= 0x20)  out += c;
  }
  return out;
}

static void print_usage(const char* prog) {
  std::fprintf(stderr,
      "Usage: %s <image[.bin|.elf|.gz|.zst]> [options]\n"
      "  --ram-lat N           Fixed RAM read latency in cycles (default: 10)\n"
      "  --max-cyc M           Max simulation cycles (0=unlimited; default: 2500000,\n"
      "                        or unlimited when --warmup-insts/--measure-insts is set)\n"
      "  --ram-mb MB           DRAM size in MiB, 1..8192 (default: 16)\n"
      "  --load-addr HEX       Load address for raw/GCPT binary (default: 0x80000000)\n"
      "  --entry HEX           BootROM jump target PC (default: ELF e_entry or load-addr)\n"
      "  --dtb FILE            Device Tree Blob loaded 1 MiB below RAM top (passed in a1)\n"
      "  --warmup-insts N      Retire N instructions before snapshotting perf counters\n"
      "  --measure-insts M     Retire M instructions after warmup, then exit cleanly\n"
      "  --nemu-trap           Stop cleanly (status 0) on RVFI commit of 0x0000006b\n"
      "  --tohost HEX|auto     HTIF tohost watchpoint (bit0==1 exits with val>>1)\n"
      "  --rvfi-sig STRIDE     Print 64-bit FNV-1a rolling RVFI signature every STRIDE insts\n"
      "  --no-diff             Disable lockstep Golden ISS comparison\n"
      "  --iss-only            Run Golden Rv64Iss only (no RTL simulation)\n"
      "  --uart-live           Stream UART16550 TX bytes live to stdout\n"
      "  --stop-str S          Stop cleanly (status 0) when UART output contains S\n"
      "  --json                Print structured JSON metrics to stdout\n"
      "  --json-out PATH       Write structured JSON metrics to PATH\n"
      "  --ddr-cfg INI         DRAMsim3 config .ini (requires -DUSE_DRAMSIM3 build)\n"
      "  --ddr-out DIR         DRAMsim3 output directory (default: .)\n"
      "  --cpu-ghz FLOAT       CPU:DRAM ratio reference in GHz for DRAMsim3 (default: 2.0)\n"
      "  --watchdog N          No-commit deadlock watchdog cycles (0=disable; default: 50000)\n",
      prog);
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  if (argc < 2) {
    print_usage(argv[0]);
    return 1;
  }

  std::string bin_path = argv[1];
  if (bin_path == "-h" || bin_path == "--help") {
    print_usage(argv[0]);
    return 0;
  }

  std::string dtb_path;
  std::string stop_str;
  std::string json_out_path;
  std::string ddr_cfg;
  std::string ddr_out = ".";
  uint64_t ram_lat         = 10;
  uint64_t max_cycles      = 2500000ULL;
  bool     max_cyc_set     = false;
  uint64_t ram_mb          = 16;
  uint64_t load_addr       = RAM_BASE_ADDR;
  uint64_t entry_addr      = RAM_BASE_ADDR;
  bool     entry_set       = false;
  uint64_t warmup_insts    = 0;
  uint64_t measure_insts   = 0;
  bool     nemu_trap       = false;
  bool     tohost_en       = false;
  bool     tohost_auto     = false;
  uint64_t tohost_addr     = 0;
  uint64_t rvfi_sig_stride = 0;
  uint64_t watchdog_cyc    = 50000ULL;
  bool     watchdog_set    = false;
  double   cpu_ghz         = 2.0;
  bool     no_diff         = false;
  bool     iss_only        = false;
  bool     uart_live       = false;
  bool     json_stdout     = false;

  for (int i = 2; i < argc; i++) {
    std::string a = argv[i];
    if      (a == "--ram-lat" && i + 1 < argc)       ram_lat = std::strtoull(argv[++i], nullptr, 10);
    else if (a == "--max-cyc" && i + 1 < argc)       { max_cycles = std::strtoull(argv[++i], nullptr, 10); max_cyc_set = true; }
    else if (a == "--ram-mb" && i + 1 < argc)        ram_mb = std::strtoull(argv[++i], nullptr, 10);
    else if (a == "--load-addr" && i + 1 < argc)     load_addr = std::strtoull(argv[++i], nullptr, 16);
    else if (a == "--entry" && i + 1 < argc)         { entry_addr = std::strtoull(argv[++i], nullptr, 16); entry_set = true; }
    else if (a == "--dtb" && i + 1 < argc)           dtb_path = argv[++i];
    else if (a == "--warmup-insts" && i + 1 < argc)  warmup_insts = std::strtoull(argv[++i], nullptr, 10);
    else if (a == "--measure-insts" && i + 1 < argc) measure_insts = std::strtoull(argv[++i], nullptr, 10);
    else if (a == "--nemu-trap")                     nemu_trap = true;
    else if (a == "--tohost" && i + 1 < argc) {
      std::string v = argv[++i];
      tohost_en = true;
      if (v == "auto") tohost_auto = true;
      else             tohost_addr = std::strtoull(v.c_str(), nullptr, 16);
    }
    else if (a == "--rvfi-sig" && i + 1 < argc)      rvfi_sig_stride = std::strtoull(argv[++i], nullptr, 10);
    else if (a == "--stop-str" && i + 1 < argc)      stop_str = argv[++i];
    else if (a == "--no-diff")                       no_diff = true;
    else if (a == "--iss-only")                      iss_only = true;
    else if (a == "--uart-live")                     uart_live = true;
    else if (a == "--json")                          json_stdout = true;
    else if (a == "--json-out" && i + 1 < argc)      json_out_path = argv[++i];
    else if (a == "--ddr-cfg" && i + 1 < argc)       ddr_cfg = argv[++i];
    else if (a == "--ddr-out" && i + 1 < argc)       ddr_out = argv[++i];
    else if (a == "--cpu-ghz" && i + 1 < argc)       cpu_ghz = std::strtod(argv[++i], nullptr);
    else if (a == "--watchdog" && i + 1 < argc)      { watchdog_cyc = std::strtoull(argv[++i], nullptr, 10); watchdog_set = true; }
    else if (a == "-h" || a == "--help")             { print_usage(argv[0]); return 0; }
    else {
      std::fprintf(stderr, "[ERR] Unknown or incomplete argument: %s\n", a.c_str());
      return 1;
    }
  }

  if (ram_mb == 0 || ram_mb > MAX_RAM_MB) {
    std::fprintf(stderr, "[ERR] --ram-mb %llu out of valid range [1, %llu]\n",
                 (unsigned long long)ram_mb, (unsigned long long)MAX_RAM_MB);
    return 1;
  }
  if (cpu_ghz <= 0.0) {
    std::fprintf(stderr, "[ERR] --cpu-ghz must be positive\n");
    return 1;
  }

  if (!max_cyc_set && (warmup_insts > 0 || measure_insts > 0)) {
    max_cycles = UINT64_MAX;
  } else if (max_cyc_set && max_cycles == 0) {
    max_cycles = UINT64_MAX;
  }

#ifndef USE_DRAMSIM3
  if (!ddr_cfg.empty()) {
    std::fprintf(stderr,
                 "[ERR] --ddr-cfg requires a simulator built with -DUSE_DRAMSIM3 "
                 "(e.g. make sim-soc USE_DRAMSIM3=1 DRAMSIM3_DIR=/path/to/DRAMsim3)\n");
    return 1;
  }
#else
  if (!ddr_cfg.empty() && !watchdog_set) {
    watchdog_cyc = 200000ULL;
  }
#endif
  (void)watchdog_set;

  // Load image bytes (raw / .gz / .zst)
  std::vector<uint8_t> img;
  std::string img_comp_fmt;
  if (!load_image_bytes(bin_path, img, img_comp_fmt)) {
    return 1;
  }

  uint64_t ram_bytes = ram_mb * 1024ULL * 1024ULL;
  std::vector<uint8_t> rtl_rom(4096, 0);
  std::vector<uint8_t> rtl_ram((size_t)ram_bytes, 0);
  uint64_t max_loaded_end = 0;
  std::string img_kind = "bin";

  if (is_elf64_image(img)) {
    img_kind = "elf64";
    uint64_t elf_entry = RAM_BASE_ADDR;
    uint64_t sym_tohost = 0;
    bool sym_found = false;
    if (!load_elf64_into_ram(img, rtl_ram, elf_entry, max_loaded_end,
                             tohost_auto, sym_tohost, sym_found)) {
      return 1;
    }
    if (!entry_set) entry_addr = elf_entry;
    if (tohost_auto) {
      if (!sym_found) {
        std::fprintf(stderr, "[ERR] --tohost auto requested, but ELF has no 'tohost' symbol\n");
        return 1;
      }
      tohost_addr = sym_tohost;
    }
  } else {
    if (tohost_auto) {
      std::fprintf(stderr, "[ERR] --tohost auto requires an ELF64 image; pass --tohost <hex> for raw binaries\n");
      return 1;
    }
    if (load_addr < RAM_BASE_ADDR || (uint64_t)img.size() > ram_bytes ||
        (load_addr - RAM_BASE_ADDR) > ram_bytes - (uint64_t)img.size()) {
      std::fprintf(stderr,
                   "[ERR] Image (%zu bytes at 0x%llx) exceeds RAM (%llu bytes at 0x%llx)\n",
                   img.size(), (unsigned long long)load_addr,
                   (unsigned long long)ram_bytes, (unsigned long long)RAM_BASE_ADDR);
      return 1;
    }
    uint64_t off = load_addr - RAM_BASE_ADDR;
    if (!img.empty()) {
      std::memcpy(&rtl_ram[(size_t)off], img.data(), img.size());
    }
    max_loaded_end = off + (uint64_t)img.size();
    if (!entry_set) entry_addr = load_addr;
  }

  // Release temporary raw/decompressed image buffer before allocating ISS / DUT
  img.clear();
  img.shrink_to_fit();

  // Construct Golden ISS (only 4 KiB RAM allocated under --no-diff to keep host RSS minimal)
  Rv64Iss iss((no_diff && !iss_only) ? 4096ULL : (size_t)ram_bytes);

  // Build BootROM trampoline at 0x0000_1000
  uint64_t dtb_addr = 0;
  if (!dtb_path.empty()) {
    if (ram_bytes < 0x00200000ULL) {
      std::fprintf(stderr, "[ERR] RAM must be >= 2 MiB when using --dtb\n");
      return 1;
    }
    dtb_addr = RAM_BASE_ADDR + ram_bytes - 0x00100000ULL;
    std::ifstream dfs(dtb_path, std::ios::binary | std::ios::ate);
    if (!dfs) {
      std::fprintf(stderr, "[ERR] Cannot open DTB %s\n", dtb_path.c_str());
      return 1;
    }
    std::streamoff dsize_s = dfs.tellg();
    if (dsize_s < 0) return 1;
    uint64_t dsize = (uint64_t)dsize_s;
    uint64_t dtb_off = dtb_addr - RAM_BASE_ADDR;
    if (dsize > 0x00100000ULL || dtb_off < max_loaded_end) {
      std::fprintf(stderr, "[ERR] DTB %llu bytes overlaps loaded image or exceeds 1 MiB slot\n",
                   (unsigned long long)dsize);
      return 1;
    }
    dfs.seekg(0);
    dfs.read(reinterpret_cast<char*>(&rtl_ram[(size_t)dtb_off]), (std::streamsize)dsize);
  }

  if (!dtb_path.empty() || entry_addr != RAM_BASE_ADDR) {
    // Generalized 64-bit BootROM trampoline at 0x0000_1000:
    //   0x1000: csrr  a0, mhartid       (0xF1402573)
    //   0x1004: auipc t1, 0             (0x00000317) -> t1 = 0x1004
    //   0x1008: ld    a1, 0x1c(t1)      (0x01C33583) -> a1 = *(uint64_t*)0x1020 = dtb_addr
    //   0x100c: ld    t0, 0x24(t1)      (0x02433283) -> t0 = *(uint64_t*)0x1028 = entry_addr
    //   0x1010: jr    t0                (0x00028067)
    const uint32_t stub[5] = {
      0xF1402573U, 0x00000317U, 0x01C33583U, 0x02433283U, 0x00028067U
    };
    std::memcpy(&rtl_rom[0], stub, sizeof(stub));
    std::memcpy(&rtl_rom[0x20], &dtb_addr,   sizeof(dtb_addr));
    std::memcpy(&rtl_rom[0x28], &entry_addr, sizeof(entry_addr));
  } else {
    // Preserve exact 3-instruction default BootROM for canonical regression tests
    rtl_rom = iss.bootrom;
  }

  if (!no_diff || iss_only) {
    iss.bootrom = rtl_rom;
    std::memcpy(iss.ram.data(), rtl_ram.data(), (size_t)ram_bytes);
  }

  // Optional --iss-only fast execution path
  if (iss_only) {
    iss.uart_echo = uart_live;
    for (uint64_t step = 1; step <= max_cycles; step++) {
      Rv64Step st = iss.step();
      if (nemu_trap && st.insn == NEMU_TRAP_INSN) {
        std::fprintf(stderr, "\n[ISS-ONLY PASS] insts=%llu reason=nemu_trap\n",
                     (unsigned long long)step);
        return 0;
      }
      if (tohost_en && tohost_addr >= RAM_BASE_ADDR &&
          (tohost_addr - RAM_BASE_ADDR) + 8ULL <= (uint64_t)iss.ram.size()) {
        uint64_t th_val = 0;
        std::memcpy(&th_val, &iss.ram[(size_t)(tohost_addr - RAM_BASE_ADDR)], 8);
        if ((th_val & 1ULL) != 0ULL) {
          uint64_t code = th_val >> 1;
          std::fprintf(stderr, "\n[ISS-ONLY %s] insts=%llu tohost=0x%llx exit=%llu\n",
                       (code == 0 ? "PASS" : "FAIL"),
                       (unsigned long long)step, (unsigned long long)th_val,
                       (unsigned long long)code);
          return (code == 0) ? 0 : (int)((code & 0x7FULL) ? (code & 0x7FULL) : 4);
        }
      }
      bool stop_hit = !stop_str.empty() && (iss.uart_tx_buf.find(stop_str) != std::string::npos);
      if (iss.halted || stop_hit) {
        std::fprintf(stderr, "\n[ISS-ONLY PASS] insts=%llu exit=0x%llx stop_hit=%d\n",
                     (unsigned long long)step, (unsigned long long)iss.exit_code, (int)stop_hit);
        return (stop_hit || iss.exit_code == 0x5555ULL) ? 0 : 4;
      }
    }
    std::fprintf(stderr, "\n[ISS-ONLY MAX] insts=%llu pc=0x%016llx mode=%u\n",
                 (unsigned long long)max_cycles, (unsigned long long)iss.pc, (unsigned)iss.priv);
    return 5;
  }

  // Optional DRAMsim3 Memory System
  std::deque<BurstReadJob> rd_q;
  uint64_t cyc = 0;
#ifdef USE_DRAMSIM3
  dramsim3::MemorySystem* ddr = nullptr;
  std::unordered_map<uint64_t, std::deque<BurstReadJob>> ddr_pending_reads;
  uint64_t ddr_writes_pending = 0;
  double dram_period_ns = 0.0;
  double cpu_period_ns  = 1.0 / cpu_ghz;
  double dram_time_acc  = 0.0;
  if (!ddr_cfg.empty()) {
    ddr = dramsim3::GetMemorySystem(
        ddr_cfg, ddr_out,
        [&](uint64_t addr) {
          uint64_t line = addr & ~0x3FULL;
          auto it = ddr_pending_reads.find(line);
          if (it != ddr_pending_reads.end() && !it->second.empty()) {
            BurstReadJob j = it->second.front();
            it->second.pop_front();
            if (it->second.empty()) ddr_pending_reads.erase(it);
            j.ready_cyc = cyc;
            rd_q.push_back(j);
          }
        },
        [&](uint64_t /*addr*/) {
          if (ddr_writes_pending > 0) ddr_writes_pending--;
        });
    dram_period_ns = ddr->GetTCK();
  }
#endif

  auto* dut = new Vvela_soc_top();
  dut->clk_i           = 0;
  dut->rst_ni          = 0;
  dut->ram_req_ready_i = 1;
  dut->uart_rx_valid_i = 0;
  dut->uart_rx_byte_i  = 0;
  for (int i = 0; i < 5; i++) dut->ram_rsp_i[i] = 0;

  auto tick = [&]() {
    dut->clk_i = 1;
    dut->eval();
    dut->clk_i = 0;
    dut->eval();
  };

  for (int i = 0; i < 6; i++) tick();
  dut->rst_ni = 1;
  dut->eval();

  std::string uart_log;
  uint64_t total_inst = 0;
  uint64_t commit_hist[5] = {0, 0, 0, 0, 0};
  uint64_t stall_watch = 0;
  uint64_t rvfi_sig = 0xcbf29ce484222325ULL; // FNV-1a 64-bit offset basis
  struct LogEnt { uint64_t cyc, pc, npc, rd_val; uint32_t insn; uint8_t rd; bool trap; };
  LogEnt ring[32]{};
  int ring_idx = 0;

  PerfTracker perf{};
  PerfCounters warmup_snap{};
  bool warmup_done   = (warmup_insts == 0);
  bool nemu_trap_hit = false;
  bool tohost_hit    = false;
  uint64_t tohost_val = 0;
  bool measure_done  = false;
  uint64_t shadow_gpr[32]{};

  auto emit_and_cleanup = [&](const std::string& stop_reason, bool pass_ok, int exit_rc) -> int {
    perf.sample(dut, total_inst, cyc, commit_hist[4]);
    PerfCounters cur = perf.acc;
    PerfCounters d   = warmup_done ? perf_delta(cur, warmup_snap) : cur;

    double overall_ipc = (cyc > 0) ? ((double)total_inst / (double)cyc) : 0.0;
    double m_ipc       = (d.cyc > 0) ? ((double)d.insts / (double)d.cyc) : 0.0;
    double m_cpi       = (d.insts > 0) ? ((double)d.cyc / (double)d.insts) : 0.0;
    double ki          = (d.insts > 0) ? ((double)d.insts / 1000.0) : 0.0;
    double br_mpki     = (ki > 0.0) ? ((double)d.br_mispred / ki) : 0.0;
    double l1i_mpki    = (ki > 0.0) ? ((double)d.ic_miss    / ki) : 0.0;
    double l1d_mpki    = (ki > 0.0) ? ((double)d.dc_miss    / ki) : 0.0;
    double l2_mpki     = (ki > 0.0) ? ((double)d.l2_miss    / ki) : 0.0;
    double br_acc      = (cur.br_total > 0)
                         ? (100.0 * (double)(cur.br_total - cur.br_mispred) / (double)cur.br_total)
                         : 100.0;
    double m_br_acc    = (d.br_total > 0)
                         ? (100.0 * (double)(d.br_total - d.br_mispred) / (double)d.br_total)
                         : 100.0;
    auto pct = [&](uint64_t v) -> double {
      return (d.cyc > 0) ? (100.0 * (double)v / (double)d.cyc) : 0.0;
    };

    char sig_hex[32];
    std::snprintf(sig_hex, sizeof(sig_hex), "0x%016llx", (unsigned long long)rvfi_sig);
    char exit_hex[32];
    uint64_t reported_exit = tohost_hit ? tohost_val : (uint64_t)dut->exit_code_o;
    std::snprintf(exit_hex, sizeof(exit_hex), "0x%llx", (unsigned long long)reported_exit);

    if (json_stdout || !json_out_path.empty()) {
      std::ostringstream oss;
      oss.setf(std::ios::fixed);
      oss << "{"
          << "\"bin\":\"" << json_escape(bin_path) << "\","
          << "\"image_format\":\"" << img_comp_fmt << ":" << img_kind << "\","
          << "\"pass\":" << (pass_ok ? "true" : "false") << ","
          << "\"stop_reason\":\"" << stop_reason << "\","
          << "\"exit_code\":\"" << exit_hex << "\","
          << "\"ram_mb\":" << ram_mb << ","
          << "\"ram_lat\":" << ram_lat << ","
          << "\"dramsim3\":" << (!ddr_cfg.empty() ? "true" : "false") << ","
          << "\"insts\":" << total_inst << ","
          << "\"cyc\":" << cyc << ",";
      oss.precision(6);
      oss << "\"ipc\":" << overall_ipc << ","
          << "\"warmup_target\":" << warmup_insts << ","
          << "\"warmup_reached\":" << (warmup_done ? "true" : "false") << ","
          << "\"measure_insts\":" << d.insts << ","
          << "\"measure_cycles\":" << d.cyc << ","
          << "\"measure_ipc\":" << m_ipc << ","
          << "\"measure_cpi\":" << m_cpi << ","
          << "\"branch_mpki\":" << br_mpki << ","
          << "\"l1i_mpki\":" << l1i_mpki << ","
          << "\"l1d_mpki\":" << l1d_mpki << ","
          << "\"l2_mpki\":" << l2_mpki << ","
          << "\"commit_4w_cyc\":" << d.commit_4w << ","
          << "\"rvfi_sig\":\"" << sig_hex << "\","
          << "\"commit_hist\":[" << commit_hist[0] << "," << commit_hist[1] << ","
          << commit_hist[2] << "," << commit_hist[3] << "," << commit_hist[4] << "],"
          << "\"ic_hit\":" << cur.ic_hit << ",\"ic_miss\":" << cur.ic_miss << ","
          << "\"dc_hit\":" << cur.dc_hit << ",\"dc_miss\":" << cur.dc_miss << ",\"dc_wb\":" << cur.dc_wb << ","
          << "\"br_total\":" << cur.br_total << ",\"br_mispred\":" << cur.br_mispred << ",";
      oss.precision(2);
      oss << "\"br_acc_pct\":" << br_acc << ","
          << "\"measure_br_acc_pct\":" << m_br_acc << ","
          << "\"mem_viol\":" << cur.mem_viol << ",\"mem_replay\":" << cur.mem_replay << ","
          << "\"stlf_fast\":" << cur.stlf_fast << ",\"pref_issued\":" << cur.pref_issued << ","
          << "\"fe_empty\":" << cur.fe_empty << ",\"fe_partial\":" << cur.fe_partial << ","
          << "\"stall_rob\":" << cur.stall_rob << ",\"stall_iq_int\":" << cur.stall_iq_int << ","
          << "\"stall_iq_mem\":" << cur.stall_iq_mem << ",\"stall_lq_sq\":" << cur.stall_lq_sq << ","
          << "\"stall_fl_chk\":" << cur.stall_fl_chk << ","
          << "\"bpu_s1_hit\":" << cur.s1_hit << ",\"bpu_s2_ovrd\":" << cur.s2_ovrd << ","
          << "\"bpu_s3_ovrd\":" << cur.s3_ovrd << ",\"bpu_runlts_flip\":" << cur.runlts_flip << ","
          << "\"ic_pref_hit\":" << cur.ic_pref_hit << ",\"dc_coalesce\":" << cur.dc_coalesce << ","
          << "\"l2_hit\":" << cur.l2_hit << ",\"l2_miss\":" << cur.l2_miss << ",\"l2_wb\":" << cur.l2_wb << ","
          << "\"l2_pref\":" << cur.l2_pref << ",\"l2_pref_hit\":" << cur.l2_pref_hit << ","
          << "\"stall_shares\":{"
          << "\"fe_empty_pct\":" << pct(d.fe_empty) << ","
          << "\"fe_partial_pct\":" << pct(d.fe_partial) << ","
          << "\"rob_pct\":" << pct(d.stall_rob) << ","
          << "\"iq_int_pct\":" << pct(d.stall_iq_int) << ","
          << "\"iq_mem_pct\":" << pct(d.stall_iq_mem) << ","
          << "\"lq_sq_pct\":" << pct(d.stall_lq_sq) << ","
          << "\"fl_chk_pct\":" << pct(d.stall_fl_chk) << ","
          << "\"commit_4w_pct\":" << pct(d.commit_4w) << "},"
          << "\"measure_counters\":{"
          << "\"ic_hit\":" << d.ic_hit << ",\"ic_miss\":" << d.ic_miss << ",\"ic_pref_hit\":" << d.ic_pref_hit << ","
          << "\"dc_hit\":" << d.dc_hit << ",\"dc_miss\":" << d.dc_miss << ",\"dc_wb\":" << d.dc_wb << ",\"dc_coalesce\":" << d.dc_coalesce << ","
          << "\"l2_hit\":" << d.l2_hit << ",\"l2_miss\":" << d.l2_miss << ",\"l2_wb\":" << d.l2_wb << ",\"l2_pref\":" << d.l2_pref << ",\"l2_pref_hit\":" << d.l2_pref_hit << ","
          << "\"br_total\":" << d.br_total << ",\"br_mispred\":" << d.br_mispred << ","
          << "\"mem_viol\":" << d.mem_viol << ",\"mem_replay\":" << d.mem_replay << ",\"stlf_fast\":" << d.stlf_fast << ",\"pref_issued\":" << d.pref_issued << ","
          << "\"fe_empty\":" << d.fe_empty << ",\"fe_partial\":" << d.fe_partial << ","
          << "\"stall_rob\":" << d.stall_rob << ",\"stall_iq_int\":" << d.stall_iq_int << ",\"stall_iq_mem\":" << d.stall_iq_mem << ",\"stall_lq_sq\":" << d.stall_lq_sq << ",\"stall_fl_chk\":" << d.stall_fl_chk << ","
          << "\"s1_hit\":" << d.s1_hit << ",\"s2_ovrd\":" << d.s2_ovrd << ",\"s3_ovrd\":" << d.s3_ovrd << ",\"runlts_flip\":" << d.runlts_flip << "},"
          << "\"uart\":\"" << json_escape(uart_log) << "\",\"diff_err\":0}\n";
      std::string jstr = oss.str();
      if (json_stdout) std::fputs(jstr.c_str(), stdout);
      if (!json_out_path.empty()) {
        std::ofstream jfs(json_out_path, std::ios::binary);
        if (!jfs) {
          std::fprintf(stderr, "[ERR] Cannot write --json-out file %s\n", json_out_path.c_str());
          exit_rc = 1;
        } else {
          jfs << jstr;
        }
      }
    } else {
      std::printf(
          "[VELA SOC %s] bin=%s reason=%s exit=%s insts=%llu cyc=%llu IPC=%.3f "
          "mIPC=%.3f MPKI[br=%.2f l1i=%.2f l1d=%.2f l2=%.2f] "
          "br=%llu/%llu(%.1f%%) dc=%llu/%llu(wb=%llu coal=%llu) icP=%llu "
          "L2[h=%llu m=%llu wb=%llu p=%llu ph=%llu] "
          "BPU[s1=%llu s2o=%llu s3o=%llu rf=%llu] "
          "TMAM[feE=%llu feP=%llu rob=%llu iqI=%llu iqM=%llu lqsq=%llu fl=%llu] diff_err=0\n",
          pass_ok ? "RVFI PASS" : "FAIL",
          bin_path.c_str(), stop_reason.c_str(), exit_hex,
          (unsigned long long)total_inst, (unsigned long long)cyc, overall_ipc,
          m_ipc, br_mpki, l1i_mpki, l1d_mpki, l2_mpki,
          (unsigned long long)(cur.br_total - cur.br_mispred), (unsigned long long)cur.br_total, br_acc,
          (unsigned long long)cur.dc_hit, (unsigned long long)cur.dc_miss,
          (unsigned long long)cur.dc_wb, (unsigned long long)cur.dc_coalesce,
          (unsigned long long)cur.ic_pref_hit,
          (unsigned long long)cur.l2_hit, (unsigned long long)cur.l2_miss,
          (unsigned long long)cur.l2_wb, (unsigned long long)cur.l2_pref,
          (unsigned long long)cur.l2_pref_hit,
          (unsigned long long)cur.s1_hit, (unsigned long long)cur.s2_ovrd,
          (unsigned long long)cur.s3_ovrd, (unsigned long long)cur.runlts_flip,
          (unsigned long long)cur.fe_empty, (unsigned long long)cur.fe_partial,
          (unsigned long long)cur.stall_rob, (unsigned long long)cur.stall_iq_int,
          (unsigned long long)cur.stall_iq_mem, (unsigned long long)cur.stall_lq_sq,
          (unsigned long long)cur.stall_fl_chk);
    }

#ifdef USE_DRAMSIM3
    if (ddr) {
      ddr->PrintStats();
      delete ddr;
      ddr = nullptr;
    }
#endif
    delete dut;
    return exit_rc;
  };

  while (cyc < max_cycles) {
    ++cyc;
    // Periodic 64-bit hardware counter rollover protection (every 65536 cycles)
    if ((cyc & 0xFFFFULL) == 0ULL) {
      perf.sample(dut, total_inst, cyc, commit_hist[4]);
    }

    // 1. Sample memory request BEFORE rising edge
    const uint32_t* req_w = dut->ram_req_o;
    bool     req_valid = get_bits(req_w, 191, 1) != 0;
    bool     req_we    = get_bits(req_w, 190, 1) != 0;
    bool     req_burst = get_bits(req_w, 189, 1) != 0;
    uint8_t  req_id    = (uint8_t)get_bits(req_w, 185, 4);
    uint64_t req_addr  = get_bits(req_w, 145, 40);
    uint64_t req_wlo   = get_bits(req_w,  17, 64);
    uint64_t req_whi   = get_bits(req_w,  81, 64);
    uint16_t req_wstrb = (uint16_t)get_bits(req_w, 1, 16);
    bool     req_wlast = get_bits(req_w,   0,  1) != 0;

#ifdef USE_DRAMSIM3
    if (ddr) {
      bool can_accept = true;
      if (req_valid && req_addr >= RAM_BASE_ADDR) {
        if (!req_we) {
          can_accept = ddr->WillAcceptTransaction(req_addr & ~0x3FULL, false);
        } else if (!req_burst || req_wlast) {
          can_accept = ddr->WillAcceptTransaction(req_addr & ~0x3FULL, true);
        }
      }
      dut->ram_req_ready_i = can_accept ? 1 : 0;
      dut->eval();
    } else {
      dut->ram_req_ready_i = 1;
    }
#else
    dut->ram_req_ready_i = 1;
#endif

    // Accept memory request
    if (req_valid && dut->ram_req_ready_i) {
      if (req_we) {
        write_mem128(rtl_ram, req_addr, req_wlo, req_whi, req_wstrb);
        if (tohost_en && ((req_addr & ~0xFULL) == (tohost_addr & ~0xFULL))) {
          uint16_t mask = (tohost_addr & 8ULL) ? 0xFF00U : 0x00FFU;
          if ((req_wstrb & mask) != 0 &&
              tohost_addr >= RAM_BASE_ADDR &&
              (tohost_addr - RAM_BASE_ADDR) + 8ULL <= ram_bytes) {
            uint64_t val = 0;
            std::memcpy(&val, &rtl_ram[(size_t)(tohost_addr - RAM_BASE_ADDR)], 8);
            if ((val & 1ULL) != 0ULL) {
              tohost_hit = true;
              tohost_val = val;
            }
          }
        }
#ifdef USE_DRAMSIM3
        if (ddr && req_addr >= RAM_BASE_ADDR && (!req_burst || req_wlast)) {
          ddr->AddTransaction(req_addr & ~0x3FULL, true);
          ddr_writes_pending++;
        }
#endif
      } else {
        BurstReadJob j{};
        j.id          = req_id;
        j.addr        = req_addr & ~0xFULL;
        j.beats_total = req_burst ? 4 : 1;
        j.beat_sent   = 0;
#ifdef USE_DRAMSIM3
        if (ddr && req_addr >= RAM_BASE_ADDR) {
          uint64_t line = req_addr & ~0x3FULL;
          j.ready_cyc = UINT64_MAX;
          ddr_pending_reads[line].push_back(j);
          ddr->AddTransaction(line, false);
        } else {
          j.ready_cyc = cyc + (req_addr < RAM_BASE_ADDR ? 1ULL : ram_lat);
          rd_q.push_back(j);
        }
#else
        j.ready_cyc = cyc + ram_lat;
        rd_q.push_back(j);
#endif
      }
    }

    // Sample UART TX pulse
    if (dut->uart_tx_valid_o) {
      char ch = (char)dut->uart_tx_byte_o;
      uart_log.push_back(ch);
      if (uart_live) {
        std::fputc(ch, stdout);
        std::fflush(stdout);
      }
    }

    // Sample 4-Wide RVFI BEFORE clock edge
    RtlRvfi rv[4];
    int n_retire = 0;
    for (int lane = 0; lane < 4; lane++) {
      rv[lane] = unpack_rvfi(dut->rvfi_o, lane);
      if (rv[lane].valid) n_retire++;
    }

    // Lockstep compare / rolling signature / warmup-measure / NEMU trap / tohost check
    for (int lane = 0; lane < 4; lane++) {
      if (!rv[lane].valid) continue;

      if (nemu_trap && rv[lane].insn == NEMU_TRAP_INSN) {
        nemu_trap_hit = true;
        break;
      }

      ring[ring_idx] = {cyc, rv[lane].pc_rdata, rv[lane].pc_wdata, rv[lane].rd_wdata,
                        rv[lane].insn, rv[lane].rd_addr, rv[lane].trap};
      ring_idx = (ring_idx + 1) & 31;

      if (tohost_en && !tohost_hit) {
        if (rv[lane].mem_wmask != 0 && rv[lane].mem_addr == tohost_addr &&
            (rv[lane].mem_wdata & 1ULL) != 0ULL) {
          tohost_hit = true;
          tohost_val = rv[lane].mem_wdata;
        } else if (check_rvfi_tohost_store(rv[lane], shadow_gpr, tohost_addr, tohost_val)) {
          tohost_hit = true;
        }
      }
      if (!rv[lane].trap && rv[lane].rd_dom == 0 && rv[lane].rd_addr != 0) {
        shadow_gpr[rv[lane].rd_addr] = rv[lane].rd_wdata;
      }

      rvfi_sig_update(rvfi_sig, rv[lane]);

      if (!no_diff) {
        Rv64Step st = iss.step();

        // Sync volatile counters (mcycle / minstret / time / CLINT mtime / seed)
        if (st.csr_volatile && !rv[lane].trap) {
          if (st.rd_dom == 1) {
            iss.f[rv[lane].rd_addr] = rv[lane].rd_wdata;
            st.rd_wdata             = rv[lane].rd_wdata;
          } else if (rv[lane].rd_addr != 0) {
            iss.x[rv[lane].rd_addr] = rv[lane].rd_wdata;
            st.rd_wdata             = rv[lane].rd_wdata;
          }
        }

        bool mismatch = false;
        if (rv[lane].pc_rdata != st.pc_rdata) mismatch = true;
        if (rv[lane].pc_wdata != st.pc_wdata) mismatch = true;
        if (rv[lane].trap     != st.trap)     mismatch = true;
        if (rv[lane].mode     != st.mode)     mismatch = true;
        if (rv[lane].v_mode   != st.v_mode)   mismatch = true;
        if (!rv[lane].trap) {
          bool rtl_fp = (rv[lane].rd_dom == 1);
          bool iss_fp = (st.rd_dom == 1);
          if (rtl_fp != iss_fp) mismatch = true;
          if (rv[lane].rd_addr != st.rd_addr) mismatch = true;
          if (rv[lane].fflags  != st.fflags)  mismatch = true;
          if (!st.csr_volatile && (iss_fp || rv[lane].rd_addr != 0) &&
              rv[lane].rd_wdata != st.rd_wdata) {
            mismatch = true;
          }
        }

        if (mismatch) {
          std::fprintf(stderr,
              "\n[VELA RVFI DIFF MISMATCH] cyc=%llu order=%llu lane=%d bin=%s\n"
              "  RTL: pc=0x%016llx next_pc=0x%016llx insn=0x%08x trap=%d mode=%u v=%d rd=%c%u val=0x%016llx fflags=0x%02x\n"
              "  ISS: pc=0x%016llx next_pc=0x%016llx insn=0x%08x trap=%d mode=%u v=%d rd=%c%u val=0x%016llx fflags=0x%02x\n",
              (unsigned long long)cyc, (unsigned long long)rv[lane].order, lane, bin_path.c_str(),
              (unsigned long long)rv[lane].pc_rdata, (unsigned long long)rv[lane].pc_wdata,
              rv[lane].insn, (int)rv[lane].trap, rv[lane].mode, (int)rv[lane].v_mode,
              (rv[lane].rd_dom == 1 ? 'f' : 'x'), rv[lane].rd_addr,
              (unsigned long long)rv[lane].rd_wdata, rv[lane].fflags,
              (unsigned long long)st.pc_rdata, (unsigned long long)st.pc_wdata,
              st.insn, (int)st.trap, st.mode, (int)st.v_mode,
              (st.rd_dom == 1 ? 'f' : 'x'), st.rd_addr,
              (unsigned long long)st.rd_wdata, st.fflags);
          std::fprintf(stderr, "  Recent retired instructions:\n");
          for (int k = 0; k < 16; k++) {
            const auto& e = ring[(ring_idx - 16 + k) & 31];
            if (e.cyc != 0) {
              std::fprintf(stderr, "    cyc=%6llu pc=0x%016llx -> 0x%016llx insn=0x%08x rd=x%-2u val=0x%016llx trap=%d\n",
                  (unsigned long long)e.cyc, (unsigned long long)e.pc, (unsigned long long)e.npc,
                  e.insn, e.rd, (unsigned long long)e.rd_val, (int)e.trap);
            }
          }
#ifdef USE_DRAMSIM3
          if (ddr) delete ddr;
#endif
          delete dut;
          return 2;
        }

        // Immediate tohost watchpoint via lockstep architectural memory
        if (tohost_en && !tohost_hit && tohost_addr >= RAM_BASE_ADDR &&
            (tohost_addr - RAM_BASE_ADDR) + 8ULL <= (uint64_t)iss.ram.size()) {
          uint64_t th_val = 0;
          std::memcpy(&th_val, &iss.ram[(size_t)(tohost_addr - RAM_BASE_ADDR)], 8);
          if ((th_val & 1ULL) != 0ULL) {
            tohost_hit = true;
            tohost_val = th_val;
          }
        }
      }

      total_inst++;
      if (rvfi_sig_stride > 0 && (total_inst % rvfi_sig_stride) == 0ULL) {
        std::fprintf(stderr, "[RVFI-SIG] insts=%llu cyc=%llu pc=0x%016llx sig=0x%016llx\n",
                     (unsigned long long)total_inst, (unsigned long long)cyc,
                     (unsigned long long)rv[lane].pc_rdata, (unsigned long long)rvfi_sig);
      }

      if (!warmup_done && total_inst >= warmup_insts) {
        perf.sample(dut, total_inst, cyc, commit_hist[4] + (n_retire == 4 ? 1ULL : 0ULL));
        warmup_snap = perf.acc;
        warmup_done = true;
      }
      if (measure_insts > 0 && warmup_done && total_inst >= (warmup_insts + measure_insts)) {
        measure_done = true;
        break;
      }
    }

    commit_hist[n_retire]++;
    if (n_retire > 0) stall_watch = 0;
    else              stall_watch++;

    if (nemu_trap_hit) {
      return emit_and_cleanup("nemu_trap", true, 0);
    }
    if (tohost_hit) {
      uint64_t code = tohost_val >> 1;
      bool ok = (code == 0);
      int rc = ok ? 0 : (int)((code & 0x7FULL) ? (code & 0x7FULL) : 4);
      return emit_and_cleanup("tohost", ok, rc);
    }
    if (measure_done) {
      return emit_and_cleanup("measure_insts", true, 0);
    }

    if (watchdog_cyc > 0 && stall_watch > watchdog_cyc) {
      std::fprintf(stderr,
                   "[VELA TIMEOUT/DEADLOCK] No commit for %llu cycles at cyc=%llu "
                   "(total_inst=%llu, last_iss_pc=0x%llx)\n",
                   (unsigned long long)watchdog_cyc, (unsigned long long)cyc,
                   (unsigned long long)total_inst, (unsigned long long)iss.pc);
#ifdef USE_DRAMSIM3
      if (ddr) delete ddr;
#endif
      delete dut;
      return 3;
    }

    // 2. Drive next cycle's RAM burst response (one beat/cycle, out-of-order ready jobs)
    for (int i = 0; i < 5; i++) dut->ram_rsp_i[i] = 0;
    for (auto it = rd_q.begin(); it != rd_q.end(); ++it) {
      if (cyc >= it->ready_cyc) {
        uint64_t beat_addr = it->addr + (uint64_t)(it->beat_sent * 16);
        uint64_t lo = 0, hi = 0;
        bool err = false;
        read_mem128(rtl_rom, rtl_ram, beat_addr, lo, hi, err);
        bool rlast = (it->beat_sent + 1 == it->beats_total);
        set_bits(dut->ram_rsp_i, 134,  1, 1);
        set_bits(dut->ram_rsp_i, 130,  4, it->id);
        set_bits(dut->ram_rsp_i,   2, 64, lo);
        set_bits(dut->ram_rsp_i,  66, 64, hi);
        set_bits(dut->ram_rsp_i,   1,  1, rlast ? 1 : 0);
        set_bits(dut->ram_rsp_i,   0,  1, err ? 1 : 0);
        it->beat_sent++;
        if (rlast) rd_q.erase(it);
        break;
      }
    }

    // 3. Advance clock (+ DRAMsim3 clock ticks at CPU:DRAM ratio)
    tick();
#ifdef USE_DRAMSIM3
    if (ddr) {
      dram_time_acc += cpu_period_ns;
      while (dram_time_acc >= dram_period_ns) {
        ddr->ClockTick();
        dram_time_acc -= dram_period_ns;
      }
    }
#endif

    // 4. Check SysCon halt OR --stop-str match
    bool stop_hit = !stop_str.empty() && (uart_log.find(stop_str) != std::string::npos);
    if (dut->halt_o || stop_hit) {
      bool ok = stop_hit || (dut->exit_code_o == 0x5555ULL);
      return emit_and_cleanup(stop_hit ? "stop_str" : "syscon_halt", ok, ok ? 0 : 4);
    }
  }

  std::fprintf(stderr, "[VELA MAX_CYCLES EXCEEDED] cyc=%llu insts=%llu\n",
               (unsigned long long)max_cycles, (unsigned long long)total_inst);
  for (int k = 0; k < 8; k++) {
    const auto& e = ring[(ring_idx - 8 + k) & 31];
    if (e.cyc != 0) {
      std::fprintf(stderr, "  cyc=%6llu pc=0x%016llx -> 0x%016llx insn=0x%08x rd=x%-2u val=0x%016llx trap=%d\n",
          (unsigned long long)e.cyc, (unsigned long long)e.pc, (unsigned long long)e.npc,
          e.insn, e.rd, (unsigned long long)e.rd_val, (int)e.trap);
    }
  }
#ifdef USE_DRAMSIM3
  if (ddr) delete ddr;
#endif
  delete dut;
  return 5;
}

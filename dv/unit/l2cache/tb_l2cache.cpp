// SPDX-License-Identifier: MIT
// Unit Testbench for vela_l2cache (Coherence-Ready Unified L2 Cache)
// Verifies all 5 required suites:
//   1. Read / Writeback / PTW / BootROM / Partial-WB RFO / Dirty Victim Eviction
//   2. 4-MSHR Non-Blocking Out-of-Order Concurrency + Hit-Under-Miss
//   3. Coherence Snoop/Probe FSM (TO_N / TO_B / COPYBACK) + L1 Snoop Filter + MSHR-Snoop Race
//   4. DRRIP vs Tree-PLRU Streaming-vs-Hot-Set Thrash Protection
//   5. Best-Offset Hardware Prefetcher (BOP): +2/+3 Learning, 4 KiB Page Guard, Bad-Prefetch Throttling

#include "Vvela_l2cache.h"
#include "verilated.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <unordered_map>
#include <vector>

#ifndef TB_DRRIP_MODE
#define TB_DRRIP_MODE 1
#endif

#ifndef TB_BOP_MODE
#define TB_BOP_MODE 1
#endif

// ============================================================================
// Bit-Packing Helpers (matching rtl/inc/vela_mem_defs.svh)
// ============================================================================
static uint64_t get_bits(const uint32_t* w, int lsb, int width) {
  uint64_t res = 0;
  for (int i = 0; i < width; i++) {
    int b = lsb + i;
    if ((w[b >> 5] >> (b & 31)) & 1u) res |= (1ULL << i);
  }
  return res;
}

static void set_bits(uint32_t* w, int lsb, int width, uint64_t val) {
  for (int i = 0; i < width; i++) {
    int b = lsb + i;
    if ((val >> i) & 1ULL) w[b >> 5] |=  (1u << (b & 31));
    else                   w[b >> 5] &= ~(1u << (b & 31));
  }
}

struct BurstReq {
  bool     valid = false;
  bool     we    = false;
  bool     burst = false;
  uint8_t  id    = 0;
  uint64_t addr  = 0;
  uint64_t wlo   = 0;
  uint64_t whi   = 0;
  uint16_t wstrb = 0;
  bool     wlast = false;
};

struct BurstRsp {
  bool     valid = false;
  uint8_t  id    = 0;
  uint64_t rlo   = 0;
  uint64_t rhi   = 0;
  bool     rlast = false;
  bool     err   = false;
};

struct SnoopReq {
  bool     valid = false;
  uint8_t  op    = 0; // 1=TO_N, 2=TO_B, 3=COPYBACK
  uint64_t paddr = 0;
  uint8_t  id    = 0;
};

struct SnoopRsp {
  bool     valid    = false;
  uint8_t  id       = 0;
  bool     hit      = false;
  bool     has_data = false;
  uint64_t rlo      = 0;
  uint64_t rhi      = 0;
  bool     rlast    = false;
};

struct BackInv {
  bool     valid  = false;
  bool     inv_ic = false;
  bool     inv_dc = false;
  uint64_t paddr  = 0;
};

static void pack_cpu_req(uint32_t* dst, const BurstReq& r) {
  for (int i = 0; i < 6; i++) dst[i] = 0;
  set_bits(dst, 191,  1, r.valid ? 1 : 0);
  set_bits(dst, 190,  1, r.we    ? 1 : 0);
  set_bits(dst, 189,  1, r.burst ? 1 : 0);
  set_bits(dst, 185,  4, r.id);
  set_bits(dst, 145, 40, r.addr);
  set_bits(dst,  81, 64, r.whi);
  set_bits(dst,  17, 64, r.wlo);
  set_bits(dst,   1, 16, r.wstrb);
  set_bits(dst,   0,  1, r.wlast ? 1 : 0);
}

static BurstReq unpack_mem_req(const uint32_t* src) {
  BurstReq r{};
  r.valid = get_bits(src, 191,  1) != 0;
  r.we    = get_bits(src, 190,  1) != 0;
  r.burst = get_bits(src, 189,  1) != 0;
  r.id    = (uint8_t)get_bits(src, 185, 4);
  r.addr  = get_bits(src, 145, 40);
  r.whi   = get_bits(src,  81, 64);
  r.wlo   = get_bits(src,  17, 64);
  r.wstrb = (uint16_t)get_bits(src, 1, 16);
  r.wlast = get_bits(src,   0,  1) != 0;
  return r;
}

static void pack_mem_rsp(uint32_t* dst, const BurstRsp& r) {
  for (int i = 0; i < 5; i++) dst[i] = 0;
  set_bits(dst, 134,  1, r.valid ? 1 : 0);
  set_bits(dst, 130,  4, r.id);
  set_bits(dst,  66, 64, r.rhi);
  set_bits(dst,   2, 64, r.rlo);
  set_bits(dst,   1,  1, r.rlast ? 1 : 0);
  set_bits(dst,   0,  1, r.err   ? 1 : 0);
}

static BurstRsp unpack_cpu_rsp(const uint32_t* src) {
  BurstRsp r{};
  r.valid = get_bits(src, 134,  1) != 0;
  r.id    = (uint8_t)get_bits(src, 130, 4);
  r.rhi   = get_bits(src,  66, 64);
  r.rlo   = get_bits(src,   2, 64);
  r.rlast = get_bits(src,   1,  1) != 0;
  r.err   = get_bits(src,   0,  1) != 0;
  return r;
}

static uint64_t pack_snoop_req(const SnoopReq& s) {
  uint64_t v = 0;
  v |= (uint64_t)(s.id & 0xF);
  v |= (s.paddr & 0xFFFFFFFFFFULL) << 4;
  v |= (uint64_t)(s.op & 0x3) << 44;
  v |= (s.valid ? 1ULL : 0ULL) << 46;
  return v;
}

static SnoopRsp unpack_snoop_rsp(const uint32_t* src) {
  SnoopRsp r{};
  r.valid    = get_bits(src, 135,  1) != 0;
  r.id       = (uint8_t)get_bits(src, 131, 4);
  r.hit      = get_bits(src, 130,  1) != 0;
  r.has_data = get_bits(src, 129,  1) != 0;
  r.rhi      = get_bits(src,  65, 64);
  r.rlo      = get_bits(src,   1, 64);
  r.rlast    = get_bits(src,   0,  1) != 0;
  return r;
}

static BackInv unpack_backinv(uint64_t v) {
  BackInv b{};
  b.paddr  = v & 0xFFFFFFFFFFULL;
  b.inv_dc = ((v >> 40) & 1ULL) != 0;
  b.inv_ic = ((v >> 41) & 1ULL) != 0;
  b.valid  = ((v >> 42) & 1ULL) != 0;
  return b;
}

// ============================================================================
// Sparse Backing DRAM + BootROM Model with Configurable Latency & OOO Control
// ============================================================================
static constexpr uint64_t RAM_BASE     = 0x0080000000ULL;
static constexpr uint64_t BOOTROM_BASE = 0x0000001000ULL;

using Line64 = std::array<uint64_t, 8>; // 8 x 64-bit dwords = 64B

static Line64 pattern_line(uint64_t line_addr) {
  Line64 l{};
  for (int i = 0; i < 8; i++) {
    l[i] = 0xA500000000000000ULL ^ ((line_addr & 0x0000FFFFFFFFULL) << 12) ^ (uint64_t)(i * 0x1111111111111ULL + 0x13579BDFULL);
  }
  return l;
}

struct DramJob {
  uint8_t  id;
  uint64_t addr;
  int      beats_total;
  int      beat_sent;
  uint64_t ready_cyc;
};

struct L2Harness {
  Vvela_l2cache* dut = nullptr;
  uint64_t cyc = 0;
  uint64_t dram_lat = 8;
  bool     dram_hold = false; // If true, hold DRAM responses for OOO testing
  bool     watch_guard_page = false;
  uint64_t guard_page_addr  = 0;
  int      guard_page_hits  = 0;
  int      dram_rd_count    = 0;
  int      dram_wb_count    = 0;

  std::unordered_map<uint64_t, Line64> mem; // key = 64B-aligned PA
  std::deque<DramJob> rd_q;
  std::vector<BackInv> backinv_log;
  std::vector<BurstRsp> cpu_rsp_log;
  std::vector<SnoopRsp> snp_rsp_log;

  L2Harness() {
    dut = new Vvela_l2cache();
    reset();
  }
  ~L2Harness() { delete dut; }

  Line64& get_line(uint64_t pa) {
    uint64_t la = pa & ~0x3FULL;
    auto it = mem.find(la);
    if (it == mem.end()) {
      mem[la] = pattern_line(la);
      return mem[la];
    }
    return it->second;
  }

  void write_beat_mem(uint64_t pa, uint64_t wlo, uint64_t whi, uint16_t wstrb) {
    Line64& l = get_line(pa);
    int qw = (int)((pa >> 4) & 3ULL);
    uint8_t* dst = reinterpret_cast<uint8_t*>(&l[qw * 2]);
    uint8_t src[16];
    std::memcpy(src, &wlo, 8);
    std::memcpy(src + 8, &whi, 8);
    for (int b = 0; b < 16; b++) {
      if ((wstrb >> b) & 1u) dst[b] = src[b];
    }
  }

  void reset() {
    cyc = 0;
    rd_q.clear();
    backinv_log.clear();
    cpu_rsp_log.clear();
    snp_rsp_log.clear();
    dram_hold = false;
    watch_guard_page = false;
    guard_page_hits = 0;
    dram_rd_count = 0;
    dram_wb_count = 0;

    dut->clk_i           = 0;
    dut->rst_ni          = 0;
    dut->mem_req_ready_i = 1;
    dut->snoop_req_i     = 0;
    BurstReq zr{};
    BurstRsp zrsp{};
    pack_cpu_req(dut->cpu_req_i, zr);
    pack_mem_rsp(dut->mem_rsp_i, zrsp);
    dut->eval();
    for (int i = 0; i < 4; i++) {
      dut->clk_i = 1; dut->eval();
      dut->clk_i = 0; dut->eval();
    }
    dut->rst_ni = 1;
    dut->eval();
  }

  // Advance 1 clock cycle while servicing DRAM & recording responses
  void step(const BurstReq& creq = BurstReq{}, const SnoopReq& sreq = SnoopReq{},
            bool* creq_accepted = nullptr, bool* sreq_accepted = nullptr) {
    cyc++;
    pack_cpu_req(dut->cpu_req_i, creq);
    dut->snoop_req_i = pack_snoop_req(sreq);
    dut->mem_req_ready_i = 1;
    dut->eval();

    if (creq_accepted) *creq_accepted = creq.valid && (dut->cpu_req_ready_o != 0);
    if (sreq_accepted) *sreq_accepted = sreq.valid && (dut->snoop_req_ready_o != 0);

    // 1. Sample outputs BEFORE posedge
    BurstReq mreq = unpack_mem_req(dut->mem_req_o);
    if (mreq.valid && dut->mem_req_ready_i) {
      if (watch_guard_page && ((mreq.addr & ~0xFFFULL) == (guard_page_addr & ~0xFFFULL))) {
        guard_page_hits++;
      }
      if (mreq.we) {
        write_beat_mem(mreq.addr, mreq.wlo, mreq.whi, mreq.wstrb);
        if (mreq.wlast) dram_wb_count++;
      } else {
        DramJob j{};
        j.id          = mreq.id;
        j.addr        = mreq.addr & ~0xFULL;
        j.beats_total = mreq.burst ? 4 : 1;
        j.beat_sent   = 0;
        j.ready_cyc   = cyc + dram_lat;
        rd_q.push_back(j);
        dram_rd_count++;
      }
    }

    BurstRsp crsp = unpack_cpu_rsp(dut->cpu_rsp_o);
    if (crsp.valid) cpu_rsp_log.push_back(crsp);

    SnoopRsp srsp = unpack_snoop_rsp(dut->snoop_rsp_o);
    if (srsp.valid) snp_rsp_log.push_back(srsp);

    BackInv bi = unpack_backinv(dut->l1_backinv_o);
    if (bi.valid) backinv_log.push_back(bi);

    // 2. Drive next cycle's DRAM response beat (unless held for OOO test)
    BurstRsp mrsp{};
    if (!dram_hold) {
      for (auto it = rd_q.begin(); it != rd_q.end(); ++it) {
        if (cyc >= it->ready_cyc) {
          uint64_t baddr = it->addr + (uint64_t)(it->beat_sent * 16);
          Line64& l = get_line(baddr);
          int qw = (int)((baddr >> 4) & 3ULL);
          mrsp.valid = true;
          mrsp.id    = it->id;
          mrsp.rlo   = l[qw * 2];
          mrsp.rhi   = l[qw * 2 + 1];
          mrsp.rlast = (it->beat_sent + 1 == it->beats_total);
          mrsp.err   = false;
          it->beat_sent++;
          if (mrsp.rlast) rd_q.erase(it);
          break;
        }
      }
    }
    pack_mem_rsp(dut->mem_rsp_i, mrsp);

    // 3. Clock edge
    dut->clk_i = 1; dut->eval();
    dut->clk_i = 0; dut->eval();
  }

  // Issue a 4-beat read (burst=1) or 1-beat PTW read (burst=0) and wait for completion
  // Returns latency (cycles from accept to beat 0) and fills out_line (for burst=1) or beat 0 (for burst=0)
  int blocking_read(uint64_t addr, uint8_t id, bool burst, Line64& out_line, bool* out_err = nullptr) {
    BurstReq req{};
    req.valid = true;
    req.we    = false;
    req.burst = burst;
    req.id    = id;
    req.addr  = addr;

    bool acc = false;
    uint64_t accept_cyc = 0;
    size_t rsp_start = cpu_rsp_log.size();
    for (int t = 0; t < 500 && !acc; t++) {
      step(req, SnoopReq{}, &acc);
      if (acc) accept_cyc = cyc;
    }
    if (!acc) {
      std::fprintf(stderr, "[FATAL] blocking_read(0x%llx) accept timeout!\n", (unsigned long long)addr);
      std::exit(1);
    }

    int exp_beats = burst ? 4 : 1;
    int got_beats = 0;
    int lat = -1;
    bool err = false;
    for (int t = 0; t < 1000 && got_beats < exp_beats; t++) {
      step();
      while (rsp_start < cpu_rsp_log.size()) {
        const auto& r = cpu_rsp_log[rsp_start++];
        if (r.id == id) {
          if (got_beats == 0) lat = (int)(cyc - accept_cyc);
          if (burst) {
            out_line[got_beats * 2]     = r.rlo;
            out_line[got_beats * 2 + 1] = r.rhi;
          } else {
            out_line[0] = r.rlo;
            out_line[1] = r.rhi;
          }
          if (r.err) err = true;
          got_beats++;
          if (got_beats == exp_beats && !r.rlast) {
            std::fprintf(stderr, "[FATAL] Missing rlast on final beat!\n");
            std::exit(1);
          }
        }
      }
    }
    if (got_beats != exp_beats) {
      std::fprintf(stderr, "[FATAL] blocking_read(0x%llx) rsp timeout! got=%d/%d\n",
                   (unsigned long long)addr, got_beats, exp_beats);
      std::exit(1);
    }
    if (out_err) *out_err = err;
    return lat;
  }

  // Send a 4-beat posted writeback (matching vela_dcache.sv WB_SEND)
  void send_writeback(uint64_t line_addr, uint8_t id, const Line64& data,
                      uint16_t s0 = 0xFFFF, uint16_t s1 = 0xFFFF,
                      uint16_t s2 = 0xFFFF, uint16_t s3 = 0xFFFF) {
    uint16_t strbs[4] = {s0, s1, s2, s3};
    uint64_t base = line_addr & ~0x3FULL;
    for (int b = 0; b < 4; b++) {
      BurstReq req{};
      req.valid = true;
      req.we    = true;
      req.burst = true;
      req.id    = id;
      req.addr  = base + (uint64_t)(b * 16);
      req.wlo   = data[b * 2];
      req.whi   = data[b * 2 + 1];
      req.wstrb = strbs[b];
      req.wlast = (b == 3);
      bool acc = false;
      for (int t = 0; t < 500 && !acc; t++) {
        step(req, SnoopReq{}, &acc);
      }
      if (!acc) {
        std::fprintf(stderr, "[FATAL] send_writeback beat %d timeout!\n", b);
        std::exit(1);
      }
    }
  }

  // Issue a Coherence Snoop and collect response + any backinv emitted
  void do_snoop(uint8_t op, uint64_t paddr, uint8_t id,
                bool& out_hit, bool& out_has_data, Line64& out_data,
                std::vector<BackInv>& out_bi) {
    SnoopReq sreq{};
    sreq.valid = true;
    sreq.op    = op;
    sreq.paddr = paddr & ~0x3FULL;
    sreq.id    = id;

    size_t bi_start  = backinv_log.size();
    size_t rsp_start = snp_rsp_log.size();
    bool acc = false;
    for (int t = 0; t < 500 && !acc; t++) {
      step(BurstReq{}, sreq, nullptr, &acc);
    }
    if (!acc) {
      std::fprintf(stderr, "[FATAL] do_snoop(0x%llx) accept timeout!\n", (unsigned long long)paddr);
      std::exit(1);
    }

    out_hit = false;
    out_has_data = false;
    out_data.fill(0);
    out_bi.clear();

    bool done = false;
    int beat = 0;
    for (int t = 0; t < 500 && !done; t++) {
      step();
      while (rsp_start < snp_rsp_log.size()) {
        const auto& r = snp_rsp_log[rsp_start++];
        if (r.id == id) {
          out_hit = r.hit;
          out_has_data = r.has_data;
          if (r.has_data && beat < 4) {
            out_data[beat * 2]     = r.rlo;
            out_data[beat * 2 + 1] = r.rhi;
            beat++;
          }
          if (r.rlast) done = true;
        }
      }
    }
    if (!done) {
      std::fprintf(stderr, "[FATAL] do_snoop(0x%llx) response timeout!\n", (unsigned long long)paddr);
      std::exit(1);
    }
    while (bi_start < backinv_log.size()) {
      out_bi.push_back(backinv_log[bi_start++]);
    }
  }

  void idle_cycles(int n) {
    for (int i = 0; i < n; i++) step();
  }
};

static int g_fail = 0;
#define CHECK(cond, msg, ...) do { \
  if (!(cond)) { \
    std::fprintf(stderr, "[FAIL] " msg "\n", ##__VA_ARGS__); \
    g_fail++; \
  } \
} while (0)

// ============================================================================
// TEST 1: Read / Writeback / PTW / BootROM / Partial-WB RFO / Dirty Eviction
// ============================================================================
static void test1_basic_rw_ptw_evict() {
  L2Harness h;
  h.dram_lat = 6;
  Line64 got{};
  bool err = false;

  // 1A. Demand Read Miss (DC id=0) + Demand Read Hit latency check
  uint64_t a0 = RAM_BASE + 0x0000;
  Line64 exp0 = h.get_line(a0);
  int lat_miss = h.blocking_read(a0, 0, true, got, &err);
  CHECK(!err && got == exp0, "T1A DC miss data mismatch");
  CHECK(h.dut->cnt_l2_miss_o == 1 && h.dut->cnt_l2_hit_o == 0,
        "T1A counters miss=%u hit=%u", h.dut->cnt_l2_miss_o, h.dut->cnt_l2_hit_o);

  int lat_hit = h.blocking_read(a0, 8, true, got, &err); // IC id=8 hit
  CHECK(!err && got == exp0, "T1A IC hit data mismatch");
  CHECK(lat_hit == 4, "T1A HIT_LAT expected 4, got %d (miss_lat=%d)", lat_hit, lat_miss);
  CHECK(h.dut->cnt_l2_hit_o == 1, "T1A hit counter=%u", h.dut->cnt_l2_hit_o);

  // 1B. 1-beat PTW Read (id=9, burst=0) across all 4 quadwords (miss then hits)
  uint64_t ptw_base = RAM_BASE + 0x1040;
  Line64 exp_ptw = h.get_line(ptw_base);
  for (int qw = 0; qw < 4; qw++) {
    Line64 pgot{};
    h.blocking_read(ptw_base + (uint64_t)(qw * 16), 9, false, pgot, &err);
    CHECK(!err && pgot[0] == exp_ptw[qw * 2] && pgot[1] == exp_ptw[qw * 2 + 1],
          "T1B PTW qw=%d mismatch", qw);
  }
  CHECK(h.dut->cnt_l2_miss_o == 2 && h.dut->cnt_l2_hit_o == 4,
        "T1B PTW counters miss=%u hit=%u", h.dut->cnt_l2_miss_o, h.dut->cnt_l2_hit_o);

  // 1C. BootROM Read (id=8)
  uint64_t brom = BOOTROM_BASE + 0x0000;
  Line64 exp_brom = h.get_line(brom);
  h.blocking_read(brom, 8, true, got, &err);
  CHECK(!err && got == exp_brom, "T1C BootROM read mismatch");

  // 1D. Writeback HIT (full 64B overwrite on a0) + verify read returns dirty data
  Line64 dirty0{};
  for (int i = 0; i < 8; i++) dirty0[i] = 0xDEADBEEF00000000ULL + (uint64_t)i;
  h.send_writeback(a0, 1, dirty0);
  h.blocking_read(a0, 1, true, got, &err);
  CHECK(!err && got == dirty0, "T1D Writeback HIT readback mismatch");

  // 1E. Partial-Strobe Writeback MISS (RFO: only beat 1 low 8 bytes written!)
  uint64_t a_rfo = RAM_BASE + 0x2080;
  Line64 orig_rfo = h.get_line(a_rfo);
  Line64 wr_rfo{};
  wr_rfo[2] = 0xCAFEBABE12345678ULL;
  h.send_writeback(a_rfo, 2, wr_rfo, 0x0000, 0x00FF, 0x0000, 0x0000);
  Line64 exp_rfo = orig_rfo;
  exp_rfo[2] = 0xCAFEBABE12345678ULL;
  h.blocking_read(a_rfo, 2, true, got, &err);
  CHECK(!err && got == exp_rfo, "T1E Partial-WB RFO readback mismatch");

  // 1F. Dirty L2 Victim Eviction to DRAM: fill all 8 ways of set 3 with dirty lines, then read 9th line!
  uint32_t wb_before = h.dut->cnt_l2_wb_o;
  uint64_t set3_base = RAM_BASE + 0x400C0; // set = (0xC0 >> 6) = 3; stride 512*64 = 0x8000 maps to same set!
  std::vector<Line64> dirty_lines(8);
  for (int w = 0; w < 8; w++) {
    uint64_t addr = set3_base + (uint64_t)w * 0x8000ULL;
    for (int i = 0; i < 8; i++) dirty_lines[w][i] = 0x55AA000000000000ULL | ((uint64_t)w << 16) | (uint64_t)i;
    h.send_writeback(addr, 3, dirty_lines[w]); // Full-line WB miss installs dirty directly into L2
    h.idle_cycles(8);
  }
  // Now issue 9th line in set 3 -> MUST evict one of the 8 dirty lines to DRAM!
  uint64_t ninth = set3_base + 8ULL * 0x8000ULL;
  Line64 exp9 = h.get_line(ninth);
  h.blocking_read(ninth, 3, true, got, &err);
  h.idle_cycles(12);
  CHECK(!err && got == exp9, "T1F 9th line read mismatch");
  CHECK(h.dut->cnt_l2_wb_o == wb_before + 1, "T1F expected 1 dirty L2 WB, got %u", h.dut->cnt_l2_wb_o - wb_before);

  // Verify the evicted dirty line actually landed in backing DRAM with exact bytes!
  int matched_in_dram = 0;
  for (int w = 0; w < 8; w++) {
    uint64_t addr = set3_base + (uint64_t)w * 0x8000ULL;
    if (h.mem.count(addr) && h.mem[addr] == dirty_lines[w]) matched_in_dram++;
  }
  CHECK(matched_in_dram == 1, "T1F expected 1 evicted dirty line in DRAM, found %d", matched_in_dram);

  std::printf("[PASS] Test 1: Read/Writeback/PTW/BootROM/Partial-RFO/Dirty-Evict (hit_lat=%d, wb=%u)\n",
              lat_hit, h.dut->cnt_l2_wb_o);
}

// ============================================================================
// TEST 2: 4-MSHR Non-Blocking Out-of-Order Concurrency + Hit-Under-Miss
// ============================================================================
static void test2_4mshr_ooo_hit_under_miss() {
  L2Harness h;
  h.dram_lat = 4;

  // Warm up line H in L2
  uint64_t a_hit = RAM_BASE + 0x10000;
  Line64 exp_h = h.get_line(a_hit);
  Line64 got{};
  h.blocking_read(a_hit, 0, true, got);
  CHECK(got == exp_h, "T2 warmup failed");

  // Hold DRAM responses so all 4 MSHRs stay in-flight simultaneously
  h.dram_hold = true;
  uint64_t m_addr[4] = {
    RAM_BASE + 0x20000, RAM_BASE + 0x20040, RAM_BASE + 0x20080, RAM_BASE + 0x200C0
  };
  Line64 exp_m[4];
  for (int i = 0; i < 4; i++) exp_m[i] = h.get_line(m_addr[i]);

  // Issue 4 concurrent misses with IDs 0, 1, 2, 3
  for (int i = 0; i < 4; i++) {
    BurstReq req{};
    req.valid = true; req.we = false; req.burst = true; req.id = (uint8_t)i; req.addr = m_addr[i];
    bool acc = false;
    for (int t = 0; t < 100 && !acc; t++) h.step(req, SnoopReq{}, &acc);
    CHECK(acc, "T2 miss %d failed to accept", i);
  }
  // Wait a few cycles so all 4 reach DRAM rd_q concurrently
  h.idle_cycles(16);
  CHECK(h.rd_q.size() == 4, "T2 expected 4 concurrent in-flight MSHRs in DRAM queue, got %zu", h.rd_q.size());

  // Issue Hit-Under-Miss to a_hit (id=8) while ALL 4 MSHRs are still blocked in DRAM!
  Line64 got_hum{};
  int hum_lat = h.blocking_read(a_hit, 8, true, got_hum);
  CHECK(got_hum == exp_h, "T2 Hit-Under-Miss data mismatch!");
  CHECK(h.rd_q.size() == 4, "T2 DRAM queue should still hold 4 MSHRs during Hit-Under-Miss!");

  // Reorder DRAM queue completely out-of-order: [3, 1, 0, 2]
  std::deque<DramJob> ooo_q;
  int order[4] = {3, 1, 0, 2};
  for (int k = 0; k < 4; k++) {
    DramJob j = h.rd_q[order[k]];
    j.ready_cyc = h.cyc + 1;
    ooo_q.push_back(j);
  }
  h.rd_q = ooo_q;

  size_t rsp_pos = h.cpu_rsp_log.size();
  h.dram_hold = false;

  // Wait for all 16 response beats (4 MSHRs x 4 beats) and verify non-interleaved OOO completion
  Line64 rec[4]{};
  int beat_cnt[4] = {0, 0, 0, 0};
  int active_id = -1;
  std::vector<int> completion_order;
  for (int t = 0; t < 400 && completion_order.size() < 4; t++) {
    h.step();
    while (rsp_pos < h.cpu_rsp_log.size()) {
      const auto& r = h.cpu_rsp_log[rsp_pos++];
      if (r.id < 4) {
        if (active_id != -1 && active_id != (int)r.id) {
          CHECK(false, "T2 interleaved beats between id=%d and id=%u!", active_id, r.id);
        }
        active_id = (int)r.id;
        int b = beat_cnt[r.id];
        rec[r.id][b * 2]     = r.rlo;
        rec[r.id][b * 2 + 1] = r.rhi;
        beat_cnt[r.id]++;
        if (r.rlast) {
          CHECK(beat_cnt[r.id] == 4, "T2 id=%u rlast on beat %d", r.id, beat_cnt[r.id]);
          completion_order.push_back((int)r.id);
          active_id = -1;
        }
      }
    }
  }
  CHECK(completion_order.size() == 4, "T2 expected 4 OOO completions, got %zu", completion_order.size());
  for (int i = 0; i < 4; i++) {
    CHECK(rec[i] == exp_m[i], "T2 OOO MSHR %d payload mismatch!", i);
  }
  CHECK(completion_order.size() == 4 && completion_order[0] == 3 && completion_order[1] == 1 &&
        completion_order[2] == 0 && completion_order[3] == 2,
        "T2 expected completion order [3,1,0,2], got [%d,%d,%d,%d]",
        completion_order.size() > 0 ? completion_order[0] : -1,
        completion_order.size() > 1 ? completion_order[1] : -1,
        completion_order.size() > 2 ? completion_order[2] : -1,
        completion_order.size() > 3 ? completion_order[3] : -1);

  std::printf("[PASS] Test 2: 4-MSHR OOO Concurrency [3,1,0,2] + Hit-Under-Miss (hum_lat=%d)\n", hum_lat);
}

// ============================================================================
// TEST 3: Coherence Snoop/Probe FSM + L1 Snoop Filter + MSHR-Snoop Race
// ============================================================================
static void test3_coherence_snoop_filter() {
  L2Harness h;
  h.dram_lat = 5;

  bool hit = false, has_data = false;
  Line64 sdata{}, got{};
  std::vector<BackInv> bi;

  // 3A. Snoop MISS on uncached line -> ZERO L1 backinv!
  uint64_t a_miss = RAM_BASE + 0x30000;
  h.do_snoop(1 /*SNOOP_TO_N*/, a_miss, 1, hit, has_data, sdata, bi);
  CHECK(!hit && !has_data && bi.empty(), "T3A snoop miss expected hit=0, has_data=0, no backinv");

  // 3B. Line present in L1 I$ ONLY (id=8) -> SNOOP_TO_B emits ZERO backinv; SNOOP_TO_N emits inv_ic=1, inv_dc=0!
  uint64_t a_ic = RAM_BASE + 0x30040;
  h.blocking_read(a_ic, 8, true, got);
  h.do_snoop(2 /*SNOOP_TO_B*/, a_ic, 2, hit, has_data, sdata, bi);
  CHECK(hit && !has_data && bi.empty(), "T3B IC-only TO_B should hit clean with 0 backinv");

  h.do_snoop(1 /*SNOOP_TO_N*/, a_ic, 3, hit, has_data, sdata, bi);
  CHECK(hit && !has_data && bi.size() == 1 && bi[0].inv_ic && !bi[0].inv_dc && bi[0].paddr == a_ic,
        "T3B IC-only TO_N expected backinv(ic=1,dc=0)");

  // Now line must be Invalid -> next snoop misses!
  h.do_snoop(1 /*SNOOP_TO_N*/, a_ic, 4, hit, has_data, sdata, bi);
  CHECK(!hit && !has_data && bi.empty(), "T3B post-TO_N snoop should miss");

  // 3C. Line present in BOTH L1 D$ (id=0) & L1 I$ (id=8), dirtied by D$ writeback (M state)
  uint64_t a_both = RAM_BASE + 0x30080;
  h.blocking_read(a_both, 0, true, got); // sets l1_d_pres
  h.blocking_read(a_both, 8, true, got); // sets l1_i_pres
  Line64 dirty_both{};
  for (int i = 0; i < 8; i++) dirty_both[i] = 0xC0FFEE0000000000ULL + (uint64_t)i * 0x101ULL;
  h.send_writeback(a_both, 0, dirty_both);
  h.idle_cycles(10);

  // SNOOP_COPYBACK: returns 4 beats dirty data, NO backinv, transitions M -> E
  h.do_snoop(3 /*SNOOP_COPYBACK*/, a_both, 5, hit, has_data, sdata, bi);
  CHECK(hit && has_data && sdata == dirty_both && bi.empty(),
        "T3C COPYBACK on M expected dirty data & 0 backinv");
  // Second COPYBACK now sees clean E -> has_data=0!
  h.do_snoop(3 /*SNOOP_COPYBACK*/, a_both, 6, hit, has_data, sdata, bi);
  CHECK(hit && !has_data && bi.empty(), "T3C second COPYBACK on E expected clean ack");

  // Re-dirty and test SNOOP_TO_B: returns dirty data, backinv(dc=1, ic=0), transitions M -> S, clears l1_d_pres
  for (int i = 0; i < 8; i++) dirty_both[i] ^= 0xFFFFULL;
  h.send_writeback(a_both, 0, dirty_both);
  h.idle_cycles(10);
  h.do_snoop(2 /*SNOOP_TO_B*/, a_both, 7, hit, has_data, sdata, bi);
  CHECK(hit && has_data && sdata == dirty_both && bi.size() == 1 && !bi[0].inv_ic && bi[0].inv_dc,
        "T3C TO_B on M(ic=1,dc=1) expected dirty data & backinv(ic=0,dc=1)");

  // Subsequent SNOOP_TO_N on S(ic=1,dc=0): clean ack + backinv(ic=1,dc=0) ONLY!
  h.do_snoop(1 /*SNOOP_TO_N*/, a_both, 8, hit, has_data, sdata, bi);
  CHECK(hit && !has_data && bi.size() == 1 && bi[0].inv_ic && !bi[0].inv_dc,
        "T3C post-TO_B TO_N expected clean ack & backinv(ic=1,dc=0)");

  // 3D. Snoop-vs-In-Flight-MSHR hazard test: launch read miss, hold DRAM briefly, issue snoop while MSHR is active!
  uint64_t a_race = RAM_BASE + 0x300C0;
  Line64 exp_race = h.get_line(a_race);
  h.dram_hold = true;
  BurstReq creq{};
  creq.valid = true; creq.we = false; creq.burst = true; creq.id = 0; creq.addr = a_race;
  bool acc = false;
  for (int t = 0; t < 50 && !acc; t++) h.step(creq, SnoopReq{}, &acc);
  h.idle_cycles(5);
  // Snoop arrives while MSHR holds a_race -> MUST NOT accept until MSHR installs!
  SnoopReq sreq{};
  sreq.valid = true; sreq.op = 1; sreq.paddr = a_race; sreq.id = 9;
  bool sacc = false;
  h.step(BurstReq{}, sreq, nullptr, &sacc);
  CHECK(!sacc, "T3D snoop accepted while MSHR still held same line!");
  // Release DRAM and keep asserting snoop until accepted -> must hit freshly installed line & backinv DC!
  h.dram_hold = false;
  for (auto& j : h.rd_q) j.ready_cyc = h.cyc + 1;
  size_t bi_s = h.backinv_log.size();
  size_t sr_s = h.snp_rsp_log.size();
  for (int t = 0; t < 100 && !sacc; t++) h.step(BurstReq{}, sreq, nullptr, &sacc);
  CHECK(sacc, "T3D snoop failed to accept after MSHR completed");
  bool rdone = false;
  for (int t = 0; t < 100 && !rdone; t++) {
    h.step();
    while (sr_s < h.snp_rsp_log.size()) {
      const auto& r = h.snp_rsp_log[sr_s++];
      if (r.id == 9 && r.rlast) { hit = r.hit; rdone = true; }
    }
  }
  CHECK(rdone && hit && (h.backinv_log.size() > bi_s) && h.backinv_log.back().inv_dc,
        "T3D snoop after MSHR fill expected hit & backinv(dc=1)");
  (void)exp_race;

  std::printf("[PASS] Test 3: Coherence Snoop/Probe (TO_N/TO_B/COPYBACK) + L1 Snoop Filter + MSHR Race\n");
}

// ============================================================================
// TEST 4: DRRIP vs Tree-PLRU Streaming-vs-Hot-Set Thrash Workload
// ============================================================================
static void test4_drrip_vs_plru_thrash() {
  L2Harness h;
  h.dram_lat = 2;
  Line64 got{};

  // Classic Jaleel ISCA'10 scan-resistance workload on follower & leader sets:
  //   - 4 hot lines per set across 32 sets (sets 0..31 -> includes SRRIP leader 0/16, BIP leader 1/17, 28 follower sets)
  //   - Repeatedly access hot set, interleaved with a 16-line cold streaming scan per set!
  //   - Under Tree-PLRU: 16 cold lines wipe out all 4 hot lines every round -> ~0% hot hit rate!
  //   - Under DRRIP: PSEL swings to BIP (>512), streaming lines insert at RRPV=3 & evict each other,
  //     protecting hot lines (RRPV=0) -> high hot hit rate!
  const int N_SETS   = 32;
  const int HOT_WAYS = 4;
  const int SCAN_LEN = 16;
  const uint64_t SET_STRIDE = 512ULL * 64ULL; // 0x8000 -> same L2 set, different tag

  // Warm up hot lines and promote them (2 touches -> RRPV=0 in DRRIP)
  for (int rep = 0; rep < 2; rep++) {
    for (int s = 0; s < N_SETS; s++) {
      for (int w = 0; w < HOT_WAYS; w++) {
        uint64_t pa = RAM_BASE + 0x100000ULL + (uint64_t)s * 64ULL + (uint64_t)w * SET_STRIDE;
        h.blocking_read(pa, 0, true, got);
      }
    }
  }

  // Training rounds to let Set-Dueling PSEL converge on scan workload
  uint64_t cold_tag_seq = 16;
  for (int round = 0; round < 6; round++) {
    // Cold streaming scan (never reused!)
    for (int c = 0; c < SCAN_LEN; c++) {
      for (int s = 0; s < N_SETS; s++) {
        uint64_t pa = RAM_BASE + 0x100000ULL + (uint64_t)s * 64ULL + cold_tag_seq * SET_STRIDE;
        h.blocking_read(pa, 1, true, got);
      }
      cold_tag_seq++;
    }
    // Re-access hot lines
    for (int s = 0; s < N_SETS; s++) {
      for (int w = 0; w < HOT_WAYS; w++) {
        uint64_t pa = RAM_BASE + 0x100000ULL + (uint64_t)s * 64ULL + (uint64_t)w * SET_STRIDE;
        h.blocking_read(pa, 0, true, got);
      }
    }
  }

  // Measurement window: 1 cold scan of 16 lines/set, then measure hot working set hit rate!
  for (int c = 0; c < SCAN_LEN; c++) {
    for (int s = 0; s < N_SETS; s++) {
      uint64_t pa = RAM_BASE + 0x100000ULL + (uint64_t)s * 64ULL + cold_tag_seq * SET_STRIDE;
      h.blocking_read(pa, 1, true, got);
    }
    cold_tag_seq++;
  }

  uint32_t h0 = h.dut->cnt_l2_hit_o;
  uint32_t m0 = h.dut->cnt_l2_miss_o;
  for (int s = 0; s < N_SETS; s++) {
    for (int w = 0; w < HOT_WAYS; w++) {
      uint64_t pa = RAM_BASE + 0x100000ULL + (uint64_t)s * 64ULL + (uint64_t)w * SET_STRIDE;
      h.blocking_read(pa, 0, true, got);
    }
  }
  uint32_t hot_hits   = h.dut->cnt_l2_hit_o  - h0;
  uint32_t hot_misses = h.dut->cnt_l2_miss_o - m0;
  double   hot_rate   = 100.0 * (double)hot_hits / (double)(hot_hits + hot_misses);

#if TB_DRRIP_MODE
  CHECK(hot_rate >= 70.0, "T4 DRRIP hot-set hit rate too low: %.1f%% (%u/%u)",
        hot_rate, hot_hits, hot_hits + hot_misses);
  std::printf("[PASS] Test 4 (DRRIP=1): Hot-Set Retention After 16x Streaming Thrash = %u/%u (%.1f%%)\n",
              hot_hits, hot_hits + hot_misses, hot_rate);
#else
  std::printf("[INFO] Test 4 (PLRU=0):  Hot-Set Retention After 16x Streaming Thrash = %u/%u (%.1f%%)\n",
              hot_hits, hot_hits + hot_misses, hot_rate);
#endif
}

// ============================================================================
// TEST 5: BOP Offset Learning (+2/+3) + 4 KiB Page Boundary Guard + Throttling
// ============================================================================
static void test5_bop_learning_and_page_guard() {
#if !TB_BOP_MODE
  std::printf("[SKIP] Test 5: BOP disabled (CFG_L2_BOP=0)\n");
  return;
#else
  L2Harness h;
  h.dram_lat = 10;
  Line64 got{};

  // 5A. Stride +2 (+128B) across 16 pages (512 accesses):
  //     Give ~25 cycles of compute spacing between demand accesses so prefetches land in L2!
  uint64_t base_s2 = RAM_BASE + 0x200000ULL;
  for (int i = 0; i < 420; i++) {
    uint64_t pa = base_s2 + (uint64_t)i * 128ULL; // stride +2 cache lines
    Line64 exp = h.get_line(pa);
    h.blocking_read(pa, 0, true, got);
    CHECK(got == exp, "T5A stride+2 data mismatch at i=%d", i);
    h.idle_cycles(25);
  }
  uint32_t pref_s2     = h.dut->cnt_l2_pref_o;
  uint32_t pref_hit_s2 = h.dut->cnt_l2_pref_hit_o;
  CHECK(pref_s2 >= 50,     "T5A expected >=50 BOP prefetches on stride+2, got %u", pref_s2);
  CHECK(pref_hit_s2 >= 40, "T5A expected >=40 BOP prefetch hits on stride+2, got %u", pref_hit_s2);

  // 5B. Strict 4 KiB Page Boundary Guard:
  //     BOP currently has learned +2! Access the last 2 lines of page 0x802F_0000 (0xF80, 0xFC0)
  //     and verify ZERO downstream requests EVER touch guard page 0x802F_1000!
  uint64_t active_pg = RAM_BASE + 0x2F0000ULL;
  uint64_t guard_pg  = RAM_BASE + 0x2F1000ULL;
  h.watch_guard_page = true;
  h.guard_page_addr  = guard_pg;
  h.guard_page_hits  = 0;

  h.blocking_read(active_pg + 0xF00ULL, 0, true, got); // +2 = 0xF80 (still in active_pg -> OK)
  h.idle_cycles(30);
  h.blocking_read(active_pg + 0xF80ULL, 0, true, got); // +2 = 0x1000 (CROSSES 4K PAGE -> MUST SUPPRESS!)
  h.idle_cycles(30);
  h.blocking_read(active_pg + 0xFC0ULL, 0, true, got); // +2 = 0x1040 (CROSSES 4K PAGE -> MUST SUPPRESS!)
  h.idle_cycles(30);
  CHECK(h.guard_page_hits == 0, "T5B PAGE BOUNDARY VIOLATION: %d prefetch(es) crossed into guard page!",
        h.guard_page_hits);
  h.watch_guard_page = false;

  // 5C. Adaptive Bad-Prefetch Throttling:
  //     Feed uncorrelated large-stride pseudo-random lines for 1600 misses
  //     (> 2 full 64-round BOP phases = 1536, flushing residual +2 score from 5A) so BOP drops to OFF!
  uint64_t lfsr = 0x123456789ABCDEF1ULL;
  for (int i = 0; i < 1600; i++) {
    lfsr ^= lfsr << 13;
    lfsr ^= lfsr >> 7;
    lfsr ^= lfsr << 17;
    uint64_t pg = (lfsr & 0x3FFULL); // random 4K page in 0x400000..0x7FF000
    uint64_t pa = RAM_BASE + 0x400000ULL + (pg << 12) + ((lfsr >> 12) & 0x3FULL) * 64ULL;
    h.blocking_read(pa, 0, true, got);
    h.idle_cycles(4);
  }
  uint32_t pref_before_quiet = h.dut->cnt_l2_pref_o;
  for (int i = 0; i < 40; i++) {
    uint64_t pa = RAM_BASE + 0x900000ULL + (uint64_t)i * 4096ULL; // 1 line per page
    h.blocking_read(pa, 0, true, got);
    h.idle_cycles(15);
  }
  uint32_t pref_after_quiet = h.dut->cnt_l2_pref_o;
  CHECK(pref_after_quiet == pref_before_quiet,
        "T5C BOP failed to throttle on random stream: issued %u extra prefetches!",
        pref_after_quiet - pref_before_quiet);

  std::printf("[PASS] Test 5: BOP Stride+2 (pref=%u, pref_hit=%u, acc=%.1f%%) + 4K Page Guard (0 viol) + Throttle\n",
              pref_s2, pref_hit_s2, 100.0 * (double)pref_hit_s2 / (double)(pref_s2 ? pref_s2 : 1));
#endif
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  test1_basic_rw_ptw_evict();
  test2_4mshr_ooo_hit_under_miss();
  test3_coherence_snoop_filter();
  test4_drrip_vs_plru_thrash();
  test5_bop_learning_and_page_guard();

  if (g_fail == 0) {
    std::printf("=== ALL L2 CACHE UNIT TESTS PASSED (DRRIP=%d, BOP=%d) ===\n",
                TB_DRRIP_MODE, TB_BOP_MODE);
    return 0;
  }
  std::fprintf(stderr, "=== L2 CACHE UNIT TESTS FAILED (%d errors) ===\n", g_fail);
  return 1;
}

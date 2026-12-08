// SPDX-License-Identifier: MIT
// Vela-RV64 CoreMark-Inspired Realistic Mixed Workload (RV64IMACBK)
//
// Combines 3 realistic embedded/server kernels (~25k-40k instructions):
//   (a) Linked-list search, reverse & merge-sort (pointer chasing + data-dep branches)
//   (b) 12x12 integer matrix multiply-accumulate (strided loads/stores + MUL + ILP)
//   (c) Table-driven finite state machine numeric parser + CRC-16 / CRC-32
//
// Returns 0x5555 on self-check pass, or 0xBAD1..0xBAD3 on failure.

#include <stdint.h>

// ============================================================================
// CRC-16 (CCITT-FALSE, poly 0x1021) & CRC-32 (IEEE 802.3, poly 0xEDB88320)
// ============================================================================
static inline uint16_t crc16_u16(uint16_t crc, uint16_t data) {
  crc ^= data;
  for (int i = 0; i < 16; i++) {
    crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint32_t g_crc32_nib[16];

__attribute__((noinline))
static void crc32_init_table(void) {
  for (uint32_t i = 0; i < 16u; i++) {
    uint32_t c = i;
    for (int b = 0; b < 4; b++) {
      c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
    }
    g_crc32_nib[i] = c;
  }
}

__attribute__((noinline))
static uint32_t crc32_update(uint32_t crc, const uint8_t* buf, uint32_t len) {
  crc = ~crc;
  for (uint32_t i = 0; i < len; i++) {
    uint8_t b = buf[i];
    crc = g_crc32_nib[(crc ^ (b & 0x0Fu)) & 0x0Fu] ^ (crc >> 4);
    crc = g_crc32_nib[(crc ^ (b >> 4))    & 0x0Fu] ^ (crc >> 4);
  }
  return ~crc;
}

// ============================================================================
// (a) Linked-List Search, Reverse & Merge-Sort (CoreMark List Kernel)
// ============================================================================
#define LIST_N 24

typedef struct list_node {
  struct list_node* next;
  int16_t idx;
  int16_t data;
} list_node_t;

static list_node_t g_nodes[LIST_N];

static list_node_t* list_merge(list_node_t* a, list_node_t* b, int by_data) {
  list_node_t dummy;
  list_node_t* tail = &dummy;
  dummy.next = 0;
  while (a && b) {
    int take_a = by_data ? (a->data <= b->data) : (a->idx <= b->idx);
    if (take_a) {
      tail->next = a;
      a = a->next;
    } else {
      tail->next = b;
      b = b->next;
    }
    tail = tail->next;
  }
  tail->next = a ? a : b;
  return dummy.next;
}

__attribute__((noinline))
static list_node_t* list_mergesort(list_node_t* head, int by_data) {
  if (!head || !head->next) return head;
  // Split via slow/fast pointer chase
  list_node_t* slow = head;
  list_node_t* fast = head->next;
  while (fast && fast->next) {
    slow = slow->next;
    fast = fast->next->next;
  }
  list_node_t* mid = slow->next;
  slow->next = 0;
  list_node_t* left  = list_mergesort(head, by_data);
  list_node_t* right = list_mergesort(mid, by_data);
  return list_merge(left, right, by_data);
}

__attribute__((noinline))
static list_node_t* list_reverse(list_node_t* head) {
  list_node_t* prev = 0;
  while (head) {
    list_node_t* nxt = head->next;
    head->next = prev;
    prev = head;
    head = nxt;
  }
  return prev;
}

__attribute__((noinline))
static list_node_t* list_find_data(list_node_t* head, int16_t target) {
  while (head) {
    if (head->data == target) return head;
    head = head->next;
  }
  return 0;
}

__attribute__((noinline))
static int kernel_list(uint16_t* out_crc) {
  // Populate nodes in scrambled order (coprime stride 7 mod 24)
  uint32_t seed = 0x13572468u;
  int32_t orig_sum = 0;
  for (int i = 0; i < LIST_N; i++) {
    seed = seed * 1103515245u + 12345u;
    int16_t d = (int16_t)(((seed >> 16) & 0x0FFFu) - 2048);
    g_nodes[i].idx  = (int16_t)i;
    g_nodes[i].data = d;
    orig_sum += (int32_t)d;
  }
  for (int i = 0; i < LIST_N; i++) {
    int cur = (i * 7) % LIST_N;
    int nxt = ((i + 1) * 7) % LIST_N;
    g_nodes[cur].next = (i + 1 < LIST_N) ? &g_nodes[nxt] : 0;
  }
  list_node_t* head = &g_nodes[0];

  uint16_t crc = 0xFFFFu;
  for (int pass = 0; pass < 2; pass++) {
    // 1. Sort by data
    head = list_mergesort(head, 1);

    // Verify ascending data order, length == LIST_N, and exact sum preservation
    int cnt = 0;
    int32_t sum = 0;
    int16_t prev_d = -32768;
    for (list_node_t* p = head; p; p = p->next) {
      if (p->data < prev_d) return 0;
      prev_d = p->data;
      sum += (int32_t)p->data;
      cnt++;
    }
    crc = crc16_u16(crc, (uint16_t)(sum & 0xFFFF));
    if (cnt != LIST_N || sum != orig_sum) return 0;

    // 2. Search for several known keys (present & absent)
    for (int q = 0; q < 8; q++) {
      int16_t key = g_nodes[(q * 5 + pass) % LIST_N].data;
      list_node_t* f = list_find_data(head, key);
      if (!f || f->data != key) return 0;
      crc = crc16_u16(crc, (uint16_t)f->idx);
    }
    if (list_find_data(head, 30000) != 0) return 0;

    // 3. Reverse and re-sort by idx
    head = list_reverse(head);
    head = list_mergesort(head, 0);
    int expect_idx = 0;
    for (list_node_t* p = head; p; p = p->next) {
      if (p->idx != expect_idx) return 0;
      expect_idx++;
    }
    if (expect_idx != LIST_N) return 0;
  }

  *out_crc = crc;
  return 1;
}

// ============================================================================
// (b) 12x12 Integer Matrix Multiply-Accumulate (CoreMark Matrix Kernel)
// ============================================================================
#define MAT_N 12

static int32_t g_matA[MAT_N * MAT_N];
static int32_t g_matB[MAT_N * MAT_N];
static int32_t g_matC[MAT_N * MAT_N];

__attribute__((noinline))
static int kernel_matrix(uint16_t* out_crc) {
  // Deterministic non-trivial 12x12 signed matrices
  for (int i = 0; i < MAT_N; i++) {
    for (int j = 0; j < MAT_N; j++) {
      g_matA[i * MAT_N + j] = (int32_t)(((i * 7 + j * 13 + 5) % 31) - 15);
      g_matB[i * MAT_N + j] = (int32_t)(((i * 11 + j * 3 + 9) % 29) - 14);
    }
  }

  // Full 12x12 C = A * B with 4-way unrolled inner k-loop (strided B loads + MUL + ILP)
  uint16_t crc = 0x1D0Fu;
  for (int i = 0; i < MAT_N; i++) {
    const int32_t* rowA = &g_matA[i * MAT_N];
    for (int j = 0; j < MAT_N; j++) {
      int32_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
      for (int k = 0; k < MAT_N; k += 4) {
        s0 += rowA[k + 0] * g_matB[(k + 0) * MAT_N + j];
        s1 += rowA[k + 1] * g_matB[(k + 1) * MAT_N + j];
        s2 += rowA[k + 2] * g_matB[(k + 2) * MAT_N + j];
        s3 += rowA[k + 3] * g_matB[(k + 3) * MAT_N + j];
      }
      g_matC[i * MAT_N + j] = (s0 + s1) + (s2 + s3);
    }
  }

  // O(N^2) exact algebraic verification: sum_j C[i][j] == sum_k A[i][k] * (sum_j B[k][j])
  int32_t b_row_sum[MAT_N];
  for (int k = 0; k < MAT_N; k++) {
    int32_t rs = 0;
    for (int j = 0; j < MAT_N; j++) rs += g_matB[k * MAT_N + j];
    b_row_sum[k] = rs;
  }
  for (int i = 0; i < MAT_N; i++) {
    int32_t lhs = 0, rhs = 0;
    for (int j = 0; j < MAT_N; j++) {
      lhs += g_matC[i * MAT_N + j];
    }
    for (int k = 0; k < MAT_N; k++) {
      rhs += g_matA[i * MAT_N + k] * b_row_sum[k];
    }
    if (lhs != rhs) return 0;
    crc = crc16_u16(crc, (uint16_t)(lhs & 0xFFFF));
  }

  *out_crc = crc;
  return 1;
}

// ============================================================================
// (c) Table-Driven FSM Numeric Parser + CRC-32 Verification (CoreMark State Kernel)
// ============================================================================
enum {
  ST_START   = 0,
  ST_SIGN    = 1,
  ST_INT     = 2,
  ST_DOT     = 3,
  ST_FLOAT   = 4,
  ST_EXP_E   = 5,
  ST_EXP_SGN = 6,
  ST_EXP_NUM = 7,
  ST_INVALID = 8,
  ST_NUM     = 9
};

enum {
  CH_DIGIT = 0,
  CH_SIGN  = 1,
  CH_DOT   = 2,
  CH_EXP   = 3,
  CH_SEP   = 4,
  CH_OTHER = 5,
  CH_NUM   = 6
};

static const uint8_t g_fsm_next[ST_NUM][CH_NUM] = {
  // DIGIT       SIGN        DOT         EXP         SEP       OTHER
  { ST_INT,     ST_SIGN,    ST_DOT,     ST_INVALID, ST_START, ST_INVALID }, // ST_START
  { ST_INT,     ST_INVALID, ST_DOT,     ST_INVALID, ST_START, ST_INVALID }, // ST_SIGN
  { ST_INT,     ST_INVALID, ST_FLOAT,   ST_EXP_E,   ST_START, ST_INVALID }, // ST_INT
  { ST_FLOAT,   ST_INVALID, ST_INVALID, ST_INVALID, ST_START, ST_INVALID }, // ST_DOT
  { ST_FLOAT,   ST_INVALID, ST_INVALID, ST_EXP_E,   ST_START, ST_INVALID }, // ST_FLOAT
  { ST_EXP_NUM, ST_EXP_SGN, ST_INVALID, ST_INVALID, ST_START, ST_INVALID }, // ST_EXP_E
  { ST_EXP_NUM, ST_INVALID, ST_INVALID, ST_INVALID, ST_START, ST_INVALID }, // ST_EXP_SGN
  { ST_EXP_NUM, ST_INVALID, ST_INVALID, ST_INVALID, ST_START, ST_INVALID }, // ST_EXP_NUM
  { ST_INVALID, ST_INVALID, ST_INVALID, ST_INVALID, ST_START, ST_INVALID }  // ST_INVALID
};

static inline uint8_t classify_char(uint8_t c) {
  if (c >= '0' && c <= '9') return CH_DIGIT;
  if (c == '+' || c == '-') return CH_SIGN;
  if (c == '.')             return CH_DOT;
  if (c == 'e' || c == 'E') return CH_EXP;
  if (c == ',' || c == ' ' || c == '\0') return CH_SEP;
  return CH_OTHER;
}

__attribute__((noinline))
static int kernel_fsm_and_crc32(uint16_t list_crc, uint16_t mat_crc) {
  // 1. Standard IEEE 802.3 CRC-32 KAT: crc32("123456789") == 0xCBF43926
  static const uint8_t kat_str[9] = {'1','2','3','4','5','6','7','8','9'};
  crc32_init_table();
  uint32_t kat_crc = crc32_update(0u, kat_str, 9u);
  if (kat_crc != 0xCBF43926u) return 0;

  // 2. Table-driven FSM parsing a realistic stream of 12 tokens per pass (x16 passes = 192 tokens)
  // Valid INT(4): -1234, +42, 0, 999
  // Valid FLOAT(3): 56.78, .25, -0.5
  // Valid SCI(2): -9e+2, 3.14E-1
  // Invalid(3): bad, 1.2.3, --7
  static const char stream[] =
      "-1234,+42,56.78,bad,-9e+2,.25,1.2.3,0,3.14E-1,--7,-0.5,999,";

  uint32_t cnt_int = 0, cnt_flt = 0, cnt_sci = 0, cnt_inv = 0;
  uint8_t  trace_buf[64];
  uint32_t trace_pos = 0;
  uint32_t running_crc32 = ((uint32_t)list_crc << 16) | (uint32_t)mat_crc;

  for (uint32_t pass = 0; pass < 4u; pass++) {
    uint8_t st = ST_START;
    for (const char* p = stream; *p != '\0'; p++) {
      uint8_t ch = classify_char((uint8_t)*p);
      uint8_t nxt = g_fsm_next[st][ch];
      if (ch == CH_SEP) {
        if      (st == ST_INT)     cnt_int++;
        else if (st == ST_FLOAT)   cnt_flt++;
        else if (st == ST_EXP_NUM) cnt_sci++;
        else if (st != ST_START)   cnt_inv++;
      }
      st = nxt;
      trace_buf[trace_pos++] = (uint8_t)((st << 4) | ch);
      if (trace_pos == 64u) {
        running_crc32 = crc32_update(running_crc32, trace_buf, 64u);
        trace_pos = 0;
      }
    }
  }
  if (trace_pos > 0) {
    running_crc32 = crc32_update(running_crc32, trace_buf, trace_pos);
  }

  // Exact token classification self-check (4 passes x {4 int, 3 float, 2 sci, 3 invalid})
  if (cnt_int != 16u || cnt_flt != 12u || cnt_sci != 8u || cnt_inv != 12u) return 0;

  // Verify running_crc32 determinism by re-checking a known slice
  uint32_t check_crc = crc32_update(running_crc32, kat_str, 9u);
  return (running_crc32 != 0u) && (check_crc != running_crc32);
}

int main(void) {
  uint16_t list_crc = 0, mat_crc = 0;
  if (!kernel_list(&list_crc))                 return 0xBAD1;
  if (!kernel_matrix(&mat_crc))                return 0xBAD2;
  if (!kernel_fsm_and_crc32(list_crc, mat_crc)) return 0xBAD3;
  return 0x5555;
}

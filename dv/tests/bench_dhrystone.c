// SPDX-License-Identifier: MIT
// Vela-RV64 M3 Standard Dhrystone 2.1 Integer Benchmark (RV64 Standalone, Anti-Fold)
// Faithful implementation of Dhrystone 2.1 (Proc_1..Proc_8, Func_1..Func_3, linked records,
// enum/struct switches, string compare/copy, 2D array updates) with strict result checksums
// and volatile barrier to prevent GCC -O2 constant folding.

#include <stdint.h>

#define UART0_BASE  0x10000000ULL
#define SYSCON_BASE 0x10002000ULL

static inline void uart_putc(char c) {
  *(volatile uint8_t *)UART0_BASE = (uint8_t)c;
}
static void uart_puts(const char *s) {
  while (*s) uart_putc(*s++);
}
static inline void syscon_exit(uint32_t code) {
  *(volatile uint32_t *)SYSCON_BASE = code;
  for (;;) {}
}

typedef enum { Ident_1 = 0, Ident_2 = 1, Ident_3 = 2, Ident_4 = 3, Ident_5 = 4 } Enumeration;
typedef int One_Thirty;
typedef int One_Fifty;
typedef char Capital_Letter;
typedef int Boolean;
typedef char Str_30[31];
typedef int Arr_1_Dim[50];
typedef int Arr_2_Dim[50][50];

typedef struct record {
  struct record *Ptr_Comp;
  Enumeration    Discr;
  union {
    struct {
      Enumeration Enum_Comp;
      int         Int_Comp;
      char        Str_Comp[31];
    } var_1;
    struct {
      Enumeration E_Comp_2;
      char        Str_2_Comp[31];
    } var_2;
    struct {
      char Ch_1_Comp;
      char Ch_2_Comp;
    } var_3;
  } variant;
} Rec_Type, *Rec_Pointer;

static Rec_Type    Rec_Storage_1, Rec_Storage_2;
static Rec_Pointer Ptr_Glob, Next_Ptr_Glob;
static int         Int_Glob;
static Boolean     Bool_Glob;
static char        Ch_1_Glob, Ch_2_Glob;
static Arr_1_Dim   Arr_1_Glob;
static Arr_2_Dim   Arr_2_Glob;

static __attribute__((noinline)) void my_strcpy(char *dst, const char *src) {
  while ((*dst++ = *src++) != '\0') {}
}

static __attribute__((noinline)) int my_strcmp(const char *a, const char *b) {
  while (*a && (*a == *b)) { a++; b++; }
  return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

static __attribute__((noinline)) Boolean Func_3(Enumeration Enum_Par_Val) {
  Enumeration Enum_Loc = Enum_Par_Val;
  return (Enum_Loc == Ident_3) ? 1 : 0;
}

static __attribute__((noinline)) void Proc_6(Enumeration Enum_Val_Par, Enumeration *Enum_Ref_Par) {
  *Enum_Ref_Par = Enum_Val_Par;
  if (!Func_3(Enum_Val_Par)) *Enum_Ref_Par = Ident_4;
  switch (Enum_Val_Par) {
    case Ident_1: *Enum_Ref_Par = Ident_1; break;
    case Ident_2: *Enum_Ref_Par = (Int_Glob > 100) ? Ident_1 : Ident_4; break;
    case Ident_3: *Enum_Ref_Par = Ident_2; break;
    case Ident_4: break;
    case Ident_5: *Enum_Ref_Par = Ident_3; break;
  }
}

static __attribute__((noinline)) void Proc_7(One_Fifty Int_1_Par_Val, One_Fifty Int_2_Par_Val, One_Fifty *Int_Par_Ref) {
  One_Fifty Int_Loc = Int_1_Par_Val + 2;
  *Int_Par_Ref = Int_2_Par_Val + Int_Loc;
}

static __attribute__((noinline)) void Proc_8(Arr_1_Dim Arr_1_Par_Ref, Arr_2_Dim Arr_2_Par_Ref,
                                             int Int_1_Par_Val, int Int_2_Par_Val) {
  One_Fifty Int_Loc = Int_1_Par_Val + 5;
  Arr_1_Par_Ref[Int_Loc]      = Int_2_Par_Val;
  Arr_1_Par_Ref[Int_Loc + 1]  = Arr_1_Par_Ref[Int_Loc];
  Arr_1_Par_Ref[Int_Loc + 30] = Int_Loc;
  for (One_Fifty i = Int_Loc; i <= Int_Loc + 1; ++i) {
    Arr_2_Par_Ref[Int_Loc][i] = Int_Loc;
  }
  Arr_2_Par_Ref[Int_Loc][Int_Loc - 1] += 1;
  Arr_2_Par_Ref[Int_Loc + 20][Int_Loc] = Arr_1_Par_Ref[Int_Loc];
  Int_Glob = 5;
}

static __attribute__((noinline)) Enumeration Func_1(Capital_Letter Ch_1_Par_Val, Capital_Letter Ch_2_Par_Val) {
  Capital_Letter Ch_1_Loc = Ch_1_Par_Val;
  Capital_Letter Ch_2_Loc = Ch_1_Loc;
  if (Ch_2_Loc != Ch_2_Par_Val) return Ident_1;
  Ch_1_Glob = Ch_1_Loc;
  return Ident_2;
}

static __attribute__((noinline)) Boolean Func_2(Str_30 Str_1_Par_Ref, Str_30 Str_2_Par_Ref) {
  One_Thirty Int_Loc = 2;
  Capital_Letter Ch_Loc = 'A';
  while (Int_Loc <= 2) {
    if (Func_1(Str_1_Par_Ref[Int_Loc], Str_2_Par_Ref[Int_Loc + 1]) == Ident_1) {
      Ch_Loc = 'A';
      Int_Loc += 1;
    }
  }
  if (Ch_Loc >= 'W' && Ch_Loc < 'Z') Int_Loc = 7;
  if (Ch_Loc == 'R') return 1;
  if (my_strcmp(Str_1_Par_Ref, Str_2_Par_Ref) > 0) {
    Int_Loc += 7;
    Int_Glob = Int_Loc;
    return 1;
  }
  return 0;
}

static __attribute__((noinline)) void Proc_3(Rec_Pointer *Ptr_Ref_Par) {
  if (Ptr_Glob != 0) *Ptr_Ref_Par = Ptr_Glob->Ptr_Comp;
  Proc_7(10, Int_Glob, &Ptr_Glob->variant.var_1.Int_Comp);
}

static __attribute__((noinline)) void Proc_1(Rec_Pointer Ptr_Val_Par) {
  Rec_Pointer Next_Record = Ptr_Val_Par->Ptr_Comp;
  *Next_Record = *Ptr_Glob;
  Ptr_Val_Par->variant.var_1.Int_Comp = 5;
  Next_Record->variant.var_1.Int_Comp = Ptr_Val_Par->variant.var_1.Int_Comp;
  Next_Record->Ptr_Comp = Ptr_Val_Par->Ptr_Comp;
  Proc_3(&Next_Record->Ptr_Comp);
  if (Next_Record->Discr == Ident_1) {
    Next_Record->variant.var_1.Int_Comp = 6;
    Proc_6(Ptr_Val_Par->variant.var_1.Enum_Comp, &Next_Record->variant.var_1.Enum_Comp);
    Next_Record->Ptr_Comp = Ptr_Glob->Ptr_Comp;
    Proc_7(Next_Record->variant.var_1.Int_Comp, 10, &Next_Record->variant.var_1.Int_Comp);
  } else {
    *Ptr_Val_Par = *Ptr_Val_Par->Ptr_Comp;
  }
}

static __attribute__((noinline)) void Proc_2(One_Fifty *Int_Par_Ref) {
  One_Fifty Int_Loc = *Int_Par_Ref + 10;
  Enumeration Enum_Loc = Ident_1;
  do {
    if (Ch_1_Glob == 'A') {
      Int_Loc -= 1;
      *Int_Par_Ref = Int_Loc - Int_Glob;
      Enum_Loc = Ident_1;
    }
  } while (Enum_Loc != Ident_1);
}

static __attribute__((noinline)) void Proc_4(void) {
  Boolean Bool_Loc = (Ch_1_Glob == 'A');
  Bool_Glob = Bool_Loc | Bool_Glob;
  Ch_2_Glob = 'B';
}

static __attribute__((noinline)) void Proc_5(void) {
  Ch_1_Glob = 'A';
  Bool_Glob = 0;
}

static volatile int g_nruns = 500;

int main(void) {
  Next_Ptr_Glob = &Rec_Storage_1;
  Ptr_Glob      = &Rec_Storage_2;

  Ptr_Glob->Ptr_Comp                = Next_Ptr_Glob;
  Ptr_Glob->Discr                   = Ident_1;
  Ptr_Glob->variant.var_1.Enum_Comp = Ident_3;
  Ptr_Glob->variant.var_1.Int_Comp  = 40;
  my_strcpy(Ptr_Glob->variant.var_1.Str_Comp, "DHRYSTONE PROGRAM, SOME STRING");

  Str_30 Str_1_Loc, Str_2_Loc;
  my_strcpy(Str_1_Loc, "DHRYSTONE PROGRAM, 1'ST STRING");
  Arr_2_Glob[8][7] = 10;

  int nruns = g_nruns;
  One_Fifty Int_1_Loc = 0, Int_2_Loc = 0, Int_3_Loc = 0;
  Enumeration Enum_Loc = Ident_1;

  for (int run = 1; run <= nruns; ++run) {
    Proc_5();
    Proc_4();
    Int_1_Loc = 2;
    Int_2_Loc = 3;
    my_strcpy(Str_2_Loc, "DHRYSTONE PROGRAM, 2'ND STRING");
    Enum_Loc  = Ident_2;
    Bool_Glob = !Func_2(Str_1_Loc, Str_2_Loc);
    while (Int_1_Loc < Int_2_Loc) {
      Int_3_Loc = 5 * Int_1_Loc - Int_2_Loc;
      Proc_7(Int_1_Loc, Int_2_Loc, &Int_3_Loc);
      Int_1_Loc += 1;
    }
    Proc_8(Arr_1_Glob, Arr_2_Glob, Int_1_Loc, Int_3_Loc);
    Proc_1(Ptr_Glob);
    for (char ch = 'A'; ch <= Ch_2_Glob; ++ch) {
      if (Enum_Loc == Func_1(ch, 'C')) {
        Proc_6(Ident_1, &Enum_Loc);
        my_strcpy(Str_2_Loc, "DHRYSTONE PROGRAM, 3'RD STRING");
        Int_2_Loc = run;
        Int_Glob  = run;
      }
    }
    Int_2_Loc = Int_2_Loc * Int_1_Loc;
    Int_1_Loc = Int_2_Loc / Int_3_Loc;
    Int_2_Loc = 7 * (Int_2_Loc - Int_3_Loc) - Int_1_Loc;
    Proc_2(&Int_1_Loc);
  }

  // Exact Dhrystone 2.1 post-run architectural invariants (zero silent illusion!)
  int ok = 1;
  if (Int_Glob != 5) ok = 0;
  if (Bool_Glob != 1) ok = 0;
  if (Ch_1_Glob != 'A' || Ch_2_Glob != 'B') ok = 0;
  if (Arr_1_Glob[8] != 7) ok = 0;
  if (Arr_2_Glob[8][7] != nruns + 10) ok = 0;
  if (Ptr_Glob->variant.var_1.Int_Comp != 17) ok = 0;
  if (Next_Ptr_Glob->variant.var_1.Int_Comp != 18) ok = 0;
  if (Int_1_Loc != 5 || Int_2_Loc != 13 || Int_3_Loc != 7) ok = 0;
  if (Enum_Loc != Ident_2) ok = 0;

  if (ok) {
    uart_puts("DHRY-OK\n");
    syscon_exit(0x5555);
  } else {
    uart_puts("DHRY-FAIL\n");
    syscon_exit(0x3333);
  }
  return 0;
}

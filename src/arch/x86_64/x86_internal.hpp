#pragma once
// Internal helpers shared by the x86 decoder and instruction handlers.

#include "arch/x86_64/x86_cpu.hpp"
#include "arch/x86_64/x86_machine.hpp"

#include <cstdio>

namespace rtos_sim::x86 {

#if defined(__GNUC__)
__extension__ typedef unsigned __int128 u128;
__extension__ typedef __int128 s128;
#endif

// ---------------------------------------------------------------------------
// Effective address of the ModRM memory operand (linear, segment base added)

X86_INLINE uint64_t ea_offset(const Cpu& c, const Insn& i) {
    uint64_t a = static_cast<uint64_t>(static_cast<int64_t>(i.disp));
    if (i.base != NOREG) a += (i.base == REG_RIP) ? c.rip : c.r[i.base];
    if (i.index != NOREG) a += c.r[i.index] << i.scale;
    if (i.asz == 4) a = static_cast<uint32_t>(a);
    else if (i.asz == 2) a = static_cast<uint16_t>(a);
    return a;
}

X86_INLINE uint64_t ea(const Cpu& c, const Insn& i) { return ea_offset(c, i) + c.segbase[i.seg]; }

template <int S> X86_INLINE uint64_t rd_rm(Cpu& c, const Insn& i) {
    if (!i.is_mem()) return c.get<S>(i.rm);
    return c.rd<S>(ea(c, i));
}

template <int S> X86_INLINE void wr_rm(Cpu& c, const Insn& i, uint64_t v) {
    if (!i.is_mem()) c.set<S>(i.rm, v);
    else c.wr<S>(ea(c, i), v);
}

// ---------------------------------------------------------------------------
// Stack

X86_INLINE uint64_t stack_mask(const Cpu& c) {
    if (c.mode == 64) return ~0ull;
    return c.seg[SEG_SS].big() ? 0xFFFFFFFFull : 0xFFFFull;
}

template <int S> X86_INLINE void push(Cpu& c, uint64_t v) {
    if (X86_LIKELY(c.mode == 64)) {
        const uint64_t sp = c.r[RSP] - S;
        c.wr<S>(sp, v);
        c.r[RSP] = sp;
    } else {
        const uint64_t mask = stack_mask(c);
        const uint64_t sp = (c.r[RSP] - S) & mask;
        c.wr<S>(c.segbase[SEG_SS] + sp, v);
        c.r[RSP] = (c.r[RSP] & ~mask) | sp;
    }
}

template <int S> X86_INLINE uint64_t pop(Cpu& c) {
    if (X86_LIKELY(c.mode == 64)) {
        const uint64_t v = c.rd<S>(c.r[RSP]);
        c.r[RSP] += S;
        return v;
    }
    const uint64_t mask = stack_mask(c);
    const uint64_t sp = c.r[RSP] & mask;
    const uint64_t v = c.rd<S>(c.segbase[SEG_SS] + sp);
    c.r[RSP] = (c.r[RSP] & ~mask) | ((sp + S) & mask);
    return v;
}

inline void push_n(Cpu& c, int size, uint64_t v) {
    switch (size) {
    case 2: push<2>(c, v); break;
    case 4: push<4>(c, v); break;
    default: push<8>(c, v); break;
    }
}

inline uint64_t pop_n(Cpu& c, int size) {
    switch (size) {
    case 2: return pop<2>(c);
    case 4: return pop<4>(c);
    default: return pop<8>(c);
    }
}

// ---------------------------------------------------------------------------
// Control transfer

X86_INLINE void branch_to(Cpu& c, uint64_t target, int osz) {
    if (osz == 4 && c.mode != 64) target = static_cast<uint32_t>(target);
    else if (osz == 2) target = static_cast<uint16_t>(target);
    c.rip = target;
}

// ---------------------------------------------------------------------------
// ALU with lazy flags

enum AluOp : uint8_t { ALU_ADD, ALU_OR, ALU_ADC, ALU_SBB, ALU_AND, ALU_SUB, ALU_XOR, ALU_CMP };

inline bool parity8(uint64_t v) { return !__builtin_parity(static_cast<unsigned>(v & 0xFF)); }

// Writes arithmetic flags eagerly
X86_INLINE void set_eager_flags(Cpu& c, uint64_t f) {
    c.rflags = (c.rflags & ~F_ARITH) | (f & F_ARITH);
    c.lf_op = LF_EAGER;
}

template <int S> X86_INLINE uint64_t szp_flags(uint64_t res) {
    res &= size_mask<S>();
    uint64_t f = 0;
    if (res == 0) f |= F_ZF;
    if (res & sign_bit<S>()) f |= F_SF;
    if (parity8(res)) f |= F_PF;
    return f;
}

template <int S, int OP> X86_INLINE uint64_t alu(Cpu& c, uint64_t d, uint64_t s) {
    constexpr uint64_t M = size_mask<S>();
    d &= M;
    s &= M;
    uint64_t r;
    if constexpr (OP == ALU_ADD) {
        r = (d + s) & M;
        c.set_lazy(LF_ADD, S, r, d, s);
    } else if constexpr (OP == ALU_SUB || OP == ALU_CMP) {
        r = (d - s) & M;
        c.set_lazy(LF_SUB, S, r, d, s);
    } else if constexpr (OP == ALU_AND) {
        r = d & s;
        c.set_lazy(LF_LOGIC, S, r, d, s);
    } else if constexpr (OP == ALU_OR) {
        r = d | s;
        c.set_lazy(LF_LOGIC, S, r, d, s);
    } else if constexpr (OP == ALU_XOR) {
        r = d ^ s;
        c.set_lazy(LF_LOGIC, S, r, d, s);
    } else if constexpr (OP == ALU_ADC) {
        const uint64_t cin = c.cf() ? 1 : 0;
        r = (d + s + cin) & M;
        uint64_t f = szp_flags<S>(r);
        if (r < d || (cin && r == d)) f |= F_CF;
        if (((d ^ r) & (s ^ r)) & sign_bit<S>()) f |= F_OF;
        if ((d ^ s ^ r) & 0x10) f |= F_AF;
        set_eager_flags(c, f);
    } else {  // SBB
        const uint64_t cin = c.cf() ? 1 : 0;
        r = (d - s - cin) & M;
        uint64_t f = szp_flags<S>(r);
        if (d < s || (cin && d == s)) f |= F_CF;
        if (((d ^ s) & (d ^ r)) & sign_bit<S>()) f |= F_OF;
        if ((d ^ s ^ r) & 0x10) f |= F_AF;
        set_eager_flags(c, f);
    }
    return r;
}

// INC/DEC keep CF: fold the current CF into rflags before switching op
X86_INLINE void save_cf(Cpu& c) {
    if (c.lf_op != LF_EAGER && c.lf_op != LF_INC && c.lf_op != LF_DEC) {
        const bool cf = c.cf();
        c.rflags = (c.rflags & ~F_CF) | (cf ? F_CF : 0);
    }
}

template <int S> X86_INLINE uint64_t do_inc(Cpu& c, uint64_t d) {
    save_cf(c);
    const uint64_t r = (d + 1) & size_mask<S>();
    c.set_lazy(LF_INC, S, r, d & size_mask<S>(), 1);
    return r;
}

template <int S> X86_INLINE uint64_t do_dec(Cpu& c, uint64_t d) {
    save_cf(c);
    const uint64_t r = (d - 1) & size_mask<S>();
    c.set_lazy(LF_DEC, S, r, d & size_mask<S>(), 1);
    return r;
}

// Logic result flags (TEST / AND / ...)
template <int S> X86_INLINE void logic_flags(Cpu& c, uint64_t r) {
    c.set_lazy(LF_LOGIC, S, r & size_mask<S>(), 0, 0);
}

// Dispatch helper: call F<S>() for a runtime operand size
#define X86_SIZE_DISPATCH(sz, F, ...)                     \
    switch (sz) {                                         \
    case 1: F<1>(__VA_ARGS__); break;                     \
    case 2: F<2>(__VA_ARGS__); break;                     \
    case 4: F<4>(__VA_ARGS__); break;                     \
    default: F<8>(__VA_ARGS__); break;                    \
    }

// ---------------------------------------------------------------------------
// SSE register access

X86_INLINE uint8_t* xmm(Cpu& c, int r) { return c.ymm[r]; }
template <typename T> X86_INLINE T xget(const Cpu& c, int r, int lane) {
    T v;
    std::memcpy(&v, c.ymm[r] + lane * sizeof(T), sizeof(T));
    return v;
}
template <typename T> X86_INLINE void xset(Cpu& c, int r, int lane, T v) {
    std::memcpy(c.ymm[r] + lane * sizeof(T), &v, sizeof(T));
}

// Handler tables exported by the instruction files and used by the decoder
namespace ops {
// integer / control (x86_exec_int.cpp)
void ud(Cpu&, const Insn&);
void nop(Cpu&, const Insn&);
void hlt(Cpu&, const Insn&);
void pause(Cpu&, const Insn&);
void int3(Cpu&, const Insn&);
void int_n(Cpu&, const Insn&);
void into(Cpu&, const Insn&);
void int1(Cpu&, const Insn&);
void cmc(Cpu&, const Insn&);
void clc(Cpu&, const Insn&);
void stc(Cpu&, const Insn&);
void cld(Cpu&, const Insn&);
void std_(Cpu&, const Insn&);
void cli(Cpu&, const Insn&);
void sti(Cpu&, const Insn&);
void lahf(Cpu&, const Insn&);
void sahf(Cpu&, const Insn&);
void pushf(Cpu&, const Insn&);
void popf(Cpu&, const Insn&);
void cbw(Cpu&, const Insn&);     // CBW / CWDE / CDQE
void cwd(Cpu&, const Insn&);     // CWD / CDQ / CQO
void xlat(Cpu&, const Insn&);
void enter(Cpu&, const Insn&);
void leave(Cpu&, const Insn&);
void jmp_rel(Cpu&, const Insn&);
void jcc(Cpu&, const Insn&);
void call_rel(Cpu&, const Insn&);
void jmp_rm(Cpu&, const Insn&);
void call_rm(Cpu&, const Insn&);
void ret(Cpu&, const Insn&);
void ret_imm(Cpu&, const Insn&);
void loop(Cpu&, const Insn&);    // op: 0 loopne, 1 loope, 2 loop, 3 jcxz
void setcc(Cpu&, const Insn&);
void cmovcc(Cpu&, const Insn&);
void in_imm(Cpu&, const Insn&);
void in_dx(Cpu&, const Insn&);
void out_imm(Cpu&, const Insn&);
void out_dx(Cpu&, const Insn&);
void string_op(Cpu&, const Insn&);   // MOVS/CMPS/STOS/LODS/SCAS/INS/OUTS (opc selects)
void mov_moffs(Cpu&, const Insn&);   // A0-A3
void group3(Cpu&, const Insn&);      // F6/F7
void shift(Cpu&, const Insn&);       // C0/C1/D0-D3 (op = /digit, imm = count, imm2: 0 imm, 1 one, 2 cl)
void shld_shrd(Cpu&, const Insn&);   // op bit0: right, imm2: 0 imm, 2 cl
void bt(Cpu&, const Insn&);          // op: 0 bt 1 bts 2 btr 3 btc; imm2 1 = immediate bit offset
void bitscan(Cpu&, const Insn&);     // op: 0 bsf 1 bsr 2 tzcnt 3 lzcnt 4 popcnt
void bswap(Cpu&, const Insn&);
void xadd(Cpu&, const Insn&);
void cmpxchg(Cpu&, const Insn&);
void cmpxchg8b(Cpu&, const Insn&);
void imul2(Cpu&, const Insn&);       // 0F AF, 69, 6B (imm2 = 1 if immediate form)
void movzx(Cpu&, const Insn&);       // op = source size
void movsx(Cpu&, const Insn&);       // op = source size
void movbe(Cpu&, const Insn&);       // op: 0 load, 1 store
void crc32(Cpu&, const Insn&);
void bmi(Cpu&, const Insn&);         // op selects (see x86_exec_int.cpp)
void push_rm(Cpu&, const Insn&);
void pop_rm(Cpu&, const Insn&);
void push_imm(Cpu&, const Insn&);
void push_reg(Cpu&, const Insn&);    // reg in Insn::reg
void pop_reg(Cpu&, const Insn&);
void inc_dec(Cpu&, const Insn&);     // op 0 inc 1 dec
void xchg(Cpu&, const Insn&);
void lea(Cpu&, const Insn&);
void rdrand(Cpu&, const Insn&);
template <int S, int OP> void alu_rm_r(Cpu&, const Insn&);
template <int S, int OP> void alu_r_rm(Cpu&, const Insn&);
template <int S, int OP> void alu_rm_imm(Cpu&, const Insn&);
template <int S> void test_rm_r(Cpu&, const Insn&);
template <int S> void test_rm_imm(Cpu&, const Insn&);
template <int S> void mov_rm_r(Cpu&, const Insn&);
template <int S> void mov_r_rm(Cpu&, const Insn&);
template <int S> void mov_rm_imm(Cpu&, const Insn&);
template <int S> void mov_r_imm(Cpu&, const Insn&);
void movsxd(Cpu&, const Insn&);

// system (x86_exec_sys.cpp)
void mov_from_cr(Cpu&, const Insn&);
void mov_to_cr(Cpu&, const Insn&);
void mov_from_dr(Cpu&, const Insn&);
void mov_to_dr(Cpu&, const Insn&);
void rdmsr(Cpu&, const Insn&);
void wrmsr(Cpu&, const Insn&);
void cpuid(Cpu&, const Insn&);
void rdtsc(Cpu&, const Insn&);
void rdtscp(Cpu&, const Insn&);
void rdpmc(Cpu&, const Insn&);
void group6(Cpu&, const Insn&);      // 0F 00
void group7(Cpu&, const Insn&);      // 0F 01
void group15(Cpu&, const Insn&);     // 0F AE
void clts(Cpu&, const Insn&);
void wbinvd(Cpu&, const Insn&);
void syscall(Cpu&, const Insn&);
void sysret(Cpu&, const Insn&);
void iret(Cpu&, const Insn&);
void jmp_far(Cpu&, const Insn&);     // EA ptr16:16/32 (imm = offset, imm2 = selector)
void call_far(Cpu&, const Insn&);    // 9A
void jmp_far_rm(Cpu&, const Insn&);  // FF /5
void call_far_rm(Cpu&, const Insn&); // FF /3
void retf(Cpu&, const Insn&);        // CA / CB (imm = stack adjust)
void mov_to_sreg(Cpu&, const Insn&);
void mov_from_sreg(Cpu&, const Insn&);
void push_sreg(Cpu&, const Insn&);   // op = segment
void pop_sreg(Cpu&, const Insn&);
void load_far_ptr(Cpu&, const Insn&);// LSS/LFS/LGS/LDS/LES (op = segment)
void lar_lsl(Cpu&, const Insn&);     // op 0 lar 1 lsl
void invpcid(Cpu&, const Insn&);
void cmpxchg16b(Cpu&, const Insn&);

// x87 (x86_exec_x87.cpp)
void x87(Cpu&, const Insn&);
void fwait(Cpu&, const Insn&);

// SSE / AVX (x86_exec_sse.cpp)
void sse(Cpu&, const Insn&);
void vzero(Cpu&, const Insn&);       // op 0 vzeroupper 1 vzeroall
} // namespace ops

// Implemented in x86_exec_sys.cpp
void deliver_interrupt(Cpu& c, uint8_t vector, bool has_error, uint32_t error, bool software, bool is_exception);
void load_segment(Cpu& c, uint8_t s, uint16_t sel);
uint64_t descriptor_read(Cpu& c, uint16_t sel, bool& ok);
void check_io_permission(Cpu& c, uint16_t port, int size);

// Implemented in x86_exec_sse.cpp (used by XSAVE/FXSAVE in x86_exec_sys.cpp)
void fx_save(Cpu& c, uint64_t la, bool xsave_layout);
void fx_restore(Cpu& c, uint64_t la);
uint16_t x87_full_tag_word(const Cpu& c);
uint8_t x87_abridged_tag(const Cpu& c);

} // namespace rtos_sim::x86

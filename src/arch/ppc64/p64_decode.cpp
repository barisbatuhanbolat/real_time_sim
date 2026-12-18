// e6500 integer instructions: decoder and handlers (branches, fixed-point,
// loads / stores, storage control and the privileged instructions). The FPU is
// in p64_fp.cpp, the MMU, interrupts and SPRs in p64_system.cpp.

#include "p64_cpu.hpp"

#include <bit>
#include <type_traits>

namespace rtos_sim::p64 {

namespace {

__extension__ typedef unsigned __int128 u128;
__extension__ typedef __int128 i128;

constexpr uint32_t bits(uint32_t v, unsigned hi, unsigned lo) { return (v >> lo) & ((1u << (hi - lo + 1)) - 1); }
constexpr int64_t sext(uint64_t v, unsigned width) { return static_cast<int64_t>(v << (64 - width)) >> (64 - width); }

// MASK(mb, me) in IBM bit numbering (bit 0 = most significant), wrapping when mb > me
constexpr uint64_t mask64(unsigned mb, unsigned me) {
    const uint64_t a = ~0ull >> mb, b = ~0ull << (63 - me);
    return mb <= me ? (a & b) : (a | b);
}
inline uint64_t rotl64(uint64_t v, unsigned n) { return std::rotl(v, static_cast<int>(n & 63)); }
inline uint64_t rotl32(uint64_t v, unsigned n) {
    const uint64_t w = v & 0xFFFFFFFFull;
    return rotl64(w | (w << 32), n & 31);
}

inline bool cm(const Cpu& c) { return c.msr & MSR_CM; }

inline void set_cr_field(Cpu& c, unsigned f, uint32_t v) {
    const unsigned sh = (7 - f) * 4;
    c.cr = (c.cr & ~(0xFu << sh)) | (v << sh);
}
inline void cr0(Cpu& c, uint64_t r) {
    const int64_t v = cm(c) ? static_cast<int64_t>(r) : static_cast<int64_t>(static_cast<int32_t>(r));
    const uint32_t f = (v < 0 ? 8u : v > 0 ? 4u : 2u) | (c.xer >> 31);
    c.cr = (c.cr & 0x0FFFFFFFu) | (f << 28);
}
inline bool cr_bit(const Cpu& c, unsigned b) { return (c.cr >> (31 - b)) & 1; }
inline void set_ov(Cpu& c, bool ov) {
    if (ov) c.xer |= XER_SO | XER_OV;
    else c.xer &= ~XER_OV;
}
inline uint64_t next_pc(const Cpu& c) { return (c.pc + 4) & c.ea_mask; }

// ---------------------------------------------------------------------------
// Branches

// Taken branch. i.d: 1 = polling-loop candidate, 2 = idle loop, 3 = polling loop reading the clock
inline bool branch_to(Cpu& c, const Insn& i, uint64_t target) {
    if (P64_UNLIKELY(i.d)) {
        if (i.d == 2) {
            c.pc = target;
            c.idle = true;
            c.stop = true;
            return false;
        }
        // a loop that changes no register is waiting for another core (or a device / the clock)
        uint64_t h = c.cr ^ c.ctr;
        for (int r = 0; r < 32; ++r) h = (h ^ c.gpr[r]) * 0x100000001B3ull;
        if (c.spin_pc == c.pc && (h == c.spin_hash || i.d == 3)) {
            if (++c.spin_iters >= 64) {
                c.spin_iters = 0;
                c.m->yield(c);
            }
        } else {
            c.spin_pc = c.pc;
            c.spin_iters = 0;
        }
        c.spin_hash = h;
    }
    c.pc = target & c.ea_mask;
    return false;
}

bool op_b(Cpu& c, const Insn& i) { return branch_to(c, i, c.pc + i.imm); }
bool op_ba(Cpu& c, const Insn& i) { return branch_to(c, i, i.imm); }
bool op_bl(Cpu& c, const Insn& i) {
    c.lr = next_pc(c);
    c.pc = (c.pc + i.imm) & c.ea_mask;
    return false;
}
bool op_bla(Cpu& c, const Insn& i) {
    c.lr = next_pc(c);
    c.pc = i.imm & c.ea_mask;
    return false;
}

// BO decoded: i.a = BI, i.b = wanted CR bit value, i.c = BO
// condition only (BO[2] = 1: no CTR decrement)
bool op_bc_cond(Cpu& c, const Insn& i) { return cr_bit(c, i.a) == i.b ? branch_to(c, i, c.pc + i.imm) : true; }
// decrement CTR, branch if it is not zero (bdnz)
bool op_bdnz(Cpu& c, const Insn& i) {
    --c.ctr;
    const bool nz = cm(c) ? c.ctr != 0 : static_cast<uint32_t>(c.ctr) != 0;
    return nz ? branch_to(c, i, c.pc + i.imm) : true;
}
inline bool bo_ok(Cpu& c, uint32_t bo, uint32_t bi) {
    if (!(bo & 0x04)) {
        --c.ctr;
        const bool nz = cm(c) ? c.ctr != 0 : static_cast<uint32_t>(c.ctr) != 0;
        if (nz == static_cast<bool>(bo & 0x02)) return false;
    }
    if (!(bo & 0x10) && cr_bit(c, bi) != static_cast<bool>(bo & 0x08)) return false;
    return true;
}
// any bc: i.c = BO, i.a = BI, i.rd: bit 0 = AA, bit 1 = LK
bool op_bc_gen(Cpu& c, const Insn& i) {
    const uint64_t ret = next_pc(c);
    const bool ok = bo_ok(c, i.c, i.a);
    if (i.rd & 2) c.lr = ret;
    if (!ok) return true;
    return branch_to(c, i, (i.rd & 1) ? i.imm : c.pc + i.imm);
}
bool op_blr(Cpu& c, const Insn&) {
    c.pc = c.lr & ~3ull & c.ea_mask;
    return false;
}
bool op_bclr_cond(Cpu& c, const Insn& i) {
    if (cr_bit(c, i.a) != i.b) return true;
    c.pc = c.lr & ~3ull & c.ea_mask;
    return false;
}
bool op_bclr_gen(Cpu& c, const Insn& i) {
    const uint64_t target = c.lr & ~3ull;
    const uint64_t ret = next_pc(c);
    const bool ok = bo_ok(c, i.c, i.a);
    if (i.rd & 2) c.lr = ret;
    c.pc = (ok ? target : ret) & c.ea_mask;
    return false;
}
bool op_bctr(Cpu& c, const Insn&) {
    c.pc = c.ctr & ~3ull & c.ea_mask;
    return false;
}
bool op_bctrl(Cpu& c, const Insn&) {
    c.lr = next_pc(c);
    c.pc = c.ctr & ~3ull & c.ea_mask;
    return false;
}
bool op_bcctr_gen(Cpu& c, const Insn& i) {
    const uint64_t target = c.ctr & ~3ull;
    const uint64_t ret = next_pc(c);
    const bool ok = !(i.c & 0x10) ? cr_bit(c, i.a) == static_cast<bool>(i.c & 0x08) : true;
    if (i.rd & 2) c.lr = ret;
    c.pc = (ok ? target : ret) & c.ea_mask;
    return false;
}

// ---------------------------------------------------------------------------
// Fixed-point arithmetic

inline uint8_t carry_of(const Cpu& c, uint64_t x, uint64_t y, uint64_t cin) {
    if (cm(c)) return static_cast<uint8_t>((static_cast<u128>(x) + y + cin) >> 64);
    return static_cast<uint8_t>(((x & 0xFFFFFFFFull) + (y & 0xFFFFFFFFull) + cin) >> 32);
}
inline bool overflow_of(const Cpu& c, uint64_t x, uint64_t y, uint64_t r) {
    const uint64_t v = (x ^ r) & (y ^ r);
    return cm(c) ? (v >> 63) : ((v >> 31) & 1);
}

bool op_addi(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = c.gpr[i.ra] + i.imm;
    return true;
}
bool op_li(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = i.imm;
    return true;
}
template <bool RC>
bool op_addic(Cpu& c, const Insn& i) {
    const uint64_t a = c.gpr[i.ra], r = a + i.imm;
    c.ca = carry_of(c, a, i.imm, 0);
    c.gpr[i.rd] = r;
    if (RC) cr0(c, r);
    return true;
}
bool op_subfic(Cpu& c, const Insn& i) {
    const uint64_t a = ~c.gpr[i.ra], r = a + i.imm + 1;
    c.ca = carry_of(c, a, i.imm, 1);
    c.gpr[i.rd] = r;
    return true;
}
bool op_mulli(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = c.gpr[i.ra] * i.imm;
    return true;
}

// XO-form add / subtract family
enum ArithKind { A_ADD, A_ADDC, A_ADDE, A_ADDZE, A_ADDME, A_SUBF, A_SUBFC, A_SUBFE, A_SUBFZE, A_SUBFME, A_NEG };
template <int K, bool OE, bool RC>
bool op_arith(Cpu& c, const Insn& i) {
    const uint64_t a = c.gpr[i.ra], b = c.gpr[i.rb];
    uint64_t x = a, y = b, cin = 0;
    bool set_ca = true;
    switch (K) {
    case A_ADD: set_ca = false; break;
    case A_ADDC: break;
    case A_ADDE: cin = c.ca; break;
    case A_ADDZE: y = 0; cin = c.ca; break;
    case A_ADDME: y = ~0ull; cin = c.ca; break;
    case A_SUBF: x = ~a; cin = 1; set_ca = false; break;
    case A_SUBFC: x = ~a; cin = 1; break;
    case A_SUBFE: x = ~a; cin = c.ca; break;
    case A_SUBFZE: x = ~a; y = 0; cin = c.ca; break;
    case A_SUBFME: x = ~a; y = ~0ull; cin = c.ca; break;
    case A_NEG: x = ~a; y = 0; cin = 1; set_ca = false; break;
    }
    const uint64_t r = x + y + cin;
    if (set_ca) c.ca = carry_of(c, x, y, cin);
    if (OE) set_ov(c, overflow_of(c, x, y, r));
    c.gpr[i.rd] = r;
    if (RC) cr0(c, r);
    return true;
}
template <int K>
Handler arith_handler(bool oe, bool rc) {
    if (oe) return rc ? op_arith<K, true, true> : op_arith<K, true, false>;
    return rc ? op_arith<K, false, true> : op_arith<K, false, false>;
}

enum MulKind { M_MULLW, M_MULLD, M_MULHW, M_MULHWU, M_MULHD, M_MULHDU, M_DIVW, M_DIVWU, M_DIVD, M_DIVDU };
template <int K, bool OE, bool RC>
bool op_muldiv(Cpu& c, const Insn& i) {
    const uint64_t a = c.gpr[i.ra], b = c.gpr[i.rb];
    uint64_t r = 0;
    bool ov = false;
    switch (K) {
    case M_MULLW: {
        const int64_t p = static_cast<int64_t>(static_cast<int32_t>(a)) * static_cast<int32_t>(b);
        r = static_cast<uint64_t>(p);
        ov = p != static_cast<int32_t>(p);
        break;
    }
    case M_MULLD: {
        const i128 p = static_cast<i128>(static_cast<int64_t>(a)) * static_cast<int64_t>(b);
        r = static_cast<uint64_t>(p);
        ov = p != static_cast<int64_t>(p);
        break;
    }
    case M_MULHW:
        r = static_cast<uint64_t>(static_cast<int64_t>(
            static_cast<int32_t>((static_cast<int64_t>(static_cast<int32_t>(a)) * static_cast<int32_t>(b)) >> 32)));
        break;
    case M_MULHWU: r = ((a & 0xFFFFFFFFull) * (b & 0xFFFFFFFFull)) >> 32; break;
    case M_MULHD: r = static_cast<uint64_t>((static_cast<i128>(static_cast<int64_t>(a)) * static_cast<int64_t>(b)) >> 64); break;
    case M_MULHDU: r = static_cast<uint64_t>((static_cast<u128>(a) * b) >> 64); break;
    case M_DIVW: {
        const int32_t n = static_cast<int32_t>(a), d = static_cast<int32_t>(b);
        if (d == 0 || (n == INT32_MIN && d == -1)) ov = true;
        else r = static_cast<uint32_t>(n / d);
        break;
    }
    case M_DIVWU: {
        const uint32_t n = static_cast<uint32_t>(a), d = static_cast<uint32_t>(b);
        if (d == 0) ov = true;
        else r = n / d;
        break;
    }
    case M_DIVD: {
        const int64_t n = static_cast<int64_t>(a), d = static_cast<int64_t>(b);
        if (d == 0 || (n == INT64_MIN && d == -1)) ov = true;
        else r = static_cast<uint64_t>(n / d);
        break;
    }
    case M_DIVDU:
        if (b == 0) ov = true;
        else r = a / b;
        break;
    }
    if (OE) set_ov(c, ov);
    c.gpr[i.rd] = r;
    if (RC) cr0(c, r);
    return true;
}
template <int K>
Handler muldiv_handler(bool oe, bool rc) {
    if (oe) return rc ? op_muldiv<K, true, true> : op_muldiv<K, true, false>;
    return rc ? op_muldiv<K, false, true> : op_muldiv<K, false, false>;
}

// ---------------------------------------------------------------------------
// Compare

template <bool L>
bool op_cmp(Cpu& c, const Insn& i) {
    const int64_t a = L ? static_cast<int64_t>(c.gpr[i.ra]) : static_cast<int32_t>(c.gpr[i.ra]);
    const int64_t b = L ? static_cast<int64_t>(c.gpr[i.rb]) : static_cast<int32_t>(c.gpr[i.rb]);
    set_cr_field(c, i.a, (a < b ? 8u : a > b ? 4u : 2u) | (c.xer >> 31));
    return true;
}
template <bool L>
bool op_cmpl(Cpu& c, const Insn& i) {
    const uint64_t a = L ? c.gpr[i.ra] : static_cast<uint32_t>(c.gpr[i.ra]);
    const uint64_t b = L ? c.gpr[i.rb] : static_cast<uint32_t>(c.gpr[i.rb]);
    set_cr_field(c, i.a, (a < b ? 8u : a > b ? 4u : 2u) | (c.xer >> 31));
    return true;
}
template <bool L>
bool op_cmpi(Cpu& c, const Insn& i) {
    const int64_t a = L ? static_cast<int64_t>(c.gpr[i.ra]) : static_cast<int32_t>(c.gpr[i.ra]);
    const int64_t b = static_cast<int64_t>(i.imm);
    set_cr_field(c, i.a, (a < b ? 8u : a > b ? 4u : 2u) | (c.xer >> 31));
    return true;
}
template <bool L>
bool op_cmpli(Cpu& c, const Insn& i) {
    const uint64_t a = L ? c.gpr[i.ra] : static_cast<uint32_t>(c.gpr[i.ra]);
    const uint64_t b = i.imm;
    set_cr_field(c, i.a, (a < b ? 8u : a > b ? 4u : 2u) | (c.xer >> 31));
    return true;
}

// ---------------------------------------------------------------------------
// Logical, rotate, shift

bool op_ori(Cpu& c, const Insn& i) {
    c.gpr[i.ra] = c.gpr[i.rd] | i.imm;
    return true;
}
bool op_xori(Cpu& c, const Insn& i) {
    c.gpr[i.ra] = c.gpr[i.rd] ^ i.imm;
    return true;
}
bool op_andi_rc(Cpu& c, const Insn& i) {
    const uint64_t r = c.gpr[i.rd] & i.imm;
    c.gpr[i.ra] = r;
    cr0(c, r);
    return true;
}
bool op_nop(Cpu&, const Insn&) { return true; }

enum LogKind { L_AND, L_ANDC, L_OR, L_ORC, L_XOR, L_NAND, L_NOR, L_EQV };
template <int K, bool RC>
bool op_logical(Cpu& c, const Insn& i) {
    const uint64_t s = c.gpr[i.rd], b = c.gpr[i.rb];
    uint64_t r = 0;
    switch (K) {
    case L_AND: r = s & b; break;
    case L_ANDC: r = s & ~b; break;
    case L_OR: r = s | b; break;
    case L_ORC: r = s | ~b; break;
    case L_XOR: r = s ^ b; break;
    case L_NAND: r = ~(s & b); break;
    case L_NOR: r = ~(s | b); break;
    case L_EQV: r = ~(s ^ b); break;
    }
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
bool op_mr(Cpu& c, const Insn& i) {
    c.gpr[i.ra] = c.gpr[i.rd];
    return true;
}

enum UnaryKind { U_EXTSB, U_EXTSH, U_EXTSW, U_CNTLZW, U_CNTLZD, U_POPCNTB, U_POPCNTW, U_POPCNTD, U_PRTYW, U_PRTYD };
template <int K, bool RC>
bool op_unary(Cpu& c, const Insn& i) {
    const uint64_t s = c.gpr[i.rd];
    uint64_t r = 0;
    switch (K) {
    case U_EXTSB: r = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(s))); break;
    case U_EXTSH: r = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(s))); break;
    case U_EXTSW: r = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(s))); break;
    case U_CNTLZW: r = static_cast<uint64_t>(std::countl_zero(static_cast<uint32_t>(s))); break;
    case U_CNTLZD: r = static_cast<uint64_t>(std::countl_zero(s)); break;
    case U_POPCNTB:
        for (int k = 0; k < 8; ++k) r |= static_cast<uint64_t>(std::popcount((s >> (8 * k)) & 0xFF)) << (8 * k);
        break;
    case U_POPCNTW:
        r = static_cast<uint64_t>(std::popcount(s & 0xFFFFFFFFull)) | (static_cast<uint64_t>(std::popcount(s >> 32)) << 32);
        break;
    case U_POPCNTD: r = static_cast<uint64_t>(std::popcount(s)); break;
    case U_PRTYW: {
        const uint64_t lo = (s ^ (s >> 8) ^ (s >> 16) ^ (s >> 24)) & 1, hi = ((s >> 32) ^ (s >> 40) ^ (s >> 48) ^ (s >> 56)) & 1;
        r = lo | (hi << 32);
        break;
    }
    case U_PRTYD: {
        uint64_t p = 0;
        for (int k = 0; k < 8; ++k) p ^= (s >> (8 * k)) & 1;
        r = p;
        break;
    }
    }
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
bool op_cmpb(Cpu& c, const Insn& i) {
    const uint64_t s = c.gpr[i.rd], b = c.gpr[i.rb];
    uint64_t r = 0;
    for (int k = 0; k < 8; ++k)
        if (((s >> (8 * k)) & 0xFF) == ((b >> (8 * k)) & 0xFF)) r |= 0xFFull << (8 * k);
    c.gpr[i.ra] = r;
    return true;
}

// rlwinm: i.imm = mask, i.a = shift
template <bool RC>
bool op_rlwinm(Cpu& c, const Insn& i) {
    const uint64_t r = rotl32(c.gpr[i.rd], i.a) & i.imm;
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
// rlwinm with a mask inside the low word and no wrap: shift-and-mask on 32 bits
bool op_rlwinm_lo(Cpu& c, const Insn& i) {
    const uint32_t s = static_cast<uint32_t>(c.gpr[i.rd]);
    c.gpr[i.ra] = std::rotl(s, i.a) & static_cast<uint32_t>(i.imm);
    return true;
}
template <bool RC>
bool op_rlwnm(Cpu& c, const Insn& i) {
    const uint64_t r = rotl32(c.gpr[i.rd], static_cast<unsigned>(c.gpr[i.rb] & 31)) & i.imm;
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
template <bool RC>
bool op_rlwimi(Cpu& c, const Insn& i) {
    const uint64_t r = (rotl32(c.gpr[i.rd], i.a) & i.imm) | (c.gpr[i.ra] & ~i.imm);
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
// rldicl / rldicr / rldic: i.a = shift, i.imm = mask
template <bool RC>
bool op_rld_imm(Cpu& c, const Insn& i) {
    const uint64_t r = rotl64(c.gpr[i.rd], i.a) & i.imm;
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
template <bool RC>
bool op_rldimi(Cpu& c, const Insn& i) {
    const uint64_t r = (rotl64(c.gpr[i.rd], i.a) & i.imm) | (c.gpr[i.ra] & ~i.imm);
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
template <bool RC>
bool op_rld_reg(Cpu& c, const Insn& i) {
    const uint64_t r = rotl64(c.gpr[i.rd], static_cast<unsigned>(c.gpr[i.rb] & 63)) & i.imm;
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}

enum ShiftKind { S_SLW, S_SRW, S_SRAW, S_SLD, S_SRD, S_SRAD };
template <int K, bool RC>
bool op_shift(Cpu& c, const Insn& i) {
    const uint64_t s = c.gpr[i.rd];
    uint64_t r = 0;
    switch (K) {
    case S_SLW: {
        const unsigned n = static_cast<unsigned>(c.gpr[i.rb] & 63);
        r = n & 32 ? 0 : static_cast<uint32_t>(static_cast<uint32_t>(s) << n);
        break;
    }
    case S_SRW: {
        const unsigned n = static_cast<unsigned>(c.gpr[i.rb] & 63);
        r = n & 32 ? 0 : static_cast<uint32_t>(s) >> n;
        break;
    }
    case S_SRAW: {
        const unsigned n = static_cast<unsigned>(c.gpr[i.rb] & 63);
        const int32_t v = static_cast<int32_t>(s);
        if (n & 32) {
            r = v < 0 ? ~0ull : 0;
            c.ca = v < 0;
        } else {
            r = static_cast<uint64_t>(static_cast<int64_t>(v >> n));
            c.ca = v < 0 && n && (static_cast<uint32_t>(v) & ((1u << n) - 1));
        }
        break;
    }
    case S_SLD: {
        const unsigned n = static_cast<unsigned>(c.gpr[i.rb] & 127);
        r = n & 64 ? 0 : s << n;
        break;
    }
    case S_SRD: {
        const unsigned n = static_cast<unsigned>(c.gpr[i.rb] & 127);
        r = n & 64 ? 0 : s >> n;
        break;
    }
    case S_SRAD: {
        const unsigned n = static_cast<unsigned>(c.gpr[i.rb] & 127);
        const int64_t v = static_cast<int64_t>(s);
        if (n & 64) {
            r = v < 0 ? ~0ull : 0;
            c.ca = v < 0;
        } else {
            r = static_cast<uint64_t>(v >> n);
            c.ca = v < 0 && n && (static_cast<uint64_t>(v) & ((1ull << n) - 1));
        }
        break;
    }
    }
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
template <bool RC>
bool op_srawi(Cpu& c, const Insn& i) {
    const unsigned n = i.a;
    const int32_t v = static_cast<int32_t>(c.gpr[i.rd]);
    const uint64_t r = static_cast<uint64_t>(static_cast<int64_t>(v >> n));
    c.ca = v < 0 && n && (static_cast<uint32_t>(v) & ((1u << n) - 1));
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}
template <bool RC>
bool op_sradi(Cpu& c, const Insn& i) {
    const unsigned n = i.a;
    const int64_t v = static_cast<int64_t>(c.gpr[i.rd]);
    const uint64_t r = static_cast<uint64_t>(v >> n);
    c.ca = v < 0 && n && (static_cast<uint64_t>(v) & ((1ull << n) - 1));
    c.gpr[i.ra] = r;
    if (RC) cr0(c, r);
    return true;
}

// ---------------------------------------------------------------------------
// Condition register

// i.a = BT, i.b = BA, i.c = BB, i.d = operation (XO >> 5)
bool op_crlogical(Cpu& c, const Insn& i) {
    const bool a = cr_bit(c, i.b), b = cr_bit(c, i.c);
    bool r = false;
    switch (i.rd) {
    case 0: r = !(a | b); break;    // crnor
    case 1: r = a & !b; break;      // crandc
    case 2: r = a ^ b; break;       // crxor
    case 3: r = !(a & b); break;    // crnand
    case 4: r = a & b; break;       // crand
    case 5: r = !(a ^ b); break;    // creqv
    case 6: r = a | !b; break;      // crorc
    case 7: r = a | b; break;       // cror
    }
    const uint32_t m = 1u << (31 - i.a);
    c.cr = r ? (c.cr | m) : (c.cr & ~m);
    return true;
}
bool op_mcrf(Cpu& c, const Insn& i) {
    set_cr_field(c, i.a, (c.cr >> ((7 - i.b) * 4)) & 0xF);
    return true;
}
bool op_mfcr(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = c.cr;
    return true;
}
// mtcrf / mtocrf: i.imm = mask of the fields written
bool op_mtcrf(Cpu& c, const Insn& i) {
    const uint32_t m = static_cast<uint32_t>(i.imm);
    c.cr = (c.cr & ~m) | (static_cast<uint32_t>(c.gpr[i.rd]) & m);
    return true;
}
bool op_mcrxr(Cpu& c, const Insn& i) {
    set_cr_field(c, i.a, (c.get_xer() >> 28) & 0xF);
    c.xer &= ~(XER_SO | XER_OV);
    c.ca = 0;
    return true;
}
// isel: i.a = BC
bool op_isel(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = cr_bit(c, i.a) ? c.gpr[i.ra] : c.gpr[i.rb];
    return true;
}

// ---------------------------------------------------------------------------
// Loads and stores

template <typename T>
inline uint64_t extend(T v, bool sign) {
    if (sign) return static_cast<uint64_t>(static_cast<int64_t>(static_cast<std::make_signed_t<T>>(v)));
    return static_cast<uint64_t>(v);
}

// D-form: ea = (RA|0) + d
template <typename T, bool SIGN>
bool op_ld_d(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = extend<T>(mem_rd<T>(c, (c.gpr[i.ra] + i.imm) & c.ea_mask), SIGN);
    return true;
}
template <typename T, bool SIGN>
bool op_ld_du(Cpu& c, const Insn& i) {
    const uint64_t ea = (c.gpr[i.ra] + i.imm) & c.ea_mask;
    c.gpr[i.rd] = extend<T>(mem_rd<T>(c, ea), SIGN);
    c.gpr[i.ra] = ea;
    return true;
}
template <typename T, bool SIGN>
bool op_ld_x(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = extend<T>(mem_rd<T>(c, (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask), SIGN);
    return true;
}
template <typename T, bool SIGN>
bool op_ld_xu(Cpu& c, const Insn& i) {
    const uint64_t ea = (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask;
    c.gpr[i.rd] = extend<T>(mem_rd<T>(c, ea), SIGN);
    c.gpr[i.ra] = ea;
    return true;
}
template <typename T>
bool op_st_d(Cpu& c, const Insn& i) {
    mem_wr<T>(c, (c.gpr[i.ra] + i.imm) & c.ea_mask, static_cast<T>(c.gpr[i.rd]));
    return true;
}
template <typename T>
bool op_st_du(Cpu& c, const Insn& i) {
    const uint64_t ea = (c.gpr[i.ra] + i.imm) & c.ea_mask;
    mem_wr<T>(c, ea, static_cast<T>(c.gpr[i.rd]));
    c.gpr[i.ra] = ea;
    return true;
}
template <typename T>
bool op_st_x(Cpu& c, const Insn& i) {
    mem_wr<T>(c, (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask, static_cast<T>(c.gpr[i.rd]));
    return true;
}
template <typename T>
bool op_st_xu(Cpu& c, const Insn& i) {
    const uint64_t ea = (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask;
    mem_wr<T>(c, ea, static_cast<T>(c.gpr[i.rd]));
    c.gpr[i.ra] = ea;
    return true;
}
// byte-reversed
template <typename T>
bool op_ld_brx(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = static_cast<uint64_t>(from_be<T>(mem_rd<T>(c, (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask)));
    return true;
}
template <typename T>
bool op_st_brx(Cpu& c, const Insn& i) {
    mem_wr<T>(c, (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask, from_be<T>(static_cast<T>(c.gpr[i.rd])));
    return true;
}

bool op_lmw(Cpu& c, const Insn& i) {
    uint64_t ea = (c.gpr[i.ra] + i.imm) & c.ea_mask;
    for (unsigned r = i.rd; r < 32; ++r, ea = (ea + 4) & c.ea_mask) c.gpr[r] = mem_rd<uint32_t>(c, ea);
    return true;
}
bool op_stmw(Cpu& c, const Insn& i) {
    uint64_t ea = (c.gpr[i.ra] + i.imm) & c.ea_mask;
    for (unsigned r = i.rd; r < 32; ++r, ea = (ea + 4) & c.ea_mask) mem_wr<uint32_t>(c, ea, static_cast<uint32_t>(c.gpr[r]));
    return true;
}
// load / store string: i.a = byte count (0 = from XER for the X forms with i.b = 1)
bool op_lsw(Cpu& c, const Insn& i) {
    uint64_t ea = (i.b ? c.gpr[i.ra] + c.gpr[i.rb] : c.gpr[i.ra]) & c.ea_mask;
    unsigned n = i.b ? (c.xer & 0x7F) : (i.a ? i.a : 32);
    unsigned r = i.rd, sh = 24;
    if (n) c.gpr[r] = 0;
    while (n--) {
        c.gpr[r] |= static_cast<uint64_t>(mem_rd<uint8_t>(c, ea)) << sh;
        ea = (ea + 1) & c.ea_mask;
        if (sh == 0) {
            sh = 24;
            r = (r + 1) & 31;
            if (n) c.gpr[r] = 0;
        } else {
            sh -= 8;
        }
    }
    return true;
}
bool op_stsw(Cpu& c, const Insn& i) {
    uint64_t ea = (i.b ? c.gpr[i.ra] + c.gpr[i.rb] : c.gpr[i.ra]) & c.ea_mask;
    unsigned n = i.b ? (c.xer & 0x7F) : (i.a ? i.a : 32);
    unsigned r = i.rd, sh = 24;
    while (n--) {
        mem_wr<uint8_t>(c, ea, static_cast<uint8_t>(c.gpr[r] >> sh));
        ea = (ea + 1) & c.ea_mask;
        if (sh == 0) {
            sh = 24;
            r = (r + 1) & 31;
        } else {
            sh -= 8;
        }
    }
    return true;
}

// load and reserve / store conditional
template <typename T>
bool op_larx(Cpu& c, const Insn& i) {
    const uint64_t ea = (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask;
    if (ea & (sizeof(T) - 1)) {
        c.dear = ea;
        return interrupt_at(c, IV_ALIGN, 0, c.pc);
    }
    const T v = mem_rd<T>(c, ea);
    c.resv_addr = ea;
    c.resv_val = v;
    c.resv_size = sizeof(T);
    c.gpr[i.rd] = v;
    return true;
}
template <typename T>
bool op_stcx(Cpu& c, const Insn& i) {
    const uint64_t ea = (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask;
    if (ea & (sizeof(T) - 1)) {
        c.dear = ea;
        return interrupt_at(c, IV_ALIGN, ESR_ST, c.pc);
    }
    bool ok = false;
    if (c.resv_size == sizeof(T) && c.resv_addr == ea) {
        // the store probes the translation even when it is not performed
        const T cur = mem_rd<T>(c, ea);
        if (cur == static_cast<T>(c.resv_val)) {
            mem_wr<T>(c, ea, static_cast<T>(c.gpr[i.rd]));
            ok = true;
        }
    }
    c.resv_size = 0;
    set_cr_field(c, 0, (ok ? 2u : 0u) | (c.xer >> 31));
    return true;
}

// dcbz / dcbzl: zero the 64-byte cache line
bool op_dcbz(Cpu& c, const Insn& i) {
    const uint64_t ea = ((c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask) & ~63ull;
    for (unsigned k = 0; k < 64; k += 8) mem_wr<uint64_t>(c, ea + k, 0);
    return true;
}

// ---------------------------------------------------------------------------
// Traps and system calls

inline bool trap_holds(uint32_t to, int64_t a, int64_t b) {
    return ((to & 0x10) && a < b) || ((to & 0x08) && a > b) || ((to & 0x04) && a == b) ||
           ((to & 0x02) && static_cast<uint64_t>(a) < static_cast<uint64_t>(b)) ||
           ((to & 0x01) && static_cast<uint64_t>(a) > static_cast<uint64_t>(b));
}
// i.a = TO, i.b: bit 0 = immediate, bit 1 = doubleword
bool op_trap(Cpu& c, const Insn& i) {
    const bool dw = i.b & 2;
    const int64_t a = dw ? static_cast<int64_t>(c.gpr[i.ra]) : static_cast<int32_t>(c.gpr[i.ra]);
    int64_t b;
    if (i.b & 1) b = dw ? static_cast<int64_t>(i.imm) : static_cast<int32_t>(i.imm);
    else b = dw ? static_cast<int64_t>(c.gpr[i.rb]) : static_cast<int32_t>(c.gpr[i.rb]);
    if (!trap_holds(i.a, a, b)) return true;
    return program_interrupt(c, ESR_PTR);
}
bool op_sc(Cpu& c, const Insn&) {
    ++c.m->stat_syscalls;
    take_interrupt(c, IV_SYSCALL, next_pc(c));
    return false;
}

// ---------------------------------------------------------------------------
// Privileged and system instructions

inline bool privileged(Cpu& c) { return !(c.msr & MSR_PR); }
#define REQUIRE_PRIV()                                         \
    do {                                                       \
        if (P64_UNLIKELY(!privileged(c))) return program_interrupt(c, ESR_PPR); \
    } while (0)

// context-altering instruction done: re-check interrupts and the translation regime
inline bool resync(Cpu& c) {
    c.pc = next_pc(c);
    c.stop = true;
    return false;
}

bool op_mfmsr(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    c.gpr[i.rd] = c.msr;
    return true;
}
bool op_mtmsr(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    set_msr(c, c.gpr[i.rd] & 0xFFFFFFFFull);
    return resync(c);
}
bool op_wrtee(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    c.msr = (c.msr & ~MSR_EE) | (c.gpr[i.rd] & MSR_EE);
    return resync(c);
}
bool op_wrteei(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    if (i.a) {
        c.msr |= MSR_EE;
        return resync(c);
    }
    c.msr &= ~MSR_EE;
    return true;
}
// rfi family: i.a = 0 rfi, 1 rfci, 2 rfdi, 3 rfmci
bool op_rfi(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    uint64_t pc, msr;
    switch (i.a) {
    case 1: pc = c.csrr0; msr = c.csrr1; break;
    case 2: pc = c.dsrr0; msr = c.dsrr1; break;
    case 3: pc = c.mcsrr0; msr = c.mcsrr1; break;
    default: pc = c.srr0; msr = c.srr1; break;
    }
    set_msr(c, msr);
    c.pc = pc & ~3ull & c.ea_mask;
    c.resv_size = 0;
    c.stop = true;
    return false;
}

// SPR number: i.imm
bool op_mfspr(Cpu& c, const Insn& i) {
    uint64_t v = 0;
    if (!spr_read(c, static_cast<uint32_t>(i.imm), v)) return program_interrupt(c, ESR_PPR);
    c.gpr[i.rd] = v;
    return true;
}
bool op_mtspr(Cpu& c, const Insn& i) {
    const uint64_t v = c.gpr[i.rd];
    if (!spr_write(c, static_cast<uint32_t>(i.imm), v)) return program_interrupt(c, ESR_PPR);
    if (c.stop) return resync(c);
    return true;
}
bool op_mflr(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = c.lr;
    return true;
}
bool op_mtlr(Cpu& c, const Insn& i) {
    c.lr = c.gpr[i.rd];
    return true;
}
bool op_mfctr(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = c.ctr;
    return true;
}
bool op_mtctr(Cpu& c, const Insn& i) {
    c.ctr = c.gpr[i.rd];
    return true;
}
bool op_mftb(Cpu& c, const Insn& i) {
    const uint64_t tb = timebase(c);
    c.gpr[i.rd] = i.imm == 269 ? tb >> 32 : tb;
    return true;
}
bool op_mfpmr(Cpu& c, const Insn& i) {
    c.gpr[i.rd] = c.pmr_store[static_cast<uint32_t>(i.imm) & 1023];
    return true;
}
bool op_mtpmr(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    c.pmr_store[static_cast<uint32_t>(i.imm) & 1023] = c.gpr[i.rd];
    return true;
}

bool op_tlbwe(Cpu& c, const Insn&) {
    REQUIRE_PRIV();
    tlb_write(c);
    return resync(c);
}
bool op_tlbre(Cpu& c, const Insn&) {
    REQUIRE_PRIV();
    tlb_read(c);
    return true;
}
bool op_tlbsx(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    tlb_search(c, (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask);
    return true;
}
// i.a = T
bool op_tlbilx(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    tlb_ilx(c, i.a, (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask);
    return resync(c);
}
bool op_tlbivax(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    tlb_ivax(c, (c.gpr[i.ra] + c.gpr[i.rb]) & c.ea_mask);
    return resync(c);
}
bool op_priv_nop(Cpu& c, const Insn&) {
    REQUIRE_PRIV();
    return true;
}
bool op_msgsnd(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    c.m->send_doorbell(c, c.gpr[i.rb]);
    return true;
}
bool op_msgclr(Cpu& c, const Insn& i) {
    REQUIRE_PRIV();
    const uint32_t type = static_cast<uint32_t>(c.gpr[i.rb] >> 27) & 0x1F;
    if (type == 0) c.pend &= ~PEND_DBELL;
    else if (type == 1) c.pend &= ~PEND_CDBELL;
    return true;
}
bool op_wait(Cpu& c, const Insn&) {
    c.pc = next_pc(c);
    c.halted = true;
    c.stop = true;
    return false;
}
bool op_isync(Cpu& c, const Insn&) {
    if (c.stop) return resync(c);
    return true;
}
// AltiVec: unavailable unless MSR[SPV]; the vector unit itself is not modelled
bool op_altivec(Cpu& c, const Insn& i) {
    if (!(c.msr & MSR_SPV)) return interrupt_at(c, IV_SPV_UNAVAIL, 0, c.pc);
    return op_illegal(c, i);
}

// ---------------------------------------------------------------------------
// Decoding

inline uint8_t ra0(uint32_t raw) {
    const uint8_t r = static_cast<uint8_t>(bits(raw, 20, 16));
    return r ? r : ZR;
}

void decode_d_load_store(Insn& d, uint32_t raw, unsigned op) {
    d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
    d.ra = ra0(raw);
    d.imm = static_cast<uint64_t>(sext(raw & 0xFFFF, 16));
    const bool update = d.ra != ZR;
    switch (op) {
    case 32: d.fn = op_ld_d<uint32_t, false>; break;
    case 33: d.fn = update ? op_ld_du<uint32_t, false> : nullptr; break;
    case 34: d.fn = op_ld_d<uint8_t, false>; break;
    case 35: d.fn = update ? op_ld_du<uint8_t, false> : nullptr; break;
    case 36: d.fn = op_st_d<uint32_t>; break;
    case 37: d.fn = update ? op_st_du<uint32_t> : nullptr; break;
    case 38: d.fn = op_st_d<uint8_t>; break;
    case 39: d.fn = update ? op_st_du<uint8_t> : nullptr; break;
    case 40: d.fn = op_ld_d<uint16_t, false>; break;
    case 41: d.fn = update ? op_ld_du<uint16_t, false> : nullptr; break;
    case 42: d.fn = op_ld_d<uint16_t, true>; break;
    case 43: d.fn = update ? op_ld_du<uint16_t, true> : nullptr; break;
    case 44: d.fn = op_st_d<uint16_t>; break;
    case 45: d.fn = update ? op_st_du<uint16_t> : nullptr; break;
    case 46: d.fn = op_lmw; break;
    case 47: d.fn = op_stmw; break;
    default: break;
    }
}

void decode_ds(Insn& d, uint32_t raw, unsigned op) {
    d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
    d.ra = ra0(raw);
    d.imm = static_cast<uint64_t>(sext(raw & 0xFFFC, 16));
    const unsigned xo = raw & 3;
    const bool update = d.ra != ZR;
    if (op == 58) {
        if (xo == 0) d.fn = op_ld_d<uint64_t, false>;
        else if (xo == 1) d.fn = update ? op_ld_du<uint64_t, false> : nullptr;
        else if (xo == 2) d.fn = op_ld_d<uint32_t, true>;   // lwa
    } else {
        if (xo == 0) d.fn = op_st_d<uint64_t>;
        else if (xo == 1) d.fn = update ? op_st_du<uint64_t> : nullptr;
    }
}

void decode_19(Insn& d, uint32_t raw) {
    const unsigned xo = bits(raw, 10, 1);
    const unsigned bo = bits(raw, 25, 21), bi = bits(raw, 20, 16);
    const bool lk = raw & 1;
    switch (xo) {
    case 0:   // mcrf
        d.a = static_cast<uint8_t>(bits(raw, 25, 23));
        d.b = static_cast<uint8_t>(bits(raw, 20, 18));
        d.fn = op_mcrf;
        return;
    case 16:   // bclr
        d.a = static_cast<uint8_t>(bi);
        d.b = (bo >> 3) & 1;
        d.c = static_cast<uint8_t>(bo);
        d.rd = lk ? 2 : 0;
        if ((bo & 0x14) == 0x14 && !lk) d.fn = op_blr;
        else if ((bo & 0x14) == 0x04 && !lk) d.fn = op_bclr_cond;
        else d.fn = op_bclr_gen;
        return;
    case 528:   // bcctr
        d.a = static_cast<uint8_t>(bi);
        d.c = static_cast<uint8_t>(bo);
        d.rd = lk ? 2 : 0;
        if ((bo & 0x14) == 0x14) d.fn = lk ? op_bctrl : op_bctr;
        else d.fn = op_bcctr_gen;
        return;
    case 33: case 129: case 193: case 225: case 257: case 289: case 417: case 449:
        d.a = static_cast<uint8_t>(bits(raw, 25, 21));
        d.b = static_cast<uint8_t>(bits(raw, 20, 16));
        d.c = static_cast<uint8_t>(bits(raw, 15, 11));
        switch (xo) {
        case 33: d.rd = 0; break;
        case 129: d.rd = 1; break;
        case 193: d.rd = 2; break;
        case 225: d.rd = 3; break;
        case 257: d.rd = 4; break;
        case 289: d.rd = 5; break;
        case 417: d.rd = 6; break;
        default: d.rd = 7; break;
        }
        d.fn = op_crlogical;
        return;
    case 150: d.fn = op_isync; return;
    case 50: d.a = 0; d.fn = op_rfi; return;
    case 51: d.a = 1; d.fn = op_rfi; return;
    case 39: d.a = 2; d.fn = op_rfi; return;
    case 38: d.a = 3; d.fn = op_rfi; return;
    default: return;
    }
}

void decode_30(Insn& d, uint32_t raw) {
    d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
    d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
    d.rb = static_cast<uint8_t>(bits(raw, 15, 11));
    const bool rc = raw & 1;
    const unsigned sh = bits(raw, 15, 11) | (bits(raw, 1, 1) << 5);
    const unsigned mbf = bits(raw, 10, 5);
    const unsigned mb = (mbf >> 1) | ((mbf & 1) << 5);
    d.a = static_cast<uint8_t>(sh);
    switch (bits(raw, 4, 2)) {
    case 0: d.imm = mask64(mb, 63); d.fn = rc ? op_rld_imm<true> : op_rld_imm<false>; return;        // rldicl
    case 1: d.imm = mask64(0, mb); d.fn = rc ? op_rld_imm<true> : op_rld_imm<false>; return;         // rldicr (me)
    case 2: d.imm = mask64(mb, 63 - sh); d.fn = rc ? op_rld_imm<true> : op_rld_imm<false>; return;   // rldic
    case 3: d.imm = mask64(mb, 63 - sh); d.fn = rc ? op_rldimi<true> : op_rldimi<false>; return;     // rldimi
    case 4:
        if (bits(raw, 4, 1) == 8) d.imm = mask64(mb, 63);        // rldcl
        else if (bits(raw, 4, 1) == 9) d.imm = mask64(0, mb);    // rldcr
        else return;
        d.fn = rc ? op_rld_reg<true> : op_rld_reg<false>;
        return;
    default: return;
    }
}

#define LOGICAL(K) (rc ? op_logical<K, true> : op_logical<K, false>)
#define UNARY(K) (rc ? op_unary<K, true> : op_unary<K, false>)
#define SHIFT(K) (rc ? op_shift<K, true> : op_shift<K, false>)

void decode_31(Insn& d, uint32_t raw) {
    const unsigned xo = bits(raw, 10, 1);
    const bool rc = raw & 1, oe = bits(raw, 10, 10);
    d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
    d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
    d.rb = static_cast<uint8_t>(bits(raw, 15, 11));
    const uint8_t ra_or_zero = ra0(raw);

    // isel: A-form, 5-bit XO
    if (bits(raw, 5, 1) == 15) {
        d.ra = ra_or_zero;
        d.a = static_cast<uint8_t>(bits(raw, 10, 6));
        d.fn = op_isel;
        return;
    }
    // XO-form arithmetic (9-bit XO, OE in bit 10)
    switch (bits(raw, 9, 1)) {
    case 266: d.fn = arith_handler<A_ADD>(oe, rc); return;
    case 10: d.fn = arith_handler<A_ADDC>(oe, rc); return;
    case 138: d.fn = arith_handler<A_ADDE>(oe, rc); return;
    case 202: d.fn = arith_handler<A_ADDZE>(oe, rc); return;
    case 234: d.fn = arith_handler<A_ADDME>(oe, rc); return;
    case 40: d.fn = arith_handler<A_SUBF>(oe, rc); return;
    case 8: d.fn = arith_handler<A_SUBFC>(oe, rc); return;
    case 136: d.fn = arith_handler<A_SUBFE>(oe, rc); return;
    case 200: d.fn = arith_handler<A_SUBFZE>(oe, rc); return;
    case 232: d.fn = arith_handler<A_SUBFME>(oe, rc); return;
    case 104: d.fn = arith_handler<A_NEG>(oe, rc); return;
    case 235: d.fn = muldiv_handler<M_MULLW>(oe, rc); return;
    case 233: d.fn = muldiv_handler<M_MULLD>(oe, rc); return;
    case 75: if (!oe) d.fn = muldiv_handler<M_MULHW>(false, rc); return;
    case 11: if (!oe) d.fn = muldiv_handler<M_MULHWU>(false, rc); return;
    case 73: if (!oe) d.fn = muldiv_handler<M_MULHD>(false, rc); return;
    case 9: if (!oe) d.fn = muldiv_handler<M_MULHDU>(false, rc); return;
    case 491: d.fn = muldiv_handler<M_DIVW>(oe, rc); return;
    case 459: d.fn = muldiv_handler<M_DIVWU>(oe, rc); return;
    case 489: d.fn = muldiv_handler<M_DIVD>(oe, rc); return;
    case 457: d.fn = muldiv_handler<M_DIVDU>(oe, rc); return;
    default: break;
    }
    // sradi: XS-form, 9-bit XO 413, sh5 in bit 1
    if (bits(raw, 10, 2) == 413) {
        d.a = static_cast<uint8_t>(bits(raw, 15, 11) | (bits(raw, 1, 1) << 5));
        d.fn = rc ? op_sradi<true> : op_sradi<false>;
        return;
    }
    switch (xo) {
    // compare
    case 0:
        d.a = static_cast<uint8_t>(bits(raw, 25, 23));
        d.fn = bits(raw, 21, 21) ? op_cmp<true> : op_cmp<false>;
        return;
    case 32:
        d.a = static_cast<uint8_t>(bits(raw, 25, 23));
        d.fn = bits(raw, 21, 21) ? op_cmpl<true> : op_cmpl<false>;
        return;
    // traps
    case 4: d.a = static_cast<uint8_t>(d.rd); d.b = 0; d.fn = op_trap; return;
    case 68: d.a = static_cast<uint8_t>(d.rd); d.b = 2; d.fn = op_trap; return;
    // logical
    case 28: d.fn = LOGICAL(L_AND); return;
    case 60: d.fn = LOGICAL(L_ANDC); return;
    case 444:
        if (!rc && d.rd == d.rb) d.fn = op_mr;
        else d.fn = LOGICAL(L_OR);
        return;
    case 412: d.fn = LOGICAL(L_ORC); return;
    case 316: d.fn = LOGICAL(L_XOR); return;
    case 476: d.fn = LOGICAL(L_NAND); return;
    case 124: d.fn = LOGICAL(L_NOR); return;
    case 284: d.fn = LOGICAL(L_EQV); return;
    case 954: d.fn = UNARY(U_EXTSB); return;
    case 922: d.fn = UNARY(U_EXTSH); return;
    case 986: d.fn = UNARY(U_EXTSW); return;
    case 26: d.fn = UNARY(U_CNTLZW); return;
    case 58: d.fn = UNARY(U_CNTLZD); return;
    case 122: d.fn = op_unary<U_POPCNTB, false>; return;
    case 378: d.fn = op_unary<U_POPCNTW, false>; return;
    case 506: d.fn = op_unary<U_POPCNTD, false>; return;
    case 154: d.fn = op_unary<U_PRTYW, false>; return;
    case 186: d.fn = op_unary<U_PRTYD, false>; return;
    case 508: d.fn = op_cmpb; return;
    // shifts
    case 24: d.fn = SHIFT(S_SLW); return;
    case 536: d.fn = SHIFT(S_SRW); return;
    case 792: d.fn = SHIFT(S_SRAW); return;
    case 27: d.fn = SHIFT(S_SLD); return;
    case 539: d.fn = SHIFT(S_SRD); return;
    case 794: d.fn = SHIFT(S_SRAD); return;
    case 824: d.a = static_cast<uint8_t>(d.rb); d.fn = rc ? op_srawi<true> : op_srawi<false>; return;
    // condition register
    case 19: d.fn = op_mfcr; return;   // mfcr / mfocrf
    case 144: {                        // mtcrf / mtocrf
        const unsigned fxm = bits(raw, 19, 12);
        uint32_t m = 0;
        for (int f = 0; f < 8; ++f)
            if (fxm & (0x80u >> f)) m |= 0xF0000000u >> (4 * f);
        d.imm = m;
        d.fn = op_mtcrf;
        return;
    }
    case 512: d.a = static_cast<uint8_t>(bits(raw, 25, 23)); d.fn = op_mcrxr; return;
    // loads
    case 23: d.ra = ra_or_zero; d.fn = op_ld_x<uint32_t, false>; return;
    case 55: d.fn = d.ra ? op_ld_xu<uint32_t, false> : nullptr; return;
    case 87: d.ra = ra_or_zero; d.fn = op_ld_x<uint8_t, false>; return;
    case 119: d.fn = d.ra ? op_ld_xu<uint8_t, false> : nullptr; return;
    case 279: d.ra = ra_or_zero; d.fn = op_ld_x<uint16_t, false>; return;
    case 311: d.fn = d.ra ? op_ld_xu<uint16_t, false> : nullptr; return;
    case 343: d.ra = ra_or_zero; d.fn = op_ld_x<uint16_t, true>; return;
    case 375: d.fn = d.ra ? op_ld_xu<uint16_t, true> : nullptr; return;
    case 341: d.ra = ra_or_zero; d.fn = op_ld_x<uint32_t, true>; return;
    case 373: d.fn = d.ra ? op_ld_xu<uint32_t, true> : nullptr; return;
    case 21: d.ra = ra_or_zero; d.fn = op_ld_x<uint64_t, false>; return;
    case 53: d.fn = d.ra ? op_ld_xu<uint64_t, false> : nullptr; return;
    case 790: d.ra = ra_or_zero; d.fn = op_ld_brx<uint16_t>; return;
    case 534: d.ra = ra_or_zero; d.fn = op_ld_brx<uint32_t>; return;
    case 532: d.ra = ra_or_zero; d.fn = op_ld_brx<uint64_t>; return;
    // stores
    case 151: d.ra = ra_or_zero; d.fn = op_st_x<uint32_t>; return;
    case 183: d.fn = d.ra ? op_st_xu<uint32_t> : nullptr; return;
    case 215: d.ra = ra_or_zero; d.fn = op_st_x<uint8_t>; return;
    case 247: d.fn = d.ra ? op_st_xu<uint8_t> : nullptr; return;
    case 407: d.ra = ra_or_zero; d.fn = op_st_x<uint16_t>; return;
    case 439: d.fn = d.ra ? op_st_xu<uint16_t> : nullptr; return;
    case 149: d.ra = ra_or_zero; d.fn = op_st_x<uint64_t>; return;
    case 181: d.fn = d.ra ? op_st_xu<uint64_t> : nullptr; return;
    case 918: d.ra = ra_or_zero; d.fn = op_st_brx<uint16_t>; return;
    case 662: d.ra = ra_or_zero; d.fn = op_st_brx<uint32_t>; return;
    case 660: d.ra = ra_or_zero; d.fn = op_st_brx<uint64_t>; return;
    // strings
    case 597: d.ra = ra_or_zero; d.a = static_cast<uint8_t>(d.rb); d.b = 0; d.fn = op_lsw; return;
    case 533: d.ra = ra_or_zero; d.b = 1; d.fn = op_lsw; return;
    case 725: d.ra = ra_or_zero; d.a = static_cast<uint8_t>(d.rb); d.b = 0; d.fn = op_stsw; return;
    case 661: d.ra = ra_or_zero; d.b = 1; d.fn = op_stsw; return;
    // reservations
    case 20: d.ra = ra_or_zero; d.fn = op_larx<uint32_t>; return;
    case 84: d.ra = ra_or_zero; d.fn = op_larx<uint64_t>; return;
    case 52: d.ra = ra_or_zero; d.fn = op_larx<uint8_t>; return;
    case 116: d.ra = ra_or_zero; d.fn = op_larx<uint16_t>; return;
    case 150: if (rc) { d.ra = ra_or_zero; d.fn = op_stcx<uint32_t>; } return;
    case 214: if (rc) { d.ra = ra_or_zero; d.fn = op_stcx<uint64_t>; } return;
    case 694: if (rc) { d.ra = ra_or_zero; d.fn = op_stcx<uint8_t>; } return;
    case 726: if (rc) { d.ra = ra_or_zero; d.fn = op_stcx<uint16_t>; } return;
    // storage control: cache maintenance and locking are no-ops (no caches modelled)
    case 1014: d.ra = ra_or_zero; d.fn = op_dcbz; return;   // dcbz, dcbzl
    case 86: case 54: case 278: case 246: case 982: case 22: case 758: case 166: case 134: case 486: case 390: case 230:
    case 127: case 255: case 63: case 319:   // ... dcbfep dcbtstep dcbstep dcbtep
        d.fn = op_nop;
        return;
    case 470: d.fn = op_priv_nop; return;   // dcbi
    case 598: case 854: case 566: d.fn = op_nop; return;   // sync / lwsync, mbar, tlbsync
    case 62: d.fn = op_wait; return;
    // MSR, SPRs, timebase
    case 83: d.fn = op_mfmsr; return;
    case 146: d.fn = op_mtmsr; return;
    case 131: d.fn = op_wrtee; return;
    case 163: d.a = static_cast<uint8_t>(bits(raw, 15, 15)); d.fn = op_wrteei; return;
    case 339: case 467: case 371: {
        const uint32_t spr = bits(raw, 20, 16) | (bits(raw, 15, 11) << 5);
        d.imm = spr;
        if (xo == 371) d.fn = op_mftb;
        else if (xo == 339) d.fn = spr == 8 ? op_mflr : spr == 9 ? op_mfctr : (spr == 268 || spr == 269) ? op_mftb : op_mfspr;
        else d.fn = spr == 8 ? op_mtlr : spr == 9 ? op_mtctr : op_mtspr;
        return;
    }
    case 334: case 462: {
        d.imm = bits(raw, 20, 16) | (bits(raw, 15, 11) << 5);
        d.fn = xo == 334 ? op_mfpmr : op_mtpmr;
        return;
    }
    // MMU and doorbells
    case 978: d.fn = op_tlbwe; return;
    case 946: d.fn = op_tlbre; return;
    case 914: d.ra = ra_or_zero; d.fn = op_tlbsx; return;
    case 18: d.ra = ra_or_zero; d.a = static_cast<uint8_t>(bits(raw, 22, 21)); d.fn = op_tlbilx; return;
    case 786: d.ra = ra_or_zero; d.fn = op_tlbivax; return;
    case 206: d.fn = op_msgsnd; return;
    case 238: d.fn = op_msgclr; return;
    // AltiVec loads / stores and VSCR moves
    case 7: case 39: case 71: case 103: case 359: case 135: case 167: case 199: case 231: case 487: case 6: case 38:
        d.fn = op_altivec;
        return;
    default:
        decode_fp(d, raw);
        return;
    }
}

#undef LOGICAL
#undef UNARY
#undef SHIFT

// ---------------------------------------------------------------------------
// Loop analysis for the spin / idle detection

enum class Kind { Load, Clock, Alu, Exit, Other };

Kind classify(uint32_t raw) {
    const unsigned op = raw >> 26;
    switch (op) {
    case 32: case 33: case 34: case 35: case 40: case 41: case 42: case 43: case 58: return Kind::Load;
    case 7: case 8: case 10: case 11: case 12: case 13: case 14: case 15: case 20: case 21: case 23:
    case 24: case 25: case 26: case 27: case 28: case 29: case 30: return Kind::Alu;
    case 16: return Kind::Exit;
    case 19: return bits(raw, 10, 1) == 150 ? Kind::Alu : Kind::Other;   // isync
    case 31: {
        const unsigned xo = bits(raw, 10, 1);
        switch (xo) {
        case 23: case 87: case 279: case 343: case 341: case 21: case 534: case 790: case 532: case 20: case 84: return Kind::Load;
        case 371: return Kind::Clock;
        case 339: {
            const uint32_t spr = bits(raw, 20, 16) | (bits(raw, 15, 11) << 5);
            return (spr == 268 || spr == 269 || spr == 22) ? Kind::Clock : Kind::Alu;
        }
        case 0: case 32: case 28: case 60: case 444: case 316: case 124: case 266: case 40: case 104: case 986: case 954:
        case 922: case 24: case 536: case 27: case 539: case 26: case 58: case 19: case 598: case 854: case 86: case 278:
            return Kind::Alu;
        default: return bits(raw, 5, 1) == 15 ? Kind::Alu : Kind::Other;
        }
    }
    default: return Kind::Other;
    }
}

int64_t branch_offset(uint32_t raw) {
    const unsigned op = raw >> 26;
    if (op == 18 && !(raw & 2)) return sext(raw & 0x03FFFFFC, 26);
    if (op == 16 && !(raw & 2)) return sext(raw & 0xFFFC, 16);
    return INT64_MAX;
}

void mark_loop(Insn& d, uint32_t raw, const uint32_t* page, unsigned index, bool spin_yield) {
    const unsigned op = raw >> 26;
    if (raw & 1) return;   // branch and link
    const bool uncond = op == 18;
    const bool cond = op == 16;
    if (!uncond && !cond) return;
    const int64_t off = branch_offset(raw);
    if (off > 0 || off < -32 * 4) return;
    const unsigned n = static_cast<unsigned>(-off / 4);
    if (n > index) return;
    if (uncond && (n == 0 || (n == 1 && __builtin_bswap32(page[index - 1]) == 0x60000000))) {
        d.d = 2;   // b . / nop; b .-4: the idle loop
        return;
    }
    if (!spin_yield || n == 0) return;
    bool reads = false, clock = false;
    for (unsigned k = index - n; k < index; ++k) {
        const uint32_t w = __builtin_bswap32(page[k]);
        switch (classify(w)) {
        case Kind::Load: reads = true; break;
        case Kind::Clock: reads = true; clock = true; break;
        case Kind::Alu: break;
        case Kind::Exit: {
            if (w & 1) return;
            const int64_t o = branch_offset(w);
            if (o == INT64_MAX || o <= static_cast<int64_t>(index - k) * 4) return;   // must leave the loop
            break;
        }
        default: return;
        }
    }
    if (reads) d.d = clock ? 3 : 1;
}

} // namespace

bool op_illegal(Cpu& c, const Insn& i) {
    c.m->note_illegal(c, static_cast<uint32_t>(i.imm));
    return program_interrupt(c, ESR_PIL);
}

void decode(Insn& d, uint32_t raw, const uint32_t* page, unsigned index, bool spin_yield) {
    set_illegal(d, raw);
    d.fn = nullptr;
    const unsigned op = raw >> 26;
    switch (op) {
    case 2: case 3:   // tdi / twi
        d.a = static_cast<uint8_t>(bits(raw, 25, 21));
        d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
        d.imm = static_cast<uint64_t>(sext(raw & 0xFFFF, 16));
        d.b = op == 2 ? 3 : 1;
        d.fn = d.a == 0 ? op_nop : op_trap;   // twi 0: a data dependency, never traps
        break;
    case 4: d.fn = op_altivec; break;
    case 7:
        d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
        d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
        d.imm = static_cast<uint64_t>(sext(raw & 0xFFFF, 16));
        d.fn = op_mulli;
        break;
    case 8: case 12: case 13:
        d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
        d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
        d.imm = static_cast<uint64_t>(sext(raw & 0xFFFF, 16));
        d.fn = op == 8 ? op_subfic : op == 12 ? op_addic<false> : op_addic<true>;
        break;
    case 10: case 11:
        d.a = static_cast<uint8_t>(bits(raw, 25, 23));
        d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
        if (op == 10) {
            d.imm = raw & 0xFFFF;
            d.fn = bits(raw, 21, 21) ? op_cmpli<true> : op_cmpli<false>;
        } else {
            d.imm = static_cast<uint64_t>(sext(raw & 0xFFFF, 16));
            d.fn = bits(raw, 21, 21) ? op_cmpi<true> : op_cmpi<false>;
        }
        break;
    case 14: case 15:
        d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
        d.ra = ra0(raw);
        d.imm = static_cast<uint64_t>(sext(raw & 0xFFFF, 16)) << (op == 15 ? 16 : 0);
        d.fn = d.ra == ZR ? op_li : op_addi;
        break;
    case 16: {   // bc
        const unsigned bo = bits(raw, 25, 21), bi = bits(raw, 20, 16);
        d.imm = static_cast<uint64_t>(sext(raw & 0xFFFC, 16));
        d.a = static_cast<uint8_t>(bi);
        d.b = (bo >> 3) & 1;
        d.c = static_cast<uint8_t>(bo);
        d.rd = static_cast<uint8_t>(((raw & 1) ? 2 : 0) | ((raw & 2) ? 1 : 0));   // bit 0 = AA, bit 1 = LK
        if ((raw & 3) == 0 && (bo & 0x14) == 0x04) d.fn = op_bc_cond;
        else if ((raw & 3) == 0 && (bo & 0x16) == 0x10) d.fn = op_bdnz;
        else d.fn = op_bc_gen;
        break;
    }
    case 17:
        if (raw & 2) d.fn = op_sc;
        break;
    case 18:
        d.imm = static_cast<uint64_t>(sext(raw & 0x03FFFFFC, 26));
        d.fn = (raw & 2) ? ((raw & 1) ? op_bla : op_ba) : ((raw & 1) ? op_bl : op_b);
        break;
    case 19: decode_19(d, raw); break;
    case 20: case 21: case 23: {
        d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
        d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
        d.rb = static_cast<uint8_t>(bits(raw, 15, 11));
        const unsigned sh = bits(raw, 15, 11), mb = bits(raw, 10, 6), me = bits(raw, 5, 1);
        const bool rc = raw & 1;
        d.a = static_cast<uint8_t>(sh);
        d.imm = mask64(mb + 32, me + 32);
        if (op == 20) d.fn = rc ? op_rlwimi<true> : op_rlwimi<false>;
        else if (op == 23) d.fn = rc ? op_rlwnm<true> : op_rlwnm<false>;
        else if (!rc && mb <= me) d.fn = op_rlwinm_lo;
        else d.fn = rc ? op_rlwinm<true> : op_rlwinm<false>;
        break;
    }
    case 24: case 25: case 26: case 27: case 28: case 29:
        d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
        d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
        d.imm = static_cast<uint64_t>(raw & 0xFFFF) << ((op & 1) ? 16 : 0);
        if (op == 24 && raw == 0x60000000) d.fn = op_nop;
        else if (op <= 25) d.fn = op_ori;
        else if (op <= 27) d.fn = op_xori;
        else d.fn = op_andi_rc;
        break;
    case 30: decode_30(d, raw); break;
    case 31: decode_31(d, raw); break;
    case 32: case 33: case 34: case 35: case 36: case 37: case 38: case 39:
    case 40: case 41: case 42: case 43: case 44: case 45: case 46: case 47:
        decode_d_load_store(d, raw, op);
        break;
    case 58: case 62: decode_ds(d, raw, op); break;
    case 48: case 49: case 50: case 51: case 52: case 53: case 54: case 55: case 59: case 63:
        decode_fp(d, raw);
        break;
    default: break;
    }
    if (!d.fn) {
        set_illegal(d, raw);
        return;
    }
    if (page) mark_loop(d, raw, page, index, spin_yield);
}

bool decode_stub(Cpu& c, const Insn& i) {
    Insn& slot = const_cast<Insn&>(i);
    const auto* page = reinterpret_cast<const uint32_t*>(static_cast<uintptr_t>(i.imm));
    const unsigned index = static_cast<unsigned>(i.imm2);
    decode(slot, __builtin_bswap32(page[index]), page, index, c.m->config().spin_yield);
    return slot.fn(c, slot);
}

} // namespace rtos_sim::p64

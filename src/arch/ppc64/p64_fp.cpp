// e6500 floating point: loads / stores, arithmetic, conversions and FPSCR moves.
// Arithmetic runs on the host's IEEE double in round-to-nearest; FPSCR keeps the
// control bits and the compare result (FPCC), not the sticky exception flags, and
// enabled FP exceptions never trap.

#include "p64_cpu.hpp"

#include <cmath>

namespace rtos_sim::p64 {

namespace {

constexpr uint32_t bits(uint32_t v, unsigned hi, unsigned lo) { return (v >> lo) & ((1u << (hi - lo + 1)) - 1); }
constexpr int64_t sext(uint64_t v, unsigned width) { return static_cast<int64_t>(v << (64 - width)) >> (64 - width); }

inline double fget(const Cpu& c, unsigned r) {
    double d;
    std::memcpy(&d, &c.fpr[r], 8);
    return d;
}
inline void fset(Cpu& c, unsigned r, double d) { std::memcpy(&c.fpr[r], &d, 8); }
inline uint64_t dbits(double d) {
    uint64_t v;
    std::memcpy(&v, &d, 8);
    return v;
}

#define REQUIRE_FP()                                                                    \
    do {                                                                                \
        if (P64_UNLIKELY(!(c.msr & MSR_FP))) return interrupt_at(c, IV_FP_UNAVAIL, 0, c.pc); \
    } while (0)

// single-format word -> double-format register, as the ISA's lfs (no rounding, NaNs kept)
uint64_t single_to_double(uint32_t w) {
    const uint32_t e = (w >> 23) & 0xFF;
    if (e == 0) {
        float f;
        std::memcpy(&f, &w, 4);
        return dbits(static_cast<double>(f));   // zero / denormal: exact
    }
    const uint64_t b1 = (w >> 30) & 1;
    const uint64_t mid = e == 255 ? (b1 ? 7 : 0) : (b1 ? 0 : 7);
    return (static_cast<uint64_t>(w >> 30) << 62) | (mid << 59) | (static_cast<uint64_t>(w & 0x3FFFFFFF) << 29);
}
// double-format register -> single-format word, as the ISA's stfs (bit selection, denormalising)
uint32_t double_to_single(uint64_t x) {
    const uint32_t e = static_cast<uint32_t>((x >> 52) & 0x7FF);
    if (e > 896 || (x & 0x7FFFFFFFFFFFFFFFull) == 0)
        return static_cast<uint32_t>(((x >> 62) << 30) | ((x >> 29) & 0x3FFFFFFF));
    if (e >= 874) {
        int exp = static_cast<int>(e) - 1023;
        uint64_t frac = (1ull << 52) | (x & 0xFFFFFFFFFFFFFull);   // 1.fraction, 53 bits
        while (exp < -126) {
            frac >>= 1;
            ++exp;
        }
        return static_cast<uint32_t>(((x >> 63) << 31) | ((frac >> 29) & 0x7FFFFF));
    }
    return static_cast<uint32_t>((x >> 63) << 31);   // too small: signed zero
}

inline double round_single(double d) { return static_cast<double>(static_cast<float>(d)); }

inline void set_cr1(Cpu& c) { c.cr = (c.cr & ~0x0F000000u) | (((c.fpscr >> 28) & 0xF) << 24); }
inline void set_fpcc(Cpu& c, uint32_t cc) { c.fpscr = (c.fpscr & ~0xF000u) | (cc << 12); }
// FPRF for a result (class and sign), as compares and arithmetic set it
inline void set_fprf(Cpu& c, double d) {
    uint32_t f;
    if (std::isnan(d)) f = 0x11;
    else if (std::isinf(d)) f = std::signbit(d) ? 0x09 : 0x05;
    else if (d == 0) f = std::signbit(d) ? 0x12 : 0x02;
    else if (std::fpclassify(d) == FP_SUBNORMAL) f = std::signbit(d) ? 0x18 : 0x14;
    else f = std::signbit(d) ? 0x08 : 0x04;
    c.fpscr = (c.fpscr & ~0x1F000u) | (f << 12);
}

// ---------------------------------------------------------------------------
// Loads and stores: i.b: 0 = D-form, 1 = D-form update, 2 = X-form, 3 = X-form update

inline uint64_t fp_ea(Cpu& c, const Insn& i) {
    const uint64_t off = (i.b & 2) ? c.gpr[i.rb] : i.imm;
    return (c.gpr[i.ra] + off) & c.ea_mask;
}

bool op_lfs(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint64_t ea = fp_ea(c, i);
    c.fpr[i.rd] = single_to_double(mem_rd<uint32_t>(c, ea));
    if (i.b & 1) c.gpr[i.ra] = ea;
    return true;
}
bool op_lfd(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint64_t ea = fp_ea(c, i);
    c.fpr[i.rd] = mem_rd<uint64_t>(c, ea);
    if (i.b & 1) c.gpr[i.ra] = ea;
    return true;
}
bool op_stfs(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint64_t ea = fp_ea(c, i);
    mem_wr<uint32_t>(c, ea, double_to_single(c.fpr[i.rd]));
    if (i.b & 1) c.gpr[i.ra] = ea;
    return true;
}
bool op_stfd(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint64_t ea = fp_ea(c, i);
    mem_wr<uint64_t>(c, ea, c.fpr[i.rd]);
    if (i.b & 1) c.gpr[i.ra] = ea;
    return true;
}
bool op_stfiwx(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    mem_wr<uint32_t>(c, fp_ea(c, i), static_cast<uint32_t>(c.fpr[i.rd]));
    return true;
}
// i.c: 1 = lfiwax (sign extend), 0 = lfiwzx
bool op_lfiwx(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint32_t w = mem_rd<uint32_t>(c, fp_ea(c, i));
    c.fpr[i.rd] = i.c ? static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(w))) : w;
    return true;
}

// ---------------------------------------------------------------------------
// Arithmetic: i.a = operation, i.c = single precision, i.d bit 0 = Rc

enum FpOp : uint8_t {
    F_ADD, F_SUB, F_MUL, F_DIV, F_SQRT, F_SEL, F_RE, F_RSQRTE, F_MADD, F_MSUB, F_NMADD, F_NMSUB,
};

bool op_farith(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const double a = fget(c, i.ra), b = fget(c, i.rb), cc = fget(c, i.rc);
    double r = 0;
    switch (i.a) {
    case F_ADD: r = a + b; break;
    case F_SUB: r = a - b; break;
    case F_MUL: r = a * cc; break;
    case F_DIV: r = a / b; break;
    case F_SQRT: r = std::sqrt(b); break;
    case F_SEL: r = (a >= 0.0) ? cc : b; break;
    case F_RE: r = 1.0 / b; break;
    case F_RSQRTE: r = 1.0 / std::sqrt(b); break;
    case F_MADD: r = std::fma(a, cc, b); break;
    case F_MSUB: r = std::fma(a, cc, -b); break;
    case F_NMADD: r = -std::fma(a, cc, b); break;
    case F_NMSUB: r = -std::fma(a, cc, -b); break;
    default: break;
    }
    if (i.c) r = round_single(r);
    fset(c, i.rd, r);
    if (i.a != F_SEL) set_fprf(c, r);
    if (i.d & 1) set_cr1(c);
    return true;
}

// moves and sign operations: i.a: 0 fmr, 1 fneg, 2 fabs, 3 fnabs, 4 fcpsgn
bool op_fmove(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint64_t b = c.fpr[i.rb];
    uint64_t r = b;
    switch (i.a) {
    case 1: r = b ^ (1ull << 63); break;
    case 2: r = b & ~(1ull << 63); break;
    case 3: r = b | (1ull << 63); break;
    case 4: r = (b & ~(1ull << 63)) | (c.fpr[i.ra] & (1ull << 63)); break;
    default: break;
    }
    c.fpr[i.rd] = r;
    if (i.d & 1) set_cr1(c);
    return true;
}

bool op_frsp(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const double r = round_single(fget(c, i.rb));
    fset(c, i.rd, r);
    set_fprf(c, r);
    if (i.d & 1) set_cr1(c);
    return true;
}

// rounding by FPSCR[RN] (i.c = 1: toward zero, the "z" forms)
double round_int(const Cpu& c, double d, bool toward_zero) {
    if (toward_zero) return std::trunc(d);
    switch (c.fpscr & 3) {
    case 0: return std::nearbyint(d);   // host mode is round-to-nearest-even
    case 1: return std::trunc(d);
    case 2: return std::ceil(d);
    default: return std::floor(d);
    }
}

// float -> integer: i.a: 0 = signed word, 1 = signed doubleword, 2 = unsigned word, 3 = unsigned doubleword
bool op_fcti(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const double b = fget(c, i.rb);
    uint64_t r;
    if (std::isnan(b)) {
        r = i.a == 0 ? 0x80000000ull : i.a == 1 ? 0x8000000000000000ull : 0;
        c.fpscr |= 0xA0000100;   // FX, VX, VXCVI
    } else {
        const double t = round_int(c, b, i.c);
        switch (i.a) {
        case 0: r = t >= 2147483647.0 ? 0x7FFFFFFFull : t <= -2147483648.0 ? 0x80000000ull
                                                              : static_cast<uint32_t>(static_cast<int32_t>(t));
            break;
        case 1: r = t >= 9223372036854775807.0 ? 0x7FFFFFFFFFFFFFFFull : t <= -9223372036854775808.0
                                                                              ? 0x8000000000000000ull
                                                                              : static_cast<uint64_t>(static_cast<int64_t>(t));
            break;
        case 2: r = t >= 4294967295.0 ? 0xFFFFFFFFull : t <= 0 ? 0 : static_cast<uint32_t>(t); break;
        default: r = t >= 18446744073709551615.0 ? ~0ull : t <= 0 ? 0 : static_cast<uint64_t>(t); break;
        }
    }
    c.fpr[i.rd] = r;
    if (i.d & 1) set_cr1(c);
    return true;
}

// integer -> float: i.a: 0 = signed, 1 = unsigned; i.c = single precision
bool op_fcfid(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint64_t v = c.fpr[i.rb];
    double r = i.a ? static_cast<double>(v) : static_cast<double>(static_cast<int64_t>(v));
    if (i.c) r = i.a ? static_cast<double>(static_cast<float>(v)) : static_cast<double>(static_cast<float>(static_cast<int64_t>(v)));
    fset(c, i.rd, r);
    set_fprf(c, r);
    if (i.d & 1) set_cr1(c);
    return true;
}

// round to integral: i.a: 0 nearest (away), 1 toward zero, 2 up, 3 down
bool op_fri(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const double b = fget(c, i.rb);
    double r;
    switch (i.a) {
    case 0: r = std::round(b); break;
    case 1: r = std::trunc(b); break;
    case 2: r = std::ceil(b); break;
    default: r = std::floor(b); break;
    }
    fset(c, i.rd, r);
    set_fprf(c, r);
    if (i.d & 1) set_cr1(c);
    return true;
}

// fcmpu / fcmpo: i.a = BF
bool op_fcmp(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const double a = fget(c, i.ra), b = fget(c, i.rb);
    uint32_t cc;
    if (std::isnan(a) || std::isnan(b)) cc = 1;
    else if (a < b) cc = 8;
    else if (a > b) cc = 4;
    else cc = 2;
    const unsigned sh = (7 - i.a) * 4;
    c.cr = (c.cr & ~(0xFu << sh)) | (cc << sh);
    set_fpcc(c, cc);
    return true;
}

bool op_mffs(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    c.fpr[i.rd] = c.fpscr;
    if (i.d & 1) set_cr1(c);
    return true;
}
// mtfsf: i.imm = mask of the FPSCR fields written
bool op_mtfsf(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint32_t m = static_cast<uint32_t>(i.imm) & ~0x60000000u;   // FEX and VX are summaries
    c.fpscr = (c.fpscr & ~m) | (static_cast<uint32_t>(c.fpr[i.rb]) & m);
    if (i.d & 1) set_cr1(c);
    return true;
}
// mtfsfi: i.a = BF, i.imm = U
bool op_mtfsfi(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const unsigned sh = (7 - i.a) * 4;
    c.fpscr = (c.fpscr & ~(0xFu << sh)) | (static_cast<uint32_t>(i.imm) << sh);
    if (i.d & 1) set_cr1(c);
    return true;
}
// mtfsb0 / mtfsb1: i.a = BT, i.c = value
bool op_mtfsb(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const uint32_t m = 1u << (31 - i.a);
    c.fpscr = i.c ? (c.fpscr | m) : (c.fpscr & ~m);
    if (i.d & 1) set_cr1(c);
    return true;
}
// mcrfs: i.a = BF, i.b = BFA
bool op_mcrfs(Cpu& c, const Insn& i) {
    REQUIRE_FP();
    const unsigned shs = (7 - i.b) * 4, shd = (7 - i.a) * 4;
    const uint32_t f = (c.fpscr >> shs) & 0xF;
    c.cr = (c.cr & ~(0xFu << shd)) | (f << shd);
    c.fpscr &= ~((0x9FF80700u >> shs & 0xF) << shs);   // clears the exception bits copied
    return true;
}

void set_arith(Insn& d, uint8_t opk, bool single) {
    d.a = opk;
    d.c = single;
    d.fn = op_farith;
}

} // namespace

bool decode_fp(Insn& d, uint32_t raw) {
    const unsigned op = raw >> 26;
    d.rd = static_cast<uint8_t>(bits(raw, 25, 21));
    d.ra = static_cast<uint8_t>(bits(raw, 20, 16));
    d.rb = static_cast<uint8_t>(bits(raw, 15, 11));
    d.rc = static_cast<uint8_t>(bits(raw, 10, 6));
    d.d = raw & 1;
    const uint8_t ra_or_zero = d.ra ? d.ra : ZR;

    if (op >= 48 && op <= 55) {
        const bool update = op & 1;
        if (update && d.ra == 0) return false;
        if (!update) d.ra = ra_or_zero;
        d.imm = static_cast<uint64_t>(sext(raw & 0xFFFF, 16));
        d.b = update ? 1 : 0;
        d.d = 0;
        switch (op & ~1u) {
        case 48: d.fn = op_lfs; break;
        case 50: d.fn = op_lfd; break;
        case 52: d.fn = op_stfs; break;
        default: d.fn = op_stfd; break;
        }
        return true;
    }
    if (op == 31) {
        const unsigned xo = bits(raw, 10, 1);
        d.d = 0;
        switch (xo) {
        case 535: case 567: case 599: case 631: case 663: case 695: case 727: case 759: {
            const bool update = (xo & 32) != 0;
            if (update && d.ra == 0) return false;
            if (!update) d.ra = ra_or_zero;
            d.b = update ? 3 : 2;
            switch (xo & ~32u) {
            case 535: d.fn = op_lfs; break;
            case 599: d.fn = op_lfd; break;
            case 663: d.fn = op_stfs; break;
            default: d.fn = op_stfd; break;
            }
            return true;
        }
        case 983: d.ra = ra_or_zero; d.b = 2; d.fn = op_stfiwx; return true;
        case 855: d.ra = ra_or_zero; d.b = 2; d.c = 1; d.fn = op_lfiwx; return true;
        case 887: d.ra = ra_or_zero; d.b = 2; d.c = 0; d.fn = op_lfiwx; return true;
        default: return false;
        }
    }
    if (op == 59) {
        switch (bits(raw, 5, 1)) {
        case 18: set_arith(d, F_DIV, true); return true;
        case 20: set_arith(d, F_SUB, true); return true;
        case 21: set_arith(d, F_ADD, true); return true;
        case 22: set_arith(d, F_SQRT, true); return true;
        case 24: set_arith(d, F_RE, true); return true;
        case 25: set_arith(d, F_MUL, true); return true;
        case 26: set_arith(d, F_RSQRTE, true); return true;
        case 28: set_arith(d, F_MSUB, true); return true;
        case 29: set_arith(d, F_MADD, true); return true;
        case 30: set_arith(d, F_NMSUB, true); return true;
        case 31: set_arith(d, F_NMADD, true); return true;
        default: break;
        }
        switch (bits(raw, 10, 1)) {
        case 846: d.a = 0; d.c = 1; d.fn = op_fcfid; return true;   // fcfids
        case 974: d.a = 1; d.c = 1; d.fn = op_fcfid; return true;   // fcfidus
        default: return false;
        }
    }
    if (op == 63) {
        switch (bits(raw, 5, 1)) {
        case 18: set_arith(d, F_DIV, false); return true;
        case 20: set_arith(d, F_SUB, false); return true;
        case 21: set_arith(d, F_ADD, false); return true;
        case 22: set_arith(d, F_SQRT, false); return true;
        case 23: set_arith(d, F_SEL, false); return true;
        case 24: set_arith(d, F_RE, false); return true;
        case 25: set_arith(d, F_MUL, false); return true;
        case 26: set_arith(d, F_RSQRTE, false); return true;
        case 28: set_arith(d, F_MSUB, false); return true;
        case 29: set_arith(d, F_MADD, false); return true;
        case 30: set_arith(d, F_NMSUB, false); return true;
        case 31: set_arith(d, F_NMADD, false); return true;
        default: break;
        }
        switch (bits(raw, 10, 1)) {
        case 0: case 32: d.a = static_cast<uint8_t>(bits(raw, 25, 23)); d.fn = op_fcmp; return true;
        case 12: d.fn = op_frsp; return true;
        case 14: d.a = 0; d.c = 0; d.fn = op_fcti; return true;    // fctiw
        case 15: d.a = 0; d.c = 1; d.fn = op_fcti; return true;    // fctiwz
        case 814: d.a = 1; d.c = 0; d.fn = op_fcti; return true;   // fctid
        case 815: d.a = 1; d.c = 1; d.fn = op_fcti; return true;   // fctidz
        case 142: d.a = 2; d.c = 0; d.fn = op_fcti; return true;   // fctiwu
        case 143: d.a = 2; d.c = 1; d.fn = op_fcti; return true;   // fctiwuz
        case 942: d.a = 3; d.c = 0; d.fn = op_fcti; return true;   // fctidu
        case 943: d.a = 3; d.c = 1; d.fn = op_fcti; return true;   // fctiduz
        case 846: d.a = 0; d.c = 0; d.fn = op_fcfid; return true;
        case 974: d.a = 1; d.c = 0; d.fn = op_fcfid; return true;   // fcfidu
        case 72: d.a = 0; d.fn = op_fmove; return true;
        case 40: d.a = 1; d.fn = op_fmove; return true;
        case 264: d.a = 2; d.fn = op_fmove; return true;
        case 136: d.a = 3; d.fn = op_fmove; return true;
        case 8: d.a = 4; d.fn = op_fmove; return true;
        case 392: d.a = 0; d.fn = op_fri; return true;
        case 424: d.a = 1; d.fn = op_fri; return true;
        case 456: d.a = 2; d.fn = op_fri; return true;
        case 488: d.a = 3; d.fn = op_fri; return true;
        case 583: d.fn = op_mffs; return true;
        case 711: {
            const unsigned flm = bits(raw, 24, 17);
            uint32_t m = 0;
            for (int f = 0; f < 8; ++f)
                if (flm & (0x80u >> f)) m |= 0xF0000000u >> (4 * f);
            d.imm = m;
            d.fn = op_mtfsf;
            return true;
        }
        case 134: d.a = static_cast<uint8_t>(bits(raw, 25, 23)); d.imm = bits(raw, 15, 12); d.fn = op_mtfsfi; return true;
        case 38: d.a = static_cast<uint8_t>(bits(raw, 25, 21)); d.c = 1; d.fn = op_mtfsb; return true;
        case 70: d.a = static_cast<uint8_t>(bits(raw, 25, 21)); d.c = 0; d.fn = op_mtfsb; return true;
        case 64: d.a = static_cast<uint8_t>(bits(raw, 25, 23)); d.b = static_cast<uint8_t>(bits(raw, 20, 18)); d.fn = op_mcrfs; return true;
        default: return false;
        }
    }
    return false;
}

} // namespace rtos_sim::p64

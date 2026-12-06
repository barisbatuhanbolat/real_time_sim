// x87 floating point unit. Registers are kept as host long double (80-bit
// extended on x86 hosts); exceptions are always treated as masked.

#include "x86_internal.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace rtos_sim::x86 {

namespace {

constexpr uint16_t C0 = 0x100, C1 = 0x200, C2 = 0x400, C3 = 0x4000;
constexpr uint16_t FSW_IE = 0x01, FSW_ZE = 0x04, FSW_SF = 0x40;

X86_INLINE f80& st(Cpu& c, int k) { return c.st[(c.ftop + k) & 7]; }
X86_INLINE bool st_valid(const Cpu& c, int k) { return (c.ftag_valid >> ((c.ftop + k) & 7)) & 1; }

f80 indefinite() { return -std::numeric_limits<f80>::quiet_NaN(); }

void fpush(Cpu& c, f80 v) {
    c.ftop = (c.ftop - 1) & 7;
    if ((c.ftag_valid >> c.ftop) & 1) {   // stack overflow
        c.fsw |= FSW_IE | FSW_SF | C1;
        v = indefinite();
    }
    c.st[c.ftop] = v;
    c.ftag_valid = static_cast<uint8_t>(c.ftag_valid | (1u << c.ftop));
}

void fpop(Cpu& c) {
    c.ftag_valid = static_cast<uint8_t>(c.ftag_valid & ~(1u << c.ftop));
    c.ftop = (c.ftop + 1) & 7;
}

f80 fget(Cpu& c, int k) {
    if (!st_valid(c, k)) {   // stack underflow
        c.fsw = static_cast<uint16_t>((c.fsw | FSW_IE | FSW_SF) & ~C1);
        return indefinite();
    }
    return st(c, k);
}

void fset(Cpu& c, int k, f80 v) {
    const int p = (c.ftop + k) & 7;
    c.st[p] = v;
    c.ftag_valid = static_cast<uint8_t>(c.ftag_valid | (1u << p));
}

int fpu_rc(const Cpu& c) { return (c.fcw >> 10) & 3; }

f80 round_fpu(const Cpu& c, f80 v) {
    switch (fpu_rc(c)) {
    case 0: return std::nearbyint(v);
    case 1: return std::floor(v);
    case 2: return std::ceil(v);
    default: return std::trunc(v);
    }
}

template <typename I> I to_int_fpu(Cpu& c, f80 v, bool truncate) {
    constexpr I indef = std::numeric_limits<I>::min();
    if (std::isnan(v)) { c.fsw |= FSW_IE; return indef; }
    const f80 r = truncate ? std::trunc(v) : round_fpu(c, v);
    const f80 lo = static_cast<f80>(indef);
    if (r < lo || r >= -lo) { c.fsw |= FSW_IE; return indef; }
    return static_cast<I>(r);
}

f80 load_f80(Cpu& c, uint64_t a) {
    uint8_t raw[16] = {};
    c.read_bytes(a, raw, 10);
    f80 v;
    std::memcpy(&v, raw, sizeof(v) < 16 ? sizeof(v) : 16);
    return v;
}

void store_f80(Cpu& c, uint64_t a, f80 v) {
    uint8_t raw[16] = {};
    std::memcpy(raw, &v, sizeof(v) < 16 ? sizeof(v) : 16);
    c.write_bytes(a, raw, 10);
}

f80 load_mem_fp(Cpu& c, uint64_t a, int kind) {   // kind: 0 m32fp, 1 m64fp
    if (kind == 0) {
        const uint32_t u = static_cast<uint32_t>(c.rd<4>(a));
        float f;
        std::memcpy(&f, &u, 4);
        return f;
    }
    const uint64_t u = c.rd<8>(a);
    double d;
    std::memcpy(&d, &u, 8);
    return d;
}

f80 load_mem_int(Cpu& c, uint64_t a, int size) {
    switch (size) {
    case 2: return static_cast<int16_t>(c.rd<2>(a));
    case 4: return static_cast<int32_t>(c.rd<4>(a));
    default: return static_cast<int64_t>(c.rd<8>(a));
    }
}

f80 arith(Cpu& c, int op, f80 a, f80 b) {
    switch (op) {
    case 0: return a + b;
    case 1: return a * b;
    case 4: return a - b;
    case 5: return b - a;
    case 6: if (b == 0 && !std::isnan(a)) c.fsw |= FSW_ZE; return a / b;
    default: if (a == 0 && !std::isnan(b)) c.fsw |= FSW_ZE; return b / a;
    }
}

void set_cc(Cpu& c, uint16_t cc) { c.fsw = static_cast<uint16_t>((c.fsw & ~(C0 | C1 | C2 | C3)) | cc); }

void fcom(Cpu& c, f80 a, f80 b) {
    if (std::isnan(a) || std::isnan(b)) set_cc(c, C0 | C2 | C3);
    else if (a > b) set_cc(c, 0);
    else if (a < b) set_cc(c, C0);
    else set_cc(c, C3);
}

void fcomi(Cpu& c, f80 a, f80 b) {
    uint64_t f;
    if (std::isnan(a) || std::isnan(b)) f = F_ZF | F_PF | F_CF;
    else if (a > b) f = 0;
    else if (a < b) f = F_CF;
    else f = F_ZF;
    set_eager_flags(c, f);
    c.fsw &= static_cast<uint16_t>(~C1);
}

uint16_t full_fsw(const Cpu& c) { return static_cast<uint16_t>((c.fsw & ~0x3800) | ((c.ftop & 7) << 11)); }

// FNSTENV / FLDENV (protected-mode layout; 14 bytes for 16-bit operand size)
void store_env(Cpu& c, uint64_t a, bool o16) {
    const uint16_t tw = x87_full_tag_word(c);
    if (o16) {
        c.wr<2>(a + 0, c.fcw);
        c.wr<2>(a + 2, full_fsw(c));
        c.wr<2>(a + 4, tw);
        c.wr<2>(a + 6, c.fip);
        c.wr<2>(a + 8, c.fop & 0x7FF);
        c.wr<2>(a + 10, c.fdp);
        c.wr<2>(a + 12, 0);
    } else {
        c.wr<4>(a + 0, 0xFFFF0000u | c.fcw);
        c.wr<4>(a + 4, 0xFFFF0000u | full_fsw(c));
        c.wr<4>(a + 8, 0xFFFF0000u | tw);
        c.wr<4>(a + 12, c.fip & 0xFFFFFFFF);
        c.wr<4>(a + 16, (static_cast<uint32_t>(c.fop & 0x7FF) << 16) | c.seg[SEG_CS].sel);
        c.wr<4>(a + 20, c.fdp & 0xFFFFFFFF);
        c.wr<4>(a + 24, 0xFFFF0000u | c.seg[SEG_DS].sel);
    }
}

void load_env(Cpu& c, uint64_t a, bool o16) {
    uint16_t cw, sw, tw;
    if (o16) {
        cw = static_cast<uint16_t>(c.rd<2>(a + 0));
        sw = static_cast<uint16_t>(c.rd<2>(a + 2));
        tw = static_cast<uint16_t>(c.rd<2>(a + 4));
    } else {
        cw = static_cast<uint16_t>(c.rd<4>(a + 0));
        sw = static_cast<uint16_t>(c.rd<4>(a + 4));
        tw = static_cast<uint16_t>(c.rd<4>(a + 8));
        c.fip = c.rd<4>(a + 12);
        c.fop = static_cast<uint16_t>((c.rd<4>(a + 16) >> 16) & 0x7FF);
        c.fdp = c.rd<4>(a + 20);
    }
    c.fcw = cw;
    c.fsw = sw;
    c.ftop = (sw >> 11) & 7;
    uint8_t valid = 0;
    for (int k = 0; k < 8; ++k) if (((tw >> (2 * k)) & 3) != 3) valid = static_cast<uint8_t>(valid | (1u << k));
    c.ftag_valid = valid;
}

void fninit(Cpu& c) {
    c.fcw = 0x37F;
    c.fsw = 0;
    c.ftop = 0;
    c.ftag_valid = 0;
    c.fop = 0;
    c.fip = 0;
    c.fdp = 0;
}

void fxam(Cpu& c) {
    const f80 v = st(c, 0);
    uint16_t cc = std::signbit(v) ? C1 : 0;
    if (!st_valid(c, 0)) cc |= C3 | C0;
    else if (std::isnan(v)) cc |= C0;
    else if (std::isinf(v)) cc |= C2 | C0;
    else if (v == 0) cc |= C3;
    else if (std::fpclassify(v) == FP_SUBNORMAL) cc |= C3 | C2;
    else cc |= C2;
    set_cc(c, cc);
}

uint64_t bcd_to_int(const uint8_t* b, bool& neg) {
    uint64_t v = 0;
    for (int k = 8; k >= 0; --k) v = v * 100 + (b[k] >> 4) * 10 + (b[k] & 15);
    neg = b[9] & 0x80;
    return v;
}

void fprem(Cpu& c, bool ieee) {
    const f80 a = fget(c, 0), b = fget(c, 1);
    if (std::isnan(a) || std::isnan(b) || std::isinf(a) || b == 0) {
        fset(c, 0, indefinite());
        c.fsw |= FSW_IE;
        set_cc(c, 0);
        return;
    }
    const f80 r = ieee ? std::remainder(a, b) : std::fmod(a, b);
    const f80 q = ieee ? std::nearbyint((a - r) / b) : std::trunc((a - r) / b);
    const uint64_t qb = static_cast<uint64_t>(std::fmod(std::fabs(q), static_cast<f80>(8)));
    uint16_t cc = 0;
    if (qb & 1) cc |= C1;
    if (qb & 2) cc |= C3;
    if (qb & 4) cc |= C0;
    set_cc(c, cc);   // C2 = 0: reduction complete
    fset(c, 0, r);
}

void exec_reg(Cpu& c, const Insn& i) {
    const int sti = i.rm & 7;
    const uint8_t op = i.op;
    switch (i.opc) {
    case 0xD8:   // ST0 = ST0 op ST(i)
        if (op == 2 || op == 3) {
            fcom(c, fget(c, 0), fget(c, sti));
            if (op == 3) fpop(c);
            return;
        }
        fset(c, 0, arith(c, op, fget(c, 0), fget(c, sti)));
        return;
    case 0xD9:
        switch (op) {
        case 0: { const f80 v = fget(c, sti); fpush(c, v); return; }
        case 1: { const f80 a = fget(c, 0), b = fget(c, sti); fset(c, 0, b); fset(c, sti, a); set_cc(c, c.fsw & (C0 | C2 | C3)); return; }
        case 2: return;   // FNOP
        case 3: { const f80 v = fget(c, 0); fset(c, sti, v); fpop(c); return; }   // FSTP1 alias
        case 4:
            switch (sti) {
            case 0: fset(c, 0, -fget(c, 0)); return;
            case 1: fset(c, 0, std::fabs(fget(c, 0))); return;
            case 4: fcom(c, fget(c, 0), 0.0L); return;
            case 5: fxam(c); return;
            default: raise_ud();
            }
        case 5: {
            static const f80 k[7] = {1.0L, 3.32192809488736234787031942948939018L, 1.44269504088896340735992468100189214L,
                                     3.14159265358979323846264338327950288L, 0.301029995663981195213738894724493027L,
                                     0.693147180559945309417232121458176568L, 0.0L};
            if (sti == 7) raise_ud();
            fpush(c, k[sti]);
            return;
        }
        case 6:
            switch (sti) {
            case 0: fset(c, 0, std::expm1(fget(c, 0) * 0.693147180559945309417232121458176568L)); return;   // F2XM1
            case 1: { const f80 x = fget(c, 0), y = fget(c, 1); fset(c, 1, y * std::log2(x)); fpop(c); return; }   // FYL2X
            case 2: { const f80 x = fget(c, 0); fset(c, 0, std::tan(x)); fpush(c, 1.0L); set_cc(c, 0); return; }  // FPTAN
            case 3: { const f80 x = fget(c, 0), y = fget(c, 1); fset(c, 1, std::atan2(y, x)); fpop(c); return; }  // FPATAN
            case 4: {   // FXTRACT
                const f80 x = fget(c, 0);
                if (x == 0) { fset(c, 0, -std::numeric_limits<f80>::infinity()); fpush(c, x); c.fsw |= FSW_ZE; return; }
                const f80 e = std::logb(x);
                fset(c, 0, e);
                fpush(c, std::scalbn(x, -static_cast<int>(e)));
                return;
            }
            case 5: fprem(c, true); return;
            case 6: c.ftop = (c.ftop - 1) & 7; set_cc(c, 0); return;   // FDECSTP
            default: c.ftop = (c.ftop + 1) & 7; set_cc(c, 0); return;  // FINCSTP
            }
        default:   // 7
            switch (sti) {
            case 0: fprem(c, false); return;
            case 1: { const f80 x = fget(c, 0), y = fget(c, 1); fset(c, 1, y * std::log1p(x) / 0.693147180559945309417232121458176568L); fpop(c); return; }
            case 2: fset(c, 0, std::sqrt(fget(c, 0))); return;
            case 3: { const f80 x = fget(c, 0); fset(c, 0, std::sin(x)); fpush(c, std::cos(x)); set_cc(c, 0); return; }
            case 4: fset(c, 0, round_fpu(c, fget(c, 0))); return;
            case 5: {
                const f80 x = fget(c, 0), y = fget(c, 1);
                const f80 t = std::trunc(y);
                const long e = (t > 65536) ? 65536 : (t < -65536) ? -65536 : static_cast<long>(t);
                fset(c, 0, std::scalbln(x, e));
                return;
            }
            case 6: fset(c, 0, std::sin(fget(c, 0))); set_cc(c, 0); return;
            default: fset(c, 0, std::cos(fget(c, 0))); set_cc(c, 0); return;
            }
        }
    case 0xDA: {
        if (op == 5 && sti == 1) {   // FUCOMPP
            fcom(c, fget(c, 0), fget(c, 1));
            fpop(c);
            fpop(c);
            return;
        }
        if (op > 3) raise_ud();
        static const uint8_t cc_tab[4] = {0x2, 0x4, 0x6, 0xA};   // B, E, BE, P(U)
        if (c.cond(cc_tab[op])) fset(c, 0, fget(c, sti));
        return;
    }
    case 0xDB:
        switch (op) {
        case 0: case 1: case 2: case 3: {
            static const uint8_t cc_tab[4] = {0x3, 0x5, 0x7, 0xB};   // NB, NE, NBE, NP(NU)
            if (c.cond(cc_tab[op])) fset(c, 0, fget(c, sti));
            return;
        }
        case 4:
            if (sti == 2) { c.fsw &= 0x7F00; return; }           // FNCLEX
            if (sti == 3) { fninit(c); return; }                  // FNINIT
            if (sti == 0 || sti == 1 || sti == 4) return;        // FENI/FDISI/FSETPM: no-ops
            raise_ud();
        case 5: fcomi(c, fget(c, 0), fget(c, sti)); return;      // FUCOMI
        case 6: fcomi(c, fget(c, 0), fget(c, sti)); return;      // FCOMI
        default: raise_ud();
        }
    case 0xDC: case 0xDE: {
        if (op == 2 || op == 3) {
            if (i.opc == 0xDE && !(op == 3 && sti == 1)) raise_ud();
            fcom(c, fget(c, 0), fget(c, i.opc == 0xDE ? 1 : sti));
            if (i.opc == 0xDE) { fpop(c); fpop(c); }
            else if (op == 3) fpop(c);
            return;
        }
        const int aop = (op >= 4) ? (op ^ 1) : op;   // ST(i) = ST(i) op ST0
        fset(c, sti, arith(c, aop, fget(c, sti), fget(c, 0)));
        if (i.opc == 0xDE) fpop(c);
        return;
    }
    case 0xDD:
        switch (op) {
        case 0: c.ftag_valid = static_cast<uint8_t>(c.ftag_valid & ~(1u << ((c.ftop + sti) & 7))); return;   // FFREE
        case 1: { const f80 a = fget(c, 0), b = fget(c, sti); fset(c, 0, b); fset(c, sti, a); return; }
        case 2: fset(c, sti, fget(c, 0)); return;                     // FST
        case 3: fset(c, sti, fget(c, 0)); fpop(c); return;            // FSTP
        case 4: fcom(c, fget(c, 0), fget(c, sti)); return;            // FUCOM
        case 5: fcom(c, fget(c, 0), fget(c, sti)); fpop(c); return;   // FUCOMP
        default: raise_ud();
        }
    default:   // 0xDF
        switch (op) {
        case 4:
            if (sti != 0) raise_ud();
            c.set<2>(RAX, full_fsw(c));                                // FNSTSW AX
            return;
        case 5: fcomi(c, fget(c, 0), fget(c, sti)); fpop(c); return;  // FUCOMIP
        case 6: fcomi(c, fget(c, 0), fget(c, sti)); fpop(c); return;  // FCOMIP
        case 0: c.ftag_valid = static_cast<uint8_t>(c.ftag_valid & ~(1u << ((c.ftop + sti) & 7))); fpop(c); return;   // FFREEP
        case 1: { const f80 a = fget(c, 0), b = fget(c, sti); fset(c, 0, b); fset(c, sti, a); return; }
        case 2: case 3: fset(c, sti, fget(c, 0)); fpop(c); return;
        default: raise_ud();
        }
    }
}

void exec_mem(Cpu& c, const Insn& i) {
    const uint64_t a = ea(c, i);
    const uint8_t op = i.op;
    switch (i.opc) {
    case 0xD8: case 0xDC: case 0xDA: case 0xDE: {
        f80 m;
        if (i.opc == 0xD8) m = load_mem_fp(c, a, 0);
        else if (i.opc == 0xDC) m = load_mem_fp(c, a, 1);
        else m = load_mem_int(c, a, i.opc == 0xDA ? 4 : 2);
        if (op == 2 || op == 3) {
            fcom(c, fget(c, 0), m);
            if (op == 3) fpop(c);
            return;
        }
        fset(c, 0, arith(c, op, fget(c, 0), m));
        return;
    }
    case 0xD9:
        switch (op) {
        case 0: fpush(c, load_mem_fp(c, a, 0)); return;
        case 2: case 3: {
            const float f = static_cast<float>(fget(c, 0));
            uint32_t u;
            std::memcpy(&u, &f, 4);
            c.wr<4>(a, u);
            if (op == 3) fpop(c);
            return;
        }
        case 4: load_env(c, a, i.osz == 2); return;                        // FLDENV
        case 5: c.fcw = static_cast<uint16_t>(c.rd<2>(a)); return;         // FLDCW
        case 6: store_env(c, a, i.osz == 2); c.fcw |= 0x3F; return;        // FNSTENV
        case 7: c.wr<2>(a, c.fcw); return;                                 // FNSTCW
        default: raise_ud();
        }
    case 0xDB:
        switch (op) {
        case 0: fpush(c, load_mem_int(c, a, 4)); return;
        case 1: c.wr<4>(a, static_cast<uint32_t>(to_int_fpu<int32_t>(c, fget(c, 0), true))); fpop(c); return;
        case 2: case 3:
            c.wr<4>(a, static_cast<uint32_t>(to_int_fpu<int32_t>(c, fget(c, 0), false)));
            if (op == 3) fpop(c);
            return;
        case 5: fpush(c, load_f80(c, a)); return;
        case 7: store_f80(c, a, fget(c, 0)); fpop(c); return;
        default: raise_ud();
        }
    case 0xDD:
        switch (op) {
        case 0: fpush(c, load_mem_fp(c, a, 1)); return;
        case 1: c.wr<8>(a, static_cast<uint64_t>(to_int_fpu<int64_t>(c, fget(c, 0), true))); fpop(c); return;
        case 2: case 3: {
            const double d = static_cast<double>(fget(c, 0));
            uint64_t u;
            std::memcpy(&u, &d, 8);
            c.wr<8>(a, u);
            if (op == 3) fpop(c);
            return;
        }
        case 4: {   // FRSTOR
            const bool o16 = i.osz == 2;
            load_env(c, a, o16);
            const uint64_t regs = a + (o16 ? 14 : 28);
            for (int k = 0; k < 8; ++k) c.st[(c.ftop + k) & 7] = load_f80(c, regs + static_cast<uint64_t>(k) * 10);
            return;
        }
        case 6: {   // FNSAVE
            const bool o16 = i.osz == 2;
            store_env(c, a, o16);
            const uint64_t regs = a + (o16 ? 14 : 28);
            for (int k = 0; k < 8; ++k) store_f80(c, regs + static_cast<uint64_t>(k) * 10, c.st[(c.ftop + k) & 7]);
            fninit(c);
            return;
        }
        case 7: c.wr<2>(a, full_fsw(c)); return;   // FNSTSW m16
        default: raise_ud();
        }
    default:   // 0xDF
        switch (op) {
        case 0: fpush(c, load_mem_int(c, a, 2)); return;
        case 1: c.wr<2>(a, static_cast<uint16_t>(to_int_fpu<int16_t>(c, fget(c, 0), true))); fpop(c); return;
        case 2: case 3:
            c.wr<2>(a, static_cast<uint16_t>(to_int_fpu<int16_t>(c, fget(c, 0), false)));
            if (op == 3) fpop(c);
            return;
        case 4: {   // FBLD
            uint8_t b[10];
            c.read_bytes(a, b, 10);
            bool neg;
            const f80 v = static_cast<f80>(bcd_to_int(b, neg));
            fpush(c, neg ? -v : v);
            return;
        }
        case 5: fpush(c, load_mem_int(c, a, 8)); return;
        case 6: {   // FBSTP
            f80 v = round_fpu(c, fget(c, 0));
            uint8_t b[10] = {};
            if (v < 0) { b[9] = 0x80; v = -v; }
            uint64_t u = (v < 1e18L) ? static_cast<uint64_t>(v) : 0;
            for (int k = 0; k < 9; ++k) {
                const uint8_t lo = static_cast<uint8_t>(u % 10);
                u /= 10;
                const uint8_t hi = static_cast<uint8_t>(u % 10);
                u /= 10;
                b[k] = static_cast<uint8_t>(lo | (hi << 4));
            }
            c.write_bytes(a, b, 10);
            fpop(c);
            return;
        }
        default:   // 7: FISTP m64
            c.wr<8>(a, static_cast<uint64_t>(to_int_fpu<int64_t>(c, fget(c, 0), false)));
            fpop(c);
            return;
        }
    }
}

} // namespace

namespace ops {

void x87(Cpu& c, const Insn& i) {
    if (c.cr0 & (CR0_EM | CR0_TS)) raise_fault(EX_NM);
    // Control instructions do not update the last-instruction pointers
    const bool control = (i.opc == 0xD9 && i.is_mem() && i.op >= 4) || (i.opc == 0xDB && !i.is_mem() && i.op == 4) ||
                         (i.opc == 0xDD && i.is_mem() && (i.op == 4 || i.op == 6 || i.op == 7)) ||
                         (i.opc == 0xDF && !i.is_mem() && i.op == 4);
    if (i.is_mem()) exec_mem(c, i);
    else exec_reg(c, i);
    if (!control) {
        c.fip = c.ip_start;
        c.fop = static_cast<uint16_t>(((i.opc & 7) << 8) | (i.is_mem() ? 0 : 0xC0) | (i.op << 3) | (i.rm & 7));
        if (i.is_mem()) c.fdp = ea(c, i);
    }
}

void fwait(Cpu& c, const Insn&) {
    if ((c.cr0 & (CR0_MP | CR0_TS)) == (CR0_MP | CR0_TS)) raise_fault(EX_NM);
}

} // namespace ops
} // namespace rtos_sim::x86

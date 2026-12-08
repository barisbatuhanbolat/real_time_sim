// Scalar floating point and a subset of Advanced SIMD.
//
// Scalar FP follows the AArch64 rules where they differ from the host's
// (NaN propagation and the default NaN, saturating conversions, FPCR rounding
// mode / flush-to-zero / default-NaN). FPSR exception flags are not raised.

#include "a64_cpu.hpp"

#include <bit>
#include <cfenv>
#include <cmath>
#include <limits>

namespace rtos_sim::a64 {

namespace {

inline uint32_t bits(uint32_t v, int hi, int lo) { return (v >> lo) & ((1u << (hi - lo + 1)) - 1); }
inline uint32_t bit(uint32_t v, int b) { return (v >> b) & 1; }
inline uint8_t rz_gp(uint32_t r) { return r == 31 ? ZR : static_cast<uint8_t>(r); }   // general register read
inline uint8_t wz_gp(uint32_t r) { return r == 31 ? ZW : static_cast<uint8_t>(r); }   // general register write

#define FP_CHECK(c)                       \
    do {                                  \
        if (A64_UNLIKELY(!(c).fp_enabled)) \
            return fp_trap(c);            \
    } while (0)

// ---- register access ----
inline float get_s(const Cpu& c, unsigned r) { return std::bit_cast<float>(static_cast<uint32_t>(c.v[r][0])); }
inline double get_d(const Cpu& c, unsigned r) { return std::bit_cast<double>(c.v[r][0]); }
inline void set_s(Cpu& c, unsigned r, float f) {
    c.v[r][0] = std::bit_cast<uint32_t>(f);
    c.v[r][1] = 0;
}
inline void set_d(Cpu& c, unsigned r, double f) {
    c.v[r][0] = std::bit_cast<uint64_t>(f);
    c.v[r][1] = 0;
}
template <typename F>
inline F get_f(const Cpu& c, unsigned r) {
    if constexpr (sizeof(F) == 4) return get_s(c, r);
    else return get_d(c, r);
}
template <typename F>
inline void set_f(Cpu& c, unsigned r, F v) {
    if constexpr (sizeof(F) == 4) set_s(c, r, v);
    else set_d(c, r, v);
}

// ---- NaN handling ----
template <typename F>
using UInt = std::conditional_t<sizeof(F) == 4, uint32_t, uint64_t>;
template <typename F>
constexpr UInt<F> QUIET_BIT = sizeof(F) == 4 ? UInt<F>(0x00400000u) : UInt<F>(0x0008000000000000ull);
template <typename F>
inline F default_nan() {
    if constexpr (sizeof(F) == 4) return std::bit_cast<float>(0x7FC00000u);
    else return std::bit_cast<double>(0x7FF8000000000000ull);
}
template <typename F>
inline bool is_snan(F v) {
    return std::isnan(v) && !(std::bit_cast<UInt<F>>(v) & QUIET_BIT<F>);
}
template <typename F>
inline F quiet(F v) {
    return std::bit_cast<F>(static_cast<UInt<F>>(std::bit_cast<UInt<F>>(v) | QUIET_BIT<F>));
}
template <typename F>
inline F nan_result(const Cpu& c, F a, F b) {
    if (c.fpcr & (1u << 25)) return default_nan<F>();   // DN
    if (is_snan(a)) return quiet(a);
    if (is_snan(b)) return quiet(b);
    if (std::isnan(a)) return a;
    return b;
}
template <typename F>
inline F nan_result3(const Cpu& c, F a, F b, F d) {
    if (c.fpcr & (1u << 25)) return default_nan<F>();
    if (is_snan(a)) return quiet(a);
    if (is_snan(b)) return quiet(b);
    if (is_snan(d)) return quiet(d);
    if (std::isnan(a)) return a;
    if (std::isnan(b)) return b;
    return d;
}
template <typename F>
inline F flush(const Cpu& c, F v) {
    if ((c.fpcr & (1u << 24)) && std::fpclassify(v) == FP_SUBNORMAL) return std::copysign(F(0), v);
    return v;
}

// FPCR rounding mode for the duration of an operation (host default otherwise)
struct RoundGuard {
    int old = -1;
    explicit RoundGuard(const Cpu& c) {
        const uint32_t rm = (c.fpcr >> 22) & 3;
        if (rm == 0) return;
        static const int modes[4] = {FE_TONEAREST, FE_UPWARD, FE_DOWNWARD, FE_TOWARDZERO};
        old = std::fegetround();
        std::fesetround(modes[rm]);
    }
    ~RoundGuard() {
        if (old >= 0) std::fesetround(old);
    }
};

// ---- scalar arithmetic: a = operation ----
enum : uint8_t { F_MUL, F_DIV, F_ADD, F_SUB, F_MAX, F_MIN, F_MAXNM, F_MINNM, F_NMUL };

template <typename F>
F fp_binop(const Cpu& c, unsigned op, F a, F b) {
    a = flush(c, a);
    b = flush(c, b);
    if (op == F_MAXNM || op == F_MINNM) {
        // a quiet NaN against a number gives the number
        if (std::isnan(a) && !is_snan(a) && !std::isnan(b)) return b;
        if (std::isnan(b) && !is_snan(b) && !std::isnan(a)) return a;
    }
    if (std::isnan(a) || std::isnan(b)) return nan_result(c, a, b);
    F r;
    switch (op) {
    case F_MUL: r = a * b; break;
    case F_DIV: r = a / b; break;
    case F_ADD: r = a + b; break;
    case F_SUB: r = a - b; break;
    case F_NMUL: r = -(a * b); break;
    case F_MAX: case F_MAXNM:
        if (a == b) r = std::signbit(a) ? b : a;   // max(+0, -0) = +0
        else r = a > b ? a : b;
        return r;
    default:
        if (a == b) r = std::signbit(a) ? a : b;   // min(+0, -0) = -0
        else r = a < b ? a : b;
        return r;
    }
    if (std::isnan(r)) return default_nan<F>();   // invalid operation
    return flush(c, r);
}

template <typename F>
bool op_fp2(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    RoundGuard g(c);
    set_f<F>(c, i.rd, fp_binop<F>(c, i.a, get_f<F>(c, i.rn), get_f<F>(c, i.rm)));
    return true;
}

// fused multiply-add: a = 0 FMADD, 1 FMSUB, 2 FNMADD, 3 FNMSUB
template <typename F>
bool op_fp3(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    RoundGuard g(c);
    F n = flush(c, get_f<F>(c, i.rn)), m = flush(c, get_f<F>(c, i.rm)), acc = flush(c, get_f<F>(c, i.ra));
    if (std::isnan(n) || std::isnan(m) || std::isnan(acc)) {
        set_f<F>(c, i.rd, nan_result3(c, acc, n, m));
        return true;
    }
    if (i.a & 1) n = -n;    // FMSUB, FNMSUB: -(n * m)
    if (i.a & 2) acc = -acc;   // FNMADD, FNMSUB: negated addend
    if (i.a == 2) n = -n;   // FNMADD: -(n * m) - a
    F r = std::fma(n, m, acc);
    if (std::isnan(r)) r = default_nan<F>();
    set_f<F>(c, i.rd, flush(c, r));
    return true;
}

// one source: a = 0 FMOV, 1 FABS, 2 FNEG, 3 FSQRT, 8.. FRINT (N P M Z A - X I)
template <typename F>
F round_int(F v, unsigned mode) {
    switch (mode) {
    case 0: {   // to nearest, ties to even
        const F r = std::nearbyint(v);
        return r;
    }
    case 1: return std::ceil(v);
    case 2: return std::floor(v);
    case 3: return std::trunc(v);
    case 4: return std::round(v);
    default: return std::nearbyint(v);
    }
}

template <typename F>
bool op_fp1(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    using U = UInt<F>;
    const U sign = U(1) << (sizeof(F) * 8 - 1);
    const F v = get_f<F>(c, i.rn);
    switch (i.a) {
    case 0: set_f<F>(c, i.rd, v); break;
    case 1: set_f<F>(c, i.rd, std::bit_cast<F>(static_cast<U>(std::bit_cast<U>(v) & ~sign))); break;
    case 2: set_f<F>(c, i.rd, std::bit_cast<F>(static_cast<U>(std::bit_cast<U>(v) ^ sign))); break;
    case 3: {
        RoundGuard g(c);
        const F a = flush(c, v);
        if (std::isnan(a)) set_f<F>(c, i.rd, nan_result(c, a, a));
        else if (a < 0) set_f<F>(c, i.rd, default_nan<F>());
        else set_f<F>(c, i.rd, flush(c, std::sqrt(a)));
        break;
    }
    default: {
        const F a = flush(c, v);
        if (std::isnan(a)) {
            set_f<F>(c, i.rd, nan_result(c, a, a));
            break;
        }
        unsigned mode = i.a - 8;
        if (mode >= 5) mode = 5;   // X, I: FPCR rounding mode
        RoundGuard g(c);
        set_f<F>(c, i.rd, round_int(a, mode));
        break;
    }
    }
    return true;
}

// ---- half precision conversions ----
uint16_t f32_to_f16(float f) {
    const uint32_t x = std::bit_cast<uint32_t>(f);
    const uint32_t sign = (x >> 16) & 0x8000;
    const int32_t exp = static_cast<int32_t>((x >> 23) & 0xFF);
    uint32_t mant = x & 0x7FFFFF;
    if (exp == 0xFF) return static_cast<uint16_t>(sign | 0x7C00 | (mant ? (0x200 | (mant >> 13)) : 0));
    int32_t e = exp - 127 + 15;
    if (e >= 0x1F) return static_cast<uint16_t>(sign | 0x7C00);
    if (e <= 0) {
        if (e < -10) return static_cast<uint16_t>(sign);
        mant |= 0x800000;
        const uint32_t shift = static_cast<uint32_t>(14 - e);
        uint32_t h = mant >> shift;
        const uint32_t rem = mant & ((1u << shift) - 1), half = 1u << (shift - 1);
        if (rem > half || (rem == half && (h & 1))) ++h;
        return static_cast<uint16_t>(sign | h);
    }
    uint32_t h = (static_cast<uint32_t>(e) << 10) | (mant >> 13);
    const uint32_t rem = mant & 0x1FFF;
    if (rem > 0x1000 || (rem == 0x1000 && (h & 1))) ++h;
    return static_cast<uint16_t>(sign | h);
}
float f16_to_f32(uint16_t h) {
    const uint32_t sign = static_cast<uint32_t>(h & 0x8000) << 16;
    const uint32_t exp = (h >> 10) & 0x1F, mant = h & 0x3FF;
    if (exp == 0) {
        if (!mant) return std::bit_cast<float>(sign);
        const float v = std::ldexp(static_cast<float>(mant), -24);
        return sign ? -v : v;
    }
    if (exp == 0x1F) return std::bit_cast<float>(sign | 0x7F800000u | (mant << 13));
    return std::bit_cast<float>(sign | ((exp - 15 + 127) << 23) | (mant << 13));
}

// FCVT between precisions: a = source type, b = destination type (0 single, 1 double, 3 half)
bool op_fcvt(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    RoundGuard g(c);
    double v;
    bool nan_src = false;
    switch (i.a) {
    case 0: v = get_s(c, i.rn); break;
    case 1: v = get_d(c, i.rn); break;
    default: v = f16_to_f32(static_cast<uint16_t>(c.v[i.rn][0])); break;
    }
    nan_src = std::isnan(v);
    const bool dn = c.fpcr & (1u << 25);
    switch (i.b) {
    case 0: {
        float r = static_cast<float>(v);
        if (nan_src) r = dn ? default_nan<float>() : quiet(r);
        set_s(c, i.rd, flush(c, r));
        break;
    }
    case 1: {
        double r = v;
        if (nan_src) r = dn ? default_nan<double>() : quiet(r);
        set_d(c, i.rd, flush(c, r));
        break;
    }
    default:
        c.v[i.rd][0] = f32_to_f16(nan_src && dn ? default_nan<float>() : static_cast<float>(v));
        c.v[i.rd][1] = 0;
        break;
    }
    return true;
}

// ---- compare ----
template <typename F>
uint32_t fcmp_flags(F a, F b) {
    if (std::isnan(a) || std::isnan(b)) return 0x3u << 28;
    if (a == b) return 0x6u << 28;
    if (a < b) return 0x8u << 28;
    return 0x2u << 28;
}
// b = 1: compare with zero
template <typename F>
bool op_fcmp(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const F a = flush(c, get_f<F>(c, i.rn)), b = i.b ? F(0) : flush(c, get_f<F>(c, i.rm));
    c.nzcv = fcmp_flags(a, b);
    return true;
}
// a = cond, b = nzcv if the condition fails
template <typename F>
bool op_fccmp(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    if (cond_holds(c, i.a)) c.nzcv = fcmp_flags(flush(c, get_f<F>(c, i.rn)), flush(c, get_f<F>(c, i.rm)));
    else c.nzcv = static_cast<uint32_t>(i.b) << 28;
    return true;
}
template <typename F>
bool op_fcsel(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    set_f<F>(c, i.rd, cond_holds(c, i.a) ? get_f<F>(c, i.rn) : get_f<F>(c, i.rm));
    return true;
}
bool op_fmov_imm(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    c.v[i.rd][0] = i.imm;
    c.v[i.rd][1] = 0;
    return true;
}

// ---- conversions with integers ----
// int -> fp: a = 1 signed, b = source 64-bit, c (field) = destination double, d = fraction bits
void int_to_fp(Cpu& c, const Insn& i, uint64_t raw) {
    RoundGuard g(c);
    const double scale = i.d ? std::ldexp(1.0, -static_cast<int>(i.d)) : 1.0;
    if (i.c) {   // double
        double r;
        if (i.a) r = i.b ? static_cast<double>(static_cast<int64_t>(raw)) : static_cast<double>(static_cast<int32_t>(raw));
        else r = i.b ? static_cast<double>(raw) : static_cast<double>(static_cast<uint32_t>(raw));
        set_d(c, i.rd, r * scale);
    } else {
        float r;
        if (i.a) r = i.b ? static_cast<float>(static_cast<int64_t>(raw)) : static_cast<float>(static_cast<int32_t>(raw));
        else r = i.b ? static_cast<float>(raw) : static_cast<float>(static_cast<uint32_t>(raw));
        set_s(c, i.rd, i.d ? static_cast<float>(static_cast<double>(r) * scale) : r);
    }
}

bool op_cvtf(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    int_to_fp(c, i, c.x[i.rn]);
    return true;
}

// SCVTF / UCVTF (scalar AdvSIMD): the integer is the low element of a vector register, as wide as the result
bool op_simd_cvtf(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    int_to_fp(c, i, c.v[i.rn][0]);
    return true;
}

// fp -> int with saturation: a = 1 signed, b = destination 64-bit, c = source double, d = fraction bits,
// imm = rounding (0 N, 1 P, 2 M, 3 Z, 4 A)
uint64_t fp_to_int(const Cpu& c, const Insn& i) {
    double v = i.c ? get_d(c, i.rn) : static_cast<double>(get_s(c, i.rn));
    if (std::isnan(v)) return 0;
    if (i.d) v = std::ldexp(v, i.d);
    v = round_int(v, static_cast<unsigned>(i.imm));
    if (i.a) {
        const double lo = i.b ? -9223372036854775808.0 : -2147483648.0;
        const double hi = i.b ? 9223372036854775808.0 : 2147483648.0;
        int64_t s;
        if (v >= hi) s = i.b ? std::numeric_limits<int64_t>::max() : std::numeric_limits<int32_t>::max();
        else if (v < lo) s = i.b ? std::numeric_limits<int64_t>::min() : std::numeric_limits<int32_t>::min();
        else s = static_cast<int64_t>(v);
        return i.b ? static_cast<uint64_t>(s) : static_cast<uint32_t>(static_cast<int32_t>(s));
    }
    const double hi = i.b ? 18446744073709551616.0 : 4294967296.0;
    if (v <= 0) return 0;
    if (v >= hi) return i.b ? ~0ull : 0xFFFFFFFFull;
    return static_cast<uint64_t>(v);
}

bool op_fcvt_int(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    c.x[i.rd] = fp_to_int(c, i);
    return true;
}

// FCVT{N,P,M,Z,A}{S,U} (scalar AdvSIMD): the result goes to the low element of a vector register
bool op_simd_fcvt_int(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    c.v[i.rd][0] = fp_to_int(c, i);
    c.v[i.rd][1] = 0;
    return true;
}

// FMOV between general and FP registers: a = 0 to general (32), 1 to general (64), 2 from general (32),
// 3 from general (64), 4 to general from V.D[1], 5 V.D[1] from general
bool op_fmov_gen(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    switch (i.a) {
    case 0: c.x[i.rd] = static_cast<uint32_t>(c.v[i.rn][0]); break;
    case 1: c.x[i.rd] = c.v[i.rn][0]; break;
    case 2: c.v[i.rd][0] = static_cast<uint32_t>(c.x[i.rn]); c.v[i.rd][1] = 0; break;
    case 3: c.v[i.rd][0] = c.x[i.rn]; c.v[i.rd][1] = 0; break;
    case 4: c.x[i.rd] = c.v[i.rn][1]; break;
    default: c.v[i.rd][1] = c.x[i.rn]; break;
    }
    return true;
}

uint64_t vfp_expand_imm(uint32_t imm8, bool dbl) {
    const uint64_t sign = imm8 >> 7, b6 = (imm8 >> 6) & 1, low = imm8 & 0x3F;
    if (dbl) {
        const uint64_t exp = ((b6 ^ 1) << 10) | (b6 ? 0x3FCull : 0) | ((imm8 >> 4) & 3);
        return sign << 63 | exp << 52 | (low & 0xF) << 48;
    }
    const uint64_t exp = ((b6 ^ 1) << 7) | (b6 ? 0x7Cull : 0) | ((imm8 >> 4) & 3);
    return sign << 31 | exp << 23 | (low & 0xF) << 19;
}

// ---------------------------------------------------------------------------
// Advanced SIMD (subset)

inline uint8_t* vb(Cpu& c, unsigned r) { return reinterpret_cast<uint8_t*>(c.v[r]); }
inline uint64_t elem(const Cpu& c, unsigned r, unsigned idx, unsigned esize) {
    uint64_t v = 0;
    std::memcpy(&v, reinterpret_cast<const uint8_t*>(c.v[r]) + idx * esize, esize);
    return v;
}
inline void set_elem(Cpu& c, unsigned r, unsigned idx, unsigned esize, uint64_t v) {
    std::memcpy(reinterpret_cast<uint8_t*>(c.v[r]) + idx * esize, &v, esize);
}
inline int64_t selem(const Cpu& c, unsigned r, unsigned idx, unsigned esize) {
    const uint64_t v = elem(c, r, idx, esize);
    const unsigned sh = 64 - 8 * esize;
    return static_cast<int64_t>(v << sh) >> sh;
}
inline void clear_high(Cpu& c, unsigned r, bool q) {
    if (!q) c.v[r][1] = 0;
}

// DUP / INS / UMOV / SMOV: a = op (0 DUP elem, 1 DUP gen, 2 SMOV, 3 UMOV, 4 INS gen, 5 INS elem),
// b = esize, c = index (dst for INS elem), d = src index, ra = Q, imm2 = 64-bit destination for SMOV
bool op_simd_copy(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned es = i.b, lanes = (i.ra ? 16u : 8u) / es;
    switch (i.a) {
    case 0: {
        const uint64_t v = elem(c, i.rn, i.c, es);
        for (unsigned k = 0; k < lanes; ++k) set_elem(c, i.rd, k, es, v);
        clear_high(c, i.rd, i.ra);
        break;
    }
    case 1: {
        const uint64_t v = c.x[i.rn];
        for (unsigned k = 0; k < lanes; ++k) set_elem(c, i.rd, k, es, v);
        clear_high(c, i.rd, i.ra);
        break;
    }
    case 2: {
        const int64_t v = selem(c, i.rn, i.c, es);
        c.x[i.rd] = i.imm2 ? static_cast<uint64_t>(v) : static_cast<uint32_t>(v);
        break;
    }
    case 3: c.x[i.rd] = elem(c, i.rn, i.c, es); break;
    case 4: set_elem(c, i.rd, i.c, es, c.x[i.rn]); break;
    default: set_elem(c, i.rd, i.c, es, elem(c, i.rn, i.d, es)); break;
    }
    return true;
}

// modified immediate: imm = 64-bit pattern, a = 0 MOV, 1 ORR, 2 BIC, ra = Q
bool op_simd_movi(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    for (int h = 0; h < 2; ++h) {
        if (h == 1 && !i.ra) {
            c.v[i.rd][1] = 0;
            break;
        }
        uint64_t& d = c.v[i.rd][h];
        if (i.a == 0) d = i.imm;
        else if (i.a == 1) d |= i.imm;
        else d &= ~i.imm;
    }
    return true;
}

// three same: a = operation, b = esize, ra = Q
enum : uint8_t { V_AND, V_BIC, V_ORR, V_ORN, V_EOR, V_BSL, V_BIT, V_BIF, V_ADD, V_SUB, V_CMTST, V_CMEQ, V_CMGT, V_CMHI,
                 V_CMGE, V_CMHS, V_SMAX, V_UMAX, V_SMIN, V_UMIN, V_MUL };
bool op_simd_3same(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const uint64_t n0 = c.v[i.rn][0], n1 = c.v[i.rn][1], m0 = c.v[i.rm][0], m1 = c.v[i.rm][1];
    const uint64_t d0 = c.v[i.rd][0], d1 = c.v[i.rd][1];
    uint64_t r0, r1;
    switch (i.a) {
    case V_AND: r0 = n0 & m0; r1 = n1 & m1; break;
    case V_BIC: r0 = n0 & ~m0; r1 = n1 & ~m1; break;
    case V_ORR: r0 = n0 | m0; r1 = n1 | m1; break;
    case V_ORN: r0 = n0 | ~m0; r1 = n1 | ~m1; break;
    case V_EOR: r0 = n0 ^ m0; r1 = n1 ^ m1; break;
    case V_BSL: r0 = (d0 & n0) | (~d0 & m0); r1 = (d1 & n1) | (~d1 & m1); break;
    case V_BIT: r0 = (d0 & ~m0) | (n0 & m0); r1 = (d1 & ~m1) | (n1 & m1); break;
    case V_BIF: r0 = (d0 & m0) | (n0 & ~m0); r1 = (d1 & m1) | (n1 & ~m1); break;
    default: {
        const unsigned es = i.b, lanes = (i.ra ? 16u : 8u) / es;
        const uint64_t mask = es == 8 ? ~0ull : (1ull << (8 * es)) - 1;
        Cpu& w = c;
        uint64_t out[2] = {0, 0};
        for (unsigned k = 0; k < lanes; ++k) {
            const uint64_t a = elem(w, i.rn, k, es), b = elem(w, i.rm, k, es);
            const int64_t sa = selem(w, i.rn, k, es), sb = selem(w, i.rm, k, es);
            uint64_t r;
            switch (i.a) {
            case V_ADD: r = a + b; break;
            case V_SUB: r = a - b; break;
            case V_CMTST: r = (a & b) ? mask : 0; break;
            case V_CMEQ: r = a == b ? mask : 0; break;
            case V_CMGT: r = sa > sb ? mask : 0; break;
            case V_CMHI: r = a > b ? mask : 0; break;
            case V_CMGE: r = sa >= sb ? mask : 0; break;
            case V_CMHS: r = a >= b ? mask : 0; break;
            case V_SMAX: r = static_cast<uint64_t>(sa > sb ? sa : sb); break;
            case V_UMAX: r = a > b ? a : b; break;
            case V_SMIN: r = static_cast<uint64_t>(sa < sb ? sa : sb); break;
            case V_UMIN: r = a < b ? a : b; break;
            default: r = a * b; break;
            }
            std::memcpy(reinterpret_cast<uint8_t*>(out) + k * es, &r, es);
        }
        r0 = out[0];
        r1 = out[1];
        break;
    }
    }
    c.v[i.rd][0] = r0;
    c.v[i.rd][1] = i.ra ? r1 : 0;
    return true;
}

// two-register misc: a = operation, b = esize, ra = Q
enum : uint8_t { M_CNT, M_NOT, M_RBIT, M_CMEQ0, M_CMGT0, M_CMGE0, M_CMLT0, M_CMLE0, M_ABS, M_NEG, M_XTN, M_REV64,
                 M_REV32, M_REV16 };
bool op_simd_2misc(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned es = i.b;
    const uint64_t mask = es == 8 ? ~0ull : (1ull << (8 * es)) - 1;
    uint64_t out[2] = {0, 0};
    if (i.a == M_XTN) {   // narrow: es is the destination size
        for (unsigned k = 0; k < 8u / es; ++k) {
            const uint64_t v = elem(c, i.rn, k, es * 2);
            std::memcpy(reinterpret_cast<uint8_t*>(out) + k * es, &v, es);
        }
        if (i.ra) {   // XTN2: upper half
            c.v[i.rd][1] = out[0];
        } else {
            c.v[i.rd][0] = out[0];
            c.v[i.rd][1] = 0;
        }
        return true;
    }
    const unsigned lanes = (i.ra ? 16u : 8u) / es;
    for (unsigned k = 0; k < lanes; ++k) {
        const uint64_t a = elem(c, i.rn, k, es);
        const int64_t s = selem(c, i.rn, k, es);
        uint64_t r;
        switch (i.a) {
        case M_CNT: r = static_cast<uint64_t>(std::popcount(a)); break;
        case M_NOT: r = ~a; break;
        case M_RBIT: {
            r = 0;
            for (int b = 0; b < 8; ++b) r |= ((a >> b) & 1) << (7 - b);
            break;
        }
        case M_CMEQ0: r = a == 0 ? mask : 0; break;
        case M_CMGT0: r = s > 0 ? mask : 0; break;
        case M_CMGE0: r = s >= 0 ? mask : 0; break;
        case M_CMLT0: r = s < 0 ? mask : 0; break;
        case M_CMLE0: r = s <= 0 ? mask : 0; break;
        case M_ABS: r = static_cast<uint64_t>(s < 0 ? -s : s); break;
        case M_NEG: r = 0 - a; break;
        default: {   // REV64 / REV32 / REV16: reverse elements within each container
            const unsigned container = i.a == M_REV64 ? 8 : (i.a == M_REV32 ? 4 : 2);
            const unsigned per = container / es, base = (k / per) * per, pos = k % per;
            r = elem(c, i.rn, base + (per - 1 - pos), es);
            break;
        }
        }
        std::memcpy(reinterpret_cast<uint8_t*>(out) + k * es, &r, es);
    }
    c.v[i.rd][0] = out[0];
    c.v[i.rd][1] = i.ra ? out[1] : 0;
    return true;
}

// across lanes: a = 0 ADDV, 1 UADDLV, 2 SADDLV, 3 UMAXV, 4 SMAXV, 5 UMINV, 6 SMINV
bool op_simd_across(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned es = i.b, lanes = (i.ra ? 16u : 8u) / es;
    uint64_t acc = elem(c, i.rn, 0, es);
    int64_t sacc = selem(c, i.rn, 0, es);
    for (unsigned k = 1; k < lanes; ++k) {
        const uint64_t a = elem(c, i.rn, k, es);
        const int64_t s = selem(c, i.rn, k, es);
        switch (i.a) {
        case 0: case 1: acc += a; break;
        case 2: sacc += s; break;
        case 3: acc = a > acc ? a : acc; break;
        case 4: sacc = s > sacc ? s : sacc; break;
        case 5: acc = a < acc ? a : acc; break;
        default: sacc = s < sacc ? s : sacc; break;
        }
    }
    unsigned out_es = es;
    uint64_t r = acc;
    if (i.a == 1 || i.a == 2) out_es = es * 2;
    if (i.a == 2 || i.a == 4 || i.a == 6) r = static_cast<uint64_t>(sacc);
    c.v[i.rd][0] = out_es == 8 ? r : (r & ((1ull << (8 * out_es)) - 1));
    c.v[i.rd][1] = 0;
    return true;
}

// shift by immediate: a = 0 USHR, 1 SSHR, 2 SHL, 3 USHLL, 4 SSHLL, 5 SHRN; b = esize, c = shift, ra = Q
bool op_simd_shift(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned es = i.b, sh = i.c;
    uint64_t out[2] = {0, 0};
    if (i.a == 3 || i.a == 4) {   // widen the low (or high, Q) half
        const unsigned lanes = 8u / es, base = i.ra ? lanes : 0;
        for (unsigned k = 0; k < lanes; ++k) {
            uint64_t v = i.a == 4 ? static_cast<uint64_t>(selem(c, i.rn, base + k, es)) : elem(c, i.rn, base + k, es);
            v <<= sh;
            std::memcpy(reinterpret_cast<uint8_t*>(out) + k * es * 2, &v, es * 2);
        }
        c.v[i.rd][0] = out[0];
        c.v[i.rd][1] = out[1];
        return true;
    }
    if (i.a == 5) {   // SHRN: es is the destination size
        for (unsigned k = 0; k < 8u / es; ++k) {
            const uint64_t v = elem(c, i.rn, k, es * 2) >> sh;
            std::memcpy(reinterpret_cast<uint8_t*>(out) + k * es, &v, es);
        }
        if (i.ra) c.v[i.rd][1] = out[0];
        else {
            c.v[i.rd][0] = out[0];
            c.v[i.rd][1] = 0;
        }
        return true;
    }
    const unsigned lanes = (i.ra ? 16u : 8u) / es;
    for (unsigned k = 0; k < lanes; ++k) {
        uint64_t r;
        if (i.a == 0) r = sh >= 8 * es ? 0 : elem(c, i.rn, k, es) >> sh;
        else if (i.a == 1) r = static_cast<uint64_t>(selem(c, i.rn, k, es) >> (sh >= 8 * es ? 8 * es - 1 : sh));
        else r = elem(c, i.rn, k, es) << sh;
        std::memcpy(reinterpret_cast<uint8_t*>(out) + k * es, &r, es);
    }
    c.v[i.rd][0] = out[0];
    c.v[i.rd][1] = i.ra ? out[1] : 0;
    return true;
}

// EXT: a = byte index, ra = Q
bool op_simd_ext(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned n = i.ra ? 16 : 8;
    uint8_t src[32], out[16] = {};
    std::memcpy(src, vb(c, i.rn), 16);
    std::memcpy(src + n, vb(c, i.rm), 16);
    if (n == 8) std::memcpy(src + 8, vb(c, i.rm), 8);
    for (unsigned k = 0; k < n; ++k) out[k] = src[i.a + k];
    std::memcpy(vb(c, i.rd), out, 16);
    clear_high(c, i.rd, i.ra);
    return true;
}

// LD1 / ST1 (multiple structures): a = registers, b = load, ra = Q, rm = post-index register (ZR: immediate)
bool op_simd_ld1st1(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned bytes = i.ra ? 16 : 8;
    uint64_t a = c.x[i.rn];
    for (unsigned k = 0; k < i.a; ++k) {
        const unsigned r = (i.rd + k) & 31;
        if (i.b) {
            c.v[r][0] = mem_rd<uint64_t>(c, a);
            c.v[r][1] = i.ra ? mem_rd<uint64_t>(c, a + 8) : 0;
        } else {
            mem_wr<uint64_t>(c, a, c.v[r][0]);
            if (i.ra) mem_wr<uint64_t>(c, a + 8, c.v[r][1]);
        }
        a += bytes;
    }
    if (i.c) c.x[i.rn] = i.rm == ZR ? a : c.x[i.rn] + c.x[i.rm];
    return true;
}

// LD1 / ST1 (single structure) and LD1R: a = esize, b = load, c = post-index, d = lane, imm = 1 replicate (LD1R),
// ra = Q (LD1R), rm = post-index register (ZR: immediate)
bool op_simd_ld1st1_lane(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned es = i.a;
    const uint64_t a = c.x[i.rn];
    uint64_t v = 0;
    if (i.b) {
        switch (es) {
        case 1: v = mem_rd<uint8_t>(c, a); break;
        case 2: v = mem_rd<uint16_t>(c, a); break;
        case 4: v = mem_rd<uint32_t>(c, a); break;
        default: v = mem_rd<uint64_t>(c, a); break;
        }
        if (i.imm) {
            for (unsigned k = 0; k < (i.ra ? 16u : 8u) / es; ++k) set_elem(c, i.rd, k, es, v);
            clear_high(c, i.rd, i.ra);
        } else {
            set_elem(c, i.rd, i.d, es, v);
        }
    } else {
        v = elem(c, i.rd, i.d, es);
        switch (es) {
        case 1: mem_wr<uint8_t>(c, a, static_cast<uint8_t>(v)); break;
        case 2: mem_wr<uint16_t>(c, a, static_cast<uint16_t>(v)); break;
        case 4: mem_wr<uint32_t>(c, a, static_cast<uint32_t>(v)); break;
        default: mem_wr<uint64_t>(c, a, v); break;
        }
    }
    if (i.c) c.x[i.rn] = i.rm == ZR ? a + es : a + c.x[i.rm];
    return true;
}

// UZP1 / TRN1 / ZIP1 / UZP2 / TRN2 / ZIP2: a = 0..2 UZP / TRN / ZIP, c = part (1 = the "2" form), b = esize, ra = Q
bool op_simd_perm(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned es = i.b, lanes = (i.ra ? 16u : 8u) / es, half = lanes / 2, part = i.c;
    uint8_t out[16] = {};
    auto put = [&](unsigned k, uint64_t v) { std::memcpy(out + k * es, &v, es); };
    for (unsigned k = 0; k < lanes; ++k) {
        switch (i.a) {
        case 0: {   // UZP: even (odd) elements of n:m
            const unsigned src = 2 * k + part;
            put(k, src < lanes ? elem(c, i.rn, src, es) : elem(c, i.rm, src - lanes, es));
            break;
        }
        case 1:   // TRN: pairs from n and m
            put(k, (k & 1) ? elem(c, i.rm, (k & ~1u) + part, es) : elem(c, i.rn, k + part, es));
            break;
        default:   // ZIP: interleave the low (high) halves
            put(k, (k & 1) ? elem(c, i.rm, part * half + k / 2, es) : elem(c, i.rn, part * half + k / 2, es));
            break;
        }
    }
    std::memcpy(vb(c, i.rd), out, 16);
    clear_high(c, i.rd, i.ra);
    return true;
}

// TBL / TBX: a = table registers, b = 1 TBX, ra = Q, rn = first table register, rm = indices
bool op_simd_tbl(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    uint8_t table[64], out[16];
    for (unsigned k = 0; k < i.a; ++k) std::memcpy(table + 16 * k, vb(c, (i.rn + k) & 31), 16);
    std::memcpy(out, vb(c, i.rd), 16);
    const uint8_t* idx = vb(c, i.rm);
    for (unsigned k = 0; k < (i.ra ? 16u : 8u); ++k) {
        if (idx[k] < 16 * i.a) out[k] = table[idx[k]];
        else if (!i.b) out[k] = 0;
    }
    std::memcpy(vb(c, i.rd), out, 16);
    clear_high(c, i.rd, i.ra);
    return true;
}

// ADDHN / SUBHN / RADDHN / RSUBHN: a = bit 0 subtract, bit 1 round; b = destination esize, ra = Q (write the upper half)
bool op_simd_hn(Cpu& c, const Insn& i) {
    FP_CHECK(c);
    const unsigned es = i.b, bits_es = 8 * es;
    uint64_t out = 0;
    for (unsigned k = 0; k < 8u / es; ++k) {
        const uint64_t n = elem(c, i.rn, k, 2 * es), m = elem(c, i.rm, k, 2 * es);
        uint64_t s = (i.a & 1) ? n - m : n + m;
        if (i.a & 2) s += 1ull << (bits_es - 1);
        const uint64_t r = s >> bits_es;
        std::memcpy(reinterpret_cast<uint8_t*>(&out) + k * es, &r, es);
    }
    if (i.ra) {
        c.v[i.rd][1] = out;
    } else {
        c.v[i.rd][0] = out;
        c.v[i.rd][1] = 0;
    }
    return true;
}

// ---- decoding ----

bool decode_scalar_fp(Insn& d, uint32_t raw) {
    const uint32_t ftype = bits(raw, 23, 22);
    const uint32_t rd = bits(raw, 4, 0), rn = bits(raw, 9, 5), rm = bits(raw, 20, 16);
    const bool dbl = ftype == 1;
    d.rd = static_cast<uint8_t>(rd);
    d.rn = static_cast<uint8_t>(rn);
    d.rm = static_cast<uint8_t>(rm);
    if (bit(raw, 29) || bit(raw, 31)) {
        // only the integer conversions use bit 31 (sf)
        if (bit(raw, 29)) return false;
    }
    if (bits(raw, 28, 24) == 0x1F) {   // 3 source
        if (ftype > 1 || bit(raw, 31)) return false;
        d.ra = static_cast<uint8_t>(bits(raw, 14, 10));
        d.a = static_cast<uint8_t>(bit(raw, 21) * 2 + bit(raw, 15));
        d.fn = dbl ? op_fp3<double> : op_fp3<float>;
        return true;
    }
    if (bits(raw, 28, 24) != 0x1E) return false;
    const bool sf = bit(raw, 31);
    if (!bit(raw, 21)) {   // conversion between FP and fixed point
        const uint32_t rmode = bits(raw, 20, 19), opcode = bits(raw, 18, 16), scale = bits(raw, 15, 10);
        if (ftype > 1 || (!sf && scale < 32)) return false;
        d.b = sf;
        d.c = dbl;
        d.d = static_cast<uint8_t>(64 - scale);
        if (rmode == 0 && (opcode == 2 || opcode == 3)) {
            d.rd = static_cast<uint8_t>(rd);
            d.rn = rz_gp(rn);
            d.a = opcode == 2;
            d.fn = op_cvtf;
            return true;
        }
        if (rmode == 3 && (opcode == 0 || opcode == 1)) {
            d.rd = wz_gp(rd);
            d.a = opcode == 0;
            d.imm = 3;
            d.fn = op_fcvt_int;
            return true;
        }
        return false;
    }
    const uint32_t op1015 = bits(raw, 15, 10);
    if (op1015 == 0) {   // conversion between FP and integer
        const uint32_t rmode = bits(raw, 20, 19), opcode = bits(raw, 18, 16);
        if (opcode == 6 || opcode == 7) {   // FMOV general <-> FP
            const bool to_fp = opcode == 7;
            if (!sf && ftype == 0 && rmode == 0) d.a = to_fp ? 2 : 0;
            else if (sf && ftype == 1 && rmode == 0) d.a = to_fp ? 3 : 1;
            else if (sf && ftype == 2 && rmode == 1) d.a = to_fp ? 5 : 4;
            else return false;
            if (to_fp) {
                d.rd = static_cast<uint8_t>(rd);
                d.rn = rz_gp(rn);
            } else {
                d.rd = wz_gp(rd);
                d.rn = static_cast<uint8_t>(rn);
            }
            d.fn = op_fmov_gen;
            return true;
        }
        if (ftype > 1) return false;
        d.b = sf;
        d.c = dbl;
        if (opcode == 2 || opcode == 3) {   // SCVTF / UCVTF
            if (rmode != 0) return false;
            d.rd = static_cast<uint8_t>(rd);
            d.rn = rz_gp(rn);
            d.a = opcode == 2;
            d.fn = op_cvtf;
            return true;
        }
        if (opcode <= 1) {   // FCVT{N,P,M,Z}{S,U}
            d.rd = wz_gp(rd);
            d.a = opcode == 0;
            d.imm = rmode;
            d.fn = op_fcvt_int;
            return true;
        }
        if (opcode == 4 || opcode == 5) {   // FCVTA{S,U}
            if (rmode != 0) return false;
            d.rd = wz_gp(rd);
            d.a = opcode == 4;
            d.imm = 4;
            d.fn = op_fcvt_int;
            return true;
        }
        return false;
    }
    if (sf) return false;
    if (bits(raw, 14, 10) == 0x10) {   // 1 source
        const uint32_t opcode = bits(raw, 20, 15);
        if (opcode >= 4 && opcode <= 7) {   // FCVT
            const uint32_t to = opcode & 3;
            if (to == 2 || to == ftype || ftype == 2) return false;
            d.a = static_cast<uint8_t>(ftype);
            d.b = static_cast<uint8_t>(to);
            d.fn = op_fcvt;
            return true;
        }
        if (ftype > 1) return false;
        if (opcode <= 3) d.a = static_cast<uint8_t>(opcode);
        else if (opcode >= 8 && opcode <= 15 && opcode != 13) d.a = static_cast<uint8_t>(opcode == 14 ? 13 : (opcode == 15 ? 14 : opcode));
        else return false;
        d.fn = dbl ? op_fp1<double> : op_fp1<float>;
        return true;
    }
    if (ftype > 1) return false;
    if (bits(raw, 13, 10) == 0x8) {   // compare
        if (bits(raw, 15, 14) != 0 || bits(raw, 2, 0) != 0) return false;
        d.b = bit(raw, 3);
        d.fn = dbl ? op_fcmp<double> : op_fcmp<float>;
        return true;
    }
    if (bits(raw, 12, 10) == 0x4) {   // immediate
        if (bits(raw, 9, 5) != 0) return false;
        d.imm = vfp_expand_imm(bits(raw, 20, 13), dbl);
        d.fn = op_fmov_imm;
        return true;
    }
    switch (bits(raw, 11, 10)) {
    case 1:   // conditional compare
        d.a = static_cast<uint8_t>(bits(raw, 15, 12));
        d.b = static_cast<uint8_t>(bits(raw, 3, 0));
        d.fn = dbl ? op_fccmp<double> : op_fccmp<float>;
        return true;
    case 2: {   // 2 source
        const uint32_t opcode = bits(raw, 15, 12);
        if (opcode > 8) return false;
        d.a = static_cast<uint8_t>(opcode);
        d.fn = dbl ? op_fp2<double> : op_fp2<float>;
        return true;
    }
    case 3:   // conditional select
        d.a = static_cast<uint8_t>(bits(raw, 15, 12));
        d.fn = dbl ? op_fcsel<double> : op_fcsel<float>;
        return true;
    default:
        return false;
    }
}

uint64_t simd_expand_imm(uint32_t op, uint32_t cmode, uint32_t imm8) {
    const uint64_t i8 = imm8;
    auto rep32 = [](uint64_t v) { return v | (v << 32); };
    auto rep16 = [](uint64_t v) { return v | (v << 16) | (v << 32) | (v << 48); };
    switch (cmode >> 1) {
    case 0: return rep32(i8);
    case 1: return rep32(i8 << 8);
    case 2: return rep32(i8 << 16);
    case 3: return rep32(i8 << 24);
    case 4: return rep16(i8);
    case 5: return rep16(i8 << 8);
    case 6: return (cmode & 1) ? rep32((i8 << 16) | 0xFFFF) : rep32((i8 << 8) | 0xFF);
    default:
        if (!(cmode & 1)) {
            if (!op) return i8 * 0x0101010101010101ull;
            uint64_t r = 0;
            for (int k = 0; k < 8; ++k)
                if ((imm8 >> k) & 1) r |= 0xFFull << (8 * k);
            return r;
        }
        if (!op) return rep32(vfp_expand_imm(imm8, false));
        return vfp_expand_imm(imm8, true);
    }
}

bool decode_simd(Insn& d, uint32_t raw) {
    const uint32_t q = bit(raw, 30), u = bit(raw, 29), size = bits(raw, 23, 22);
    d.rd = static_cast<uint8_t>(bits(raw, 4, 0));
    d.rn = static_cast<uint8_t>(bits(raw, 9, 5));
    d.rm = static_cast<uint8_t>(bits(raw, 20, 16));
    d.ra = static_cast<uint8_t>(q);
    // Scalar two-register misc: conversions between integers and fp in vector registers, compares with zero,
    // ABS / NEG (other scalar SIMD forms are not implemented)
    if (bits(raw, 31, 30) == 1 && bits(raw, 28, 24) == 0x1E && bits(raw, 21, 17) == 0x10 && bits(raw, 11, 10) == 2) {
        const uint32_t opcode = bits(raw, 16, 12), sz = bit(raw, 22), hi = bit(raw, 23);
        d.ra = 0;
        d.d = 0;
        if (opcode == 0x1D && !hi) {   // SCVTF / UCVTF
            d.a = static_cast<uint8_t>(!u);
            d.b = d.c = static_cast<uint8_t>(sz);
            d.fn = op_simd_cvtf;
            return true;
        }
        if (opcode == 0x1A || opcode == 0x1B || (opcode == 0x1C && !hi)) {   // FCVT{N,M,A,P,Z}{S,U}
            static constexpr uint8_t rmode[2][3] = {{0, 2, 4}, {1, 3, 0}};   // N M A / P Z
            d.a = static_cast<uint8_t>(!u);
            d.b = d.c = static_cast<uint8_t>(sz);
            d.imm = rmode[hi][opcode - 0x1A];
            d.fn = op_simd_fcvt_int;
            return true;
        }
        if (size != 3) return false;
        switch (opcode) {
        case 0x08: d.a = u ? M_CMGE0 : M_CMGT0; break;
        case 0x09: d.a = u ? M_CMLE0 : M_CMEQ0; break;
        case 0x0A: if (u) return false; d.a = M_CMLT0; break;
        case 0x0B: d.a = u ? M_NEG : M_ABS; break;
        default: return false;
        }
        d.b = 8;   // one 64-bit lane, upper half cleared
        d.fn = op_simd_2misc;
        return true;
    }
    // Scalar shift by immediate: SSHR / USHR / SHL on a 64-bit element
    if (bits(raw, 31, 30) == 1 && bits(raw, 28, 23) == 0x3E && bit(raw, 10)) {
        const uint32_t immh = bits(raw, 22, 19), immhb = bits(raw, 22, 16), opcode = bits(raw, 15, 11);
        if (!(immh & 8)) return false;
        d.ra = 0;
        d.b = 8;
        if (opcode == 0x00) {
            d.a = u ? 0 : 1;
            d.c = static_cast<uint8_t>(128 - immhb);
        } else if (opcode == 0x0A && !u) {
            d.a = 2;
            d.c = static_cast<uint8_t>(immhb - 64);
        } else {
            return false;
        }
        d.fn = op_simd_shift;
        return true;
    }
    if (bit(raw, 31) || bit(raw, 28)) return false;   // other scalar SIMD forms: not implemented
    // EXT
    if (bits(raw, 29, 24) == 0x2E && bits(raw, 23, 21) == 0 && !bit(raw, 15) && !bit(raw, 10)) {
        const uint32_t imm4 = bits(raw, 14, 11);
        if (!q && imm4 >= 8) return false;
        d.a = static_cast<uint8_t>(imm4);
        d.fn = op_simd_ext;
        return true;
    }
    if (bits(raw, 28, 24) != 0x0E && bits(raw, 28, 24) != 0x0F) return false;
    // modified immediate
    if (bits(raw, 28, 19) == 0x1E0 && bit(raw, 10) && !bit(raw, 11)) {
        const uint32_t cmode = bits(raw, 15, 12), imm8 = (bits(raw, 18, 16) << 5) | bits(raw, 9, 5);
        if (cmode == 15 && u && !q) return false;
        uint64_t imm = simd_expand_imm(u, cmode, imm8);
        uint8_t kind = 0;
        if (cmode < 8 ? (cmode & 1) : (cmode < 12 && (cmode & 1))) kind = u ? 2 : 1;   // ORR / BIC
        else if (u && cmode != 14 && cmode != 15) imm = ~imm;                           // MVNI
        d.a = kind;
        d.imm = imm;
        d.fn = op_simd_movi;
        return true;
    }
    if (bits(raw, 28, 24) == 0x0F) {   // shift by immediate (immh != 0)
        const uint32_t immh = bits(raw, 22, 19), immb = bits(raw, 18, 16), opcode = bits(raw, 15, 11);
        if (!bit(raw, 10) || immh == 0) return false;
        const unsigned esize_bits = 8u << (31 - std::countl_zero(immh));
        if (esize_bits == 64 && !q && opcode != 0x14 && opcode != 0x10) return false;
        const unsigned immhb = (immh << 3) | immb;
        d.b = static_cast<uint8_t>(esize_bits / 8);
        switch (opcode) {
        case 0x00: d.a = u ? 0 : 1; d.c = static_cast<uint8_t>(2 * esize_bits - immhb); break;   // USHR / SSHR
        case 0x0A: if (u) return false; d.a = 2; d.c = static_cast<uint8_t>(immhb - esize_bits); break;   // SHL
        case 0x14:   // USHLL / SSHLL
            if (esize_bits == 64) return false;
            d.a = u ? 3 : 4;
            d.c = static_cast<uint8_t>(immhb - esize_bits);
            break;
        case 0x10:   // SHRN
            if (u || esize_bits == 64) return false;
            d.a = 5;
            d.c = static_cast<uint8_t>(2 * esize_bits - immhb);
            break;
        default: return false;
        }
        d.fn = op_simd_shift;
        return true;
    }
    // copy
    if (bits(raw, 23, 21) == 0 && !bit(raw, 15) && bit(raw, 10)) {
        const uint32_t imm5 = bits(raw, 20, 16), imm4 = bits(raw, 14, 11);
        if ((imm5 & 0xF) == 0) return false;
        const unsigned shift = static_cast<unsigned>(std::countr_zero(imm5));
        const unsigned es = 1u << shift;
        d.b = static_cast<uint8_t>(es);
        d.c = static_cast<uint8_t>(imm5 >> (shift + 1));
        if (u) {   // INS (element)
            if (!q) return false;
            d.a = 5;
            d.d = static_cast<uint8_t>(imm4 >> shift);
            d.fn = op_simd_copy;
            return true;
        }
        switch (imm4) {
        case 0:   // DUP (element)
            if (es == 8 && !q) return false;
            d.a = 0;
            break;
        case 1:   // DUP (general)
            if (es == 8 && !q) return false;
            d.a = 1;
            d.rn = rz_gp(bits(raw, 9, 5));
            break;
        case 5:   // SMOV
            if (es == 8 || (es == 4 && !q)) return false;
            d.a = 2;
            d.imm2 = q;
            d.rd = wz_gp(bits(raw, 4, 0));
            break;
        case 7:   // UMOV
            if ((es == 8) != static_cast<bool>(q)) return false;
            d.a = 3;
            d.rd = wz_gp(bits(raw, 4, 0));
            break;
        case 3:   // INS (general)
            if (!q) return false;
            d.a = 4;
            d.rn = rz_gp(bits(raw, 9, 5));
            break;
        default:
            return false;
        }
        d.fn = op_simd_copy;
        return true;
    }
    if (!bit(raw, 21)) {
        if (bits(raw, 29, 24) != 0x0E || bit(raw, 15)) return false;
        if (bits(raw, 11, 10) == 2) {   // UZP1 / TRN1 / ZIP1 / UZP2 / TRN2 / ZIP2
            const uint32_t opcode = bits(raw, 14, 12);
            if ((opcode & 3) == 0 || (size == 3 && !q)) return false;
            d.a = static_cast<uint8_t>((opcode & 3) - 1);
            d.b = static_cast<uint8_t>(1u << size);
            d.c = static_cast<uint8_t>(opcode >> 2);
            d.fn = op_simd_perm;
            return true;
        }
        if (bits(raw, 11, 10) == 0 && size == 0) {   // TBL / TBX
            d.a = static_cast<uint8_t>(bits(raw, 14, 13) + 1);
            d.b = static_cast<uint8_t>(bit(raw, 12));
            d.fn = op_simd_tbl;
            return true;
        }
        return false;
    }
    const unsigned es = 1u << size;
    d.b = static_cast<uint8_t>(es);
    if (bits(raw, 11, 10) == 0) {   // three different: only the narrowing high-half adds / subtracts
        const uint32_t opcode = bits(raw, 15, 12);
        if (size == 3 || (opcode != 0x4 && opcode != 0x6)) return false;
        d.a = static_cast<uint8_t>((opcode == 0x6 ? 1 : 0) | (u << 1));   // ADDHN SUBHN RADDHN RSUBHN
        d.fn = op_simd_hn;
        return true;
    }
    if (bit(raw, 10)) {   // three same
        const uint32_t opcode = bits(raw, 15, 11);
        if (opcode == 0x03) {
            static const uint8_t logic[2][4] = {{V_AND, V_BIC, V_ORR, V_ORN}, {V_EOR, V_BSL, V_BIT, V_BIF}};
            d.a = logic[u][size];
            d.fn = op_simd_3same;
            return true;
        }
        if (size == 3 && !q) return false;
        switch (opcode) {
        case 0x10: d.a = u ? V_SUB : V_ADD; break;
        case 0x11: d.a = u ? V_CMEQ : V_CMTST; break;
        case 0x06: d.a = u ? V_CMHI : V_CMGT; break;
        case 0x07: d.a = u ? V_CMHS : V_CMGE; break;
        case 0x0C: if (size == 3) return false; d.a = u ? V_UMAX : V_SMAX; break;
        case 0x0D: if (size == 3) return false; d.a = u ? V_UMIN : V_SMIN; break;
        case 0x13: if (u || size == 3) return false; d.a = V_MUL; break;
        default: return false;
        }
        d.fn = op_simd_3same;
        return true;
    }
    if (bits(raw, 11, 10) != 2) return false;
    const uint32_t op1712 = bits(raw, 21, 17), opcode = bits(raw, 16, 12);
    if (op1712 == 0x10) {   // two-register misc
        switch (opcode) {
        case 0x05:
            if (!u && size == 0) d.a = M_CNT;
            else if (u && size == 0) d.a = M_NOT;
            else if (u && size == 1) { d.a = M_RBIT; d.b = 1; }
            else return false;
            break;
        case 0x09: if (u) return false; d.a = M_CMEQ0; break;
        case 0x08: d.a = u ? M_CMGE0 : M_CMGT0; break;
        case 0x0A: if (u) return false; d.a = M_CMLT0; break;
        case 0x0B: d.a = u ? M_NEG : M_ABS; break;
        case 0x12:
            if (u || size == 3) return false;
            d.a = M_XTN;
            break;
        case 0x00:
            if (size == 3) return false;
            d.a = u ? M_REV32 : M_REV64;
            if (u && size == 2) return false;
            break;
        case 0x01:
            if (u || size != 0) return false;
            d.a = M_REV16;
            break;
        default:
            return false;
        }
        if (d.a == M_CMLT0 && u) return false;
        if (size == 3 && !q && d.a != M_XTN) return false;
        d.fn = op_simd_2misc;
        return true;
    }
    if (op1712 == 0x18) {   // across lanes
        if (size == 3 || (size == 2 && !q)) return false;
        switch (opcode) {
        case 0x1B: if (u) return false; d.a = 0; break;
        case 0x03: d.a = u ? 1 : 2; break;
        case 0x0A: d.a = u ? 3 : 4; break;
        case 0x1A: d.a = u ? 5 : 6; break;
        default: return false;
        }
        d.fn = op_simd_across;
        return true;
    }
    return false;
}

} // namespace

bool decode_fp_simd(Insn& d, uint32_t raw) {
    // scalar floating point: bits 28:24 = 1111x, bit 30 = 0
    if (!bit(raw, 30) && bits(raw, 28, 25) == 0xF) return decode_scalar_fp(d, raw);
    return decode_simd(d, raw);
}

// AdvSIMD load / store multiple structures (LD1 / ST1 only)
bool decode_simd_ldst(Insn& d, uint32_t raw) {
    // LD1 / ST1 (single structure) and LD1R; other element counts are not implemented
    if (!bit(raw, 31) && bits(raw, 29, 24) == 0x0D) {
        const uint32_t q = bit(raw, 30), post = bit(raw, 23), l = bit(raw, 22), opcode = bits(raw, 15, 13);
        const uint32_t s = bit(raw, 12), size = bits(raw, 11, 10);
        if (bit(raw, 21) || (!post && bits(raw, 20, 16) != 0)) return false;
        unsigned es, lane = 0;
        d.imm = 0;
        switch (opcode) {
        case 0: es = 1; lane = q << 3 | s << 2 | size; break;
        case 2: if (size & 1) return false; es = 2; lane = q << 2 | s << 1 | size >> 1; break;
        case 4:
            if (size == 0) { es = 4; lane = q << 1 | s; }
            else if (size == 1 && !s) { es = 8; lane = q; }
            else return false;
            break;
        case 6:   // LD1R
            if (!l || s) return false;
            es = 1u << size;
            d.imm = 1;
            break;
        default: return false;
        }
        d.rd = static_cast<uint8_t>(bits(raw, 4, 0));
        d.rn = static_cast<uint8_t>(bits(raw, 9, 5));   // SP allowed
        d.rm = bits(raw, 20, 16) == 31 ? ZR : static_cast<uint8_t>(bits(raw, 20, 16));
        d.ra = static_cast<uint8_t>(q);
        d.a = static_cast<uint8_t>(es);
        d.b = static_cast<uint8_t>(l);
        d.c = static_cast<uint8_t>(post);
        d.d = static_cast<uint8_t>(lane);
        d.fn = op_simd_ld1st1_lane;
        return true;
    }
    if (bit(raw, 31) || bits(raw, 29, 24) != 0x0C || (bit(raw, 23) == 0 && bits(raw, 21, 16) != 0)) return false;
    const uint32_t post = bit(raw, 23), l = bit(raw, 22), opcode = bits(raw, 15, 12);
    unsigned regs;
    switch (opcode) {
    case 0x7: regs = 1; break;
    case 0xA: regs = 2; break;
    case 0x6: regs = 3; break;
    case 0x2: regs = 4; break;
    default: return false;
    }
    if (bit(raw, 21)) return false;
    d.rd = static_cast<uint8_t>(bits(raw, 4, 0));
    d.rn = static_cast<uint8_t>(bits(raw, 9, 5));   // SP allowed
    d.ra = static_cast<uint8_t>(bit(raw, 30));
    d.a = static_cast<uint8_t>(regs);
    d.b = static_cast<uint8_t>(l);
    d.c = static_cast<uint8_t>(post);
    d.rm = bits(raw, 20, 16) == 31 ? ZR : static_cast<uint8_t>(bits(raw, 20, 16));
    d.fn = op_simd_ld1st1;
    return true;
}

} // namespace rtos_sim::a64

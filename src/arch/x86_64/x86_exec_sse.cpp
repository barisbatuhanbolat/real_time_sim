// SSE / SSE2-4.2 / AVX / AVX2 / FMA execution (one runtime dispatcher keyed by
// opcode map, opcode and mandatory prefix), plus the FXSAVE legacy area.
//
// Operand conventions (see x86_decoder.cpp):
//   reg   ModRM.reg (destination for most forms)
//   rm    ModRM.rm register, or the memory operand when IF_MEM is set
//   vreg  VEX.vvvv (first source of three-operand VEX forms)
// Legacy SSE writes only bits 0..127 of the destination; VEX.128 zeroes
// bits 128..255; VEX.256 writes all 256 bits.

#include "x86_internal.hpp"

#include <cmath>
#include <limits>
#include <type_traits>

namespace rtos_sim::x86 {

namespace {

struct Vec {
    alignas(32) uint8_t b[32] = {};
    template <typename T> X86_INLINE T get(int k) const {
        T v;
        std::memcpy(&v, b + k * static_cast<int>(sizeof(T)), sizeof(T));
        return v;
    }
    template <typename T> X86_INLINE void set(int k, T v) {
        std::memcpy(b + k * static_cast<int>(sizeof(T)), &v, sizeof(T));
    }
};

X86_INLINE bool is_vex(const Insn& i) { return i.flags & IF_VEX; }
X86_INLINE int vlen(const Insn& i) { return (is_vex(i) && i.vl) ? 32 : 16; }
X86_INLINE bool rex_w(const Insn& i) { return i.osz == 8; }

void check_avail(Cpu& c, bool vex) {
    if (vex) {
        if (!(c.cr4 & CR4_OSXSAVE) || (c.xcr0 & 6) != 6) raise_ud();
    } else if ((c.cr0 & CR0_EM) || !(c.cr4 & CR4_OSFXSR)) {
        raise_ud();
    }
    if (c.cr0 & CR0_TS) raise_fault(EX_NM);
}

Vec reg_vec(const Cpu& c, int r) {
    Vec v;
    std::memcpy(v.b, c.ymm[r], 32);
    return v;
}

// Source operand from ModRM.rm (n bytes from memory)
Vec load_rm(Cpu& c, const Insn& i, int n) {
    if (!i.is_mem()) return reg_vec(c, i.rm);
    Vec v;
    c.read_bytes(ea(c, i), v.b, static_cast<size_t>(n));
    return v;
}

Vec load_rm_aligned(Cpu& c, const Insn& i, int n) {
    if (i.is_mem() && (ea(c, i) & static_cast<uint64_t>(n - 1))) raise_gp(0);
    return load_rm(c, i, n);
}

// First source: VEX.vvvv, or the destination register for legacy SSE
X86_INLINE Vec src1(const Cpu& c, const Insn& i) { return reg_vec(c, is_vex(i) ? i.vreg : i.reg); }

// Write a vector result to register r. width = significant bytes of the result.
void put_reg(Cpu& c, const Insn& i, int r, const Vec& v, int width) {
    if (is_vex(i)) {
        std::memcpy(c.ymm[r], v.b, static_cast<size_t>(width));
        if (width < 32) std::memset(c.ymm[r] + width, 0, static_cast<size_t>(32 - width));
    } else {
        std::memcpy(c.ymm[r], v.b, 16);
    }
}
X86_INLINE void put(Cpu& c, const Insn& i, const Vec& v) { put_reg(c, i, i.reg, v, vlen(i)); }
X86_INLINE void put128(Cpu& c, const Insn& i, const Vec& v) { put_reg(c, i, i.reg, v, 16); }

// Store forms: register destination is ModRM.rm
void store_rm(Cpu& c, const Insn& i, const Vec& v, int n) {
    if (i.is_mem()) c.write_bytes(ea(c, i), v.b, static_cast<size_t>(n));
    else put_reg(c, i, i.rm, v, n < 16 ? 16 : n);
}

// Scalar result: low element replaced, rest of the low 128 bits from src1
template <typename T> void put_scalar(Cpu& c, const Insn& i, T val) {
    Vec r = src1(c, i);
    r.set<T>(0, val);
    put128(c, i, r);
}

// GPR helpers
X86_INLINE void set_gpr(Cpu& c, int r, uint64_t v, bool w64) {
    if (w64) c.r[r] = v; else c.set<4>(static_cast<uint8_t>(r), v);
}

uint64_t load_gpr_or_mem(Cpu& c, const Insn& i, int n) {
    if (!i.is_mem()) return (n == 8) ? c.r[i.rm] : static_cast<uint32_t>(c.r[i.rm]) & mask_for(n);
    const uint64_t a = ea(c, i);
    switch (n) {
    case 1: return c.rd<1>(a);
    case 2: return c.rd<2>(a);
    case 4: return c.rd<4>(a);
    default: return c.rd<8>(a);
    }
}

void store_gpr_or_mem(Cpu& c, const Insn& i, uint64_t v, int n) {
    if (!i.is_mem()) {
        set_gpr(c, i.rm, v & mask_for(n), n == 8);
        return;
    }
    const uint64_t a = ea(c, i);
    switch (n) {
    case 1: c.wr<1>(a, v); break;
    case 2: c.wr<2>(a, v); break;
    case 4: c.wr<4>(a, v); break;
    default: c.wr<8>(a, v); break;
    }
}

// ---------------------------------------------------------------------------
// Element-wise helpers

template <typename T, typename F> X86_INLINE Vec zip(const Vec& a, const Vec& b, int n_bytes, F f) {
    Vec r;
    const int n = n_bytes / static_cast<int>(sizeof(T));
    for (int k = 0; k < n; ++k) r.set<T>(k, f(a.get<T>(k), b.get<T>(k)));
    return r;
}

template <typename T, typename F> X86_INLINE Vec map1(const Vec& a, int n_bytes, F f) {
    Vec r;
    const int n = n_bytes / static_cast<int>(sizeof(T));
    for (int k = 0; k < n; ++k) r.set<T>(k, f(a.get<T>(k)));
    return r;
}

template <typename T> T sat(int64_t v) {
    if (v < static_cast<int64_t>(std::numeric_limits<T>::min())) return std::numeric_limits<T>::min();
    if (v > static_cast<int64_t>(std::numeric_limits<T>::max())) return std::numeric_limits<T>::max();
    return static_cast<T>(v);
}

// Unpack low/high halves of each 128-bit lane, element type T
template <typename T> Vec unpack(const Vec& a, const Vec& b, int n_bytes, bool high) {
    Vec r;
    constexpr int per = 16 / static_cast<int>(sizeof(T));
    for (int lane = 0; lane < n_bytes / 16; ++lane) {
        const int base = lane * per;
        const int off = high ? per / 2 : 0;
        for (int k = 0; k < per / 2; ++k) {
            r.set<T>(base + 2 * k, a.get<T>(base + off + k));
            r.set<T>(base + 2 * k + 1, b.get<T>(base + off + k));
        }
    }
    return r;
}

// Pack with saturation: S source element, D destination element
template <typename S, typename D> Vec pack(const Vec& a, const Vec& b, int n_bytes) {
    Vec r;
    constexpr int per = 16 / static_cast<int>(sizeof(S));   // source elements per lane
    for (int lane = 0; lane < n_bytes / 16; ++lane) {
        for (int k = 0; k < per; ++k) {
            r.set<D>(lane * 2 * per + k, sat<D>(a.get<S>(lane * per + k)));
            r.set<D>(lane * 2 * per + per + k, sat<D>(b.get<S>(lane * per + k)));
        }
    }
    return r;
}

template <typename T> Vec shift_left(const Vec& a, uint64_t count, int n_bytes) {
    using U = std::make_unsigned_t<T>;
    constexpr uint64_t bits = sizeof(T) * 8;
    return map1<U>(a, n_bytes, [&](U x) -> U { return count >= bits ? U(0) : U(x << count); });
}
template <typename T> Vec shift_right_logical(const Vec& a, uint64_t count, int n_bytes) {
    using U = std::make_unsigned_t<T>;
    constexpr uint64_t bits = sizeof(T) * 8;
    return map1<U>(a, n_bytes, [&](U x) -> U { return count >= bits ? U(0) : U(x >> count); });
}
template <typename T> Vec shift_right_arith(const Vec& a, uint64_t count, int n_bytes) {
    using S = std::make_signed_t<T>;
    constexpr uint64_t bits = sizeof(T) * 8;
    if (count >= bits) count = bits - 1;
    return map1<S>(a, n_bytes, [&](S x) -> S { return static_cast<S>(x >> count); });
}

// Byte shift of each 128-bit lane (PSLLDQ / PSRLDQ)
// ---------------------------------------------------------------------------
// AES-NI and PCLMULQDQ (128-bit state; byte k of the register is row k % 4,
// column k / 4 of the AES state, as in FIPS-197's input mapping)

struct AesTables {
    uint8_t sbox[256], inv[256];
    AesTables() {
        // generate the S-box from the multiplicative inverse in GF(2^8)
        uint8_t p = 1, q = 1;
        do {
            p = static_cast<uint8_t>(p ^ (p << 1) ^ ((p & 0x80) ? 0x1B : 0));   // p *= 3
            q ^= static_cast<uint8_t>(q << 1);                                      // q /= 3
            q ^= static_cast<uint8_t>(q << 2);
            q ^= static_cast<uint8_t>(q << 4);
            if (q & 0x80) q ^= 0x09;
            const uint8_t x = static_cast<uint8_t>(q ^ rotl8(q, 1) ^ rotl8(q, 2) ^ rotl8(q, 3) ^ rotl8(q, 4));
            sbox[p] = static_cast<uint8_t>(x ^ 0x63);
        } while (p != 1);
        sbox[0] = 0x63;
        for (int k = 0; k < 256; ++k) inv[sbox[k]] = static_cast<uint8_t>(k);
    }
    static uint8_t rotl8(uint8_t x, int s) { return static_cast<uint8_t>((x << s) | (x >> (8 - s))); }
};
const AesTables& aes_tables() {
    static const AesTables t;
    return t;
}

uint8_t gmul(uint8_t a, uint8_t b) {
    uint8_t r = 0;
    while (b) {
        if (b & 1) r ^= a;
        a = static_cast<uint8_t>((a << 1) ^ ((a & 0x80) ? 0x1B : 0));
        b >>= 1;
    }
    return r;
}

void aes_shift_rows(uint8_t* s, bool inverse) {
    uint8_t t[16];
    for (int col = 0; col < 4; ++col)
        for (int row = 0; row < 4; ++row) {
            const int src = inverse ? (col - row + 4) % 4 : (col + row) % 4;
            t[row + 4 * col] = s[row + 4 * src];
        }
    std::memcpy(s, t, 16);
}

void aes_sub_bytes(uint8_t* s, bool inverse) {
    const AesTables& t = aes_tables();
    for (int k = 0; k < 16; ++k) s[k] = inverse ? t.inv[s[k]] : t.sbox[s[k]];
}

void aes_mix_columns(uint8_t* s, bool inverse) {
    static const uint8_t fwd[4] = {2, 3, 1, 1}, inv[4] = {14, 11, 13, 9};
    const uint8_t* m = inverse ? inv : fwd;
    for (int col = 0; col < 4; ++col) {
        uint8_t in[4], out[4];
        std::memcpy(in, s + 4 * col, 4);
        for (int row = 0; row < 4; ++row) {
            uint8_t v = 0;
            for (int k = 0; k < 4; ++k) v ^= gmul(in[k], m[(k - row + 4) % 4]);
            out[row] = v;
        }
        std::memcpy(s + 4 * col, out, 4);
    }
}

uint32_t aes_sub_word(uint32_t w) {
    const AesTables& t = aes_tables();
    uint32_t r = 0;
    for (int k = 0; k < 4; ++k) r |= static_cast<uint32_t>(t.sbox[(w >> (8 * k)) & 0xFF]) << (8 * k);
    return r;
}

// opc: 0xDB aesimc, 0xDC aesenc, 0xDD aesenclast, 0xDE aesdec, 0xDF aesdeclast
Vec aes_round(uint8_t opc, const Vec& state, const Vec& key) {
    Vec r;
    std::memcpy(r.b, state.b, 16);
    if (opc == 0xDB) {
        std::memcpy(r.b, key.b, 16);   // AESIMC transforms its (only) source operand
        aes_mix_columns(r.b, true);
        return r;
    }
    const bool dec = opc >= 0xDE;
    const bool last = opc == 0xDD || opc == 0xDF;
    aes_shift_rows(r.b, dec);
    aes_sub_bytes(r.b, dec);
    if (!last) aes_mix_columns(r.b, dec);
    for (int k = 0; k < 16; ++k) r.b[k] ^= key.b[k];
    return r;
}

Vec aes_keygen_assist(const Vec& src, uint8_t rcon) {
    const uint32_t x1 = aes_sub_word(src.get<uint32_t>(1)), x3 = aes_sub_word(src.get<uint32_t>(3));
    auto rot = [](uint32_t x) { return (x >> 8) | (x << 24); };
    Vec r;
    r.set<uint32_t>(0, x1);
    r.set<uint32_t>(1, rot(x1) ^ rcon);
    r.set<uint32_t>(2, x3);
    r.set<uint32_t>(3, rot(x3) ^ rcon);
    return r;
}

Vec clmul(uint64_t a, uint64_t b) {
    uint64_t lo = 0, hi = 0;
    for (int k = 0; k < 64; ++k) {
        if ((b >> k) & 1) {
            lo ^= a << k;
            if (k) hi ^= a >> (64 - k);
        }
    }
    Vec r;
    r.set<uint64_t>(0, lo);
    r.set<uint64_t>(1, hi);
    return r;
}

Vec byte_shift(const Vec& a, int count, bool left, int n_bytes) {
    Vec r;
    for (int lane = 0; lane < n_bytes / 16; ++lane) {
        for (int k = 0; k < 16; ++k) {
            const int src = left ? k - count : k + count;
            r.b[lane * 16 + k] = (src >= 0 && src < 16) ? a.b[lane * 16 + src] : 0;
        }
    }
    return r;
}

// ---------------------------------------------------------------------------
// Floating point helpers

int mxcsr_rc(const Cpu& c) { return (c.mxcsr >> 13) & 3; }

double round_rc(double v, int rc) {
    switch (rc) {
    case 0: return std::nearbyint(v);
    case 1: return std::floor(v);
    case 2: return std::ceil(v);
    default: return std::trunc(v);
    }
}

template <typename I> I to_int(double v, bool truncate, int rc) {
    constexpr I indefinite = std::numeric_limits<I>::min();
    if (std::isnan(v)) return indefinite;
    const double r = truncate ? std::trunc(v) : round_rc(v, rc);
    const double lo = static_cast<double>(indefinite);
    if (r < lo || r >= -lo) return indefinite;
    return static_cast<I>(r);
}

template <typename T> T x86_min(T a, T b) { return (a < b) ? a : b; }
template <typename T> T x86_max(T a, T b) { return (a > b) ? a : b; }

template <typename T> bool fcmp(T a, T b, int p) {
    const bool un = std::isnan(a) || std::isnan(b);
    switch (p & 15) {
    case 0: return !un && a == b;
    case 1: return !un && a < b;
    case 2: return !un && a <= b;
    case 3: return un;
    case 4: return un || a != b;
    case 5: return un || !(a < b);
    case 6: return un || !(a <= b);
    case 7: return !un;
    case 8: return un || a == b;
    case 9: return un || a < b;
    case 10: return un || a <= b;
    case 11: return false;
    case 12: return !un && a != b;
    case 13: return !un && a >= b;
    case 14: return !un && a > b;
    default: return true;
    }
}

template <typename T> T fp_arith(int op, T a, T b) {
    switch (op) {
    case 0x58: return a + b;
    case 0x59: return a * b;
    case 0x5C: return a - b;
    case 0x5D: return x86_min(a, b);
    case 0x5E: return a / b;
    default: return x86_max(a, b);   // 0x5F
    }
}

template <typename T> void comis(Cpu& c, T a, T b) {
    uint64_t f;
    if (std::isnan(a) || std::isnan(b)) f = F_ZF | F_PF | F_CF;
    else if (a > b) f = 0;
    else if (a < b) f = F_CF;
    else f = F_ZF;
    set_eager_flags(c, f);
}

template <typename T> T round_imm(const Cpu& c, T v, uint8_t imm) {
    const int rc = (imm & 4) ? mxcsr_rc(c) : (imm & 3);
    switch (rc) {
    case 0: return std::nearbyint(v);
    case 1: return std::floor(v);
    case 2: return std::ceil(v);
    default: return std::trunc(v);
    }
}

// ---------------------------------------------------------------------------
// 0F map

void op_0f(Cpu& c, const Insn& i) {
    const bool vex = is_vex(i);
    const int vl = vlen(i);
    const uint8_t opc = i.opc;
    const uint8_t pfx = i.pfx;

    // MMX (no mandatory prefix) integer forms are not supported
    if (pfx == 0 && ((opc >= 0x60 && opc <= 0x7F) || opc >= 0xD0) && opc != 0x77) raise_ud();

    switch (opc) {
    case 0x10: case 0x11: {   // MOVUPS / MOVUPD / MOVSS / MOVSD
        if (pfx <= 1) {
            if (opc == 0x10) put(c, i, load_rm(c, i, vl));
            else store_rm(c, i, reg_vec(c, i.reg), vl);
            return;
        }
        const int n = (pfx == 2) ? 4 : 8;
        if (opc == 0x10) {
            if (i.is_mem()) {
                Vec r;   // zero-extended load
                c.read_bytes(ea(c, i), r.b, static_cast<size_t>(n));
                if (vex) put128(c, i, r);
                else std::memcpy(c.ymm[i.reg], r.b, 16);
            } else {
                Vec r = src1(c, i);
                std::memcpy(r.b, c.ymm[i.rm], static_cast<size_t>(n));
                put128(c, i, r);
            }
        } else {
            if (i.is_mem()) {
                c.write_bytes(ea(c, i), c.ymm[i.reg], static_cast<size_t>(n));
            } else if (vex) {
                Vec r = reg_vec(c, i.vreg);
                std::memcpy(r.b, c.ymm[i.reg], static_cast<size_t>(n));
                put_reg(c, i, i.rm, r, 16);
            } else {
                std::memcpy(c.ymm[i.rm], c.ymm[i.reg], static_cast<size_t>(n));
            }
        }
        return;
    }
    case 0x12: case 0x16: {
        const bool high = opc == 0x16;
        if (pfx == 2) {   // MOVSLDUP / MOVSHDUP
            const Vec s = load_rm(c, i, vl);
            Vec r;
            for (int k = 0; k < vl / 4; k += 2) {
                const uint32_t v = s.get<uint32_t>(k + (high ? 1 : 0));
                r.set<uint32_t>(k, v);
                r.set<uint32_t>(k + 1, v);
            }
            put(c, i, r);
            return;
        }
        if (pfx == 3) {   // MOVDDUP
            if (high) raise_ud();
            const Vec s = load_rm(c, i, vl == 32 ? 32 : 8);
            Vec r;
            for (int k = 0; k < vl / 8; k += 2) {
                r.set<uint64_t>(k, s.get<uint64_t>(k));
                r.set<uint64_t>(k + 1, s.get<uint64_t>(k));
            }
            put(c, i, r);
            return;
        }
        Vec r = src1(c, i);
        if (i.is_mem()) {
            r.set<uint64_t>(high ? 1 : 0, c.rd<8>(ea(c, i)));
        } else {
            if (pfx == 1) raise_ud();
            const Vec s = reg_vec(c, i.rm);
            if (high) r.set<uint64_t>(1, s.get<uint64_t>(0));   // MOVLHPS
            else r.set<uint64_t>(0, s.get<uint64_t>(1));        // MOVHLPS
        }
        put128(c, i, r);
        return;
    }
    case 0x13: case 0x17:   // MOVLPS/MOVLPD/MOVHPS/MOVHPD store
        if (!i.is_mem() || pfx > 1) raise_ud();
        c.wr<8>(ea(c, i), reg_vec(c, i.reg).get<uint64_t>(opc == 0x17 ? 1 : 0));
        return;
    case 0x14: case 0x15: {   // UNPCKLPS/PD, UNPCKHPS/PD
        if (pfx > 1) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        put(c, i, pfx ? unpack<uint64_t>(a, b, vl, opc == 0x15) : unpack<uint32_t>(a, b, vl, opc == 0x15));
        return;
    }
    case 0x28: case 0x29:   // MOVAPS / MOVAPD
        if (pfx > 1) raise_ud();
        if (opc == 0x28) {
            put(c, i, load_rm_aligned(c, i, vl));
        } else {
            if (i.is_mem() && (ea(c, i) & static_cast<uint64_t>(vl - 1))) raise_gp(0);
            store_rm(c, i, reg_vec(c, i.reg), vl);
        }
        return;
    case 0x2A: {   // CVTSI2SS / CVTSI2SD
        if (pfx < 2) raise_ud();
        const int n = rex_w(i) ? 8 : 4;
        const int64_t v = sext(load_gpr_or_mem(c, i, n), n);
        if (pfx == 2) put_scalar<float>(c, i, static_cast<float>(v));
        else put_scalar<double>(c, i, static_cast<double>(v));
        return;
    }
    case 0x2B:   // MOVNTPS / MOVNTPD
        if (!i.is_mem() || pfx > 1) raise_ud();
        if (ea(c, i) & static_cast<uint64_t>(vl - 1)) raise_gp(0);
        store_rm(c, i, reg_vec(c, i.reg), vl);
        return;
    case 0x2C: case 0x2D: {   // CVT(T)SS2SI / CVT(T)SD2SI
        if (pfx < 2) raise_ud();
        const bool trunc = opc == 0x2C;
        double v;
        if (pfx == 2) v = load_rm(c, i, 4).get<float>(0);
        else v = load_rm(c, i, 8).get<double>(0);
        if (rex_w(i)) c.r[i.reg] = static_cast<uint64_t>(to_int<int64_t>(v, trunc, mxcsr_rc(c)));
        else c.set<4>(i.reg, static_cast<uint32_t>(to_int<int32_t>(v, trunc, mxcsr_rc(c))));
        return;
    }
    case 0x2E: case 0x2F:   // UCOMISS / COMISS / UCOMISD / COMISD
        if (pfx > 1) raise_ud();
        if (pfx == 0) comis<float>(c, reg_vec(c, i.reg).get<float>(0), load_rm(c, i, 4).get<float>(0));
        else comis<double>(c, reg_vec(c, i.reg).get<double>(0), load_rm(c, i, 8).get<double>(0));
        return;
    case 0x50: {   // MOVMSKPS / MOVMSKPD
        if (pfx > 1 || i.is_mem()) raise_ud();
        const Vec s = reg_vec(c, i.rm);
        uint32_t m = 0;
        if (pfx == 0) for (int k = 0; k < vl / 4; ++k) m |= (s.get<uint32_t>(k) >> 31) << k;
        else for (int k = 0; k < vl / 8; ++k) m |= static_cast<uint32_t>(s.get<uint64_t>(k) >> 63) << k;
        c.r[i.reg] = m;
        return;
    }
    case 0x51: case 0x52: case 0x53: {   // SQRT / RSQRT / RCP
        if (opc != 0x51 && (pfx == 1 || pfx == 3)) raise_ud();
        auto f32 = [opc](float x) -> float {
            if (opc == 0x51) return std::sqrt(x);
            if (opc == 0x52) return 1.0f / std::sqrt(x);
            return 1.0f / x;
        };
        switch (pfx) {
        case 0: put(c, i, map1<float>(load_rm(c, i, vl), vl, f32)); break;
        case 1: put(c, i, map1<double>(load_rm(c, i, vl), vl, [](double x) { return std::sqrt(x); })); break;
        case 2: put_scalar<float>(c, i, f32(load_rm(c, i, 4).get<float>(0))); break;
        default: put_scalar<double>(c, i, std::sqrt(load_rm(c, i, 8).get<double>(0))); break;
        }
        return;
    }
    case 0x54: case 0x55: case 0x56: case 0x57: {   // AND / ANDN / OR / XOR (PS/PD)
        if (pfx > 1) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        for (int k = 0; k < vl / 8; ++k) {
            const uint64_t x = a.get<uint64_t>(k), y = b.get<uint64_t>(k);
            uint64_t v;
            switch (opc) {
            case 0x54: v = x & y; break;
            case 0x55: v = ~x & y; break;
            case 0x56: v = x | y; break;
            default: v = x ^ y; break;
            }
            r.set<uint64_t>(k, v);
        }
        put(c, i, r);
        return;
    }
    case 0x58: case 0x59: case 0x5C: case 0x5D: case 0x5E: case 0x5F:
        switch (pfx) {
        case 0: put(c, i, zip<float>(src1(c, i), load_rm(c, i, vl), vl, [opc](float a, float b) { return fp_arith(opc, a, b); })); break;
        case 1: put(c, i, zip<double>(src1(c, i), load_rm(c, i, vl), vl, [opc](double a, double b) { return fp_arith(opc, a, b); })); break;
        case 2: put_scalar<float>(c, i, fp_arith(opc, src1(c, i).get<float>(0), load_rm(c, i, 4).get<float>(0))); break;
        default: put_scalar<double>(c, i, fp_arith(opc, src1(c, i).get<double>(0), load_rm(c, i, 8).get<double>(0))); break;
        }
        return;
    case 0x5A: {
        switch (pfx) {
        case 0: {   // CVTPS2PD
            const Vec s = load_rm(c, i, vl / 2);
            Vec r;
            for (int k = 0; k < vl / 8; ++k) r.set<double>(k, s.get<float>(k));
            put(c, i, r);
            break;
        }
        case 1: {   // CVTPD2PS
            const Vec s = load_rm(c, i, vl);
            Vec r;
            for (int k = 0; k < vl / 8; ++k) r.set<float>(k, static_cast<float>(s.get<double>(k)));
            put128(c, i, r);
            break;
        }
        case 2: put_scalar<double>(c, i, load_rm(c, i, 4).get<float>(0)); break;
        default: put_scalar<float>(c, i, static_cast<float>(load_rm(c, i, 8).get<double>(0))); break;
        }
        return;
    }
    case 0x5B: {
        const Vec s = load_rm(c, i, vl);
        switch (pfx) {
        case 0: put(c, i, map1<int32_t>(s, vl, [](int32_t x) { float f = static_cast<float>(x); int32_t r; std::memcpy(&r, &f, 4); return r; })); break;
        case 1: case 2: {
            const bool trunc = pfx == 2;
            const int rc = mxcsr_rc(c);
            Vec r;
            for (int k = 0; k < vl / 4; ++k) r.set<int32_t>(k, to_int<int32_t>(s.get<float>(k), trunc, rc));
            put(c, i, r);
            break;
        }
        default: raise_ud();
        }
        return;
    }
    case 0x60: case 0x61: case 0x62: case 0x68: case 0x69: case 0x6A: case 0x6C: case 0x6D: {
        if (pfx != 1) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        const bool high = (opc >= 0x68);
        Vec r;
        switch (opc & 7) {
        case 0: r = unpack<uint8_t>(a, b, vl, high); break;
        case 1: r = unpack<uint16_t>(a, b, vl, high); break;
        case 2: r = unpack<uint32_t>(a, b, vl, high); break;
        case 4: r = unpack<uint64_t>(a, b, vl, false); break;
        default: r = unpack<uint64_t>(a, b, vl, true); break;
        }
        put(c, i, r);
        return;
    }
    case 0x63: case 0x67: case 0x6B: {
        if (pfx != 1) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        if (opc == 0x63) put(c, i, pack<int16_t, int8_t>(a, b, vl));
        else if (opc == 0x67) put(c, i, pack<int16_t, uint8_t>(a, b, vl));
        else put(c, i, pack<int32_t, int16_t>(a, b, vl));
        return;
    }
    case 0x64: case 0x65: case 0x66: case 0x74: case 0x75: case 0x76: {
        if (pfx != 1) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        const bool eq = opc >= 0x74;
        switch (opc & 3) {
        case 0: put(c, i, zip<int8_t>(a, b, vl, [eq](int8_t x, int8_t y) -> int8_t { return (eq ? x == y : x > y) ? -1 : 0; })); break;
        case 1: put(c, i, zip<int16_t>(a, b, vl, [eq](int16_t x, int16_t y) -> int16_t { return (eq ? x == y : x > y) ? -1 : 0; })); break;
        default: put(c, i, zip<int32_t>(a, b, vl, [eq](int32_t x, int32_t y) -> int32_t { return (eq ? x == y : x > y) ? -1 : 0; })); break;
        }
        return;
    }
    case 0x6E: {   // MOVD / MOVQ xmm, r/m
        if (pfx != 1) raise_ud();
        const int n = rex_w(i) ? 8 : 4;
        Vec r;
        r.set<uint64_t>(0, load_gpr_or_mem(c, i, n));
        put128(c, i, r);
        return;
    }
    case 0x6F:   // MOVDQA / MOVDQU load
        if (pfx == 1) put(c, i, load_rm_aligned(c, i, vl));
        else if (pfx == 2) put(c, i, load_rm(c, i, vl));
        else raise_ud();
        return;
    case 0x70: {   // PSHUFD / PSHUFHW / PSHUFLW
        if (pfx == 0) raise_ud();
        const Vec s = load_rm(c, i, vl);
        const uint8_t imm = static_cast<uint8_t>(i.imm);
        Vec r = s;
        for (int lane = 0; lane < vl / 16; ++lane) {
            if (pfx == 1) {
                for (int k = 0; k < 4; ++k) r.set<uint32_t>(lane * 4 + k, s.get<uint32_t>(lane * 4 + ((imm >> (2 * k)) & 3)));
            } else {
                const int base = lane * 8 + (pfx == 2 ? 4 : 0);
                for (int k = 0; k < 4; ++k) r.set<uint16_t>(base + k, s.get<uint16_t>(base + ((imm >> (2 * k)) & 3)));
            }
        }
        put(c, i, r);
        return;
    }
    case 0x71: case 0x72: case 0x73: {   // shift by immediate (destination: rm, or vvvv for VEX)
        if (pfx != 1 || i.is_mem()) raise_ud();
        const Vec s = reg_vec(c, i.rm);
        const uint64_t cnt = i.imm & 0xFF;
        const int d = (opc - 0x71) * 2 + 0;   // 0 word, 2 dword, 4 qword
        Vec r;
        switch (i.op & 7) {
        case 2:
            r = (d == 0) ? shift_right_logical<uint16_t>(s, cnt, vl) : (d == 2) ? shift_right_logical<uint32_t>(s, cnt, vl) : shift_right_logical<uint64_t>(s, cnt, vl);
            break;
        case 4:
            if (d == 4) raise_ud();
            r = (d == 0) ? shift_right_arith<uint16_t>(s, cnt, vl) : shift_right_arith<uint32_t>(s, cnt, vl);
            break;
        case 6:
            r = (d == 0) ? shift_left<uint16_t>(s, cnt, vl) : (d == 2) ? shift_left<uint32_t>(s, cnt, vl) : shift_left<uint64_t>(s, cnt, vl);
            break;
        case 3: case 7:
            if (d != 4) raise_ud();
            r = byte_shift(s, cnt > 16 ? 16 : static_cast<int>(cnt), (i.op & 7) == 7, vl);
            break;
        default:
            raise_ud();
        }
        put_reg(c, i, vex ? i.vreg : i.rm, r, vl);
        return;
    }
    case 0x7C: case 0x7D: {   // HADDPD/PS, HSUBPD/PS
        if (pfx != 1 && pfx != 3) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        const bool sub = opc == 0x7D;
        Vec r;
        for (int lane = 0; lane < vl / 16; ++lane) {
            if (pfx == 1) {
                const int o = lane * 2;
                r.set<double>(o, sub ? a.get<double>(o) - a.get<double>(o + 1) : a.get<double>(o) + a.get<double>(o + 1));
                r.set<double>(o + 1, sub ? b.get<double>(o) - b.get<double>(o + 1) : b.get<double>(o) + b.get<double>(o + 1));
            } else {
                const int o = lane * 4;
                for (int k = 0; k < 2; ++k) {
                    r.set<float>(o + k, sub ? a.get<float>(o + 2 * k) - a.get<float>(o + 2 * k + 1) : a.get<float>(o + 2 * k) + a.get<float>(o + 2 * k + 1));
                    r.set<float>(o + 2 + k, sub ? b.get<float>(o + 2 * k) - b.get<float>(o + 2 * k + 1) : b.get<float>(o + 2 * k) + b.get<float>(o + 2 * k + 1));
                }
            }
        }
        put(c, i, r);
        return;
    }
    case 0x7E:
        if (pfx == 1) {   // MOVD / MOVQ r/m, xmm
            const int n = rex_w(i) ? 8 : 4;
            store_gpr_or_mem(c, i, reg_vec(c, i.reg).get<uint64_t>(0), n);
            return;
        }
        if (pfx == 2) {   // MOVQ xmm, xmm/m64
            Vec r;
            r.set<uint64_t>(0, load_rm(c, i, 8).get<uint64_t>(0));
            put128(c, i, r);
            return;
        }
        raise_ud();
    case 0x7F:   // MOVDQA / MOVDQU store
        if (pfx == 1) {
            if (i.is_mem() && (ea(c, i) & static_cast<uint64_t>(vl - 1))) raise_gp(0);
        } else if (pfx != 2) {
            raise_ud();
        }
        store_rm(c, i, reg_vec(c, i.reg), vl);
        return;
    case 0xC2: {   // CMPPS / CMPPD / CMPSS / CMPSD
        const int p = static_cast<int>(i.imm & (vex ? 31 : 7));
        switch (pfx) {
        case 0: put(c, i, zip<float>(src1(c, i), load_rm(c, i, vl), vl, [p](float a, float b) { uint32_t m = fcmp(a, b, p) ? ~0u : 0; float f; std::memcpy(&f, &m, 4); return f; })); break;
        case 1: put(c, i, zip<double>(src1(c, i), load_rm(c, i, vl), vl, [p](double a, double b) { uint64_t m = fcmp(a, b, p) ? ~0ull : 0; double f; std::memcpy(&f, &m, 8); return f; })); break;
        case 2: {
            Vec r = src1(c, i);
            r.set<uint32_t>(0, fcmp(r.get<float>(0), load_rm(c, i, 4).get<float>(0), p) ? ~0u : 0);
            put128(c, i, r);
            break;
        }
        default: {
            Vec r = src1(c, i);
            r.set<uint64_t>(0, fcmp(r.get<double>(0), load_rm(c, i, 8).get<double>(0), p) ? ~0ull : 0);
            put128(c, i, r);
            break;
        }
        }
        return;
    }
    case 0xC4: {   // PINSRW
        if (pfx != 1) raise_ud();
        Vec r = src1(c, i);
        r.set<uint16_t>(static_cast<int>(i.imm & 7), static_cast<uint16_t>(load_gpr_or_mem(c, i, 2)));
        put128(c, i, r);
        return;
    }
    case 0xC5:   // PEXTRW reg, xmm
        if (pfx != 1 || i.is_mem()) raise_ud();
        c.r[i.reg] = reg_vec(c, i.rm).get<uint16_t>(static_cast<int>(i.imm & 7));
        return;
    case 0xC6: {   // SHUFPS / SHUFPD
        if (pfx > 1) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        const uint8_t imm = static_cast<uint8_t>(i.imm);
        Vec r;
        for (int lane = 0; lane < vl / 16; ++lane) {
            if (pfx == 0) {
                const int o = lane * 4;
                r.set<uint32_t>(o + 0, a.get<uint32_t>(o + (imm & 3)));
                r.set<uint32_t>(o + 1, a.get<uint32_t>(o + ((imm >> 2) & 3)));
                r.set<uint32_t>(o + 2, b.get<uint32_t>(o + ((imm >> 4) & 3)));
                r.set<uint32_t>(o + 3, b.get<uint32_t>(o + ((imm >> 6) & 3)));
            } else {
                const int o = lane * 2;
                const int sh = lane * 2;
                r.set<uint64_t>(o + 0, a.get<uint64_t>(o + ((imm >> sh) & 1)));
                r.set<uint64_t>(o + 1, b.get<uint64_t>(o + ((imm >> (sh + 1)) & 1)));
            }
        }
        put(c, i, r);
        return;
    }
    case 0xD0: {   // ADDSUBPD / ADDSUBPS
        if (pfx != 1 && pfx != 3) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        if (pfx == 1) for (int k = 0; k < vl / 8; ++k) r.set<double>(k, (k & 1) ? a.get<double>(k) + b.get<double>(k) : a.get<double>(k) - b.get<double>(k));
        else for (int k = 0; k < vl / 4; ++k) r.set<float>(k, (k & 1) ? a.get<float>(k) + b.get<float>(k) : a.get<float>(k) - b.get<float>(k));
        put(c, i, r);
        return;
    }
    case 0xD6: {   // MOVQ xmm/m64, xmm
        if (pfx != 1) raise_ud();
        if (i.is_mem()) {
            c.wr<8>(ea(c, i), reg_vec(c, i.reg).get<uint64_t>(0));
        } else {
            Vec r;
            r.set<uint64_t>(0, reg_vec(c, i.reg).get<uint64_t>(0));
            put_reg(c, i, i.rm, r, 16);
        }
        return;
    }
    case 0xD7: {   // PMOVMSKB
        if (pfx != 1 || i.is_mem()) raise_ud();
        const Vec s = reg_vec(c, i.rm);
        uint32_t m = 0;
        for (int k = 0; k < vl; ++k) m |= static_cast<uint32_t>(s.b[k] >> 7) << k;
        c.r[i.reg] = m;
        return;
    }
    case 0xE6: {
        if (pfx == 0) raise_ud();
        if (pfx == 2) {   // CVTDQ2PD
            const Vec s = load_rm(c, i, vl / 2);
            Vec r;
            for (int k = 0; k < vl / 8; ++k) r.set<double>(k, s.get<int32_t>(k));
            put(c, i, r);
        } else {          // CVTTPD2DQ (66) / CVTPD2DQ (F2)
            const Vec s = load_rm(c, i, vl);
            Vec r;
            for (int k = 0; k < vl / 8; ++k) r.set<int32_t>(k, to_int<int32_t>(s.get<double>(k), pfx == 1, mxcsr_rc(c)));
            put128(c, i, r);
        }
        return;
    }
    case 0xE7:   // MOVNTDQ
        if (pfx != 1 || !i.is_mem()) raise_ud();
        if (ea(c, i) & static_cast<uint64_t>(vl - 1)) raise_gp(0);
        store_rm(c, i, reg_vec(c, i.reg), vl);
        return;
    case 0xF0:   // LDDQU
        if (pfx != 3 || !i.is_mem()) raise_ud();
        put(c, i, load_rm(c, i, vl));
        return;
    case 0xF7:   // MASKMOVDQU
        if (pfx != 1 || i.is_mem() || vex) raise_ud();
        {
            const Vec s = reg_vec(c, i.reg), m = reg_vec(c, i.rm);
            uint64_t a = c.r[RDI];
            if (i.asz == 4) a = static_cast<uint32_t>(a);
            a += c.segbase[i.seg];
            for (int k = 0; k < 16; ++k) if (m.b[k] & 0x80) c.wr<1>(a + static_cast<uint64_t>(k), s.b[k]);
        }
        return;
    default:
        break;
    }

    // Remaining 66-prefixed integer arithmetic (D1..FE)
    if (pfx != 1 || opc < 0xD1) raise_ud();
    const Vec a = src1(c, i), b = load_rm(c, i, vl);
    const uint64_t cnt = b.get<uint64_t>(0);
    Vec r;
    switch (opc) {
    case 0xD1: r = shift_right_logical<uint16_t>(a, cnt, vl); break;
    case 0xD2: r = shift_right_logical<uint32_t>(a, cnt, vl); break;
    case 0xD3: r = shift_right_logical<uint64_t>(a, cnt, vl); break;
    case 0xD4: r = zip<uint64_t>(a, b, vl, [](uint64_t x, uint64_t y) { return x + y; }); break;
    case 0xD5: r = zip<int16_t>(a, b, vl, [](int16_t x, int16_t y) { return static_cast<int16_t>(x * y); }); break;
    case 0xD8: r = zip<uint8_t>(a, b, vl, [](uint8_t x, uint8_t y) { return static_cast<uint8_t>(x > y ? x - y : 0); }); break;
    case 0xD9: r = zip<uint16_t>(a, b, vl, [](uint16_t x, uint16_t y) { return static_cast<uint16_t>(x > y ? x - y : 0); }); break;
    case 0xDA: r = zip<uint8_t>(a, b, vl, [](uint8_t x, uint8_t y) { return x < y ? x : y; }); break;
    case 0xDB: r = zip<uint64_t>(a, b, vl, [](uint64_t x, uint64_t y) { return x & y; }); break;
    case 0xDC: r = zip<uint8_t>(a, b, vl, [](uint8_t x, uint8_t y) { return sat<uint8_t>(int64_t(x) + y); }); break;
    case 0xDD: r = zip<uint16_t>(a, b, vl, [](uint16_t x, uint16_t y) { return sat<uint16_t>(int64_t(x) + y); }); break;
    case 0xDE: r = zip<uint8_t>(a, b, vl, [](uint8_t x, uint8_t y) { return x > y ? x : y; }); break;
    case 0xDF: r = zip<uint64_t>(a, b, vl, [](uint64_t x, uint64_t y) { return ~x & y; }); break;
    case 0xE0: r = zip<uint8_t>(a, b, vl, [](uint8_t x, uint8_t y) { return static_cast<uint8_t>((x + y + 1) >> 1); }); break;
    case 0xE1: r = shift_right_arith<uint16_t>(a, cnt, vl); break;
    case 0xE2: r = shift_right_arith<uint32_t>(a, cnt, vl); break;
    case 0xE3: r = zip<uint16_t>(a, b, vl, [](uint16_t x, uint16_t y) { return static_cast<uint16_t>((x + y + 1) >> 1); }); break;
    case 0xE4: r = zip<uint16_t>(a, b, vl, [](uint16_t x, uint16_t y) { return static_cast<uint16_t>((uint32_t(x) * y) >> 16); }); break;
    case 0xE5: r = zip<int16_t>(a, b, vl, [](int16_t x, int16_t y) { return static_cast<int16_t>((int32_t(x) * y) >> 16); }); break;
    case 0xE8: r = zip<int8_t>(a, b, vl, [](int8_t x, int8_t y) { return sat<int8_t>(int64_t(x) - y); }); break;
    case 0xE9: r = zip<int16_t>(a, b, vl, [](int16_t x, int16_t y) { return sat<int16_t>(int64_t(x) - y); }); break;
    case 0xEA: r = zip<int16_t>(a, b, vl, [](int16_t x, int16_t y) { return x < y ? x : y; }); break;
    case 0xEB: r = zip<uint64_t>(a, b, vl, [](uint64_t x, uint64_t y) { return x | y; }); break;
    case 0xEC: r = zip<int8_t>(a, b, vl, [](int8_t x, int8_t y) { return sat<int8_t>(int64_t(x) + y); }); break;
    case 0xED: r = zip<int16_t>(a, b, vl, [](int16_t x, int16_t y) { return sat<int16_t>(int64_t(x) + y); }); break;
    case 0xEE: r = zip<int16_t>(a, b, vl, [](int16_t x, int16_t y) { return x > y ? x : y; }); break;
    case 0xEF: r = zip<uint64_t>(a, b, vl, [](uint64_t x, uint64_t y) { return x ^ y; }); break;
    case 0xF1: r = shift_left<uint16_t>(a, cnt, vl); break;
    case 0xF2: r = shift_left<uint32_t>(a, cnt, vl); break;
    case 0xF3: r = shift_left<uint64_t>(a, cnt, vl); break;
    case 0xF4:
        for (int k = 0; k < vl / 8; ++k) r.set<uint64_t>(k, uint64_t(a.get<uint32_t>(2 * k)) * b.get<uint32_t>(2 * k));
        break;
    case 0xF5:
        for (int k = 0; k < vl / 4; ++k)
            r.set<int32_t>(k, int32_t(a.get<int16_t>(2 * k)) * b.get<int16_t>(2 * k) + int32_t(a.get<int16_t>(2 * k + 1)) * b.get<int16_t>(2 * k + 1));
        break;
    case 0xF6:
        for (int k = 0; k < vl / 8; ++k) {
            uint32_t s = 0;
            for (int j = 0; j < 8; ++j) {
                const int x = a.b[k * 8 + j], y = b.b[k * 8 + j];
                s += static_cast<uint32_t>(x > y ? x - y : y - x);
            }
            r.set<uint64_t>(k, s);
        }
        break;
    case 0xF8: r = zip<uint8_t>(a, b, vl, [](uint8_t x, uint8_t y) { return static_cast<uint8_t>(x - y); }); break;
    case 0xF9: r = zip<uint16_t>(a, b, vl, [](uint16_t x, uint16_t y) { return static_cast<uint16_t>(x - y); }); break;
    case 0xFA: r = zip<uint32_t>(a, b, vl, [](uint32_t x, uint32_t y) { return x - y; }); break;
    case 0xFB: r = zip<uint64_t>(a, b, vl, [](uint64_t x, uint64_t y) { return x - y; }); break;
    case 0xFC: r = zip<uint8_t>(a, b, vl, [](uint8_t x, uint8_t y) { return static_cast<uint8_t>(x + y); }); break;
    case 0xFD: r = zip<uint16_t>(a, b, vl, [](uint16_t x, uint16_t y) { return static_cast<uint16_t>(x + y); }); break;
    case 0xFE: r = zip<uint32_t>(a, b, vl, [](uint32_t x, uint32_t y) { return x + y; }); break;
    default: raise_ud();
    }
    put(c, i, r);
}

// ---------------------------------------------------------------------------
// 0F 38 map

template <typename S, typename D> Vec extend(const Vec& s, int n_dst_bytes) {
    Vec r;
    for (int k = 0; k < n_dst_bytes / static_cast<int>(sizeof(D)); ++k) r.set<D>(k, static_cast<D>(s.get<S>(k)));
    return r;
}

template <typename T> T fma_op(int kind, T a, T b, T c3) {
    // kind: 0 madd, 1 msub, 2 nmadd, 3 nmsub; computes (a*b) op c3
    switch (kind) {
    case 0: return std::fma(a, b, c3);
    case 1: return std::fma(a, b, -c3);
    case 2: return std::fma(-a, b, c3);
    default: return std::fma(-a, b, -c3);
    }
}

template <typename T> void fma_exec(Cpu& c, const Insn& i, bool scalar, int form, int kind, int addsub) {
    const int vl = scalar ? static_cast<int>(sizeof(T)) : vlen(i);
    const Vec d = reg_vec(c, i.reg), v = reg_vec(c, i.vreg), m = load_rm(c, i, vl);
    Vec r = d;
    const int n = vl / static_cast<int>(sizeof(T));
    for (int k = 0; k < n; ++k) {
        T x, y, z;   // result = x * y (+/-) z
        if (form == 0) { x = d.get<T>(k); y = m.get<T>(k); z = v.get<T>(k); }        // 132
        else if (form == 1) { x = v.get<T>(k); y = d.get<T>(k); z = m.get<T>(k); }   // 213
        else { x = v.get<T>(k); y = m.get<T>(k); z = d.get<T>(k); }                   // 231
        int kk = kind;
        if (addsub == 1) kk = (k & 1) ? 0 : 1;        // FMADDSUB: even subtract, odd add
        else if (addsub == 2) kk = (k & 1) ? 1 : 0;   // FMSUBADD
        r.set<T>(k, fma_op<T>(kk, x, y, z));
    }
    if (scalar) put128(c, i, r);
    else put(c, i, r);
}

void op_38(Cpu& c, const Insn& i) {
    const bool vex = is_vex(i);
    const int vl = vlen(i);
    const uint8_t opc = i.opc;

    if (vex && opc >= 0x96 && opc <= 0xBF) {   // FMA3
        if (i.pfx != 1) raise_ud();
        const int lo = opc & 0xF;
        if (lo < 6) raise_ud();
        const int form = (opc >> 4) - 9;   // 0: 132, 1: 213, 2: 231
        int addsub = 0, kind = 0;
        bool scalar = false;
        if (lo == 6) addsub = 1;
        else if (lo == 7) addsub = 2;
        else {
            kind = (lo - 8) >> 1;
            scalar = lo & 1;
        }
        if (rex_w(i)) fma_exec<double>(c, i, scalar, form, kind, addsub);
        else fma_exec<float>(c, i, scalar, form, kind, addsub);
        return;
    }
    if (i.pfx != 1) raise_ud();   // everything else here requires 66

    switch (opc) {
    case 0x00: {   // PSHUFB
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        for (int k = 0; k < vl; ++k) {
            const uint8_t s = b.b[k];
            r.b[k] = (s & 0x80) ? 0 : a.b[(k & ~15) + (s & 15)];
        }
        put(c, i, r);
        return;
    }
    case 0x01: case 0x02: case 0x05: case 0x06: {   // PHADDW/D, PHSUBW/D
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        const bool sub = opc >= 0x05;
        Vec r;
        for (int lane = 0; lane < vl / 16; ++lane) {
            if ((opc & 3) == 1) {
                for (int k = 0; k < 4; ++k) {
                    const int o = lane * 8;
                    auto f = [sub](int16_t x, int16_t y) { return static_cast<int16_t>(sub ? x - y : x + y); };
                    r.set<int16_t>(o + k, f(a.get<int16_t>(o + 2 * k), a.get<int16_t>(o + 2 * k + 1)));
                    r.set<int16_t>(o + 4 + k, f(b.get<int16_t>(o + 2 * k), b.get<int16_t>(o + 2 * k + 1)));
                }
            } else {
                for (int k = 0; k < 2; ++k) {
                    const int o = lane * 4;
                    auto f = [sub](int32_t x, int32_t y) { return static_cast<int32_t>(sub ? uint32_t(x) - uint32_t(y) : uint32_t(x) + uint32_t(y)); };
                    r.set<int32_t>(o + k, f(a.get<int32_t>(o + 2 * k), a.get<int32_t>(o + 2 * k + 1)));
                    r.set<int32_t>(o + 2 + k, f(b.get<int32_t>(o + 2 * k), b.get<int32_t>(o + 2 * k + 1)));
                }
            }
        }
        put(c, i, r);
        return;
    }
    case 0x04: {   // PMADDUBSW
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        for (int k = 0; k < vl / 2; ++k)
            r.set<int16_t>(k, sat<int16_t>(int64_t(a.b[2 * k]) * int8_t(b.b[2 * k]) + int64_t(a.b[2 * k + 1]) * int8_t(b.b[2 * k + 1])));
        put(c, i, r);
        return;
    }
    case 0x08: case 0x09: case 0x0A: {   // PSIGNB/W/D
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        auto sg = [](auto x, auto y) -> decltype(x) { return y < 0 ? static_cast<decltype(x)>(-x) : (y == 0 ? 0 : x); };
        if (opc == 0x08) put(c, i, zip<int8_t>(a, b, vl, sg));
        else if (opc == 0x09) put(c, i, zip<int16_t>(a, b, vl, sg));
        else put(c, i, zip<int32_t>(a, b, vl, sg));
        return;
    }
    case 0x0B: {   // PMULHRSW
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        put(c, i, zip<int16_t>(a, b, vl, [](int16_t x, int16_t y) { return static_cast<int16_t>(((int32_t(x) * y >> 14) + 1) >> 1); }));
        return;
    }
    case 0x10: case 0x14: case 0x15: {   // PBLENDVB / BLENDVPS / BLENDVPD (legacy, XMM0 mask)
        if (vex) raise_ud();
        const Vec a = reg_vec(c, i.reg), b = load_rm(c, i, 16), m = reg_vec(c, 0);
        Vec r = a;
        const int es = (opc == 0x10) ? 1 : (opc == 0x14) ? 4 : 8;
        for (int k = 0; k < 16; k += es)
            if (m.b[k + es - 1] & 0x80) std::memcpy(r.b + k, b.b + k, static_cast<size_t>(es));
        put(c, i, r);
        return;
    }
    case 0x17: {   // PTEST
        const Vec a = reg_vec(c, i.reg), b = load_rm(c, i, vl);
        bool z = true, cf = true;
        for (int k = 0; k < vl / 8; ++k) {
            if (a.get<uint64_t>(k) & b.get<uint64_t>(k)) z = false;
            if (~a.get<uint64_t>(k) & b.get<uint64_t>(k)) cf = false;
        }
        set_eager_flags(c, (z ? F_ZF : 0) | (cf ? F_CF : 0));
        return;
    }
    case 0x18: case 0x19: case 0x1A: case 0x58: case 0x59: case 0x5A: case 0x78: case 0x79: {   // broadcasts
        if (!vex) raise_ud();
        int es;
        switch (opc) {
        case 0x78: es = 1; break;
        case 0x79: es = 2; break;
        case 0x18: case 0x58: es = 4; break;
        case 0x19: case 0x59: es = 8; break;
        default: es = 16; break;
        }
        if (es == 16 && !i.is_mem()) raise_ud();
        const Vec s = load_rm(c, i, es);
        Vec r;
        for (int k = 0; k < vl; k += es) std::memcpy(r.b + k, s.b, static_cast<size_t>(es));
        put(c, i, r);
        return;
    }
    case 0x1C: put(c, i, map1<int8_t>(load_rm(c, i, vl), vl, [](int8_t x) { return static_cast<int8_t>(x < 0 ? -x : x); })); return;
    case 0x1D: put(c, i, map1<int16_t>(load_rm(c, i, vl), vl, [](int16_t x) { return static_cast<int16_t>(x < 0 ? -x : x); })); return;
    case 0x1E: put(c, i, map1<int32_t>(load_rm(c, i, vl), vl, [](int32_t x) { return static_cast<int32_t>(x < 0 ? 0u - uint32_t(x) : uint32_t(x)); })); return;
    case 0x20: put(c, i, extend<int8_t, int16_t>(load_rm(c, i, vl / 2), vl)); return;
    case 0x21: put(c, i, extend<int8_t, int32_t>(load_rm(c, i, vl / 4), vl)); return;
    case 0x22: put(c, i, extend<int8_t, int64_t>(load_rm(c, i, vl / 8), vl)); return;
    case 0x23: put(c, i, extend<int16_t, int32_t>(load_rm(c, i, vl / 2), vl)); return;
    case 0x24: put(c, i, extend<int16_t, int64_t>(load_rm(c, i, vl / 4), vl)); return;
    case 0x25: put(c, i, extend<int32_t, int64_t>(load_rm(c, i, vl / 2), vl)); return;
    case 0x30: put(c, i, extend<uint8_t, uint16_t>(load_rm(c, i, vl / 2), vl)); return;
    case 0x31: put(c, i, extend<uint8_t, uint32_t>(load_rm(c, i, vl / 4), vl)); return;
    case 0x32: put(c, i, extend<uint8_t, uint64_t>(load_rm(c, i, vl / 8), vl)); return;
    case 0x33: put(c, i, extend<uint16_t, uint32_t>(load_rm(c, i, vl / 2), vl)); return;
    case 0x34: put(c, i, extend<uint16_t, uint64_t>(load_rm(c, i, vl / 4), vl)); return;
    case 0x35: put(c, i, extend<uint32_t, uint64_t>(load_rm(c, i, vl / 2), vl)); return;
    case 0x28: {   // PMULDQ
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        for (int k = 0; k < vl / 8; ++k) r.set<int64_t>(k, int64_t(a.get<int32_t>(2 * k)) * b.get<int32_t>(2 * k));
        put(c, i, r);
        return;
    }
    case 0x29: put(c, i, zip<int64_t>(src1(c, i), load_rm(c, i, vl), vl, [](int64_t x, int64_t y) -> int64_t { return x == y ? -1 : 0; })); return;
    case 0x37: put(c, i, zip<int64_t>(src1(c, i), load_rm(c, i, vl), vl, [](int64_t x, int64_t y) -> int64_t { return x > y ? -1 : 0; })); return;
    case 0x2A:   // MOVNTDQA
        if (!i.is_mem()) raise_ud();
        put(c, i, load_rm_aligned(c, i, vl));
        return;
    case 0x2B: put(c, i, pack<int32_t, uint16_t>(src1(c, i), load_rm(c, i, vl), vl)); return;
    case 0x36: case 0x16: {   // VPERMD / VPERMPS
        if (!vex || vl != 32) raise_ud();
        const Vec idx = reg_vec(c, i.vreg), s = load_rm(c, i, 32);
        Vec r;
        for (int k = 0; k < 8; ++k) r.set<uint32_t>(k, s.get<uint32_t>(idx.get<uint32_t>(k) & 7));
        put(c, i, r);
        return;
    }
    case 0x38: put(c, i, zip<int8_t>(src1(c, i), load_rm(c, i, vl), vl, [](int8_t x, int8_t y) { return x < y ? x : y; })); return;
    case 0x39: put(c, i, zip<int32_t>(src1(c, i), load_rm(c, i, vl), vl, [](int32_t x, int32_t y) { return x < y ? x : y; })); return;
    case 0x3A: put(c, i, zip<uint16_t>(src1(c, i), load_rm(c, i, vl), vl, [](uint16_t x, uint16_t y) { return x < y ? x : y; })); return;
    case 0x3B: put(c, i, zip<uint32_t>(src1(c, i), load_rm(c, i, vl), vl, [](uint32_t x, uint32_t y) { return x < y ? x : y; })); return;
    case 0x3C: put(c, i, zip<int8_t>(src1(c, i), load_rm(c, i, vl), vl, [](int8_t x, int8_t y) { return x > y ? x : y; })); return;
    case 0x3D: put(c, i, zip<int32_t>(src1(c, i), load_rm(c, i, vl), vl, [](int32_t x, int32_t y) { return x > y ? x : y; })); return;
    case 0x3E: put(c, i, zip<uint16_t>(src1(c, i), load_rm(c, i, vl), vl, [](uint16_t x, uint16_t y) { return x > y ? x : y; })); return;
    case 0x3F: put(c, i, zip<uint32_t>(src1(c, i), load_rm(c, i, vl), vl, [](uint32_t x, uint32_t y) { return x > y ? x : y; })); return;
    case 0x40: put(c, i, zip<uint32_t>(src1(c, i), load_rm(c, i, vl), vl, [](uint32_t x, uint32_t y) { return x * y; })); return;
    case 0x41: {   // PHMINPOSUW
        const Vec s = load_rm(c, i, 16);
        uint16_t best = s.get<uint16_t>(0);
        int idx = 0;
        for (int k = 1; k < 8; ++k) if (s.get<uint16_t>(k) < best) { best = s.get<uint16_t>(k); idx = k; }
        Vec r;
        r.set<uint16_t>(0, best);
        r.set<uint16_t>(1, static_cast<uint16_t>(idx));
        put128(c, i, r);
        return;
    }
    case 0x45: case 0x46: case 0x47: {   // VPSRLV / VPSRAVD / VPSLLV
        if (!vex) raise_ud();
        const Vec a = reg_vec(c, i.vreg), b = load_rm(c, i, vl);
        const bool w = rex_w(i);
        if (opc == 0x46 && w) raise_ud();
        Vec r;
        if (w) {
            for (int k = 0; k < vl / 8; ++k) {
                const uint64_t x = a.get<uint64_t>(k), n = b.get<uint64_t>(k);
                r.set<uint64_t>(k, n >= 64 ? 0 : (opc == 0x45 ? x >> n : x << n));
            }
        } else {
            for (int k = 0; k < vl / 4; ++k) {
                const uint32_t x = a.get<uint32_t>(k), n = b.get<uint32_t>(k);
                uint32_t v;
                if (opc == 0x46) v = static_cast<uint32_t>(static_cast<int32_t>(x) >> (n > 31 ? 31 : n));
                else v = n >= 32 ? 0 : (opc == 0x45 ? x >> n : x << n);
                r.set<uint32_t>(k, v);
            }
        }
        put(c, i, r);
        return;
    }
    case 0xDB: case 0xDC: case 0xDD: case 0xDE: case 0xDF: {   // AESIMC / AESENC(LAST) / AESDEC(LAST)
        if (vl != 16 || (opc == 0xDB && vex && i.vreg != 0)) raise_ud();
        const Vec key = load_rm(c, i, 16);
        put(c, i, aes_round(opc, opc == 0xDB ? key : src1(c, i), key));
        return;
    }
    case 0x0C: case 0x0D: {   // VPERMILPS / VPERMILPD (variable)
        if (!vex) raise_ud();
        const Vec a = reg_vec(c, i.vreg), ctl = load_rm(c, i, vl);
        Vec r;
        if (opc == 0x0C) for (int k = 0; k < vl / 4; ++k) r.set<uint32_t>(k, a.get<uint32_t>((k & ~3) + (ctl.get<uint32_t>(k) & 3)));
        else for (int k = 0; k < vl / 8; ++k) r.set<uint64_t>(k, a.get<uint64_t>((k & ~1) + ((ctl.get<uint64_t>(k) >> 1) & 1)));
        put(c, i, r);
        return;
    }
    case 0x0E: case 0x0F: {   // VTESTPS / VTESTPD
        if (!vex) raise_ud();
        const Vec a = reg_vec(c, i.reg), b = load_rm(c, i, vl);
        const uint64_t sm = (opc == 0x0E) ? 0x8000000080000000ull : 0x8000000000000000ull;
        bool z = true, cf = true;
        for (int k = 0; k < vl / 8; ++k) {
            if (a.get<uint64_t>(k) & b.get<uint64_t>(k) & sm) z = false;
            if (~a.get<uint64_t>(k) & b.get<uint64_t>(k) & sm) cf = false;
        }
        set_eager_flags(c, (z ? F_ZF : 0) | (cf ? F_CF : 0));
        return;
    }
    case 0x2C: case 0x2D: case 0x8C: case 0x2E: case 0x2F: case 0x8E: {   // VMASKMOV / VPMASKMOV
        if (!vex || !i.is_mem()) raise_ud();
        const bool store = (opc == 0x2E || opc == 0x2F || opc == 0x8E);
        const int es = (opc == 0x2D || opc == 0x2F || ((opc & 0xF0) == 0x80 && rex_w(i))) ? 8 : 4;
        const Vec m = reg_vec(c, i.vreg);
        const uint64_t a = ea(c, i);
        if (store) {
            const Vec s = reg_vec(c, i.reg);
            for (int k = 0; k < vl; k += es)
                if (m.b[k + es - 1] & 0x80) c.write_bytes(a + static_cast<uint64_t>(k), s.b + k, static_cast<size_t>(es));
        } else {
            Vec r;
            for (int k = 0; k < vl; k += es)
                if (m.b[k + es - 1] & 0x80) c.read_bytes(a + static_cast<uint64_t>(k), r.b + k, static_cast<size_t>(es));
            put(c, i, r);
        }
        return;
    }
    default:
        raise_ud();
    }
}

// ---------------------------------------------------------------------------
// 0F 3A map

void op_3a(Cpu& c, const Insn& i) {
    const bool vex = is_vex(i);
    const int vl = vlen(i);
    const uint8_t opc = i.opc;
    const uint8_t imm = static_cast<uint8_t>(i.imm);
    if (i.pfx != 1) raise_ud();

    switch (opc) {
    case 0x00: case 0x01: {   // VPERMQ / VPERMPD
        if (!vex || vl != 32 || !rex_w(i)) raise_ud();
        const Vec s = load_rm(c, i, 32);
        Vec r;
        for (int k = 0; k < 4; ++k) r.set<uint64_t>(k, s.get<uint64_t>((imm >> (2 * k)) & 3));
        put(c, i, r);
        return;
    }
    case 0x02: case 0x0C: case 0x0D: {   // VPBLENDD / BLENDPS / BLENDPD
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r = a;
        const int es = (opc == 0x0D) ? 8 : 4;
        for (int k = 0; k < vl / es; ++k) {
            const int bit = (opc == 0x0D) ? (k & 3) : (k & 7);
            if ((imm >> bit) & 1) std::memcpy(r.b + k * es, b.b + k * es, static_cast<size_t>(es));
        }
        put(c, i, r);
        return;
    }
    case 0x04: case 0x05: {   // VPERMILPS / VPERMILPD imm
        if (!vex) raise_ud();
        const Vec s = load_rm(c, i, vl);
        Vec r;
        if (opc == 0x04) for (int k = 0; k < vl / 4; ++k) r.set<uint32_t>(k, s.get<uint32_t>((k & ~3) + ((imm >> (2 * (k & 3))) & 3)));
        else for (int k = 0; k < vl / 8; ++k) r.set<uint64_t>(k, s.get<uint64_t>((k & ~1) + ((imm >> k) & 1)));
        put(c, i, r);
        return;
    }
    case 0x06: case 0x46: {   // VPERM2F128 / VPERM2I128
        if (!vex || vl != 32) raise_ud();
        const Vec a = reg_vec(c, i.vreg), b = load_rm(c, i, 32);
        Vec r;
        for (int h = 0; h < 2; ++h) {
            const int ctl = (imm >> (4 * h)) & 0xF;
            if (ctl & 8) continue;
            const Vec& src = (ctl & 2) ? b : a;
            std::memcpy(r.b + 16 * h, src.b + 16 * (ctl & 1), 16);
        }
        put(c, i, r);
        return;
    }
    case 0x08: case 0x09: {   // ROUNDPS / ROUNDPD
        const Vec s = load_rm(c, i, vl);
        if (opc == 0x08) put(c, i, map1<float>(s, vl, [&](float x) { return round_imm(c, x, imm); }));
        else put(c, i, map1<double>(s, vl, [&](double x) { return round_imm(c, x, imm); }));
        return;
    }
    case 0x0A: put_scalar<float>(c, i, round_imm(c, load_rm(c, i, 4).get<float>(0), imm)); return;
    case 0x0B: put_scalar<double>(c, i, round_imm(c, load_rm(c, i, 8).get<double>(0), imm)); return;
    case 0x0E: {   // PBLENDW
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r = a;
        for (int k = 0; k < vl / 2; ++k) if ((imm >> (k & 7)) & 1) r.set<uint16_t>(k, b.get<uint16_t>(k));
        put(c, i, r);
        return;
    }
    case 0x0F: {   // PALIGNR
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        for (int lane = 0; lane < vl / 16; ++lane) {
            uint8_t cat[32];
            std::memcpy(cat, b.b + lane * 16, 16);
            std::memcpy(cat + 16, a.b + lane * 16, 16);
            for (int k = 0; k < 16; ++k) {
                const int s = k + imm;
                r.b[lane * 16 + k] = (s < 32) ? cat[s] : 0;
            }
        }
        put(c, i, r);
        return;
    }
    case 0x14: store_gpr_or_mem(c, i, reg_vec(c, i.reg).b[imm & 15], i.is_mem() ? 1 : 4); return;               // PEXTRB
    case 0x15: store_gpr_or_mem(c, i, reg_vec(c, i.reg).get<uint16_t>(imm & 7), i.is_mem() ? 2 : 4); return;   // PEXTRW
    case 0x16:   // PEXTRD / PEXTRQ
        if (rex_w(i)) store_gpr_or_mem(c, i, reg_vec(c, i.reg).get<uint64_t>(imm & 1), 8);
        else store_gpr_or_mem(c, i, reg_vec(c, i.reg).get<uint32_t>(imm & 3), 4);
        return;
    case 0x17: store_gpr_or_mem(c, i, reg_vec(c, i.reg).get<uint32_t>(imm & 3), 4); return;                    // EXTRACTPS
    case 0x18: case 0x38: {   // VINSERTF128 / VINSERTI128
        if (!vex || vl != 32) raise_ud();
        Vec r = reg_vec(c, i.vreg);
        const Vec s = load_rm(c, i, 16);
        std::memcpy(r.b + 16 * (imm & 1), s.b, 16);
        put(c, i, r);
        return;
    }
    case 0x19: case 0x39: {   // VEXTRACTF128 / VEXTRACTI128
        if (!vex || vl != 32) raise_ud();
        Vec r;
        std::memcpy(r.b, c.ymm[i.reg] + 16 * (imm & 1), 16);
        if (i.is_mem()) c.write_bytes(ea(c, i), r.b, 16);
        else put_reg(c, i, i.rm, r, 16);
        return;
    }
    case 0x20: {   // PINSRB
        Vec r = src1(c, i);
        r.b[imm & 15] = static_cast<uint8_t>(load_gpr_or_mem(c, i, 1));
        put128(c, i, r);
        return;
    }
    case 0x21: {   // INSERTPS
        Vec r = src1(c, i);
        uint32_t v;
        if (i.is_mem()) v = static_cast<uint32_t>(c.rd<4>(ea(c, i)));
        else v = reg_vec(c, i.rm).get<uint32_t>((imm >> 6) & 3);
        r.set<uint32_t>((imm >> 4) & 3, v);
        for (int k = 0; k < 4; ++k) if ((imm >> k) & 1) r.set<uint32_t>(k, 0);
        put128(c, i, r);
        return;
    }
    case 0x22: {   // PINSRD / PINSRQ
        Vec r = src1(c, i);
        if (rex_w(i)) r.set<uint64_t>(imm & 1, load_gpr_or_mem(c, i, 8));
        else r.set<uint32_t>(imm & 3, static_cast<uint32_t>(load_gpr_or_mem(c, i, 4)));
        put128(c, i, r);
        return;
    }
    case 0x40: case 0x41: {   // DPPS / DPPD
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        if (opc == 0x40) {
            for (int lane = 0; lane < vl / 16; ++lane) {
                float s = 0;
                for (int k = 0; k < 4; ++k) if ((imm >> (4 + k)) & 1) s += a.get<float>(lane * 4 + k) * b.get<float>(lane * 4 + k);
                for (int k = 0; k < 4; ++k) r.set<float>(lane * 4 + k, ((imm >> k) & 1) ? s : 0.0f);
            }
        } else {
            double s = 0;
            for (int k = 0; k < 2; ++k) if ((imm >> (4 + k)) & 1) s += a.get<double>(k) * b.get<double>(k);
            for (int k = 0; k < 2; ++k) r.set<double>(k, ((imm >> k) & 1) ? s : 0.0);
        }
        put(c, i, r);
        return;
    }
    case 0x42: {   // MPSADBW
        const Vec a = src1(c, i), b = load_rm(c, i, vl);
        Vec r;
        for (int lane = 0; lane < vl / 16; ++lane) {
            const int ctl = (imm >> (3 * lane)) & 7;
            const int aoff = lane * 16 + ((ctl >> 2) & 1) * 4;
            const int boff = lane * 16 + (ctl & 3) * 4;
            for (int k = 0; k < 8; ++k) {
                uint16_t s = 0;
                for (int j = 0; j < 4; ++j) {
                    const int x = a.b[aoff + k + j], y = b.b[boff + j];
                    s = static_cast<uint16_t>(s + (x > y ? x - y : y - x));
                }
                r.set<uint16_t>(lane * 8 + k, s);
            }
        }
        put(c, i, r);
        return;
    }
    case 0x44: {   // PCLMULQDQ
        if (vl != 16) raise_ud();
        const Vec a = src1(c, i), b = load_rm(c, i, 16);
        put(c, i, clmul(a.get<uint64_t>(imm & 1), b.get<uint64_t>((imm >> 4) & 1)));
        return;
    }
    case 0xDF: {   // AESKEYGENASSIST
        if (vl != 16 || (vex && i.vreg != 0)) raise_ud();
        put(c, i, aes_keygen_assist(load_rm(c, i, 16), imm));
        return;
    }
    case 0x4A: case 0x4B: case 0x4C: {   // VBLENDVPS / VBLENDVPD / VPBLENDVB
        if (!vex) raise_ud();
        const Vec a = reg_vec(c, i.vreg), b = load_rm(c, i, vl), m = reg_vec(c, (imm >> 4) & 15);
        Vec r = a;
        const int es = (opc == 0x4C) ? 1 : (opc == 0x4A) ? 4 : 8;
        for (int k = 0; k < vl; k += es)
            if (m.b[k + es - 1] & 0x80) std::memcpy(r.b + k, b.b + k, static_cast<size_t>(es));
        put(c, i, r);
        return;
    }
    default:
        raise_ud();
    }
}

} // namespace

// ---------------------------------------------------------------------------
// FXSAVE legacy area (also the first 512 bytes of the XSAVE area)

namespace {

int x87_tag_of(const Cpu& c, int phys) {
    if (!((c.ftag_valid >> phys) & 1)) return 3;
    uint8_t raw[16] = {};
    std::memcpy(raw, &c.st[phys], 10);
    uint64_t mant;
    uint16_t se;
    std::memcpy(&mant, raw, 8);
    std::memcpy(&se, raw + 8, 2);
    const uint16_t exp = se & 0x7FFF;
    if (exp == 0 && mant == 0) return 1;
    if (exp == 0x7FFF || exp == 0 || !(mant >> 63)) return 2;
    return 0;
}

} // namespace

uint16_t x87_full_tag_word(const Cpu& c) {
    uint16_t w = 0;
    for (int k = 0; k < 8; ++k) w = static_cast<uint16_t>(w | (x87_tag_of(c, k) << (2 * k)));
    return w;
}

uint8_t x87_abridged_tag(const Cpu& c) { return c.ftag_valid; }

void fx_save(Cpu& c, uint64_t la, bool xsave_layout) {
    uint8_t buf[512] = {};
    const uint16_t fsw = static_cast<uint16_t>((c.fsw & ~0x3800) | ((c.ftop & 7) << 11));
    std::memcpy(buf + 0, &c.fcw, 2);
    std::memcpy(buf + 2, &fsw, 2);
    buf[4] = x87_abridged_tag(c);
    std::memcpy(buf + 6, &c.fop, 2);
    std::memcpy(buf + 8, &c.fip, 8);
    std::memcpy(buf + 16, &c.fdp, 8);
    std::memcpy(buf + 24, &c.mxcsr, 4);
    const uint32_t mxcsr_mask = 0xFFFF;
    std::memcpy(buf + 28, &mxcsr_mask, 4);
    for (int k = 0; k < 8; ++k) std::memcpy(buf + 32 + k * 16, &c.st[(c.ftop + k) & 7], 10);
    const int nxmm = (c.mode == 64) ? 16 : 8;
    for (int r = 0; r < nxmm; ++r) std::memcpy(buf + 160 + r * 16, c.ymm[r], 16);
    // Bytes 416..511 are reserved / available to software and left untouched
    (void)xsave_layout;
    c.write_bytes(la, buf, 416);
}

void fx_restore(Cpu& c, uint64_t la) {
    uint8_t buf[416];
    c.read_bytes(la, buf, sizeof(buf));
    uint32_t mx;
    std::memcpy(&mx, buf + 24, 4);
    if (mx & 0xFFFF0000u) raise_gp(0);
    uint16_t w;
    std::memcpy(&w, buf, 2);
    c.fcw = w;
    std::memcpy(&w, buf + 2, 2);
    c.fsw = w;
    c.ftop = (w >> 11) & 7;
    c.ftag_valid = buf[4];
    std::memcpy(&c.fop, buf + 6, 2);
    std::memcpy(&c.fip, buf + 8, 8);
    std::memcpy(&c.fdp, buf + 16, 8);
    c.mxcsr = mx;
    for (int k = 0; k < 8; ++k) {
        f80 v = 0;
        std::memcpy(&v, buf + 32 + k * 16, 10);
        c.st[(c.ftop + k) & 7] = v;
    }
    const int nxmm = (c.mode == 64) ? 16 : 8;
    for (int r = 0; r < nxmm; ++r) std::memcpy(c.ymm[r], buf + 160 + r * 16, 16);
}

// ---------------------------------------------------------------------------
// Dispatchers

namespace ops {

void sse(Cpu& c, const Insn& i) {
    check_avail(c, is_vex(i));
    switch (i.map) {
    case 1: op_0f(c, i); break;
    case 2: op_38(c, i); break;
    case 3: op_3a(c, i); break;
    default: raise_ud();
    }
}

void vzero(Cpu& c, const Insn& i) {
    check_avail(c, true);
    const int n = (c.mode == 64) ? 16 : 8;
    for (int r = 0; r < n; ++r) {
        if (i.op) std::memset(c.ymm[r], 0, 32);
        else std::memset(c.ymm[r] + 16, 0, 16);
    }
}

} // namespace ops
} // namespace rtos_sim::x86

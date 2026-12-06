// A64 decoder and the integer, branch, load/store and system instructions.
//
// Every instruction is decoded once into a specialised handler (templates per
// operand size / addressing mode) plus pre-computed operands. Register operand
// 31 is mapped at decode time to SP, or to ZR (reads zero) / ZW (discards).

#include "a64_cpu.hpp"

#include <bit>
#include <type_traits>

namespace rtos_sim::a64 {

bool decode_bit_masks(uint32_t n, uint32_t imms, uint32_t immr, bool immediate, unsigned datasize, uint64_t& wmask,
                      uint64_t& tmask);

namespace {

constexpr uint16_t cond_mask(unsigned cond) {
    uint16_t m = 0;
    for (unsigned f = 0; f < 16; ++f) {
        const bool n = f & 8, z = f & 4, cy = f & 2, v = f & 1;
        bool r = false;
        switch (cond >> 1) {
        case 0: r = z; break;
        case 1: r = cy; break;
        case 2: r = n; break;
        case 3: r = v; break;
        case 4: r = cy && !z; break;
        case 5: r = n == v; break;
        case 6: r = !z && n == v; break;
        default: r = true; break;
        }
        if ((cond & 1) && cond != 15) r = !r;
        if (r) m = static_cast<uint16_t>(m | (1u << f));
    }
    return m;
}

} // namespace

const uint16_t COND_TABLE[16] = {cond_mask(0),  cond_mask(1),  cond_mask(2),  cond_mask(3),  cond_mask(4),  cond_mask(5),
                                 cond_mask(6),  cond_mask(7),  cond_mask(8),  cond_mask(9),  cond_mask(10), cond_mask(11),
                                 cond_mask(12), cond_mask(13), cond_mask(14), cond_mask(15)};

namespace {

__extension__ typedef unsigned __int128 u128;
__extension__ typedef __int128 s128;

inline uint32_t bits(uint32_t v, int hi, int lo) { return (v >> lo) & ((1u << (hi - lo + 1)) - 1); }
inline uint32_t bit(uint32_t v, int b) { return (v >> b) & 1; }
inline int64_t sext(uint64_t v, int n) { return static_cast<int64_t>(v << (64 - n)) >> (64 - n); }
inline uint8_t rz(uint32_t r) { return r == 31 ? ZR : static_cast<uint8_t>(r); }   // read: 31 = XZR
inline uint8_t wz(uint32_t r) { return r == 31 ? ZW : static_cast<uint8_t>(r); }   // write: 31 = XZR
inline uint8_t rsp(uint32_t r) { return static_cast<uint8_t>(r); }                // 31 = SP

template <bool SF>
inline uint64_t trunc(uint64_t v) {
    if constexpr (SF) return v;
    else return static_cast<uint32_t>(v);
}

// NZCV of a + b + carry
template <bool SF>
inline uint64_t add_flags(Cpu& c, uint64_t a, uint64_t b, uint64_t carry) {
    if constexpr (SF) {
        const u128 u = static_cast<u128>(a) + b + carry;
        const uint64_t r = static_cast<uint64_t>(u);
        const uint32_t n = static_cast<uint32_t>(r >> 63), z = r == 0, cy = static_cast<uint32_t>(u >> 64),
                       v = static_cast<uint32_t>(((~(a ^ b) & (a ^ r)) >> 63) & 1);
        c.nzcv = n << 31 | z << 30 | cy << 29 | v << 28;
        return r;
    } else {
        const uint64_t u = static_cast<uint64_t>(static_cast<uint32_t>(a)) + static_cast<uint32_t>(b) + carry;
        const uint32_t r = static_cast<uint32_t>(u);
        const uint32_t n = r >> 31, z = r == 0, cy = static_cast<uint32_t>(u >> 32),
                       v = ((~(static_cast<uint32_t>(a) ^ static_cast<uint32_t>(b)) & (static_cast<uint32_t>(a) ^ r)) >> 31) & 1;
        c.nzcv = n << 31 | z << 30 | cy << 29 | v << 28;
        return r;
    }
}

template <bool SF>
inline void logic_flags(Cpu& c, uint64_t r) {
    if constexpr (SF) c.nzcv = static_cast<uint32_t>(r >> 63) << 31 | static_cast<uint32_t>(r == 0) << 30;
    else c.nzcv = (static_cast<uint32_t>(r) >> 31) << 31 | static_cast<uint32_t>(static_cast<uint32_t>(r) == 0) << 30;
}

template <bool SF>
inline uint64_t shift_op(uint64_t v, unsigned type, unsigned amt) {
    if constexpr (SF) {
        switch (type) {
        case 0: return v << amt;
        case 1: return v >> amt;
        case 2: return static_cast<uint64_t>(static_cast<int64_t>(v) >> amt);
        default: return std::rotr(v, static_cast<int>(amt));
        }
    } else {
        const uint32_t w = static_cast<uint32_t>(v);
        switch (type) {
        case 0: return static_cast<uint32_t>(w << amt);
        case 1: return w >> amt;
        case 2: return static_cast<uint32_t>(static_cast<int32_t>(w) >> amt);
        default: return std::rotr(w, static_cast<int>(amt));
        }
    }
}

inline uint64_t extend_op(uint64_t v, unsigned option, unsigned shift) {
    switch (option) {
    case 0: v &= 0xFF; break;
    case 1: v &= 0xFFFF; break;
    case 2: v &= 0xFFFFFFFFull; break;
    case 3: break;
    case 4: v = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(v))); break;
    case 5: v = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(v))); break;
    case 6: v = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(v))); break;
    default: break;
    }
    return v << shift;
}

// ---------------------------------------------------------------------------
// Branches

// Taken branch. i.d: 1 = polling-loop candidate, 2 = idle loop (nothing but an interrupt ends it)
inline bool branch_to(Cpu& c, const Insn& i, uint64_t target) {
    if (A64_UNLIKELY(i.d)) {
        if (i.d == 2) {
            c.pc = target;
            c.idle = true;
            c.stop = true;
            return false;
        }
        // a loop that changes no register is waiting for another core (or a device / the clock)
        uint64_t h = c.nzcv;
        for (int r = 0; r < 31; ++r) h = (h ^ c.x[r]) * 0x100000001B3ull;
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
    c.pc = target;
    return false;
}

bool op_b(Cpu& c, const Insn& i) { return branch_to(c, i, c.pc + i.imm); }
bool op_bl(Cpu& c, const Insn& i) {
    c.x[30] = c.pc + 4;
    c.pc += i.imm;
    return false;
}
bool op_bcond(Cpu& c, const Insn& i) { return cond_holds(c, i.a) ? branch_to(c, i, c.pc + i.imm) : true; }
template <bool SF, bool NZ>
bool op_cbz(Cpu& c, const Insn& i) {
    const bool zero = trunc<SF>(c.x[i.rd]) == 0;
    return zero != NZ ? branch_to(c, i, c.pc + i.imm) : true;
}
template <bool NZ>
bool op_tbz(Cpu& c, const Insn& i) {
    const bool set = (c.x[i.rd] >> i.a) & 1;
    return set == NZ ? branch_to(c, i, c.pc + i.imm) : true;
}
bool op_br(Cpu& c, const Insn& i) {
    c.pc = c.x[i.rn];
    return false;
}
bool op_blr(Cpu& c, const Insn& i) {
    const uint64_t t = c.x[i.rn];
    c.x[30] = c.pc + 4;
    c.pc = t;
    return false;
}

// ---------------------------------------------------------------------------
// Data processing: immediate

bool op_adr(Cpu& c, const Insn& i) {
    c.x[i.rd] = c.pc + i.imm;
    return true;
}
bool op_adrp(Cpu& c, const Insn& i) {
    c.x[i.rd] = (c.pc & PAGE_MASK) + i.imm;
    return true;
}
template <bool SF, bool SUB, bool S>
bool op_addsub_imm(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn];
    if constexpr (S) {
        c.x[i.rd] = SUB ? add_flags<SF>(c, a, trunc<SF>(~i.imm), 1) : add_flags<SF>(c, a, i.imm, 0);
    } else {
        c.x[i.rd] = trunc<SF>(SUB ? a - i.imm : a + i.imm);
    }
    return true;
}
bool op_movi(Cpu& c, const Insn& i) {
    c.x[i.rd] = i.imm;
    return true;
}
template <bool SF>
bool op_movk(Cpu& c, const Insn& i) {
    c.x[i.rd] = trunc<SF>((c.x[i.rd] & ~(0xFFFFull << i.a)) | i.imm);
    return true;
}
template <bool SF, unsigned OPC>
bool op_logic_imm(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn];
    uint64_t r;
    if constexpr (OPC == 0 || OPC == 3) r = a & i.imm;
    else if constexpr (OPC == 1) r = a | i.imm;
    else r = a ^ i.imm;
    r = trunc<SF>(r);
    if constexpr (OPC == 3) logic_flags<SF>(c, r);
    c.x[i.rd] = r;
    return true;
}
// bitfield: a = rotate, b = imms, imm = wmask, imm2 = tmask
template <bool SF>
bool op_ubfm(Cpu& c, const Insn& i) {
    c.x[i.rd] = shift_op<SF>(c.x[i.rn], 3, i.a) & i.imm;   // imm = wmask & tmask
    return true;
}
template <bool SF>
bool op_sbfm(Cpu& c, const Insn& i) {
    const uint64_t src = c.x[i.rn];
    const uint64_t bot = shift_op<SF>(src, 3, i.a) & i.imm;
    const uint64_t top = ((src >> i.b) & 1) ? ~0ull : 0;
    c.x[i.rd] = trunc<SF>((top & ~i.imm2) | (bot & i.imm2));
    return true;
}
template <bool SF>
bool op_bfm(Cpu& c, const Insn& i) {
    const uint64_t dst = c.x[i.rd];
    const uint64_t bot = (dst & ~i.imm) | (shift_op<SF>(c.x[i.rn], 3, i.a) & i.imm);
    c.x[i.rd] = trunc<SF>((dst & ~i.imm2) | (bot & i.imm2));
    return true;
}
// fast forms of UBFM / SBFM
template <bool SF>
bool op_lsl_imm(Cpu& c, const Insn& i) {
    c.x[i.rd] = trunc<SF>(c.x[i.rn] << i.a);
    return true;
}
template <bool SF>
bool op_lsr_imm(Cpu& c, const Insn& i) {
    c.x[i.rd] = trunc<SF>(c.x[i.rn]) >> i.a;
    return true;
}
template <bool SF>
bool op_asr_imm(Cpu& c, const Insn& i) {
    if constexpr (SF) c.x[i.rd] = static_cast<uint64_t>(static_cast<int64_t>(c.x[i.rn]) >> i.a);
    else c.x[i.rd] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<uint32_t>(c.x[i.rn])) >> i.a);
    return true;
}
template <bool SF>
bool op_extr(Cpu& c, const Insn& i) {
    const uint64_t hi = c.x[i.rn], lo = c.x[i.rm];
    if constexpr (SF) c.x[i.rd] = i.a ? (lo >> i.a) | (hi << (64 - i.a)) : lo;
    else {
        const uint64_t cat = (static_cast<uint64_t>(static_cast<uint32_t>(hi)) << 32) | static_cast<uint32_t>(lo);
        c.x[i.rd] = static_cast<uint32_t>(cat >> i.a);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Data processing: register

bool op_mov_reg(Cpu& c, const Insn& i) {
    c.x[i.rd] = c.x[i.rm];
    return true;
}
bool op_mov_reg32(Cpu& c, const Insn& i) {
    c.x[i.rd] = static_cast<uint32_t>(c.x[i.rm]);
    return true;
}
// logical (shifted register): a = shift type, b = amount
template <bool SF, unsigned OPC, bool N>
bool op_logic_reg(Cpu& c, const Insn& i) {
    uint64_t b = shift_op<SF>(c.x[i.rm], i.a, i.b);
    if constexpr (N) b = ~b;
    const uint64_t a = c.x[i.rn];
    uint64_t r;
    if constexpr (OPC == 0 || OPC == 3) r = a & b;
    else if constexpr (OPC == 1) r = a | b;
    else r = a ^ b;
    r = trunc<SF>(r);
    if constexpr (OPC == 3) logic_flags<SF>(c, r);
    c.x[i.rd] = r;
    return true;
}
template <bool SF, bool SUB, bool S>
bool op_addsub_sreg(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn], b = shift_op<SF>(c.x[i.rm], i.a, i.b);
    if constexpr (S) c.x[i.rd] = SUB ? add_flags<SF>(c, a, trunc<SF>(~b), 1) : add_flags<SF>(c, a, b, 0);
    else c.x[i.rd] = trunc<SF>(SUB ? a - b : a + b);
    return true;
}
template <bool SF, bool SUB, bool S>
bool op_addsub_ext(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn], b = trunc<SF>(extend_op(c.x[i.rm], i.a, i.b));
    if constexpr (S) c.x[i.rd] = SUB ? add_flags<SF>(c, a, trunc<SF>(~b), 1) : add_flags<SF>(c, a, b, 0);
    else c.x[i.rd] = trunc<SF>(SUB ? a - b : a + b);
    return true;
}
template <bool SF, bool SUB, bool S>
bool op_adc(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn], b = SUB ? trunc<SF>(~c.x[i.rm]) : c.x[i.rm];
    const uint64_t cy = (c.nzcv >> 29) & 1;
    if constexpr (S) c.x[i.rd] = add_flags<SF>(c, a, b, cy);
    else c.x[i.rd] = trunc<SF>(a + b + cy);
    return true;
}
// conditional compare: a = cond, b = nzcv if false; IMM: imm = operand
template <bool SF, bool SUB, bool IMM>
bool op_ccmp(Cpu& c, const Insn& i) {
    if (cond_holds(c, i.a)) {
        const uint64_t b = IMM ? i.imm : c.x[i.rm];
        if (SUB) add_flags<SF>(c, c.x[i.rn], trunc<SF>(~b), 1);
        else add_flags<SF>(c, c.x[i.rn], trunc<SF>(b), 0);
    } else {
        c.nzcv = static_cast<uint32_t>(i.b) << 28;
    }
    return true;
}
// conditional select: OP 0 CSEL, 1 CSINC, 2 CSINV, 3 CSNEG
template <bool SF, unsigned OP>
bool op_csel(Cpu& c, const Insn& i) {
    if (cond_holds(c, i.a)) {
        c.x[i.rd] = trunc<SF>(c.x[i.rn]);
    } else {
        const uint64_t b = c.x[i.rm];
        uint64_t r;
        if constexpr (OP == 0) r = b;
        else if constexpr (OP == 1) r = b + 1;
        else if constexpr (OP == 2) r = ~b;
        else r = 0 - b;
        c.x[i.rd] = trunc<SF>(r);
    }
    return true;
}
template <bool SF, bool SUB>
bool op_madd(Cpu& c, const Insn& i) {
    const uint64_t p = c.x[i.rn] * c.x[i.rm];
    c.x[i.rd] = trunc<SF>(SUB ? c.x[i.ra] - p : c.x[i.ra] + p);
    return true;
}
template <bool SIGNED, bool SUB>
bool op_maddl(Cpu& c, const Insn& i) {
    uint64_t p;
    if constexpr (SIGNED)
        p = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(c.x[i.rn])) * static_cast<int32_t>(c.x[i.rm]));
    else p = static_cast<uint64_t>(static_cast<uint32_t>(c.x[i.rn])) * static_cast<uint32_t>(c.x[i.rm]);
    c.x[i.rd] = SUB ? c.x[i.ra] - p : c.x[i.ra] + p;
    return true;
}
template <bool SIGNED>
bool op_mulh(Cpu& c, const Insn& i) {
    if constexpr (SIGNED)
        c.x[i.rd] = static_cast<uint64_t>((static_cast<s128>(static_cast<int64_t>(c.x[i.rn])) * static_cast<int64_t>(c.x[i.rm])) >> 64);
    else c.x[i.rd] = static_cast<uint64_t>((static_cast<u128>(c.x[i.rn]) * c.x[i.rm]) >> 64);
    return true;
}
template <bool SF>
bool op_udiv(Cpu& c, const Insn& i) {
    const uint64_t a = trunc<SF>(c.x[i.rn]), b = trunc<SF>(c.x[i.rm]);
    c.x[i.rd] = b ? a / b : 0;
    return true;
}
template <bool SF>
bool op_sdiv(Cpu& c, const Insn& i) {
    if constexpr (SF) {
        const int64_t a = static_cast<int64_t>(c.x[i.rn]), b = static_cast<int64_t>(c.x[i.rm]);
        c.x[i.rd] = b == 0 ? 0 : (b == -1 ? 0 - static_cast<uint64_t>(a) : static_cast<uint64_t>(a / b));
    } else {
        const int32_t a = static_cast<int32_t>(c.x[i.rn]), b = static_cast<int32_t>(c.x[i.rm]);
        c.x[i.rd] = b == 0 ? 0 : (b == -1 ? static_cast<uint32_t>(0 - static_cast<uint32_t>(a)) : static_cast<uint32_t>(a / b));
    }
    return true;
}
// variable shifts: a = type
template <bool SF>
bool op_shiftv(Cpu& c, const Insn& i) {
    c.x[i.rd] = shift_op<SF>(c.x[i.rn], i.a, static_cast<unsigned>(c.x[i.rm] & (SF ? 63 : 31)));
    return true;
}
template <bool SF>
bool op_rbit(Cpu& c, const Insn& i) {
    uint64_t v = c.x[i.rn], r = 0;
    for (int k = 0; k < 64; ++k) r |= ((v >> k) & 1) << (63 - k);
    c.x[i.rd] = SF ? r : (r >> 32);
    return true;
}
template <bool SF>
bool op_rev16(Cpu& c, const Insn& i) {
    const uint64_t v = c.x[i.rn];
    c.x[i.rd] = trunc<SF>(((v & 0x00FF00FF00FF00FFull) << 8) | ((v >> 8) & 0x00FF00FF00FF00FFull));
    return true;
}
bool op_rev32(Cpu& c, const Insn& i) {
    const uint64_t v = c.x[i.rn];
    c.x[i.rd] = static_cast<uint64_t>(__builtin_bswap32(static_cast<uint32_t>(v >> 32))) << 32 | __builtin_bswap32(static_cast<uint32_t>(v));
    return true;
}
template <bool SF>
bool op_rev(Cpu& c, const Insn& i) {
    if constexpr (SF) c.x[i.rd] = __builtin_bswap64(c.x[i.rn]);
    else c.x[i.rd] = __builtin_bswap32(static_cast<uint32_t>(c.x[i.rn]));
    return true;
}
template <bool SF>
bool op_clz(Cpu& c, const Insn& i) {
    if constexpr (SF) c.x[i.rd] = static_cast<uint64_t>(std::countl_zero(c.x[i.rn]));
    else c.x[i.rd] = static_cast<uint64_t>(std::countl_zero(static_cast<uint32_t>(c.x[i.rn])));
    return true;
}
template <bool SF>
bool op_cls(Cpu& c, const Insn& i) {
    if constexpr (SF) {
        const uint64_t v = c.x[i.rn];
        c.x[i.rd] = static_cast<uint64_t>(std::countl_zero((v ^ (v << 1)) | 1));
    } else {
        const uint32_t v = static_cast<uint32_t>(c.x[i.rn]);
        c.x[i.rd] = static_cast<uint64_t>(std::countl_zero(static_cast<uint32_t>(v ^ (v << 1)) | 1u));
    }
    return true;
}
// CRC32 / CRC32C: a = bytes (1, 2, 4, 8), b = 1 for the Castagnoli polynomial
bool op_crc32(Cpu& c, const Insn& i) {
    const uint32_t poly = i.b ? 0x82F63B78u : 0xEDB88320u;
    uint32_t crc = static_cast<uint32_t>(c.x[i.rn]);
    uint64_t data = c.x[i.rm];
    for (unsigned k = 0; k < i.a * 8u; ++k) {
        const uint32_t bitv = (crc ^ static_cast<uint32_t>(data >> k)) & 1;
        crc = (crc >> 1) ^ (bitv ? poly : 0);
    }
    c.x[i.rd] = crc;
    return true;
}

// ---------------------------------------------------------------------------
// Loads and stores

enum : int { M_OFF = 0, M_PRE = 1, M_POST = 2, M_REG = 3, M_LIT = 4 };

template <int MODE>
inline uint64_t ea(const Cpu& c, const Insn& i) {
    if constexpr (MODE == M_OFF || MODE == M_PRE) return c.x[i.rn] + i.imm;
    else if constexpr (MODE == M_POST) return c.x[i.rn];
    else if constexpr (MODE == M_REG) return c.x[i.rn] + extend_op(c.x[i.rm], i.a, i.b);
    else return c.pc + i.imm;
}
template <int MODE>
inline void writeback(Cpu& c, const Insn& i, uint64_t addr) {
    if constexpr (MODE == M_PRE) c.x[i.rn] = addr;
    else if constexpr (MODE == M_POST) c.x[i.rn] = addr + i.imm;
}
// EXT: 0 zero-extend, 1 sign-extend to 64 bits, 2 sign-extend to 32 bits
template <typename T, int EXT>
inline uint64_t extend_load(T v) {
    if constexpr (EXT == 0) return v;
    else if constexpr (EXT == 1) return static_cast<uint64_t>(static_cast<int64_t>(static_cast<std::make_signed_t<T>>(v)));
    else return static_cast<uint32_t>(static_cast<int32_t>(static_cast<std::make_signed_t<T>>(v)));
}

template <typename T, int EXT, int MODE>
bool op_ld(Cpu& c, const Insn& i) {
    const uint64_t a = ea<MODE>(c, i);
    const uint64_t v = extend_load<T, EXT>(mem_rd<T>(c, a));
    writeback<MODE>(c, i, a);
    c.x[i.rd] = v;
    return true;
}
template <typename T, int MODE>
bool op_st(Cpu& c, const Insn& i) {
    const uint64_t a = ea<MODE>(c, i);
    mem_wr<T>(c, a, static_cast<T>(c.x[i.rd]));
    writeback<MODE>(c, i, a);
    return true;
}
// unprivileged
template <typename T, int EXT>
bool op_ldt(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn] + i.imm;
    const T v = c.el == 1 ? mem_rd_user<T>(c, a) : mem_rd<T>(c, a);
    c.x[i.rd] = extend_load<T, EXT>(v);
    return true;
}
template <typename T>
bool op_stt(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn] + i.imm;
    if (c.el == 1) mem_wr_user<T>(c, a, static_cast<T>(c.x[i.rd]));
    else mem_wr<T>(c, a, static_cast<T>(c.x[i.rd]));
    return true;
}
// pairs: rd = Rt, ra = Rt2
template <typename T, int EXT, int MODE>
bool op_ldp(Cpu& c, const Insn& i) {
    const uint64_t a = MODE == M_POST ? c.x[i.rn] : c.x[i.rn] + i.imm;
    const uint64_t v1 = extend_load<T, EXT>(mem_rd<T>(c, a));
    const uint64_t v2 = extend_load<T, EXT>(mem_rd<T>(c, a + sizeof(T)));
    writeback<MODE>(c, i, a);
    c.x[i.rd] = v1;
    c.x[i.ra] = v2;
    return true;
}
template <typename T, int MODE>
bool op_stp(Cpu& c, const Insn& i) {
    const uint64_t a = MODE == M_POST ? c.x[i.rn] : c.x[i.rn] + i.imm;
    const T v1 = static_cast<T>(c.x[i.rd]), v2 = static_cast<T>(c.x[i.ra]);
    mem_wr<T>(c, a, v1);
    mem_wr<T>(c, a + sizeof(T), v2);
    writeback<MODE>(c, i, a);
    return true;
}

// FP / SIMD registers: SZ bytes (1, 2, 4, 8, 16)
template <int SZ>
inline void load_vreg(Cpu& c, unsigned r, uint64_t a) {
    uint64_t lo = 0, hi = 0;
    if constexpr (SZ == 16) {
        lo = mem_rd<uint64_t>(c, a);
        hi = mem_rd<uint64_t>(c, a + 8);
    } else if constexpr (SZ == 8) lo = mem_rd<uint64_t>(c, a);
    else if constexpr (SZ == 4) lo = mem_rd<uint32_t>(c, a);
    else if constexpr (SZ == 2) lo = mem_rd<uint16_t>(c, a);
    else lo = mem_rd<uint8_t>(c, a);
    c.v[r][0] = lo;
    c.v[r][1] = hi;
}
template <int SZ>
inline void store_vreg(Cpu& c, unsigned r, uint64_t a) {
    if constexpr (SZ == 16) {
        mem_wr<uint64_t>(c, a, c.v[r][0]);
        mem_wr<uint64_t>(c, a + 8, c.v[r][1]);
    } else if constexpr (SZ == 8) mem_wr<uint64_t>(c, a, c.v[r][0]);
    else if constexpr (SZ == 4) mem_wr<uint32_t>(c, a, static_cast<uint32_t>(c.v[r][0]));
    else if constexpr (SZ == 2) mem_wr<uint16_t>(c, a, static_cast<uint16_t>(c.v[r][0]));
    else mem_wr<uint8_t>(c, a, static_cast<uint8_t>(c.v[r][0]));
}
template <int SZ, int MODE>
bool op_ldv(Cpu& c, const Insn& i) {
    if (!c.fp_enabled) return fp_trap(c);
    const uint64_t a = ea<MODE>(c, i);
    load_vreg<SZ>(c, i.rd, a);
    writeback<MODE>(c, i, a);
    return true;
}
template <int SZ, int MODE>
bool op_stv(Cpu& c, const Insn& i) {
    if (!c.fp_enabled) return fp_trap(c);
    const uint64_t a = ea<MODE>(c, i);
    store_vreg<SZ>(c, i.rd, a);
    writeback<MODE>(c, i, a);
    return true;
}
template <int SZ, int MODE>
bool op_ldpv(Cpu& c, const Insn& i) {
    if (!c.fp_enabled) return fp_trap(c);
    const uint64_t a = MODE == M_POST ? c.x[i.rn] : c.x[i.rn] + i.imm;
    uint64_t save[2] = {c.v[i.rd][0], c.v[i.rd][1]};
    load_vreg<SZ>(c, i.rd, a);
    try {
        load_vreg<SZ>(c, i.ra, a + SZ);
    } catch (...) {
        c.v[i.rd][0] = save[0];
        c.v[i.rd][1] = save[1];
        throw;
    }
    writeback<MODE>(c, i, a);
    return true;
}
template <int SZ, int MODE>
bool op_stpv(Cpu& c, const Insn& i) {
    if (!c.fp_enabled) return fp_trap(c);
    const uint64_t a = MODE == M_POST ? c.x[i.rn] : c.x[i.rn] + i.imm;
    store_vreg<SZ>(c, i.rd, a);
    store_vreg<SZ>(c, i.ra, a + SZ);
    writeback<MODE>(c, i, a);
    return true;
}

// exclusives: rd = Rt, ra = Rt2, rm = Rs (status)
template <typename T>
bool op_ldxr(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn];
    const T v = mem_rd<T>(c, a);
    c.excl_addr = a;
    c.excl_val = v;
    c.excl_size = sizeof(T);
    c.x[i.rd] = v;
    return true;
}
template <typename T>
bool op_stxr(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn];
    uint64_t status = 1;
    if (c.excl_size == sizeof(T) && c.excl_addr == a) {
        if (mem_rd<T>(c, a) == static_cast<T>(c.excl_val)) {
            mem_wr<T>(c, a, static_cast<T>(c.x[i.rd]));
            status = 0;
        }
    }
    c.excl_size = 0;
    c.x[i.rm] = status;
    return true;
}
template <typename T>
bool op_ldxp(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn];
    const T v1 = mem_rd<T>(c, a), v2 = mem_rd<T>(c, a + sizeof(T));
    c.excl_addr = a;
    c.excl_val = v1;
    c.excl_val2 = v2;
    c.excl_size = 2 * sizeof(T);
    c.x[i.rd] = v1;
    c.x[i.ra] = v2;
    return true;
}
template <typename T>
bool op_stxp(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn];
    uint64_t status = 1;
    if (c.excl_size == 2 * sizeof(T) && c.excl_addr == a) {
        if (mem_rd<T>(c, a) == static_cast<T>(c.excl_val) && mem_rd<T>(c, a + sizeof(T)) == static_cast<T>(c.excl_val2)) {
            mem_wr<T>(c, a, static_cast<T>(c.x[i.rd]));
            mem_wr<T>(c, a + sizeof(T), static_cast<T>(c.x[i.ra]));
            status = 0;
        }
    }
    c.excl_size = 0;
    c.x[i.rm] = status;
    return true;
}
template <typename T>
bool op_ldar(Cpu& c, const Insn& i) {
    c.x[i.rd] = mem_rd<T>(c, c.x[i.rn]);
    return true;
}
template <typename T>
bool op_stlr(Cpu& c, const Insn& i) {
    mem_wr<T>(c, c.x[i.rn], static_cast<T>(c.x[i.rd]));
    return true;
}
// CAS: rm = Rs (compare value, receives the old value), rd = Rt (new value)
template <typename T>
bool op_cas(Cpu& c, const Insn& i) {
    const uint64_t a = c.x[i.rn];
    const T old = mem_rd<T>(c, a);
    if (old == static_cast<T>(c.x[i.rm])) mem_wr<T>(c, a, static_cast<T>(c.x[i.rd]));
    if (i.rm != ZR) c.x[i.rm] = old;
    return true;
}
// LSE atomics: a = op (0 ADD, 1 CLR, 2 EOR, 3 SET, 4 SMAX, 5 SMIN, 6 UMAX, 7 UMIN, 8 SWP); rm = Rs, rd = Rt (old value)
template <typename T>
bool op_atomic(Cpu& c, const Insn& i) {
    using S = std::make_signed_t<T>;
    const uint64_t a = c.x[i.rn];
    const T old = mem_rd<T>(c, a), s = static_cast<T>(c.x[i.rm]);
    T r;
    switch (i.a) {
    case 0: r = static_cast<T>(old + s); break;
    case 1: r = static_cast<T>(old & ~s); break;
    case 2: r = static_cast<T>(old ^ s); break;
    case 3: r = static_cast<T>(old | s); break;
    case 4: r = static_cast<S>(old) > static_cast<S>(s) ? old : s; break;
    case 5: r = static_cast<S>(old) < static_cast<S>(s) ? old : s; break;
    case 6: r = old > s ? old : s; break;
    case 7: r = old < s ? old : s; break;
    default: r = s; break;
    }
    mem_wr<T>(c, a, r);
    c.x[i.rd] = old;
    return true;
}

bool op_nop(Cpu&, const Insn&) { return true; }

// ---------------------------------------------------------------------------
// Exceptions and system instructions

bool op_svc(Cpu& c, const Insn& i) {
    ++c.m->stat_svcs;
    return exception_at(c, EC_SVC, static_cast<uint32_t>(i.imm), c.pc + 4);
}
bool op_brk(Cpu& c, const Insn& i) { return exception_at(c, EC_BRK, static_cast<uint32_t>(i.imm), c.pc); }
// SMC / HVC: PSCI firmware calls, as QEMU's -M virt provides them
bool op_smc(Cpu& c, const Insn& i) {
    if (c.el == 0) return op_undef(c, i);
    if (!c.m->psci_call(c)) c.x[0] = ~0ull;   // SMCCC: unknown function
    if (c.stop) {
        c.pc += 4;
        return false;
    }
    return true;
}
bool op_wfi(Cpu& c, const Insn&) {
    c.pc += 4;
    if (!c.irq_line) c.halted = true;
    c.stop = true;
    return false;
}
bool op_wfe(Cpu& c, const Insn&) {
    if (c.event) {
        c.event = false;
        return true;
    }
    c.pc += 4;
    c.m->yield(c);
    return false;
}
bool op_sev(Cpu& c, const Insn&) {
    for (uint32_t k = 0; k < c.m->num_cpus(); ++k) c.m->cpu(k).event = true;
    return true;
}
bool op_sevl(Cpu& c, const Insn&) {
    c.event = true;
    return true;
}
bool op_yield(Cpu& c, const Insn&) {
    // a spin-wait hint: after many in a row at the same place, let the other cores run
    if (c.spin_pc == c.pc) {
        if (++c.spin_iters >= 64) {
            c.spin_iters = 0;
            c.pc += 4;
            c.m->yield(c);
            return false;
        }
    } else {
        c.spin_pc = c.pc;
        c.spin_iters = 0;
    }
    return true;
}
bool op_clrex(Cpu& c, const Insn&) {
    c.excl_size = 0;
    return true;
}
// MSR (immediate): a = field (0 SPSel, 1 DAIFSet, 2 DAIFClr), b = CRm
bool op_msr_pstate(Cpu& c, const Insn& i) {
    switch (i.a) {
    case 0:
        if (c.el == 0) return op_undef(c, i);
        c.set_mode(c.el, i.b & 1);
        break;
    case 1:
    case 2:
        if (c.el == 0 && !(c.sctlr & (1u << 9))) return op_undef(c, i);   // SCTLR_EL1.UMA
        if (i.a == 1) c.daif |= (i.b & 0xFu) << 6;
        else c.daif &= ~((i.b & 0xFu) << 6);
        break;
    default:
        return true;   // PAN / UAO and friends: not implemented, ignored
    }
    c.pc += 4;
    c.stop = true;
    return false;
}

// EL0 access to a system register (key): allowed?
bool el0_sysreg_ok(const Cpu& c, uint32_t key, bool write) {
    switch (key) {
    case sysreg_key(3, 3, 4, 2, 0):   // NZCV
    case sysreg_key(3, 3, 4, 4, 0):   // FPCR
    case sysreg_key(3, 3, 4, 4, 1):   // FPSR
    case sysreg_key(3, 3, 13, 0, 2):  // TPIDR_EL0
        return true;
    case sysreg_key(3, 3, 13, 0, 3):  // TPIDRRO_EL0
        return !write;
    case sysreg_key(3, 3, 4, 2, 1):   // DAIF
        return c.sctlr & (1u << 9);
    case sysreg_key(3, 3, 0, 0, 1):   // CTR_EL0
        return !write && (c.sctlr & (1u << 15));
    case sysreg_key(3, 3, 0, 0, 7):   // DCZID_EL0
        return !write;
    case sysreg_key(3, 3, 14, 0, 0):  // CNTFRQ_EL0
        return !write && (c.cntkctl & 3);
    case sysreg_key(3, 3, 14, 0, 1):  // CNTPCT_EL0
        return !write && (c.cntkctl & 1);
    case sysreg_key(3, 3, 14, 0, 2):  // CNTVCT_EL0
        return !write && (c.cntkctl & 2);
    case sysreg_key(3, 3, 14, 2, 0): case sysreg_key(3, 3, 14, 2, 1): case sysreg_key(3, 3, 14, 2, 2):
        return c.cntkctl & (1u << 9);   // EL0PTEN
    case sysreg_key(3, 3, 14, 3, 0): case sysreg_key(3, 3, 14, 3, 1): case sysreg_key(3, 3, 14, 3, 2):
        return c.cntkctl & (1u << 8);   // EL0VTEN
    default:
        if ((key >> 11) == ((3u << 3) | 3u) && ((key >> 7) & 0xF) == 9) return c.pmuserenr & 1;   // PMU
        return false;
    }
}

bool op_mrs(Cpu& c, const Insn& i) {
    const uint32_t key = static_cast<uint32_t>(i.imm);
    if (c.el == 0 && !el0_sysreg_ok(c, key, false)) return op_undef(c, i);
    c.x[i.rd] = sysreg_read(c, key);
    return true;
}
bool op_msr(Cpu& c, const Insn& i) {
    const uint32_t key = static_cast<uint32_t>(i.imm);
    if (c.el == 0 && !el0_sysreg_ok(c, key, true)) return op_undef(c, i);
    sysreg_write(c, key, c.x[i.rd]);
    if (c.stop) {
        c.pc += 4;
        return false;
    }
    return true;
}

// SYS: DC / IC / AT / TLBI. a: 1 = DC ZVA, 2 = AT, 3 = TLBI (this core), 4 = TLBI (all cores), 5 = EL1-only no-op
bool op_sys(Cpu& c, const Insn& i) {
    switch (i.a) {
    case 1: {
        if (c.el == 0 && !(c.sctlr & (1u << 14))) return op_undef(c, i);   // SCTLR_EL1.DZE
        const uint64_t a = c.x[i.rd] & ~63ull;
        for (int k = 0; k < 8; ++k) mem_wr<uint64_t>(c, a + 8 * k, 0);
        return true;
    }
    case 2:
        if (c.el == 0) return op_undef(c, i);
        c.par = translate_for_at(c, c.x[i.rd], i.b & 1, (i.b & 2) ? 0 : 1);
        return true;
    case 3:
    case 4:
        if (c.el == 0) return op_undef(c, i);
        ++c.m->stat_tlb_flushes;
        if (i.a == 4) c.m->flush_all_tlbs();
        else c.flush_tlb();
        c.pc += 4;
        c.stop = true;
        return false;
    case 5:
        if (c.el == 0) return op_undef(c, i);
        return true;
    default:
        return true;   // cache maintenance by VA allowed at EL0 (SCTLR_EL1.UCI is assumed set)
    }
}

// ---------------------------------------------------------------------------
// Decoding

void decode_dp_imm(Insn& d, uint32_t raw) {
    const bool sf = bit(raw, 31);
    const uint32_t rd = bits(raw, 4, 0), rn = bits(raw, 9, 5);
    switch (bits(raw, 25, 23)) {
    case 0:
    case 1: {   // ADR / ADRP
        const uint64_t imm = static_cast<uint64_t>(sext((bits(raw, 23, 5) << 2) | bits(raw, 30, 29), 21));
        d.rd = wz(rd);
        if (bit(raw, 31)) {
            d.fn = op_adrp;
            d.imm = imm << 12;
        } else {
            d.fn = op_adr;
            d.imm = imm;
        }
        return;
    }
    case 2: {   // add / subtract (immediate)
        const bool sub = bit(raw, 30), s = bit(raw, 29);
        d.imm = static_cast<uint64_t>(bits(raw, 21, 10)) << (bit(raw, 22) ? 12 : 0);
        d.rn = rsp(rn);
        d.rd = s ? wz(rd) : rsp(rd);
        static const Handler h[2][2][2] = {
            {{op_addsub_imm<false, false, false>, op_addsub_imm<false, false, true>},
             {op_addsub_imm<false, true, false>, op_addsub_imm<false, true, true>}},
            {{op_addsub_imm<true, false, false>, op_addsub_imm<true, false, true>},
             {op_addsub_imm<true, true, false>, op_addsub_imm<true, true, true>}}};
        d.fn = h[sf][sub][s];
        // MOV (to/from SP) needs no special form: it is ADD #0
        return;
    }
    case 4: {   // logical (immediate)
        const uint32_t opc = bits(raw, 30, 29), n = bit(raw, 22);
        if (!sf && n) return;
        uint64_t wmask = 0, tmask = 0;
        if (!decode_bit_masks(n, bits(raw, 15, 10), bits(raw, 21, 16), true, sf ? 64 : 32, wmask, tmask)) return;
        d.imm = wmask;
        d.rn = rz(rn);
        d.rd = opc == 3 ? wz(rd) : rsp(rd);
        if (opc == 1 && rn == 31) {   // MOV (bitmask immediate)
            d.fn = op_movi;
            return;
        }
        static const Handler h[2][4] = {{op_logic_imm<false, 0>, op_logic_imm<false, 1>, op_logic_imm<false, 2>, op_logic_imm<false, 3>},
                                        {op_logic_imm<true, 0>, op_logic_imm<true, 1>, op_logic_imm<true, 2>, op_logic_imm<true, 3>}};
        d.fn = h[sf][opc];
        return;
    }
    case 5: {   // move wide
        const uint32_t opc = bits(raw, 30, 29), hw = bits(raw, 22, 21);
        if (opc == 1 || (!sf && hw >= 2)) return;
        const uint64_t imm = static_cast<uint64_t>(bits(raw, 20, 5)) << (16 * hw);
        d.rd = wz(rd);
        if (opc == 0) {
            d.fn = op_movi;
            d.imm = sf ? ~imm : static_cast<uint32_t>(~imm);
        } else if (opc == 2) {
            d.fn = op_movi;
            d.imm = imm;
        } else {
            d.fn = sf ? op_movk<true> : op_movk<false>;
            d.imm = imm;
            d.a = static_cast<uint8_t>(16 * hw);
        }
        return;
    }
    case 6: {   // bitfield
        const uint32_t opc = bits(raw, 30, 29), n = bit(raw, 22);
        const uint32_t immr = bits(raw, 21, 16), imms = bits(raw, 15, 10);
        if (opc == 3 || n != static_cast<uint32_t>(sf)) return;
        if (!sf && (immr >= 32 || imms >= 32)) return;
        uint64_t wmask = 0, tmask = 0;
        if (!decode_bit_masks(n, imms, immr, false, sf ? 64 : 32, wmask, tmask)) return;
        d.rn = rz(rn);
        d.rd = wz(rd);
        d.a = static_cast<uint8_t>(immr);
        d.b = static_cast<uint8_t>(imms);
        const unsigned width = sf ? 64 : 32;
        if (opc == 2) {   // UBFM
            if (imms + 1 == immr) {   // LSL #(width - immr)
                d.fn = sf ? op_lsl_imm<true> : op_lsl_imm<false>;
                d.a = static_cast<uint8_t>(width - 1 - imms);
                return;
            }
            if (imms == width - 1) {   // LSR #immr
                d.fn = sf ? op_lsr_imm<true> : op_lsr_imm<false>;
                return;
            }
            d.fn = sf ? op_ubfm<true> : op_ubfm<false>;
            d.imm = wmask & tmask;
            return;
        }
        if (opc == 0) {   // SBFM
            if (imms == width - 1) {   // ASR #immr
                d.fn = sf ? op_asr_imm<true> : op_asr_imm<false>;
                return;
            }
            d.fn = sf ? op_sbfm<true> : op_sbfm<false>;
            d.imm = wmask;
            d.imm2 = tmask;
            return;
        }
        d.fn = sf ? op_bfm<true> : op_bfm<false>;   // BFM
        d.imm = wmask;
        d.imm2 = tmask;
        return;
    }
    case 7: {   // extract
        if (bits(raw, 30, 29) != 0 || bit(raw, 21) || bit(raw, 22) != static_cast<uint32_t>(sf)) return;
        const uint32_t imms = bits(raw, 15, 10);
        if (!sf && imms >= 32) return;
        d.rn = rz(rn);
        d.rm = rz(bits(raw, 20, 16));
        d.rd = wz(rd);
        d.a = static_cast<uint8_t>(imms);
        if (d.rn == d.rm) {   // ROR (immediate)
            d.fn = sf ? op_extr<true> : op_extr<false>;
            return;
        }
        d.fn = sf ? op_extr<true> : op_extr<false>;
        return;
    }
    default:
        return;
    }
}

void decode_branch_sys(Insn& d, uint32_t raw) {
    // unconditional branch (immediate)
    if (bits(raw, 30, 26) == 0x05) {
        d.imm = static_cast<uint64_t>(sext(bits(raw, 25, 0), 26) * 4);
        d.fn = bit(raw, 31) ? op_bl : op_b;
        return;
    }
    // compare and branch
    if (bits(raw, 30, 25) == 0x1A) {
        const bool sf = bit(raw, 31), nz = bit(raw, 24);
        d.imm = static_cast<uint64_t>(sext(bits(raw, 23, 5), 19) * 4);
        d.rd = rz(bits(raw, 4, 0));
        static const Handler h[2][2] = {{op_cbz<false, false>, op_cbz<false, true>}, {op_cbz<true, false>, op_cbz<true, true>}};
        d.fn = h[sf][nz];
        return;
    }
    // test and branch
    if (bits(raw, 30, 25) == 0x1B) {
        d.imm = static_cast<uint64_t>(sext(bits(raw, 18, 5), 14) * 4);
        d.rd = rz(bits(raw, 4, 0));
        d.a = static_cast<uint8_t>((bit(raw, 31) << 5) | bits(raw, 23, 19));
        d.fn = bit(raw, 24) ? op_tbz<true> : op_tbz<false>;
        return;
    }
    // conditional branch
    if (bits(raw, 31, 24) == 0x54) {
        if (bit(raw, 4)) return;
        d.imm = static_cast<uint64_t>(sext(bits(raw, 23, 5), 19) * 4);
        d.a = static_cast<uint8_t>(bits(raw, 3, 0));
        d.fn = d.a >= 14 ? op_b : op_bcond;
        return;
    }
    // exception generation
    if (bits(raw, 31, 24) == 0xD4) {
        const uint32_t opc = bits(raw, 23, 21), ll = bits(raw, 1, 0);
        d.imm = bits(raw, 20, 5);
        if (bits(raw, 4, 2) != 0) return;
        if (opc == 0 && ll == 1) d.fn = op_svc;
        else if (opc == 0 && (ll == 2 || ll == 3)) d.fn = op_smc;   // HVC / SMC
        else if (opc == 1 && ll == 0) d.fn = op_brk;
        return;
    }
    // unconditional branch (register)
    if (bits(raw, 31, 25) == 0x6B) {
        const uint32_t opc = bits(raw, 24, 21), op2 = bits(raw, 20, 16), op3 = bits(raw, 15, 10), op4 = bits(raw, 4, 0);
        if (op2 != 31 || op3 != 0 || op4 != 0) return;
        d.rn = rz(bits(raw, 9, 5));
        switch (opc) {
        case 0: d.fn = op_br; break;
        case 1: d.fn = op_blr; break;
        case 2: d.fn = op_br; break;   // RET
        case 4:
            if (bits(raw, 9, 5) == 31) d.fn = op_eret;
            break;
        default: break;
        }
        return;
    }
    // system
    if (bits(raw, 31, 22) == 0x354) {
        const uint32_t l = bit(raw, 21), op0 = bits(raw, 20, 19), op1 = bits(raw, 18, 16), crn = bits(raw, 15, 12),
                       crm = bits(raw, 11, 8), op2 = bits(raw, 7, 5), rt = bits(raw, 4, 0);
        if (op0 == 0) {
            if (l) return;
            if (crn == 2 && rt == 31) {   // hints
                switch ((crm << 3) | op2) {
                case 1: d.fn = op_yield; break;
                case 2: d.fn = op_wfe; break;
                case 3: d.fn = op_wfi; break;
                case 4: d.fn = op_sev; break;
                case 5: d.fn = op_sevl; break;
                default: d.fn = op_nop; break;   // NOP, XPACLRI, PAC / BTI hints, ESB, CSDB...
                }
                return;
            }
            if (crn == 3 && rt == 31) {   // barriers
                if (op2 == 2) d.fn = op_clrex;
                else if (op2 >= 4) d.fn = op_nop;   // DSB, DMB, ISB, SB
                return;
            }
            if (crn == 4 && rt == 31) {   // MSR (immediate)
                d.b = static_cast<uint8_t>(crm);
                if (op1 == 0 && op2 == 5) d.a = 0;
                else if (op1 == 3 && op2 == 6) d.a = 1;
                else if (op1 == 3 && op2 == 7) d.a = 2;
                else d.a = 3;
                d.fn = op_msr_pstate;
            }
            return;
        }
        if (op0 == 1) {   // SYS / SYSL
            if (l) return;
            d.rd = rz(rt);
            d.fn = op_sys;
            if (crn == 7 && op1 == 3 && crm == 4 && op2 == 1) d.a = 1;                       // DC ZVA
            else if (crn == 7 && crm == 8 && op1 == 0 && op2 <= 3) {                        // AT S1E1R/W, S1E0R/W
                d.a = 2;
                d.b = static_cast<uint8_t>(op2);
            } else if (crn == 8) d.a = (crm == 3 || crm == 2 || crm == 1) ? 4 : 3;         // TLBI (IS: all cores)
            else if (op1 == 0) d.a = 5;                                                       // EL1-only maintenance
            else d.a = 0;
            return;
        }
        // MRS / MSR (register)
        d.imm = sysreg_key(op0, op1, crn, crm, op2);
        if (l) {
            d.rd = wz(rt);
            d.fn = op_mrs;
        } else {
            d.rd = rz(rt);
            d.fn = op_msr;
        }
        return;
    }
}

void decode_dp_reg(Insn& d, uint32_t raw) {
    const bool sf = bit(raw, 31);
    const uint32_t rd = bits(raw, 4, 0), rn = bits(raw, 9, 5), rm = bits(raw, 20, 16);
    const uint32_t op1 = bit(raw, 28), op2 = bits(raw, 24, 21);
    if (!op1) {
        if (!(op2 & 8)) {   // logical (shifted register)
            const uint32_t opc = bits(raw, 30, 29), shift = bits(raw, 23, 22), n = bit(raw, 21), imm6 = bits(raw, 15, 10);
            if (!sf && imm6 >= 32) return;
            d.rd = wz(rd);
            d.rn = rz(rn);
            d.rm = rz(rm);
            d.a = static_cast<uint8_t>(shift);
            d.b = static_cast<uint8_t>(imm6);
            if (opc == 1 && !n && rn == 31 && imm6 == 0) {   // MOV (register)
                d.fn = sf ? op_mov_reg : op_mov_reg32;
                return;
            }
#define LOGIC_ROW(SF) {op_logic_reg<SF, 0, false>, op_logic_reg<SF, 0, true>, op_logic_reg<SF, 1, false>, op_logic_reg<SF, 1, true>, \
                       op_logic_reg<SF, 2, false>, op_logic_reg<SF, 2, true>, op_logic_reg<SF, 3, false>, op_logic_reg<SF, 3, true>}
            static const Handler h[2][8] = {LOGIC_ROW(false), LOGIC_ROW(true)};
#undef LOGIC_ROW
            d.fn = h[sf][opc * 2 + n];
            return;
        }
        const bool sub = bit(raw, 30), s = bit(raw, 29);
        if (!bit(raw, 21)) {   // add / subtract (shifted register)
            const uint32_t shift = bits(raw, 23, 22), imm6 = bits(raw, 15, 10);
            if (shift == 3 || (!sf && imm6 >= 32)) return;
            d.rd = wz(rd);
            d.rn = rz(rn);
            d.rm = rz(rm);
            d.a = static_cast<uint8_t>(shift);
            d.b = static_cast<uint8_t>(imm6);
            static const Handler h[2][2][2] = {
                {{op_addsub_sreg<false, false, false>, op_addsub_sreg<false, false, true>},
                 {op_addsub_sreg<false, true, false>, op_addsub_sreg<false, true, true>}},
                {{op_addsub_sreg<true, false, false>, op_addsub_sreg<true, false, true>},
                 {op_addsub_sreg<true, true, false>, op_addsub_sreg<true, true, true>}}};
            d.fn = h[sf][sub][s];
            return;
        }
        // add / subtract (extended register)
        const uint32_t opt = bits(raw, 23, 22), option = bits(raw, 15, 13), imm3 = bits(raw, 12, 10);
        if (opt != 0 || imm3 > 4) return;
        d.rd = s ? wz(rd) : rsp(rd);
        d.rn = rsp(rn);
        d.rm = rz(rm);
        d.a = static_cast<uint8_t>(option);
        d.b = static_cast<uint8_t>(imm3);
        static const Handler h[2][2][2] = {
            {{op_addsub_ext<false, false, false>, op_addsub_ext<false, false, true>},
             {op_addsub_ext<false, true, false>, op_addsub_ext<false, true, true>}},
            {{op_addsub_ext<true, false, false>, op_addsub_ext<true, false, true>},
             {op_addsub_ext<true, true, false>, op_addsub_ext<true, true, true>}}};
        d.fn = h[sf][sub][s];
        return;
    }
    switch (op2) {
    case 0: {   // add / subtract with carry
        if (bits(raw, 15, 10) != 0) return;
        const bool sub = bit(raw, 30), s = bit(raw, 29);
        d.rd = wz(rd);
        d.rn = rz(rn);
        d.rm = rz(rm);
        static const Handler h[2][2][2] = {{{op_adc<false, false, false>, op_adc<false, false, true>}, {op_adc<false, true, false>, op_adc<false, true, true>}},
                                           {{op_adc<true, false, false>, op_adc<true, false, true>}, {op_adc<true, true, false>, op_adc<true, true, true>}}};
        d.fn = h[sf][sub][s];
        return;
    }
    case 2: {   // conditional compare
        if (!bit(raw, 29) || bit(raw, 10) || bit(raw, 4)) return;
        const bool sub = bit(raw, 30), imm = bit(raw, 11);
        d.rn = rz(rn);
        d.rm = rz(rm);
        d.imm = rm;
        d.a = static_cast<uint8_t>(bits(raw, 15, 12));
        d.b = static_cast<uint8_t>(bits(raw, 3, 0));
        static const Handler h[2][2][2] = {{{op_ccmp<false, false, false>, op_ccmp<false, false, true>}, {op_ccmp<false, true, false>, op_ccmp<false, true, true>}},
                                           {{op_ccmp<true, false, false>, op_ccmp<true, false, true>}, {op_ccmp<true, true, false>, op_ccmp<true, true, true>}}};
        d.fn = h[sf][sub][imm];
        return;
    }
    case 4: {   // conditional select
        if (bit(raw, 29) || bit(raw, 11)) return;
        const uint32_t op = bit(raw, 30) * 2 + bit(raw, 10);
        d.rd = wz(rd);
        d.rn = rz(rn);
        d.rm = rz(rm);
        d.a = static_cast<uint8_t>(bits(raw, 15, 12));
        static const Handler h[2][4] = {{op_csel<false, 0>, op_csel<false, 1>, op_csel<false, 2>, op_csel<false, 3>},
                                        {op_csel<true, 0>, op_csel<true, 1>, op_csel<true, 2>, op_csel<true, 3>}};
        d.fn = h[sf][op];
        return;
    }
    case 6: {   // data processing (1 / 2 source)
        if (bit(raw, 29)) return;
        const uint32_t opcode = bits(raw, 15, 10);
        d.rd = wz(rd);
        d.rn = rz(rn);
        d.rm = rz(rm);
        if (bit(raw, 30)) {   // 1 source
            if (rm != 0) return;
            switch (opcode) {
            case 0: d.fn = sf ? op_rbit<true> : op_rbit<false>; break;
            case 1: d.fn = sf ? op_rev16<true> : op_rev16<false>; break;
            case 2: d.fn = sf ? op_rev32 : op_rev<false>; break;
            case 3: if (sf) d.fn = op_rev<true>; break;
            case 4: d.fn = sf ? op_clz<true> : op_clz<false>; break;
            case 5: d.fn = sf ? op_cls<true> : op_cls<false>; break;
            default: break;
            }
            return;
        }
        switch (opcode) {
        case 2: d.fn = sf ? op_udiv<true> : op_udiv<false>; break;
        case 3: d.fn = sf ? op_sdiv<true> : op_sdiv<false>; break;
        case 8: case 9: case 10: case 11:
            d.a = static_cast<uint8_t>(opcode - 8);
            d.fn = sf ? op_shiftv<true> : op_shiftv<false>;
            break;
        case 16: case 17: case 18: case 19: case 20: case 21: case 22: case 23: {
            const uint32_t sz = opcode & 3;
            if ((sz == 3) != sf) return;
            d.a = static_cast<uint8_t>(1u << sz);
            d.b = static_cast<uint8_t>((opcode >> 2) & 1);
            d.fn = op_crc32;
            break;
        }
        default: break;
        }
        return;
    }
    default:
        break;
    }
    if (op2 & 8) {   // data processing (3 source)
        if (bits(raw, 30, 29) != 0) return;
        const uint32_t op31 = bits(raw, 23, 21), o0 = bit(raw, 15);
        d.rd = wz(rd);
        d.rn = rz(rn);
        d.rm = rz(rm);
        d.ra = rz(bits(raw, 14, 10));
        if (op31 == 0) {
            static const Handler h[2][2] = {{op_madd<false, false>, op_madd<false, true>}, {op_madd<true, false>, op_madd<true, true>}};
            d.fn = h[sf][o0];
            return;
        }
        if (!sf) return;
        switch (op31) {
        case 1: d.fn = o0 ? op_maddl<true, true> : op_maddl<true, false>; break;
        case 2: if (!o0) d.fn = op_mulh<true>; break;
        case 5: d.fn = o0 ? op_maddl<false, true> : op_maddl<false, false>; break;
        case 6: if (!o0) d.fn = op_mulh<false>; break;
        default: break;
        }
    }
}

// Pick the integer load / store handler for size (0-3), opc and addressing mode
template <int MODE>
Handler int_ldst(uint32_t size, uint32_t opc) {
    switch (size * 4 + opc) {
    case 0: return op_st<uint8_t, MODE>;
    case 1: return op_ld<uint8_t, 0, MODE>;
    case 2: return op_ld<uint8_t, 1, MODE>;
    case 3: return op_ld<uint8_t, 2, MODE>;
    case 4: return op_st<uint16_t, MODE>;
    case 5: return op_ld<uint16_t, 0, MODE>;
    case 6: return op_ld<uint16_t, 1, MODE>;
    case 7: return op_ld<uint16_t, 2, MODE>;
    case 8: return op_st<uint32_t, MODE>;
    case 9: return op_ld<uint32_t, 0, MODE>;
    case 10: return op_ld<uint32_t, 1, MODE>;
    case 12: return op_st<uint64_t, MODE>;
    case 13: return op_ld<uint64_t, 0, MODE>;
    default: return nullptr;
    }
}
// FP / SIMD register load / store: bytes = 1 << scale
template <int MODE>
Handler vec_ldst(unsigned scale, bool load) {
    switch (scale) {
    case 0: return load ? op_ldv<1, MODE> : op_stv<1, MODE>;
    case 1: return load ? op_ldv<2, MODE> : op_stv<2, MODE>;
    case 2: return load ? op_ldv<4, MODE> : op_stv<4, MODE>;
    case 3: return load ? op_ldv<8, MODE> : op_stv<8, MODE>;
    default: return load ? op_ldv<16, MODE> : op_stv<16, MODE>;
    }
}

void decode_ldst(Insn& d, uint32_t raw) {
    const uint32_t size = bits(raw, 31, 30), v = bit(raw, 26), opc = bits(raw, 23, 22);
    const uint32_t rt = bits(raw, 4, 0), rn = bits(raw, 9, 5);
    const uint32_t group = bits(raw, 29, 28);

    if (group == 0) {
        if (v) {   // AdvSIMD load / store structures (LD1 / ST1)
            if (!decode_simd_ldst(d, raw)) set_undef(d, raw);
            return;
        }
        if (bit(raw, 24)) return;
        // load / store exclusive, load-acquire / store-release, compare and swap
        const uint32_t o2 = bit(raw, 23), l = bit(raw, 22), o1 = bit(raw, 21), rs = bits(raw, 20, 16), rt2 = bits(raw, 14, 10);
        d.rn = rsp(rn);
        if (o2 && o1) {   // CAS (size 8 / 16 / 32 / 64)
            if (rt2 != 31) return;
            d.rm = rs == 31 ? ZR : static_cast<uint8_t>(rs);
            d.rd = rz(rt);
            static const Handler h[4] = {op_cas<uint8_t>, op_cas<uint16_t>, op_cas<uint32_t>, op_cas<uint64_t>};
            d.fn = h[size];
            return;
        }
        if (o2) {   // LDAR / STLR / LDLAR / STLLR
            if (l) {
                d.rd = wz(rt);
                static const Handler h[4] = {op_ldar<uint8_t>, op_ldar<uint16_t>, op_ldar<uint32_t>, op_ldar<uint64_t>};
                d.fn = h[size];
            } else {
                d.rd = rz(rt);
                static const Handler h[4] = {op_stlr<uint8_t>, op_stlr<uint16_t>, op_stlr<uint32_t>, op_stlr<uint64_t>};
                d.fn = h[size];
            }
            return;
        }
        if (o1) {   // exclusive pair (size 2 = 32-bit, 3 = 64-bit)
            if (size < 2) return;   // CASP: not implemented
            if (l) {
                d.rd = wz(rt);
                d.ra = wz(rt2);
                d.fn = size == 3 ? op_ldxp<uint64_t> : op_ldxp<uint32_t>;
            } else {
                d.rd = rz(rt);
                d.ra = rz(rt2);
                d.rm = wz(rs);
                d.fn = size == 3 ? op_stxp<uint64_t> : op_stxp<uint32_t>;
            }
            return;
        }
        if (l) {
            d.rd = wz(rt);
            static const Handler h[4] = {op_ldxr<uint8_t>, op_ldxr<uint16_t>, op_ldxr<uint32_t>, op_ldxr<uint64_t>};
            d.fn = h[size];
        } else {
            d.rd = rz(rt);
            d.rm = wz(rs);
            static const Handler h[4] = {op_stxr<uint8_t>, op_stxr<uint16_t>, op_stxr<uint32_t>, op_stxr<uint64_t>};
            d.fn = h[size];
        }
        return;
    }

    if (group == 1) {   // load register (literal)
        if (bit(raw, 24)) return;
        d.imm = static_cast<uint64_t>(sext(bits(raw, 23, 5), 19) * 4);
        const uint32_t lopc = bits(raw, 31, 30);
        if (v) {
            if (lopc == 3) return;
            d.rd = static_cast<uint8_t>(rt);
            d.fn = vec_ldst<M_LIT>(lopc + 2, true);
            return;
        }
        d.rd = wz(rt);
        switch (lopc) {
        case 0: d.fn = op_ld<uint32_t, 0, M_LIT>; break;
        case 1: d.fn = op_ld<uint64_t, 0, M_LIT>; break;
        case 2: d.fn = op_ld<uint32_t, 1, M_LIT>; break;
        default: d.fn = op_nop; break;   // PRFM (literal)
        }
        return;
    }

    if (group == 2) {   // load / store pair
        const uint32_t popc = bits(raw, 31, 30), l = bit(raw, 22), idx = bits(raw, 24, 23);
        const int mode = idx == 1 ? M_POST : (idx == 3 ? M_PRE : M_OFF);
        unsigned scale;
        if (v) {
            if (popc == 3) return;
            scale = 2 + popc;
        } else {
            if (popc == 3 || (popc == 1 && !l)) return;
            scale = popc == 2 ? 3 : 2;
        }
        d.imm = static_cast<uint64_t>(sext(bits(raw, 21, 15), 7) << scale);
        d.rn = rsp(rn);
        if (v) {
            d.rd = static_cast<uint8_t>(rt);
            d.ra = static_cast<uint8_t>(bits(raw, 14, 10));
#define VPAIR(SZ) (mode == M_POST ? (l ? op_ldpv<SZ, M_POST> : op_stpv<SZ, M_POST>) \
                   : mode == M_PRE ? (l ? op_ldpv<SZ, M_PRE> : op_stpv<SZ, M_PRE>) : (l ? op_ldpv<SZ, M_OFF> : op_stpv<SZ, M_OFF>))
            d.fn = scale == 2 ? VPAIR(4) : scale == 3 ? VPAIR(8) : VPAIR(16);
#undef VPAIR
            return;
        }
        if (l) {
            d.rd = wz(rt);
            d.ra = wz(bits(raw, 14, 10));
#define IPAIR(T, EXT) (mode == M_POST ? op_ldp<T, EXT, M_POST> : mode == M_PRE ? op_ldp<T, EXT, M_PRE> : op_ldp<T, EXT, M_OFF>)
            d.fn = popc == 2 ? IPAIR(uint64_t, 0) : popc == 1 ? IPAIR(uint32_t, 1) : IPAIR(uint32_t, 0);
#undef IPAIR
        } else {
            d.rd = rz(rt);
            d.ra = rz(bits(raw, 14, 10));
#define SPAIR(T) (mode == M_POST ? op_stp<T, M_POST> : mode == M_PRE ? op_stp<T, M_PRE> : op_stp<T, M_OFF>)
            d.fn = popc == 2 ? SPAIR(uint64_t) : SPAIR(uint32_t);
#undef SPAIR
        }
        return;
    }

    // group 3: load / store register
    d.rn = rsp(rn);
    unsigned vscale = 0;
    bool vload = false;
    if (v) {
        if (opc & 2) {
            if (size != 0) return;
            vscale = 4;
        } else {
            vscale = size;
        }
        vload = opc & 1;
        d.rd = static_cast<uint8_t>(rt);
    } else {
        const bool load = opc != 0;
        if ((size == 2 && opc == 3) || (size == 3 && opc == 3)) return;
        d.rd = load ? wz(rt) : rz(rt);
    }
    const bool prfm = !v && size == 3 && opc == 2;

    if (bit(raw, 24)) {   // unsigned immediate
        const unsigned scale = v ? vscale : size;
        d.imm = static_cast<uint64_t>(bits(raw, 21, 10)) << scale;
        if (prfm) d.fn = op_nop;
        else if (v) d.fn = vec_ldst<M_OFF>(vscale, vload);
        else d.fn = int_ldst<M_OFF>(size, opc);
        return;
    }
    if (!bit(raw, 21)) {
        const uint32_t op4 = bits(raw, 11, 10);
        d.imm = static_cast<uint64_t>(sext(bits(raw, 20, 12), 9));
        switch (op4) {
        case 0:   // unscaled
            if (prfm) d.fn = op_nop;
            else if (v) d.fn = vec_ldst<M_OFF>(vscale, vload);
            else d.fn = int_ldst<M_OFF>(size, opc);
            return;
        case 1:   // post-indexed
            if (prfm) return;
            if (v) d.fn = vec_ldst<M_POST>(vscale, vload);
            else d.fn = int_ldst<M_POST>(size, opc);
            return;
        case 3:   // pre-indexed
            if (prfm) return;
            if (v) d.fn = vec_ldst<M_PRE>(vscale, vload);
            else d.fn = int_ldst<M_PRE>(size, opc);
            return;
        default:   // unprivileged
            if (v || prfm) return;
            switch (size * 4 + opc) {
            case 0: d.fn = op_stt<uint8_t>; break;
            case 1: d.fn = op_ldt<uint8_t, 0>; break;
            case 2: d.fn = op_ldt<uint8_t, 1>; break;
            case 3: d.fn = op_ldt<uint8_t, 2>; break;
            case 4: d.fn = op_stt<uint16_t>; break;
            case 5: d.fn = op_ldt<uint16_t, 0>; break;
            case 6: d.fn = op_ldt<uint16_t, 1>; break;
            case 7: d.fn = op_ldt<uint16_t, 2>; break;
            case 8: d.fn = op_stt<uint32_t>; break;
            case 9: d.fn = op_ldt<uint32_t, 0>; break;
            case 10: d.fn = op_ldt<uint32_t, 1>; break;
            case 12: d.fn = op_stt<uint64_t>; break;
            case 13: d.fn = op_ldt<uint64_t, 0>; break;
            default: break;
            }
            return;
        }
    }
    const uint32_t op4 = bits(raw, 11, 10);
    if (op4 == 2) {   // register offset
        const uint32_t option = bits(raw, 15, 13);
        if (!(option & 2)) return;
        const unsigned scale = v ? vscale : size;
        d.rm = rz(bits(raw, 20, 16));
        d.a = static_cast<uint8_t>(option);
        d.b = static_cast<uint8_t>(bit(raw, 12) ? scale : 0);
        if (prfm) d.fn = op_nop;
        else if (v) d.fn = vec_ldst<M_REG>(vscale, vload);
        else d.fn = int_ldst<M_REG>(size, opc);
        return;
    }
    if (op4 == 0 && !v) {   // atomic memory operations (LSE)
        const uint32_t o3 = bit(raw, 15), aop = bits(raw, 14, 12);
        d.rm = rz(bits(raw, 20, 16));
        d.rd = wz(rt);
        if (o3) {
            if (aop != 0) return;   // LDAPR (RCpc): not implemented
            d.a = 8;                // SWP
        } else {
            d.a = static_cast<uint8_t>(aop);
        }
        static const Handler h[4] = {op_atomic<uint8_t>, op_atomic<uint16_t>, op_atomic<uint32_t>, op_atomic<uint64_t>};
        d.fn = h[size];
    }
}

// ---------------------------------------------------------------------------
// Polling-loop analysis: the body of a short backward loop is only loads
// without write-back, ALU operations, MRS, hints and forward exits.

enum class Kind { Load, Mrs, Alu, Exit, Other };

Kind classify(uint32_t raw) {
    if (raw == 0xD503201F || raw == 0xD503203F) return Kind::Alu;   // NOP, YIELD
    const uint32_t op0 = bits(raw, 28, 25);
    if ((op0 & 0xE) == 0x8 || (op0 & 0x7) == 0x5) return Kind::Alu;   // data processing
    if ((raw & 0xFFF00000) == 0xD5300000) return Kind::Mrs;
    if ((op0 & 0x5) == 0x4) {   // loads and stores
        const uint32_t group = bits(raw, 29, 28);
        if (group == 1) return Kind::Load;   // literal
        if (group == 0) {
            if (bit(raw, 26) || bit(raw, 24)) return Kind::Other;
            return (bit(raw, 22) && !(bit(raw, 23) && bit(raw, 21))) ? Kind::Load : Kind::Other;
        }
        if (group == 2) return Kind::Other;
        if (!bit(raw, 24) && bit(raw, 21) && bits(raw, 11, 10) == 0) return Kind::Other;   // atomics
        // register forms: no write-back, load only
        if (!bit(raw, 24) && !bit(raw, 21) && (bits(raw, 11, 10) == 1 || bits(raw, 11, 10) == 3)) return Kind::Other;
        const uint32_t opc = bits(raw, 23, 22);
        if (bit(raw, 26)) return (opc & 1) ? Kind::Load : Kind::Other;
        return opc != 0 ? Kind::Load : Kind::Other;
    }
    // conditional branches and CBZ / TBZ (forward exits are checked by the caller)
    if (bits(raw, 31, 24) == 0x54 || bits(raw, 30, 25) == 0x1A || bits(raw, 30, 25) == 0x1B) return Kind::Exit;
    return Kind::Other;
}

int64_t branch_offset(uint32_t raw) {
    if (bits(raw, 31, 24) == 0x54) return sext(bits(raw, 23, 5), 19) * 4;
    if (bits(raw, 30, 25) == 0x1A) return sext(bits(raw, 23, 5), 19) * 4;
    if (bits(raw, 30, 25) == 0x1B) return sext(bits(raw, 18, 5), 14) * 4;
    if (bits(raw, 30, 26) == 0x05) return sext(bits(raw, 25, 0), 26) * 4;
    return 0;
}

void mark_loop(Insn& d, uint32_t raw, const uint32_t* page, unsigned index, bool spin_yield) {
    const bool uncond = bits(raw, 31, 26) == 0x05;   // B (not BL)
    const bool cond = bits(raw, 31, 24) == 0x54 || bits(raw, 30, 25) == 0x1A || bits(raw, 30, 25) == 0x1B;
    if (!uncond && !cond) return;
    const int64_t off = branch_offset(raw);
    if (off > 0 || off < -32) return;
    const unsigned n = static_cast<unsigned>(-off / 4);
    if (n > index) return;
    if (uncond && (n == 0 || (n == 1 && (page[index - 1] == 0xD503201F || page[index - 1] == 0xD503203F)))) {
        d.d = 2;   // b . / nop; b .-4: the idle loop
        return;
    }
    if (!spin_yield || n == 0) return;
    bool reads = false, clock = false;
    for (unsigned k = index - n; k < index; ++k) {
        switch (classify(page[k])) {
        case Kind::Load: reads = true; break;
        case Kind::Mrs: reads = true; clock = true; break;
        case Kind::Alu: break;
        case Kind::Exit:
            if (branch_offset(page[k]) <= static_cast<int64_t>(index - k) * 4) return;   // must leave the loop
            break;
        default: return;
        }
    }
    if (reads) d.d = clock ? 3 : 1;
}

} // namespace

bool decode_bit_masks(uint32_t n, uint32_t imms, uint32_t immr, bool immediate, unsigned datasize, uint64_t& wmask,
                      uint64_t& tmask) {
    const uint32_t combined = (n << 6) | (~imms & 0x3F);
    if (combined == 0) return false;
    const int len = 31 - std::countl_zero(combined);
    if (len < 1) return false;
    const uint32_t levels = (1u << len) - 1;
    if (immediate && (imms & levels) == levels) return false;
    const uint32_t s = imms & levels, r = immr & levels;
    const uint32_t diff = (s - r) & levels;
    const unsigned esize = 1u << len;
    if (esize > datasize) return false;
    const uint64_t emask = esize == 64 ? ~0ull : (1ull << esize) - 1;
    const uint64_t welem = (s + 1 >= 64) ? ~0ull : (1ull << (s + 1)) - 1;
    const uint64_t telem = (diff + 1 >= 64) ? ~0ull : (1ull << (diff + 1)) - 1;
    const uint64_t wrot = r ? (((welem >> r) | (welem << (esize - r))) & emask) : welem;
    wmask = tmask = 0;
    for (unsigned k = 0; k < datasize; k += esize) {
        wmask |= wrot << k;
        tmask |= telem << k;
    }
    if (datasize == 32) {
        wmask &= 0xFFFFFFFFull;
        tmask &= 0xFFFFFFFFull;
    }
    return true;
}

bool op_undef(Cpu& c, const Insn& i) {
    c.m->note_undefined(c, static_cast<uint32_t>(i.imm));
    return exception_at(c, EC_UNKNOWN, 0, c.pc);
}

void decode(Insn& d, uint32_t raw, const uint32_t* page, unsigned index) {
    set_undef(d, raw);
    switch (bits(raw, 28, 25)) {
    case 0x8: case 0x9: decode_dp_imm(d, raw); break;
    case 0xA: case 0xB: decode_branch_sys(d, raw); break;
    case 0x4: case 0x6: case 0xC: case 0xE: decode_ldst(d, raw); break;
    case 0x5: case 0xD: decode_dp_reg(d, raw); break;
    case 0x7: case 0xF:
        if (!decode_fp_simd(d, raw)) set_undef(d, raw);
        break;
    default: break;
    }
    if (!d.fn) set_undef(d, raw);
    if (d.fn == op_undef) {
        d.imm = raw;
        return;
    }
    if (page) mark_loop(d, raw, page, index, true);
}

bool decode_stub(Cpu& c, const Insn& i) {
    Insn& slot = const_cast<Insn&>(i);
    const auto* page = reinterpret_cast<const uint32_t*>(static_cast<uintptr_t>(i.imm));
    const unsigned index = static_cast<unsigned>(i.imm2);
    decode(slot, page[index], page, index);
    if (!c.m->config().spin_yield && slot.d != 2) slot.d = 0;
    return slot.fn(c, slot);
}

} // namespace rtos_sim::a64

// x86 instruction decoder (16/32/64-bit modes, legacy + REX + VEX prefixes).
//
// decode_insn() turns raw bytes into an Insn whose fn points at the handler.
// Hot integer forms get size-specialized template handlers; SSE/AVX and x87
// instructions share runtime dispatchers (ops::sse / ops::x87).

#include "x86_internal.hpp"
#include "x86_alu_ops.hpp"
#include "x86_decoder.hpp"

namespace rtos_sim::x86 {

namespace {

constexpr int size_index(int s) { return s == 1 ? 0 : s == 2 ? 1 : s == 4 ? 2 : 3; }

#define X86_TAB8(F, S) {&ops::F<S, 0>, &ops::F<S, 1>, &ops::F<S, 2>, &ops::F<S, 3>, \
                        &ops::F<S, 4>, &ops::F<S, 5>, &ops::F<S, 6>, &ops::F<S, 7>}
#define X86_TAB_ALU(F) {X86_TAB8(F, 1), X86_TAB8(F, 2), X86_TAB8(F, 4), X86_TAB8(F, 8)}
#define X86_TAB_S(F) {&ops::F<1>, &ops::F<2>, &ops::F<4>, &ops::F<8>}

const Handler tab_alu_rm_r[4][8] = X86_TAB_ALU(alu_rm_r);
const Handler tab_alu_r_rm[4][8] = X86_TAB_ALU(alu_r_rm);
const Handler tab_alu_rm_imm[4][8] = X86_TAB_ALU(alu_rm_imm);
const Handler tab_test_rm_r[4] = X86_TAB_S(test_rm_r);
const Handler tab_test_rm_imm[4] = X86_TAB_S(test_rm_imm);
const Handler tab_mov_rm_r[4] = X86_TAB_S(mov_rm_r);
const Handler tab_mov_r_rm[4] = X86_TAB_S(mov_r_rm);
const Handler tab_mov_rm_imm[4] = X86_TAB_S(mov_rm_imm);
const Handler tab_mov_r_imm[4] = X86_TAB_S(mov_r_imm);

struct Reader {
    const uint8_t* p;
    size_t avail;
    size_t pos = 0;
    bool short_read = false;
    uint8_t u8() {
        if (pos >= avail) { short_read = true; return 0; }
        return p[pos++];
    }
    uint16_t u16() { uint16_t lo = u8(); return static_cast<uint16_t>(lo | (u8() << 8)); }
    uint32_t u32() { uint32_t lo = u16(); return lo | (static_cast<uint32_t>(u16()) << 16); }
    uint64_t u64() { uint64_t lo = u32(); return lo | (static_cast<uint64_t>(u32()) << 32); }
};

struct Prefixes {
    uint8_t rex = 0;      // full REX byte (0 = none)
    bool opsz = false;    // 66
    bool adsz = false;    // 67
    bool lock = false;
    uint8_t rep = 0;      // 0xF2 / 0xF3 (last one wins)
    uint8_t seg = 0xFF;   // override
};

inline uint8_t byte_reg(uint8_t r, bool rex) { return (!rex && r >= 4 && r < 8) ? static_cast<uint8_t>(16 + r - 4) : r; }

// Parses ModRM (+SIB, displacement). Fills reg/op/rm/base/index/scale/disp/seg.
void parse_modrm(Reader& rd, Insn& in, const Prefixes& px, uint32_t mode, uint8_t& modrm_out) {
    const uint8_t m = rd.u8();
    modrm_out = m;
    const uint8_t mod = m >> 6;
    const uint8_t rex = px.rex;
    in.op = (m >> 3) & 7;
    in.reg = static_cast<uint8_t>(((m >> 3) & 7) | ((rex & 4) << 1));
    const uint8_t rm = m & 7;
    if (mod == 3) {
        in.rm = static_cast<uint8_t>(rm | ((rex & 1) << 3));
        return;
    }
    in.flags |= IF_MEM;
    uint8_t def_seg = SEG_DS;
    if (in.asz == 2) {
        static const uint8_t base16[8] = {RBX, RBX, RBP, RBP, RSI, RDI, RBP, RBX};
        static const uint8_t idx16[8] = {RSI, RDI, RSI, RDI, NOREG, NOREG, NOREG, NOREG};
        if (mod == 0 && rm == 6) {
            in.base = NOREG;
            in.index = NOREG;
            in.disp = static_cast<int16_t>(rd.u16());
        } else {
            in.base = base16[rm];
            in.index = idx16[rm];
            if (rm == 2 || rm == 3 || rm == 6) def_seg = SEG_SS;
            if (mod == 1) in.disp = static_cast<int8_t>(rd.u8());
            else if (mod == 2) in.disp = static_cast<int16_t>(rd.u16());
        }
    } else {
        if (rm == 4) {
            const uint8_t sib = rd.u8();
            in.scale = sib >> 6;
            const uint8_t idx = static_cast<uint8_t>(((sib >> 3) & 7) | ((rex & 2) << 2));
            in.index = (idx == 4) ? NOREG : idx;
            const uint8_t b = sib & 7;
            if (b == 5 && mod == 0) {
                in.base = NOREG;
                in.disp = static_cast<int32_t>(rd.u32());
            } else {
                in.base = static_cast<uint8_t>(b | ((rex & 1) << 3));
                if (b == 4 || b == 5) def_seg = SEG_SS;
            }
        } else if (rm == 5 && mod == 0) {
            in.disp = static_cast<int32_t>(rd.u32());
            in.base = (mode == 64) ? REG_RIP : NOREG;
            in.index = NOREG;
        } else {
            in.base = static_cast<uint8_t>(rm | ((rex & 1) << 3));
            in.index = NOREG;
            if (rm == 5) def_seg = SEG_SS;
        }
        if (mod == 1) in.disp = static_cast<int8_t>(rd.u8());
        else if (mod == 2) in.disp = static_cast<int32_t>(rd.u32());
    }
    if (mode == 64) def_seg = SEG_DS;   // bases are zero; FS/GS come from overrides only
    in.seg = (px.seg != 0xFF) ? px.seg : def_seg;
}

// Immediates
uint64_t imm_sz(Reader& rd, int size) {   // sign-extended immediate of 1, 2 or 4 bytes
    switch (size) {
    case 1: return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(rd.u8())));
    case 2: return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(rd.u16())));
    default: return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(rd.u32())));
    }
}
inline int imm_len(int osz) { return osz == 2 ? 2 : (osz == 1 ? 1 : 4); }

// SSE opcodes (0F map) that carry an imm8
bool sse0f_has_imm8(uint8_t op) {
    return (op >= 0x70 && op <= 0x73) || op == 0xC2 || op == 0xC4 || op == 0xC5 || op == 0xC6;
}

bool is_sse_0f(uint8_t op) {
    return (op >= 0x10 && op <= 0x17) || (op >= 0x28 && op <= 0x2F) || (op >= 0x50 && op <= 0x7F) ||
           op == 0xC2 || (op >= 0xC4 && op <= 0xC6) || (op >= 0xD0 && op <= 0xFE) || op == 0xB8 /*handled elsewhere*/;
}

} // namespace

DecodeStatus decode_insn(const uint8_t* bytes, size_t avail, uint32_t mode, Insn& in) {
    in = Insn{};
    Reader rd{bytes, avail};
    Prefixes px;

    uint8_t b = 0;
    for (int npfx = 0;; ++npfx) {
        if (npfx > 14) return DecodeStatus::Invalid;
        b = rd.u8();
        if (rd.short_read) return DecodeStatus::NeedMore;
        switch (b) {
        case 0x26: px.seg = SEG_ES; px.rex = 0; continue;
        case 0x2E: px.seg = SEG_CS; px.rex = 0; continue;
        case 0x36: px.seg = SEG_SS; px.rex = 0; continue;
        case 0x3E: px.seg = SEG_DS; px.rex = 0; continue;
        case 0x64: px.seg = SEG_FS; px.rex = 0; continue;
        case 0x65: px.seg = SEG_GS; px.rex = 0; continue;
        case 0x66: px.opsz = true; px.rex = 0; continue;
        case 0x67: px.adsz = true; px.rex = 0; continue;
        case 0xF0: px.lock = true; px.rex = 0; continue;
        case 0xF2: case 0xF3: px.rep = b; px.rex = 0; continue;
        default: break;
        }
        if (mode == 64 && (b & 0xF0) == 0x40) { px.rex = b; continue; }
        break;
    }
    // In 64-bit mode ES/CS/SS/DS overrides are no-ops
    if (mode == 64 && px.seg != 0xFF && px.seg < SEG_FS) px.seg = 0xFF;

    const bool rexw = px.rex & 8;
    const bool has_rex = px.rex != 0;
    if (has_rex) in.flags |= IF_REX;
    if (px.lock) in.flags |= IF_LOCK;
    if (px.rep == 0xF3) in.flags |= IF_REP;
    if (px.rep == 0xF2) in.flags |= IF_REPNE;
    in.pfx = px.opsz ? 1 : 0;
    if (px.rep == 0xF3) in.pfx = 2;
    else if (px.rep == 0xF2) in.pfx = 3;

    int osz, asz;
    if (mode == 64) { osz = rexw ? 8 : (px.opsz ? 2 : 4); asz = px.adsz ? 4 : 8; }
    else if (mode == 32) { osz = px.opsz ? 2 : 4; asz = px.adsz ? 2 : 4; }
    else { osz = px.opsz ? 4 : 2; asz = px.adsz ? 4 : 2; }
    const int osz64 = (mode == 64) ? (px.opsz ? 2 : 8) : osz;   // default-64 instructions
    in.osz = static_cast<uint8_t>(osz);
    in.asz = static_cast<uint8_t>(asz);
    in.seg = (px.seg != 0xFF) ? px.seg : static_cast<uint8_t>(SEG_DS);
    in.opc = b;
    in.map = 0;

    uint8_t modrm = 0;
    auto MODRM = [&]() { parse_modrm(rd, in, px, mode, modrm); };
    auto BYTE_REGS = [&]() {
        in.reg = byte_reg(in.reg, has_rex);
        if (!in.is_mem()) in.rm = byte_reg(in.rm, has_rex);
    };
    auto TERM = [&]() { in.flags |= IF_TERM; };
    auto UD = [&]() { in.fn = &ops::ud; TERM(); };
    const int si = size_index(osz);

    // ------------------------------------------------------------------ VEX
    if ((b == 0xC4 || b == 0xC5) && (mode == 64 || (rd.pos < avail && (bytes[rd.pos] & 0xC0) == 0xC0))) {
        if (px.opsz || px.rep || px.rex) { UD(); goto done; }
        uint8_t r_, x_, b_, map, w = 0, vvvv, l, pp;
        const uint8_t v1 = rd.u8();
        if (b == 0xC5) {
            r_ = !(v1 & 0x80); x_ = 0; b_ = 0; map = 1;
            vvvv = static_cast<uint8_t>((~v1 >> 3) & 0xF); l = (v1 >> 2) & 1; pp = v1 & 3;
        } else {
            const uint8_t v2 = rd.u8();
            r_ = !(v1 & 0x80); x_ = !(v1 & 0x40); b_ = !(v1 & 0x20); map = v1 & 0x1F;
            w = v2 >> 7; vvvv = static_cast<uint8_t>((~v2 >> 3) & 0xF); l = (v2 >> 2) & 1; pp = v2 & 3;
        }
        if (mode != 64) { vvvv &= 7; r_ = x_ = b_ = 0; }
        px.rex = static_cast<uint8_t>(0x40 | (w << 3) | (r_ << 2) | (x_ << 1) | b_);
        in.flags |= IF_VEX | IF_REX;
        in.vreg = vvvv;
        in.vl = l;
        in.pfx = pp;
        in.map = map;
        in.osz = (w && mode == 64) ? 8 : 4;
        if (map < 1 || map > 3) { UD(); goto done; }
        b = rd.u8();
        in.opc = b;
        if (map == 1 && b == 0x77) {               // VZEROUPPER / VZEROALL
            in.fn = &ops::vzero;
            in.op = l;
            goto done;
        }
        MODRM();
        if (map == 1 && b == 0xAE) {               // VLDMXCSR / VSTMXCSR (checked in group15)
            in.fn = &ops::group15;
            goto done;
        }
        // BMI1/BMI2 general-purpose VEX instructions
        if (map == 2 && (b == 0xF2 || b == 0xF3 || b == 0xF5 || b == 0xF6 || b == 0xF7)) {
            in.fn = &ops::bmi;
            goto done;
        }
        if (map == 3 && b == 0xF0) {               // RORX
            in.fn = &ops::bmi;
            in.imm = rd.u8();
            goto done;
        }
        if (map == 3) in.imm = rd.u8();
        else if (map == 1 && sse0f_has_imm8(b)) in.imm = rd.u8();
        in.fn = &ops::sse;
        goto done;
    }

    // ------------------------------------------------------------- one byte
    if (b != 0x0F) {
        switch (b) {
        case 0x00: case 0x01: case 0x02: case 0x03: case 0x04: case 0x05:
        case 0x08: case 0x09: case 0x0A: case 0x0B: case 0x0C: case 0x0D:
        case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15:
        case 0x18: case 0x19: case 0x1A: case 0x1B: case 0x1C: case 0x1D:
        case 0x20: case 0x21: case 0x22: case 0x23: case 0x24: case 0x25:
        case 0x28: case 0x29: case 0x2A: case 0x2B: case 0x2C: case 0x2D:
        case 0x30: case 0x31: case 0x32: case 0x33: case 0x34: case 0x35:
        case 0x38: case 0x39: case 0x3A: case 0x3B: case 0x3C: case 0x3D: {
            const int aop = b >> 3;
            const int form = b & 7;
            const bool byte = !(b & 1);
            const int s = byte ? 0 : si;
            if (byte) in.osz = 1;
            if (form <= 3) {
                MODRM();
                if (byte) BYTE_REGS();
                in.fn = (form < 2) ? tab_alu_rm_r[s][aop] : tab_alu_r_rm[s][aop];
            } else {
                in.rm = 0;   // AL / eAX, register form
                in.imm = imm_sz(rd, byte ? 1 : imm_len(osz));
                in.fn = tab_alu_rm_imm[s][aop];
            }
            break;
        }
        case 0x06: case 0x0E: case 0x16: case 0x1E:   // PUSH ES/CS/SS/DS
            if (mode == 64) { UD(); break; }
            in.fn = &ops::push_sreg; in.op = b >> 3; break;
        case 0x07: case 0x17: case 0x1F:               // POP ES/SS/DS
            if (mode == 64) { UD(); break; }
            in.fn = &ops::pop_sreg; in.op = b >> 3; TERM(); break;
        case 0x27: case 0x2F: case 0x37: case 0x3F: UD(); break;   // BCD adjust: unsupported
        case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x46: case 0x47:
        case 0x48: case 0x49: case 0x4A: case 0x4B: case 0x4C: case 0x4D: case 0x4E: case 0x4F:
            // INC/DEC r16/32 (not reachable in 64-bit mode: REX)
            in.rm = b & 7; in.op = (b >> 3) & 1; in.fn = &ops::inc_dec; break;
        case 0x50: case 0x51: case 0x52: case 0x53: case 0x54: case 0x55: case 0x56: case 0x57:
            in.reg = static_cast<uint8_t>((b & 7) | ((px.rex & 1) << 3));
            in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::push_reg; break;
        case 0x58: case 0x59: case 0x5A: case 0x5B: case 0x5C: case 0x5D: case 0x5E: case 0x5F:
            in.reg = static_cast<uint8_t>((b & 7) | ((px.rex & 1) << 3));
            in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::pop_reg; break;
        case 0x60: case 0x61: case 0x62: UD(); break;   // PUSHA/POPA/BOUND: unsupported
        case 0x63:
            if (mode != 64) { UD(); break; }            // ARPL
            MODRM(); in.fn = &ops::movsxd; break;
        case 0x68:
            in.osz = static_cast<uint8_t>(osz64); in.imm = imm_sz(rd, imm_len(in.osz));
            in.fn = &ops::push_imm; break;
        case 0x6A:
            in.osz = static_cast<uint8_t>(osz64); in.imm = imm_sz(rd, 1); in.fn = &ops::push_imm; break;
        case 0x69:
            MODRM(); in.imm = imm_sz(rd, imm_len(osz)); in.imm2 = 1; in.fn = &ops::imul2; break;
        case 0x6B:
            MODRM(); in.imm = imm_sz(rd, 1); in.imm2 = 1; in.fn = &ops::imul2; break;
        case 0x6C: case 0x6D: case 0x6E: case 0x6F:   // INS / OUTS
            if (!(b & 1)) in.osz = 1; else if (osz == 8) in.osz = 4;
            in.fn = &ops::string_op; TERM(); break;
        case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: case 0x76: case 0x77:
        case 0x78: case 0x79: case 0x7A: case 0x7B: case 0x7C: case 0x7D: case 0x7E: case 0x7F:
            in.op = b & 0xF; in.imm = imm_sz(rd, 1); in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz);
            in.fn = &ops::jcc; TERM(); break;
        case 0x80: case 0x81: case 0x82: case 0x83: {
            if (b == 0x82 && mode == 64) { UD(); break; }
            const bool byte = (b == 0x80 || b == 0x82);
            MODRM();
            if (byte) { in.osz = 1; BYTE_REGS(); }
            in.imm = imm_sz(rd, (b == 0x81) ? imm_len(osz) : 1);
            in.fn = tab_alu_rm_imm[byte ? 0 : si][in.op];
            break;
        }
        case 0x84: case 0x85:
            MODRM(); if (b == 0x84) { in.osz = 1; BYTE_REGS(); }
            in.fn = tab_test_rm_r[b == 0x84 ? 0 : si]; break;
        case 0x86: case 0x87:
            MODRM(); if (b == 0x86) { in.osz = 1; BYTE_REGS(); }
            in.fn = &ops::xchg; break;
        case 0x88: case 0x89:
            MODRM(); if (b == 0x88) { in.osz = 1; BYTE_REGS(); }
            in.fn = tab_mov_rm_r[b == 0x88 ? 0 : si]; break;
        case 0x8A: case 0x8B:
            MODRM(); if (b == 0x8A) { in.osz = 1; BYTE_REGS(); }
            in.fn = tab_mov_r_rm[b == 0x8A ? 0 : si]; break;
        case 0x8C:
            MODRM(); in.fn = &ops::mov_from_sreg; break;
        case 0x8D:
            MODRM(); if (!in.is_mem()) { UD(); break; }
            in.fn = &ops::lea; break;
        case 0x8E:
            MODRM(); in.osz = 2; in.fn = &ops::mov_to_sreg; TERM(); break;
        case 0x8F:
            MODRM(); in.osz = static_cast<uint8_t>(osz64);
            if (in.op != 0) { UD(); break; }
            in.fn = &ops::pop_rm; break;
        case 0x90:
            if (px.rep == 0xF3) { in.fn = &ops::pause; TERM(); break; }
            if (px.rex & 1) { in.reg = 8; in.rm = RAX; in.fn = &ops::xchg; break; }
            in.fn = &ops::nop; break;
        case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97:
            in.reg = static_cast<uint8_t>((b & 7) | ((px.rex & 1) << 3)); in.rm = RAX; in.fn = &ops::xchg; break;
        case 0x98: in.fn = &ops::cbw; break;
        case 0x99: in.fn = &ops::cwd; break;
        case 0x9A:
            if (mode == 64) { UD(); break; }
            in.imm = (osz == 2) ? rd.u16() : rd.u32(); in.imm2 = rd.u16();
            in.fn = &ops::call_far; TERM(); break;
        case 0x9B: in.fn = &ops::fwait; break;
        case 0x9C: in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::pushf; break;
        case 0x9D: in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::popf; TERM(); break;
        case 0x9E: in.fn = &ops::sahf; break;
        case 0x9F: in.fn = &ops::lahf; break;
        case 0xA0: case 0xA1: case 0xA2: case 0xA3:
            if (!(b & 1)) in.osz = 1;
            in.imm = (asz == 8) ? rd.u64() : (asz == 4 ? rd.u32() : rd.u16());
            in.op = (b >> 1) & 1;   // 0 load, 1 store
            in.fn = &ops::mov_moffs; break;
        case 0xA4: case 0xA5: case 0xA6: case 0xA7: case 0xAA: case 0xAB:
        case 0xAC: case 0xAD: case 0xAE: case 0xAF:
            if (!(b & 1)) in.osz = 1;
            in.fn = &ops::string_op; break;
        case 0xA8: in.osz = 1; in.rm = 0; in.imm = imm_sz(rd, 1); in.fn = tab_test_rm_imm[0]; break;
        case 0xA9: in.rm = 0; in.imm = imm_sz(rd, imm_len(osz)); in.fn = tab_test_rm_imm[si]; break;
        case 0xB0: case 0xB1: case 0xB2: case 0xB3: case 0xB4: case 0xB5: case 0xB6: case 0xB7:
            in.osz = 1; in.rm = byte_reg(static_cast<uint8_t>((b & 7) | ((px.rex & 1) << 3)), has_rex);
            in.imm = rd.u8(); in.fn = tab_mov_r_imm[0]; break;
        case 0xB8: case 0xB9: case 0xBA: case 0xBB: case 0xBC: case 0xBD: case 0xBE: case 0xBF:
            in.rm = static_cast<uint8_t>((b & 7) | ((px.rex & 1) << 3));
            in.imm = (osz == 8) ? rd.u64() : (osz == 4 ? rd.u32() : rd.u16());
            in.fn = tab_mov_r_imm[si]; break;
        case 0xC0: case 0xC1: case 0xD0: case 0xD1: case 0xD2: case 0xD3: {
            const bool byte = !(b & 1);
            MODRM(); if (byte) { in.osz = 1; BYTE_REGS(); }
            if (b <= 0xC1) { in.imm = rd.u8(); in.imm2 = 0; }
            else if (b <= 0xD1) { in.imm = 1; in.imm2 = 1; }
            else in.imm2 = 2;
            in.fn = &ops::shift; break;
        }
        case 0xC2: in.imm = rd.u16(); in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::ret_imm; TERM(); break;
        case 0xC3: in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::ret; TERM(); break;
        case 0xC4: case 0xC5:   // LES / LDS (32-bit mode, memory operand)
            MODRM(); if (!in.is_mem()) { UD(); break; }
            in.op = (b == 0xC4) ? SEG_ES : SEG_DS; in.fn = &ops::load_far_ptr; TERM(); break;
        case 0xC6: case 0xC7: {
            const bool byte = b == 0xC6;
            MODRM(); if (byte) { in.osz = 1; BYTE_REGS(); }
            if (in.op != 0) { UD(); break; }
            in.imm = imm_sz(rd, byte ? 1 : imm_len(osz));
            in.fn = tab_mov_rm_imm[byte ? 0 : si]; break;
        }
        case 0xC8: in.imm = rd.u16(); in.imm2 = rd.u8(); in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::enter; break;
        case 0xC9: in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::leave; break;
        case 0xCA: in.imm = rd.u16(); in.fn = &ops::retf; TERM(); break;
        case 0xCB: in.imm = 0; in.fn = &ops::retf; TERM(); break;
        case 0xCC: in.fn = &ops::int3; TERM(); break;
        case 0xCD: in.imm = rd.u8(); in.fn = &ops::int_n; TERM(); break;
        case 0xCE: if (mode == 64) { UD(); break; } in.fn = &ops::into; TERM(); break;
        case 0xCF: in.fn = &ops::iret; TERM(); break;
        case 0xD4: case 0xD5: case 0xD6: UD(); break;
        case 0xD7: in.fn = &ops::xlat; break;
        case 0xD8: case 0xD9: case 0xDA: case 0xDB: case 0xDC: case 0xDD: case 0xDE: case 0xDF:
            MODRM(); in.map = 8; in.fn = &ops::x87; break;
        case 0xE0: case 0xE1: case 0xE2: case 0xE3:
            in.op = b & 3; in.imm = imm_sz(rd, 1); in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz);
            in.fn = &ops::loop; TERM(); break;
        case 0xE4: case 0xE5:
            in.imm = rd.u8(); in.osz = (b & 1) ? static_cast<uint8_t>(osz == 2 ? 2 : 4) : 1;
            in.fn = &ops::in_imm; TERM(); break;
        case 0xE6: case 0xE7:
            in.imm = rd.u8(); in.osz = (b & 1) ? static_cast<uint8_t>(osz == 2 ? 2 : 4) : 1;
            in.fn = &ops::out_imm; TERM(); break;
        case 0xE8:
            in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz);
            in.imm = imm_sz(rd, (mode != 64 && osz == 2) ? 2 : 4); in.fn = &ops::call_rel; TERM(); break;
        case 0xE9:
            in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz);
            in.imm = imm_sz(rd, (mode != 64 && osz == 2) ? 2 : 4); in.fn = &ops::jmp_rel; TERM(); break;
        case 0xEA:
            if (mode == 64) { UD(); break; }
            in.imm = (osz == 2) ? rd.u16() : rd.u32(); in.imm2 = rd.u16();
            in.fn = &ops::jmp_far; TERM(); break;
        case 0xEB:
            in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz);
            in.imm = imm_sz(rd, 1); in.fn = &ops::jmp_rel; TERM(); break;
        case 0xEC: case 0xED:
            in.osz = (b & 1) ? static_cast<uint8_t>(osz == 2 ? 2 : 4) : 1; in.fn = &ops::in_dx; TERM(); break;
        case 0xEE: case 0xEF:
            in.osz = (b & 1) ? static_cast<uint8_t>(osz == 2 ? 2 : 4) : 1; in.fn = &ops::out_dx; TERM(); break;
        case 0xF1: in.fn = &ops::int1; TERM(); break;
        case 0xF4: in.fn = &ops::hlt; TERM(); break;
        case 0xF5: in.fn = &ops::cmc; break;
        case 0xF6: case 0xF7: {
            const bool byte = b == 0xF6;
            MODRM(); if (byte) { in.osz = 1; BYTE_REGS(); }
            if (in.op < 2) {
                in.imm = imm_sz(rd, byte ? 1 : imm_len(osz));
                in.fn = tab_test_rm_imm[byte ? 0 : si];
            } else {
                in.fn = &ops::group3;
            }
            break;
        }
        case 0xF8: in.fn = &ops::clc; break;
        case 0xF9: in.fn = &ops::stc; break;
        case 0xFA: in.fn = &ops::cli; TERM(); break;
        case 0xFB: in.fn = &ops::sti; TERM(); break;
        case 0xFC: in.fn = &ops::cld; break;
        case 0xFD: in.fn = &ops::std_; break;
        case 0xFE:
            MODRM(); in.osz = 1; BYTE_REGS();
            if (in.op > 1) { UD(); break; }
            in.fn = &ops::inc_dec; break;
        case 0xFF:
            MODRM();
            switch (in.op) {
            case 0: case 1: in.fn = &ops::inc_dec; break;
            case 2: in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz); in.fn = &ops::call_rm; TERM(); break;
            case 3: if (!in.is_mem()) { UD(); break; } in.fn = &ops::call_far_rm; TERM(); break;
            case 4: in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz); in.fn = &ops::jmp_rm; TERM(); break;
            case 5: if (!in.is_mem()) { UD(); break; } in.fn = &ops::jmp_far_rm; TERM(); break;
            case 6: in.osz = static_cast<uint8_t>(osz64); in.fn = &ops::push_rm; break;
            default: UD(); break;
            }
            break;
        default:
            UD();
            break;
        }
        goto done;
    }

    // ------------------------------------------------------------- 0F map
    b = rd.u8();
    in.opc = b;
    in.map = 1;
    if (b == 0x38 || b == 0x3A) {
        const uint8_t op3 = rd.u8();
        in.opc = op3;
        in.map = (b == 0x38) ? 2 : 3;
        MODRM();
        if (b == 0x38 && (op3 == 0xF0 || op3 == 0xF1)) {
            if (px.rep == 0xF2) {                 // CRC32
                in.op = (op3 == 0xF0) ? 1 : static_cast<uint8_t>(osz);
                if (op3 == 0xF0 && !in.is_mem()) in.rm = byte_reg(in.rm, has_rex);
                in.fn = &ops::crc32;
            } else {                               // MOVBE
                if (!in.is_mem()) { UD(); goto done; }
                in.op = op3 & 1;
                in.fn = &ops::movbe;
            }
            goto done;
        }
        if (b == 0x38 && op3 == 0x82 && px.opsz) {    // INVPCID
            in.fn = &ops::invpcid; TERM(); goto done;
        }
        if (b == 0x3A) in.imm = rd.u8();
        in.fn = &ops::sse;
        goto done;
    }

    switch (b) {
    case 0x00: MODRM(); in.fn = &ops::group6; TERM(); break;
    case 0x01: MODRM(); in.fn = &ops::group7; TERM(); break;
    case 0x02: case 0x03: MODRM(); in.op = b & 1; in.fn = &ops::lar_lsl; break;
    case 0x05: in.fn = &ops::syscall; TERM(); break;
    case 0x06: in.fn = &ops::clts; break;
    case 0x07: in.fn = &ops::sysret; TERM(); break;
    case 0x08: case 0x09: in.fn = &ops::wbinvd; break;
    case 0x0B: UD(); break;
    case 0x0D: MODRM(); in.fn = &ops::nop; break;               // PREFETCHW
    case 0x18: case 0x19: case 0x1A: case 0x1B: case 0x1C: case 0x1D: case 0x1E: case 0x1F:
        MODRM(); in.fn = &ops::nop; break;                        // hint NOPs / ENDBR64
    case 0x20: case 0x21: case 0x22: case 0x23: {
        // MOV to/from CR/DR: the mod field is ignored, operands are always registers
        const uint8_t m = rd.u8();
        in.reg = static_cast<uint8_t>(((m >> 3) & 7) | ((px.rex & 4) << 1));
        in.rm = static_cast<uint8_t>((m & 7) | ((px.rex & 1) << 3));
        if (px.lock && (b == 0x20 || b == 0x22) && in.reg == 0) in.reg = 8;   // LOCK MOV CR0 = CR8
        if (b == 0x20) in.fn = &ops::mov_from_cr;
        else if (b == 0x21) in.fn = &ops::mov_from_dr;
        else if (b == 0x22) { in.fn = &ops::mov_to_cr; TERM(); }
        else { in.fn = &ops::mov_to_dr; TERM(); }
        break;
    }
    case 0x30: in.fn = &ops::wrmsr; TERM(); break;
    case 0x31: in.fn = &ops::rdtsc; TERM(); break;
    case 0x32: in.fn = &ops::rdmsr; break;
    case 0x33: in.fn = &ops::rdpmc; break;
    case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x46: case 0x47:
    case 0x48: case 0x49: case 0x4A: case 0x4B: case 0x4C: case 0x4D: case 0x4E: case 0x4F:
        MODRM(); in.op = b & 0xF; in.fn = &ops::cmovcc; break;
    case 0x77: in.fn = &ops::nop; break;                          // EMMS
    case 0x80: case 0x81: case 0x82: case 0x83: case 0x84: case 0x85: case 0x86: case 0x87:
    case 0x88: case 0x89: case 0x8A: case 0x8B: case 0x8C: case 0x8D: case 0x8E: case 0x8F:
        in.op = b & 0xF; in.osz = static_cast<uint8_t>(mode == 64 ? 8 : osz);
        in.imm = imm_sz(rd, (mode != 64 && osz == 2) ? 2 : 4); in.fn = &ops::jcc; TERM(); break;
    case 0x90: case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97:
    case 0x98: case 0x99: case 0x9A: case 0x9B: case 0x9C: case 0x9D: case 0x9E: case 0x9F: {
        const uint8_t cc = b & 0xF;
        MODRM(); in.osz = 1; BYTE_REGS(); in.op = cc; in.fn = &ops::setcc; break;
    }
    case 0xA0: in.osz = static_cast<uint8_t>(osz64); in.op = SEG_FS; in.fn = &ops::push_sreg; break;
    case 0xA1: in.osz = static_cast<uint8_t>(osz64); in.op = SEG_FS; in.fn = &ops::pop_sreg; TERM(); break;
    case 0xA2: in.fn = &ops::cpuid; break;
    case 0xA3: MODRM(); in.op = 0; in.imm2 = 0; in.fn = &ops::bt; break;
    case 0xA4: MODRM(); in.imm = rd.u8(); in.op = 0; in.imm2 = 0; in.fn = &ops::shld_shrd; break;
    case 0xA5: MODRM(); in.op = 0; in.imm2 = 2; in.fn = &ops::shld_shrd; break;
    case 0xA8: in.osz = static_cast<uint8_t>(osz64); in.op = SEG_GS; in.fn = &ops::push_sreg; break;
    case 0xA9: in.osz = static_cast<uint8_t>(osz64); in.op = SEG_GS; in.fn = &ops::pop_sreg; TERM(); break;
    case 0xAB: MODRM(); in.op = 1; in.imm2 = 0; in.fn = &ops::bt; break;
    case 0xAC: MODRM(); in.imm = rd.u8(); in.op = 1; in.imm2 = 0; in.fn = &ops::shld_shrd; break;
    case 0xAD: MODRM(); in.op = 1; in.imm2 = 2; in.fn = &ops::shld_shrd; break;
    case 0xAE: MODRM(); in.fn = &ops::group15; break;
    case 0xAF: MODRM(); in.imm2 = 0; in.fn = &ops::imul2; break;
    case 0xB0: case 0xB1:
        MODRM(); if (b == 0xB0) { in.osz = 1; BYTE_REGS(); }
        in.fn = &ops::cmpxchg; break;
    case 0xB2: MODRM(); if (!in.is_mem()) { UD(); break; } in.op = SEG_SS; in.fn = &ops::load_far_ptr; TERM(); break;
    case 0xB3: MODRM(); in.op = 2; in.imm2 = 0; in.fn = &ops::bt; break;
    case 0xB4: MODRM(); if (!in.is_mem()) { UD(); break; } in.op = SEG_FS; in.fn = &ops::load_far_ptr; TERM(); break;
    case 0xB5: MODRM(); if (!in.is_mem()) { UD(); break; } in.op = SEG_GS; in.fn = &ops::load_far_ptr; TERM(); break;
    case 0xB6: case 0xB7: {
        const uint8_t src = (b == 0xB6) ? 1 : 2;
        MODRM(); if (src == 1 && !in.is_mem()) in.rm = byte_reg(in.rm, has_rex);
        in.imm2 = src; in.fn = &ops::movzx; break;
    }
    case 0xB8:
        if (px.rep != 0xF3) { UD(); break; }
        MODRM(); in.op = 4; in.fn = &ops::bitscan; break;          // POPCNT
    case 0xB9: case 0xFF: UD(); break;                             // UD1 / UD0
    case 0xBA: {
        MODRM(); in.imm = rd.u8(); in.imm2 = 1;
        if (in.op < 4) { UD(); break; }
        in.op = static_cast<uint8_t>(in.op - 4);
        in.fn = &ops::bt; break;
    }
    case 0xBB: MODRM(); in.op = 3; in.imm2 = 0; in.fn = &ops::bt; break;
    case 0xBC: MODRM(); in.op = (px.rep == 0xF3) ? 2 : 0; in.fn = &ops::bitscan; break;
    case 0xBD: MODRM(); in.op = (px.rep == 0xF3) ? 3 : 1; in.fn = &ops::bitscan; break;
    case 0xBE: case 0xBF: {
        const uint8_t src = (b == 0xBE) ? 1 : 2;
        MODRM(); if (src == 1 && !in.is_mem()) in.rm = byte_reg(in.rm, has_rex);
        in.imm2 = src; in.fn = &ops::movsx; break;
    }
    case 0xC0: case 0xC1:
        MODRM(); if (b == 0xC0) { in.osz = 1; BYTE_REGS(); }
        in.fn = &ops::xadd; break;
    case 0xC3: MODRM(); if (!in.is_mem()) { UD(); break; } in.fn = tab_mov_rm_r[si]; break;   // MOVNTI
    case 0xC7:
        MODRM();
        if (in.op == 1 && in.is_mem()) { in.fn = (osz == 8) ? &ops::cmpxchg16b : &ops::cmpxchg8b; break; }
        if ((in.op == 6 || in.op == 7) && !in.is_mem()) {
            if (px.rep == 0xF3 && in.op == 7) { in.fn = &ops::rdtscp; in.op = 0xFF; break; }  // RDPID
            in.fn = &ops::rdrand; break;
        }
        UD(); break;
    case 0xC8: case 0xC9: case 0xCA: case 0xCB: case 0xCC: case 0xCD: case 0xCE: case 0xCF:
        in.rm = static_cast<uint8_t>((b & 7) | ((px.rex & 1) << 3)); in.fn = &ops::bswap; break;
    default:
        if (is_sse_0f(b)) {
            MODRM();
            if (sse0f_has_imm8(b)) in.imm = rd.u8();
            in.fn = &ops::sse;
        } else {
            UD();
        }
        break;
    }

done:
    if (rd.short_read) return DecodeStatus::NeedMore;
    if (rd.pos > 15) { in.fn = &ops::ud; in.flags |= IF_TERM; rd.pos = 15; }
    in.len = static_cast<uint8_t>(rd.pos);
    return DecodeStatus::Ok;
}

// ---------------------------------------------------------------------------
// Spin-loop detection

namespace {

uint32_t reg_bit(uint8_t r) {
    if (r == NOREG || r == REG_RIP) return 0;
    if (r >= 16 && r < 20) r = static_cast<uint8_t>(r - 16);   // AH..BH
    return r < 16 ? (1u << r) : 0;
}
uint32_t addr_regs(const Insn& i) { return reg_bit(i.base) | reg_bit(i.index); }
uint32_t src_rm(const Insn& i) { return i.is_mem() ? addr_regs(i) : reg_bit(i.rm); }

template <size_t N>
bool find_op(const Handler (&tab)[4][N], Handler fn, int& op) {
    for (int s = 0; s < 4; ++s)
        for (size_t k = 0; k < N; ++k)
            if (tab[s][k] == fn) { op = static_cast<int>(k); return true; }
    return false;
}
template <size_t N>
bool in_tab(const Handler (&tab)[N], Handler fn) {
    for (size_t k = 0; k < N; ++k) if (tab[k] == fn) return true;
    return false;
}

// Registers read / written by a loop-body instruction. False if the
// instruction is not known to be free of side effects (stores, I/O, ...).
bool insn_rw(const Insn& i, uint32_t& rd, uint32_t& wr) {
    rd = wr = 0;
    const Handler fn = i.fn;
    int op = 0;
    if (fn == &ops::nop || fn == &ops::pause) return true;
    if (in_tab(tab_mov_r_imm, fn)) { wr = reg_bit(i.rm); return true; }
    if (in_tab(tab_mov_r_rm, fn) || fn == &ops::movzx || fn == &ops::movsx || fn == &ops::movsxd) {
        rd = src_rm(i);
        wr = reg_bit(i.reg);
        return true;
    }
    if (fn == &ops::lea) { rd = addr_regs(i); wr = reg_bit(i.reg); return true; }
    if (fn == &ops::mov_moffs) { if (i.op != 0) return false; wr = reg_bit(RAX); return true; }
    if (in_tab(tab_test_rm_r, fn)) { rd = reg_bit(i.reg) | src_rm(i); return true; }
    if (in_tab(tab_test_rm_imm, fn)) { rd = src_rm(i); return true; }
    if (fn == &ops::bt) { if (i.op != 0) return false; rd = src_rm(i) | (i.imm2 ? 0 : reg_bit(i.reg)); return true; }
    const bool zero_idiom_rr = !i.is_mem() && i.rm == i.reg;
    if (find_op(tab_alu_r_rm, fn, op)) {        // reg = reg op r/m
        if (op == ALU_ADC || op == ALU_SBB) return false;
        if (op == ALU_CMP) { rd = reg_bit(i.reg) | src_rm(i); return true; }
        if ((op == ALU_XOR || op == ALU_SUB) && zero_idiom_rr) { wr = reg_bit(i.reg); return true; }
        rd = reg_bit(i.reg) | src_rm(i);
        wr = reg_bit(i.reg);
        return true;
    }
    if (find_op(tab_alu_rm_r, fn, op)) {        // r/m = r/m op reg
        if (op == ALU_ADC || op == ALU_SBB) return false;
        if (op == ALU_CMP) { rd = reg_bit(i.reg) | src_rm(i); return true; }
        if (i.is_mem()) return false;
        if ((op == ALU_XOR || op == ALU_SUB) && zero_idiom_rr) { wr = reg_bit(i.rm); return true; }
        rd = reg_bit(i.reg) | reg_bit(i.rm);
        wr = reg_bit(i.rm);
        return true;
    }
    if (find_op(tab_alu_rm_imm, fn, op)) {      // r/m = r/m op imm
        if (op == ALU_ADC || op == ALU_SBB) return false;
        if (op == ALU_CMP) { rd = src_rm(i); return true; }
        if (i.is_mem()) return false;
        rd = reg_bit(i.rm);
        wr = reg_bit(i.rm);
        return true;
    }
    return false;
}

} // namespace

SpinKind classify_spin_loop(const Insn* in, uint32_t n) {
    if (n == 0 || n > 16) return SpinKind::None;
    const Insn& last = in[n - 1];
    if (last.fn != &ops::jcc && last.fn != &ops::jmp_rel) return SpinKind::None;
    int64_t len = 0;
    for (uint32_t k = 0; k < n; ++k) len += in[k].len;
    if (static_cast<int64_t>(last.imm) != -len) return SpinKind::None;   // must branch back to the block start
    uint32_t rd[16], wr[16], written = 0;
    bool reads_memory = false;
    for (uint32_t k = 0; k + 1 < n; ++k) {
        if (!insn_rw(in[k], rd[k], wr[k])) return SpinKind::None;
        written |= wr[k];
        if ((in[k].is_mem() && in[k].fn != &ops::lea) || in[k].fn == &ops::mov_moffs) reads_memory = true;
    }
    // Every register the body reads must be loop-invariant or produced earlier
    // in the same iteration; then an iteration only depends on memory, and
    // repeating it changes nothing until another agent writes memory.
    uint32_t defined = 0;
    for (uint32_t k = 0; k + 1 < n; ++k) {
        if (rd[k] & written & ~defined) return SpinKind::None;
        defined |= wr[k];
    }
    return reads_memory ? SpinKind::MemoryPoll : SpinKind::Idle;
}

} // namespace rtos_sim::x86

// Integer, control-flow and string instruction handlers.

#include "x86_internal.hpp"

#include <random>

namespace rtos_sim::x86 {

void raise_fault(uint8_t vector) { throw CpuFault{vector, false, 0}; }
void raise_fault(uint8_t vector, uint32_t error) { throw CpuFault{vector, true, error}; }

// ---------------------------------------------------------------------------
// Lazy flags

bool Cpu::of() {
    const uint64_t sb = sign_for(lf_sz);
    switch (lf_op) {
    case LF_ADD: return ((lf_dst ^ lf_res) & (lf_src ^ lf_res)) & sb;
    case LF_SUB: return ((lf_dst ^ lf_src) & (lf_dst ^ lf_res)) & sb;
    case LF_LOGIC: return false;
    case LF_INC: return lf_res == sb;
    case LF_DEC: return lf_dst == sb;
    default: return rflags & F_OF;
    }
}

bool Cpu::pf() const {
    if (lf_op == LF_EAGER) return rflags & F_PF;
    return parity8(lf_res);
}

void Cpu::materialize() {
    if (lf_op == LF_EAGER) return;
    uint64_t f = 0;
    if (cf()) f |= F_CF;
    if (parity8(lf_res)) f |= F_PF;
    if (lf_op != LF_LOGIC && ((lf_dst ^ lf_src ^ lf_res) & 0x10)) f |= F_AF;
    if (lf_res == 0) f |= F_ZF;
    if (lf_res & sign_for(lf_sz)) f |= F_SF;
    if (of()) f |= F_OF;
    rflags = (rflags & ~F_ARITH) | f;
    lf_op = LF_EAGER;
}

uint64_t Cpu::flags() {
    materialize();
    return rflags | 2;
}

void Cpu::set_flags(uint64_t f) {
    rflags = (f | 2) & ~(1ull << 3 | 1ull << 5 | 1ull << 15) & 0x3FFFFFull;
    lf_op = LF_EAGER;
}

namespace ops {

// ---------------------------------------------------------------------------
// Misc

void ud(Cpu& c, const Insn& i) {
    (void)i;
    raise_ud();
}

void nop(Cpu&, const Insn&) {}

void hlt(Cpu& c, const Insn&) {
    if (c.cpl != 0) raise_gp(0);
    c.halted = true;
    c.stop_block = true;
}

void pause(Cpu& c, const Insn&) {
    if (c.m->config().spin_yield) {
        ++c.m->stat_yields;
        c.m->yield(c);
    }
}

void int3(Cpu& c, const Insn&) { deliver_interrupt(c, EX_BP, false, 0, true, false); }
void int1(Cpu& c, const Insn&) { deliver_interrupt(c, EX_DB, false, 0, false, false); }
void int_n(Cpu& c, const Insn& i) { deliver_interrupt(c, static_cast<uint8_t>(i.imm), false, 0, true, false); }
void into(Cpu& c, const Insn&) {
    if (c.of()) deliver_interrupt(c, EX_OF, false, 0, true, false);
}

void cmc(Cpu& c, const Insn&) { c.materialize(); c.rflags ^= F_CF; }
void clc(Cpu& c, const Insn&) { c.materialize(); c.rflags &= ~F_CF; }
void stc(Cpu& c, const Insn&) { c.materialize(); c.rflags |= F_CF; }
void cld(Cpu& c, const Insn&) { c.rflags &= ~F_DF; }
void std_(Cpu& c, const Insn&) { c.rflags |= F_DF; }

static bool iopl_ok(const Cpu& c) {
    if (!(c.cr0 & CR0_PE)) return true;
    return c.cpl <= ((c.rflags >> 12) & 3);
}

void cli(Cpu& c, const Insn&) {
    if (!iopl_ok(c)) raise_gp(0);
    c.rflags &= ~F_IF;
}

void sti(Cpu& c, const Insn&) {
    if (!iopl_ok(c)) raise_gp(0);
    if (!(c.rflags & F_IF)) c.irq_shadow = true;
    c.rflags |= F_IF;
}

void lahf(Cpu& c, const Insn&) {
    const uint64_t f = c.flags();
    c.set<1>(16 + 0, (f & 0xD5) | 2);   // AH
}

void sahf(Cpu& c, const Insn&) {
    c.materialize();
    const uint64_t ah = c.get<1>(16 + 0);
    c.rflags = (c.rflags & ~(F_SF | F_ZF | F_AF | F_PF | F_CF)) | (ah & (F_SF | F_ZF | F_AF | F_PF | F_CF));
}

void pushf(Cpu& c, const Insn& i) {
    const uint64_t f = c.flags() & ~(F_VM | F_RF);
    push_n(c, i.osz, f);
}

void popf(Cpu& c, const Insn& i) {
    const uint64_t v = pop_n(c, i.osz);
    uint64_t mask = F_ARITH | F_TF | F_DF | F_NT | F_AC | F_ID;
    const uint64_t iopl = (c.rflags >> 12) & 3;
    if (!(c.cr0 & CR0_PE) || c.cpl == 0) mask |= F_IOPL | F_IF;
    else if (c.cpl <= iopl) mask |= F_IF;
    if (i.osz == 2) mask &= 0xFFFF;
    const uint64_t old = c.flags();
    c.set_flags((old & ~mask) | (v & mask));
}

void cbw(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: c.set<2>(RAX, static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(c.r[RAX])))); break;
    case 4: c.set<4>(RAX, static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(c.r[RAX])))); break;
    default: c.r[RAX] = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(c.r[RAX]))); break;
    }
}

void cwd(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: c.set<2>(RDX, (c.r[RAX] & 0x8000) ? 0xFFFF : 0); break;
    case 4: c.set<4>(RDX, (c.r[RAX] & 0x80000000u) ? 0xFFFFFFFFu : 0); break;
    default: c.r[RDX] = (c.r[RAX] >> 63) ? ~0ull : 0; break;
    }
}

void xlat(Cpu& c, const Insn& i) {
    uint64_t a = c.r[RBX] + (c.r[RAX] & 0xFF);
    if (i.asz == 4) a = static_cast<uint32_t>(a);
    else if (i.asz == 2) a = static_cast<uint16_t>(a);
    c.set<1>(RAX, c.rd<1>(a + c.segbase[i.seg]));
}

void enter(Cpu& c, const Insn& i) {
    const int s = i.osz;
    const uint32_t size = static_cast<uint32_t>(i.imm & 0xFFFF);
    const uint32_t level = i.imm2 & 31;
    push_n(c, s, c.r[RBP]);
    const uint64_t frame = c.r[RSP];
    if (level > 0) {
        uint64_t bp = c.r[RBP];
        for (uint32_t k = 1; k < level; ++k) {
            bp -= s;
            const uint64_t v = (s == 8) ? c.rd<8>(bp) : (s == 4 ? c.rd<4>(c.segbase[SEG_SS] + (bp & 0xFFFFFFFF)) : c.rd<2>(c.segbase[SEG_SS] + (bp & 0xFFFF)));
            push_n(c, s, v);
        }
        push_n(c, s, frame);
    }
    if (s == 2) c.set<2>(RBP, frame);
    else if (s == 4) c.set<4>(RBP, frame);
    else c.r[RBP] = frame;
    const uint64_t mask = stack_mask(c);
    c.r[RSP] = (c.r[RSP] & ~mask) | ((c.r[RSP] - size) & mask);
}

void leave(Cpu& c, const Insn& i) {
    const uint64_t mask = stack_mask(c);
    c.r[RSP] = (c.r[RSP] & ~mask) | (c.r[RBP] & mask);
    const uint64_t v = pop_n(c, i.osz);
    if (i.osz == 2) c.set<2>(RBP, v);
    else if (i.osz == 4) c.set<4>(RBP, v);
    else c.r[RBP] = v;
}

// ---------------------------------------------------------------------------
// Control flow

void jmp_rel(Cpu& c, const Insn& i) { branch_to(c, c.rip + i.imm, i.osz); }

void jcc(Cpu& c, const Insn& i) {
    if (c.cond(i.op)) branch_to(c, c.rip + i.imm, i.osz);
}

void call_rel(Cpu& c, const Insn& i) {
    push_n(c, i.osz, c.rip);
    branch_to(c, c.rip + i.imm, i.osz);
}

static uint64_t read_target(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: return rd_rm<2>(c, i);
    case 4: return rd_rm<4>(c, i);
    default: return rd_rm<8>(c, i);
    }
}

void jmp_rm(Cpu& c, const Insn& i) { branch_to(c, read_target(c, i), i.osz); }

void call_rm(Cpu& c, const Insn& i) {
    const uint64_t t = read_target(c, i);
    push_n(c, i.osz, c.rip);
    branch_to(c, t, i.osz);
}

void ret(Cpu& c, const Insn& i) { branch_to(c, pop_n(c, i.osz), i.osz); }

void ret_imm(Cpu& c, const Insn& i) {
    const uint64_t t = pop_n(c, i.osz);
    const uint64_t mask = stack_mask(c);
    c.r[RSP] = (c.r[RSP] & ~mask) | ((c.r[RSP] + i.imm) & mask);
    branch_to(c, t, i.osz);
}

void loop(Cpu& c, const Insn& i) {
    const uint64_t amask = mask_for(i.asz);
    uint64_t cnt = c.r[RCX] & amask;
    bool take;
    if (i.op == 3) {
        take = cnt == 0;
    } else {
        cnt = (cnt - 1) & amask;
        if (i.asz == 8) c.r[RCX] = cnt;
        else if (i.asz == 4) c.r[RCX] = cnt;           // writes ECX, zero-extends
        else c.set<2>(RCX, cnt);
        take = cnt != 0;
        if (i.op == 0) take = take && !c.zf();
        else if (i.op == 1) take = take && c.zf();
    }
    if (take) branch_to(c, c.rip + i.imm, i.osz);
}

void setcc(Cpu& c, const Insn& i) { wr_rm<1>(c, i, c.cond(i.op) ? 1 : 0); }

void cmovcc(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: { const uint64_t v = rd_rm<2>(c, i); if (c.cond(i.op)) c.set<2>(i.reg, v); break; }
    case 4: { const uint64_t v = rd_rm<4>(c, i); c.set<4>(i.reg, c.cond(i.op) ? v : c.get<4>(i.reg)); break; }
    default: { const uint64_t v = rd_rm<8>(c, i); if (c.cond(i.op)) c.r[i.reg] = v; break; }
    }
}

// ---------------------------------------------------------------------------
// Port I/O

static void set_acc(Cpu& c, int size, uint64_t v) {
    if (size == 1) c.set<1>(RAX, v);
    else if (size == 2) c.set<2>(RAX, v);
    else c.set<4>(RAX, v);
}

void in_imm(Cpu& c, const Insn& i) {
    const uint16_t port = static_cast<uint16_t>(i.imm);
    check_io_permission(c, port, i.osz);
    set_acc(c, i.osz, c.m->io_read(&c, port, i.osz));
}

void in_dx(Cpu& c, const Insn& i) {
    const uint16_t port = static_cast<uint16_t>(c.r[RDX]);
    check_io_permission(c, port, i.osz);
    set_acc(c, i.osz, c.m->io_read(&c, port, i.osz));
}

void out_imm(Cpu& c, const Insn& i) {
    const uint16_t port = static_cast<uint16_t>(i.imm);
    check_io_permission(c, port, i.osz);
    c.m->io_write(&c, port, i.osz, static_cast<uint32_t>(c.r[RAX] & mask_for(i.osz)));
}

void out_dx(Cpu& c, const Insn& i) {
    const uint16_t port = static_cast<uint16_t>(c.r[RDX]);
    check_io_permission(c, port, i.osz);
    c.m->io_write(&c, port, i.osz, static_cast<uint32_t>(c.r[RAX] & mask_for(i.osz)));
}

// ---------------------------------------------------------------------------
// String instructions

namespace {

inline uint64_t mem_rd(Cpu& c, uint64_t la, int s) {
    switch (s) {
    case 1: return c.rd<1>(la);
    case 2: return c.rd<2>(la);
    case 4: return c.rd<4>(la);
    default: return c.rd<8>(la);
    }
}
inline void mem_wr(Cpu& c, uint64_t la, int s, uint64_t v) {
    switch (s) {
    case 1: c.wr<1>(la, v); break;
    case 2: c.wr<2>(la, v); break;
    case 4: c.wr<4>(la, v); break;
    default: c.wr<8>(la, v); break;
    }
}

// Host pointer to RAM backing linear address la (whole page), nullptr for MMIO.
// For writes, code on the page is invalidated first.
uint8_t* host_page(Cpu& c, uint64_t la, bool write) {
    const uint64_t phys = c.translate(la, write ? 1 : 0, c.cpl == 3) & ~0xFFFull;
    uint8_t* p = c.m->ram_ptr(phys);
    if (!p) return nullptr;
    if (write) {
        const uint32_t idx = c.m->ram_page_index(phys);
        if (c.m->is_code_page(idx)) c.m->invalidate_code_page(idx);
    }
    return p;
}

// A REP string instruction is interruptible between iterations: when its time
// runs past the end of the core's slice, stop with RCX/RSI/RDI updated and RIP
// still on the instruction, so pending device events and interrupts are taken
// before it resumes (otherwise a 77 MB REP STOSB would hide ~5 ms of timer ticks).
void rep_interrupt(Cpu& c) {
    c.rip = c.ip_start;
    c.stop_block = true;
}

void string_compare_flags(Cpu& c, int s, uint64_t a, uint64_t b) {
    switch (s) {
    case 1: alu<1, ALU_CMP>(c, a, b); break;
    case 2: alu<2, ALU_CMP>(c, a, b); break;
    case 4: alu<4, ALU_CMP>(c, a, b); break;
    default: alu<8, ALU_CMP>(c, a, b); break;
    }
}

} // namespace

void string_op(Cpu& c, const Insn& i) {
    const int s = i.osz;
    const uint64_t amask = mask_for(i.asz);
    const bool rep = i.flags & (IF_REP | IF_REPNE);
    const int64_t step = (c.rflags & F_DF) ? -s : s;
    const uint64_t src_base = c.segbase[i.seg];
    const uint64_t dst_base = c.segbase[SEG_ES];
    const uint8_t opc = i.opc;

    auto get_reg = [&](uint8_t r) { return c.r[r] & amask; };
    auto set_reg = [&](uint8_t r, uint64_t v) {
        if (i.asz == 8) c.r[r] = v;
        else if (i.asz == 4) c.r[r] = static_cast<uint32_t>(v);
        else c.set<2>(r, v);
    };

    uint64_t count = rep ? get_reg(RCX) : 1;
    if (count == 0) return;

    // Fast paths: forward REP MOVS / REP STOS in flat 64-bit mode
    if (rep && step > 0 && i.asz == 8 && (opc == 0xA4 || opc == 0xA5 || opc == 0xAA || opc == 0xAB)) {
        const bool movs = opc <= 0xA5;
        const uint64_t pattern = c.r[RAX];
        while (count > 0) {
            uint64_t dst = c.r[RDI] + dst_base;
            uint64_t src = c.r[RSI] + src_base;
            uint64_t bytes = count * s;
            const uint64_t dst_room = 0x1000 - (dst & 0xFFF);
            if (bytes > dst_room) bytes = dst_room;
            if (movs) {
                const uint64_t src_room = 0x1000 - (src & 0xFFF);
                if (bytes > src_room) bytes = src_room;
            }
            bytes -= bytes % s;
            uint8_t* dp = (bytes != 0) ? host_page(c, dst, true) : nullptr;
            const uint8_t* sp = (dp && movs) ? host_page(c, src, false) : nullptr;
            if (!dp || (movs && !sp) || (movs && dst > src && dst - src < bytes) || (movs && dst == src)) {
                // MMIO, element-misaligned page split or overlapping copy: one element at a time
                const uint64_t v = movs ? mem_rd(c, src, s) : pattern;
                mem_wr(c, dst, s, v);
                c.r[RDI] += s;
                if (movs) c.r[RSI] += s;
                --count;
                c.r[RCX] = count;
                continue;
            }
            dp += dst & 0xFFF;
            if (movs) {
                std::memmove(dp, sp + (src & 0xFFF), bytes);
            } else if (s == 1) {
                std::memset(dp, static_cast<int>(pattern & 0xFF), bytes);
            } else {
                for (uint64_t k = 0; k < bytes; k += s) std::memcpy(dp + k, &pattern, s);
            }
            const uint64_t n = bytes / s;
            c.r[RDI] += bytes;
            if (movs) c.r[RSI] += bytes;
            count -= n;
            c.r[RCX] = count;
            c.cycles += n >> 3;
            if (count && X86_UNLIKELY(c.cycles >= c.slice_end)) {
                rep_interrupt(c);
                return;
            }
        }
        return;
    }

    uint32_t chunk = 0;
    while (count > 0) {
        if (rep && X86_UNLIKELY(++chunk == 4096)) {   // keep long REPs interruptible
            chunk = 0;
            c.cycles += 4096 / 4;
            if (c.cycles >= c.slice_end) {
                rep_interrupt(c);
                return;
            }
        }
        switch (opc) {
        case 0xA4: case 0xA5: {   // MOVS
            const uint64_t v = mem_rd(c, (get_reg(RSI) + src_base), s);
            mem_wr(c, get_reg(RDI) + dst_base, s, v);
            set_reg(RSI, get_reg(RSI) + step);
            set_reg(RDI, get_reg(RDI) + step);
            break;
        }
        case 0xAA: case 0xAB:     // STOS
            mem_wr(c, get_reg(RDI) + dst_base, s, c.r[RAX] & mask_for(s));
            set_reg(RDI, get_reg(RDI) + step);
            break;
        case 0xAC: case 0xAD: {   // LODS
            const uint64_t v = mem_rd(c, get_reg(RSI) + src_base, s);
            if (s == 1) c.set<1>(RAX, v); else if (s == 2) c.set<2>(RAX, v);
            else if (s == 4) c.set<4>(RAX, v); else c.r[RAX] = v;
            set_reg(RSI, get_reg(RSI) + step);
            break;
        }
        case 0xA6: case 0xA7: {   // CMPS
            const uint64_t a = mem_rd(c, get_reg(RSI) + src_base, s);
            const uint64_t b = mem_rd(c, get_reg(RDI) + dst_base, s);
            string_compare_flags(c, s, a, b);
            set_reg(RSI, get_reg(RSI) + step);
            set_reg(RDI, get_reg(RDI) + step);
            break;
        }
        case 0xAE: case 0xAF: {   // SCAS
            const uint64_t b = mem_rd(c, get_reg(RDI) + dst_base, s);
            string_compare_flags(c, s, c.r[RAX] & mask_for(s), b);
            set_reg(RDI, get_reg(RDI) + step);
            break;
        }
        case 0x6C: case 0x6D: {   // INS
            const uint16_t port = static_cast<uint16_t>(c.r[RDX]);
            check_io_permission(c, port, s);
            mem_wr(c, get_reg(RDI) + dst_base, s, c.m->io_read(&c, port, s));
            set_reg(RDI, get_reg(RDI) + step);
            break;
        }
        case 0x6E: case 0x6F: {   // OUTS
            const uint16_t port = static_cast<uint16_t>(c.r[RDX]);
            check_io_permission(c, port, s);
            c.m->io_write(&c, port, s, static_cast<uint32_t>(mem_rd(c, get_reg(RSI) + src_base, s)));
            set_reg(RSI, get_reg(RSI) + step);
            break;
        }
        default:
            raise_ud();
        }
        if (!rep) return;
        --count;
        set_reg(RCX, count);
        if (opc == 0xA6 || opc == 0xA7 || opc == 0xAE || opc == 0xAF) {
            const bool z = c.zf();
            if ((i.flags & IF_REP) && !z) return;
            if ((i.flags & IF_REPNE) && z) return;
        }
        if ((count & 0xFF) == 0) c.cycles += 32;
    }
}

void mov_moffs(Cpu& c, const Insn& i) {
    uint64_t a = i.imm;
    if (i.asz == 4) a = static_cast<uint32_t>(a);
    else if (i.asz == 2) a = static_cast<uint16_t>(a);
    a += c.segbase[i.seg];
    if (i.op == 0) {
        const uint64_t v = mem_rd(c, a, i.osz);
        if (i.osz == 1) c.set<1>(RAX, v); else if (i.osz == 2) c.set<2>(RAX, v);
        else if (i.osz == 4) c.set<4>(RAX, v); else c.r[RAX] = v;
    } else {
        mem_wr(c, a, i.osz, c.r[RAX] & mask_for(i.osz));
    }
}

// ---------------------------------------------------------------------------
// Group 3: NOT NEG MUL IMUL DIV IDIV

template <int S> static void group3_impl(Cpu& c, const Insn& i) {
    constexpr uint64_t M = size_mask<S>();
    constexpr int BITS = S * 8;
    switch (i.op) {
    case 2: {   // NOT
        if (!i.is_mem()) { c.set<S>(i.rm, ~c.get<S>(i.rm)); return; }
        const uint64_t a = ea(c, i);
        c.wr<S>(a, ~c.rd<S>(a));
        return;
    }
    case 3: {   // NEG
        if (!i.is_mem()) { c.set<S>(i.rm, alu<S, ALU_SUB>(c, 0, c.get<S>(i.rm))); return; }
        const uint64_t a = ea(c, i);
        const uint64_t r = alu<S, ALU_SUB>(c, 0, c.rd<S>(a));
        c.wr<S>(a, r);
        return;
    }
    default: break;
    }
    const uint64_t src = rd_rm<S>(c, i);
    const uint64_t acc = c.r[RAX] & M;
    if (i.op == 4 || i.op == 5) {   // MUL / IMUL
        uint64_t lo, hi;
        bool overflow;
        if (i.op == 4) {
            const u128 p = static_cast<u128>(acc) * static_cast<u128>(src);
            lo = static_cast<uint64_t>(p) & M;
            hi = static_cast<uint64_t>(p >> BITS) & M;
            if constexpr (S == 8) hi = static_cast<uint64_t>(p >> 64);
            overflow = hi != 0;
        } else {
            const s128 p = static_cast<s128>(sext(acc, S)) * static_cast<s128>(sext(src, S));
            lo = static_cast<uint64_t>(p) & M;
            if constexpr (S == 8) hi = static_cast<uint64_t>(static_cast<u128>(p) >> 64);
            else hi = static_cast<uint64_t>(p >> BITS) & M;
            overflow = static_cast<s128>(sext(lo, S)) != p;
        }
        if constexpr (S == 1) {
            c.set<2>(RAX, (hi << 8) | lo);
        } else {
            c.set<S>(RAX, lo);
            c.set<S>(RDX, hi);
        }
        uint64_t f = szp_flags<S>(lo);
        if (overflow) f |= F_CF | F_OF;
        set_eager_flags(c, f);
        return;
    }
    // DIV / IDIV
    if (src == 0) raise_fault(EX_DE);
    if (i.op == 6) {
        u128 dividend;
        if constexpr (S == 1) dividend = c.r[RAX] & 0xFFFF;
        else dividend = (static_cast<u128>(c.r[RDX] & M) << BITS) | acc;
        const u128 q = dividend / src;
        const u128 r = dividend % src;
        if (q > M) raise_fault(EX_DE);
        if constexpr (S == 1) c.set<2>(RAX, (static_cast<uint64_t>(r) << 8) | static_cast<uint64_t>(q));
        else { c.set<S>(RAX, static_cast<uint64_t>(q)); c.set<S>(RDX, static_cast<uint64_t>(r)); }
    } else {
        s128 dividend;
        if constexpr (S == 1) dividend = static_cast<int16_t>(c.r[RAX] & 0xFFFF);
        else if constexpr (S == 8) dividend = static_cast<s128>((static_cast<u128>(c.r[RDX]) << 64) | acc);
        else dividend = static_cast<s128>(static_cast<int64_t>(((c.r[RDX] & M) << BITS) | acc) << (64 - 2 * BITS) >> (64 - 2 * BITS));
        const s128 d = sext(src, S);
        const s128 q = dividend / d;
        const s128 r = dividend % d;
        const s128 qmax = static_cast<s128>(static_cast<int64_t>(sign_bit<S>() - 1));
        const s128 qmin = -qmax - 1;
        if (q > qmax || q < qmin) raise_fault(EX_DE);
        if constexpr (S == 1) c.set<2>(RAX, ((static_cast<uint64_t>(r) & 0xFF) << 8) | (static_cast<uint64_t>(q) & 0xFF));
        else { c.set<S>(RAX, static_cast<uint64_t>(q)); c.set<S>(RDX, static_cast<uint64_t>(r)); }
    }
}

void group3(Cpu& c, const Insn& i) { X86_SIZE_DISPATCH(i.osz, group3_impl, c, i); }

// ---------------------------------------------------------------------------
// Shifts and rotates

template <int S> static void shift_impl(Cpu& c, const Insn& i) {
    constexpr int BITS = S * 8;
    constexpr uint64_t M = size_mask<S>();
    uint64_t count = (i.imm2 == 2) ? (c.r[RCX] & 0xFF) : (i.imm2 == 1 ? 1 : i.imm);
    count &= (S == 8) ? 0x3F : 0x1F;
    const bool mem = i.is_mem();
    const uint64_t a = mem ? ea(c, i) : 0;
    const uint64_t v = mem ? c.rd<S>(a) : c.get<S>(i.rm);
    if (count == 0) {
        if (!mem && S == 4) c.set<4>(i.rm, v);   // 32-bit destination is still zero-extended
        return;
    }
    c.materialize();
    uint64_t f = c.rflags;
    uint64_t r = 0;
    switch (i.op) {
    case 0: {   // ROL
        const unsigned n = static_cast<unsigned>(count % BITS);
        r = n ? (((v << n) | (v >> (BITS - n))) & M) : v;
        const bool cf = r & 1;
        f = (f & ~(F_CF | F_OF)) | (cf ? F_CF : 0) | ((((r >> (BITS - 1)) & 1) ^ cf) ? F_OF : 0);
        break;
    }
    case 1: {   // ROR
        const unsigned n = static_cast<unsigned>(count % BITS);
        r = n ? (((v >> n) | (v << (BITS - n))) & M) : v;
        const bool msb = (r >> (BITS - 1)) & 1, msb1 = (r >> (BITS - 2)) & 1;
        f = (f & ~(F_CF | F_OF)) | (msb ? F_CF : 0) | ((msb ^ msb1) ? F_OF : 0);
        break;
    }
    case 2: case 3: {   // RCL / RCR
        unsigned n = static_cast<unsigned>(count);
        if (S < 4) n %= (BITS + 1);
        bool cf = f & F_CF;
        r = v;
        for (unsigned k = 0; k < n; ++k) {
            if (i.op == 2) {
                const bool out = (r >> (BITS - 1)) & 1;
                r = ((r << 1) | (cf ? 1 : 0)) & M;
                cf = out;
            } else {
                const bool out = r & 1;
                r = (r >> 1) | (cf ? sign_bit<S>() : 0);
                cf = out;
            }
        }
        bool of;
        if (i.op == 2) of = ((r >> (BITS - 1)) & 1) ^ cf;
        else of = ((r >> (BITS - 1)) ^ (r >> (BITS - 2))) & 1;
        f = (f & ~(F_CF | F_OF)) | (cf ? F_CF : 0) | (of ? F_OF : 0);
        break;
    }
    case 4: case 6: {   // SHL / SAL
        bool cf;
        if (count <= static_cast<uint64_t>(BITS)) {
            r = (count == BITS) ? 0 : ((v << count) & M);
            cf = (v >> (BITS - count)) & 1;
        } else {
            r = 0;
            cf = false;
        }
        const bool of = ((r >> (BITS - 1)) & 1) ^ cf;
        f = (f & ~F_ARITH) | szp_flags<S>(r) | (cf ? F_CF : 0) | (of ? F_OF : 0);
        break;
    }
    case 5: {   // SHR
        bool cf;
        if (count <= static_cast<uint64_t>(BITS)) {
            r = (count == BITS) ? 0 : (v >> count);
            cf = (v >> (count - 1)) & 1;
        } else {
            r = 0;
            cf = false;
        }
        const bool of = (v >> (BITS - 1)) & 1;
        f = (f & ~F_ARITH) | szp_flags<S>(r) | (cf ? F_CF : 0) | (of ? F_OF : 0);
        break;
    }
    default: {  // SAR
        const int64_t sv = sext(v, S);
        const unsigned n = static_cast<unsigned>(count >= static_cast<uint64_t>(BITS) ? BITS - 1 : count);
        r = static_cast<uint64_t>(sv >> n) & M;
        const bool cf = (count >= static_cast<uint64_t>(BITS)) ? (sv < 0) : ((sv >> (count - 1)) & 1);
        f = (f & ~F_ARITH) | szp_flags<S>(r) | (cf ? F_CF : 0);
        break;
    }
    }
    c.rflags = f;
    if (mem) c.wr<S>(a, r);
    else c.set<S>(i.rm, r);
}

void shift(Cpu& c, const Insn& i) { X86_SIZE_DISPATCH(i.osz, shift_impl, c, i); }

template <int S> static void shld_impl(Cpu& c, const Insn& i) {
    constexpr int BITS = S * 8;
    constexpr uint64_t M = size_mask<S>();
    uint64_t count = (i.imm2 == 2) ? (c.r[RCX] & 0xFF) : i.imm;
    count &= (S == 8) ? 0x3F : 0x1F;
    const bool mem = i.is_mem();
    const uint64_t a = mem ? ea(c, i) : 0;
    const uint64_t d = mem ? c.rd<S>(a) : c.get<S>(i.rm);
    const uint64_t s = c.get<S>(i.reg);
    if (count == 0) {
        if (!mem && S == 4) c.set<4>(i.rm, d);
        return;
    }
    uint64_t r;
    bool cf;
    if (S == 2 && count > 16) {
        // undefined; use a 48-bit style rotate like hardware commonly does
        count &= 15;
        if (count == 0) return;
    }
    const u128 wide = (i.op == 0) ? ((static_cast<u128>(d) << BITS) | s) : ((static_cast<u128>(s) << BITS) | d);
    if (i.op == 0) {   // SHLD
        r = static_cast<uint64_t>((wide << count) >> BITS) & M;
        cf = (d >> (BITS - count)) & 1;
    } else {           // SHRD
        r = static_cast<uint64_t>(wide >> count) & M;
        cf = (d >> (count - 1)) & 1;
    }
    const bool of = ((r ^ d) >> (BITS - 1)) & 1;
    c.materialize();
    c.rflags = (c.rflags & ~F_ARITH) | szp_flags<S>(r) | (cf ? F_CF : 0) | (of ? F_OF : 0);
    if (mem) c.wr<S>(a, r);
    else c.set<S>(i.rm, r);
}

void shld_shrd(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: shld_impl<2>(c, i); break;
    case 4: shld_impl<4>(c, i); break;
    default: shld_impl<8>(c, i); break;
    }
}

// ---------------------------------------------------------------------------
// Bit operations

template <int S> static void bt_impl(Cpu& c, const Insn& i) {
    constexpr int BITS = S * 8;
    int64_t offset;
    if (i.imm2 == 1) offset = static_cast<int64_t>(i.imm & (BITS - 1));
    else offset = sext(c.get<S>(i.reg), S);
    c.materialize();
    uint64_t v, a = 0;
    unsigned bit;
    if (i.is_mem()) {
        a = ea(c, i);
        if (i.imm2 != 1) {
            const int64_t word = offset >> (S == 8 ? 6 : (S == 4 ? 5 : 4));
            a += static_cast<uint64_t>(word * S);
        }
        bit = static_cast<unsigned>(offset & (BITS - 1));
        v = c.rd<S>(a);
    } else {
        bit = static_cast<unsigned>(offset & (BITS - 1));
        v = c.get<S>(i.rm);
    }
    const bool cf = (v >> bit) & 1;
    c.rflags = (c.rflags & ~F_CF) | (cf ? F_CF : 0);
    if (i.op == 0) return;
    uint64_t r = v;
    if (i.op == 1) r |= 1ull << bit;
    else if (i.op == 2) r &= ~(1ull << bit);
    else r ^= 1ull << bit;
    if (i.is_mem()) c.wr<S>(a, r);
    else c.set<S>(i.rm, r);
}

void bt(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: bt_impl<2>(c, i); break;
    case 4: bt_impl<4>(c, i); break;
    default: bt_impl<8>(c, i); break;
    }
}

template <int S> static void bitscan_impl(Cpu& c, const Insn& i) {
    constexpr int BITS = S * 8;
    const uint64_t v = rd_rm<S>(c, i);
    c.materialize();
    uint64_t f = c.rflags & ~F_ARITH;
    switch (i.op) {
    case 0:   // BSF
        if (v == 0) { f |= F_ZF; break; }
        c.set<S>(i.reg, static_cast<uint64_t>(__builtin_ctzll(v)));
        break;
    case 1:   // BSR
        if (v == 0) { f |= F_ZF; break; }
        c.set<S>(i.reg, static_cast<uint64_t>(63 - __builtin_clzll(v)));
        break;
    case 2: { // TZCNT
        const uint64_t n = v ? static_cast<uint64_t>(__builtin_ctzll(v)) : BITS;
        c.set<S>(i.reg, n);
        if (v == 0) f |= F_CF;
        if (n == 0) f |= F_ZF;
        break;
    }
    case 3: { // LZCNT
        const uint64_t n = v ? static_cast<uint64_t>(__builtin_clzll(v) - (64 - BITS)) : BITS;
        c.set<S>(i.reg, n);
        if (v == 0) f |= F_CF;
        if (n == 0) f |= F_ZF;
        break;
    }
    default: { // POPCNT
        c.set<S>(i.reg, static_cast<uint64_t>(__builtin_popcountll(v)));
        if (v == 0) f |= F_ZF;
        break;
    }
    }
    c.rflags = f;
}

void bitscan(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: bitscan_impl<2>(c, i); break;
    case 4: bitscan_impl<4>(c, i); break;
    default: bitscan_impl<8>(c, i); break;
    }
}

void bswap(Cpu& c, const Insn& i) {
    if (i.osz == 8) c.r[i.rm] = __builtin_bswap64(c.r[i.rm]);
    else if (i.osz == 4) c.set<4>(i.rm, __builtin_bswap32(static_cast<uint32_t>(c.r[i.rm])));
    else c.set<2>(i.rm, 0);   // undefined; hardware gives zero
}

template <int S> static void xadd_impl(Cpu& c, const Insn& i) {
    const uint64_t s = c.get<S>(i.reg);
    if (i.is_mem()) {
        const uint64_t a = ea(c, i);
        const uint64_t d = c.rd<S>(a);
        const uint64_t r = alu<S, ALU_ADD>(c, d, s);
        c.wr<S>(a, r);
        c.set<S>(i.reg, d);
    } else {
        const uint64_t d = c.get<S>(i.rm);
        const uint64_t r = alu<S, ALU_ADD>(c, d, s);
        c.set<S>(i.reg, d);
        c.set<S>(i.rm, r);
    }
}
void xadd(Cpu& c, const Insn& i) { X86_SIZE_DISPATCH(i.osz, xadd_impl, c, i); }

template <int S> static void cmpxchg_impl(Cpu& c, const Insn& i) {
    const uint64_t acc = c.get<S>(RAX);
    if (i.is_mem()) {
        const uint64_t a = ea(c, i);
        const uint64_t d = c.rd<S>(a);
        alu<S, ALU_CMP>(c, acc, d);
        if (acc == d) c.wr<S>(a, c.get<S>(i.reg));
        else { c.wr<S>(a, d); c.set<S>(RAX, d); }
    } else {
        const uint64_t d = c.get<S>(i.rm);
        alu<S, ALU_CMP>(c, acc, d);
        if (acc == d) c.set<S>(i.rm, c.get<S>(i.reg));
        else c.set<S>(RAX, d);
    }
}
void cmpxchg(Cpu& c, const Insn& i) { X86_SIZE_DISPATCH(i.osz, cmpxchg_impl, c, i); }

void cmpxchg8b(Cpu& c, const Insn& i) {
    const uint64_t a = ea(c, i);
    const uint64_t m = c.rd<8>(a);
    const uint64_t cmp = (static_cast<uint64_t>(static_cast<uint32_t>(c.r[RDX])) << 32) | static_cast<uint32_t>(c.r[RAX]);
    c.materialize();
    if (m == cmp) {
        c.wr<8>(a, (static_cast<uint64_t>(static_cast<uint32_t>(c.r[RCX])) << 32) | static_cast<uint32_t>(c.r[RBX]));
        c.rflags |= F_ZF;
    } else {
        c.wr<8>(a, m);
        c.set<4>(RAX, m);
        c.set<4>(RDX, m >> 32);
        c.rflags &= ~F_ZF;
    }
}

template <int S> static void imul2_impl(Cpu& c, const Insn& i) {
    const int64_t a = sext(rd_rm<S>(c, i), S);
    const int64_t b = (i.imm2 == 1) ? static_cast<int64_t>(i.imm) : sext(c.get<S>(i.reg), S);
    const s128 p = static_cast<s128>(a) * static_cast<s128>(b);
    const uint64_t lo = static_cast<uint64_t>(p) & size_mask<S>();
    const bool overflow = static_cast<s128>(sext(lo, S)) != p;
    c.set<S>(i.reg, lo);
    uint64_t f = szp_flags<S>(lo);
    if (overflow) f |= F_CF | F_OF;
    set_eager_flags(c, f);
}

void imul2(Cpu& c, const Insn& i) {
    switch (i.osz) {
    case 2: imul2_impl<2>(c, i); break;
    case 4: imul2_impl<4>(c, i); break;
    default: imul2_impl<8>(c, i); break;
    }
}

void movzx(Cpu& c, const Insn& i) {
    const uint64_t v = (i.imm2 == 1) ? rd_rm<1>(c, i) : rd_rm<2>(c, i);
    if (i.osz == 2) c.set<2>(i.reg, v);
    else if (i.osz == 4) c.set<4>(i.reg, v);
    else c.r[i.reg] = v;
}

void movsx(Cpu& c, const Insn& i) {
    const int64_t v = (i.imm2 == 1) ? static_cast<int8_t>(rd_rm<1>(c, i)) : static_cast<int16_t>(rd_rm<2>(c, i));
    if (i.osz == 2) c.set<2>(i.reg, static_cast<uint64_t>(v));
    else if (i.osz == 4) c.set<4>(i.reg, static_cast<uint64_t>(v));
    else c.r[i.reg] = static_cast<uint64_t>(v);
}

void movsxd(Cpu& c, const Insn& i) {
    const int64_t v = static_cast<int32_t>(rd_rm<4>(c, i));
    if (i.osz == 8) c.r[i.reg] = static_cast<uint64_t>(v);
    else if (i.osz == 4) c.set<4>(i.reg, static_cast<uint64_t>(v));
    else c.set<2>(i.reg, static_cast<uint64_t>(v));
}

void movbe(Cpu& c, const Insn& i) {
    const uint64_t a = ea(c, i);
    switch (i.osz) {
    case 2:
        if (i.op == 0) c.set<2>(i.reg, __builtin_bswap16(static_cast<uint16_t>(c.rd<2>(a))));
        else c.wr<2>(a, __builtin_bswap16(static_cast<uint16_t>(c.get<2>(i.reg))));
        break;
    case 4:
        if (i.op == 0) c.set<4>(i.reg, __builtin_bswap32(static_cast<uint32_t>(c.rd<4>(a))));
        else c.wr<4>(a, __builtin_bswap32(static_cast<uint32_t>(c.get<4>(i.reg))));
        break;
    default:
        if (i.op == 0) c.r[i.reg] = __builtin_bswap64(c.rd<8>(a));
        else c.wr<8>(a, __builtin_bswap64(c.r[i.reg]));
        break;
    }
}

void crc32(Cpu& c, const Insn& i) {
    uint64_t data;
    int n = i.op;
    switch (n) {
    case 1: data = rd_rm<1>(c, i); break;
    case 2: data = rd_rm<2>(c, i); break;
    case 4: data = rd_rm<4>(c, i); break;
    default: data = rd_rm<8>(c, i); n = 8; break;
    }
    uint32_t crc = static_cast<uint32_t>(c.r[i.reg]);
    for (int k = 0; k < n; ++k) {
        crc ^= static_cast<uint8_t>(data >> (8 * k));
        for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0x82F63B78u & (0u - (crc & 1)));
    }
    c.r[i.reg] = crc;   // 32-bit result, zero-extended (also for REX.W)
}

// BMI1 / BMI2
void bmi(Cpu& c, const Insn& i) {
    const bool w = i.osz == 8;
    const uint64_t M = w ? ~0ull : 0xFFFFFFFFull;
    const int BITS = w ? 64 : 32;
    auto src_rm = [&]() { return w ? rd_rm<8>(c, i) : rd_rm<4>(c, i); };
    auto setr = [&](uint8_t r, uint64_t v) { if (w) c.r[r] = v; else c.set<4>(r, v); };
    auto logic_result = [&](uint64_t res, bool cf) {
        uint64_t f = 0;
        res &= M;
        if (res == 0) f |= F_ZF;
        if (res >> (BITS - 1)) f |= F_SF;
        if (cf) f |= F_CF;
        set_eager_flags(c, f | (c.pf() ? F_PF : 0));
    };
    if (i.map == 3) {   // RORX
        const uint64_t v = src_rm();
        const unsigned n = static_cast<unsigned>(i.imm & (BITS - 1));
        setr(i.reg, n ? (((v >> n) | (v << (BITS - n))) & M) : v);
        return;
    }
    switch (i.opc) {
    case 0xF2: {   // ANDN
        const uint64_t r = ~c.r[i.vreg] & src_rm() & M;
        setr(i.reg, r);
        logic_result(r, false);
        return;
    }
    case 0xF3: {   // group 17
        const uint64_t s = src_rm();
        uint64_t r;
        bool cf;
        switch (i.op) {
        case 1: r = s & (s - 1); cf = s == 0; break;                 // BLSR
        case 2: r = s ^ (s - 1); cf = s == 0; break;                 // BLSMSK
        case 3: r = s & (0 - s); cf = s != 0; break;                 // BLSI
        default: raise_ud();
        }
        setr(i.vreg, r & M);
        logic_result(r, cf);
        return;
    }
    case 0xF5:
        if (i.pfx == 0) {          // BZHI
            const uint64_t s = src_rm();
            const unsigned n = static_cast<unsigned>(c.r[i.vreg] & 0xFF);
            const uint64_t r = (n < static_cast<unsigned>(BITS)) ? (s & ((1ull << n) - 1)) : s;
            setr(i.reg, r & M);
            logic_result(r, n >= static_cast<unsigned>(BITS));
        } else if (i.pfx == 2 || i.pfx == 3) {   // PEXT / PDEP
            const uint64_t src = c.r[i.vreg] & M, mask = src_rm() & M;
            uint64_t r = 0;
            if (i.pfx == 2) {
                int k = 0;
                for (int b = 0; b < BITS; ++b)
                    if (mask >> b & 1) { if (src >> b & 1) r |= 1ull << k; ++k; }
            } else {
                int k = 0;
                for (int b = 0; b < BITS; ++b)
                    if (mask >> b & 1) { if (src >> k & 1) r |= 1ull << b; ++k; }
            }
            setr(i.reg, r);
        } else {
            raise_ud();
        }
        return;
    case 0xF6: {   // MULX
        if (i.pfx != 3) raise_ud();
        const uint64_t s = src_rm();
        if (w) {
            const u128 p = static_cast<u128>(c.r[RDX]) * s;
            const uint64_t lo = static_cast<uint64_t>(p), hi = static_cast<uint64_t>(p >> 64);
            c.r[i.vreg] = lo;
            c.r[i.reg] = hi;
        } else {
            const uint64_t p = static_cast<uint64_t>(static_cast<uint32_t>(c.r[RDX])) * static_cast<uint32_t>(s);
            c.set<4>(i.vreg, p);
            c.set<4>(i.reg, p >> 32);
        }
        return;
    }
    case 0xF7: {
        const uint64_t s = src_rm();
        const unsigned n = static_cast<unsigned>(c.r[i.vreg] & (BITS - 1));
        switch (i.pfx) {
        case 0: {   // BEXTR
            const unsigned start = static_cast<unsigned>(c.r[i.vreg] & 0xFF);
            const unsigned len = static_cast<unsigned>((c.r[i.vreg] >> 8) & 0xFF);
            uint64_t r = (start < static_cast<unsigned>(BITS)) ? (s >> start) : 0;
            if (len < 64) r &= (1ull << len) - 1;
            r &= M;
            setr(i.reg, r);
            logic_result(r, false);
            return;
        }
        case 1: setr(i.reg, (s << n) & M); return;                              // SHLX
        case 2: setr(i.reg, static_cast<uint64_t>(sext(s, w ? 8 : 4) >> n) & M); return;   // SARX
        default: setr(i.reg, (s & M) >> n); return;                             // SHRX
        }
    }
    default:
        raise_ud();
    }
}

// ---------------------------------------------------------------------------
// Stack, moves, exchange

void push_reg(Cpu& c, const Insn& i) { push_n(c, i.osz, c.r[i.reg]); }

void pop_reg(Cpu& c, const Insn& i) {
    const uint64_t v = pop_n(c, i.osz);
    if (i.osz == 2) c.set<2>(i.reg, v);
    else if (i.osz == 4) c.set<4>(i.reg, v);
    else c.r[i.reg] = v;
}

void push_imm(Cpu& c, const Insn& i) { push_n(c, i.osz, i.imm); }

void push_rm(Cpu& c, const Insn& i) {
    uint64_t v;
    switch (i.osz) {
    case 2: v = rd_rm<2>(c, i); break;
    case 4: v = rd_rm<4>(c, i); break;
    default: v = rd_rm<8>(c, i); break;
    }
    push_n(c, i.osz, v);
}

void pop_rm(Cpu& c, const Insn& i) {
    const uint64_t old_rsp = c.r[RSP];
    const uint64_t v = pop_n(c, i.osz);
    try {
        switch (i.osz) {
        case 2: wr_rm<2>(c, i, v); break;
        case 4: wr_rm<4>(c, i, v); break;
        default: wr_rm<8>(c, i, v); break;
        }
    } catch (...) {
        c.r[RSP] = old_rsp;
        throw;
    }
}

template <int S> static void inc_dec_impl(Cpu& c, const Insn& i) {
    if (!i.is_mem()) {
        const uint64_t v = c.get<S>(i.rm);
        c.set<S>(i.rm, i.op == 0 ? do_inc<S>(c, v) : do_dec<S>(c, v));
        return;
    }
    const uint64_t a = ea(c, i);
    const uint64_t v = c.rd<S>(a);
    const uint64_t r = (i.op == 0) ? do_inc<S>(c, v) : do_dec<S>(c, v);
    c.wr<S>(a, r);
}
void inc_dec(Cpu& c, const Insn& i) { X86_SIZE_DISPATCH(i.osz, inc_dec_impl, c, i); }

template <int S> static void xchg_impl(Cpu& c, const Insn& i) {
    const uint64_t r = c.get<S>(i.reg);
    if (i.is_mem()) {
        const uint64_t a = ea(c, i);
        const uint64_t m = c.rd<S>(a);
        c.wr<S>(a, r);
        c.set<S>(i.reg, m);
    } else {
        const uint64_t m = c.get<S>(i.rm);
        c.set<S>(i.rm, r);
        c.set<S>(i.reg, m);
    }
}
void xchg(Cpu& c, const Insn& i) { X86_SIZE_DISPATCH(i.osz, xchg_impl, c, i); }

void lea(Cpu& c, const Insn& i) {
    const uint64_t a = ea_offset(c, i);
    if (i.osz == 8) c.r[i.reg] = a;
    else if (i.osz == 4) c.set<4>(i.reg, a);
    else c.set<2>(i.reg, a);
}

void rdrand(Cpu& c, const Insn& i) {
    static std::mt19937_64 rng(0x5EED1234ABCDull);
    const uint64_t v = rng();
    if (i.osz == 8) c.r[i.rm] = v;
    else if (i.osz == 4) c.set<4>(i.rm, v);
    else c.set<2>(i.rm, v);
    set_eager_flags(c, F_CF);
}

} // namespace ops
} // namespace rtos_sim::x86

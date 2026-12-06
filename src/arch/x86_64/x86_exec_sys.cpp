// System instructions: exception/interrupt delivery, segmentation, control
// registers, MSRs, CPUID, SYSCALL/SYSRET, IRET, far transfers, XSAVE.

#include "x86_internal.hpp"
#include "x86_devices.hpp"

namespace rtos_sim::x86 {

// ---------------------------------------------------------------------------
// Mode / reset

void Cpu::update_mode() {
    if (!(cr0 & CR0_PE)) mode = 16;
    else if ((efer & EFER_LMA) && seg[SEG_CS].long_mode()) mode = 64;
    else mode = seg[SEG_CS].big() ? 32 : 16;
    for (int s = 0; s < 6; ++s) segbase[s] = (mode == 64 && s < SEG_FS) ? 0 : seg[s].base;
    segbase[SEG_ZERO] = 0;
}

void Cpu::load_segment_real(uint8_t s, uint16_t sel) {
    seg[s].sel = sel;
    seg[s].base = static_cast<uint64_t>(sel) << 4;
    if (s == SEG_CS) seg[s].attr = static_cast<uint16_t>((seg[s].attr & ~0x600) | 0x9B);
    update_mode();
}

void Cpu::reset(bool bsp) {
    std::memset(r, 0, sizeof(r));
    r[RDX] = 0x000306C4;   // CPUID signature
    rip = 0xFFF0;
    rflags = 2;
    lf_op = LF_EAGER;
    for (auto& s : seg) { s.sel = 0; s.base = 0; s.limit = 0xFFFF; s.attr = 0x93; }
    seg[SEG_CS].sel = 0xF000;
    seg[SEG_CS].base = 0xFFFF0000;
    seg[SEG_CS].attr = 0x9B;
    ldtr = Segment{};
    ldtr.attr = 0x82;
    tr = Segment{};
    tr.attr = 0x8B;
    gdtr = DescTable{};
    idtr = DescTable{0, 0x3FF};
    cr0 = 0x60000010;
    cr2 = cr3 = cr4 = cr8 = 0;
    xcr0 = 1;
    efer = 0;
    star = lstar = cstar = sfmask = kernel_gs_base = 0;
    tsc_aux = 0;
    apic_base = 0xFEE00800 | (bsp ? 0x100 : 0);
    std::memset(ymm, 0, sizeof(ymm));
    mxcsr = 0x1F80;
    fcw = 0x37F;
    fsw = 0;
    ftop = 0;
    ftag_valid = 0;
    halted = false;
    wait_sipi = !bsp;
    shutdown = false;
    irq_shadow = false;
    nmi_pending = nmi_blocked = init_pending = false;
    sipi_vector = -1;
    set_cpl(0);
    update_mode();
    flush_tlb();
}

// ---------------------------------------------------------------------------
// Descriptor tables

uint64_t descriptor_read(Cpu& c, uint16_t sel, bool& ok) {
    const bool ldt = sel & 4;
    const uint64_t base = ldt ? c.ldtr.base : c.gdtr.base;
    const uint32_t limit = ldt ? c.ldtr.limit : c.gdtr.limit;
    const uint32_t off = sel & ~7u;
    if (off + 7 > limit) { ok = false; return 0; }
    ok = true;
    return c.rd_sys(base + off, 8);
}

static Segment segment_from_desc(uint16_t sel, uint64_t d) {
    Segment s;
    s.sel = sel;
    s.base = ((d >> 16) & 0xFFFFFF) | (((d >> 56) & 0xFF) << 24);
    uint32_t limit = static_cast<uint32_t>((d & 0xFFFF) | (((d >> 48) & 0xF) << 16));
    if (d & (1ull << 55)) limit = (limit << 12) | 0xFFF;
    s.limit = limit;
    s.attr = static_cast<uint16_t>(((d >> 40) & 0xFF) | (((d >> 52) & 0xF) << 8));
    return s;
}

void load_segment(Cpu& c, uint8_t s, uint16_t sel) {
    if (!(c.cr0 & CR0_PE) || (c.rflags & F_VM)) {
        c.load_segment_real(s, sel);
        return;
    }
    if ((sel & ~3u) == 0) {   // null selector
        if (s == SEG_SS && (c.mode != 64 || c.cpl == 3)) raise_gp(0);
        if (s == SEG_CS) raise_gp(0);
        c.seg[s].sel = sel;
        c.seg[s].attr = 0;   // unusable
        if (s != SEG_FS && s != SEG_GS) c.seg[s].base = 0;
        c.update_mode();
        return;
    }
    bool ok;
    const uint64_t d = descriptor_read(c, sel, ok);
    if (!ok) raise_gp(sel & 0xFFFC);
    Segment seg = segment_from_desc(sel, d);
    if (!(seg.attr & 0x10)) raise_gp(sel & 0xFFFC);           // system descriptor
    if (!seg.present()) raise_fault(s == SEG_SS ? EX_SS : EX_NP, sel & 0xFFFC);
    if (s == SEG_SS) {
        if (seg.is_code() || !(seg.attr & 2)) raise_gp(sel & 0xFFFC);
    } else if (s == SEG_CS) {
        if (!seg.is_code()) raise_gp(sel & 0xFFFC);
    } else if (seg.is_code() && !(seg.attr & 2)) {
        raise_gp(sel & 0xFFFC);                                // execute-only code
    }
    if (s == SEG_FS || s == SEG_GS) {
        if (c.mode == 64) seg.base &= 0xFFFFFFFFull;
    }
    c.seg[s] = seg;
    c.update_mode();
}

// Load CS for a far transfer/interrupt to a code descriptor; returns new CPL
static uint8_t load_code_segment(Cpu& c, uint16_t sel, uint8_t rpl_cpl) {
    bool ok;
    const uint64_t d = descriptor_read(c, sel, ok);
    if (!ok || (sel & ~3u) == 0) raise_gp(sel & 0xFFFC);
    Segment seg = segment_from_desc(sel, d);
    if (!(seg.attr & 0x10) || !seg.is_code()) raise_gp(sel & 0xFFFC);
    if (!seg.present()) raise_fault(EX_NP, sel & 0xFFFC);
    const bool conforming = seg.attr & 4;
    const uint8_t new_cpl = conforming ? c.cpl : rpl_cpl;
    seg.sel = static_cast<uint16_t>((sel & ~3u) | new_cpl);
    c.seg[SEG_CS] = seg;
    c.set_cpl(new_cpl);
    c.update_mode();
    return new_cpl;
}

static void set_flat_cs64(Cpu& c, uint16_t sel, uint8_t dpl) {
    Segment& s = c.seg[SEG_CS];
    s.sel = sel;
    s.base = 0;
    s.limit = 0xFFFFFFFF;
    s.attr = static_cast<uint16_t>(0x9B | (dpl << 5) | 0x200 | 0x800);   // code, L, G
}

static void set_flat_cs32(Cpu& c, uint16_t sel, uint8_t dpl) {
    Segment& s = c.seg[SEG_CS];
    s.sel = sel;
    s.base = 0;
    s.limit = 0xFFFFFFFF;
    s.attr = static_cast<uint16_t>(0x9B | (dpl << 5) | 0x400 | 0x800);   // code, D, G
}

static void set_flat_ss(Cpu& c, uint16_t sel, uint8_t dpl) {
    Segment& s = c.seg[SEG_SS];
    s.sel = sel;
    s.base = 0;
    s.limit = 0xFFFFFFFF;
    s.attr = static_cast<uint16_t>(0x93 | (dpl << 5) | 0x400 | 0x800);
}

// ---------------------------------------------------------------------------
// Interrupt / exception delivery

static void deliver_real(Cpu& c, uint8_t vector) {
    const uint64_t entry = c.idtr.base + vector * 4u;
    const uint16_t off = static_cast<uint16_t>(c.rd_sys(entry, 2));
    const uint16_t sel = static_cast<uint16_t>(c.rd_sys(entry + 2, 2));
    push<2>(c, c.flags());
    push<2>(c, c.seg[SEG_CS].sel);
    push<2>(c, c.rip);
    c.rflags &= ~(F_IF | F_TF | F_AC);
    c.load_segment_real(SEG_CS, sel);
    c.rip = off;
}

static void deliver_protected(Cpu& c, uint8_t vector, bool has_error, uint32_t error, bool software) {
    if (vector * 8u + 7 > c.idtr.limit) raise_gp(vector * 8u + 2);
    const uint64_t gate = c.rd_sys(c.idtr.base + vector * 8u, 8);
    const uint8_t type = (gate >> 40) & 0xF;
    const uint8_t dpl = (gate >> 45) & 3;
    if (!(gate >> 47 & 1)) raise_fault(EX_NP, vector * 8u + 2);
    if (software && dpl < c.cpl) raise_gp(vector * 8u + 2);
    if (type != 0xE && type != 0xF && type != 0x6 && type != 0x7) raise_gp(vector * 8u + 2);
    const bool gate32 = type >= 0xE;
    const uint16_t sel = static_cast<uint16_t>(gate >> 16);
    uint32_t offset = static_cast<uint32_t>((gate & 0xFFFF) | (((gate >> 48) & 0xFFFF) << 16));
    if (!gate32) offset &= 0xFFFF;

    bool ok;
    const uint64_t cd = descriptor_read(c, sel, ok);
    if (!ok) raise_gp(sel & 0xFFFC);
    const Segment cs = segment_from_desc(sel, cd);
    const uint8_t new_cpl = (cs.attr & 4) ? c.cpl : cs.dpl();
    const uint64_t old_flags = c.flags();
    const uint16_t old_cs = c.seg[SEG_CS].sel, old_ss = c.seg[SEG_SS].sel;
    const uint64_t old_esp = c.r[RSP];
    const int psz = gate32 ? 4 : 2;
    if (new_cpl < c.cpl) {
        const uint64_t tss = c.tr.base;
        const uint32_t esp = static_cast<uint32_t>(c.rd_sys(tss + 4 + new_cpl * 8u, 4));
        const uint16_t ss = static_cast<uint16_t>(c.rd_sys(tss + 8 + new_cpl * 8u, 2));
        c.set_cpl(new_cpl);
        load_segment(c, SEG_SS, ss);
        c.r[RSP] = esp;
        push_n(c, psz, old_ss);
        push_n(c, psz, old_esp);
    }
    push_n(c, psz, old_flags);
    push_n(c, psz, old_cs);
    push_n(c, psz, c.rip);
    if (has_error) push_n(c, psz, error);
    load_code_segment(c, sel, new_cpl);
    c.rip = offset;
    c.rflags &= ~(F_TF | F_NT | F_RF | F_VM);
    if (!(type & 1)) c.rflags &= ~F_IF;
}

static void deliver_long(Cpu& c, uint8_t vector, bool has_error, uint32_t error, bool software) {
    if (vector * 16u + 15 > c.idtr.limit) raise_gp(vector * 8u + 2);
    const uint64_t lo = c.rd_sys(c.idtr.base + vector * 16u, 8);
    const uint64_t hi = c.rd_sys(c.idtr.base + vector * 16u + 8, 8);
    const uint8_t type = (lo >> 40) & 0xF;
    const uint8_t dpl = (lo >> 45) & 3;
    if (type != 0xE && type != 0xF) raise_gp(vector * 8u + 2);
    if (software && dpl < c.cpl) raise_gp(vector * 8u + 2);
    if (!(lo >> 47 & 1)) raise_fault(EX_NP, vector * 8u + 2);
    const uint16_t sel = static_cast<uint16_t>(lo >> 16);
    const uint64_t target = (lo & 0xFFFF) | (((lo >> 48) & 0xFFFF) << 16) | ((hi & 0xFFFFFFFF) << 32);
    const uint8_t ist = (lo >> 32) & 7;

    bool ok;
    const uint64_t cd = descriptor_read(c, sel, ok);
    if (!ok || (sel & ~3u) == 0) raise_gp(sel & 0xFFFC);
    Segment cs = segment_from_desc(sel, cd);
    if (!cs.is_code() || !cs.long_mode()) raise_gp(sel & 0xFFFC);
    if (!cs.present()) raise_fault(EX_NP, sel & 0xFFFC);
    const uint8_t new_cpl = (cs.attr & 4) ? c.cpl : cs.dpl();

    const uint64_t old_flags = c.flags();
    const uint64_t old_rsp = c.r[RSP];
    const uint16_t old_ss = c.seg[SEG_SS].sel, old_cs = c.seg[SEG_CS].sel;
    uint64_t rsp = old_rsp;
    if (ist) rsp = c.rd_sys(c.tr.base + 0x24 + (ist - 1) * 8u, 8);
    else if (new_cpl < c.cpl) rsp = c.rd_sys(c.tr.base + 4 + new_cpl * 8u, 8);
    rsp &= ~0xFull;

    auto push64 = [&](uint64_t v) { rsp -= 8; c.wr_sys(rsp, 8, v); };
    push64(old_ss);
    push64(old_rsp);
    push64(old_flags);
    push64(old_cs);
    push64(c.rip);
    if (has_error) push64(error);

    // commit
    const bool cpl_change = new_cpl != c.cpl;
    cs.sel = static_cast<uint16_t>((sel & ~3u) | new_cpl);
    c.seg[SEG_CS] = cs;
    if (cpl_change) {
        c.seg[SEG_SS].sel = new_cpl;
        c.seg[SEG_SS].attr = static_cast<uint16_t>(0x93 | (new_cpl << 5));
        c.seg[SEG_SS].base = 0;
    }
    c.set_cpl(new_cpl);
    c.update_mode();
    c.r[RSP] = rsp;
    c.rip = target;
    c.rflags &= ~(F_TF | F_NT | F_RF | F_VM);
    if (type == 0xE) c.rflags &= ~F_IF;
}

void deliver_interrupt(Cpu& c, uint8_t vector, bool has_error, uint32_t error, bool software, bool is_exception) {
    c.halted = false;
    if (!(c.cr0 & CR0_PE)) {
        deliver_real(c, vector);
    } else if (c.efer & EFER_LMA) {
        deliver_long(c, vector, has_error && is_exception, error, software);
    } else {
        deliver_protected(c, vector, has_error && is_exception, error, software);
    }
    if (vector == EX_NMI) c.nmi_blocked = true;
}

void check_io_permission(Cpu& c, uint16_t port, int size) {
    if (!(c.cr0 & CR0_PE)) return;
    if (!(c.rflags & F_VM) && c.cpl <= ((c.rflags >> 12) & 3)) return;
    const uint64_t tss = c.tr.base;
    if (c.tr.limit < 0x67) raise_gp(0);
    const uint32_t iomap = static_cast<uint32_t>(c.rd_sys(tss + 0x66, 2));
    const uint32_t byte = iomap + port / 8u;
    if (byte + 1 > c.tr.limit) raise_gp(0);
    const uint32_t bits = static_cast<uint32_t>(c.rd_sys(tss + byte, 2));
    const uint32_t mask = ((1u << size) - 1) << (port & 7);
    if (bits & mask) raise_gp(0);
}

namespace ops {

// ---------------------------------------------------------------------------
// IRET

void iret(Cpu& c, const Insn& i) {
    const int s = i.osz;
    if (!(c.cr0 & CR0_PE)) {
        const uint64_t ip = pop_n(c, s), cs = pop_n(c, s), fl = pop_n(c, s);
        c.load_segment_real(SEG_CS, static_cast<uint16_t>(cs));
        c.rip = (s == 2) ? (ip & 0xFFFF) : (ip & 0xFFFFFFFF);
        const uint64_t mask = (s == 2) ? 0xFFFF : 0x3F7FD5;
        c.set_flags((c.flags() & ~mask) | (fl & mask));
        c.nmi_blocked = false;
        return;
    }
    if (c.rflags & F_NT) raise_gp(0);   // task return not supported
    const bool long_mode = c.efer & EFER_LMA;
    const uint64_t new_ip = pop_n(c, s);
    const uint16_t new_cs = static_cast<uint16_t>(pop_n(c, s));
    const uint64_t new_fl = pop_n(c, s);
    const uint8_t rpl = new_cs & 3;
    if (rpl < c.cpl) raise_gp(new_cs & 0xFFFC);
    uint64_t new_sp = 0;
    uint16_t new_ss = 0;
    const bool pop_stack = long_mode && c.mode == 64 ? true : (rpl > c.cpl);
    if (pop_stack) {
        new_sp = pop_n(c, s);
        new_ss = static_cast<uint16_t>(pop_n(c, s));
    }
    // flags
    uint64_t mask = F_ARITH | F_TF | F_DF | F_NT | F_AC | F_ID | F_RF;
    const uint8_t old_cpl = c.cpl;
    if (old_cpl == 0) mask |= F_IOPL | F_IF | F_VIF | F_VIP;
    else if (old_cpl <= ((c.rflags >> 12) & 3)) mask |= F_IF;
    if (s == 2) mask &= 0xFFFF;
    const uint64_t fl = (c.flags() & ~mask) | (new_fl & mask);

    load_code_segment(c, new_cs, rpl);
    if (pop_stack) {
        if ((new_ss & ~3u) == 0 && long_mode) {
            c.seg[SEG_SS].sel = new_ss;
            c.seg[SEG_SS].attr = static_cast<uint16_t>(0x93 | (rpl << 5));
            c.seg[SEG_SS].base = 0;
            c.update_mode();
        } else {
            load_segment(c, SEG_SS, new_ss);
        }
        c.r[RSP] = (s == 4 && c.mode != 64) ? (new_sp & 0xFFFFFFFF) : new_sp;
    }
    if (rpl > old_cpl) {
        // Data segments that are not accessible at the new CPL become null
        for (uint8_t sr : {SEG_ES, SEG_DS, SEG_FS, SEG_GS}) {
            Segment& sg = c.seg[sr];
            if ((sg.attr & 0x10) && !(sg.is_code() && (sg.attr & 4)) && sg.dpl() < rpl) {
                sg.sel = 0;
                sg.attr = 0;
            }
        }
        c.update_mode();
    }
    c.set_flags(fl);
    c.rip = (c.mode == 64) ? new_ip : (new_ip & 0xFFFFFFFF);
    c.nmi_blocked = false;
}

// ---------------------------------------------------------------------------
// SYSCALL / SYSRET

void syscall(Cpu& c, const Insn&) {
    if (!(c.efer & EFER_SCE) || !(c.efer & EFER_LMA)) raise_ud();
    c.r[RCX] = c.rip;
    c.r[R11] = c.flags() & ~F_RF;
    const uint16_t sel = static_cast<uint16_t>((c.star >> 32) & 0xFFFC);
    const bool from64 = c.mode == 64;
    set_flat_cs64(c, sel, 0);
    set_flat_ss(c, static_cast<uint16_t>(sel + 8), 0);
    c.set_flags(c.flags() & ~c.sfmask & ~F_RF);
    c.set_cpl(0);
    c.update_mode();
    c.rip = from64 ? c.lstar : c.cstar;
}

void sysret(Cpu& c, const Insn& i) {
    if (!(c.efer & EFER_SCE)) raise_ud();
    if (c.cpl != 0 || !(c.efer & EFER_LMA)) raise_gp(0);
    const uint16_t base = static_cast<uint16_t>((c.star >> 48) & 0xFFFF);
    if (i.osz == 8) {
        set_flat_cs64(c, static_cast<uint16_t>((base + 16) | 3), 3);
        c.rip = c.r[RCX];
    } else {
        set_flat_cs32(c, static_cast<uint16_t>(base | 3), 3);
        c.rip = static_cast<uint32_t>(c.r[RCX]);
    }
    set_flat_ss(c, static_cast<uint16_t>((base + 8) | 3), 3);
    c.set_flags((c.r[R11] & 0x3C7FD7) | 2);
    c.set_cpl(3);
    c.update_mode();
}

// ---------------------------------------------------------------------------
// Far transfers

static void far_jump(Cpu& c, uint16_t sel, uint64_t offset) {
    if (!(c.cr0 & CR0_PE) || (c.rflags & F_VM)) {
        c.load_segment_real(SEG_CS, sel);
        c.rip = offset & 0xFFFF'FFFFull;
        return;
    }
    load_code_segment(c, sel, c.cpl);
    c.rip = (c.mode == 64) ? offset : (offset & 0xFFFFFFFFull);
}

void jmp_far(Cpu& c, const Insn& i) { far_jump(c, i.imm2, i.imm); }

void call_far(Cpu& c, const Insn& i) {
    const int s = i.osz;
    push_n(c, s, c.seg[SEG_CS].sel);
    push_n(c, s, c.rip);
    far_jump(c, i.imm2, i.imm);
}

static void read_far_pointer(Cpu& c, const Insn& i, uint64_t& off, uint16_t& sel) {
    const uint64_t a = ea(c, i);
    switch (i.osz) {
    case 2: off = c.rd<2>(a); sel = static_cast<uint16_t>(c.rd<2>(a + 2)); break;
    case 4: off = c.rd<4>(a); sel = static_cast<uint16_t>(c.rd<2>(a + 4)); break;
    default: off = c.rd<8>(a); sel = static_cast<uint16_t>(c.rd<2>(a + 8)); break;
    }
}

void jmp_far_rm(Cpu& c, const Insn& i) {
    uint64_t off;
    uint16_t sel;
    read_far_pointer(c, i, off, sel);
    far_jump(c, sel, off);
}

void call_far_rm(Cpu& c, const Insn& i) {
    uint64_t off;
    uint16_t sel;
    read_far_pointer(c, i, off, sel);
    const int s = i.osz;
    push_n(c, s, c.seg[SEG_CS].sel);
    push_n(c, s, c.rip);
    far_jump(c, sel, off);
}

void retf(Cpu& c, const Insn& i) {
    const int s = (c.mode == 64 && !(i.flags & IF_REX) && i.osz == 4) ? 4 : i.osz;
    const uint64_t off = pop_n(c, s);
    const uint16_t sel = static_cast<uint16_t>(pop_n(c, s));
    const uint64_t mask = stack_mask(c);
    c.r[RSP] = (c.r[RSP] & ~mask) | ((c.r[RSP] + i.imm) & mask);
    if (!(c.cr0 & CR0_PE) || (c.rflags & F_VM)) {
        c.load_segment_real(SEG_CS, sel);
        c.rip = off & 0xFFFF;
        return;
    }
    const uint8_t rpl = sel & 3;
    if (rpl < c.cpl) raise_gp(sel & 0xFFFC);
    if (rpl > c.cpl) {
        const uint64_t new_sp = pop_n(c, s);
        const uint16_t new_ss = static_cast<uint16_t>(pop_n(c, s));
        load_code_segment(c, sel, rpl);
        load_segment(c, SEG_SS, new_ss);
        c.r[RSP] = new_sp;
    } else {
        load_code_segment(c, sel, c.cpl);
    }
    c.rip = (c.mode == 64) ? off : (off & 0xFFFFFFFF);
}

// ---------------------------------------------------------------------------
// Segment registers

void mov_to_sreg(Cpu& c, const Insn& i) {
    const uint8_t s = i.op;
    if (s == SEG_CS || s > SEG_GS) raise_ud();
    const uint16_t sel = static_cast<uint16_t>(rd_rm<2>(c, i));
    load_segment(c, s, sel);
    if (s == SEG_SS) c.irq_shadow = true;
}

void mov_from_sreg(Cpu& c, const Insn& i) {
    if (i.op > SEG_GS) raise_ud();
    const uint16_t sel = c.seg[i.op].sel;
    if (i.is_mem()) c.wr<2>(ea(c, i), sel);
    else if (i.osz == 2) c.set<2>(i.rm, sel);
    else if (i.osz == 4) c.set<4>(i.rm, sel);
    else c.r[i.rm] = sel;
}

void push_sreg(Cpu& c, const Insn& i) { push_n(c, i.osz, c.seg[i.op].sel); }

void pop_sreg(Cpu& c, const Insn& i) {
    const uint64_t old = c.r[RSP];
    const uint16_t sel = static_cast<uint16_t>(pop_n(c, i.osz));
    try {
        load_segment(c, i.op, sel);
    } catch (...) {
        c.r[RSP] = old;
        throw;
    }
    if (i.op == SEG_SS) c.irq_shadow = true;
}

void load_far_ptr(Cpu& c, const Insn& i) {
    uint64_t off;
    uint16_t sel;
    read_far_pointer(c, i, off, sel);
    load_segment(c, i.op, sel);
    if (i.osz == 2) c.set<2>(i.reg, off);
    else if (i.osz == 4) c.set<4>(i.reg, off);
    else c.r[i.reg] = off;
}

void lar_lsl(Cpu& c, const Insn& i) {
    const uint16_t sel = static_cast<uint16_t>(rd_rm<2>(c, i));
    bool ok = (sel & ~3u) != 0;
    uint64_t d = ok ? descriptor_read(c, sel, ok) : 0;
    c.materialize();
    if (!ok) { c.rflags &= ~F_ZF; return; }
    uint64_t v;
    if (i.op == 0) {
        v = d >> 32 & 0x00F0FF00;
    } else {
        v = (d & 0xFFFF) | (((d >> 48) & 0xF) << 16);
        if (d & (1ull << 55)) v = (v << 12) | 0xFFF;
    }
    if (i.osz == 2) c.set<2>(i.reg, v); else if (i.osz == 4) c.set<4>(i.reg, v); else c.r[i.reg] = v;
    c.rflags |= F_ZF;
}

// ---------------------------------------------------------------------------
// Control / debug registers

static void require_cpl0(const Cpu& c) {
    if (c.cpl != 0) raise_gp(0);
}

void mov_from_cr(Cpu& c, const Insn& i) {
    require_cpl0(c);
    uint64_t v;
    switch (i.reg) {
    case 0: v = c.cr0; break;
    case 2: v = c.cr2; break;
    case 3: v = c.cr3; break;
    case 4: v = c.cr4; break;
    case 8: v = c.lapic ? (c.lapic->tpr() >> 4) : c.cr8; break;
    default: raise_ud();
    }
    if (c.mode == 64) c.r[i.rm] = v;
    else c.set<4>(i.rm, v);
}

void mov_to_cr(Cpu& c, const Insn& i) {
    require_cpl0(c);
    uint64_t v = c.r[i.rm];
    if (c.mode != 64) v = static_cast<uint32_t>(v);
    switch (i.reg) {
    case 0: {
        v |= CR0_ET;
        if ((v & CR0_PG) && !(v & CR0_PE)) raise_gp(0);
        const uint64_t old = c.cr0;
        if ((v & CR0_PG) && !(old & CR0_PG) && (c.efer & EFER_LME)) {
            if (!(c.cr4 & CR4_PAE)) raise_gp(0);
            c.efer |= EFER_LMA;
        }
        if (!(v & CR0_PG) && (old & CR0_PG) && (c.efer & EFER_LMA)) {
            if (c.mode == 64) raise_gp(0);
            c.efer &= ~EFER_LMA;
        }
        c.cr0 = v;
        if ((old ^ v) & (CR0_PG | CR0_WP | CR0_PE)) c.flush_tlb();
        c.update_mode();
        break;
    }
    case 2: c.cr2 = v; break;
    case 3:
        c.cr3 = v & ~(1ull << 63);
        c.flush_tlb();
        break;
    case 4: {
        const uint64_t old = c.cr4;
        if ((c.efer & EFER_LMA) && !(v & CR4_PAE)) raise_gp(0);
        c.cr4 = v;
        if ((old ^ v) & (CR4_PGE | CR4_PAE | CR4_PSE | CR4_PCIDE | CR4_SMEP | CR4_SMAP)) c.flush_tlb();
        break;
    }
    case 8:
        c.cr8 = v & 0xF;
        if (c.lapic) c.lapic->set_tpr(static_cast<uint32_t>((v & 0xF) << 4));
        break;
    default:
        raise_ud();
    }
}

void mov_from_dr(Cpu& c, const Insn& i) {
    require_cpl0(c);
    uint8_t r = i.reg & 7;
    if (r == 4) r = 6;
    if (r == 5) r = 7;
    c.r[i.rm] = c.dr[r];
}

void mov_to_dr(Cpu& c, const Insn& i) {
    require_cpl0(c);
    uint8_t r = i.reg & 7;
    if (r == 4) r = 6;
    if (r == 5) r = 7;
    c.dr[r] = c.r[i.rm];
}

void clts(Cpu& c, const Insn&) {
    require_cpl0(c);
    c.cr0 &= ~CR0_TS;
}

void wbinvd(Cpu& c, const Insn&) { require_cpl0(c); }

// ---------------------------------------------------------------------------
// MSRs

namespace {

bool is_canonical(uint64_t a) { return static_cast<uint64_t>(static_cast<int64_t>(a << 16) >> 16) == a; }

struct Pmu {
    uint64_t evtsel[8] = {};
    uint64_t pmc[8] = {};
    uint64_t fixed[3] = {};
    uint64_t fixed_base[3] = {};
    uint64_t fixed_ctrl = 0, global_ctrl = 0, global_status = 0;
};
Pmu g_pmu[64];

// Machine-check architecture as QEMU models it: 10 banks, MCG_CTL present,
// software error recovery supported; no errors are ever logged.
constexpr uint32_t MCE_BANKS = 10;
constexpr uint64_t MCG_CAP_VALUE = (1ull << 24) | (1ull << 8) | MCE_BANKS;   // SER_P | CTL_P | count
struct Mce {
    uint64_t mcg_ctl = ~0ull;
    uint64_t bank[MCE_BANKS][4];   // CTL, STATUS, ADDR, MISC
    Mce() {
        for (auto& b : bank) { b[0] = ~0ull; b[1] = b[2] = b[3] = 0; }
    }
};
Mce g_mce[64];

uint64_t fixed_counter_value(Cpu& c, int n) {
    Pmu& p = g_pmu[c.id & 63];
    const bool on = ((p.fixed_ctrl >> (4 * n)) & 3) && ((p.global_ctrl >> (32 + n)) & 1);
    if (!on) return p.fixed[n];
    const uint64_t live = (n == 0) ? c.icount : c.cycles;
    return (p.fixed[n] + live - p.fixed_base[n]) & ((1ull << 48) - 1);
}

void freeze_fixed(Cpu& c) {
    Pmu& p = g_pmu[c.id & 63];
    for (int n = 0; n < 3; ++n) {
        p.fixed[n] = fixed_counter_value(c, n);
        p.fixed_base[n] = (n == 0) ? c.icount : c.cycles;
    }
}

bool read_msr(Cpu& c, uint32_t msr, uint64_t& v) {
    const bool desktop = c.m->platform_info_valid();
    switch (msr) {
    case 0x10: v = c.read_tsc(); return true;                    // IA32_TIME_STAMP_COUNTER
    case 0x17: v = 0; return true;                               // IA32_PLATFORM_ID
    case 0x1B: v = c.apic_base; return true;                     // IA32_APIC_BASE
    case 0x3A: v = c.feature_control; return true;               // IA32_FEATURE_CONTROL
    case 0x3B: v = c.tsc_adjust; return true;                    // IA32_TSC_ADJUST
    case 0x8B: v = 0x100000000ull; return true;                  // IA32_BIOS_SIGN_ID (ucode rev 1)
    case 0xCE:                                                   // MSR_PLATFORM_INFO
        if (!desktop) return false;
        v = ((c.m->tsc_hz() / 100000000ull) & 0xFF) << 8;
        return true;
    case 0xFE: v = desktop ? 0x50A : 0x508; return true;         // IA32_MTRRCAP: WC, fixed, 10 (Ivy Bridge) / 8 (QEMU) ranges
    case 0x174: v = c.sysenter_cs; return true;
    case 0x175: v = c.sysenter_esp; return true;
    case 0x176: v = c.sysenter_eip; return true;
    case 0x179: v = MCG_CAP_VALUE; return true;                  // IA32_MCG_CAP
    case 0x17A: v = c.mcg_status; return true;
    case 0x17B: v = g_mce[c.id & 63].mcg_ctl; return true;       // IA32_MCG_CTL
    case 0x1A0: v = c.misc_enable; return true;
    case 0x277: v = c.pat; return true;
    case 0x2FF: v = c.mtrr_def_type; return true;
    case 0x250: v = c.mtrr_fixed[0]; return true;
    case 0x258: v = c.mtrr_fixed[1]; return true;
    case 0x259: v = c.mtrr_fixed[2]; return true;
    case 0xC0000080: v = c.efer; return true;
    case 0xC0000081: v = c.star; return true;
    case 0xC0000082: v = c.lstar; return true;
    case 0xC0000083: v = c.cstar; return true;
    case 0xC0000084: v = c.sfmask; return true;
    case 0xC0000100: v = c.seg[SEG_FS].base; return true;
    case 0xC0000101: v = c.seg[SEG_GS].base; return true;
    case 0xC0000102: v = c.kernel_gs_base; return true;
    case 0xC0000103: v = c.tsc_aux; return true;
    default: break;
    }
    if (msr >= 0x200 && msr <= (desktop ? 0x213u : 0x20Fu)) { v = c.mtrr_var[msr - 0x200]; return true; }
    if (msr >= 0x268 && msr <= 0x26F) { v = c.mtrr_fixed[3 + msr - 0x268]; return true; }
    if (msr >= 0x400 && msr < 0x400 + 4 * MCE_BANKS) { v = g_mce[c.id & 63].bank[(msr - 0x400) / 4][msr & 3]; return true; }
    if (desktop) {
        switch (msr) {
        case 0x0: case 0x1: v = 0; return true;             // IA32_P5_MC_ADDR / IA32_P5_MC_TYPE
        case 0x6: v = c.monitor_filter; return true;        // IA32_MONITOR_FILTER_SIZE
        case 0x2E: v = c.pic_msg_control; return true;      // MSR_PIC_MSG_CONTROL
        case 0x1D9: v = c.debugctl; return true;            // IA32_DEBUGCTL
        case 0x3F1: v = c.pebs_enable; return true;         // IA32_PEBS_ENABLE
        default: break;
        }
        Pmu& p = g_pmu[c.id & 63];
        if (msr >= 0xC1 && msr <= 0xC4) { v = p.pmc[msr - 0xC1]; return true; }
        if (msr >= 0x186 && msr <= 0x189) { v = p.evtsel[msr - 0x186]; return true; }
        if (msr >= 0x309 && msr <= 0x30B) { v = fixed_counter_value(c, static_cast<int>(msr - 0x309)); return true; }
        switch (msr) {
        case 0x345: v = 0x31C3; return true;              // IA32_PERF_CAPABILITIES
        case 0x38D: v = p.fixed_ctrl; return true;
        case 0x38E: v = p.global_status; return true;
        case 0x38F: v = p.global_ctrl; return true;
        case 0x390: v = 0; return true;
        case 0x198: v = (c.m->tsc_hz() / 100000000ull) << 8; return true;   // IA32_PERF_STATUS
        case 0x199: v = (c.m->tsc_hz() / 100000000ull) << 8; return true;   // IA32_PERF_CTL
        case 0x19C: v = 0x88400000; return true;          // IA32_THERM_STATUS: valid, 64C margin
        case 0x1A2: v = 100ull << 16; return true;        // MSR_TEMPERATURE_TARGET: TjMax 100C
        case 0x1B1: v = 0x88400000; return true;          // IA32_PACKAGE_THERM_STATUS
        case 0xE7: v = c.cycles; return true;             // IA32_MPERF
        case 0xE8: v = c.cycles; return true;             // IA32_APERF
        default: break;
        }
    }
    return false;
}

bool write_msr(Cpu& c, uint32_t msr, uint64_t v) {
    const bool desktop = c.m->platform_info_valid();
    switch (msr) {
    case 0x10: c.tsc_offset = v - c.cycles; return true;
    case 0x1B:
        c.apic_base = (v & ~0x100ull) | (c.apic_base & 0x100);
        if (c.lapic) c.lapic->set_enabled_by_msr((v >> 11) & 1);
        return true;
    case 0x3A: return false;                                     // locked
    case 0x3B: c.tsc_offset += v - c.tsc_adjust; c.tsc_adjust = v; return true;
    case 0x8B: return true;
    case 0x174: c.sysenter_cs = v; return true;
    case 0x175: c.sysenter_esp = v; return true;
    case 0x176: c.sysenter_eip = v; return true;
    case 0x17A: c.mcg_status = v; return true;
    case 0x17B:                                                  // only all-zeros / all-ones
        if (v == 0 || v == ~0ull) g_mce[c.id & 63].mcg_ctl = v;
        return true;
    case 0x1A0: c.misc_enable = v; return true;
    case 0x277: c.pat = v; return true;
    case 0x2FF: c.mtrr_def_type = v; return true;
    case 0x250: c.mtrr_fixed[0] = v; return true;
    case 0x258: c.mtrr_fixed[1] = v; return true;
    case 0x259: c.mtrr_fixed[2] = v; return true;
    case 0xC0000080: {
        uint64_t nv = (v & (EFER_SCE | EFER_LME | EFER_NXE)) | (c.efer & EFER_LMA);
        if ((c.cr0 & CR0_PG) && ((nv ^ c.efer) & EFER_LME)) return false;
        if ((nv ^ c.efer) & EFER_NXE) c.flush_tlb();
        c.efer = nv;
        return true;
    }
    case 0xC0000081: c.star = v; return true;
    case 0xC0000082: if (!is_canonical(v)) return false; c.lstar = v; return true;
    case 0xC0000083: if (!is_canonical(v)) return false; c.cstar = v; return true;
    case 0xC0000084: c.sfmask = v & 0xFFFFFFFF; return true;
    case 0xC0000100: if (!is_canonical(v)) return false; c.seg[SEG_FS].base = v; c.update_mode(); return true;
    case 0xC0000101: if (!is_canonical(v)) return false; c.seg[SEG_GS].base = v; c.update_mode(); return true;
    case 0xC0000102: if (!is_canonical(v)) return false; c.kernel_gs_base = v; return true;
    case 0xC0000103: c.tsc_aux = v & 0xFFFFFFFF; return true;
    default: break;
    }
    if (msr >= 0x200 && msr <= (desktop ? 0x213u : 0x20Fu)) { c.mtrr_var[msr - 0x200] = v; return true; }
    if (msr >= 0x268 && msr <= 0x26F) { c.mtrr_fixed[3 + msr - 0x268] = v; return true; }
    if (msr >= 0x400 && msr < 0x400 + 4 * MCE_BANKS) {
        // MCi_CTL accepts only 0 / all-ones; STATUS, ADDR and MISC accept anything (QEMU behaviour)
        if ((msr & 3) != 0 || v == 0 || v == ~0ull) g_mce[c.id & 63].bank[(msr - 0x400) / 4][msr & 3] = v;
        return true;
    }
    if (desktop) {
        switch (msr) {
        case 0x0: case 0x1: return true;
        case 0x6: c.monitor_filter = v & 0xFFFF; return true;
        case 0x2E:           // MSR_PIC_MSG_CONTROL: bit 10 = TPR message disable
            if (v & ~0x400ull) return false;
            c.pic_msg_control = v;
            return true;
        case 0x1D9:          // IA32_DEBUGCTL: LBR, BTF, TR, BTS, BTINT, BTS_OFF_*, FREEZE_*, RTM bits
            if (v & ~0xFFC3ull) return false;
            c.debugctl = v;
            return true;
        case 0x3F1: c.pebs_enable = v & 0xF0000000Full; return true;   // IA32_PEBS_ENABLE
        default: break;
        }
        Pmu& p = g_pmu[c.id & 63];
        if (msr >= 0xC1 && msr <= 0xC4) { p.pmc[msr - 0xC1] = v & ((1ull << 48) - 1); return true; }
        if (msr >= 0x186 && msr <= 0x189) { p.evtsel[msr - 0x186] = v; return true; }
        if (msr >= 0x309 && msr <= 0x30B) {
            const int n = static_cast<int>(msr - 0x309);
            p.fixed[n] = v & ((1ull << 48) - 1);
            p.fixed_base[n] = (n == 0) ? c.icount : c.cycles;
            return true;
        }
        switch (msr) {
        case 0x38D: freeze_fixed(c); p.fixed_ctrl = v; return true;
        case 0x38F: freeze_fixed(c); p.global_ctrl = v; return true;
        case 0x390: p.global_status &= ~v; return true;
        case 0x199: return true;
        case 0x19C: case 0x1B1: return true;
        default: break;
        }
    }
    return false;
}

} // namespace

void rdmsr(Cpu& c, const Insn&) {
    require_cpl0(c);
    const uint32_t msr = static_cast<uint32_t>(c.r[RCX]);
    uint64_t v = 0;
    if (!read_msr(c, msr, v)) {
        // QEMU's TCG reads unimplemented MSRs as 0; real hardware raises #GP
        const bool fault = c.m->platform_info_valid();
        if (c.m->verbose() >= 2) std::fprintf(stderr, "[x86] cpu%d: rdmsr 0x%x -> %s\n", c.id, msr, fault ? "#GP" : "0");
        if (fault) raise_gp(0);
        v = 0;
    }
    c.r[RAX] = static_cast<uint32_t>(v);
    c.r[RDX] = v >> 32;
}

void wrmsr(Cpu& c, const Insn&) {
    require_cpl0(c);
    const uint32_t msr = static_cast<uint32_t>(c.r[RCX]);
    const uint64_t v = (c.r[RDX] << 32) | static_cast<uint32_t>(c.r[RAX]);
    if (!write_msr(c, msr, v)) {
        // QEMU's TCG ignores writes to unimplemented MSRs; real hardware raises #GP
        const bool fault = c.m->platform_info_valid();
        if (c.m->verbose() >= 2)
            std::fprintf(stderr, "[x86] cpu%d: wrmsr 0x%x <- 0x%llx -> %s\n", c.id, msr, static_cast<unsigned long long>(v),
                         fault ? "#GP" : "ignored");
        if (fault) raise_gp(0);
    }
}

// ---------------------------------------------------------------------------
// CPUID (Haswell, matching what QEMU's TCG exposes for -cpu Haswell)

static void cpuid_leaf(Cpu& c, uint32_t leaf, uint32_t sub, uint32_t& a, uint32_t& b, uint32_t& cx, uint32_t& d) {
    a = b = cx = d = 0;
    const uint32_t ncpu = c.m->num_cpus();
    const bool desktop = c.m->platform_info_valid();
    auto str4 = [](const char* s) {
        return static_cast<uint32_t>(static_cast<uint8_t>(s[0])) | static_cast<uint32_t>(static_cast<uint8_t>(s[1])) << 8 |
               static_cast<uint32_t>(static_cast<uint8_t>(s[2])) << 16 | static_cast<uint32_t>(static_cast<uint8_t>(s[3])) << 24;
    };
    switch (leaf) {
    case 0:
        a = desktop ? 0xD : 0xD;
        b = str4("Genu"); d = str4("ineI"); cx = str4("ntel");
        break;
    case 1:
        a = 0x000306C4;
        b = (c.apic_id << 24) | (1u << 16) | (8u << 8);
        cx = (1u << 0)            // SSE3
           | (1u << 1)            // PCLMULQDQ
           | (1u << 9)            // SSSE3
           | (1u << 12)           // FMA
           | (1u << 13)           // CX16
           | (1u << 19)           // SSE4.1
           | (1u << 20)           // SSE4.2
           | (1u << 22)           // MOVBE
           | (1u << 23)           // POPCNT
           | (1u << 25)           // AES
           | (1u << 26)           // XSAVE
           | (1u << 28)           // AVX
           | (1u << 30);          // RDRAND
        if (c.cr4 & CR4_OSXSAVE) cx |= 1u << 27;
        if (desktop) cx |= (1u << 17) | (1u << 24);   // PCID, TSC-deadline is not modelled -> leave off
        if (desktop) cx &= ~(1u << 24);
        d = 0x078BFBFD;           // FPU DE PSE TSC MSR PAE MCE CX8 APIC SEP MTRR PGE MCA CMOV PAT PSE36 CLFSH MMX FXSR SSE SSE2
        break;
    case 2:
        a = 0x00000001; b = 0; cx = 0x0000004D; d = 0x002C307D;
        break;
    case 4: {
        const uint32_t cores_minus1 = (ncpu > 0 ? 0 : 0);
        switch (sub) {
        case 0: a = 0x121 | (cores_minus1 << 26); b = (7u << 22) | 63; cx = 63; d = 1; break;          // L1D 32K
        case 1: a = 0x122 | (cores_minus1 << 26); b = (7u << 22) | 63; cx = 63; d = 1; break;          // L1I 32K
        case 2: a = 0x143 | (cores_minus1 << 26); b = (15u << 22) | 63; cx = 4095; d = 1; break;       // L2 4M
        case 3: a = 0x163 | (cores_minus1 << 26); b = (15u << 22) | 63; cx = 16383; d = 6; break;      // L3 16M
        default: break;
        }
        break;
    }
    case 5: a = 64; b = 64; cx = 3; d = 0; break;
    case 6: a = 4; break;                                // ARAT
    case 7:
        if (sub == 0) {
            b = (1u << 0)     // FSGSBASE
              | (1u << 1)     // TSC_ADJUST
              | (1u << 3)     // BMI1
              | (1u << 5)     // AVX2
              | (1u << 7)     // SMEP
              | (1u << 8)     // BMI2
              | (1u << 9)     // ERMS
              | (1u << 10);   // INVPCID
        }
        break;
    case 0xA:
        if (desktop) { a = 0x07300403; b = 0; d = 0x00000603; }   // v3, 4 GP x 48 bit, 3 fixed x 48 bit
        break;
    case 0xB:
        if (sub == 0) { a = 0; b = 1; cx = 0x100; }
        else if (sub == 1) { a = 0; b = 1; cx = 0x201; }
        else { cx = sub; }
        d = c.apic_id;
        break;
    case 0xD:
        if (sub == 0) { a = 7; b = (c.xcr0 & 4) ? 832 : 576; cx = 832; d = 0; }
        else if (sub == 1) { a = 1; }                    // XSAVEOPT
        else if (sub == 2) { a = 256; b = 576; }
        break;
    case 0x80000000: a = 0x80000008; break;
    case 0x80000001:
        cx = (1u << 0) | (1u << 5) | (1u << 8);          // LAHF_LM, ABM (LZCNT), PREFETCHW
        d = (1u << 11) | (1u << 20) | (1u << 26) | (1u << 27) | (1u << 29);   // SYSCALL NX PDPE1GB RDTSCP LM
        break;
    case 0x80000002: case 0x80000003: case 0x80000004: {
        static const char qemu_brand[49] = "Intel Core Processor (Haswell)";
        static const char desk_brand[49] = "Intel(R) Core(TM) CPU (rtos_sim desktop model)";
        const char* brand = desktop ? desk_brand : qemu_brand;
        char buf[49] = {};
        std::memcpy(buf, brand, std::strlen(brand));
        const char* p = buf + (leaf - 0x80000002) * 16;
        a = str4(p); b = str4(p + 4); cx = str4(p + 8); d = str4(p + 12);
        break;
    }
    case 0x80000006: cx = (4096u << 16) | (0x6u << 12) | 64; break;
    case 0x80000007: d = desktop ? (1u << 8) : 0; break;   // invariant TSC on the desktop model
    case 0x80000008: a = 0x3028; break;                   // 40-bit physical, 48-bit linear
    default:
        if (leaf > 0xD && leaf < 0x80000000) cpuid_leaf(c, 0xD, sub, a, b, cx, d);   // Intel: highest basic leaf
        break;
    }
}

void cpuid(Cpu& c, const Insn&) {
    uint32_t a, b, cx, d;
    cpuid_leaf(c, static_cast<uint32_t>(c.r[RAX]), static_cast<uint32_t>(c.r[RCX]), a, b, cx, d);
    c.r[RAX] = a;
    c.r[RBX] = b;
    c.r[RCX] = cx;
    c.r[RDX] = d;
}

// ---------------------------------------------------------------------------
// Time stamp counter

static void note_tsc_poll(Cpu& c) {
    if (!c.m->config().spin_yield) return;
    if (c.ip_start == c.last_tsc_rip && c.icount - c.last_tsc_icount < 512) {
        if (++c.tsc_spin >= 16) {
            ++c.m->stat_yields;
            c.m->yield(c);
        }
    } else {
        c.tsc_spin = 0;
    }
    c.last_tsc_rip = c.ip_start;
    c.last_tsc_icount = c.icount;
}

void rdtsc(Cpu& c, const Insn&) {
    if ((c.cr4 & (1ull << 2)) && c.cpl != 0) raise_gp(0);   // CR4.TSD
    const uint64_t t = c.read_tsc();
    c.r[RAX] = static_cast<uint32_t>(t);
    c.r[RDX] = t >> 32;
    note_tsc_poll(c);
}

void rdtscp(Cpu& c, const Insn& i) {
    if (i.op == 0xFF) {   // RDPID
        c.r[i.rm] = c.tsc_aux;
        return;
    }
    if ((c.cr4 & (1ull << 2)) && c.cpl != 0) raise_gp(0);
    const uint64_t t = c.read_tsc();
    c.r[RAX] = static_cast<uint32_t>(t);
    c.r[RDX] = t >> 32;
    c.r[RCX] = static_cast<uint32_t>(c.tsc_aux);
    note_tsc_poll(c);
}

void rdpmc(Cpu& c, const Insn&) {
    if (c.cpl != 0 && !(c.cr4 & (1ull << 8))) raise_gp(0);
    const uint32_t idx = static_cast<uint32_t>(c.r[RCX]);
    uint64_t v = 0;
    if (c.m->platform_info_valid()) {
        if (idx & 0x40000000u) {
            if ((idx & 0xFF) > 2) raise_gp(0);
            v = fixed_counter_value(c, static_cast<int>(idx & 0xFF));
        } else {
            if (idx > 3) raise_gp(0);
            v = g_pmu[c.id & 63].pmc[idx];
        }
    }
    c.r[RAX] = static_cast<uint32_t>(v);
    c.r[RDX] = (v >> 32) & 0xFFFF;
}

// ---------------------------------------------------------------------------
// Group 6 / 7: descriptor tables, TLB, SWAPGS, XGETBV...

void group6(Cpu& c, const Insn& i) {
    if (!(c.cr0 & CR0_PE)) raise_ud();
    switch (i.op) {
    case 0:   // SLDT
        if (i.is_mem()) c.wr<2>(ea(c, i), c.ldtr.sel); else c.set<4>(i.rm, c.ldtr.sel);
        break;
    case 1:   // STR
        if (i.is_mem()) c.wr<2>(ea(c, i), c.tr.sel); else c.set<4>(i.rm, c.tr.sel);
        break;
    case 2: { // LLDT
        require_cpl0(c);
        const uint16_t sel = static_cast<uint16_t>(rd_rm<2>(c, i));
        if ((sel & ~3u) == 0) { c.ldtr = Segment{}; c.ldtr.attr = 0; break; }
        if (sel & 4) raise_gp(sel & 0xFFFC);
        bool ok;
        const uint64_t d = descriptor_read(c, sel, ok);
        if (!ok) raise_gp(sel & 0xFFFC);
        Segment s = segment_from_desc(sel, d);
        if ((s.attr & 0x1F) != 0x02) raise_gp(sel & 0xFFFC);
        if (c.efer & EFER_LMA) s.base |= (c.rd_sys(c.gdtr.base + (sel & ~7u) + 8, 8) & 0xFFFFFFFF) << 32;
        c.ldtr = s;
        break;
    }
    case 3: { // LTR
        require_cpl0(c);
        const uint16_t sel = static_cast<uint16_t>(rd_rm<2>(c, i));
        if ((sel & ~3u) == 0 || (sel & 4)) raise_gp(sel & 0xFFFC);
        bool ok;
        const uint64_t d = descriptor_read(c, sel, ok);
        if (!ok) raise_gp(sel & 0xFFFC);
        Segment s = segment_from_desc(sel, d);
        const uint8_t type = s.attr & 0x1F;
        if (type != 0x09 && type != 0x01) raise_gp(sel & 0xFFFC);
        if (!s.present()) raise_fault(EX_NP, sel & 0xFFFC);
        if (c.efer & EFER_LMA) s.base |= (c.rd_sys(c.gdtr.base + (sel & ~7u) + 8, 8) & 0xFFFFFFFF) << 32;
        // mark busy
        c.wr_sys(c.gdtr.base + (sel & ~7u), 8, d | (2ull << 40));
        s.attr |= 2;
        c.tr = s;
        break;
    }
    case 4: case 5: { // VERR / VERW
        const uint16_t sel = static_cast<uint16_t>(rd_rm<2>(c, i));
        bool ok = (sel & ~3u) != 0;
        uint64_t d = ok ? descriptor_read(c, sel, ok) : 0;
        c.materialize();
        bool good = false;
        if (ok) {
            const Segment s = segment_from_desc(sel, d);
            if ((s.attr & 0x10) && s.present()) good = (i.op == 4) ? (!s.is_code() || (s.attr & 2)) : (!s.is_code() && (s.attr & 2));
        }
        c.rflags = good ? (c.rflags | F_ZF) : (c.rflags & ~F_ZF);
        break;
    }
    default:
        raise_ud();
    }
}

void group7(Cpu& c, const Insn& i) {
    if (!i.is_mem()) {
        const uint8_t rm = i.rm & 7;
        switch (i.op) {
        case 1:
            if (rm == 0 || rm == 1) {   // MONITOR / MWAIT: treat MWAIT as HLT-like wait
                require_cpl0(c);
                if (rm == 1) { c.halted = true; c.stop_block = true; }
                return;
            }
            raise_ud();
        case 2:
            if (rm == 0) {   // XGETBV
                if (!(c.cr4 & CR4_OSXSAVE)) raise_ud();
                if (static_cast<uint32_t>(c.r[RCX]) != 0) raise_gp(0);
                c.r[RAX] = static_cast<uint32_t>(c.xcr0);
                c.r[RDX] = c.xcr0 >> 32;
                return;
            }
            if (rm == 1) {   // XSETBV
                require_cpl0(c);
                if (!(c.cr4 & CR4_OSXSAVE)) raise_ud();
                const uint64_t v = (c.r[RDX] << 32) | static_cast<uint32_t>(c.r[RAX]);
                if (static_cast<uint32_t>(c.r[RCX]) != 0 || !(v & 1) || (v & ~7ull) || ((v & 4) && !(v & 2))) raise_gp(0);
                c.xcr0 = v;
                return;
            }
            raise_ud();
        case 4:   // SMSW reg
            if (i.osz == 2) c.set<2>(i.rm, c.cr0); else if (i.osz == 4) c.set<4>(i.rm, c.cr0); else c.r[i.rm] = c.cr0;
            return;
        case 6: { // LMSW reg
            require_cpl0(c);
            const uint64_t v = c.r[i.rm] & 0xF;
            c.cr0 = (c.cr0 & ~0xEull) | (v & 0xE) | (c.cr0 & 1) | (v & 1);
            c.update_mode();
            return;
        }
        case 7:
            if (rm == 0) {   // SWAPGS
                if (c.mode != 64) raise_ud();
                require_cpl0(c);
                std::swap(c.seg[SEG_GS].base, c.kernel_gs_base);
                c.update_mode();
                return;
            }
            if (rm == 1) { rdtscp(c, i); return; }
            raise_ud();
        default:
            raise_ud();
        }
    }
    const uint64_t a = ea(c, i);
    switch (i.op) {
    case 0: case 1: {   // SGDT / SIDT
        const DescTable& t = (i.op == 0) ? c.gdtr : c.idtr;
        c.wr<2>(a, t.limit);
        if (c.mode == 64) c.wr<8>(a + 2, t.base);
        else c.wr<4>(a + 2, t.base & 0xFFFFFFFF);
        return;
    }
    case 2: case 3: {   // LGDT / LIDT
        require_cpl0(c);
        DescTable t;
        t.limit = static_cast<uint16_t>(c.rd<2>(a));
        if (c.mode == 64) t.base = c.rd<8>(a + 2);
        else t.base = c.rd<4>(a + 2) & (i.osz == 2 ? 0xFFFFFF : 0xFFFFFFFF);
        if (i.op == 2) c.gdtr = t; else c.idtr = t;
        return;
    }
    case 4: c.wr<2>(a, c.cr0); return;   // SMSW m16
    case 6: {                            // LMSW m16
        require_cpl0(c);
        const uint64_t v = c.rd<2>(a) & 0xF;
        c.cr0 = (c.cr0 & ~0xEull) | (v & 0xE) | (c.cr0 & 1) | (v & 1);
        c.update_mode();
        return;
    }
    case 7:   // INVLPG
        require_cpl0(c);
        c.flush_tlb_page(a);
        return;
    default:
        raise_ud();
    }
}

void invpcid(Cpu& c, const Insn& i) {
    require_cpl0(c);
    (void)i;
    c.flush_tlb();
}

// ---------------------------------------------------------------------------
// Group 15: FXSAVE / XSAVE / fences / FSGSBASE

static void xsave(Cpu& c, uint64_t a, uint64_t rfbm) {
    if (a & 63) raise_gp(0);
    // legacy region: x87 + SSE (fx_save writes both; MXCSR is part of it)
    if (rfbm & 3) fx_save(c, a, true);
    uint64_t bv = c.rd<8>(a + 512);
    bv = (bv & ~rfbm) | (rfbm & 7);
    if (rfbm & 4) {
        for (int r = 0; r < 16; ++r) c.write_bytes(a + 576 + r * 16, c.ymm[r] + 16, 16);
    }
    c.wr<8>(a + 512, bv);
}

static void xrstor(Cpu& c, uint64_t a, uint64_t rfbm) {
    if (a & 63) raise_gp(0);
    const uint64_t bv = c.rd<8>(a + 512);
    const uint64_t comp = c.rd<8>(a + 520);
    if (comp & (1ull << 63)) raise_gp(0);   // compacted format not supported (no XSAVEC)
    if (rfbm & 3) {
        uint8_t buf[512];
        c.read_bytes(a, buf, 512);
        if ((rfbm & 1) && !(bv & 1)) {   // x87 init state
            c.fcw = 0x37F; c.fsw = 0; c.ftop = 0; c.ftag_valid = 0; c.fop = 0; c.fip = c.fdp = 0;
        } else if (rfbm & 1) {
            uint16_t w;
            std::memcpy(&w, buf, 2); c.fcw = w;
            std::memcpy(&w, buf + 2, 2); c.fsw = w; c.ftop = (w >> 11) & 7;
            c.ftag_valid = buf[4];
            for (int k = 0; k < 8; ++k) {
                f80 v = 0;
                std::memcpy(&v, buf + 32 + k * 16, 10);
                c.st[(c.ftop + k) & 7] = v;
            }
        }
        if (rfbm & 2) {
            if (bv & 2) for (int r = 0; r < 16; ++r) std::memcpy(c.ymm[r], buf + 160 + r * 16, 16);
            else for (int r = 0; r < 16; ++r) std::memset(c.ymm[r], 0, 16);
        }
        if (rfbm & 6) {
            uint32_t mx;
            std::memcpy(&mx, buf + 24, 4);
            if (mx & 0xFFFF0000u) raise_gp(0);
            c.mxcsr = mx;
        }
    }
    if (rfbm & 4) {
        if (bv & 4) for (int r = 0; r < 16; ++r) c.read_bytes(a + 576 + r * 16, c.ymm[r] + 16, 16);
        else for (int r = 0; r < 16; ++r) std::memset(c.ymm[r] + 16, 0, 16);
    }
}

void group15(Cpu& c, const Insn& i) {
    if (i.flags & IF_VEX) {   // VLDMXCSR / VSTMXCSR
        if (!i.is_mem() || (i.op != 2 && i.op != 3) || i.vl || i.vreg || i.pfx) raise_ud();
        if (!(c.cr4 & CR4_OSXSAVE) || (c.xcr0 & 6) != 6) raise_ud();
        if (c.cr0 & CR0_TS) raise_fault(EX_NM);
    }
    if (!i.is_mem()) {
        const uint8_t op = i.op;
        if (i.pfx == 2 && op <= 3) {   // RDFSBASE / RDGSBASE / WRFSBASE / WRGSBASE
            if (c.mode != 64 || !(c.cr4 & CR4_FSGSBASE)) raise_ud();
            const uint8_t s = (op & 1) ? SEG_GS : SEG_FS;
            if (op < 2) {
                if (i.osz == 8) c.r[i.rm] = c.seg[s].base; else c.set<4>(i.rm, c.seg[s].base);
            } else {
                uint64_t v = (i.osz == 8) ? c.r[i.rm] : static_cast<uint32_t>(c.r[i.rm]);
                if (!is_canonical(v)) raise_gp(0);
                c.seg[s].base = v;
                c.update_mode();
            }
            return;
        }
        if (op >= 5) return;   // LFENCE / MFENCE / SFENCE
        raise_ud();
    }
    const uint64_t a = ea(c, i);
    switch (i.op) {
    case 0:   // FXSAVE
        if (a & 15) raise_gp(0);
        fx_save(c, a, false);
        return;
    case 1:   // FXRSTOR
        if (a & 15) raise_gp(0);
        fx_restore(c, a);
        return;
    case 2: { // LDMXCSR
        const uint32_t v = static_cast<uint32_t>(c.rd<4>(a));
        if (v & 0xFFFF0000u) raise_gp(0);
        c.mxcsr = v;
        return;
    }
    case 3: c.wr<4>(a, c.mxcsr); return;   // STMXCSR
    case 4: case 6: {                       // XSAVE / XSAVEOPT
        if (!(c.cr4 & CR4_OSXSAVE)) raise_ud();
        if (i.op == 6 && i.pfx == 1) return;   // CLWB
        const uint64_t rfbm = ((c.r[RDX] << 32) | static_cast<uint32_t>(c.r[RAX])) & c.xcr0;
        xsave(c, a, rfbm);
        return;
    }
    case 5: { // XRSTOR
        if (!(c.cr4 & CR4_OSXSAVE)) raise_ud();
        const uint64_t rfbm = ((c.r[RDX] << 32) | static_cast<uint32_t>(c.r[RAX])) & c.xcr0;
        xrstor(c, a, rfbm);
        return;
    }
    case 7:   // CLFLUSH / CLFLUSHOPT
        (void)c.rd<1>(a);
        return;
    default:
        raise_ud();
    }
}

void cmpxchg16b(Cpu& c, const Insn& i) {
    const uint64_t a = ea(c, i);
    if (a & 15) raise_gp(0);
    const uint64_t lo = c.rd<8>(a), hi = c.rd<8>(a + 8);
    c.materialize();
    if (lo == c.r[RAX] && hi == c.r[RDX]) {
        c.wr<8>(a, c.r[RBX]);
        c.wr<8>(a + 8, c.r[RCX]);
        c.rflags |= F_ZF;
    } else {
        c.wr<8>(a, lo);
        c.wr<8>(a + 8, hi);
        c.r[RAX] = lo;
        c.r[RDX] = hi;
        c.rflags &= ~F_ZF;
    }
}

} // namespace ops
} // namespace rtos_sim::x86

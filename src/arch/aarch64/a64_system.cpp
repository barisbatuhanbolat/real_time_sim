// MMU (VMSAv8-64 stage 1, EL1&0 regime), exception entry and return, and the
// EL0 / EL1 system registers.

#include "a64_cpu.hpp"
#include "a64_devices.hpp"

#include <algorithm>

namespace rtos_sim::a64 {

namespace {

// ---------------------------------------------------------------------------
// Translation table walk

struct Walk {
    uint64_t pa = 0;
    uint8_t perms[2] = {0, 0};   // [EL0, EL1]
    uint8_t attr = 0;            // MAIR attribute index
    uint8_t sh = 0;
    uint32_t fsc = 0;            // fault status when the walk failed
};

uint64_t read_desc(Cpu& c, uint64_t pa) {
    uint64_t v = 0;
    if (!c.m->phys_read(pa, &v, 8)) return 0;   // outside RAM: reads as invalid
    return v;
}

// false: translation / access flag fault (w.fsc)
bool walk(Cpu& c, uint64_t va, Walk& w) {
    ++c.m->stat_walks;
    const uint64_t sctlr = c.sctlr;
    if (!(sctlr & 1)) {   // MMU off: flat, everything accessible
        w.pa = va & 0x0000FFFFFFFFFFFFull;
        w.perms[0] = w.perms[1] = P_R | P_W | P_X;
        return true;
    }
    const uint64_t tcr = c.tcr;
    const bool upper = (va >> 55) & 1;
    // top byte ignored for data accesses (instruction fetches use the address as it is)
    const bool tbi = upper ? ((tcr >> 38) & 1) : ((tcr >> 37) & 1);
    uint64_t addr = va;
    if (tbi) addr = upper ? (va | 0xFF00000000000000ull) : (va & 0x00FFFFFFFFFFFFFFull);
    unsigned tsz;
    unsigned grain;
    uint64_t ttbr;
    if (upper) {
        if ((tcr >> 23) & 1) { w.fsc = FSC_TRANSLATION; return false; }   // EPD1
        tsz = static_cast<unsigned>((tcr >> 16) & 0x3F);
        const unsigned tg1 = static_cast<unsigned>((tcr >> 30) & 3);
        grain = tg1 == 1 ? 14 : (tg1 == 3 ? 16 : 12);
        ttbr = c.ttbr1;
    } else {
        if ((tcr >> 7) & 1) { w.fsc = FSC_TRANSLATION; return false; }    // EPD0
        tsz = static_cast<unsigned>(tcr & 0x3F);
        const unsigned tg0 = static_cast<unsigned>((tcr >> 14) & 3);
        grain = tg0 == 2 ? 14 : (tg0 == 1 ? 16 : 12);
        ttbr = c.ttbr0;
    }
    tsz = std::clamp(tsz, 16u, 39u);
    const unsigned inputsize = 64 - tsz;
    // the address must lie in the range of the selected table
    const uint64_t top = addr >> inputsize;
    if (upper ? top != (~0ull >> inputsize) : top != 0) { w.fsc = FSC_TRANSLATION; return false; }

    const unsigned stride = grain - 3;
    const unsigned levels = (inputsize - grain + stride - 1) / stride;
    int level = 4 - static_cast<int>(levels);
    uint64_t table = ttbr & 0x0000FFFFFFFFFFFEull;
    table &= ~0x3Full;
    bool ap_no_el0 = false, ap_ro = false, uxn_t = false, pxn_t = false;
    const uint64_t oa_mask = 0x0000FFFFFFFFFFFFull;
    for (;; ++level) {
        const unsigned shift = grain + static_cast<unsigned>(3 - level) * stride;
        const unsigned idx_bits = std::min(stride, inputsize - shift);
        const uint64_t index = (addr >> shift) & ((1ull << idx_bits) - 1);
        const uint64_t desc = read_desc(c, table + index * 8);
        if (!(desc & 1)) { w.fsc = FSC_TRANSLATION + static_cast<uint32_t>(level); return false; }
        const bool is_table = (desc & 2) && level < 3;
        if (is_table) {
            ap_no_el0 |= (desc >> 61) & 1;
            ap_ro |= (desc >> 62) & 1;
            uxn_t |= (desc >> 60) & 1;
            pxn_t |= (desc >> 59) & 1;
            table = desc & oa_mask & ~((1ull << grain) - 1);
            continue;
        }
        if (level < 3) {   // block
            const bool ok = grain == 12 ? (level == 1 || level == 2) : level == 2;
            if (!ok) { w.fsc = FSC_TRANSLATION + static_cast<uint32_t>(level); return false; }
        } else if (!(desc & 2)) {
            w.fsc = FSC_TRANSLATION + 3;
            return false;
        }
        if (!(desc & (1u << 10))) { w.fsc = FSC_ACCESS + static_cast<uint32_t>(level); return false; }   // AF
        const uint64_t size_mask = (1ull << shift) - 1;
        w.pa = (desc & oa_mask & ~size_mask) | (addr & size_mask);
        w.attr = static_cast<uint8_t>((desc >> 2) & 7);
        w.sh = static_cast<uint8_t>((desc >> 8) & 3);
        // permissions (AArch64.S1HasPermissionsFault, EL1&0 regime)
        const unsigned ap = static_cast<unsigned>((desc >> 6) & 3);
        bool user_r = ap & 1, user_w = ap == 1;
        bool priv_w = !(ap & 2);
        if (ap_no_el0) user_r = user_w = false;
        if (ap_ro) priv_w = user_w = false;
        const bool wxn = (c.sctlr >> 19) & 1;
        const bool uxn = ((desc >> 54) & 1) || uxn_t, pxn = ((desc >> 53) & 1) || pxn_t;
        const bool user_xn = uxn || (user_w && wxn);
        const bool priv_xn = pxn || (priv_w && wxn) || user_w;
        w.perms[0] = static_cast<uint8_t>((user_r ? P_R : 0) | (user_w ? P_W : 0) | (user_xn ? 0 : P_X));
        w.perms[1] = static_cast<uint8_t>(P_R | (priv_w ? P_W : 0) | (priv_xn ? 0 : P_X));
        return true;
    }
}

[[noreturn]] void abort_fault(Cpu& c, uint64_t va, Access acc, uint32_t fsc) {
    ++c.m->stat_aborts;
    if (acc == Access::Exec) throw Fault{c.el ? EC_IABT : EC_IABT_LOW, fsc, va, true};
    throw Fault{c.el ? EC_DABT : EC_DABT_LOW, fsc | (acc == Access::Write ? (1u << 6) : 0u), va, true};
}

inline uint8_t need(Access acc) { return acc == Access::Read ? P_R : (acc == Access::Write ? P_W : P_X); }

} // namespace

const TlbEntry& tlb_fill(Cpu& c, uint64_t va, Access acc, int idx) {
    const uint64_t page = va & PAGE_MASK;
    TlbEntry& e = c.tlb[idx][(va >> 12) & (TLB_SIZE - 1)];
    if (e.tag == page && (e.perms & need(acc))) return e;
    Walk w;
    if (!walk(c, va, w)) abort_fault(c, va, acc, w.fsc);
    if (!(w.perms[idx] & need(acc))) {
        // permission fault; the level is not tracked, report level 3
        abort_fault(c, va, acc, FSC_PERMISSION + 3);
    }
    Machine& m = *c.m;
    const uint64_t pa_page = w.pa & PAGE_MASK;
    uint8_t* host = m.ram_ptr(pa_page);
    // fill both regimes from the one walk
    for (int r = 0; r < 2; ++r) {
        TlbEntry& t = c.tlb[r][(va >> 12) & (TLB_SIZE - 1)];
        const uint8_t p = w.perms[r];
        t.tag = page;
        t.pa_page = pa_page;
        t.perms = p;
        t.ram = host != nullptr;
        t.addend = host ? reinterpret_cast<uintptr_t>(host) - static_cast<uintptr_t>(page) : 0;
        t.tag_r = (host && (p & P_R)) ? page : TLB_INVALID;
        t.tag_w = (host && (p & P_W) && !m.is_code_page(pa_page)) ? page : TLB_INVALID;
        t.tag_x = (host && (p & P_X)) ? page : TLB_INVALID;
    }
    return e;
}

uint64_t slow_read(Cpu& c, uint64_t va, int size, int idx) {
    if (A64_UNLIKELY((va & 0xFFF) + static_cast<uint64_t>(size) > 0x1000)) {   // crosses a page
        uint64_t v = 0;
        for (int k = 0; k < size; ++k) v |= slow_read(c, va + static_cast<uint64_t>(k), 1, idx) << (8 * k);
        return v;
    }
    if ((c.sctlr & 2) && (va & static_cast<uint64_t>(size - 1))) abort_fault(c, va, Access::Read, FSC_ALIGNMENT);
    const TlbEntry& e = tlb_fill(c, va, Access::Read, idx);
    if (e.ram) {
        uint64_t v = 0;
        std::memcpy(&v, reinterpret_cast<const void*>(e.addend + va), static_cast<size_t>(size));
        return v;
    }
    return c.m->mmio_read(&c, e.pa_page | (va & 0xFFF), size);
}

void slow_write(Cpu& c, uint64_t va, int size, uint64_t value, int idx) {
    if (A64_UNLIKELY((va & 0xFFF) + static_cast<uint64_t>(size) > 0x1000)) {
        // translate both pages first so a fault leaves memory unchanged
        tlb_fill(c, va, Access::Write, idx);
        tlb_fill(c, (va + static_cast<uint64_t>(size) - 1), Access::Write, idx);
        for (int k = 0; k < size; ++k) slow_write(c, va + static_cast<uint64_t>(k), 1, value >> (8 * k), idx);
        return;
    }
    if ((c.sctlr & 2) && (va & static_cast<uint64_t>(size - 1))) abort_fault(c, va, Access::Write, FSC_ALIGNMENT);
    const TlbEntry& e = tlb_fill(c, va, Access::Write, idx);
    const uint64_t pa = e.pa_page | (va & 0xFFF);
    if (e.ram) {
        std::memcpy(reinterpret_cast<void*>(e.addend + va), &value, static_cast<size_t>(size));
        if (c.m->is_code_page(pa)) c.m->invalidate_code(pa, static_cast<size_t>(size));
        return;
    }
    c.m->mmio_write(&c, pa, size, value);
}

uint64_t translate_for_at(Cpu& c, uint64_t va, bool write, int idx) {
    Walk w;
    if (!walk(c, va, w)) return 1 | (static_cast<uint64_t>(w.fsc) << 1);
    if (!(w.perms[idx] & (write ? P_W : P_R))) return 1 | (static_cast<uint64_t>(FSC_PERMISSION + 3) << 1);
    const uint64_t attr = (c.sctlr & 1) ? ((c.mair >> (8 * w.attr)) & 0xFF) : 0;
    return (w.pa & 0x0000FFFFFFFFF000ull) | (attr << 56) | (static_cast<uint64_t>(w.sh) << 7);
}

// ---------------------------------------------------------------------------
// Exceptions

namespace {

void enter_el1(Cpu& c, uint64_t vector_offset, uint64_t return_pc) {
    c.spsr = c.pstate();
    c.elr = return_pc;
    const uint64_t base = (c.el == 0) ? 0x400 : (c.spsel ? 0x200 : 0x0);
    c.set_mode(1, 1);
    c.daif = DAIF_D | DAIF_A | DAIF_I | DAIF_F;
    c.pc = (c.vbar & ~0x7FFull) + base + vector_offset;
    excl_clear(c);
    c.halted = c.idle = false;
    c.stop = true;
}

} // namespace

void take_exception(Cpu& c, uint32_t ec, uint32_t iss, uint64_t return_pc, bool far_valid, uint64_t far) {
    ++c.m->stat_exceptions;
    c.esr = (static_cast<uint64_t>(ec) << 26) | (1u << 25) | (iss & 0x1FFFFFF);
    if (far_valid) c.far = far;
    if (c.m->verbose() >= 3)
        std::fprintf(stderr, "[a64] cpu%u exception ec 0x%02x iss 0x%x at 0x%llx far 0x%llx (el%u)\n", c.id, ec, iss,
                     static_cast<unsigned long long>(return_pc), static_cast<unsigned long long>(far), c.el);
    enter_el1(c, 0, return_pc);
}

void take_irq(Cpu& c) {
    ++c.m->stat_irqs;
    enter_el1(c, 0x80, c.pc);
}

void raise_undefined(Cpu&) { throw Fault{EC_UNKNOWN, 0, 0, false}; }

bool exception_at(Cpu& c, uint32_t ec, uint32_t iss, uint64_t return_pc) {
    take_exception(c, ec, iss, return_pc);
    return false;
}

bool op_eret(Cpu& c, const Insn& i) {
    if (c.el == 0) return op_undef(c, i);
    const uint64_t spsr = c.spsr;
    uint8_t el = static_cast<uint8_t>((spsr >> 2) & 3);
    uint8_t sp = static_cast<uint8_t>(spsr & 1);
    if (el > 1 || (spsr & 0x10)) {   // illegal return (EL2 / EL3 / AArch32): stay at EL1
        el = 1;
        sp = 1;
    }
    c.nzcv = static_cast<uint32_t>(spsr) & 0xF0000000u;
    c.daif = static_cast<uint32_t>(spsr) & 0x3C0u;
    c.set_mode(el, el == 0 ? 0 : sp);
    c.pc = c.elr;
    excl_clear(c);
    c.stop = true;
    return false;
}

// ---------------------------------------------------------------------------
// System registers

namespace {

constexpr uint32_t K(uint32_t op0, uint32_t op1, uint32_t crn, uint32_t crm, uint32_t op2) {
    return sysreg_key(op0, op1, crn, crm, op2);
}

void tlb_changed(Cpu& c) {
    c.flush_tlb();
    c.stop = true;
}

uint64_t ccsidr(const Cpu& c) {
    switch (c.csselr & 0xF) {
    case 0: return 0x701FE00A;   // L1 D: 32 KiB, 2 ways, 64-byte lines
    case 1: return 0x201FE012;   // L1 I: 48 KiB, 3 ways
    case 2: return 0x707FE07A;   // L2: 1 MiB, 16 ways
    default: return 0;
    }
}

uint64_t pmccntr(const Cpu& c) { return c.cycles - c.pmccntr_offset; }

} // namespace

uint64_t sysreg_read(Cpu& c, uint32_t key) {
    Machine& m = *c.m;
    switch (key) {
    // identification
    case K(3, 0, 0, 0, 0):                      // MIDR_EL1: Cortex-A55 r2p0 (imx95) / Cortex-A72 r0p3 (virt)
        return m.board() == Board::Imx95 ? 0x412FD050 : 0x410FD083;
    case K(3, 0, 0, 0, 5): return c.mpidr;
    case K(3, 0, 0, 0, 6): return 0;            // REVIDR
    case K(3, 0, 0, 4, 0):                      // ID_AA64PFR0: EL0 / EL1 AArch64, FP and AdvSIMD (+ GICv3 system registers)
        return m.gic().version() == 3 ? 0x01000011 : 0x11;
    case K(3, 0, 0, 4, 1): return 0;
    case K(3, 0, 0, 5, 0): return 0x10305106;   // ID_AA64DFR0
    case K(3, 0, 0, 5, 1): return 0;
    case K(3, 0, 0, 5, 4): case K(3, 0, 0, 5, 5): return 0;
    case K(3, 0, 0, 6, 0): return 0;            // ID_AA64ISAR0
    case K(3, 0, 0, 6, 1): return 0;
    case K(3, 0, 0, 7, 0): return 0x1124;       // ID_AA64MMFR0: 44-bit PA, 16-bit ASID, 4K / 64K granules
    case K(3, 0, 0, 7, 1): case K(3, 0, 0, 7, 2): return 0;
    case K(3, 1, 0, 0, 0): return ccsidr(c);
    case K(3, 1, 0, 0, 1): return 0x0A200023;   // CLIDR
    case K(3, 1, 0, 0, 7): return 0;            // AIDR
    case K(3, 2, 0, 0, 0): return c.csselr;
    case K(3, 3, 0, 0, 1): return 0x8444C004;   // CTR_EL0
    case K(3, 3, 0, 0, 7): return 4;            // DCZID_EL0: 64-byte blocks
    // control
    case K(3, 0, 1, 0, 0): return c.sctlr;
    case K(3, 0, 1, 0, 1): return c.actlr;
    case K(3, 0, 1, 0, 2): return c.cpacr;
    case K(3, 0, 2, 0, 0): return c.ttbr0;
    case K(3, 0, 2, 0, 1): return c.ttbr1;
    case K(3, 0, 2, 0, 2): return c.tcr;
    case K(3, 0, 4, 0, 0): return c.spsr;
    case K(3, 0, 4, 0, 1): return c.elr;
    case K(3, 0, 4, 1, 0): return (c.el == 0 || c.spsel == 0) ? c.x[SP] : c.sp_el0;
    case K(3, 0, 4, 2, 0): return c.spsel;
    case K(3, 0, 4, 2, 2): return static_cast<uint64_t>(c.el) << 2;   // CurrentEL
    case K(3, 3, 4, 2, 0): return c.nzcv;
    case K(3, 3, 4, 2, 1): return c.daif;
    case K(3, 3, 4, 4, 0): return c.fpcr;
    case K(3, 3, 4, 4, 1): return c.fpsr;
    case K(3, 0, 5, 1, 0): return c.afsr0;
    case K(3, 0, 5, 1, 1): return c.afsr1;
    case K(3, 0, 5, 2, 0): return c.esr;
    case K(3, 0, 6, 0, 0): return c.far;
    case K(3, 0, 7, 4, 0): return c.par;
    case K(3, 0, 10, 2, 0): return c.mair;
    case K(3, 0, 10, 3, 0): return c.amair;
    case K(3, 0, 12, 0, 0): return c.vbar;
    case K(3, 0, 12, 0, 1): return 0;           // RVBAR
    case K(3, 0, 12, 1, 0): return c.irq_line ? DAIF_I : 0;   // ISR_EL1
    case K(3, 0, 13, 0, 1): return c.contextidr;
    case K(3, 0, 13, 0, 4): return c.tpidr_el1;
    case K(3, 3, 13, 0, 2): return c.tpidr_el0;
    case K(3, 3, 13, 0, 3): return c.tpidrro_el0;
    // generic timer
    case K(3, 3, 14, 0, 0): return m.config().counter_hz;
    case K(3, 3, 14, 0, 1): case K(3, 3, 14, 0, 2): return m.counter_at(c.cycles);
    case K(3, 0, 14, 1, 0): return c.cntkctl;
    case K(3, 3, 14, 2, 0): return static_cast<uint32_t>(c.cntp_cval - m.counter_at(c.cycles));
    case K(3, 3, 14, 2, 1): return m.timers().ctl(c, false);
    case K(3, 3, 14, 2, 2): return c.cntp_cval;
    case K(3, 3, 14, 3, 0): return static_cast<uint32_t>(c.cntv_cval - m.counter_at(c.cycles));
    case K(3, 3, 14, 3, 1): return m.timers().ctl(c, true);
    case K(3, 3, 14, 3, 2): return c.cntv_cval;
    // performance monitors (cycle counter; event counters count nothing)
    case K(3, 3, 9, 12, 0): return (c.pmcr & ~0xF800u) | (6u << 11);   // 6 event counters
    case K(3, 3, 9, 12, 1): case K(3, 3, 9, 12, 2): return c.pmcnten;
    case K(3, 3, 9, 12, 3): case K(3, 3, 9, 14, 3): return c.pmovs;
    case K(3, 3, 9, 12, 5): return c.pmselr;
    case K(3, 3, 9, 12, 6): return 0x6E1FFFDBull;   // PMCEID0
    case K(3, 3, 9, 12, 7): return 0;
    case K(3, 3, 9, 13, 0): return pmccntr(c);
    case K(3, 3, 9, 13, 1): return (c.pmselr & 31) == 31 ? c.pmccfiltr : c.pmevtyper[c.pmselr & 7];
    case K(3, 3, 9, 13, 2): return c.pmevcntr[c.pmselr & 7];
    case K(3, 3, 9, 14, 0): return c.pmuserenr;
    case K(3, 0, 9, 14, 1): case K(3, 0, 9, 14, 2): return c.pmintens;
    case K(3, 3, 14, 15, 7): return c.pmccfiltr;
    // debug
    case K(2, 0, 0, 2, 0): return c.mdccint;
    case K(2, 0, 0, 2, 2): return c.mdscr;
    case K(2, 0, 1, 1, 4): return c.oslsr;
    case K(2, 0, 1, 3, 4): return c.osdlr;
    case K(2, 3, 0, 1, 0): return 0;            // MDCCSR_EL0
    case K(2, 0, 7, 14, 6): return 0xAA;        // DBGAUTHSTATUS
    // Cortex-A72 implementation defined
    case K(3, 1, 11, 0, 2): return static_cast<uint64_t>(m.num_cpus() - 1) << 24;   // L2CTLR_EL1
    default:
        break;
    }
    if (uint64_t v = 0; m.gic().icc_read(c, key, v)) return v;   // GICv3 CPU interface
    if ((key >> 11) == ((3u << 3) | 3u) && ((key >> 7) & 0xF) == 14 && ((key >> 3) & 0xF) >= 8) {
        // PMEVCNTRn_EL0 / PMEVTYPERn_EL0
        const unsigned n = (((key >> 3) & 3) << 3) | (key & 7);
        if (n < 8) return ((key >> 3) & 0xF) < 12 ? c.pmevcntr[n] : c.pmevtyper[n];
        return 0;
    }
    if ((key >> 14) == 2 && (key >> 11 & 7) == 0 && ((key >> 7) & 0xF) == 0 && (key & 7) >= 4) {
        // DBGBVR / DBGBCR / DBGWVR / DBGWCR
        return c.dbg[(key & 7) - 4][(key >> 3) & 0xF];
    }
    if ((key >> 14) == 3 && ((key >> 11) & 7) == 0 && ((key >> 7) & 0xF) == 0) return 0;   // other ID registers: RAZ
    m.note_unknown("sysreg", key, 8, false, 0);
    return 0;
}

void sysreg_write(Cpu& c, uint32_t key, uint64_t v) {
    Machine& m = *c.m;
    switch (key) {
    case K(3, 2, 0, 0, 0): c.csselr = v & 0xF; return;
    case K(3, 0, 1, 0, 0): {
        const uint64_t old = c.sctlr;
        c.sctlr = v;
        if ((old ^ v) & ((1u << 0) | (1u << 19))) {   // M, WXN
            tlb_changed(c);
            c.fetch_va = TLB_INVALID;
        }
        return;
    }
    case K(3, 0, 1, 0, 1): c.actlr = v; return;
    case K(3, 0, 1, 0, 2):
        c.cpacr = v;
        c.update_mode();
        c.stop = true;
        return;
    case K(3, 0, 2, 0, 0): c.ttbr0 = v; tlb_changed(c); return;
    case K(3, 0, 2, 0, 1): c.ttbr1 = v; tlb_changed(c); return;
    case K(3, 0, 2, 0, 2): c.tcr = v; tlb_changed(c); return;
    case K(3, 0, 4, 0, 0): c.spsr = v; return;
    case K(3, 0, 4, 0, 1): c.elr = v; return;
    case K(3, 0, 4, 1, 0):
        if (c.el == 0 || c.spsel == 0) c.x[SP] = v;   // (UNDEFINED with SP_EL0 selected; tolerated)
        else c.sp_el0 = v;
        return;
    case K(3, 0, 4, 2, 0): c.set_mode(c.el, static_cast<uint8_t>(v & 1)); c.stop = true; return;
    case K(3, 3, 4, 2, 0): c.nzcv = static_cast<uint32_t>(v) & 0xF0000000u; return;
    case K(3, 3, 4, 2, 1): c.daif = static_cast<uint32_t>(v) & 0x3C0u; c.stop = true; return;
    case K(3, 3, 4, 4, 0): c.fpcr = static_cast<uint32_t>(v) & 0x07FF9F00u; return;
    case K(3, 3, 4, 4, 1): c.fpsr = static_cast<uint32_t>(v) & 0xF800009Fu; return;
    case K(3, 0, 5, 1, 0): c.afsr0 = v; return;
    case K(3, 0, 5, 1, 1): c.afsr1 = v; return;
    case K(3, 0, 5, 2, 0): c.esr = v; return;
    case K(3, 0, 6, 0, 0): c.far = v; return;
    case K(3, 0, 7, 4, 0): c.par = v; return;
    case K(3, 0, 10, 2, 0): c.mair = v; return;
    case K(3, 0, 10, 3, 0): c.amair = v; return;
    case K(3, 0, 12, 0, 0): c.vbar = v & ~0x7FFull; return;
    case K(3, 0, 13, 0, 1): c.contextidr = v; return;
    case K(3, 0, 13, 0, 4): c.tpidr_el1 = v; return;
    case K(3, 3, 13, 0, 2): c.tpidr_el0 = v; return;
    case K(3, 3, 13, 0, 3): c.tpidrro_el0 = v; return;
    // generic timer
    case K(3, 3, 14, 0, 0): return;   // CNTFRQ_EL0: writable only at the highest EL
    case K(3, 0, 14, 1, 0): c.cntkctl = v & 0x3FF; return;
    case K(3, 3, 14, 2, 0):
        c.cntp_cval = m.counter_at(c.cycles) + static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(v)));
        m.timers().update(c);
        return;
    case K(3, 3, 14, 2, 1): c.cntp_ctl = static_cast<uint32_t>(v) & 3; m.timers().update(c); return;
    case K(3, 3, 14, 2, 2): c.cntp_cval = v; m.timers().update(c); return;
    case K(3, 3, 14, 3, 0):
        c.cntv_cval = m.counter_at(c.cycles) + static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(v)));
        m.timers().update(c);
        return;
    case K(3, 3, 14, 3, 1): c.cntv_ctl = static_cast<uint32_t>(v) & 3; m.timers().update(c); return;
    case K(3, 3, 14, 3, 2): c.cntv_cval = v; m.timers().update(c); return;
    // performance monitors
    case K(3, 3, 9, 12, 0):
        if (v & 4) c.pmccntr_offset = c.cycles;   // C: reset the cycle counter
        if (v & 2) for (auto& e : c.pmevcntr) e = 0;
        c.pmcr = (c.pmcr & ~0x7Full) | (v & 0x79);
        return;
    case K(3, 3, 9, 12, 1): c.pmcnten |= v; return;
    case K(3, 3, 9, 12, 2): c.pmcnten &= ~v; return;
    case K(3, 3, 9, 12, 3): c.pmovs &= ~v; return;
    case K(3, 3, 9, 14, 3): c.pmovs |= v; return;
    case K(3, 3, 9, 12, 4): return;   // PMSWINC
    case K(3, 3, 9, 12, 5): c.pmselr = v & 31; return;
    case K(3, 3, 9, 13, 0): c.pmccntr_offset = c.cycles - v; return;
    case K(3, 3, 9, 13, 1):
        if ((c.pmselr & 31) == 31) c.pmccfiltr = v;
        else c.pmevtyper[c.pmselr & 7] = v;
        return;
    case K(3, 3, 9, 13, 2): c.pmevcntr[c.pmselr & 7] = v; return;
    case K(3, 3, 9, 14, 0): c.pmuserenr = v & 0xF; return;
    case K(3, 0, 9, 14, 1): c.pmintens |= v; return;
    case K(3, 0, 9, 14, 2): c.pmintens &= ~v; return;
    case K(3, 3, 14, 15, 7): c.pmccfiltr = v; return;
    // debug
    case K(2, 0, 0, 2, 0): c.mdccint = v; return;
    case K(2, 0, 0, 2, 2): c.mdscr = v; return;
    case K(2, 0, 1, 0, 4): c.oslsr = (c.oslsr & ~2ull) | ((v & 1) << 1); return;   // OSLAR: OSLK
    case K(2, 0, 1, 3, 4): c.osdlr = v & 1; return;
    case K(2, 0, 1, 4, 4): return;   // DBGPRCR
    case K(2, 0, 7, 8, 6): case K(2, 0, 7, 9, 6): return;   // DBGCLAIMSET / CLR
    case K(2, 3, 0, 4, 0): case K(2, 3, 0, 5, 0): return;   // DBGDTR / DBGDTRTX
    // Cortex-A72 implementation defined: accepted and ignored
    case K(3, 1, 15, 2, 0): case K(3, 1, 15, 2, 1): case K(3, 1, 15, 2, 2): case K(3, 1, 15, 0, 0):
    case K(3, 1, 11, 0, 2): case K(3, 1, 11, 0, 3):
        return;
    default:
        break;
    }
    if (m.gic().icc_write(c, key, v)) return;   // GICv3 CPU interface
    if ((key >> 11) == ((3u << 3) | 3u) && ((key >> 7) & 0xF) == 14 && ((key >> 3) & 0xF) >= 8) {
        const unsigned n = (((key >> 3) & 3) << 3) | (key & 7);
        if (n < 8) {
            if (((key >> 3) & 0xF) < 12) c.pmevcntr[n] = v;
            else c.pmevtyper[n] = v;
        }
        return;
    }
    if ((key >> 14) == 2 && (key >> 11 & 7) == 0 && ((key >> 7) & 0xF) == 0 && (key & 7) >= 4) {
        c.dbg[(key & 7) - 4][(key >> 3) & 0xF] = v;
        return;
    }
    m.note_unknown("sysreg", key, 8, true, v);
}

} // namespace rtos_sim::a64

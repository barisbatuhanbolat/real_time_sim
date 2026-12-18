// e6500 system level: interrupts, SPRs, timebase / decrementer / FIT, and the
// MMU (MAV 2.0: TLB1 fully associative with variable page sizes, TLB0 8-way,
// indirect entries resolved by the hardware page table walk).

#include "p64_cpu.hpp"
#include "p64_devices.hpp"

#include <algorithm>
#include <cinttypes>

namespace rtos_sim::p64 {

namespace {

constexpr uint32_t EPCR_ICM = 0x02000000;

// configuration registers of the e6500 (read only)
constexpr uint64_t MMUCFG = (6ull << 24) | (40ull << 17) | (1ull << 16) | (1ull << 15) | (13ull << 6) | (1ull << 2) | 1;
constexpr uint64_t TLB0CFG = (8ull << 24) | (1ull << 18) | (1ull << 17) | (1ull << 13) | 1024;
constexpr uint64_t TLB1CFG = (64ull << 24) | (1ull << 17) | (1ull << 15) | 64;
constexpr uint64_t TLB0PS = 0x4, TLB1PS = 0x7FFFFFFC, EPTCFG = (12u << 5) | 2;
constexpr uint64_t L1CFG = (1u << 23) | (7u << 11) | 32;   // 32 KiB, 8 ways, 64-byte lines

// SPR numbers
enum : uint32_t {
    SPR_XER = 1, SPR_LR = 8, SPR_CTR = 9, SPR_DEC = 22, SPR_SRR0 = 26, SPR_SRR1 = 27, SPR_PID = 48, SPR_DECAR = 54,
    SPR_CSRR0 = 58, SPR_CSRR1 = 59, SPR_DEAR = 61, SPR_ESR = 62, SPR_IVPR = 63, SPR_USPRG0 = 256, SPR_SPRG3_RO = 259,
    SPR_SPRG4_RO = 260, SPR_SPRG7_RO = 263, SPR_TBL_RO = 268, SPR_TBU_RO = 269, SPR_SPRG0 = 272, SPR_SPRG7 = 279,
    SPR_TBL = 284, SPR_TBU = 285, SPR_PIR = 286, SPR_PVR = 287, SPR_DBSR = 304, SPR_EPCR = 307, SPR_TSR = 336,
    SPR_LPIDR = 338, SPR_MAS5 = 339, SPR_TCR = 340, SPR_MAS8 = 341, SPR_TLB0PS = 344, SPR_TLB1PS = 345,
    SPR_EPTCFG = 350, SPR_IVOR0 = 400, SPR_IVOR15 = 415, SPR_IVOR38 = 432, SPR_IVOR42 = 436, SPR_TENSR = 437,
    SPR_TENS = 438, SPR_TENC = 439, SPR_TIR = 446, SPR_L1CFG0 = 515, SPR_L1CFG1 = 516, SPR_IVOR32 = 528,
    SPR_IVOR37 = 533, SPR_MCSRR0 = 570, SPR_MCSRR1 = 571, SPR_MCSR = 572, SPR_MCAR = 573, SPR_DSRR0 = 574,
    SPR_DSRR1 = 575, SPR_SPRG8 = 604, SPR_SPRG9 = 605, SPR_MAS0 = 624, SPR_MAS1 = 625, SPR_MAS2 = 626,
    SPR_MAS3 = 627, SPR_MAS4 = 628, SPR_MAS6 = 630, SPR_TLB0CFG = 688, SPR_TLB1CFG = 689, SPR_EPR = 702,
    SPR_MAS7 = 944, SPR_MAS7_MAS3 = 372, SPR_MAS0_MAS1 = 373, SPR_HID0 = 1008, SPR_L1CSR0 = 1010, SPR_L1CSR1 = 1011,
    SPR_MMUCSR0 = 1012, SPR_BUCSR = 1013, SPR_MMUCFG = 1015, SPR_SVR = 1023,
};

inline unsigned ivor_index(uint32_t spr) {
    if (spr >= SPR_IVOR0 && spr <= SPR_IVOR15) return spr - SPR_IVOR0;
    if (spr >= SPR_IVOR32 && spr <= SPR_IVOR37) return 32 + (spr - SPR_IVOR32);
    if (spr >= SPR_IVOR38 && spr <= SPR_IVOR42) return 38 + (spr - SPR_IVOR38);
    return 0xFF;
}

uint64_t machine_tb(const Cpu& c) { return c.m->tb_at(c.cycles); }

} // namespace

// ===========================================================================
// Interrupts

void take_interrupt(Cpu& c, uint8_t ivor, uint64_t return_pc) {
    Machine& m = *c.m;
    ++m.stat_exceptions;
    const uint64_t old = c.msr;
    uint64_t keep;
    switch (ivor) {
    case IV_CRITICAL: case IV_WDT: case IV_DOORBELL_CRIT:
        c.csrr0 = return_pc;
        c.csrr1 = old;
        keep = MSR_ME;
        break;
    case IV_MCHECK:
        c.mcsrr0 = return_pc;
        c.mcsrr1 = old;
        keep = 0;
        break;
    case IV_DEBUG:
        c.dsrr0 = return_pc;
        c.dsrr1 = old;
        keep = MSR_ME;
        break;
    default:
        c.srr0 = return_pc;
        c.srr1 = old;
        keep = MSR_CE | MSR_ME | MSR_DE;
        break;
    }
    c.msr = (old & keep) | ((c.epcr & EPCR_ICM) ? MSR_CM : 0);
    c.update_mode();
    c.pc = ((c.ivpr & ~0xFFFFull) | (c.ivor[ivor] & 0xFFF0)) & c.ea_mask;
    c.idle = c.halted = false;
    c.stop = true;
    if (P64_UNLIKELY(m.verbose() >= 3))
        std::fprintf(stderr, "[p64] cpu%u: interrupt %u from 0x%" PRIx64 " (msr 0x%" PRIx64 ") to 0x%" PRIx64 "\n", c.id, ivor,
                     return_pc, old, c.pc);
}

bool interrupt_at(Cpu& c, uint8_t ivor, uint32_t esr, uint64_t return_pc) {
    switch (ivor) {
    case IV_DSI: case IV_ISI: case IV_ALIGN: case IV_PROGRAM: case IV_DTLB: case IV_ITLB: case IV_SPV_UNAVAIL:
        c.esr = esr;
        break;
    default:
        break;
    }
    take_interrupt(c, ivor, return_pc);
    return false;
}

bool program_interrupt(Cpu& c, uint32_t esr) {
    ++c.m->stat_program;
    return interrupt_at(c, IV_PROGRAM, esr, c.pc);
}

void update_pending(Cpu& c) {
    uint32_t p = c.pend & ~(PEND_DEC | PEND_FIT | PEND_WDT | PEND_EXT);
    if ((c.tsr & TSR_DIS) && (c.tcr & TCR_DIE)) p |= PEND_DEC;
    if ((c.tsr & TSR_FIS) && (c.tcr & TCR_FIE)) p |= PEND_FIT;
    if ((c.tsr & TSR_WIS) && (c.tcr & TCR_WIE)) p |= PEND_WDT;
    if (c.int_line) p |= PEND_EXT;
    if (p != c.pend) {
        c.pend = p;
        c.stop = true;
    }
}

void take_pending_interrupt(Cpu& c) {
    Machine& m = *c.m;
    if (c.msr & MSR_CE) {
        if (c.pend & PEND_WDT) {
            take_interrupt(c, IV_WDT, c.pc);
            return;
        }
        if (c.pend & PEND_CDBELL) {
            c.pend &= ~PEND_CDBELL;
            take_interrupt(c, IV_DOORBELL_CRIT, c.pc);
            return;
        }
    }
    if (!(c.msr & MSR_EE)) return;
    if (c.pend & PEND_EXT) {
        ++m.stat_irqs;
        take_interrupt(c, IV_EXTERNAL, c.pc);
    } else if (c.pend & PEND_DBELL) {
        c.pend &= ~PEND_DBELL;
        ++m.stat_doorbells;
        take_interrupt(c, IV_DOORBELL, c.pc);
    } else if (c.pend & PEND_DEC) {
        take_interrupt(c, IV_DEC, c.pc);
    } else if (c.pend & PEND_FIT) {
        take_interrupt(c, IV_FIT, c.pc);
    }
}

// ===========================================================================
// Timebase, decrementer, fixed-interval timer

uint64_t timebase(const Cpu& c) { return machine_tb(c) + static_cast<uint64_t>(c.tb_offset); }

uint32_t dec_value(const Cpu& c) {
    if (!c.dec_running) return 0;
    const uint64_t tb = timebase(c);
    return c.dec_zero > tb ? static_cast<uint32_t>(c.dec_zero - tb) : 0;
}

void write_dec(Cpu& c, uint32_t v) {
    c.dec_running = v != 0;
    c.dec_zero = timebase(c) + v;
    c.m->timers().update(c);
}

namespace {

void write_tb(Cpu& c, uint64_t value) {
    const uint64_t old = timebase(c);
    c.tb_offset = static_cast<int64_t>(value - machine_tb(c));
    // the decrementer and FIT count ticks, not timebase values
    const uint64_t delta = value - old;
    c.dec_zero += delta;
    c.fit_next += delta;
    c.m->timers().update(c);
}

uint64_t fit_period(const Cpu& c) {
    // TCR[FP] (bits 38:39) || TCR[FPEXT] (bits 47:50) select the timebase bit 63 - n that toggles
    const unsigned n = ((c.tcr >> 24) & 3) | (((c.tcr >> 13) & 0xF) << 2);
    return 1ull << std::clamp(64u - n, 1u, 63u);
}

} // namespace

CoreTimers::CoreTimers(Machine& m) : m_(m) {}

uint64_t CoreTimers::next_event() const {
    uint64_t t = UINT64_MAX;
    for (uint64_t d : deadline_) t = std::min(t, d);
    return t;
}

void CoreTimers::update(Cpu& c) {
    if (deadline_.size() <= c.id) deadline_.resize(c.id + 1, UINT64_MAX);
    uint64_t d = UINT64_MAX;
    const uint64_t off = static_cast<uint64_t>(c.tb_offset);
    if (c.dec_running) d = m_.cycle_of_tb(c.dec_zero - off);
    if (c.tcr & TCR_FIE) d = std::min(d, m_.cycle_of_tb(c.fit_next - off));
    deadline_[c.id] = d;
    update_pending(c);
    m_.kick();
}

void CoreTimers::advance(uint64_t now) {
    for (uint32_t k = 0; k < m_.num_cpus(); ++k) {
        if (k >= deadline_.size() || deadline_[k] > now) continue;
        Cpu& c = m_.cpu(k);
        const uint64_t tb = m_.tb_at(now) + static_cast<uint64_t>(c.tb_offset);
        if (c.dec_running && tb >= c.dec_zero) {
            c.tsr |= TSR_DIS;
            if ((c.tcr & TCR_ARE) && c.decar) {
                const uint64_t periods = (tb - c.dec_zero) / c.decar + 1;
                c.dec_zero += periods * c.decar;
            } else {
                c.dec_running = false;
            }
        }
        if ((c.tcr & TCR_FIE) && tb >= c.fit_next) {
            c.tsr |= TSR_FIS;
            const uint64_t p = fit_period(c);
            c.fit_next = (tb / p + 1) * p;
        }
        update(c);
    }
}

// ===========================================================================
// SPRs

void set_msr(Cpu& c, uint64_t v) {
    const uint64_t old = c.msr;
    c.msr = v & 0xFFFFFFFFull;
    if ((old ^ c.msr) & (MSR_PR | MSR_IS | MSR_DS | MSR_CM)) c.update_mode();
    if ((c.msr & MSR_WE) && !(old & MSR_WE)) c.halted = true;   // doze / nap until an interrupt
    c.msr &= ~MSR_WE;
    c.stop = true;
}

bool spr_read(Cpu& c, uint32_t spr, uint64_t& v) {
    if ((spr & 0x10) && (c.msr & MSR_PR)) return false;
    switch (spr) {
    case SPR_XER: v = c.get_xer(); return true;
    case SPR_LR: v = c.lr; return true;
    case SPR_CTR: v = c.ctr; return true;
    case SPR_DEC: v = dec_value(c); return true;
    case SPR_SRR0: v = c.srr0; return true;
    case SPR_SRR1: v = c.srr1; return true;
    case SPR_PID: v = c.pid; return true;
    case SPR_DECAR: v = c.decar; return true;
    case SPR_CSRR0: v = c.csrr0; return true;
    case SPR_CSRR1: v = c.csrr1; return true;
    case SPR_DEAR: v = c.dear; return true;
    case SPR_ESR: v = c.esr; return true;
    case SPR_IVPR: v = c.ivpr; return true;
    case SPR_SPRG3_RO: v = c.sprg[3]; return true;
    case SPR_TBL_RO: case SPR_TBL: v = timebase(c); return true;
    case SPR_TBU_RO: case SPR_TBU: v = timebase(c) >> 32; return true;
    case SPR_PIR: v = c.pir; return true;
    case SPR_PVR: v = Machine::PVR; return true;
    case SPR_SVR: v = Machine::SVR; return true;
    case SPR_EPCR: v = c.epcr; return true;
    case SPR_TSR: v = c.tsr; return true;
    case SPR_TCR: v = c.tcr; return true;
    case SPR_MAS0: v = c.mas0; return true;
    case SPR_MAS1: v = c.mas1; return true;
    case SPR_MAS2: v = c.mas2; return true;
    case SPR_MAS3: v = c.mas3; return true;
    case SPR_MAS4: v = c.mas4; return true;
    case SPR_MAS5: v = c.mas5; return true;
    case SPR_MAS6: v = c.mas6; return true;
    case SPR_MAS7: v = c.mas7; return true;
    case SPR_MAS8: v = c.mas8; return true;
    case SPR_MAS7_MAS3: v = (static_cast<uint64_t>(c.mas7) << 32) | c.mas3; return true;
    case SPR_MAS0_MAS1: v = (static_cast<uint64_t>(c.mas0) << 32) | c.mas1; return true;
    case SPR_MCSRR0: v = c.mcsrr0; return true;
    case SPR_MCSRR1: v = c.mcsrr1; return true;
    case SPR_MCSR: v = c.mcsr; return true;
    case SPR_MCAR: v = c.mcar; return true;
    case SPR_DSRR0: v = c.dsrr0; return true;
    case SPR_DSRR1: v = c.dsrr1; return true;
    case SPR_SPRG8: v = c.sprg[8]; return true;
    case SPR_SPRG9: v = c.sprg[9]; return true;
    case SPR_MMUCFG: v = MMUCFG; return true;
    case SPR_TLB0CFG: v = TLB0CFG; return true;
    case SPR_TLB1CFG: v = TLB1CFG; return true;
    case SPR_TLB0PS: v = TLB0PS; return true;
    case SPR_TLB1PS: v = TLB1PS; return true;
    case SPR_EPTCFG: v = EPTCFG; return true;
    case SPR_L1CFG0: case SPR_L1CFG1: v = L1CFG; return true;
    case SPR_TENSR: v = 1; return true;   // thread 0 runs, thread 1 is off
    case SPR_TIR: v = 0; return true;
    case SPR_MMUCSR0: v = 0; return true;   // flash invalidations complete at once
    case SPR_L1CSR0: case SPR_L1CSR1: v = c.spr_store[spr] & ~0x00000306ull; return true;   // CFI / CLFC / CLO done
    case SPR_BUCSR: v = c.spr_store[spr] & ~0x200ull; return true;                           // BBFI done
    case SPR_EPR: v = 0; return true;
    default: break;
    }
    if (spr >= SPR_SPRG0 && spr <= SPR_SPRG7) {
        v = c.sprg[spr - SPR_SPRG0];
        return true;
    }
    if (spr >= SPR_SPRG4_RO && spr <= SPR_SPRG7_RO) {
        v = c.sprg[4 + spr - SPR_SPRG4_RO];
        return true;
    }
    if (const unsigned k = ivor_index(spr); k != 0xFF) {
        v = c.ivor[k];
        return true;
    }
    v = c.spr_store[spr & 1023];
    return true;
}

bool spr_write(Cpu& c, uint32_t spr, uint64_t v) {
    if ((spr & 0x10) && (c.msr & MSR_PR)) return false;
    const uint32_t w = static_cast<uint32_t>(v);
    switch (spr) {
    case SPR_XER: c.set_xer(v); return true;
    case SPR_LR: c.lr = v; return true;
    case SPR_CTR: c.ctr = v; return true;
    case SPR_DEC: write_dec(c, w); return true;
    case SPR_SRR0: c.srr0 = v; return true;
    case SPR_SRR1: c.srr1 = v; return true;
    case SPR_PID:
        if ((w & 0x3FFF) != c.pid) {
            c.pid = w & 0x3FFF;
            c.flush_tlb();
            c.stop = true;
        }
        return true;
    case SPR_DECAR: c.decar = w; return true;
    case SPR_CSRR0: c.csrr0 = v; return true;
    case SPR_CSRR1: c.csrr1 = v; return true;
    case SPR_DEAR: c.dear = v; return true;
    case SPR_ESR: c.esr = w; return true;
    case SPR_IVPR: c.ivpr = v & ~0xFFFFull; return true;
    case SPR_TBL: write_tb(c, (timebase(c) & ~0xFFFFFFFFull) | w); return true;
    case SPR_TBU: write_tb(c, (timebase(c) & 0xFFFFFFFFull) | (static_cast<uint64_t>(w) << 32)); return true;
    case SPR_PIR: c.pir = w; return true;
    case SPR_PVR: case SPR_SVR: case SPR_MMUCFG: case SPR_TLB0CFG: case SPR_TLB1CFG: case SPR_TLB0PS: case SPR_TLB1PS:
    case SPR_EPTCFG: case SPR_L1CFG0: case SPR_L1CFG1: case SPR_TENSR: case SPR_TIR:
        return true;   // read only
    case SPR_EPCR: c.epcr = w; return true;
    case SPR_TSR:
        c.tsr &= ~w;
        update_pending(c);
        return true;
    case SPR_TCR: {
        const uint32_t old = c.tcr;
        c.tcr = w;
        if ((w & TCR_FIE) && !(old & TCR_FIE)) {
            const uint64_t p = fit_period(c), tb = timebase(c);
            c.fit_next = (tb / p + 1) * p;
        }
        c.m->timers().update(c);
        return true;
    }
    case SPR_MAS0: c.mas0 = w; return true;
    case SPR_MAS1: c.mas1 = w; return true;
    case SPR_MAS2: c.mas2 = v; return true;
    case SPR_MAS3: c.mas3 = w; return true;
    case SPR_MAS4: c.mas4 = w; return true;
    case SPR_MAS5: c.mas5 = w; return true;
    case SPR_MAS6: c.mas6 = w; return true;
    case SPR_MAS7: c.mas7 = w; return true;
    case SPR_MAS8: c.mas8 = w; return true;
    case SPR_MAS7_MAS3: c.mas7 = static_cast<uint32_t>(v >> 32); c.mas3 = w; return true;
    case SPR_MAS0_MAS1: c.mas0 = static_cast<uint32_t>(v >> 32); c.mas1 = w; return true;
    case SPR_MCSRR0: c.mcsrr0 = v; return true;
    case SPR_MCSRR1: c.mcsrr1 = v; return true;
    case SPR_MCSR: c.mcsr &= ~w; return true;
    case SPR_MCAR: c.mcar = v; return true;
    case SPR_DSRR0: c.dsrr0 = v; return true;
    case SPR_DSRR1: c.dsrr1 = v; return true;
    case SPR_SPRG8: c.sprg[8] = v; return true;
    case SPR_SPRG9: c.sprg[9] = v; return true;
    case SPR_DBSR: c.spr_store[spr] &= ~v; return true;
    case SPR_MMUCSR0:
        if (w & 0x6) flash_invalidate(c, w & 0x4, w & 0x2);
        return true;
    case SPR_TENS: case SPR_TENC: return true;   // the second thread stays off
    default: break;
    }
    if (spr >= SPR_SPRG0 && spr <= SPR_SPRG7) {
        c.sprg[spr - SPR_SPRG0] = v;
        return true;
    }
    if (const unsigned k = ivor_index(spr); k != 0xFF) {
        c.ivor[k] = w;
        return true;
    }
    if (spr == SPR_USPRG0 || (spr & 0x10)) {
        c.spr_store[spr & 1023] = v;
        return true;
    }
    // other problem-state SPRs: none modelled beyond the store
    c.spr_store[spr & 1023] = v;
    return true;
}

// ===========================================================================
// MMU

namespace {

HwTlb entry_from_mas(const Cpu& c) {
    HwTlb e;
    e.v = c.mas1 >> 31;
    e.iprot = (c.mas1 >> 30) & 1;
    e.tid = (c.mas1 >> 16) & 0x3FFF;
    e.ind = (c.mas1 >> 13) & 1;
    e.ts = (c.mas1 >> 12) & 1;
    e.tsize = (c.mas1 >> 7) & 0x1F;
    const uint64_t size = 1024ull << std::min<unsigned>(e.tsize, 42);
    e.mask = size - 1;
    e.epn = c.mas2 & ~0xFFFull & ~e.mask;
    e.mas2_attr = static_cast<uint32_t>(c.mas2 & 0xFFF);
    const uint64_t rpn = (static_cast<uint64_t>(c.mas7) << 32) | (c.mas3 & ~0xFFFull);
    e.rpn = e.ind ? rpn : (rpn & ~e.mask);
    e.mas3_low = c.mas3 & 0xFFF;
    e.mas8 = c.mas8;
    return e;
}

void entry_to_mas(Cpu& c, const HwTlb& e) {
    c.mas1 = (e.v ? 0x80000000u : 0) | (e.iprot ? 0x40000000u : 0) | (e.tid << 16) | (e.ind ? 0x2000u : 0) |
             (static_cast<uint32_t>(e.ts) << 12) | (static_cast<uint32_t>(e.tsize) << 7);
    c.mas2 = e.epn | e.mas2_attr;
    c.mas3 = static_cast<uint32_t>(e.rpn & 0xFFFFF000u) | e.mas3_low;
    c.mas7 = static_cast<uint32_t>(e.rpn >> 32);
    c.mas8 = e.mas8;
}

inline bool matches(const HwTlb& e, uint64_t ea, unsigned as, uint32_t pid) {
    return e.v && e.ts == as && (e.tid == 0 || e.tid == pid) && (ea & ~e.mask) == e.epn;
}

unsigned tlb0_set(uint64_t epn) { return static_cast<unsigned>((epn >> 12) & (TLB0_SETS - 1)); }

struct Xlat {
    uint64_t pa = 0;      // physical address of ea
    uint32_t perms = 0;   // UX SX UW SW UR SR (MAS3 order)
};

// Translate ea in address space as. 0 = done, otherwise the interrupt to raise
// (IV_DTLB / IV_ITLB stand for "no entry"; ESR[PT] for a page table fault).
int translate(Cpu& c, uint64_t ea, unsigned as, Xlat& out, uint32_t& esr_extra) {
    const HwTlb* hit = nullptr;
    const HwTlb* ind = nullptr;
    for (const HwTlb& e : c.tlb1) {
        if (!matches(e, ea, as, c.pid)) continue;
        if (e.ind) {
            if (!ind) ind = &e;
        } else {
            hit = &e;
            break;
        }
    }
    if (!hit && c.tlb0_count) {
        for (const HwTlb& e : c.tlb0) {
            if (!matches(e, ea, as, c.pid)) continue;
            if (e.ind) {
                if (!ind) ind = &e;
            } else {
                hit = &e;
                break;
            }
        }
    }
    if (hit) {
        out.pa = hit->rpn | (ea & hit->mask);
        out.perms = hit->mas3_low & 0x3F;
        return 0;
    }
    if (!ind) return 1;
    // hardware page table walk: one 8-byte PTE per sub-page
    ++c.m->stat_walks;
    const unsigned spsize = (ind->mas3_low >> 1) & 0x1F;
    const unsigned sp_shift = spsize + 10;
    const uint64_t index = (ea & ind->mask) >> sp_shift;
    const uint64_t pte = c.m->phys_read64be(ind->rpn + (index << 3));
    if (!(pte & 1)) {
        esr_extra = ESR_PT;
        return 2;
    }
    const unsigned ps = static_cast<unsigned>((pte >> 8) & 0xF);
    const unsigned shift = (ps > spsize ? ps : spsize) + 10;
    const uint64_t page_mask = (1ull << shift) - 1;
    out.pa = (((pte >> 24) << 12) & ~page_mask) | (ea & page_mask);
    out.perms = static_cast<uint32_t>((pte >> 2) & 0x3F);
    return 0;
}

} // namespace

const TlbEntry& tlb_fill(Cpu& c, uint64_t ea, Access acc) {
    const bool pr = c.msr & MSR_PR;
    const bool exec = acc == Access::Exec;
    TlbEntry* table = exec ? c.tlb_i : c.tlb_d;
    TlbEntry& e = table[(ea >> 12) & (TLB_SIZE - 1)];
    const uint64_t page = ea & PAGE_MASK;
    const uint8_t need = exec ? P_X : acc == Access::Write ? P_W : P_R;
    if (e.tag == page && (e.perms & need)) return e;

    const unsigned as = exec ? ((c.msr & MSR_IS) ? 1 : 0) : ((c.msr & MSR_DS) ? 1 : 0);
    Xlat x;
    uint32_t esr_extra = 0;
    const int r = translate(c, ea, as, x, esr_extra);
    const uint32_t st = acc == Access::Write ? ESR_ST : 0;
    if (r == 1) {
        ++c.m->stat_tlb_errors;
        throw Fault{static_cast<uint8_t>(exec ? IV_ITLB : IV_DTLB), st, ea, !exec};
    }
    if (r == 2) {
        ++c.m->stat_storage;
        throw Fault{static_cast<uint8_t>(exec ? IV_ISI : IV_DSI), st | esr_extra, ea, !exec};
    }
    uint8_t perms = 0;
    if (x.perms & (pr ? 0x02 : 0x01)) perms |= P_R;
    if (x.perms & (pr ? 0x08 : 0x04)) perms |= P_W;
    if (x.perms & (pr ? 0x20 : 0x10)) perms |= P_X;
    if (!(perms & need)) {
        ++c.m->stat_storage;
        throw Fault{static_cast<uint8_t>(exec ? IV_ISI : IV_DSI), st, ea, !exec};
    }
    const uint64_t pa_page = x.pa & PAGE_MASK;
    e = TlbEntry{};
    e.tag = page;
    e.perms = perms;
    e.pa_page = pa_page;
    if (uint8_t* host = c.m->ram_ptr(pa_page)) {
        e.ram = true;
        e.addend = reinterpret_cast<uintptr_t>(host) - page;
        if (perms & P_R) e.tag_r = page;
        if ((perms & P_W) && !c.m->is_code_page(pa_page)) e.tag_w = page;
        if (perms & P_X) e.tag_x = page;
    }
    return e;
}

uint64_t slow_read(Cpu& c, uint64_t ea, int size) {
    if (P64_UNLIKELY((ea & 0xFFF) + static_cast<uint64_t>(size) > 0x1000)) {
        uint64_t v = 0;
        for (int k = 0; k < size; ++k) v = (v << 8) | slow_read(c, (ea + k) & c.ea_mask, 1);
        return v;
    }
    const TlbEntry& e = tlb_fill(c, ea, Access::Read);
    const uint64_t pa = e.pa_page | (ea & 0xFFF);
    if (e.ram) {
        const uint8_t* h = reinterpret_cast<const uint8_t*>(e.addend + ea);
        uint64_t v = 0;
        for (int k = 0; k < size; ++k) v = (v << 8) | h[k];
        return v;
    }
    return c.m->mmio_read(&c, pa, size);
}

void slow_write(Cpu& c, uint64_t ea, int size, uint64_t value) {
    if (P64_UNLIKELY((ea & 0xFFF) + static_cast<uint64_t>(size) > 0x1000)) {
        // probe both pages first: a fault must leave memory unchanged
        tlb_fill(c, ea, Access::Write);
        tlb_fill(c, (ea + size - 1) & c.ea_mask, Access::Write);
        for (int k = 0; k < size; ++k) slow_write(c, (ea + k) & c.ea_mask, 1, value >> (8 * (size - 1 - k)));
        return;
    }
    const TlbEntry& e = tlb_fill(c, ea, Access::Write);
    const uint64_t pa = e.pa_page | (ea & 0xFFF);
    if (e.ram) {
        uint8_t* h = reinterpret_cast<uint8_t*>(e.addend + ea);
        for (int k = 0; k < size; ++k) h[k] = static_cast<uint8_t>(value >> (8 * (size - 1 - k)));
        if (c.m->is_code_page(pa)) c.m->invalidate_code(pa, static_cast<size_t>(size));
        return;
    }
    c.m->mmio_write(&c, pa, size, value);
}

void tlb_write(Cpu& c) {
    const unsigned tlbsel = (c.mas0 >> 28) & 3;
    const unsigned esel = (c.mas0 >> 16) & 0xFFF;
    HwTlb e = entry_from_mas(c);
    if (tlbsel == 1) {
        c.tlb1[esel % TLB1_ENTRIES] = e;
    } else {
        const unsigned set = tlb0_set(e.epn);
        unsigned way = esel % TLB0_WAYS;
        if (c.mas0 & 0x4000) {   // HES: hardware picks the way
            way = c.tlb0_nv[set] % TLB0_WAYS;
            c.tlb0_nv[set] = static_cast<uint8_t>((way + 1) % TLB0_WAYS);
        }
        HwTlb& slot = c.tlb0[set * TLB0_WAYS + way];
        c.tlb0_count += (e.v ? 1 : 0) - (slot.v ? 1 : 0);
        slot = e;
    }
    c.flush_tlb();
    ++c.m->stat_tlb_flushes;
}

void tlb_read(Cpu& c) {
    const unsigned tlbsel = (c.mas0 >> 28) & 3;
    const unsigned esel = (c.mas0 >> 16) & 0xFFF;
    if (tlbsel == 1) {
        entry_to_mas(c, c.tlb1[esel % TLB1_ENTRIES]);
    } else {
        const unsigned set = tlb0_set(c.mas2 & PAGE_MASK);
        entry_to_mas(c, c.tlb0[set * TLB0_WAYS + esel % TLB0_WAYS]);
    }
}

void tlb_search(Cpu& c, uint64_t ea) {
    const uint32_t spid = (c.mas6 >> 16) & 0x3FFF;
    const unsigned sas = c.mas6 & 1;
    const bool sind = (c.mas6 >> 1) & 1;
    auto hit = [&](const HwTlb& e) { return e.v && e.ts == sas && e.ind == sind && (e.tid == 0 || e.tid == spid) && (ea & ~e.mask) == e.epn; };
    for (unsigned k = 0; k < TLB1_ENTRIES; ++k) {
        if (hit(c.tlb1[k])) {
            entry_to_mas(c, c.tlb1[k]);
            c.mas0 = 0x10000000u | (k << 16) | (c.tlb1_nv & 0xFFF);
            return;
        }
    }
    for (unsigned k = 0; k < TLB0_SETS * TLB0_WAYS; ++k) {
        if (hit(c.tlb0[k])) {
            entry_to_mas(c, c.tlb0[k]);
            c.mas0 = ((k % TLB0_WAYS) << 16) | c.tlb0_nv[k / TLB0_WAYS];
            return;
        }
    }
    // miss: defaults from MAS4
    const uint32_t tlbseld = (c.mas4 >> 28) & 3, tsized = (c.mas4 >> 7) & 0x1F;
    c.mas0 = (tlbseld << 28) | (tlbseld ? 0 : c.tlb0_nv[tlb0_set(ea & PAGE_MASK)]);
    c.mas1 = (spid << 16) | (sas << 12) | (tsized << 7) | (sind ? 0x2000u : 0);
    c.mas2 = (ea & PAGE_MASK) | (c.mas4 & 0x1F);
    c.mas3 = 0;
    c.mas7 = 0;
}

void tlb_ilx(Cpu& c, unsigned t, uint64_t ea) {
    const uint32_t spid = (c.mas6 >> 16) & 0x3FFF;
    const unsigned sas = c.mas6 & 1;
    auto drop = [&](HwTlb& e) {
        if (!e.v || e.iprot) return false;
        switch (t) {
        case 0: return true;
        case 1: return e.tid == spid;
        case 3: return e.tid == spid && e.ts == sas && (ea & ~e.mask) == e.epn;
        default: return false;
        }
    };
    for (HwTlb& e : c.tlb1)
        if (drop(e)) e.v = false;
    for (HwTlb& e : c.tlb0)
        if (drop(e)) {
            e.v = false;
            --c.tlb0_count;
        }
    c.flush_tlb();
    ++c.m->stat_tlb_flushes;
}

void invalidate_page_local(Cpu& c, uint64_t ea, bool tlb1) {
    if (tlb1) {
        for (HwTlb& e : c.tlb1)
            if (e.v && !e.iprot && (ea & ~e.mask) == e.epn) e.v = false;
    } else {
        for (HwTlb& e : c.tlb0)
            if (e.v && !e.iprot && (ea & ~e.mask) == e.epn) {
                e.v = false;
                --c.tlb0_count;
            }
    }
    c.flush_tlb();
}

void tlb_ivax(Cpu& c, uint64_t ea) {
    const bool tlb1 = (ea >> 3) & 1;
    if ((ea >> 2) & 1) {   // invalidate all (of the selected TLB)
        for (uint32_t k = 0; k < c.m->num_cpus(); ++k) flash_invalidate(c.m->cpu(k), !tlb1, tlb1);
        return;
    }
    c.m->broadcast_tlbivax(ea & PAGE_MASK, tlb1);
}

void flash_invalidate(Cpu& c, bool tlb0, bool tlb1) {
    if (tlb1)
        for (HwTlb& e : c.tlb1)
            if (!e.iprot) e.v = false;
    if (tlb0) {
        for (HwTlb& e : c.tlb0)
            if (!e.iprot) e.v = false;
        c.tlb0_count = 0;
        for (const HwTlb& e : c.tlb0) c.tlb0_count += e.v;
    }
    c.flush_tlb();
    ++c.m->stat_tlb_flushes;
}

} // namespace rtos_sim::p64

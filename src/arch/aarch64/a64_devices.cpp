// Devices of the AArch64 "virt" board.

#include "a64_devices.hpp"
#include "a64_cpu.hpp"

#include <bit>
#include <cinttypes>
#include <cstring>
#include <ctime>
#include <stdexcept>

namespace rtos_sim::a64 {

namespace {

inline uint64_t size_mask(int size) { return size >= 8 ? ~0ull : (1ull << (8 * size)) - 1; }
inline void wr32(uint8_t* p, uint32_t v) { std::memcpy(p, &v, 4); }

} // namespace

// ===========================================================================
// GICv2

Gicv2::Gicv2(Machine& m, uint32_t num_cpus) : m_(m), ncpu_(num_cpus), cpuif_(*this), banks_(num_cpus) {}

void Gicv2::set_level(uint32_t intid, bool level) {
    if (intid < 32 || intid >= NUM_IRQS) return;
    const uint32_t w = intid / 32, bit = 1u << (intid % 32);
    const bool was = level_[w] & bit;
    if (level == was) return;
    if (level) {
        level_[w] |= bit;
        if (edge_[w] & bit) pending_[w] |= bit;   // rising edge latches
    } else {
        level_[w] &= ~bit;
    }
    update();
}

void Gicv2::set_ppi(uint32_t cpu, uint32_t intid, bool level) {
    if (cpu >= ncpu_ || intid < 16 || intid >= 32) return;
    Bank& b = banks_[cpu];
    const uint32_t bit = 1u << intid;
    const bool was = b.level & bit;
    if (level == was) return;
    if (level) {
        b.level |= bit;
        if (b.edge & bit) b.pending |= bit;
    } else {
        b.level &= ~bit;
    }
    update();
}

void Gicv2::pulse(uint32_t intid) {
    if (intid < 32 || intid >= NUM_IRQS) return;
    pending_[intid / 32] |= 1u << (intid % 32);
    update();
}

uint32_t Gicv2::best_pending(uint32_t cpu, uint8_t& prio) const {
    const Bank& b = banks_[cpu];
    uint32_t best = 1023;
    uint8_t bp = 0xFF;
    uint32_t sgis = 0;
    for (uint32_t k = 0; k < 16; ++k)
        if (b.sgi_src[k]) sgis |= 1u << k;
    uint32_t cand = (b.pending | sgis | (b.level & ~b.edge)) & b.enabled & ~b.active;
    while (cand) {
        const uint32_t i = static_cast<uint32_t>(std::countr_zero(cand));
        cand &= cand - 1;
        if (b.prio[i] < bp || best == 1023) {
            bp = b.prio[i];
            best = i;
        }
    }
    const uint8_t me = static_cast<uint8_t>(1u << cpu);
    for (uint32_t w = 1; w < WORDS; ++w) {
        cand = (pending_[w] | (level_[w] & ~edge_[w])) & enabled_[w] & ~active_[w];
        while (cand) {
            const uint32_t id = w * 32 + static_cast<uint32_t>(std::countr_zero(cand));
            cand &= cand - 1;
            if (!(targets_[id] & me)) continue;
            if (prio_[id] < bp || best == 1023) {
                bp = prio_[id];
                best = id;
            }
        }
    }
    prio = bp;
    return best;
}

void Gicv2::dump(std::FILE* out) const {
    std::fprintf(out, "gic: ctlr=%x enabled", ctlr_);
    for (uint32_t w = 1; w < WORDS; ++w) std::fprintf(out, " %08x", enabled_[w]);
    std::fprintf(out, "\n  pending");
    for (uint32_t w = 1; w < WORDS; ++w) std::fprintf(out, " %08x", pending_[w]);
    std::fprintf(out, "\n  active ");
    for (uint32_t w = 1; w < WORDS; ++w) std::fprintf(out, " %08x", active_[w]);
    std::fprintf(out, "\n  level  ");
    for (uint32_t w = 1; w < WORDS; ++w) std::fprintf(out, " %08x", level_[w]);
    std::fprintf(out, "\n");
    for (uint32_t k = 0; k < ncpu_; ++k) {
        const Bank& b = banks_[k];
        uint8_t p;
        const uint32_t best = best_pending(k, p);
        std::fprintf(out, "  cpu%u: ctlr=%x pmr=%02x bpr=%u en=%08x pend=%08x act=%08x lvl=%08x edge=%08x prio30=%02x best=%u/%02x rpr=%x stack",
                     k, b.ctlr, b.pmr, b.bpr, b.enabled, b.pending, b.active, b.level, b.edge, b.prio[30], best, p,
                     running_priority(k));
        for (const Active& a : b.stack) std::fprintf(out, " %u/%02x", a.intid, a.prio);
        std::fprintf(out, "\n");
    }
}

uint32_t Gicv2::running_priority(uint32_t cpu) const {
    const Bank& b = banks_[cpu];
    uint32_t r = 0x100;
    for (const Active& a : b.stack) r = std::min<uint32_t>(r, a.prio);
    if (r == 0x100) return r;
    const uint32_t mask = (0xFFu << (std::min<uint32_t>(b.bpr, 7) + 1)) & 0xFF;
    return r & mask;
}

void Gicv2::update() {
    for (uint32_t k = 0; k < ncpu_; ++k) {
        const Bank& b = banks_[k];
        bool line = false;
        if ((ctlr_ & 3) && (b.ctlr & 3)) {
            uint8_t p;
            const uint32_t id = best_pending(k, p);
            line = id != 1023 && p < b.pmr && p < running_priority(k);
        }
        Cpu& c = m_.cpu(k);
        if (line != c.irq_line) {
            c.irq_line = line;
            if (line) {
                c.stop = true;
                m_.kick();
            }
        }
    }
}

uint32_t Gicv2::acknowledge(uint32_t cpu) {
    Bank& b = banks_[cpu];
    if (!(ctlr_ & 3) || !(b.ctlr & 3)) return 1023;
    uint8_t p;
    const uint32_t id = best_pending(cpu, p);
    if (id == 1023 || p >= b.pmr || p >= running_priority(cpu)) return 1023;
    uint32_t src = 0;
    if (id < 16) {
        src = static_cast<uint32_t>(std::countr_zero(static_cast<uint32_t>(b.sgi_src[id])));
        b.sgi_src[id] = static_cast<uint8_t>(b.sgi_src[id] & ~(1u << src));
        b.sgi_active_src[id] = static_cast<uint8_t>(b.sgi_active_src[id] | (1u << src));
        b.active |= 1u << id;
    } else if (id < 32) {
        b.pending &= ~(1u << id);
        b.active |= 1u << id;
    } else {
        pending_[id / 32] &= ~(1u << (id % 32));
        active_[id / 32] |= 1u << (id % 32);
    }
    const uint32_t value = id | (src << 10);
    b.stack.push_back(Active{value, p});
    update();
    return value;
}

void Gicv2::deactivate(uint32_t cpu, uint32_t intid, uint32_t src) {
    Bank& b = banks_[cpu];
    if (intid < 16) {
        b.sgi_active_src[intid] = static_cast<uint8_t>(b.sgi_active_src[intid] & ~(1u << src));
        if (!b.sgi_active_src[intid]) b.active &= ~(1u << intid);
    } else if (intid < 32) {
        b.active &= ~(1u << intid);
    } else if (intid < NUM_IRQS) {
        active_[intid / 32] &= ~(1u << (intid % 32));
    }
}

void Gicv2::end_of_interrupt(uint32_t cpu, uint32_t value, bool drop, bool deact) {
    const uint32_t id = value & 0x3FF, src = (value >> 10) & 7;
    if (id >= 1020) return;
    Bank& b = banks_[cpu];
    uint32_t sgi_src = src;
    if (drop && !b.stack.empty()) {
        // As QEMU: the source CPU bits of an SGI need not match. Prefer the exact
        // value, then the latest entry with that ID, then the latest entry at all.
        size_t hit = b.stack.size();
        for (size_t k = b.stack.size(); k-- > 0;)
            if (b.stack[k].intid == (value & 0x1FFF)) {
                hit = k;
                break;
            }
        if (hit == b.stack.size())
            for (size_t k = b.stack.size(); k-- > 0;)
                if ((b.stack[k].intid & 0x3FF) == id) {
                    hit = k;
                    break;
                }
        if (hit == b.stack.size()) hit = b.stack.size() - 1;
        if ((b.stack[hit].intid & 0x3FF) == id) sgi_src = (b.stack[hit].intid >> 10) & 7;
        b.stack.erase(b.stack.begin() + static_cast<std::ptrdiff_t>(hit));
    }
    if (deact) {
        if (id < 16 && !(b.sgi_active_src[id] & (1u << sgi_src)) && b.sgi_active_src[id])
            sgi_src = static_cast<uint32_t>(std::countr_zero(static_cast<uint32_t>(b.sgi_active_src[id])));
        deactivate(cpu, id, sgi_src);
    }
    update();
}

void Gicv2::send_sgi(uint32_t from, uint32_t value) {
    const uint32_t id = value & 0xF, filter = (value >> 24) & 3;
    uint32_t targets = (value >> 16) & 0xFF;
    if (filter == 1) targets = ((1u << ncpu_) - 1) & ~(1u << from);
    else if (filter == 2) targets = 1u << from;
    else if (filter == 3) return;
    for (uint32_t k = 0; k < ncpu_; ++k)
        if (targets & (1u << k)) banks_[k].sgi_src[id] = static_cast<uint8_t>(banks_[k].sgi_src[id] | (1u << from));
    update();
}

uint8_t Gicv2::dist_read8(uint32_t cpu, uint32_t off) {
    if (off >= 0x400 && off < 0x800) {
        const uint32_t id = off - 0x400;
        if (id < 32) return banks_[cpu].prio[id];
        return id < NUM_IRQS ? prio_[id] : 0;
    }
    if (off >= 0x800 && off < 0xC00) {
        const uint32_t id = off - 0x800;
        if (id < 32) return static_cast<uint8_t>(1u << cpu);
        return id < NUM_IRQS ? targets_[id] : 0;
    }
    if (off >= 0xF10 && off < 0xF30) return banks_[cpu].sgi_src[(off - 0xF10) & 15];
    return static_cast<uint8_t>(dist_read32(cpu, off & ~3u) >> (8 * (off & 3)));
}

void Gicv2::dist_write8(uint32_t cpu, uint32_t off, uint8_t v) {
    if (off >= 0x400 && off < 0x800) {
        const uint32_t id = off - 0x400;
        if (id < 32) banks_[cpu].prio[id] = v;
        else if (id < NUM_IRQS) prio_[id] = v;
        return;
    }
    if (off >= 0x800 && off < 0xC00) {
        const uint32_t id = off - 0x800;
        if (id >= 32 && id < NUM_IRQS) targets_[id] = static_cast<uint8_t>(v & ((1u << ncpu_) - 1));
        return;
    }
    if (off >= 0xF10 && off < 0xF20) {
        uint8_t& s = banks_[cpu].sgi_src[(off - 0xF10) & 15];
        s = static_cast<uint8_t>(s & ~v);
        return;
    }
    if (off >= 0xF20 && off < 0xF30) {
        uint8_t& s = banks_[cpu].sgi_src[(off - 0xF20) & 15];
        s = static_cast<uint8_t>(s | v);
        return;
    }
}

uint32_t Gicv2::dist_read32(uint32_t cpu, uint32_t off) {
    const Bank& b = banks_[cpu];
    auto bank_or = [&](uint32_t base, uint32_t bank_value, const uint32_t* arr) -> uint32_t {
        const uint32_t n = (off - base) / 4;
        if (n == 0) return bank_value;
        return n < WORDS ? arr[n] : 0;
    };
    if (off < 0x80) {
        switch (off) {
        case 0x000: return ctlr_;
        case 0x004: return ((ncpu_ - 1) << 5) | (WORDS - 1);   // TYPER
        case 0x008: return 0x0200143B;                       // IIDR
        default: return 0;
        }
    }
    if (off < 0x100) return bank_or(0x080, group_[0], group_);
    if (off < 0x200) return bank_or(off < 0x180 ? 0x100 : 0x180, b.enabled, enabled_);
    if (off < 0x300) {
        uint32_t sgis = 0;
        for (uint32_t k = 0; k < 16; ++k)
            if (b.sgi_src[k]) sgis |= 1u << k;
        const uint32_t n = ((off < 0x280 ? off - 0x200 : off - 0x280)) / 4;
        if (n == 0) return b.pending | sgis | (b.level & ~b.edge);
        return n < WORDS ? (pending_[n] | (level_[n] & ~edge_[n])) : 0;
    }
    if (off < 0x400) return bank_or(off < 0x380 ? 0x300 : 0x380, b.active, active_);
    if (off < 0xC00) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 4; ++k) v |= static_cast<uint32_t>(dist_read8(cpu, off + k)) << (8 * k);
        return v;
    }
    if (off < 0xD00) {   // ICFGR: 16 interrupts per register, bit 1 of each field = edge
        const uint32_t n = (off - 0xC00) / 4;
        if (n == 0) return 0xAAAAAAAAu;
        uint32_t edges;
        if (n == 1) edges = b.edge >> 16;
        else if (n / 2 < WORDS) edges = (edge_[n / 2] >> ((n & 1) * 16)) & 0xFFFF;
        else return 0;
        uint32_t v = 0;
        for (uint32_t k = 0; k < 16; ++k)
            if (edges & (1u << k)) v |= 2u << (2 * k);
        return v;
    }
    if (off >= 0xF10 && off < 0xF30) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 4; ++k) v |= static_cast<uint32_t>(dist_read8(cpu, off + k)) << (8 * k);
        return v;
    }
    if (off >= 0xFD0 && off < 0x1000) {
        static const uint8_t id[12] = {0x04, 0x00, 0x00, 0x00, 0x90, 0xB4, 0x2B, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
        return id[(off - 0xFD0) / 4];
    }
    return 0;
}

void Gicv2::dist_write32(uint32_t cpu, uint32_t off, uint32_t v) {
    Bank& b = banks_[cpu];
    if (off == 0x000) {
        ctlr_ = v & 3;
        return;
    }
    if (off < 0x80) return;
    const uint32_t n = (off & 0x7F) / 4;
    if (off < 0x100) {
        if (n < WORDS) group_[n] = v;
        return;
    }
    if (off < 0x180) {   // ISENABLER
        if (n == 0) b.enabled |= v;
        else if (n < WORDS) enabled_[n] |= v;
        return;
    }
    if (off < 0x200) {   // ICENABLER (SGIs stay enabled)
        if (n == 0) b.enabled = (b.enabled & ~v) | 0xFFFF;
        else if (n < WORDS) enabled_[n] &= ~v;
        return;
    }
    if (off < 0x280) {   // ISPENDR
        if (n == 0) b.pending |= v & 0xFFFF0000u;
        else if (n < WORDS) pending_[n] |= v;
        return;
    }
    if (off < 0x300) {   // ICPENDR
        if (n == 0) b.pending &= ~v;
        else if (n < WORDS) pending_[n] &= ~v;
        return;
    }
    if (off < 0x380) {   // ISACTIVER
        if (n == 0) b.active |= v;
        else if (n < WORDS) active_[n] |= v;
        return;
    }
    if (off < 0x400) {   // ICACTIVER
        if (n == 0) b.active &= ~v;
        else if (n < WORDS) active_[n] &= ~v;
        return;
    }
    if (off < 0xC00) {
        for (uint32_t k = 0; k < 4; ++k) dist_write8(cpu, off + k, static_cast<uint8_t>(v >> (8 * k)));
        return;
    }
    if (off < 0xD00) {
        const uint32_t r = (off - 0xC00) / 4;
        if (r == 0) return;
        uint32_t edges = 0;
        for (uint32_t k = 0; k < 16; ++k)
            if (v & (2u << (2 * k))) edges |= 1u << k;
        if (r == 1) b.edge = (b.edge & 0xFFFF) | (edges << 16);
        else if (r / 2 < WORDS) {
            const uint32_t sh = (r & 1) * 16;
            edge_[r / 2] = (edge_[r / 2] & ~(0xFFFFu << sh)) | (edges << sh);
        }
        return;
    }
    if (off == 0xF00) {
        send_sgi(cpu, v);
        return;
    }
    if (off >= 0xF10 && off < 0xF30) {
        for (uint32_t k = 0; k < 4; ++k) dist_write8(cpu, off + k, static_cast<uint8_t>(v >> (8 * k)));
        return;
    }
}

uint64_t Gicv2::read(Cpu* cpu, uint64_t offset, int size) {
    const uint32_t id = cpu ? cpu->id : 0;
    const auto off = static_cast<uint32_t>(offset & 0xFFFF);
    if (size == 1) return dist_read8(id, off);
    if (size == 2) return (dist_read32(id, off & ~3u) >> (8 * (off & 3))) & 0xFFFF;
    if ((off >= 0x400 && off < 0xC00) || (off >= 0xF10 && off < 0xF30)) return dist_read32(id, off);
    uint64_t v = dist_read32(id, off & ~3u);
    if (size == 8) v |= static_cast<uint64_t>(dist_read32(id, (off & ~3u) + 4)) << 32;
    return v;
}

void Gicv2::write(Cpu* cpu, uint64_t offset, int size, uint64_t value) {
    const uint32_t id = cpu ? cpu->id : 0;
    const auto off = static_cast<uint32_t>(offset & 0xFFFF);
    if (size == 1) {
        if ((off >= 0x400 && off < 0xC00) || (off >= 0xF10 && off < 0xF30)) dist_write8(id, off, static_cast<uint8_t>(value));
        else dist_write32(id, off & ~3u, static_cast<uint32_t>(value << (8 * (off & 3))));
    } else if (size == 2) {
        if ((off >= 0x400 && off < 0xC00) || (off >= 0xF10 && off < 0xF30)) {
            dist_write8(id, off, static_cast<uint8_t>(value));
            dist_write8(id, off + 1, static_cast<uint8_t>(value >> 8));
        } else {
            dist_write32(id, off & ~3u, static_cast<uint32_t>(value << (8 * (off & 3))));
        }
    } else {
        dist_write32(id, off & ~3u, static_cast<uint32_t>(value));
        if (size == 8) dist_write32(id, (off & ~3u) + 4, static_cast<uint32_t>(value >> 32));
    }
    update();
}

uint64_t Gicv2::cpu_read(Cpu* cpu, uint64_t offset, int size) {
    const uint32_t id = cpu ? cpu->id : 0;
    Bank& b = banks_[id];
    uint32_t v = 0;
    switch (offset & ~3ull) {
    case 0x00: v = b.ctlr; break;
    case 0x04: v = b.pmr; break;
    case 0x08: v = b.bpr; break;
    case 0x0C: case 0x20: v = acknowledge(id); break;
    case 0x14: {
        uint32_t r = 0xFF;
        for (const Active& a : b.stack) r = std::min<uint32_t>(r, a.prio);
        v = r;
        break;
    }
    case 0x18: case 0x28: {
        uint8_t p;
        v = best_pending(id, p);
        if (v < 16) v |= static_cast<uint32_t>(std::countr_zero(static_cast<uint32_t>(b.sgi_src[v]))) << 10;
        break;
    }
    case 0x1C: v = b.abpr; break;
    case 0xFC: v = 0x0202143B; break;   // GICC_IIDR
    default: v = 0; break;
    }
    return (v >> (8 * (offset & 3))) & size_mask(size);
}

void Gicv2::cpu_write(Cpu* cpu, uint64_t offset, int, uint64_t value) {
    const uint32_t id = cpu ? cpu->id : 0;
    Bank& b = banks_[id];
    const auto v = static_cast<uint32_t>(value);
    switch (offset) {
    case 0x00: b.ctlr = v & 0x3FF; break;
    case 0x04: b.pmr = v & 0xFF; break;
    case 0x08: b.bpr = v & 7; break;
    case 0x10: case 0x24: end_of_interrupt(id, v, true, !(b.ctlr & (1u << 9))); return;
    case 0x1C: b.abpr = v & 7; break;
    case 0x1000: end_of_interrupt(id, v, false, true); return;
    default: return;
    }
    update();
}

uint64_t Gicv2m::read(Cpu*, uint64_t offset, int size) {
    uint32_t v = 0;
    switch (offset & ~3ull) {
    case 0x008: v = (BASE_INTID << 16) | NUM_SPIS; break;   // MSI_TYPER
    case 0xFCC: v = 0x51u << 20; break;                      // MSI_IIDR (QEMU)
    default: break;
    }
    return (v >> (8 * (offset & 3))) & size_mask(size);
}

void Gicv2m::write(Cpu*, uint64_t offset, int, uint64_t value) {
    if (offset != 0x040) return;   // MSI_SETSPI_NS
    const uint32_t intid = static_cast<uint32_t>(value) & 0x3FF;
    if (intid >= BASE_INTID && intid < BASE_INTID + NUM_SPIS) gic_.pulse(intid);
}

// ===========================================================================
// Generic timers

CoreTimers::CoreTimers(Machine& m) : m_(m), deadline_(static_cast<size_t>(m.num_cpus()) * 2, UINT64_MAX) {}

uint64_t CoreTimers::ctl(const Cpu& c, bool virt) const {
    uint64_t ctl = virt ? c.cntv_ctl : c.cntp_ctl;
    const uint64_t cval = virt ? c.cntv_cval : c.cntp_cval;
    if ((ctl & 1) && m_.counter_at(c.cycles) >= cval) ctl |= 4;   // ISTATUS
    return ctl;
}

void CoreTimers::evaluate(Cpu& c, bool virt, uint64_t at) {
    const uint32_t ctl = virt ? c.cntv_ctl : c.cntp_ctl;
    const uint64_t cval = virt ? c.cntv_cval : c.cntp_cval;
    const bool enabled = ctl & 1, masked = ctl & 2;
    const bool fired = enabled && m_.counter_at(at) >= cval;
    m_.gic().set_ppi(c.id, virt ? PPI_VIRT : PPI_PHYS, fired && !masked);
    deadline_[c.id * 2 + (virt ? 1 : 0)] = (enabled && !masked && !fired) ? m_.cycle_of_counter(cval) : UINT64_MAX;
}

void CoreTimers::recompute() {
    next_ = UINT64_MAX;
    for (uint64_t d : deadline_) next_ = std::min(next_, d);
}

void CoreTimers::update(Cpu& c) {
    evaluate(c, false, c.cycles);
    evaluate(c, true, c.cycles);
    recompute();
}

void CoreTimers::advance(uint64_t now) {
    for (uint32_t k = 0; k < m_.num_cpus(); ++k) {
        for (int v = 0; v < 2; ++v)
            if (deadline_[k * 2 + static_cast<uint32_t>(v)] <= now) evaluate(m_.cpu(k), v == 1, now);
    }
    recompute();
}

// ===========================================================================
// PL011

Pl011::Pl011(Machine& m, uint32_t spi, const std::string& log_path, bool use_stdin)
    : m_(m), spi_(spi), con_(log_path, use_stdin) {}

void Pl011::update() {
    const bool line = (ris_ & imsc_) != 0;
    if (line != line_) {
        line_ = line;
        m_.set_spi(spi_, line);
    }
}

void Pl011::poll() {
    if (!con_.input_ready() || rx_.size() >= depth()) return;
    uint8_t ch;
    while (rx_.size() < depth() && con_.pop(ch)) {
        rx_.push_back(ch);
        con_.count_in(1);
        ris_ |= 0x10;   // RX: the trigger level is one character, as in QEMU
    }
    update();
}

uint64_t Pl011::read(Cpu*, uint64_t offset, int size) {
    uint32_t v = 0;
    switch (offset & ~3ull) {
    case 0x000:
        if (!rx_.empty()) {
            v = rx_.front();
            rx_.pop_front();
        }
        if (rx_.empty()) ris_ &= ~0x10u;
        poll();
        update();
        break;
    case 0x018:
        poll();
        v = 0x80 | (rx_.empty() ? 0x10 : 0) | (rx_.size() >= depth() ? 0x40 : 0);   // TXFE, RXFE, RXFF
        break;
    case 0x020: v = ilpr_; break;
    case 0x024: v = ibrd_; break;
    case 0x028: v = fbrd_; break;
    case 0x02C: v = lcr_; break;
    case 0x030: v = cr_; break;
    case 0x034: v = ifls_; break;
    case 0x038: v = imsc_; break;
    case 0x03C: v = ris_; break;
    case 0x040: v = ris_ & imsc_; break;
    case 0x048: v = dmacr_; break;
    default:
        if (offset >= 0xFE0 && offset < 0x1000) {
            static const uint8_t id[8] = {0x11, 0x10, 0x14, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
            v = id[(offset - 0xFE0) / 4];
        }
        break;
    }
    return v & size_mask(size);
}

void Pl011::write(Cpu*, uint64_t offset, int, uint64_t value) {
    const auto v = static_cast<uint32_t>(value);
    switch (offset & ~3ull) {
    case 0x000:
        if (con_.emit(static_cast<uint8_t>(v))) poll();
        ris_ |= 0x20;   // TX
        break;
    case 0x020: ilpr_ = v & 0xFF; break;
    case 0x024: ibrd_ = v & 0xFFFF; break;
    case 0x028: fbrd_ = v & 0x3F; break;
    case 0x02C:
        if ((lcr_ ^ v) & 0x10) rx_.clear();   // FIFO enable changed: the receive FIFO is reset
        lcr_ = v & 0xFF;
        poll();
        break;
    case 0x030: cr_ = v & 0xFFFF; break;
    case 0x034: ifls_ = v & 0x3F; break;
    case 0x038: imsc_ = v & 0x7FF; break;
    case 0x044: ris_ &= ~v; break;
    case 0x048: dmacr_ = v & 7; break;
    default: break;
    }
    update();
}

// ===========================================================================
// PL031

Pl031::Pl031(Machine& m) : m_(m) { offset_ = static_cast<int64_t>(std::time(nullptr)); }

uint32_t Pl031::now_seconds() const {
    return static_cast<uint32_t>(offset_ + static_cast<int64_t>(m_.cycles_to_ns(m_.now()) / 1000000000ull));
}

uint64_t Pl031::read(Cpu*, uint64_t offset, int size) {
    uint32_t v = 0;
    switch (offset & ~3ull) {
    case 0x00: v = now_seconds(); break;
    case 0x04: v = mr_; break;
    case 0x08: v = now_seconds(); break;
    case 0x0C: v = 1; break;
    case 0x10: v = imsc_; break;
    case 0x14: v = ris_; break;
    case 0x18: v = ris_ & imsc_; break;
    default:
        if (offset >= 0xFE0 && offset < 0x1000) {
            static const uint8_t id[8] = {0x31, 0x10, 0x14, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
            v = id[(offset - 0xFE0) / 4];
        }
        break;
    }
    return v & size_mask(size);
}

void Pl031::write(Cpu*, uint64_t offset, int, uint64_t value) {
    const auto v = static_cast<uint32_t>(value);
    switch (offset & ~3ull) {
    case 0x04: mr_ = v; break;
    case 0x08: offset_ = static_cast<int64_t>(v) - static_cast<int64_t>(m_.cycles_to_ns(m_.now()) / 1000000000ull); break;
    case 0x10: imsc_ = v & 1; break;
    case 0x1C: ris_ &= ~v; break;
    default: break;
    }
}

// ===========================================================================
// PCIe host

PciHost::PciHost(Machine& m) : m_(m) {
    add(0, 0, 0x1B36, 0x0008, 0x06000000);   // 00:00.0 QEMU gpex host bridge
    if (net::NicPciInfo nic; net::nic_pci_info(m.config().nic, nic)) {   // 00:01.0 network controller
        Function& f = add(1, 0, nic.vendor, nic.device, nic.class_rev);
        std::memcpy(&f.cfg[0x2C], &nic.subsys_vendor, 2);
        std::memcpy(&f.cfg[0x2E], &nic.subsys_device, 2);
        set_bar(f, nic.mmio_bar, nic.mmio_size, false);
        if (nic.io_bar >= 0) set_bar(f, nic.io_bar, nic.io_size, true);
        f.cfg[0x3D] = 1;   // INTA
    }
}

PciHost::Function& PciHost::add(uint32_t dev, uint32_t fn, uint16_t vendor, uint16_t device, uint32_t class_rev) {
    auto f = std::make_unique<Function>();
    f->devfn = (dev << 3) | fn;
    std::memcpy(&f->cfg[0x00], &vendor, 2);
    std::memcpy(&f->cfg[0x02], &device, 2);
    wr32(&f->cfg[0x08], class_rev);
    f->wmask[0x04] = 0x47;
    f->wmask[0x05] = 0x05;
    f->wmask[0x0C] = 0xFF;
    f->wmask[0x0D] = 0xFF;
    f->wmask[0x3C] = 0xFF;
    fns_.push_back(std::move(f));
    return *fns_.back();
}

void PciHost::set_bar(Function& f, int n, uint32_t size, bool io) {
    const int off = 0x10 + n * 4;
    wr32(&f.cfg[off], io ? 1u : 0u);
    wr32(&f.wmask[off], ~(size - 1) & (io ? 0xFFFFFFFCu : 0xFFFFFFF0u));
}

PciHost::Function* PciHost::find(uint32_t devfn) {
    for (auto& f : fns_)
        if (f->devfn == devfn) return f.get();
    return nullptr;
}

uint32_t PciHost::cfg_read(uint32_t bus, uint32_t devfn, uint32_t reg, int size) {
    Function* f = bus == 0 ? find(devfn) : nullptr;
    uint32_t v = static_cast<uint32_t>(size_mask(size));
    if (f) {
        v = 0;
        if (reg + static_cast<uint32_t>(size) <= 0x100) std::memcpy(&v, &f->cfg[reg], static_cast<size_t>(size));
    }
    if (m_.verbose() >= 3)
        std::fprintf(stderr, "[a64] pci read  %02x:%02x.%x reg 0x%03x size %d -> 0x%x\n", bus, devfn >> 3, devfn & 7, reg, size, v);
    return v;
}

void PciHost::cfg_write(uint32_t bus, uint32_t devfn, uint32_t reg, int size, uint32_t v) {
    if (m_.verbose() >= 3)
        std::fprintf(stderr, "[a64] pci write %02x:%02x.%x reg 0x%03x size %d <- 0x%x\n", bus, devfn >> 3, devfn & 7, reg, size, v);
    Function* f = bus == 0 ? find(devfn) : nullptr;
    if (!f || reg >= 0x100) return;
    for (int k = 0; k < size; ++k) {
        const uint32_t r = (reg + static_cast<uint32_t>(k)) & 0xFF;
        const uint8_t b = static_cast<uint8_t>(v >> (8 * k));
        f->cfg[r] = static_cast<uint8_t>((f->cfg[r] & ~f->wmask[r]) | (b & f->wmask[r]));
    }
    if (f->on_write) f->on_write(*f, reg & 0xFC);
}

uint64_t PciEcam::read(Cpu*, uint64_t offset, int size) {
    if (size > 4) return read(nullptr, offset, 4) | (read(nullptr, offset + 4, 4) << 32);
    return host_.cfg_read(static_cast<uint32_t>(offset >> 20), static_cast<uint32_t>((offset >> 12) & 0xFF),
                          static_cast<uint32_t>(offset & 0xFFF), size);
}

void PciEcam::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    if (size > 4) {
        write(nullptr, offset, 4, value & 0xFFFFFFFFu);
        write(nullptr, offset + 4, 4, value >> 32);
        return;
    }
    host_.cfg_write(static_cast<uint32_t>(offset >> 20), static_cast<uint32_t>((offset >> 12) & 0xFF),
                    static_cast<uint32_t>(offset & 0xFFF), size, static_cast<uint32_t>(value));
}

// ===========================================================================
// Network controller

NicDevice::NicDevice(Machine& m, PciHost::Function& fn, const std::string& model, uint32_t spi,
                     std::unique_ptr<net::Backend> backend, const uint8_t mac[6])
    : m_(m), fn_(fn), spi_(spi), backend_(std::move(backend)), io_(*this) {
    if (!net::nic_pci_info(model, info_)) throw std::invalid_argument("unknown network controller " + model);
    nic_ = net::create_nic(model, *this, *backend_, mac);
    const uint32_t mem_reg = 0x10 + 4u * static_cast<uint32_t>(info_.mmio_bar);
    const uint32_t io_reg = info_.io_bar >= 0 ? 0x10 + 4u * static_cast<uint32_t>(info_.io_bar) : 0;
    fn_.on_write = [this, mem_reg, io_reg](PciHost::Function&, uint32_t reg) {
        if (reg == 0x04 || reg == mem_reg || (io_reg && reg == io_reg)) bars_changed();
    };
    nic_->set_capture(&pcap_);
}

NicDevice::~NicDevice() = default;

void NicDevice::bars_changed() {
    const uint8_t cmd = fn_.cfg[0x04];
    uint32_t mem;
    std::memcpy(&mem, &fn_.cfg[0x10 + 4 * info_.mmio_bar], 4);
    mem &= ~0xFu;
    const bool mem_ok = (cmd & 2) && mem >= Machine::PCIE_MMIO_BASE && mem < Machine::PCIE_MMIO_BASE + Machine::PCIE_MMIO_SIZE;
    m_.remap_mmio(this, mem_ok ? mem : 0, info_.mmio_size);
    if (info_.io_bar >= 0) {
        uint32_t io;
        std::memcpy(&io, &fn_.cfg[0x10 + 4 * info_.io_bar], 4);
        io &= ~0x3u;
        const bool io_ok = (cmd & 1) && io + info_.io_size <= Machine::PCIE_PIO_SIZE;
        m_.remap_mmio(&io_, io_ok ? Machine::PCIE_PIO_BASE + io : 0, info_.io_size);
    }
    if (m_.verbose() >= 1)
        std::fprintf(stderr, "[a64] %s: command 0x%02x, registers at 0x%08x%s\n", info_.name, cmd, mem, mem_ok ? "" : " (not mapped)");
}

uint64_t NicDevice::read(Cpu*, uint64_t offset, int size) {
    const auto off = static_cast<uint32_t>(offset);
    if (size == 8) return nic_->read(off, 4) | static_cast<uint64_t>(nic_->read(off + 4, 4)) << 32;
    return nic_->read(off, size);
}

void NicDevice::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const auto off = static_cast<uint32_t>(offset);
    if (size == 8) {
        nic_->write(off, 4, static_cast<uint32_t>(value));
        nic_->write(off + 4, 4, static_cast<uint32_t>(value >> 32));
    } else {
        nic_->write(off, size, static_cast<uint32_t>(value));
    }
}

uint64_t NicDevice::next_event() const {
    const uint64_t ns = nic_->next_event_ns();
    return ns == UINT64_MAX ? UINT64_MAX : m_.ns_to_cycles(ns);
}

void NicDevice::advance(uint64_t now) { nic_->advance(m_.cycles_to_ns(now)); }
bool NicDevice::dma_read(uint64_t addr, void* dst, size_t n) { return m_.phys_read(addr, dst, n); }
bool NicDevice::dma_write(uint64_t addr, const void* src, size_t n) { return m_.phys_write(addr, src, n); }
void NicDevice::set_irq(bool level) { m_.set_pci_intx(spi_, 1, level); }
uint64_t NicDevice::now_ns() const { return m_.cycles_to_ns(m_.now()); }
bool NicDevice::open_capture(const std::string& path, std::string& error) { return pcap_.open(path, error); }

} // namespace rtos_sim::a64

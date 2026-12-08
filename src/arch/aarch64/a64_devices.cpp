// Devices of the AArch64 boards (virt, imx95).

#include "a64_devices.hpp"
#include "a64_cpu.hpp"

#include <algorithm>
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
// GIC (v2 / v3)

Gic::Gic(Machine& m, uint32_t num_cpus, int version, uint32_t num_irqs)
    : m_(m), ncpu_(num_cpus), version_(version), nirqs_(std::clamp<uint32_t>(num_irqs & ~31u, 64, MAX_IRQS)),
      words_(nirqs_ / 32), cpuif_(*this), redist_(*this), banks_(num_cpus) {
    if (version_ == 3) {
        for (Bank& b : banks_) b.enabled = 0;                 // GICR_ISENABLER0 resets to 0, SGIs included
        for (uint32_t id = 32; id < nirqs_; ++id) route(id);   // GICD_IROUTER resets to 0.0.0.0: core 0
    }
}

uint32_t Gic::affinity_of(uint32_t cpu) const {
    const uint64_t mp = m_.cpu(cpu).mpidr;
    return static_cast<uint32_t>((mp & 0xFFFFFF) | (((mp >> 32) & 0xFF) << 24));
}

void Gic::route(uint32_t intid) {
    const uint64_t r = irouter_[intid];
    if (r & (1ull << 31)) {   // IRM: any core (1 of N)
        targets_[intid] = static_cast<uint8_t>((1u << ncpu_) - 1);
        return;
    }
    const auto want = static_cast<uint32_t>((r & 0xFFFFFF) | (((r >> 32) & 0xFF) << 24));
    targets_[intid] = 0;
    for (uint32_t k = 0; k < ncpu_; ++k)
        if (affinity_of(k) == want) targets_[intid] = static_cast<uint8_t>(1u << k);
}

void Gic::set_level(uint32_t intid, bool level) {
    if (intid < 32 || intid >= nirqs_) return;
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

void Gic::set_ppi(uint32_t cpu, uint32_t intid, bool level) {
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

void Gic::pulse(uint32_t intid) {
    if (intid < 32 || intid >= nirqs_) return;
    pending_[intid / 32] |= 1u << (intid % 32);
    update();
}

uint32_t Gic::best_pending(uint32_t cpu, uint8_t& prio) const {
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
    for (uint32_t w = 1; w < words_; ++w) {
        cand = (pending_[w] | (level_[w] & ~edge_[w])) & enabled_[w] & ~active_[w];
        while (cand) {
            const uint32_t id = w * 32 + static_cast<uint32_t>(std::countr_zero(cand));
            cand &= cand - 1;
            if (id >= 1020 || !(targets_[id] & me)) continue;
            if (prio_[id] < bp || best == 1023) {
                bp = prio_[id];
                best = id;
            }
        }
    }
    prio = bp;
    return best;
}

void Gic::dump(std::FILE* out) const {
    std::fprintf(out, "gic v%d: ctlr=%x enabled", version_, ctlr_);
    for (uint32_t w = 1; w < words_; ++w) std::fprintf(out, " %08x", enabled_[w]);
    std::fprintf(out, "\n  pending");
    for (uint32_t w = 1; w < words_; ++w) std::fprintf(out, " %08x", pending_[w]);
    std::fprintf(out, "\n  active ");
    for (uint32_t w = 1; w < words_; ++w) std::fprintf(out, " %08x", active_[w]);
    std::fprintf(out, "\n  level  ");
    for (uint32_t w = 1; w < words_; ++w) std::fprintf(out, " %08x", level_[w]);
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

uint32_t Gic::running_priority(uint32_t cpu) const {
    const Bank& b = banks_[cpu];
    uint32_t r = 0x100;
    for (const Active& a : b.stack) r = std::min<uint32_t>(r, a.prio);
    if (r == 0x100) return r;
    // group priority bits: GICv2 / ICC_BPR0 value n -> [7:n+1]; ICC_BPR1 value n -> [7:n] (Group 1)
    const uint32_t shift = (version_ == 3 && !b.cbpr) ? std::clamp<uint32_t>(b.abpr, 1, 8) : std::min<uint32_t>(b.bpr, 7) + 1;
    const uint32_t mask = (0xFFu << shift) & 0xFF;
    return r & mask;
}

void Gic::update() {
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

uint32_t Gic::acknowledge(uint32_t cpu) {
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

void Gic::deactivate(uint32_t cpu, uint32_t intid, uint32_t src) {
    Bank& b = banks_[cpu];
    if (intid < 16) {
        b.sgi_active_src[intid] = static_cast<uint8_t>(b.sgi_active_src[intid] & ~(1u << src));
        if (!b.sgi_active_src[intid]) b.active &= ~(1u << intid);
    } else if (intid < 32) {
        b.active &= ~(1u << intid);
    } else if (intid < nirqs_) {
        active_[intid / 32] &= ~(1u << (intid % 32));
    }
}

void Gic::end_of_interrupt(uint32_t cpu, uint32_t value, bool drop, bool deact) {
    const uint32_t id = value & 0x3FF, src = (value >> 10) & 7;
    if (id >= 1020) return;
    Bank& b = banks_[cpu];
    uint32_t sgi_src = src;
    if (drop && !b.stack.empty()) {
        // As QEMU: the source CPU bits of an SGI need not match (GICv3 has none). Prefer
        // the exact value, then the latest entry with that ID, then the latest entry at all.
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

void Gic::raise_sgi(uint32_t from, uint32_t id, uint32_t targets) {
    for (uint32_t k = 0; k < ncpu_; ++k)
        if (targets & (1u << k)) banks_[k].sgi_src[id] = static_cast<uint8_t>(banks_[k].sgi_src[id] | (1u << from));
    update();
}

void Gic::send_sgi(uint32_t from, uint32_t value) {
    const uint32_t id = value & 0xF, filter = (value >> 24) & 3;
    uint32_t targets = (value >> 16) & 0xFF;
    if (filter == 1) targets = ((1u << ncpu_) - 1) & ~(1u << from);
    else if (filter == 2) targets = 1u << from;
    else if (filter == 3) return;
    raise_sgi(from, id, targets);
}

void Gic::send_sgi_v3(uint32_t from, uint64_t v) {
    const auto id = static_cast<uint32_t>((v >> 24) & 0xF);
    uint32_t targets = 0;
    if ((v >> 40) & 1) {   // IRM: every core but this one
        targets = ((1u << ncpu_) - 1) & ~(1u << from);
    } else {
        const auto aff1 = static_cast<uint32_t>((v >> 16) & 0xFF), aff2 = static_cast<uint32_t>((v >> 32) & 0xFF),
                   aff3 = static_cast<uint32_t>((v >> 48) & 0xFF), rs = static_cast<uint32_t>((v >> 44) & 0xF),
                   list = static_cast<uint32_t>(v & 0xFFFF);
        for (uint32_t k = 0; k < ncpu_; ++k) {
            const uint32_t a = affinity_of(k);
            if (((a >> 8) & 0xFF) != aff1 || ((a >> 16) & 0xFF) != aff2 || (a >> 24) != aff3) continue;
            const uint32_t aff0 = a & 0xFF;
            if (aff0 / 16 == rs && ((list >> (aff0 % 16)) & 1)) targets |= 1u << k;
        }
    }
    raise_sgi(from, id, targets);
}

// The per-core (SGI / PPI) part of the interrupt registers lives in the GICv2
// distributor, but in a GICv3 redistributor's SGI_base frame (the distributor's
// copies are RAZ / WI with affinity routing). true: no such register here.
bool Gic::banked_absent(uint32_t off, bool sgi_frame) const {
    bool banked;
    if (off >= 0x080 && off < 0x400) banked = (off & 0x7F) < 4;          // IGROUPR .. ICACTIVER
    else if (off >= 0x400 && off < 0x800) banked = off < 0x420;          // IPRIORITYR
    else if (off >= 0x800 && off < 0xC00) banked = !sgi_frame && off < 0x820;   // ITARGETSR
    else if (off >= 0xC00 && off < 0xD00) banked = off < 0xC08;          // ICFGR
    else if (off >= 0xD00 && off < 0xD80) banked = off < 0xD04;          // IGRPMODR
    else return sgi_frame;   // distributor-only registers
    if (sgi_frame) return !banked;
    return version_ == 3 && banked;
}

uint8_t Gic::dist_read8(uint32_t cpu, uint32_t off, bool sgi_frame) {
    if (banked_absent(off, sgi_frame)) return 0;
    if (off >= 0x400 && off < 0x800) {
        const uint32_t id = off - 0x400;
        if (id < 32) return banks_[cpu].prio[id];
        return id < nirqs_ ? prio_[id] : 0;
    }
    if (off >= 0x800 && off < 0xC00) {
        if (version_ == 3) return 0;   // ITARGETSR: RAZ with affinity routing
        const uint32_t id = off - 0x800;
        if (id < 32) return static_cast<uint8_t>(1u << cpu);
        return id < nirqs_ ? targets_[id] : 0;
    }
    if (off >= 0xF10 && off < 0xF30) return version_ == 3 ? 0 : banks_[cpu].sgi_src[(off - 0xF10) & 15];
    return static_cast<uint8_t>(dist_read32(cpu, off & ~3u, sgi_frame) >> (8 * (off & 3)));
}

void Gic::dist_write8(uint32_t cpu, uint32_t off, uint8_t v, bool sgi_frame) {
    if (banked_absent(off, sgi_frame)) return;
    if (off >= 0x400 && off < 0x800) {
        const uint32_t id = off - 0x400;
        if (id < 32) banks_[cpu].prio[id] = v;
        else if (id < nirqs_) prio_[id] = v;
        return;
    }
    if (version_ == 3) return;   // ITARGETSR, CPENDSGIR, SPENDSGIR: not with affinity routing
    if (off >= 0x800 && off < 0xC00) {
        const uint32_t id = off - 0x800;
        if (id >= 32 && id < nirqs_) targets_[id] = static_cast<uint8_t>(v & ((1u << ncpu_) - 1));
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

uint32_t Gic::dist_read32(uint32_t cpu, uint32_t off, bool sgi_frame) {
    if (banked_absent(off, sgi_frame)) return 0;
    const Bank& b = banks_[cpu];
    if (version_ == 3 && !sgi_frame) {
        switch (off) {
        case 0x000: return (ctlr_ & 3) | 0x10 | 0x40;   // EnableGrp0 / 1, ARE, DS (RWP never set)
        case 0x004: return (9u << 19) | ((ncpu_ - 1) << 5) | (words_ - 1);   // TYPER: 10 ID bits, no LPIs / ESPI / security
        case 0x008: return 0x0400043B;                  // IIDR: Arm GIC-700
        default: break;
        }
        if (off >= 0x6000 && off < 0x8000) {   // IROUTER<n>
            const uint32_t n = (off - 0x6000) / 8;
            return n >= 32 && n < nirqs_ ? static_cast<uint32_t>(irouter_[n] >> ((off & 4) ? 32 : 0)) : 0;
        }
        if (off >= 0xFFD0) {   // PIDR4..7, PIDR0..3, CIDR0..3: ArchRev 3
            static const uint8_t id[12] = {0x44, 0x00, 0x00, 0x00, 0x92, 0xB4, 0x3B, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
            return id[(off - 0xFFD0) / 4];
        }
        if (off >= 0xD00 && off < 0xE00) return 0;   // IGRPMODR: RAZ / WI with DS = 1
        if (off >= 0xF00) return 0;
    }
    auto bank_or = [&](uint32_t base, uint32_t bank_value, const uint32_t* arr) -> uint32_t {
        const uint32_t n = (off - base) / 4;
        if (n == 0) return bank_value;
        return n < words_ ? arr[n] : 0;
    };
    if (off < 0x80) {
        switch (off) {
        case 0x000: return ctlr_;
        case 0x004: return ((ncpu_ - 1) << 5) | (words_ - 1);   // TYPER
        case 0x008: return 0x0200143B;                         // IIDR
        default: return 0;
        }
    }
    if (off < 0x100) return bank_or(0x080, version_ == 3 ? 0xFFFFFFFFu : group_[0], group_);
    if (off < 0x200) return bank_or(off < 0x180 ? 0x100 : 0x180, b.enabled, enabled_);
    if (off < 0x300) {
        uint32_t sgis = 0;
        for (uint32_t k = 0; k < 16; ++k)
            if (b.sgi_src[k]) sgis |= 1u << k;
        const uint32_t n = ((off < 0x280 ? off - 0x200 : off - 0x280)) / 4;
        if (n == 0) return b.pending | sgis | (b.level & ~b.edge);
        return n < words_ ? (pending_[n] | (level_[n] & ~edge_[n])) : 0;
    }
    if (off < 0x400) return bank_or(off < 0x380 ? 0x300 : 0x380, b.active, active_);
    if (off < 0xC00) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 4; ++k) v |= static_cast<uint32_t>(dist_read8(cpu, off + k, sgi_frame)) << (8 * k);
        return v;
    }
    if (off < 0xD00) {   // ICFGR: 16 interrupts per register, bit 1 of each field = edge
        const uint32_t n = (off - 0xC00) / 4;
        if (n == 0) return 0xAAAAAAAAu;
        uint32_t edges;
        if (n == 1) edges = b.edge >> 16;
        else if (n / 2 < words_) edges = (edge_[n / 2] >> ((n & 1) * 16)) & 0xFFFF;
        else return 0;
        uint32_t v = 0;
        for (uint32_t k = 0; k < 16; ++k)
            if (edges & (1u << k)) v |= 2u << (2 * k);
        return v;
    }
    if (off >= 0xF10 && off < 0xF30) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 4; ++k) v |= static_cast<uint32_t>(dist_read8(cpu, off + k, sgi_frame)) << (8 * k);
        return v;
    }
    if (off >= 0xFD0 && off < 0x1000) {
        static const uint8_t id[12] = {0x04, 0x00, 0x00, 0x00, 0x90, 0xB4, 0x2B, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
        return id[(off - 0xFD0) / 4];
    }
    return 0;
}

void Gic::dist_write32(uint32_t cpu, uint32_t off, uint32_t v, bool sgi_frame) {
    if (banked_absent(off, sgi_frame)) return;
    Bank& b = banks_[cpu];
    if (version_ == 3 && !sgi_frame) {
        if (off == 0x000) {
            ctlr_ = v & 3;   // ARE and DS read as one
            return;
        }
        if (off == 0x040 || off == 0x048) {   // SETSPI_NSR / CLRSPI_NSR
            const uint32_t id = v & 0x3FF;
            if (id >= 32 && id < nirqs_) {
                if (off == 0x040) pending_[id / 32] |= 1u << (id % 32);
                else pending_[id / 32] &= ~(1u << (id % 32));
            }
            return;
        }
        if (off >= 0x6000 && off < 0x8000) {   // IROUTER<n>: Aff0..2 [23:0], IRM [31], Aff3 [39:32]
            const uint32_t n = (off - 0x6000) / 8;
            if (n < 32 || n >= nirqs_) return;
            uint64_t r = irouter_[n];
            if (off & 4) r = (r & 0xFFFFFFFFull) | (static_cast<uint64_t>(v) << 32);
            else r = (r & ~0xFFFFFFFFull) | v;
            irouter_[n] = r & 0xFF80FFFFFFull;
            route(n);
            return;
        }
        if (off >= 0xD00) return;   // IGRPMODR (DS = 1), SGIR, extended SPI ranges: none
    }
    if (off == 0x000) {
        ctlr_ = v & 3;
        return;
    }
    if (off < 0x80) return;
    const uint32_t n = (off & 0x7F) / 4;
    if (off < 0x100) {
        if (n < words_) group_[n] = v;
        return;
    }
    if (off < 0x180) {   // ISENABLER
        if (n == 0) b.enabled |= v;
        else if (n < words_) enabled_[n] |= v;
        return;
    }
    if (off < 0x200) {   // ICENABLER (GICv2: SGIs stay enabled)
        if (n == 0) b.enabled = (b.enabled & ~v) | (version_ == 3 ? 0u : 0xFFFFu);
        else if (n < words_) enabled_[n] &= ~v;
        return;
    }
    if (off < 0x280) {   // ISPENDR (GICv3: an SGI set pending comes from this core)
        if (n == 0) {
            b.pending |= v & 0xFFFF0000u;
            if (version_ == 3)
                for (uint32_t k = 0; k < 16; ++k)
                    if (v & (1u << k)) b.sgi_src[k] = static_cast<uint8_t>(b.sgi_src[k] | (1u << cpu));
        } else if (n < words_) {
            pending_[n] |= v;
        }
        return;
    }
    if (off < 0x300) {   // ICPENDR
        if (n == 0) {
            b.pending &= ~v;
            if (version_ == 3)
                for (uint32_t k = 0; k < 16; ++k)
                    if (v & (1u << k)) b.sgi_src[k] = 0;
        } else if (n < words_) {
            pending_[n] &= ~v;
        }
        return;
    }
    if (off < 0x380) {   // ISACTIVER
        if (n == 0) b.active |= v;
        else if (n < words_) active_[n] |= v;
        return;
    }
    if (off < 0x400) {   // ICACTIVER
        if (n == 0) b.active &= ~v;
        else if (n < words_) active_[n] &= ~v;
        return;
    }
    if (off < 0xC00) {
        for (uint32_t k = 0; k < 4; ++k) dist_write8(cpu, off + k, static_cast<uint8_t>(v >> (8 * k)), sgi_frame);
        return;
    }
    if (off < 0xD00) {
        const uint32_t r = (off - 0xC00) / 4;
        if (r == 0) return;
        uint32_t edges = 0;
        for (uint32_t k = 0; k < 16; ++k)
            if (v & (2u << (2 * k))) edges |= 1u << k;
        if (r == 1) b.edge = (b.edge & 0xFFFF) | (edges << 16);
        else if (r / 2 < words_) {
            const uint32_t sh = (r & 1) * 16;
            edge_[r / 2] = (edge_[r / 2] & ~(0xFFFFu << sh)) | (edges << sh);
        }
        return;
    }
    if (version_ == 3) return;   // IGRPMODR0 in the SGI frame: RAZ / WI with DS = 1
    if (off == 0xF00) {
        send_sgi(cpu, v);
        return;
    }
    if (off >= 0xF10 && off < 0xF30) {
        for (uint32_t k = 0; k < 4; ++k) dist_write8(cpu, off + k, static_cast<uint8_t>(v >> (8 * k)), sgi_frame);
        return;
    }
}

uint64_t Gic::read(Cpu* cpu, uint64_t offset, int size) {
    const uint32_t id = cpu ? cpu->id : 0;
    const auto off = static_cast<uint32_t>(offset & 0xFFFF);
    if (size == 1) return dist_read8(id, off);
    if (size == 2) return (dist_read32(id, off & ~3u) >> (8 * (off & 3))) & 0xFFFF;
    if ((off >= 0x400 && off < 0xC00) || (off >= 0xF10 && off < 0xF30)) return dist_read32(id, off);
    uint64_t v = dist_read32(id, off & ~3u);
    if (size == 8) v |= static_cast<uint64_t>(dist_read32(id, (off & ~3u) + 4)) << 32;
    return v;
}

void Gic::write(Cpu* cpu, uint64_t offset, int size, uint64_t value) {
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

// GICv3 redistributors: per core an RD_base frame (control, identification, power)
// and an SGI_base frame (the core's SGI / PPI registers) 64 KiB above it
uint64_t Gic::redist_read(uint64_t offset, int size) {
    const auto core = static_cast<uint32_t>(offset / REDIST_STRIDE);
    const auto off = static_cast<uint32_t>(offset % REDIST_STRIDE);
    if (core >= ncpu_) return 0;
    if (off >= 0x10000) {
        const uint32_t o = off - 0x10000;
        if (size == 1) return dist_read8(core, o, true);
        if (size == 2) return (dist_read32(core, o & ~3u, true) >> (8 * (o & 3))) & 0xFFFF;
        if (o >= 0x400 && o < 0x420) return dist_read32(core, o, true);
        uint64_t v = dist_read32(core, o & ~3u, true);
        if (size == 8) v |= static_cast<uint64_t>(dist_read32(core, (o & ~3u) + 4, true)) << 32;
        return v;
    }
    const Bank& b = banks_[core];
    auto reg = [&](uint32_t o) -> uint32_t {
        switch (o) {
        case 0x0000: return 0;                     // GICR_CTLR
        case 0x0004: return 0x0400043B;            // GICR_IIDR: Arm GIC-700
        case 0x0008: return (core << 8) | (core + 1 == ncpu_ ? 0x10u : 0u);   // GICR_TYPER: Processor_Number, Last
        case 0x000C: return affinity_of(core);     // GICR_TYPER[63:32]
        case 0x0014: return b.waker;               // GICR_WAKER
        case 0x0024: return b.pwrr;                // GICR_PWRR (powered up: RDPD clear)
        case 0xFFE8: return 0x3B;                  // GICR_PIDR2: ArchRev 3
        default: return 0;
        }
    };
    uint64_t v = reg(off & ~3u);
    if (size == 8) v |= static_cast<uint64_t>(reg((off & ~3u) + 4)) << 32;
    else v = (v >> (8 * (off & 3))) & (size >= 4 ? 0xFFFFFFFFull : (1ull << (8 * size)) - 1);
    return v;
}

void Gic::redist_write(uint64_t offset, int size, uint64_t value) {
    const auto core = static_cast<uint32_t>(offset / REDIST_STRIDE);
    const auto off = static_cast<uint32_t>(offset % REDIST_STRIDE);
    if (core >= ncpu_) return;
    if (off >= 0x10000) {
        const uint32_t o = off - 0x10000;
        if (size == 1 || (o >= 0x400 && o < 0x420)) {
            for (int k = 0; k < std::min(size, 4); ++k) dist_write8(core, o + static_cast<uint32_t>(k), static_cast<uint8_t>(value >> (8 * k)), true);
        } else {
            dist_write32(core, o & ~3u, static_cast<uint32_t>(value), true);
            if (size == 8) dist_write32(core, (o & ~3u) + 4, static_cast<uint32_t>(value >> 32), true);
        }
        update();
        return;
    }
    Bank& b = banks_[core];
    switch (off) {
    case 0x0014: b.waker = (value & 2) ? 6u : 0u; break;   // ChildrenAsleep follows ProcessorSleep at once
    case 0x0024: b.pwrr = static_cast<uint32_t>(value) & 0xEu; break;
    default: break;
    }
}

// GICv3 CPU interface (EL1 registers); every interrupt is Group 1
bool Gic::icc_read(Cpu& c, uint32_t key, uint64_t& v) {
    if (version_ != 3) return false;
    Bank& b = banks_[c.id];
    switch (key) {
    case sysreg_key(3, 0, 4, 6, 0): v = b.pmr; return true;                        // ICC_PMR_EL1
    case sysreg_key(3, 0, 12, 12, 0): v = acknowledge(c.id) & 0x3FF; return true;  // ICC_IAR1_EL1
    case sysreg_key(3, 0, 12, 8, 0): v = 1023; return true;                        // ICC_IAR0_EL1
    case sysreg_key(3, 0, 12, 12, 2): {                                            // ICC_HPPIR1_EL1
        uint8_t p;
        v = best_pending(c.id, p) & 0x3FF;
        return true;
    }
    case sysreg_key(3, 0, 12, 8, 2): v = 1023; return true;                        // ICC_HPPIR0_EL1
    case sysreg_key(3, 0, 12, 11, 3): {                                            // ICC_RPR_EL1
        uint32_t r = 0xFF;
        for (const Active& a : b.stack) r = std::min<uint32_t>(r, a.prio);
        v = r;
        return true;
    }
    case sysreg_key(3, 0, 12, 8, 3): v = b.bpr; return true;                       // ICC_BPR0_EL1
    case sysreg_key(3, 0, 12, 12, 3): v = b.abpr; return true;                     // ICC_BPR1_EL1
    case sysreg_key(3, 0, 12, 12, 4):                                              // ICC_CTLR_EL1: 8 priority bits, A3V
        v = (b.cbpr & 1) | (((b.ctlr >> 9) & 1) << 1) | (7u << 8) | (1u << 15);
        return true;
    case sysreg_key(3, 0, 12, 12, 5): v = 7; return true;                          // ICC_SRE_EL1: SRE, DFB, DIB
    case sysreg_key(3, 0, 12, 12, 6): v = b.ctlr & 1; return true;                 // ICC_IGRPEN0_EL1
    case sysreg_key(3, 0, 12, 12, 7): v = (b.ctlr >> 1) & 1; return true;          // ICC_IGRPEN1_EL1
    case sysreg_key(3, 0, 12, 8, 4): case sysreg_key(3, 0, 12, 8, 5): case sysreg_key(3, 0, 12, 8, 6):
    case sysreg_key(3, 0, 12, 8, 7): case sysreg_key(3, 0, 12, 9, 0): case sysreg_key(3, 0, 12, 9, 1):
    case sysreg_key(3, 0, 12, 9, 2): case sysreg_key(3, 0, 12, 9, 3):
        v = 0;   // ICC_AP0Rn / AP1Rn: active priorities are kept internally
        return true;
    default: return false;
    }
}

bool Gic::icc_write(Cpu& c, uint32_t key, uint64_t v) {
    if (version_ != 3) return false;
    Bank& b = banks_[c.id];
    const auto w = static_cast<uint32_t>(v);
    switch (key) {
    case sysreg_key(3, 0, 4, 6, 0): b.pmr = w & 0xFF; break;                       // ICC_PMR_EL1
    case sysreg_key(3, 0, 12, 12, 1): case sysreg_key(3, 0, 12, 8, 1):             // ICC_EOIR1 / EOIR0
        end_of_interrupt(c.id, w & 0xFFFFFF, true, !(b.ctlr & (1u << 9)));
        return true;
    case sysreg_key(3, 0, 12, 11, 1):                                              // ICC_DIR_EL1
        end_of_interrupt(c.id, w & 0xFFFFFF, false, true);
        return true;
    case sysreg_key(3, 0, 12, 11, 5): case sysreg_key(3, 0, 12, 11, 6): case sysreg_key(3, 0, 12, 11, 7):
        send_sgi_v3(c.id, v);                                                      // ICC_SGI1R / ASGI1R / SGI0R
        return true;
    case sysreg_key(3, 0, 12, 8, 3): b.bpr = w & 7; break;                         // ICC_BPR0_EL1
    case sysreg_key(3, 0, 12, 12, 3): b.abpr = std::max<uint32_t>(w & 7, 1); break;  // ICC_BPR1_EL1 (minimum 1)
    case sysreg_key(3, 0, 12, 12, 4):                                              // ICC_CTLR_EL1: CBPR, EOImode
        b.cbpr = w & 1;
        b.ctlr = (b.ctlr & ~(1u << 9)) | (((w >> 1) & 1) << 9);
        break;
    case sysreg_key(3, 0, 12, 12, 5): return true;                                 // ICC_SRE_EL1: fixed
    case sysreg_key(3, 0, 12, 12, 6): b.ctlr = (b.ctlr & ~1u) | (w & 1); break;    // ICC_IGRPEN0_EL1
    case sysreg_key(3, 0, 12, 12, 7): b.ctlr = (b.ctlr & ~2u) | ((w & 1) << 1); break;   // ICC_IGRPEN1_EL1
    case sysreg_key(3, 0, 12, 8, 4): case sysreg_key(3, 0, 12, 8, 5): case sysreg_key(3, 0, 12, 8, 6):
    case sysreg_key(3, 0, 12, 8, 7): case sysreg_key(3, 0, 12, 9, 0): case sysreg_key(3, 0, 12, 9, 1):
    case sysreg_key(3, 0, 12, 9, 2): case sysreg_key(3, 0, 12, 9, 3):
        return true;   // ICC_AP0Rn / AP1Rn
    default: return false;
    }
    update();
    return true;
}

// GICv2 CPU interface (memory mapped)
uint64_t Gic::cpu_read(Cpu* cpu, uint64_t offset, int size) {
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

void Gic::cpu_write(Cpu* cpu, uint64_t offset, int, uint64_t value) {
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
// NXP LPUART

namespace {
constexpr uint32_t LP_STAT_TDRE = 1u << 23, LP_STAT_TC = 1u << 22, LP_STAT_RDRF = 1u << 21;
constexpr uint32_t LP_CTRL_TIE = 1u << 23, LP_CTRL_TCIE = 1u << 22, LP_CTRL_RIE = 1u << 21;
constexpr uint32_t LP_FIFO_RXEMPT = 1u << 22, LP_FIFO_TXEMPT = 1u << 23;
} // namespace

Lpuart::Lpuart(Machine& m, uint32_t spi, const std::string& log_path, bool use_stdin)
    : m_(m), spi_(spi), con_(log_path, use_stdin) {}

uint32_t Lpuart::stat() const {
    // MSBF / RXINV / RWUID / BRK13 / LBKDE as written; the transmitter is always empty
    return (stat_ & 0x3E000000u) | LP_STAT_TDRE | LP_STAT_TC | (rx_.empty() ? 0u : LP_STAT_RDRF);
}

void Lpuart::update() {
    const uint32_t s = stat();
    const bool line = ((ctrl_ & LP_CTRL_TIE) && (s & LP_STAT_TDRE)) || ((ctrl_ & LP_CTRL_TCIE) && (s & LP_STAT_TC)) ||
                      ((ctrl_ & LP_CTRL_RIE) && (s & LP_STAT_RDRF));
    if (line != line_) {
        line_ = line;
        m_.set_spi(spi_, line);
    }
}

void Lpuart::poll() {
    if (!con_.input_ready() || rx_.size() >= depth()) return;
    uint8_t ch;
    while (rx_.size() < depth() && con_.pop(ch)) {
        rx_.push_back(ch);
        con_.count_in(1);
    }
    update();
}

uint64_t Lpuart::read(Cpu*, uint64_t offset, int size) {
    uint32_t v = 0;
    switch (offset & ~3ull) {
    case 0x00: v = 0x04040007; break;   // VERID
    case 0x04: v = 0x0505; break;       // PARAM: 32-word FIFOs
    case 0x08: v = global_; break;
    case 0x0C: v = pincfg_; break;
    case 0x10: v = baud_; break;
    case 0x14: poll(); v = stat(); break;
    case 0x18: v = ctrl_; break;
    case 0x1C:   // DATA: RXEMPT (bit 12) when nothing was received
        if (!rx_.empty()) {
            v = rx_.front();
            rx_.pop_front();
        } else {
            v = 1u << 12;
        }
        poll();
        update();
        break;
    case 0x20: v = match_; break;
    case 0x24: v = modir_; break;
    case 0x28:   // FIFO: enables as written, 32-word FIFO sizes, empty flags
        poll();
        v = (fifo_ & 0x3F88u) | 0x44u | LP_FIFO_TXEMPT | (rx_.empty() ? LP_FIFO_RXEMPT : 0u);
        break;
    case 0x2C:   // WATER: watermarks as written, RXCOUNT, TXCOUNT 0
        poll();
        v = (water_ & 0x00FF00FFu) | (static_cast<uint32_t>(std::min<size_t>(rx_.size(), 0x7F)) << 24);
        break;
    default: break;
    }
    return (v >> (8 * (offset & 3))) & size_mask(size);
}

void Lpuart::write(Cpu*, uint64_t offset, int, uint64_t value) {
    const auto v = static_cast<uint32_t>(value);
    switch (offset & ~3ull) {
    case 0x08: global_ = v & 2; break;
    case 0x0C: pincfg_ = v; break;
    case 0x10: baud_ = v; break;
    case 0x14: stat_ = v & 0x3E000000u; break;   // the flags are write-1-to-clear and never set here
    case 0x18: ctrl_ = v; break;
    case 0x1C:
        if (con_.emit(static_cast<uint8_t>(v))) poll();
        break;
    case 0x20: match_ = v; break;
    case 0x24: modir_ = v; break;
    case 0x28:
        if (v & (1u << 14)) rx_.clear();   // RXFLUSH
        fifo_ = v & 0x3F88u;               // RXFE, TXFE, RXUFE, TXOFE, RXIDEN
        poll();
        break;
    case 0x2C: water_ = v & 0x00FF00FFu; break;
    default: break;
    }
    update();
}

// ===========================================================================
// i.MX95 SCMI channel (System Manager stand-in)

namespace {
constexpr uint32_t SMT_STATUS = 0x04, SMT_FLAGS = 0x10, SMT_LENGTH = 0x14, SMT_HEADER = 0x18, SMT_PAYLOAD = 0x1C;
constexpr uint32_t MU_GCR = 0x114;
constexpr int32_t SCMI_SUCCESS = 0, SCMI_NOT_SUPPORTED = -1;
} // namespace

ImxScmi::ImxScmi(Machine& m) : m_(m) { set_smt32(SMT_STATUS, 1); }   // channel free

uint32_t ImxScmi::smt32(uint32_t off) const {
    uint32_t v = 0;
    if (off + 4 <= SMT_SIZE) std::memcpy(&v, smt_ + off, 4);
    return v;
}

void ImxScmi::set_smt32(uint32_t off, uint32_t v) {
    if (off + 4 <= SMT_SIZE) std::memcpy(smt_ + off, &v, 4);
}

uint64_t ImxScmi::read(Cpu*, uint64_t offset, int size) {
    uint64_t v = 0;
    const auto n = static_cast<size_t>(std::min(size, 8));
    if (offset >= SMT && offset + n <= SMT + SMT_SIZE) std::memcpy(&v, smt_ + (offset - SMT), n);
    else if (offset + n <= sizeof(mu_) && (offset & ~3ull) != MU_GCR) std::memcpy(&v, mu_ + offset, n);
    return v;   // GCR: requests are served at once, so no doorbell is ever pending
}

void ImxScmi::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const auto n = static_cast<size_t>(std::min(size, 8));
    if (offset >= SMT && offset + n <= SMT + SMT_SIZE) {
        std::memcpy(smt_ + (offset - SMT), &value, n);
        return;
    }
    if ((offset & ~3ull) == MU_GCR) {
        const auto gcr = static_cast<uint32_t>(value);
        for (uint32_t k = 0; k < 4; ++k)
            if (gcr & (1u << k)) doorbell(k);
        return;
    }
    if (offset + n <= sizeof(mu_)) std::memcpy(mu_ + offset, &value, n);
}

// Answers the request in the shared memory: same header, status, return values
void ImxScmi::doorbell(uint32_t channel) {
    ++messages_;
    const uint32_t hdr = smt32(SMT_HEADER), len = smt32(SMT_LENGTH);
    const uint32_t msg = hdr & 0xFF, type = (hdr >> 8) & 3, proto = (hdr >> 10) & 0xFF;
    auto arg = [&](uint32_t k) { return 4 + 4 * k < len ? smt32(SMT_PAYLOAD + 4 * k) : 0u; };
    int32_t status = SCMI_SUCCESS;
    std::vector<uint32_t> out;
    auto put_name = [&out](const char* s) {   // 16-byte name
        char b[16] = {};
        std::strncpy(b, s, sizeof(b) - 1);
        for (int k = 0; k < 4; ++k) {
            uint32_t w;
            std::memcpy(&w, b + 4 * k, 4);
            out.push_back(w);
        }
    };
    if (type != 0) {
        status = SCMI_NOT_SUPPORTED;
    } else if (msg == 0) {   // PROTOCOL_VERSION
        out.push_back(proto == 0x10 ? 0x20001u : 0x30000u);
    } else if (msg == 2) {   // PROTOCOL_MESSAGE_ATTRIBUTES
        out.push_back(0);
    } else if (proto == 0x10) {   // base
        switch (msg) {
        case 1: out.push_back((1u << 8) | 8u); break;   // 1 agent, 8 protocols
        case 3: put_name("NXP"); break;
        case 4: put_name("i.MX95"); break;
        case 5: out.push_back(1); break;
        case 6:   // DISCOVER_LIST_PROTOCOLS
            out.push_back(5);
            out.push_back(0x14131211u);   // power, system, performance, clock
            out.push_back(0x00000019u);   // pin control
            break;
        default: out.assign(4, 0); break;
        }
    } else if (proto == 0x14) {   // clock
        switch (msg) {
        case 1: out.push_back(256); break;                         // PROTOCOL_ATTRIBUTES: clocks
        case 3: out.push_back(1u << 31); put_name("clk"); break;   // CLOCK_ATTRIBUTES: enabled
        case 5:   // CLOCK_RATE_SET: flags, id, rate
            clock_rate_[arg(1)] = arg(2) | (static_cast<uint64_t>(arg(3)) << 32);
            break;
        case 6: {   // CLOCK_RATE_GET
            const auto it = clock_rate_.find(arg(0));
            const uint64_t r = it != clock_rate_.end() ? it->second : 24000000ull;
            out.push_back(static_cast<uint32_t>(r));
            out.push_back(static_cast<uint32_t>(r >> 32));
            break;
        }
        default: out.assign(4, 0); break;
        }
    } else if (proto == 0x11 && msg == 5) {   // POWER_STATE_GET: on
        out.push_back(0);
    } else {   // power / pin control / i.MX specific: done
        out.assign(4, 0);
    }
    set_smt32(SMT_LENGTH, 8 + 4 * static_cast<uint32_t>(out.size()));
    set_smt32(SMT_HEADER, hdr);
    set_smt32(SMT_PAYLOAD, static_cast<uint32_t>(status));
    for (size_t k = 0; k < out.size(); ++k) set_smt32(SMT_PAYLOAD + 4 + 4 * static_cast<uint32_t>(k), out[k]);
    set_smt32(SMT_STATUS, 1);   // free, no error
    if (m_.verbose() >= 2)
        std::fprintf(stderr, "[a64] SCMI ch%u: protocol 0x%02x message 0x%02x (%u bytes) -> %d\n", channel, proto, msg, len,
                     status);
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

// T2080 devices: MPIC, DUART, IFC with its NAND flash, the board CPLD and the CCSR register file.

#include "p64_devices.hpp"
#include "p64_cpu.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstring>

namespace rtos_sim::p64 {

namespace {

__extension__ typedef unsigned __int128 u128;

inline uint64_t mul_div(uint64_t a, uint64_t b, uint64_t c) { return static_cast<uint64_t>(static_cast<u128>(a) * b / c); }
inline uint64_t mul_div_ceil(uint64_t a, uint64_t b, uint64_t c) {
    const u128 r = (static_cast<u128>(a) * b + c - 1) / c;
    return r > UINT64_MAX ? UINT64_MAX : static_cast<uint64_t>(r);
}

constexpr uint32_t VPR_MSK = 0x80000000, VPR_A = 0x40000000, GTB_CI = 0x80000000;

} // namespace

// ===========================================================================
// MPIC

Mpic::Mpic(Machine& m) : m_(m) {
    reset();
    tfrr_[0] = tfrr_[1] = static_cast<uint32_t>(timer_hz(0));
}

void Mpic::reset() {
    for (auto& s : src_) {
        s.vpr = VPR_MSK;
        s.dr = 1;
        s.edge = false;
    }
    for (auto& t : timer_) t = Timer{};
    ctpr_.fill(0xF);
    ipi_pending_.fill(0);
    for (auto& v : in_service_) v.clear();
    svr_ = 0xFFFF;
    update();
}

unsigned Mpic::cpu_of(const Cpu* c) const { return c ? (c->id * 2) % NUM_CPUS : 0; }

bool Mpic::pending(unsigned s, unsigned cpu) const {
    const Source& x = src_[s];
    if (x.vpr & VPR_MSK) return false;
    if (s >= SRC_IPI) {
        if (!((ipi_pending_[cpu] >> (s - SRC_IPI)) & 1)) return false;
    } else {
        if (!(x.level || x.edge)) return false;
        if (!(x.dr & (1u << cpu))) return false;
    }
    const auto& is = in_service_[cpu];
    return std::find(is.begin(), is.end(), static_cast<uint16_t>(s)) == is.end();
}

int Mpic::best(unsigned cpu) const {
    int threshold = static_cast<int>(ctpr_[cpu] & 0xF);
    for (uint16_t s : in_service_[cpu]) threshold = std::max(threshold, priority(s));
    int found = -1, bp = threshold;
    for (unsigned s = 0; s < ALL; ++s) {
        const Source& x = src_[s];
        if (s < SRC_IPI && !(x.level || x.edge)) continue;
        if (priority(s) <= bp || !pending(s, cpu)) continue;
        found = static_cast<int>(s);
        bp = priority(s);
    }
    return found;
}

void Mpic::update() {
    for (uint32_t k = 0; k < m_.num_cpus(); ++k) {
        const unsigned cpu = (k * 2) % NUM_CPUS;
        const bool out = best(cpu) >= 0;
        if (out != out_[cpu]) {
            out_[cpu] = out;
            m_.set_core_int(k, out);
        }
    }
}

void Mpic::set_source(unsigned s, bool level) {
    if (s >= NUM_SOURCES || src_[s].level == level) return;
    src_[s].level = level;
    update();
}

uint32_t Mpic::iack(unsigned cpu) {
    const int s = best(cpu);
    if (s < 0) return svr_ & 0xFFFF;
    ++acks_;
    in_service_[cpu].push_back(static_cast<uint16_t>(s));
    if (s >= static_cast<int>(SRC_IPI)) ipi_pending_[cpu] &= static_cast<uint8_t>(~(1u << (s - SRC_IPI)));
    else src_[s].edge = false;
    update();
    return src_[s].vpr & 0xFFFF;
}

void Mpic::eoi(unsigned cpu) {
    auto& is = in_service_[cpu];
    if (is.empty()) return;
    auto top = is.begin();
    for (auto it = is.begin(); it != is.end(); ++it)
        if (priority(*it) >= priority(*top)) top = it;
    is.erase(top);
    update();
}

uint64_t Mpic::timer_hz(unsigned group) const {
    return m_.platform_hz() / (8u << ((tcr_[group] >> 8) & 3));
}
uint64_t Mpic::ticks_at(unsigned group, uint64_t cycle) const { return mul_div(cycle, timer_hz(group), m_.config().cpu_hz); }
uint64_t Mpic::cycle_of_tick(unsigned group, uint64_t tick) const {
    return mul_div_ceil(tick, m_.config().cpu_hz, timer_hz(group));
}

uint32_t Mpic::timer_count(unsigned t, uint64_t now) const {
    const Timer& x = timer_[t];
    const uint64_t p = timer_period(t);
    if (!x.running || p == 0) return static_cast<uint32_t>(p);
    const uint64_t elapsed = ticks_at(t / 4, now) - x.start;
    const uint64_t count = p - (elapsed % p);
    const uint32_t tog = ((elapsed / p) & 1) ? 0x80000000u : 0;
    return static_cast<uint32_t>(count) | tog;
}

uint64_t Mpic::next_event() const {
    uint64_t t = UINT64_MAX;
    for (unsigned k = 0; k < NUM_TIMERS; ++k) {
        const Timer& x = timer_[k];
        const uint64_t p = timer_period(k);
        if (!x.running || p == 0 || (src_[SRC_TIMER + k].vpr & VPR_MSK)) continue;
        t = std::min(t, cycle_of_tick(k / 4, x.start + (x.fired + 1) * p));
    }
    return t;
}

void Mpic::advance(uint64_t now) {
    bool changed = false;
    for (unsigned k = 0; k < NUM_TIMERS; ++k) {
        Timer& x = timer_[k];
        const uint64_t p = timer_period(k);
        if (!x.running || p == 0) continue;
        const uint64_t n = (ticks_at(k / 4, now) - x.start) / p;
        if (n > x.fired) {
            x.fired = n;
            src_[SRC_TIMER + k].edge = true;
            changed = true;
        }
    }
    if (changed) update();
}

uint64_t Mpic::percpu_read(unsigned cpu, uint32_t off) {
    switch (off) {
    case 0x80: return ctpr_[cpu];
    case 0x90: return cpu;
    case 0xA0: return iack(cpu);
    default: return 0;
    }
}

void Mpic::percpu_write(unsigned cpu, uint32_t off, uint32_t v) {
    switch (off) {
    case 0x40: case 0x50: case 0x60: case 0x70: {
        const unsigned n = (off - 0x40) >> 4;
        for (unsigned b = 0; b < NUM_CPUS; ++b)
            if (v & (1u << b)) ipi_pending_[b] |= static_cast<uint8_t>(1u << n);
        update();
        return;
    }
    case 0x80:
        ctpr_[cpu] = v & 0xF;
        update();
        return;
    case 0xB0:
        eoi(cpu);
        return;
    default:
        return;
    }
}

uint64_t Mpic::read(Cpu* cpu, uint64_t offset, int) {
    const uint32_t off = static_cast<uint32_t>(offset) & ~3u;
    if (off >= 0x40 && off <= 0xB0) return percpu_read(cpu_of(cpu), off);
    if (off >= 0x20000 && off < 0x20000 + NUM_CPUS * 0x1000) return percpu_read((off - 0x20000) >> 12, off & 0xFFF);
    if (off >= 0x10000 && off < 0x10000 + NUM_SOURCES * 0x20) {
        const unsigned s = (off - 0x10000) >> 5;
        if ((off & 0x1F) == 0x10) return src_[s].dr;
        if ((off & 0x1F) != 0) return 0;
        bool active = src_[s].level || src_[s].edge;
        for (const auto& is : in_service_) active |= std::find(is.begin(), is.end(), s) != is.end();
        return src_[s].vpr | (active ? VPR_A : 0);
    }
    for (unsigned g = 0; g < 2; ++g) {
        const uint32_t base = g ? 0x2100 : 0x1100;
        if (off == base - 0x10) return tfrr_[g];
        if (off == base + 0x200) return tcr_[g];
        if (off >= base && off < base + 0x100) {
            const unsigned t = g * 4 + ((off - base) >> 6);
            switch (off & 0x30) {
            case 0x00: return timer_count(t, m_.now());
            case 0x10: return timer_[t].base;
            case 0x20: return src_[SRC_TIMER + t].vpr;
            default: return src_[SRC_TIMER + t].dr;
            }
        }
    }
    if (off >= 0x10A0 && off <= 0x10D0) return src_[SRC_IPI + ((off - 0x10A0) >> 4)].vpr;
    switch (off) {
    case 0x0000: return 0x00400404;   // BRR1: MPIC 4.4
    case 0x1000: return (static_cast<uint32_t>(NUM_SOURCES - 1) << 16) | ((NUM_CPUS - 1) << 8) | 2;   // FRR
    case 0x1020: return gcr_;
    case 0x1080: return 0;
    case 0x1090: return pir_;
    case 0x10E0: return svr_;
    default: break;
    }
    auto it = misc_.find(off);
    return it == misc_.end() ? 0 : it->second;
}

void Mpic::write(Cpu* cpu, uint64_t offset, int, uint64_t value) {
    const uint32_t off = static_cast<uint32_t>(offset) & ~3u;
    const uint32_t v = static_cast<uint32_t>(value);
    if (off >= 0x40 && off <= 0xB0) {
        percpu_write(cpu_of(cpu), off, v);
        return;
    }
    if (off >= 0x20000 && off < 0x20000 + NUM_CPUS * 0x1000) {
        percpu_write((off - 0x20000) >> 12, off & 0xFFF, v);
        return;
    }
    if (off >= 0x10000 && off < 0x10000 + NUM_SOURCES * 0x20) {
        const unsigned s = (off - 0x10000) >> 5;
        if ((off & 0x1F) == 0x10) src_[s].dr = v;
        else if ((off & 0x1F) == 0) src_[s].vpr = v & ~VPR_A;
        update();
        return;
    }
    for (unsigned g = 0; g < 2; ++g) {
        const uint32_t base = g ? 0x2100 : 0x1100;
        if (off == base - 0x10) {
            tfrr_[g] = v;
            return;
        }
        if (off == base + 0x200) {
            tcr_[g] = v;
            return;
        }
        if (off >= base && off < base + 0x100) {
            const unsigned t = g * 4 + ((off - base) >> 6);
            switch (off & 0x30) {
            case 0x10: {
                Timer& x = timer_[t];
                x.base = v;
                if (v & GTB_CI) {
                    x.running = false;
                } else {
                    x.running = true;
                    x.start = ticks_at(g, m_.now());
                    x.fired = 0;
                }
                m_.kick();
                break;
            }
            case 0x20: src_[SRC_TIMER + t].vpr = v & ~VPR_A; update(); m_.kick(); break;
            case 0x30: src_[SRC_TIMER + t].dr = v; update(); break;
            default: break;
            }
            return;
        }
    }
    if (off >= 0x10A0 && off <= 0x10D0) {
        src_[SRC_IPI + ((off - 0x10A0) >> 4)].vpr = v & ~VPR_A;
        update();
        return;
    }
    switch (off) {
    case 0x1020:
        if (v & 0x80000000) reset();
        gcr_ = v & ~0x80000000u;
        return;
    case 0x1090: pir_ = v; return;
    case 0x10E0: svr_ = v; return;
    default: misc_[off] = v; return;
    }
}

void Mpic::dump(std::FILE* out) const {
    std::fprintf(out, "MPIC: gcr=%08x svr=%04x acks=%" PRIu64 "\n", gcr_, svr_, acks_);
    for (uint32_t k = 0; k < m_.num_cpus(); ++k) {
        const unsigned cpu = (k * 2) % NUM_CPUS;
        std::fprintf(out, "  cpu%u: ctpr=%u out=%d ipi=%x in-service:", cpu, ctpr_[cpu], out_[cpu], ipi_pending_[cpu]);
        for (uint16_t s : in_service_[cpu]) std::fprintf(out, " %u", s);
        std::fprintf(out, "\n");
    }
    for (unsigned s = 0; s < ALL; ++s) {
        const Source& x = src_[s];
        if ((x.vpr & VPR_MSK) && !x.level && !x.edge) continue;
        std::fprintf(out, "  src %u: vpr=%08x dr=%08x level=%d edge=%d\n", s, x.vpr, x.dr, x.level, x.edge);
    }
}

// ===========================================================================
// DUART

void UartChannel::update() {
    uint8_t iir = 1;
    if ((ier_ & 0x04) && (lsr_ & 0x1E)) iir = 0x06;
    else if ((ier_ & 0x01) && !rx_.empty()) iir = 0x04;
    else if ((ier_ & 0x02) && thr_ipending_) iir = 0x02;
    else if ((ier_ & 0x08) && (msr_ & 0x0F)) iir = 0x00;
    iir_ = iir;
}

void UartChannel::poll() {
    if (!con_ || !con_->input_ready() || rx_.size() >= 16) return;
    uint8_t ch;
    while (rx_.size() < 16 && con_->pop(ch)) {
        rx_.push_back(ch);
        con_->count_in(1);
    }
    update();
}

uint8_t UartChannel::read(int reg) {
    const bool dlab = lcr_ & 0x80;
    uint8_t v = 0;
    switch (reg) {
    case 0:
        if (dlab) {
            v = static_cast<uint8_t>(divisor_);
            break;
        }
        if (!rx_.empty()) {
            v = rx_.front();
            rx_.pop_front();
        }
        if (rx_.empty()) poll();
        update();
        break;
    case 1: v = dlab ? static_cast<uint8_t>(divisor_ >> 8) : ier_; break;
    case 2:
        if (lcr_ == 0xBF) {
            v = afr_;
            break;
        }
        v = static_cast<uint8_t>(iir_ | ((fcr_ & 1) ? 0xC0 : 0));
        if ((iir_ & 0x0F) == 0x02) {   // reading IIR clears the THRE interrupt
            thr_ipending_ = false;
            update();
        }
        break;
    case 3: v = lcr_; break;
    case 4: v = mcr_; break;
    case 5:
        if (rx_.empty()) poll();
        v = static_cast<uint8_t>((lsr_ & ~0x01) | (rx_.empty() ? 0 : 0x01));
        lsr_ &= ~0x1E;
        update();
        break;
    case 6:
        v = (mcr_ & 0x10) ? static_cast<uint8_t>(((mcr_ & 0x0C) << 4) | ((mcr_ & 0x01) << 5) | ((mcr_ & 0x02) << 3)) : 0xB0;
        break;
    case 7: v = scr_; break;
    case 0x10: v = dsr_; break;
    default: break;
    }
    return v;
}

void UartChannel::write(int reg, uint8_t v) {
    const bool dlab = lcr_ & 0x80;
    switch (reg) {
    case 0:
        if (dlab) {
            divisor_ = static_cast<uint16_t>((divisor_ & 0xFF00) | v);
            break;
        }
        if (mcr_ & 0x10) {
            if (rx_.size() < 16) rx_.push_back(v);
        } else {
            ++bytes_out_;
            if (con_ && con_->emit(v)) m_.kick();
        }
        thr_ipending_ = true;   // transmission completes at once
        lsr_ |= 0x60;
        update();
        break;
    case 1:
        if (dlab) {
            divisor_ = static_cast<uint16_t>((divisor_ & 0x00FF) | (v << 8));
            break;
        }
        if ((v & 0x02) && !(ier_ & 0x02)) thr_ipending_ = true;
        ier_ = v & 0x0F;
        update();
        break;
    case 2:
        if (lcr_ == 0xBF) {
            afr_ = v;
            break;
        }
        fcr_ = v;
        if (v & 0x02) rx_.clear();
        update();
        break;
    case 3: lcr_ = v; break;
    case 4: mcr_ = v; break;
    case 7: scr_ = v; break;
    default: break;
    }
}

Duart::Duart(Machine& m, unsigned mpic_src, core::SerialConsole* con0) : m_(m), src_(mpic_src), ch_{{m, con0}, {m, nullptr}} {}

uint64_t Duart::read(Cpu*, uint64_t offset, int) {
    const uint32_t off = static_cast<uint32_t>(offset);
    uint8_t v = 0;
    if (off >= 0x500 && off < 0x520) v = ch_[0].read(static_cast<int>(off - 0x500));
    else if (off >= 0x600 && off < 0x620) v = ch_[1].read(static_cast<int>(off - 0x600));
    update_irq();
    return v;
}

void Duart::write(Cpu*, uint64_t offset, int, uint64_t value) {
    const uint32_t off = static_cast<uint32_t>(offset);
    if (off >= 0x500 && off < 0x520) ch_[0].write(static_cast<int>(off - 0x500), static_cast<uint8_t>(value));
    else if (off >= 0x600 && off < 0x620) ch_[1].write(static_cast<int>(off - 0x600), static_cast<uint8_t>(value));
    update_irq();
}

void Duart::poll() {
    ch_[0].poll();
    update_irq();
}

void Duart::update_irq() {
    const bool line = ch_[0].irq() || ch_[1].irq();
    if (line == line_) return;
    line_ = line;
    m_.mpic().set_source(src_, line);
}

// ===========================================================================
// IFC and the NAND flash

namespace {

// IFC register offsets (from the IFC base, CCSR + 0x124000)
constexpr uint32_t IFC_REV = 0x0000;
constexpr uint32_t cspr_ext(unsigned cs) { return 0x000C + 12 * cs; }
constexpr uint32_t cspr(unsigned cs) { return 0x0010 + 12 * cs; }
constexpr uint32_t amask(unsigned cs) { return 0x00A0 + 12 * cs; }
constexpr uint32_t csor(unsigned cs) { return 0x0130 + 12 * cs; }
constexpr uint32_t NCFGR = 0x1000, NAND_FCR0 = 0x1014, NAND_FCR1 = 0x1018;
constexpr uint32_t nand_row(unsigned n) { return 0x103C + 0x10 * n; }
constexpr uint32_t nand_col(unsigned n) { return 0x1044 + 0x10 * n; }
constexpr uint32_t NAND_FBCR = 0x1108, NAND_FIR0 = 0x1110, NAND_CSEL = 0x115C, NANDSEQ_STRT = 0x1164,
                   NAND_EVTER_STAT = 0x116C, PGRDCMPL_EVT_STAT = 0x1174, NAND_EVTER_EN = 0x1180,
                   NAND_EVTER_INTR_EN = 0x118C, NAND_FSR = 0x11E0;
constexpr uint32_t NCFGR_SRAM_INIT = 0x20000000, SEQ_START = 0x80000000;
constexpr uint32_t EV_OPC = 0x80000000, EV_FTOER = 0x08000000, EV_WPER = 0x04000000;
constexpr uint32_t CSPR_V = 0x1, CSPR_MSEL = 0x6, CSPR_MSEL_NAND = 0x2, CSPR_WP = 0x40;
constexpr uint32_t COL_MS = 0x80000000;   // column in the spare area
constexpr unsigned MPIC_SRC_IFC = 25;

// FIR opcodes
enum : uint8_t {
    OP_NOP = 0x00, OP_CA0 = 0x01, OP_CA3 = 0x04, OP_RA0 = 0x05, OP_RA3 = 0x08, OP_CMD0 = 0x09, OP_CMD7 = 0x10,
    OP_CW0 = 0x11, OP_CW7 = 0x18, OP_WBCD = 0x19, OP_RBCD = 0x1A, OP_BTRD = 0x1B, OP_RDSTAT = 0x1C, OP_NWAIT = 0x1D,
    OP_WFR = 0x1E, OP_SBRD = 0x1F, OP_UA = 0x20, OP_RB = 0x21,
};

constexpr uint8_t NAND_ID[] = {0x2C, 0xDC, 0x90, 0x95, 0x56};   // Micron, 4 Gbit x8 (MT29F4G08ABADA)

uint16_t onfi_crc(const uint8_t* p, size_t n) {
    uint16_t crc = 0x4F4E;
    for (size_t i = 0; i < n; ++i) {
        crc = static_cast<uint16_t>(crc ^ (p[i] << 8));
        for (int b = 0; b < 8; ++b) crc = static_cast<uint16_t>((crc & 0x8000) ? (crc << 1) ^ 0x8005 : crc << 1);
    }
    return crc;
}

} // namespace

Ifc::Ifc(Machine& m) : m_(m), regs_(0x2000 / 4, 0), sram_(SRAM_SIZE, 0), page_reg_(PAGE_FULL, 0xFF) {
    reg(IFC_REV) = 0x01040000;
    // chip selects as U-Boot leaves them: NOR flash on CS0, NAND on CS1, CPLD on CS3
    reg(cspr_ext(0)) = 0xF;
    reg(cspr(0)) = 0xE8000101;
    reg(amask(0)) = 0xF8000000;
    reg(cspr_ext(1)) = 0xF;
    reg(cspr(1)) = 0xFF800083;
    reg(amask(1)) = 0xFFFF0000;
    reg(csor(1)) = 0x88080100;   // ECC encode / decode, 3 row address bytes, 2 KiB pages, 64 pages per block
    reg(cspr_ext(3)) = 0xF;
    reg(cspr(3)) = 0xFFDF0085;
    reg(amask(3)) = 0xFFFF0000;

    // ONFI parameter page (little-endian fields)
    auto put = [&](unsigned at, uint32_t v, unsigned n) {
        for (unsigned k = 0; k < n; ++k) param_[at + k] = static_cast<uint8_t>(v >> (8 * k));
    };
    auto text = [&](unsigned at, const char* str, unsigned n) {
        for (unsigned k = 0; k < n; ++k) param_[at + k] = static_cast<uint8_t>(*str ? *str++ : ' ');
    };
    text(0, "ONFI", 4);
    put(4, 0x0002, 2);    // ONFI 1.0
    put(8, 0x003B, 2);    // optional commands: page cache program, cache read, get / set features, read status enhanced, change read column
    text(32, "MICRON", 12);
    text(44, "MT29F4G08ABADAWP", 20);
    param_[64] = NAND_ID[0];
    put(80, PAGE, 4);
    put(84, SPARE, 2);
    put(86, 512, 4);      // partial page
    put(90, 16, 2);
    put(92, PAGES_PER_BLOCK, 4);
    put(96, BLOCKS, 4);
    param_[100] = 1;      // LUNs
    param_[101] = 0x23;   // 3 row, 2 column address cycles
    param_[102] = 1;      // bits per cell
    put(103, 80, 2);      // bad blocks per LUN at most
    put(105, 0x0501, 2);  // block endurance 1 * 10^5
    param_[107] = 1;      // guaranteed valid blocks at the start
    param_[110] = 4;      // programs per page
    param_[112] = 4;      // ECC bits
    param_[128] = 10;     // I/O pin capacitance
    put(129, 0x003F, 2);  // timing modes 0-5
    put(133, 600, 2);     // tPROG max (us)
    put(135, 3000, 2);    // tBERS max (us)
    put(137, 25, 2);      // tR max (us)
    put(139, 70, 2);      // tCCS min (ns)
    put(254, onfi_crc(param_.data(), 254), 2);
}

uint64_t Ifc::read(Cpu*, uint64_t offset, int size) {
    const uint32_t off = static_cast<uint32_t>(offset);
    if (off >= 0x2000) {
        m_.note_unknown("ifc", Machine::CCSR_BASE + Machine::IFC_OFF + off, size, false, 0);
        return 0;
    }
    const uint32_t w = reg(off);
    const unsigned shift = 8 * (4 - (off & 3) - static_cast<unsigned>(size));
    if (size >= 4) return w;
    return (w >> shift) & ((1u << (8 * size)) - 1);
}

void Ifc::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const uint32_t off = static_cast<uint32_t>(offset);
    if (off >= 0x2000) {
        m_.note_unknown("ifc", Machine::CCSR_BASE + Machine::IFC_OFF + off, size, true, value);
        return;
    }
    uint32_t v = static_cast<uint32_t>(value);
    if (size < 4) {   // merge a byte / halfword into its word
        const unsigned shift = 8 * (4 - (off & 3) - static_cast<unsigned>(size));
        const uint32_t mask = ((1u << (8 * size)) - 1) << shift;
        v = (reg(off) & ~mask) | ((v << shift) & mask);
    }
    switch (off & ~3u) {
    case NCFGR:
        if (v & NCFGR_SRAM_INIT) std::fill(sram_.begin(), sram_.end(), uint8_t{0});
        reg(NCFGR) = v & ~NCFGR_SRAM_INIT;   // initialisation done at once
        return;
    case NANDSEQ_STRT:
        reg(NANDSEQ_STRT) = 0;
        if (v & SEQ_START) run_sequence();
        return;
    case NAND_EVTER_STAT:
    case PGRDCMPL_EVT_STAT:
        reg(off) &= ~v;   // write 1 to clear
        update_irq();
        return;
    case NAND_EVTER_INTR_EN:
        reg(off) = v;
        update_irq();
        return;
    case NAND_FSR:
        return;   // read-only
    default:
        break;
    }
    if ((off & ~3u) == cspr(NAND_CS) && ((v ^ reg(off)) & 0xFFFF0000) && m_.verbose() >= 1)
        std::fprintf(stderr, "[p64] ifc: CSPR1 moved to 0x%08x; the NAND window stays at 0x%" PRIx64 "\n", v,
                     Machine::NAND_WINDOW_PA);
    reg(off) = v;
}

uint64_t Ifc::Window::read(Cpu*, uint64_t offset, int size) {
    uint64_t v = 0;
    for (int k = 0; k < size; ++k) v = (v << 8) | ifc_.sram_[(offset + static_cast<uint64_t>(k)) & (SRAM_SIZE - 1)];
    return v;
}

void Ifc::Window::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    for (int k = 0; k < size; ++k)
        ifc_.sram_[(offset + static_cast<uint64_t>(k)) & (SRAM_SIZE - 1)] = static_cast<uint8_t>(value >> (8 * (size - 1 - k)));
}

void Ifc::run_sequence() {
    ++sequences_;
    const unsigned cs = (reg(NAND_CSEL) >> 26) & 7;
    const uint32_t cs_cfg = reg(cspr(cs));
    const bool chip = cs == NAND_CS && (cs_cfg & CSPR_V) && (cs_cfg & CSPR_MSEL) == CSPR_MSEL_NAND;
    const bool wp = (cs_cfg & CSPR_WP) != 0;
    uint32_t events = EV_OPC;
    // the SRAM buffer is chosen by the row and placed by the column of the last RA / CA instruction
    uint32_t row = reg(nand_row(0)), col = reg(nand_col(0));
    auto buffer_at = [&]() {
        return (row & BUF_MASK) * BUF_STRIDE + (col & 0xFFFF) + ((col & COL_MS) ? PAGE : 0);
    };
    auto byte_count = [&](uint32_t at) {
        const uint32_t n = reg(NAND_FBCR) & 0x1FFF;
        const uint32_t in_buf = at % BUF_STRIDE;
        return n ? n : (in_buf < PAGE_FULL ? PAGE_FULL - in_buf : 0);   // 0: the rest of page + spare
    };
    for (unsigned i = 0; i < 15; ++i) {
        const uint32_t fir = reg(NAND_FIR0 + 4 * (i / 5));
        const uint8_t op = static_cast<uint8_t>((fir >> (26 - 6 * (i % 5))) & 0x3F);
        if (op == OP_NOP) break;
        if (!chip) {   // nothing on this chip select answers
            events |= EV_FTOER;
            break;
        }
        if (op >= OP_CA0 && op <= OP_CA3) {
            col = reg(nand_col(op - OP_CA0));
            col_ = (col & 0xFFFF) + ((col & COL_MS) ? PAGE : 0);
            if (mode_ == Mode::Program) pos_ = col_;
        } else if (op >= OP_RA0 && op <= OP_RA3) {
            row = reg(nand_row(op - OP_RA0));
            row_ = row;
        } else if (op >= OP_CMD0 && op <= OP_CW7) {
            const unsigned n = (op >= OP_CW0 ? op - OP_CW0 : op - OP_CMD0);
            const uint32_t fcr = reg(n < 4 ? NAND_FCR0 : NAND_FCR1);
            command(static_cast<uint8_t>(fcr >> (24 - 8 * (n & 3))), wp, events);
        } else if (op == OP_UA) {
            addr_byte_ = static_cast<uint8_t>(reg(nand_row(3)));
        } else if (op == OP_RBCD || op == OP_BTRD || op == OP_RB) {
            const uint32_t at = buffer_at();
            const uint32_t n = byte_count(at);
            for (uint32_t k = 0; k < n; ++k) sram_[(at + k) & (SRAM_SIZE - 1)] = data_out(wp);
        } else if (op == OP_WBCD) {
            const uint32_t at = buffer_at();
            const uint32_t n = byte_count(at);
            for (uint32_t k = 0; k < n; ++k) data_in(sram_[(at + k) & (SRAM_SIZE - 1)]);
        } else if (op == OP_RDSTAT) {
            reg(NAND_FSR) = static_cast<uint32_t>(status(wp)) << 24;
        } else if (op == OP_NWAIT || op == OP_WFR || op == OP_SBRD) {
            // the chip is always ready
        } else if (std::find(unknown_ops_.begin(), unknown_ops_.end(), op) == unknown_ops_.end()) {
            unknown_ops_.push_back(op);
            std::fprintf(stderr, "[p64] ifc: NAND instruction 0x%02x not modelled (skipped)\n", op);
        }
    }
    if (mode_ == Mode::Read) reg(PGRDCMPL_EVT_STAT) |= 0x80000000u >> (row & BUF_MASK);
    reg(NAND_EVTER_STAT) |= events & reg(NAND_EVTER_EN);
    update_irq();
}

void Ifc::command(uint8_t cmd, bool wp, uint32_t& events) {
    const uint32_t block = row_ / PAGES_PER_BLOCK, page = row_ % PAGES_PER_BLOCK;
    switch (cmd) {
    case 0xFF:   // reset
        mode_ = Mode::None;
        fail_ = false;
        break;
    case 0x90:   // read ID
        mode_ = Mode::Id;
        pos_ = 0;
        break;
    case 0xEC:   // read parameter page
        mode_ = Mode::Param;
        pos_ = 0;
        break;
    case 0x70:   // read status
        mode_ = Mode::Status;
        break;
    case 0x00:   // read: address follows, then 0x30
        mode_ = Mode::ReadSetup;
        break;
    case 0x30:   // read confirm: the page into the page register
        if (block < BLOCKS) {
            auto it = blocks_.find(block);
            if (it != blocks_.end())
                std::memcpy(page_reg_.data(), it->second.data() + static_cast<size_t>(page) * PAGE_FULL, PAGE_FULL);
            else
                std::fill(page_reg_.begin(), page_reg_.end(), uint8_t{0xFF});
        } else {
            std::fill(page_reg_.begin(), page_reg_.end(), uint8_t{0xFF});
        }
        mode_ = Mode::Read;
        pos_ = col_;
        break;
    case 0x05:   // change read column: address follows, then 0xE0
        break;
    case 0xE0:
        mode_ = Mode::Read;
        pos_ = col_;
        break;
    case 0x80:   // program: address and data follow, then 0x10
        std::fill(page_reg_.begin(), page_reg_.end(), uint8_t{0xFF});
        mode_ = Mode::Program;
        pos_ = 0;
        break;
    case 0x85:   // change write column
        mode_ = Mode::Program;
        break;
    case 0x10:   // program confirm
    case 0x15:
        if (mode_ != Mode::Program) break;
        mode_ = Mode::None;
        if (wp) {
            events |= EV_WPER;
            fail_ = true;
            break;
        }
        fail_ = block >= BLOCKS;
        if (!fail_) {
            auto& b = blocks_[block];
            if (b.empty()) b.assign(static_cast<size_t>(PAGES_PER_BLOCK) * PAGE_FULL, 0xFF);
            uint8_t* dst = b.data() + static_cast<size_t>(page) * PAGE_FULL;
            for (uint32_t k = 0; k < PAGE_FULL; ++k) dst[k] &= page_reg_[k];   // programming only clears bits
            nand_changed_ = true;
        }
        break;
    case 0x60:   // block erase: row address follows, then 0xD0
        mode_ = Mode::Erase;
        break;
    case 0xD0:
        if (mode_ != Mode::Erase) break;
        mode_ = Mode::None;
        if (wp) {
            events |= EV_WPER;
            fail_ = true;
            break;
        }
        fail_ = block >= BLOCKS;
        if (!fail_ && blocks_.erase(block)) nand_changed_ = true;
        break;
    default:
        if (std::find(unknown_ops_.begin(), unknown_ops_.end(), static_cast<uint8_t>(0x80 | (cmd & 0x7F))) == unknown_ops_.end()) {
            unknown_ops_.push_back(static_cast<uint8_t>(0x80 | (cmd & 0x7F)));
            std::fprintf(stderr, "[p64] ifc: NAND command 0x%02x not modelled (ignored)\n", cmd);
        }
        break;
    }
}

namespace {
constexpr char NAND_MAGIC[8] = {'R', 'T', 'S', 'N', 'A', 'N', 'D', '1'};
}

bool Ifc::load_nand(const std::string& path, std::string& error) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return true;   // no file yet: the flash starts erased
    char magic[8];
    uint32_t geometry[3];
    bool ok = std::fread(magic, 1, 8, f) == 8 && std::memcmp(magic, NAND_MAGIC, 8) == 0 &&
              std::fread(geometry, sizeof geometry, 1, f) == 1 && geometry[0] == PAGE_FULL && geometry[1] == PAGES_PER_BLOCK &&
              geometry[2] == BLOCKS;
    std::unordered_map<uint32_t, std::vector<uint8_t>> blocks;
    while (ok) {
        uint32_t block;
        if (std::fread(&block, sizeof block, 1, f) != 1) break;
        std::vector<uint8_t> data(static_cast<size_t>(PAGES_PER_BLOCK) * PAGE_FULL);
        ok = block < BLOCKS && std::fread(data.data(), 1, data.size(), f) == data.size();
        if (ok) blocks[block] = std::move(data);
    }
    std::fclose(f);
    if (!ok) {
        error = path + " is not a NAND image of this board";
        return false;
    }
    blocks_ = std::move(blocks);
    nand_changed_ = false;
    return true;
}

bool Ifc::save_nand(const std::string& path, std::string& error) const {
    const std::string tmp = path + ".tmp";
    std::FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) {
        error = "cannot write " + tmp;
        return false;
    }
    const uint32_t geometry[3] = {PAGE_FULL, PAGES_PER_BLOCK, BLOCKS};
    bool ok = std::fwrite(NAND_MAGIC, 1, 8, f) == 8 && std::fwrite(geometry, sizeof geometry, 1, f) == 1;
    std::vector<uint32_t> order;
    for (const auto& b : blocks_) order.push_back(b.first);
    std::sort(order.begin(), order.end());
    for (uint32_t block : order) {
        const auto& data = blocks_.at(block);
        ok = ok && std::fwrite(&block, sizeof block, 1, f) == 1 && std::fwrite(data.data(), 1, data.size(), f) == data.size();
    }
    ok = std::fclose(f) == 0 && ok;
    std::remove(path.c_str());
    if (!ok || std::rename(tmp.c_str(), path.c_str()) != 0) {
        error = "cannot write " + path;
        return false;
    }
    return true;
}

uint8_t Ifc::status(bool wp) const {
    // RDY | ARDY, WP# high unless the chip select is write protected, FAIL after a failed program / erase
    return static_cast<uint8_t>(0x60 | (wp ? 0 : 0x80) | (fail_ ? 0x01 : 0));
}

uint8_t Ifc::data_out(bool wp) {
    switch (mode_) {
    case Mode::Id:
        if (addr_byte_ == 0x20) return static_cast<uint8_t>("ONFI"[pos_++ % 4]);
        return NAND_ID[pos_++ % sizeof NAND_ID];
    case Mode::Param:
        return param_[pos_++ % param_.size()];   // the copies repeat
    case Mode::Status:
        return status(wp);
    case Mode::Read:
        return pos_ < PAGE_FULL ? page_reg_[pos_++] : 0xFF;
    default:
        return 0xFF;
    }
}

void Ifc::data_in(uint8_t v) {
    if (mode_ == Mode::Program && pos_ < PAGE_FULL) page_reg_[pos_++] = v;
}

void Ifc::update_irq() {
    const bool line = (reg(NAND_EVTER_STAT) & reg(NAND_EVTER_INTR_EN)) != 0;
    if (line == line_) return;
    line_ = line;
    m_.mpic().set_source(MPIC_SRC_IFC, line);
}

// ===========================================================================
// elo3 DMA

namespace {

// channel registers (word index into Channel::r)
enum : uint32_t { DMA_MR = 0, DMA_SR = 1, DMA_ECLNDAR = 2, DMA_CLNDAR = 3, DMA_SATR = 4, DMA_SAR = 5, DMA_DATR = 6, DMA_DAR = 7,
                  DMA_BCR = 8, DMA_ENLNDAR = 9, DMA_NLNDAR = 10 };
constexpr uint32_t MR_CS = 0x1, MR_CTM = 0x4, MR_CA = 0x8, MR_EIE = 0x40, MR_EOLSIE = 0x80, MR_EOLNIE = 0x100, MR_EOSIE = 0x200,
                   MR_SRW = 0x400;
constexpr uint32_t SR_EOLSI = 0x01, SR_EOSI = 0x02, SR_CB = 0x04, SR_EOLNI = 0x08, SR_PE = 0x10, SR_CH = 0x20, SR_TE = 0x80;
constexpr uint32_t SR_W1C = SR_TE | SR_PE | SR_EOLNI | SR_EOSI | SR_EOLSI;

uint64_t dma_addr(uint32_t attr, uint32_t addr) { return static_cast<uint64_t>(attr & 0xFF) << 32 | addr; }

} // namespace

int Dma::channel_of(uint32_t off, uint32_t& reg) {
    int c = -1;
    if (off >= 0x100 && off < 0x300) c = static_cast<int>((off - 0x100) >> 7);
    else if (off >= 0x400 && off < 0x600) c = 4 + static_cast<int>((off - 0x400) >> 7);
    reg = (off & 0x7F) >> 2;
    return c;
}

uint64_t Dma::read(Cpu*, uint64_t offset, int size) {
    const uint32_t off = static_cast<uint32_t>(offset);
    uint32_t w = 0, reg = 0;
    const int c = channel_of(off & ~3u, reg);
    if (c >= 0) {
        w = ch_[c].r[reg];
    } else if ((off & ~3u) == 0x300 || (off & ~3u) == 0x600) {   // DGSR: the status byte of each channel
        const unsigned first = (off & ~3u) == 0x300 ? 0 : 4;
        for (unsigned k = 0; k < 4; ++k) w |= (ch_[first + k].r[DMA_SR] & 0xFF) << (24 - 8 * k);
    } else {
        m_.note_unknown("dma", Machine::CCSR_BASE + 0x100000 + off, size, false, 0);
    }
    if (size >= 4) return w;
    const unsigned shift = 8 * (4 - (off & 3) - static_cast<unsigned>(size));
    return (w >> shift) & ((1u << (8 * size)) - 1);
}

void Dma::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const uint32_t off = static_cast<uint32_t>(offset);
    uint32_t reg = 0;
    const int c = channel_of(off & ~3u, reg);
    if (c < 0) {
        m_.note_unknown("dma", Machine::CCSR_BASE + 0x100000 + off, size, true, value);
        return;
    }
    Channel& ch = ch_[c];
    uint32_t v = static_cast<uint32_t>(value);
    if (size < 4) {
        const unsigned shift = 8 * (4 - (off & 3) - static_cast<unsigned>(size));
        const uint32_t mask = ((1u << (8 * size)) - 1) << shift;
        v = (ch.r[reg] & ~mask) | ((v << shift) & mask);
    }
    switch (reg) {
    case DMA_MR: {
        const uint32_t old = ch.r[DMA_MR];
        ch.r[DMA_MR] = v & ~MR_CA;
        if (v & MR_CA) ch.r[DMA_SR] &= ~SR_CB;   // abort: nothing is in flight
        else if ((v & MR_CS) && !(old & MR_CS)) start(static_cast<unsigned>(c));
        break;
    }
    case DMA_SR:
        ch.r[DMA_SR] &= ~(v & SR_W1C);
        break;
    case DMA_BCR:
        ch.r[reg] = v & 0x03FFFFFF;
        if ((ch.r[DMA_MR] & (MR_SRW | MR_CTM)) == (MR_SRW | MR_CTM)) start(static_cast<unsigned>(c));
        break;
    case DMA_CLNDAR:
        ch.r[reg] = v;
        if ((ch.r[DMA_MR] & (MR_SRW | MR_CTM)) == MR_SRW) start(static_cast<unsigned>(c));
        break;
    default:
        ch.r[reg] = v;
        break;
    }
    update_irq(static_cast<unsigned>(c));
}

// a transfer to or from anything but memory goes through the MMIO path a byte at a time
bool Dma::copy(uint64_t dst, uint64_t src, uint64_t n) {
    std::vector<uint8_t> buf(static_cast<size_t>(std::min<uint64_t>(n, 1u << 20)));
    while (n) {
        const size_t chunk = static_cast<size_t>(std::min<uint64_t>(n, buf.size()));
        if (!m_.phys_read(src, buf.data(), chunk))
            for (size_t k = 0; k < chunk; ++k) buf[k] = static_cast<uint8_t>(m_.mmio_read(nullptr, src + k, 1));
        if (!m_.phys_write(dst, buf.data(), chunk))
            for (size_t k = 0; k < chunk; ++k) m_.mmio_write(nullptr, dst + k, 1, buf[k]);
        src += chunk;
        dst += chunk;
        n -= chunk;
    }
    return true;
}

void Dma::start(unsigned c) {
    Channel& ch = ch_[c];
    uint32_t* r = ch.r.data();
    const uint32_t mr = r[DMA_MR];
    ++transfers_;
    if (mr & MR_CTM) {   // direct mode
        copy(dma_addr(r[DMA_DATR], r[DMA_DAR]), dma_addr(r[DMA_SATR], r[DMA_SAR]), r[DMA_BCR]);
        r[DMA_BCR] = 0;
        if (mr & MR_EOSIE) r[DMA_SR] |= SR_EOSI;
    } else {             // chaining mode: link descriptors from CLNDAR
        uint64_t ld = dma_addr(r[DMA_ECLNDAR], r[DMA_CLNDAR] & ~0x1Fu);
        for (unsigned n = 0; n < (1u << 20); ++n) {
            uint8_t d[32];
            if (!m_.phys_read(ld, d, sizeof d)) {
                r[DMA_SR] |= SR_TE;
                break;
            }
            auto w = [&](unsigned i) { return static_cast<uint32_t>(d[i] << 24 | d[i + 1] << 16 | d[i + 2] << 8 | d[i + 3]); };
            r[DMA_SATR] = w(0), r[DMA_SAR] = w(4), r[DMA_DATR] = w(8), r[DMA_DAR] = w(12);
            r[DMA_ENLNDAR] = w(16), r[DMA_NLNDAR] = w(20), r[DMA_BCR] = w(24) & 0x03FFFFFF;
            r[DMA_ECLNDAR] = static_cast<uint32_t>(ld >> 32), r[DMA_CLNDAR] = static_cast<uint32_t>(ld);
            copy(dma_addr(r[DMA_DATR], r[DMA_DAR]), dma_addr(r[DMA_SATR], r[DMA_SAR]), r[DMA_BCR]);
            r[DMA_BCR] = 0;
            if (r[DMA_NLNDAR] & 0x8) r[DMA_SR] |= SR_EOSI;   // NDEOSIE: end of this segment
            if (r[DMA_NLNDAR] & 0x1) {                        // EOL: end of the list
                if (mr & MR_EOLNIE) r[DMA_SR] |= SR_EOLNI;
                break;
            }
            ld = dma_addr(r[DMA_ENLNDAR], r[DMA_NLNDAR] & ~0x1Fu);
        }
        if (mr & MR_EOLSIE) r[DMA_SR] |= SR_EOLSI;
    }
    r[DMA_SR] &= ~(SR_CB | SR_CH);
}

void Dma::update_irq(unsigned c) {
    Channel& ch = ch_[c];
    const uint32_t mr = ch.r[DMA_MR], sr = ch.r[DMA_SR];
    const bool line = ((sr & SR_EOLNI) && (mr & MR_EOLNIE)) || ((sr & SR_EOSI) && (mr & MR_EOSIE)) ||
                      ((sr & SR_EOLSI) && (mr & MR_EOLSIE)) || ((sr & (SR_TE | SR_PE)) && (mr & MR_EIE));
    if (line == ch.line) return;
    ch.line = line;
    m_.mpic().set_source((c < 4 ? src_lo_ : src_hi_) + (c & 3), line);
}

// ===========================================================================
// Board CPLD

uint64_t Cpld::read(Cpu*, uint64_t offset, int size) {
    uint64_t v = 0;
    for (int k = 0; k < size; ++k) v = (v << 8) | regs_[(offset + static_cast<uint64_t>(k)) & 0xFFF];
    return v;
}

void Cpld::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    for (int k = 0; k < size; ++k)
        regs_[(offset + static_cast<uint64_t>(k)) & 0xFFF] = static_cast<uint8_t>(value >> (8 * (size - 1 - k)));
    if (offset <= 0x10 && offset + static_cast<uint64_t>(size) > 0x10 && (regs_[0x10] & 0x80))
        m_.request_stop("guest requested a reset (board CPLD)");
}

// ===========================================================================
// CCSR register file

CcsrRegs::CcsrRegs(Machine& m) : m_(m) {
    // DCFG
    preset32(0xE00A0, Machine::PVR);
    preset32(0xE00A4, Machine::SVR);
    preset32(0xE0100, Machine::PLATFORM_RATIO << 25);   // RCWSR1: SYS_PLL_RAT
    // RCPM: timebases of every core enabled, platform clock / 16
    preset32(0xE21A0, (1u << m_.num_cpus()) - 1);
    // caches as U-Boot leaves them: cluster L2 (2 MiB) enabled with parity, the 512 KiB CPC off
    // (GzIS enables it); CFG0: size in 64 KiB units, block size 1 = 64 bytes
    preset32(0xC20000, 0xC0000000);   // L2CSR0: L2E | L2PE
    preset32(0xC20008, 0x00800000 | 32);   // L2CFG0
    preset32(0x010008, 0x00800000 | 8);    // CPCCFG0
}

uint8_t* CcsrRegs::page(uint32_t off, bool create) {
    const uint32_t p = off >> 12;
    auto it = pages_.find(p);
    if (it != pages_.end()) return it->second.get();
    if (!create) return nullptr;
    auto buf = std::make_unique<uint8_t[]>(4096);
    std::memset(buf.get(), 0, 4096);
    uint8_t* r = buf.get();
    pages_.emplace(p, std::move(buf));
    return r;
}

void CcsrRegs::preset32(uint32_t off, uint32_t v) {
    uint8_t* p = page(off, true) + (off & 0xFFF);
    for (int k = 0; k < 4; ++k) p[k] = static_cast<uint8_t>(v >> (24 - 8 * k));
}

uint64_t CcsrRegs::read(Cpu*, uint64_t offset, int size) {
    const uint32_t off = static_cast<uint32_t>(offset);
    const uint8_t* p = page(off, false);
    if (!p) {
        m_.note_unknown("ccsr", Machine::CCSR_BASE + off, size, false, 0);
        return 0;
    }
    uint64_t v = 0;
    for (int k = 0; k < size; ++k) v = (v << 8) | p[(off & 0xFFF) + k];
    return v;
}

void CcsrRegs::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const uint32_t off = static_cast<uint32_t>(offset);
    m_.note_unknown("ccsr", Machine::CCSR_BASE + off, size, true, value);
    // self-clearing command bits: the operation completes at once
    switch (off & ~3u) {
    case 0x0E00B0:   // DCFG RSTCR: RESET_REQ
        if (value & 0x2) m_.request_stop("guest requested a reset (DCFG RSTCR)");
        break;
    case 0x010000:   // CPCCSR0 (CoreNet platform cache): flash invalidate / flush / lock flash clear
    case 0xC20000:   // L2CSR0 (cluster L2): the same bits
        value &= ~0x00200C00ull;
        break;
    default:
        break;
    }
    uint8_t* p = page(off, true) + (off & 0xFFF);
    for (int k = 0; k < size; ++k) p[k] = static_cast<uint8_t>(value >> (8 * (size - 1 - k)));
}

} // namespace rtos_sim::p64

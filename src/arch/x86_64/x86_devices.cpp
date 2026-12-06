// PC platform devices.

#include "x86_devices.hpp"
#include "x86_ahci.hpp"

#include "net/nic.hpp"

#include <algorithm>
#include <cerrno>
#include <ctime>
#include <unistd.h>

namespace rtos_sim::x86 {

namespace {

inline uint32_t rd32(const uint8_t* p) { uint32_t v; std::memcpy(&v, p, 4); return v; }
inline void wr32(uint8_t* p, uint32_t v) { std::memcpy(p, &v, 4); }

// Sub-word access helpers for 32-bit register devices
inline uint64_t extract(uint64_t reg, uint64_t offset, int size) {
    return (reg >> ((offset & 3) * 8)) & mask_for(size);
}

} // namespace

// ===========================================================================
// Local APIC

LocalApic::LocalApic(Machine& m, Cpu& cpu) : m_(m), cpu_(cpu) { reset(cpu.id == 0); }

void LocalApic::reset(bool bsp) {
    id_ = cpu_.apic_id;
    tpr_ = 0;
    ldr_ = 0;
    dfr_ = 0xFFFFFFFF;
    svr_ = 0xFF;
    esr_ = 0;
    icr_lo_ = icr_hi_ = 0;
    for (auto& l : lvt_) l = 0x10000;
    std::memset(irr_, 0, sizeof(irr_));
    std::memset(isr_, 0, sizeof(isr_));
    std::memset(tmr_, 0, sizeof(tmr_));
    timer_initial_ = 0;
    timer_divide_ = 0;
    timer_start_ = 0;
    timer_deadline_ = UINT64_MAX;
    hw_enabled_ = true;
    (void)bsp;
    pending_ = false;
}

int LocalApic::highest(const uint32_t* bits) const {
    for (int w = 7; w >= 0; --w)
        if (bits[w]) return w * 32 + 31 - __builtin_clz(bits[w]);
    return -1;
}

uint32_t LocalApic::ppr() const {
    const int isrv = highest(isr_);
    const uint32_t isr_class = isrv < 0 ? 0 : static_cast<uint32_t>(isrv) & 0xF0;
    return ((tpr_ & 0xF0) >= isr_class) ? tpr_ : isr_class;
}

int LocalApic::pending_vector() const {
    if (!hw_enabled_) return -1;
    const int v = highest(irr_);
    if (v < 0) return -1;
    if ((static_cast<uint32_t>(v) & 0xF0) <= (ppr() & 0xF0)) return -1;
    return v;
}

void LocalApic::update_pending() {
    pending_ = pending_vector() >= 0;
}

void LocalApic::accept(uint8_t vector, bool level) {
    if (!hw_enabled_ || !software_enabled()) return;
    if (vector < 16) {   // illegal vector
        esr_ |= 0x40;
        return;
    }
    irr_[vector >> 5] |= 1u << (vector & 31);
    if (level) tmr_[vector >> 5] |= 1u << (vector & 31);
    else tmr_[vector >> 5] &= ~(1u << (vector & 31));
    update_pending();
    if (pending_) cpu_.halted = false;
}

void LocalApic::ack(uint8_t vector) {
    irr_[vector >> 5] &= ~(1u << (vector & 31));
    isr_[vector >> 5] |= 1u << (vector & 31);
    update_pending();
}

bool LocalApic::pic_passthrough() const {
    if (!hw_enabled_) return true;
    const uint32_t l = lvt_[LVT_LINT0];
    return !(l & 0x10000) && ((l >> 8) & 7) == 7;
}

bool LocalApic::matches_logical(uint8_t dest) const {
    const uint8_t logical = static_cast<uint8_t>(ldr_ >> 24);
    if ((dfr_ >> 28) == 0xF) return (logical & dest) != 0;   // flat
    return ((dest >> 4) == (logical >> 4)) && (dest & logical & 0xF);   // cluster
}

uint32_t LocalApic::divide_shift() const {
    const uint32_t v = (timer_divide_ & 3) | ((timer_divide_ >> 1) & 4);
    return (v + 1) & 7;
}

uint64_t LocalApic::ticks_hz() const { return m_.config().lapic_timer_hz >> divide_shift(); }

uint32_t LocalApic::current_count() const {
    if (timer_initial_ == 0 || timer_deadline_ == UINT64_MAX) return 0;
    const uint64_t hz = ticks_hz();
    const uint64_t now = m_.now();
    const uint64_t start_tick = m_.ticks_at(timer_start_, hz);
    const uint64_t now_tick = m_.ticks_at(now, hz);
    const uint64_t elapsed = now_tick > start_tick ? now_tick - start_tick : 0;
    if (((lvt_[LVT_TIMER] >> 17) & 3) == 1) return static_cast<uint32_t>(timer_initial_ - (elapsed % timer_initial_));
    if (elapsed >= timer_initial_) return 0;
    return static_cast<uint32_t>(timer_initial_ - elapsed);
}

void LocalApic::arm_timer(uint64_t start) {
    timer_start_ = start;
    if (timer_initial_ == 0) {
        timer_deadline_ = UINT64_MAX;
        return;
    }
    const uint64_t hz = ticks_hz();
    const uint64_t start_tick = m_.ticks_at(start, hz);
    timer_deadline_ = m_.cycle_of_tick(start_tick + timer_initial_, hz);
    if (timer_deadline_ <= start) timer_deadline_ = start + 1;
    m_.kick();
}

void LocalApic::advance(uint64_t now) {
    if (now < timer_deadline_) return;
    const uint32_t lvt = lvt_[LVT_TIMER];
    if (!(lvt & 0x10000)) accept(static_cast<uint8_t>(lvt & 0xFF), false);
    if (((lvt >> 17) & 3) == 1 && timer_initial_) {
        // periodic: next period starts at the deadline; skip periods lost to idle jumps
        const uint64_t hz = ticks_hz();
        uint64_t start_tick = m_.ticks_at(timer_start_, hz) + timer_initial_;
        const uint64_t now_tick = m_.ticks_at(now, hz);
        if (now_tick >= start_tick + timer_initial_)
            start_tick += ((now_tick - start_tick) / timer_initial_) * timer_initial_;
        timer_start_ = m_.cycle_of_tick(start_tick, hz);
        timer_deadline_ = m_.cycle_of_tick(start_tick + timer_initial_, hz);
        if (timer_deadline_ <= now) timer_deadline_ = now + 1;
    } else {
        timer_deadline_ = UINT64_MAX;
    }
}

void LocalApic::eoi_level(uint8_t vector) { m_.eoi_broadcast(vector); }

uint64_t LocalApic::read(Cpu*, uint64_t offset, int size) {
    const uint32_t reg = static_cast<uint32_t>(offset & 0xFF0);
    uint32_t v = 0;
    switch (reg) {
    case 0x020: v = id_ << 24; break;
    case 0x030: v = 0x00050014; break;
    case 0x080: v = tpr_; break;
    case 0x090: v = 0; break;
    case 0x0A0: v = ppr(); break;
    case 0x0D0: v = ldr_; break;
    case 0x0E0: v = dfr_; break;
    case 0x0F0: v = svr_; break;
    case 0x280: v = esr_; break;
    case 0x2F0: v = lvt_[LVT_CMCI]; break;
    case 0x300: v = icr_lo_ & ~0x1000u; break;
    case 0x310: v = icr_hi_; break;
    case 0x320: v = lvt_[LVT_TIMER]; break;
    case 0x330: v = lvt_[LVT_THERMAL]; break;
    case 0x340: v = lvt_[LVT_PERF]; break;
    case 0x350: v = lvt_[LVT_LINT0]; break;
    case 0x360: v = lvt_[LVT_LINT1]; break;
    case 0x370: v = lvt_[LVT_ERROR]; break;
    case 0x380: v = timer_initial_; break;
    case 0x390: v = current_count(); break;
    case 0x3E0: v = timer_divide_; break;
    default:
        if (reg >= 0x100 && reg < 0x180) v = isr_[(reg - 0x100) >> 4];
        else if (reg >= 0x180 && reg < 0x200) v = tmr_[(reg - 0x180) >> 4];
        else if (reg >= 0x200 && reg < 0x280) v = irr_[(reg - 0x200) >> 4];
        break;
    }
    return extract(v, offset, size);
}

void LocalApic::send_ipi() {
    const uint8_t vector = static_cast<uint8_t>(icr_lo_ & 0xFF);
    const uint8_t mode = (icr_lo_ >> 8) & 7;
    const bool logical = (icr_lo_ >> 11) & 1;
    const bool level_assert = (icr_lo_ >> 14) & 1;
    const bool trigger_level = (icr_lo_ >> 15) & 1;
    const uint32_t shorthand = (icr_lo_ >> 18) & 3;
    const uint32_t dest = icr_hi_ >> 24;
    if (mode == 5 && trigger_level && !level_assert) return;   // INIT level de-assert
    m_.deliver_apic_message(dest, logical, mode, vector, trigger_level, shorthand, &cpu_);
}

void LocalApic::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const uint32_t reg = static_cast<uint32_t>(offset & 0xFF0);
    uint32_t v = static_cast<uint32_t>(value);
    if (size != 4) v = static_cast<uint32_t>(value << ((offset & 3) * 8));
    switch (reg) {
    case 0x020: id_ = v >> 24; break;
    case 0x080: tpr_ = v & 0xFF; update_pending(); break;
    case 0x0B0: {   // EOI
        const int vec = highest(isr_);
        if (vec >= 0) {
            isr_[vec >> 5] &= ~(1u << (vec & 31));
            if (tmr_[vec >> 5] & (1u << (vec & 31))) eoi_level(static_cast<uint8_t>(vec));
        }
        update_pending();
        break;
    }
    case 0x0D0: ldr_ = v & 0xFF000000; break;
    case 0x0E0: dfr_ = v | 0x0FFFFFFF; break;
    case 0x0F0:
        svr_ = v & 0x13FF;
        if (!(svr_ & 0x100)) for (auto& l : lvt_) l |= 0x10000;
        update_pending();
        break;
    case 0x280: esr_ = 0; break;
    case 0x2F0: lvt_[LVT_CMCI] = v & 0x117FF; break;
    case 0x300: icr_lo_ = v & ~0x1000u; send_ipi(); break;
    case 0x310: icr_hi_ = v & 0xFF000000; break;
    case 0x320: {
        const uint32_t old = lvt_[LVT_TIMER];
        lvt_[LVT_TIMER] = v & 0x710FF;
        if (!software_enabled()) lvt_[LVT_TIMER] |= 0x10000;
        if (((old ^ lvt_[LVT_TIMER]) >> 17) & 3) arm_timer(m_.now());
        break;
    }
    case 0x330: lvt_[LVT_THERMAL] = v & 0x117FF; break;
    case 0x340: lvt_[LVT_PERF] = v & 0x117FF; break;
    case 0x350: lvt_[LVT_LINT0] = v & 0x1B7FF; break;
    case 0x360: lvt_[LVT_LINT1] = v & 0x1B7FF; break;
    case 0x370: lvt_[LVT_ERROR] = v & 0x110FF; break;
    case 0x380:
        timer_initial_ = v;
        if (((lvt_[LVT_TIMER] >> 17) & 3) != 2) arm_timer(m_.now());
        break;
    case 0x3E0: {
        // keep the current count when the divider changes
        const uint32_t cur = current_count();
        timer_divide_ = v & 0xB;
        if (timer_initial_ && timer_deadline_ != UINT64_MAX) {
            const uint64_t hz = ticks_hz();
            const uint64_t now_tick = m_.ticks_at(m_.now(), hz);
            const uint64_t start_tick = now_tick - (timer_initial_ - cur);
            timer_start_ = m_.cycle_of_tick(start_tick, hz);
            timer_deadline_ = m_.cycle_of_tick(start_tick + timer_initial_, hz);
            m_.kick();
        }
        break;
    }
    default: break;
    }
}

// ===========================================================================
// IOAPIC

void IoApic::reset() {
    sel_ = 0;
    for (auto& r : redir_) r = 0x10000;   // masked
    for (auto& l : line_) l = false;
}

uint64_t IoApic::read(Cpu*, uint64_t offset, int size) {
    uint32_t v = 0;
    if ((offset & 0xF0) == 0x00) {
        v = sel_;
    } else if ((offset & 0xF0) == 0x10) {
        if (sel_ == 0) v = id_ << 24;
        else if (sel_ == 1) v = 0x00170020;
        else if (sel_ == 2) v = id_ << 24;
        else if (sel_ >= 0x10 && sel_ < 0x10 + 2 * PINS) {
            const uint64_t r = redir_[(sel_ - 0x10) >> 1];
            v = (sel_ & 1) ? static_cast<uint32_t>(r >> 32) : static_cast<uint32_t>(r);
        }
    }
    return extract(v, offset, size);
}

void IoApic::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const uint32_t v = static_cast<uint32_t>(value);
    (void)size;
    if ((offset & 0xF0) == 0x00) {
        sel_ = v & 0xFF;
    } else if ((offset & 0xF0) == 0x10) {
        if (sel_ == 0) id_ = (v >> 24) & 0xF;
        else if (sel_ >= 0x10 && sel_ < 0x10 + 2 * PINS) {
            const int pin = static_cast<int>((sel_ - 0x10) >> 1);
            uint64_t& r = redir_[pin];
            if (sel_ & 1) {
                r = (r & 0xFFFFFFFFull) | (static_cast<uint64_t>(v) << 32);
            } else {
                const uint64_t ro = r & ((1u << 12) | (1u << 14));   // delivery status, remote IRR
                r = (r & ~0xFFFFFFFFull) | (v & ~((1u << 12) | (1u << 14))) | ro;
                if (!(r & (1u << 15))) r &= ~(1ull << 14);   // edge: no remote IRR
            }
            if (line_[pin] && (r & (1u << 15))) service(pin);
        }
    } else if ((offset & 0xF0) == 0x40) {
        eoi(static_cast<uint8_t>(v));
    }
}

void IoApic::service(int pin) {
    uint64_t& r = redir_[pin];
    if (r & 0x10000) return;   // masked
    const bool level = r & (1u << 15);
    if (level) {
        if (r & (1u << 14)) return;   // waiting for EOI
        r |= 1u << 14;
    }
    const uint8_t vector = static_cast<uint8_t>(r & 0xFF);
    const uint8_t mode = (r >> 8) & 7;
    const bool logical = (r >> 11) & 1;
    const uint32_t dest = static_cast<uint32_t>(r >> 56);
    m_.deliver_apic_message(dest, logical, mode, vector, level, 0, nullptr);
}

void IoApic::set_irq(uint32_t pin, bool level) {
    if (pin >= PINS) return;
    const bool old = line_[pin];
    line_[pin] = level;
    const uint64_t r = redir_[pin];
    if (r & (1u << 15)) {
        if (level) service(static_cast<int>(pin));
    } else if (level && !old) {
        service(static_cast<int>(pin));
    }
}

void IoApic::eoi(uint8_t vector) {
    for (int p = 0; p < PINS; ++p) {
        uint64_t& r = redir_[p];
        if ((r & 0xFF) == vector && (r & (1u << 14))) {
            r &= ~(1ull << 14);
            if (line_[p] && (r & (1u << 15))) service(p);
        }
    }
}

// ===========================================================================
// 8259 PIC pair

void Pic8259::reset() {
    for (auto& c : chip_) c = Chip{};
    chip_[0].vector_base = 0x08;
    chip_[1].vector_base = 0x70;
    output_ = false;
}

int Pic8259::highest(const Chip& c, uint8_t mask) const {
    if (!mask) return 8;
    int p = 0;
    while (!(mask & (1 << ((p + c.priority_add) & 7)))) ++p;
    return p;
}

// irq number (0..7) that should be presented, or -1
int Pic8259::pending_irq(int n) const {
    const Chip& c = chip_[n];
    const uint8_t mask = c.irr & ~c.imr;
    const int prio = highest(c, mask);
    if (prio == 8) return -1;
    uint8_t in_service = c.isr;
    if (c.special_mask) in_service &= ~c.imr;
    if (n == 0 && !c.special_mask) in_service &= static_cast<uint8_t>(~(1 << 2));   // fully nested
    const int cur = highest(c, in_service);
    if (prio < cur) return (prio + c.priority_add) & 7;
    return -1;
}

void Pic8259::update() {
    // cascade: slave output drives master IRQ2
    const bool slave = pending_irq(1) >= 0;
    set_chip_irq(0, 2, slave);
    const bool out = pending_irq(0) >= 0;
    if (out != output_) {
        output_ = out;
        if (out) m_.kick();
    }
}

void Pic8259::set_chip_irq(int n, int irq, bool level) {
    Chip& c = chip_[n];
    const uint8_t bit = static_cast<uint8_t>(1 << irq);
    if (c.elcr & bit) {
        if (level) { c.irr |= bit; c.lines |= bit; }
        else { c.irr &= ~bit; c.lines &= ~bit; }
    } else {
        if (level) {
            if (!(c.lines & bit)) c.irr |= bit;
            c.lines |= bit;
        } else {
            c.lines &= ~bit;
        }
    }
}

void Pic8259::set_irq(int irq, bool level) {
    if (irq < 0 || irq > 15) return;
    set_chip_irq(irq >> 3, irq & 7, level);
    update();
}

bool Pic8259::has_interrupt() const { return output_; }

uint8_t Pic8259::ack_chip(int n, int irq) {
    Chip& c = chip_[n];
    const uint8_t bit = static_cast<uint8_t>(1 << irq);
    if (c.auto_eoi) {
        // rotate in auto EOI mode is not modelled
    } else {
        c.isr |= bit;
    }
    if (!(c.elcr & bit)) c.irr &= ~bit;
    return static_cast<uint8_t>(c.vector_base + irq);
}

uint8_t Pic8259::ack() {
    uint8_t vec;
    const int irq = pending_irq(0);
    if (irq < 0) {
        vec = static_cast<uint8_t>(chip_[0].vector_base + 7);   // spurious
    } else if (irq == 2) {
        const int sirq = pending_irq(1);
        ack_chip(0, 2);
        if (sirq < 0) vec = static_cast<uint8_t>(chip_[1].vector_base + 7);
        else vec = ack_chip(1, sirq);
    } else {
        vec = ack_chip(0, irq);
    }
    update();
    return vec;
}

uint8_t Pic8259::read_chip(int n, int port) {
    Chip& c = chip_[n];
    if (c.poll) {
        c.poll = false;
        const int irq = pending_irq(n);
        if (irq < 0) return 0;
        ack_chip(n, irq);
        update();
        return static_cast<uint8_t>(0x80 | irq);
    }
    if (port == 0) return c.read_isr ? c.isr : c.irr;
    return c.imr;
}

void Pic8259::write_chip(int n, int port, uint8_t v) {
    Chip& c = chip_[n];
    if (port == 0) {
        if (v & 0x10) {   // ICW1
            const uint8_t elcr = c.elcr, lines = c.lines;
            c = Chip{};
            c.elcr = elcr;
            c.lines = lines;
            c.imr = 0;
            c.icw_step = 1;
            c.icw4_needed = v & 1;
        } else if (v & 0x08) {   // OCW3
            if (v & 0x04) c.poll = true;
            if (v & 0x02) c.read_isr = v & 1;
            if (v & 0x40) c.special_mask = (v >> 5) & 1;
        } else {                 // OCW2
            const int cmd = v >> 5;
            switch (cmd) {
            case 0: case 4: break;                   // rotate in AEOI: ignored
            case 1: case 5: {                        // non-specific EOI
                const int prio = highest(c, c.isr);
                if (prio != 8) {
                    const int irq = (prio + c.priority_add) & 7;
                    c.isr &= static_cast<uint8_t>(~(1 << irq));
                    if (cmd == 5) c.priority_add = (irq + 1) & 7;
                }
                break;
            }
            case 3: case 7: {                        // specific EOI
                const int irq = v & 7;
                c.isr &= static_cast<uint8_t>(~(1 << irq));
                if (cmd == 7) c.priority_add = (irq + 1) & 7;
                break;
            }
            case 6: c.priority_add = (v + 1) & 7; break;
            default: break;
            }
        }
    } else {
        switch (c.icw_step) {
        case 0: c.imr = v; break;
        case 1:
            c.vector_base = v & 0xF8;
            c.icw_step = 2;
            break;
        case 2:
            c.icw_step = c.icw4_needed ? 3 : 0;
            break;
        case 3:
            c.auto_eoi = (v >> 1) & 1;
            c.icw_step = 0;
            break;
        default: c.icw_step = 0; break;
        }
    }
    update();
}

uint64_t Pic8259::read(Cpu*, uint64_t port, int) {
    switch (port) {
    case 0x20: case 0x21: return read_chip(0, static_cast<int>(port & 1));
    case 0xA0: case 0xA1: return read_chip(1, static_cast<int>(port & 1));
    case 0x4D0: return chip_[0].elcr;
    case 0x4D1: return chip_[1].elcr;
    default: return 0xFF;
    }
}

void Pic8259::write(Cpu*, uint64_t port, int, uint64_t value) {
    const uint8_t v = static_cast<uint8_t>(value);
    switch (port) {
    case 0x20: case 0x21: write_chip(0, static_cast<int>(port & 1), v); break;
    case 0xA0: case 0xA1: write_chip(1, static_cast<int>(port & 1), v); break;
    case 0x4D0: chip_[0].elcr = v & 0xF8; update(); break;
    case 0x4D1: chip_[1].elcr = v & 0xDE; update(); break;
    default: break;
    }
}

// ===========================================================================
// 8254 PIT

Pit8254::Pit8254(Machine& m) : m_(m) {
    // State left by the firmware: channel 0 in mode 3 with the full count
    // (18.2 Hz), channel 2 idle.
    for (auto& c : ch_) c = Channel{};
    ch_[0].mode = 3;
    ch_[0].rw = 3;
    ch_[0].count = 0x10000;
    ch_[0].armed = true;
    ch_[0].null_count = false;
    ch_[2].gate = false;
    reschedule();
}

uint64_t Pit8254::ticks(uint64_t now) const { return m_.ticks_at(now, HZ); }

uint16_t Pit8254::counter_value(int n, uint64_t now) const {
    const Channel& c = ch_[n];
    if (!c.armed) return static_cast<uint16_t>(c.count);
    const uint64_t t = ticks(now);
    const uint64_t d = t > c.start ? t - c.start : 0;
    const uint64_t count = c.count;
    uint64_t v;
    switch (c.mode) {
    case 0: case 1: case 4: case 5: v = (count - d) & 0xFFFF; break;
    case 2: v = count - (d % count); break;
    default: v = count - ((2 * d) % count); break;   // mode 3
    }
    return static_cast<uint16_t>(v);
}

bool Pit8254::output(int n, uint64_t now) const {
    const Channel& c = ch_[n];
    if (!c.armed) return c.mode != 0;
    const uint64_t t = ticks(now);
    const uint64_t d = t > c.start ? t - c.start : 0;
    switch (c.mode) {
    case 0: return d >= c.count;
    case 1: return d < c.count;
    case 2: return (d % c.count) == 0 && d != 0;
    case 3: return (d % c.count) < ((c.count + 1) >> 1);
    default: return d == c.count;
    }
}

bool Pit8254::out2(uint64_t now) const { return output(2, now); }

void Pit8254::load_count(int n, uint32_t v) {
    Channel& c = ch_[n];
    c.count = v ? v : 0x10000;
    c.start = ticks(m_.now());
    c.armed = (n != 2) || c.gate;
    c.null_count = false;
    if (n == 0) {
        irq_count_ = 0;
        reschedule();
    }
}

void Pit8254::reschedule() {
    const Channel& c = ch_[0];
    if (!c.armed) { deadline_ = UINT64_MAX; return; }
    uint64_t tick;
    if (c.mode == 2 || c.mode == 3) tick = c.start + (irq_count_ + 1) * c.count;
    else if (c.mode == 0 && irq_count_ == 0) tick = c.start + c.count;
    else { deadline_ = UINT64_MAX; return; }
    deadline_ = m_.cycle_of_tick(tick, HZ);
    m_.kick();
}

void Pit8254::advance(uint64_t now) {
    if (now < deadline_) return;
    m_.pulse_irq(0);
    const Channel& c = ch_[0];
    if (c.mode == 2 || c.mode == 3) {
        const uint64_t t = ticks(now);
        const uint64_t periods = (t - c.start) / c.count;   // periods fully elapsed
        irq_count_ = std::max(irq_count_ + 1, periods);
    } else {
        ++irq_count_;
    }
    reschedule();
}

uint8_t Pit8254::port61(uint64_t now) const {
    const uint64_t ns = m_.cycles_to_ns(now);
    uint8_t v = p61_ & 0x0F;
    if ((ns / 15085) & 1) v |= 0x10;
    if (out2(now)) v |= 0x20;
    return v;
}

void Pit8254::write61(uint8_t v) {
    const bool old_gate = ch_[2].gate;
    p61_ = v & 0x0F;
    ch_[2].gate = v & 1;
    if (ch_[2].gate && !old_gate) {   // rising gate edge restarts counting
        ch_[2].start = ticks(m_.now());
        ch_[2].armed = !ch_[2].null_count;
    }
}

uint64_t Pit8254::read(Cpu*, uint64_t port, int) {
    if (port == 0x61) return port61(m_.now());
    if (port == 0x43) return 0xFF;
    const int n = static_cast<int>(port - 0x40);
    Channel& c = ch_[n];
    if (c.status_latched) {
        c.status_latched = false;
        return c.status;
    }
    uint16_t v;
    if (c.latched) v = c.latch;
    else v = counter_value(n, m_.now());
    uint8_t out;
    switch (c.rw) {
    case 1: out = static_cast<uint8_t>(v); c.latched = false; break;
    case 2: out = static_cast<uint8_t>(v >> 8); c.latched = false; break;
    default:
        if (c.read_state == 0) { out = static_cast<uint8_t>(v); c.read_state = 1; }
        else { out = static_cast<uint8_t>(v >> 8); c.read_state = 0; c.latched = false; }
        break;
    }
    return out;
}

void Pit8254::write(Cpu*, uint64_t port, int, uint64_t value) {
    const uint8_t v = static_cast<uint8_t>(value);
    if (port == 0x61) { write61(v); return; }
    if (port == 0x43) {
        const int sc = v >> 6;
        if (sc == 3) {   // read-back
            for (int n = 0; n < 3; ++n) {
                if (!(v & (2 << n))) continue;
                Channel& c = ch_[n];
                if (!(v & 0x20) && !c.latched) { c.latch = counter_value(n, m_.now()); c.latched = true; c.read_state = 0; }
                if (!(v & 0x10) && !c.status_latched) {
                    c.status = static_cast<uint8_t>((output(n, m_.now()) ? 0x80 : 0) | (c.null_count ? 0x40 : 0) |
                                                    (c.rw << 4) | (c.mode << 1) | c.bcd);
                    c.status_latched = true;
                }
            }
            return;
        }
        Channel& c = ch_[sc];
        const int rw = (v >> 4) & 3;
        if (rw == 0) {   // counter latch
            if (!c.latched) {
                c.latch = counter_value(sc, m_.now());
                c.latched = true;
                c.read_state = 0;
            }
            return;
        }
        c.rw = static_cast<uint8_t>(rw);
        uint8_t mode = (v >> 1) & 7;
        if (mode > 5) mode = static_cast<uint8_t>(mode - 4);
        c.mode = mode;
        c.bcd = v & 1;
        c.write_state = 0;
        c.read_state = 0;
        c.latched = false;
        c.null_count = true;
        c.armed = false;
        if (sc == 0) reschedule();
        return;
    }
    const int n = static_cast<int>(port - 0x40);
    Channel& c = ch_[n];
    switch (c.rw) {
    case 1: load_count(n, v); break;
    case 2: load_count(n, static_cast<uint32_t>(v) << 8); break;
    default:
        if (c.write_state == 0) { c.write_lsb = v; c.write_state = 1; }
        else { c.write_state = 0; load_count(n, c.write_lsb | (static_cast<uint32_t>(v) << 8)); }
        break;
    }
}

// ===========================================================================
// CMOS RTC

CmosRtc::CmosRtc(Machine& m) : m_(m) {
    base_time_ = static_cast<int64_t>(std::time(nullptr));
    ram_[0x0A] = 0x26;
    ram_[0x0B] = 0x02;
    ram_[0x0D] = 0x80;
    ram_[0x10] = 0x00;   // no floppy
    ram_[0x14] = 0x06;   // equipment: FPU, VGA
    ram_[0x15] = 0x80;   // 640 KB base memory
    ram_[0x16] = 0x02;
    const uint64_t ram = m.config().ram_size;
    const uint64_t low = std::min<uint64_t>(ram, 0x80000000ull);
    const uint64_t ext_kb = std::min<uint64_t>((low > (1u << 20) ? (low - (1u << 20)) : 0) >> 10, 0xFFFF);
    ram_[0x17] = ram_[0x30] = static_cast<uint8_t>(ext_kb);
    ram_[0x18] = ram_[0x31] = static_cast<uint8_t>(ext_kb >> 8);
    const uint64_t above16 = low > (16u << 20) ? (low - (16u << 20)) >> 16 : 0;
    ram_[0x34] = static_cast<uint8_t>(above16);
    ram_[0x35] = static_cast<uint8_t>(above16 >> 8);
    const uint64_t high = ram > low ? (ram - low) >> 16 : 0;
    ram_[0x5B] = static_cast<uint8_t>(high);
    ram_[0x5C] = static_cast<uint8_t>(high >> 8);
    ram_[0x5D] = static_cast<uint8_t>(high >> 16);
    ram_[0x5F] = static_cast<uint8_t>(m.config().num_cores - 1);
}

uint8_t CmosRtc::time_reg(int reg) const {
    const int64_t secs = base_time_ + static_cast<int64_t>(m_.cycles_to_ns(m_.now()) / 1000000000ull);
    const std::time_t t = static_cast<std::time_t>(secs);
    std::tm tmv{};
    gmtime_r(&t, &tmv);
    int v;
    switch (reg) {
    case 0x00: v = tmv.tm_sec; break;
    case 0x02: v = tmv.tm_min; break;
    case 0x04: v = tmv.tm_hour; break;
    case 0x06: v = tmv.tm_wday + 1; break;
    case 0x07: v = tmv.tm_mday; break;
    case 0x08: v = tmv.tm_mon + 1; break;
    case 0x09: v = tmv.tm_year % 100; break;
    default: v = 20 + tmv.tm_year / 100 - 1; break;   // 0x32 century
    }
    if (!(ram_[0x0B] & 0x04)) v = ((v / 10) << 4) | (v % 10);
    return static_cast<uint8_t>(v);
}

uint64_t CmosRtc::read(Cpu*, uint64_t port, int) {
    if (port == 0x70) return index_ | (nmi_mask_ ? 0x80 : 0);
    switch (index_) {
    case 0x00: case 0x02: case 0x04: case 0x06: case 0x07: case 0x08: case 0x09: case 0x32:
        return time_reg(index_);
    case 0x0A: return ram_[0x0A] & 0x7F;   // UIP never set
    case 0x0C: { const uint8_t v = ram_[0x0C]; ram_[0x0C] = 0; return v; }
    default: return ram_[index_ & 0x7F];
    }
}

void CmosRtc::write(Cpu*, uint64_t port, int, uint64_t value) {
    const uint8_t v = static_cast<uint8_t>(value);
    if (port == 0x70) {
        index_ = v & 0x7F;
        nmi_mask_ = v & 0x80;
        return;
    }
    switch (index_) {
    case 0x0C: case 0x0D: break;
    case 0x00: case 0x02: case 0x04: case 0x06: case 0x07: case 0x08: case 0x09: case 0x32: break;   // clock writes ignored
    default: ram_[index_ & 0x7F] = v; break;
    }
}

// ===========================================================================
// 16550 UART

Uart16550::Uart16550(Machine& m, int irq, const std::string& log_path, bool use_stdin)
    : m_(m), irq_(irq), use_stdin_(use_stdin) {
    if (!log_path.empty()) log_ = std::fopen(log_path.c_str(), "wb");
    if (use_stdin_) {
        reader_ = std::thread([this] {
            uint8_t buf[256];
            for (;;) {
                const ssize_t n = ::read(0, buf, sizeof(buf));
                if (n <= 0) {
                    if (n < 0 && errno == EINTR) continue;
                    break;
                }
                std::lock_guard<std::mutex> lk(in_mutex_);
                for (ssize_t k = 0; k < n; ++k) in_queue_.push_back(buf[k] == '\n' ? '\r' : buf[k]);
                in_ready_ = true;
            }
        });
        reader_.detach();
        poll_deadline_ = 0;
    }
}

Uart16550::~Uart16550() {
    flush();
    if (log_) std::fclose(log_);
}

void Uart16550::inject(const std::string& s) {
    std::lock_guard<std::mutex> lk(in_mutex_);
    for (char ch : s) in_queue_.push_back(static_cast<uint8_t>(ch == '\n' ? '\r' : ch));
    in_ready_ = true;
    if (poll_deadline_ == UINT64_MAX) poll_deadline_ = m_.now();
}

void Uart16550::flush() {
    if (out_buf_.empty()) return;
    std::fwrite(out_buf_.data(), 1, out_buf_.size(), stdout);
    std::fflush(stdout);
    if (log_) {
        std::fwrite(out_buf_.data(), 1, out_buf_.size(), log_);
        std::fflush(log_);
    }
    out_buf_.clear();
}

void Uart16550::hold_input_until(const std::string& text) {
    wait_for_ = text;
    out_tail_.clear();
}

void Uart16550::emit(uint8_t ch) {
    ++bytes_out_;
    out_buf_.push_back(static_cast<char>(ch));
    if (out_buf_.size() >= 4096) flush();
    if (!wait_for_.empty()) {
        out_tail_.push_back(static_cast<char>(ch));
        if (out_tail_.size() > wait_for_.size()) out_tail_.erase(0, out_tail_.size() - wait_for_.size());
        if (out_tail_ == wait_for_) {   // gate opens: deliver queued input from now on
            wait_for_.clear();
            if (in_ready_ && poll_deadline_ == UINT64_MAX) poll_deadline_ = m_.now();
            m_.kick();
        }
    }
}

void Uart16550::pull_input() {
    if (!in_ready_ || !wait_for_.empty()) return;
    std::lock_guard<std::mutex> lk(in_mutex_);
    while (!in_queue_.empty() && rx_.size() < 16) {
        rx_.push_back(in_queue_.front());
        in_queue_.pop_front();
    }
    if (in_queue_.empty()) in_ready_ = false;
    if (!rx_.empty()) lsr_ |= 0x01;
}

void Uart16550::advance(uint64_t now) {
    pull_input();
    update_irq();
    // poll host input every 200 us of simulated time (queued input waits for the gate)
    poll_deadline_ = (use_stdin_ || (in_ready_ && wait_for_.empty())) ? now + m_.ns_to_cycles(200000) : UINT64_MAX;
}

void Uart16550::update_irq() {
    uint8_t iir = 1;
    if ((ier_ & 0x04) && (lsr_ & 0x1E)) iir = 0x06;
    else if ((ier_ & 0x01) && (lsr_ & 0x01)) iir = 0x04;
    else if ((ier_ & 0x02) && thr_ipending_) iir = 0x02;
    else if ((ier_ & 0x08) && (msr_ & 0x0F)) iir = 0x00;
    iir_ = iir;
    const bool line = !(iir & 1);
    if (line != irq_line_) {
        irq_line_ = line;
        m_.set_irq(static_cast<uint32_t>(irq_), line);
    }
}

uint64_t Uart16550::read(Cpu*, uint64_t port, int) {
    const int reg = static_cast<int>(port & 7);
    const bool dlab = lcr_ & 0x80;
    uint8_t v = 0;
    switch (reg) {
    case 0:
        if (dlab) { v = static_cast<uint8_t>(divisor_); break; }
        if (!rx_.empty()) {
            v = rx_.front();
            rx_.pop_front();
            ++bytes_in_;
        }
        if (rx_.empty()) {
            lsr_ &= ~0x01;
            pull_input();
        }
        update_irq();
        break;
    case 1: v = dlab ? static_cast<uint8_t>(divisor_ >> 8) : ier_; break;
    case 2:
        v = static_cast<uint8_t>(iir_ | ((fcr_ & 1) ? 0xC0 : 0));
        if ((iir_ & 0x0F) == 0x02) {   // reading IIR clears the THRE interrupt
            thr_ipending_ = false;
            update_irq();
        }
        break;
    case 3: v = lcr_; break;
    case 4: v = mcr_; break;
    case 5:
        if (rx_.empty()) pull_input();
        v = lsr_;
        lsr_ &= ~0x1E;
        update_irq();
        break;
    case 6:
        if (mcr_ & 0x10) v = static_cast<uint8_t>(((mcr_ & 0x0C) << 4) | ((mcr_ & 0x01) << 5) | ((mcr_ & 0x02) << 3));
        else v = msr_;
        msr_ &= 0xF0;
        update_irq();
        break;
    default: v = scr_; break;
    }
    return v;
}

void Uart16550::write(Cpu*, uint64_t port, int, uint64_t value) {
    const int reg = static_cast<int>(port & 7);
    const uint8_t v = static_cast<uint8_t>(value);
    const bool dlab = lcr_ & 0x80;
    switch (reg) {
    case 0:
        if (dlab) { divisor_ = static_cast<uint16_t>((divisor_ & 0xFF00) | v); break; }
        if (mcr_ & 0x10) {
            if (rx_.size() < 16) rx_.push_back(v);
            lsr_ |= 0x01;
        } else {
            emit(v);
        }
        // Transmission completes immediately; drop then re-raise THRE so an
        // edge-triggered controller sees a new interrupt.
        thr_ipending_ = false;
        update_irq();
        thr_ipending_ = true;
        lsr_ |= 0x60;
        update_irq();
        break;
    case 1:
        if (dlab) { divisor_ = static_cast<uint16_t>((divisor_ & 0x00FF) | (v << 8)); break; }
        if ((v & 0x02) && !(ier_ & 0x02)) thr_ipending_ = true;
        ier_ = v & 0x0F;
        update_irq();
        break;
    case 2:
        fcr_ = v;
        if (v & 0x02) {
            bytes_discarded_ += rx_.size();
            rx_.clear();
            lsr_ &= ~0x01;
        }
        update_irq();
        break;
    case 3: lcr_ = v; break;
    case 4: mcr_ = v & 0x1F; break;
    case 7: scr_ = v; break;
    default: break;
    }
}

// ===========================================================================
// PCI host

// Two chipsets: QEMU q35 (MCH + ICH9, as the qemu_x86 BSP sees it) and, for the
// desktop profile, a Haswell client platform (4th gen Core host bridge + Lynx
// Point Q87 PCH), the parts the desktopIntel BSP's southbridge driver knows.
PciHost::PciHost(Machine& m, bool desktop) : m_(m) {
    fns_.reserve(32);   // devices keep pointers to their functions
    const uint32_t low = static_cast<uint32_t>(std::min<uint64_t>(m.config().ram_size, 0x80000000ull));
    // 00:00.0 host bridge
    if (desktop) {
        Function& f = add(0, 0, 0, 0x8086, 0x0C00, 0x06000006);   // Haswell DRAM controller, rev 06
        f.cfg[0x2C] = 0x86; f.cfg[0x2D] = 0x80;                     // subsystem
        // PCIEXBAR: MMCONFIG, 256 buses, enabled
        wr32(&f.cfg[0x60], static_cast<uint32_t>(Machine::ECAM_BASE) | 1u);
        // memory map: TOM, TOUUD, BDSM/BGSM/TSEGMB (no stolen memory), TOLUD (locked)
        const uint64_t high = m.config().ram_size > low ? m.config().ram_size - low : 0;
        const uint64_t tom = m.config().ram_size, touud = high ? 0x100000000ull + high : 0x100000000ull;
        std::memcpy(&f.cfg[0xA0], &tom, 8);
        std::memcpy(&f.cfg[0xA8], &touud, 8);
        for (int r : {0xB0, 0xB4, 0xB8}) wr32(&f.cfg[r], low | 1u);
        wr32(&f.cfg[0xBC], low | 1u);
    } else {
        Function& f = add(0, 0, 0, 0x8086, 0x29C0, 0x06000000);   // Q35 MCH
        // TOLUD (bits 15:4 = address bits 31:20)
        const uint16_t tolud = static_cast<uint16_t>((low >> 20) << 4);
        std::memcpy(&f.cfg[0xB0], &tolud, 2);
        // PCIEXBAR: MMCONFIG at 0xB0000000, 256 buses, enabled (as OVMF sets it on q35)
        wr32(&f.cfg[0x60], static_cast<uint32_t>(Machine::ECAM_BASE) | 1u);
    }
    // 00:01.0 standard VGA (QEMU only)
    if (!desktop) {
        Function& f = add(0, 1, 0, 0x1234, 0x1111, 0x03000002);
        set_bar(f, 0, 16u << 20, false, true);
        set_bar(f, 2, 0x1000, false, false);
    }
    // 00:02.0 Ethernet controller (the NIC model attaches its BAR hook)
    if (net::NicPciInfo nic; net::nic_pci_info(m.config().nic, nic)) {
        Function& f = add(0, 2, 0, nic.vendor, nic.device, nic.class_rev);
        std::memcpy(&f.cfg[0x2C], &nic.subsys_vendor, 2);
        std::memcpy(&f.cfg[0x2E], &nic.subsys_device, 2);
        set_bar(f, nic.mmio_bar, nic.mmio_size, false, false);
        if (nic.io_bar >= 0) set_bar(f, nic.io_bar, nic.io_size, true, false);
        f.cfg[0x3D] = 1;   // INTA
    }
    // 00:1f.0 LPC bridge (ICH9 / Lynx Point Q87, C2 stepping)
    {
        Function& f = desktop ? add(0, 31, 0, 0x8086, 0x8C4E, 0x06010005) : add(0, 31, 0, 0x8086, 0x2918, 0x06010002);
        f.cfg[0x0E] = 0x80;   // multi-function
        wr32(&f.cfg[0x40], 0x00000601);   // PMBASE
        f.cfg[0x44] = 0x80;                // ACPI enable
        wr32(&f.cfg[0xF0], 0xFED1C001);    // RCBA
        for (int r = 0x60; r <= 0x63; ++r) f.cfg[r] = 0x0B;
        for (int r = 0x68; r <= 0x6B; ++r) f.cfg[r] = 0x0B;
        for (int r : {0x40, 0x41, 0x44, 0x60, 0x61, 0x62, 0x63, 0x68, 0x69, 0x6A, 0x6B, 0xF0, 0xF1, 0xF2, 0xF3, 0xA0, 0xA4, 0xD0, 0xD8, 0xDC})
            f.wmask[r] = 0xFF;
    }
    // 00:1f.2 AHCI (ICH9 / Lynx Point 6-port desktop)
    {
        Function& f = desktop ? add(0, 31, 2, 0x8086, 0x8C02, 0x01060105) : add(0, 31, 2, 0x8086, 0x2922, 0x01060102);
        set_bar(f, 4, 0x20, true, false);
        set_bar(f, 5, 0x1000, false, false);
        f.cfg[0x3D] = 1;      // INTA
        f.cfg[0x0C] = 0x08;   // cache line size
        f.cfg[0x90] = 0x40;   // address map: AHCI mode
        // Capabilities as on QEMU's ich9-ahci: MSI at 0x80 -> SATA at 0xA8
        f.cfg[0x06] |= 0x10;
        f.cfg[0x34] = 0x80;
        f.cfg[0x80] = 0x05;                 // MSI
        f.cfg[0x81] = 0xA8;
        f.cfg[0x82] = 0x80;                 // 64-bit address, 1 vector
        f.wmask[0x82] = 0x71;               // enable, multiple message enable
        for (int r = 0x84; r < 0x8E; ++r) f.wmask[r] = 0xFF;
        f.wmask[0x84] = 0xFC;
        f.cfg[0xA8] = 0x12;                 // SATA index/data pair
        f.cfg[0xA9] = 0x00;
        f.cfg[0xAA] = 0x10;                 // revision 1.0
        wr32(&f.cfg[0xAC], (4 + 4) | (4u << 4));   // BAR4, offset 0x10
        f.on_write = [](PciHost& h, Function& fn, uint32_t reg) {
            if (reg == 0x04 || (reg >= 0x24 && reg < 0x28)) {
                uint32_t bar = rd32(&fn.cfg[0x24]) & ~0xFFFu;
                const bool mem_en = fn.cfg[0x04] & 2;
                h.machine().remap_mmio(h.machine().ahci(), (mem_en && bar) ? bar : 0, 0x1000);
            }
        };
    }
    // 00:1f.3 SMBus (ICH9 / Lynx Point)
    {
        Function& f = desktop ? add(0, 31, 3, 0x8086, 0x8C22, 0x0C050005) : add(0, 31, 3, 0x8086, 0x2930, 0x0C050002);
        set_bar(f, 4, 0x40, true, false);
        f.cfg[0x3D] = 1;
    }
}

PciHost::Function& PciHost::add(uint32_t bus, uint32_t dev, uint32_t fn, uint16_t vendor, uint16_t device, uint32_t class_rev) {
    Function f;
    f.bdf = (bus << 8) | (dev << 3) | fn;
    std::memcpy(&f.cfg[0x00], &vendor, 2);
    std::memcpy(&f.cfg[0x02], &device, 2);
    wr32(&f.cfg[0x08], class_rev);
    f.cfg[0x06] = 0x00;
    f.cfg[0x07] = 0x02;   // DEVSEL medium
    f.wmask[0x04] = 0x47;
    f.wmask[0x05] = 0x05;
    f.wmask[0x0C] = 0xFF;   // cache line size
    f.wmask[0x0D] = 0xFF;   // latency timer
    f.wmask[0x3C] = 0xFF;   // interrupt line
    fns_.push_back(f);
    return fns_.back();
}

void PciHost::set_bar(Function& f, int n, uint32_t size, bool io, bool prefetch) {
    f.bar_size[n] = size;
    f.bar_io[n] = io;
    const int off = 0x10 + n * 4;
    uint32_t v = io ? 1u : (prefetch ? 8u : 0u);
    wr32(&f.cfg[off], v);
    const uint32_t mask = ~(size - 1) & (io ? 0xFFFFFFFCu : 0xFFFFFFF0u);
    wr32(&f.wmask[off], mask);
}

PciHost::Function* PciHost::find(uint32_t bdf) {
    for (auto& f : fns_) if (f.bdf == bdf) return &f;
    return nullptr;
}

uint32_t PciHost::cfg_read(uint32_t bdf, uint32_t reg, int size) {
    Function* f = find(bdf);
    uint32_t v = static_cast<uint32_t>(mask_for(size));
    if (f && reg + static_cast<uint32_t>(size) <= 0x100) {   // conventional devices: no extended space
        v = 0;
        std::memcpy(&v, &f->cfg[reg], static_cast<size_t>(size));
    }
    if (m_.verbose() >= 3)
        std::fprintf(stderr, "[x86] pci read  %02x:%02x.%x reg 0x%03x size %d -> 0x%x\n", bdf >> 8, (bdf >> 3) & 31, bdf & 7,
                     reg, size, v);
    return v;
}

void PciHost::cfg_write(uint32_t bdf, uint32_t reg, int size, uint32_t v) {
    if (m_.verbose() >= 3)
        std::fprintf(stderr, "[x86] pci write %02x:%02x.%x reg 0x%03x size %d <- 0x%x\n", bdf >> 8, (bdf >> 3) & 31, bdf & 7,
                     reg, size, v);
    Function* f = find(bdf);
    if (!f || reg >= 0x100) return;
    for (int k = 0; k < size; ++k) {
        const uint32_t r = (reg + static_cast<uint32_t>(k)) & 0xFF;
        const uint8_t b = static_cast<uint8_t>(v >> (8 * k));
        f->cfg[r] = static_cast<uint8_t>((f->cfg[r] & ~f->wmask[r]) | (b & f->wmask[r]));
    }
    if (f->on_write) f->on_write(*this, *f, reg & 0xFC);
}

uint64_t PciHost::read(Cpu*, uint64_t port, int size) {
    if (port >= 0xCF8 && port < 0xCFC) {
        if (port == 0xCF8 && size == 4) return addr_;
        return 0xFF;   // 0xCF9 reset control reads as 0
    }
    if (!(addr_ & 0x80000000u)) return mask_for(size);
    const uint32_t bdf = (addr_ >> 8) & 0xFFFF;
    const uint32_t reg = (addr_ & 0xFC) + static_cast<uint32_t>(port - 0xCFC);
    return cfg_read(bdf, reg, size);
}

void PciHost::write(Cpu*, uint64_t port, int size, uint64_t value) {
    if (port >= 0xCF8 && port < 0xCFC) {
        if (port == 0xCF8 && size == 4) { addr_ = static_cast<uint32_t>(value) & 0x80FFFFFC; return; }
        if (port == 0xCF9 && size == 1) {
            if ((value & 0x04) && (value & 0x02)) m_.request_reset("reset control register 0xCF9");
            return;
        }
        return;
    }
    if (!(addr_ & 0x80000000u)) return;
    const uint32_t bdf = (addr_ >> 8) & 0xFFFF;
    const uint32_t reg = (addr_ & 0xFC) + static_cast<uint32_t>(port - 0xCFC);
    cfg_write(bdf, reg, size, static_cast<uint32_t>(value));
}

uint64_t PciEcam::read(Cpu*, uint64_t offset, int size) {
    if (size > 4) {
        const uint64_t lo = read(nullptr, offset, 4);
        return lo | (read(nullptr, offset + 4, 4) << 32);
    }
    return host_.cfg_read(static_cast<uint32_t>(offset >> 12), static_cast<uint32_t>(offset & 0xFFF), size);
}

void PciEcam::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    if (size > 4) {
        write(nullptr, offset, 4, value & 0xFFFFFFFFu);
        write(nullptr, offset + 4, 4, value >> 32);
        return;
    }
    host_.cfg_write(static_cast<uint32_t>(offset >> 12), static_cast<uint32_t>(offset & 0xFFF), size, static_cast<uint32_t>(value));
}

// ===========================================================================
// Register file

uint64_t RegisterFile::read(Cpu*, uint64_t offset, int size) {
    if (offset + static_cast<uint64_t>(size) > regs_.size()) return mask_for(size);
    uint64_t v = 0;
    std::memcpy(&v, &regs_[offset], static_cast<size_t>(size));
    return v;
}

void RegisterFile::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    if (offset + static_cast<uint64_t>(size) > regs_.size()) return;
    std::memcpy(&regs_[offset], &value, static_cast<size_t>(size));
}

// ===========================================================================
// HPET

Hpet::Hpet(Machine& m) : m_(m) {
    for (int k = 0; k < TIMERS; ++k) {
        t_[k].config = (1ull << 4) | (1ull << 5) | (0x00F00000ull << 32);   // periodic capable, 64-bit, routes 20-23
        t_[k].comparator = ~0ull;
    }
    t_[0].config |= 0x00000004ull << 32;   // also route to pin 2
}

uint64_t Hpet::counter(uint64_t now) const {
    if (!(config_ & 1)) return counter_base_;
    return counter_base_ + (m_.ticks_at(now, HZ) - m_.ticks_at(enable_cycle_, HZ));
}

void Hpet::reschedule() {
    deadline_ = UINT64_MAX;
    if (!(config_ & 1)) return;
    const uint64_t now = m_.now();
    const uint64_t cnt = counter(now);
    for (int k = 0; k < TIMERS; ++k) {
        const Timer& t = t_[k];
        if (!(t.config & 4)) continue;
        if (t.comparator < cnt) continue;
        const uint64_t tick = m_.ticks_at(enable_cycle_, HZ) + (t.comparator - counter_base_);
        deadline_ = std::min(deadline_, m_.cycle_of_tick(tick, HZ));
    }
    m_.kick();
}

void Hpet::advance(uint64_t now) {
    if (now < deadline_) return;
    const uint64_t cnt = counter(now);
    for (int k = 0; k < TIMERS; ++k) {
        Timer& t = t_[k];
        if (!(t.config & 4) || t.comparator > cnt) continue;
        isr_ |= 1ull << k;
        uint32_t irq;
        if ((config_ & 2) && k < 2) irq = (k == 0) ? 0 : 8;
        else irq = static_cast<uint32_t>((t.config >> 9) & 0x1F);
        m_.pulse_irq(irq);
        if ((t.config & 8) && t.period) {
            const uint64_t missed = (cnt - t.comparator) / t.period + 1;
            t.comparator += missed * t.period;
        } else {
            t.comparator = ~0ull;   // one-shot: fire once
        }
    }
    reschedule();
}

uint64_t Hpet::read(Cpu*, uint64_t offset, int size) {
    uint64_t v = 0;
    const uint64_t reg = offset & ~7ull;
    switch (reg) {
    case 0x000: v = (69841279ull << 32) | (0x8086ull << 16) | (1u << 15) | (1u << 13) | ((TIMERS - 1) << 8) | 1; break;
    case 0x010: v = config_; break;
    case 0x020: v = isr_; break;
    case 0x0F0: v = counter(m_.now()); break;
    default:
        if (reg >= 0x100 && reg < 0x100 + 0x20 * TIMERS) {
            const Timer& t = t_[(reg - 0x100) / 0x20];
            switch ((reg - 0x100) % 0x20) {
            case 0x00: v = t.config; break;
            case 0x08: v = t.comparator; break;
            default: v = 0; break;
            }
        }
        break;
    }
    return (v >> ((offset & 7) * 8)) & mask_for(size);
}

void Hpet::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const uint64_t reg = offset & ~7ull;
    const int shift = static_cast<int>((offset & 7) * 8);
    auto merge = [&](uint64_t old) {
        const uint64_t mask = mask_for(size) << shift;
        return (old & ~mask) | ((value << shift) & mask);
    };
    switch (reg) {
    case 0x010: {
        const uint64_t now = m_.now();
        const uint64_t cnt = counter(now);
        const uint64_t nv = merge(config_) & 3;
        if ((nv & 1) && !(config_ & 1)) { counter_base_ = cnt; enable_cycle_ = now; }
        if (!(nv & 1) && (config_ & 1)) counter_base_ = cnt;
        config_ = nv;
        break;
    }
    case 0x020: isr_ &= ~merge(0); break;
    case 0x0F0:
        counter_base_ = merge(counter(m_.now()));
        enable_cycle_ = m_.now();
        break;
    default:
        if (reg >= 0x100 && reg < 0x100 + 0x20 * TIMERS) {
            Timer& t = t_[(reg - 0x100) / 0x20];
            switch ((reg - 0x100) % 0x20) {
            case 0x00: {
                const uint64_t ro = t.config & ((1ull << 4) | (1ull << 5) | (0xFFFFFFFFull << 32));
                t.config = (merge(t.config) & 0x3F4E) | ro;
                break;
            }
            case 0x08: {
                const uint64_t v = merge(t.comparator);
                if ((t.config & 8) && (t.config & (1ull << 6))) {
                    t.comparator = v;
                    t.config &= ~(1ull << 6);
                } else if (t.config & 8) {
                    t.period = v;
                    t.comparator = counter(m_.now()) + v;
                } else {
                    t.comparator = v;
                }
                if ((t.config & 8) && !t.period) t.period = v;
                break;
            }
            default: break;
            }
        }
        break;
    }
    reschedule();
}

// ===========================================================================
// ACPI PM

uint64_t AcpiPm::read(Cpu*, uint64_t offset, int size) {
    if (offset >= 0x08 && offset < 0x0C) {   // PM timer: 24-bit at 3.579545 MHz
        const uint32_t t = static_cast<uint32_t>(m_.ticks_at(m_.now(), 3579545) & 0xFFFFFF);
        return extract(t, offset, size);
    }
    if (offset + static_cast<uint64_t>(size) > sizeof(regs_)) return mask_for(size);
    uint64_t v = 0;
    std::memcpy(&v, &regs_[offset], static_cast<size_t>(size));
    return v;
}

void AcpiPm::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    if (offset + static_cast<uint64_t>(size) > sizeof(regs_)) return;
    if (offset == 0x00 || offset == 0x01 || offset == 0x64 || offset == 0x66 || (offset >= 0x34 && offset < 0x38)) {
        // status registers: write 1 to clear
        uint64_t cur = 0;
        std::memcpy(&cur, &regs_[offset], static_cast<size_t>(size));
        cur &= ~value;
        std::memcpy(&regs_[offset], &cur, static_cast<size_t>(size));
        return;
    }
    if (offset == 0x04 || offset == 0x05) {   // PM1_CNT: SLP_EN with S5 powers off
        uint16_t cnt = 0;
        std::memcpy(&cnt, &regs_[4], 2);
        std::memcpy(reinterpret_cast<uint8_t*>(&cnt) + (offset - 4), &value, static_cast<size_t>(std::min(size, 2)));
        if ((cnt & 0x2000) && ((cnt >> 10) & 7) == 5) {
            m_.request_stop();
            return;
        }
        cnt &= ~0x2000;
        std::memcpy(&regs_[4], &cnt, 2);
        return;
    }
    std::memcpy(&regs_[offset], &value, static_cast<size_t>(size));
}

// ===========================================================================
// Misc ports

uint64_t MiscPorts::read(Cpu*, uint64_t port, int size) {
    switch (port) {
    case 0x80: return post_;
    case 0x92: return p92_;
    case 0x60: return 0;
    case 0x64: return 0x1C;
    case 0x402: case 0xE9: return 0xE9;
    default: return mask_for(size);
    }
}

void MiscPorts::write(Cpu*, uint64_t port, int, uint64_t value) {
    const uint8_t v = static_cast<uint8_t>(value);
    switch (port) {
    case 0x80: post_ = v; break;
    case 0x92:
        if ((v & 1) && !(p92_ & 1)) m_.request_reset("port 0x92 fast reset");
        p92_ = v & ~1;
        break;
    case 0x64:
        if (v == 0xFE) m_.request_reset("keyboard controller reset");
        break;
    case 0x402: case 0xE9:
        std::fputc(v, stderr);
        break;
    default: break;
    }
}

} // namespace rtos_sim::x86

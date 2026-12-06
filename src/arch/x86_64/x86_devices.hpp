#pragma once
// PC platform devices: local APIC, IOAPIC, 8259 PIC, 8254 PIT, CMOS RTC,
// 16550 UART, PCI host (Q35-style functions), HPET, ACPI PM / TCO and simple
// register files for chipset ranges.

#include "x86_internal.hpp"

#include <atomic>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace rtos_sim::x86 {

// ---------------------------------------------------------------------------
class LocalApic : public Device, public TimedDevice {
public:
    LocalApic(Machine& m, Cpu& cpu);
    const char* name() const override { return "lapic"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t next_event() const override { return timer_deadline_; }
    void advance(uint64_t now) override;

    void reset(bool bsp);
    // Fixed / lowest-priority interrupt arrives
    void accept(uint8_t vector, bool level);
    // Highest-priority deliverable vector, or -1
    int pending_vector() const;
    // INTA: move vector from IRR to ISR
    void ack(uint8_t vector);
    bool pic_passthrough() const;     // LINT0 programmed as unmasked ExtINT (or APIC disabled)
    uint32_t tpr() const { return tpr_; }
    void set_tpr(uint32_t v) { tpr_ = v & 0xFF; update_pending(); }
    void set_enabled_by_msr(bool en) { hw_enabled_ = en; update_pending(); }
    bool software_enabled() const { return (svr_ & 0x100) != 0; }
    uint32_t id() const { return id_; }
    uint32_t ldr() const { return ldr_; }
    uint32_t dfr() const { return dfr_; }
    bool enabled() const { return hw_enabled_; }
    bool matches_logical(uint8_t dest) const;
    void eoi_level(uint8_t vector);

    std::atomic<bool>* pending_flag() { return &pending_; }
    bool pending() const { return pending_; }

private:
    Machine& m_;
    Cpu& cpu_;
    uint32_t id_ = 0;
    uint32_t tpr_ = 0, ldr_ = 0, dfr_ = 0xFFFFFFFF, svr_ = 0xFF, esr_ = 0;
    uint32_t icr_lo_ = 0, icr_hi_ = 0;
    uint32_t lvt_[7] = {};   // CMCI, timer, thermal, perf, LINT0, LINT1, error
    uint32_t irr_[8] = {}, isr_[8] = {}, tmr_[8] = {};
    uint32_t timer_initial_ = 0, timer_divide_ = 0;
    uint64_t timer_start_ = 0;            // cycle the current period started
    uint64_t timer_deadline_ = UINT64_MAX;
    bool hw_enabled_ = true;
    std::atomic<bool> pending_{false};

    enum { LVT_CMCI, LVT_TIMER, LVT_THERMAL, LVT_PERF, LVT_LINT0, LVT_LINT1, LVT_ERROR };

    int highest(const uint32_t* bits) const;
    uint32_t ppr() const;
    void update_pending();
    uint32_t divide_shift() const;
    uint64_t ticks_hz() const;
    uint32_t current_count() const;
    void arm_timer(uint64_t start);
    void send_ipi();
};

// ---------------------------------------------------------------------------
class IoApic : public Device {
public:
    explicit IoApic(Machine& m) : m_(m) { reset(); }
    const char* name() const override { return "ioapic"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    void reset();
    void set_irq(uint32_t pin, bool level);
    void eoi(uint8_t vector);

private:
    static constexpr int PINS = 24;
    Machine& m_;
    uint32_t sel_ = 0, id_ = 0;
    uint64_t redir_[PINS] = {};
    bool line_[PINS] = {};
    void service(int pin);
};

// ---------------------------------------------------------------------------
class Pic8259 : public Device {
public:
    explicit Pic8259(Machine& m) : m_(m) { reset(); }
    const char* name() const override { return "pic"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;     // offset = port
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    void reset();
    void set_irq(int irq, bool level);
    bool has_interrupt() const;
    uint8_t ack();

private:
    struct Chip {
        uint8_t irr = 0, isr = 0, imr = 0xFF, elcr = 0;
        uint8_t vector_base = 0, icw_step = 0, icw4_needed = 0, read_isr = 0;
        uint8_t lines = 0;
        bool auto_eoi = false, special_mask = false, poll = false;
        int priority_add = 0;
    };
    Machine& m_;
    Chip chip_[2];
    int highest(const Chip& c, uint8_t mask) const;
    int pending_irq(int n) const;
    void update();
    uint8_t read_chip(int n, int port);
    void write_chip(int n, int port, uint8_t v);
    void set_chip_irq(int n, int irq, bool level);
    uint8_t ack_chip(int n, int irq);
    bool output_ = false;
};

// ---------------------------------------------------------------------------
class Pit8254 : public Device, public TimedDevice {
public:
    static constexpr uint64_t HZ = 1193182;
    explicit Pit8254(Machine& m);
    const char* name() const override { return "pit"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;     // offset = port
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t next_event() const override { return deadline_; }
    void advance(uint64_t now) override;
    bool out2(uint64_t now) const;
    uint8_t port61(uint64_t now) const;
    void write61(uint8_t v);

private:
    struct Channel {
        uint32_t count = 0x10000;       // reload value (0 means 0x10000)
        uint64_t start = 0;             // PIT tick at which counting started
        uint8_t mode = 0, rw = 3, bcd = 0;
        bool gate = true, armed = false;
        uint8_t write_state = 0, read_state = 0;
        uint8_t write_lsb = 0;
        bool latched = false;
        uint16_t latch = 0;
        bool status_latched = false;
        uint8_t status = 0;
        bool null_count = true;
    };
    Machine& m_;
    Channel ch_[3];
    uint8_t p61_ = 0;
    uint64_t deadline_ = UINT64_MAX;
    uint64_t irq_count_ = 0;   // number of IRQ0 periods already signalled

    uint64_t ticks(uint64_t now) const;
    uint16_t counter_value(int n, uint64_t now) const;
    bool output(int n, uint64_t now) const;
    void load_count(int n, uint32_t v);
    void reschedule();
};

// ---------------------------------------------------------------------------
class CmosRtc : public Device {
public:
    explicit CmosRtc(Machine& m);
    const char* name() const override { return "rtc"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    bool nmi_masked() const { return nmi_mask_; }

private:
    Machine& m_;
    uint8_t index_ = 0;
    bool nmi_mask_ = false;
    uint8_t ram_[128] = {};
    int64_t base_time_ = 0;   // host epoch seconds at simulation start
    uint8_t time_reg(int reg) const;
};

// ---------------------------------------------------------------------------
class Uart16550 : public Device, public TimedDevice {
public:
    Uart16550(Machine& m, int irq, const std::string& log_path, bool use_stdin);
    ~Uart16550() override;
    const char* name() const override { return "uart"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t next_event() const override { return poll_deadline_; }
    void advance(uint64_t now) override;
    void inject(const std::string& s);      // queue input bytes
    // Hold all input until the guest has printed this text (e.g. the shell prompt)
    void hold_input_until(const std::string& text);
    uint64_t bytes_out() const { return bytes_out_; }
    uint64_t bytes_in() const { return bytes_in_; }
    uint64_t bytes_discarded() const { return bytes_discarded_; }
    void flush();

private:
    Machine& m_;
    int irq_;
    uint8_t ier_ = 0, iir_ = 1, lcr_ = 0, mcr_ = 0, lsr_ = 0x60, msr_ = 0xB0, scr_ = 0, fcr_ = 0;
    uint16_t divisor_ = 1;
    bool thr_ipending_ = false;
    bool irq_line_ = false;
    std::deque<uint8_t> rx_;
    std::FILE* log_ = nullptr;
    uint64_t bytes_out_ = 0, bytes_in_ = 0, bytes_discarded_ = 0;
    uint64_t poll_deadline_ = UINT64_MAX;
    std::string out_buf_;
    std::string wait_for_;                  // input gate (empty = open)
    std::string out_tail_;

    // host stdin reader
    std::mutex in_mutex_;
    std::deque<uint8_t> in_queue_;
    std::atomic<bool> in_ready_{false};
    std::thread reader_;
    bool use_stdin_ = false;

    void update_irq();
    void pull_input();
    void emit(uint8_t ch);
};

// ---------------------------------------------------------------------------
// PCI configuration space (CF8/CFC) with fixed bus-0 functions
class PciHost : public Device {
public:
    explicit PciHost(Machine& m, bool desktop);
    const char* name() const override { return "pci"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;     // offset = port
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    bool wide_io() const override { return true; }
    uint32_t cfg_read(uint32_t bdf, uint32_t reg, int size);
    void cfg_write(uint32_t bdf, uint32_t reg, int size, uint32_t v);

    struct Function {
        uint32_t bdf = 0;
        uint8_t cfg[256] = {};
        uint8_t wmask[256] = {};
        uint32_t bar_size[6] = {};
        bool bar_io[6] = {};
        std::function<void(PciHost&, Function&, uint32_t reg)> on_write;
    };
    Function* find(uint32_t bdf);
    std::vector<Function>& functions() { return fns_; }
    Machine& machine() { return m_; }

private:
    Machine& m_;
    uint32_t addr_ = 0;
    std::vector<Function> fns_;
    Function& add(uint32_t bus, uint32_t dev, uint32_t fn, uint16_t vendor, uint16_t device, uint32_t class_rev);
    static void set_bar(Function& f, int n, uint32_t size, bool io, bool prefetch);
};

// PCI Express enhanced configuration window (ECAM / MMCONFIG):
// offset = bus << 20 | dev << 15 | fn << 12 | register
class PciEcam : public Device {
public:
    explicit PciEcam(PciHost& host) : host_(host) {}
    const char* name() const override { return "ecam"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    PciHost& host_;
};

// ---------------------------------------------------------------------------
// Plain read/write register block with optional read-only masks
class RegisterFile : public Device {
public:
    RegisterFile(const char* name, size_t size) : name_(name), regs_(size, 0) {}
    const char* name() const override { return name_; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    void poke32(size_t off, uint32_t v) { std::memcpy(&regs_[off], &v, 4); }
    uint32_t peek32(size_t off) const { uint32_t v; std::memcpy(&v, &regs_[off], 4); return v; }

private:
    const char* name_;
    std::vector<uint8_t> regs_;
};

// ---------------------------------------------------------------------------
class Hpet : public Device, public TimedDevice {
public:
    static constexpr uint64_t HZ = 14318180;
    explicit Hpet(Machine& m);
    const char* name() const override { return "hpet"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t next_event() const override { return deadline_; }
    void advance(uint64_t now) override;

private:
    static constexpr int TIMERS = 3;
    Machine& m_;
    uint64_t config_ = 0, isr_ = 0;
    uint64_t counter_base_ = 0;     // counter value when last enabled / written
    uint64_t enable_cycle_ = 0;     // cycle at which counter_base_ applied
    struct Timer { uint64_t config = 0, comparator = 0, period = 0; };
    Timer t_[TIMERS];
    uint64_t deadline_ = UINT64_MAX;
    uint64_t counter(uint64_t now) const;
    void reschedule();
};

// ---------------------------------------------------------------------------
// ACPI PM timer / PM1 / TCO I/O block at PMBASE
class AcpiPm : public Device {
public:
    explicit AcpiPm(Machine& m) : m_(m) {}
    const char* name() const override { return "acpi-pm"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    bool wide_io() const override { return true; }

private:
    Machine& m_;
    uint8_t regs_[0x80] = {};
};

// ---------------------------------------------------------------------------
// POST code port, debug console (0x402 / 0xE9), port 0x92, reset control 0xCF9
class MiscPorts : public Device {
public:
    explicit MiscPorts(Machine& m) : m_(m) {}
    const char* name() const override { return "misc"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    Machine& m_;
    uint8_t p92_ = 0, cf9_ = 0, post_ = 0;
};

} // namespace rtos_sim::x86

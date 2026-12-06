#pragma once
// Devices of the AArch64 "virt" board: GICv2 (+ v2m MSI frame), the per-core
// generic timers, PL011 UART, PL031 RTC, the PCIe host bridge (ECAM) and the
// glue that plugs a network controller model into it.

#include "arch/aarch64/a64_machine.hpp"
#include "core/serial_console.hpp"
#include "net/net_backend.hpp"
#include "net/nic.hpp"

#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace rtos_sim::a64 {

// ---------------------------------------------------------------------------
// GICv2: distributor (this object) and the banked CPU interface (cpu_interface())

class Gicv2 : public Device {
public:
    static constexpr uint32_t NUM_IRQS = 288;   // 32 private + 256 SPIs, as QEMU's virt board
    static constexpr uint32_t WORDS = NUM_IRQS / 32;

    Gicv2(Machine& m, uint32_t num_cpus);
    const char* name() const override { return "gic-dist"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    Device& cpu_interface() { return cpuif_; }

    // Interrupt inputs: SPIs (intid >= 32), a core's PPIs, and edge pulses (MSI)
    void set_level(uint32_t intid, bool level);
    void set_ppi(uint32_t cpu, uint32_t intid, bool level);
    void pulse(uint32_t intid);
    void dump(std::FILE* out) const;

private:
    class CpuInterface : public Device {
    public:
        explicit CpuInterface(Gicv2& g) : g_(g) {}
        const char* name() const override { return "gic-cpu"; }
        uint64_t read(Cpu* cpu, uint64_t offset, int size) override { return g_.cpu_read(cpu, offset, size); }
        void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override { g_.cpu_write(cpu, offset, size, value); }

    private:
        Gicv2& g_;
    };

    struct Active {
        uint32_t intid;
        uint8_t prio;
    };
    struct Bank {   // per core: SGIs and PPIs, CPU interface state
        uint32_t enabled = 0xFFFF, pending = 0, active = 0, level = 0, edge = 0xFFFF;
        uint8_t prio[32] = {};
        uint8_t sgi_src[16] = {};   // pending SGIs by source core
        uint8_t sgi_active_src[16] = {};
        uint32_t ctlr = 0, pmr = 0, bpr = 2, abpr = 3;
        std::vector<Active> stack;   // acknowledged, priority not yet dropped
    };

    Machine& m_;
    uint32_t ncpu_;
    CpuInterface cpuif_;
    uint32_t ctlr_ = 0;
    uint32_t enabled_[WORDS] = {}, pending_[WORDS] = {}, active_[WORDS] = {}, level_[WORDS] = {}, edge_[WORDS] = {},
             group_[WORDS] = {};
    uint8_t prio_[NUM_IRQS] = {};
    uint8_t targets_[NUM_IRQS] = {};
    std::vector<Bank> banks_;

    uint64_t cpu_read(Cpu* cpu, uint64_t offset, int size);
    void cpu_write(Cpu* cpu, uint64_t offset, int size, uint64_t value);
    uint32_t dist_read32(uint32_t cpu, uint32_t off);
    void dist_write32(uint32_t cpu, uint32_t off, uint32_t v);
    uint8_t dist_read8(uint32_t cpu, uint32_t off);
    void dist_write8(uint32_t cpu, uint32_t off, uint8_t v);
    uint8_t priority(uint32_t cpu, uint32_t intid) const { return intid < 32 ? banks_[cpu].prio[intid] : prio_[intid]; }
    // highest priority pending interrupt for a core (1023: none)
    uint32_t best_pending(uint32_t cpu, uint8_t& prio) const;
    uint32_t running_priority(uint32_t cpu) const;
    uint32_t acknowledge(uint32_t cpu);
    void end_of_interrupt(uint32_t cpu, uint32_t value, bool drop, bool deactivate);
    void deactivate(uint32_t cpu, uint32_t intid, uint32_t src);
    void send_sgi(uint32_t from, uint32_t value);
    void update();
};

// GICv2m MSI frame: a write of an INTID to MSI_SETSPI_NS pulses that SPI
class Gicv2m : public Device {
public:
    static constexpr uint32_t BASE_INTID = 80, NUM_SPIS = 64;
    explicit Gicv2m(Gicv2& gic) : gic_(gic) {}
    const char* name() const override { return "gicv2m"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    Gicv2& gic_;
};

// ---------------------------------------------------------------------------
// EL1 physical (PPI 30) and virtual (PPI 27) timers of every core

class CoreTimers : public TimedDevice {
public:
    static constexpr uint32_t PPI_PHYS = 30, PPI_VIRT = 27;
    explicit CoreTimers(Machine& m);
    // CNTx_CTL_EL0 as read (ISTATUS computed)
    uint64_t ctl(const Cpu& c, bool virt) const;
    // after a write to the core's timer registers (evaluated at the core's time)
    void update(Cpu& c);
    uint64_t next_event() const override { return next_; }
    void advance(uint64_t now) override;

private:
    Machine& m_;
    std::vector<uint64_t> deadline_;   // [cpu * 2 + virt]: cycle at which the output rises
    uint64_t next_ = UINT64_MAX;
    void evaluate(Cpu& c, bool virt, uint64_t at);
    void recompute();
};

// ---------------------------------------------------------------------------
// PL011 UART (QEMU's model: RX interrupt at one character, TX always ready)

class Pl011 : public Device {
public:
    Pl011(Machine& m, uint32_t spi, const std::string& log_path, bool use_stdin);
    const char* name() const override { return "pl011"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    core::SerialConsole& console() { return con_; }
    void poll();   // host input into the receive FIFO

private:
    Machine& m_;
    uint32_t spi_;
    core::SerialConsole con_;
    std::deque<uint8_t> rx_;
    uint32_t lcr_ = 0, cr_ = 0x300, ifls_ = 0x12, imsc_ = 0, ris_ = 0, ibrd_ = 0, fbrd_ = 0, ilpr_ = 0, dmacr_ = 0;
    bool line_ = false;
    size_t depth() const { return (lcr_ & 0x10) ? 16 : 1; }
    void update();
};

// PL031 real-time clock (seconds since the epoch; no alarm interrupt)
class Pl031 : public Device {
public:
    explicit Pl031(Machine& m);
    const char* name() const override { return "pl031"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    Machine& m_;
    int64_t offset_ = 0;   // RTC seconds = offset_ + simulated seconds
    uint32_t mr_ = 0, imsc_ = 0, ris_ = 0;
    uint32_t now_seconds() const;
};

// ---------------------------------------------------------------------------
// PCI Express host bridge (QEMU gpex): configuration space of bus 0

class PciHost {
public:
    explicit PciHost(Machine& m);
    struct Function {
        uint32_t devfn = 0;
        uint8_t cfg[256] = {};
        uint8_t wmask[256] = {};
        std::function<void(Function&, uint32_t reg)> on_write;
    };
    Function& add(uint32_t dev, uint32_t fn, uint16_t vendor, uint16_t device, uint32_t class_rev);
    static void set_bar(Function& f, int n, uint32_t size, bool io);
    Function* find(uint32_t devfn);
    uint32_t cfg_read(uint32_t bus, uint32_t devfn, uint32_t reg, int size);
    void cfg_write(uint32_t bus, uint32_t devfn, uint32_t reg, int size, uint32_t v);

private:
    Machine& m_;
    std::vector<std::unique_ptr<Function>> fns_;
};

// ECAM window: offset = bus << 20 | devfn << 12 | register
class PciEcam : public Device {
public:
    explicit PciEcam(PciHost& host) : host_(host) {}
    const char* name() const override { return "pcie-ecam"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    PciHost& host_;
};

// ---------------------------------------------------------------------------
// Network controller on the PCIe bus: BARs, DMA, INTx and simulated time

class NicDevice : public Device, public TimedDevice, public net::NicHost {
public:
    NicDevice(Machine& m, PciHost::Function& fn, const std::string& model, uint32_t spi,
              std::unique_ptr<net::Backend> backend, const uint8_t mac[6]);
    ~NicDevice() override;
    NicDevice(const NicDevice&) = delete;
    NicDevice& operator=(const NicDevice&) = delete;

    const char* name() const override { return info_.name; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

    uint64_t next_event() const override;
    void advance(uint64_t now) override;

    bool dma_read(uint64_t addr, void* dst, size_t n) override;
    bool dma_write(uint64_t addr, const void* src, size_t n) override;
    void set_irq(bool level) override;
    uint64_t now_ns() const override;

    bool open_capture(const std::string& path, std::string& error);
    void print_statistics(std::FILE* out) const { nic_->print_statistics(out); }

private:
    class IoWindow : public Device {
    public:
        explicit IoWindow(NicDevice& n) : n_(n) {}
        const char* name() const override { return "nic-io"; }
        uint64_t read(Cpu*, uint64_t off, int size) override { return n_.nic_->io_read(static_cast<uint32_t>(off), size); }
        void write(Cpu*, uint64_t off, int size, uint64_t v) override {
            n_.nic_->io_write(static_cast<uint32_t>(off), size, static_cast<uint32_t>(v));
        }

    private:
        NicDevice& n_;
    };

    Machine& m_;
    PciHost::Function& fn_;
    net::NicPciInfo info_;
    uint32_t spi_;
    std::unique_ptr<net::Backend> backend_;
    net::PcapWriter pcap_;
    std::unique_ptr<net::Nic> nic_;
    IoWindow io_;

    void bars_changed();
};

} // namespace rtos_sim::a64

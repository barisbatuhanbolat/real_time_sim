#pragma once
// Devices of the AArch64 boards: the GIC (v2 + v2m MSI frame for virt, v3 for
// imx95), the per-core generic timers, the UARTs (PL011, NXP LPUART), the PL031
// RTC, the i.MX95 SCMI channel, the PCIe host bridge (ECAM) and the glue that
// plugs a network controller model into it.

#include "arch/aarch64/a64_machine.hpp"
#include "core/serial_console.hpp"
#include "net/net_backend.hpp"
#include "net/nic.hpp"

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace rtos_sim::a64 {

// ---------------------------------------------------------------------------
// GIC. The distributor is this object. The CPU interface is, for GICv2, the
// memory-mapped cpu_interface(); for GICv3 the ICC_* system registers
// (icc_read / icc_write), with the per-core SGI / PPI registers in the
// redistributors(). The GICv3 model has one security state (GICD_CTLR.DS = 1),
// affinity routing always on, no LPIs / ITS, and treats every interrupt as Group 1.

class Gic : public Device {
public:
    static constexpr uint32_t MAX_IRQS = 1024;   // INTIDs 0..1019
    static constexpr uint32_t MAX_WORDS = MAX_IRQS / 32;
    static constexpr uint64_t REDIST_STRIDE = 0x20000;   // RD_base + SGI_base frames

    // num_irqs: a multiple of 32 (virt: 288, as QEMU)
    Gic(Machine& m, uint32_t num_cpus, int version, uint32_t num_irqs);
    int version() const { return version_; }
    const char* name() const override { return version_ == 3 ? "gicv3-dist" : "gic-dist"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    Device& cpu_interface() { return cpuif_; }     // GICv2
    Device& redistributors() { return redist_; }   // GICv3: num_cpus * REDIST_STRIDE bytes
    // GICv3 ICC_*_EL1 registers; false: not one of them (or not a GICv3)
    bool icc_read(Cpu& c, uint32_t key, uint64_t& value);
    bool icc_write(Cpu& c, uint32_t key, uint64_t value);

    // Interrupt inputs: SPIs (intid >= 32), a core's PPIs, and edge pulses (MSI)
    void set_level(uint32_t intid, bool level);
    void set_ppi(uint32_t cpu, uint32_t intid, bool level);
    void pulse(uint32_t intid);
    void dump(std::FILE* out) const;

private:
    class CpuInterface : public Device {
    public:
        explicit CpuInterface(Gic& g) : g_(g) {}
        const char* name() const override { return "gic-cpu"; }
        uint64_t read(Cpu* cpu, uint64_t offset, int size) override { return g_.cpu_read(cpu, offset, size); }
        void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override { g_.cpu_write(cpu, offset, size, value); }

    private:
        Gic& g_;
    };
    class Redistributors : public Device {
    public:
        explicit Redistributors(Gic& g) : g_(g) {}
        const char* name() const override { return "gicv3-redist"; }
        uint64_t read(Cpu* cpu, uint64_t offset, int size) override { return g_.redist_read(offset, size); }
        void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override { g_.redist_write(offset, size, value); }

    private:
        Gic& g_;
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
        // GICC_CTLR (GICv3: bit 0 / 1 = ICC_IGRPEN0 / 1, bit 9 = ICC_CTLR.EOImode), PMR,
        // BPR (GICv3: ICC_BPR0) and ABPR (GICv3: ICC_BPR1)
        uint32_t ctlr = 0, pmr = 0, bpr = 2, abpr = 3;
        uint32_t cbpr = 0;
        uint32_t waker = 6, pwrr = 0;   // GICR_WAKER (ProcessorSleep, ChildrenAsleep), GICR_PWRR
        std::vector<Active> stack;   // acknowledged, priority not yet dropped
    };

    Machine& m_;
    uint32_t ncpu_;
    int version_;
    uint32_t nirqs_, words_;
    CpuInterface cpuif_;
    Redistributors redist_;
    uint32_t ctlr_ = 0;
    uint32_t enabled_[MAX_WORDS] = {}, pending_[MAX_WORDS] = {}, active_[MAX_WORDS] = {}, level_[MAX_WORDS] = {},
             edge_[MAX_WORDS] = {}, group_[MAX_WORDS] = {};
    uint8_t prio_[MAX_IRQS] = {};
    uint8_t targets_[MAX_IRQS] = {};   // cores an SPI may be delivered to (bit per core)
    uint64_t irouter_[MAX_IRQS] = {};  // GICv3 GICD_IROUTER<n>
    std::vector<Bank> banks_;

    uint64_t cpu_read(Cpu* cpu, uint64_t offset, int size);
    void cpu_write(Cpu* cpu, uint64_t offset, int size, uint64_t value);
    uint64_t redist_read(uint64_t offset, int size);
    void redist_write(uint64_t offset, int size, uint64_t value);
    // sgi_frame: a GICv3 redistributor SGI_base frame access (only the banked registers exist there)
    uint32_t dist_read32(uint32_t cpu, uint32_t off, bool sgi_frame = false);
    void dist_write32(uint32_t cpu, uint32_t off, uint32_t v, bool sgi_frame = false);
    uint8_t dist_read8(uint32_t cpu, uint32_t off, bool sgi_frame = false);
    void dist_write8(uint32_t cpu, uint32_t off, uint8_t v, bool sgi_frame = false);
    bool banked_absent(uint32_t off, bool sgi_frame) const;
    uint8_t priority(uint32_t cpu, uint32_t intid) const { return intid < 32 ? banks_[cpu].prio[intid] : prio_[intid]; }
    // highest priority pending interrupt for a core (1023: none)
    uint32_t best_pending(uint32_t cpu, uint8_t& prio) const;
    uint32_t running_priority(uint32_t cpu) const;
    uint32_t acknowledge(uint32_t cpu);
    void end_of_interrupt(uint32_t cpu, uint32_t value, bool drop, bool deactivate);
    void deactivate(uint32_t cpu, uint32_t intid, uint32_t src);
    void send_sgi(uint32_t from, uint32_t value);              // GICD_SGIR
    void send_sgi_v3(uint32_t from, uint64_t value);           // ICC_SGI1R_EL1
    void raise_sgi(uint32_t from, uint32_t id, uint32_t targets);
    void route(uint32_t intid);                                // targets_ from irouter_
    uint32_t affinity_of(uint32_t cpu) const;                  // Aff3.Aff2.Aff1.Aff0 as in GICR_TYPER[63:32]
    void update();
};

// GICv2m MSI frame: a write of an INTID to MSI_SETSPI_NS pulses that SPI
class Gicv2m : public Device {
public:
    static constexpr uint32_t BASE_INTID = 80, NUM_SPIS = 64;
    explicit Gicv2m(Gic& gic) : gic_(gic) {}
    const char* name() const override { return "gicv2m"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    Gic& gic_;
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
// Console UARTs: the machine moves host input in with poll() and flushes output

class SerialPort : public Device {
public:
    virtual core::SerialConsole& console() = 0;
    virtual void poll() = 0;   // host input into the receive FIFO
};

// PL011 UART (QEMU's model: RX interrupt at one character, TX always ready)

class Pl011 : public SerialPort {
public:
    Pl011(Machine& m, uint32_t spi, const std::string& log_path, bool use_stdin);
    const char* name() const override { return "pl011"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    core::SerialConsole& console() override { return con_; }
    void poll() override;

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

// NXP LPUART (32-bit register layout of i.MX 8 / 9 / 95): transmission is
// instant (TDRE / TC / TXEMPT always set), RDRF / RXEMPT follow the receive FIFO.

class Lpuart : public SerialPort {
public:
    Lpuart(Machine& m, uint32_t spi, const std::string& log_path, bool use_stdin);
    const char* name() const override { return "lpuart"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    core::SerialConsole& console() override { return con_; }
    void poll() override;

private:
    Machine& m_;
    uint32_t spi_;
    core::SerialConsole con_;
    std::deque<uint8_t> rx_;
    uint32_t global_ = 0, pincfg_ = 0, baud_ = 0x0F000004, stat_ = 0, ctrl_ = 0, match_ = 0, modir_ = 0,
             fifo_ = 0, water_ = 0;
    bool line_ = false;
    size_t depth() const { return (fifo_ & 0x08) ? 32 : 1; }   // FIFO.RXFE
    uint32_t stat() const;
    void update();
};

// i.MX95 SCMI channel to the System Manager: the MU (doorbell, general purpose
// interrupt requests in GCR) at +0x0000 and the shared memory (SMT) at +0x1000.
// A doorbell is answered at once: base / clock / power / pin control / i.MX
// protocol requests succeed, clock rates read back what was set (24 MHz otherwise).

class ImxScmi : public Device {
public:
    explicit ImxScmi(Machine& m);
    const char* name() const override { return "imx-scmi"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t messages() const { return messages_; }

private:
    static constexpr uint32_t SMT = 0x1000, SMT_SIZE = 0x1000;
    Machine& m_;
    uint8_t mu_[0x1000] = {};    // MU registers (stored)
    uint8_t smt_[SMT_SIZE] = {};
    std::map<uint32_t, uint64_t> clock_rate_;
    uint64_t messages_ = 0;
    uint32_t smt32(uint32_t off) const;
    void set_smt32(uint32_t off, uint32_t v);
    void doorbell(uint32_t channel);
};

// i.MX95 NETC block (NETCMIX, integrated-endpoint ECAM, ENETC ports and SIs, EMDIO, reset block), as far as the
// GzIS ENETC driver uses it. Registers keep what was written. Active parts: function-level reset in the ECAM
// clears itself, MDIO transactions reach an RTL8211F PHY (C22) or a plain MMD store (C45), command BD rings
// (SI + 0x800) complete at once with success, and the data path: frames on any SI's transmit rings go to the
// network backend, frames from it land in the receive ring of the first enabled SI (ring 0 first). Transmit
// completes at once (no write-back); no MSI-X, checksum offload, VLAN, RSS or MAC filtering tables.
class ImxNetc : public Device, public TimedDevice {
public:
    static constexpr uint64_t BASE = 0x4C800000ull, SIZE = 0x600000ull;
    ImxNetc(Machine& m, bool trace);
    const char* name() const override { return "imx-netc"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t commands() const { return commands_; }
    uint64_t mdio_ops() const { return mdio_ops_; }

    // Network behind the ports: a backend and an optional pcap capture
    bool attach(std::unique_ptr<net::Backend> backend, const std::string& pcap, std::string& error);
    void detach() { backend_.reset(); }
    bool attached() const { return backend_ != nullptr; }
    uint64_t next_event() const override;
    void advance(uint64_t now) override;
    void print_statistics(std::FILE* out) const;

private:
    // RTL8211F: standard registers, page register 0x1F with paged 0x10..0x1E, MMD access through 13/14
    struct Phy {
        uint16_t std[16] = {};
        uint16_t page = 0, mmd_ctrl = 0, mmd_addr[32] = {};
        std::map<uint32_t, uint16_t> paged, mmd;
        void reset();
        uint16_t read(uint32_t reg);
        void write(uint32_t reg, uint16_t v);
    };
    Machine& m_;
    bool trace_;
    std::vector<uint8_t> regs_;
    Phy phy_;
    std::map<uint32_t, uint16_t> c45_ext_, c45_int_;   // MMD stores: external bus, port-internal (PCS) bus
    std::vector<uint32_t> cbdr_;                        // offsets of enabled command BD rings (their MR)
    uint64_t commands_ = 0, mdio_ops_ = 0;

    std::unique_ptr<net::Backend> backend_;
    net::PcapWriter pcap_;
    net::Frame rx_pending_;            // taken from the backend, waiting for receive buffers
    bool have_rx_pending_ = false;
    uint8_t guest_mac_[6] = {};        // source address of the guest's frames: unicast filter
    bool guest_mac_known_ = false;
    uint64_t tx_frames_ = 0, tx_bytes_ = 0, rx_frames_ = 0, rx_bytes_ = 0, rx_filtered_ = 0, rx_missed_ = 0, tx_errors_ = 0;

    uint32_t r32(uint32_t off) const;
    void w32(uint32_t off, uint32_t v);
    int mdio_block(uint32_t off, uint32_t& base) const;   // 0 none, 1 external (EMDIO / port), 2 port internal
    void mdio_access(uint32_t base, int kind, uint32_t reg);
    void run_cbdr(uint32_t mr);
    void run_tx(uint32_t si, uint32_t ring);
    void transmit(net::Frame& f);
    bool rx_ring(uint32_t& base) const;   // receive ring the next frame goes to (its RBMR offset)
    bool rx_room(uint32_t base, size_t bytes) const;
    bool receive(const net::Frame& f);    // false: no room in the receive ring yet
    void poll_rx();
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

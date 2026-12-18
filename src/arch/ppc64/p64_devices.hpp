#pragma once
// T2080 devices: core timers (decrementer / FIT deadlines), the MPIC, the DUART
// blocks and the CCSR register file that holds every other register.

#include "arch/ppc64/p64_machine.hpp"
#include "core/serial_console.hpp"
#include "net/net_backend.hpp"

#include <array>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace rtos_sim::p64 {

// Decrementer and fixed-interval timer deadlines of every core
class CoreTimers : public TimedDevice {
public:
    explicit CoreTimers(Machine& m);
    uint64_t next_event() const override;
    void advance(uint64_t now) override;
    void update(Cpu& c);   // after a change to DEC / TCR / TSR / the timebase of c

private:
    Machine& m_;
    std::vector<uint64_t> deadline_;
};

// ---------------------------------------------------------------------------
// MPIC (OpenPIC with the Freescale extensions), as the GzIS t2080rdb BSP drives
// it: interrupts are acknowledged through IACK (no external proxy), CPU n of the
// MPIC is thread 0 of core n / 2. Mapped at CCSR + 0x40000:
//
//   +0x00040..0x000B0  this processor: IPIDR0-3, CTPR, WHOAMI, IACK, EOI
//   +0x01000  FRR, GCR (+0x20), VIR, PIR, IPIVPR0-3 (+0xA0), SVR (+0xE0)
//   +0x010F0  global timers A (TFRR, GTCCR / GTBCR / GTVPR / GTDR per 0x40), TCR at +0x1300
//   +0x020F0  global timers B
//   +0x10000  source n: VPR at n * 0x20, DR at n * 0x20 + 0x10 (external 0-15, internal 16..)
//   +0x20000  per-CPU registers, 0x1000 apart

class Mpic : public Device, public TimedDevice {
public:
    static constexpr unsigned NUM_SOURCES = 512, NUM_TIMERS = 8, NUM_IPIS = 4, NUM_CPUS = 8;
    static constexpr unsigned SRC_TIMER = NUM_SOURCES, SRC_IPI = NUM_SOURCES + NUM_TIMERS;
    static constexpr unsigned ALL = SRC_IPI + NUM_IPIS;

    explicit Mpic(Machine& m);
    const char* name() const override { return "mpic"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t next_event() const override;
    void advance(uint64_t now) override;

    // level of an external (0-15) / internal (16 + n) source
    void set_source(unsigned src, bool level);
    void dump(std::FILE* out) const;
    uint64_t acks() const { return acks_; }

private:
    struct Source {
        uint32_t vpr = 0x80000000;   // MSK set at reset
        uint32_t dr = 1;
        bool level = false;          // input line (level-sensitive sources)
        bool edge = false;           // latched event (edge sources: timers, IPIs)
    };
    struct Timer {
        uint32_t base = 0x80000000;   // CI set: counting inhibited
        uint64_t start = 0;           // timer tick at which the current count was loaded
        uint64_t fired = 0;           // expiries signalled
        bool running = false;
    };
    Machine& m_;
    std::array<Source, ALL> src_{};
    std::array<Timer, NUM_TIMERS> timer_{};
    std::array<uint32_t, NUM_CPUS> ctpr_{};
    std::array<uint8_t, NUM_CPUS> ipi_pending_{};   // per CPU: IPI n pending
    std::array<std::vector<uint16_t>, NUM_CPUS> in_service_;
    std::array<bool, NUM_CPUS> out_{};
    uint32_t gcr_ = 0, svr_ = 0xFFFF, pir_ = 0, tcr_[2] = {0, 0}, tfrr_[2] = {0, 0};
    uint64_t acks_ = 0;
    std::unordered_map<uint32_t, uint32_t> misc_;   // registers only stored (messages, MSIs, summaries)

    unsigned cpu_of(const Cpu* c) const;
    bool pending(unsigned s, unsigned cpu) const;
    int priority(unsigned s) const { return static_cast<int>((src_[s].vpr >> 16) & 0xF); }
    int best(unsigned cpu) const;                 // source to deliver to cpu, -1 = none
    uint32_t iack(unsigned cpu);
    void eoi(unsigned cpu);
    void update();
    void reset();
    uint64_t timer_hz(unsigned group) const;
    uint64_t ticks_at(unsigned group, uint64_t cycle) const;
    uint64_t cycle_of_tick(unsigned group, uint64_t tick) const;
    uint32_t timer_count(unsigned t, uint64_t now) const;
    uint64_t timer_period(unsigned t) const { return timer_[t].base & 0x7FFFFFFF; }
    uint64_t percpu_read(unsigned cpu, uint32_t off);
    void percpu_write(unsigned cpu, uint32_t off, uint32_t v);
};

// ---------------------------------------------------------------------------
// 16550 channel of a DUART (transmission is instant; THRE interrupt on THR empty)

class UartChannel {
public:
    UartChannel(Machine& m, core::SerialConsole* con) : m_(m), con_(con) {}
    uint8_t read(int reg);
    void write(int reg, uint8_t v);
    void poll();          // host input into the receive FIFO
    bool irq() const { return !(iir_ & 1); }
    uint64_t bytes_out() const { return bytes_out_; }

private:
    Machine& m_;
    core::SerialConsole* con_;
    uint8_t ier_ = 0, iir_ = 1, lcr_ = 0, mcr_ = 0, lsr_ = 0x60, msr_ = 0, scr_ = 0, fcr_ = 0, afr_ = 0, dsr_ = 0;
    uint16_t divisor_ = 0;
    bool thr_ipending_ = false;
    std::deque<uint8_t> rx_;
    uint64_t bytes_out_ = 0;
    void update();
};

// DUART block: channel 0 at +0x500, channel 1 at +0x600, one MPIC source
class Duart : public Device {
public:
    Duart(Machine& m, unsigned mpic_src, core::SerialConsole* con0);
    const char* name() const override { return "duart"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    void poll();
    void update_irq();

private:
    Machine& m_;
    unsigned src_;
    UartChannel ch_[2];
    bool line_ = false;
};

// ---------------------------------------------------------------------------
// IFC (integrated flash controller) with the board's NAND flash on chip select 1,
// configured as U-Boot leaves it (CSPR1 0xFF800083: NAND, 8-bit, 64 KiB window at
// 0xF_FF80_0000). The chip is an ONFI 1.0 NAND of 512 MiB: 2048 + 64 byte pages,
// 64 pages per block, 4096 blocks; erased at start unless a NAND image file
// (bsp_config.nand_image) holds what an earlier run left in it.
//
// Writing NANDSEQ_STRT runs the NAND_FIR0-2 instruction sequence at once:
// commands from NAND_FCR0/1, column / row addresses from COLn / ROWn, UA from
// ROW3, data moved between the chip and SRAM buffer (ROW & 3) of the window
// (4 KiB each, main area then spare, at the column), RDSTAT into NAND_FSR[0:7];
// then NAND_EVTER_STAT[OPC], with WPER when a program / erase meets CSPR[WP].
// Interrupt: MPIC source 25. The other IFC registers only hold what was written;
// NOR flash (CS0) is not modelled, the CPLD (CS3) is the Cpld device.
class Ifc : public Device {
public:
    explicit Ifc(Machine& m);
    const char* name() const override { return "ifc"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    Device* window() { return &window_; }   // the NAND chip select's window (the SRAM buffers)
    uint64_t sequences() const { return sequences_; }
    // NAND contents in a file: the blocks that are not erased ("RTSNAND1" header, then block number + data each)
    bool load_nand(const std::string& path, std::string& error);
    bool save_nand(const std::string& path, std::string& error) const;
    bool nand_changed() const { return nand_changed_; }

    static constexpr unsigned NAND_CS = 1;
    static constexpr uint32_t PAGE = 2048, SPARE = 64, PAGES_PER_BLOCK = 64, BLOCKS = 4096;
    static constexpr uint32_t PAGE_FULL = PAGE + SPARE;
    static constexpr uint32_t BUF_STRIDE = 2 * PAGE, BUF_MASK = 3, SRAM_SIZE = 0x10000;

private:
    class Window : public Device {
    public:
        explicit Window(Ifc& ifc) : ifc_(ifc) {}
        const char* name() const override { return "ifc-nand"; }
        uint64_t read(Cpu*, uint64_t offset, int size) override;
        void write(Cpu*, uint64_t offset, int size, uint64_t value) override;

    private:
        Ifc& ifc_;
    };
    enum class Mode : uint8_t { None, Id, Param, Status, ReadSetup, Read, Program, Erase };

    Machine& m_;
    Window window_{*this};
    std::vector<uint32_t> regs_;   // the 8 KiB register block, one entry per word
    std::vector<uint8_t> sram_;
    std::unordered_map<uint32_t, std::vector<uint8_t>> blocks_;   // block -> its pages (main + spare); absent = erased
    std::vector<uint8_t> page_reg_;                                // the chip's page register
    std::array<uint8_t, 256> param_{};                             // ONFI parameter page
    Mode mode_ = Mode::None;
    uint32_t col_ = 0, row_ = 0, pos_ = 0;   // chip: latched column / row, data pointer
    uint8_t addr_byte_ = 0;                  // chip: single address cycle (UA)
    bool fail_ = false, line_ = false;
    uint64_t sequences_ = 0;
    std::vector<uint8_t> unknown_ops_;
    bool nand_changed_ = false;

    uint32_t& reg(uint32_t off) { return regs_[(off & 0x1FFF) >> 2]; }
    void run_sequence();
    void command(uint8_t cmd, bool wp, uint32_t& events);
    uint8_t status(bool wp) const;
    uint8_t data_out(bool wp);
    void data_in(uint8_t v);
    void update_irq();
};

// elo3 DMA engine (DMA1-3 at CCSR + 0x100000 / 0x101000 / 0x102000), eight
// channels: 0-3 at +0x100, 4-7 at +0x400, 0x80 apart; DGSR at +0x300 / +0x600.
// A transfer runs at once when MR[CS] goes to 1 (or, with MR[SRW], when BCR /
// CLNDAR is written): direct mode copies SAR -> DAR for BCR bytes, chaining
// mode walks the link descriptors from CLNDAR (source, destination, next link
// with EOL in bit 0, byte count) to the end of the list. SR collects the
// completion / error bits (write 1 to clear); each channel drives its MPIC source.
class Dma : public Device {
public:
    // mpic_lo / mpic_hi: MPIC sources of channels 0-3 / 4-7
    Dma(Machine& m, unsigned mpic_lo, unsigned mpic_hi) : m_(m), src_lo_(mpic_lo), src_hi_(mpic_hi) {}
    const char* name() const override { return "dma"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t transfers() const { return transfers_; }

private:
    struct Channel {
        std::array<uint32_t, 32> r{};   // registers, one per word of the channel's 0x80 bytes
        bool line = false;
    };
    Machine& m_;
    unsigned src_lo_, src_hi_;
    std::array<Channel, 8> ch_{};
    uint64_t transfers_ = 0;

    static int channel_of(uint32_t off, uint32_t& reg);   // -1: not a channel register
    void start(unsigned c);
    bool copy(uint64_t dst, uint64_t src, uint64_t n);
    void update_irq(unsigned c);
};

// ---------------------------------------------------------------------------
// Board CPLD (IFC chip select 3 at 0xF_FFDF_0000): registers hold what was written;
// bit 7 of offset 0x10 resets the board (the BSP's bsp_reset()), which ends the run
class Cpld : public Device {
public:
    explicit Cpld(Machine& m) : m_(m) {}
    const char* name() const override { return "cpld"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    Machine& m_;
    std::array<uint8_t, 0x1000> regs_{};
};

// ---------------------------------------------------------------------------
// FMan 1 (CCSR + 0x400000) in independent mode, the way the GzIS t2080rdb
// ethernet driver (like U-Boot's) runs it, without QMan / BMan. A port's BMI
// registers name a parameter page in MURAM (Rx: RFQID at +0x60, Tx: TCFQID at
// +0x20) whose mode word is followed by the MURAM offsets of its receive and
// transmit queue descriptors: BD ring base, size, offset_in, offset_out. BDs
// (16 bytes: status, length, buffer address) and buffers are in memory.
// The microcode the driver uploads to IRAM is kept; what it does in independent
// mode is modelled instead:
//   transmit  when software moves TxQD.offset_in, every ready BD up to it goes
//             out and is handed back (READY cleared, offset_out advanced)
//   receive   a frame fills the empty BD(s) at RxQD.offset_in (EMPTY cleared,
//             LAST, length) and offset_in advances; without an empty BD it waits
// mEMACs 1-10 at +0xE0000, 0x2000 apart (command config, station address, soft
// reset); the external MDIO bus at +0xFC000 has an RTL8211E PHY at every
// address, linked at 1 Gb/s full duplex. One network backend sits behind one MAC
// (net_port, default 3: the first RGMII port, /dev/fm0dpaa3); frames the other
// MACs send are dropped. FPM soft reset and BMI / mEMAC busy bits complete at once.
class Fman : public Device, public TimedDevice {
public:
    static constexpr uint64_t SIZE = 0x100000;
    static constexpr uint32_t MURAM_SIZE = 0x60000, IRAM_WORDS = 0x8000;
    static constexpr unsigned NUM_MACS = 10;

    explicit Fman(Machine& m);
    const char* name() const override { return "fman"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t next_event() const override;
    void advance(uint64_t now) override;

    // network behind MAC `mac` (1-10)
    bool attach(std::unique_ptr<net::Backend> backend, unsigned mac, const std::string& pcap, std::string& error);
    bool attached() const { return backend_ != nullptr; }
    void set_trace(bool on) { trace_ = on; }
    void print_statistics(std::FILE* out) const;

private:
    struct Phy {
        uint16_t bmcr = 0x1140, anar = 0x01E1, gbcr = 0x0300, page = 0;
        std::array<uint16_t, 32> other{};
    };
    Machine& m_;
    std::vector<uint8_t> muram_;
    std::vector<uint32_t> iram_;
    uint32_t iadd_ = 0;
    std::unordered_map<uint32_t, uint32_t> regs_;   // every other register: the value written (presets at reset)
    std::array<Phy, 32> phy_{};
    uint32_t mdio_stat_ = 0, mdio_ctl_ = 0, mdio_data_ = 0, mdio_addr_ = 0;
    std::unique_ptr<net::Backend> backend_;
    unsigned net_mac_ = 3;
    net::PcapWriter pcap_;
    net::Frame rx_pending_;
    bool have_rx_pending_ = false;
    bool trace_ = false;
    uint64_t tx_frames_ = 0, tx_bytes_ = 0, tx_other_ = 0, rx_frames_ = 0, rx_bytes_ = 0, rx_filtered_ = 0, rx_missed_ = 0;

    void reset();
    uint32_t reg(uint32_t off) const;
    uint16_t muram16(uint32_t off) const;
    uint32_t muram32(uint32_t off) const;
    void set_muram16(uint32_t off, uint16_t v);
    uint64_t mdio_read(uint32_t off);
    void mdio_write(uint32_t off, uint32_t v);
    uint16_t phy_read(unsigned addr, unsigned r) const;
    void phy_write(unsigned addr, unsigned r, uint16_t v);
    static uint32_t rx_port(unsigned mac);
    static uint32_t tx_port(unsigned mac);
    static uint32_t mac_base(unsigned mac) { return 0xE0000 + (mac - 1) * 0x2000; }
    bool port_on(uint32_t port) const;
    void muram_written(uint32_t off, int size);
    void transmit_ring(unsigned mac);
    void transmit(unsigned mac, net::Frame& f);
    bool rx_slot(uint32_t& qd) const;   // the attached MAC's receive queue, when it can take a frame now
    bool receive(const net::Frame& f);
    void poll_rx();
};

// ---------------------------------------------------------------------------
// Every CCSR register not modelled by a device: reads return the last value
// written (0 at reset), with the reset values of the registers the BSP reads
// (DCFG SVR / RCW status, MPIC timer frequency...) and self-clearing command bits.

class CcsrRegs : public Device {
public:
    explicit CcsrRegs(Machine& m);
    const char* name() const override { return "ccsr"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

private:
    Machine& m_;
    std::unordered_map<uint32_t, std::unique_ptr<uint8_t[]>> pages_;   // 4 KiB pages, big-endian bytes
    uint8_t* page(uint32_t off, bool create);
    void preset32(uint32_t off, uint32_t v);
};

} // namespace rtos_sim::p64

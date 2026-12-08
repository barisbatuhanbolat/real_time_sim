#pragma once
// AArch64 boards.
//
// "virt": QEMU's virt board, as built for the GzIS qemu_arm BSP
// (-M virt,gic-version=2,virtualization=on -cpu cortex-a72):
//
//   0x08000000  GICv2 distributor        0x08010000  GICv2 CPU interface
//   0x08020000  GICv2m MSI frame         0x09000000  PL011 UART (SPI 1)
//   0x09010000  PL031 RTC (SPI 2)        0x10000000  PCIe MMIO window
//   0x3EFF0000  PCIe I/O window          0x3F000000  PCIe ECAM (low)
//   0x40000000  RAM                      0x4010000000 PCIe ECAM (high)
//
// PCI INTA..INTD of slot s, pin p reach SPI 3 + (s + p) % 4.
//
// "imx95": NXP i.MX95 as the GzIS imx95verdin BSP (Toradex Verdin iMX95) uses it,
// up to 6 Cortex-A55 cores (MPIDR Aff1 = core number), 24 MHz generic timer:
//
//   0x44380000  LPUART1 console (SPI 19)  0x445B0000  MU: SCMI doorbell to the System Manager
//   0x445B1000  SCMI shared memory        0x48000000  GICv3 (GIC-700) distributor
//   0x48060000  GICv3 redistributors, 128 KiB per core
//   0x80000000  DDR
//
//   0x4C800000  NETC: ENETC ports and station interfaces, EMDIO (RTL8211F PHY); frames
//               reach the network backend
//
// The System Manager is modelled only as far as its SCMI answers go; the rest of
// the SoC (clocks, pads, power domains, PCIe, display, GPU) is absent.
//
// Secondary cores start powered off and are brought up with PSCI CPU_ON (SMC or HVC).
//
// Time: every core has a cycle counter (1 instruction = 1 cycle at cpu_hz);
// the generic timer counts at counter_hz. Cores run round-robin in slices of
// `quantum` cycles, cut short at the next device deadline; with every core
// idle the clock jumps to the next event, and in real-time mode simulated
// time never runs ahead of the host clock.

#include "core/host_waiter.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace rtos_sim::a64 {

struct Cpu;
struct CodePage;
class Device;
class Gic;
class Gicv2m;
class SerialPort;
class Pl031;
class ImxScmi;
class ImxNetc;
class PciHost;
class PciEcam;
class NicDevice;
class CoreTimers;

enum class Board : uint8_t { Virt, Imx95 };

struct BoardConfig {
    Board board = Board::Virt;
    uint32_t num_cores = 4;
    uint64_t ram_size = 2048ull << 20;   // RAM at 0x40000000 (virt) / 0x80000000 (imx95)
    uint64_t cpu_hz = 1000000000ull;     // core clock (1 instruction = 1 cycle)
    uint64_t counter_hz = 0;             // generic timer (CNTFRQ_EL0); 0 = the board's (virt 62.5 MHz, imx95 24 MHz)
    uint64_t quantum = 20000;            // cycles per scheduling slice
    bool real_time = true;               // never run ahead of wall-clock time
    bool spin_yield = true;              // polling loops end the core's slice
    std::string serial_log;              // optional copy of the console output
    bool serial_stdin = true;            // feed host stdin to the UART
    std::string serial_input;            // bytes queued for UART input at start
    std::string serial_wait_for;         // hold UART input until the guest prints this
    std::string nic = "e1000";           // virt: PCI network controller at 00:01.0, "e1000", "igb" or "none";
                                         // imx95: "enetc" (the network behind the NETC ports) or "none"
    int verbose = 0;
    bool trace_unknown_io = false;       // report first access to unmapped MMIO (also verbose >= 1)
    bool trace_netc = false;             // imx95: log every NETC register access and MDIO transaction
};

struct RunResult {
    uint64_t cycles = 0;
    uint64_t instructions = 0;
    double wall_ms = 0;
    std::string stop_reason;
    int exit_code = 0;
};

// MMIO device; offsets are relative to the mapped base
class Device {
public:
    virtual ~Device() = default;
    virtual const char* name() const = 0;
    virtual uint64_t read(Cpu* cpu, uint64_t offset, int size) = 0;
    virtual void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) = 0;
};

// Something that needs to run at a point in simulated time
class TimedDevice {
public:
    virtual ~TimedDevice() = default;
    virtual uint64_t next_event() const = 0;   // absolute cycle, UINT64_MAX = none
    virtual void advance(uint64_t now) = 0;    // called once now >= next_event()
};

class Machine {
public:
    // virt
    static constexpr uint64_t RAM_BASE = 0x40000000ull;
    static constexpr uint64_t GICD_BASE = 0x08000000ull, GICC_BASE = 0x08010000ull, GICV2M_BASE = 0x08020000ull;
    static constexpr uint64_t UART_BASE = 0x09000000ull, RTC_BASE = 0x09010000ull;
    static constexpr uint64_t PCIE_MMIO_BASE = 0x10000000ull, PCIE_MMIO_SIZE = 0x2EFF0000ull;
    static constexpr uint64_t PCIE_PIO_BASE = 0x3EFF0000ull, PCIE_PIO_SIZE = 0x10000ull;
    static constexpr uint64_t PCIE_ECAM_LOW = 0x3F000000ull, PCIE_ECAM_LOW_SIZE = 0x1000000ull;
    static constexpr uint64_t PCIE_ECAM_HIGH = 0x4010000000ull, PCIE_ECAM_HIGH_SIZE = 0x10000000ull;
    static constexpr uint32_t SPI_UART = 1, SPI_RTC = 2, SPI_PCIE_INTA = 3;
    // imx95
    static constexpr uint64_t IMX_RAM_BASE = 0x80000000ull;
    static constexpr uint64_t IMX_LPUART1_BASE = 0x44380000ull, IMX_MU_BASE = 0x445B0000ull;
    static constexpr uint64_t IMX_GICD_BASE = 0x48000000ull, IMX_GICR_BASE = 0x48060000ull;
    static constexpr uint32_t IMX_SPI_LPUART1 = 19;
    static constexpr uint32_t IMX_MAX_CORES = 6;

    explicit Machine(const BoardConfig& cfg);
    ~Machine();
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;

    const BoardConfig& config() const { return cfg_; }
    Board board() const { return cfg_.board; }
    const char* board_name() const { return cfg_.board == Board::Imx95 ? "i.MX95 (imx95verdin)" : "virt"; }
    const char* cpu_name() const { return cfg_.board == Board::Imx95 ? "cortex-a55" : "cortex-a72"; }
    uint64_t ram_base() const { return ram_base_; }

    // ---- boot ----
    // GzIS .pack (executed in place from the image's .download area) or an ELF64 image
    bool load_image(const std::string& path, std::string& error);
    uint64_t entry_point() const { return entry_; }
    // Core 0 starts at the entry point in EL1 with the MMU off; the others wait for PSCI CPU_ON
    void boot();

    // ---- execution ----
    RunResult run(uint64_t max_cycles, uint64_t max_instructions, uint64_t max_wall_ms);
    void request_stop() { stop_requested_ = true; }
    void request_stop(const std::string& why) {
        stop_reason_ = why;
        stop_requested_ = true;
    }
    uint64_t now() const;
    Cpu* current_cpu() const { return current_cpu_; }
    Cpu& cpu(uint32_t i) { return *cpus_[i]; }
    uint32_t num_cpus() const { return static_cast<uint32_t>(cpus_.size()); }
    void print_statistics(std::FILE* out) const;
    void dump_cpu(std::FILE* out, const Cpu& c) const;
    void queue_serial_input(const std::string& s);
    // Network: backend spec (net_backend.hpp), MAC address, optional pcap capture file
    bool attach_network(const std::string& spec, const std::string& mac, const std::string& pcap, std::string& error);

    // ---- time ----
    uint64_t cycles_to_ns(uint64_t cycles) const;
    uint64_t ns_to_cycles(uint64_t ns) const;
    uint64_t counter_at(uint64_t cycles) const;        // generic timer count at a cycle
    uint64_t cycle_of_counter(uint64_t count) const;   // first cycle at which the counter reaches count
    void add_timed(TimedDevice* d) { timed_.push_back(d); }
    void kick() { reschedule_ = true; }
    CoreTimers& timers() { return *timers_; }

    // ---- physical memory ----
    uint8_t* ram_ptr(uint64_t pa) { return pa - ram_base_ < ram_size_ ? ram_ + (pa - ram_base_) : nullptr; }
    bool is_ram(uint64_t pa) const { return pa - ram_base_ < ram_size_; }
    bool phys_read(uint64_t pa, void* dst, size_t n);
    bool phys_write(uint64_t pa, const void* src, size_t n);   // invalidates decoded code it overwrites

    // decoded code, per 4 KiB RAM page
    CodePage* code_page(uint64_t pa_page);       // creates it (and write-protects the page in every TLB)
    void invalidate_code(uint64_t pa, size_t n);
    bool is_code_page(uint64_t pa) const {
        const uint64_t i = (pa - ram_base_) >> 12;
        return i < code_pages_.size() && code_pages_[i] && code_live_[i];
    }

    // ---- MMIO ----
    uint64_t mmio_read(Cpu* cpu, uint64_t pa, int size);
    void mmio_write(Cpu* cpu, uint64_t pa, int size, uint64_t value);
    void map_mmio(uint64_t base, uint64_t size, Device* dev);
    void remap_mmio(Device* dev, uint64_t base, uint64_t size);   // base 0 = unmap

    // ---- interrupts ----
    Gic& gic() { return *gic_; }
    void set_spi(uint32_t spi, bool level);
    // Level-triggered PCI INTx line shared by several functions (wired OR); source = bit index
    void set_pci_intx(uint32_t spi, uint32_t source, bool level);

    // ---- cores ----
    // PSCI call from an SMC / HVC (x0 = function); false if x0 is not a PSCI function
    bool psci_call(Cpu& c);
    void flush_all_tlbs();
    void yield(Cpu& c);
    void note_unknown(const char* what, uint64_t addr, int size, bool write, uint64_t value);
    void note_undefined(Cpu& c, uint32_t raw);
    uint64_t total_instructions() const;
    int verbose() const { return cfg_.verbose; }

    // statistics
    uint64_t stat_exceptions = 0, stat_irqs = 0, stat_svcs = 0, stat_aborts = 0, stat_undefs = 0,
             stat_yields = 0, stat_idle_jumps = 0, stat_idle_cycles = 0, stat_tlb_flushes = 0,
             stat_code_pages = 0, stat_code_invalidations = 0, stat_walks = 0;
    uint64_t stat_slip_ns = 0;

private:
    BoardConfig cfg_;
    std::vector<std::unique_ptr<Cpu>> cpus_;
    Cpu* current_cpu_ = nullptr;
    uint64_t now_ = 0;
    uint64_t entry_ = 0;
    std::atomic<bool> stop_requested_{false};
    std::string stop_reason_;
    bool reschedule_ = false;

    uint8_t* ram_ = nullptr;
    uint64_t ram_base_ = RAM_BASE;
    uint64_t ram_size_ = 0;
    size_t ram_alloc_ = 0;
    std::vector<CodePage*> code_pages_;   // per RAM page, allocated on first execution
    std::vector<uint8_t> code_live_;      // the page holds decoded code (and is write-protected in the TLBs)
    std::vector<std::unique_ptr<CodePage>> code_store_;
    // Code overwritten while an instruction executes: its decoded slots are reset once it completes
    std::vector<std::pair<uint64_t, size_t>> pending_inval_;
    void apply_invalidations();

    struct MmioRegion {
        uint64_t base, size;
        Device* dev;
    };
    std::vector<MmioRegion> mmio_;
    MmioRegion* last_region_ = nullptr;
    std::vector<TimedDevice*> timed_;
    std::vector<uint64_t> unknown_seen_;
    std::vector<uint32_t> undef_seen_;
    uint32_t intx_sources_[4] = {};

    std::unique_ptr<Gic> gic_;
    std::unique_ptr<Gicv2m> v2m_;
    std::unique_ptr<CoreTimers> timers_;
    std::unique_ptr<SerialPort> uart_;
    std::unique_ptr<Pl031> rtc_;
    std::vector<std::unique_ptr<Device>> board_devices_;   // board specific (imx95: SCMI, NETC)
    ImxScmi* scmi_ = nullptr;                              // imx95, owned by board_devices_
    ImxNetc* netc_ = nullptr;
    void build_virt();
    void build_imx95();
    std::unique_ptr<PciHost> pci_;
    std::unique_ptr<PciEcam> ecam_low_, ecam_high_;
    core::HostWaiter waiter_;   // real-time pacing; network backends wake it (declared before nic_: outlives it)
    std::unique_ptr<NicDevice> nic_;

    uint64_t next_device_event() const;
    void process_devices(uint64_t now);
    void run_cpu(Cpu& c, uint64_t until);
    void execute(Cpu& c);
    uint64_t idle_until(uint64_t target);
    bool cpu_idle(const Cpu& c) const;
    void reset_cpu(Cpu& c, uint64_t entry, uint64_t context);
    std::chrono::steady_clock::time_point wall_start_;
    std::chrono::steady_clock::time_point rt_base_;
    uint64_t sim_start_cycles_ = 0;
    std::vector<std::pair<uint64_t, uint64_t>> pc_samples_;   // verbose >= 2: pc at the end of each slice
};

} // namespace rtos_sim::a64

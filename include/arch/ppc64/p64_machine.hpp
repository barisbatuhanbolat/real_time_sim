#pragma once
// NXP QorIQ T2080 as the GzIS t2080rdb BSP (T2080RDB board) uses it: up to four
// e6500 cores (64-bit Power ISA 2.06 Book III-E, big-endian, one thread per core),
// 66.66 MHz SYSCLK with platform PLL ratio 9 (599.94 MHz platform clock).
//
// Physical memory map:
//
//   0x0_0000_0000  DDR (2 GiB)
//   0xF_FE00_0000  CCSR, 16 MiB:
//     +0x040000  MPIC (IACK / EOI per core, IPIs, global timers)
//     +0x0E0000  DCFG (SVR, RCW status)      +0x0E2000  RCPM (timebase enables)
//     +0x11C500  DUART1 UART0 (console)      +0x11C600  DUART1 UART1
//     +0x11D500  DUART2 UART2                +0x11D600  DUART2 UART3
//     +0x100000  DMA1, +0x101000 DMA2, +0x102000 DMA3 (elo3, 8 channels each)
//     +0x124000  IFC (NAND flash controller)
//     +0x400000  FMan 1 in independent mode (MURAM rings, mEMACs, MDIO + RTL8211E PHYs)
//   Every other CCSR register reads back what was last written (0 at reset).
//   0xF_FF80_0000  IFC CS1: NAND flash buffers (512 MiB ONFI NAND, in memory)
//   0xF_FFDF_0000  IFC CS3: board CPLD (offset 0x10 bit 7 = board reset)
//
// Boot as U-Boot hands over a GzIS .pack: the pack sits at 0x8000000 (the image's
// .download area) and every core starts at the image entry in 32-bit mode with
// PIR = core number, TLB1 mapping DDR 1:1 and CCSR at EA 0xFE000000 (as
// "cpu <n> release <entry> <n>" + "go <entry>" leave them).
//
// Not modelled: the second hardware thread of each core, AltiVec, the L2 / CoreNet
// caches (cache operations are no-ops), QMan / BMan (the FMan runs in independent mode), PCIe, SATA, USB, eSDHC, NOR flash, I2C and eSPI devices (their registers only
// hold the values written). A board reset (CPLD, DCFG RSTCR) ends the run.
//
// Time: one instruction = one cycle at cpu_hz; the timebase counts at tb_hz
// (platform clock / 16). Cores run round-robin in slices of `quantum` cycles,
// cut short at the next device deadline; with every core idle the clock jumps to
// the next event, and in real-time mode simulated time never runs ahead of the
// host clock.

#include "core/host_waiter.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace rtos_sim::core {
class SerialConsole;
}

namespace rtos_sim::p64 {

struct Cpu;
struct CodePage;
class Device;
class Duart;
class Mpic;
class CcsrRegs;
class CoreTimers;
class Ifc;
class Cpld;
class Fman;
class Dma;

struct BoardConfig {
    uint32_t num_cores = 4;
    uint64_t ram_size = 2048ull << 20;   // DDR at physical 0
    uint64_t cpu_hz = 1800000000ull;     // core clock (1 instruction = 1 cycle)
    uint64_t tb_hz = 0;                  // timebase; 0 = the board's (37.49625 MHz)
    uint64_t quantum = 20000;            // cycles per scheduling slice
    bool real_time = true;               // never run ahead of wall-clock time
    bool spin_yield = true;              // polling loops end the core's slice
    std::string serial_log;              // optional copy of the console output
    bool serial_stdin = true;            // feed host stdin to UART0
    std::string serial_input;            // bytes queued for UART input at start
    std::string serial_wait_for;         // hold UART input until the guest prints this
    int verbose = 0;
    bool trace_unknown_io = false;       // report the first access to each unmodelled register (also verbose >= 1)
    bool trace = false;                  // keep the last pcs of every core; printed with illegal instructions and at the end
    bool trace_net = false;              // log every frame and MDIO transaction of the FMan
    std::string nand_image;              // NAND flash contents kept in this file between runs (empty: erased each run)
};

struct RunResult {
    uint64_t cycles = 0;
    uint64_t instructions = 0;
    double wall_ms = 0;
    std::string stop_reason;
    int exit_code = 0;
};

// MMIO device; offsets are relative to the mapped base. Values are register values
// (the core has already put big-endian memory order into host order).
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
    static constexpr uint64_t CCSR_BASE = 0xFFE000000ull, CCSR_SIZE = 0x1000000ull;
    static constexpr uint64_t CCSR_EA = 0xFE000000ull;   // where U-Boot (and GzIS) map CCSR
    static constexpr uint64_t MPIC_OFF = 0x40000, MPIC_SIZE = 0x40000;
    static constexpr uint64_t DUART1_OFF = 0x11C000, DUART2_OFF = 0x11D000;
    static constexpr uint32_t MPIC_SRC_DUART1 = 36, MPIC_SRC_DUART2 = 37;   // internal 20 / 21
    static constexpr uint64_t IFC_OFF = 0x124000, IFC_SIZE = 0x2000;
    static constexpr uint64_t FMAN_OFF = 0x400000;
    static constexpr uint64_t NAND_WINDOW_PA = 0xFFF800000ull;   // IFC CS1 (NAND SRAM buffers)
    static constexpr uint64_t CPLD_PA = 0xFFFDF0000ull;          // IFC CS3
    static constexpr uint32_t MAX_CORES = 4;
    static constexpr uint64_t SYSCLK_HZ = 66660000ull;   // as the BSP's bus clock computation
    static constexpr uint32_t PLATFORM_RATIO = 9;
    static constexpr uint32_t SVR = 0x85300010;          // T2080 rev 1.0
    static constexpr uint32_t PVR = 0x80400020;          // e6500 rev 2.0

    explicit Machine(const BoardConfig& cfg);
    ~Machine();
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;

    const BoardConfig& config() const { return cfg_; }
    const char* board_name() const { return "T2080RDB"; }
    const char* cpu_name() const { return "e6500"; }
    uint64_t platform_hz() const { return SYSCLK_HZ * PLATFORM_RATIO; }

    // ---- boot ----
    // GzIS .pack (placed at its image's .download area and entered there) or a PowerPC ELF64 image
    bool load_image(const std::string& path, std::string& error);
    uint64_t entry_point() const { return entry_; }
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
    // NAND flash contents from / to cfg.nand_image (no-ops without one; saving only when the guest changed it)
    bool load_nand(std::string& error);
    bool save_nand(std::string& error);
    // network behind FMan MAC `mac` (backend spec as net::create_backend takes it, optional pcap file)
    bool attach_network(const std::string& spec, unsigned mac, const std::string& pcap, std::string& error);

    // ---- time ----
    uint64_t cycles_to_ns(uint64_t cycles) const;
    uint64_t ns_to_cycles(uint64_t ns) const;
    uint64_t tb_at(uint64_t cycles) const;          // timebase ticks since reset at a cycle
    uint64_t cycle_of_tb(uint64_t ticks) const;     // first cycle at which the timebase reaches ticks
    uint64_t tb_hz() const { return cfg_.tb_hz; }
    void add_timed(TimedDevice* d) { timed_.push_back(d); }
    void kick() { reschedule_ = true; }
    CoreTimers& timers() { return *timers_; }

    // ---- physical memory ----
    uint8_t* ram_ptr(uint64_t pa) { return pa < ram_size_ ? ram_ + pa : nullptr; }
    bool is_ram(uint64_t pa) const { return pa < ram_size_; }
    bool phys_read(uint64_t pa, void* dst, size_t n);
    bool phys_write(uint64_t pa, const void* src, size_t n);   // invalidates decoded code it overwrites
    uint64_t phys_read64be(uint64_t pa);

    // decoded code, per 4 KiB RAM page
    CodePage* code_page(uint64_t pa_page);
    void invalidate_code(uint64_t pa, size_t n);
    bool is_code_page(uint64_t pa) const {
        const uint64_t i = pa >> 12;
        return i < code_pages_.size() && code_pages_[i] && code_live_[i];
    }

    // ---- MMIO ----
    uint64_t mmio_read(Cpu* cpu, uint64_t pa, int size);
    void mmio_write(Cpu* cpu, uint64_t pa, int size, uint64_t value);
    void map_mmio(uint64_t base, uint64_t size, Device* dev);

    // ---- interrupts ----
    Mpic& mpic() { return *mpic_; }
    // MPIC output for a core (its external input)
    void set_core_int(uint32_t core, bool level);
    // msgsnd: processor doorbells (type 0 / 1) to the cores whose PIR matches (or all)
    void send_doorbell(Cpu& from, uint64_t rb);

    // ---- cores ----
    void flush_all_tlbs();
    // tlbivax: every core drops translations of the page (IPROT entries stay)
    void broadcast_tlbivax(uint64_t ea, bool tlb1);
    void yield(Cpu& c);
    void note_unknown(const char* what, uint64_t addr, int size, bool write, uint64_t value);
    void note_illegal(Cpu& c, uint32_t raw);
    uint64_t total_instructions() const;
    int verbose() const { return cfg_.verbose; }
    // DCFG / RCPM writes that reset or release cores
    void core_reset_request(uint32_t mask);

    // statistics
    uint64_t stat_exceptions = 0, stat_irqs = 0, stat_syscalls = 0, stat_tlb_errors = 0, stat_storage = 0,
             stat_program = 0, stat_illegal = 0, stat_yields = 0, stat_idle_jumps = 0, stat_idle_cycles = 0,
             stat_tlb_flushes = 0, stat_walks = 0, stat_code_pages = 0, stat_code_invalidations = 0, stat_doorbells = 0;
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
    uint64_t ram_size_ = 0;
    size_t ram_alloc_ = 0;
    std::vector<CodePage*> code_pages_;
    std::vector<uint8_t> code_live_;
    std::vector<std::unique_ptr<CodePage>> code_store_;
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
    std::vector<uint32_t> illegal_seen_;

    std::unique_ptr<CoreTimers> timers_;
    std::unique_ptr<Mpic> mpic_;
    std::unique_ptr<Duart> duart1_, duart2_;
    std::unique_ptr<Ifc> ifc_;
    std::unique_ptr<Cpld> cpld_;
    std::unique_ptr<Fman> fman_;
    std::unique_ptr<Dma> dma_[3];
    std::unique_ptr<CcsrRegs> ccsr_;
    core::HostWaiter waiter_;   // real-time pacing; console input wakes it (declared before console_: outlives it)
    std::unique_ptr<core::SerialConsole> console_;   // UART0

    uint64_t next_device_event() const;
    void process_devices(uint64_t now);
    void run_cpu(Cpu& c, uint64_t until);
    template <bool TRACE>
    void execute(Cpu& c);
    void dump_trace(std::FILE* out, const Cpu& c) const;
    uint64_t idle_until(uint64_t target);
    bool cpu_idle(const Cpu& c) const;
    void reset_cpu(Cpu& c, uint64_t entry);
    std::chrono::steady_clock::time_point wall_start_;
    std::chrono::steady_clock::time_point rt_base_;
    uint64_t sim_start_cycles_ = 0;
    std::vector<uint64_t> pc_samples_;   // verbose >= 2: pc at the end of each slice
};

} // namespace rtos_sim::p64

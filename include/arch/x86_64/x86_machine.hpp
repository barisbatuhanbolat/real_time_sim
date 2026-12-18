#pragma once
// x86-64 PC platform: RAM, port I/O and MMIO maps, the shared decoded-block
// cache, the CPU cores and the deterministic time-slice scheduler.
//
// Board profiles
//   qemu     QEMU q35 / "-cpu Haswell" as used by the GzIS qemu_x86 BSP:
//            LAPIC timer clocked at 1 GHz, TSC calibrated by the guest via
//            the PIT, no MSR_PLATFORM_INFO.
//   desktop  Intel desktop board (GzIS desktopintel BSP): LAPIC timer at
//            100 MHz, TSC = MSR_PLATFORM_INFO ratio x 100 MHz, HPET present.
//            Also runs the GzIS xeonHpm3u BSP (12 cores, 1.5 GHz); the Xeon D
//            parts that board adds (IIO IOAPIC, I/OAT DMA, PCIe root ports)
//            are absent, and the kernel reports them missing.
//
// Time
//   Every core has a local cycle counter (TSC ticks, 1 instruction = 1 cycle).
//   Cores run round-robin in slices of `quantum` cycles, so they never drift
//   more than one slice apart. Devices are evaluated at slice boundaries
//   (slices are cut short at the next device deadline). When every core is
//   halted the clock jumps straight to the next device event; in real-time
//   mode the simulation never runs ahead of the host wall clock.

#include "arch/x86_64/x86_cpu.hpp"
#include "core/host_waiter.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace rtos_sim::x86 {

class LocalApic;
class IoApic;
class Pic8259;
class Pit8254;
class CmosRtc;
class Uart16550;
class PciHost;
class Hpet;
class AcpiPm;
class RegisterFile;
class AhciHba;
class MiscPorts;
class PciEcam;
class NicDevice;

struct BoardConfig {
    std::string profile = "qemu";       // "qemu" or "desktop"
    uint32_t num_cores = 4;
    uint64_t ram_size = 2048ull << 20;   // guest RAM in bytes
    uint64_t tsc_hz = 2000000000ull;     // TSC / core clock (1 instruction = 1 cycle)
    uint64_t lapic_timer_hz = 1000000000ull;
    bool hpet = false;
    uint64_t quantum = 20000;            // cycles per scheduling slice
    bool real_time = true;               // never run ahead of wall-clock time
    bool spin_yield = true;              // PAUSE / RDTSC polling ends the core's slice
    std::string serial_log;              // optional copy of COM1 output
    bool serial_stdin = true;            // feed host stdin to COM1
    std::string serial_input;            // bytes queued for COM1 input at start
    std::string serial_wait_for;         // hold COM1 input until the guest prints this
    bool cdrom = true;                   // empty ATAPI drive on AHCI port 2 (QEMU q35 default)
    std::string nic = "auto";            // network controller at 00:02.0: "e1000" (82540EM), "igb" (82576),
                                         // "none", or "auto" (igb on the desktop profile, else e1000)
    int verbose = 0;
    bool trace_unknown_io = false;       // report first access to unmapped ports / MMIO (also verbose >= 1)
};

struct RunResult {
    uint64_t cycles = 0;
    uint64_t instructions = 0;
    double wall_ms = 0;
    std::string stop_reason;
    int exit_code = 0;
};

// I/O and MMIO device interface. MMIO offsets are relative to the mapped
// base; port devices receive the absolute port number.
class Device {
public:
    virtual ~Device() = default;
    virtual const char* name() const = 0;
    virtual uint64_t read(Cpu* cpu, uint64_t offset, int size) = 0;
    virtual void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) = 0;
    // port devices that decode 16/32-bit accesses themselves (others get them byte by byte)
    virtual bool wide_io() const { return false; }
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
    static constexpr uint64_t ECAM_BASE = 0xB0000000ull;   // PCIe MMCONFIG (256 buses)

    explicit Machine(const BoardConfig& cfg);
    ~Machine();
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;

    const BoardConfig& config() const { return cfg_; }

    // ---- boot ----
    // GzIS .pack (bootable container) or a plain ELF64 image
    bool load_image(const std::string& path, std::string& error);
    // Load raw bytes at a physical address
    bool load_raw(const std::string& path, uint64_t phys, std::string& error);
    // State the GzIS UEFI loader leaves behind: long mode, identity mapping,
    // rdi = boot info, rsi = magic; APs wait for INIT/SIPI.
    void uefi_handoff(uint64_t entry, uint64_t rdi, uint64_t rsi);
    uint64_t entry_point() const { return entry_; }

    // ---- execution ----
    RunResult run(uint64_t max_cycles, uint64_t max_instructions, uint64_t max_wall_ms);
    void request_stop() { stop_requested_ = true; }
    void request_reset(const std::string& why);
    uint64_t now() const { return current_cpu_ ? current_cpu_->cycles : now_; }
    Cpu* current_cpu() const { return current_cpu_; }
    Cpu& cpu(uint32_t i) { return *cpus_[i]; }
    uint32_t num_cpus() const { return static_cast<uint32_t>(cpus_.size()); }
    void print_statistics(std::FILE* out) const;
    void dump_cpu(std::FILE* out, const Cpu& c) const;
    void queue_serial_input(const std::string& s);
    // SATA disk image on an AHCI port (port 0 is the boot disk on QEMU)
    bool attach_disk(int port, const std::string& path, bool read_only, std::string& error);
    // Network: backend spec (net_backend.hpp), MAC address, optional pcap capture file
    bool attach_network(const std::string& spec, const std::string& mac, const std::string& pcap, std::string& error);

    // ---- time ----
    uint64_t tsc_hz() const { return cfg_.tsc_hz; }
    uint64_t cycles_to_ns(uint64_t cycles) const;
    uint64_t ns_to_cycles(uint64_t ns) const;
    // ticks of a clock running at hz since cycle 0
    uint64_t ticks_at(uint64_t cycles, uint64_t hz) const;
    // first cycle at which a clock running at hz has reached ticks
    uint64_t cycle_of_tick(uint64_t ticks, uint64_t hz) const;
    void add_timed(TimedDevice* d) { timed_.push_back(d); }
    void kick() { reschedule_ = true; }     // device state changed: re-evaluate deadlines

    // ---- physical memory ----
    uint8_t* ram_ptr(uint64_t phys) {
        if (phys < low_ram_) return ram_ + phys;
        if (phys >= 0x100000000ull && phys - 0x100000000ull < high_ram_) return ram_ + low_ram_ + (phys - 0x100000000ull);
        return nullptr;
    }
    uint32_t ram_page_index(uint64_t phys) const {
        return static_cast<uint32_t>((phys < low_ram_ ? phys : low_ram_ + (phys - 0x100000000ull)) >> 12);
    }
    bool phys_read(uint64_t phys, void* dst, size_t n);
    bool phys_write(uint64_t phys, const void* src, size_t n);
    uint64_t phys_read_u64(uint64_t phys);
    void phys_write_u64(uint64_t phys, uint64_t v);

    // code page tracking for decoded-block invalidation
    bool is_code_page(uint32_t idx) const { return code_page_[idx] != 0; }
    uint32_t page_generation(uint32_t idx) const { return page_gen_[idx]; }
    void invalidate_code_page(uint32_t idx);

    // ---- MMIO / port I/O ----
    uint64_t mmio_read(Cpu* cpu, uint64_t phys, int size);
    void mmio_write(Cpu* cpu, uint64_t phys, int size, uint64_t value);
    uint32_t io_read(Cpu* cpu, uint16_t port, int size);
    void io_write(Cpu* cpu, uint16_t port, int size, uint32_t value);
    void map_io(uint16_t base, uint16_t count, Device* dev);
    void map_mmio(uint64_t base, uint64_t size, Device* dev);
    // Move (or with base 0 unmap) the MMIO / port window of a device (PCI BARs)
    void remap_mmio(Device* dev, uint64_t base, uint64_t size);
    void remap_io(Device* dev, uint32_t base, uint32_t count);
    AhciHba* ahci() { return ahci_.get(); }

    // ---- interrupts ----
    // ISA IRQ 0..15 (PIC + IOAPIC, IRQ0 -> GSI2) or GSI >= 16 (IOAPIC only)
    void set_irq(uint32_t irq, bool level);
    void pulse_irq(uint32_t irq);
    // Level-triggered PCI INTx line shared by several functions (wired OR); source = bit index
    void set_pci_intx(uint32_t gsi, uint32_t source, bool level);
    // Message signalled interrupt (PCI MSI capability write)
    void send_msi(uint64_t addr, uint32_t data);
    // Deliver an interrupt message (from IOAPIC / IPI / MSI)
    void deliver_apic_message(uint32_t dest, bool logical, uint8_t delivery, uint8_t vector,
                              bool level_trigger, uint32_t shorthand, Cpu* source);
    void eoi_broadcast(uint8_t vector);

    // ---- decoded blocks ----
    Block* get_block(Cpu& c);                         // block at c.rip (decodes on miss)
    void flush_all_blocks();

    // ---- misc ----
    Pit8254* pit() { return pit_.get(); }
    Hpet* hpet() { return hpet_.get(); }
    Uart16550* com1() { return com1_.get(); }
    LocalApic& lapic(uint32_t i) { return *lapics_[i]; }
    void note_unknown(const char* what, uint64_t addr, int size, bool write, uint64_t value);
    uint64_t total_instructions() const;
    int verbose() const { return cfg_.verbose; }
    // Yield the rest of this core's slice (spin detected)
    void yield(Cpu& c) { c.slice_end = c.cycles; c.stop_block = true; }
    // Polling loops the block classifier cannot see; true: the core yields
    bool spin_watch(Cpu& c, uint64_t block_rip);
    bool platform_info_valid() const { return cfg_.profile == "desktop"; }

    // statistics
    uint64_t stat_blocks_decoded = 0, stat_block_invalidations = 0, stat_interrupts = 0,
             stat_exceptions = 0, stat_yields = 0, stat_idle_jumps = 0, stat_tlb_flushes = 0,
             stat_block_flushes = 0, stat_idle_cycles = 0, stat_idle_loops = 0, stat_loop_yields = 0;
    uint64_t stat_slip_ns = 0;   // real time: how far simulated time fell behind the wall clock for good

private:
    BoardConfig cfg_;
    std::vector<std::unique_ptr<Cpu>> cpus_;
    std::vector<std::unique_ptr<TlbSet>> tlbs_;
    std::vector<std::unique_ptr<JmpCacheEntry[]>> jmp_caches_;
    Cpu* current_cpu_ = nullptr;
    uint64_t now_ = 0;
    uint64_t entry_ = 0;
    std::atomic<bool> stop_requested_{false};
    bool reset_requested_ = false;
    std::string reset_reason_;
    std::string stop_reason_;
    bool reschedule_ = false;
    bool pic_line_ = false;

    // RAM: [0, low_ram_) and [4 GiB, 4 GiB + high_ram_)
    uint8_t* ram_ = nullptr;
    size_t ram_alloc_ = 0;
    uint64_t low_ram_ = 0, high_ram_ = 0;
    std::vector<uint8_t> code_page_;
    std::vector<uint32_t> page_gen_;

    // decoded-block cache (shared by all cores)
    static constexpr uint32_t BLOCK_HASH_BITS = 16;
    static constexpr size_t BLOCK_CHUNK = 16384;
    static constexpr size_t INSN_CHUNK = 65536;
    static constexpr size_t MAX_CACHED_INSNS = 4u << 20;
    std::vector<Block*> block_hash_;
    std::vector<std::unique_ptr<Block[]>> block_chunks_;
    std::vector<std::unique_ptr<Insn[]>> insn_chunks_;
    size_t blocks_used_ = 0, insns_used_ = 0, insns_total_ = 0;
    Block* alloc_block();
    Insn* alloc_insns(uint32_t n);
    Block* decode_block(Cpu& c, uint64_t phys, const uint8_t* host, uint32_t mode, Block* reuse);
    Block* decode_crossing(Cpu& c, uint64_t la);
    Block scratch_block_;   // for instructions that cross a page boundary
    Insn scratch_insn_;

    // devices
    struct IoSlot { Device* dev = nullptr; };
    std::vector<IoSlot> io_map_;
    struct MmioRegion { uint64_t base, size; Device* dev; };
    std::vector<MmioRegion> mmio_;
    std::vector<TimedDevice*> timed_;
    std::vector<std::unique_ptr<LocalApic>> lapics_;
    std::unique_ptr<IoApic> ioapic_;
    std::unique_ptr<Pic8259> pic_;
    std::unique_ptr<Pit8254> pit_;
    std::unique_ptr<CmosRtc> rtc_;
    std::unique_ptr<Uart16550> com1_;
    std::unique_ptr<PciHost> pci_;
    std::unique_ptr<PciEcam> ecam_;
    std::unique_ptr<Hpet> hpet_;
    std::unique_ptr<AcpiPm> acpi_;
    std::unique_ptr<RegisterFile> rcba_;
    std::unique_ptr<AhciHba> ahci_;
    core::HostWaiter waiter_;   // real-time pacing; network backends wake it (declared before nic_: outlives it)
    std::unique_ptr<NicDevice> nic_;
    std::unique_ptr<MiscPorts> misc_;
    uint32_t intx_sources_[24] = {};
    std::vector<uint64_t> unknown_seen_;

    // run loop
    uint64_t next_device_event() const;
    void process_devices(uint64_t now);
    void run_cpu(Cpu& c, uint64_t until);
    uint64_t idle_until(uint64_t target);
    void check_interrupts(Cpu& c);
    void handle_fault(Cpu& c, const CpuFault& f);
    void start_ap(Cpu& c, uint8_t vector);
    void do_init(Cpu& c);
    void build_devices();
    void build_identity_map(uint64_t pml4);
    void reset_machine();
    std::chrono::steady_clock::time_point wall_start_;
    std::chrono::steady_clock::time_point rt_base_;   // wall instant matching sim_start_cycles_ (moves on when the simulation slips)
    uint64_t sim_start_cycles_ = 0;
};

} // namespace rtos_sim::x86

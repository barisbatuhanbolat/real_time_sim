#include "bsps/qemu/qemu_bsp.hpp"
#include "bsps/bsp_base.hpp"
#include "core/memory.hpp"
#include "core/cpu_state.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>
#include <string>
#include <map>

namespace rtos_sim::bsps {

namespace {
constexpr uint64_t GiB = 1ULL << 30;

// Minimal flattened-device-tree (DTB v17) writer
class FdtWriter {
public:
    void begin_node(const std::string& name) {
        put32(FDT_BEGIN_NODE);
        put_str_aligned(name);
    }
    void end_node() { put32(FDT_END_NODE); }

    void prop_u32(const std::string& name, uint32_t v) {
        uint8_t b[4]; be32(b, v);
        prop(name, b, 4);
    }
    void prop_cells(const std::string& name, const std::vector<uint64_t>& v) {
        // Each value is written as two 32-bit cells (#address-cells = #size-cells = 2)
        std::vector<uint8_t> b(v.size() * 8);
        for (size_t i = 0; i < v.size(); ++i) {
            be32(&b[i * 8], static_cast<uint32_t>(v[i] >> 32));
            be32(&b[i * 8 + 4], static_cast<uint32_t>(v[i]));
        }
        prop(name, b.data(), b.size());
    }
    void prop_str(const std::string& name, const std::string& v) {
        prop(name, reinterpret_cast<const uint8_t*>(v.c_str()), v.size() + 1);
    }
    void prop_empty(const std::string& name) { prop(name, nullptr, 0); }

    std::vector<uint8_t> finish(uint32_t boot_cpu) {
        put32(FDT_END);
        const uint32_t header_size = 40;
        const uint32_t rsvmap_off = header_size;           // one empty (16-byte) reservation entry
        const uint32_t struct_off = rsvmap_off + 16;
        const uint32_t strings_off = struct_off + static_cast<uint32_t>(structs_.size());
        const uint32_t total = strings_off + static_cast<uint32_t>(strings_.size());

        std::vector<uint8_t> out(total, 0);
        uint32_t hdr[10] = {0xD00DFEED, total, struct_off, strings_off, rsvmap_off,
                            17, 16, boot_cpu, static_cast<uint32_t>(strings_.size()),
                            static_cast<uint32_t>(structs_.size())};
        for (int i = 0; i < 10; ++i) be32(&out[i * 4], hdr[i]);
        std::copy(structs_.begin(), structs_.end(), out.begin() + struct_off);
        std::copy(strings_.begin(), strings_.end(), out.begin() + strings_off);
        return out;
    }

private:
    static constexpr uint32_t FDT_BEGIN_NODE = 1, FDT_END_NODE = 2, FDT_PROP = 3, FDT_END = 9;
    std::vector<uint8_t> structs_;
    std::vector<uint8_t> strings_;
    std::map<std::string, uint32_t> string_offsets_;

    static void be32(uint8_t* p, uint32_t v) {
        p[0] = uint8_t(v >> 24); p[1] = uint8_t(v >> 16); p[2] = uint8_t(v >> 8); p[3] = uint8_t(v);
    }
    void put32(uint32_t v) {
        uint8_t b[4]; be32(b, v);
        structs_.insert(structs_.end(), b, b + 4);
    }
    void pad() { while (structs_.size() % 4) structs_.push_back(0); }
    void put_str_aligned(const std::string& s) {
        structs_.insert(structs_.end(), s.begin(), s.end());
        structs_.push_back(0);
        pad();
    }
    uint32_t string_off(const std::string& name) {
        auto it = string_offsets_.find(name);
        if (it != string_offsets_.end()) return it->second;
        uint32_t off = static_cast<uint32_t>(strings_.size());
        strings_.insert(strings_.end(), name.begin(), name.end());
        strings_.push_back(0);
        string_offsets_[name] = off;
        return off;
    }
    void prop(const std::string& name, const uint8_t* data, size_t len) {
        put32(FDT_PROP);
        put32(static_cast<uint32_t>(len));
        put32(string_off(name));
        if (len) structs_.insert(structs_.end(), data, data + len);
        pad();
    }
};

core::MemRegion make_device(uint64_t base, uint64_t size, uint32_t id, const char* name) {
    core::MemRegion r;
    r.base_addr = base;
    r.size = size;
    r.type = core::MemType::DEVICE_NGNRNE;
    r.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::DEVICE;
    r.region_id = id;
    r.name = name;
    return r;
}
} // namespace

QEMUBSP::QEMUBSP(const BoardConfig& config, const std::string& machine_type, const std::string& cpu_model)
    : QEMUBSPBase(config), name_("qemu-" + machine_type), arch_(arch_for_machine(machine_type)) {
    qemu_machine_ = machine_type;
    qemu_cpu_ = cpu_model;
    if (config_.cpu_type.empty()) config_.cpu_type = cpu_model;
    if (config_.cpu_count == 0) config_.cpu_count = 1;

    if (machine_type == "virt") setup_virt_machine();
    else if (machine_type == "raspi3") setup_raspi3_machine();
    else if (machine_type == "ppc") setup_ppc_machine();
    else if (machine_type == "ppc64") setup_ppc64_machine();
    else if (machine_type == "pc") setup_pc_machine();
}

QEMUBSP::~QEMUBSP() {
    disconnect_qemu_monitor();
}

arch::ArchId QEMUBSP::arch_for_machine(const std::string& machine_type) {
    if (machine_type == "ppc") return arch::ArchId::PPC32;
    if (machine_type == "ppc64") return arch::ArchId::PPC64;
    if (machine_type == "pc" || machine_type == "q35") return arch::ArchId::X86_64;
    return arch::ArchId::AARCH64; // virt, raspi3
}

const char* QEMUBSP::get_name() const { return name_.c_str(); }
const char* QEMUBSP::get_version() const { return "1.0"; }
arch::ArchId QEMUBSP::get_arch() const { return arch_; }

bool QEMUBSP::validate_config() const {
    return config_.memory_size > 0 && config_.cpu_count > 0 && config_.cpu_count <= 256;
}

void QEMUBSP::setup_virt_machine() {
    // QEMU virt (AArch64) memory map:
    //   0x00000000 flash, 0x08000000 GIC, 0x09000000 PL011 UART, 0x09010000 RTC,
    //   0x0A000000 virtio-mmio, 0x40000000 DRAM (size set with -m)
    config_.memory_base = 0x40000000;
    if (config_.memory_size == 0) config_.memory_size = 1 * GiB;
}

void QEMUBSP::setup_raspi3_machine() {
    // Raspberry Pi 3: RAM from 0, the top 64MB belong to the VideoCore
    config_.memory_base = 0x00000000;
    config_.memory_size = std::min<uint64_t>(config_.memory_size ? config_.memory_size : 0x3C000000, 0x3C000000);
    config_.cpu_type = "cortex-a53";
}

void QEMUBSP::setup_ppc_machine() {
    // 32-bit PowerPC boards (bamboo/e500) have RAM at 0 and at most 2GB below the CCSR window
    config_.memory_base = 0x00000000;
    config_.memory_size = std::min<uint64_t>(config_.memory_size ? config_.memory_size : 256ULL << 20, 2 * GiB);
}

void QEMUBSP::setup_ppc64_machine() {
    config_.memory_base = 0x00000000;
    if (config_.memory_size == 0) config_.memory_size = 1 * GiB;
}

void QEMUBSP::setup_pc_machine() {
    // PC: low RAM from 0, capped below the 3GB PCI hole
    config_.memory_base = 0x00000000;
    config_.memory_size = std::min<uint64_t>(config_.memory_size ? config_.memory_size : 1 * GiB, 3 * GiB);
}

bool QEMUBSP::initialize(core::MemoryInterface* memory, core::CPUContext* ctx) {
    memory_ = memory;
    cpu_ctx_ = ctx;

    // Map memory regions
    for (const auto& region : get_memory_map()) {
        memory_->map_region(region);
    }

    // Device models are not implemented yet; their windows are only described
    // (get_device_regions) so accesses there fault with FAULT_ADDRESS.

    generate_dtb(device_tree_blob_);

    return true;
}

void QEMUBSP::reset(core::MemoryInterface* memory, core::CPUContext* ctx) {
    ctx->write_pc(config_.memory_base + 0x80000); // default kernel entry; load_kernel overrides it
    ctx->write_sp(config_.memory_base + config_.memory_size - 0x1000);
    if (arch_ == arch::ArchId::AARCH64) {
        ctx->write_pstate(0x3C5); // EL1h, DAIF masked: how QEMU virt enters a bare-metal image
    }
}

void QEMUBSP::shutdown(core::MemoryInterface* memory) {
    disconnect_qemu_monitor();
}

std::vector<core::MemRegion> QEMUBSP::get_memory_map() const {
    std::vector<core::MemRegion> regions;

    // Main RAM
    core::MemRegion ram;
    ram.base_addr = config_.memory_base;
    ram.size = config_.memory_size;
    ram.type = core::MemType::NORMAL_WB;
    ram.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::EXEC | core::MemAttr::CACHEABLE | core::MemAttr::SHAREABLE;
    ram.region_id = 0;
    ram.name = "RAM";
    regions.push_back(ram);

    // Flash/ROM
    core::MemRegion flash;
    flash.base_addr = 0x00000000;
    flash.size = 0x08000000; // 128MB
    flash.type = core::MemType::NORMAL_NC;
    flash.attrs = core::MemAttr::READ | core::MemAttr::EXEC;
    flash.region_id = 1;
    flash.name = "Flash";
    regions.push_back(flash);

    return regions;
}

std::vector<core::MemRegion> QEMUBSP::get_device_regions() const {
    std::vector<core::MemRegion> regions;
    regions.reserve(8);
    if (qemu_machine_ == "raspi3") {
        regions.push_back(make_device(0x3F201000, 0x1000, 10, "UART0"));
        regions.push_back(make_device(0x3F00B000, 0x1000, 11, "IRQCTL"));
        regions.push_back(make_device(0x3F003000, 0x1000, 13, "SysTimer"));
        return regions;
    }
    if (qemu_machine_ != "virt") return regions; // other machines: not modelled yet

    // UART (PL011) at 0x9000000
    core::MemRegion uart;
    uart.base_addr = 0x09000000;
    uart.size = 0x1000;
    uart.type = core::MemType::DEVICE_NGNRNE;
    uart.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::DEVICE;
    uart.region_id = 10;
    uart.name = "UART0";
    regions.push_back(uart);

    // GIC Distributor at 0x8000000
    core::MemRegion gicd;
    gicd.base_addr = 0x08000000;
    gicd.size = 0x10000;
    gicd.type = core::MemType::DEVICE_NGNRNE;
    gicd.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::DEVICE;
    gicd.region_id = 11;
    gicd.name = "GICD";
    regions.push_back(gicd);

    // GIC CPU Interface at 0x8010000
    core::MemRegion gicc;
    gicc.base_addr = 0x08010000;
    gicc.size = 0x10000;
    gicc.type = core::MemType::DEVICE_NGNRNE;
    gicc.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::DEVICE;
    gicc.region_id = 12;
    gicc.name = "GICC";
    regions.push_back(gicc);

    // Timer at 0x8020000
    core::MemRegion timer;
    timer.base_addr = 0x08020000;
    timer.size = 0x10000;
    timer.type = core::MemType::DEVICE_NGNRNE;
    timer.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::DEVICE;
    timer.region_id = 13;
    timer.name = "Timer";
    regions.push_back(timer);

    // VirtIO at 0xA000000
    core::MemRegion virtio;
    virtio.base_addr = 0x0A000000;
    virtio.size = 0x100000;
    virtio.type = core::MemType::DEVICE_NGNRNE;
    virtio.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::DEVICE;
    virtio.region_id = 14;
    virtio.name = "VirtIO";
    regions.push_back(virtio);

    // RTC at 0x9010000
    core::MemRegion rtc;
    rtc.base_addr = 0x09010000;
    rtc.size = 0x1000;
    rtc.type = core::MemType::DEVICE_NGNRNE;
    rtc.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::DEVICE;
    rtc.region_id = 15;
    rtc.name = "RTC";
    regions.push_back(rtc);

    return regions;
}

bool QEMUBSP::load_dtb(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::vector<uint8_t> blob((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (blob.size() < 40 || blob[0] != 0xD0 || blob[1] != 0x0D || blob[2] != 0xFE || blob[3] != 0xED) {
        return false; // not a flattened device tree
    }
    device_tree_blob_ = std::move(blob);
    return true;
}

bool QEMUBSP::generate_dtb(std::vector<uint8_t>& output) {
    FdtWriter fdt;
    fdt.begin_node("");
    fdt.prop_u32("#address-cells", 2);
    fdt.prop_u32("#size-cells", 2);
    fdt.prop_str("compatible", qemu_machine_ == "raspi3" ? "raspberrypi,3-model-b" : "linux,dummy-virt");
    fdt.prop_str("model", name_);

    fdt.begin_node("chosen");
    fdt.prop_str("bootargs", config_.kernel_cmdline);
    if (qemu_machine_ == "virt") fdt.prop_str("stdout-path", "/pl011@9000000");
    fdt.end_node();

    char node[48];
    std::snprintf(node, sizeof(node), "memory@%llx", static_cast<unsigned long long>(config_.memory_base));
    fdt.begin_node(node);
    fdt.prop_str("device_type", "memory");
    fdt.prop_cells("reg", {config_.memory_base, config_.memory_size});
    fdt.end_node();

    fdt.begin_node("cpus");
    fdt.prop_u32("#address-cells", 1);
    fdt.prop_u32("#size-cells", 0);
    for (uint32_t i = 0; i < config_.cpu_count; ++i) {
        std::snprintf(node, sizeof(node), "cpu@%u", i);
        fdt.begin_node(node);
        fdt.prop_str("device_type", "cpu");
        fdt.prop_str("compatible", arch_ == arch::ArchId::AARCH64 ? "arm," + config_.cpu_type : config_.cpu_type);
        fdt.prop_u32("reg", i);
        if (arch_ == arch::ArchId::AARCH64 && config_.cpu_count > 1) fdt.prop_str("enable-method", "psci");
        fdt.end_node();
    }
    fdt.end_node();

    if (qemu_machine_ == "virt") {
        fdt.begin_node("pl011@9000000");
        fdt.prop_str("compatible", "arm,pl011");
        fdt.prop_cells("reg", {0x09000000, 0x1000});
        fdt.end_node();

        fdt.begin_node("timer");
        fdt.prop_str("compatible", "arm,armv8-timer");
        fdt.prop_u32("clock-frequency", static_cast<uint32_t>(get_timer_frequency()));
        fdt.end_node();
    }
    fdt.end_node(); // root

    device_tree_blob_ = fdt.finish(0);
    if (&output != &device_tree_blob_) output = device_tree_blob_;
    return true;
}

const DTNode* QEMUBSP::get_device_tree() const {
    return device_tree_root_.get();
}

bool QEMUBSP::bring_up_core(uint32_t core_id, core::CPUContext* ctx) {
    // Set up core-specific registers
    if (auto* aarch64_ctx = dynamic_cast<arch::aarch64::CPUContextAArch64*>(ctx)) {
        // MPIDR identifies the core to the guest (Aff0 = core id)
        aarch64_ctx->write_sysreg(static_cast<uint32_t>(arch::aarch64::SysReg::MPIDR_EL1),
                                   0x80000000 | (core_id & 0xFF));
        // Like QEMU, cores come out of reset with DAIF masked and the timer
        // disabled; the guest programs both once its vectors are installed.
    }
    return true;
}

void QEMUBSP::shut_down_core(uint32_t core_id, core::CPUContext* ctx) {
    // Clean up core
}

void QEMUBSP::send_ipi(uint32_t target_core, uint32_t ipi_type, void* data) {
    // Send IPI via GIC
    trigger_ipi(target_core, ipi_type);
}

uint64_t QEMUBSP::get_timer_frequency() const {
    return 100000000; // 100 MHz
}

void QEMUBSP::setup_timer(uint32_t core_id, core::CPUContext* ctx, uint64_t interval_cycles) {
    if (auto* aarch64_ctx = dynamic_cast<arch::aarch64::CPUContextAArch64*>(ctx)) {
        // interval_cycles is in generic-timer ticks (CNTFRQ), so it adds to CNTPCT directly
        uint64_t cval = aarch64_ctx->read_cntpct() + interval_cycles;
        aarch64_ctx->write_sysreg(static_cast<uint32_t>(arch::aarch64::SysReg::CNTP_CVAL_EL0), cval);
        aarch64_ctx->write_sysreg(static_cast<uint32_t>(arch::aarch64::SysReg::CNTP_CTL_EL0), 1); // Enable
    }
}

void QEMUBSP::acknowledge_timer(uint32_t core_id) {
    // Timer interrupt acknowledged
}

void QEMUBSP::setup_interrupt_controller(core::CPUContext* ctx) {
    // GICv3 initialization would go here
}

uint32_t QEMUBSP::allocate_irq(uint32_t core_id, bool fiq) {
    // Allocate SPI/PPI
    return 32 + core_id * 16; // Simplified
}

void QEMUBSP::free_irq(uint32_t irq) {
    // Free IRQ
}

void QEMUBSP::enable_irq(uint32_t irq, uint32_t core_id) {
    // Enable IRQ in GIC
}

void QEMUBSP::disable_irq(uint32_t irq, uint32_t core_id) {
    // Disable IRQ in GIC
}

void QEMUBSP::set_irq_priority(uint32_t irq, uint32_t priority) {
    // Set priority
}

void QEMUBSP::trigger_irq(uint32_t irq, uint32_t core_id) {
    if (cpu_ctx_) {
        cpu_ctx_->signal_irq(irq);
    }
}

void QEMUBSP::trigger_ipi(uint32_t target_core, uint32_t ipi_type) {
    // Would write SGI (ipi_type % 16) to GICD_SGIR; no GIC model yet
}

void QEMUBSP::put_char(char c) {
    // Write to UART
    std::cout << c << std::flush;
}

int QEMUBSP::get_char(bool blocking) {
    // Read from UART
    return -1;
}

bool QEMUBSP::has_input() {
    return false;
}

bool QEMUBSP::load_kernel(const std::string& path, uint64_t load_addr) {
    // Delegate to memory interface
    return false; // Implemented in simulator
}

bool QEMUBSP::load_dtb_at(uint64_t addr) {
    if (!memory_) return false;
    if (device_tree_blob_.empty() && !generate_dtb(device_tree_blob_)) return false;
    core::MemAccessAttrs attrs;
    attrs.is_write = true;
    return memory_->write_physical(addr, device_tree_blob_.data(), device_tree_blob_.size(), attrs) ==
           core::MemResult::OK;
}

bool QEMUBSP::load_initrd(const std::string& path, uint64_t load_addr) {
    return false;
}

void QEMUBSP::boot_kernel(uint64_t entry_point, uint64_t dtb_addr) {
    if (cpu_ctx_) {
        cpu_ctx_->write_pc(entry_point);
        // Set x0 = dtb_addr for Linux kernel
        cpu_ctx_->write_gpr(0, dtb_addr);
    }
}

void QEMUBSP::enter_bootloader() {
    // Enter U-Boot/UEFI
}

void QEMUBSP::power_off() {
    // PSCI SYSTEM_OFF
}

void QEMUBSP::reboot() {
    // PSCI SYSTEM_RESET
}

void QEMUBSP::cpu_sleep(uint32_t core_id) {
    // WFI
}

void QEMUBSP::cpu_wake(uint32_t core_id) {
    // Wake via IPI
}

void QEMUBSP::dump_registers(core::CPUContext* ctx) const {
    if (!ctx) return;
    std::cout << std::hex;
    for (uint32_t i = 0; i < 31; i += 2) {
        std::cout << "  x" << std::dec << i << std::hex << "=0x" << ctx->read_gpr(i);
        if (i + 1 < 31) std::cout << "  x" << std::dec << i + 1 << std::hex << "=0x" << ctx->read_gpr(i + 1);
        std::cout << "\n";
    }
    std::cout << "  pc=0x" << ctx->read_pc() << "  sp=0x" << ctx->read_sp()
              << "  pstate=0x" << ctx->read_pstate() << std::dec << "\n";
}

void QEMUBSP::dump_memory_map() const {
    auto regions = get_memory_map();
    std::cout << "Memory Map:\n";
    for (const auto& r : regions) {
        std::cout << "  0x" << std::hex << r.base_addr << " - 0x" << (r.base_addr + r.size - 1)
                  << " (" << std::dec << r.size << " bytes) " << r.name << "\n";
    }
}

void QEMUBSP::dump_device_tree() const {
    std::cout << "Device Tree: (not implemented)\n";
}

void QEMUBSP::register_callback(uint32_t event_id, EventCallback cb) {
    callbacks_[event_id] = cb;
}

std::string QEMUBSP::get_qemu_machine_type() const {
    return qemu_machine_;
}

std::vector<std::string> QEMUBSP::get_qemu_args() const {
    std::vector<std::string> args;
    args.push_back("-machine");
    args.push_back(qemu_machine_);
    args.push_back("-cpu");
    args.push_back(qemu_cpu_);
    args.push_back("-smp");
    args.push_back(std::to_string(config_.cpu_count));
    args.push_back("-m");
    args.push_back(std::to_string(config_.memory_size / (1024*1024)));
    return args;
}

std::string QEMUBSP::get_qemu_cpu_model() const {
    return qemu_cpu_;
}

bool QEMUBSP::connect_qemu_monitor(const std::string& socket_path) {
    // Connect to QEMU monitor socket
    return false;
}

void QEMUBSP::disconnect_qemu_monitor() {
    // Disconnect
}

std::string QEMUBSP::qemu_monitor_command(const std::string& cmd) {
    // Send command to QEMU monitor
    return "";
}

bool QEMUBSP::start_cosim(uint16_t gdb_port) {
    // Start co-simulation with QEMU
    cosim_active_ = true;
    return true;
}

void QEMUBSP::stop_cosim() {
    cosim_active_ = false;
}

bool QEMUBSP::sync_state_with_qemu() {
    // Synchronize register/memory state with QEMU
    return false;
}

} // namespace rtos_sim::bsps
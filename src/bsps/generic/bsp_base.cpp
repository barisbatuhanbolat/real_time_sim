#include "bsps/bsp_base.hpp"
#include "bsps/generic/bsp_base.hpp"
#include "core/memory.hpp"
#include "core/cpu_state.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "bsps/qemu/qemu_bsp.hpp"
#include <algorithm>
#include <cctype>
#include <iostream>

namespace rtos_sim::bsps {

BSPBase::BSPBase(const BoardConfig& config) : config_(config) {}

GenericBSP::GenericBSP(const BoardConfig& config, arch::ArchId arch)
    : BSPBase(config),
      arch_(arch != arch::ArchId::INVALID ? arch : arch_from_cpu_type(config.cpu_type)) {}

arch::ArchId GenericBSP::arch_from_cpu_type(const std::string& cpu_type) {
    std::string t = cpu_type;
    std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return std::tolower(c); });
    auto has = [&](const char* s) { return t.find(s) != std::string::npos; };

    if (has("ppc64") || has("power") || has("970") || has("e5500") || has("e6500")) return arch::ArchId::PPC64;
    if (has("ppc") || has("e500") || has("e300") || has("e600") || has("440") || has("405") ||
        has("750") || has("7400") || has("7450")) return arch::ArchId::PPC32;
    if (has("x86") || has("intel") || has("amd") || has("core") || has("skylake") || has("haswell") ||
        has("zen") || has("atom") || has("qemu64") || has("epyc") || has("xeon")) return arch::ArchId::X86_64;
    return arch::ArchId::AARCH64; // cortex-*, neoverse-*, generic, empty
}

GenericBSP::~GenericBSP() = default;

const char* GenericBSP::get_name() const {
    return "generic";
}

const char* GenericBSP::get_version() const {
    return "1.0";
}

BSPType GenericBSP::get_type() const {
    return BSPType::GENERIC;
}

arch::ArchId GenericBSP::get_arch() const {
    return arch_;
}

bool GenericBSP::validate_config() const {
    return config_.memory_size > 0 && config_.cpu_count > 0;
}

bool GenericBSP::initialize(core::MemoryInterface* memory, core::CPUContext* ctx) {
    memory_ = memory;
    cpu_ctx_ = ctx;

    // Map basic memory
    for (const auto& region : get_memory_map()) {
        memory_->map_region(region);
    }

    return true;
}

void GenericBSP::reset(core::MemoryInterface* memory, core::CPUContext* ctx) {
    ctx->write_pc(config_.memory_base);
    ctx->write_sp(config_.memory_base + config_.memory_size - 0x1000);
}

void GenericBSP::shutdown(core::MemoryInterface* memory) {
    // Nothing to do
}

std::vector<core::MemRegion> GenericBSP::get_memory_map() const {
    std::vector<core::MemRegion> regions;

    core::MemRegion ram;
    ram.base_addr = config_.memory_base;
    ram.size = config_.memory_size;
    ram.type = core::MemType::NORMAL_WB;
    ram.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::EXEC | core::MemAttr::CACHEABLE | core::MemAttr::SHAREABLE;
    ram.region_id = 0;
    ram.name = "RAM";
    regions.push_back(ram);

    return regions;
}

std::vector<core::MemRegion> GenericBSP::get_device_regions() const {
    return {};
}

bool GenericBSP::load_dtb(const std::string& path) {
    return false;
}

bool GenericBSP::generate_dtb(std::vector<uint8_t>& output) {
    return false;
}

const DTNode* GenericBSP::get_device_tree() const {
    return nullptr;
}

bool GenericBSP::bring_up_core(uint32_t core_id, core::CPUContext* ctx) {
    if (auto* aarch64_ctx = dynamic_cast<arch::aarch64::CPUContextAArch64*>(ctx)) {
        aarch64_ctx->write_sysreg(static_cast<uint32_t>(arch::aarch64::SysReg::MPIDR_EL1),
                                   0x80000000 | (core_id & 0xFF));
    }
    return true;
}

void GenericBSP::shut_down_core(uint32_t core_id, core::CPUContext* ctx) {
}

void GenericBSP::send_ipi(uint32_t target_core, uint32_t ipi_type, void* data) {
}

uint64_t GenericBSP::get_timer_frequency() const {
    return 100000000; // 100 MHz
}

void GenericBSP::setup_timer(uint32_t core_id, core::CPUContext* ctx, uint64_t interval_cycles) {
    if (auto* aarch64_ctx = dynamic_cast<arch::aarch64::CPUContextAArch64*>(ctx)) {
        uint64_t cval = aarch64_ctx->read_cntpct() + interval_cycles;
        aarch64_ctx->write_sysreg(static_cast<uint32_t>(arch::aarch64::SysReg::CNTP_CVAL_EL0), cval);
        aarch64_ctx->write_sysreg(static_cast<uint32_t>(arch::aarch64::SysReg::CNTP_CTL_EL0), 1);
    }
}

void GenericBSP::acknowledge_timer(uint32_t core_id) {
}

void GenericBSP::setup_interrupt_controller(core::CPUContext* ctx) {
}

uint32_t GenericBSP::allocate_irq(uint32_t core_id, bool fiq) {
    return 32 + core_id * 16;
}

void GenericBSP::free_irq(uint32_t irq) {
}

void GenericBSP::enable_irq(uint32_t irq, uint32_t core_id) {
}

void GenericBSP::disable_irq(uint32_t irq, uint32_t core_id) {
}

void GenericBSP::set_irq_priority(uint32_t irq, uint32_t priority) {
}

void GenericBSP::trigger_irq(uint32_t irq, uint32_t core_id) {
    if (cpu_ctx_) cpu_ctx_->signal_irq(irq);
}

void GenericBSP::trigger_ipi(uint32_t target_core, uint32_t ipi_type) {
}

void GenericBSP::put_char(char c) {
    std::cout << c << std::flush;
}

int GenericBSP::get_char(bool blocking) {
    return -1;
}

bool GenericBSP::has_input() {
    return false;
}

bool GenericBSP::load_kernel(const std::string& path, uint64_t load_addr) {
    return false;
}

bool GenericBSP::load_dtb_at(uint64_t addr) {
    return false;
}

bool GenericBSP::load_initrd(const std::string& path, uint64_t load_addr) {
    return false;
}

void GenericBSP::boot_kernel(uint64_t entry_point, uint64_t dtb_addr) {
    if (cpu_ctx_) {
        cpu_ctx_->write_pc(entry_point);
        cpu_ctx_->write_gpr(0, dtb_addr);
    }
}

void GenericBSP::enter_bootloader() {
}

void GenericBSP::power_off() {
}

void GenericBSP::reboot() {
}

void GenericBSP::cpu_sleep(uint32_t core_id) {
}

void GenericBSP::cpu_wake(uint32_t core_id) {
}

void GenericBSP::dump_registers(core::CPUContext* ctx) const {
    std::cout << "PC: 0x" << std::hex << ctx->read_pc() << std::dec << "\n";
    std::cout << "SP: 0x" << std::hex << ctx->read_sp() << std::dec << "\n";
}

void GenericBSP::dump_memory_map() const {
    auto regions = get_memory_map();
    for (const auto& r : regions) {
        std::cout << "  0x" << std::hex << r.base_addr << " - 0x" << (r.base_addr + r.size - 1)
                  << " (" << std::dec << r.size << " bytes) " << r.name << "\n";
    }
}

void GenericBSP::dump_device_tree() const {
    std::cout << "No device tree\n";
}

void GenericBSP::register_callback(uint32_t event_id, EventCallback cb) {
    callbacks_[event_id] = cb;
}

// BSP Factory implementation
BSPFactory& BSPFactory::instance() {
    static BSPFactory factory;
    return factory;
}

void BSPFactory::register_bsp(const std::string& name, CreatorFunc creator, arch::ArchId arch) {
    BSPEntry entry;
    entry.creator = std::move(creator);
    entry.arch = arch;
    entry.type = name.rfind("qemu-", 0) == 0 ? BSPType::QEMU_MACHINE : BSPType::GENERIC;
    entry.description = name;
    bsps_[name] = std::move(entry);
}

std::unique_ptr<BSPBase> BSPFactory::create_bsp(const std::string& name, const BoardConfig& config) {
    auto it = bsps_.find(name);
    if (it != bsps_.end()) {
        return it->second.creator(config);
    }
    return nullptr;
}

std::vector<std::string> BSPFactory::list_bsps(arch::ArchId arch) const {
    std::vector<std::string> result;
    for (const auto& [name, entry] : bsps_) {
        if (arch == arch::ArchId::INVALID || entry.arch == arch) {
            result.push_back(name);
        }
    }
    return result;
}

std::vector<std::string> BSPFactory::list_bsps_by_type(BSPType type) const {
    std::vector<std::string> result;
    for (const auto& [name, entry] : bsps_) {
        if (entry.type == type) {
            result.push_back(name);
        }
    }
    return result;
}

void BSPFactory::register_builtins() {
    static bool done = false;
    if (done) return;
    done = true;

    auto& f = instance();
    using arch::ArchId;

    // Generic boards, one per supported architecture
    f.register_bsp("generic", [](const BoardConfig& c) {
        return std::make_unique<GenericBSP>(c);
    }, ArchId::AARCH64);
    f.register_bsp("generic-aarch64", [](const BoardConfig& c) {
        return std::make_unique<GenericBSP>(c, ArchId::AARCH64);
    }, ArchId::AARCH64);
    f.register_bsp("generic-ppc32", [](const BoardConfig& c) {
        return std::make_unique<GenericBSP>(c, ArchId::PPC32);
    }, ArchId::PPC32);
    f.register_bsp("generic-ppc64", [](const BoardConfig& c) {
        return std::make_unique<GenericBSP>(c, ArchId::PPC64);
    }, ArchId::PPC64);
    f.register_bsp("generic-x86_64", [](const BoardConfig& c) {
        return std::make_unique<GenericBSP>(c, ArchId::X86_64);
    }, ArchId::X86_64);

    // QEMU machines
    auto qemu = [](const char* machine, const char* default_cpu) {
        return [machine, default_cpu](const BoardConfig& c) -> std::unique_ptr<BSPBase> {
            return std::make_unique<QEMUBSP>(c, machine, c.cpu_type.empty() ? default_cpu : c.cpu_type);
        };
    };
    f.register_bsp("qemu-virt", qemu("virt", "cortex-a72"), ArchId::AARCH64);
    f.register_bsp("qemu-raspi3", qemu("raspi3", "cortex-a53"), ArchId::AARCH64);
    f.register_bsp("qemu-ppc", qemu("ppc", "ppc440"), ArchId::PPC32);
    f.register_bsp("qemu-ppc64", qemu("ppc64", "power9"), ArchId::PPC64);
    f.register_bsp("qemu-x86", qemu("pc", "skylake"), ArchId::X86_64);
    f.register_bsp("qemu-x86_64", qemu("pc", "skylake"), ArchId::X86_64);
}

} // namespace rtos_sim::bsps
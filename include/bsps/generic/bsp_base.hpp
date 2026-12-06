#pragma once

#include "bsps/bsp_base.hpp"
#include <string>
#include <vector>

namespace rtos_sim::bsps {

// Minimal board: one RAM bank, no devices. Usable for any architecture; the
// architecture is given explicitly or derived from BoardConfig::cpu_type.
class GenericBSP : public BSPBase {
public:
    explicit GenericBSP(const BoardConfig& config, arch::ArchId arch = arch::ArchId::INVALID);
    ~GenericBSP() override;

    // Identification
    const char* get_name() const override;
    const char* get_version() const override;
    BSPType get_type() const override;
    arch::ArchId get_arch() const override;
    bool validate_config() const override;

    // Hardware initialization
    bool initialize(core::MemoryInterface* memory, core::CPUContext* ctx) override;
    void reset(core::MemoryInterface* memory, core::CPUContext* ctx) override;
    void shutdown(core::MemoryInterface* memory) override;

    // Memory map
    std::vector<core::MemRegion> get_memory_map() const override;
    std::vector<core::MemRegion> get_device_regions() const override;

    // Device tree
    const DTNode* get_device_tree() const override;
    bool load_dtb(const std::string& path) override;
    bool generate_dtb(std::vector<uint8_t>& output) override;

    // CPU/MP
    bool bring_up_core(uint32_t core_id, core::CPUContext* ctx) override;
    void shut_down_core(uint32_t core_id, core::CPUContext* ctx) override;
    void send_ipi(uint32_t target_core, uint32_t ipi_type, void* data) override;

    // Timer/interrupt controller
    uint64_t get_timer_frequency() const override;
    void setup_timer(uint32_t core_id, core::CPUContext* ctx, uint64_t interval_cycles) override;
    void acknowledge_timer(uint32_t core_id) override;
    void setup_interrupt_controller(core::CPUContext* ctx) override;
    uint32_t allocate_irq(uint32_t core_id, bool fiq = false) override;
    void free_irq(uint32_t irq) override;
    void enable_irq(uint32_t irq, uint32_t core_id) override;
    void disable_irq(uint32_t irq, uint32_t core_id) override;
    void set_irq_priority(uint32_t irq, uint32_t priority) override;
    void trigger_irq(uint32_t irq, uint32_t core_id) override;
    void trigger_ipi(uint32_t target_core, uint32_t ipi_type) override;

    // Console
    void put_char(char c) override;
    int get_char(bool blocking = false) override;
    bool has_input() override;

    // Boot
    bool load_kernel(const std::string& path, uint64_t load_addr) override;
    bool load_dtb_at(uint64_t addr) override;
    bool load_initrd(const std::string& path, uint64_t load_addr) override;
    void boot_kernel(uint64_t entry_point, uint64_t dtb_addr) override;
    void enter_bootloader() override;

    // Power management
    void power_off() override;
    void reboot() override;
    void cpu_sleep(uint32_t core_id) override;
    void cpu_wake(uint32_t core_id) override;

    // Debug
    void dump_registers(core::CPUContext* ctx) const override;
    void dump_memory_map() const override;
    void dump_device_tree() const override;

    void register_callback(uint32_t event_id, EventCallback cb) override;

    // Map a CPU model / type string ("cortex-a72", "e500", "power9", "skylake"...) to an architecture
    static arch::ArchId arch_from_cpu_type(const std::string& cpu_type);

private:
    arch::ArchId arch_;
};

} // namespace rtos_sim::bsps

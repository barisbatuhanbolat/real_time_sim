#pragma once

#include "core/cpu_state.hpp"
#include "core/memory.hpp"
#include "core/event_queue.hpp"
#include "rtos/kernel.hpp"
#include <cstdint>
#include <string>
#include <vector>
#include <memory>
#include <map>
#include <functional>
#include <optional>

namespace rtos_sim::bsps {

// BSP types
enum class BSPType : uint8_t {
    GENERIC      = 0, // Generic/basic board
    QEMU_VIRT    = 1, // QEMU virt machine
    QEMU_MACHINE = 2, // Specific QEMU machine (raspi3, virt, etc.)
    HARDWARE     = 3, // Real hardware
    CUSTOM       = 0xFF,
};

// Device tree node (simplified)
struct DTNode {
    std::string name;
    std::string compatible;
    std::map<std::string, std::vector<uint8_t>> properties;
    std::vector<DTNode> children;
    uint64_t phandle = 0;
    DTNode* parent = nullptr;

    // Helper methods
    bool has_property(const std::string& name) const;
    std::optional<uint64_t> get_u64(const std::string& name) const;
    std::optional<uint32_t> get_u32(const std::string& name) const;
    std::optional<std::string> get_string(const std::string& name) const;
    std::vector<uint64_t> get_u64_array(const std::string& name) const;
    std::vector<uint32_t> get_u32_array(const std::string& name) const;
    DTNode* find_child(const std::string& name);
    const DTNode* find_child(const std::string& name) const;
    std::vector<DTNode*> find_compatible(const std::string& compatible);
};

// Board configuration
struct BoardConfig {
    std::string name;
    std::string revision;
    std::string manufacturer;
    std::string cpu_type;
    uint32_t cpu_count = 1;
    uint64_t cpu_freq_hz = 1000000000; // 1 GHz
    uint64_t memory_base = 0x80000000;
    uint64_t memory_size = 0x40000000; // 1 GB
    std::vector<std::pair<uint64_t, uint64_t>> memory_regions; // (base, size)
    std::string dtb_path; // Device tree blob path
    std::string kernel_cmdline;
    std::map<std::string, std::string> firmware_env; // U-Boot/UEFI variables
};

// Base BSP class
class BSPBase {
public:
    explicit BSPBase(const BoardConfig& config);
    virtual ~BSPBase() = default;

    // BSP identification
    virtual const char* get_name() const = 0;
    virtual const char* get_version() const = 0;
    virtual BSPType get_type() const = 0;
    virtual arch::ArchId get_arch() const = 0;

    // Board configuration
    const BoardConfig& get_config() const { return config_; }
    virtual bool validate_config() const = 0;

    // Hardware initialization
    virtual bool initialize(core::MemoryInterface* memory, core::CPUContext* ctx) = 0;
    virtual void reset(core::MemoryInterface* memory, core::CPUContext* ctx) = 0;
    virtual void shutdown(core::MemoryInterface* memory) = 0;

    // Memory map
    virtual std::vector<core::MemRegion> get_memory_map() const = 0;
    virtual std::vector<core::MemRegion> get_device_regions() const = 0;

    // Device tree
    virtual const DTNode* get_device_tree() const = 0;
    virtual bool load_dtb(const std::string& path) = 0;
    virtual bool generate_dtb(std::vector<uint8_t>& output) = 0;

    // CPU/MP initialization
    virtual bool bring_up_core(uint32_t core_id, core::CPUContext* ctx) = 0;
    virtual void shut_down_core(uint32_t core_id, core::CPUContext* ctx) = 0;
    virtual void send_ipi(uint32_t target_core, uint32_t ipi_type, void* data) = 0;

    // Timer/interrupt controller
    virtual uint64_t get_timer_frequency() const = 0;
    virtual void setup_timer(uint32_t core_id, core::CPUContext* ctx, uint64_t interval_cycles) = 0;
    virtual void acknowledge_timer(uint32_t core_id) = 0;
    virtual void setup_interrupt_controller(core::CPUContext* ctx) = 0;
    virtual uint32_t allocate_irq(uint32_t core_id, bool fiq = false) = 0;
    virtual void free_irq(uint32_t irq) = 0;
    virtual void enable_irq(uint32_t irq, uint32_t core_id) = 0;
    virtual void disable_irq(uint32_t irq, uint32_t core_id) = 0;
    virtual void set_irq_priority(uint32_t irq, uint32_t priority) = 0;
    virtual void trigger_irq(uint32_t irq, uint32_t core_id) = 0;
    virtual void trigger_ipi(uint32_t target_core, uint32_t ipi_type) = 0;

    // Console/serial
    virtual void put_char(char c) = 0;
    virtual int get_char(bool blocking = false) = 0;
    virtual bool has_input() = 0;

    // Firmware/bootloader interface
    virtual bool load_kernel(const std::string& path, uint64_t load_addr) = 0;
    virtual bool load_dtb_at(uint64_t addr) = 0;
    virtual bool load_initrd(const std::string& path, uint64_t load_addr) = 0;
    virtual void boot_kernel(uint64_t entry_point, uint64_t dtb_addr) = 0;
    virtual void enter_bootloader() = 0;

    // Power management
    virtual void power_off() = 0;
    virtual void reboot() = 0;
    virtual void cpu_sleep(uint32_t core_id) = 0;
    virtual void cpu_wake(uint32_t core_id) = 0;

    // Debug
    virtual void dump_registers(core::CPUContext* ctx) const = 0;
    virtual void dump_memory_map() const = 0;
    virtual void dump_device_tree() const = 0;

    // Event callbacks
    using EventCallback = std::function<void(uint32_t, void*)>;
    virtual void register_callback(uint32_t event_id, EventCallback cb) = 0;

protected:
    BoardConfig config_;
    std::unique_ptr<DTNode> device_tree_root_;
    core::MemoryInterface* memory_ = nullptr;
    core::CPUContext* cpu_ctx_ = nullptr;
    core::EventQueue* event_queue_ = nullptr;
    rtos::Kernel* kernel_ = nullptr;
    std::map<uint32_t, EventCallback> callbacks_;
};

// BSP factory
class BSPFactory {
public:
    using CreatorFunc = std::function<std::unique_ptr<BSPBase>(const BoardConfig&)>;

    static BSPFactory& instance();

    void register_bsp(const std::string& name, CreatorFunc creator, arch::ArchId arch);
    std::unique_ptr<BSPBase> create_bsp(const std::string& name, const BoardConfig& config);
    std::vector<std::string> list_bsps(arch::ArchId arch = arch::ArchId::INVALID) const;
    std::vector<std::string> list_bsps_by_type(BSPType type) const;

    // Built-in BSPs
    static void register_builtins();

private:
    struct BSPEntry {
        CreatorFunc creator;
        arch::ArchId arch;
        BSPType type;
        std::string description;
    };
    std::map<std::string, BSPEntry> bsps_;
};

// QEMU-specific BSP base
class QEMUBSPBase : public BSPBase {
public:
    explicit QEMUBSPBase(const BoardConfig& config);
    ~QEMUBSPBase() override;

    BSPType get_type() const override { return BSPType::QEMU_MACHINE; }

    // QEMU-specific
    virtual std::string get_qemu_machine_type() const = 0;
    virtual std::vector<std::string> get_qemu_args() const = 0;
    virtual std::string get_qemu_cpu_model() const = 0;

    // QEMU monitor integration
    virtual bool connect_qemu_monitor(const std::string& socket_path) = 0;
    virtual void disconnect_qemu_monitor() = 0;
    virtual std::string qemu_monitor_command(const std::string& cmd) = 0;

    // Co-simulation
    virtual bool start_cosim(uint16_t gdb_port) = 0;
    virtual void stop_cosim() = 0;
    virtual bool sync_state_with_qemu() = 0;

protected:
    std::string qemu_machine_;
    std::string qemu_cpu_;
    int qemu_monitor_fd_ = -1;
    bool cosim_active_ = false;
};

} // namespace rtos_sim::bsps
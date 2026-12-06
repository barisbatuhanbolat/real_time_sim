#pragma once

#include "arch_traits.hpp"
#include <cstdint>
#include <array>
#include <vector>
#include <memory>
#include <functional>

namespace rtos_sim::core {

// Exception/interrupt vector types
enum class ExceptionClass : uint8_t {
    SYNC_INVALID       = 0,
    IRQ                = 1,
    FIQ                = 2,
    SERROR             = 3,
    SYSCALL            = 4,
    DATA_ABORT         = 5,
    INSTR_ABORT        = 6,
    ALIGNMENT          = 7,
    DEBUG              = 8,
    VECTOR_CATCH       = 9,
    HYPERVISOR_TRAP    = 10,
    MONITOR_TRAP       = 11,
    SMC                = 12,
    HVC                = 13,
    SVC                = 14,
    INSTR_UNDEF        = 15,
    FP_EXCEPTION       = 16,
    // Architecture-specific exceptions follow
    ARCH_SPECIFIC_BASE = 0x80,
};

// Processor privilege levels
enum class PrivilegeLevel : uint8_t {
    USER    = 0,  // EL0 / User mode / Ring 3
    SUPERVISOR = 1, // EL1 / Supervisor / Ring 1-2 (varies)
    HYPERVISOR = 2, // EL2 / Hypervisor / Ring 0 (host)
    SECURE    = 3,  // EL3 / Secure monitor / Ring -1 (firmware)
};

// Execution state
enum class ExecutionState : uint8_t {
    AARCH64 = 0,
    AARCH32 = 1,
    PPC32   = 2,
    PPC64   = 3,
    X86_64  = 4,
    X86_32  = 5,
};

// Memory access attributes
struct MemAccessAttrs {
    bool is_write = false;
    bool is_atomic = false;
    bool is_exclusive = false;
    bool is_vector = false;
    bool is_privileged = true;
    uint8_t size = 8; // bytes
    uint8_t alignment = 0;
    uint32_t access_id = 0; // For tracking/ordering
};

// CPU context - architecture-independent view
class CPUContext {
public:
    virtual ~CPUContext() = default;

    // Architecture identification
    virtual arch::ArchId get_arch_id() const = 0;
    virtual const char* get_arch_name() const = 0;
    virtual uint32_t get_core_id() const { return 0; }

    // Register access (architecture-independent indices)
    virtual uint64_t read_gpr(uint32_t index) const = 0;
    virtual void write_gpr(uint32_t index, uint64_t value) = 0;
    virtual uint64_t read_pc() const = 0;
    virtual void write_pc(uint64_t value) = 0;
    virtual uint64_t read_sp() const = 0;
    virtual void write_sp(uint64_t value) = 0;
    virtual uint64_t read_lr() const = 0; // Link register / return address
    virtual void write_lr(uint64_t value) = 0;

    // Processor state
    virtual uint64_t read_pstate() const = 0;
    virtual void write_pstate(uint64_t value) = 0;
    virtual PrivilegeLevel get_privilege_level() const = 0;
    virtual void set_privilege_level(PrivilegeLevel level) = 0;
    virtual ExecutionState get_execution_state() const = 0;

    // System registers (by architecture-specific encoding)
    virtual uint64_t read_sysreg(uint32_t reg_id) const = 0;
    virtual void write_sysreg(uint32_t reg_id, uint64_t value) = 0;

    // Floating-point / SIMD
    virtual void read_fpr(uint32_t index, void* dest, size_t size) const = 0;
    virtual void write_fpr(uint32_t index, const void* src, size_t size) = 0;

    // Cycle-accurate counters
    virtual uint64_t get_cycle_count() const = 0;
    virtual void add_cycles(uint64_t cycles) = 0;
    virtual uint64_t get_instr_count() const = 0;
    virtual void increment_instr_count() = 0;

    // Exception handling
    virtual void take_exception(ExceptionClass ec, uint64_t syndrome = 0, uint64_t address = 0) = 0;
    virtual void return_from_exception() = 0;
    virtual bool is_in_exception() const = 0;

    // Interrupt state
    virtual bool interrupts_enabled() const = 0;
    virtual void set_interrupts_enabled(bool enabled) = 0;
    virtual void signal_irq(uint32_t irq_num) = 0;
    virtual void signal_fiq(uint32_t fiq_num) = 0;
    virtual void clear_irq(uint32_t irq_num) = 0;
    virtual void clear_fiq(uint32_t fiq_num) = 0;

    // Debug/trace
    virtual void set_breakpoint(uint64_t address, bool enabled) = 0;
    virtual void set_watchpoint(uint64_t address, uint8_t size, bool read, bool write) = 0;
    virtual void clear_breakpoint(uint64_t address) = 0;
    virtual void clear_watchpoint(uint64_t address) = 0;

    // Context save/restore (for context switching)
    virtual std::vector<uint8_t> save_context() const = 0;
    virtual void restore_context(const std::vector<uint8_t>& data) = 0;
    virtual size_t get_context_size() const = 0;

    // Architecture-specific register access
    virtual uint64_t read_raw_reg(uint32_t reg_id) const = 0;
    virtual void write_raw_reg(uint32_t reg_id, uint64_t value) = 0;
};

// Multi-core CPU state
struct CoreState {
    uint32_t core_id = 0;
    std::unique_ptr<CPUContext> context;
    bool running = false;
    bool halted = false;
    uint64_t last_switch_cycle = 0;

    // Performance counters
    uint64_t instructions_retired = 0;
    uint64_t cycles_elapsed = 0;
    uint64_t cache_misses = 0;
    uint64_t branch_mispredicts = 0;
    uint64_t exceptions_taken = 0;
    uint64_t interrupts_handled = 0;
};

// CPU cluster / socket topology
struct ClusterTopology {
    uint32_t cluster_id = 0;
    std::vector<uint32_t> core_ids;
    uint64_t shared_l2_size = 0;
    uint64_t shared_l3_size = 0;
    bool shared_fpu = false;
};

struct SystemTopology {
    std::vector<ClusterTopology> clusters;
    uint32_t total_cores = 0;
    uint64_t system_clock_hz = 1000000000; // 1 GHz default

    uint32_t get_cluster_for_core(uint32_t core_id) const {
        for (const auto& cluster : clusters) {
            for (uint32_t cid : cluster.core_ids) {
                if (cid == core_id) return cluster.cluster_id;
            }
        }
        return 0;
    }
};

} // namespace rtos_sim::core
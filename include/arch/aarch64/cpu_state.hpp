#pragma once

#include "core/cpu_state.hpp"
#include "arch/aarch64/registers.hpp"
#include <memory>
#include <array>
#include <vector>

namespace rtos_sim::arch::aarch64 {

// AArch64 CPU context implementation
class CPUContextAArch64 final : public core::CPUContext { // final: lets the run loop devirtualize
public:
    CPUContextAArch64(uint32_t core_id = 0);
    ~CPUContextAArch64() override = default;

    // Architecture identification
    arch::ArchId get_arch_id() const override { return arch::ArchId::AARCH64; }
    const char* get_arch_name() const override { return "aarch64"; }

    // Register access (architecture-independent indices)
    uint64_t read_gpr(uint32_t index) const override;
    void write_gpr(uint32_t index, uint64_t value) override;
    uint64_t read_pc() const override { return regs_.pc; }
    void write_pc(uint64_t value) override { regs_.pc = value; }
    uint64_t read_sp() const override { return regs_.get_sp(); }
    void write_sp(uint64_t value) override { regs_.get_sp() = value; }
    uint64_t read_lr() const override { return regs_.x[static_cast<uint8_t>(LR)]; }
    void write_lr(uint64_t value) override { regs_.x[static_cast<uint8_t>(LR)] = value; }

    // Processor state
    uint64_t read_pstate() const override { return regs_.pstate; }
    void write_pstate(uint64_t value) override { restore_pstate(value); } // keeps current_el in sync
    core::PrivilegeLevel get_privilege_level() const override;
    void set_privilege_level(core::PrivilegeLevel level) override;
    core::ExecutionState get_execution_state() const override { return core::ExecutionState::AARCH64; }

    // System registers
    uint64_t read_sysreg(uint32_t reg_id) const override;
    void write_sysreg(uint32_t reg_id, uint64_t value) override;

    // Floating-point / SIMD
    void read_fpr(uint32_t index, void* dest, size_t size) const override;
    void write_fpr(uint32_t index, const void* src, size_t size) override;

    // Cycle-accurate counters
    uint64_t get_cycle_count() const override { return cycle_count_; }
    void add_cycles(uint64_t cycles) override { cycle_count_ += cycles; }
    uint64_t get_instr_count() const override { return instr_count_; }
    void increment_instr_count() override { instr_count_++; }

    // Exception handling
    void take_exception(core::ExceptionClass ec, uint64_t syndrome = 0, uint64_t address = 0) override;
    void return_from_exception() override;
    bool is_in_exception() const override { return in_exception_; }

    // Interrupt state
    bool interrupts_enabled() const override;
    void set_interrupts_enabled(bool enabled) override;
    void signal_irq(uint32_t irq_num) override;
    void signal_fiq(uint32_t fiq_num) override;
    void clear_irq(uint32_t irq_num) override;
    void clear_fiq(uint32_t fiq_num) override;

    // Debug/trace
    void set_breakpoint(uint64_t address, bool enabled) override;
    void set_watchpoint(uint64_t address, uint8_t size, bool read, bool write) override;
    void clear_breakpoint(uint64_t address) override;
    void clear_watchpoint(uint64_t address) override;

    // Context save/restore
    std::vector<uint8_t> save_context() const override;
    void restore_context(const std::vector<uint8_t>& data) override;
    size_t get_context_size() const override;

    // Architecture-specific register access
    uint64_t read_raw_reg(uint32_t reg_id) const override;
    void write_raw_reg(uint32_t reg_id, uint64_t value) override;

    // AArch64-specific methods
    uint32_t get_core_id() const override { return core_id_; }
    RegisterFile& get_regs() { return regs_; }
    const RegisterFile& get_regs() const { return regs_; }

    // Pending interrupt state (for the simulator's interrupt delivery)
    bool has_pending_irq() const { return (pending_irqs_ & enabled_irqs_) != 0; }
    bool has_pending_fiq() const { return (pending_fiqs_ & enabled_fiqs_) != 0; }

    ExceptionLevel get_current_el() const { return regs_.current_el; }
    void set_current_el(ExceptionLevel el);

    // System register access by encoding
    uint64_t read_sysreg_encoded(uint8_t op0, uint8_t op1, uint8_t crn, uint8_t crm, uint8_t op2) const;
    void write_sysreg_encoded(uint8_t op0, uint8_t op1, uint8_t crn, uint8_t crm, uint8_t op2, uint64_t value);

    // PSTATE helpers
    bool get_pstate_bit(PSTATEBit bit) const;
    void set_pstate_bit(PSTATEBit bit, bool value);
    uint64_t get_nzcv() const;
    void set_nzcv(uint64_t nzcv);
    uint64_t get_daif() const;
    void set_daif(uint64_t daif);

    // Condition code evaluation
    bool test_condition(uint32_t cond) const;

    // Exception vector base address
    uint64_t get_vbar() const;
    void set_vbar(uint64_t vbar);

    // Timer access. The generic-timer counter runs at CNTFRQ, derived from the core clock.
    uint64_t read_cntpct() const;
    uint64_t read_cntvct() const;
    uint64_t read_cntfrq() const;
    void set_cpu_frequency(uint64_t hz) { cpu_freq_hz_ = hz ? hz : 1; }
    uint64_t get_cpu_frequency() const { return cpu_freq_hz_; }
    // Core cycle at which the physical counter reaches `count` (for timer deadlines)
    uint64_t cycle_for_counter(uint64_t count) const;

    // Cache/TLB operations
    void tlb_invalidate_all();
    void tlb_invalidate_va(uint64_t va);
    void icache_invalidate_all();
    void dcache_clean_invalidate(uint64_t va, size_t size);

private:
    RegisterFile regs_;
    uint32_t core_id_ = 0;
    uint64_t cycle_count_ = 0;
    uint64_t instr_count_ = 0;
    uint64_t cpu_freq_hz_ = 1000000000ULL;
    bool in_exception_ = false;

    // Interrupt state
    uint64_t pending_irqs_ = 0;
    uint64_t pending_fiqs_ = 0;
    uint64_t enabled_irqs_ = ~0ULL;
    uint64_t enabled_fiqs_ = ~0ULL;

    // Breakpoints/watchpoints
    struct Breakpoint {
        uint64_t address = 0;
        bool enabled = false;
    };
    struct Watchpoint {
        uint64_t address = 0;
        uint8_t size = 0;
        bool read = false;
        bool write = false;
        bool enabled = false;
    };
    std::vector<Breakpoint> breakpoints_;
    std::vector<Watchpoint> watchpoints_;

    // Exception handling helpers
    void restore_pstate(uint64_t spsr);
    static uint32_t vector_offset(core::ExceptionClass ec, bool from_lower_el, bool sp_elx);
    static ExceptionClass to_esr_class(core::ExceptionClass ec, bool from_lower_el);
};

// AArch64-specific CPU state extensions
struct AArch64CoreState : public core::CoreState {
    // AArch64-specific performance counters
    uint64_t spe_buffer_address = 0;
    uint64_t spe_buffer_size = 0;
    uint64_t spe_collected = 0;

    // SVE state
    uint64_t sve_vl = 128; // Vector length
    bool sve_enabled = false;
    bool sme_enabled = false;

    // Pointer authentication
    uint64_t api_a_key_lo = 0;
    uint64_t api_a_key_hi = 0;
    uint64_t api_b_key_lo = 0;
    uint64_t api_b_key_hi = 0;

    // Memory tagging
    uint64_t mte_tag = 0;
    bool mte_enabled = false;

    // Statistical profiling
    bool spe_enabled = false;
    uint64_t spe_interval = 0;
};

} // namespace rtos_sim::arch::aarch64
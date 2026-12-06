#include "core/cpu_state.hpp"

namespace rtos_sim::arch::ppc64 {

// PowerPC 64-bit CPU context stub
class CPUContextPPC64 : public core::CPUContext {
public:
    arch::ArchId get_arch_id() const override { return arch::ArchId::PPC64; }
    const char* get_arch_name() const override { return "ppc64"; }
    uint64_t read_gpr(uint32_t) const override { return 0; }
    void write_gpr(uint32_t, uint64_t) override {}
    uint64_t read_pc() const override { return 0; }
    void write_pc(uint64_t) override {}
    uint64_t read_sp() const override { return 0; }
    void write_sp(uint64_t) override {}
    uint64_t read_lr() const override { return 0; }
    void write_lr(uint64_t) override {}
    uint64_t read_pstate() const override { return 0; }
    void write_pstate(uint64_t) override {}
    core::PrivilegeLevel get_privilege_level() const override { return core::PrivilegeLevel::USER; }
    void set_privilege_level(core::PrivilegeLevel) override {}
    core::ExecutionState get_execution_state() const override { return core::ExecutionState::PPC64; }
    uint64_t read_sysreg(uint32_t) const override { return 0; }
    void write_sysreg(uint32_t, uint64_t) override {}
    void read_fpr(uint32_t, void*, size_t) const override {}
    void write_fpr(uint32_t, const void*, size_t) override {}
    uint64_t get_cycle_count() const override { return 0; }
    void add_cycles(uint64_t) override {}
    uint64_t get_instr_count() const override { return 0; }
    void increment_instr_count() override {}
    void take_exception(core::ExceptionClass, uint64_t, uint64_t) override {}
    void return_from_exception() override {}
    bool is_in_exception() const override { return false; }
    bool interrupts_enabled() const override { return false; }
    void set_interrupts_enabled(bool) override {}
    void signal_irq(uint32_t) override {}
    void signal_fiq(uint32_t) override {}
    void clear_irq(uint32_t) override {}
    void clear_fiq(uint32_t) override {}
    void set_breakpoint(uint64_t, bool) override {}
    void set_watchpoint(uint64_t, uint8_t, bool, bool) override {}
    void clear_breakpoint(uint64_t) override {}
    void clear_watchpoint(uint64_t) override {}
    std::vector<uint8_t> save_context() const override { return {}; }
    void restore_context(const std::vector<uint8_t>&) override {}
    size_t get_context_size() const override { return 0; }
    uint64_t read_raw_reg(uint32_t) const override { return 0; }
    void write_raw_reg(uint32_t, uint64_t) override {}
};

} // namespace rtos_sim::arch::ppc64
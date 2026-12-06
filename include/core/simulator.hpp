#pragma once

#include "core/cpu_state.hpp"
#include "core/memory.hpp"
#include "core/event_queue.hpp"
#include "core/timing_model.hpp"
#include "core/tracer.hpp"
#include "core/plugin_manager.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/instruction_executor.hpp"
#include "rtos/kernel.hpp"
#include "bsps/bsp_base.hpp"
#include "sim/config.hpp"
#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace rtos_sim::core {

using SimResult = sim::SimResult;

// Instruction-level simulator.
//
// Execution model: each core runs a quantum of cycles in turn on the calling
// thread (deterministic, no locking on the hot path). Quanta end exactly at the
// next kernel tick, timer deadline or queued event, so time-based behaviour is
// cycle-exact while the inner loop only fetches, looks up the decode cache and
// executes.
class Simulator {
public:
    using SimResult = sim::SimResult;

    explicit Simulator(const sim::Config& config);
    ~Simulator();

    Simulator(const Simulator&) = delete;
    Simulator& operator=(const Simulator&) = delete;

    // Initialization
    bool initialize(std::unique_ptr<bsps::BSPBase> bsp);
    void shutdown();

    // Kernel/image loading (call after initialize)
    bool load_kernel(const std::string& path, uint64_t load_addr);
    bool load_dtb(const std::string& path, uint64_t load_addr);
    bool load_initrd(const std::string& path, uint64_t load_addr);

    // Execution control. 0 means "no limit".
    SimResult run(uint64_t max_cycles = 0, uint64_t max_instructions = 0);
    void request_stop();
    void pause();
    void resume();
    bool is_running() const { return running_; }
    bool is_paused() const { return paused_; }

    // Single step (all cores advance together)
    SimResult step(uint32_t core_id = 0);
    SimResult step_cycles(uint64_t cycles, uint32_t core_id = 0);
    SimResult step_instructions(uint64_t instructions, uint32_t core_id = 0);

    // Core control
    uint32_t get_core_count() const { return static_cast<uint32_t>(cores_.size()); }
    CPUContext* get_core_context(uint32_t core_id);
    const CPUContext* get_core_context(uint32_t core_id) const;
    bool start_core(uint32_t core_id);
    bool stop_core(uint32_t core_id);
    void reset_core(uint32_t core_id);

    // Memory access
    MemoryInterface* get_memory() { return memory_.get(); }
    const MemoryInterface* get_memory() const { return memory_.get(); }

    // Event queue
    EventQueue& get_event_queue() { return event_queue_; }
    const EventQueue& get_event_queue() const { return event_queue_; }

    // Tracer
    Tracer& get_tracer() { return tracer_; }
    const Tracer& get_tracer() const { return tracer_; }

    // Timing model
    TimingModel* get_timing_model(uint32_t core_id);
    const TimingModel* get_timing_model(uint32_t core_id) const;

    // Kernel
    rtos::Kernel* get_kernel() { return kernel_.get(); }
    const rtos::Kernel* get_kernel() const { return kernel_.get(); }

    // BSP
    bsps::BSPBase* get_bsp() { return bsp_.get(); }
    const bsps::BSPBase* get_bsp() const { return bsp_.get(); }

    // Plugin manager
    PluginManager& get_plugin_manager() { return plugin_manager_; }

    // Statistics
    void print_statistics() const;
    void reset_statistics();
    uint64_t get_global_cycle() const { return global_cycle_; }

    // Debug
    void dump_state(uint32_t core_id = 0) const;
    void dump_memory(uint64_t addr, size_t size) const;

    // GDB stub interface
    void enable_gdb_stub(uint16_t port);
    void disable_gdb_stub();
    bool is_gdb_connected() const;

    // QEMU co-simulation
    bool start_qemu_cosim(const std::vector<std::string>& qemu_args, uint16_t gdb_port);
    void stop_qemu_cosim();
    bool sync_with_qemu();

private:
    sim::Config config_;

    // Core components
    std::unique_ptr<bsps::BSPBase> bsp_;
    std::unique_ptr<MemoryInterface> memory_;
    PhysicalMemory* phys_mem_ = nullptr;         // memory_ when it is plain RAM (fast fetch path)
    std::unique_ptr<rtos::Kernel> kernel_;
    std::vector<std::unique_ptr<CPUContext>> cores_;
    std::vector<std::unique_ptr<TimingModel>> timing_models_;
    std::vector<arch::aarch64::CPUContextAArch64*> aarch64_cores_; // non-owning views of cores_
    std::vector<std::unique_ptr<arch::aarch64::InstructionExecutorAArch64>> executors_;
    std::vector<bool> core_enabled_;

    // Per-core direct-mapped decode cache, keyed on (pc, instruction bits) so
    // self-modifying code and remapped pages are handled transparently.
    struct DecodeCacheEntry {
        uint64_t pc = ~0ULL;
        uint32_t bits = 0;
        uint32_t cycles = 1;   // cycle estimate, computed once at decode time
        DecodedInstr instr;
    };
    static constexpr size_t DECODE_CACHE_SIZE = 4096; // power of two
    std::vector<std::vector<DecodeCacheEntry>> decode_cache_;

    // Simulation infrastructure
    EventQueue event_queue_;
    Tracer tracer_;
    PluginManager plugin_manager_;

    // Execution state
    std::atomic<bool> running_{false};
    std::atomic<bool> paused_{false};
    std::atomic<bool> stop_requested_{false};
    bool initialized_ = false;
    bool halted_ = false;
    std::string halt_reason_;
    uint64_t global_cycle_ = 0;
    uint64_t total_instructions_ = 0;
    uint64_t next_tick_cycle_ = 0;
    uint64_t tick_interval_ = 0;
    std::vector<uint64_t> fault_pc_;          // last faulting PC per core (fault-loop detection)
    std::vector<uint32_t> fault_repeats_;

    // Statistics
    mutable SimResult last_result_;

    // GDB stub
    class GDBStub* gdb_stub_ = nullptr;

    // QEMU co-simulation
    class QEMUCoSim* qemu_cosim_ = nullptr;

    // Factories
    std::unique_ptr<CPUContext> create_cpu_context(uint32_t core_id);
    std::unique_ptr<TimingModel> create_timing_model(uint32_t core_id);

    // Main loop
    SimResult execute(uint64_t max_cycles, uint64_t max_instructions);
    // Run one core until its cycle counter reaches round_end; returns instructions executed
    uint64_t run_core(uint32_t core_id, uint64_t round_end, uint64_t instr_budget);
    uint64_t next_deadline(uint64_t limit) const;
    void handle_fault(uint32_t core_id, uint64_t pc, ExceptionClass ec, MemResult result);
    bool load_file(const std::string& what, const std::string& path, uint64_t load_addr, size_t* loaded = nullptr);

    // Event processing
    void process_events(uint64_t target_cycle);

    // Interrupt handling
    void check_interrupts(uint32_t core_id);
    void handle_timer_interrupt(uint32_t core_id);

    // Context switching
    void perform_context_switch(uint32_t core_id);

    // Statistics collection
    void collect_statistics();
};

} // namespace rtos_sim::core

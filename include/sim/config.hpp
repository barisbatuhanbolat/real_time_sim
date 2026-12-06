#pragma once

#include "core/arch_traits.hpp"
#include "core/memory.hpp"
#include "core/timing_model.hpp"
#include "core/tracer.hpp"
#include "rtos/kernel.hpp"
#include <string>
#include <vector>
#include <map>
#include <cstdint>
#include <optional>

namespace rtos_sim::sim {

// Simulation configuration
struct Config {
    // Architecture
    arch::ArchId arch = arch::ArchId::AARCH64;
    std::string arch_name = "aarch64";
    std::string cpu_model = "cortex-a72"; // or "generic", "neoverse-n1", etc.

    // BSP
    std::string bsp_name = "qemu-virt";
    std::map<std::string, std::string> bsp_config;

    // System
    uint32_t num_cores = 1;
    uint64_t cpu_freq_hz = 1000000000; // 1 GHz
    uint64_t memory_size = 0x40000000; // 1 GB
    uint64_t memory_base = 0x40000000; // QEMU virt DRAM base

    // Kernel/RTOS (defaults follow the QEMU virt layout; BSP defaults adjust them)
    std::string kernel_image;
    uint64_t kernel_load_addr = 0x40080000;
    std::string dtb_file;
    uint64_t dtb_load_addr = 0x40000000;
    std::string initrd_file;
    uint64_t initrd_load_addr = 0x44000000;
    std::string kernel_cmdline;

    // Simulation control
    uint64_t max_cycles = 0;           // 0 = unlimited
    uint64_t max_instructions = 0;     // 0 = unlimited
    uint64_t max_wall_time_ms = 0;     // 0 = unlimited
    bool real_time = false;            // Run in real-time (co-sim)

    // Timing model
    bool cycle_accurate = true;
    bool enable_timing_model = true;
    core::CPUModel timing_model = core::CPUModel::GENERIC;
    bool enable_cache_model = true;
    bool enable_branch_pred = true;
    bool enable_pmu = false;

    // Tracing
    bool trace_enabled = false;
    core::TraceFormat trace_format = core::TraceFormat::TEXT;
    std::string trace_output;
    double trace_sampling_rate = 1.0;
    std::vector<std::string> trace_events; // Filter events

    // Debugging
    bool gdb_server = false;
    uint16_t gdb_port = 1234;
    bool stop_at_entry = false;
    std::vector<uint64_t> breakpoints;
    std::vector<std::pair<uint64_t, uint8_t>> watchpoints;

    // QEMU co-simulation
    bool qemu_cosim = false;
    std::string qemu_binary = "qemu-system-aarch64";
    std::vector<std::string> qemu_args;
    uint16_t qemu_gdb_port = 0;

    // Output
    bool print_stats = true;
    bool print_instructions = false;
    std::string stats_output;
    int verbose = 0;

    // RTOS kernel config
    rtos::KernelConfig kernel_config;

    // Plugin directories
    std::vector<std::string> plugin_dirs;

    // Validate configuration
    bool validate() const;
};

struct SimResult {
    uint64_t cycles_executed = 0;
    uint64_t instructions_executed = 0;
    uint64_t wall_time_ms = 0;
    int exit_code = 0;
    std::string stop_reason;
    core::TimingModel::Statistics timing_stats;
    rtos::KernelStats kernel_stats;
};

} // namespace rtos_sim::sim
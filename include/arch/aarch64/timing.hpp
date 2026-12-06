#pragma once

#include "core/timing_model.hpp"
#include "arch/aarch64/registers.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include <array>
#include <memory>
#include <vector>

namespace rtos_sim::arch::aarch64 {

// AArch64-specific timing model extensions
class TimingModelAArch64 : public core::TimingModel {
public:
    // Micro-architecture configuration
    struct MicroArchConfig {
        // Pipeline
        uint8_t fetch_width = 4;           // Instructions fetched per cycle
        uint8_t decode_width = 4;          // Instructions decoded per cycle
        uint8_t dispatch_width = 4;        // Instructions dispatched per cycle
        uint8_t issue_width = 6;           // Instructions issued per cycle
        uint8_t retire_width = 4;          // Instructions retired per cycle
        uint16_t rob_size = 256;           // Reorder buffer size
        uint16_t iq_size = 80;             // Instruction queue size
        uint16_t lsq_size = 64;            // Load/store queue size

        // Branch prediction
        core::BranchPredictorConfig bp_config;

        // Execution units
        std::vector<core::ExecUnitConfig> exec_units;

        // Cache hierarchy
        core::CacheTimingConfig cache_config;

        // Memory subsystem
        uint32_t mem_controller_latency = 50;
        uint32_t mem_channel_width = 64;   // bytes
        uint32_t mem_channels = 2;

        // SVE/SME
        uint16_t sve_vl = 128;             // Vector length (128-2048)
        bool sme_enabled = false;
        uint16_t sme_tile_size = 64;       // Tile register size in bytes

        // Pointer authentication
        bool pac_enabled = false;

        // Memory tagging
        bool mte_enabled = false;
    };

    // CPU model presets
    enum class CPUModel : uint8_t {
        GENERIC_INORDER = 0,
        CORTEX_A53,
        CORTEX_A55,
        CORTEX_A57,
        CORTEX_A72,
        CORTEX_A73,
        CORTEX_A75,
        CORTEX_A76,
        CORTEX_A77,
        CORTEX_A78,
        CORTEX_X1,
        CORTEX_X2,
        NEOVERSE_N1,
        NEOVERSE_N2,
        NEOVERSE_V1,
        NEOVERSE_V2,
        CUSTOM,
    };

    TimingModelAArch64(const MicroArchConfig& config);
    ~TimingModelAArch64() override = default;

    // Create from CPU model preset
    static std::unique_ptr<TimingModelAArch64> create(CPUModel model);

    // CPU model presets as static factory methods
    static MicroArchConfig cortex_a53_config();
    static MicroArchConfig cortex_a55_config();
    static MicroArchConfig cortex_a57_config();
    static MicroArchConfig cortex_a72_config();
    static MicroArchConfig cortex_a73_config();
    static MicroArchConfig cortex_a75_config();
    static MicroArchConfig cortex_a76_config();
    static MicroArchConfig cortex_a77_config();
    static MicroArchConfig cortex_a78_config();
    static MicroArchConfig cortex_x1_config();
    static MicroArchConfig cortex_x2_config();
    static MicroArchConfig neoverse_n1_config();
    static MicroArchConfig neoverse_n2_config();
    static MicroArchConfig neoverse_v1_config();
    static MicroArchConfig neoverse_v2_config();
    static MicroArchConfig generic_inorder_config();

    // AArch64-specific timing estimation
    uint32_t estimate_instruction_cycles(const core::DecodedInstr& instr, CPUContextAArch64* ctx) const;

    // Generic entry point used by the simulator loop
    uint32_t estimate_cycles(const core::DecodedInstr& instr, core::CPUContext* ctx) const override {
        return estimate_instruction_cycles(instr, static_cast<CPUContextAArch64*>(ctx));
    }

    // SVE instruction timing
    uint32_t estimate_sve_cycles(const core::DecodedInstr& instr, uint16_t vl) const;

    // SME instruction timing
    uint32_t estimate_sme_cycles(const core::DecodedInstr& instr) const;

    // Memory access timing with AArch64 specifics
    uint32_t estimate_memory_cycles(const core::DecodedInstr& instr, CPUContextAArch64* ctx,
                                     const core::MemAccessAttrs& attrs) const;

    // Branch prediction with AArch64 hints
    bool predict_branch_aarch64(const core::DecodedInstr& instr, uint64_t pc, CPUContextAArch64* ctx);

    // Pipeline simulation for AArch64
    void simulate_pipeline_aarch64(CPUContextAArch64* ctx, core::TimingModel::PipelineState& state);

    // Performance monitoring
    struct PMUEvent {
        uint32_t event_id = 0;
        uint64_t count = 0;
        bool enabled = false;
    };

    void configure_pmu(uint32_t counter, uint32_t event_id, bool enabled);
    void sample_pmu(CPUContextAArch64* ctx);

    // Statistical profiling (SPE)
    void configure_spe(uint64_t buffer_addr, uint64_t buffer_size, uint64_t interval);
    void collect_spe_sample(CPUContextAArch64* ctx);

    // Get micro-architecture config
    const MicroArchConfig& get_config() const { return config_; }

    // Update config at runtime
    void update_config(const MicroArchConfig& config);

private:
    MicroArchConfig config_;

    // AArch64-specific pipeline state
    struct AArch64PipelineState : public core::TimingModel::PipelineState {
        // Register renaming
        struct RenameEntry {
            uint8_t arch_reg = 0;
            uint16_t phys_reg = 0;
            bool valid = false;
        };
        std::array<RenameEntry, 31> gpr_rename_table{};
        std::array<RenameEntry, 32> fpr_rename_table{};
        uint16_t free_phys_gpr_head = 0;
        uint16_t free_phys_fpr_head = 0;

        // SVE/SME state
        uint16_t current_vl = 128;
        bool sve_active = false;
        bool sme_active = false;

        // Pointer authentication
        bool pac_verified = false;
    };

    // Branch predictor state
    struct AArch64BPState {
        std::vector<uint8_t> bimodal_table;
        std::vector<uint16_t> gshare_table;
        std::vector<uint64_t> ras;
        size_t ras_top = 0;
        uint32_t global_history = 0;
        std::vector<uint16_t> indirect_targets;
    } bp_state_;

    // Micro-op cache (for decoded instructions)
    struct UOpCacheEntry {
        uint64_t pc = 0;
        std::vector<core::DecodedInstr> uops;
        bool valid = false;
    };
    static constexpr size_t UOP_CACHE_SIZE = 4096;
    std::array<UOpCacheEntry, UOP_CACHE_SIZE> uop_cache_;

    // Helpers
    bool is_sve_instruction(const core::DecodedInstr& instr) const;
    bool is_sme_instruction(const core::DecodedInstr& instr) const;
    bool is_pac_instruction(const core::DecodedInstr& instr) const;
    uint32_t calculate_memory_latency_aarch64(const core::DecodedInstr& instr, CPUContextAArch64* ctx) const;
    void update_branch_predictor_aarch64(uint64_t pc, bool taken, bool predicted, const core::DecodedInstr& instr);
};

} // namespace rtos_sim::arch::aarch64


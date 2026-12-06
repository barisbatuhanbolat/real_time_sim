#pragma once

#include "arch_traits.hpp"
#include "cpu_state.hpp"
#include "memory.hpp"
#include "instruction_decoder.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <chrono>

namespace rtos_sim::core {

// CPU model presets for different architectures
enum class CPUModel : uint8_t {
    GENERIC = 0,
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
    PPC_440,
    PPC_970,
    POWER8,
    POWER9,
    SKYLAKE,
    ZEN3,
};

// Timing model for cycle-accurate simulation
// Models pipeline stages, cache hierarchy, memory latency, branch prediction

enum class PipelineStage : uint8_t {
    FETCH      = 0,  // Instruction fetch
    DECODE     = 1,  // Instruction decode
    RENAME     = 2,  // Register rename (OoO)
    DISPATCH   = 3,  // Dispatch to reservation stations
    ISSUE      = 4,  // Issue to execution units
    EXECUTE    = 5,  // Execute (ALU, FPU, LS, Branch)
    MEMORY     = 6,  // Memory access (load/store)
    WRITEBACK  = 7,  // Writeback results
    COMMIT     = 8,  // Commit/retire
    NUM_STAGES = 9,
};

// Execution unit types
enum class ExecUnitType : uint8_t {
    ALU_INT    = 0,  // Integer ALU
    ALU_FP     = 1,  // Floating-point ALU
    ALU_VEC    = 2,  // Vector/SIMD ALU
    LOAD_STORE = 3,  // Load/Store unit
    BRANCH     = 4,  // Branch unit
    MUL_DIV    = 5,  // Multiply/Divide unit
    CRYPTO     = 6,  // Cryptographic unit
    NUM_UNITS  = 7,
};

// Execution unit configuration
struct ExecUnitConfig {
    ExecUnitType type = ExecUnitType::ALU_INT;
    uint32_t count = 1;              // Number of parallel units
    uint32_t latency = 1;            // Cycles per operation
    uint32_t throughput = 1;         // Operations per cycle
    uint32_t pipeline_depth = 1;     // Pipeline stages
    bool pipelined = true;           // Can accept new op each cycle
    std::vector<uint32_t> supported_opcodes; // Opcodes this unit handles
};

// Branch predictor configuration
struct BranchPredictorConfig {
    enum class Type : uint8_t {
        STATIC_NOT_TAKEN = 0,
        STATIC_TAKEN     = 1,
        BIMODAL          = 2,  // 2-bit saturating counter
        GSHARE           = 3,  // Global history + PC hash
        TOURNAMENT       = 4,  // Hybrid predictor
        PERCEPTRON       = 5,  // Neural predictor
        TAGE             = 6,  // Tagged geometric history
    } type = Type::BIMODAL;

    size_t table_size = 4096;        // Predictor table entries
    uint8_t history_bits = 12;       // Global history register bits
    uint8_t tag_bits = 0;            // Tag bits (for TAGE)
    bool return_address_stack = true; // RAS for return prediction
    size_t ras_size = 16;            // Return address stack depth
    bool indirect_predictor = true;  // Indirect branch predictor
    size_t indirect_table_size = 1024;
};

// Cache timing configuration
struct CacheTimingConfig {
    // L1 I-Cache
    uint32_t l1i_hit_latency = 1;
    uint32_t l1i_miss_penalty = 4;   // Cycles to L2
    uint32_t l1i_line_size = 64;

    // L1 D-Cache
    uint32_t l1d_hit_latency = 1;
    uint32_t l1d_miss_penalty = 4;
    uint32_t l1d_line_size = 64;
    bool l1d_write_back = true;
    uint32_t l1d_write_latency = 1;

    // L2 Cache (unified)
    uint32_t l2_hit_latency = 10;
    uint32_t l2_miss_penalty = 40;   // Cycles to L3/memory
    uint32_t l2_line_size = 64;

    // L3 Cache (shared)
    uint32_t l3_hit_latency = 30;
    uint32_t l3_miss_penalty = 100;  // Cycles to main memory
    uint32_t l3_line_size = 64;

    // Main memory
    uint32_t mem_latency = 200;      // DRAM access cycles
    uint32_t mem_bandwidth_bytes_per_cycle = 32; // Peak bandwidth

    // TLB
    uint32_t l1_tlb_hit_latency = 1;
    uint32_t l2_tlb_hit_latency = 4;
    uint32_t tlb_miss_penalty = 20;  // Page table walk
};

// Pipeline timing model
class TimingModel {
public:
    struct PipelineState {
        // In-flight instructions per stage
        std::array<std::vector<uint64_t>, static_cast<size_t>(PipelineStage::NUM_STAGES)> stages;

        // Structural hazards
        std::array<uint32_t, static_cast<size_t>(ExecUnitType::NUM_UNITS)> unit_busy_cycles = {0};

        // Data hazards (simplified scoreboard)
        struct RegisterScoreboard {
            uint64_t producing_instr = 0; // Instruction ID that will produce this register
            uint32_t ready_cycle = 0;     // Cycle when result will be ready
        };
        std::vector<RegisterScoreboard> gpr_scoreboard;
        std::vector<RegisterScoreboard> fpr_scoreboard;

        // Control hazards
        uint64_t branch_mispredict_penalty = 0;
        bool fetch_redirected = false;
        uint64_t redirect_target_pc = 0;

        // Memory system
        uint32_t pending_loads = 0;
        uint32_t pending_stores = 0;
        uint32_t store_buffer_occupancy = 0;
        static constexpr uint32_t MAX_STORE_BUFFER = 32;
    };

    struct InstructionTiming {
        uint64_t instr_id = 0;
        uint64_t fetch_cycle = 0;
        uint64_t decode_cycle = 0;
        uint64_t execute_start_cycle = 0;
        uint64_t execute_end_cycle = 0;
        uint64_t memory_cycle = 0;
        uint64_t writeback_cycle = 0;
        uint64_t commit_cycle = 0;

        ExecUnitType exec_unit = ExecUnitType::ALU_INT;
        bool memory_access = false;
        bool is_branch = false;
        bool branch_taken = false;
        bool branch_mispredicted = false;
        uint32_t cache_miss_level = 0; // 0=hit, 1=L1 miss, 2=L2 miss, 3=L3 miss
        uint32_t stall_cycles = 0;
        std::string stall_reason;
    };

    TimingModel(const CacheTimingConfig& cache_config, const BranchPredictorConfig& bp_config,
                const std::vector<ExecUnitConfig>& units);
    virtual ~TimingModel() = default;

    // Advance simulation by one cycle
    void tick(CPUContext* ctx, PipelineState& state);

    // Estimate cycles for an instruction (cycle-approximate model; overridden per architecture)
    virtual uint32_t estimate_cycles(const DecodedInstr& instr, CPUContext* ctx) const;

    // Account one retired instruction that took `cycles` cycles (cheap; called per instruction)
    void record_instruction(uint32_t cycles) {
        stats_.total_cycles += cycles;
        stats_.total_instructions++;
        stats_.committed_instructions++;
    }

    // Record instruction timing for analysis
    void record_timing(const InstructionTiming& timing);

    // Get accumulated statistics
    struct Statistics {
        uint64_t total_cycles = 0;
        uint64_t total_instructions = 0;
        uint64_t committed_instructions = 0;
        double ipc = 0.0; // Instructions per cycle

        // Pipeline stalls
        uint64_t structural_stalls = 0;
        uint64_t data_stalls = 0;
        uint64_t control_stalls = 0;
        uint64_t memory_stalls = 0;

        // Branch prediction
        uint64_t branches_predicted = 0;
        uint64_t branches_mispredicted = 0;
        double branch_mispredict_rate = 0.0;

        // Cache hierarchy
        uint64_t l1i_hits = 0, l1i_misses = 0;
        uint64_t l1d_hits = 0, l1d_misses = 0;
        uint64_t l2_hits = 0, l2_misses = 0;
        uint64_t l3_hits = 0, l3_misses = 0;

        // TLB
        uint64_t tlb_hits = 0, tlb_misses = 0;

        // Execution units
        std::array<uint64_t, static_cast<size_t>(ExecUnitType::NUM_UNITS)> unit_utilization = {0};

        void print_summary() const;
    };

    const Statistics& get_statistics() const;
    void reset_statistics();

    // Configure timing parameters at runtime
    void set_cache_config(const CacheTimingConfig& config);
    void set_branch_predictor_config(const BranchPredictorConfig& config);
    void set_execution_units(const std::vector<ExecUnitConfig>& units);

    // Fast functional mode timing (no pipeline modeling)
    uint32_t functional_timing(const DecodedInstr& instr) const;

protected:
    CacheTimingConfig cache_config_;
    BranchPredictorConfig bp_config_;
    std::vector<ExecUnitConfig> exec_units_;
    mutable Statistics stats_; // mutable: get_statistics() refreshes the derived IPC
    uint64_t current_cycle_ = 0;
    uint64_t next_instr_id_ = 1;

    // Branch predictor state (simplified)
    struct BranchPredictorState {
        std::vector<uint8_t> bimodal_table; // 2-bit counters
        std::vector<uint16_t> gshare_table;
        uint32_t global_history = 0;
        std::vector<uint64_t> ras; // Return address stack
        size_t ras_top = 0;
    } bp_state_;

    // Pipeline simulation helpers
    bool check_structural_hazard(PipelineState& state, ExecUnitType unit);
    bool check_data_hazard(PipelineState& state, const DecodedInstr& instr);
    uint32_t calculate_memory_latency(const DecodedInstr& instr, CPUContext* ctx);
    bool predict_branch(const DecodedInstr& instr, uint64_t pc);
    void update_branch_predictor(uint64_t pc, bool taken, bool was_predicted_taken);
};

// Timing model factory for each architecture
class TimingModelFactory {
public:
    static std::unique_ptr<TimingModel> create_aarch64_model();
    static std::unique_ptr<TimingModel> create_ppc32_model();
    static std::unique_ptr<TimingModel> create_ppc64_model();
    static std::unique_ptr<TimingModel> create_x86_64_model();

    // Predefined CPU models
    static std::unique_ptr<TimingModel> create_cortex_a53_model();   // In-order, dual-issue
    static std::unique_ptr<TimingModel> create_cortex_a57_model();   // OoO, 3-wide
    static std::unique_ptr<TimingModel> create_cortex_a72_model();   // OoO, 3-wide
    static std::unique_ptr<TimingModel> create_cortex_a76_model();   // OoO, 4-wide
    static std::unique_ptr<TimingModel> create_cortex_x1_model();    // OoO, 5-wide
    static std::unique_ptr<TimingModel> create_neoverse_n1_model();  // Server, 4-wide
    static std::unique_ptr<TimingModel> create_neoverse_v1_model();  // HPC, SVE
    static std::unique_ptr<TimingModel> create_ppc970_model();       // G5, OoO
    static std::unique_ptr<TimingModel> create_power8_model();       // OoO, 8-wide
    static std::unique_ptr<TimingModel> create_power9_model();       // OoO, 8-wide + SMT8
    static std::unique_ptr<TimingModel> create_skylake_model();      // Intel Skylake
    static std::unique_ptr<TimingModel> create_zen3_model();         // AMD Zen 3
    static std::unique_ptr<TimingModel> create_generic_model();      // Simple in-order
};

} // namespace rtos_sim::core
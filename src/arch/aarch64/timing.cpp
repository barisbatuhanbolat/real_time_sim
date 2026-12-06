#include "arch/aarch64/timing.hpp"

namespace rtos_sim::arch::aarch64 {

TimingModelAArch64::TimingModelAArch64(const MicroArchConfig& config)
    : core::TimingModel(config.cache_config, config.bp_config, config.exec_units),
      config_(config) {
    // Initialize branch predictor state
    bp_state_.bimodal_table.resize(config.bp_config.table_size, 2);
    bp_state_.gshare_table.resize(config.bp_config.table_size, 0);
    bp_state_.ras.resize(config.bp_config.ras_size, 0);
    bp_state_.indirect_targets.resize(config.bp_config.indirect_table_size, 0);

    // Initialize UOP cache
    for (auto& entry : uop_cache_) {
        entry.valid = false;
    }
}

std::unique_ptr<TimingModelAArch64> TimingModelAArch64::create(CPUModel model) {
    MicroArchConfig config;

    switch (model) {
        case CPUModel::CORTEX_A53: config = cortex_a53_config(); break;
        case CPUModel::CORTEX_A55: config = cortex_a55_config(); break;
        case CPUModel::CORTEX_A57: config = cortex_a57_config(); break;
        case CPUModel::CORTEX_A72: config = cortex_a72_config(); break;
        case CPUModel::CORTEX_A73: config = cortex_a73_config(); break;
        case CPUModel::CORTEX_A75: config = cortex_a75_config(); break;
        case CPUModel::CORTEX_A76: config = cortex_a76_config(); break;
        case CPUModel::CORTEX_A77: config = cortex_a77_config(); break;
        case CPUModel::CORTEX_A78: config = cortex_a78_config(); break;
        case CPUModel::CORTEX_X1: config = cortex_x1_config(); break;
        case CPUModel::CORTEX_X2: config = cortex_x2_config(); break;
        case CPUModel::NEOVERSE_N1: config = neoverse_n1_config(); break;
        case CPUModel::NEOVERSE_N2: config = neoverse_n2_config(); break;
        case CPUModel::NEOVERSE_V1: config = neoverse_v1_config(); break;
        case CPUModel::NEOVERSE_V2: config = neoverse_v2_config(); break;
        case CPUModel::GENERIC_INORDER: config = generic_inorder_config(); break;
        default: config = cortex_a72_config(); break;
    }

    return std::make_unique<TimingModelAArch64>(config);
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a53_config() {
    MicroArchConfig c;
    c.fetch_width = 2;
    c.decode_width = 2;
    c.dispatch_width = 2;
    c.issue_width = 2;
    c.retire_width = 2;
    c.rob_size = 64;
    c.iq_size = 32;
    c.lsq_size = 32;

    c.bp_config.type = core::BranchPredictorConfig::Type::BIMODAL;
    c.bp_config.table_size = 256;
    c.bp_config.history_bits = 8;
    c.bp_config.return_address_stack = true;
    c.bp_config.ras_size = 8;

    c.exec_units = {
        {core::ExecUnitType::ALU_INT, 2, 1, 2, 1, true, {}},
        {core::ExecUnitType::ALU_FP, 1, 3, 1, 3, true, {}},
        {core::ExecUnitType::ALU_VEC, 1, 2, 1, 2, true, {}},
        {core::ExecUnitType::LOAD_STORE, 1, 2, 1, 2, true, {}},
        {core::ExecUnitType::BRANCH, 1, 1, 1, 1, true, {}},
        {core::ExecUnitType::MUL_DIV, 1, 4, 1, 8, false, {}},
    };

    c.cache_config.l1i_hit_latency = 1;
    c.cache_config.l1i_miss_penalty = 3;
    c.cache_config.l1d_hit_latency = 1;
    c.cache_config.l1d_miss_penalty = 3;
    c.cache_config.l2_hit_latency = 10;
    c.cache_config.l2_miss_penalty = 30;
    c.cache_config.mem_latency = 150;

    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a55_config() {
    MicroArchConfig c = cortex_a53_config();
    c.rob_size = 80;
    c.iq_size = 40;
    c.lsq_size = 40;
    c.cache_config.l2_hit_latency = 8;
    c.cache_config.l2_miss_penalty = 25;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a57_config() {
    MicroArchConfig c;
    c.fetch_width = 3;
    c.decode_width = 3;
    c.dispatch_width = 3;
    c.issue_width = 5;
    c.retire_width = 3;
    c.rob_size = 128;
    c.iq_size = 60;
    c.lsq_size = 48;

    c.bp_config.type = core::BranchPredictorConfig::Type::TOURNAMENT;
    c.bp_config.table_size = 4096;
    c.bp_config.history_bits = 12;
    c.bp_config.return_address_stack = true;
    c.bp_config.ras_size = 16;
    c.bp_config.indirect_predictor = true;

    c.exec_units = {
        {core::ExecUnitType::ALU_INT, 3, 1, 3, 1, true, {}},
        {core::ExecUnitType::ALU_FP, 2, 3, 2, 3, true, {}},
        {core::ExecUnitType::ALU_VEC, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::LOAD_STORE, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::BRANCH, 1, 1, 1, 1, true, {}},
        {core::ExecUnitType::MUL_DIV, 1, 4, 1, 8, false, {}},
    };

    c.cache_config.l1i_hit_latency = 1;
    c.cache_config.l1i_miss_penalty = 4;
    c.cache_config.l1d_hit_latency = 1;
    c.cache_config.l1d_miss_penalty = 4;
    c.cache_config.l2_hit_latency = 12;
    c.cache_config.l2_miss_penalty = 40;
    c.cache_config.mem_latency = 200;

    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a72_config() {
    MicroArchConfig c;
    c.fetch_width = 3;
    c.decode_width = 3;
    c.dispatch_width = 3;
    c.issue_width = 5;
    c.retire_width = 3;
    c.rob_size = 128;
    c.iq_size = 60;
    c.lsq_size = 48;

    c.bp_config.type = core::BranchPredictorConfig::Type::TOURNAMENT;
    c.bp_config.table_size = 4096;
    c.bp_config.history_bits = 12;
    c.bp_config.return_address_stack = true;
    c.bp_config.ras_size = 16;
    c.bp_config.indirect_predictor = true;

    c.exec_units = {
        {core::ExecUnitType::ALU_INT, 3, 1, 3, 1, true, {}},
        {core::ExecUnitType::ALU_FP, 2, 3, 2, 3, true, {}},
        {core::ExecUnitType::ALU_VEC, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::LOAD_STORE, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::BRANCH, 1, 1, 1, 1, true, {}},
        {core::ExecUnitType::MUL_DIV, 1, 4, 1, 8, false, {}},
    };

    c.cache_config.l1i_hit_latency = 1;
    c.cache_config.l1i_miss_penalty = 4;
    c.cache_config.l1d_hit_latency = 1;
    c.cache_config.l1d_miss_penalty = 4;
    c.cache_config.l2_hit_latency = 12;
    c.cache_config.l2_miss_penalty = 40;
    c.cache_config.mem_latency = 200;

    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a73_config() {
    MicroArchConfig c = cortex_a72_config();
    c.rob_size = 160;
    c.iq_size = 64;
    c.issue_width = 6;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a75_config() {
    MicroArchConfig c = cortex_a73_config();
    c.rob_size = 192;
    c.issue_width = 7;
    c.fetch_width = 4;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a76_config() {
    MicroArchConfig c;
    c.fetch_width = 4;
    c.decode_width = 4;
    c.dispatch_width = 4;
    c.issue_width = 8;
    c.retire_width = 4;
    c.rob_size = 256;
    c.iq_size = 80;
    c.lsq_size = 64;

    c.bp_config.type = core::BranchPredictorConfig::Type::TAGE;
    c.bp_config.table_size = 8192;
    c.bp_config.history_bits = 14;
    c.bp_config.tag_bits = 8;
    c.bp_config.return_address_stack = true;
    c.bp_config.ras_size = 32;
    c.bp_config.indirect_predictor = true;
    c.bp_config.indirect_table_size = 2048;

    c.exec_units = {
        {core::ExecUnitType::ALU_INT, 4, 1, 4, 1, true, {}},
        {core::ExecUnitType::ALU_FP, 2, 3, 2, 3, true, {}},
        {core::ExecUnitType::ALU_VEC, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::LOAD_STORE, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::BRANCH, 2, 1, 2, 1, true, {}},
        {core::ExecUnitType::MUL_DIV, 1, 4, 1, 8, false, {}},
    };

    c.cache_config.l1i_hit_latency = 1;
    c.cache_config.l1i_miss_penalty = 3;
    c.cache_config.l1d_hit_latency = 1;
    c.cache_config.l1d_miss_penalty = 3;
    c.cache_config.l2_hit_latency = 10;
    c.cache_config.l2_miss_penalty = 35;
    c.cache_config.l3_hit_latency = 30;
    c.cache_config.l3_miss_penalty = 100;
    c.cache_config.mem_latency = 250;

    c.sve_vl = 128;

    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a77_config() {
    MicroArchConfig c = cortex_a76_config();
    c.rob_size = 288;
    c.issue_width = 9;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_a78_config() {
    MicroArchConfig c = cortex_a77_config();
    c.rob_size = 320;
    c.issue_width = 10;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_x1_config() {
    MicroArchConfig c;
    c.fetch_width = 5;
    c.decode_width = 5;
    c.dispatch_width = 5;
    c.issue_width = 10;
    c.retire_width = 5;
    c.rob_size = 320;
    c.iq_size = 120;
    c.lsq_size = 80;

    c.bp_config.type = core::BranchPredictorConfig::Type::TAGE;
    c.bp_config.table_size = 16384;
    c.bp_config.history_bits = 16;
    c.bp_config.tag_bits = 10;
    c.bp_config.return_address_stack = true;
    c.bp_config.ras_size = 64;
    c.bp_config.indirect_predictor = true;
    c.bp_config.indirect_table_size = 4096;

    c.exec_units = {
        {core::ExecUnitType::ALU_INT, 5, 1, 5, 1, true, {}},
        {core::ExecUnitType::ALU_FP, 3, 3, 3, 3, true, {}},
        {core::ExecUnitType::ALU_VEC, 3, 2, 3, 2, true, {}},
        {core::ExecUnitType::LOAD_STORE, 3, 2, 3, 2, true, {}},
        {core::ExecUnitType::BRANCH, 2, 1, 2, 1, true, {}},
        {core::ExecUnitType::MUL_DIV, 2, 4, 2, 8, false, {}},
    };

    c.cache_config.l1i_hit_latency = 1;
    c.cache_config.l1i_miss_penalty = 3;
    c.cache_config.l1d_hit_latency = 1;
    c.cache_config.l1d_miss_penalty = 3;
    c.cache_config.l2_hit_latency = 10;
    c.cache_config.l2_miss_penalty = 35;
    c.cache_config.l3_hit_latency = 25;
    c.cache_config.l3_miss_penalty = 90;
    c.cache_config.mem_latency = 200;

    c.sve_vl = 256;
    c.sme_enabled = true;
    c.sme_tile_size = 64;
    c.pac_enabled = true;
    c.mte_enabled = true;

    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::cortex_x2_config() {
    MicroArchConfig c = cortex_x1_config();
    c.rob_size = 384;
    c.issue_width = 12;
    c.sve_vl = 512;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::neoverse_n1_config() {
    MicroArchConfig c;
    c.fetch_width = 4;
    c.decode_width = 4;
    c.dispatch_width = 4;
    c.issue_width = 8;
    c.retire_width = 4;
    c.rob_size = 256;
    c.iq_size = 80;
    c.lsq_size = 64;

    c.bp_config.type = core::BranchPredictorConfig::Type::TAGE;
    c.bp_config.table_size = 8192;
    c.bp_config.history_bits = 14;
    c.bp_config.tag_bits = 8;
    c.bp_config.return_address_stack = true;
    c.bp_config.ras_size = 32;
    c.bp_config.indirect_predictor = true;
    c.bp_config.indirect_table_size = 2048;

    c.exec_units = {
        {core::ExecUnitType::ALU_INT, 4, 1, 4, 1, true, {}},
        {core::ExecUnitType::ALU_FP, 2, 3, 2, 3, true, {}},
        {core::ExecUnitType::ALU_VEC, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::LOAD_STORE, 2, 2, 2, 2, true, {}},
        {core::ExecUnitType::BRANCH, 2, 1, 2, 1, true, {}},
        {core::ExecUnitType::MUL_DIV, 1, 4, 1, 8, false, {}},
    };

    c.cache_config.l1i_hit_latency = 1;
    c.cache_config.l1i_miss_penalty = 3;
    c.cache_config.l1d_hit_latency = 1;
    c.cache_config.l1d_miss_penalty = 3;
    c.cache_config.l2_hit_latency = 10;
    c.cache_config.l2_miss_penalty = 35;
    c.cache_config.l3_hit_latency = 30;
    c.cache_config.l3_miss_penalty = 100;
    c.cache_config.mem_latency = 250;

    c.sve_vl = 128;

    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::neoverse_n2_config() {
    MicroArchConfig c = neoverse_n1_config();
    c.rob_size = 320;
    c.issue_width = 10;
    c.fetch_width = 5;
    c.sve_vl = 256;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::neoverse_v1_config() {
    MicroArchConfig c = neoverse_n1_config();
    c.rob_size = 384;
    c.issue_width = 12;
    c.fetch_width = 5;
    c.decode_width = 5;
    c.sve_vl = 256;
    c.sme_enabled = true;
    c.sme_tile_size = 128;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::neoverse_v2_config() {
    MicroArchConfig c = neoverse_v1_config();
    c.rob_size = 512;
    c.issue_width = 16;
    c.sve_vl = 512;
    c.sme_tile_size = 256;
    return c;
}

TimingModelAArch64::MicroArchConfig TimingModelAArch64::generic_inorder_config() {
    MicroArchConfig c;
    c.fetch_width = 1;
    c.decode_width = 1;
    c.dispatch_width = 1;
    c.issue_width = 1;
    c.retire_width = 1;
    c.rob_size = 16;
    c.iq_size = 8;
    c.lsq_size = 8;

    c.bp_config.type = core::BranchPredictorConfig::Type::STATIC_NOT_TAKEN;
    c.bp_config.table_size = 16;
    c.bp_config.history_bits = 4;
    c.bp_config.return_address_stack = false;

    c.exec_units = {
        {core::ExecUnitType::ALU_INT, 1, 1, 1, 1, true, {}},
        {core::ExecUnitType::LOAD_STORE, 1, 2, 1, 2, true, {}},
    };

    c.cache_config.l1i_hit_latency = 1;
    c.cache_config.l1i_miss_penalty = 5;
    c.cache_config.l1d_hit_latency = 1;
    c.cache_config.l1d_miss_penalty = 5;
    c.cache_config.l2_hit_latency = 15;
    c.cache_config.l2_miss_penalty = 50;
    c.cache_config.mem_latency = 300;

    return c;
}

uint32_t TimingModelAArch64::estimate_instruction_cycles(const core::DecodedInstr& instr, CPUContextAArch64* ctx) const {
    uint32_t cycles = instr.timing.base_cycles;

    // Memory access latency
    if (instr.timing.accesses_memory) {
        cycles += calculate_memory_latency_aarch64(instr, ctx);
    }

    // Branch prediction
    if (instr.timing.is_branch) {
        cycles += 1; // Predicted taken
    }

    // SVE/SME instructions take more cycles
    if (instr.timing.is_vector) {
        cycles += config_.sve_vl / 128; // Scale with vector length
    }

    // Serializing instructions
    if (instr.timing.is_serializing) {
        cycles += 20; // Pipeline flush penalty
    }

    return cycles;
}

uint32_t TimingModelAArch64::estimate_sve_cycles(const core::DecodedInstr& instr, uint16_t vl) const {
    uint32_t base = 4; // Base cycles for SVE instruction
    return base * (vl / 128);
}

uint32_t TimingModelAArch64::estimate_sme_cycles(const core::DecodedInstr& instr) const {
    return 8; // SME matrix operations
}

uint32_t TimingModelAArch64::estimate_memory_cycles(const core::DecodedInstr& instr, CPUContextAArch64* ctx,
                                                     const core::MemAccessAttrs& attrs) const {
    // Check cache hierarchy
    // Simplified: assume L1 hit for now
    return config_.cache_config.l1d_hit_latency;
}

bool TimingModelAArch64::predict_branch_aarch64(const core::DecodedInstr& instr, uint64_t pc, CPUContextAArch64* ctx) {
    // TAGE predictor simulation (simplified)
    size_t index = pc % bp_state_.bimodal_table.size();
    uint8_t counter = bp_state_.bimodal_table[index];
    return counter >= 2;
}

void TimingModelAArch64::simulate_pipeline_aarch64(CPUContextAArch64* ctx, core::TimingModel::PipelineState& state) {
    // Delegate to base class tick
    core::TimingModel::tick(ctx, state);
}

void TimingModelAArch64::configure_pmu(uint32_t counter, uint32_t event_id, bool enabled) {
    if (counter < 32) {
        // regs_.pmevtyper[counter] = event_id;
        // Would enable/disable in PMCR
    }
}

void TimingModelAArch64::sample_pmu(CPUContextAArch64* ctx) {
    // Sample performance counters
}

void TimingModelAArch64::configure_spe(uint64_t buffer_addr, uint64_t buffer_size, uint64_t interval) {
    // Configure Statistical Profiling Extension
}

void TimingModelAArch64::collect_spe_sample(CPUContextAArch64* ctx) {
    // Collect SPE sample
}

void TimingModelAArch64::update_config(const MicroArchConfig& config) {
    config_ = config;
    set_cache_config(config.cache_config);
    set_branch_predictor_config(config.bp_config);
    set_execution_units(config.exec_units);
}

bool TimingModelAArch64::is_sve_instruction(const core::DecodedInstr& instr) const {
    return instr.timing.is_vector && (instr.opcode & 0xF0000000) == 0x00000000; // SVE major opcode
}

bool TimingModelAArch64::is_sme_instruction(const core::DecodedInstr& instr) const {
    return instr.timing.is_vector && (instr.opcode & 0xF0000000) == 0x10000000; // SME major opcode
}

bool TimingModelAArch64::is_pac_instruction(const core::DecodedInstr& instr) const {
    // Pointer authentication instructions
    return (instr.opcode & 0xFFE00000) == 0xDAC00000; // PAC instructions
}

uint32_t TimingModelAArch64::calculate_memory_latency_aarch64(const core::DecodedInstr& instr, CPUContextAArch64* ctx) const {
    // Simulate cache hierarchy
    // Simplified: return L1 latency
    return config_.cache_config.l1d_hit_latency;
}

void TimingModelAArch64::update_branch_predictor_aarch64(uint64_t pc, bool taken, bool predicted, const core::DecodedInstr& instr) {
    // Update bimodal predictor
    size_t index = pc % bp_state_.bimodal_table.size();
    uint8_t& counter = bp_state_.bimodal_table[index];

    if (taken) {
        if (counter < 3) counter++;
    } else {
        if (counter > 0) counter--;
    }

    // Update gshare
    if (!bp_state_.gshare_table.empty()) {
        size_t gshare_index = ((pc >> 2) ^ bp_state_.global_history) % bp_state_.gshare_table.size();
        uint16_t& g = bp_state_.gshare_table[gshare_index];
        if (taken) { if (g < 3) g++; } else { if (g > 0) g--; }
    }
    bp_state_.global_history = (bp_state_.global_history << 1) | (taken ? 1u : 0u);

    // Update RAS for return prediction
    if (instr.instr_class == core::DecodedInstr::Class::RET_FROM_EXC ||
        instr.instr_class == core::DecodedInstr::Class::RETURN) {
        if (bp_state_.ras_top < bp_state_.ras.size()) {
            bp_state_.ras[bp_state_.ras_top++] = pc + 4; // Return address
        }
    }

    // Update statistics
    stats_.branches_predicted++;
    if (taken != predicted) {
        stats_.branches_mispredicted++;
    }

    if (stats_.branches_predicted > 0) {
        stats_.branch_mispredict_rate = static_cast<double>(stats_.branches_mispredicted) / stats_.branches_predicted;
    }
}

} // namespace rtos_sim::arch::aarch64
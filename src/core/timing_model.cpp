#include "core/timing_model.hpp"
#include "core/cpu_state.hpp"
#include "core/instruction_decoder.hpp"
#include <algorithm>
#include <iostream>
#include <random>

namespace rtos_sim::core {

TimingModel::TimingModel(const CacheTimingConfig& cache_config,
                         const BranchPredictorConfig& bp_config,
                         const std::vector<ExecUnitConfig>& units)
    : cache_config_(cache_config), bp_config_(bp_config), exec_units_(units) {
    // Initialize branch predictor state
    bp_state_.bimodal_table.resize(bp_config.table_size, 2); // Weakly taken
    bp_state_.gshare_table.resize(bp_config.table_size, 0);
    bp_state_.ras.resize(bp_config.ras_size, 0);
}

void TimingModel::tick(CPUContext* ctx, PipelineState& state) {
    stats_.total_cycles++;

    // Advance instructions through pipeline stages
    // This is a simplified pipeline simulation

    // Commit stage - retire instructions
    auto& commit_stage = state.stages[static_cast<size_t>(PipelineStage::COMMIT)];
    for ([[maybe_unused]] auto instr_id : commit_stage) {
        stats_.committed_instructions++;
        // Free resources
    }
    commit_stage.clear();

    // Writeback stage
    auto& wb_stage = state.stages[static_cast<size_t>(PipelineStage::WRITEBACK)];
    for (auto instr_id : wb_stage) {
        commit_stage.push_back(instr_id);
    }
    wb_stage.clear();

    // Memory stage
    auto& mem_stage = state.stages[static_cast<size_t>(PipelineStage::MEMORY)];
    for (auto instr_id : mem_stage) {
        wb_stage.push_back(instr_id);
    }
    mem_stage.clear();

    // Execute stage
    auto& exec_stage = state.stages[static_cast<size_t>(PipelineStage::EXECUTE)];
    for (auto instr_id : exec_stage) {
        // Check if execution unit is free
        // Simplified: just move to memory or writeback
        mem_stage.push_back(instr_id);
    }
    exec_stage.clear();

    // Issue stage
    auto& issue_stage = state.stages[static_cast<size_t>(PipelineStage::ISSUE)];
    for (uint64_t instr_id : issue_stage) {
        exec_stage.push_back(instr_id);
    }
    issue_stage.clear();

    // Dispatch stage
    auto& dispatch_stage = state.stages[static_cast<size_t>(PipelineStage::DISPATCH)];
    for (auto instr_id : dispatch_stage) {
        issue_stage.push_back(instr_id);
    }
    dispatch_stage.clear();

    // Rename stage
    auto& rename_stage = state.stages[static_cast<size_t>(PipelineStage::RENAME)];
    for (auto instr_id : rename_stage) {
        dispatch_stage.push_back(instr_id);
    }
    rename_stage.clear();

    // Decode stage
    auto& decode_stage = state.stages[static_cast<size_t>(PipelineStage::DECODE)];
    for (auto instr_id : decode_stage) {
        rename_stage.push_back(instr_id);
    }
    decode_stage.clear();

    // Fetch stage
    auto& fetch_stage = state.stages[static_cast<size_t>(PipelineStage::FETCH)];
    for (auto instr_id : fetch_stage) {
        decode_stage.push_back(instr_id);
    }
    fetch_stage.clear();

    // Decrement unit busy counters
    for (auto& busy : state.unit_busy_cycles) {
        if (busy > 0) busy--;
    }

    // Decrement scoreboard ready cycles
    for (auto& sb : state.gpr_scoreboard) {
        if (sb.ready_cycle > 0) sb.ready_cycle--;
    }
    for (auto& sb : state.fpr_scoreboard) {
        if (sb.ready_cycle > 0) sb.ready_cycle--;
    }

    // Handle branch mispredict penalty
    if (state.branch_mispredict_penalty > 0) {
        state.branch_mispredict_penalty--;
        stats_.control_stalls++;
    }

    // Update IPC
    if (stats_.total_cycles > 0) {
        stats_.ipc = static_cast<double>(stats_.committed_instructions) / stats_.total_cycles;
    }
}

uint32_t TimingModel::estimate_cycles(const DecodedInstr& instr, CPUContext* ctx) const {
    uint32_t cycles = instr.timing.base_cycles;

    // Add memory latency if instruction accesses memory
    if (instr.timing.accesses_memory) {
        cycles += cache_config_.l1d_hit_latency;
    }

    // Add branch penalty if branch
    if (instr.timing.is_branch) {
        cycles += 1; // Predicted taken
    }

    // Add serialization penalty
    if (instr.timing.is_serializing) {
        cycles += 10; // Pipeline flush
    }

    return cycles;
}

void TimingModel::record_timing(const InstructionTiming& timing) {
    // Record detailed timing for analysis
}

const TimingModel::Statistics& TimingModel::get_statistics() const {
    // IPC is derived lazily so the per-instruction path stays a few integer adds
    stats_.ipc = stats_.total_cycles
        ? static_cast<double>(stats_.committed_instructions) / stats_.total_cycles : 0.0;
    return stats_;
}

void TimingModel::reset_statistics() {
    stats_ = Statistics{};
}

void TimingModel::Statistics::print_summary() const {
    std::cout << "  Cycles: " << total_cycles << "  Instructions: " << total_instructions
              << "  IPC: " << ipc << "  Branch mispredict rate: " << branch_mispredict_rate * 100 << "%\n";
}

void TimingModel::set_cache_config(const CacheTimingConfig& config) {
    cache_config_ = config;
}

void TimingModel::set_branch_predictor_config(const BranchPredictorConfig& config) {
    bp_config_ = config;
    bp_state_.bimodal_table.resize(config.table_size, 2);
    bp_state_.gshare_table.resize(config.table_size, 0);
    bp_state_.ras.resize(config.ras_size, 0);
}

void TimingModel::set_execution_units(const std::vector<ExecUnitConfig>& units) {
    exec_units_ = units;
}

uint32_t TimingModel::functional_timing(const DecodedInstr& instr) const {
    // Fast functional timing - no pipeline modeling
    return instr.timing.base_cycles;
}

bool TimingModel::check_structural_hazard(PipelineState& state, ExecUnitType unit) {
    size_t idx = static_cast<size_t>(unit);
    if (idx < state.unit_busy_cycles.size()) {
        return state.unit_busy_cycles[idx] > 0;
    }
    return false;
}

bool TimingModel::check_data_hazard(PipelineState& state, const DecodedInstr& instr) {
    // Check register dependencies
    for (const auto& op : instr.operands) {
        if (op.type == DecodedInstr::OperandType::GPR && op.is_read) {
            if (op.index < state.gpr_scoreboard.size()) {
                if (state.gpr_scoreboard[op.index].ready_cycle > 0) {
                    stats_.data_stalls++;
                    return true;
                }
            }
        }
        if (op.type == DecodedInstr::OperandType::FPR && op.is_read) {
            if (op.index < state.fpr_scoreboard.size()) {
                if (state.fpr_scoreboard[op.index].ready_cycle > 0) {
                    stats_.data_stalls++;
                    return true;
                }
            }
        }
    }
    return false;
}

uint32_t TimingModel::calculate_memory_latency(const DecodedInstr& instr, CPUContext* ctx) {
    // Simplified memory latency calculation
    return cache_config_.l1d_hit_latency;
}

bool TimingModel::predict_branch(const DecodedInstr& instr, uint64_t pc) {
    // Simple bimodal predictor
    size_t index = pc % bp_state_.bimodal_table.size();
    uint8_t counter = bp_state_.bimodal_table[index];
    return counter >= 2; // Taken if weakly/strongly taken
}

void TimingModel::update_branch_predictor(uint64_t pc, bool taken, bool was_predicted_taken) {
    size_t index = pc % bp_state_.bimodal_table.size();
    uint8_t& counter = bp_state_.bimodal_table[index];

    if (taken) {
        if (counter < 3) counter++;
    } else {
        if (counter > 0) counter--;
    }

    stats_.branches_predicted++;
    if (taken != was_predicted_taken) {
        stats_.branches_mispredicted++;
    }

    if (stats_.branches_predicted > 0) {
        stats_.branch_mispredict_rate = static_cast<double>(stats_.branches_mispredicted) / stats_.branches_predicted;
    }
}

} // namespace rtos_sim::core
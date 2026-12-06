#pragma once

#include "core/instruction_decoder.hpp"
#include "core/memory.hpp"
#include "arch/aarch64/registers.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/instruction_decoder.hpp"
#include <cstdint>
#include <functional>
#include <vector>

namespace rtos_sim::core { class Tracer; }

namespace rtos_sim::arch::aarch64 {

// Instruction executor for AArch64.
// Create one per core and keep it for the whole run: it owns the core's decoder.
class InstructionExecutorAArch64 {
public:
    InstructionExecutorAArch64(CPUContextAArch64* ctx, core::MemoryInterface* memory,
                               core::Tracer* tracer = nullptr);
    ~InstructionExecutorAArch64() = default;

    // Execute a decoded instruction
    core::MemResult execute(const core::DecodedInstr& instr);

    // Execute a basic block
    core::MemResult execute_block(const std::vector<core::DecodedInstr>& block);

    // Step one instruction (fetch, decode, execute)
    core::MemResult step();

    // Run until condition
    core::MemResult run(uint64_t max_instructions = UINT64_MAX, uint64_t max_cycles = UINT64_MAX);

    // Get current PC
    uint64_t get_pc() const { return ctx_->read_pc(); }

    // Set PC
    void set_pc(uint64_t pc) { ctx_->write_pc(pc); }

    // Decoder owned by this executor
    InstructionDecoderAArch64& get_decoder() { return decoder_; }

private:
    CPUContextAArch64* ctx_;
    RegisterFile& regs_;
    core::MemoryInterface* memory_;
    core::Tracer* tracer_;
    InstructionDecoderAArch64 decoder_;

    // Instruction executors by class
    core::MemResult exec_arith_imm(const core::DecodedInstr& instr);
    core::MemResult exec_arith_reg(const core::DecodedInstr& instr);
    core::MemResult exec_logic_imm(const core::DecodedInstr& instr);
    core::MemResult exec_logic_reg(const core::DecodedInstr& instr);
    core::MemResult exec_move_wide(const core::DecodedInstr& instr);
    core::MemResult exec_bitfield(const core::DecodedInstr& instr);
    core::MemResult exec_extract(const core::DecodedInstr& instr);
    core::MemResult exec_mul_div(const core::DecodedInstr& instr);
    core::MemResult exec_shift_rotate(const core::DecodedInstr& instr);
    core::MemResult exec_crc(const core::DecodedInstr& instr);

    core::MemResult exec_load_store_reg(const core::DecodedInstr& instr);
    core::MemResult exec_load_store_imm(const core::DecodedInstr& instr);
    core::MemResult exec_load_store_pair(const core::DecodedInstr& instr);
    core::MemResult exec_load_store_excl(const core::DecodedInstr& instr);
    core::MemResult exec_load_literal(const core::DecodedInstr& instr);
    core::MemResult exec_prefetch(const core::DecodedInstr& instr);

    core::MemResult exec_branch_reg(const core::DecodedInstr& instr);
    core::MemResult exec_branch_imm(const core::DecodedInstr& instr);
    core::MemResult exec_branch_cond(const core::DecodedInstr& instr);
    core::MemResult exec_cbz_cbnz(const core::DecodedInstr& instr);
    core::MemResult exec_tbz_tbnz(const core::DecodedInstr& instr);

    core::MemResult exec_sys_instr(const core::DecodedInstr& instr);
    core::MemResult exec_msr_mrs(const core::DecodedInstr& instr);
    core::MemResult exec_svc_hvc_smc(const core::DecodedInstr& instr);
    core::MemResult exec_barrier(const core::DecodedInstr& instr);
    core::MemResult exec_pstate(const core::DecodedInstr& instr);

    core::MemResult exec_fp_data(const core::DecodedInstr& instr);
    core::MemResult exec_fp_cmp(const core::DecodedInstr& instr);
    core::MemResult exec_fp_conv(const core::DecodedInstr& instr);
    core::MemResult exec_fp_move(const core::DecodedInstr& instr);

    core::MemResult exec_vec_data(const core::DecodedInstr& instr);
    core::MemResult exec_vec_logic(const core::DecodedInstr& instr);
    core::MemResult exec_vec_perm(const core::DecodedInstr& instr);
    core::MemResult exec_vec_load_store(const core::DecodedInstr& instr);
    core::MemResult exec_vec_reduce(const core::DecodedInstr& instr);

    core::MemResult exec_sve_pred(const core::DecodedInstr& instr);
    core::MemResult exec_sve_vector(const core::DecodedInstr& instr);
    core::MemResult exec_sve_mem(const core::DecodedInstr& instr);

    core::MemResult exec_sme_matrix(const core::DecodedInstr& instr);
    core::MemResult exec_sme_tile(const core::DecodedInstr& instr);

    // Helper functions
    uint64_t read_gpr(uint8_t idx) const;
    void write_gpr(uint8_t idx, uint64_t value);
    uint32_t read_wpr(uint8_t idx) const;
    void write_wpr(uint8_t idx, uint32_t value);

    uint64_t read_sp() const { return regs_.get_sp(); }
    void write_sp(uint64_t value) { regs_.get_sp() = value; }

    uint64_t read_pc() const { return regs_.pc; }
    void write_pc(uint64_t value) { regs_.pc = value; }

    uint64_t read_lr() const { return regs_.x[static_cast<uint8_t>(LR)]; }
    void write_lr(uint64_t value) { regs_.x[static_cast<uint8_t>(LR)] = value; }

    // ALU operations
    uint64_t alu_add(uint64_t a, uint64_t b, bool& carry, bool& overflow);
    uint64_t alu_sub(uint64_t a, uint64_t b, bool& carry, bool& overflow);
    uint64_t alu_and(uint64_t a, uint64_t b);
    uint64_t alu_orr(uint64_t a, uint64_t b);
    uint64_t alu_eor(uint64_t a, uint64_t b);
    uint64_t alu_bic(uint64_t a, uint64_t b);

    // Shift/rotate
    uint64_t shift_lsl(uint64_t value, uint32_t amount, bool& carry);
    uint64_t shift_lsr(uint64_t value, uint32_t amount, bool& carry);
    uint64_t shift_asr(uint64_t value, uint32_t amount, bool& carry);
    uint64_t shift_ror(uint64_t value, uint32_t amount, bool& carry);

    // Condition evaluation
    bool test_condition(uint32_t cond) const;

    // Memory access
    core::MemResult mem_read(uint64_t vaddr, void* data, size_t size, bool is_exclusive = false);
    core::MemResult mem_write(uint64_t vaddr, const void* data, size_t size, bool is_exclusive = false);
    core::MemResult mem_atomic_cas(uint64_t vaddr, uint64_t expected, uint64_t desired, uint64_t* result, uint8_t size);
    core::MemResult mem_atomic_op(uint64_t vaddr, std::function<uint64_t(uint64_t)> op, uint64_t* result, uint8_t size);

    // System register access
    uint64_t read_sysreg(uint32_t reg_id);
    void write_sysreg(uint32_t reg_id, uint64_t value);

    // Exception handling
    void take_exception(core::ExceptionClass ec, uint64_t syndrome, uint64_t address);
    void return_from_exception();

    // NZCV flag updates
    void update_nzcv_add(uint64_t result, uint64_t a, uint64_t b, bool carry, bool overflow);
    void update_nzcv_sub(uint64_t result, uint64_t a, uint64_t b, bool carry, bool overflow);
    void update_nzcv_logic(uint64_t result);
    void set_nzcv(uint64_t nzcv);
    uint64_t get_nzcv() const;

    // Register access helpers
    uint64_t& get_reg_ref(uint8_t idx);
    const uint64_t& get_reg_ref(uint8_t idx) const;

    // Immediate decoding
    uint64_t decode_logical_imm(uint32_t immr, uint32_t imms, bool sf);
    uint64_t decode_move_wide(uint32_t hw, uint32_t imm16, bool sf);
    int64_t decode_branch_imm(uint32_t instr);
    int64_t decode_cond_branch_imm(uint32_t instr);
    int64_t decode_cbz_cbnz_imm(uint32_t instr);
    int64_t decode_tbz_tbnz_imm(uint32_t instr);
};

// Executor function table entry
struct ExecutorEntry {
    const char* mnemonic;
    core::DecodedInstr::ExecutorFn fn;
    uint32_t base_cycles;
    bool is_memory;
    bool is_branch;
    bool is_system;
    bool is_vector;
    bool is_fp;
    bool changes_pc;
    bool is_serializing;
};

// Global executor table (populated at startup)
extern const ExecutorEntry g_executor_table[];

// Helper to get executor by mnemonic
const ExecutorEntry* find_executor(const char* mnemonic);

} // namespace rtos_sim::arch::aarch64
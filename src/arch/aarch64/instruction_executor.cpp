#include "arch/aarch64/instruction_executor.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/registers.hpp"
#include "core/memory.hpp"
#include "core/tracer.hpp"
#include <cstdint>
#include <functional>

namespace rtos_sim::arch::aarch64 {

InstructionExecutorAArch64::InstructionExecutorAArch64(CPUContextAArch64* ctx, core::MemoryInterface* memory,
                                                       core::Tracer* tracer)
    : ctx_(ctx), regs_(ctx->get_regs()), memory_(memory), tracer_(tracer) {}

core::MemResult InstructionExecutorAArch64::execute(const core::DecodedInstr& instr) {
    // Trace instruction
    if (tracer_ && tracer_->is_enabled()) {
        tracer_->trace_instruction(ctx_, instr, instr.timing.base_cycles);
    }

    // Execute based on instruction class
    switch (instr.instr_class) {
        case core::DecodedInstr::Class::ARITH_ADD:
        case core::DecodedInstr::Class::ARITH_SUB:
            return exec_arith_imm(instr);
        case core::DecodedInstr::Class::LOGIC_AND:
        case core::DecodedInstr::Class::LOGIC_OR:
        case core::DecodedInstr::Class::LOGIC_XOR:
            return exec_logic_imm(instr);
        case core::DecodedInstr::Class::BIT_EXTRACT:
        case core::DecodedInstr::Class::BIT_DEPOSIT:
            return exec_bitfield(instr);
        case core::DecodedInstr::Class::ARITH_MUL:
        case core::DecodedInstr::Class::ARITH_DIV:
            return exec_mul_div(instr);
        case core::DecodedInstr::Class::SHIFT_LEFT:
        case core::DecodedInstr::Class::SHIFT_RIGHT:
        case core::DecodedInstr::Class::ROTATE:
            return exec_shift_rotate(instr);
        case core::DecodedInstr::Class::LOAD:
        case core::DecodedInstr::Class::STORE:
            return exec_load_store_imm(instr);
        case core::DecodedInstr::Class::LOAD_PAIR:
        case core::DecodedInstr::Class::STORE_PAIR:
            return exec_load_store_pair(instr);
        case core::DecodedInstr::Class::LOAD_EXCL:
        case core::DecodedInstr::Class::STORE_EXCL:
            return exec_load_store_excl(instr);
        case core::DecodedInstr::Class::BRANCH_UNCOND:
            return exec_branch_reg(instr);
        case core::DecodedInstr::Class::BRANCH_COND:
            return exec_branch_cond(instr);
        case core::DecodedInstr::Class::CALL:
            return exec_branch_imm(instr);
        case core::DecodedInstr::Class::RET_FROM_EXC:
            return exec_branch_reg(instr); // RET
        case core::DecodedInstr::Class::SYSCALL:
        case core::DecodedInstr::Class::SVC:
            return exec_svc_hvc_smc(instr);
        case core::DecodedInstr::Class::MSR:
        case core::DecodedInstr::Class::MRS:
            return exec_msr_mrs(instr);
        case core::DecodedInstr::Class::SYS_INSTR:
            return exec_sys_instr(instr);
        case core::DecodedInstr::Class::DSB:
        case core::DecodedInstr::Class::DMB:
        case core::DecodedInstr::Class::ISB:
            return exec_barrier(instr);
        case core::DecodedInstr::Class::FP_ARITH:
        case core::DecodedInstr::Class::FP_CMP:
        case core::DecodedInstr::Class::FP_CONV:
        case core::DecodedInstr::Class::FP_MOVE:
            return exec_fp_data(instr);
        case core::DecodedInstr::Class::VEC_ARITH:
        case core::DecodedInstr::Class::VEC_LOGIC:
        case core::DecodedInstr::Class::VEC_PERM:
        case core::DecodedInstr::Class::VEC_LOAD:
        case core::DecodedInstr::Class::VEC_STORE:
            return exec_vec_data(instr);
        default:
            // Undefined instruction
            ctx_->take_exception(core::ExceptionClass::INSTR_UNDEF, 0, ctx_->read_pc());
            return core::MemResult::OK;
    }
}

core::MemResult InstructionExecutorAArch64::execute_block(const std::vector<core::DecodedInstr>& block) {
    for (const auto& instr : block) {
        core::MemResult result = execute(instr);
        if (result != core::MemResult::OK) {
            return result;
        }
    }
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::step() {
    uint64_t pc = ctx_->read_pc();

    // Fetch
    uint32_t instr_bits = 0;
    core::MemAccessAttrs attrs;
    attrs.size = 4;
    attrs.is_write = false;
    attrs.is_privileged = (ctx_->get_privilege_level() != core::PrivilegeLevel::USER);

    core::MemResult result = memory_->read_virtual(ctx_, pc, &instr_bits, 4, attrs);
    if (result != core::MemResult::OK) {
        return result;
    }

    // Decode
    auto decoded = decoder_.decode_instruction(instr_bits);
    if (!decoded) {
        ctx_->take_exception(core::ExceptionClass::INSTR_UNDEF, 0, pc);
        return core::MemResult::OK;
    }

    // Execute
    result = execute(*decoded);

    // Advance to the next instruction unless a branch or an exception redirected the PC
    if (!decoded->timing.changes_pc && ctx_->read_pc() == pc) {
        ctx_->write_pc(pc + 4);
    }

    ctx_->increment_instr_count();
    return result;
}

core::MemResult InstructionExecutorAArch64::run(uint64_t max_instructions, uint64_t max_cycles) {
    for (uint64_t i = 0; i < max_instructions; ++i) {
        if (max_cycles > 0 && ctx_->get_cycle_count() >= max_cycles) break;

        core::MemResult result = step();
        if (result != core::MemResult::OK) {
            return result;
        }
    }
    return core::MemResult::OK;
}

// ALU operations
uint64_t InstructionExecutorAArch64::alu_add(uint64_t a, uint64_t b, bool& carry, bool& overflow) {
    __uint128_t result = (__uint128_t)a + (__uint128_t)b;
    carry = (result >> 64) & 1;
    overflow = ((a ^ result) & (b ^ result) & (1ULL << 63)) != 0;
    return static_cast<uint64_t>(result);
}

uint64_t InstructionExecutorAArch64::alu_sub(uint64_t a, uint64_t b, bool& carry, bool& overflow) {
    __int128_t result = (__int128_t)a - (__int128_t)b;
    carry = (result >= 0); // In AArch64, carry = NOT borrow
    overflow = ((a ^ b) & (a ^ result) & (1ULL << 63)) != 0;
    return static_cast<uint64_t>(result);
}

uint64_t InstructionExecutorAArch64::alu_and(uint64_t a, uint64_t b) {
    return a & b;
}

uint64_t InstructionExecutorAArch64::alu_orr(uint64_t a, uint64_t b) {
    return a | b;
}

uint64_t InstructionExecutorAArch64::alu_eor(uint64_t a, uint64_t b) {
    return a ^ b;
}

uint64_t InstructionExecutorAArch64::alu_bic(uint64_t a, uint64_t b) {
    return a & ~b;
}

// Shifts
uint64_t InstructionExecutorAArch64::shift_lsl(uint64_t value, uint32_t amount, bool& carry) {
    if (amount == 0) {
        carry = (value >> 63) & 1;
        return value;
    }
    if (amount >= 64) {
        carry = value & 1;
        return 0;
    }
    carry = (value >> (64 - amount)) & 1;
    return value << amount;
}

uint64_t InstructionExecutorAArch64::shift_lsr(uint64_t value, uint32_t amount, bool& carry) {
    if (amount == 0) {
        carry = value & 1;
        return value;
    }
    if (amount >= 64) {
        carry = (value >> 63) & 1;
        return 0;
    }
    carry = (value >> (amount - 1)) & 1;
    return value >> amount;
}

uint64_t InstructionExecutorAArch64::shift_asr(uint64_t value, uint32_t amount, bool& carry) {
    if (amount == 0) {
        carry = value & 1;
        return value;
    }
    if (amount >= 64) {
        carry = (value >> 63) & 1;
        return (int64_t)value >> 63; // All sign bits
    }
    carry = (value >> (amount - 1)) & 1;
    return (int64_t)value >> amount;
}

uint64_t InstructionExecutorAArch64::shift_ror(uint64_t value, uint32_t amount, bool& carry) {
    amount &= 63;
    if (amount == 0) {
        carry = (value >> 63) & 1;
        return value;
    }
    carry = (value >> (amount - 1)) & 1;
    return (value >> amount) | (value << (64 - amount));
}

// Condition evaluation
bool InstructionExecutorAArch64::test_condition(uint32_t cond) const {
    return ctx_->test_condition(cond);
}

// Memory access
core::MemResult InstructionExecutorAArch64::mem_read(uint64_t vaddr, void* data, size_t size, bool is_exclusive) {
    core::MemAccessAttrs attrs;
    attrs.size = size;
    attrs.is_exclusive = is_exclusive;
    attrs.is_privileged = (ctx_->get_privilege_level() != core::PrivilegeLevel::USER);
    return memory_->read_virtual(ctx_, vaddr, data, size, attrs);
}

core::MemResult InstructionExecutorAArch64::mem_write(uint64_t vaddr, const void* data, size_t size, bool is_exclusive) {
    core::MemAccessAttrs attrs;
    attrs.size = size;
    attrs.is_exclusive = is_exclusive;
    attrs.is_write = true;
    attrs.is_privileged = (ctx_->get_privilege_level() != core::PrivilegeLevel::USER);
    return memory_->write_virtual(ctx_, vaddr, data, size, attrs);
}

core::MemResult InstructionExecutorAArch64::mem_atomic_cas(uint64_t vaddr, uint64_t expected, uint64_t desired, uint64_t* result, uint8_t size) {
    return memory_->atomic_cas(ctx_, vaddr, expected, desired, result, size);
}

core::MemResult InstructionExecutorAArch64::mem_atomic_op(uint64_t vaddr, std::function<uint64_t(uint64_t)> op, uint64_t* result, uint8_t size) {
    return memory_->atomic_op(ctx_, vaddr, op, result, size);
}

// System register access
uint64_t InstructionExecutorAArch64::read_sysreg(uint32_t reg_id) {
    return ctx_->read_sysreg(reg_id);
}

void InstructionExecutorAArch64::write_sysreg(uint32_t reg_id, uint64_t value) {
    ctx_->write_sysreg(reg_id, value);
}

// Exception handling
void InstructionExecutorAArch64::take_exception(core::ExceptionClass ec, uint64_t syndrome, uint64_t address) {
    ctx_->take_exception(ec, syndrome, address);
}

void InstructionExecutorAArch64::return_from_exception() {
    ctx_->return_from_exception();
}

// NZCV flag updates
void InstructionExecutorAArch64::update_nzcv_add(uint64_t result, uint64_t a, uint64_t b, bool carry, bool overflow) {
    bool N = (result >> 63) & 1;
    bool Z = (result == 0);
    bool C = carry;
    bool V = overflow;
    uint64_t nzcv = (N << 3) | (Z << 2) | (C << 1) | V;
    ctx_->set_nzcv(nzcv);
}

void InstructionExecutorAArch64::update_nzcv_sub(uint64_t result, uint64_t a, uint64_t b, bool carry, bool overflow) {
    bool N = (result >> 63) & 1;
    bool Z = (result == 0);
    bool C = carry; // In AArch64, carry = NOT borrow for subtraction
    bool V = overflow;
    uint64_t nzcv = (N << 3) | (Z << 2) | (C << 1) | V;
    ctx_->set_nzcv(nzcv);
}

void InstructionExecutorAArch64::update_nzcv_logic(uint64_t result) {
    // ANDS/BICS/TST: N and Z from the result, C and V are cleared
    bool N = (result >> 63) & 1;
    bool Z = (result == 0);
    uint64_t nzcv = (static_cast<uint64_t>(N) << 3) | (static_cast<uint64_t>(Z) << 2);
    ctx_->set_nzcv(nzcv);
}

void InstructionExecutorAArch64::set_nzcv(uint64_t nzcv) {
    ctx_->set_nzcv(nzcv);
}

uint64_t InstructionExecutorAArch64::get_nzcv() const {
    return ctx_->get_nzcv();
}

// Register access helpers
uint64_t InstructionExecutorAArch64::read_gpr(uint8_t idx) const {
    if (idx < 31) return regs_.x[idx];
    if (idx == 31) return regs_.get_sp();
    return 0;
}

void InstructionExecutorAArch64::write_gpr(uint8_t idx, uint64_t value) {
    if (idx < 31) regs_.x[idx] = value;
    else if (idx == 31) regs_.get_sp() = value;
}

uint32_t InstructionExecutorAArch64::read_wpr(uint8_t idx) const {
    if (idx < 31) return static_cast<uint32_t>(regs_.x[idx]);
    if (idx == 31) return static_cast<uint32_t>(regs_.get_sp());
    return 0;
}

void InstructionExecutorAArch64::write_wpr(uint8_t idx, uint32_t value) {
    if (idx < 31) regs_.x[idx] = value;
    else if (idx == 31) regs_.get_sp() = value;
}

// Immediate decoding
uint64_t InstructionExecutorAArch64::decode_logical_imm(uint32_t immr, uint32_t imms, bool sf) {
    // Simplified logical immediate decode
    uint64_t pattern = 0;
    // Full implementation would decode the replicate pattern
    return pattern;
}

uint64_t InstructionExecutorAArch64::decode_move_wide(uint32_t hw, uint32_t imm16, bool sf) {
    uint64_t result = imm16;
    switch (hw) {
        case 0: break;           // No shift
        case 1: result <<= 16; break;
        case 2: result <<= 32; break;
        case 3: result <<= 48; break;
    }
    return sf ? result : static_cast<uint32_t>(result);
}

int64_t InstructionExecutorAArch64::decode_branch_imm(uint32_t instr) {
    int64_t imm26 = instr & 0x3FFFFFF;
    if (imm26 & 0x2000000) imm26 |= ~0x3FFFFFF; // Sign extend
    return imm26 << 2;
}

int64_t InstructionExecutorAArch64::decode_cond_branch_imm(uint32_t instr) {
    int64_t imm19 = (instr >> 5) & 0x7FFFF;
    if (imm19 & 0x40000) imm19 |= ~0x7FFFF;
    return imm19 << 2;
}

int64_t InstructionExecutorAArch64::decode_cbz_cbnz_imm(uint32_t instr) {
    int64_t imm19 = (instr >> 5) & 0x7FFFF;
    if (imm19 & 0x40000) imm19 |= ~0x7FFFF;
    return imm19 << 2;
}

int64_t InstructionExecutorAArch64::decode_tbz_tbnz_imm(uint32_t instr) {
    int64_t imm14 = (instr >> 5) & 0x3FFF;
    if (imm14 & 0x2000) imm14 |= ~0x3FFF;
    return imm14 << 2;
}

// Individual instruction executors (simplified stubs)
core::MemResult InstructionExecutorAArch64::exec_arith_imm(const core::DecodedInstr& instr) {
    // Would decode operands and execute ADD/SUB immediate
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_arith_reg(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_logic_imm(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_logic_reg(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_move_wide(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_bitfield(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_extract(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_mul_div(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_shift_rotate(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_crc(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_load_store_reg(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_load_store_imm(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_load_store_pair(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_load_store_excl(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_load_literal(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_prefetch(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_branch_reg(const core::DecodedInstr& instr) {
    // BR, BLR, RET
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_branch_imm(const core::DecodedInstr& instr) {
    // B, BL
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_branch_cond(const core::DecodedInstr& instr) {
    // B.cond
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_cbz_cbnz(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_tbz_tbnz(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_sys_instr(const core::DecodedInstr& instr) {
    // SYS, SYSL, TLBI, IC, DC, etc.
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_msr_mrs(const core::DecodedInstr& instr) {
    // MSR, MRS
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_svc_hvc_smc(const core::DecodedInstr& instr) {
    // SVC, HVC, SMC: the preferred return address is the next instruction, and the
    // 16-bit immediate (bits[20:5]) goes into the ESR ISS.
    const uint64_t pc = ctx_->read_pc();
    const uint32_t raw = static_cast<uint32_t>(instr.raw_bits);
    const uint64_t imm16 = (raw >> 5) & 0xFFFF;
    core::ExceptionClass ec = core::ExceptionClass::SVC;
    switch (raw & 0x3) {
        case 2: ec = core::ExceptionClass::HVC; break;
        case 3: ec = core::ExceptionClass::SMC; break;
        default: break;
    }
    ctx_->write_pc(pc + 4);
    ctx_->take_exception(ec, imm16, pc);
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_barrier(const core::DecodedInstr& instr) {
    // DSB, DMB, ISB
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_pstate(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_fp_data(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_fp_cmp(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_fp_conv(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_fp_move(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_vec_data(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_vec_logic(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_vec_perm(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_vec_load_store(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_vec_reduce(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_sve_pred(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_sve_vector(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_sve_mem(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_sme_matrix(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

core::MemResult InstructionExecutorAArch64::exec_sme_tile(const core::DecodedInstr& instr) {
    return core::MemResult::OK;
}

} // namespace rtos_sim::arch::aarch64
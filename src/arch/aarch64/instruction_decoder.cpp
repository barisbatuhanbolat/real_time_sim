#include "arch/aarch64/instruction_decoder.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "core/instruction_decoder.hpp"
#include <algorithm>
#include <cstring>
#include <unordered_map>
#include <sstream>
#include <iomanip>

namespace rtos_sim::arch::aarch64 {

// Opcode table initialization
const std::unordered_map<uint32_t, MajorOpcode> InstructionDecoderAArch64::major_opcode_table_ = {
    // PC-relative addressing
    {0x10000000, MajorOpcode::PC_REL_ADDR}, // ADR
    {0x90000000, MajorOpcode::PC_REL_ADDR}, // ADRP

    // Add/sub immediate
    {0x11000000, MajorOpcode::ADD_SUB_IMM}, // ADD (imm)
    {0x51000000, MajorOpcode::ADD_SUB_IMM}, // SUB (imm)
    {0x12000000, MajorOpcode::ADD_SUB_IMM}, // ADDS (imm)
    {0x52000000, MajorOpcode::ADD_SUB_IMM}, // SUBS (imm)

    // Logical immediate
    {0x32000000, MajorOpcode::LOGIC_IMM}, // AND (imm)
    {0x32800000, MajorOpcode::LOGIC_IMM}, // ORR (imm)
    {0x33000000, MajorOpcode::LOGIC_IMM}, // EOR (imm)
    {0x33800000, MajorOpcode::LOGIC_IMM}, // ANDS (imm)

    // Move wide
    {0xD2800000, MajorOpcode::MOVE_WIDE}, // MOVN
    {0xD2A00000, MajorOpcode::MOVE_WIDE}, // MOVZ
    {0xD2C00000, MajorOpcode::MOVE_WIDE}, // MOVK

    // Bitfield
    {0xD3000000, MajorOpcode::BITFIELD}, // BFM
    {0xD3400000, MajorOpcode::BITFIELD}, // SBFM
    {0xD3800000, MajorOpcode::BITFIELD}, // UBFM

    // Extract
    {0xD3C00000, MajorOpcode::EXTRACT}, // EXTR

    // Add/sub register
    {0x0B000000, MajorOpcode::ADD_SUB_REG}, // ADD (reg)
    {0x4B000000, MajorOpcode::ADD_SUB_REG}, // SUB (reg)
    {0x2B000000, MajorOpcode::ADD_SUB_REG}, // ADDS (reg)
    {0x6B000000, MajorOpcode::ADD_SUB_REG}, // SUBS (reg)

    // Add/sub extended
    {0x0B000000, MajorOpcode::ADD_SUB_EXT}, // ADD (ext)
    {0x4B000000, MajorOpcode::ADD_SUB_EXT}, // SUB (ext)

    // Logical register
    {0x0A000000, MajorOpcode::LOGIC_REG}, // AND (reg)
    {0x0A800000, MajorOpcode::LOGIC_REG}, // BIC (reg)
    {0x0B800000, MajorOpcode::LOGIC_REG}, // ORR (reg)
    {0x0C000000, MajorOpcode::LOGIC_REG}, // ORN (reg)
    {0x0C800000, MajorOpcode::LOGIC_REG}, // EOR (reg)
    {0x0D000000, MajorOpcode::LOGIC_REG}, // EON (reg)
    {0x2A000000, MajorOpcode::LOGIC_REG}, // ANDS (reg)
    {0x2B800000, MajorOpcode::LOGIC_REG}, // BICS (reg)

    // Multiply/divide
    {0x1AC00000, MajorOpcode::MUL_DIV}, // MUL
    {0x1B800000, MajorOpcode::MUL_DIV}, // UMULL
    {0x1B808000, MajorOpcode::MUL_DIV}, // SMULL
    {0x1AC00800, MajorOpcode::MUL_DIV}, // UDIV
    {0x1AC01000, MajorOpcode::MUL_DIV}, // SDIV

    // Load/store register
    {0x38000000, MajorOpcode::LOAD_STORE_REG}, // LDR/STR (reg)
    {0x38000800, MajorOpcode::LOAD_STORE_REG}, // LDR/STR (reg) - 64-bit

    // Load/store immediate
    {0x39000000, MajorOpcode::LOAD_STORE_IMM}, // LDR/STR (imm)
    {0xB9000000, MajorOpcode::LOAD_STORE_IMM}, // LDR/STR (imm) - 64-bit

    // Load/store pair
    {0x29000000, MajorOpcode::LOAD_STORE_PAIR}, // LDP/STP
    {0xA9000000, MajorOpcode::LOAD_STORE_PAIR}, // LDP/STP - 64-bit

    // Load/store exclusive
    {0x08000000, MajorOpcode::LOAD_STORE_EXCL}, // LDXR/STXR
    {0x08000400, MajorOpcode::LOAD_STORE_EXCL}, // LDXR/STXR - 64-bit
    {0x08000800, MajorOpcode::LOAD_STORE_EXCL}, // LDAXR/STLXR
    {0x08000C00, MajorOpcode::LOAD_STORE_EXCL}, // LDAR/STLR

    // Load literal
    {0x18000000, MajorOpcode::LOAD_LITERAL}, // LDR (literal)
    {0x98000000, MajorOpcode::LOAD_LITERAL}, // LDR (literal) - 64-bit

    // Branch register
    {0xD6000000, MajorOpcode::BRANCH_REG}, // BR, BLR, RET

    // Branch immediate
    {0x14000000, MajorOpcode::BRANCH_IMM}, // B
    {0x94000000, MajorOpcode::BRANCH_IMM}, // BL

    // Branch conditional
    {0x54000000, MajorOpcode::BRANCH_COND}, // B.cond

    // CBZ/CBNZ
    {0x34000000, MajorOpcode::CBZ_CBNZ}, // CBZ
    {0x35000000, MajorOpcode::CBZ_CBNZ}, // CBNZ

    // TBZ/TBNZ
    {0x36000000, MajorOpcode::TBZ_TBNZ}, // TBZ
    {0x37000000, MajorOpcode::TBZ_TBNZ}, // TBNZ

    // System instructions
    {0xD5000000, MajorOpcode::SYS_INSTR}, // SYS
    {0xD5100000, MajorOpcode::SYS_INSTR}, // SYSL

    // MSR/MRS
    {0xD5200000, MajorOpcode::MSR_MRS}, // MSR
    {0xD5300000, MajorOpcode::MSR_MRS}, // MRS

    // SVC/HVC/SMC
    {0xD4000000, MajorOpcode::SVC_HVC_SMC}, // SVC
    {0xD4200000, MajorOpcode::SVC_HVC_SMC}, // HVC
    {0xD4400000, MajorOpcode::SVC_HVC_SMC}, // SMC

    // Barrier
    {0xD503201F, MajorOpcode::BARRIER}, // DSB
    {0xD503301F, MajorOpcode::BARRIER}, // DMB
    {0xD5033F9F, MajorOpcode::BARRIER}, // ISB

    // PSTATE
    {0xD500401F, MajorOpcode::PSTATE}, // MSR PSTATE
    {0xD530401F, MajorOpcode::PSTATE}, // MRS PSTATE
};

const std::array<const char*, 16> InstructionDecoderAArch64::condition_names_ = {
    "eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc",
    "hi", "ls", "ge", "lt", "gt", "le", "al", "nv"
};

const std::array<const char*, 32> InstructionDecoderAArch64::gpr_names_ = {
    "x0", "x1", "x2", "x3", "x4", "x5", "x6", "x7",
    "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15",
    "x16", "x17", "x18", "x19", "x20", "x21", "x22", "x23",
    "x24", "x25", "x26", "x27", "x28", "x29", "x30", "sp"
};

// Read a little-endian instruction word without unaligned/aliasing UB
static inline uint32_t load_instr_word(const uint8_t* memory) {
    uint32_t instr;
    std::memcpy(&instr, memory, sizeof(instr));
    return instr;
}

InstructionDecoderAArch64::InstructionDecoderAArch64() = default;

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode(core::CPUContext* ctx, uint64_t pc, const uint8_t* memory, size_t max_bytes) {
    if (max_bytes < 4) return std::nullopt;
    return decode_instruction(load_instr_word(memory));
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_instruction(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    MajorOpcode opcode = identify_opcode(instr);
    decoded.opcode = static_cast<uint32_t>(opcode);

    switch (opcode) {
        case MajorOpcode::PC_REL_ADDR:
            return decode_dp_imm(instr);
        case MajorOpcode::ADD_SUB_IMM:
            return decode_dp_imm(instr);
        case MajorOpcode::LOGIC_IMM:
            return decode_dp_imm(instr);
        case MajorOpcode::MOVE_WIDE:
            return decode_dp_imm(instr);
        case MajorOpcode::BITFIELD:
            return decode_dp_imm(instr);
        case MajorOpcode::EXTRACT:
            return decode_dp_imm(instr);
        case MajorOpcode::ADD_SUB_REG:
        case MajorOpcode::ADD_SUB_EXT:
        case MajorOpcode::LOGIC_REG:
        case MajorOpcode::MUL_DIV:
        case MajorOpcode::SHIFT_ROTATE:
        case MajorOpcode::CRC:
            return decode_dp_reg(instr);
        case MajorOpcode::LOAD_STORE_REG:
        case MajorOpcode::LOAD_STORE_IMM:
        case MajorOpcode::LOAD_STORE_PAIR:
        case MajorOpcode::LOAD_STORE_EXCL:
        case MajorOpcode::LOAD_LITERAL:
        case MajorOpcode::PREFETCH:
            return decode_load_store(instr);
        case MajorOpcode::BRANCH_REG:
        case MajorOpcode::BRANCH_IMM:
        case MajorOpcode::BRANCH_COND:
        case MajorOpcode::CBZ_CBNZ:
        case MajorOpcode::TBZ_TBNZ:
            return decode_branch(instr);
        case MajorOpcode::SYS_INSTR:
        case MajorOpcode::MSR_MRS:
        case MajorOpcode::SVC_HVC_SMC:
        case MajorOpcode::BARRIER:
        case MajorOpcode::PSTATE:
            return decode_system(instr);
        default:
            decoded.mnemonic = "UNDEF";
            decoded.instr_class = core::DecodedInstr::Class::UNKNOWN;
            return decoded;
    }
}

MajorOpcode InstructionDecoderAArch64::identify_opcode(uint32_t instr) {
    // Check major opcode table (most significant bits)
    for (const auto& [mask, opcode] : major_opcode_table_) {
        if ((instr & 0xFF000000) == (mask & 0xFF000000)) {
            // More precise matching needed
            if ((instr & mask) == mask) {
                return opcode;
            }
        }
    }

    // Fallback: decode by top bits
    uint8_t top8 = instr >> 24;
    if ((top8 & 0xF0) == 0x10) return MajorOpcode::PC_REL_ADDR;
    if ((top8 & 0xF0) == 0x90) return MajorOpcode::PC_REL_ADDR;
    if ((top8 & 0xE0) == 0x20) return MajorOpcode::ADD_SUB_IMM;
    if ((top8 & 0xE0) == 0x60) return MajorOpcode::ADD_SUB_IMM;
    if ((top8 & 0xE0) == 0xA0) return MajorOpcode::LOGIC_IMM;
    if ((top8 & 0xE0) == 0xE0) return MajorOpcode::LOGIC_IMM;
    if ((top8 & 0xF0) == 0xD0) {
        uint8_t op1 = (instr >> 21) & 0x7;
        if (op1 == 0) return MajorOpcode::MOVE_WIDE;
        if (op1 == 1) return MajorOpcode::BITFIELD;
        if (op1 == 2) return MajorOpcode::EXTRACT;
    }

    return MajorOpcode::UNDEFINED;
}

std::vector<core::DecodedInstr> InstructionDecoderAArch64::decode_block(core::CPUContext* ctx, uint64_t pc, const uint8_t* memory, size_t max_bytes, size_t max_instrs) {
    std::vector<core::DecodedInstr> block;
    block.reserve(std::min(max_instrs, max_bytes / 4));

    uint64_t current_pc = pc;
    size_t remaining = max_bytes;

    while (remaining >= 4 && block.size() < max_instrs) {
        auto decoded = decode(ctx, current_pc, memory, remaining);
        if (!decoded) break;

        block.push_back(*decoded);
        current_pc += 4;
        memory += 4;
        remaining -= 4;

        // Stop at control flow instructions
        if (decoded->timing.changes_pc) break;
    }

    return block;
}

size_t InstructionDecoderAArch64::get_instr_size(const uint8_t* memory, size_t max_bytes) {
    return (max_bytes >= 4) ? 4 : 0;
}

bool InstructionDecoderAArch64::is_valid_instr(uint64_t pc, const uint8_t* memory, size_t max_bytes) {
    if (max_bytes < 4) return false;
    return identify_opcode(load_instr_word(memory)) != MajorOpcode::UNDEFINED;
}

std::string InstructionDecoderAArch64::disassemble(uint64_t pc, const uint8_t* memory, size_t max_bytes) {
    auto decoded = decode(nullptr, pc, memory, max_bytes);
    if (!decoded) return "invalid";

    std::ostringstream oss;
    oss << std::hex << std::setw(16) << std::setfill('0') << pc << ": ";
    oss << std::hex << std::setw(8) << std::setfill('0') << decoded->raw_bits << "  ";
    oss << decoded->mnemonic;
    if (!decoded->operands_str.empty()) {
        oss << " " << decoded->operands_str;
    }
    return oss.str();
}

core::DecodedInstr::Class InstructionDecoderAArch64::classify_instr(const uint8_t* memory, size_t max_bytes) {
    if (max_bytes < 4) return core::DecodedInstr::Class::UNKNOWN;
    MajorOpcode opcode = identify_opcode(load_instr_word(memory));

    switch (opcode) {
        case MajorOpcode::ADD_SUB_IMM:
        case MajorOpcode::ADD_SUB_REG:
        case MajorOpcode::ADD_SUB_EXT:
        case MajorOpcode::MUL_DIV:
            return core::DecodedInstr::Class::ARITH_ADD;
        case MajorOpcode::LOGIC_IMM:
        case MajorOpcode::LOGIC_REG:
            return core::DecodedInstr::Class::LOGIC_AND;
        case MajorOpcode::SHIFT_ROTATE:
            return core::DecodedInstr::Class::SHIFT_LEFT;
        case MajorOpcode::LOAD_STORE_REG:
        case MajorOpcode::LOAD_STORE_IMM:
        case MajorOpcode::LOAD_STORE_PAIR:
            return core::DecodedInstr::Class::LOAD;
        case MajorOpcode::LOAD_STORE_EXCL:
            return core::DecodedInstr::Class::LOAD_EXCL;
        case MajorOpcode::BRANCH_REG:
        case MajorOpcode::BRANCH_IMM:
            return core::DecodedInstr::Class::BRANCH_UNCOND;
        case MajorOpcode::BRANCH_COND:
        case MajorOpcode::CBZ_CBNZ:
        case MajorOpcode::TBZ_TBNZ:
            return core::DecodedInstr::Class::BRANCH_COND;
        case MajorOpcode::SVC_HVC_SMC:
            return core::DecodedInstr::Class::SYSCALL;
        case MajorOpcode::MSR_MRS:
        case MajorOpcode::SYS_INSTR:
            return core::DecodedInstr::Class::SYS_INSTR;
        case MajorOpcode::BARRIER:
            return core::DecodedInstr::Class::DSB;
        default:
            return core::DecodedInstr::Class::UNKNOWN;
    }
}

// Private decode implementations
std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_dp_imm(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    // Simplified decode - would need full implementation
    // (op0 = bits[31:29], op1 = bits[23:21], op2 = bits[15:10])
    decoded.mnemonic = "TODO";
    decoded.instr_class = core::DecodedInstr::Class::ARITH_ADD;
    estimate_timing(decoded);
    return decoded;
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_dp_reg(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    decoded.mnemonic = "TODO_REG";
    decoded.instr_class = core::DecodedInstr::Class::ARITH_ADD;
    estimate_timing(decoded);
    return decoded;
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_load_store(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    decoded.mnemonic = "TODO_MEM";
    decoded.instr_class = core::DecodedInstr::Class::LOAD;
    decoded.timing.accesses_memory = true;
    estimate_timing(decoded);
    return decoded;
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_branch(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    decoded.mnemonic = "TODO_BR";
    decoded.instr_class = core::DecodedInstr::Class::BRANCH_UNCOND;
    decoded.timing.changes_pc = true;
    decoded.timing.is_branch = true;
    estimate_timing(decoded);
    return decoded;
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_system(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    decoded.mnemonic = "TODO_SYS";
    decoded.instr_class = core::DecodedInstr::Class::SYS_INSTR;
    decoded.timing.is_serializing = true;
    estimate_timing(decoded);
    return decoded;
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_fp_simd(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    decoded.mnemonic = "TODO_FP";
    decoded.instr_class = core::DecodedInstr::Class::FP_ARITH;
    decoded.timing.is_fp = true;
    estimate_timing(decoded);
    return decoded;
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_sve(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    decoded.mnemonic = "TODO_SVE";
    decoded.instr_class = core::DecodedInstr::Class::VEC_ARITH;
    decoded.timing.is_vector = true;
    estimate_timing(decoded);
    return decoded;
}

std::optional<core::DecodedInstr> InstructionDecoderAArch64::decode_sme(uint32_t instr) {
    core::DecodedInstr decoded;
    decoded.raw_bits = instr;
    decoded.raw_size = 4;

    decoded.mnemonic = "TODO_SME";
    decoded.instr_class = core::DecodedInstr::Class::VEC_ARITH;
    decoded.timing.is_vector = true;
    estimate_timing(decoded);
    return decoded;
}

void InstructionDecoderAArch64::extract_register_operands(uint32_t instr, core::DecodedInstr& decoded) {
    // Extract Rd, Rn, Rm, Ra from instruction
}

void InstructionDecoderAArch64::extract_immediate_operands(uint32_t instr, core::DecodedInstr& decoded) {
    // Extract immediates
}

void InstructionDecoderAArch64::extract_memory_operands(uint32_t instr, core::DecodedInstr& decoded) {
    // Extract base register and offset
}

void InstructionDecoderAArch64::extract_branch_operands(uint32_t instr, core::DecodedInstr& decoded) {
    // Extract branch target
}

core::DecodedInstr::Condition InstructionDecoderAArch64::extract_condition(uint32_t instr) {
    uint8_t cond = (instr >> 12) & 0xF;
    return static_cast<core::DecodedInstr::Condition>(cond);
}

void InstructionDecoderAArch64::estimate_timing(core::DecodedInstr& decoded) {
    // Base timing estimates
    switch (decoded.instr_class) {
        case core::DecodedInstr::Class::ARITH_ADD:
        case core::DecodedInstr::Class::LOGIC_AND:
        case core::DecodedInstr::Class::SHIFT_LEFT:
            decoded.timing.base_cycles = 1;
            break;
        case core::DecodedInstr::Class::LOAD:
        case core::DecodedInstr::Class::STORE:
            decoded.timing.base_cycles = 2;
            decoded.timing.accesses_memory = true;
            break;
        case core::DecodedInstr::Class::BRANCH_UNCOND:
        case core::DecodedInstr::Class::BRANCH_COND:
            decoded.timing.base_cycles = 1;
            decoded.timing.is_branch = true;
            decoded.timing.changes_pc = true;
            break;
        case core::DecodedInstr::Class::SYSCALL:
            decoded.timing.base_cycles = 50;
            decoded.timing.is_syscall = true;
            decoded.timing.is_serializing = true;
            break;
        default:
            decoded.timing.base_cycles = 1;
            break;
    }
}

} // namespace rtos_sim::arch::aarch64
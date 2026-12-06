#pragma once

#include "core/instruction_decoder.hpp"
#include "arch/aarch64/registers.hpp"
#include <cstdint>
#include <array>
#include <unordered_map>

namespace rtos_sim::arch::aarch64 {

// AArch64 instruction categories (major opcodes)
enum class MajorOpcode : uint8_t {
    // Data processing - immediate
    PC_REL_ADDR     = 0x00, // ADR, ADRP
    ADD_SUB_IMM     = 0x01, // ADD/SUB (immediate)
    LOGIC_IMM       = 0x02, // AND/ORR/EOR (immediate)
    MOVE_WIDE       = 0x03, // MOVN/MOVZ/MOVK
    BITFIELD        = 0x04, // BFM, SBFM, UBFM, etc.
    EXTRACT         = 0x05, // EXTR
    // Data processing - register
    ADD_SUB_REG     = 0x10, // ADD/SUB (register)
    ADD_SUB_EXT     = 0x11, // ADD/SUB (extended register)
    LOGIC_REG       = 0x12, // AND/ORR/EOR/ANDS (register)
    MUL_DIV         = 0x13, // MUL, UDIV, SDIV, etc.
    SHIFT_ROTATE    = 0x14, // LSL, LSR, ASR, ROR
    CRC             = 0x15, // CRC32
    // Load/Store
    LOAD_STORE_REG  = 0x20, // LDR/STR (register offset)
    LOAD_STORE_IMM  = 0x21, // LDR/STR (immediate offset)
    LOAD_STORE_PAIR = 0x22, // LDP/STP
    LOAD_STORE_EXCL = 0x23, // LDXR/STXR, LDAR/STLR
    LOAD_LITERAL    = 0x24, // LDR (literal)
    PREFETCH        = 0x25, // PRFM
    // Branch
    BRANCH_REG      = 0x30, // BR, BLR, RET
    BRANCH_IMM      = 0x31, // B, BL
    BRANCH_COND     = 0x32, // B.cond
    CBZ_CBNZ        = 0x33, // CBZ, CBNZ
    TBZ_TBNZ        = 0x34, // TBZ, TBNZ
    // System
    SYS_INSTR       = 0x40, // SYS, SYSL
    MSR_MRS         = 0x41, // MSR, MRS
    SVC_HVC_SMC     = 0x42, // SVC, HVC, SMC
    BARRIER         = 0x43, // DSB, DMB, ISB
    PSTATE          = 0x44, // MSR/MRS PSTATE
    // Floating-point / SIMD
    FP_DATA_PROC    = 0x50, // FP arithmetic
    FP_CMP          = 0x51, // FP compare
    FP_CONV         = 0x52, // FP convert
    FP_MOVE         = 0x53, // FP move
    VEC_DATA_PROC   = 0x60, // Vector arithmetic
    VEC_LOGIC       = 0x61, // Vector logic
    VEC_PERM        = 0x62, // Vector permute
    VEC_LOAD_STORE  = 0x63, // Vector load/store
    VEC_REDUCE      = 0x64, // Vector reduction
    // SVE
    SVE_PRED        = 0x70, // Predicate instructions
    SVE_VECTOR      = 0x71, // SVE vector instructions
    SVE_MEM         = 0x72, // SVE memory instructions
    // SME
    SME_MATRIX      = 0x80, // SME matrix instructions
    SME_TILE        = 0x81, // SME tile instructions
    // Unallocated/UNDEF
    UNDEFINED       = 0xFF,
};

// AArch64 instruction decoder
class InstructionDecoderAArch64 : public core::InstructionDecoder<arch::ArchId::AARCH64> {
public:
    InstructionDecoderAArch64();
    ~InstructionDecoderAArch64() override = default;

    // Decode a single instruction
    std::optional<core::DecodedInstr> decode(core::CPUContext* ctx, uint64_t pc, const uint8_t* memory, size_t max_bytes) override;

    // Decode multiple instructions (basic block)
    std::vector<core::DecodedInstr> decode_block(core::CPUContext* ctx, uint64_t pc, const uint8_t* memory, size_t max_bytes, size_t max_instrs) override;

    // Get instruction size (always 4 for AArch64)
    size_t get_instr_size(const uint8_t* memory, size_t max_bytes) override;

    // Check if valid instruction
    bool is_valid_instr(uint64_t pc, const uint8_t* memory, size_t max_bytes) override;

    // Disassembly
    std::string disassemble(uint64_t pc, const uint8_t* memory, size_t max_bytes) override;

    // Classify without full decode
    core::DecodedInstr::Class classify_instr(const uint8_t* memory, size_t max_bytes) override;

    // Decode a raw 32-bit instruction word (no memory access needed)
    std::optional<core::DecodedInstr> decode_instruction(uint32_t instr);

private:
    // Decode helpers
    MajorOpcode identify_opcode(uint32_t instr);
    std::optional<core::DecodedInstr> decode_dp_imm(uint32_t instr);
    std::optional<core::DecodedInstr> decode_dp_reg(uint32_t instr);
    std::optional<core::DecodedInstr> decode_load_store(uint32_t instr);
    std::optional<core::DecodedInstr> decode_branch(uint32_t instr);
    std::optional<core::DecodedInstr> decode_system(uint32_t instr);
    std::optional<core::DecodedInstr> decode_fp_simd(uint32_t instr);
    std::optional<core::DecodedInstr> decode_sve(uint32_t instr);
    std::optional<core::DecodedInstr> decode_sme(uint32_t instr);

    // Operand extraction
    void extract_register_operands(uint32_t instr, core::DecodedInstr& decoded);
    void extract_immediate_operands(uint32_t instr, core::DecodedInstr& decoded);
    void extract_memory_operands(uint32_t instr, core::DecodedInstr& decoded);
    void extract_branch_operands(uint32_t instr, core::DecodedInstr& decoded);

    // Condition code
    core::DecodedInstr::Condition extract_condition(uint32_t instr);

    // Timing estimation
    void estimate_timing(core::DecodedInstr& decoded);

    // Opcode lookup tables
    static const std::unordered_map<uint32_t, MajorOpcode> major_opcode_table_;
    static const std::array<const char*, 16> condition_names_;
    static const std::array<const char*, 32> gpr_names_;
};

// Fast instruction decoder (for JIT/dynamic translation)
class FastDecoderAArch64 {
public:
    // Pre-decoded instruction for fast execution
    struct FastInstr {
        uint32_t raw_instr = 0;
        MajorOpcode opcode = MajorOpcode::UNDEFINED;
        uint8_t rd = 0, rn = 0, rm = 0, ra = 0;
        int64_t imm = 0;
        uint32_t shift = 0;
        uint32_t cond = 0;
        bool sf = false; // 64-bit vs 32-bit
        core::DecodedInstr::ExecutorFn executor = nullptr;
        uint32_t estimated_cycles = 1;
    };

    // Decode to fast representation
    static FastInstr decode_fast(uint32_t instr);

    // Execute fast instruction
    static core::MemResult execute_fast(core::CPUContext* ctx, const FastInstr& instr);

    // Basic block compilation
    using BlockExecutor = std::function<core::MemResult(core::CPUContext*, uint64_t, uint64_t)>;
    static BlockExecutor compile_block(const uint8_t* code, size_t size, uint64_t pc);
};

} // namespace rtos_sim::arch::aarch64
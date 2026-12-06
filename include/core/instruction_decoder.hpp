#pragma once

#include "arch_traits.hpp"
#include "cpu_state.hpp"
#include "memory.hpp"
#include <cstdint>
#include <vector>
#include <functional>
#include <string>
#include <optional>

namespace rtos_sim::core {

// Decoded instruction representation
struct DecodedInstr {
    using InstrType = uint64_t; // Can hold up to 64-bit for x86 prefix+opcode

    // Original instruction bits
    InstrType raw_bits = 0;
    size_t raw_size = 0; // Bytes consumed

    // Decoded fields
    uint32_t opcode = 0;
    std::string mnemonic;
    std::string operands_str;

    // Operands (architecture-independent abstraction)
    enum class OperandType : uint8_t {
        NONE = 0,
        GPR,           // General purpose register
        FPR,           // Floating-point register
        VEC,           // Vector register
        SPR,           // Special purpose register
        SYSREG,        // System register
        IMM,           // Immediate value
        ADDR,          // Memory address (base + offset)
        PC_REL,        // PC-relative address
        LABEL,         // Branch target label
        COND,          // Condition code
        PSTATE_FIELD,  // PSTATE field (NZCV, DAIF, etc.)
        BARRIER,       // Memory barrier type
        SYS_INSTR,     // System instruction (TLBI, IC, DC, etc.)
    };

    struct Operand {
        OperandType type = OperandType::NONE;
        uint32_t index = 0;        // Register index, immediate value, etc.
        int64_t imm_value = 0;     // For immediates/offsets
        uint32_t shift_type = 0;   // Shift/extend type
        uint32_t shift_amount = 0;
        bool is_write = false;     // Register is destination
        bool is_read = true;       // Register is source
        uint8_t size = 0;          // Access size in bytes (0 = natural)
    };

    Operand operands[8]; // Max operands per instruction
    uint8_t operand_count = 0;

    // Instruction classification
    enum class Class : uint8_t {
        UNKNOWN = 0,
        // Data processing
        ARITH_ADD, ARITH_SUB, ARITH_MUL, ARITH_DIV, ARITH_MOD,
        LOGIC_AND, LOGIC_OR, LOGIC_XOR, LOGIC_NOT,
        SHIFT_LEFT, SHIFT_RIGHT, ROTATE,
        BIT_EXTRACT, BIT_DEPOSIT, BIT_COUNT, BIT_REVERSE,
        // Memory
        LOAD, STORE, LOAD_PAIR, STORE_PAIR,
        LOAD_EXCL, STORE_EXCL,
        PREFETCH, CACHE_MAINT,
        // Branch/Control flow
        BRANCH_UNCOND, BRANCH_COND, BRANCH_REG,
        CALL, RETURN, RET_FROM_EXC,
        // Compare/Test
        CMP, TST, CMN,
        // System
        SYSCALL, SVC, HVC, SMC,
        MSR, MRS, SYS_INSTR,
        // Floating-point / SIMD
        FP_ARITH, FP_CMP, FP_CONV, FP_MOVE,
        VEC_ARITH, VEC_LOGIC, VEC_PERM, VEC_LOAD, VEC_STORE,
        // Atomic
        ATOMIC_CAS, ATOMIC_SWAP, ATOMIC_ADD, ATOMIC_AND, ATOMIC_OR, ATOMIC_XOR,
        // Barrier/Sync
        DSB, DMB, ISB, SYNC, EIEIO,
        // Virtualization
        HYP_CALL, VM_ENTRY, VM_EXIT,
        // Debug
        BREAKPOINT, WATCHPOINT, DCPS, DRPS,
        // NOP/Hint
        NOP, YIELD, WFE, WFI, SEV, SEVL,
    } instr_class = Class::UNKNOWN;

    // Condition code (for conditional execution)
    enum class Condition : uint8_t {
        AL = 0,  // Always (unconditional)
        EQ, NE,  // Equal, Not equal
        CS, CC,  // Carry set, Carry clear (unsigned >=, <)
        MI, PL,  // Minus, Plus (negative, positive)
        VS, VC,  // Overflow, No overflow
        HI, LS,  // Higher, Lower or same (unsigned)
        GE, LT,  // Greater or equal, Less than (signed)
        GT, LE,  // Greater than, Less or equal (signed)
        NV,      // Never (AArch64 hint space)
    } condition = Condition::AL;

    // Timing information (for cycle-accurate simulation)
    struct Timing {
        uint32_t base_cycles = 1;       // Base execution cycles
        uint32_t memory_cycles = 0;     // Additional cycles for memory access
        uint32_t pipeline_stages = 1;   // Pipeline stages this instruction occupies
        bool can_dual_issue = false;    // Can pair with another instruction
        bool is_branch = false;         // Is a branch (affects fetch)
        bool is_call = false;           // Is a function call
        bool is_return = false;         // Is a return
        bool is_syscall = false;        // Is a system call
        bool changes_pc = false;        // Modifies PC non-sequentially
        bool is_serializing = false;    // Serializes pipeline
        bool accesses_memory = false;   // Loads/stores memory
        bool is_atomic = false;         // Atomic operation
        bool is_vector = false;         // Vector/SIMD instruction
        bool is_fp = false;             // Floating-point instruction
    } timing;

    // Semantic function - executes the instruction
    using ExecutorFn = std::function<MemResult(CPUContext*, const DecodedInstr&)>;
    ExecutorFn executor = nullptr;

    // Disassembly
    std::string disassemble(uint64_t pc) const;
};

// Instruction decoder interface
template<arch::ArchId ARCH>
class InstructionDecoder {
public:
    using Traits = arch::ArchTraits<ARCH>;
    using InstrType = typename Traits::InstrType;

    virtual ~InstructionDecoder() = default;

    // Decode a single instruction
    virtual std::optional<DecodedInstr> decode(CPUContext* ctx, uint64_t pc, const uint8_t* memory, size_t max_bytes) = 0;

    // Decode multiple instructions (for basic block translation)
    virtual std::vector<DecodedInstr> decode_block(CPUContext* ctx, uint64_t pc, const uint8_t* memory, size_t max_bytes, size_t max_instrs) = 0;

    // Get instruction size without full decode (for PC advancement)
    virtual size_t get_instr_size(const uint8_t* memory, size_t max_bytes) = 0;

    // Check if instruction is valid at address
    virtual bool is_valid_instr(uint64_t pc, const uint8_t* memory, size_t max_bytes) = 0;

    // Disassembly
    virtual std::string disassemble(uint64_t pc, const uint8_t* memory, size_t max_bytes) = 0;

    // Instruction classification without full decode
    virtual DecodedInstr::Class classify_instr(const uint8_t* memory, size_t max_bytes) = 0;
};

// Decoder factory
class DecoderFactory {
public:
    static std::unique_ptr<InstructionDecoder<arch::ArchId::AARCH64>> create_aarch64_decoder();
    static std::unique_ptr<InstructionDecoder<arch::ArchId::PPC32>> create_ppc32_decoder();
    static std::unique_ptr<InstructionDecoder<arch::ArchId::PPC64>> create_ppc64_decoder();
    static std::unique_ptr<InstructionDecoder<arch::ArchId::X86_64>> create_x86_64_decoder();

    template<arch::ArchId ARCH>
    static std::unique_ptr<InstructionDecoder<ARCH>> create_decoder();
};

// Instruction executor - executes decoded instructions
template<arch::ArchId ARCH>
class InstructionExecutor {
public:
    using Traits = arch::ArchTraits<ARCH>;
    using Decoder = InstructionDecoder<ARCH>;

    InstructionExecutor(std::unique_ptr<Decoder> decoder) : decoder_(std::move(decoder)) {}

    // Execute a single instruction
    MemResult execute(CPUContext* ctx, const DecodedInstr& instr);

    // Execute a basic block (sequence of instructions)
    MemResult execute_block(CPUContext* ctx, const std::vector<DecodedInstr>& block);

    // Step one instruction (fetch, decode, execute)
    MemResult step(CPUContext* ctx);

    // Run until condition
    MemResult run(CPUContext* ctx, uint64_t max_instructions = UINT64_MAX, uint64_t max_cycles = UINT64_MAX);

    // Get decoder reference
    Decoder& get_decoder() { return *decoder_; }

private:
    std::unique_ptr<Decoder> decoder_;
    // JIT cache would go here for ENABLE_JIT
};

} // namespace rtos_sim::core
#pragma once

#include <cstdint>
#include <cstddef>
#include <type_traits>

namespace rtos_sim::arch {

// Architecture identification
enum class ArchId : uint8_t {
    INVALID = 0,
    AARCH64 = 1,
    PPC32   = 2,
    PPC64   = 3,
    X86_64  = 4,
};

// Endianness
enum class Endianness : uint8_t {
    LITTLE = 0,
    BIG    = 1,
};

// Architecture traits - compile-time properties
template<ArchId ID>
struct ArchTraits;

template<>
struct ArchTraits<ArchId::AARCH64> {
    static constexpr ArchId id = ArchId::AARCH64;
    static constexpr const char* name = "aarch64";
    static constexpr Endianness endian = Endianness::LITTLE;
    static constexpr size_t gpr_count = 31;      // X0-X30
    static constexpr size_t fpr_count = 32;      // V0-V31
    static constexpr size_t sys_reg_count = 256; // System registers
    static constexpr size_t addr_bits = 48;      // Virtual address bits
    static constexpr size_t page_size = 4096;
    static constexpr uint64_t max_phys_addr = (1ULL << 52) - 1;
    using GPRType = uint64_t;
    using FPRType = __uint128_t; // 128-bit NEON/SVE
    using AddrType = uint64_t;
    using InstrType = uint32_t;  // Fixed 32-bit instructions
    static constexpr size_t instr_size = 4;
};

template<>
struct ArchTraits<ArchId::PPC32> {
    static constexpr ArchId id = ArchId::PPC32;
    static constexpr const char* name = "ppc32";
    static constexpr Endianness endian = Endianness::BIG;
    static constexpr size_t gpr_count = 32;      // R0-R31
    static constexpr size_t fpr_count = 32;      // F0-F31
    static constexpr size_t spr_count = 1024;    // Special Purpose Registers
    static constexpr size_t addr_bits = 32;
    static constexpr size_t page_size = 4096;
    static constexpr uint64_t max_phys_addr = 0xFFFFFFFFULL;
    using GPRType = uint32_t;
    using FPRType = double;
    using AddrType = uint32_t;
    using InstrType = uint32_t;
    static constexpr size_t instr_size = 4;
};

template<>
struct ArchTraits<ArchId::PPC64> {
    static constexpr ArchId id = ArchId::PPC64;
    static constexpr const char* name = "ppc64";
    static constexpr Endianness endian = Endianness::BIG;
    static constexpr size_t gpr_count = 32;       // R0-R31
    static constexpr size_t fpr_count = 32;       // F0-F31
    static constexpr size_t vsr_count = 64;       // Vector-Scalar Registers (VSX)
    static constexpr size_t spr_count = 1024;     // Special Purpose Registers
    static constexpr size_t addr_bits = 64;       // Effective address bits
    static constexpr size_t page_size = 4096;
    static constexpr uint64_t max_phys_addr = (1ULL << 50) - 1; // 50-bit physical
    using GPRType = uint64_t;
    using FPRType = double;
    using VSRType = __uint128_t;
    using AddrType = uint64_t;
    using InstrType = uint32_t;
    static constexpr size_t instr_size = 4;
};

template<>
struct ArchTraits<ArchId::X86_64> {
    static constexpr ArchId id = ArchId::X86_64;
    static constexpr const char* name = "x86_64";
    static constexpr Endianness endian = Endianness::LITTLE;
    static constexpr size_t gpr_count = 16;       // RAX, RBX, RCX, RDX, RSI, RDI, RBP, RSP, R8-R15
    static constexpr size_t xmm_count = 16;       // XMM0-XMM15 (128-bit)
    static constexpr size_t ymm_count = 16;       // YMM0-YMM15 (256-bit)
    static constexpr size_t zmm_count = 32;       // ZMM0-ZMM31 (512-bit, AVX-512)
    static constexpr size_t addr_bits = 48;       // Canonical 48-bit virtual
    static constexpr size_t page_size = 4096;
    static constexpr uint64_t max_phys_addr = (1ULL << 52) - 1; // 52-bit physical
    using GPRType = uint64_t;
    using FPRType = __uint128_t; // XMM registers
    using AddrType = uint64_t;
    using InstrType = uint8_t;  // Variable length
    static constexpr size_t max_instr_size = 15;
    static constexpr bool variable_length_instr = true;
};

// Unified architecture-independent register access
template<ArchId ID>
class RegisterFile {
public:
    using Traits = ArchTraits<ID>;
    using GPRType = typename Traits::GPRType;
    using AddrType = typename Traits::AddrType;

    // General purpose registers
    GPRType gpr[Traits::gpr_count];

    // Architecture-specific special registers
    struct SpecialRegs {};

    // Program counter
    AddrType pc = 0;

    // Processor state / flags
    uint64_t pstate = 0;

    // Cycle counter for cycle-accurate simulation
    uint64_t cycle_count = 0;

    // Instruction count
    uint64_t instr_count = 0;

    RegisterFile() { clear(); }

    void clear() {
        for (size_t i = 0; i < Traits::gpr_count; ++i) gpr[i] = 0;
        pc = 0;
        pstate = 0;
        cycle_count = 0;
        instr_count = 0;
    }

    // Architecture-specific special register access (implemented per-arch)
    virtual GPRType read_spr(uint32_t spr_num) = 0;
    virtual void write_spr(uint32_t spr_num, GPRType value) = 0;
};

// Architecture capabilities bitmask
enum class ArchCapability : uint64_t {
    NONE              = 0,
    MMU               = 1ULL << 0,
    FPU               = 1ULL << 1,
    SIMD              = 1ULL << 2,  // NEON, Altivec/VSX, AVX/SSE
    VIRTUALIZATION    = 1ULL << 3,
    SECURITY_EXT      = 1ULL << 4,  // TrustZone, SMAP/SMEP, PAPR
    DEBUG             = 1ULL << 5,
    PERF_MONITORS     = 1ULL << 6,
    TRACE             = 1ULL << 7,
    SVE               = 1ULL << 8,  // Scalable Vector Extension (AArch64)
    SME               = 1ULL << 9,  // Scalable Matrix Extension (AArch64)
    BTI               = 1ULL << 10, // Branch Target Identification
    MTE               = 1ULL << 11, // Memory Tagging Extension
    POINTER_AUTH      = 1ULL << 12, // Pointer Authentication
    TME               = 1ULL << 13, // Transactional Memory (PPC)
    HTM               = 1ULL << 14, // Hardware Transactional Memory (x86)
};

inline ArchCapability operator|(ArchCapability a, ArchCapability b) {
    return ArchCapability(static_cast<uint64_t>(a) | static_cast<uint64_t>(b));
}
inline ArchCapability operator&(ArchCapability a, ArchCapability b) {
    return ArchCapability(static_cast<uint64_t>(a) & static_cast<uint64_t>(b));
}
inline ArchCapability operator~(ArchCapability a) {
    return ArchCapability(~static_cast<uint64_t>(a));
}
inline ArchCapability& operator|=(ArchCapability& a, ArchCapability b) { return a = a | b; }
inline ArchCapability& operator&=(ArchCapability& a, ArchCapability b) { return a = a & b; }

// Architecture feature query
template<ArchId ID>
constexpr ArchCapability get_arch_capabilities() {
    if constexpr (ID == ArchId::AARCH64) {
        return ArchCapability::MMU | ArchCapability::FPU | ArchCapability::SIMD |
               ArchCapability::VIRTUALIZATION | ArchCapability::SECURITY_EXT |
               ArchCapability::DEBUG | ArchCapability::PERF_MONITORS |
               ArchCapability::SVE | ArchCapability::SME |
               ArchCapability::BTI | ArchCapability::MTE | ArchCapability::POINTER_AUTH;
    } else if constexpr (ID == ArchId::PPC32) {
        return ArchCapability::MMU | ArchCapability::FPU | ArchCapability::SIMD |
               ArchCapability::DEBUG | ArchCapability::PERF_MONITORS;
    } else if constexpr (ID == ArchId::PPC64) {
        return ArchCapability::MMU | ArchCapability::FPU | ArchCapability::SIMD |
               ArchCapability::VIRTUALIZATION | ArchCapability::SECURITY_EXT |
               ArchCapability::DEBUG | ArchCapability::PERF_MONITORS |
               ArchCapability::TME;
    } else if constexpr (ID == ArchId::X86_64) {
        return ArchCapability::MMU | ArchCapability::FPU | ArchCapability::SIMD |
               ArchCapability::VIRTUALIZATION | ArchCapability::SECURITY_EXT |
               ArchCapability::DEBUG | ArchCapability::PERF_MONITORS |
               ArchCapability::HTM;
    }
    return ArchCapability::NONE;
}

} // namespace rtos_sim::arch
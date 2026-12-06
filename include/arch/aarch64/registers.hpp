#pragma once

#include "core/arch_traits.hpp"
#include <cstdint>
#include <cstddef>
#include <array>
#include <type_traits>

namespace rtos_sim::arch::aarch64 {

// AArch64 General Purpose Registers
enum class GPR : uint8_t {
    X0  = 0,  X1  = 1,  X2  = 2,  X3  = 3,
    X4  = 4,  X5  = 5,  X6  = 6,  X7  = 7,
    X8  = 8,  X9  = 9,  X10 = 10, X11 = 11,
    X12 = 12, X13 = 13, X14 = 14, X15 = 15,
    X16 = 16, X17 = 17, X18 = 18, X19 = 19,
    X20 = 20, X21 = 21, X22 = 22, X23 = 23,
    X24 = 24, X25 = 25, X26 = 26, X27 = 27,
    X28 = 28, X29 = 29, X30 = 30, // X30 = LR
    SP  = 31, // Stack pointer (separate from X31 in AArch64)
    ZR  = 31, // Zero register (XZR/WZR)
};

// Special register aliases
constexpr GPR LR = GPR::X30;
constexpr GPR FP = GPR::X29; // Frame pointer
constexpr GPR SP_EL0 = GPR::SP; // EL0 stack pointer

// System register encoding (Op0, Op1, CRn, CRm, Op2)
struct SysRegEncoding {
    uint8_t op0 = 0;
    uint8_t op1 = 0;
    uint8_t crn = 0;
    uint8_t crm = 0;
    uint8_t op2 = 0;

    uint32_t pack() const {
        return (op0 << 19) | (op1 << 16) | (crn << 12) | (crm << 8) | (op2 << 5);
    }
    static SysRegEncoding unpack(uint32_t encoded) {
        SysRegEncoding e;
        e.op0 = (encoded >> 19) & 0x3;
        e.op1 = (encoded >> 16) & 0x7;
        e.crn = (encoded >> 12) & 0xF;
        e.crm = (encoded >> 8) & 0xF;
        e.op2 = (encoded >> 5) & 0x7;
        return e;
    }
    bool operator==(const SysRegEncoding& other) const {
        return op0 == other.op0 && op1 == other.op1 && crn == other.crn && crm == other.crm && op2 == other.op2;
    }
};

// System register indices
enum class SysReg : uint32_t {
    // ID registers
    MIDR_EL1        = 0x0000, // Main ID Register
    MPIDR_EL1       = 0x0001, // Multiprocessor Affinity Register
    REVIDR_EL1      = 0x0002, // Revision ID Register
    ID_AA64PFR0_EL1 = 0x0003, // Processor Feature Register 0
    ID_AA64PFR1_EL1 = 0x0004, // Processor Feature Register 1
    ID_AA64DFR0_EL1 = 0x0005, // Debug Feature Register 0
    ID_AA64DFR1_EL1 = 0x0006, // Debug Feature Register 1
    ID_AA64ISAR0_EL1= 0x0007, // Instruction Set Attribute Register 0
    ID_AA64ISAR1_EL1= 0x0008, // Instruction Set Attribute Register 1
    ID_AA64MMFR0_EL1= 0x0009, // Memory Model Feature Register 0
    ID_AA64MMFR1_EL1= 0x000A, // Memory Model Feature Register 1
    ID_AA64MMFR2_EL1= 0x000B, // Memory Model Feature Register 2
    ID_AA64ZFR0_EL1 = 0x000C, // SVE Feature Register 0
    ID_AA64SMFR0_EL1= 0x000D, // SME Feature Register 0
    MVFR0_EL1       = 0x000E, // Media and VFP Feature Register 0
    MVFR1_EL1       = 0x000F, // Media and VFP Feature Register 1
    MVFR2_EL1       = 0x0010, // Media and VFP Feature Register 2

    // System control
    SCTLR_EL1       = 0x0100, // System Control Register
    SCTLR_EL2       = 0x0101, // System Control Register (EL2)
    SCTLR_EL3       = 0x0102, // System Control Register (EL3)
    ACTLR_EL1       = 0x0103, // Auxiliary Control Register
    ACTLR_EL2       = 0x0104,
    ACTLR_EL3       = 0x0105,
    CPACR_EL1       = 0x0106, // Architectural Feature Access Control
    CPTR_EL2        = 0x0107, // Architectural Feature Trap Register
    CPTR_EL3        = 0x0108,
    ZCR_EL1         = 0x0109, // SVE Control Register
    ZCR_EL2         = 0x010A,
    ZCR_EL3         = 0x010B,
    SMCR_EL1        = 0x010C, // SME Control Register
    SMCR_EL2        = 0x010D,
    SMCR_EL3        = 0x010E,

    // Exception handling
    ESR_EL1         = 0x0200, // Exception Syndrome Register
    ESR_EL2         = 0x0201,
    ESR_EL3         = 0x0202,
    FAR_EL1         = 0x0203, // Fault Address Register
    FAR_EL2         = 0x0204,
    FAR_EL3         = 0x0205,
    ELR_EL1         = 0x0206, // Exception Link Register
    ELR_EL2         = 0x0207,
    ELR_EL3         = 0x0208,
    SPSR_EL1        = 0x0209, // Saved Program Status Register
    SPSR_EL2        = 0x020A,
    SPSR_EL3        = 0x020B,
    VBAR_EL1        = 0x020C, // Vector Base Address Register
    VBAR_EL2        = 0x020D,
    VBAR_EL3        = 0x020E,

    // Timer registers
    CNTFRQ_EL0      = 0x0300, // Counter Frequency
    CNTPCT_EL0      = 0x0301, // Physical Counter
    CNTVCT_EL0      = 0x0302, // Virtual Counter
    CNTKCTL_EL1     = 0x0303, // Timer Control
    CNTP_CTL_EL0    = 0x0304, // Physical Timer Control
    CNTP_CVAL_EL0   = 0x0305, // Physical Timer Compare Value
    CNTP_TVAL_EL0   = 0x0306, // Physical Timer Value
    CNTV_CTL_EL0    = 0x0307, // Virtual Timer Control
    CNTV_CVAL_EL0   = 0x0308, // Virtual Timer Compare Value
    CNTV_TVAL_EL0   = 0x0309, // Virtual Timer Value
    CNTHCTL_EL2     = 0x030A, // Hypervisor Timer Control
    CNTHP_CTL_EL2   = 0x030B, // Hypervisor Physical Timer
    CNTHP_CVAL_EL2  = 0x030C,
    CNTHP_TVAL_EL2  = 0x030D,
    CNTVOFF_EL2     = 0x030E, // Virtual Offset
    CNTPS_CTL_EL1   = 0x030F, // Physical Secure Timer
    CNTPS_CVAL_EL1  = 0x0310,
    CNTPS_TVAL_EL1  = 0x0311,

    // Memory management
    TTBR0_EL1       = 0x0400, // Translation Table Base Register 0
    TTBR1_EL1       = 0x0401, // Translation Table Base Register 1
    TTBR0_EL2       = 0x0402,
    TTBR0_EL3       = 0x0403,
    TCR_EL1         = 0x0404, // Translation Control Register
    TCR_EL2         = 0x0405,
    TCR_EL3         = 0x0406,
    MAIR_EL1        = 0x0407, // Memory Attribute Indirection Register
    MAIR_EL2        = 0x0408,
    MAIR_EL3        = 0x0409,
    AMAIR_EL1       = 0x040A, // Auxiliary Memory Attribute Indirection
    AMAIR_EL2       = 0x040B,
    AMAIR_EL3       = 0x040C,

    // TLB maintenance
    TLBI_VMALLE1    = 0x0500,
    TLBI_VAE1       = 0x0501,
    TLBI_ASIDE1     = 0x0502,
    TLBI_VAAE1      = 0x0503,
    TLBI_VALE1      = 0x0504,
    TLBI_VMALLE1IS  = 0x0505,
    TLBI_VAE1IS     = 0x0506,
    TLBI_ASIDE1IS   = 0x0507,
    TLBI_VAAE1IS    = 0x0508,
    TLBI_VALE1IS    = 0x0509,
    TLBI_VMALLE2    = 0x050A,
    TLBI_VAE2       = 0x050B,
    TLBI_ALLE2      = 0x050C,
    TLBI_VMALLE3    = 0x050D,
    TLBI_VAE3       = 0x050E,
    TLBI_ALLE3      = 0x050F,

    // Cache maintenance
    IC_IALLU        = 0x0600,
    IC_IALLUIS      = 0x0601,
    DC_CVAC         = 0x0602,
    DC_CIVAC        = 0x0603,
    DC_CSW          = 0x0604,
    DC_CISW         = 0x0605,
    DC_ZVA          = 0x0606,

    // Debug
    DBGDTRRX_EL0    = 0x0700,
    DBGDTRTX_EL0    = 0x0701,
    DBGDTR_EL0      = 0x0702,
    DBGVCR32_EL2    = 0x0703,
    DBGCLAIMSET_EL1 = 0x0704,
    DBGCLAIMCLR_EL1 = 0x0705,
    DBGAUTHSTATUS_EL1 = 0x0706,

    // Performance monitors
    PMCR_EL0        = 0x0800,
    PMCNTENSET_EL0  = 0x0801,
    PMCNTENCLR_EL0  = 0x0802,
    PMOVSCLR_EL0    = 0x0803,
    PMSWINC_EL0     = 0x0804,
    PMSELR_EL0      = 0x0805,
    PMCEID0_EL0     = 0x0806,
    PMCEID1_EL0     = 0x0807,
    PMCCNTR_EL0     = 0x0808,
    PMXEVTYPER_EL0  = 0x0809,
    PMXEVCNTR_EL0   = 0x080A,
    PMUSERENR_EL0   = 0x080B,
    PMINTENSET_EL1  = 0x080C,
    PMINTENCLR_EL1  = 0x080D,
    PMOVSSet_EL0    = 0x080E,
    PMEVCNTR0_EL0   = 0x0810, // Base for 32 counters
    PMEVTYPER0_EL0  = 0x0830, // Base for 32 event types

    // GIC system registers
    ICC_SGI1R_EL1   = 0x0900,
    ICC_ASGI1R_EL1  = 0x0901,
    ICC_SGI0R_EL1   = 0x0902,
    ICC_CTLR_EL1    = 0x0903,
    ICC_SRE_EL1     = 0x0904,
    ICC_IGRPEN0_EL1 = 0x0905,
    ICC_IGRPEN1_EL1 = 0x0906,
    ICC_BPR0_EL1    = 0x0907,
    ICC_BPR1_EL1    = 0x0908,
    ICC_AP0R0_EL1   = 0x0909,
    ICC_AP1R0_EL1   = 0x090A,
    ICC_DIR_EL1     = 0x090B,
    ICC_RPR_EL1     = 0x090C,
    ICC_HPPIR_EL1   = 0x090D,
    ICC_IAR0_EL1    = 0x090E,
    ICC_IAR1_EL1    = 0x090F,
    ICC_EOIR0_EL1   = 0x0910,
    ICC_EOIR1_EL1   = 0x0911,

    // Pointer authentication
    APIAKEYLO_EL1   = 0x0A00,
    APIAKEYHI_EL1   = 0x0A01,
    APIBKEYLO_EL1   = 0x0A02,
    APIBKEYHI_EL1   = 0x0A03,
    APDAKEYLO_EL1   = 0x0A04,
    APDAKEYHI_EL1   = 0x0A05,
    APDBKEYLO_EL1   = 0x0A06,
    APDBKEYHI_EL1   = 0x0A07,
    APGAKEYLO_EL1   = 0x0A08,
    APGAKEYHI_EL1   = 0x0A09,

    // Memory tagging
    GCR_EL1         = 0x0B00,
    RGSR_EL1        = 0x0B01,
    TFSR_EL1        = 0x0B02,
    TFSRE0_EL1      = 0x0B03,

    // Statistical profiling
    PMBSR_EL1       = 0x0C00,
    PMBPTR_EL1      = 0x0C01,
    PMBLIMITR_EL1   = 0x0C02,
    PMBIDR_EL1      = 0x0C03,

    // EL2 registers
    VTTBR_EL2       = 0x1000,
    VTCR_EL2        = 0x1001,
    VMPIDR_EL2      = 0x1002,
    VPIDR_EL2       = 0x1003,
    HCR_EL2         = 0x1004,
    HCRX_EL2        = 0x1005,
    HDFGRTR_EL2     = 0x1006,
    HDFGWTR_EL2     = 0x1007,
    HFGITR_EL2      = 0x1008,
    HFGRTR_EL2      = 0x1009,
    HFGWTR_EL2      = 0x100A,
    HSTR_EL2        = 0x100B,
    HACR_EL2        = 0x100C,
    VSESR_EL2       = 0x100D,

    // EL3 registers
    SCR_EL3         = 0x2000,
    SDER_EL3        = 0x2001,
    MDCR_EL3        = 0x2002,
};

// PSTATE bits (Processor State)
enum class PSTATEBit : uint8_t {
    N = 31, // Negative condition flag
    Z = 30, // Zero condition flag
    C = 29, // Carry condition flag
    V = 28, // Overflow condition flag
    // 27:20 - RES0
    DA = 9,  // Debug exception mask
    A  = 8,  // SError interrupt mask
    I  = 7,  // IRQ mask
    F  = 6,  // FIQ mask
    // 5:4 - RES0
    M4 = 4,  // Execution state (AArch64=0, AArch32=1)
    M3 = 3,  // Exception level bits
    M2 = 2,
    M1 = 1,
    M0 = 0,
    // M[4:0] = Exception Level + Execution State
    // 0b00000 = EL0t (AArch64)
    // 0b00001 = EL1t
    // 0b00010 = EL2t
    // 0b00011 = EL3t
    // 0b00100 = EL0h (AArch32)
    // ...
};

// PSTATE masks
constexpr uint64_t PSTATE_NZCV_MASK = 0xF0000000;
constexpr uint64_t PSTATE_DAIF_MASK = 0x000003C0;
constexpr uint64_t PSTATE_MODE_MASK = 0x0000001F;
constexpr uint64_t PSTATE_EL_MASK   = 0x0000001C; // M[4:2]
constexpr uint64_t PSTATE_RW_MASK   = 0x00000010; // M[4]

// Exception levels
enum class ExceptionLevel : uint8_t {
    EL0 = 0,
    EL1 = 1,
    EL2 = 2,
    EL3 = 3,
};

// Exception classes (ESR_ELx.EC)
enum class ExceptionClass : uint8_t {
    UNKNOWN         = 0x00,
    WFI_WFE         = 0x01,
    MCR_MRC         = 0x03,
    MCRR_MRRC       = 0x04,
    MCRR2_MRRC2     = 0x05,
    SMC             = 0x13,
    SVC             = 0x15,
    HVC             = 0x16,
    SMC64           = 0x17,
    MSR_MRS         = 0x18,
    SVE             = 0x19,
    TSTART          = 0x1A,
    POINTER_AUTH    = 0x1B,
    INSTR_ABORT_LOW = 0x20,
    INSTR_ABORT_SAME= 0x21,
    PC_ALIGN        = 0x22,
    DATA_ABORT_LOW  = 0x24,
    DATA_ABORT_SAME = 0x25,
    SP_ALIGN        = 0x26,
    FP_EXC          = 0x28,
    FP_SVE          = 0x29,
    SERROR          = 0x2F,
    BRK             = 0x3C,
    // ... more
};

// ESR syndrome extraction
constexpr uint32_t ESR_EC_SHIFT = 26;
constexpr uint32_t ESR_EC_MASK  = 0x3F;
constexpr uint32_t ESR_IL_SHIFT = 25;
constexpr uint32_t ESR_IL_MASK  = 0x1;
constexpr uint32_t ESR_ISS_MASK = 0x1FFFFFF;

// Exception syndrome decoding
struct ExceptionSyndrome {
    ExceptionClass ec;
    bool il; // Instruction length (1=32-bit, 0=16-bit)
    uint32_t iss; // Instruction Specific Syndrome

    // ISS fields for Data Abort (multi-bit fields need an integer type)
    struct {
        uint32_t isv : 1;    // Instruction Syndrome Valid
        uint32_t sas : 2;    // Syndrome Access Size
        uint32_t sse : 1;    // Syndrome Sign Extend
        uint32_t srt : 5;    // Syndrome Register Transfer
        uint32_t sf  : 1;    // Syndrome Width (0=32, 1=64)
        uint32_t ar  : 1;    // Acquire/Release
        uint32_t vncr: 1;    // Virtual Nested Cache Read
        uint32_t fnv : 1;    // Fault Not Valid
        uint32_t ea  : 1;    // External Abort
        uint32_t cm  : 1;    // Cache Maintenance
        uint32_t wnr : 1;    // Write Not Read
        uint32_t : 16;       // RES0
    } data_abort;

    // ISS fields for Instruction Abort
    struct {
        uint32_t isv : 1;
        uint32_t sas : 2;
        uint32_t sse : 1;
        uint32_t srt : 5;
        uint32_t sf  : 1;
        uint32_t fnv : 1;
        uint32_t ea  : 1;
        uint32_t : 20;
    } instr_abort;

    static ExceptionSyndrome decode(uint32_t esr) {
        ExceptionSyndrome s{};
        s.ec = static_cast<ExceptionClass>((esr >> ESR_EC_SHIFT) & ESR_EC_MASK);
        s.il = (esr >> ESR_IL_SHIFT) & ESR_IL_MASK;
        s.iss = esr & ESR_ISS_MASK;
        return s;
    }
};

// Floating-point / SIMD registers
constexpr size_t FPR_COUNT = 32;
constexpr size_t FPR_SIZE = 16; // 128 bits

// FPCR (Floating-Point Control Register) bits
enum class FPCRBit : uint8_t {
    AHP   = 26, // Alternative half-precision
    DN    = 25, // Default NaN
    FZ    = 24, // Flush to zero
    RMode = 22, // Rounding mode (2 bits)
    STRIDE= 20, // Vector stride (2 bits)
    LEN   = 16, // Vector length (3 bits)
    IDE   = 15, // Input denormal exception
    IXE   = 12, // Inexact exception
    UFE   = 11, // Underflow exception
    OFE   = 10, // Overflow exception
    DZE   = 9,  // Divide by zero exception
    IOE   = 8,  // Invalid operation exception
    // 7:0 - RES0
};

// FPSR (Floating-Point Status Register) bits
enum class FPSRBit : uint8_t {
    N = 31, // Negative
    Z = 30, // Zero
    C = 29, // Carry
    V = 28, // Overflow
    QC = 27, // Saturation
    // 26:8 - RES0
    IDC = 7, // Input denormal cumulative
    IXC = 4, // Inexact cumulative
    UFC = 3, // Underflow cumulative
    OFC = 2, // Overflow cumulative
    DZC = 1, // Divide by zero cumulative
    IOC = 0, // Invalid operation cumulative
};

// SVE registers (Z0-Z31, P0-P15, FFR)
constexpr size_t SVE_ZREG_COUNT = 32;
constexpr size_t SVE_PREG_COUNT = 16;
constexpr size_t SVE_FFR_SIZE = 16; // Same as P registers

// Register file layout for AArch64.
// Must stay trivially copyable: CPUContextAArch64::save_context()/restore_context()
// snapshot it with memcpy for fast RTOS context switches.
struct RegisterFile {
    // General purpose registers (X0-X30, SP per EL)
    uint64_t x[31];           // X0-X30
    uint64_t sp_el[4];        // SP_EL0, SP_EL1, SP_EL2, SP_EL3

    // Program counters
    uint64_t pc = 0;          // Current PC
    uint64_t elr[4];          // ELR_EL1, ELR_EL2, ELR_EL3, ELR_EL0 (hyp)

    // Saved Process State Registers
    uint64_t spsr[4];         // SPSR_EL1, SPSR_EL2, SPSR_EL3, SPSR_EL0

    // PSTATE (current)
    uint64_t pstate = 0;

    // System registers (indexed by SysReg enum)
    std::array<uint64_t, 512> sysregs{};

    // Floating-point / SIMD registers
    std::array<uint64_t, FPR_COUNT * 2> v{}; // V0-V31 as 2x uint64_t

    // FPCR/FPSR
    uint32_t fpcr = 0;
    uint32_t fpsr = 0;

    // SVE vector length in bits (128-2048). SVE Z/P/FFR storage is not modelled.
    uint64_t vl = 128;

    // Debug registers
    uint64_t dbgdtrrx_el0 = 0;
    uint64_t dbgdtrtx_el0 = 0;

    // Performance monitors
    uint64_t pmcr_el0 = 0;
    std::array<uint64_t, 32> pmevcntr{};
    std::array<uint64_t, 32> pmevtyper{};

    // Current exception level
    ExceptionLevel current_el = ExceptionLevel::EL1;

    // Memory management
    uint64_t ttbr0_el1 = 0;
    uint64_t ttbr1_el1 = 0;
    uint64_t tcr_el1 = 0;
    uint64_t mair_el1 = 0;

    // ID registers
    uint64_t midr_el1 = 0;
    uint64_t mpidr_el1 = 0;
    uint64_t id_aa64pfr0_el1 = 0;
    uint64_t id_aa64pfr1_el1 = 0;
    uint64_t id_aa64dfr0_el1 = 0;
    uint64_t id_aa64isar0_el1 = 0;
    uint64_t id_aa64isar1_el1 = 0;
    uint64_t id_aa64mmfr0_el1 = 0;
    uint64_t id_aa64mmfr1_el1 = 0;
    uint64_t id_aa64mmfr2_el1 = 0;

    // System control
    uint64_t sctlr_el1 = 0;
    uint64_t cpacr_el1 = 0;

    // Exception syndrome / fault address / vector base, per EL
    uint64_t esr_el1 = 0, esr_el2 = 0, esr_el3 = 0;
    uint64_t far_el1 = 0, far_el2 = 0, far_el3 = 0;
    uint64_t vbar_el1 = 0, vbar_el2 = 0, vbar_el3 = 0;

    // Generic timer
    uint64_t cntfrq_el0 = 0;
    uint64_t cntp_ctl_el0 = 0;
    uint64_t cntp_cval_el0 = 0;
    uint64_t cntv_ctl_el0 = 0;
    uint64_t cntv_cval_el0 = 0;
    uint64_t cntvoff_el2 = 0;

    RegisterFile() { clear(); }

    void clear() {
        for (auto& reg : x) reg = 0;
        for (auto& reg : sp_el) reg = 0;
        pc = 0;
        for (auto& reg : elr) reg = 0;
        for (auto& reg : spsr) reg = 0;
        pstate = 0;
        sysregs.fill(0);
        v.fill(0);
        fpcr = 0;
        fpsr = 0;
        vl = 128;
        dbgdtrrx_el0 = 0;
        dbgdtrtx_el0 = 0;
        pmcr_el0 = 0;
        pmevcntr.fill(0);
        pmevtyper.fill(0);
        current_el = ExceptionLevel::EL1;
        ttbr0_el1 = 0;
        ttbr1_el1 = 0;
        tcr_el1 = 0;
        mair_el1 = 0;
        midr_el1 = mpidr_el1 = 0;
        id_aa64pfr0_el1 = id_aa64pfr1_el1 = id_aa64dfr0_el1 = 0;
        id_aa64isar0_el1 = id_aa64isar1_el1 = 0;
        id_aa64mmfr0_el1 = id_aa64mmfr1_el1 = id_aa64mmfr2_el1 = 0;
        sctlr_el1 = cpacr_el1 = 0;
        esr_el1 = esr_el2 = esr_el3 = 0;
        far_el1 = far_el2 = far_el3 = 0;
        vbar_el1 = vbar_el2 = vbar_el3 = 0;
        cntfrq_el0 = cntp_ctl_el0 = cntp_cval_el0 = 0;
        cntv_ctl_el0 = cntv_cval_el0 = cntvoff_el2 = 0;
    }

    // Get SP for current EL
    uint64_t& get_sp() { return sp_el[static_cast<uint8_t>(current_el)]; }
    const uint64_t& get_sp() const { return sp_el[static_cast<uint8_t>(current_el)]; }

    // Get ELR for current EL
    uint64_t& get_elr() { return elr[static_cast<uint8_t>(current_el)]; }
    const uint64_t& get_elr() const { return elr[static_cast<uint8_t>(current_el)]; }

    // Get SPSR for current EL
    uint64_t& get_spsr() { return spsr[static_cast<uint8_t>(current_el)]; }
    const uint64_t& get_spsr() const { return spsr[static_cast<uint8_t>(current_el)]; }

    // Per-EL syndrome / fault-address / vector-base registers (EL0 maps to EL1)
    uint64_t& esr_for(ExceptionLevel el) {
        return el == ExceptionLevel::EL3 ? esr_el3 : el == ExceptionLevel::EL2 ? esr_el2 : esr_el1;
    }
    uint64_t& far_for(ExceptionLevel el) {
        return el == ExceptionLevel::EL3 ? far_el3 : el == ExceptionLevel::EL2 ? far_el2 : far_el1;
    }
    uint64_t vbar_for(ExceptionLevel el) const {
        return el == ExceptionLevel::EL3 ? vbar_el3 : el == ExceptionLevel::EL2 ? vbar_el2 : vbar_el1;
    }
};

static_assert(std::is_trivially_copyable_v<RegisterFile>,
              "RegisterFile is snapshotted with memcpy; keep it trivially copyable");

} // namespace rtos_sim::arch::aarch64
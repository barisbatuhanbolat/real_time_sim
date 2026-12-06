#pragma once

#include "arch/aarch64/registers.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include <array>
#include <cstdint>
#include <functional>

namespace rtos_sim::arch::aarch64 {

// Exception vector table layout
struct VectorTable {
    // Synchronous exceptions
    uint64_t sync_current_sp_el0 = 0;
    uint64_t irq_current_sp_el0 = 0;
    uint64_t fiq_current_sp_el0 = 0;
    uint64_t serror_current_sp_el0 = 0;

    uint64_t sync_current_sp_elx = 0;
    uint64_t irq_current_sp_elx = 0;
    uint64_t fiq_current_sp_elx = 0;
    uint64_t serror_current_sp_elx = 0;

    uint64_t sync_lower_el_64 = 0;
    uint64_t irq_lower_el_64 = 0;
    uint64_t fiq_lower_el_64 = 0;
    uint64_t serror_lower_el_64 = 0;

    uint64_t sync_lower_el_32 = 0;
    uint64_t irq_lower_el_32 = 0;
    uint64_t fiq_lower_el_32 = 0;
    uint64_t serror_lower_el_32 = 0;
};

// Exception handler
class ExceptionHandler {
public:
    explicit ExceptionHandler(CPUContextAArch64* ctx);
    ~ExceptionHandler() = default;

    // Take an exception
    void take_exception(ExceptionClass ec, uint64_t syndrome = 0, uint64_t address = 0);

    // Return from exception (ERET)
    void return_from_exception();

    // Set exception vector base
    void set_vbar(ExceptionLevel el, uint64_t vbar);

    // Get exception vector base
    uint64_t get_vbar(ExceptionLevel el) const;

    // Install custom handler
    using HandlerFn = std::function<void(CPUContextAArch64*, uint64_t, uint64_t)>;
    void install_handler(ExceptionClass ec, HandlerFn handler);

    // Default handlers
    static void handle_reset(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_undef_instr(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_svc(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_hvc(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_smc(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_instr_abort(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_data_abort(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_sp_align(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_fp_exception(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_serror(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_breakpoint(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_step(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);
    static void handle_pointer_auth(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address);

    // Interrupt handling
    void signal_irq(uint32_t irq_num);
    void signal_fiq(uint32_t fiq_num);
    void handle_irq();
    void handle_fiq();

    // GIC interface
    void set_gic_interface(class GICInterface* gic);

private:
    CPUContextAArch64* ctx_;
    RegisterFile& regs_;

    // Exception vector bases per EL
    uint64_t vbar_el1_ = 0;
    uint64_t vbar_el2_ = 0;
    uint64_t vbar_el3_ = 0;

    // Custom handlers
    std::array<HandlerFn, 64> handlers_;

    // GIC interface for interrupt handling
    class GICInterface* gic_ = nullptr;

    // Exception exit
    void exit_exception();

    // Compute SPSR for target exception level
    uint64_t compute_spsr(ExceptionLevel target_el) const;

    // Restore PSTATE from SPSR
    void restore_pstate(uint64_t spsr);

    // Determine target exception level
    ExceptionLevel determine_target_el(ExceptionClass ec) const;

    // Get vector offset for a synchronous exception (ec) or an asynchronous one (kind)
    enum class VectorKind : uint8_t { SYNC = 0, IRQ = 1, FIQ = 2, SERROR = 3 };
    uint32_t get_vector_offset(VectorKind kind, bool from_lower_el, bool is_aarch32, bool sp_elx) const;
    void enter_exception(ExceptionLevel target_el, VectorKind kind, uint64_t esr, uint64_t address);

    // Read vector table entry
    uint64_t read_vector_entry(uint64_t vbar, uint32_t offset) const;
};

// Exception syndrome construction
namespace Syndrome {
    // Data Abort ISS encoding
    constexpr uint32_t DA_ISS_ISV_SHIFT = 24;
    constexpr uint32_t DA_ISS_SAS_SHIFT = 22;
    constexpr uint32_t DA_ISS_SSE_SHIFT = 21;
    constexpr uint32_t DA_ISS_SRT_SHIFT = 16;
    constexpr uint32_t DA_ISS_SF_SHIFT  = 15;
    constexpr uint32_t DA_ISS_AR_SHIFT  = 14;
    constexpr uint32_t DA_ISS_VNCR_SHIFT = 13;
    constexpr uint32_t DA_ISS_FNV_SHIFT = 12;
    constexpr uint32_t DA_ISS_EA_SHIFT  = 10;
    constexpr uint32_t DA_ISS_CM_SHIFT  = 8;
    constexpr uint32_t DA_ISS_WNR_SHIFT = 6;
    constexpr uint32_t DA_ISS_DFSC_SHIFT = 0;

    inline uint32_t encode_data_abort(bool isv, uint8_t sas, bool sse, uint8_t srt, bool sf,
                                       bool ar, bool vncr, bool fnv, bool ea, bool cm, bool wnr, uint8_t dfsc) {
        return (isv << DA_ISS_ISV_SHIFT) | (sas << DA_ISS_SAS_SHIFT) | (sse << DA_ISS_SSE_SHIFT) |
               (srt << DA_ISS_SRT_SHIFT) | (sf << DA_ISS_SF_SHIFT) | (ar << DA_ISS_AR_SHIFT) |
               (vncr << DA_ISS_VNCR_SHIFT) | (fnv << DA_ISS_FNV_SHIFT) | (ea << DA_ISS_EA_SHIFT) |
               (cm << DA_ISS_CM_SHIFT) | (wnr << DA_ISS_WNR_SHIFT) | dfsc;
    }

    // Instruction Abort ISS encoding
    constexpr uint32_t IA_ISS_ISV_SHIFT = 24;
    constexpr uint32_t IA_ISS_SAS_SHIFT = 22;
    constexpr uint32_t IA_ISS_SSE_SHIFT = 21;
    constexpr uint32_t IA_ISS_SRT_SHIFT = 16;
    constexpr uint32_t IA_ISS_SF_SHIFT  = 15;
    constexpr uint32_t IA_ISS_FNV_SHIFT = 12;
    constexpr uint32_t IA_ISS_EA_SHIFT  = 10;
    constexpr uint32_t IA_ISS_IFSC_SHIFT = 0;

    inline uint32_t encode_instr_abort(bool isv, uint8_t sas, bool sse, uint8_t srt, bool sf,
                                        bool fnv, bool ea, uint8_t ifsc) {
        return (isv << IA_ISS_ISV_SHIFT) | (sas << IA_ISS_SAS_SHIFT) | (sse << IA_ISS_SSE_SHIFT) |
               (srt << IA_ISS_SRT_SHIFT) | (sf << IA_ISS_SF_SHIFT) | (fnv << IA_ISS_FNV_SHIFT) |
               (ea << IA_ISS_EA_SHIFT) | ifsc;
    }

    // SVC/HVC/SMC ISS encoding
    constexpr uint32_t SVC_ISS_IMM16_SHIFT = 0;
    inline uint32_t encode_svc(uint16_t imm16) { return imm16; }

    // FP exception ISS encoding
    constexpr uint32_t FP_ISS_FPTYPE_SHIFT = 8;
    constexpr uint32_t FP_ISS_VECITR_SHIFT = 0;
    inline uint32_t encode_fp_exception(uint8_t fptype, uint8_t vecitr) {
        return (fptype << FP_ISS_FPTYPE_SHIFT) | vecitr;
    }

    // Pointer authentication ISS
    constexpr uint32_t PA_ISS_TYPE_SHIFT = 1;
    constexpr uint32_t PA_ISS_KEY_SHIFT  = 0;
    inline uint32_t encode_pointer_auth(uint8_t type, bool key) {
        return (type << PA_ISS_TYPE_SHIFT) | (key << PA_ISS_KEY_SHIFT);
    }
}

// Fault status codes (DFSR/IFSR)
enum class FaultStatus : uint8_t {
    ADDRESS_SIZE_L0     = 0x00,
    ADDRESS_SIZE_L1     = 0x01,
    ADDRESS_SIZE_L2     = 0x02,
    ADDRESS_SIZE_L3     = 0x03,
    TRANSLATION_L0      = 0x04,
    TRANSLATION_L1      = 0x05,
    TRANSLATION_L2      = 0x06,
    TRANSLATION_L3      = 0x07,
    ACCESS_FLAG_L1      = 0x08,
    ACCESS_FLAG_L2      = 0x09,
    ACCESS_FLAG_L3      = 0x0A,
    PERMISSION_L1       = 0x0B,
    PERMISSION_L2       = 0x0C,
    PERMISSION_L3       = 0x0D,
    SYNC_EXTERNAL       = 0x0E, // Synchronous external abort
    SYNC_EXTERNAL_L1    = 0x0F,
    SYNC_EXTERNAL_L2    = 0x10,
    SYNC_EXTERNAL_L3    = 0x11,
    SYNC_PARITY_L1      = 0x12,
    SYNC_PARITY_L2      = 0x13,
    SYNC_PARITY_L3      = 0x14,
    SYNC_ECC_L1         = 0x15,
    SYNC_ECC_L2         = 0x16,
    SYNC_ECC_L3         = 0x17,
    ASYNC_EXTERNAL      = 0x18,
    ASYNC_PARITY        = 0x19,
    ASYNC_ECC           = 0x1A,
    TLB_CONFLICT        = 0x1C,
    UNSUPPORTED_EXC     = 0x1F,
};

// ESR_ELx encoding
inline uint32_t encode_esr(ExceptionClass ec, bool il, uint32_t iss) {
    return (static_cast<uint32_t>(ec) << 26) | (il << 25) | (iss & 0x1FFFFFF);
}

// Exception reason strings
const char* exception_class_to_string(ExceptionClass ec);
const char* fault_status_to_string(FaultStatus fs);

} // namespace rtos_sim::arch::aarch64
#include "arch/aarch64/exception.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/registers.hpp"

namespace rtos_sim::arch::aarch64 {

ExceptionHandler::ExceptionHandler(CPUContextAArch64* ctx) : ctx_(ctx), regs_(ctx->get_regs()) {}

void ExceptionHandler::take_exception(ExceptionClass ec, uint64_t syndrome, uint64_t address) {
    ExceptionLevel target_el = determine_target_el(ec);
    VectorKind kind = (ec == ExceptionClass::SERROR) ? VectorKind::SERROR : VectorKind::SYNC;
    enter_exception(target_el, kind, encode_esr(ec, true, static_cast<uint32_t>(syndrome)), address);
}

void ExceptionHandler::return_from_exception() {
    exit_exception();
}

void ExceptionHandler::set_vbar(ExceptionLevel el, uint64_t vbar) {
    switch (el) {
        case ExceptionLevel::EL1: vbar_el1_ = vbar; break;
        case ExceptionLevel::EL2: vbar_el2_ = vbar; break;
        case ExceptionLevel::EL3: vbar_el3_ = vbar; break;
        default: break;
    }
}

uint64_t ExceptionHandler::get_vbar(ExceptionLevel el) const {
    switch (el) {
        case ExceptionLevel::EL1: return vbar_el1_;
        case ExceptionLevel::EL2: return vbar_el2_;
        case ExceptionLevel::EL3: return vbar_el3_;
        default: return 0;
    }
}

void ExceptionHandler::install_handler(ExceptionClass ec, HandlerFn handler) {
    if (static_cast<uint8_t>(ec) < handlers_.size()) {
        handlers_[static_cast<uint8_t>(ec)] = handler;
    }
}

void ExceptionHandler::handle_reset(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Reset handler - would jump to reset vector
}

void ExceptionHandler::handle_undef_instr(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Undefined instruction handler
}

void ExceptionHandler::handle_svc(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // SVC handler - system call; the immediate is (syndrome & 0xFFFF).
    // Would dispatch to syscall handler
}

void ExceptionHandler::handle_hvc(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // HVC handler - hypervisor call
}

void ExceptionHandler::handle_smc(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // SMC handler - secure monitor call
}

void ExceptionHandler::handle_instr_abort(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Instruction abort handler
}

void ExceptionHandler::handle_data_abort(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Data abort handler
}

void ExceptionHandler::handle_sp_align(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Stack alignment fault handler
}

void ExceptionHandler::handle_fp_exception(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Floating-point exception handler
}

void ExceptionHandler::handle_serror(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // SError handler
}

void ExceptionHandler::handle_breakpoint(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Breakpoint handler
}

void ExceptionHandler::handle_step(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Single-step handler
}

void ExceptionHandler::handle_pointer_auth(CPUContextAArch64* ctx, uint64_t syndrome, uint64_t address) {
    // Pointer authentication handler
}

void ExceptionHandler::signal_irq(uint32_t irq_num) {
    if (gic_) {
        // Would signal GIC
    }
}

void ExceptionHandler::signal_fiq(uint32_t fiq_num) {
    if (gic_) {
        // Would signal GIC
    }
}

void ExceptionHandler::handle_irq() {
    // Asynchronous: no ESR/FAR update. Would read GIC IAR in the handler.
    enter_exception(ExceptionLevel::EL1, VectorKind::IRQ, 0, 0);
}

void ExceptionHandler::handle_fiq() {
    enter_exception(ExceptionLevel::EL1, VectorKind::FIQ, 0, 0);
}

void ExceptionHandler::set_gic_interface(class GICInterface* gic) {
    gic_ = gic;
}

void ExceptionHandler::enter_exception(ExceptionLevel target_el, VectorKind kind, uint64_t esr, uint64_t address) {
    const bool from_lower = (regs_.current_el < target_el);
    const bool sp_elx = (regs_.pstate & 1) != 0;

    // Save current state
    regs_.elr[static_cast<uint8_t>(target_el)] = regs_.pc;
    regs_.spsr[static_cast<uint8_t>(target_el)] = compute_spsr(target_el);

    // Syndrome registers are only written for synchronous exceptions / SError
    if (kind == VectorKind::SYNC || kind == VectorKind::SERROR) {
        regs_.esr_for(target_el) = esr;
        regs_.far_for(target_el) = address;
    }

    // Enter target EL (ELxh) with D, A, I, F masked
    regs_.pstate &= ~PSTATE_MODE_MASK;
    regs_.pstate |= (static_cast<uint64_t>(target_el) << 2) | 1;
    regs_.pstate |= PSTATE_DAIF_MASK;

    regs_.pc = get_vbar(target_el) + get_vector_offset(kind, from_lower, false, sp_elx);
    regs_.current_el = target_el;
}

void ExceptionHandler::exit_exception() {
    // Restore PC and PSTATE
    regs_.pc = regs_.elr[static_cast<uint8_t>(regs_.current_el)];
    restore_pstate(regs_.spsr[static_cast<uint8_t>(regs_.current_el)]);

    // Determine previous EL
    uint64_t prev_mode = regs_.spsr[static_cast<uint8_t>(regs_.current_el)] & PSTATE_MODE_MASK;
    ExceptionLevel prev_el = static_cast<ExceptionLevel>((prev_mode >> 2) & 0x3);
    regs_.current_el = prev_el;
}

uint64_t ExceptionHandler::compute_spsr(ExceptionLevel /*target_el*/) const {
    // SPSR_ELx holds the PSTATE of the interrupted context (including its mode bits)
    return regs_.pstate;
}

void ExceptionHandler::restore_pstate(uint64_t spsr) {
    regs_.pstate = spsr;
}

ExceptionLevel ExceptionHandler::determine_target_el(ExceptionClass ec) const {
    // Simplified: route to EL1 for most exceptions
    switch (ec) {
        case ExceptionClass::SMC:
            return ExceptionLevel::EL3;
        case ExceptionClass::HVC:
            return ExceptionLevel::EL2;
        default:
            return ExceptionLevel::EL1;
    }
}

uint32_t ExceptionHandler::get_vector_offset(VectorKind kind, bool from_lower_el, bool is_aarch32, bool sp_elx) const {
    // ARMv8 vector table: four groups of 0x200 bytes
    //   0x000 current EL with SP_EL0, 0x200 current EL with SP_ELx,
    //   0x400 lower EL (AArch64),     0x600 lower EL (AArch32)
    // and within each group: Sync +0x000, IRQ +0x080, FIQ +0x100, SError +0x180
    uint32_t base = from_lower_el ? (is_aarch32 ? 0x600 : 0x400) : (sp_elx ? 0x200 : 0x000);
    return base + static_cast<uint32_t>(kind) * 0x80;
}

uint64_t ExceptionHandler::read_vector_entry(uint64_t vbar, uint32_t offset) const {
    // Would read from memory at vbar + offset
    return vbar + offset;
}

} // namespace rtos_sim::arch::aarch64

// Syndrome encoding implementations
namespace rtos_sim::arch::aarch64::Syndrome {
    // Already implemented in header
}

const char* rtos_sim::arch::aarch64::exception_class_to_string(ExceptionClass ec) {
    switch (ec) {
        case ExceptionClass::UNKNOWN: return "Unknown";
        case ExceptionClass::WFI_WFE: return "WFI/WFE";
        case ExceptionClass::SVC: return "SVC";
        case ExceptionClass::HVC: return "HVC";
        case ExceptionClass::SMC: return "SMC";
        case ExceptionClass::INSTR_ABORT_LOW: return "Instr Abort (lower EL)";
        case ExceptionClass::INSTR_ABORT_SAME: return "Instr Abort (same EL)";
        case ExceptionClass::DATA_ABORT_LOW: return "Data Abort (lower EL)";
        case ExceptionClass::DATA_ABORT_SAME: return "Data Abort (same EL)";
        case ExceptionClass::SERROR: return "SError";
        case ExceptionClass::BRK: return "BRK";
        default: return "Unknown";
    }
}

const char* rtos_sim::arch::aarch64::fault_status_to_string(FaultStatus fs) {
    switch (fs) {
        case FaultStatus::TRANSLATION_L0: return "Translation fault L0";
        case FaultStatus::TRANSLATION_L1: return "Translation fault L1";
        case FaultStatus::TRANSLATION_L2: return "Translation fault L2";
        case FaultStatus::TRANSLATION_L3: return "Translation fault L3";
        case FaultStatus::PERMISSION_L1: return "Permission fault L1";
        case FaultStatus::PERMISSION_L2: return "Permission fault L2";
        case FaultStatus::PERMISSION_L3: return "Permission fault L3";
        case FaultStatus::SYNC_EXTERNAL: return "Synchronous external abort";
        default: return "Unknown fault";
    }
}
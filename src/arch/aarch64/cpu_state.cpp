#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/registers.hpp"
#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace rtos_sim::arch::aarch64 {

CPUContextAArch64::CPUContextAArch64(uint32_t core_id) : core_id_(core_id) {
    // Initialize register file
    regs_.clear();

    // Set initial PSTATE (EL1, interrupts masked)
    regs_.pstate = 0;
    regs_.pstate |= (1 << static_cast<uint8_t>(PSTATEBit::DA)); // Debug masked
    regs_.pstate |= (1 << static_cast<uint8_t>(PSTATEBit::A));  // SError masked
    regs_.pstate |= (1 << static_cast<uint8_t>(PSTATEBit::I));  // IRQ masked
    regs_.pstate |= (1 << static_cast<uint8_t>(PSTATEBit::F));  // FIQ masked
    regs_.pstate |= (1 << static_cast<uint8_t>(PSTATEBit::M0)); // EL1h (M[3:0] = 0b0101)
    regs_.pstate |= (0 << static_cast<uint8_t>(PSTATEBit::M1));
    regs_.pstate |= (1 << static_cast<uint8_t>(PSTATEBit::M2));
    regs_.pstate |= (0 << static_cast<uint8_t>(PSTATEBit::M3));
    regs_.pstate |= (0 << static_cast<uint8_t>(PSTATEBit::M4)); // AArch64

    regs_.current_el = ExceptionLevel::EL1;

    // Initialize system registers with reasonable defaults
    regs_.midr_el1 = 0x410FD083; // Cortex-A72 r0p3
    regs_.mpidr_el1 = 0x80000000; // RES1 bit 31, Aff0 is OR-ed in from core_id_
    regs_.id_aa64pfr0_el1 = 0x00001131; // FP, AdvSIMD, GIC, EL3, EL2
    regs_.id_aa64pfr1_el1 = 0x00000011; // MTE, SVE, SME
    regs_.id_aa64dfr0_el1 = 0x03010066; // Debug v8.2, PMUv3, trace
    regs_.id_aa64isar0_el1 = 0x02101150; // AES, SHA1, SHA2, CRC32, Atomics
    regs_.id_aa64isar1_el1 = 0x00012020; // RDM, SB, FLAGM, FRINTTS
    regs_.id_aa64mmfr0_el1 = 0x11244204; // 48-bit PA, 48-bit VA, 4KB/16KB/64KB pages
    regs_.id_aa64mmfr1_el1 = 0x00000012; // HACTLR, PAN, LOR, VH, VMID16
    regs_.id_aa64mmfr2_el1 = 0x00000010; // IESB, LPA2, TTL, FWB
    regs_.cntfrq_el0 = 100000000; // 100 MHz
    regs_.sctlr_el1 = 0x30C50838; // Reset value: RES1 bits set, MMU and caches off
    regs_.cpacr_el1 = 0x300000; // FP/SIMD enabled at EL0/EL1
}

uint64_t CPUContextAArch64::read_gpr(uint32_t index) const {
    if (index >= 31) return 0;
    return regs_.x[index];
}

void CPUContextAArch64::write_gpr(uint32_t index, uint64_t value) {
    if (index >= 31) return;
    regs_.x[index] = value;
}

core::PrivilegeLevel CPUContextAArch64::get_privilege_level() const {
    switch (regs_.current_el) {
        case ExceptionLevel::EL0: return core::PrivilegeLevel::USER;
        case ExceptionLevel::EL1: return core::PrivilegeLevel::SUPERVISOR;
        case ExceptionLevel::EL2: return core::PrivilegeLevel::HYPERVISOR;
        case ExceptionLevel::EL3: return core::PrivilegeLevel::SECURE;
    }
    return core::PrivilegeLevel::USER;
}

void CPUContextAArch64::set_privilege_level(core::PrivilegeLevel level) {
    ExceptionLevel el = ExceptionLevel::EL1;
    switch (level) {
        case core::PrivilegeLevel::USER: el = ExceptionLevel::EL0; break;
        case core::PrivilegeLevel::SUPERVISOR: el = ExceptionLevel::EL1; break;
        case core::PrivilegeLevel::HYPERVISOR: el = ExceptionLevel::EL2; break;
        case core::PrivilegeLevel::SECURE: el = ExceptionLevel::EL3; break;
    }
    set_current_el(el);
}

uint64_t CPUContextAArch64::read_sysreg(uint32_t reg_id) const {
    // Map sysreg index to actual register
    switch (static_cast<SysReg>(reg_id)) {
        case SysReg::MIDR_EL1: return regs_.midr_el1;
        case SysReg::MPIDR_EL1: return regs_.mpidr_el1 | (core_id_ & 0xFF);
        case SysReg::ID_AA64PFR0_EL1: return regs_.id_aa64pfr0_el1;
        case SysReg::ID_AA64PFR1_EL1: return regs_.id_aa64pfr1_el1;
        case SysReg::ID_AA64DFR0_EL1: return regs_.id_aa64dfr0_el1;
        case SysReg::ID_AA64ISAR0_EL1: return regs_.id_aa64isar0_el1;
        case SysReg::ID_AA64ISAR1_EL1: return regs_.id_aa64isar1_el1;
        case SysReg::ID_AA64MMFR0_EL1: return regs_.id_aa64mmfr0_el1;
        case SysReg::ID_AA64MMFR1_EL1: return regs_.id_aa64mmfr1_el1;
        case SysReg::ID_AA64MMFR2_EL1: return regs_.id_aa64mmfr2_el1;
        case SysReg::CNTFRQ_EL0: return regs_.cntfrq_el0;
        case SysReg::CNTPCT_EL0: return read_cntpct();
        case SysReg::CNTVCT_EL0: return read_cntvct();
        case SysReg::SCTLR_EL1: return regs_.sctlr_el1;
        case SysReg::CPACR_EL1: return regs_.cpacr_el1;
        case SysReg::TTBR0_EL1: return regs_.ttbr0_el1;
        case SysReg::TTBR1_EL1: return regs_.ttbr1_el1;
        case SysReg::TCR_EL1: return regs_.tcr_el1;
        case SysReg::MAIR_EL1: return regs_.mair_el1;
        case SysReg::ESR_EL1: return regs_.esr_el1;
        case SysReg::ESR_EL2: return regs_.esr_el2;
        case SysReg::ESR_EL3: return regs_.esr_el3;
        case SysReg::FAR_EL1: return regs_.far_el1;
        case SysReg::FAR_EL2: return regs_.far_el2;
        case SysReg::FAR_EL3: return regs_.far_el3;
        case SysReg::ELR_EL1: return regs_.elr[1];
        case SysReg::ELR_EL2: return regs_.elr[2];
        case SysReg::ELR_EL3: return regs_.elr[3];
        case SysReg::SPSR_EL1: return regs_.spsr[1];
        case SysReg::SPSR_EL2: return regs_.spsr[2];
        case SysReg::SPSR_EL3: return regs_.spsr[3];
        case SysReg::VBAR_EL1: return regs_.vbar_el1;
        case SysReg::VBAR_EL2: return regs_.vbar_el2;
        case SysReg::VBAR_EL3: return regs_.vbar_el3;
        case SysReg::CNTP_CTL_EL0: return regs_.cntp_ctl_el0;
        case SysReg::CNTP_CVAL_EL0: return regs_.cntp_cval_el0;
        case SysReg::CNTV_CTL_EL0: return regs_.cntv_ctl_el0;
        case SysReg::CNTV_CVAL_EL0: return regs_.cntv_cval_el0;
        case SysReg::CNTVOFF_EL2: return regs_.cntvoff_el2;
        default:
            if (reg_id < regs_.sysregs.size()) {
                return regs_.sysregs[reg_id];
            }
            return 0;
    }
}

void CPUContextAArch64::write_sysreg(uint32_t reg_id, uint64_t value) {
    switch (static_cast<SysReg>(reg_id)) {
        case SysReg::MPIDR_EL1: regs_.mpidr_el1 = value & ~0xFFULL; break; // Aff0 comes from core_id_
        case SysReg::SCTLR_EL1: regs_.sctlr_el1 = value; break;
        case SysReg::CPACR_EL1: regs_.cpacr_el1 = value; break;
        case SysReg::TTBR0_EL1: regs_.ttbr0_el1 = value; break;
        case SysReg::TTBR1_EL1: regs_.ttbr1_el1 = value; break;
        case SysReg::TCR_EL1: regs_.tcr_el1 = value; break;
        case SysReg::MAIR_EL1: regs_.mair_el1 = value; break;
        case SysReg::ESR_EL1: regs_.esr_el1 = value; break;
        case SysReg::ESR_EL2: regs_.esr_el2 = value; break;
        case SysReg::ESR_EL3: regs_.esr_el3 = value; break;
        case SysReg::FAR_EL1: regs_.far_el1 = value; break;
        case SysReg::FAR_EL2: regs_.far_el2 = value; break;
        case SysReg::FAR_EL3: regs_.far_el3 = value; break;
        case SysReg::ELR_EL1: regs_.elr[1] = value; break;
        case SysReg::ELR_EL2: regs_.elr[2] = value; break;
        case SysReg::ELR_EL3: regs_.elr[3] = value; break;
        case SysReg::SPSR_EL1: regs_.spsr[1] = value; break;
        case SysReg::SPSR_EL2: regs_.spsr[2] = value; break;
        case SysReg::SPSR_EL3: regs_.spsr[3] = value; break;
        case SysReg::VBAR_EL1: regs_.vbar_el1 = value; break;
        case SysReg::VBAR_EL2: regs_.vbar_el2 = value; break;
        case SysReg::VBAR_EL3: regs_.vbar_el3 = value; break;
        case SysReg::CNTFRQ_EL0: regs_.cntfrq_el0 = value; break;
        case SysReg::CNTP_CTL_EL0: regs_.cntp_ctl_el0 = value; break;
        case SysReg::CNTP_CVAL_EL0: regs_.cntp_cval_el0 = value; break;
        case SysReg::CNTV_CTL_EL0: regs_.cntv_ctl_el0 = value; break;
        case SysReg::CNTV_CVAL_EL0: regs_.cntv_cval_el0 = value; break;
        case SysReg::CNTVOFF_EL2: regs_.cntvoff_el2 = value; break;
        default:
            if (reg_id < regs_.sysregs.size()) {
                regs_.sysregs[reg_id] = value;
            }
            break;
    }
}

void CPUContextAArch64::read_fpr(uint32_t index, void* dest, size_t size) const {
    if (index >= FPR_COUNT) return;
    if (size > 16) size = 16;
    std::memcpy(dest, &regs_.v[index * 2], size);
}

void CPUContextAArch64::write_fpr(uint32_t index, const void* src, size_t size) {
    if (index >= FPR_COUNT) return;
    if (size > 16) size = 16;
    std::memcpy(&regs_.v[index * 2], src, size);
}

// ARMv8 vector table: 4 groups of 0x200 bytes, each holding Sync/IRQ/FIQ/SError slots of 0x80.
uint32_t CPUContextAArch64::vector_offset(core::ExceptionClass ec, bool from_lower_el, bool sp_elx) {
    uint32_t base = from_lower_el ? 0x400   // Lower EL using AArch64
                  : sp_elx        ? 0x200   // Current EL with SP_ELx
                                  : 0x000;  // Current EL with SP_EL0
    switch (ec) {
        case core::ExceptionClass::IRQ:    return base + 0x080;
        case core::ExceptionClass::FIQ:    return base + 0x100;
        case core::ExceptionClass::SERROR: return base + 0x180;
        default:                           return base;           // Synchronous
    }
}

ExceptionClass CPUContextAArch64::to_esr_class(core::ExceptionClass ec, bool from_lower_el) {
    switch (ec) {
        case core::ExceptionClass::SYSCALL:
        case core::ExceptionClass::SVC:          return ExceptionClass::SVC;
        case core::ExceptionClass::HVC:          return ExceptionClass::HVC;
        case core::ExceptionClass::SMC:          return ExceptionClass::SMC64;
        case core::ExceptionClass::DATA_ABORT:
            return from_lower_el ? ExceptionClass::DATA_ABORT_LOW : ExceptionClass::DATA_ABORT_SAME;
        case core::ExceptionClass::INSTR_ABORT:
            return from_lower_el ? ExceptionClass::INSTR_ABORT_LOW : ExceptionClass::INSTR_ABORT_SAME;
        case core::ExceptionClass::ALIGNMENT:    return ExceptionClass::PC_ALIGN;
        case core::ExceptionClass::DEBUG:
        case core::ExceptionClass::VECTOR_CATCH: return ExceptionClass::BRK;
        case core::ExceptionClass::FP_EXCEPTION: return ExceptionClass::FP_EXC;
        case core::ExceptionClass::SERROR:       return ExceptionClass::SERROR;
        default:                                 return ExceptionClass::UNKNOWN;
    }
}

void CPUContextAArch64::take_exception(core::ExceptionClass ec, uint64_t syndrome, uint64_t address) {
    in_exception_ = true;

    // Exceptions are never taken to EL0; otherwise stay at the current EL.
    const ExceptionLevel from_el = regs_.current_el;
    const ExceptionLevel target_el = (from_el == ExceptionLevel::EL0) ? ExceptionLevel::EL1 : from_el;
    const bool from_lower = from_el < target_el;
    const bool sp_elx = (regs_.pstate & 1) != 0; // PSTATE.SP (M[0])
    const uint8_t t = static_cast<uint8_t>(target_el);

    // Save return state
    regs_.elr[t] = regs_.pc;
    regs_.spsr[t] = regs_.pstate;

    // Syndrome registers are only written for synchronous exceptions
    const bool is_async = ec == core::ExceptionClass::IRQ || ec == core::ExceptionClass::FIQ ||
                          ec == core::ExceptionClass::SERROR;
    if (!is_async) {
        regs_.esr_for(target_el) = (static_cast<uint64_t>(to_esr_class(ec, from_lower)) << ESR_EC_SHIFT) |
                                   (1ULL << ESR_IL_SHIFT) | (syndrome & ESR_ISS_MASK);
        regs_.far_for(target_el) = address;
    }

    // Enter target EL in ELxh mode with D, A, I, F masked
    regs_.pstate &= ~PSTATE_MODE_MASK;
    regs_.pstate |= (static_cast<uint64_t>(t) << 2) | 1;
    regs_.pstate |= PSTATE_DAIF_MASK;
    regs_.current_el = target_el;

    regs_.pc = regs_.vbar_for(target_el) + vector_offset(ec, from_lower, sp_elx);
}

void CPUContextAArch64::return_from_exception() {
    in_exception_ = false;

    // Restore PC and PSTATE (which also selects the EL) from ELR/SPSR of the current EL
    const uint8_t cur = static_cast<uint8_t>(regs_.current_el);
    regs_.pc = regs_.elr[cur];
    restore_pstate(regs_.spsr[cur]);
}

void CPUContextAArch64::restore_pstate(uint64_t spsr) {
    regs_.pstate = spsr;
    regs_.current_el = static_cast<ExceptionLevel>((spsr >> 2) & 0x3);
}

bool CPUContextAArch64::interrupts_enabled() const {
    return !(regs_.pstate & (1 << static_cast<uint8_t>(PSTATEBit::I)));
}

void CPUContextAArch64::set_interrupts_enabled(bool enabled) {
    if (enabled) {
        regs_.pstate &= ~(1 << static_cast<uint8_t>(PSTATEBit::I));
    } else {
        regs_.pstate |= (1 << static_cast<uint8_t>(PSTATEBit::I));
    }
}

void CPUContextAArch64::signal_irq(uint32_t irq_num) {
    pending_irqs_ |= (1ULL << (irq_num % 64));
}

void CPUContextAArch64::signal_fiq(uint32_t fiq_num) {
    pending_fiqs_ |= (1ULL << (fiq_num % 64));
}

void CPUContextAArch64::clear_irq(uint32_t irq_num) {
    pending_irqs_ &= ~(1ULL << (irq_num % 64));
}

void CPUContextAArch64::clear_fiq(uint32_t fiq_num) {
    pending_fiqs_ &= ~(1ULL << (fiq_num % 64));
}

void CPUContextAArch64::set_breakpoint(uint64_t address, bool enabled) {
    for (auto& bp : breakpoints_) {
        if (bp.address == address) {
            bp.enabled = enabled;
            return;
        }
    }
    if (enabled) {
        breakpoints_.push_back({address, true});
    }
}

void CPUContextAArch64::set_watchpoint(uint64_t address, uint8_t size, bool read, bool write) {
    for (auto& wp : watchpoints_) {
        if (wp.address == address) {
            wp.size = size;
            wp.read = read;
            wp.write = write;
            wp.enabled = true;
            return;
        }
    }
    watchpoints_.push_back({address, size, read, write, true});
}

void CPUContextAArch64::clear_breakpoint(uint64_t address) {
    breakpoints_.erase(
        std::remove_if(breakpoints_.begin(), breakpoints_.end(),
                       [address](const Breakpoint& bp) { return bp.address == address; }),
        breakpoints_.end());
}

void CPUContextAArch64::clear_watchpoint(uint64_t address) {
    watchpoints_.erase(
        std::remove_if(watchpoints_.begin(), watchpoints_.end(),
                       [address](const Watchpoint& wp) { return wp.address == address; }),
        watchpoints_.end());
}

std::vector<uint8_t> CPUContextAArch64::save_context() const {
    std::vector<uint8_t> data;
    data.resize(sizeof(RegisterFile));
    std::memcpy(data.data(), &regs_, sizeof(RegisterFile));
    return data;
}

void CPUContextAArch64::restore_context(const std::vector<uint8_t>& data) {
    if (data.size() != sizeof(RegisterFile)) return;
    std::memcpy(&regs_, data.data(), sizeof(RegisterFile));
}

size_t CPUContextAArch64::get_context_size() const {
    return sizeof(RegisterFile);
}

uint64_t CPUContextAArch64::read_raw_reg(uint32_t reg_id) const {
    if (reg_id < 31) return regs_.x[reg_id];
    if (reg_id == 31) return regs_.get_sp();
    if (reg_id < regs_.sysregs.size()) return regs_.sysregs[reg_id];
    return 0;
}

void CPUContextAArch64::write_raw_reg(uint32_t reg_id, uint64_t value) {
    if (reg_id < 31) regs_.x[reg_id] = value;
    else if (reg_id == 31) regs_.get_sp() = value;
    else if (reg_id < regs_.sysregs.size()) regs_.sysregs[reg_id] = value;
}

void CPUContextAArch64::set_current_el(ExceptionLevel el) {
    regs_.current_el = el;

    // Update PSTATE M[4:2] bits
    regs_.pstate &= ~PSTATE_EL_MASK;
    regs_.pstate |= (static_cast<uint64_t>(el) << 2) & PSTATE_EL_MASK;

    // Update stack pointer
    regs_.get_sp() = regs_.sp_el[static_cast<uint8_t>(el)];
}

uint64_t CPUContextAArch64::read_sysreg_encoded(uint8_t op0, uint8_t op1, uint8_t crn, uint8_t crm, uint8_t op2) const {
    uint32_t encoded = (op0 << 19) | (op1 << 16) | (crn << 12) | (crm << 8) | (op2 << 5);
    // Map to sysreg index
    return read_sysreg(encoded);
}

void CPUContextAArch64::write_sysreg_encoded(uint8_t op0, uint8_t op1, uint8_t crn, uint8_t crm, uint8_t op2, uint64_t value) {
    uint32_t encoded = (op0 << 19) | (op1 << 16) | (crn << 12) | (crm << 8) | (op2 << 5);
    write_sysreg(encoded, value);
}

bool CPUContextAArch64::get_pstate_bit(PSTATEBit bit) const {
    return (regs_.pstate >> static_cast<uint8_t>(bit)) & 1;
}

void CPUContextAArch64::set_pstate_bit(PSTATEBit bit, bool value) {
    if (value) {
        regs_.pstate |= (1ULL << static_cast<uint8_t>(bit));
    } else {
        regs_.pstate &= ~(1ULL << static_cast<uint8_t>(bit));
    }
}

uint64_t CPUContextAArch64::get_nzcv() const {
    return (regs_.pstate & PSTATE_NZCV_MASK) >> 28;
}

void CPUContextAArch64::set_nzcv(uint64_t nzcv) {
    regs_.pstate &= ~PSTATE_NZCV_MASK;
    regs_.pstate |= (nzcv & 0xF) << 28;
}

uint64_t CPUContextAArch64::get_daif() const {
    return (regs_.pstate & PSTATE_DAIF_MASK) >> 6;
}

void CPUContextAArch64::set_daif(uint64_t daif) {
    regs_.pstate &= ~PSTATE_DAIF_MASK;
    regs_.pstate |= (daif & 0xF) << 6;
}

bool CPUContextAArch64::test_condition(uint32_t cond) const {
    uint64_t nzcv = get_nzcv();
    bool N = (nzcv >> 3) & 1;
    bool Z = (nzcv >> 2) & 1;
    bool C = (nzcv >> 1) & 1;
    bool V = nzcv & 1;

    switch (cond) {
        case 0x0: return true;  // AL
        case 0x1: return Z;     // EQ
        case 0x2: return !Z;    // NE
        case 0x3: return C;     // CS/HS
        case 0x4: return !C;    // CC/LO
        case 0x5: return N;     // MI
        case 0x6: return !N;    // PL
        case 0x7: return V;     // VS
        case 0x8: return !V;    // VC
        case 0x9: return C && !Z; // HI
        case 0xA: return !C || Z; // LS
        case 0xB: return N == V;  // GE
        case 0xC: return N != V;  // LT
        case 0xD: return !Z && (N == V); // GT
        case 0xE: return Z || (N != V);  // LE
        default: return false;
    }
}

uint64_t CPUContextAArch64::get_vbar() const {
    switch (regs_.current_el) {
        case ExceptionLevel::EL1: return regs_.vbar_el1;
        case ExceptionLevel::EL2: return regs_.vbar_el2;
        case ExceptionLevel::EL3: return regs_.vbar_el3;
        default: return 0;
    }
}

void CPUContextAArch64::set_vbar(uint64_t vbar) {
    switch (regs_.current_el) {
        case ExceptionLevel::EL1: regs_.vbar_el1 = vbar; break;
        case ExceptionLevel::EL2: regs_.vbar_el2 = vbar; break;
        case ExceptionLevel::EL3: regs_.vbar_el3 = vbar; break;
        default: break; // No VBAR at EL0
    }
}

namespace {
// a * num / den without overflowing 64 bits for realistic clock ratios
uint64_t scale(uint64_t a, uint64_t num, uint64_t den) {
    return (a / den) * num + ((a % den) * num) / den;
}
} // namespace

uint64_t CPUContextAArch64::read_cntpct() const {
    // The physical counter ticks at CNTFRQ while cycle_count_ ticks at the core clock
    return scale(cycle_count_, regs_.cntfrq_el0 ? regs_.cntfrq_el0 : cpu_freq_hz_, cpu_freq_hz_);
}

uint64_t CPUContextAArch64::cycle_for_counter(uint64_t count) const {
    uint64_t f = regs_.cntfrq_el0 ? regs_.cntfrq_el0 : cpu_freq_hz_;
    // Round up so that read_cntpct() >= count at the returned cycle
    uint64_t c = scale(count, cpu_freq_hz_, f);
    while (scale(c, f, cpu_freq_hz_) < count) ++c;
    return c;
}

uint64_t CPUContextAArch64::read_cntvct() const {
    // Virtual counter = physical counter - CNTVOFF_EL2
    return read_cntpct() - regs_.cntvoff_el2;
}

uint64_t CPUContextAArch64::read_cntfrq() const {
    return regs_.cntfrq_el0;
}

void CPUContextAArch64::tlb_invalidate_all() {
    // Would invalidate TLB in MMU
}

void CPUContextAArch64::tlb_invalidate_va(uint64_t va) {
    // Would invalidate specific VA in TLB
}

void CPUContextAArch64::icache_invalidate_all() {
    // Would invalidate I-cache
}

void CPUContextAArch64::dcache_clean_invalidate(uint64_t va, size_t size) {
    // Would clean/invalidate D-cache range
}

} // namespace rtos_sim::arch::aarch64
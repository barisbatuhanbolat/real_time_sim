#pragma once
// AArch64 core: architectural state, decoded instructions, TLB and the inline
// fast paths of memory access. EL0 and EL1 (AArch64 only); EL2 / EL3 are not
// implemented (PSCI is provided by the board, as QEMU does).

#include "arch/aarch64/a64_machine.hpp"

#include <cstdint>
#include <cstring>

#define A64_LIKELY(x) __builtin_expect(!!(x), 1)
#define A64_UNLIKELY(x) __builtin_expect(!!(x), 0)

namespace rtos_sim::a64 {

// Register file slots: 0-30 X0-X30, SP = live stack pointer, ZR reads as zero, ZW swallows writes
constexpr uint8_t SP = 31, ZR = 32, ZW = 33;

struct Insn;
// Executes one instruction. true: go on with the next one (pc += 4);
// false: pc was set (branch, exception) or c.stop asks the loop to re-check state.
using Handler = bool (*)(Cpu&, const Insn&);

struct Insn {
    Handler fn;
    uint64_t imm;
    uint64_t imm2;
    uint8_t rd, rn, rm, ra;
    uint8_t a, b, c, d;
};
static_assert(sizeof(Insn) == 32, "Insn layout");

// Decoded instructions of one 4 KiB page of RAM (lazily: undecoded slots run decode_stub)
struct CodePage {
    Insn insn[1024];
    const uint32_t* words = nullptr;   // the page in host memory
};

// ---------------------------------------------------------------------------
// TLB: direct mapped, per access regime ([0] EL0 permissions, [1] EL1)

constexpr uint32_t TLB_BITS = 10, TLB_SIZE = 1u << TLB_BITS;
constexpr uint64_t PAGE_MASK = ~0xFFFull;
constexpr uint64_t TLB_INVALID = 1;   // never equals an aligned page address
enum : uint8_t { P_R = 1, P_W = 2, P_X = 4 };

struct TlbEntry {
    uint64_t tag_r = TLB_INVALID, tag_w = TLB_INVALID, tag_x = TLB_INVALID;   // fast paths (RAM only)
    uint64_t tag = TLB_INVALID;   // translation cached (any memory), permissions in perms
    uintptr_t addend = 0;         // host address = addend + va (RAM)
    uint64_t pa_page = 0;
    uint8_t perms = 0;
    bool ram = false;
};

enum class Access : uint8_t { Read, Write, Exec };

// Synchronous exception raised in the middle of an instruction (thrown)
struct Fault {
    uint32_t ec;
    uint32_t iss;
    uint64_t far;
    bool far_valid;
};

// exception classes (ESR_ELx.EC)
constexpr uint32_t EC_UNKNOWN = 0x00, EC_FP = 0x07, EC_SVC = 0x15, EC_HVC = 0x16, EC_SMC = 0x17, EC_SYSREG = 0x18,
                   EC_IABT_LOW = 0x20, EC_IABT = 0x21, EC_PC_ALIGN = 0x22, EC_DABT_LOW = 0x24, EC_DABT = 0x25,
                   EC_SP_ALIGN = 0x26, EC_BRK = 0x3C;
// fault status codes (DFSC / IFSC), level added for the first three
constexpr uint32_t FSC_TRANSLATION = 0x04, FSC_ACCESS = 0x08, FSC_PERMISSION = 0x0C, FSC_ALIGNMENT = 0x21,
                   FSC_EXTERNAL = 0x10;

// PSTATE.DAIF
constexpr uint32_t DAIF_F = 1u << 6, DAIF_I = 1u << 7, DAIF_A = 1u << 8, DAIF_D = 1u << 9;
constexpr uint32_t NZCV_N = 1u << 31, NZCV_Z = 1u << 30, NZCV_C = 1u << 29, NZCV_V = 1u << 28;

struct Cpu {
    uint64_t x[34] = {};
    uint64_t pc = 0;
    uint32_t nzcv = 0;
    uint32_t daif = DAIF_D | DAIF_A | DAIF_I | DAIF_F;
    uint8_t el = 1;
    uint8_t spsel = 1;
    uint64_t sp_el0 = 0, sp_el1 = 0;   // banked; the selected one lives in x[SP]

    alignas(16) uint64_t v[32][2] = {};
    uint32_t fpcr = 0, fpsr = 0;

    // EL1 system registers
    uint64_t sctlr = 0x30D00800, actlr = 0, cpacr = 0, tcr = 0, ttbr0 = 0, ttbr1 = 0, mair = 0, amair = 0;
    uint64_t vbar = 0, esr = 0, far = 0, elr = 0, spsr = 0, par = 0, afsr0 = 0, afsr1 = 0;
    uint64_t contextidr = 0, tpidr_el1 = 0, tpidr_el0 = 0, tpidrro_el0 = 0, cntkctl = 0, csselr = 0;
    uint64_t mdscr = 0, oslsr = 0xA, osdlr = 0, mdccint = 0;
    uint64_t dbg[4][16] = {};   // DBGBVR, DBGBCR, DBGWVR, DBGWCR (stored only)
    uint64_t pmcr = 0x41033000, pmcnten = 0, pmovs = 0, pmuserenr = 0, pmselr = 0, pmccfiltr = 0, pmintens = 0;
    uint64_t pmccntr_offset = 0;   // PMCCNTR = cycles - offset
    uint64_t pmevtyper[8] = {}, pmevcntr[8] = {};

    // generic timer (EL1 physical and virtual timers; CNTVOFF = 0)
    uint64_t cntp_cval = 0, cntv_cval = 0;
    uint32_t cntp_ctl = 0, cntv_ctl = 0;

    // exclusive monitor (value based, as QEMU: the store succeeds if memory still holds what was loaded)
    uint64_t excl_addr = ~0ull, excl_val = 0, excl_val2 = 0;
    uint8_t excl_size = 0;   // bytes reserved, 0 = open

    // run state
    uint32_t id = 0;
    uint64_t mpidr = 0;
    bool powered = false;
    bool halted = false;     // WFI: until an interrupt is pending
    bool idle = false;       // idle loop: until an interrupt can be taken
    bool event = false;      // WFE event register
    bool stop = false;       // leave the instruction loop and re-check interrupts / translation
    bool fp_enabled = false; // FP / SIMD usable at the current EL (CPACR_EL1.FPEN)
    bool irq_line = false;   // GIC CPU interface output
    uint64_t cycles = 0, slice_end = 0, icount = 0;
    uint64_t spin_pc = 0, spin_hash = 0;
    uint32_t spin_iters = 0;
    bool yielded = false;    // gave up the rest of its slice (spin-wait)
    uint64_t fetch_va = TLB_INVALID;   // page of the cached instruction page
    Insn* fetch_page = nullptr;

    TlbEntry tlb[2][TLB_SIZE];
    TlbEntry* tlb_cur = tlb[1];
    Machine* m = nullptr;

    // PSTATE.EL / SPSel change (banks the stack pointer)
    void set_mode(uint8_t new_el, uint8_t new_spsel) {
        if (el == 0 || spsel == 0) sp_el0 = x[SP];
        else sp_el1 = x[SP];
        el = new_el;
        spsel = new_spsel;
        x[SP] = (el == 0 || spsel == 0) ? sp_el0 : sp_el1;
        update_mode();
    }
    void update_mode() {
        tlb_cur = tlb[el ? 1 : 0];
        const uint32_t fpen = (cpacr >> 20) & 3;
        fp_enabled = fpen == 3 || (fpen == 1 && el == 1);
        fetch_va = TLB_INVALID;
    }
    void flush_tlb() {
        for (auto& t : tlb)
            for (auto& e : t) e = TlbEntry{};
        fetch_va = TLB_INVALID;
    }
    uint64_t pstate() const { return nzcv | daif | (static_cast<uint64_t>(el) << 2) | spsel; }
};

// ---------------------------------------------------------------------------
// Execution support (a64_system.cpp / a64_mmu.cpp)

// Translate for an access (fills the TLB); throws Fault on an abort. idx: 0 = EL0 permissions, 1 = EL1
const TlbEntry& tlb_fill(Cpu& c, uint64_t va, Access acc, int idx);
uint64_t slow_read(Cpu& c, uint64_t va, int size, int idx);
void slow_write(Cpu& c, uint64_t va, int size, uint64_t value, int idx);
// Address translation for AT instructions: PAR_EL1 value
uint64_t translate_for_at(Cpu& c, uint64_t va, bool write, int idx);

// Exceptions
void take_exception(Cpu& c, uint32_t ec, uint32_t iss, uint64_t return_pc, bool far_valid = false, uint64_t far = 0);
void take_irq(Cpu& c);
[[noreturn]] void raise_undefined(Cpu& c);
// Handler tail for an exception raised by the current instruction
bool exception_at(Cpu& c, uint32_t ec, uint32_t iss, uint64_t return_pc);

// System registers (key = op0:op1:CRn:CRm:op2, 16 bits)
uint64_t sysreg_read(Cpu& c, uint32_t key);
void sysreg_write(Cpu& c, uint32_t key, uint64_t v);
constexpr uint32_t sysreg_key(uint32_t op0, uint32_t op1, uint32_t crn, uint32_t crm, uint32_t op2) {
    return op0 << 14 | op1 << 11 | crn << 7 | crm << 3 | op2;
}

// Decoder (a64_decode.cpp / a64_fp.cpp)
bool decode_stub(Cpu& c, const Insn& i);
void decode(Insn& d, uint32_t raw, const uint32_t* page, unsigned index);
bool decode_fp_simd(Insn& d, uint32_t raw);   // false: unallocated
bool decode_simd_ldst(Insn& d, uint32_t raw);   // AdvSIMD LD1 / ST1 (multiple structures)
bool op_undef(Cpu& c, const Insn& i);
bool op_eret(Cpu& c, const Insn& i);
// FP / SIMD access trapped by CPACR_EL1.FPEN
inline bool fp_trap(Cpu& c) { return exception_at(c, EC_FP, 0x1E00000, c.pc); }
inline void set_undef(Insn& d, uint32_t raw) {
    d = Insn{};
    d.fn = op_undef;
    d.imm = raw;
}

extern const uint16_t COND_TABLE[16];
inline bool cond_holds(const Cpu& c, unsigned cond) { return (COND_TABLE[cond] >> (c.nzcv >> 28)) & 1; }

// ---------------------------------------------------------------------------
// Memory access fast paths (current EL permissions)

template <typename T>
inline T mem_rd(Cpu& c, uint64_t va) {
    const TlbEntry& e = c.tlb_cur[(va >> 12) & (TLB_SIZE - 1)];
    if (A64_LIKELY(e.tag_r == (va & (PAGE_MASK | (sizeof(T) - 1))))) {
        T v;
        std::memcpy(&v, reinterpret_cast<const void*>(e.addend + va), sizeof(T));
        return v;
    }
    return static_cast<T>(slow_read(c, va, sizeof(T), c.el ? 1 : 0));
}

template <typename T>
inline void mem_wr(Cpu& c, uint64_t va, T v) {
    const TlbEntry& e = c.tlb_cur[(va >> 12) & (TLB_SIZE - 1)];
    if (A64_LIKELY(e.tag_w == (va & (PAGE_MASK | (sizeof(T) - 1))))) {
        std::memcpy(reinterpret_cast<void*>(e.addend + va), &v, sizeof(T));
        return;
    }
    slow_write(c, va, sizeof(T), static_cast<uint64_t>(v), c.el ? 1 : 0);
}

// Unprivileged (LDTR / STTR): EL0 permissions when executed at EL1
template <typename T>
inline T mem_rd_user(Cpu& c, uint64_t va) {
    const TlbEntry& e = c.tlb[0][(va >> 12) & (TLB_SIZE - 1)];
    if (A64_LIKELY(e.tag_r == (va & (PAGE_MASK | (sizeof(T) - 1))))) {
        T v;
        std::memcpy(&v, reinterpret_cast<const void*>(e.addend + va), sizeof(T));
        return v;
    }
    return static_cast<T>(slow_read(c, va, sizeof(T), 0));
}

template <typename T>
inline void mem_wr_user(Cpu& c, uint64_t va, T v) {
    const TlbEntry& e = c.tlb[0][(va >> 12) & (TLB_SIZE - 1)];
    if (A64_LIKELY(e.tag_w == (va & (PAGE_MASK | (sizeof(T) - 1))))) {
        std::memcpy(reinterpret_cast<void*>(e.addend + va), &v, sizeof(T));
        return;
    }
    slow_write(c, va, sizeof(T), static_cast<uint64_t>(v), 0);
}

inline void excl_clear(Cpu& c) { c.excl_size = 0; }

} // namespace rtos_sim::a64

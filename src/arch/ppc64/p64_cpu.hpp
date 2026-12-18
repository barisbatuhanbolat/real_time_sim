#pragma once
// e6500 core: architectural state (64-bit Power ISA 2.06 Book III-E, embedded
// floating point not used: the classic FPU), decoded instructions, the MMU
// (TLB1, TLB0, indirect entries with the hardware page table walk) and the inline
// fast paths of big-endian memory access.

#include "arch/ppc64/p64_machine.hpp"

#include <cstdint>
#include <cstring>

#define P64_LIKELY(x) __builtin_expect(!!(x), 1)
#define P64_UNLIKELY(x) __builtin_expect(!!(x), 0)

namespace rtos_sim::p64 {

struct Insn;
// Executes one instruction. true: go on with the next one (pc += 4);
// false: pc was set (branch, interrupt) or c.stop asks the loop to re-check state.
using Handler = bool (*)(Cpu&, const Insn&);

struct Insn {
    Handler fn;
    uint64_t imm;
    uint64_t imm2;
    uint8_t rd, ra, rb, rc;
    uint8_t a, b, c, d;
};
static_assert(sizeof(Insn) == 32, "Insn layout");

// Decoded instructions of one 4 KiB page of RAM (lazily: undecoded slots run decode_stub)
struct CodePage {
    Insn insn[1024];
    const uint32_t* words = nullptr;   // the page in host memory (big-endian words)
};

// ---------------------------------------------------------------------------
// Software TLB: direct mapped, one per translation regime (MSR[PR], address space)

constexpr uint32_t TLB_BITS = 10, TLB_SIZE = 1u << TLB_BITS;
constexpr uint64_t PAGE_MASK = ~0xFFFull;
constexpr uint64_t TLB_INVALID = 1;   // never equals an aligned page address
enum : uint8_t { P_R = 1, P_W = 2, P_X = 4 };

struct TlbEntry {
    uint64_t tag_r = TLB_INVALID, tag_w = TLB_INVALID, tag_x = TLB_INVALID;   // fast paths (RAM only)
    uint64_t tag = TLB_INVALID;   // translation cached (any memory), permissions in perms
    uintptr_t addend = 0;         // host address = addend + ea (RAM)
    uint64_t pa_page = 0;
    uint8_t perms = 0;
    bool ram = false;
};

enum class Access : uint8_t { Read, Write, Exec };

// Architected TLB entry (TLB1 or TLB0)
struct HwTlb {
    bool v = false, iprot = false, ind = false;
    uint8_t ts = 0, tsize = 0;
    uint32_t tid = 0;
    uint64_t epn = 0;        // first effective address of the page
    uint64_t mask = 0;       // page size - 1
    uint64_t rpn = 0;        // physical address of the page (IND: of the page table)
    uint32_t mas2_attr = 0;  // ACM / VLE / WIMGE (MAS2 low bits)
    uint32_t mas3_low = 0;   // U0-U3 and UX SX UW SW UR SR (IND: SPSIZE)
    uint32_t mas8 = 0;
};

constexpr uint32_t TLB1_ENTRIES = 64, TLB0_WAYS = 8, TLB0_SETS = 128;

// Interrupt raised in the middle of an instruction (thrown)
struct Fault {
    uint8_t ivor;
    uint32_t esr;
    uint64_t dear;
    bool set_dear;
};

// MSR bits (the low word: Book III-E numbers them 32..63)
constexpr uint64_t MSR_CM = 1ull << 31, MSR_GS = 1u << 28, MSR_UCLE = 1u << 26, MSR_SPV = 1u << 25, MSR_WE = 1u << 18,
                   MSR_CE = 1u << 17, MSR_EE = 1u << 15, MSR_PR = 1u << 14, MSR_FP = 1u << 13, MSR_ME = 1u << 12,
                   MSR_FE0 = 1u << 11, MSR_DE = 1u << 9, MSR_FE1 = 1u << 8, MSR_IS = 1u << 5, MSR_DS = 1u << 4,
                   MSR_PMM = 1u << 2, MSR_RI = 1u << 1;

// Interrupt vector offsets (IVORn)
enum : uint8_t {
    IV_CRITICAL = 0, IV_MCHECK = 1, IV_DSI = 2, IV_ISI = 3, IV_EXTERNAL = 4, IV_ALIGN = 5, IV_PROGRAM = 6,
    IV_FP_UNAVAIL = 7, IV_SYSCALL = 8, IV_AP_UNAVAIL = 9, IV_DEC = 10, IV_FIT = 11, IV_WDT = 12, IV_DTLB = 13,
    IV_ITLB = 14, IV_DEBUG = 15, IV_SPV_UNAVAIL = 32, IV_SPV_ASSIST = 33, IV_PERFMON = 35, IV_DOORBELL = 36,
    IV_DOORBELL_CRIT = 37, IV_HV_PRIV = 41
};

// ESR bits
constexpr uint32_t ESR_PIL = 0x08000000, ESR_PPR = 0x04000000, ESR_PTR = 0x02000000, ESR_FP = 0x01000000,
                   ESR_ST = 0x00800000, ESR_AP = 0x00080000, ESR_PUO = 0x00040000, ESR_BO = 0x00020000,
                   ESR_SPV = 0x00000080, ESR_PT = 0x00000100;

// TCR / TSR
constexpr uint32_t TCR_WIE = 0x08000000, TCR_DIE = 0x04000000, TCR_FIE = 0x00800000, TCR_ARE = 0x00400000;
constexpr uint32_t TSR_ENW = 0x80000000, TSR_WIS = 0x40000000, TSR_DIS = 0x08000000, TSR_FIS = 0x04000000;

// Pending interrupt sources
enum : uint32_t {
    PEND_EXT = 1, PEND_DEC = 2, PEND_FIT = 4, PEND_DBELL = 8,   // base class (MSR[EE])
    PEND_WDT = 16, PEND_CDBELL = 32,                            // critical class (MSR[CE])
};
constexpr uint32_t PEND_BASE = PEND_EXT | PEND_DEC | PEND_FIT | PEND_DBELL, PEND_CRIT = PEND_WDT | PEND_CDBELL;

// XER bits (CA is kept apart)
constexpr uint32_t XER_SO = 0x80000000, XER_OV = 0x40000000;

// Register file slot that reads as zero: (RA|0) operands with RA = 0 are decoded to it
constexpr uint8_t ZR = 32;

struct Cpu {
    uint64_t gpr[33] = {};   // r0-r31, ZR
    uint64_t pc = 0;
    uint64_t lr = 0, ctr = 0;
    uint32_t cr = 0;
    uint32_t xer = 0;   // SO, OV and the string byte count
    uint8_t ca = 0;
    uint64_t msr = 0;
    uint64_t ea_mask = 0xFFFFFFFFull;   // effective addresses: all 64 bits with MSR[CM], else the low word

    alignas(16) uint64_t fpr[32] = {};   // IEEE double bit patterns
    uint32_t fpscr = 0;

    // special purpose registers
    uint64_t srr0 = 0, srr1 = 0, csrr0 = 0, csrr1 = 0, mcsrr0 = 0, mcsrr1 = 0, dsrr0 = 0, dsrr1 = 0;
    uint64_t sprg[10] = {};   // SPRG0-9
    uint64_t ivpr = 0;
    uint32_t ivor[48] = {};
    uint64_t dear = 0, mcar = 0;
    uint32_t esr = 0, mcsr = 0;
    uint32_t pid = 0, epcr = 0, pir = 0;
    uint32_t tcr = 0, tsr = 0, decar = 0;
    // decrementer: counts down at the timebase rate; dec_zero = timebase value at which it reaches 0
    bool dec_running = false;
    uint64_t dec_zero = 0;
    int64_t tb_offset = 0;    // TB = machine timebase + offset (mttbl / mttbu)
    uint64_t fit_next = 0;    // timebase value of the next fixed-interval tick (TCR[FIE])
    uint32_t mas0 = 0, mas1 = 0, mas3 = 0, mas4 = 0, mas5 = 0, mas6 = 0, mas7 = 0, mas8 = 0;
    uint64_t mas2 = 0;
    uint64_t spr_store[1024] = {};   // the other SPRs hold what was written
    uint64_t pmr_store[1024] = {};   // performance monitor registers

    uint32_t pend = 0;   // pending interrupt sources (PEND_*)
    bool int_line = false;

    // reservation (value based, as QEMU: the store succeeds if memory still holds what was loaded)
    uint64_t resv_addr = ~0ull, resv_val = 0;
    uint8_t resv_size = 0;

    // MMU
    HwTlb tlb1[TLB1_ENTRIES];
    HwTlb tlb0[TLB0_SETS * TLB0_WAYS];
    uint8_t tlb0_nv[TLB0_SETS] = {};
    uint32_t tlb0_count = 0;   // valid TLB0 entries
    uint32_t tlb1_nv = 0;
    TlbEntry stlb[4][TLB_SIZE];   // [MSR[PR] * 2 + address space]
    TlbEntry* tlb_d = stlb[0];
    TlbEntry* tlb_i = stlb[0];

    // run state
    uint32_t id = 0;
    bool powered = false;
    bool halted = false;     // wait / MSR[WE]: until an interrupt is pending
    bool idle = false;       // idle loop (b .): until an interrupt can be taken
    bool stop = false;       // leave the instruction loop and re-check state
    uint64_t cycles = 0, slice_end = 0, icount = 0;
    uint64_t spin_pc = 0, spin_hash = 0;
    uint32_t spin_iters = 0;
    bool yielded = false;
    uint64_t fetch_va = TLB_INVALID;
    Insn* fetch_page = nullptr;
    Machine* m = nullptr;
    uint64_t trace_ring[64] = {};   // bsp_config.trace: the last pcs executed
    uint32_t trace_pos = 0;

    // MSR[PR] / IS / DS / CM changed
    void update_mode() {
        const unsigned pr = (msr & MSR_PR) ? 2 : 0;
        tlb_d = stlb[pr | ((msr & MSR_DS) ? 1 : 0)];
        tlb_i = stlb[pr | ((msr & MSR_IS) ? 1 : 0)];
        ea_mask = (msr & MSR_CM) ? ~0ull : 0xFFFFFFFFull;
        fetch_va = TLB_INVALID;
    }
    void flush_tlb() {
        for (auto& t : stlb)
            for (auto& e : t) e = TlbEntry{};
        fetch_va = TLB_INVALID;
    }
    bool can_interrupt() const { return ((pend & PEND_BASE) && (msr & MSR_EE)) || ((pend & PEND_CRIT) && (msr & MSR_CE)); }
    uint32_t get_xer() const { return xer | (static_cast<uint32_t>(ca) << 29); }
    void set_xer(uint64_t v) {
        xer = static_cast<uint32_t>(v) & (XER_SO | XER_OV | 0x7F);
        ca = (v >> 29) & 1;
    }
};

// ---------------------------------------------------------------------------
// Execution support (p64_system.cpp)

// Translate for an access in the current regime (fills the software TLB); throws Fault
const TlbEntry& tlb_fill(Cpu& c, uint64_t ea, Access acc);
uint64_t slow_read(Cpu& c, uint64_t ea, int size);
void slow_write(Cpu& c, uint64_t ea, int size, uint64_t value);

// Interrupts
void take_interrupt(Cpu& c, uint8_t ivor, uint64_t return_pc);
void take_pending_interrupt(Cpu& c);
void update_pending(Cpu& c);   // recompute the timer sources of c.pend
// Handler tail for an interrupt raised by the current instruction
bool interrupt_at(Cpu& c, uint8_t ivor, uint32_t esr, uint64_t return_pc);
bool program_interrupt(Cpu& c, uint32_t esr);   // at c.pc
bool op_illegal(Cpu& c, const Insn& i);

// System registers
bool spr_read(Cpu& c, uint32_t spr, uint64_t& v);    // false: privileged from problem state
bool spr_write(Cpu& c, uint32_t spr, uint64_t v);
void set_msr(Cpu& c, uint64_t v);
uint64_t timebase(const Cpu& c);
uint32_t dec_value(const Cpu& c);
void write_dec(Cpu& c, uint32_t v);

// MMU instructions
void tlb_write(Cpu& c);
void tlb_read(Cpu& c);
void tlb_search(Cpu& c, uint64_t ea);
void tlb_ilx(Cpu& c, unsigned t, uint64_t ea);
void tlb_ivax(Cpu& c, uint64_t ea);
void invalidate_page_local(Cpu& c, uint64_t ea, bool tlb1);
void flash_invalidate(Cpu& c, bool tlb0, bool tlb1);

// Decoder (p64_decode.cpp / p64_fp.cpp)
bool decode_stub(Cpu& c, const Insn& i);
void decode(Insn& d, uint32_t raw, const uint32_t* page, unsigned index, bool spin_yield);
bool decode_fp(Insn& d, uint32_t raw);   // primary opcodes 48-55, 59, 63 and the FP X-form loads / stores
inline void set_illegal(Insn& d, uint32_t raw) {
    d = Insn{};
    d.fn = op_illegal;
    d.imm = raw;
}

// ---------------------------------------------------------------------------
// Memory access fast paths (current data regime), big-endian

template <typename T>
inline T from_be(T v) {
    if constexpr (sizeof(T) == 1) return v;
    else if constexpr (sizeof(T) == 2) return static_cast<T>(__builtin_bswap16(static_cast<uint16_t>(v)));
    else if constexpr (sizeof(T) == 4) return static_cast<T>(__builtin_bswap32(static_cast<uint32_t>(v)));
    else return static_cast<T>(__builtin_bswap64(static_cast<uint64_t>(v)));
}

template <typename T>
inline T mem_rd(Cpu& c, uint64_t ea) {
    const TlbEntry& e = c.tlb_d[(ea >> 12) & (TLB_SIZE - 1)];
    if (P64_LIKELY(e.tag_r == (ea & (PAGE_MASK | (sizeof(T) - 1))))) {
        T v;
        std::memcpy(&v, reinterpret_cast<const void*>(e.addend + ea), sizeof(T));
        return from_be(v);
    }
    return static_cast<T>(slow_read(c, ea, sizeof(T)));
}

template <typename T>
inline void mem_wr(Cpu& c, uint64_t ea, T v) {
    const TlbEntry& e = c.tlb_d[(ea >> 12) & (TLB_SIZE - 1)];
    if (P64_LIKELY(e.tag_w == (ea & (PAGE_MASK | (sizeof(T) - 1))))) {
        v = from_be(v);
        std::memcpy(reinterpret_cast<void*>(e.addend + ea), &v, sizeof(T));
        return;
    }
    slow_write(c, ea, sizeof(T), static_cast<uint64_t>(v));
}

} // namespace rtos_sim::p64

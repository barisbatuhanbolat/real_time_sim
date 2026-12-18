#pragma once
// x86-64 CPU core: architectural state, decoded-instruction format and the
// inline fast paths (register access, lazy flags, TLB-backed memory access).
//
// Execution model
//   * Instructions are decoded once into basic blocks of Insn records, cached
//     by physical address (see Machine::lookup_block). Each Insn carries a
//     pointer to its handler, so executing is a tight "call handler" loop.
//   * Arithmetic flags are evaluated lazily from the last flag-setting result.
//   * Memory goes through a per-core software TLB that maps linear pages
//     straight to host RAM; misses, MMIO and code-page writes take the slow
//     path in x86_mmu.cpp.
//   * Faults are C++ exceptions (CpuFault) caught by the run loop, which
//     rewinds RIP and delivers the exception through the IDT.

#include <cstdint>
#include <cstring>
#include <string>

namespace rtos_sim::x86 {

#if defined(__GNUC__)
#define X86_LIKELY(x) __builtin_expect(!!(x), 1)
#define X86_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define X86_INLINE inline __attribute__((always_inline))
#define X86_NOINLINE __attribute__((noinline))
#else
#define X86_LIKELY(x) (x)
#define X86_UNLIKELY(x) (x)
#define X86_INLINE inline
#define X86_NOINLINE
#endif

class Machine;
class LocalApic;
struct Cpu;
struct Insn;
using Handler = void (*)(Cpu&, const Insn&);

// General purpose registers
enum : uint8_t { RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI, R8, R9, R10, R11, R12, R13, R14, R15 };
constexpr uint8_t NOREG = 0xFF;
constexpr uint8_t REG_RIP = 16;  // pseudo base register for RIP-relative operands

// Segment registers (index into Cpu::seg and Cpu::segbase)
enum : uint8_t { SEG_ES, SEG_CS, SEG_SS, SEG_DS, SEG_FS, SEG_GS, SEG_ZERO = 6 };

// RFLAGS
constexpr uint64_t F_CF = 1ull << 0, F_PF = 1ull << 2, F_AF = 1ull << 4, F_ZF = 1ull << 6,
                   F_SF = 1ull << 7, F_TF = 1ull << 8, F_IF = 1ull << 9, F_DF = 1ull << 10,
                   F_OF = 1ull << 11, F_IOPL = 3ull << 12, F_NT = 1ull << 14, F_RF = 1ull << 16,
                   F_VM = 1ull << 17, F_AC = 1ull << 18, F_VIF = 1ull << 19, F_VIP = 1ull << 20,
                   F_ID = 1ull << 21;
constexpr uint64_t F_ARITH = F_CF | F_PF | F_AF | F_ZF | F_SF | F_OF;

// Control register bits
constexpr uint64_t CR0_PE = 1ull << 0, CR0_MP = 1ull << 1, CR0_EM = 1ull << 2, CR0_TS = 1ull << 3,
                   CR0_ET = 1ull << 4, CR0_NE = 1ull << 5, CR0_WP = 1ull << 16, CR0_AM = 1ull << 18,
                   CR0_NW = 1ull << 29, CR0_CD = 1ull << 30, CR0_PG = 1ull << 31;
constexpr uint64_t CR4_PSE = 1ull << 4, CR4_PAE = 1ull << 5, CR4_PGE = 1ull << 7,
                   CR4_OSFXSR = 1ull << 9, CR4_OSXMMEXCPT = 1ull << 10, CR4_FSGSBASE = 1ull << 16,
                   CR4_PCIDE = 1ull << 17, CR4_OSXSAVE = 1ull << 18, CR4_SMEP = 1ull << 20,
                   CR4_SMAP = 1ull << 21;
constexpr uint64_t EFER_SCE = 1ull << 0, EFER_LME = 1ull << 8, EFER_LMA = 1ull << 10,
                   EFER_NXE = 1ull << 11;

// Exception vectors
enum : uint8_t {
    EX_DE = 0, EX_DB = 1, EX_NMI = 2, EX_BP = 3, EX_OF = 4, EX_BR = 5, EX_UD = 6, EX_NM = 7,
    EX_DF = 8, EX_TS = 10, EX_NP = 11, EX_SS = 12, EX_GP = 13, EX_PF = 14, EX_MF = 16,
    EX_AC = 17, EX_MC = 18, EX_XM = 19
};

// Thrown by instruction handlers and memory accesses; caught by the run loop.
struct CpuFault {
    uint8_t vector;
    bool has_error;
    uint32_t error;
};

[[noreturn]] X86_NOINLINE void raise_fault(uint8_t vector);
[[noreturn]] X86_NOINLINE void raise_fault(uint8_t vector, uint32_t error);
[[noreturn]] inline void raise_gp(uint32_t error = 0) { raise_fault(EX_GP, error); }
[[noreturn]] inline void raise_ud() { raise_fault(EX_UD); }

// Cached segment register. attr holds descriptor bits 40..47 in bits 0..7
// and descriptor bits 52..55 (AVL, L, D/B, G) in bits 8..11.
struct Segment {
    uint16_t sel = 0;
    uint16_t attr = 0x93;      // present, writable data
    uint32_t limit = 0xFFFF;
    uint64_t base = 0;
    uint8_t dpl() const { return (attr >> 5) & 3; }
    bool present() const { return attr & 0x80; }
    bool is_code() const { return (attr & 0x18) == 0x18; }
    bool long_mode() const { return attr & 0x200; }
    bool big() const { return attr & 0x400; }
};

struct DescTable {
    uint64_t base = 0;
    uint16_t limit = 0xFFFF;
};

// Insn::flags
enum : uint8_t {
    IF_MEM = 1,      // ModRM operand is memory
    IF_LOCK = 2,
    IF_REP = 4,      // F3
    IF_REPNE = 8,    // F2
    IF_REX = 16,     // any REX prefix present (selects SPL/BPL/SIL/DIL)
    IF_VEX = 32,
    IF_TERM = 64,    // ends the basic block
};

// One decoded instruction (40 bytes)
struct Insn {
    Handler fn = nullptr;
    uint64_t imm = 0;       // immediate, sign-extended to 64 bits where the ISA does
    int32_t disp = 0;       // memory displacement
    uint16_t imm2 = 0;      // second immediate (ENTER nesting level, far pointer selector)
    uint8_t len = 0;        // instruction length in bytes
    uint8_t osz = 4;        // operand size in bytes (1, 2, 4, 8)
    uint8_t asz = 8;        // address size in bytes (2, 4, 8)
    uint8_t reg = 0;        // ModRM.reg incl. REX.R; byte registers use 16..19 for AH..BH
    uint8_t rm = 0;         // ModRM.rm incl. REX.B when the operand is a register
    uint8_t base = NOREG;   // memory operand base (REG_RIP for RIP-relative)
    uint8_t index = NOREG;  // memory operand index
    uint8_t scale = 0;      // index shift (0..3)
    uint8_t seg = SEG_DS;   // segment of the memory operand
    uint8_t flags = 0;      // IF_*
    uint8_t op = 0;         // group digit / condition code / sub-operation
    uint8_t vreg = 0;       // VEX.vvvv (second source register)
    uint8_t vl = 0;         // VEX.L (0 = 128-bit, 1 = 256-bit)
    uint8_t pfx = 0;        // SSE mandatory prefix: 0 none, 1 = 66, 2 = F3, 3 = F2
    uint8_t opc = 0;        // opcode byte
    uint8_t map = 0;        // 0 = one-byte, 1 = 0F, 2 = 0F38, 3 = 0F3A, 8+ = x87

    bool is_mem() const { return flags & IF_MEM; }
};

// Basic block of decoded instructions. Blocks never cross a page, so one
// physical page generation number validates the whole block.
struct Block {
    static constexpr uint32_t MAX_INSNS = 64;
    uint64_t phys = 0;        // physical address of the first byte
    uint32_t mode_key = 0;    // decode mode (16/32/64)
    uint32_t page_gen = 0;    // generation of the page when decoded
    uint32_t ram_page = 0;    // RAM page index used for invalidation
    uint32_t n = 0;           // instruction count
    uint8_t spin = 0;         // 0 none, 1 memory polling loop, 2 idle loop (see classify_spin_loop)
    Block* hash_next = nullptr;
    Insn* insns = nullptr;    // n decoded instructions
};

// Software TLB. tag = linear page address (bit 0 set = invalid). host pointer
// for a linear address la is la + addend.
constexpr uint32_t TLB_BITS = 10;
constexpr uint32_t TLB_SIZE = 1u << TLB_BITS;
constexpr uint64_t TLB_INVALID = 1;

struct TlbEntry {
    uint64_t tag = TLB_INVALID;
    uintptr_t addend = 0;
};

struct TlbSet {
    TlbEntry r[TLB_SIZE];
    TlbEntry w[TLB_SIZE];
    TlbEntry x[TLB_SIZE];
    uint64_t xphys[TLB_SIZE];  // physical page for fetch entries
    void flush_all();
    void flush_writes();
    void flush_page(uint64_t la);
};

constexpr uint32_t JMP_CACHE_BITS = 12;
constexpr uint32_t JMP_CACHE_SIZE = 1u << JMP_CACHE_BITS;
struct JmpCacheEntry {
    uint64_t key = ~0ull;  // linear rip
    uint32_t mode = 0;     // decode mode | cpl3 flag
    Block* block = nullptr;
};

// Lazy flag operation classes
enum : uint8_t {
    LF_EAGER = 0,   // rflags arithmetic bits are valid
    LF_ADD,
    LF_SUB,
    LF_LOGIC,
    LF_INC,         // CF lives in rflags
    LF_DEC,         // CF lives in rflags
};

// 80-bit x87 register stored as host long double (x86 host: 80-bit format)
using f80 = long double;

struct alignas(64) Cpu {
    // ---- hot state ----
    uint64_t r[16] = {};
    uint64_t rip = 0;
    uint64_t ip_start = 0;           // address of the executing instruction
    uint64_t lf_res = 0, lf_dst = 0, lf_src = 0;
    uint8_t lf_op = LF_EAGER;
    uint8_t lf_sz = 8;               // operand size in bytes of the lazy result
    uint8_t cpl = 0;
    uint8_t mode = 16;               // decode mode: 16, 32 or 64
    uint64_t rflags = 0x2;
    uint64_t segbase[8] = {};        // linear base per segment register (SEG_ZERO stays 0)
    TlbSet* tlb = nullptr;           // TLB for the current privilege
    Machine* m = nullptr;
    uint64_t cycles = 0;             // local clock in TSC ticks
    uint64_t icount = 0;             // retired instructions
    uint64_t slice_end = 0;          // run loop leaves when cycles reach this
    bool stop_block = false;         // set by handlers that must end the block now
    bool sw_on = false;              // spin watch armed: every store is hashed (Machine::spin_watch)
    uint64_t sw_hash = 0;            // stores since the watched block was last entered
    uint64_t sw_next = 0;            // icount at which the run loop calls spin_watch next

    // ---- architectural state ----
    Segment seg[6];
    Segment ldtr, tr;
    DescTable gdtr, idtr;
    uint64_t cr0 = 0x60000010, cr2 = 0, cr3 = 0, cr4 = 0, cr8 = 0;
    uint64_t dr[8] = {0, 0, 0, 0, 0, 0, 0xFFFF0FF0, 0x400};
    uint64_t xcr0 = 1;
    uint64_t efer = 0, star = 0, lstar = 0, cstar = 0, sfmask = 0, kernel_gs_base = 0;
    uint64_t tsc_aux = 0, apic_base = 0xFEE00800, pat = 0x0007040600070406ull;
    uint64_t misc_enable = 1, tsc_offset = 0, tsc_adjust = 0, mtrr_def_type = 0;
    uint64_t mtrr_fixed[11] = {}, mtrr_var[20] = {};   // up to 10 variable ranges (Ivy Bridge)
    uint64_t sysenter_cs = 0, sysenter_esp = 0, sysenter_eip = 0, spec_ctrl = 0;
    uint64_t mcg_status = 0, feature_control = 5;
    uint64_t pic_msg_control = 0;                      // MSR_PIC_MSG_CONTROL (desktop model)
    uint64_t debugctl = 0, pebs_enable = 0, monitor_filter = 64;   // desktop model

    // SSE / AVX (16 x 256-bit) and x87
    alignas(32) uint8_t ymm[16][32] = {};
    uint32_t mxcsr = 0x1F80;
    f80 st[8] = {};                  // physical x87 registers
    uint16_t fcw = 0x37F, fsw = 0;
    uint8_t ftop = 0;
    uint8_t ftag_valid = 0;          // bit i: physical register i holds a value
    uint16_t fop = 0;
    uint64_t fip = 0, fdp = 0;

    // ---- execution control ----
    int id = 0;
    uint32_t apic_id = 0;
    bool halted = false;             // HLT
    bool wait_sipi = false;          // INIT received, waiting for STARTUP IPI
    bool shutdown = false;           // triple fault
    bool irq_shadow = false;         // STI / MOV SS shadow
    bool nmi_pending = false;
    bool nmi_blocked = false;
    bool init_pending = false;
    int sipi_vector = -1;
    LocalApic* lapic = nullptr;
    TlbSet* tlb_kernel = nullptr;
    TlbSet* tlb_user = nullptr;
    JmpCacheEntry* jmp_cache = nullptr;
    uint32_t fault_depth = 0;        // nested exception delivery (#DF / triple fault)

    // spin detection (PAUSE / RDTSC polling loops yield the time slice)
    uint64_t last_tsc_rip = 0;
    uint64_t last_tsc_icount = 0;
    uint32_t tsc_spin = 0;
    uint64_t spin_rip = ~0ull;       // memory polling loop being repeated
    uint32_t spin_iters = 0;
    // spin watch, for polling loops that span several blocks or call out:
    // the register state when the watched block was entered and the store
    // hash of the previous iteration
    static constexpr size_t SW_SNAP_SIZE = 896;
    uint64_t sw_rip = 0, sw_prev_hash = 0, sw_until = 0;
    uint32_t sw_visits = 0;
    uint8_t sw_snap[SW_SNAP_SIZE] = {};

    // ---- register helpers ----
    template <int S> X86_INLINE uint64_t get(uint8_t reg) const;
    template <int S> X86_INLINE void set(uint8_t reg, uint64_t v);

    // ---- memory (linear addresses; segment base already added) ----
    template <int S> X86_INLINE uint64_t rd(uint64_t la);
    template <int S> X86_INLINE void wr(uint64_t la, uint64_t v);
    X86_INLINE void note_store(uint64_t la, uint64_t v, uint64_t size) {
        uint64_t h = (sw_hash ^ (la * 0x9E3779B97F4A7C15ull) ^ (v + (size << 56))) * 0xBF58476D1CE4E5B9ull;
        sw_hash = h ^ (h >> 31);
    }
    uint64_t rd_slow(uint64_t la, int size);
    void wr_slow(uint64_t la, int size, uint64_t v);
    void read_bytes(uint64_t la, void* dst, size_t n);
    void write_bytes(uint64_t la, const void* src, size_t n);
    // Supervisor (implicit) accesses for descriptor tables / TSS / IDT
    uint64_t rd_sys(uint64_t la, int size);
    void wr_sys(uint64_t la, int size, uint64_t v);

    // Translate a linear address; raises #PF. access: 0 read, 1 write, 2 fetch
    uint64_t translate(uint64_t la, int access, bool user);
    // Host pointer for a fetch at la (fills the fetch TLB); phys returned too
    const uint8_t* fetch_ptr(uint64_t la, uint64_t& phys);

    void flush_tlb();
    void flush_tlb_page(uint64_t la);
    void flush_tlb_writes();
    void set_cpl(uint8_t c) {
        cpl = c;
        tlb = (c == 3) ? tlb_user : tlb_kernel;
    }

    // ---- flags ----
    X86_INLINE void set_lazy(uint8_t op, uint8_t sz, uint64_t res, uint64_t dst, uint64_t src) {
        lf_op = op;
        lf_sz = sz;
        lf_res = res;
        lf_dst = dst;
        lf_src = src;
    }
    uint64_t flags();                         // full RFLAGS (materializes lazy flags)
    void set_flags(uint64_t f);               // writes RFLAGS (all bits, caller masks)
    void materialize();                       // fold lazy flags into rflags
    X86_INLINE bool cf();
    X86_INLINE bool zf() const;
    X86_INLINE bool sf() const;
    bool of();
    bool pf() const;
    X86_INLINE bool cond(uint8_t cc);

    // ---- misc ----
    uint64_t read_tsc() const { return cycles + tsc_offset; }
    void update_mode();                       // recompute decode mode from CS / EFER
    void load_segment_real(uint8_t s, uint16_t sel);
    void reset(bool bsp);
};

// ---------------------------------------------------------------------------
// Inline implementations

template <> X86_INLINE uint64_t Cpu::get<8>(uint8_t reg) const { return r[reg]; }
template <> X86_INLINE uint64_t Cpu::get<4>(uint8_t reg) const { return static_cast<uint32_t>(r[reg]); }
template <> X86_INLINE uint64_t Cpu::get<2>(uint8_t reg) const { return static_cast<uint16_t>(r[reg]); }
template <> X86_INLINE uint64_t Cpu::get<1>(uint8_t reg) const {
    return reg < 16 ? static_cast<uint8_t>(r[reg]) : static_cast<uint8_t>(r[reg - 16] >> 8);
}
template <> X86_INLINE void Cpu::set<8>(uint8_t reg, uint64_t v) { r[reg] = v; }
template <> X86_INLINE void Cpu::set<4>(uint8_t reg, uint64_t v) { r[reg] = static_cast<uint32_t>(v); }
template <> X86_INLINE void Cpu::set<2>(uint8_t reg, uint64_t v) {
    r[reg] = (r[reg] & ~0xFFFFull) | (v & 0xFFFF);
}
template <> X86_INLINE void Cpu::set<1>(uint8_t reg, uint64_t v) {
    if (reg < 16) r[reg] = (r[reg] & ~0xFFull) | (v & 0xFF);
    else r[reg - 16] = (r[reg - 16] & ~0xFF00ull) | ((v & 0xFF) << 8);
}

template <int S> X86_INLINE uint64_t load_host(const uint8_t* p) {
    if constexpr (S == 1) return *p;
    else if constexpr (S == 2) { uint16_t v; std::memcpy(&v, p, 2); return v; }
    else if constexpr (S == 4) { uint32_t v; std::memcpy(&v, p, 4); return v; }
    else { uint64_t v; std::memcpy(&v, p, 8); return v; }
}
template <int S> X86_INLINE void store_host(uint8_t* p, uint64_t v) {
    if constexpr (S == 1) *p = static_cast<uint8_t>(v);
    else if constexpr (S == 2) { uint16_t t = static_cast<uint16_t>(v); std::memcpy(p, &t, 2); }
    else if constexpr (S == 4) { uint32_t t = static_cast<uint32_t>(v); std::memcpy(p, &t, 4); }
    else std::memcpy(p, &v, 8);
}

template <int S> X86_INLINE uint64_t Cpu::rd(uint64_t la) {
    const TlbEntry& e = tlb->r[(la >> 12) & (TLB_SIZE - 1)];
    if (X86_LIKELY(e.tag == (la & ~0xFFFull) && (la & 0xFFF) <= 0x1000u - S))
        return load_host<S>(reinterpret_cast<const uint8_t*>(la + e.addend));
    return rd_slow(la, S);
}

template <int S> X86_INLINE void Cpu::wr(uint64_t la, uint64_t v) {
    if (X86_UNLIKELY(sw_on)) note_store(la, v, S);
    const TlbEntry& e = tlb->w[(la >> 12) & (TLB_SIZE - 1)];
    if (X86_LIKELY(e.tag == (la & ~0xFFFull) && (la & 0xFFF) <= 0x1000u - S)) {
        store_host<S>(reinterpret_cast<uint8_t*>(la + e.addend), v);
        return;
    }
    wr_slow(la, S, v);
}

// Operand-size helpers
template <int S> constexpr uint64_t size_mask() {
    if constexpr (S == 8) return ~0ull;
    else return (1ull << (S * 8)) - 1;
}
template <int S> constexpr uint64_t sign_bit() { return 1ull << (S * 8 - 1); }
inline uint64_t mask_for(int s) { return s == 8 ? ~0ull : ((1ull << (s * 8)) - 1); }
inline uint64_t sign_for(int s) { return 1ull << (s * 8 - 1); }
inline int64_t sext(uint64_t v, int s) {
    switch (s) {
    case 1: return static_cast<int8_t>(v);
    case 2: return static_cast<int16_t>(v);
    case 4: return static_cast<int32_t>(v);
    default: return static_cast<int64_t>(v);
    }
}

X86_INLINE bool Cpu::zf() const {
    if (lf_op == LF_EAGER) return rflags & F_ZF;
    return lf_res == 0;
}

X86_INLINE bool Cpu::sf() const {
    if (lf_op == LF_EAGER) return rflags & F_SF;
    return lf_res & sign_for(lf_sz);
}

X86_INLINE bool Cpu::cf() {
    switch (lf_op) {
    case LF_ADD: return lf_res < lf_dst;             // values are masked to the operand size
    case LF_SUB: return lf_dst < lf_src;
    case LF_LOGIC: return false;
    default: return rflags & F_CF;                    // EAGER, INC, DEC
    }
}

// Condition codes 0..15 (as in Jcc / SETcc / CMOVcc)
X86_INLINE bool Cpu::cond(uint8_t cc) {
    if (lf_op == LF_SUB) {
        // Fast path for CMP/SUB: compare the original operands directly
        const int64_t sd = sext(lf_dst, lf_sz), ss = sext(lf_src, lf_sz);
        switch (cc) {
        case 0x2: return lf_dst < lf_src;            // B
        case 0x3: return lf_dst >= lf_src;           // AE
        case 0x4: return lf_res == 0;                // E
        case 0x5: return lf_res != 0;                // NE
        case 0x6: return lf_dst <= lf_src;           // BE
        case 0x7: return lf_dst > lf_src;            // A
        case 0x8: return lf_res & sign_for(lf_sz);   // S
        case 0x9: return !(lf_res & sign_for(lf_sz));
        case 0xC: return sd < ss;                    // L
        case 0xD: return sd >= ss;                   // GE
        case 0xE: return sd <= ss;                   // LE
        case 0xF: return sd > ss;                    // G
        default: break;
        }
    } else if (lf_op == LF_LOGIC) {
        const bool s = lf_res & sign_for(lf_sz), z = lf_res == 0;
        switch (cc) {
        case 0x0: return false;
        case 0x1: return true;
        case 0x2: return false;
        case 0x3: return true;
        case 0x4: return z;
        case 0x5: return !z;
        case 0x6: return z;
        case 0x7: return !z;
        case 0x8: return s;
        case 0x9: return !s;
        case 0xC: return s;
        case 0xD: return !s;
        case 0xE: return z || s;
        case 0xF: return !z && !s;
        default: break;
        }
    }
    bool v;
    switch (cc >> 1) {
    case 0: v = of(); break;
    case 1: v = cf(); break;
    case 2: v = zf(); break;
    case 3: v = cf() || zf(); break;
    case 4: v = sf(); break;
    case 5: v = pf(); break;
    case 6: v = sf() != of(); break;
    default: v = zf() || (sf() != of()); break;
    }
    return (cc & 1) ? !v : v;
}

} // namespace rtos_sim::x86

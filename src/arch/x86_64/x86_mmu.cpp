// Linear -> physical translation (legacy, PAE and 4-level paging), the
// software TLB and the slow memory paths (TLB misses, MMIO, writes to pages
// that hold decoded code, accesses that straddle a page boundary).

#include "x86_internal.hpp"

#include <algorithm>

namespace rtos_sim::x86 {

// ---------------------------------------------------------------------------
// TlbSet

void TlbSet::flush_all() {
    for (uint32_t k = 0; k < TLB_SIZE; ++k) {
        r[k].tag = TLB_INVALID;
        w[k].tag = TLB_INVALID;
        x[k].tag = TLB_INVALID;
    }
}

void TlbSet::flush_writes() {
    for (uint32_t k = 0; k < TLB_SIZE; ++k) w[k].tag = TLB_INVALID;
}

void TlbSet::flush_page(uint64_t la) {
    const uint32_t k = (la >> 12) & (TLB_SIZE - 1);
    const uint64_t page = la & ~0xFFFull;
    if (r[k].tag == page) r[k].tag = TLB_INVALID;
    if (w[k].tag == page) w[k].tag = TLB_INVALID;
    if (x[k].tag == page) x[k].tag = TLB_INVALID;
}

void Cpu::flush_tlb() {
    tlb_kernel->flush_all();
    tlb_user->flush_all();
    for (uint32_t k = 0; k < JMP_CACHE_SIZE; ++k) jmp_cache[k].block = nullptr;
    ++m->stat_tlb_flushes;
}

void Cpu::flush_tlb_writes() {
    tlb_kernel->flush_writes();
    tlb_user->flush_writes();
}

void Cpu::flush_tlb_page(uint64_t la) {
    tlb_kernel->flush_page(la);
    tlb_user->flush_page(la);
    const uint64_t page = la >> 12;
    for (uint32_t k = 0; k < JMP_CACHE_SIZE; ++k)
        if ((jmp_cache[k].key >> 12) == page) jmp_cache[k].block = nullptr;
}

// ---------------------------------------------------------------------------
// Page walk

namespace {

constexpr uint64_t PTE_P = 1, PTE_RW = 2, PTE_US = 4, PTE_A = 0x20, PTE_D = 0x40, PTE_PS = 0x80;
constexpr uint64_t PTE_NX = 1ull << 63;
constexpr uint64_t PHYS_MASK = 0x000000FFFFFFF000ull;   // MAXPHYADDR = 40

constexpr uint32_t PF_P = 1, PF_W = 2, PF_U = 4, PF_RSVD = 8, PF_I = 16;

bool canonical(uint64_t a) { return static_cast<uint64_t>(static_cast<int64_t>(a << 16) >> 16) == a; }

[[noreturn]] void page_fault(Cpu& c, uint64_t la, int access, bool user, uint32_t bits) {
    c.cr2 = la;
    uint32_t err = bits;
    if (access == 1) err |= PF_W;
    if (user) err |= PF_U;
    if (access == 2 && ((c.efer & EFER_NXE) || (c.cr4 & CR4_SMEP))) err |= PF_I;
    raise_fault(EX_PF, err);
}

struct WalkResult {
    uint64_t phys;     // physical address of la
    bool writable;     // write permitted for this privilege
    bool dirty;        // leaf D bit set (after this walk)
};

// Set the accessed (and optionally dirty) bit of a paging entry
X86_INLINE void touch(Machine& m, uint64_t addr, uint64_t& e, uint64_t bits, bool wide) {
    if ((e & bits) == bits) return;
    e |= bits;
    if (wide) m.phys_write_u64(addr, e);
    else {
        const uint32_t v = static_cast<uint32_t>(e);
        m.phys_write(addr, &v, 4);
    }
}

WalkResult walk(Cpu& c, uint64_t la, int access, bool user) {
    Machine& m = *c.m;
    const bool nxe = c.efer & EFER_NXE;
    const bool wp = c.cr0 & CR0_WP;
    bool rw = true, us = true, nx = false;
    uint64_t phys = 0;
    uint64_t leaf_addr = 0, leaf = 0;
    bool leaf_wide = true;

    if (c.efer & EFER_LMA) {
        if (!canonical(la)) raise_gp(0);
        uint64_t table = c.cr3 & PHYS_MASK;
        int shift = 39;
        for (int level = 4; level >= 1; --level, shift -= 9) {
            const uint64_t addr = table + ((la >> shift) & 511) * 8;
            uint64_t e = m.phys_read_u64(addr);
            if (!(e & PTE_P)) page_fault(c, la, access, user, 0);
            if ((e & PTE_NX) && !nxe) page_fault(c, la, access, user, PF_P | PF_RSVD);
            rw = rw && (e & PTE_RW);
            us = us && (e & PTE_US);
            nx = nx || (nxe && (e & PTE_NX));
            const bool large = (level == 3 || level == 2) && (e & PTE_PS);
            if (level == 1 || large) {
                leaf_addr = addr;
                leaf = e;
                if (level == 3) phys = (e & PHYS_MASK & ~0x3FFFFFFFull) | (la & 0x3FFFFFFF);
                else if (level == 2) phys = (e & PHYS_MASK & ~0x1FFFFFull) | (la & 0x1FFFFF);
                else phys = (e & PHYS_MASK) | (la & 0xFFF);
                break;
            }
            if (level == 4 && (e & PTE_PS)) page_fault(c, la, access, user, PF_P | PF_RSVD);
            touch(m, addr, e, PTE_A, true);
            table = e & PHYS_MASK;
        }
    } else if (c.cr4 & CR4_PAE) {
        la &= 0xFFFFFFFF;
        const uint64_t pdpte_addr = (c.cr3 & 0xFFFFFFE0) + ((la >> 30) & 3) * 8;
        const uint64_t pdpte = m.phys_read_u64(pdpte_addr);
        if (!(pdpte & PTE_P)) page_fault(c, la, access, user, 0);
        uint64_t table = pdpte & PHYS_MASK;
        for (int level = 2; level >= 1; --level) {
            const uint64_t addr = table + ((la >> (level == 2 ? 21 : 12)) & 511) * 8;
            uint64_t e = m.phys_read_u64(addr);
            if (!(e & PTE_P)) page_fault(c, la, access, user, 0);
            if ((e & PTE_NX) && !nxe) page_fault(c, la, access, user, PF_P | PF_RSVD);
            rw = rw && (e & PTE_RW);
            us = us && (e & PTE_US);
            nx = nx || (nxe && (e & PTE_NX));
            if (level == 1 || (e & PTE_PS)) {
                leaf_addr = addr;
                leaf = e;
                phys = (level == 2) ? ((e & PHYS_MASK & ~0x1FFFFFull) | (la & 0x1FFFFF)) : ((e & PHYS_MASK) | (la & 0xFFF));
                break;
            }
            touch(m, addr, e, PTE_A, true);
            table = e & PHYS_MASK;
        }
    } else {
        la &= 0xFFFFFFFF;
        leaf_wide = false;
        const uint64_t pde_addr = (c.cr3 & 0xFFFFF000) + ((la >> 22) & 1023) * 4;
        uint32_t pde32 = 0;
        m.phys_read(pde_addr, &pde32, 4);
        uint64_t pde = pde32;
        if (!(pde & PTE_P)) page_fault(c, la, access, user, 0);
        rw = pde & PTE_RW;
        us = pde & PTE_US;
        if ((pde & PTE_PS) && (c.cr4 & CR4_PSE)) {
            leaf_addr = pde_addr;
            leaf = pde;
            phys = (pde & 0xFFC00000) | ((pde & 0x1FE000) << 19) | (la & 0x3FFFFF);
        } else {
            touch(m, pde_addr, pde, PTE_A, false);
            const uint64_t pte_addr = (pde & 0xFFFFF000) + ((la >> 12) & 1023) * 4;
            uint32_t pte32 = 0;
            m.phys_read(pte_addr, &pte32, 4);
            const uint64_t pte = pte32;
            if (!(pte & PTE_P)) page_fault(c, la, access, user, 0);
            rw = rw && (pte & PTE_RW);
            us = us && (pte & PTE_US);
            leaf_addr = pte_addr;
            leaf = pte;
            phys = (pte & 0xFFFFF000) | (la & 0xFFF);
        }
    }

    // permission checks
    if (user && !us) page_fault(c, la, access, user, PF_P);
    const bool can_write = rw || (!user && !wp);
    if (access == 1 && !can_write) page_fault(c, la, access, user, PF_P);
    if (access == 2) {
        if (nx) page_fault(c, la, access, user, PF_P);
        if (!user && us && (c.cr4 & CR4_SMEP)) page_fault(c, la, access, user, PF_P);
    } else if (!user && us && (c.cr4 & CR4_SMAP) && !(c.rflags & F_AC)) {
        page_fault(c, la, access, user, PF_P);
    }

    touch(m, leaf_addr, leaf, (access == 1) ? (PTE_A | PTE_D) : PTE_A, leaf_wide);
    return WalkResult{phys, can_write, (leaf & PTE_D) != 0};
}

void fill_tlb(Cpu& c, uint64_t la, uint64_t phys, int access, bool user, bool writable, bool dirty) {
    Machine& m = *c.m;
    const uint64_t ppage = phys & ~0xFFFull;
    uint8_t* host = m.ram_ptr(ppage);
    if (!host) return;
    TlbSet& t = user ? *c.tlb_user : *c.tlb_kernel;
    const uint64_t page = la & ~0xFFFull;
    const uint32_t k = (la >> 12) & (TLB_SIZE - 1);
    const uintptr_t addend = reinterpret_cast<uintptr_t>(host) - page;
    if (access == 2) {
        t.x[k].tag = page;
        t.x[k].addend = addend;
        t.xphys[k] = ppage;
        return;
    }
    t.r[k].tag = page;
    t.r[k].addend = addend;
    if (writable && (dirty || access == 1) && !m.is_code_page(m.ram_page_index(ppage))) {
        t.w[k].tag = page;
        t.w[k].addend = addend;
    }
}

} // namespace

uint64_t Cpu::translate(uint64_t la, int access, bool user) {
    if (!(cr0 & CR0_PG)) {
        const uint64_t phys = (efer & EFER_LMA) ? la : (la & 0xFFFFFFFF);
        fill_tlb(*this, la, phys, access, user, true, true);
        return phys;
    }
    const WalkResult w = walk(*this, la, access, user);
    fill_tlb(*this, la, w.phys, access, user, w.writable, w.dirty || access == 1);
    return w.phys;
}

// ---------------------------------------------------------------------------
// Slow paths

namespace {

uint64_t read_one(Cpu& c, uint64_t la, int size, bool user) {
    const uint64_t phys = c.translate(la, 0, user);
    if (uint8_t* h = c.m->ram_ptr(phys)) {
        uint64_t v = 0;
        std::memcpy(&v, h, static_cast<size_t>(size));
        return v;
    }
    return c.m->mmio_read(&c, phys, size);
}

void write_one(Cpu& c, uint64_t la, int size, uint64_t v, bool user) {
    const uint64_t phys = c.translate(la, 1, user);
    Machine& m = *c.m;
    if (uint8_t* h = m.ram_ptr(phys)) {
        const uint32_t idx = m.ram_page_index(phys);
        if (m.is_code_page(idx)) {
            m.invalidate_code_page(idx);
            c.stop_block = true;
        }
        std::memcpy(h, &v, static_cast<size_t>(size));
        return;
    }
    m.mmio_write(&c, phys, size, v);
}

uint64_t read_any(Cpu& c, uint64_t la, int size, bool user) {
    if ((la & 0xFFF) + static_cast<uint64_t>(size) <= 0x1000) return read_one(c, la, size, user);
    // straddles two pages: check both before reading
    const int first = static_cast<int>(0x1000 - (la & 0xFFF));
    uint64_t lo = read_one(c, la, first, user);
    uint64_t hi = read_one(c, la + static_cast<uint64_t>(first), size - first, user);
    return lo | (hi << (first * 8));
}

void write_any(Cpu& c, uint64_t la, int size, uint64_t v, bool user) {
    if ((la & 0xFFF) + static_cast<uint64_t>(size) <= 0x1000) {
        write_one(c, la, size, v, user);
        return;
    }
    const int first = static_cast<int>(0x1000 - (la & 0xFFF));
    // probe the second page first so a fault leaves memory unchanged
    c.translate(la + static_cast<uint64_t>(first), 1, user);
    write_one(c, la, first, v, user);
    write_one(c, la + static_cast<uint64_t>(first), size - first, v >> (first * 8), user);
}

} // namespace

uint64_t Cpu::rd_slow(uint64_t la, int size) { return read_any(*this, la, size, cpl == 3); }

void Cpu::wr_slow(uint64_t la, int size, uint64_t v) { write_any(*this, la, size, v, cpl == 3); }

uint64_t Cpu::rd_sys(uint64_t la, int size) {
    const TlbEntry& e = tlb_kernel->r[(la >> 12) & (TLB_SIZE - 1)];
    if (e.tag == (la & ~0xFFFull) && (la & 0xFFF) + static_cast<uint64_t>(size) <= 0x1000) {
        uint64_t v = 0;
        std::memcpy(&v, reinterpret_cast<const uint8_t*>(la + e.addend), static_cast<size_t>(size));
        return v;
    }
    return read_any(*this, la, size, false);
}

void Cpu::wr_sys(uint64_t la, int size, uint64_t v) {
    if (sw_on) note_store(la, v, static_cast<uint64_t>(size));
    const TlbEntry& e = tlb_kernel->w[(la >> 12) & (TLB_SIZE - 1)];
    if (e.tag == (la & ~0xFFFull) && (la & 0xFFF) + static_cast<uint64_t>(size) <= 0x1000) {
        std::memcpy(reinterpret_cast<uint8_t*>(la + e.addend), &v, static_cast<size_t>(size));
        return;
    }
    write_any(*this, la, size, v, false);
}

void Cpu::read_bytes(uint64_t la, void* dst, size_t n) {
    uint8_t* out = static_cast<uint8_t*>(dst);
    const bool user = cpl == 3;
    while (n) {
        const size_t chunk = std::min<size_t>(n, 0x1000 - (la & 0xFFF));
        const TlbEntry& e = tlb->r[(la >> 12) & (TLB_SIZE - 1)];
        if (e.tag == (la & ~0xFFFull)) {
            std::memcpy(out, reinterpret_cast<const uint8_t*>(la + e.addend), chunk);
        } else {
            const uint64_t phys = translate(la, 0, user);
            if (const uint8_t* h = m->ram_ptr(phys)) {
                std::memcpy(out, h, chunk);
            } else {
                for (size_t k = 0; k < chunk; ++k) out[k] = static_cast<uint8_t>(m->mmio_read(this, phys + k, 1));
            }
        }
        out += chunk;
        la += chunk;
        n -= chunk;
    }
}

void Cpu::write_bytes(uint64_t la, const void* src, size_t n) {
    const uint8_t* in = static_cast<const uint8_t*>(src);
    const bool user = cpl == 3;
    if (sw_on) {
        for (size_t k = 0; k < n; k += 8) {
            uint64_t v = 0;
            std::memcpy(&v, in + k, std::min<size_t>(8, n - k));
            note_store(la + k, v, n);
        }
    }
    // Probe every page first: a fault must not leave a partial write behind
    if (((la & 0xFFF) + n) > 0x1000) {
        for (uint64_t p = la & ~0xFFFull; p < la + n; p += 0x1000) {
            const TlbEntry& e = tlb->w[(p >> 12) & (TLB_SIZE - 1)];
            if (e.tag != p) translate(p < la ? la : p, 1, user);
        }
    }
    while (n) {
        const size_t chunk = std::min<size_t>(n, 0x1000 - (la & 0xFFF));
        const TlbEntry& e = tlb->w[(la >> 12) & (TLB_SIZE - 1)];
        if (e.tag == (la & ~0xFFFull)) {
            std::memcpy(reinterpret_cast<uint8_t*>(la + e.addend), in, chunk);
        } else {
            const uint64_t phys = translate(la, 1, user);
            if (uint8_t* h = m->ram_ptr(phys)) {
                const uint32_t idx = m->ram_page_index(phys);
                if (m->is_code_page(idx)) {
                    m->invalidate_code_page(idx);
                    stop_block = true;
                }
                std::memcpy(h, in, chunk);
            } else {
                for (size_t k = 0; k < chunk; ++k) m->mmio_write(this, phys + k, 1, in[k]);
            }
        }
        in += chunk;
        la += chunk;
        n -= chunk;
    }
}

const uint8_t* Cpu::fetch_ptr(uint64_t la, uint64_t& phys) {
    const uint32_t k = (la >> 12) & (TLB_SIZE - 1);
    const TlbEntry& e = tlb->x[k];
    if (X86_LIKELY(e.tag == (la & ~0xFFFull))) {
        phys = tlb->xphys[k] | (la & 0xFFF);
        return reinterpret_cast<const uint8_t*>(la + e.addend);
    }
    phys = translate(la, 2, cpl == 3);
    return m->ram_ptr(phys);
}

} // namespace rtos_sim::x86

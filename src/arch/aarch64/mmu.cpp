#include "arch/aarch64/mmu.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "core/memory.hpp"
#include <cstring>

namespace rtos_sim::arch::aarch64 {

MMU::MMU(CPUContextAArch64* ctx, core::MemoryInterface* memory) : ctx_(ctx), memory_(memory) {
    // Initialize TLB
    for (auto& entry : tlb_) {
        entry.valid = false;
    }
    for (auto& entry : walk_cache_) {
        entry.valid = false;
    }
}

core::MemResult MMU::translate(core::CPUContext* /*ctx*/, uint64_t vaddr, uint64_t* paddr, core::MemAccessAttrs* attrs) {
    // This MMU belongs to ctx_; the context argument exists for the generic interface.
    // With SCTLR_EL1.M == 0 the MMU is off and addresses are flat-mapped.
    if ((ctx_->read_sysreg(static_cast<uint32_t>(SysReg::SCTLR_EL1)) & 1) == 0) {
        *paddr = vaddr;
        return core::MemResult::OK;
    }

    ExceptionLevel el = ctx_->get_current_el();
    uint16_t asid = get_asid();

    // Check TLB first (single probe)
    if (const TLBEntry* tlb_entry = tlb_lookup(vaddr, el, asid)) {
        *paddr = tlb_entry->paddr | (vaddr & 0xFFF);
        return core::MemResult::OK;
    }

    // Page table walk
    WalkResult result = walk_page_table(vaddr, el, attrs && attrs->is_write, false);
    if (!result.valid) {
        return core::MemResult::FAULT_TRANSLATION;
    }
    *paddr = result.paddr;

    // Cache the 4KB page in the TLB
    TLBEntry entry;
    entry.vaddr = vaddr & ~0xFFFULL;
    entry.paddr = result.paddr & ~0xFFFULL;
    entry.size = 0x1000;
    entry.attrs = result.attrs;
    entry.asid = asid;
    entry.el = el;
    entry.valid = true;
    tlb_insert(entry);

    return core::MemResult::OK;
}

core::MemResult MMU::translate_privileged(uint64_t vaddr, uint64_t* paddr, core::MemAttr* attrs) {
    // Privileged translation bypasses some checks
    core::MemResult r = translate(ctx_, vaddr, paddr, nullptr);
    if (r == core::MemResult::OK && attrs) {
        const TLBEntry* e = tlb_lookup(vaddr, ctx_->get_current_el(), get_asid());
        *attrs = e ? e->attrs : (core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::EXEC);
    }
    return r;
}

bool MMU::map_page(uint64_t vaddr, uint64_t paddr, size_t size, core::MemAttr attrs) {
    // Would modify page tables
    return false;
}

bool MMU::unmap_page(uint64_t vaddr, size_t size) {
    return false;
}

bool MMU::protect_page(uint64_t vaddr, size_t size, core::MemAttr new_attrs) {
    return false;
}

void MMU::invalidate_tlb(uint64_t vaddr, size_t size) {
    for (auto& entry : tlb_) {
        if (entry.valid && entry.vaddr < vaddr + size && entry.vaddr + entry.size > vaddr) {
            entry.valid = false;
        }
    }
}

void MMU::invalidate_tlb_all() {
    for (auto& entry : tlb_) {
        entry.valid = false;
    }
}

void MMU::invalidate_tlb_asid(uint16_t asid) {
    for (auto& entry : tlb_) {
        if (entry.valid && entry.asid == asid) {
            entry.valid = false;
        }
    }
}

uint16_t MMU::get_asid() const {
    return static_cast<uint16_t>(get_ttbr0_el1() >> 48); // TTBR0_EL1.ASID
}

void MMU::set_asid(uint16_t asid) {
    uint64_t ttbr = get_ttbr0_el1() & 0x0000FFFFFFFFFFFFULL;
    set_ttbr0_el1(ttbr | (static_cast<uint64_t>(asid) << 48));
}

void MMU::set_translation_regime(uint8_t regime) {
    translation_regime_ = regime;
}

uint8_t MMU::get_translation_regime() const {
    return translation_regime_;
}

uint64_t MMU::get_ttbr0_el1() const {
    return ctx_->read_sysreg(static_cast<uint32_t>(SysReg::TTBR0_EL1));
}

void MMU::set_ttbr0_el1(uint64_t value) {
    ctx_->write_sysreg(static_cast<uint32_t>(SysReg::TTBR0_EL1), value);
}

uint64_t MMU::get_ttbr1_el1() const {
    return ctx_->read_sysreg(static_cast<uint32_t>(SysReg::TTBR1_EL1));
}

void MMU::set_ttbr1_el1(uint64_t value) {
    ctx_->write_sysreg(static_cast<uint32_t>(SysReg::TTBR1_EL1), value);
}

uint64_t MMU::get_tcr_el1() const {
    return ctx_->read_sysreg(static_cast<uint32_t>(SysReg::TCR_EL1));
}

void MMU::set_tcr_el1(uint64_t value) {
    ctx_->write_sysreg(static_cast<uint32_t>(SysReg::TCR_EL1), value);
}

uint64_t MMU::get_mair_el1() const {
    return ctx_->read_sysreg(static_cast<uint32_t>(SysReg::MAIR_EL1));
}

void MMU::set_mair_el1(uint64_t value) {
    ctx_->write_sysreg(static_cast<uint32_t>(SysReg::MAIR_EL1), value);
}

uint64_t MMU::get_vtcr_el2() const {
    return ctx_->read_sysreg(static_cast<uint32_t>(SysReg::VTCR_EL2));
}

void MMU::set_vtcr_el2(uint64_t value) {
    ctx_->write_sysreg(static_cast<uint32_t>(SysReg::VTCR_EL2), value);
}

uint64_t MMU::get_vttbr_el2() const {
    return ctx_->read_sysreg(static_cast<uint32_t>(SysReg::VTTBR_EL2));
}

void MMU::set_vttbr_el2(uint64_t value) {
    ctx_->write_sysreg(static_cast<uint32_t>(SysReg::VTTBR_EL2), value);
}

bool MMU::stage2_enabled() const {
    TCR tcr;
    tcr.raw = get_vtcr_el2();
    return (tcr.raw & 1) != 0; // S2E bit
}

void MMU::enable_stage2(bool enable) {
    uint64_t vtcr = get_vtcr_el2();
    if (enable) vtcr |= 1;
    else vtcr &= ~1ULL;
    set_vtcr_el2(vtcr);
}

core::MemResult MMU::translate_stage2(uint64_t ipa, uint64_t* pa, core::MemAccessAttrs* attrs) {
    // Stage 2 translation for virtualization
    return core::MemResult::FAULT_TRANSLATION;
}

MMU::WalkResult MMU::walk_page_table(uint64_t vaddr, ExceptionLevel el, bool is_write, bool is_exec) {
    WalkResult result;

    // Get translation table base (stage 1 registers of the current regime)
    uint64_t ttbr = 0;
    MAIR mair;

    switch (el) {
        case ExceptionLevel::EL0:
        case ExceptionLevel::EL1:
            ttbr = (vaddr < (1ULL << 48)) ? get_ttbr0_el1() : get_ttbr1_el1();
            mair.raw = get_mair_el1();
            break;
        case ExceptionLevel::EL2:
            ttbr = ctx_->read_sysreg(static_cast<uint32_t>(SysReg::TTBR0_EL2));
            mair.raw = ctx_->read_sysreg(static_cast<uint32_t>(SysReg::MAIR_EL2));
            break;
        case ExceptionLevel::EL3:
            ttbr = ctx_->read_sysreg(static_cast<uint32_t>(SysReg::TTBR0_EL3));
            mair.raw = ctx_->read_sysreg(static_cast<uint32_t>(SysReg::MAIR_EL3));
            break;
    }

    // Walk page table (simplified - 4-level, 4KB granule, 48-bit VA)
    uint64_t table_addr = (ttbr & 0xFFFFFFFFF000ULL);

    for (uint8_t level = 0; level < 4; ++level) {
        // Calculate index into current table
        uint64_t index = (vaddr >> (39 - level * 9)) & 0x1FF;
        PTE pte;
        if (!read_pte(table_addr, index, pte) || !pte.valid()) {
            return result; // Translation fault
        }

        if (pte.is_table() && level < 3) {
            // Next level table
            table_addr = pte.next_table_addr() << 12;
        } else {
            if (level == 0 || (level == 3 && !pte.is_table())) {
                return result; // No L0 blocks; L3 entries must be page descriptors (0b11)
            }
            // Block or page descriptor
            const uint64_t offset_mask = (1ULL << (12 + (3 - level) * 9)) - 1;
            result.paddr = ((pte.output_addr() << 12) & ~offset_mask) | (vaddr & offset_mask);
            result.level = level;
            result.attrs = decode_attrs(pte, mair);
            result.contiguous = pte.contiguous();
            result.valid = true;
            return result;
        }
    }

    return result;
}

bool MMU::check_alignment(uint64_t addr, uint8_t size) const {
    if (size == 0) return true;
    return (addr % size) == 0;
}

core::MemAttr MMU::get_mem_attr_from_mair(uint8_t attr_indx, const MAIR& mair) const {
    return core::MemAttr::NONE; // Simplified
}

bool MMU::check_permissions(const PTE& pte, bool is_write, bool is_exec, ExceptionLevel el, bool is_user) {
    // Check AP bits, PXN, UXN
    return true;
}

uint64_t MMU::compute_table_base(uint64_t ttbr, uint8_t tg, uint8_t tsz, uint8_t level) const {
    return ttbr & 0xFFFFFFFFF000ULL;
}

bool MMU::read_pte(uint64_t table_addr, uint64_t index, PTE& out) const {
    if (!memory_) return false;
    core::MemAccessAttrs attrs;
    attrs.size = sizeof(uint64_t);
    return memory_->read_physical(table_addr + index * sizeof(uint64_t), &out.raw, sizeof(out.raw), attrs)
           == core::MemResult::OK;
}

void MMU::tlb_insert(const TLBEntry& entry) {
    tlb_[tlb_index(entry.vaddr)] = entry;
}

const MMU::TLBEntry* MMU::tlb_lookup(uint64_t vaddr, ExceptionLevel el, uint16_t asid) const {
    const TLBEntry& entry = tlb_[tlb_index(vaddr)];
    if (entry.valid && entry.el == el && entry.asid == asid && entry.vaddr == (vaddr & ~0xFFFULL)) {
        return &entry;
    }
    return nullptr;
}

void MMU::walk_cache_insert(const WalkCacheEntry& entry) {
    walk_cache_[walk_cache_victim_] = entry;
    walk_cache_victim_ = (walk_cache_victim_ + 1) % WALK_CACHE_SIZE;
}

const MMU::WalkCacheEntry* MMU::walk_cache_lookup(uint64_t vaddr) const {
    for (const auto& entry : walk_cache_) {
        if (entry.valid && vaddr >= entry.vaddr_base && vaddr < entry.vaddr_base + entry.size) {
            return &entry;
        }
    }
    return nullptr;
}

core::MemType MMU::decode_type(const MAIR::Attr& attr) {
    return attr.is_device() ? core::MemType::DEVICE_NGNRNE : core::MemType::NORMAL_WB;
}

core::MemAttr MMU::decode_attrs(const PTE& pte, const MAIR& mair) {
    core::MemAttr attrs = core::MemAttr::READ;
    if ((pte.ap() & 0x2) == 0) attrs |= core::MemAttr::WRITE;      // AP[2]=0: read/write
    if (pte.ap() & 0x1) attrs |= core::MemAttr::USER;              // AP[1]=1: EL0 accessible
    else attrs |= core::MemAttr::PRIVILEGED;
    if (!pte.pxn() || !pte.uxn()) attrs |= core::MemAttr::EXEC;
    if (pte.sh() == 2) attrs |= core::MemAttr::OUTER_SHAREABLE;
    if (pte.sh() == 3) attrs |= core::MemAttr::INNER_SHAREABLE;
    if (decode_type(mair.get_attr(pte.attr_indx())) == core::MemType::DEVICE_NGNRNE) {
        attrs |= core::MemAttr::DEVICE;
    } else {
        attrs |= core::MemAttr::CACHEABLE;
    }
    return attrs;
}

} // namespace rtos_sim::arch::aarch64
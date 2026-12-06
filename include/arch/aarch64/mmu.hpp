#pragma once

#include "core/memory.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/registers.hpp"
#include <cstdint>
#include <array>
#include <memory>

namespace rtos_sim::arch::aarch64 {

// AArch64 MMU implementation (stage 1, 4KB granule, 48-bit VA)
class MMU : public core::MMU {
public:
    // memory is used to read translation tables; without it every walk faults.
    explicit MMU(CPUContextAArch64* ctx, core::MemoryInterface* memory = nullptr);
    ~MMU() override = default;

    // Translation
    core::MemResult translate(core::CPUContext* ctx, uint64_t vaddr, uint64_t* paddr, core::MemAccessAttrs* attrs) override;
    core::MemResult translate_privileged(uint64_t vaddr, uint64_t* paddr, core::MemAttr* attrs) override;

    // Page table management
    bool map_page(uint64_t vaddr, uint64_t paddr, size_t size, core::MemAttr attrs) override;
    bool unmap_page(uint64_t vaddr, size_t size) override;
    bool protect_page(uint64_t vaddr, size_t size, core::MemAttr new_attrs) override;

    // TLB operations
    void invalidate_tlb(uint64_t vaddr, size_t size) override;
    void invalidate_tlb_all() override;
    void invalidate_tlb_asid(uint16_t asid) override;

    // Register access
    uint64_t get_ttbr() const override { return get_ttbr0_el1(); }
    void set_ttbr(uint64_t ttbr) override { set_ttbr0_el1(ttbr); }
    uint64_t get_tcr() const override { return get_tcr_el1(); }
    void set_tcr(uint64_t tcr) override { set_tcr_el1(tcr); }

    // ASID
    uint16_t get_asid() const override;
    void set_asid(uint16_t asid) override;

    // Translation regime
    void set_translation_regime(uint8_t regime) override;
    uint8_t get_translation_regime() const override;

    // AArch64-specific
    uint64_t get_ttbr0_el1() const;
    void set_ttbr0_el1(uint64_t value);
    uint64_t get_ttbr1_el1() const;
    void set_ttbr1_el1(uint64_t value);
    uint64_t get_tcr_el1() const;
    void set_tcr_el1(uint64_t value);
    uint64_t get_mair_el1() const;
    void set_mair_el1(uint64_t value);
    uint64_t get_vtcr_el2() const;
    void set_vtcr_el2(uint64_t value);
    uint64_t get_vttbr_el2() const;
    void set_vttbr_el2(uint64_t value);

    // Stage 2 translation (EL2)
    bool stage2_enabled() const;
    void enable_stage2(bool enable);
    core::MemResult translate_stage2(uint64_t ipa, uint64_t* pa, core::MemAccessAttrs* attrs);

    // Page table walk
    struct WalkResult {
        uint64_t paddr = 0;
        core::MemAttr attrs = core::MemAttr::NONE;
        uint8_t level = 0; // Level where translation found
        bool contiguous = false;
        bool guarded = false;
        bool valid = false; // false = translation fault
    };
    WalkResult walk_page_table(uint64_t vaddr, ExceptionLevel el, bool is_write, bool is_exec);

    // Page table entry (descriptor)
    struct PTE {
        uint64_t raw = 0;

        // Block/Page descriptor (level 0-3)
        bool valid() const { return (raw & 1) == 1; }
        bool is_table() const { return (raw & 3) == 3; }
        bool is_block() const { return (raw & 3) == 1; }
        bool is_page() const { return (raw & 3) == 1; } // Same as block at level 3

        uint64_t next_table_addr() const { return (raw & 0xFFFFFFFFF000ULL) >> 12; }
        uint64_t output_addr() const { return (raw & 0xFFFFFFFFF000ULL) >> 12; }

        // Attributes
        uint8_t attr_indx() const { return (raw >> 2) & 7; }
        bool ns() const { return (raw >> 5) & 1; }
        uint8_t ap() const { return (raw >> 6) & 3; } // AP[2:1]
        uint8_t sh() const { return (raw >> 8) & 3; }
        bool af() const { return (raw >> 10) & 1; }
        bool ng() const { return (raw >> 11) & 1; }
        uint8_t pxn() const { return (raw >> 53) & 1; }
        uint8_t uxn() const { return (raw >> 54) & 1; }
        bool contiguous() const { return (raw >> 52) & 1; }
        bool dbm() const { return (raw >> 51) & 1; } // Dirty Bit Modifier

        // Table descriptor
        uint8_t table_pxn() const { return (raw >> 59) & 1; }
        uint8_t table_uxn() const { return (raw >> 60) & 1; }
        uint8_t table_ap() const { return (raw >> 61) & 3; }
        uint8_t table_ns() const { return (raw >> 63) & 1; }
    };

    // TCR_ELx fields
    struct TCR {
        uint64_t raw = 0;

        // TCR_EL1
        uint8_t t0sz() const { return raw & 0x3F; }
        uint8_t t1sz() const { return (raw >> 16) & 0x3F; }
        uint8_t tg0() const { return (raw >> 14) & 3; }
        uint8_t tg1() const { return (raw >> 30) & 3; }
        uint8_t sh0() const { return (raw >> 12) & 3; }
        uint8_t sh1() const { return (raw >> 28) & 3; }
        uint8_t orgn0() const { return (raw >> 10) & 3; }
        uint8_t irgn0() const { return (raw >> 8) & 3; }
        uint8_t orgn1() const { return (raw >> 26) & 3; }
        uint8_t irgn1() const { return (raw >> 24) & 3; }
        bool e0pd() const { return (raw >> 7) & 1; }
        bool e1pd() const { return (raw >> 23) & 1; }
        bool a1() const { return (raw >> 22) & 1; }
        bool as() const { return (raw >> 36) & 1; } // 16-bit ASID
        bool tbi0() const { return (raw >> 37) & 1; }
        bool tbi1() const { return (raw >> 38) & 1; }
        uint8_t ha() const { return (raw >> 39) & 3; }
        uint8_t hd() const { return (raw >> 41) & 3; }
        bool tbid0() const { return (raw >> 51) & 1; }
        bool tbid1() const { return (raw >> 52) & 1; }

        // TCR_EL2/EL3
        uint8_t t0sz_el2() const { return raw & 0x3F; }
        uint8_t tg0_el2() const { return (raw >> 14) & 3; }
        uint8_t sh0_el2() const { return (raw >> 12) & 3; }
        uint8_t orgn0_el2() const { return (raw >> 10) & 3; }
        uint8_t irgn0_el2() const { return (raw >> 8) & 3; }
    };

    // MAIR_ELx fields
    struct MAIR {
        uint64_t raw = 0;

        uint8_t attr(uint8_t index) const {
            return (raw >> (index * 8)) & 0xFF;
        }

        struct Attr {
            uint8_t raw = 0;
            bool is_device() const { return (raw & 0x0F) == 0x00; }
            uint8_t device_type() const { return (raw >> 2) & 3; }
            bool is_normal() const { return (raw & 0x04) != 0; }
            uint8_t outer_attr() const { return (raw >> 4) & 0xF; }
            uint8_t inner_attr() const { return raw & 0xF; }
        };
        Attr get_attr(uint8_t index) const { return Attr{attr(index)}; }
    };

private:
    CPUContextAArch64* ctx_;
    core::MemoryInterface* memory_;
    uint8_t translation_regime_ = 1;

    // TLB: direct-mapped on the 4KB virtual page number, so a lookup is a single probe.
    // Block mappings (2MB/1GB) are cached per 4KB page.
    struct TLBEntry {
        uint64_t vaddr = 0;  // 4KB-aligned virtual page
        uint64_t paddr = 0;  // 4KB-aligned physical page
        uint64_t size = 0;
        core::MemAttr attrs = core::MemAttr::NONE;
        uint16_t asid = 0;
        ExceptionLevel el = ExceptionLevel::EL1;
        bool valid = false;
        bool is_stage2 = false;
    };
    static constexpr size_t TLB_SIZE = 1024; // must be a power of two
    static_assert((TLB_SIZE & (TLB_SIZE - 1)) == 0, "TLB_SIZE must be a power of two");
    std::array<TLBEntry, TLB_SIZE> tlb_;
    static size_t tlb_index(uint64_t vaddr) { return (vaddr >> 12) & (TLB_SIZE - 1); }

    // Page table walk cache
    struct WalkCacheEntry {
        uint64_t vaddr_base = 0;
        uint64_t paddr_base = 0;
        uint64_t size = 0;
        core::MemAttr attrs = core::MemAttr::NONE;
        bool valid = false;
    };
    static constexpr size_t WALK_CACHE_SIZE = 256;
    std::array<WalkCacheEntry, WALK_CACHE_SIZE> walk_cache_;
    size_t walk_cache_victim_ = 0;

    // Helpers
    bool check_alignment(uint64_t addr, uint8_t size) const;
    core::MemAttr get_mem_attr_from_mair(uint8_t attr_indx, const MAIR& mair) const;
    bool check_permissions(const PTE& pte, bool is_write, bool is_exec, ExceptionLevel el, bool is_user);
    uint64_t compute_table_base(uint64_t ttbr, uint8_t tg, uint8_t tsz, uint8_t level) const;
    bool read_pte(uint64_t table_addr, uint64_t index, PTE& out) const;
    void tlb_insert(const TLBEntry& entry);
    const TLBEntry* tlb_lookup(uint64_t vaddr, ExceptionLevel el, uint16_t asid) const;
    void walk_cache_insert(const WalkCacheEntry& entry);
    const WalkCacheEntry* walk_cache_lookup(uint64_t vaddr) const;

    // Address space size from T0SZ/T1SZ
    uint64_t addr_size_from_tsz(uint8_t tsz) const { return (tsz >= 64) ? 0 : (1ULL << (64 - tsz)); }

    // Memory attribute decoding helpers
    static core::MemType decode_type(const MAIR::Attr& attr);
    static core::MemAttr decode_attrs(const PTE& pte, const MAIR& mair);
};
} // namespace rtos_sim::arch::aarch64

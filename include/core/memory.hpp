#pragma once

#include "arch_traits.hpp"
#include "cpu_state.hpp"
#include <cstdint>
#include <cstddef>
#include <memory>
#include <vector>
#include <unordered_map>
#include <functional>
#include <mutex>
#include <shared_mutex>
#include <atomic>
#include <cstdlib>

namespace rtos_sim::core {

// Memory region attributes
enum class MemType : uint8_t {
    DEVICE_NGNRNE = 0,  // Device non-Gathering, non-Reordering, No Early write acknowledgement
    DEVICE_NGRE  = 1,   // Device non-Gathering, Reordering, Early write acknowledgement
    DEVICE_GRE   = 2,   // Device Gathering, Reordering, Early write acknowledgement
    NORMAL_NC    = 3,   // Normal Non-cacheable
    NORMAL_WT    = 4,   // Normal Write-Through
    NORMAL_WB    = 5,   // Normal Write-Back
    NORMAL_WBWA  = 6,   // Normal Write-Back Write-Allocate
};

enum class MemAttr : uint16_t {
    NONE          = 0,
    READ          = 1 << 0,
    WRITE         = 1 << 1,
    EXEC          = 1 << 2,
    SECURE        = 1 << 3,
    NON_SECURE    = 1 << 4,
    PRIVILEGED    = 1 << 5,
    USER          = 1 << 6,
    SHAREABLE     = 1 << 7,
    OUTER_SHAREABLE = 1 << 8,
    INNER_SHAREABLE = 1 << 9,
    CACHEABLE     = 1 << 10,
    DEVICE        = 1 << 11,
    GUARDED       = 1 << 12, // PowerPC guarded storage
    ALLOCATE      = 1 << 13, // PPC: allocate on write miss
    CACHE_INHIBIT = 1 << 14, // PPC: cache inhibit
    WRITE_THROUGH = 1 << 15, // PPC: write through
};

inline MemAttr operator|(MemAttr a, MemAttr b) { return MemAttr(static_cast<uint16_t>(a) | static_cast<uint16_t>(b)); }
inline MemAttr operator&(MemAttr a, MemAttr b) { return MemAttr(static_cast<uint16_t>(a) & static_cast<uint16_t>(b)); }
inline MemAttr operator~(MemAttr a) { return MemAttr(~static_cast<uint16_t>(a)); }
inline MemAttr& operator|=(MemAttr& a, MemAttr b) { return a = a | b; }
inline MemAttr& operator&=(MemAttr& a, MemAttr b) { return a = a & b; }

// Explicit conversion to bool for flag checking
inline bool operator!(MemAttr a) { return a == MemAttr::NONE; }

// Memory region descriptor
struct MemRegion {
    uint64_t base_addr = 0;
    uint64_t size = 0;
    MemType type = MemType::NORMAL_WB;
    MemAttr attrs = MemAttr::READ | MemAttr::WRITE | MemAttr::EXEC;
    uint32_t region_id = 0;
    const char* name = nullptr;

    bool contains(uint64_t addr) const {
        return addr >= base_addr && addr < base_addr + size;
    }
    uint64_t end_addr() const { return base_addr + size - 1; }
};

// Memory access result
enum class MemResult : uint8_t {
    OK = 0,
    FAULT_ALIGNMENT = 1,
    FAULT_PERMISSION = 2,
    FAULT_TRANSLATION = 3,
    FAULT_ADDRESS = 4,
    FAULT_SIZE = 5,
    FAULT_BUS = 6,
    FAULT_TIMEOUT = 7,
    FAULT_EXCLUSIVE = 8,
    FAULT_SECURITY = 9,
    DEVICE_ERROR = 10,
};

// Memory access info for timing/statistics
struct MemAccessInfo {
    uint64_t vaddr = 0;
    uint64_t paddr = 0;
    uint64_t cycle = 0;
    uint32_t core_id = 0;
    MemAccessAttrs attrs;
    MemResult result = MemResult::OK;
    uint64_t latency_cycles = 0;
    bool cache_hit = false;
    uint8_t cache_level = 0; // 0=L1, 1=L2, 2=L3, 255=memory
};

// Forward declarations
class MMU;
class CacheHierarchy;
class Device;

// Memory interface - abstracts physical memory, devices, and caches
class MemoryInterface {
public:
    virtual ~MemoryInterface() = default;

    // Raw memory access (bypasses MMU/caches - for DMA, firmware)
    virtual MemResult read_physical(uint64_t paddr, void* data, size_t size, const MemAccessAttrs& attrs) = 0;
    virtual MemResult write_physical(uint64_t paddr, const void* data, size_t size, const MemAccessAttrs& attrs) = 0;

    // Virtual memory access (through MMU)
    virtual MemResult read_virtual(CPUContext* ctx, uint64_t vaddr, void* data, size_t size, const MemAccessAttrs& attrs) = 0;
    virtual MemResult write_virtual(CPUContext* ctx, uint64_t vaddr, const void* data, size_t size, const MemAccessAttrs& attrs) = 0;

    // Atomic operations
    virtual MemResult atomic_cas(CPUContext* ctx, uint64_t vaddr, uint64_t expected, uint64_t desired, uint64_t* result, uint8_t size) = 0;
    virtual MemResult atomic_op(CPUContext* ctx, uint64_t vaddr, std::function<uint64_t(uint64_t)> op, uint64_t* result, uint8_t size) = 0;
    virtual MemResult load_exclusive(CPUContext* ctx, uint64_t vaddr, void* data, size_t size) = 0;
    virtual MemResult store_exclusive(CPUContext* ctx, uint64_t vaddr, const void* data, size_t size, bool* success) = 0;

    // Cache operations
    virtual void invalidate_cache(uint64_t vaddr, size_t size) = 0;
    virtual void clean_cache(uint64_t vaddr, size_t size) = 0;
    virtual void flush_cache(uint64_t vaddr, size_t size) = 0;

    // Memory mapping
    virtual bool map_region(const MemRegion& region) = 0;
    virtual bool unmap_region(uint64_t base_addr) = 0;
    virtual MemRegion* find_region(uint64_t addr) = 0;
    virtual const std::vector<MemRegion>& get_regions() const = 0;

    // Device registration
    virtual bool register_device(std::unique_ptr<Device> device) = 0;
    virtual Device* find_device(uint64_t addr) = 0;

    // Statistics
    virtual void record_access(const MemAccessInfo& info) = 0;
    virtual void get_stats(uint64_t& reads, uint64_t& writes, uint64_t& faults, double& avg_latency) const = 0;
};

// Memory management unit interface
class MMU {
public:
    virtual ~MMU() = default;

    // Translation
    virtual MemResult translate(CPUContext* ctx, uint64_t vaddr, uint64_t* paddr, MemAccessAttrs* attrs) = 0;
    virtual MemResult translate_privileged(uint64_t vaddr, uint64_t* paddr, MemAttr* attrs) = 0;

    // Page table management
    virtual bool map_page(uint64_t vaddr, uint64_t paddr, size_t size, MemAttr attrs) = 0;
    virtual bool unmap_page(uint64_t vaddr, size_t size) = 0;
    virtual bool protect_page(uint64_t vaddr, size_t size, MemAttr new_attrs) = 0;

    // TLB operations
    virtual void invalidate_tlb(uint64_t vaddr, size_t size) = 0;
    virtual void invalidate_tlb_all() = 0;
    virtual void invalidate_tlb_asid(uint16_t asid) = 0;

    // Page table walk (for simulation/debug)
    virtual uint64_t get_ttbr() const = 0;
    virtual void set_ttbr(uint64_t ttbr) = 0;
    virtual uint64_t get_tcr() const = 0;
    virtual void set_tcr(uint64_t tcr) = 0;

    // Address space identifier
    virtual uint16_t get_asid() const = 0;
    virtual void set_asid(uint16_t asid) = 0;

    // Translation regimes (EL0/EL1, EL2, EL3, Secure/Non-secure)
    virtual void set_translation_regime(uint8_t regime) = 0;
    virtual uint8_t get_translation_regime() const = 0;
};

// Cache hierarchy for cycle-accurate timing
class CacheHierarchy {
public:
    struct CacheConfig {
        size_t size = 0;
        size_t line_size = 64;
        size_t associativity = 4;
        uint8_t level = 0; // 1=L1, 2=L2, 3=L3
        bool unified = true; // true = unified I/D, false = split
        uint32_t hit_latency = 1; // cycles
        uint32_t miss_penalty = 10; // cycles to next level
        bool write_back = true;
        bool write_allocate = true;
    };

    struct CacheLine {
        uint64_t tag = 0;
        uint64_t data[8]; // Up to 64 bytes (8x uint64_t)
        bool valid = false;
        bool dirty = false;
        uint32_t lru_counter = 0;
        uint16_t core_id = 0; // For multi-core coherency
    };

    virtual ~CacheHierarchy() = default;

    virtual MemResult access(uint64_t paddr, void* data, size_t size, const MemAccessAttrs& attrs, MemAccessInfo* info) = 0;
    virtual void flush_line(uint64_t paddr) = 0;
    virtual void invalidate_line(uint64_t paddr) = 0;
    virtual void clean_line(uint64_t paddr) = 0;
    virtual void flush_all() = 0;
    virtual void invalidate_all() = 0;

    virtual uint64_t get_hits() const = 0;
    virtual uint64_t get_misses() const = 0;
    virtual uint64_t get_evictions() const = 0;
    virtual double get_hit_rate() const = 0;
};

// Device abstraction for memory-mapped I/O
class Device {
public:
    virtual ~Device() = default;

    virtual const char* get_name() const = 0;
    virtual uint64_t get_base_addr() const = 0;
    virtual uint64_t get_size() const = 0;

    // Device register access
    virtual MemResult read(uint64_t offset, void* data, size_t size) = 0;
    virtual MemResult write(uint64_t offset, const void* data, size_t size) = 0;

    // Device lifecycle
    virtual void reset() = 0;
    virtual void tick(uint64_t cycles) = 0; // Called each cycle for timers, etc.

    // Interrupt generation
    virtual bool has_pending_interrupt() const = 0;
    virtual uint32_t get_interrupt_number() const = 0;
    virtual void acknowledge_interrupt() = 0;

    // Debug
    virtual void dump_registers() const = 0;
};

// Physical memory implementation
//
// RAM is one contiguous block [base, base+size) allocated with calloc, so the OS
// hands out zero pages lazily (a 1GB guest does not cost 1GB of page faults at
// start-up). RAM accesses take a lock-free fast path; anything outside RAM is
// routed to a registered MMIO device or faults with FAULT_ADDRESS.
class PhysicalMemory : public MemoryInterface {
public:
    explicit PhysicalMemory(size_t size_bytes, uint64_t base_addr = 0);
    ~PhysicalMemory() override;

    PhysicalMemory(const PhysicalMemory&) = delete;
    PhysicalMemory& operator=(const PhysicalMemory&) = delete;

    // MemoryInterface implementation
    MemResult read_physical(uint64_t paddr, void* data, size_t size, const MemAccessAttrs& attrs) override;
    MemResult write_physical(uint64_t paddr, const void* data, size_t size, const MemAccessAttrs& attrs) override;
    MemResult read_virtual(CPUContext* ctx, uint64_t vaddr, void* data, size_t size, const MemAccessAttrs& attrs) override;
    MemResult write_virtual(CPUContext* ctx, uint64_t vaddr, const void* data, size_t size, const MemAccessAttrs& attrs) override;

    MemResult atomic_cas(CPUContext* ctx, uint64_t vaddr, uint64_t expected, uint64_t desired, uint64_t* result, uint8_t size) override;
    MemResult atomic_op(CPUContext* ctx, uint64_t vaddr, std::function<uint64_t(uint64_t)> op, uint64_t* result, uint8_t size) override;
    MemResult load_exclusive(CPUContext* ctx, uint64_t vaddr, void* data, size_t size) override;
    MemResult store_exclusive(CPUContext* ctx, uint64_t vaddr, const void* data, size_t size, bool* success) override;

    void invalidate_cache(uint64_t vaddr, size_t size) override;
    void clean_cache(uint64_t vaddr, size_t size) override;
    void flush_cache(uint64_t vaddr, size_t size) override;

    bool map_region(const MemRegion& region) override;
    bool unmap_region(uint64_t base_addr) override;
    MemRegion* find_region(uint64_t addr) override;
    const std::vector<MemRegion>& get_regions() const override;

    bool register_device(std::unique_ptr<Device> device) override;
    Device* find_device(uint64_t addr) override;

    void record_access(const MemAccessInfo& info) override;
    void get_stats(uint64_t& reads, uint64_t& writes, uint64_t& faults, double& avg_latency) const override;

    // RAM geometry
    uint64_t get_ram_base() const { return base_; }
    size_t get_ram_size() const { return size_; }
    const uint8_t* ram_data() const { return ram_.get(); } // host view of [base, base+size)
    bool in_ram(uint64_t paddr, size_t size) const {
        uint64_t off = paddr - base_; // wraps to a huge value when paddr < base_
        return off < size_ && size <= size_ - off;
    }

    // Direct memory access (for loading images, DMA). Addresses are physical.
    uint8_t* get_host_pointer(uint64_t paddr);
    const uint8_t* get_host_pointer(uint64_t paddr) const;

    // Memory initialization
    void zero_memory();
    void fill_pattern(uint64_t addr, size_t size, uint64_t pattern);

private:
    struct FreeDeleter { void operator()(uint8_t* p) const noexcept { std::free(p); } };
    std::unique_ptr<uint8_t[], FreeDeleter> ram_;
    uint64_t base_ = 0;
    size_t size_ = 0;

    std::vector<MemRegion> regions_;
    std::vector<std::unique_ptr<Device>> devices_;
    mutable std::shared_mutex regions_mutex_;

    // Statistics. The run loop is single-threaded, so a relaxed load+store
    // (a plain mov on x86/ARM) is used instead of a locked read-modify-write.
    static void bump(std::atomic<uint64_t>& c, uint64_t n = 1) {
        c.store(c.load(std::memory_order_relaxed) + n, std::memory_order_relaxed);
    }
    std::atomic<uint64_t> read_count_{0};
    std::atomic<uint64_t> write_count_{0};
    std::atomic<uint64_t> fault_count_{0};
    std::atomic<uint64_t> total_latency_{0};

    // Exclusive access monitors (one per core)
    struct ExclusiveMonitor {
        uint64_t address = 0;
        uint8_t size = 0;
        bool active = false;
    };
    static constexpr size_t MAX_MONITORS = 256;
    std::vector<ExclusiveMonitor> exclusive_monitors_;
    std::atomic<uint32_t> active_monitors_{0};
    mutable std::mutex monitor_mutex_;

    MemResult device_access(uint64_t paddr, void* data, size_t size, bool is_write);
    MemResult raw_read(uint64_t paddr, void* data, size_t size);
    MemResult raw_write(uint64_t paddr, const void* data, size_t size);
    void clear_monitors_locked(uint64_t paddr, size_t size);
    static uint32_t monitor_index(const CPUContext* ctx);
};

} // namespace rtos_sim::core
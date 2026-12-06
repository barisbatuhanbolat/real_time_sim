#include "core/memory.hpp"
#include "core/cpu_state.hpp"
#include <cstring>
#include <cstdlib>
#include <algorithm>
#include <new>
#include <shared_mutex>

namespace rtos_sim::core {

PhysicalMemory::PhysicalMemory(size_t size_bytes, uint64_t base_addr)
    : ram_(static_cast<uint8_t*>(std::calloc(size_bytes ? size_bytes : 1, 1))),
      base_(base_addr), size_(size_bytes) {
    if (!ram_) throw std::bad_alloc();

    MemRegion ram_region;
    ram_region.base_addr = base_addr;
    ram_region.size = size_bytes;
    ram_region.type = MemType::NORMAL_WB;
    ram_region.attrs = MemAttr::READ | MemAttr::WRITE | MemAttr::EXEC | MemAttr::CACHEABLE | MemAttr::SHAREABLE;
    ram_region.region_id = 0;
    ram_region.name = "RAM";
    regions_.push_back(ram_region);

    exclusive_monitors_.resize(MAX_MONITORS);
}

PhysicalMemory::~PhysicalMemory() = default;

// ---------------------------------------------------------------------------
// Raw access helpers (no statistics, no monitor bookkeeping)
// ---------------------------------------------------------------------------

MemResult PhysicalMemory::device_access(uint64_t paddr, void* data, size_t size, bool is_write) {
    Device* dev = nullptr;
    {
        std::shared_lock<std::shared_mutex> lock(regions_mutex_);
        dev = find_device(paddr);
    }
    if (!dev) return MemResult::FAULT_ADDRESS;
    uint64_t offset = paddr - dev->get_base_addr();
    if (size > dev->get_size() - offset) return MemResult::FAULT_ADDRESS;
    return is_write ? dev->write(offset, data, size) : dev->read(offset, data, size);
}

MemResult PhysicalMemory::raw_read(uint64_t paddr, void* data, size_t size) {
    if (in_ram(paddr, size)) {
        std::memcpy(data, ram_.get() + (paddr - base_), size);
        return MemResult::OK;
    }
    return device_access(paddr, data, size, false);
}

MemResult PhysicalMemory::raw_write(uint64_t paddr, const void* data, size_t size) {
    if (in_ram(paddr, size)) {
        std::memcpy(ram_.get() + (paddr - base_), data, size);
        return MemResult::OK;
    }
    return device_access(paddr, const_cast<void*>(data), size, true);
}

// ---------------------------------------------------------------------------
// Physical access
// ---------------------------------------------------------------------------

MemResult PhysicalMemory::read_physical(uint64_t paddr, void* data, size_t size, const MemAccessAttrs& attrs) {
    bump(read_count_);
    if (attrs.alignment > 1 && (paddr & (attrs.alignment - 1)) != 0) {
        bump(fault_count_);
        return MemResult::FAULT_ALIGNMENT;
    }
    // Fast path: RAM is always RWX at the physical level (permissions are the MMU's job)
    if (in_ram(paddr, size)) [[likely]] {
        std::memcpy(data, ram_.get() + (paddr - base_), size);
        return MemResult::OK;
    }
    MemResult r = device_access(paddr, data, size, false);
    if (r != MemResult::OK) bump(fault_count_);
    return r;
}

MemResult PhysicalMemory::write_physical(uint64_t paddr, const void* data, size_t size, const MemAccessAttrs& attrs) {
    bump(write_count_);
    if (attrs.alignment > 1 && (paddr & (attrs.alignment - 1)) != 0) {
        bump(fault_count_);
        return MemResult::FAULT_ALIGNMENT;
    }
    if (in_ram(paddr, size)) [[likely]] {
        std::memcpy(ram_.get() + (paddr - base_), data, size);
        // A plain store to a monitored location clears other cores' reservations
        if (active_monitors_.load(std::memory_order_relaxed) != 0) [[unlikely]] {
            std::lock_guard<std::mutex> lock(monitor_mutex_);
            clear_monitors_locked(paddr, size);
        }
        return MemResult::OK;
    }
    MemResult r = device_access(paddr, const_cast<void*>(data), size, true);
    if (r != MemResult::OK) bump(fault_count_);
    return r;
}

// No MMU is attached to plain physical memory: virtual == physical.
// Architectures with paging translate before calling the *_physical API.
MemResult PhysicalMemory::read_virtual(CPUContext* ctx, uint64_t vaddr, void* data, size_t size, const MemAccessAttrs& attrs) {
    return read_physical(vaddr, data, size, attrs);
}

MemResult PhysicalMemory::write_virtual(CPUContext* ctx, uint64_t vaddr, const void* data, size_t size, const MemAccessAttrs& attrs) {
    return write_physical(vaddr, data, size, attrs);
}

// ---------------------------------------------------------------------------
// Atomics and exclusive monitors
// ---------------------------------------------------------------------------

uint32_t PhysicalMemory::monitor_index(const CPUContext* ctx) {
    uint32_t id = ctx ? ctx->get_core_id() : 0;
    return id < MAX_MONITORS ? id : 0;
}

void PhysicalMemory::clear_monitors_locked(uint64_t paddr, size_t size) {
    for (auto& m : exclusive_monitors_) {
        if (m.active && paddr < m.address + m.size && m.address < paddr + size) {
            m.active = false;
            active_monitors_.fetch_sub(1, std::memory_order_relaxed);
        }
    }
}

MemResult PhysicalMemory::atomic_cas(CPUContext* ctx, uint64_t vaddr, uint64_t expected, uint64_t desired, uint64_t* result, uint8_t size) {
    if (size == 0 || size > 8) return MemResult::FAULT_SIZE;
    std::lock_guard<std::mutex> lock(monitor_mutex_);

    uint64_t current = 0;
    MemResult res = raw_read(vaddr, &current, size);
    if (res != MemResult::OK) { bump(fault_count_); return res; }
    bump(read_count_);
    if (result) *result = current;

    uint64_t mask = size == 8 ? ~0ULL : ((1ULL << (size * 8)) - 1);
    if ((current & mask) == (expected & mask)) {
        res = raw_write(vaddr, &desired, size);
        if (res == MemResult::OK) {
            bump(write_count_);
            clear_monitors_locked(vaddr, size);
        }
        return res;
    }
    return MemResult::OK; // CAS failed but no error
}

MemResult PhysicalMemory::atomic_op(CPUContext* ctx, uint64_t vaddr, std::function<uint64_t(uint64_t)> op, uint64_t* result, uint8_t size) {
    if (size == 0 || size > 8) return MemResult::FAULT_SIZE;
    std::lock_guard<std::mutex> lock(monitor_mutex_);

    uint64_t current = 0;
    MemResult res = raw_read(vaddr, &current, size);
    if (res != MemResult::OK) { bump(fault_count_); return res; }
    bump(read_count_);

    uint64_t new_value = op(current);
    if (result) *result = current;

    res = raw_write(vaddr, &new_value, size);
    if (res == MemResult::OK) {
        bump(write_count_);
        clear_monitors_locked(vaddr, size);
    }
    return res;
}

MemResult PhysicalMemory::load_exclusive(CPUContext* ctx, uint64_t vaddr, void* data, size_t size) {
    std::lock_guard<std::mutex> lock(monitor_mutex_);

    MemResult res = raw_read(vaddr, data, size);
    if (res != MemResult::OK) { bump(fault_count_); return res; }
    bump(read_count_);

    auto& m = exclusive_monitors_[monitor_index(ctx)];
    if (!m.active) active_monitors_.fetch_add(1, std::memory_order_relaxed);
    m.address = vaddr;
    m.size = static_cast<uint8_t>(size);
    m.active = true;
    return MemResult::OK;
}

MemResult PhysicalMemory::store_exclusive(CPUContext* ctx, uint64_t vaddr, const void* data, size_t size, bool* success) {
    std::lock_guard<std::mutex> lock(monitor_mutex_);

    auto& m = exclusive_monitors_[monitor_index(ctx)];
    bool ok = m.active && m.address == vaddr && m.size == size;

    if (!ok) {
        if (m.active) {
            m.active = false;
            active_monitors_.fetch_sub(1, std::memory_order_relaxed);
        }
        if (success) *success = false;
        return MemResult::OK;
    }

    MemResult res = raw_write(vaddr, data, size);
    if (res == MemResult::OK) bump(write_count_); else bump(fault_count_);
    // Clears this core's monitor and any other core's reservation on the same granule
    clear_monitors_locked(vaddr, size);
    if (success) *success = (res == MemResult::OK);
    return res;
}

void PhysicalMemory::invalidate_cache(uint64_t vaddr, size_t size) {
    // No cache model attached to plain physical memory
}

void PhysicalMemory::clean_cache(uint64_t vaddr, size_t size) {
}

void PhysicalMemory::flush_cache(uint64_t vaddr, size_t size) {
}

// ---------------------------------------------------------------------------
// Regions and devices
// ---------------------------------------------------------------------------

bool PhysicalMemory::map_region(const MemRegion& region) {
    std::unique_lock<std::shared_mutex> lock(regions_mutex_);

    for (const auto& existing : regions_) {
        if (region.base_addr < existing.base_addr + existing.size &&
            region.base_addr + region.size > existing.base_addr) {
            return false; // Overlap
        }
    }

    regions_.push_back(region);
    std::sort(regions_.begin(), regions_.end(),
              [](const MemRegion& a, const MemRegion& b) { return a.base_addr < b.base_addr; });
    return true;
}

bool PhysicalMemory::unmap_region(uint64_t base_addr) {
    std::unique_lock<std::shared_mutex> lock(regions_mutex_);

    auto it = std::find_if(regions_.begin(), regions_.end(),
                           [base_addr](const MemRegion& r) { return r.base_addr == base_addr; });
    if (it != regions_.end()) {
        regions_.erase(it);
        return true;
    }
    return false;
}

MemRegion* PhysicalMemory::find_region(uint64_t addr) {
    std::shared_lock<std::shared_mutex> lock(regions_mutex_);
    for (auto& region : regions_) {
        if (region.contains(addr)) return &region;
    }
    return nullptr;
}

const std::vector<MemRegion>& PhysicalMemory::get_regions() const {
    return regions_;
}

bool PhysicalMemory::register_device(std::unique_ptr<Device> device) {
    if (!device) return false;
    std::unique_lock<std::shared_mutex> lock(regions_mutex_);

    uint64_t base = device->get_base_addr();
    uint64_t size = device->get_size();

    for (const auto& region : regions_) {
        if (base < region.base_addr + region.size && base + size > region.base_addr) {
            return false;
        }
    }

    MemRegion dev_region;
    dev_region.base_addr = base;
    dev_region.size = size;
    dev_region.type = MemType::DEVICE_NGNRNE;
    dev_region.attrs = MemAttr::READ | MemAttr::WRITE | MemAttr::DEVICE;
    dev_region.region_id = static_cast<uint32_t>(regions_.size());
    dev_region.name = device->get_name();
    regions_.push_back(dev_region);

    devices_.push_back(std::move(device));
    return true;
}

// Caller holds regions_mutex_ (shared) or is single-threaded
Device* PhysicalMemory::find_device(uint64_t addr) {
    for (auto& device : devices_) {
        uint64_t base = device->get_base_addr();
        if (addr - base < device->get_size()) return device.get();
    }
    return nullptr;
}

// ---------------------------------------------------------------------------
// Statistics and host access
// ---------------------------------------------------------------------------

void PhysicalMemory::record_access(const MemAccessInfo& info) {
    bump(total_latency_, info.latency_cycles);
}

void PhysicalMemory::get_stats(uint64_t& reads, uint64_t& writes, uint64_t& faults, double& avg_latency) const {
    reads = read_count_.load(std::memory_order_relaxed);
    writes = write_count_.load(std::memory_order_relaxed);
    faults = fault_count_.load(std::memory_order_relaxed);
    uint64_t total = reads + writes;
    avg_latency = total ? static_cast<double>(total_latency_.load(std::memory_order_relaxed)) / total : 0.0;
}

uint8_t* PhysicalMemory::get_host_pointer(uint64_t paddr) {
    return in_ram(paddr, 1) ? ram_.get() + (paddr - base_) : nullptr;
}

const uint8_t* PhysicalMemory::get_host_pointer(uint64_t paddr) const {
    return in_ram(paddr, 1) ? ram_.get() + (paddr - base_) : nullptr;
}

void PhysicalMemory::zero_memory() {
    std::memset(ram_.get(), 0, size_);
}

void PhysicalMemory::fill_pattern(uint64_t addr, size_t size, uint64_t pattern) {
    if (!in_ram(addr, size)) return;
    uint8_t* ptr = ram_.get() + (addr - base_);
    for (size_t i = 0; i < size; i += 8) {
        size_t chunk = std::min<size_t>(8, size - i);
        std::memcpy(ptr + i, &pattern, chunk);
    }
}

} // namespace rtos_sim::core

// x86-64 machine: memory, device maps, decoded-block cache and the run loop.

#include "x86_ahci.hpp"
#include "x86_nic.hpp"
#include "x86_devices.hpp"
#include "x86_decoder.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdlib>
#include <fstream>
#include <thread>
#include <sys/mman.h>

namespace rtos_sim::x86 {

namespace {

constexpr uint64_t LAPIC_BASE = 0xFEE00000ull;
constexpr uint64_t IOAPIC_BASE = 0xFEC00000ull;
constexpr uint64_t HPET_BASE = 0xFED00000ull;
constexpr uint64_t RCBA_BASE = 0xFED1C000ull;

inline uint64_t mul_div(uint64_t a, uint64_t b, uint64_t c) {
    return static_cast<uint64_t>(static_cast<u128>(a) * b / c);
}

inline uint64_t mul_div_ceil(uint64_t a, uint64_t b, uint64_t c) {
    const u128 p = static_cast<u128>(a) * b;
    return static_cast<uint64_t>((p + c - 1) / c);
}

} // namespace

// ===========================================================================
// Construction

Machine::Machine(const BoardConfig& cfg) : cfg_(cfg) {
    if (cfg_.num_cores == 0) cfg_.num_cores = 1;
    if (cfg_.num_cores > 64) cfg_.num_cores = 64;
    if (cfg_.tsc_hz == 0) cfg_.tsc_hz = 2000000000ull;
    if (cfg_.quantum == 0) cfg_.quantum = 20000;
    if (cfg_.nic == "auto") cfg_.nic = cfg_.profile == "desktop" ? "igb" : "e1000";   // what each board carries

    // RAM below the 32-bit PCI hole (max 2 GiB, like QEMU q35) and above 4 GiB
    low_ram_ = std::min<uint64_t>(cfg_.ram_size, 0x80000000ull);
    high_ram_ = cfg_.ram_size - low_ram_;
    ram_alloc_ = static_cast<size_t>(low_ram_ + high_ram_);
    void* p = mmap(nullptr, ram_alloc_, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    if (p == MAP_FAILED) {
        p = std::calloc(1, ram_alloc_);
        if (!p) throw std::bad_alloc();
        ram_alloc_ = 0;   // marks calloc
    }
    ram_ = static_cast<uint8_t*>(p);
    const size_t pages = static_cast<size_t>((low_ram_ + high_ram_) >> 12);
    code_page_.assign(pages, 0);
    page_gen_.assign(pages, 0);
    block_hash_.assign(1u << BLOCK_HASH_BITS, nullptr);
    io_map_.assign(65536, IoSlot{});

    for (uint32_t i = 0; i < cfg_.num_cores; ++i) {
        auto c = std::make_unique<Cpu>();
        c->id = static_cast<int>(i);
        c->apic_id = i;
        c->m = this;
        tlbs_.push_back(std::make_unique<TlbSet>());
        c->tlb_kernel = tlbs_.back().get();
        tlbs_.push_back(std::make_unique<TlbSet>());
        c->tlb_user = tlbs_.back().get();
        jmp_caches_.push_back(std::make_unique<JmpCacheEntry[]>(JMP_CACHE_SIZE));
        c->jmp_cache = jmp_caches_.back().get();
        c->tlb = c->tlb_kernel;
        cpus_.push_back(std::move(c));
    }
    build_devices();
    for (auto& c : cpus_) c->reset(c->id == 0);
}

Machine::~Machine() {
    if (com1_) com1_->flush();
    if (ram_) {
        if (ram_alloc_) munmap(ram_, ram_alloc_);
        else std::free(ram_);
    }
}

void Machine::build_devices() {
    for (auto& c : cpus_) {
        lapics_.push_back(std::make_unique<LocalApic>(*this, *c));
        c->lapic = lapics_.back().get();
        add_timed(lapics_.back().get());
    }
    ioapic_ = std::make_unique<IoApic>(*this);
    map_mmio(IOAPIC_BASE, 0x1000, ioapic_.get());

    pic_ = std::make_unique<Pic8259>(*this);
    map_io(0x20, 2, pic_.get());
    map_io(0xA0, 2, pic_.get());
    map_io(0x4D0, 2, pic_.get());

    pit_ = std::make_unique<Pit8254>(*this);
    map_io(0x40, 4, pit_.get());
    map_io(0x61, 1, pit_.get());
    add_timed(pit_.get());

    rtc_ = std::make_unique<CmosRtc>(*this);
    map_io(0x70, 2, rtc_.get());

    com1_ = std::make_unique<Uart16550>(*this, 4, cfg_.serial_log, cfg_.serial_stdin);
    map_io(0x3F8, 8, com1_.get());
    add_timed(com1_.get());
    if (!cfg_.serial_wait_for.empty()) com1_->hold_input_until(cfg_.serial_wait_for);
    if (!cfg_.serial_input.empty()) com1_->inject(cfg_.serial_input);

    pci_ = std::make_unique<PciHost>(*this, platform_info_valid());
    map_io(0xCF8, 8, pci_.get());
    ecam_ = std::make_unique<PciEcam>(*pci_);
    map_mmio(ECAM_BASE, 256ull << 20, ecam_.get());

    acpi_ = std::make_unique<AcpiPm>(*this);
    map_io(0x600, 0x80, acpi_.get());

    rcba_ = std::make_unique<RegisterFile>("rcba", 0x4000);
    map_mmio(RCBA_BASE, 0x4000, rcba_.get());

    ahci_ = std::make_unique<AhciHba>(*this);   // mapped when the guest programs BAR5
    ahci_->set_pci_function(pci_->find(0xFA));   // 00:1f.2
    add_timed(ahci_.get());
    if (cfg_.cdrom) ahci_->attach_cdrom(2);      // q35 default: empty DVD drive on port 2

    if (cfg_.hpet || platform_info_valid()) {
        hpet_ = std::make_unique<Hpet>(*this);
        map_mmio(HPET_BASE, 0x400, hpet_.get());
        add_timed(hpet_.get());
    }

    misc_ = std::make_unique<MiscPorts>(*this);
    for (uint16_t port : {0x80, 0x92, 0x60, 0x64, 0x402, 0xE9}) map_io(port, 1, misc_.get());
}

// ===========================================================================
// Time

uint64_t Machine::cycles_to_ns(uint64_t cycles) const { return mul_div(cycles, 1000000000ull, cfg_.tsc_hz); }
uint64_t Machine::ns_to_cycles(uint64_t ns) const { return mul_div(ns, cfg_.tsc_hz, 1000000000ull); }
uint64_t Machine::ticks_at(uint64_t cycles, uint64_t hz) const { return mul_div(cycles, hz, cfg_.tsc_hz); }
uint64_t Machine::cycle_of_tick(uint64_t ticks, uint64_t hz) const { return mul_div_ceil(ticks, cfg_.tsc_hz, hz); }

// ===========================================================================
// Physical memory

bool Machine::phys_read(uint64_t phys, void* dst, size_t n) {
    uint8_t* out = static_cast<uint8_t*>(dst);
    bool ok = true;
    while (n) {
        const size_t chunk = std::min<size_t>(n, 0x1000 - (phys & 0xFFF));
        if (const uint8_t* h = ram_ptr(phys)) std::memcpy(out, h, chunk);
        else {
            std::memset(out, 0xFF, chunk);
            ok = false;
        }
        out += chunk;
        phys += chunk;
        n -= chunk;
    }
    return ok;
}

bool Machine::phys_write(uint64_t phys, const void* src, size_t n) {
    const uint8_t* in = static_cast<const uint8_t*>(src);
    bool ok = true;
    while (n) {
        const size_t chunk = std::min<size_t>(n, 0x1000 - (phys & 0xFFF));
        if (uint8_t* h = ram_ptr(phys)) {
            const uint32_t idx = ram_page_index(phys);
            if (code_page_[idx]) invalidate_code_page(idx);
            std::memcpy(h, in, chunk);
        } else {
            ok = false;
        }
        in += chunk;
        phys += chunk;
        n -= chunk;
    }
    return ok;
}

uint64_t Machine::phys_read_u64(uint64_t phys) {
    if ((phys & 0xFFF) <= 0xFF8) {
        if (const uint8_t* h = ram_ptr(phys)) {
            uint64_t v;
            std::memcpy(&v, h, 8);
            return v;
        }
        return 0;   // page tables outside RAM read as not present
    }
    uint64_t v = 0;
    phys_read(phys, &v, 8);
    return v;
}

void Machine::phys_write_u64(uint64_t phys, uint64_t v) { phys_write(phys, &v, 8); }

void Machine::invalidate_code_page(uint32_t idx) {
    code_page_[idx] = 0;
    ++page_gen_[idx];
    ++stat_block_invalidations;
}

// ===========================================================================
// I/O dispatch

void Machine::map_io(uint16_t base, uint16_t count, Device* dev) {
    for (uint32_t p = base; p < static_cast<uint32_t>(base) + count && p < 65536; ++p) io_map_[p].dev = dev;
}

void Machine::map_mmio(uint64_t base, uint64_t size, Device* dev) {
    mmio_.push_back(MmioRegion{base, size, dev});
}

void Machine::remap_mmio(Device* dev, uint64_t base, uint64_t size) {
    mmio_.erase(std::remove_if(mmio_.begin(), mmio_.end(), [dev](const MmioRegion& r) { return r.dev == dev; }), mmio_.end());
    if (base) map_mmio(base, size, dev);
}

void Machine::remap_io(Device* dev, uint32_t base, uint32_t count) {
    for (auto& slot : io_map_)
        if (slot.dev == dev) slot.dev = nullptr;
    if (base && base + count <= 65536) map_io(static_cast<uint16_t>(base), static_cast<uint16_t>(count), dev);
}

void Machine::note_unknown(const char* what, uint64_t addr, int size, bool write, uint64_t value) {
    if (!cfg_.trace_unknown_io && cfg_.verbose < 1) return;
    const uint64_t key = (addr << 1) | (what[0] == 'p' ? 1 : 0);
    const bool seen = std::find(unknown_seen_.begin(), unknown_seen_.end(), key) != unknown_seen_.end();
    if (seen && cfg_.verbose < 3) return;
    if (!seen) unknown_seen_.push_back(key);
    const Cpu* c = current_cpu_;
    std::fprintf(stderr, "[x86] unhandled %s %s 0x%" PRIx64 " size %d", what, write ? "write" : "read", addr, size);
    if (write) std::fprintf(stderr, " value 0x%" PRIx64, value);
    if (c) std::fprintf(stderr, " (cpu%d rip 0x%" PRIx64 ")", c->id, c->ip_start);
    std::fprintf(stderr, "\n");
}

uint64_t Machine::mmio_read(Cpu* cpu, uint64_t phys, int size) {
    if ((phys & ~0xFFFull) == LAPIC_BASE && cpu) return cpu->lapic->read(cpu, phys & 0xFFF, size);
    for (const auto& r : mmio_)
        if (phys - r.base < r.size) return r.dev->read(cpu, phys - r.base, size);
    note_unknown("mmio", phys, size, false, 0);
    return mask_for(size);
}

void Machine::mmio_write(Cpu* cpu, uint64_t phys, int size, uint64_t value) {
    if ((phys & ~0xFFFull) == LAPIC_BASE && cpu) {
        cpu->lapic->write(cpu, phys & 0xFFF, size, value);
        return;
    }
    for (const auto& r : mmio_) {
        if (phys - r.base < r.size) {
            r.dev->write(cpu, phys - r.base, size, value);
            return;
        }
    }
    note_unknown("mmio", phys, size, true, value);
}

uint32_t Machine::io_read(Cpu* cpu, uint16_t port, int size) {
    if (Device* d = io_map_[port].dev) {
        if (size == 1 || d->wide_io()) return static_cast<uint32_t>(d->read(cpu, port, size));
        // wide access to a byte-wide device: split
        uint32_t v = 0;
        for (int k = 0; k < size; ++k) {
            Device* dk = io_map_[static_cast<uint16_t>(port + k)].dev;
            const uint32_t b = dk ? static_cast<uint32_t>(dk->read(cpu, static_cast<uint16_t>(port + k), 1)) & 0xFF : 0xFF;
            v |= b << (8 * k);
        }
        return v;
    }
    note_unknown("port", port, size, false, 0);
    return static_cast<uint32_t>(mask_for(size));
}

void Machine::io_write(Cpu* cpu, uint16_t port, int size, uint32_t value) {
    if (cpu && cpu->sw_on) cpu->note_store(0xFFFF000000000000ull | port, value, static_cast<uint64_t>(size));
    if (Device* d = io_map_[port].dev) {
        if (size == 1 || d->wide_io()) {
            d->write(cpu, port, size, value);
            return;
        }
        for (int k = 0; k < size; ++k) {
            Device* dk = io_map_[static_cast<uint16_t>(port + k)].dev;
            if (dk) dk->write(cpu, static_cast<uint16_t>(port + k), 1, (value >> (8 * k)) & 0xFF);
        }
        return;
    }
    note_unknown("port", port, size, true, value);
}

// ===========================================================================
// Interrupt routing

void Machine::set_irq(uint32_t irq, bool level) {
    if (irq < 16) {
        pic_->set_irq(static_cast<int>(irq), level);
        ioapic_->set_irq(irq == 0 ? 2 : irq, level);
    } else {
        ioapic_->set_irq(irq, level);
    }
}

void Machine::set_pci_intx(uint32_t gsi, uint32_t source, bool level) {
    if (gsi >= 24) return;
    const uint32_t before = intx_sources_[gsi];
    if (level) intx_sources_[gsi] |= 1u << source;
    else intx_sources_[gsi] &= ~(1u << source);
    if ((before != 0) != (intx_sources_[gsi] != 0)) set_irq(gsi, intx_sources_[gsi] != 0);
}

void Machine::pulse_irq(uint32_t irq) {
    set_irq(irq, true);
    set_irq(irq, false);
}

// MSI write: address 0xFEExxxxx carries the destination (bits 19:12) and the
// destination mode (bit 2); data carries vector, delivery mode and trigger.
void Machine::send_msi(uint64_t addr, uint32_t data) {
    if ((addr & 0xFFF00000ull) != 0xFEE00000ull) {
        note_unknown("msi", addr, 4, true, data);
        return;
    }
    ++stat_interrupts;
    deliver_apic_message(static_cast<uint32_t>((addr >> 12) & 0xFF), (addr & 4) != 0,
                         static_cast<uint8_t>((data >> 8) & 7), static_cast<uint8_t>(data & 0xFF),
                         (data & 0x8000) != 0, 0, nullptr);
    kick();
}

void Machine::deliver_apic_message(uint32_t dest, bool logical, uint8_t delivery, uint8_t vector,
                                   bool level_trigger, uint32_t shorthand, Cpu* source) {
    bool delivered_lowest = false;
    for (auto& cp : cpus_) {
        Cpu& c = *cp;
        LocalApic& l = *c.lapic;
        bool match;
        switch (shorthand) {
        case 1: match = &c == source; break;
        case 2: match = true; break;
        case 3: match = &c != source; break;
        default:
            if (!logical) match = (dest == 0xFF) || (l.id() == (dest & 0xFF));
            else match = l.matches_logical(static_cast<uint8_t>(dest));
            break;
        }
        if (!match) continue;
        switch (delivery) {
        case 0:
            l.accept(vector, level_trigger);
            break;
        case 1:   // lowest priority: first matching core
            if (delivered_lowest) break;
            l.accept(vector, level_trigger);
            delivered_lowest = true;
            break;
        case 4:
            c.nmi_pending = true;
            break;
        case 5:
            c.init_pending = true;
            break;
        case 6:
            if (c.wait_sipi && c.sipi_vector < 0) c.sipi_vector = vector;
            break;
        case 7:
            l.accept(pic_->ack(), false);
            break;
        default:   // SMI and reserved modes are ignored
            break;
        }
    }
    kick();
}

void Machine::eoi_broadcast(uint8_t vector) { ioapic_->eoi(vector); }

// ===========================================================================
// Decoded blocks

Block* Machine::alloc_block() {
    if (blocks_used_ % BLOCK_CHUNK == 0 && blocks_used_ / BLOCK_CHUNK >= block_chunks_.size())
        block_chunks_.push_back(std::make_unique<Block[]>(BLOCK_CHUNK));
    Block* b = &block_chunks_[blocks_used_ / BLOCK_CHUNK][blocks_used_ % BLOCK_CHUNK];
    ++blocks_used_;
    *b = Block{};
    return b;
}

Insn* Machine::alloc_insns(uint32_t n) {
    if (insn_chunks_.empty() || insns_used_ + n > INSN_CHUNK) {
        insn_chunks_.push_back(std::make_unique<Insn[]>(INSN_CHUNK));
        insns_used_ = 0;
    }
    Insn* p = &insn_chunks_.back()[insns_used_];
    insns_used_ += n;
    insns_total_ += n;
    return p;
}

void Machine::flush_all_blocks() {
    std::fill(block_hash_.begin(), block_hash_.end(), nullptr);
    block_chunks_.clear();
    insn_chunks_.clear();
    blocks_used_ = insns_used_ = insns_total_ = 0;
    for (auto& c : cpus_)
        for (uint32_t k = 0; k < JMP_CACHE_SIZE; ++k) c->jmp_cache[k].block = nullptr;
    ++stat_block_flushes;
}

static inline uint32_t block_hash(uint64_t phys, uint32_t mode) {
    const uint64_t h = (phys ^ (phys >> 16) ^ (static_cast<uint64_t>(mode) << 7)) * 0x9E3779B97F4A7C15ull;
    return static_cast<uint32_t>(h >> (64 - 16));
}

Block* Machine::decode_block(Cpu& c, uint64_t phys, const uint8_t* host, uint32_t mode, Block* reuse) {
    const uint32_t idx = ram_page_index(phys);
    if (!code_page_[idx]) {
        code_page_[idx] = 1;
        for (auto& cp : cpus_) cp->flush_tlb_writes();
    }
    Insn tmp[Block::MAX_INSNS];
    uint32_t n = 0;
    uint32_t off = static_cast<uint32_t>(phys & 0xFFF);
    const uint8_t* p = host;
    while (n < Block::MAX_INSNS) {
        const size_t avail = 0x1000 - off;
        const DecodeStatus st = decode_insn(p, avail, mode, tmp[n]);
        if (st == DecodeStatus::NeedMore) break;
        if (st == DecodeStatus::Invalid) {
            tmp[n] = Insn{};
            tmp[n].fn = &ops::ud;
            tmp[n].len = 1;
            tmp[n].flags = IF_TERM;
        }
        off += tmp[n].len;
        p += tmp[n].len;
        ++n;
        if (tmp[n - 1].flags & IF_TERM) break;
        if (off >= 0x1000) break;
    }
    if (n == 0) return nullptr;

    if (insns_total_ + n > MAX_CACHED_INSNS) {
        flush_all_blocks();
        reuse = nullptr;
    }
    Block* b = reuse;
    if (!b) {
        b = alloc_block();
        b->phys = phys;
        b->mode_key = mode;
        const uint32_t h = block_hash(phys, mode);
        b->hash_next = block_hash_[h];
        block_hash_[h] = b;
    }
    b->insns = alloc_insns(n);
    std::memcpy(static_cast<void*>(b->insns), tmp, sizeof(Insn) * n);
    b->n = n;
    b->spin = cfg_.spin_yield ? static_cast<uint8_t>(classify_spin_loop(b->insns, n)) : 0;
    b->page_gen = page_gen_[idx];
    b->ram_page = idx;
    ++stat_blocks_decoded;
    (void)c;
    return b;
}

Block* Machine::decode_crossing(Cpu& c, uint64_t la) {
    uint8_t buf[16] = {};
    const size_t first = 0x1000 - (la & 0xFFF);
    uint64_t phys;
    const uint8_t* h1 = c.fetch_ptr(la, phys);
    std::memcpy(buf, h1, first);
    const uint8_t* h2 = c.fetch_ptr(la + first, phys);
    if (!h2) {
        std::fprintf(stderr, "[x86] cpu%d: instruction fetch from non-RAM address 0x%" PRIx64 "\n", c.id, phys);
        raise_fault(EX_MC);
    }
    std::memcpy(buf + first, h2, 15 - first);
    if (decode_insn(buf, 15, c.mode, scratch_insn_) != DecodeStatus::Ok) {
        scratch_insn_ = Insn{};
        scratch_insn_.fn = &ops::ud;
        scratch_insn_.len = 1;
    }
    scratch_insn_.flags |= IF_TERM;
    scratch_block_.n = 1;
    scratch_block_.insns = &scratch_insn_;
    return &scratch_block_;
}

Block* Machine::get_block(Cpu& c) {
    const uint64_t la = c.rip + c.segbase[SEG_CS];
    const uint32_t mk = c.mode | (c.cpl == 3 ? 0x100u : 0u);
    JmpCacheEntry& je = c.jmp_cache[(la ^ (la >> JMP_CACHE_BITS)) & (JMP_CACHE_SIZE - 1)];
    if (X86_LIKELY(je.key == la && je.mode == mk && je.block && je.block->page_gen == page_gen_[je.block->ram_page]))
        return je.block;

    uint64_t phys;
    const uint8_t* host = c.fetch_ptr(la, phys);
    if (!host) {
        std::fprintf(stderr, "[x86] cpu%d: instruction fetch from non-RAM address 0x%" PRIx64 " (rip 0x%" PRIx64 ")\n",
                     c.id, phys, c.rip);
        raise_fault(EX_MC);
    }
    const uint32_t idx = ram_page_index(phys);
    Block* b = block_hash_[block_hash(phys, c.mode)];
    while (b && !(b->phys == phys && b->mode_key == c.mode)) b = b->hash_next;
    if (!b || b->page_gen != page_gen_[idx] || !code_page_[idx]) {
        b = decode_block(c, phys, host, c.mode, b);
        if (!b) return decode_crossing(c, la);
    }
    je.key = la;
    je.mode = mk;
    je.block = b;
    return b;
}

// ===========================================================================
// Interrupts, faults, INIT/SIPI

void Machine::do_init(Cpu& c) {
    if (c.id == 0) {
        request_reset("INIT IPI to the bootstrap processor");
        return;
    }
    const uint64_t cyc = c.cycles, ic = c.icount;
    c.reset(false);
    c.cycles = cyc;
    c.icount = ic;
    c.lapic->reset(false);
    c.wait_sipi = true;
    c.sipi_vector = -1;
}

void Machine::start_ap(Cpu& c, uint8_t vector) {
    const uint64_t cyc = c.cycles, ic = c.icount;
    c.reset(false);
    c.cycles = cyc;
    c.icount = ic;
    c.wait_sipi = false;
    c.halted = false;
    c.seg[SEG_CS].sel = static_cast<uint16_t>(vector << 8);
    c.seg[SEG_CS].base = static_cast<uint64_t>(vector) << 12;
    c.seg[SEG_CS].limit = 0xFFFF;
    c.seg[SEG_CS].attr = 0x9B;
    c.rip = 0;
    c.update_mode();
    if (cfg_.verbose) std::fprintf(stderr, "[x86] cpu%d: started by SIPI at 0x%x\n", c.id, vector << 12);
}

void Machine::check_interrupts(Cpu& c) {
    if (c.init_pending) {
        c.init_pending = false;
        do_init(c);
        return;
    }
    if (c.wait_sipi) {
        if (c.sipi_vector >= 0) {
            const uint8_t v = static_cast<uint8_t>(c.sipi_vector);
            c.sipi_vector = -1;
            start_ap(c, v);
        }
        return;
    }
    if (c.shutdown || c.irq_shadow) return;
    int vector = -1;
    if (c.nmi_pending && !c.nmi_blocked) {
        c.nmi_pending = false;
        vector = EX_NMI;
    } else if (c.rflags & F_IF) {
        vector = c.lapic->pending_vector();
        if (vector >= 0) c.lapic->ack(static_cast<uint8_t>(vector));
        else if (c.id == 0 && pic_->has_interrupt() && c.lapic->pic_passthrough()) vector = pic_->ack();
    }
    if (vector < 0) return;
    c.halted = false;
    ++stat_interrupts;
    c.ip_start = c.rip;
    try {
        deliver_interrupt(c, static_cast<uint8_t>(vector), false, 0, false, false);
    } catch (const CpuFault& f) {
        c.rip = c.ip_start;
        handle_fault(c, f);
    }
}

void Machine::handle_fault(Cpu& c, const CpuFault& f) {
    ++stat_exceptions;
    if (f.vector == EX_UD || f.vector == EX_DF || f.vector == EX_MC || cfg_.verbose >= 2 ||
        (cfg_.verbose >= 1 && f.vector != EX_GP && f.vector != EX_PF && f.vector != EX_NM)) {
        static int reports = 0;
        if (reports < 50 || cfg_.verbose >= 2) {
            ++reports;
            uint8_t bytes[16] = {};
            uint64_t phys = 0;
            const uint64_t la = c.rip + c.segbase[SEG_CS];
            try {
                const uint8_t* h = c.fetch_ptr(la, phys);
                if (h) std::memcpy(bytes, h, std::min<size_t>(16, 0x1000 - (la & 0xFFF)));
            } catch (const CpuFault&) {
            }
            std::fprintf(stderr, "[x86] cpu%d: exception %u error 0x%x at rip 0x%" PRIx64 " (mode %u cpl %u) cr2 0x%" PRIx64
                                 " bytes %s\n",
                         c.id, f.vector, f.error, c.rip, c.mode, c.cpl, c.cr2, hex_bytes(bytes, 16).c_str());
        }
    }
    if (f.vector == EX_MC) {   // used internally for fetches outside RAM
        dump_cpu(stderr, c);
        stop_reason_ = "cpu" + std::to_string(c.id) + " executed outside RAM";
        c.shutdown = true;
        request_stop();
        return;
    }
    uint8_t vec = f.vector;
    bool has_error = f.has_error;
    uint32_t err = f.error;
    for (int depth = 0;; ++depth) {
        try {
            deliver_interrupt(c, vec, has_error, err, false, true);
            return;
        } catch (const CpuFault& f2) {
            if (vec == EX_DF || depth >= 2) {
                std::fprintf(stderr, "[x86] cpu%d: triple fault (exception %u while delivering %u)\n", c.id, f2.vector, vec);
                dump_cpu(stderr, c);
                c.shutdown = true;
                stop_reason_ = "triple fault on cpu" + std::to_string(c.id);
                request_stop();
                return;
            }
            if (cfg_.verbose) std::fprintf(stderr, "[x86] cpu%d: exception %u while delivering %u -> #DF\n", c.id, f2.vector, vec);
            vec = EX_DF;
            has_error = true;
            err = 0;
        }
    }
}

void Machine::request_reset(const std::string& why) {
    reset_requested_ = true;
    reset_reason_ = why;
    stop_requested_ = true;
}

void Machine::queue_serial_input(const std::string& s) { com1_->inject(s); }

bool Machine::attach_disk(int port, const std::string& path, bool read_only, std::string& error) {
    return ahci_->attach_disk(port, path, read_only, error);
}

bool Machine::attach_network(const std::string& spec, const std::string& mac_text, const std::string& pcap, std::string& error) {
    PciHost::Function* fn = pci_->find(0x10);   // 00:02.0
    if (!fn || nic_) {
        error = "no network controller on this board (bsp_config.nic=none)";
        return false;
    }
    uint8_t mac[6] = {0x52, 0x54, 0x00, 0x12, 0x34, 0x56};   // QEMU's default
    if (!mac_text.empty() && !net::parse_mac(mac_text, mac)) {
        error = "invalid MAC address '" + mac_text + "'";
        return false;
    }
    if (mac[0] & 1) {
        error = "MAC address " + mac_text + " is a multicast address";
        return false;
    }
    auto backend = net::create_backend(spec, error);
    if (!backend) return false;
    backend->set_rx_notify([this] { waiter_.notify(); });   // a frame for an idle guest ends the real-time sleep
    nic_ = std::make_unique<NicDevice>(*this, fn, cfg_.nic, 16, std::move(backend), mac);   // INTA -> GSI 16, as the BSP assumes
    if (!pcap.empty() && !nic_->open_capture(pcap, error)) return false;
    add_timed(nic_.get());
    return true;
}

// ===========================================================================
// Run loop

uint64_t Machine::next_device_event() const {
    uint64_t t = UINT64_MAX;
    for (const TimedDevice* d : timed_) t = std::min(t, d->next_event());
    return t;
}

void Machine::process_devices(uint64_t now) {
    for (int pass = 0; pass < 4; ++pass) {
        bool any = false;
        for (TimedDevice* d : timed_) {
            if (d->next_event() <= now) {
                d->advance(now);
                any = true;
            }
        }
        if (!any) break;
    }
}

// ---------------------------------------------------------------------------
// Spin watch
//
// classify_spin_loop only sees loops inside one block. A wait such as
// "while (!all_cores_ready()) ;" calls out and spans several blocks without
// PAUSE, so the core would burn its whole slice. Every SW_REARM instructions
// the run loop watches the block it is about to enter: when the core comes
// back to it with the same registers twice in a row, and the second
// iteration stored the same values to the same places as the first, the
// loop is at a fixed point. Only another core, a device or time can end it,
// so the core gives up the rest of its slice, as it does for PAUSE.

namespace {

constexpr uint64_t SW_REARM = 8192;    // instructions between two watches
constexpr uint64_t SW_WINDOW = 1024;   // longest loop iteration watched
constexpr uint32_t SW_MAX_VISITS = 8;  // iterations that keep changing memory: give up

constexpr size_t SPIN_STATE_SIZE = sizeof(Cpu::r) + 3 * 8 + 3 + 8 + sizeof(Cpu::segbase) + sizeof(Cpu::ymm) + 4 +
                                   8 * 10 + 4;
static_assert(SPIN_STATE_SIZE <= Cpu::SW_SNAP_SIZE, "spin watch snapshot buffer too small");

// The state an iteration of a polling loop leaves unchanged
void spin_state(const Cpu& c, uint8_t* out) {
    size_t n = 0;
    auto put = [&](const void* p, size_t len) {
        std::memcpy(out + n, p, len);
        n += len;
    };
    put(c.r, sizeof(c.r));
    put(&c.lf_res, 8);
    put(&c.lf_dst, 8);
    put(&c.lf_src, 8);
    put(&c.lf_op, 1);
    put(&c.lf_sz, 1);
    put(&c.cpl, 1);
    put(&c.rflags, 8);
    put(c.segbase, sizeof(c.segbase));
    put(c.ymm, sizeof(c.ymm));
    put(&c.mxcsr, 4);
    for (const f80& v : c.st) put(&v, 10);   // the 80 significant bits
    put(&c.fsw, 2);
    put(&c.ftop, 1);
    put(&c.ftag_valid, 1);
}

void spin_disarm(Cpu& c) {
    c.sw_on = false;
    c.sw_next = c.icount + SW_REARM;
}

} // namespace

bool Machine::spin_watch(Cpu& c, uint64_t block_rip) {
    if (!cfg_.spin_yield) {
        c.sw_next = UINT64_MAX;
        return false;
    }
    if (!c.sw_on) {
        spin_state(c, c.sw_snap);
        c.sw_rip = block_rip;
        c.sw_hash = 0;
        c.sw_visits = 0;
        c.sw_until = c.icount + SW_WINDOW;
        c.sw_on = true;
        c.sw_next = 0;   // look at every block entry while armed
        return false;
    }
    if (block_rip != c.sw_rip) {
        if (c.icount > c.sw_until) spin_disarm(c);
        return false;
    }
    uint8_t now[SPIN_STATE_SIZE];
    spin_state(c, now);
    if (std::memcmp(now, c.sw_snap, SPIN_STATE_SIZE) != 0) {
        spin_disarm(c);
        return false;
    }
    if (c.sw_visits > 0 && c.sw_hash == c.sw_prev_hash) {
        c.sw_on = false;
        c.sw_next = c.icount;   // still waiting next slice? watch it again at once
        ++stat_yields;
        ++stat_loop_yields;
        c.slice_end = c.cycles;
        return true;
    }
    if (++c.sw_visits > SW_MAX_VISITS) {
        spin_disarm(c);
        return false;
    }
    c.sw_prev_hash = c.sw_hash;
    c.sw_hash = 0;
    c.sw_until = c.icount + SW_WINDOW;
    return false;
}

void Machine::run_cpu(Cpu& c, uint64_t until) {
    current_cpu_ = &c;
    c.slice_end = until;
    while (c.cycles < c.slice_end) {
        if (X86_UNLIKELY(c.lapic->pending() || c.nmi_pending || c.init_pending || c.halted || c.wait_sipi ||
                         (c.id == 0 && pic_->has_interrupt()))) {
            check_interrupts(c);
            if (c.halted || c.wait_sipi || c.shutdown) {
                c.cycles = c.slice_end;
                break;
            }
        }
        uint32_t k = 0;
        try {
            c.ip_start = c.rip;
            const uint64_t block_rip = c.rip;
            if (X86_UNLIKELY(c.icount >= c.sw_next) && spin_watch(c, block_rip)) break;
            const Block* b = get_block(c);
            const Insn* in = b->insns;
            uint32_t n = b->n;
            if (X86_UNLIKELY(c.irq_shadow)) {
                n = 1;
                c.irq_shadow = false;
            }
            c.stop_block = false;
            while (k < n) {
                const Insn& i = in[k];
                c.ip_start = c.rip;
                c.rip += i.len;
                ++k;
                i.fn(c, i);
                if (X86_UNLIKELY(c.stop_block)) break;
            }
            c.cycles += k;
            c.icount += k;
            if (X86_UNLIKELY(b->spin) && c.rip == block_rip) {
                if (b->spin == static_cast<uint8_t>(SpinKind::Idle)) {
                    // nothing but an interrupt can leave this loop: wait like HLT
                    // (the interrupt returns to the loop, as it would on hardware)
                    c.halted = true;
                    ++stat_idle_loops;
                    break;
                }
                // the polling loop went round again: after a few hundred
                // iterations give the rest of the slice to the other cores
                if (c.spin_rip == block_rip) {
                    if (++c.spin_iters >= 256) {
                        c.spin_iters = 0;
                        ++stat_yields;
                        yield(c);
                    }
                } else {
                    c.spin_rip = block_rip;
                    c.spin_iters = 1;
                }
            }
        } catch (const CpuFault& f) {
            if (k) {
                c.cycles += k - 1;
                c.icount += k - 1;
            }
            c.cycles += 1;   // the faulting instruction still costs time
            c.rip = c.ip_start;
            handle_fault(c, f);
            if (stop_requested_) break;
        }
    }
    // A spin-wait yield gives up the rest of the slice: the core was busy
    // polling for that time, so its clock (and TSC) still advances.
    if (c.cycles < until && !stop_requested_) c.cycles = until;
    current_cpu_ = nullptr;
}

// Real time, every core idle: sleep until the wall clock reaches simulated time
// `target`.  A host event (a frame from the network) ends the sleep early and
// the simulation resumes at the simulated instant matching the wall clock, so
// the guest sees the frame when it arrived instead of at its next timer event.
uint64_t Machine::idle_until(uint64_t target) {
    using namespace std::chrono;
    const auto deadline = rt_base_ + nanoseconds(cycles_to_ns(target - sim_start_cycles_));
    if (deadline <= steady_clock::now()) return target;   // running late: catch up without sleeping
    if (!waiter_.wait_until(deadline)) return target;
    const auto wall_ns = static_cast<uint64_t>(duration_cast<nanoseconds>(steady_clock::now() - rt_base_).count());
    return std::clamp(sim_start_cycles_ + ns_to_cycles(wall_ns), now_, target);
}

RunResult Machine::run(uint64_t max_cycles, uint64_t max_instructions, uint64_t max_wall_ms) {
    RunResult res;
    wall_start_ = std::chrono::steady_clock::now();
    rt_base_ = wall_start_;
    sim_start_cycles_ = now_;
    const uint64_t start_instr = total_instructions();
    const uint64_t cycle_limit = max_cycles ? now_ + max_cycles : UINT64_MAX;
    uint64_t rounds = 0;
    stop_reason_.clear();

    while (true) {
        if (stop_requested_) {
            if (reset_requested_) res.stop_reason = "guest requested a reset (" + reset_reason_ + ")";
            else res.stop_reason = stop_reason_.empty() ? "stop requested" : stop_reason_;
            break;
        }
        if (now_ >= cycle_limit) { res.stop_reason = "cycle limit reached"; break; }
        if (max_instructions && total_instructions() - start_instr >= max_instructions) {
            res.stop_reason = "instruction limit reached";
            break;
        }
        if ((++rounds & 255) == 0 && max_wall_ms) {
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - wall_start_).count();
            if (static_cast<uint64_t>(ms) >= max_wall_ms) { res.stop_reason = "wall-clock limit reached"; break; }
        }

        uint64_t target = now_ + cfg_.quantum;
        uint64_t ev = next_device_event();
        if (ev <= now_) {
            // already due (the idle jump landed on it, or a frame came in from the network):
            // handle it before the cores run, so an interrupt it raises is seen right away
            process_devices(now_);
            ev = next_device_event();
        }
        if (ev > now_ && ev < target) target = ev;
        if (target > cycle_limit) target = cycle_limit;
        reschedule_ = false;

        for (auto& cp : cpus_) {
            Cpu& c = *cp;
            if (c.cycles < target) run_cpu(c, target);
            if (stop_requested_) break;
        }
        now_ = target;
        process_devices(now_);
        com1_->flush();

        // Idle: every core halted (or parked) with nothing deliverable -> jump to the next event
        bool idle = true;
        for (auto& cp : cpus_) {
            Cpu& c = *cp;
            if (c.shutdown) continue;
            if (c.wait_sipi) {
                if (c.sipi_vector >= 0 || c.init_pending) { idle = false; break; }
                continue;
            }
            if (!c.halted || c.nmi_pending || c.init_pending) { idle = false; break; }
            if ((c.rflags & F_IF) && (c.lapic->pending_vector() >= 0 || (c.id == 0 && pic_->has_interrupt() && c.lapic->pic_passthrough()))) {
                idle = false;
                break;
            }
        }
        if (idle) {
            const uint64_t next = next_device_event();
            if (next == UINT64_MAX) {
                bool all_dead = true;
                for (auto& cp : cpus_) if (!cp->shutdown && !cp->wait_sipi) all_dead = false;
                if (all_dead || !cfg_.serial_stdin) {
                    res.stop_reason = "all cores halted with no pending events";
                    break;
                }
            } else if (next > now_) {
                uint64_t jump_to = std::min(next, cycle_limit);
                if (cfg_.real_time) jump_to = idle_until(jump_to);
                stat_idle_cycles += jump_to - now_;
                ++stat_idle_jumps;
                now_ = jump_to;
                for (auto& cp : cpus_) cp->cycles = std::max(cp->cycles, now_);
            }
        }

        if (cfg_.real_time) {
            // Stay within a millisecond ahead of the wall clock.  When the guest needs more
            // than the host can simulate in real time, let simulated time slip rather than
            // race through the backlog once the guest idles: that would run guest timers
            // (TCP retransmission, protocol timeouts) too fast for peers on the network.
            constexpr uint64_t MAX_LEAD_NS = 1000000, MAX_LAG_NS = 20000000;
            const uint64_t sim_ns = cycles_to_ns(now_ - sim_start_cycles_);
            const auto wall_ns = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - rt_base_).count());
            if (sim_ns > wall_ns + MAX_LEAD_NS) {
                waiter_.wait_until(rt_base_ + std::chrono::nanoseconds(sim_ns));
            } else if (wall_ns > sim_ns + MAX_LAG_NS) {
                const uint64_t slip = wall_ns - sim_ns - MAX_LAG_NS;
                rt_base_ += std::chrono::nanoseconds(slip);
                stat_slip_ns += slip;
            }
        }
    }

    com1_->flush();
    if (cfg_.verbose >= 2)
        for (const auto& cp : cpus_) dump_cpu(stderr, *cp);
    res.cycles = now_ - sim_start_cycles_;
    res.instructions = total_instructions() - start_instr;
    res.wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall_start_).count();
    return res;
}

uint64_t Machine::total_instructions() const {
    uint64_t t = 0;
    for (const auto& c : cpus_) t += c->icount;
    return t;
}

// ===========================================================================
// Boot

void Machine::build_identity_map(uint64_t pml4) {
    const uint64_t pdpt = pml4 + 0x1000;
    std::vector<uint64_t> zero(512, 0);
    phys_write(pml4, zero.data(), 4096);
    phys_write_u64(pml4, pdpt | 3);
    for (uint64_t i = 0; i < 512; ++i) phys_write_u64(pdpt + i * 8, (i << 30) | 0x83);   // 1 GiB pages
}

void Machine::uefi_handoff(uint64_t entry, uint64_t rdi, uint64_t rsi) {
    constexpr uint64_t PML4 = 0x10000, GDT = 0x12000, STACK_TOP = 0x7FF00;
    build_identity_map(PML4);
    const uint64_t gdt[8] = {
        0,
        0x00AF9A000000FFFFull,   // 0x08 code64
        0x00CF92000000FFFFull,   // 0x10 data
        0x00AF9A000000FFFFull,   // 0x18 code64
        0x00CF92000000FFFFull,   // 0x20 data
        0x00CF9A000000FFFFull,   // 0x28 code32
        0x00CF92000000FFFFull,   // 0x30 data
        0x00AF9A000000FFFFull,   // 0x38 code64 (firmware CS)
    };
    phys_write(GDT, gdt, sizeof(gdt));

    Cpu& c = *cpus_[0];
    c.reset(true);
    c.cr0 = CR0_PE | CR0_MP | CR0_ET | CR0_NE | CR0_WP | CR0_PG;
    c.cr4 = CR4_PAE | CR4_OSFXSR | CR4_OSXMMEXCPT | (1ull << 3) | (1ull << 6);
    c.cr3 = PML4;
    c.efer = EFER_LME | EFER_LMA | EFER_NXE;
    c.gdtr = DescTable{GDT, sizeof(gdt) - 1};
    c.idtr = DescTable{0, 0};
    auto flat = [](uint16_t sel, uint16_t attr) {
        Segment s;
        s.sel = sel;
        s.base = 0;
        s.limit = 0xFFFFFFFF;
        s.attr = attr;
        return s;
    };
    c.seg[SEG_CS] = flat(0x38, 0xA9B);   // code, L, G
    for (uint8_t s : {SEG_DS, SEG_ES, SEG_SS, SEG_FS, SEG_GS}) c.seg[s] = flat(0x30, 0xC93);
    c.tr.attr = 0x8B;
    c.tr.limit = 0x67;
    c.set_cpl(0);
    c.update_mode();
    c.flush_tlb();
    c.rip = entry;
    c.r[RSP] = STACK_TOP;
    c.r[RDI] = rdi;
    c.r[RSI] = rsi;
    c.rflags = 0x2;
    c.halted = false;
    c.wait_sipi = false;

    // Firmware leaves the BSP's local APIC enabled in virtual-wire mode
    LocalApic& l = *c.lapic;
    l.write(&c, 0xF0, 4, 0x1FF);
    l.write(&c, 0x350, 4, 0x700);
    l.write(&c, 0x360, 4, 0x400);

    for (size_t i = 1; i < cpus_.size(); ++i) {
        cpus_[i]->reset(false);
        cpus_[i]->wait_sipi = true;
    }
    entry_ = entry;
}

bool Machine::load_raw(const std::string& path, uint64_t phys, std::string& error) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { error = "cannot open " + path; return false; }
    std::vector<char> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (!phys_write(phys, data.data(), data.size())) { error = "image does not fit in RAM"; return false; }
    return true;
}

namespace {

template <typename T> bool get(const std::vector<uint8_t>& d, size_t off, T& v) {
    if (off + sizeof(T) > d.size()) return false;
    std::memcpy(&v, d.data() + off, sizeof(T));
    return true;
}

struct ElfSection { std::string name; uint64_t addr = 0, offset = 0, size = 0; uint32_t type = 0; };

bool parse_sections(const std::vector<uint8_t>& d, size_t base, std::vector<ElfSection>& out, std::string& error) {
    uint64_t shoff = 0;
    uint16_t shentsize = 0, shnum = 0, shstrndx = 0;
    if (!get(d, base + 0x28, shoff) || !get(d, base + 0x3A, shentsize) || !get(d, base + 0x3C, shnum) ||
        !get(d, base + 0x3E, shstrndx) || shentsize < 0x40) {
        error = "truncated ELF header";
        return false;
    }
    std::vector<ElfSection> secs(shnum);
    for (uint16_t k = 0; k < shnum; ++k) {
        const size_t sh = base + shoff + static_cast<size_t>(k) * shentsize;
        uint32_t name = 0;
        if (!get(d, sh + 0x00, name) || !get(d, sh + 0x04, secs[k].type) || !get(d, sh + 0x10, secs[k].addr) ||
            !get(d, sh + 0x18, secs[k].offset) || !get(d, sh + 0x20, secs[k].size)) {
            error = "truncated section table";
            return false;
        }
        secs[k].name = std::to_string(name);   // resolved below
    }
    if (shstrndx < shnum) {
        const size_t strtab = base + secs[shstrndx].offset;
        for (auto& s : secs) {
            const size_t at = strtab + std::stoul(s.name);
            std::string n;
            for (size_t p = at; p < d.size() && d[p]; ++p) n.push_back(static_cast<char>(d[p]));
            s.name = n;
        }
    }
    out = std::move(secs);
    return true;
}

} // namespace

bool Machine::load_image(const std::string& path, std::string& error) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { error = "cannot open " + path; return false; }
    std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (d.size() < 64) { error = path + ": file too small"; return false; }

    if (std::memcmp(d.data(), ".PCKv2", 6) == 0) {
        uint32_t pack_type = 0, objects = 0;
        get(d, 0x08, pack_type);
        get(d, 0x0C, objects);
        if (pack_type != 1) {
            error = path + ": pack type " + std::to_string(pack_type) + " is not bootable (configuration packs cannot be run)";
            return false;
        }
        // Records start at 0x40: u64 offset to next, u64 offset to data, u64 header size, u32 type at +0x18.
        // A base process object's data starts with i64 offsetElf (relative to the data): the ELF is at
        // rec + offsetData + offsetElf (+0x80 in .PCKv2.3 packs; older packs had it at +0x78).
        size_t rec = 0x40, image_elf = 0;
        for (uint32_t k = 0; k < objects && rec + 0x78 <= d.size(); ++k) {
            uint64_t size = 0, type = 0;
            get(d, rec, size);
            get(d, rec + 0x18, type);
            if (cfg_.verbose) std::fprintf(stderr, "[x86] pack object %u: type %" PRIu64 " at 0x%zx size 0x%" PRIx64 "\n", k, type, rec, size);
            if (type == 1 && !image_elf) {
                uint64_t off_data = 0, off_elf = 0;
                size_t at = 0;
                if (get(d, rec + 0x08, off_data) && off_data < d.size() && get(d, rec + off_data, off_elf) && off_elf < d.size())
                    at = rec + off_data + off_elf;
                for (size_t cand : {at, rec + 0x78})
                    if (cand && cand + 4 <= d.size() && std::memcmp(d.data() + cand, "\x7f" "ELF", 4) == 0) { image_elf = cand; break; }
            }
            if (size == 0) break;
            rec += static_cast<size_t>(size);
            rec = (rec + 7) & ~static_cast<size_t>(7);
        }
        if (!image_elf) { error = path + ": no bootable image object found in pack"; return false; }
        uint64_t e_entry = 0;
        get(d, image_elf + 0x18, e_entry);
        std::vector<ElfSection> secs;
        if (!parse_sections(d, image_elf, secs, error)) return false;
        const ElfSection* download = nullptr;
        const ElfSection* text = nullptr;
        for (const auto& s : secs) {
            if (s.name == ".download") download = &s;
            else if (s.name == ".text") text = &s;
        }
        if (!download || !text) { error = path + ": image has no .download or .text section"; return false; }
        if (d.size() > download->size) { error = path + ": pack larger than the .download area"; return false; }
        if (!phys_write(download->addr, d.data(), d.size())) { error = path + ": .download area is outside RAM"; return false; }
        entry_ = download->addr + image_elf + text->offset + (e_entry - text->addr);
        if (cfg_.verbose)
            std::fprintf(stderr, "[x86] pack loaded at 0x%" PRIx64 " (%zu bytes), image ELF at +0x%zx, entry 0x%" PRIx64 "\n",
                         download->addr, d.size(), image_elf, entry_);
        return true;
    }

    if (std::memcmp(d.data(), "\x7f" "ELF", 4) == 0) {
        if (d[4] != 2 || d[0x12] != 0x3E) { error = path + ": not an x86-64 ELF64 image"; return false; }
        uint64_t phoff = 0, e_entry = 0;
        uint16_t phentsize = 0, phnum = 0;
        get(d, 0x18, e_entry);
        get(d, 0x20, phoff);
        get(d, 0x36, phentsize);
        get(d, 0x38, phnum);
        for (uint16_t k = 0; k < phnum; ++k) {
            const size_t ph = phoff + static_cast<size_t>(k) * phentsize;
            uint32_t type = 0;
            uint64_t off = 0, paddr = 0, filesz = 0, memsz = 0;
            get(d, ph, type);
            get(d, ph + 0x08, off);
            get(d, ph + 0x18, paddr);
            get(d, ph + 0x20, filesz);
            get(d, ph + 0x28, memsz);
            if (type != 1) continue;
            if (off + filesz > d.size()) { error = path + ": segment beyond end of file"; return false; }
            if (!phys_write(paddr, d.data() + off, filesz)) { error = path + ": segment outside RAM"; return false; }
            if (memsz > filesz) {
                std::vector<uint8_t> zero(static_cast<size_t>(memsz - filesz), 0);
                phys_write(paddr + filesz, zero.data(), zero.size());
            }
        }
        entry_ = e_entry;
        return true;
    }
    error = path + ": unknown image format (expected a GzIS .pack or an ELF64 file)";
    return false;
}

// ===========================================================================
// Diagnostics

void Machine::dump_cpu(std::FILE* out, const Cpu& c) const {
    static const char* names[16] = {"rax", "rcx", "rdx", "rbx", "rsp", "rbp", "rsi", "rdi",
                                    "r8", "r9", "r10", "r11", "r12", "r13", "r14", "r15"};
    std::fprintf(out, "cpu%d: rip=%016" PRIx64 " rflags=%08" PRIx64 " mode=%u cpl=%u%s%s\n", c.id, c.rip, c.rflags, c.mode,
                 c.cpl, c.halted ? " halted" : "", c.wait_sipi ? " wait-sipi" : "");
    for (int k = 0; k < 16; k += 4)
        std::fprintf(out, "  %-3s=%016" PRIx64 " %-3s=%016" PRIx64 " %-3s=%016" PRIx64 " %-3s=%016" PRIx64 "\n", names[k],
                     c.r[k], names[k + 1], c.r[k + 1], names[k + 2], c.r[k + 2], names[k + 3], c.r[k + 3]);
    std::fprintf(out, "  cr0=%08" PRIx64 " cr2=%016" PRIx64 " cr3=%016" PRIx64 " cr4=%08" PRIx64 " efer=%" PRIx64 "\n", c.cr0,
                 c.cr2, c.cr3, c.cr4, c.efer);
    std::fprintf(out, "  cs=%04x ss=%04x ds=%04x fs.base=%" PRIx64 " gs.base=%" PRIx64 " gdt=%" PRIx64 "/%x idt=%" PRIx64 "/%x tr=%04x\n",
                 c.seg[SEG_CS].sel, c.seg[SEG_SS].sel, c.seg[SEG_DS].sel, c.seg[SEG_FS].base, c.seg[SEG_GS].base,
                 c.gdtr.base, c.gdtr.limit, c.idtr.base, c.idtr.limit, c.tr.sel);
}

void Machine::print_statistics(std::FILE* out) const {
    const uint64_t instr = total_instructions();
    std::fprintf(out, "x86 machine statistics (%s profile, %u cores, TSC %.3f GHz)\n", cfg_.profile.c_str(), num_cpus(),
                 static_cast<double>(cfg_.tsc_hz) / 1e9);
    std::fprintf(out, "  simulated time      : %.6f s\n", static_cast<double>(cycles_to_ns(now_)) / 1e9);
    std::fprintf(out, "  instructions        : %" PRIu64 "\n", instr);
    for (const auto& c : cpus_)
        std::fprintf(out, "    cpu%-2d             : %" PRIu64 " (rip 0x%" PRIx64 "%s)\n", c->id, c->icount, c->rip,
                     c->wait_sipi ? ", waiting for SIPI" : c->halted ? ", halted" : "");
    std::fprintf(out, "  idle time skipped   : %.6f s (%" PRIu64 " jumps)\n", static_cast<double>(cycles_to_ns(stat_idle_cycles)) / 1e9,
                 stat_idle_jumps);
    if (cfg_.real_time)
        std::fprintf(out, "  behind real time    : %.6f s (simulation slower than the real machine)\n",
                     static_cast<double>(stat_slip_ns) / 1e9);
    std::fprintf(out, "  blocks decoded      : %" PRIu64 " (%" PRIu64 " code-page invalidations, %" PRIu64 " cache flushes)\n",
                 stat_blocks_decoded, stat_block_invalidations, stat_block_flushes);
    std::fprintf(out, "  interrupts          : %" PRIu64 "\n", stat_interrupts);
    std::fprintf(out, "  exceptions          : %" PRIu64 "\n", stat_exceptions);
    std::fprintf(out, "  spin yields         : %" PRIu64 " (%" PRIu64 " idle-loop waits, %" PRIu64 " by the spin watch)\n",
                 stat_yields, stat_idle_loops, stat_loop_yields);
    std::fprintf(out, "  TLB flushes         : %" PRIu64 "\n", stat_tlb_flushes);
    if (com1_) std::fprintf(out, "  serial bytes out    : %" PRIu64 "\n", com1_->bytes_out());
    if (com1_)
        std::fprintf(out, "  serial bytes in     : %" PRIu64 " (%" PRIu64 " discarded by FIFO resets)\n", com1_->bytes_in(),
                     com1_->bytes_discarded());
    if (nic_) nic_->print_statistics(out);
}

std::string hex_bytes(const uint8_t* bytes, size_t n) {
    std::string s;
    char buf[4];
    for (size_t k = 0; k < n; ++k) {
        std::snprintf(buf, sizeof(buf), "%02x", bytes[k]);
        if (k) s.push_back(' ');
        s += buf;
    }
    return s;
}

} // namespace rtos_sim::x86

// AArch64 "virt" machine: memory, device map, decoded code, PSCI and the run loop.

#include "a64_cpu.hpp"
#include "a64_devices.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sys/mman.h>

namespace rtos_sim::a64 {

namespace {

__extension__ typedef unsigned __int128 u128;

inline uint64_t mul_div(uint64_t a, uint64_t b, uint64_t c) { return static_cast<uint64_t>(static_cast<u128>(a) * b / c); }

inline uint64_t mul_div_ceil_sat(uint64_t a, uint64_t b, uint64_t c) {
    const u128 r = (static_cast<u128>(a) * b + c - 1) / c;
    return r > UINT64_MAX ? UINT64_MAX : static_cast<uint64_t>(r);
}

constexpr uint64_t SCTLR_RESET = 0x30D00800ull;

} // namespace

// ===========================================================================
// Construction

Machine::Machine(const BoardConfig& cfg) : cfg_(cfg) {
    const bool imx = cfg_.board == Board::Imx95;
    // virt: GICv2 serves at most 8 cores; imx95: the SoC has 6 (the BSP parks any other core)
    cfg_.num_cores = std::clamp<uint32_t>(cfg_.num_cores, 1, imx ? IMX_MAX_CORES : 8);
    if (cfg_.cpu_hz == 0) cfg_.cpu_hz = 1000000000ull;
    if (cfg_.counter_hz == 0) cfg_.counter_hz = imx ? 24000000ull : 62500000ull;
    if (cfg_.quantum == 0) cfg_.quantum = 20000;
    if (cfg_.nic == "auto") cfg_.nic = imx ? "enetc" : "e1000";
    // virt: RAM from 0x40000000 up to the 256 GiB of QEMU's low memory map;
    // imx95: DDR from 0x80000000 (the BSP's memory table reaches 0x47FFFFFFF: 16 GiB)
    ram_base_ = imx ? IMX_RAM_BASE : RAM_BASE;
    ram_size_ = std::clamp<uint64_t>(cfg_.ram_size & ~0xFFFull, 16ull << 20, 255ull << 30);
    ram_alloc_ = static_cast<size_t>(ram_size_);
    void* p = mmap(nullptr, ram_alloc_, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    if (p == MAP_FAILED) {
        p = std::calloc(1, ram_alloc_);
        if (!p) throw std::bad_alloc();
        ram_alloc_ = 0;
    }
    ram_ = static_cast<uint8_t*>(p);
    const size_t pages = static_cast<size_t>(ram_size_ >> 12);
    code_pages_.assign(pages, nullptr);
    code_live_.assign(pages, 0);

    for (uint32_t i = 0; i < cfg_.num_cores; ++i) {
        auto c = std::make_unique<Cpu>();
        c->id = i;
        // virt: Aff0 = core (Cortex-A72); imx95: Cortex-A55 in a DSU cluster, MT set, Aff1 = core
        c->mpidr = imx ? (0x81000000ull | (static_cast<uint64_t>(i) << 8)) : (0x80000000ull | i);
        c->m = this;
        cpus_.push_back(std::move(c));
    }

    timers_ = std::make_unique<CoreTimers>(*this);
    add_timed(timers_.get());
    if (imx) build_imx95();
    else build_virt();
    uart_->console().set_waiter(&waiter_);
    if (!cfg_.serial_wait_for.empty()) uart_->console().hold_input_until(cfg_.serial_wait_for);
    if (!cfg_.serial_input.empty()) uart_->console().inject(cfg_.serial_input);
}

void Machine::build_virt() {
    gic_ = std::make_unique<Gic>(*this, cfg_.num_cores, 2, 288);   // 32 private + 256 SPIs, as QEMU
    map_mmio(GICD_BASE, 0x10000, gic_.get());
    map_mmio(GICC_BASE, 0x10000, &gic_->cpu_interface());
    v2m_ = std::make_unique<Gicv2m>(*gic_);
    map_mmio(GICV2M_BASE, 0x1000, v2m_.get());
    uart_ = std::make_unique<Pl011>(*this, SPI_UART, cfg_.serial_log, cfg_.serial_stdin);
    map_mmio(UART_BASE, 0x1000, uart_.get());
    rtc_ = std::make_unique<Pl031>(*this);
    map_mmio(RTC_BASE, 0x1000, rtc_.get());
    pci_ = std::make_unique<PciHost>(*this);
    ecam_low_ = std::make_unique<PciEcam>(*pci_);
    ecam_high_ = std::make_unique<PciEcam>(*pci_);
    map_mmio(PCIE_ECAM_LOW, PCIE_ECAM_LOW_SIZE, ecam_low_.get());
    map_mmio(PCIE_ECAM_HIGH, PCIE_ECAM_HIGH_SIZE, ecam_high_.get());
}

void Machine::build_imx95() {
    gic_ = std::make_unique<Gic>(*this, cfg_.num_cores, 3, 1024);
    map_mmio(IMX_GICD_BASE, 0x10000, gic_.get());
    map_mmio(IMX_GICR_BASE, cfg_.num_cores * Gic::REDIST_STRIDE, &gic_->redistributors());
    uart_ = std::make_unique<Lpuart>(*this, IMX_SPI_LPUART1, cfg_.serial_log, cfg_.serial_stdin);
    map_mmio(IMX_LPUART1_BASE, 0x10000, uart_.get());
    auto scmi = std::make_unique<ImxScmi>(*this);
    map_mmio(IMX_MU_BASE, 0x2000, scmi.get());
    scmi_ = scmi.get();
    board_devices_.push_back(std::move(scmi));
    auto netc = std::make_unique<ImxNetc>(*this, cfg_.trace_netc);
    map_mmio(ImxNetc::BASE, ImxNetc::SIZE, netc.get());
    netc_ = netc.get();
    add_timed(netc_);
    board_devices_.push_back(std::move(netc));
}

Machine::~Machine() {
    if (netc_) netc_->detach();   // its backend wakes waiter_, which goes before board_devices_
    uart_->console().set_waiter(nullptr);
    uart_->console().flush();
    if (ram_) {
        if (ram_alloc_) munmap(ram_, ram_alloc_);
        else std::free(ram_);
    }
}

// ===========================================================================
// Time

uint64_t Machine::now() const { return current_cpu_ ? current_cpu_->cycles : now_; }
uint64_t Machine::cycles_to_ns(uint64_t cycles) const { return mul_div(cycles, 1000000000ull, cfg_.cpu_hz); }
uint64_t Machine::ns_to_cycles(uint64_t ns) const { return mul_div(ns, cfg_.cpu_hz, 1000000000ull); }
uint64_t Machine::counter_at(uint64_t cycles) const { return mul_div(cycles, cfg_.counter_hz, cfg_.cpu_hz); }
uint64_t Machine::cycle_of_counter(uint64_t count) const { return mul_div_ceil_sat(count, cfg_.cpu_hz, cfg_.counter_hz); }

// ===========================================================================
// Physical memory and decoded code

bool Machine::phys_read(uint64_t pa, void* dst, size_t n) {
    uint8_t* out = static_cast<uint8_t*>(dst);
    bool ok = true;
    while (n) {
        const size_t chunk = std::min<size_t>(n, 0x1000 - (pa & 0xFFF));
        if (const uint8_t* h = ram_ptr(pa)) std::memcpy(out, h, chunk);
        else {
            std::memset(out, 0, chunk);
            ok = false;
        }
        out += chunk;
        pa += chunk;
        n -= chunk;
    }
    return ok;
}

bool Machine::phys_write(uint64_t pa, const void* src, size_t n) {
    const uint8_t* in = static_cast<const uint8_t*>(src);
    bool ok = true;
    while (n) {
        const size_t chunk = std::min<size_t>(n, 0x1000 - (pa & 0xFFF));
        if (uint8_t* h = ram_ptr(pa)) {
            std::memcpy(h, in, chunk);
            if (is_code_page(pa)) invalidate_code(pa, chunk);
        } else {
            ok = false;
        }
        in += chunk;
        pa += chunk;
        n -= chunk;
    }
    return ok;
}

CodePage* Machine::code_page(uint64_t pa_page) {
    const uint64_t i = (pa_page - ram_base_) >> 12;
    CodePage* p = code_pages_[i];
    if (A64_LIKELY(p)) return p;
    code_store_.push_back(std::make_unique<CodePage>());
    p = code_store_.back().get();
    p->words = reinterpret_cast<const uint32_t*>(ram_ + (i << 12));
    for (unsigned k = 0; k < 1024; ++k) {
        Insn& s = p->insn[k];
        s = Insn{};
        s.fn = decode_stub;
        s.imm = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p->words));
        s.imm2 = k;
    }
    code_pages_[i] = p;
    code_live_[i] = 1;
    ++stat_code_pages;
    // stores to the page must now take the slow path (which resets the decoded slots they overwrite)
    for (auto& c : cpus_)
        for (auto& regime : c->tlb)
            for (auto& e : regime)
                if (e.pa_page == pa_page) e.tag_w = TLB_INVALID;
    return p;
}

void Machine::invalidate_code(uint64_t pa, size_t n) {
    if (current_cpu_) {
        // the store's own instruction may be among the slots: reset them once it has completed
        pending_inval_.emplace_back(pa, n);
        current_cpu_->stop = true;
        return;
    }
    pending_inval_.emplace_back(pa, n);
    apply_invalidations();
}

void Machine::apply_invalidations() {
    for (const auto& [pa, n] : pending_inval_) {
        const uint64_t first = pa & ~3ull, last = (pa + n - 1) & ~3ull;
        for (uint64_t a = first; a <= last; a += 4) {
            const uint64_t i = (a - ram_base_) >> 12;
            CodePage* p = i < code_pages_.size() ? code_pages_[i] : nullptr;
            if (!p) continue;
            // the word itself and the branches up to 8 instructions after it (their loop analysis read it)
            const unsigned w = static_cast<unsigned>((a >> 2) & 1023);
            for (unsigned k = w; k <= std::min(w + 8u, 1023u); ++k) {
                Insn& s = p->insn[k];
                if (s.fn == decode_stub) continue;
                s = Insn{};
                s.fn = decode_stub;
                s.imm = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p->words));
                s.imm2 = k;
            }
        }
        ++stat_code_invalidations;
    }
    pending_inval_.clear();
}

// ===========================================================================
// MMIO

void Machine::map_mmio(uint64_t base, uint64_t size, Device* dev) {
    mmio_.push_back(MmioRegion{base, size, dev});
    last_region_ = nullptr;
}

void Machine::remap_mmio(Device* dev, uint64_t base, uint64_t size) {
    mmio_.erase(std::remove_if(mmio_.begin(), mmio_.end(), [dev](const MmioRegion& r) { return r.dev == dev; }), mmio_.end());
    last_region_ = nullptr;
    if (base) map_mmio(base, size, dev);
}

uint64_t Machine::mmio_read(Cpu* cpu, uint64_t pa, int size) {
    if (last_region_ && pa - last_region_->base < last_region_->size)
        return last_region_->dev->read(cpu, pa - last_region_->base, size);
    for (auto& r : mmio_) {
        if (pa - r.base < r.size) {
            last_region_ = &r;
            return r.dev->read(cpu, pa - r.base, size);
        }
    }
    note_unknown("mmio", pa, size, false, 0);
    return 0;
}

void Machine::mmio_write(Cpu* cpu, uint64_t pa, int size, uint64_t value) {
    if (last_region_ && pa - last_region_->base < last_region_->size) {
        last_region_->dev->write(cpu, pa - last_region_->base, size, value);
        return;
    }
    for (auto& r : mmio_) {
        if (pa - r.base < r.size) {
            last_region_ = &r;
            r.dev->write(cpu, pa - r.base, size, value);
            return;
        }
    }
    note_unknown("mmio", pa, size, true, value);
}

void Machine::note_unknown(const char* what, uint64_t addr, int size, bool write, uint64_t value) {
    const bool sysreg = what[0] == 's';
    if (!sysreg && !cfg_.trace_unknown_io && cfg_.verbose < 1) return;
    const uint64_t key = (addr << 2) | (sysreg ? 2 : 0) | (write ? 1 : 0);
    const bool seen = std::find(unknown_seen_.begin(), unknown_seen_.end(), key) != unknown_seen_.end();
    if (seen && cfg_.verbose < 3) return;
    if (!seen) unknown_seen_.push_back(key);
    const Cpu* c = current_cpu_;
    if (sysreg) {
        const auto k = static_cast<uint32_t>(addr);
        std::fprintf(stderr, "[a64] unhandled system register %s S%u_%u_C%u_C%u_%u", write ? "write" : "read", k >> 14,
                     (k >> 11) & 7, (k >> 7) & 15, (k >> 3) & 15, k & 7);
    } else {
        std::fprintf(stderr, "[a64] unhandled %s %s 0x%" PRIx64 " size %d", what, write ? "write" : "read", addr, size);
    }
    if (write) std::fprintf(stderr, " value 0x%" PRIx64, value);
    if (c) std::fprintf(stderr, " (cpu%u pc 0x%" PRIx64 ")", c->id, c->pc);
    std::fprintf(stderr, "\n");
}

void Machine::note_undefined(Cpu& c, uint32_t raw) {
    ++stat_undefs;
    if (std::find(undef_seen_.begin(), undef_seen_.end(), raw) != undef_seen_.end() && cfg_.verbose < 3) return;
    if (undef_seen_.size() < 256) undef_seen_.push_back(raw);
    std::fprintf(stderr, "[a64] cpu%u: undefined instruction 0x%08x at 0x%" PRIx64 " (EL%u)\n", c.id, raw, c.pc, c.el);
}

// ===========================================================================
// Interrupts

void Machine::set_spi(uint32_t spi, bool level) { gic_->set_level(spi + 32, level); }

void Machine::set_pci_intx(uint32_t spi, uint32_t source, bool level) {
    const uint32_t idx = (spi - SPI_PCIE_INTA) & 3;
    if (level) intx_sources_[idx] |= 1u << source;
    else intx_sources_[idx] &= ~(1u << source);
    set_spi(spi, intx_sources_[idx] != 0);
}

// ===========================================================================
// Cores

void Machine::reset_cpu(Cpu& c, uint64_t entry, uint64_t context) {
    std::memset(c.x, 0, sizeof(c.x));
    std::memset(c.v, 0, sizeof(c.v));
    c.x[0] = context;
    c.pc = entry;
    c.nzcv = 0;
    c.daif = DAIF_D | DAIF_A | DAIF_I | DAIF_F;
    c.el = 1;
    c.spsel = 1;
    c.sp_el0 = c.sp_el1 = 0;
    c.fpcr = c.fpsr = 0;
    c.sctlr = SCTLR_RESET;
    c.actlr = c.cpacr = c.tcr = c.ttbr0 = c.ttbr1 = c.mair = c.amair = 0;
    c.vbar = c.esr = c.far = c.elr = c.spsr = c.par = 0;
    c.contextidr = c.tpidr_el1 = c.tpidr_el0 = c.tpidrro_el0 = c.cntkctl = c.csselr = 0;
    c.cntp_ctl = c.cntv_ctl = 0;
    c.cntp_cval = c.cntv_cval = 0;
    c.excl_size = 0;
    c.powered = true;
    c.halted = c.idle = c.event = false;
    c.stop = true;
    c.spin_pc = c.spin_hash = 0;
    c.spin_iters = 0;
    c.update_mode();
    c.flush_tlb();
    timers_->update(c);
}

void Machine::boot() {
    for (auto& c : cpus_) c->powered = false;
    reset_cpu(*cpus_[0], entry_, 0);
}

bool Machine::cpu_idle(const Cpu& c) const {
    if (!c.powered) return true;
    if (c.halted) return !c.irq_line;
    if (c.idle) return !(c.irq_line && !(c.daif & DAIF_I));
    return false;
}

bool Machine::psci_call(Cpu& c) {
    constexpr uint64_t SUCCESS = 0, NOT_SUPPORTED = ~0ull, INVALID = static_cast<uint64_t>(-2), ALREADY_ON = static_cast<uint64_t>(-4);
    const uint32_t fn = static_cast<uint32_t>(c.x[0]);
    auto find_cpu = [this](uint64_t mpidr) -> Cpu* {
        for (auto& t : cpus_)
            if ((t->mpidr & 0xFF00FFFFFFull) == (mpidr & 0xFF00FFFFFFull)) return t.get();
        return nullptr;
    };
    switch (fn) {
    case 0x84000000:   // PSCI_VERSION
        c.x[0] = 0x00010001;
        return true;
    case 0x84000001: case 0xC4000001:   // CPU_SUSPEND: a WFI that returns success
        c.x[0] = SUCCESS;
        if (!c.irq_line) c.halted = true;
        c.stop = true;
        return true;
    case 0x84000002:   // CPU_OFF
        c.powered = false;
        c.stop = true;
        return true;
    case 0x84000003: case 0xC4000003: {   // CPU_ON
        Cpu* t = find_cpu(c.x[1]);
        if (!t) {
            c.x[0] = INVALID;
            return true;
        }
        if (t->powered) {
            c.x[0] = ALREADY_ON;
            return true;
        }
        const uint64_t entry = fn == 0x84000003 ? static_cast<uint32_t>(c.x[2]) : c.x[2];
        reset_cpu(*t, entry, c.x[3]);
        t->cycles = std::max(t->cycles, c.cycles);
        if (cfg_.verbose)
            std::fprintf(stderr, "[a64] PSCI CPU_ON: cpu%u starts at 0x%" PRIx64 " (context 0x%" PRIx64 ")\n", t->id, entry, c.x[3]);
        c.x[0] = SUCCESS;
        kick();
        return true;
    }
    case 0x84000004: case 0xC4000004: {   // AFFINITY_INFO
        Cpu* t = find_cpu(c.x[1]);
        c.x[0] = t ? (t->powered ? 0 : 1) : INVALID;
        return true;
    }
    case 0x84000006:   // MIGRATE_INFO_TYPE: no trusted OS
        c.x[0] = 2;
        return true;
    case 0x84000008:   // SYSTEM_OFF
        request_stop("guest powered off (PSCI SYSTEM_OFF)");
        c.stop = true;
        return true;
    case 0x84000009:   // SYSTEM_RESET
        request_stop("guest requested a reset (PSCI SYSTEM_RESET)");
        c.stop = true;
        return true;
    case 0x8400000A: {   // PSCI_FEATURES
        const uint32_t q = static_cast<uint32_t>(c.x[1]);
        switch (q) {
        case 0x84000000: case 0x84000001: case 0xC4000001: case 0x84000002: case 0x84000003: case 0xC4000003:
        case 0x84000004: case 0xC4000004: case 0x84000006: case 0x84000008: case 0x84000009: case 0x8400000A:
            c.x[0] = SUCCESS;
            break;
        default:
            c.x[0] = NOT_SUPPORTED;
            break;
        }
        return true;
    }
    default:
        return false;
    }
}

void Machine::flush_all_tlbs() {
    for (auto& c : cpus_) c->flush_tlb();
}

void Machine::yield(Cpu& c) {
    ++stat_yields;
    c.yielded = true;
    c.stop = true;
}

uint64_t Machine::total_instructions() const {
    uint64_t t = 0;
    for (const auto& c : cpus_) t += c->icount;
    return t;
}

void Machine::queue_serial_input(const std::string& s) { uart_->console().inject(s); }

bool Machine::attach_network(const std::string& spec, const std::string& mac_text, const std::string& pcap, std::string& error) {
    if (netc_) {
        // imx95: the network sits behind the ENETC ports; the GzIS driver picks its own MAC address
        if (netc_->attached()) {
            error = "the ENETC ports already have a network";
            return false;
        }
        if (!mac_text.empty())
            std::fprintf(stderr, "a64: bsp_config.mac is ignored on the imx95 board: the ENETC driver sets its own address\n");
        auto backend = net::create_backend(spec, error);
        if (!backend) return false;
        backend->set_rx_notify([this] { waiter_.notify(); });
        return netc_->attach(std::move(backend), pcap, error);
    }
    PciHost::Function* fn = pci_ ? pci_->find(1u << 3) : nullptr;   // 00:01.0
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
    backend->set_rx_notify([this] { waiter_.notify(); });
    // slot 1, INTA: SPI 3 + (slot + pin) % 4, as QEMU's virt board swizzles
    nic_ = std::make_unique<NicDevice>(*this, *fn, cfg_.nic, SPI_PCIE_INTA + (1 + 0) % 4, std::move(backend), mac);
    if (!pcap.empty() && !nic_->open_capture(pcap, error)) return false;
    add_timed(nic_.get());
    return true;
}

// ===========================================================================
// Execution

void Machine::execute(Cpu& c) {
    const uint64_t start = c.cycles;
    while (c.cycles < c.slice_end) {
        if (c.stop) {
            c.stop = false;
            if (!pending_inval_.empty()) apply_invalidations();
            if (stop_requested_ || !c.powered) break;
            if (c.irq_line && !(c.daif & DAIF_I)) {
                take_irq(c);
                c.stop = false;
            }
            if (c.halted || c.idle || c.yielded) break;
        }
        try {
            const uint64_t pc = c.pc;
            if (A64_UNLIKELY(pc & 3)) {
                ++c.cycles;
                take_exception(c, EC_PC_ALIGN, 0, pc, true, pc);
                continue;
            }
            if (A64_UNLIKELY((pc & PAGE_MASK) != c.fetch_va)) {
                const int idx = c.el ? 1 : 0;
                const TlbEntry* e = &c.tlb[idx][(pc >> 12) & (TLB_SIZE - 1)];
                if (e->tag_x != (pc & PAGE_MASK)) e = &tlb_fill(c, pc, Access::Exec, idx);
                if (!e->ram) {
                    ++stat_aborts;
                    throw Fault{c.el ? EC_IABT : EC_IABT_LOW, FSC_EXTERNAL, pc, true};
                }
                c.fetch_page = code_page(e->pa_page)->insn;
                c.fetch_va = pc & PAGE_MASK;
            }
            const Insn* ip = c.fetch_page + ((pc >> 2) & 1023);
            const uint64_t end = c.slice_end;
            for (;;) {
                ++c.cycles;
                if (A64_LIKELY(ip->fn(c, *ip))) {
                    c.pc += 4;
                    ++ip;
                    if (A64_UNLIKELY((c.pc & 0xFFF) == 0)) break;
                } else {
                    if (c.stop || (c.pc & PAGE_MASK) != c.fetch_va || (c.pc & 3)) break;
                    ip = c.fetch_page + ((c.pc >> 2) & 1023);
                }
                if (A64_UNLIKELY(c.cycles >= end)) break;
            }
        } catch (const Fault& f) {
            take_exception(c, f.ec, f.iss, c.pc, f.far_valid, f.far);
        }
    }
    c.icount += c.cycles - start;
}

void Machine::run_cpu(Cpu& c, uint64_t until) {
    current_cpu_ = &c;
    c.slice_end = until;
    c.yielded = false;
    if (!cpu_idle(c)) {
        c.halted = false;
        c.idle = c.idle && !(c.irq_line && !(c.daif & DAIF_I));
        c.stop = true;   // check interrupts first
        execute(c);
        if (A64_UNLIKELY(cfg_.verbose >= 2) && pc_samples_.size() < 4000000) pc_samples_.emplace_back(c.pc, c.el);
    }
    // idle for the rest of the slice, or gave it up polling: the core's clock still advances
    if (c.cycles < until && !stop_requested_) c.cycles = until;
    current_cpu_ = nullptr;
}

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

uint64_t Machine::idle_until(uint64_t target) {
    using namespace std::chrono;
    const auto deadline = rt_base_ + nanoseconds(cycles_to_ns(target - sim_start_cycles_));
    if (deadline <= steady_clock::now()) return target;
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
            res.stop_reason = stop_reason_.empty() ? "stop requested" : stop_reason_;
            break;
        }
        if (now_ >= cycle_limit) {
            res.stop_reason = "cycle limit reached";
            break;
        }
        if (max_instructions && total_instructions() - start_instr >= max_instructions) {
            res.stop_reason = "instruction limit reached";
            break;
        }
        if ((++rounds & 255) == 0 && max_wall_ms) {
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - wall_start_).count();
            if (static_cast<uint64_t>(ms) >= max_wall_ms) {
                res.stop_reason = "wall-clock limit reached";
                break;
            }
        }

        uint64_t target = now_ + cfg_.quantum;
        uint64_t ev = next_device_event();
        if (ev <= now_) {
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
        uart_->poll();
        uart_->console().flush();

        // every core off, halted or in its idle loop with nothing to take: jump to the next event
        bool idle = true;
        for (auto& cp : cpus_)
            if (!cpu_idle(*cp)) {
                idle = false;
                break;
            }
        if (idle) {
            const uint64_t next = next_device_event();
            bool any_powered = false;
            for (auto& cp : cpus_) any_powered |= cp->powered;
            if (!any_powered) {
                res.stop_reason = "every core is powered off";
                break;
            }
            if (next == UINT64_MAX) {
                if (!uart_->console().input_possible() && !nic_ && !(netc_ && netc_->attached())) {
                    res.stop_reason = "all cores halted with no pending events";
                    break;
                }
                // wait for host input (or a frame) without letting simulated time run away
                const uint64_t jump_to = std::min(now_ + ns_to_cycles(10000000ull), cycle_limit);
                const uint64_t to = cfg_.real_time ? idle_until(jump_to) : jump_to;
                stat_idle_cycles += to - now_;
                ++stat_idle_jumps;
                now_ = to;
                for (auto& cp : cpus_) cp->cycles = std::max(cp->cycles, now_);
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

    uart_->console().flush();
    if (cfg_.verbose >= 2) {
        for (const auto& cp : cpus_) dump_cpu(stderr, *cp);
        gic_->dump(stderr);
        // hottest code: pc samples taken at the end of busy slices
        std::vector<std::pair<uint64_t, uint64_t>> hist;
        std::sort(pc_samples_.begin(), pc_samples_.end());
        for (size_t k = 0; k < pc_samples_.size();) {
            size_t j = k;
            while (j < pc_samples_.size() && pc_samples_[j].first == pc_samples_[k].first) ++j;
            hist.emplace_back(j - k, pc_samples_[k].first);
            k = j;
        }
        std::sort(hist.rbegin(), hist.rend());
        std::fprintf(stderr, "pc samples: %zu\n", pc_samples_.size());
        for (size_t k = 0; k < hist.size() && k < 25; ++k)
            std::fprintf(stderr, "  %8" PRIu64 "  0x%" PRIx64 "\n", hist[k].first, hist[k].second);
    }
    res.cycles = now_ - sim_start_cycles_;
    res.instructions = total_instructions() - start_instr;
    res.wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall_start_).count();
    return res;
}

// ===========================================================================
// Image loading

namespace {

template <typename T>
bool get(const std::vector<uint8_t>& d, size_t off, T& v) {
    if (off + sizeof(T) > d.size()) return false;
    std::memcpy(&v, d.data() + off, sizeof(T));
    return true;
}

struct ElfSection {
    std::string name;
    uint64_t addr = 0, offset = 0, size = 0;
};

bool parse_sections(const std::vector<uint8_t>& d, size_t base, std::vector<ElfSection>& out, std::string& error) {
    uint64_t shoff = 0;
    uint16_t shentsize = 0, shnum = 0, shstrndx = 0;
    if (!get(d, base + 0x28, shoff) || !get(d, base + 0x3A, shentsize) || !get(d, base + 0x3C, shnum) ||
        !get(d, base + 0x3E, shstrndx) || shentsize < 0x40) {
        error = "truncated ELF header";
        return false;
    }
    std::vector<ElfSection> secs(shnum);
    std::vector<uint32_t> names(shnum);
    for (uint16_t k = 0; k < shnum; ++k) {
        const size_t sh = base + shoff + static_cast<size_t>(k) * shentsize;
        if (!get(d, sh + 0x00, names[k]) || !get(d, sh + 0x10, secs[k].addr) || !get(d, sh + 0x18, secs[k].offset) ||
            !get(d, sh + 0x20, secs[k].size)) {
            error = "truncated section table";
            return false;
        }
    }
    if (shstrndx < shnum) {
        const size_t strtab = base + secs[shstrndx].offset;
        for (uint16_t k = 0; k < shnum; ++k)
            for (size_t p = strtab + names[k]; p < d.size() && d[p]; ++p) secs[k].name.push_back(static_cast<char>(d[p]));
    }
    out = std::move(secs);
    return true;
}

} // namespace

bool Machine::load_image(const std::string& path, std::string& error) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        error = "cannot open " + path;
        return false;
    }
    std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (d.size() < 64) {
        error = path + ": file too small";
        return false;
    }

    if (std::memcmp(d.data(), ".PCKv2", 6) == 0) {
        uint32_t pack_type = 0, objects = 0;
        get(d, 0x08, pack_type);
        get(d, 0x0C, objects);
        if (pack_type != 1) {
            error = path + ": pack type " + std::to_string(pack_type) + " is not bootable (configuration packs cannot be run)";
            return false;
        }
        size_t rec = 0x40, image_elf = 0;
        for (uint32_t k = 0; k < objects && rec + 0x78 <= d.size(); ++k) {
            uint64_t size = 0, type = 0;
            get(d, rec, size);
            get(d, rec + 0x18, type);
            if (cfg_.verbose)
                std::fprintf(stderr, "[a64] pack object %u: type %" PRIu64 " at 0x%zx size 0x%" PRIx64 "\n", k, type, rec, size);
            // base process object: ELF at rec + offsetData + offsetElf (+0x80 in .PCKv2.3 packs, +0x78 in older ones)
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
        if (!image_elf) {
            error = path + ": no bootable image object found in pack";
            return false;
        }
        if (d[image_elf + 4] != 2 || d[image_elf + 0x12] != 0xB7) {
            error = path + ": the pack's image is not an AArch64 ELF64 file";
            return false;
        }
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
        if (!download || !text) {
            error = path + ": image has no .download or .text section";
            return false;
        }
        if (d.size() > download->size) {
            error = path + ": pack larger than the .download area";
            return false;
        }
        if (!phys_write(download->addr, d.data(), d.size())) {
            error = path + ": .download area is outside RAM";
            return false;
        }
        entry_ = download->addr + image_elf + text->offset + (e_entry - text->addr);
        if (cfg_.verbose)
            std::fprintf(stderr, "[a64] pack loaded at 0x%" PRIx64 " (%zu bytes), image ELF at +0x%zx, entry 0x%" PRIx64 "\n",
                         download->addr, d.size(), image_elf, entry_);
        return true;
    }

    if (std::memcmp(d.data(), "\x7f" "ELF", 4) == 0) {
        if (d[4] != 2 || d[0x12] != 0xB7) {
            error = path + ": not an AArch64 ELF64 image";
            return false;
        }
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
            if (off + filesz > d.size()) {
                error = path + ": segment beyond end of file";
                return false;
            }
            if (!phys_write(paddr, d.data() + off, filesz)) {
                error = path + ": segment outside RAM";
                return false;
            }
            if (memsz > filesz) {
                std::vector<uint8_t> zero(static_cast<size_t>(memsz - filesz), 0);
                phys_write(paddr + filesz, zero.data(), zero.size());
            }
        }
        entry_ = e_entry;
        return true;
    }
    error = path + ": unknown image format (expected a GzIS .pack or an AArch64 ELF64 file)";
    return false;
}

// ===========================================================================
// Diagnostics

void Machine::dump_cpu(std::FILE* out, const Cpu& c) const {
    std::fprintf(out, "cpu%u: pc=%016" PRIx64 " EL%u%s nzcv=%x daif=%03x%s%s%s%s\n", c.id, c.pc, c.el, c.spsel ? "h" : "t",
                 c.nzcv >> 28, c.daif, c.powered ? "" : " off", c.halted ? " wfi" : "", c.idle ? " idle" : "",
                 c.irq_line ? " irq" : "");
    for (int k = 0; k < 31; k += 4) {
        std::fprintf(out, " ");
        for (int j = k; j < k + 4 && j < 31; ++j) std::fprintf(out, " x%-2d=%016" PRIx64, j, c.x[j]);
        std::fprintf(out, "\n");
    }
    std::fprintf(out, "  sp=%016" PRIx64 " sp_el0=%016" PRIx64 " sp_el1=%016" PRIx64 "\n", c.x[SP], c.sp_el0, c.sp_el1);
    std::fprintf(out, "  sctlr=%08" PRIx64 " tcr=%" PRIx64 " ttbr0=%" PRIx64 " ttbr1=%" PRIx64 " mair=%" PRIx64 " vbar=%" PRIx64 "\n",
                 c.sctlr, c.tcr, c.ttbr0, c.ttbr1, c.mair, c.vbar);
    std::fprintf(out, "  elr=%016" PRIx64 " spsr=%08" PRIx64 " esr=%08" PRIx64 " far=%016" PRIx64 " cpacr=%" PRIx64 "\n", c.elr,
                 c.spsr, c.esr, c.far, c.cpacr);
    std::fprintf(out, "  cntp ctl=%u cval=%" PRIx64 "  cntv ctl=%u cval=%" PRIx64 "  counter=%" PRIx64 " cycles=%" PRIu64 "\n",
                 c.cntp_ctl, c.cntp_cval, c.cntv_ctl, c.cntv_cval, counter_at(c.cycles), c.cycles);
}

void Machine::print_statistics(std::FILE* out) const {
    const uint64_t instr = total_instructions();
    std::fprintf(out, "AArch64 %s machine statistics (%u cores, %.3f GHz, counter %.1f MHz)\n", board_name(), num_cpus(),
                 static_cast<double>(cfg_.cpu_hz) / 1e9, static_cast<double>(cfg_.counter_hz) / 1e6);
    std::fprintf(out, "  simulated time      : %.6f s\n", static_cast<double>(cycles_to_ns(now_)) / 1e9);
    std::fprintf(out, "  instructions        : %" PRIu64 "\n", instr);
    for (const auto& c : cpus_) std::fprintf(out, "    cpu%u              : %" PRIu64 "\n", c->id, c->icount);
    std::fprintf(out, "  idle time skipped   : %.6f s (%" PRIu64 " jumps)\n", static_cast<double>(cycles_to_ns(stat_idle_cycles)) / 1e9,
                 stat_idle_jumps);
    if (cfg_.real_time)
        std::fprintf(out, "  behind real time    : %.6f s (simulation slower than the real machine)\n",
                     static_cast<double>(stat_slip_ns) / 1e9);
    std::fprintf(out, "  code pages decoded  : %" PRIu64 " (%" PRIu64 " invalidations)\n", stat_code_pages, stat_code_invalidations);
    std::fprintf(out, "  interrupts          : %" PRIu64 "\n", stat_irqs);
    std::fprintf(out, "  exceptions          : %" PRIu64 " (%" PRIu64 " SVC, %" PRIu64 " aborts, %" PRIu64 " undefined)\n",
                 stat_exceptions, stat_svcs, stat_aborts, stat_undefs);
    std::fprintf(out, "  spin yields         : %" PRIu64 "\n", stat_yields);
    std::fprintf(out, "  TLB flushes / walks : %" PRIu64 " / %" PRIu64 "\n", stat_tlb_flushes, stat_walks);
    std::fprintf(out, "  serial bytes out/in : %" PRIu64 " / %" PRIu64 "\n", uart_->console().bytes_out(), uart_->console().bytes_in());
    if (scmi_) std::fprintf(out, "  SCMI messages       : %" PRIu64 "\n", scmi_->messages());
    if (netc_) {
        std::fprintf(out, "  NETC commands / MDIO: %" PRIu64 " / %" PRIu64 "\n", netc_->commands(), netc_->mdio_ops());
        netc_->print_statistics(out);
    }
    if (nic_) nic_->print_statistics(out);
}

} // namespace rtos_sim::a64

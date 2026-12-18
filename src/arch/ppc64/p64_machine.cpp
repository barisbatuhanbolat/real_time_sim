// T2080 machine: memory, device map, decoded code, doorbells and the run loop.

#include "p64_cpu.hpp"
#include "p64_devices.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sys/mman.h>

namespace rtos_sim::p64 {

namespace {

__extension__ typedef unsigned __int128 u128;

inline uint64_t mul_div(uint64_t a, uint64_t b, uint64_t c) { return static_cast<uint64_t>(static_cast<u128>(a) * b / c); }
inline uint64_t mul_div_ceil_sat(uint64_t a, uint64_t b, uint64_t c) {
    const u128 r = (static_cast<u128>(a) * b + c - 1) / c;
    return r > UINT64_MAX ? UINT64_MAX : static_cast<uint64_t>(r);
}

} // namespace

// ===========================================================================
// Construction

Machine::Machine(const BoardConfig& cfg) : cfg_(cfg) {
    cfg_.num_cores = std::clamp<uint32_t>(cfg_.num_cores, 1, MAX_CORES);
    if (cfg_.cpu_hz == 0) cfg_.cpu_hz = 1800000000ull;
    if (cfg_.tb_hz == 0) cfg_.tb_hz = SYSCLK_HZ * PLATFORM_RATIO / 16;
    if (cfg_.quantum == 0) cfg_.quantum = 20000;
    // DDR from 0; the T2080's DDR window ends below the CCSR / flash windows
    ram_size_ = std::clamp<uint64_t>(cfg_.ram_size & ~0xFFFull, 64ull << 20, 64ull << 30);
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
        c->m = this;
        cpus_.push_back(std::move(c));
    }

    timers_ = std::make_unique<CoreTimers>(*this);
    add_timed(timers_.get());
    mpic_ = std::make_unique<Mpic>(*this);
    add_timed(mpic_.get());
    console_ = std::make_unique<core::SerialConsole>(cfg_.serial_log, cfg_.serial_stdin);
    duart1_ = std::make_unique<Duart>(*this, MPIC_SRC_DUART1, console_.get());
    duart2_ = std::make_unique<Duart>(*this, MPIC_SRC_DUART2, nullptr);
    ifc_ = std::make_unique<Ifc>(*this);
    cpld_ = std::make_unique<Cpld>(*this);
    fman_ = std::make_unique<Fman>(*this);
    fman_->set_trace(cfg_.trace_net);
    add_timed(fman_.get());
    ccsr_ = std::make_unique<CcsrRegs>(*this);
    map_mmio(CCSR_BASE + MPIC_OFF, MPIC_SIZE, mpic_.get());
    map_mmio(CCSR_BASE + DUART1_OFF, 0x1000, duart1_.get());
    map_mmio(CCSR_BASE + DUART2_OFF, 0x1000, duart2_.get());
    map_mmio(CCSR_BASE + IFC_OFF, IFC_SIZE, ifc_.get());
    // DMA1-3; MPIC sources of channels 0-3 / 4-7
    static constexpr unsigned DMA_SRC[3][2] = {{28, 76}, {32, 80}, {464, 468}};
    for (unsigned e = 0; e < 3; ++e) {
        dma_[e] = std::make_unique<Dma>(*this, DMA_SRC[e][0], DMA_SRC[e][1]);
        map_mmio(CCSR_BASE + 0x100000 + e * 0x1000, 0x1000, dma_[e].get());
    }
    map_mmio(CCSR_BASE + FMAN_OFF, Fman::SIZE, fman_.get());
    map_mmio(NAND_WINDOW_PA, Ifc::SRAM_SIZE, ifc_->window());
    map_mmio(CPLD_PA, 0x1000, cpld_.get());
    map_mmio(CCSR_BASE, CCSR_SIZE, ccsr_.get());   // everything else in CCSR (searched last)

    console_->set_waiter(&waiter_);
    if (!cfg_.serial_wait_for.empty()) console_->hold_input_until(cfg_.serial_wait_for);
    if (!cfg_.serial_input.empty()) console_->inject(cfg_.serial_input);
}

Machine::~Machine() {
    console_->set_waiter(nullptr);
    console_->flush();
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
uint64_t Machine::tb_at(uint64_t cycles) const { return mul_div(cycles, cfg_.tb_hz, cfg_.cpu_hz); }
uint64_t Machine::cycle_of_tb(uint64_t ticks) const { return mul_div_ceil_sat(ticks, cfg_.cpu_hz, cfg_.tb_hz); }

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

uint64_t Machine::phys_read64be(uint64_t pa) {
    uint64_t v = 0;
    if (const uint8_t* h = ram_ptr(pa); h && (pa & 0xFFF) <= 0xFF8) {
        std::memcpy(&v, h, 8);
        return __builtin_bswap64(v);
    }
    uint8_t b[8];
    phys_read(pa, b, 8);
    for (uint8_t x : b) v = (v << 8) | x;
    return v;
}

CodePage* Machine::code_page(uint64_t pa_page) {
    const uint64_t i = pa_page >> 12;
    CodePage* p = code_pages_[i];
    if (P64_LIKELY(p)) {
        if (P64_UNLIKELY(!code_live_[i])) code_live_[i] = 1;
        return p;
    }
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
        for (auto& regime : c->stlb)
            for (auto& e : regime)
                if (e.pa_page == pa_page) e.tag_w = TLB_INVALID;
    return p;
}

void Machine::invalidate_code(uint64_t pa, size_t n) {
    pending_inval_.emplace_back(pa, n);
    if (current_cpu_) {
        // the store's own instruction may be among the slots: reset them once it has completed
        current_cpu_->stop = true;
        return;
    }
    apply_invalidations();
}

void Machine::apply_invalidations() {
    for (const auto& [pa, n] : pending_inval_) {
        const uint64_t first = pa & ~3ull, last = (pa + n - 1) & ~3ull;
        for (uint64_t a = first; a <= last; a += 4) {
            const uint64_t i = a >> 12;
            CodePage* p = i < code_pages_.size() ? code_pages_[i] : nullptr;
            if (!p) continue;
            // the word itself and the branches up to 32 instructions after it (their loop analysis read it)
            const unsigned w = static_cast<unsigned>((a >> 2) & 1023);
            for (unsigned k = w; k <= std::min(w + 32u, 1023u); ++k) {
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

uint64_t Machine::mmio_read(Cpu* cpu, uint64_t pa, int size) {
    if (last_region_ && pa - last_region_->base < last_region_->size)
        return last_region_->dev->read(cpu, pa - last_region_->base, size);
    for (auto& r : mmio_) {
        if (pa - r.base < r.size) {
            if (r.dev != ccsr_.get()) last_region_ = &r;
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
            if (r.dev != ccsr_.get()) last_region_ = &r;
            r.dev->write(cpu, pa - r.base, size, value);
            return;
        }
    }
    note_unknown("mmio", pa, size, true, value);
}

void Machine::note_unknown(const char* what, uint64_t addr, int size, bool write, uint64_t value) {
    if (!cfg_.trace_unknown_io && cfg_.verbose < 1) return;
    const uint64_t key = (addr << 1) | (write ? 1 : 0);
    const bool seen = std::find(unknown_seen_.begin(), unknown_seen_.end(), key) != unknown_seen_.end();
    if (seen && cfg_.verbose < 3) return;
    if (!seen) unknown_seen_.push_back(key);
    const Cpu* c = current_cpu_;
    std::fprintf(stderr, "[p64] %s %s 0x%" PRIx64 " size %d", what, write ? "write" : "read", addr, size);
    if (write) std::fprintf(stderr, " value 0x%" PRIx64, value);
    if (c) std::fprintf(stderr, " (cpu%u pc 0x%" PRIx64 ")", c->id, c->pc);
    std::fprintf(stderr, "\n");
}

void Machine::note_illegal(Cpu& c, uint32_t raw) {
    ++stat_illegal;
    if (std::find(illegal_seen_.begin(), illegal_seen_.end(), raw) != illegal_seen_.end() && cfg_.verbose < 3) return;
    if (illegal_seen_.size() < 256) illegal_seen_.push_back(raw);
    std::fprintf(stderr, "[p64] cpu%u: illegal instruction 0x%08x at 0x%" PRIx64 " (msr 0x%" PRIx64 ")\n", c.id, raw, c.pc, c.msr);
    if (cfg_.trace) {
        dump_trace(stderr, c);
        dump_cpu(stderr, c);
    }
}

void Machine::dump_trace(std::FILE* out, const Cpu& c) const {
    std::fprintf(out, "cpu%u: last pcs (oldest first):", c.id);
    for (uint32_t k = 0; k < 64; ++k) {
        const uint64_t pc = c.trace_ring[(c.trace_pos + k) & 63];
        if (k % 8 == 0) std::fprintf(out, "\n ");
        std::fprintf(out, " %" PRIx64, pc);
    }
    std::fprintf(out, "\n");
}

// ===========================================================================
// Interrupts and cores

void Machine::set_core_int(uint32_t core, bool level) {
    if (core >= cpus_.size()) return;
    Cpu& c = *cpus_[core];
    c.int_line = level;
    update_pending(c);
    kick();
}

void Machine::send_doorbell(Cpu& from, uint64_t rb) {
    const uint32_t type = static_cast<uint32_t>(rb >> 27) & 0x1F;
    const bool broadcast = (rb >> 26) & 1;
    const uint32_t pirtag = static_cast<uint32_t>(rb) & 0x3FFF;
    const uint32_t bit = type == 0 ? uint32_t{PEND_DBELL} : type == 1 ? uint32_t{PEND_CDBELL} : 0u;
    if (!bit) return;
    for (auto& t : cpus_) {
        if (!broadcast && t->pir != pirtag) continue;
        t->pend |= bit;
        t->stop = true;
    }
    (void)from;
    kick();
}

void Machine::flush_all_tlbs() {
    for (auto& c : cpus_) c->flush_tlb();
}

void Machine::broadcast_tlbivax(uint64_t ea, bool tlb1) {
    for (auto& c : cpus_) invalidate_page_local(*c, ea, tlb1);
    ++stat_tlb_flushes;
}

void Machine::core_reset_request(uint32_t mask) {
    if (cfg_.verbose) std::fprintf(stderr, "[p64] core reset request 0x%x ignored\n", mask);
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

void Machine::queue_serial_input(const std::string& s) { console_->inject(s); }

void Machine::reset_cpu(Cpu& c, uint64_t entry) {
    std::memset(c.gpr, 0, sizeof(c.gpr));
    std::memset(c.fpr, 0, sizeof(c.fpr));
    c.pc = entry;
    c.lr = c.ctr = 0;
    c.cr = c.xer = 0;
    c.ca = 0;
    c.fpscr = 0;
    c.msr = MSR_ME;   // 32-bit mode, translation in address space 0, interrupts off
    c.pir = c.id;     // as "cpu <n> release <entry> <n>" sets it
    c.pid = 0;
    c.epcr = 0;
    c.tcr = c.tsr = c.decar = 0;
    c.dec_running = false;
    c.tb_offset = 0;
    c.ivpr = 0;
    std::memset(c.ivor, 0, sizeof(c.ivor));
    c.pend = 0;
    c.int_line = false;
    c.resv_size = 0;
    // U-Boot enables the L1 caches with parity on every core before releasing it
    std::memset(c.spr_store, 0, sizeof(c.spr_store));
    c.spr_store[1010] = c.spr_store[1011] = 0x00010001;   // L1CSR0 / L1CSR1: CPE | CE
    // U-Boot's TLB1 at hand-over: DDR 1:1 (2 x 1 GiB), CCSR at EA 0xFE000000 (cache inhibited, guarded)
    for (auto& e : c.tlb1) e = HwTlb{};
    for (auto& e : c.tlb0) e = HwTlb{};
    c.tlb0_count = 0;
    auto map = [&](unsigned esel, uint64_t ea, uint64_t pa, unsigned tsize, uint32_t attr) {
        HwTlb& e = c.tlb1[esel];
        e.v = e.iprot = true;
        e.tsize = static_cast<uint8_t>(tsize);
        e.mask = (1024ull << tsize) - 1;
        e.epn = ea;
        e.rpn = pa;
        e.mas2_attr = attr;
        e.mas3_low = 0x3F;
    };
    map(0, 0x00000000, 0x00000000, 20, 0x4);
    map(1, 0x40000000, 0x40000000, 20, 0x4);
    map(2, CCSR_EA, CCSR_BASE, 14, 0xA);
    c.powered = true;
    c.halted = c.idle = false;
    c.stop = true;
    c.spin_pc = c.spin_hash = 0;
    c.spin_iters = 0;
    c.update_mode();
    c.flush_tlb();
    timers_->update(c);
}

bool Machine::load_nand(std::string& error) {
    return cfg_.nand_image.empty() || ifc_->load_nand(cfg_.nand_image, error);
}

bool Machine::save_nand(std::string& error) {
    if (cfg_.nand_image.empty() || !ifc_->nand_changed()) return true;
    return ifc_->save_nand(cfg_.nand_image, error);
}

bool Machine::attach_network(const std::string& spec, unsigned mac, const std::string& pcap, std::string& error) {
    if (fman_->attached()) {
        error = "the FMan already has a network";
        return false;
    }
    auto backend = net::create_backend(spec, error);
    if (!backend) return false;
    backend->set_rx_notify([this] { waiter_.notify(); });
    return fman_->attach(std::move(backend), mac, pcap, error);
}

void Machine::boot() {
    // every core released at the entry; the image's boot code keeps PIR 0 as the master
    for (auto& c : cpus_) reset_cpu(*c, entry_);
}

bool Machine::cpu_idle(const Cpu& c) const {
    if (!c.powered) return true;
    if (c.halted || c.idle) return !c.can_interrupt();
    return false;
}

// ===========================================================================
// Execution

template <bool TRACE>
void Machine::execute(Cpu& c) {
    const uint64_t start = c.cycles;
    while (c.cycles < c.slice_end) {
        if (c.stop) {
            c.stop = false;
            if (!pending_inval_.empty()) apply_invalidations();
            if (stop_requested_ || !c.powered) break;
            if (c.can_interrupt()) {
                take_pending_interrupt(c);
                c.stop = false;
            }
            if (c.halted || c.idle || c.yielded) break;
        }
        try {
            const uint64_t pc = c.pc;
            if (P64_UNLIKELY((pc & PAGE_MASK) != c.fetch_va)) {
                const TlbEntry* e = &c.tlb_i[(pc >> 12) & (TLB_SIZE - 1)];
                if (e->tag_x != (pc & PAGE_MASK)) e = &tlb_fill(c, pc, Access::Exec);
                if (!e->ram) {
                    ++stat_storage;
                    throw Fault{IV_ISI, 0, pc, false};
                }
                c.fetch_page = code_page(e->pa_page)->insn;
                c.fetch_va = pc & PAGE_MASK;
            }
            const Insn* ip = c.fetch_page + ((pc >> 2) & 1023);
            const uint64_t end = c.slice_end;
            for (;;) {
                ++c.cycles;
                if (TRACE) c.trace_ring[c.trace_pos++ & 63] = c.pc;
                if (P64_LIKELY(ip->fn(c, *ip))) {
                    c.pc += 4;
                    ++ip;
                    if (P64_UNLIKELY((c.pc & 0xFFF) == 0)) {
                        c.pc &= c.ea_mask;
                        break;
                    }
                } else {
                    if (c.stop || (c.pc & PAGE_MASK) != c.fetch_va) break;
                    ip = c.fetch_page + ((c.pc >> 2) & 1023);
                }
                if (P64_UNLIKELY(c.cycles >= end)) break;
            }
        } catch (const Fault& f) {
            if (f.set_dear) c.dear = f.dear;
            interrupt_at(c, f.ivor, f.esr, c.pc);
        }
    }
    c.icount += c.cycles - start;
}

void Machine::run_cpu(Cpu& c, uint64_t until) {
    current_cpu_ = &c;
    c.slice_end = until;
    c.yielded = false;
    if (!cpu_idle(c)) {
        if (c.can_interrupt()) c.halted = c.idle = false;
        c.stop = true;   // check interrupts first
        if (P64_UNLIKELY(cfg_.trace)) execute<true>(c);
        else execute<false>(c);
        if (P64_UNLIKELY(cfg_.verbose >= 2) && pc_samples_.size() < 4000000) pc_samples_.push_back(c.pc);
    }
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
        duart1_->poll();
        console_->flush();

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
                if (!console_->input_possible()) {
                    res.stop_reason = "all cores halted with no pending events";
                    break;
                }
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

    console_->flush();
    if (cfg_.verbose >= 2) {
        for (const auto& cp : cpus_) {
            dump_cpu(stderr, *cp);
            if (cfg_.trace) dump_trace(stderr, *cp);
        }
        mpic_->dump(stderr);
        std::vector<std::pair<uint64_t, uint64_t>> hist;
        std::sort(pc_samples_.begin(), pc_samples_.end());
        for (size_t k = 0; k < pc_samples_.size();) {
            size_t j = k;
            while (j < pc_samples_.size() && pc_samples_[j] == pc_samples_[k]) ++j;
            hist.emplace_back(j - k, pc_samples_[k]);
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

uint64_t be(const std::vector<uint8_t>& d, size_t off, int n) {
    uint64_t v = 0;
    if (off + static_cast<size_t>(n) > d.size()) return 0;
    for (int k = 0; k < n; ++k) v = (v << 8) | d[off + k];
    return v;
}

struct ElfSection {
    std::string name;
    uint64_t addr = 0, offset = 0, size = 0;
};

// ELF64 big-endian PowerPC64 at base: its sections
bool elf_sections(const std::vector<uint8_t>& d, size_t base, std::vector<ElfSection>& out) {
    if (base + 0x40 > d.size() || std::memcmp(d.data() + base, "\x7f" "ELF", 4) != 0) return false;
    if (d[base + 4] != 2 || d[base + 5] != 2 || be(d, base + 0x12, 2) != 21) return false;
    const uint64_t shoff = be(d, base + 0x28, 8);
    const unsigned shentsize = static_cast<unsigned>(be(d, base + 0x3A, 2)), shnum = static_cast<unsigned>(be(d, base + 0x3C, 2)),
                   shstrndx = static_cast<unsigned>(be(d, base + 0x3E, 2));
    if (shentsize < 0x40 || base + shoff + static_cast<uint64_t>(shnum) * shentsize > d.size()) return false;
    std::vector<ElfSection> secs(shnum);
    std::vector<uint32_t> names(shnum);
    for (unsigned k = 0; k < shnum; ++k) {
        const size_t sh = base + shoff + static_cast<size_t>(k) * shentsize;
        names[k] = static_cast<uint32_t>(be(d, sh, 4));
        secs[k].addr = be(d, sh + 0x10, 8);
        secs[k].offset = be(d, sh + 0x18, 8);
        secs[k].size = be(d, sh + 0x20, 8);
    }
    if (shstrndx < shnum) {
        const size_t strtab = base + secs[shstrndx].offset;
        for (unsigned k = 0; k < shnum; ++k)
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
        if (be(d, 0x08, 4) != 1) {
            error = path + ": pack type " + std::to_string(be(d, 0x08, 4)) +
                    " is not bootable (or not a big-endian PowerPC pack; configuration packs cannot be run)";
            return false;
        }
        // the image is the first PowerPC64 ELF with a .download section (where the whole pack is placed)
        for (size_t at = 0; at + 0x40 <= d.size(); at += 4) {
            if (d[at] != 0x7F || std::memcmp(d.data() + at, "\x7f" "ELF", 4) != 0) continue;
            std::vector<ElfSection> secs;
            if (!elf_sections(d, at, secs)) continue;
            const ElfSection* download = nullptr;
            const ElfSection* text = nullptr;
            for (const auto& s : secs) {
                if (s.name == ".download") download = &s;
                else if (s.name == ".text") text = &s;
            }
            if (!download || !text) continue;
            if (d.size() > download->size) {
                error = path + ": pack larger than the image's .download area";
                return false;
            }
            if (!phys_write(download->addr, d.data(), d.size())) {
                error = path + ": .download area is outside RAM";
                return false;
            }
            const uint64_t e_entry = be(d, at + 0x18, 8);
            entry_ = download->addr + at + text->offset + (e_entry - text->addr);
            if (cfg_.verbose)
                std::fprintf(stderr, "[p64] pack loaded at 0x%" PRIx64 " (%zu bytes), image ELF at +0x%zx, entry 0x%" PRIx64 "\n",
                             download->addr, d.size(), at, entry_);
            return true;
        }
        error = path + ": no PowerPC64 image with a .download section in the pack (not a t2080 pack?)";
        return false;
    }

    if (std::memcmp(d.data(), "\x7f" "ELF", 4) == 0) {
        if (d[4] != 2 || d[5] != 2 || be(d, 0x12, 2) != 21) {
            error = path + ": not a big-endian PowerPC64 ELF64 image";
            return false;
        }
        const uint64_t phoff = be(d, 0x20, 8);
        const unsigned phentsize = static_cast<unsigned>(be(d, 0x36, 2)), phnum = static_cast<unsigned>(be(d, 0x38, 2));
        for (unsigned k = 0; k < phnum; ++k) {
            const size_t ph = phoff + static_cast<size_t>(k) * phentsize;
            if (be(d, ph, 4) != 1) continue;
            const uint64_t off = be(d, ph + 0x08, 8), paddr = be(d, ph + 0x18, 8), filesz = be(d, ph + 0x20, 8),
                           memsz = be(d, ph + 0x28, 8);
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
        entry_ = be(d, 0x18, 8);
        return true;
    }
    error = path + ": unknown image format (expected a GzIS .pack or a PowerPC64 ELF64 file)";
    return false;
}

// ===========================================================================
// Diagnostics

void Machine::dump_cpu(std::FILE* out, const Cpu& c) const {
    std::fprintf(out, "cpu%u: pc=%016" PRIx64 " msr=%08" PRIx64 " cr=%08x xer=%08x lr=%016" PRIx64 " ctr=%016" PRIx64 "%s%s%s pend=%x\n",
                 c.id, c.pc, c.msr, c.cr, c.get_xer(), c.lr, c.ctr, c.powered ? "" : " off", c.halted ? " wait" : "",
                 c.idle ? " idle" : "", c.pend);
    for (int k = 0; k < 32; k += 4) {
        std::fprintf(out, " ");
        for (int j = k; j < k + 4; ++j) std::fprintf(out, " r%-2d=%016" PRIx64, j, c.gpr[j]);
        std::fprintf(out, "\n");
    }
    std::fprintf(out, "  srr0=%016" PRIx64 " srr1=%08" PRIx64 " dear=%016" PRIx64 " esr=%08x ivpr=%016" PRIx64 " pid=%u pir=%u\n",
                 c.srr0, c.srr1, c.dear, c.esr, c.ivpr, c.pid, c.pir);
    std::fprintf(out, "  tcr=%08x tsr=%08x dec=%u decar=%u tb=%" PRIu64 " cycles=%" PRIu64 "\n", c.tcr, c.tsr, dec_value(c),
                 c.decar, timebase(c), c.cycles);
    for (unsigned k = 0; k < TLB1_ENTRIES; ++k) {
        const HwTlb& e = c.tlb1[k];
        if (!e.v) continue;
        std::fprintf(out, "  tlb1[%2u] ea=%010" PRIx64 " pa=%010" PRIx64 " size=%" PRIx64 " tid=%u ts=%u%s%s attr=%x perm=%x\n", k,
                     e.epn, e.rpn, e.mask + 1, e.tid, e.ts, e.iprot ? " iprot" : "", e.ind ? " ind" : "", e.mas2_attr, e.mas3_low);
    }
}

void Machine::print_statistics(std::FILE* out) const {
    const uint64_t instr = total_instructions();
    std::fprintf(out, "PowerPC %s machine statistics (%u x %s, %.3f GHz, timebase %.5f MHz)\n", board_name(), num_cpus(), cpu_name(),
                 static_cast<double>(cfg_.cpu_hz) / 1e9, static_cast<double>(cfg_.tb_hz) / 1e6);
    std::fprintf(out, "  simulated time      : %.6f s\n", static_cast<double>(cycles_to_ns(now_)) / 1e9);
    std::fprintf(out, "  instructions        : %" PRIu64 "\n", instr);
    for (const auto& c : cpus_)
        std::fprintf(out, "    cpu%u              : %" PRIu64 " (pc 0x%" PRIx64 "%s)\n", c->id, c->icount, c->pc,
                     c->idle ? ", idle loop" : c->halted ? ", waiting" : "");
    std::fprintf(out, "  idle time skipped   : %.6f s (%" PRIu64 " jumps)\n", static_cast<double>(cycles_to_ns(stat_idle_cycles)) / 1e9,
                 stat_idle_jumps);
    if (cfg_.real_time)
        std::fprintf(out, "  behind real time    : %.6f s (simulation slower than the real machine)\n",
                     static_cast<double>(stat_slip_ns) / 1e9);
    std::fprintf(out, "  code pages decoded  : %" PRIu64 " (%" PRIu64 " invalidations)\n", stat_code_pages, stat_code_invalidations);
    std::fprintf(out, "  interrupts          : %" PRIu64 " external (%" PRIu64 " MPIC acks), %" PRIu64 " doorbells\n", stat_irqs,
                 mpic_->acks(), stat_doorbells);
    std::fprintf(out, "  exceptions          : %" PRIu64 " (%" PRIu64 " system calls, %" PRIu64 " TLB errors, %" PRIu64
                      " storage, %" PRIu64 " program, %" PRIu64 " illegal)\n",
                 stat_exceptions, stat_syscalls, stat_tlb_errors, stat_storage, stat_program, stat_illegal);
    std::fprintf(out, "  spin yields         : %" PRIu64 "\n", stat_yields);
    std::fprintf(out, "  TLB flushes / walks : %" PRIu64 " / %" PRIu64 "\n", stat_tlb_flushes, stat_walks);
    std::fprintf(out, "  serial bytes out/in : %" PRIu64 " / %" PRIu64 "\n", console_->bytes_out(), console_->bytes_in());
    std::fprintf(out, "  NAND sequences      : %" PRIu64 "\n", ifc_->sequences());
    std::fprintf(out, "  DMA transfers       : %" PRIu64 "\n",
                 dma_[0]->transfers() + dma_[1]->transfers() + dma_[2]->transfers());
    fman_->print_statistics(out);
}

} // namespace rtos_sim::p64

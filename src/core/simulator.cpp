#include "core/simulator.hpp"
#include "core/memory.hpp"
#include "core/cpu_state.hpp"
#include "core/instruction_decoder.hpp"
#include "core/timing_model.hpp"
#include "core/tracer.hpp"
#include "core/plugin_manager.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/instruction_decoder.hpp"
#include "arch/aarch64/instruction_executor.hpp"
#include "arch/aarch64/timing.hpp"
#include "rtos/kernel.hpp"
#include "bsps/bsp_base.hpp"
#include "sim/config.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <new>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace rtos_sim::core {

namespace {

const char* arch_name(arch::ArchId a) {
    switch (a) {
    case arch::ArchId::AARCH64: return "aarch64";
    case arch::ArchId::PPC32: return "ppc32";
    case arch::ArchId::PPC64: return "ppc64";
    case arch::ArchId::X86_64: return "x86_64";
    default: return "unknown";
    }
}

std::string hex(uint64_t v) {
    std::ostringstream o;
    o << "0x" << std::hex << v;
    return o.str();
}

// Generic-timer PPIs (GIC numbering) on QEMU virt
constexpr uint32_t IRQ_CNTP = 30;
constexpr uint32_t IRQ_CNTV = 27;

// ---------------------------------------------------------------------------
// ELF loading (ELF32/ELF64, little and big endian)
// ---------------------------------------------------------------------------
struct ElfSegment {
    uint64_t paddr;
    uint64_t vaddr;
    uint64_t offset;
    uint64_t filesz;
    uint64_t memsz;
};

struct ElfImage {
    uint64_t entry = 0;
    std::vector<ElfSegment> segments;
};

bool is_elf(const std::vector<uint8_t>& f) {
    return f.size() >= 52 && f[0] == 0x7F && f[1] == 'E' && f[2] == 'L' && f[3] == 'F';
}

bool parse_elf(const std::vector<uint8_t>& f, ElfImage& img, std::string& err) {
    const bool is64 = f[4] == 2;
    const bool be = f[5] == 2;
    if ((f[4] != 1 && f[4] != 2) || (f[5] != 1 && f[5] != 2)) {
        err = "unsupported ELF class/encoding";
        return false;
    }
    auto rd = [&](uint64_t off, int n) -> uint64_t {
        if (off + n > f.size()) throw std::out_of_range("ELF field outside file");
        uint64_t v = 0;
        for (int i = 0; i < n; ++i) {
            uint64_t byte = f[off + (be ? i : n - 1 - i)];
            v = (v << 8) | byte;
        }
        return v;
    };
    try {
        uint64_t phoff, phentsize, phnum;
        if (is64) {
            img.entry = rd(24, 8);
            phoff = rd(32, 8);
            phentsize = rd(54, 2);
            phnum = rd(56, 2);
        } else {
            img.entry = rd(24, 4);
            phoff = rd(28, 4);
            phentsize = rd(42, 2);
            phnum = rd(44, 2);
        }
        for (uint64_t i = 0; i < phnum; ++i) {
            uint64_t ph = phoff + i * phentsize;
            if (rd(ph, 4) != 1) continue; // PT_LOAD only
            ElfSegment s{};
            if (is64) {
                s.offset = rd(ph + 8, 8);
                s.vaddr = rd(ph + 16, 8);
                s.paddr = rd(ph + 24, 8);
                s.filesz = rd(ph + 32, 8);
                s.memsz = rd(ph + 40, 8);
            } else {
                s.offset = rd(ph + 4, 4);
                s.vaddr = rd(ph + 8, 4);
                s.paddr = rd(ph + 12, 4);
                s.filesz = rd(ph + 16, 4);
                s.memsz = rd(ph + 20, 4);
            }
            if (s.offset + s.filesz > f.size() || s.memsz < s.filesz) {
                err = "PT_LOAD segment " + std::to_string(i) + " is truncated or malformed";
                return false;
            }
            if (s.memsz) img.segments.push_back(s);
        }
    } catch (const std::exception& e) {
        err = e.what();
        return false;
    }
    if (img.segments.empty()) {
        err = "no loadable segments";
        return false;
    }
    // Entry is virtual; with the MMU off the core starts at the physical alias
    for (const auto& s : img.segments) {
        if (img.entry >= s.vaddr && img.entry < s.vaddr + s.memsz) {
            img.entry = img.entry - s.vaddr + s.paddr;
            break;
        }
    }
    return true;
}

} // namespace

// ---------------------------------------------------------------------------
// Construction / initialization
// ---------------------------------------------------------------------------

Simulator::Simulator(const sim::Config& config) : config_(config) {
    for (const auto& dir : config.plugin_dirs) {
        plugin_manager_.load_plugins_from_directory(dir);
    }
}

Simulator::~Simulator() {
    shutdown();
}

std::unique_ptr<CPUContext> Simulator::create_cpu_context(uint32_t core_id) {
    switch (config_.arch) {
    case arch::ArchId::AARCH64: {
        auto ctx = std::make_unique<arch::aarch64::CPUContextAArch64>(core_id);
        ctx->set_cpu_frequency(config_.cpu_freq_hz);
        if (bsp_) {
            ctx->write_sysreg(static_cast<uint32_t>(arch::aarch64::SysReg::CNTFRQ_EL0), bsp_->get_timer_frequency());
        }
        return ctx;
    }
    case arch::ArchId::PPC32:
    case arch::ArchId::PPC64:
    case arch::ArchId::X86_64:
        throw std::runtime_error(std::string("the ") + arch_name(config_.arch) +
                                 " CPU backend is not implemented yet (only aarch64 can execute code)");
    default:
        throw std::runtime_error("unknown architecture");
    }
}

std::unique_ptr<TimingModel> Simulator::create_timing_model(uint32_t core_id) {
    if (!config_.enable_timing_model || config_.arch != arch::ArchId::AARCH64) {
        return std::make_unique<TimingModel>(CacheTimingConfig{}, BranchPredictorConfig{},
                                             std::vector<ExecUnitConfig>{});
    }

    using TM = arch::aarch64::TimingModelAArch64;
    static const std::pair<const char*, TM::MicroArchConfig (*)()> presets[] = {
        {"cortex-a53", &TM::cortex_a53_config},   {"cortex-a55", &TM::cortex_a55_config},
        {"cortex-a57", &TM::cortex_a57_config},   {"cortex-a72", &TM::cortex_a72_config},
        {"cortex-a73", &TM::cortex_a73_config},   {"cortex-a75", &TM::cortex_a75_config},
        {"cortex-a76", &TM::cortex_a76_config},   {"cortex-a77", &TM::cortex_a77_config},
        {"cortex-a78", &TM::cortex_a78_config},   {"cortex-x1", &TM::cortex_x1_config},
        {"cortex-x2", &TM::cortex_x2_config},     {"neoverse-n1", &TM::neoverse_n1_config},
        {"neoverse-n2", &TM::neoverse_n2_config}, {"neoverse-v1", &TM::neoverse_v1_config},
        {"neoverse-v2", &TM::neoverse_v2_config}, {"generic", &TM::generic_inorder_config},
    };
    for (const auto& [name, make] : presets) {
        if (config_.cpu_model == name) return std::make_unique<TM>(make());
    }
    std::cerr << "Warning: no timing preset for CPU model '" << config_.cpu_model
              << "', using cortex-a72" << std::endl;
    return std::make_unique<TM>(TM::cortex_a72_config());
}

bool Simulator::initialize(std::unique_ptr<bsps::BSPBase> bsp) {
    if (initialized_) {
        std::cerr << "Simulator already initialized" << std::endl;
        return false;
    }
    bsp_ = std::move(bsp);
    if (!bsp_) {
        std::cerr << "No BSP provided" << std::endl;
        return false;
    }
    if (bsp_->get_arch() != config_.arch) {
        std::cerr << "BSP architecture mismatch: BSP '" << bsp_->get_name() << "' is "
                  << arch_name(bsp_->get_arch()) << ", config is " << arch_name(config_.arch) << std::endl;
        return false;
    }
    if (!bsp_->validate_config()) {
        std::cerr << "BSP '" << bsp_->get_name() << "' rejected its board configuration" << std::endl;
        return false;
    }
    if (config_.num_cores == 0) config_.num_cores = 1;
    if (config_.cpu_freq_hz == 0) config_.cpu_freq_hz = 1000000000ULL;

    // RAM layout comes from the board
    const auto& board = bsp_->get_config();
    try {
        auto mem = std::make_unique<PhysicalMemory>(board.memory_size, board.memory_base);
        phys_mem_ = mem.get();
        memory_ = std::move(mem);
    } catch (const std::bad_alloc&) {
        std::cerr << "Cannot allocate " << (board.memory_size >> 20) << " MB of guest RAM" << std::endl;
        return false;
    }

    // Tracing must be configured before the executors capture the tracer
    if (config_.trace_enabled) {
        tracer_.set_enabled(true);
        tracer_.set_format(config_.trace_format);
        if (!config_.trace_output.empty()) tracer_.set_output_file(config_.trace_output);
        tracer_.set_sampling_rate(config_.trace_sampling_rate);
    }

    // CPU cores
    try {
        for (uint32_t i = 0; i < config_.num_cores; ++i) {
            auto ctx = create_cpu_context(i);
            auto* a64 = dynamic_cast<arch::aarch64::CPUContextAArch64*>(ctx.get());
            if (!a64) {
                std::cerr << "Core " << i << ": no executable CPU backend" << std::endl;
                return false;
            }
            executors_.push_back(std::make_unique<arch::aarch64::InstructionExecutorAArch64>(
                a64, memory_.get(), config_.trace_enabled ? &tracer_ : nullptr));
            timing_models_.push_back(create_timing_model(i));
            decode_cache_.emplace_back(DECODE_CACHE_SIZE);
            aarch64_cores_.push_back(a64);
            cores_.push_back(std::move(ctx));
        }
    } catch (const std::exception& e) {
        std::cerr << "Cannot create CPU: " << e.what() << std::endl;
        return false;
    }
    core_enabled_.assign(cores_.size(), true);
    fault_pc_.assign(cores_.size(), ~0ULL);
    fault_repeats_.assign(cores_.size(), 0);

    if (!bsp_->initialize(memory_.get(), cores_[0].get())) {
        std::cerr << "BSP initialization failed" << std::endl;
        return false;
    }
    for (uint32_t i = 0; i < cores_.size(); ++i) {
        bsp_->reset(memory_.get(), cores_[i].get());
        if (!bsp_->bring_up_core(i, cores_[i].get())) {
            std::cerr << "Failed to bring up core " << i << std::endl;
            return false;
        }
    }

    // RTOS kernel model
    rtos::KernelConfig kc = config_.kernel_config;
    kc.num_cores = config_.num_cores;
    kc.cpu_freq_hz = config_.cpu_freq_hz;
    kernel_ = std::make_unique<rtos::Kernel>(kc);
    if (!kernel_->initialize(cores_[0].get(), memory_.get(), &event_queue_)) {
        std::cerr << "Kernel initialization failed" << std::endl;
        return false;
    }
    kernel_->start_scheduler();
    tick_interval_ = kernel_->get_config().cycles_per_tick();
    next_tick_cycle_ = global_cycle_ + tick_interval_;

    if (!plugin_manager_.initialize_all(this)) {
        std::cerr << "Plugin initialization failed" << std::endl;
        return false;
    }

    initialized_ = true;
    std::cout << "Simulator initialized: " << bsp_->get_name() << " (" << arch_name(config_.arch) << ", "
              << config_.cpu_model << "), " << config_.num_cores << " core(s) @ "
              << config_.cpu_freq_hz / 1000000 << " MHz, RAM " << hex(board.memory_base) << "-"
              << hex(board.memory_base + board.memory_size - 1) << " (" << (board.memory_size >> 20) << " MB)"
              << std::endl;
    return true;
}

void Simulator::shutdown() {
    if (!initialized_ && !bsp_ && cores_.empty()) return;
    request_stop();

    if (kernel_) {
        kernel_->shutdown();
        kernel_.reset();
    }
    if (bsp_) {
        bsp_->shutdown(memory_.get());
        bsp_.reset();
    }
    if (initialized_) plugin_manager_.shutdown_all();

    tracer_.flush();
    tracer_.close();

    // Executors reference the cores and memory: release them first
    executors_.clear();
    decode_cache_.clear();
    aarch64_cores_.clear();
    cores_.clear();
    timing_models_.clear();
    phys_mem_ = nullptr;
    memory_.reset();

    bool was_initialized = initialized_;
    initialized_ = false;
    if (was_initialized) std::cout << "Simulator shutdown complete" << std::endl;
}

// ---------------------------------------------------------------------------
// Image loading
// ---------------------------------------------------------------------------

bool Simulator::load_file(const std::string& what, const std::string& path, uint64_t load_addr, size_t* loaded) {
    if (!memory_) {
        std::cerr << "Cannot load " << what << " before the simulator is initialized" << std::endl;
        return false;
    }
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        std::cerr << "Failed to open " << what << ": " << path << std::endl;
        return false;
    }
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

    MemAccessAttrs attrs;
    attrs.is_write = true;
    if (memory_->write_physical(load_addr, data.data(), data.size(), attrs) != MemResult::OK) {
        std::cerr << "Failed to load " << what << " (" << data.size() << " bytes) at " << hex(load_addr)
                  << ": the range is not inside guest RAM" << std::endl;
        return false;
    }
    if (loaded) *loaded = data.size();
    std::cout << "Loaded " << what << ": " << path << " (" << data.size() << " bytes) at " << hex(load_addr) << std::endl;
    return true;
}

bool Simulator::load_kernel(const std::string& path, uint64_t load_addr) {
    if (!memory_) {
        std::cerr << "Cannot load kernel before the simulator is initialized" << std::endl;
        return false;
    }
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        std::cerr << "Failed to open kernel: " << path << std::endl;
        return false;
    }
    std::vector<uint8_t> image((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    MemAccessAttrs attrs;
    attrs.is_write = true;
    uint64_t entry = load_addr;

    if (is_elf(image)) {
        ElfImage elf;
        std::string err;
        if (!parse_elf(image, elf, err)) {
            std::cerr << "Invalid ELF kernel " << path << ": " << err << std::endl;
            return false;
        }
        static const std::vector<uint8_t> zeros(64 * 1024, 0);
        for (const auto& s : elf.segments) {
            if (s.filesz && memory_->write_physical(s.paddr, image.data() + s.offset, s.filesz, attrs) != MemResult::OK) {
                std::cerr << "ELF segment at " << hex(s.paddr) << " (" << s.filesz
                          << " bytes) is outside guest RAM" << std::endl;
                return false;
            }
            for (uint64_t off = s.filesz; off < s.memsz;) { // .bss
                uint64_t n = std::min<uint64_t>(zeros.size(), s.memsz - off);
                if (memory_->write_physical(s.paddr + off, zeros.data(), n, attrs) != MemResult::OK) {
                    std::cerr << "ELF .bss at " << hex(s.paddr + off) << " is outside guest RAM" << std::endl;
                    return false;
                }
                off += n;
            }
        }
        entry = elf.entry;
        std::cout << "Loaded ELF kernel: " << path << " (" << elf.segments.size()
                  << " segment(s)), entry " << hex(entry) << std::endl;
    } else {
        if (memory_->write_physical(load_addr, image.data(), image.size(), attrs) != MemResult::OK) {
            std::cerr << "Kernel (" << image.size() << " bytes) at " << hex(load_addr)
                      << " does not fit in guest RAM" << std::endl;
            return false;
        }
        std::cout << "Loaded kernel: " << path << " (" << image.size() << " bytes) at " << hex(load_addr) << std::endl;
    }

    // Boot protocol: every core starts at the entry point (the image parks
    // secondaries by MPIDR), x0 = DTB address, x1-x3 = 0.
    for (auto& ctx : cores_) {
        ctx->write_pc(entry);
        ctx->write_gpr(0, config_.dtb_load_addr);
        for (uint32_t r = 1; r <= 3; ++r) ctx->write_gpr(r, 0);
    }
    return true;
}

bool Simulator::load_dtb(const std::string& path, uint64_t load_addr) {
    return load_file("DTB", path, load_addr);
}

bool Simulator::load_initrd(const std::string& path, uint64_t load_addr) {
    return load_file("initrd", path, load_addr);
}

// ---------------------------------------------------------------------------
// Execution
// ---------------------------------------------------------------------------

SimResult Simulator::run(uint64_t max_cycles, uint64_t max_instructions) {
    if (!initialized_) {
        SimResult r;
        r.exit_code = -1;
        r.stop_reason = "Simulator not initialized";
        return r;
    }
    if (running_.exchange(true)) {
        std::cerr << "Simulator already running" << std::endl;
        return last_result_;
    }
    stop_requested_ = false;
    paused_ = false;

    auto start_time = std::chrono::steady_clock::now();
    SimResult result = execute(max_cycles, max_instructions);
    auto end_time = std::chrono::steady_clock::now();
    result.wall_time_ms = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count());

    last_result_ = result;
    running_ = false;
    return result;
}

void Simulator::request_stop() {
    stop_requested_.store(true, std::memory_order_relaxed);
}

void Simulator::pause() {
    paused_ = true;
}

void Simulator::resume() {
    paused_ = false;
}

SimResult Simulator::step(uint32_t core_id) {
    return step_instructions(1, core_id);
}

SimResult Simulator::step_cycles(uint64_t cycles, uint32_t core_id) {
    return run(cycles, 0);
}

SimResult Simulator::step_instructions(uint64_t instructions, uint32_t core_id) {
    return run(0, instructions);
}

uint64_t Simulator::next_deadline(uint64_t limit) const {
    uint64_t d = limit;
    if (kernel_) d = std::min(d, next_tick_cycle_);
    if (auto ev = event_queue_.peek_next_cycle()) {
        if (*ev > global_cycle_) d = std::min(d, *ev);
    }
    // Generic timer compare values, so timer IRQs are raised on the exact cycle
    for (size_t i = 0; i < aarch64_cores_.size(); ++i) {
        if (!core_enabled_[i]) continue;
        const auto* ctx = aarch64_cores_[i];
        const auto& r = ctx->get_regs();
        if ((r.cntp_ctl_el0 & 1) && !(r.cntp_ctl_el0 & 4)) {
            uint64_t c = ctx->cycle_for_counter(r.cntp_cval_el0);
            if (c > global_cycle_) d = std::min(d, c);
        }
        if ((r.cntv_ctl_el0 & 1) && !(r.cntv_ctl_el0 & 4)) {
            uint64_t c = ctx->cycle_for_counter(r.cntv_cval_el0 + r.cntvoff_el2);
            if (c > global_cycle_) d = std::min(d, c);
        }
    }
    return d > global_cycle_ ? d : global_cycle_ + 1;
}

SimResult Simulator::execute(uint64_t max_cycles, uint64_t max_instructions) {
    SimResult result;
    const uint64_t start_cycle = global_cycle_;
    const uint64_t start_instr = total_instructions_;
    const uint64_t cycle_limit = (max_cycles && max_cycles < UINT64_MAX - global_cycle_) ? global_cycle_ + max_cycles : UINT64_MAX;
    const uint64_t instr_limit = (max_instructions && max_instructions < UINT64_MAX - total_instructions_)
                                     ? total_instructions_ + max_instructions : UINT64_MAX;
    // Single core: long quanta (only deadlines interrupt them). Multi-core: short
    // quanta so cores observe each other's stores promptly (spinlocks, mailboxes).
    const uint64_t quantum = cores_.size() == 1 ? (1ULL << 16) : 1000;

    const auto wall_start = std::chrono::steady_clock::now();
    halted_ = false;
    halt_reason_.clear();
    uint64_t rounds = 0;

    for (;;) {
        if (stop_requested_.load(std::memory_order_relaxed)) { result.stop_reason = "Stop requested"; break; }
        if (halted_) { result.stop_reason = halt_reason_; result.exit_code = 1; break; }
        if (global_cycle_ >= cycle_limit) { result.stop_reason = "Max cycles reached"; break; }
        if (total_instructions_ >= instr_limit) { result.stop_reason = "Max instructions reached"; break; }
        if (paused_.load(std::memory_order_relaxed)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        const uint64_t round_end = next_deadline(std::min(cycle_limit, global_cycle_ + quantum));
        bool any_enabled = false;
        bool budget_exhausted = false;
        uint64_t reached = round_end;

        for (uint32_t i = 0; i < cores_.size(); ++i) {
            CPUContext* ctx = cores_[i].get();
            if (!core_enabled_[i]) {
                // A stopped core still observes the passage of time
                if (ctx->get_cycle_count() < round_end) ctx->add_cycles(round_end - ctx->get_cycle_count());
                continue;
            }
            any_enabled = true;
            check_interrupts(i);
            uint64_t budget = instr_limit - total_instructions_;
            total_instructions_ += run_core(i, round_end, budget);
            if (ctx->get_cycle_count() < round_end) {
                budget_exhausted = true;
                reached = std::min(reached, ctx->get_cycle_count());
            }
            if (halted_ || total_instructions_ >= instr_limit) break;
        }
        if (!any_enabled) { result.stop_reason = "All cores stopped"; break; }

        global_cycle_ = std::max(global_cycle_, budget_exhausted ? reached : round_end);

        process_events(global_cycle_);
        while (kernel_ && global_cycle_ >= next_tick_cycle_) {
            for (uint32_t i = 0; i < cores_.size(); ++i) kernel_->on_tick(i);
            next_tick_cycle_ += tick_interval_;
        }

        // Wall-clock work is kept off the per-round path
        if (config_.real_time || (config_.max_wall_time_ms && (++rounds & 15) == 0)) {
            auto now = std::chrono::steady_clock::now();
            auto wall_ns = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(now - wall_start).count());
            if (config_.max_wall_time_ms && wall_ns / 1000000 >= config_.max_wall_time_ms) {
                result.stop_reason = "Max wall time reached";
                break;
            }
            if (config_.real_time) {
                // Never run ahead of the real device: sleep off any lead over 1ms
                uint64_t elapsed = global_cycle_ - start_cycle;
                uint64_t sim_ns = (elapsed / config_.cpu_freq_hz) * 1000000000ULL +
                                  (elapsed % config_.cpu_freq_hz) * 1000000000ULL / config_.cpu_freq_hz;
                if (sim_ns > wall_ns + 1000000) {
                    std::this_thread::sleep_for(std::chrono::nanoseconds(sim_ns - wall_ns));
                }
            }
        }
    }

    result.cycles_executed = global_cycle_ - start_cycle;
    result.instructions_executed = total_instructions_ - start_instr;
    if (!timing_models_.empty() && timing_models_[0]) result.timing_stats = timing_models_[0]->get_statistics();
    if (kernel_) result.kernel_stats = kernel_->get_stats();
    tracer_.flush();
    return result;
}

uint64_t Simulator::run_core(uint32_t core_id, uint64_t round_end, uint64_t instr_budget) {
    arch::aarch64::CPUContextAArch64* const ctx = aarch64_cores_[core_id];
    auto& regs = ctx->get_regs();
    auto* const exec = executors_[core_id].get();
    auto* const timing = timing_models_[core_id].get();
    DecodeCacheEntry* const cache = decode_cache_[core_id].data();
    const bool cycle_accurate = config_.cycle_accurate;

    const uint8_t* const ram = phys_mem_ ? phys_mem_->ram_data() : nullptr;
    const uint64_t ram_base = phys_mem_ ? phys_mem_->get_ram_base() : 0;
    const uint64_t ram_size = phys_mem_ ? phys_mem_->get_ram_size() : 0;

    uint64_t executed = 0;
    while (ctx->get_cycle_count() < round_end && executed < instr_budget) {
        const uint64_t pc = regs.pc;

        // Fetch: direct host read for RAM, the memory system for anything else
        uint32_t bits;
        const uint64_t off = pc - ram_base;
        if (ram && off < ram_size && ram_size - off >= 4 && (pc & 3) == 0) [[likely]] {
            std::memcpy(&bits, ram + off, 4);
        } else {
            MemResult r = MemResult::FAULT_ALIGNMENT;
            if ((pc & 3) == 0) {
                MemAccessAttrs attrs;
                attrs.size = 4;
                r = memory_->read_virtual(ctx, pc, &bits, 4, attrs);
            }
            if (r != MemResult::OK) {
                handle_fault(core_id, pc, ExceptionClass::INSTR_ABORT, r);
                ctx->add_cycles(1);
                if (halted_) break;
                continue;
            }
        }

        // Decode (cached)
        DecodeCacheEntry& e = cache[(pc >> 2) & (DECODE_CACHE_SIZE - 1)];
        if (e.pc != pc || e.bits != bits) [[unlikely]] {
            auto decoded = exec->get_decoder().decode_instruction(bits);
            if (!decoded) {
                handle_fault(core_id, pc, ExceptionClass::INSTR_UNDEF, MemResult::OK);
                ctx->add_cycles(1);
                ++executed;
                if (halted_) break;
                continue;
            }
            e.instr = std::move(*decoded);
            e.pc = pc;
            e.bits = bits;
            uint32_t c = cycle_accurate ? timing->estimate_cycles(e.instr, ctx) : timing->functional_timing(e.instr);
            e.cycles = c ? c : 1;
        }

        // Execute
        const MemResult r = exec->execute(e.instr);
        if (r != MemResult::OK) [[unlikely]] {
            handle_fault(core_id, pc, ExceptionClass::DATA_ABORT, r);
            if (halted_) break;
        } else {
            if (!e.instr.timing.changes_pc && regs.pc == pc) regs.pc = pc + 4;
            fault_repeats_[core_id] = 0;
        }

        ctx->add_cycles(e.cycles);
        ctx->increment_instr_count();
        timing->record_instruction(e.cycles);
        ++executed;

        // WFI/WFE: the core sleeps until the next interrupt or event; skip the
        // idle cycles instead of spinning through them.
        if ((e.instr.instr_class == DecodedInstr::Class::WFI || e.instr.instr_class == DecodedInstr::Class::WFE) &&
            !ctx->has_pending_irq() && !ctx->has_pending_fiq()) [[unlikely]] {
            uint64_t now = ctx->get_cycle_count();
            if (now < round_end) ctx->add_cycles(round_end - now);
            break;
        }
    }
    return executed;
}

void Simulator::handle_fault(uint32_t core_id, uint64_t pc, ExceptionClass ec, MemResult result) {
    // The same PC faulting twice in a row means the exception vector itself is
    // not executable (no image loaded, or VBAR not set up): stop instead of spinning.
    if (fault_pc_[core_id] == pc && ++fault_repeats_[core_id] >= 2) {
        const char* what = ec == ExceptionClass::INSTR_UNDEF ? "undefined instruction"
                         : ec == ExceptionClass::INSTR_ABORT ? "instruction fetch fault"
                         : "data abort";
        halted_ = true;
        halt_reason_ = "Core " + std::to_string(core_id) + ": repeated " + what + " at PC " + hex(pc) +
                       " (no exception handler mapped)";
        return;
    }
    if (fault_pc_[core_id] != pc) {
        fault_pc_[core_id] = pc;
        fault_repeats_[core_id] = 1;
    }
    cores_[core_id]->take_exception(ec, static_cast<uint64_t>(result), pc);
}

void Simulator::process_events(uint64_t target_cycle) {
    event_queue_.process_events(cores_.empty() ? nullptr : cores_[0].get(), target_cycle);
}

void Simulator::handle_timer_interrupt(uint32_t core_id) {
    // ARM generic timer: level-triggered, asserted while ENABLE && counter >= CVAL && !IMASK
    auto* ctx = aarch64_cores_[core_id];
    auto& r = ctx->get_regs();

    bool p_met = (r.cntp_ctl_el0 & 1) && ctx->read_cntpct() >= r.cntp_cval_el0;
    r.cntp_ctl_el0 = p_met ? (r.cntp_ctl_el0 | 4) : (r.cntp_ctl_el0 & ~4ULL); // ISTATUS
    if (p_met && !(r.cntp_ctl_el0 & 2)) ctx->signal_irq(IRQ_CNTP); else ctx->clear_irq(IRQ_CNTP);

    bool v_met = (r.cntv_ctl_el0 & 1) && ctx->read_cntvct() >= r.cntv_cval_el0;
    r.cntv_ctl_el0 = v_met ? (r.cntv_ctl_el0 | 4) : (r.cntv_ctl_el0 & ~4ULL);
    if (v_met && !(r.cntv_ctl_el0 & 2)) ctx->signal_irq(IRQ_CNTV); else ctx->clear_irq(IRQ_CNTV);
}

void Simulator::check_interrupts(uint32_t core_id) {
    auto* ctx = aarch64_cores_[core_id];
    handle_timer_interrupt(core_id);

    if (ctx->has_pending_fiq() && !(ctx->read_pstate() & (1u << 6))) {
        ctx->take_exception(ExceptionClass::FIQ);
    } else if (ctx->has_pending_irq() && ctx->interrupts_enabled()) {
        ctx->take_exception(ExceptionClass::IRQ);
    }
}

void Simulator::perform_context_switch(uint32_t core_id) {
    if (kernel_) kernel_->reschedule(core_id);
}

void Simulator::collect_statistics() {
    // Statistics are accumulated incrementally by the timing models
}

// ---------------------------------------------------------------------------
// Statistics and debug
// ---------------------------------------------------------------------------

void Simulator::print_statistics() const {
    const auto& r = last_result_;
    std::cout << "\n=== Simulation Statistics ===" << std::endl;
    std::cout << "Stop reason: " << (r.stop_reason.empty() ? "-" : r.stop_reason) << std::endl;
    std::cout << "Total cycles: " << r.cycles_executed << std::endl;
    std::cout << "Total instructions: " << r.instructions_executed << std::endl;
    std::cout << "Wall time: " << r.wall_time_ms << " ms" << std::endl;

    if (r.cycles_executed > 0) {
        std::cout << "IPC: " << static_cast<double>(r.instructions_executed) / r.cycles_executed << std::endl;
    }
    double sim_ms = config_.cpu_freq_hz ? static_cast<double>(r.cycles_executed) * 1000.0 / config_.cpu_freq_hz : 0.0;
    std::cout << "Simulated time: " << sim_ms << " ms" << std::endl;
    if (r.wall_time_ms > 0) {
        std::cout << "Speed: " << static_cast<double>(r.instructions_executed) / (r.wall_time_ms * 1000.0)
                  << " MIPS, real-time factor " << sim_ms / r.wall_time_ms
                  << "x (1.0 = as fast as the real device)" << std::endl;
    }

    for (uint32_t i = 0; i < timing_models_.size(); ++i) {
        if (!timing_models_[i]) continue;
        const auto& stats = timing_models_[i]->get_statistics();
        std::cout << "\nCore " << i << ":" << std::endl;
        std::cout << "  Instructions: " << stats.total_instructions << std::endl;
        std::cout << "  Busy cycles: " << stats.total_cycles << std::endl;
        std::cout << "  IPC: " << stats.ipc << std::endl;
    }

    if (memory_) {
        uint64_t reads, writes, faults;
        double avg_latency;
        memory_->get_stats(reads, writes, faults, avg_latency);
        std::cout << "\nMemory (data accesses through the memory system):" << std::endl;
        std::cout << "  Reads: " << reads << "  Writes: " << writes << "  Faults: " << faults << std::endl;
    }

    if (kernel_) {
        const auto& k = kernel_->get_stats();
        std::cout << "\nKernel:" << std::endl;
        std::cout << "  Ticks: " << (tick_interval_ ? global_cycle_ / tick_interval_ : 0) << std::endl;
        std::cout << "  Task switches: " << k.task_switches << std::endl;
        std::cout << "  Interrupts: " << k.interrupts_handled << std::endl;
        std::cout << "  CPU utilization: " << k.cpu_utilization * 100 << "%" << std::endl;
    }

    if (tracer_.is_enabled()) {
        const auto& t = tracer_.get_stats();
        std::cout << "\nTracer:" << std::endl;
        std::cout << "  Events emitted: " << t.events_emitted << "  dropped: " << t.events_dropped
                  << "  bytes: " << t.bytes_written << std::endl;
    }
}

void Simulator::reset_statistics() {
    for (auto& tm : timing_models_) {
        if (tm) tm->reset_statistics();
    }
    if (kernel_) kernel_->reset_stats();
    tracer_.reset();
    last_result_ = SimResult{};
}

void Simulator::dump_state(uint32_t core_id) const {
    if (core_id >= cores_.size()) return;
    const auto* ctx = cores_[core_id].get();
    const auto* a64 = aarch64_cores_[core_id];

    std::cout << "\n=== Core " << core_id << " State ===" << std::endl;
    std::cout << "PC: " << hex(ctx->read_pc()) << "  SP: " << hex(ctx->read_sp())
              << "  LR: " << hex(ctx->read_lr()) << "  PSTATE: " << hex(ctx->read_pstate()) << std::endl;
    std::cout << "Privilege: " << static_cast<int>(ctx->get_privilege_level())
              << "  Cycles: " << ctx->get_cycle_count() << "  Instructions: " << ctx->get_instr_count() << std::endl;
    if (a64) {
        std::cout << "EL: " << static_cast<int>(a64->get_current_el()) << std::endl;
        const auto& regs = a64->get_regs();
        for (int i = 0; i < 8; ++i) std::cout << "X" << i << "=" << hex(regs.x[i]) << " ";
        std::cout << std::endl;
    }
}

void Simulator::dump_memory(uint64_t addr, size_t size) const {
    if (!phys_mem_ || !phys_mem_->in_ram(addr, 1)) {
        std::cout << "Memory not accessible at " << hex(addr) << std::endl;
        return;
    }
    size = std::min<size_t>(size, phys_mem_->get_ram_base() + phys_mem_->get_ram_size() - addr);
    const uint8_t* data = phys_mem_->get_host_pointer(addr);

    std::cout << "\n=== Memory at " << hex(addr) << " (size=" << size << ") ===" << std::endl;
    std::ios old(nullptr);
    old.copyfmt(std::cout);
    for (size_t i = 0; i < size; i += 16) {
        std::cout << std::hex << std::setfill('0') << std::setw(16) << addr + i << ": ";
        for (size_t j = 0; j < 16 && i + j < size; ++j) {
            std::cout << std::setw(2) << static_cast<int>(data[i + j]) << " ";
        }
        std::cout << "\n";
    }
    std::cout.copyfmt(old);
}

CPUContext* Simulator::get_core_context(uint32_t core_id) {
    return core_id < cores_.size() ? cores_[core_id].get() : nullptr;
}

const CPUContext* Simulator::get_core_context(uint32_t core_id) const {
    return core_id < cores_.size() ? cores_[core_id].get() : nullptr;
}

bool Simulator::start_core(uint32_t core_id) {
    if (core_id >= cores_.size()) return false;
    core_enabled_[core_id] = true;
    if (kernel_) kernel_->start_core(core_id, cores_[core_id].get());
    return true;
}

bool Simulator::stop_core(uint32_t core_id) {
    if (core_id >= cores_.size()) return false;
    core_enabled_[core_id] = false;
    if (kernel_) kernel_->stop_core(core_id);
    return true;
}

void Simulator::reset_core(uint32_t core_id) {
    if (core_id >= cores_.size() || !bsp_) return;
    bsp_->shut_down_core(core_id, cores_[core_id].get());
    bsp_->reset(memory_.get(), cores_[core_id].get());
    bsp_->bring_up_core(core_id, cores_[core_id].get());
    fault_pc_[core_id] = ~0ULL;
    fault_repeats_[core_id] = 0;
}

TimingModel* Simulator::get_timing_model(uint32_t core_id) {
    return core_id < timing_models_.size() ? timing_models_[core_id].get() : nullptr;
}

const TimingModel* Simulator::get_timing_model(uint32_t core_id) const {
    return core_id < timing_models_.size() ? timing_models_[core_id].get() : nullptr;
}

void Simulator::enable_gdb_stub(uint16_t port) {
    std::cerr << "Warning: GDB stub is not implemented; --gdb ignored" << std::endl;
}

void Simulator::disable_gdb_stub() {
}

bool Simulator::is_gdb_connected() const {
    return false;
}

bool Simulator::start_qemu_cosim(const std::vector<std::string>& qemu_args, uint16_t gdb_port) {
    std::cerr << "Warning: QEMU co-simulation is not implemented" << std::endl;
    return false;
}

void Simulator::stop_qemu_cosim() {
}

bool Simulator::sync_with_qemu() {
    return false;
}

} // namespace rtos_sim::core

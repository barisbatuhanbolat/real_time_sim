// Tests must check their assertions in every build type, including Release (NDEBUG)
#undef NDEBUG

#include "core/simulator.hpp"
#include "core/memory.hpp"
#include "core/cpu_state.hpp"
#include "core/timing_model.hpp"
#include "core/tracer.hpp"
#include "arch/aarch64/cpu_state.hpp"
#include "arch/aarch64/instruction_decoder.hpp"
#include "arch/aarch64/instruction_executor.hpp"
#include "arch/aarch64/registers.hpp"
#include "rtos/kernel.hpp"
#include "bsps/bsp_base.hpp"
#include "bsps/qemu/qemu_bsp.hpp"
#include "bsps/generic/bsp_base.hpp"
#include "core/event_queue.hpp"
#include "sim/config.hpp"
#include "sim/config_loader.hpp"
#include "sim/bsp_loader.hpp"

#include <iostream>
#include <memory>
#include <cassert>
#include <cstring>
#include <string>
#include <map>
#include <vector>

using namespace rtos_sim;

void test_arch_traits() {
    std::cout << "Testing architecture traits..." << std::endl;

    // AArch64 traits
    static_assert(arch::ArchTraits<arch::ArchId::AARCH64>::gpr_count == 31);
    static_assert(arch::ArchTraits<arch::ArchId::AARCH64>::instr_size == 4);
    static_assert(arch::ArchTraits<arch::ArchId::AARCH64>::endian == arch::Endianness::LITTLE);
    std::cout << "  AArch64: OK" << std::endl;

    // PPC32 traits
    static_assert(arch::ArchTraits<arch::ArchId::PPC32>::gpr_count == 32);
    static_assert(arch::ArchTraits<arch::ArchId::PPC32>::endian == arch::Endianness::BIG);
    std::cout << "  PPC32: OK" << std::endl;

    // PPC64 traits
    static_assert(arch::ArchTraits<arch::ArchId::PPC64>::gpr_count == 32);
    static_assert(arch::ArchTraits<arch::ArchId::PPC64>::endian == arch::Endianness::BIG);
    std::cout << "  PPC64: OK" << std::endl;

    // x86_64 traits
    static_assert(arch::ArchTraits<arch::ArchId::X86_64>::gpr_count == 16);
    static_assert(arch::ArchTraits<arch::ArchId::X86_64>::variable_length_instr == true);
    std::cout << "  x86_64: OK" << std::endl;

    // Capabilities
    auto aarch64_caps = arch::get_arch_capabilities<arch::ArchId::AARCH64>();
    assert((aarch64_caps & arch::ArchCapability::MMU) != arch::ArchCapability::NONE);
    assert((aarch64_caps & arch::ArchCapability::FPU) != arch::ArchCapability::NONE);
    assert((aarch64_caps & arch::ArchCapability::SIMD) != arch::ArchCapability::NONE);
    std::cout << "  Capabilities: OK" << std::endl;
}

void test_register_file() {
    std::cout << "Testing register file..." << std::endl;

    arch::aarch64::RegisterFile regs;
    regs.clear();

    // Test GPR access
    regs.x[0] = 0x123456789ABCDEF0;
    assert(regs.x[0] == 0x123456789ABCDEF0);

    // Test SP per EL
    regs.sp_el[1] = 0x80000000;
    regs.current_el = arch::aarch64::ExceptionLevel::EL1;
    assert(regs.get_sp() == 0x80000000);

    // Test PSTATE
    regs.pstate = 0;
    regs.pstate |= (1 << static_cast<uint8_t>(arch::aarch64::PSTATEBit::I)); // IRQ masked
    assert(regs.pstate & (1 << static_cast<uint8_t>(arch::aarch64::PSTATEBit::I)));

    std::cout << "  Register file: OK" << std::endl;
}

void test_memory() {
    std::cout << "Testing memory system..." << std::endl;

    core::PhysicalMemory mem(0x10000); // 64KB

    // Test read/write
    uint64_t write_val = 0xDEADBEEFCAFEBABE;
    uint64_t read_val = 0;

    core::MemAccessAttrs attrs;
    attrs.size = 8;
    attrs.is_write = false;

    auto result = mem.write_physical(0x1000, &write_val, 8, attrs);
    assert(result == core::MemResult::OK);

    attrs.is_write = false;
    result = mem.read_physical(0x1000, &read_val, 8, attrs);
    assert(result == core::MemResult::OK);
    assert(read_val == write_val);

    // Test region mapping
    core::MemRegion region;
    region.base_addr = 0x80000000;
    region.size = 0x10000000; // 256MB
    region.type = core::MemType::NORMAL_WB;
    region.attrs = core::MemAttr::READ | core::MemAttr::WRITE | core::MemAttr::EXEC;
    region.name = "TestRAM";

    assert(mem.map_region(region));
    auto* found = mem.find_region(0x80000000);
    assert(found != nullptr);
    assert(std::string(found->name) == "TestRAM");

    // Test statistics
    uint64_t reads, writes, faults;
    double avg_latency;
    mem.get_stats(reads, writes, faults, avg_latency);
    assert(writes >= 1);
    assert(reads >= 1);

    std::cout << "  Memory: OK" << std::endl;
}

void test_timing_model() {
    std::cout << "Testing timing model..." << std::endl;

    core::CacheTimingConfig cache_config;
    core::BranchPredictorConfig bp_config;
    std::vector<core::ExecUnitConfig> units = {
        {core::ExecUnitType::ALU_INT, 2, 1, 2, 1, true, {}},
        {core::ExecUnitType::LOAD_STORE, 1, 2, 1, 2, true, {}},
    };

    core::TimingModel model(cache_config, bp_config, units);

    // Test functional timing
    core::DecodedInstr instr;
    instr.timing.base_cycles = 1;
    instr.timing.accesses_memory = false;

    uint32_t cycles = model.functional_timing(instr);
    assert(cycles == 1);

    instr.timing.accesses_memory = true;
    cycles = model.functional_timing(instr);
    assert(cycles >= 1);

    // Test statistics
    auto stats = model.get_statistics();
    assert(stats.total_cycles == 0);

    std::cout << "  Timing model: OK" << std::endl;
}

void test_instruction_decoder() {
    std::cout << "Testing instruction decoder..." << std::endl;

    arch::aarch64::InstructionDecoderAArch64 decoder;

    // Test ADD immediate: ADD X0, X1, #0x123
    // Encoding: 10010001000000000000000000000000 (simplified)
    uint32_t add_imm = 0x91000420; // ADD X0, X1, #0x10
    uint8_t buffer[4];
    std::memcpy(buffer, &add_imm, sizeof(add_imm));

    auto decoded = decoder.decode(nullptr, 0x1000, buffer, 4);
    assert(decoded.has_value());
    assert(decoded->raw_bits == add_imm);
    assert(decoded->raw_size == 4);

    // Test instruction size
    size_t size = decoder.get_instr_size(buffer, 4);
    assert(size == 4);

    // Test classification
    auto cls = decoder.classify_instr(buffer, 4);
    assert(cls == core::DecodedInstr::Class::ARITH_ADD || cls == core::DecodedInstr::Class::UNKNOWN);

    std::cout << "  Instruction decoder: OK" << std::endl;
}

void test_rtos_kernel() {
    std::cout << "Testing RTOS kernel..." << std::endl;

    rtos::KernelConfig config;
    config.max_tasks = 10;
    config.tick_rate_hz = 1000;

    rtos::Kernel kernel(config);

    // Create a simple task
    auto task_entry = [](void* arg) {
        int* counter = static_cast<int*>(arg);
        (*counter)++;
    };

    int counter = 0;
    rtos::TaskId task_id = kernel.create_task("test_task", task_entry, &counter, rtos::PRIORITY_DEFAULT, 4096);
    assert(task_id != rtos::INVALID_TASK_ID);

    auto* tcb = kernel.get_task(task_id);
    assert(tcb != nullptr);
    assert(tcb->name == "test_task");
    assert(tcb->base_priority == rtos::PRIORITY_DEFAULT);
    assert(tcb->state == rtos::TaskState::DORMANT);

    // Start task
    assert(kernel.start_task(task_id));
    tcb = kernel.get_task(task_id);
    assert(tcb->state == rtos::TaskState::READY);

    // Test semaphore
    rtos::SemId sem = kernel.create_semaphore("test_sem", 0, 1, true);
    assert(sem != rtos::INVALID_SEM_ID);

    // Test mutex
    rtos::MutexId mutex = kernel.create_mutex("test_mutex", rtos::MutexType::PRIORITY_INHERIT);
    assert(mutex != rtos::INVALID_MUTEX_ID);

    // Test timer
    rtos::TimerId timer = kernel.create_timer("test_timer", rtos::TimerType::ONESHOT, 1000, 0, nullptr, nullptr);
    assert(timer != rtos::INVALID_TIMER_ID);

    std::cout << "  RTOS kernel: OK" << std::endl;
}

void test_bsp() {
    std::cout << "Testing BSP..." << std::endl;

    bsps::BoardConfig config;
    config.name = "test-board";
    config.cpu_type = "cortex-a72";
    config.cpu_count = 1;
    config.cpu_freq_hz = 1000000000;
    config.memory_base = 0x80000000;
    config.memory_size = 0x40000000;

    auto bsp = std::make_unique<bsps::GenericBSP>(config);
    assert(std::string(bsp->get_name()) == "generic");
    assert(bsp->get_type() == bsps::BSPType::GENERIC);
    assert(bsp->get_arch() == arch::ArchId::AARCH64);

    auto mem_map = bsp->get_memory_map();
    assert(mem_map.size() == 1);
    assert(mem_map[0].base_addr == config.memory_base);
    assert(mem_map[0].size == config.memory_size);

    std::cout << "  BSP: OK" << std::endl;
}

void test_config() {
    std::cout << "Testing configuration..." << std::endl;

    sim::Config config = sim::ConfigLoader::get_default_config(arch::ArchId::AARCH64);
    assert(config.arch == arch::ArchId::AARCH64);
    assert(config.cpu_model == "cortex-a72");
    assert(config.bsp_name == "qemu-virt");
    assert(config.num_cores == 1);

    // Test JSON serialization
    std::string json = sim::ConfigLoader::to_json(config);
    assert(json.find("aarch64") != std::string::npos);
    assert(json.find("cortex-a72") != std::string::npos);

    std::cout << "  Configuration: OK" << std::endl;
}

void test_simulator_integration() {
    std::cout << "Testing simulator integration..." << std::endl;

    sim::Config config = sim::ConfigLoader::get_default_config(arch::ArchId::AARCH64);
    config.max_cycles = 1000;
    config.max_instructions = 100;

    core::Simulator sim(config);

    // Load a generic BSP
    bsps::BoardConfig bsp_config;
    bsp_config.name = "test";
    bsp_config.cpu_type = "cortex-a72";
    bsp_config.cpu_count = 1;
    bsp_config.memory_base = 0x80000000;
    bsp_config.memory_size = 0x1000000; // 16MB for test

    auto bsp = std::make_unique<bsps::GenericBSP>(bsp_config);
    bool init_result = sim.initialize(std::move(bsp));
    assert(init_result);

    // Check core was created
    assert(sim.get_core_count() == 1);
    auto* ctx = sim.get_core_context(0);
    assert(ctx != nullptr);
    assert(ctx->get_arch_id() == arch::ArchId::AARCH64);

    // Check memory
    auto* mem = sim.get_memory();
    assert(mem != nullptr);

    // Check kernel
    auto* kernel = sim.get_kernel();
    assert(kernel != nullptr);

    // Run a few cycles
    auto result = sim.run(1000, 100);
    assert(result.instructions_executed <= 100);
    assert(result.cycles_executed > 0);
    assert(!result.stop_reason.empty());

    sim.shutdown();

    std::cout << "  Simulator integration: OK" << std::endl;
}

void test_memory_fast_path() {
    std::cout << "Testing memory fast path and faults..." << std::endl;

    core::PhysicalMemory mem(0x10000, 0x40000000); // 64KB at 1GB
    core::MemAccessAttrs attrs;
    uint32_t v = 0x12345678, r = 0;

    assert(mem.write_physical(0x40000000, &v, 4, attrs) == core::MemResult::OK);
    assert(mem.read_physical(0x40000000, &r, 4, attrs) == core::MemResult::OK && r == v);
    // Last bytes of RAM are reachable, one past the end is not
    assert(mem.write_physical(0x4000FFFC, &v, 4, attrs) == core::MemResult::OK);
    assert(mem.write_physical(0x4000FFFE, &v, 4, attrs) == core::MemResult::FAULT_ADDRESS);
    // Below the base: no wrap-around into RAM
    assert(mem.read_physical(0x3FFFFFFC, &r, 4, attrs) == core::MemResult::FAULT_ADDRESS);
    assert(mem.get_host_pointer(0x40000000) != nullptr);
    assert(mem.get_host_pointer(0) == nullptr);

    // Exclusive monitor: a plain store to the reserved address breaks the reservation
    uint64_t data = 0;
    bool ok = true;
    assert(mem.load_exclusive(nullptr, 0x40000100, &data, 8) == core::MemResult::OK);
    uint64_t other = 7;
    assert(mem.write_physical(0x40000100, &other, 8, attrs) == core::MemResult::OK);
    assert(mem.store_exclusive(nullptr, 0x40000100, &data, 8, &ok) == core::MemResult::OK);
    assert(!ok);
    assert(mem.load_exclusive(nullptr, 0x40000100, &data, 8) == core::MemResult::OK);
    assert(mem.store_exclusive(nullptr, 0x40000100, &data, 8, &ok) == core::MemResult::OK);
    assert(ok);

    std::cout << "  Memory fast path: OK" << std::endl;
}

void test_event_queue() {
    std::cout << "Testing event queue..." << std::endl;

    core::EventQueue q;
    int fired = 0;
    core::Event e;
    e.callback = [&](core::CPUContext*, const core::Event&) {
        ++fired;
        // Scheduling from inside a callback must not deadlock
        core::Event again;
        again.callback = [&](core::CPUContext*, const core::Event&) { fired += 10; };
        q.schedule_after(5, again);
    };
    q.schedule_after(100, e);
    assert(q.peek_next_cycle().value() == 100); // absolute cycle, not doubled
    assert(!q.has_due_events(99));
    assert(q.process_events(nullptr, 99) == 0);
    assert(q.process_events(nullptr, 100) == 1 && fired == 1);
    assert(q.process_events(nullptr, 105) == 1 && fired == 11);
    assert(q.pending_count() == 0);

    core::Event p;
    p.type = core::EventType::TIMER_PERIODIC;
    q.schedule_periodic(10, 10, p);
    assert(q.process_events(nullptr, 145) == 4); // first at 105+10, then 125, 135, 145
    assert(q.cancel_type_events(core::EventType::TIMER_PERIODIC) == 1);
    assert(!q.peek_next_cycle().has_value());

    std::cout << "  Event queue: OK" << std::endl;
}

void test_kernel_ipc() {
    std::cout << "Testing RTOS kernel IPC..." << std::endl;

    rtos::KernelConfig config;
    rtos::Kernel kernel(config);

    rtos::TaskId a = kernel.create_task("a", nullptr, nullptr, 10, 1024);
    rtos::TaskId b = kernel.create_task("b", nullptr, nullptr, 20, 1024);
    assert(kernel.get_task(a)->name == "a"); // ids index their own objects
    assert(kernel.get_task(b)->name == "b");
    assert(kernel.get_task(0) == nullptr);

    rtos::SemId s = kernel.create_semaphore("s", 1, 2);
    assert(kernel.sem_wait(s, 0));
    assert(!kernel.sem_wait(s, 0)); // empty, no timeout
    assert(kernel.sem_post(s) && kernel.sem_get_count(s) == 1);

    rtos::QueueId q = kernel.create_queue("q", 2, 16);
    const char msg[] = "hello";
    char buf[16] = {};
    size_t got = 0;
    assert(kernel.queue_send(q, msg, sizeof(msg), 0, 0));
    assert(kernel.queue_send(q, msg, sizeof(msg), 0, 0));
    assert(!kernel.queue_send(q, msg, sizeof(msg), 0, 0)); // full: refused, not overwritten
    assert(kernel.queue_receive(q, buf, sizeof(buf), &got, 0));
    assert(got == sizeof(msg) && std::strcmp(buf, "hello") == 0);

    rtos::MemPoolId pool = kernel.create_memory_pool("p", 32, 2);
    void* b1 = kernel.mempool_alloc(pool, 0);
    void* b2 = kernel.mempool_alloc(pool, 0);
    assert(b1 && b2 && b1 != b2);
    assert(kernel.mempool_alloc(pool, 0) == nullptr);
    assert(kernel.mempool_free(pool, b1));
    assert(!kernel.mempool_free(pool, b1)); // double free detected
    assert(kernel.mempool_get_free_count(pool) == 1);

    std::cout << "  RTOS kernel IPC: OK" << std::endl;
}

void test_config_json() {
    std::cout << "Testing JSON configuration loading..." << std::endl;

    const std::string json = R"({
        "arch": "aarch64",
        "bsp": "qemu-virt",
        "cores": 2,
        "freq": 1.2e9,
        "memory": "512M",
        "kernel_load_addr": "0x40200000",
        "max_cycles": "1M",
        "max_instructions": 100000,
        "trace_format": "csv",
        "breakpoints": [4096, "0x2000"],
        "kernel_config": { "tick_rate_hz": 100, "enable_time_slice": false },
        "bsp_config": { "uart": "pl011" }
    })";
    sim::Config config;
    assert(sim::ConfigLoader::load_from_json(json, config));
    assert(config.num_cores == 2);
    assert(config.cpu_freq_hz == 1200000000ULL);
    assert(config.memory_size == 512ULL << 20);
    assert(config.memory_base == 0x40000000ULL);       // from the qemu-virt defaults
    assert(config.kernel_load_addr == 0x40200000ULL);  // user override wins
    assert(config.max_cycles == 1000000 && config.max_instructions == 100000);
    assert(config.trace_format == core::TraceFormat::CSV);
    assert(config.breakpoints.size() == 2 && config.breakpoints[1] == 0x2000);
    assert(config.kernel_config.tick_rate_hz == 100);
    assert(!config.kernel_config.enable_time_slice);
    assert(config.bsp_config.at("uart") == "pl011");

    // Round trip through to_json
    sim::Config again;
    assert(sim::ConfigLoader::load_from_json(sim::ConfigLoader::to_json(config), again));
    assert(again.num_cores == 2 && again.kernel_config.tick_rate_hz == 100);

    sim::Config bad;
    assert(!sim::ConfigLoader::load_from_json(R"({"cores": "many"})", bad));
    assert(!sim::ConfigLoader::load_from_json(R"({"cores": 1,})", bad));

    std::cout << "  JSON configuration: OK" << std::endl;
}

void test_bsp_registry() {
    std::cout << "Testing BSP registry..." << std::endl;

    std::map<std::string, std::string> cfg = {{"cpu_count", "1"}, {"memory_size", "0x4000000"}};
    struct Expect { const char* name; arch::ArchId arch; };
    const Expect expected[] = {
        {"qemu-virt", arch::ArchId::AARCH64},  {"qemu-raspi3", arch::ArchId::AARCH64},
        {"qemu-ppc", arch::ArchId::PPC32},     {"qemu-ppc64", arch::ArchId::PPC64},
        {"qemu-x86", arch::ArchId::X86_64},    {"generic-ppc32", arch::ArchId::PPC32},
        {"generic-ppc64", arch::ArchId::PPC64}, {"generic-x86_64", arch::ArchId::X86_64},
    };
    for (const auto& e : expected) {
        auto bsp = sim::BSPLoader::load_bsp(e.name, cfg);
        assert(bsp != nullptr);
        assert(bsp->get_arch() == e.arch);
        assert(bsp->validate_config());
    }
    auto virt = sim::BSPLoader::load_bsp("qemu-virt", cfg);
    assert(virt->get_config().memory_base == 0x40000000ULL);
    std::vector<uint8_t> dtb;
    assert(virt->generate_dtb(dtb) && dtb.size() > 40 && dtb[0] == 0xD0 && dtb[3] == 0xED);

    std::cout << "  BSP registry: OK" << std::endl;
}

void test_simulator_run_limits() {
    std::cout << "Testing simulator run limits..." << std::endl;

    sim::Config config = sim::ConfigLoader::get_default_config(arch::ArchId::AARCH64);
    config.memory_size = 0x1000000;
    config.bsp_config["memory_size"] = "0x1000000";
    core::Simulator sim(config);
    assert(sim.initialize(sim::BSPLoader::load_bsp("qemu-virt", config.bsp_config)));

    // Fill RAM at the entry point with NOPs so the core executes straight-line code
    const uint32_t nop = 0xD503201F;
    std::vector<uint32_t> code(4096, nop);
    core::MemAccessAttrs attrs;
    uint64_t entry = sim.get_core_context(0)->read_pc();
    assert(sim.get_memory()->write_physical(entry, code.data(), code.size() * 4, attrs) == core::MemResult::OK);

    auto r = sim.run(0, 1000); // instruction limit only
    assert(r.instructions_executed == 1000);
    assert(r.stop_reason == "Max instructions reached");
    assert(sim.get_core_context(0)->read_pc() == entry + 1000 * 4);

    r = sim.run(5000, 0); // cycle limit only
    assert(r.cycles_executed >= 5000 && r.stop_reason == "Max cycles reached");

    std::cout << "  Simulator run limits: OK" << std::endl;
}

int main() {
    std::cout << "=== RTOS Simulator Unit Tests ===\n" << std::endl;

    try {
        test_arch_traits();
        test_register_file();
        test_memory();
        test_timing_model();
        test_instruction_decoder();
        test_rtos_kernel();
        test_bsp();
        test_config();
        test_simulator_integration();
        test_memory_fast_path();
        test_event_queue();
        test_kernel_ipc();
        test_config_json();
        test_bsp_registry();
        test_simulator_run_limits();

        std::cout << "\n=== All tests passed! ===" << std::endl;
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "\nTest failed with exception: " << e.what() << std::endl;
        return 1;
    } catch (...) {
        std::cerr << "\nTest failed with unknown exception" << std::endl;
        return 1;
    }
}
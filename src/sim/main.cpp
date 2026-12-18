#include "sim/cli.hpp"
#include "sim/config_loader.hpp"
#include "sim/bsp_loader.hpp"
#include "core/simulator.hpp"
#include "bsps/bsp_base.hpp"
#include "arch/x86_64/x86_runner.hpp"
#include "arch/aarch64/a64_runner.hpp"
#include "arch/ppc64/p64_runner.hpp"

#include <atomic>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>

namespace {

// Signal handlers may only touch lock-free atomics
std::atomic<rtos_sim::core::Simulator*> g_simulator{nullptr};

extern "C" void signal_handler(int) {
    if (auto* sim = g_simulator.load()) sim->request_stop();
}

std::string to_hex(uint64_t v) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "0x%llx", static_cast<unsigned long long>(v));
    return buf;
}

// Board parameters the BSP needs, unless the config's bsp_config already sets them
void fill_board_config(rtos_sim::sim::Config& config) {
    auto set_default = [&config](const char* key, const std::string& value) {
        if (!config.bsp_config.count(key)) config.bsp_config[key] = value;
    };
    set_default("cpu_count", std::to_string(config.num_cores));
    set_default("cpu_freq", std::to_string(config.cpu_freq_hz));
    set_default("memory_size", std::to_string(config.memory_size));
    set_default("memory_base", to_hex(config.memory_base));
    set_default("cpu_type", config.cpu_model);
    if (!config.kernel_cmdline.empty()) set_default("kernel_cmdline", config.kernel_cmdline);
}

int run(int argc, char* argv[]) {
    using namespace rtos_sim;

    sim::CLI cli(argc, argv);
    if (!cli.parse()) return cli.get_exit_code();

    sim::Config config;
    if (!sim::ConfigLoader::load(cli.get_config_file(), config)) {
        std::cerr << "Failed to load configuration: " << cli.get_config_file() << std::endl;
        return 1;
    }
    cli.apply_overrides(config);
    if (cli.get_exit_code() != 0) return cli.get_exit_code();
    if (!config.validate()) return 1;

    // x86-64 boards run on the PC platform model (GzIS qemu_x86 / desktopintel images)
    if (config.arch == arch::ArchId::X86_64) return x86::run_system(config);
    // AArch64 images (GzIS qemu_arm .pack or ELF64) run on the virt board model
    if (config.arch == arch::ArchId::AARCH64 && !config.kernel_image.empty()) return a64::run_system(config);
    // PowerPC64 images (GzIS t2080rdb .pack or ELF64) run on the T2080 model
    if (config.arch == arch::ArchId::PPC64 && !config.kernel_image.empty()) return p64::run_system(config);

    fill_board_config(config);
    auto bsp = sim::BSPLoader::load_bsp(config.bsp_name, config.bsp_config);
    if (!bsp) {
        std::cerr << "Unknown BSP '" << config.bsp_name << "'. Available:";
        for (const auto& name : sim::BSPLoader::list_bsps()) std::cerr << " " << name;
        std::cerr << std::endl;
        return 1;
    }

    auto simulator = std::make_unique<core::Simulator>(config);
    g_simulator = simulator.get();
    struct ClearGlobal { ~ClearGlobal() { g_simulator = nullptr; } } clear_global;

    if (!simulator->initialize(std::move(bsp))) {
        std::cerr << "Failed to initialize simulator" << std::endl;
        return 1;
    }

    // Boot images
    if (!config.kernel_image.empty()) {
        if (!simulator->load_kernel(config.kernel_image, config.kernel_load_addr)) return 1;
    } else {
        std::cerr << "Warning: no kernel image configured; the cores will execute empty RAM "
                     "(set \"kernel\" in the config or pass --kernel=<image>)" << std::endl;
    }
    if (!config.dtb_file.empty()) {
        if (!simulator->load_dtb(config.dtb_file, config.dtb_load_addr)) return 1;
    } else if (simulator->get_bsp()->load_dtb_at(config.dtb_load_addr)) {
        std::cout << "Generated device tree placed at " << to_hex(config.dtb_load_addr) << std::endl;
    }
    if (!config.initrd_file.empty()) {
        if (!simulator->load_initrd(config.initrd_file, config.initrd_load_addr)) return 1;
    }

    if (config.gdb_server) simulator->enable_gdb_stub(config.gdb_port);
    if (config.qemu_cosim) simulator->start_qemu_cosim(config.qemu_args, config.qemu_gdb_port);

    std::cout << "Starting simulation (" << config.arch_name << ", " << config.bsp_name << ", "
              << config.num_cores << " core(s), " << config.cpu_freq_hz << " Hz, "
              << (config.cycle_accurate ? "cycle-approximate" : "functional") << " timing";
    if (config.max_cycles) std::cout << ", max " << config.max_cycles << " cycles";
    if (config.max_instructions) std::cout << ", max " << config.max_instructions << " instructions";
    std::cout << ")" << std::endl;

    core::SimResult result = simulator->run(config.max_cycles, config.max_instructions);

    std::cout << "\nSimulation finished: " << result.stop_reason << std::endl;
    if (config.print_stats) {
        simulator->print_statistics();
    } else {
        std::cout << "Cycles: " << result.cycles_executed << "  Instructions: " << result.instructions_executed
                  << "  Wall time: " << result.wall_time_ms << " ms" << std::endl;
    }
    return result.exit_code;
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
#ifdef SIGBREAK
    std::signal(SIGBREAK, signal_handler);
#endif

    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "Unknown error occurred" << std::endl;
    }
    return 1;
}

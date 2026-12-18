#include "sim/cli.hpp"
#include "sim/config.hpp"
#include "sim/config_loader.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>

namespace rtos_sim::sim {

CLI::CLI(int argc, char* argv[]) : argc_(argc), argv_(argv) {}

bool CLI::parse() {
    if (argc_ < 2) {
        print_usage(argv_[0]);
        exit_code_ = 1;
        return false;
    }

    // First argument is config file or command
    std::string first_arg = argv_[1];

    if (first_arg == "--help" || first_arg == "-h") {
        print_usage(argv_[0]);
        exit_code_ = 0;
        return false;
    }

    if (first_arg == "--version" || first_arg == "-v") {
        print_version();
        exit_code_ = 0;
        return false;
    }

    // Assume first arg is config file
    config_file_ = first_arg;

    // Parse remaining arguments as overrides
    for (int i = 2; i < argc_; ++i) {
        std::string arg = argv_[i];
        if (arg.rfind("--", 0) == 0) {
            // Option with value
            size_t eq_pos = arg.find('=');
            if (eq_pos != std::string::npos) {
                std::string opt = arg.substr(2, eq_pos - 2);
                std::string val = arg.substr(eq_pos + 1);
                overrides_[opt] = val;
            } else if (i + 1 < argc_) {
                std::string opt = arg.substr(2);
                std::string val = argv_[++i];
                overrides_[opt] = val;
            }
        } else {
            // Positional argument (treated as config file if not set)
            if (config_file_.empty()) {
                config_file_ = arg;
            }
        }
    }

    return true;
}

void CLI::apply_overrides(Config& config) const {
    // A different board or architecture changes the memory layout, so apply
    // those first and re-derive the board defaults before the other keys.
    bool board_changed = false;
    for (const auto& [key, value] : overrides_) {
        if (key == "arch" || key == "bsp") {
            if (!ConfigLoader::apply_setting(key, value, config)) exit_code_ = 1;
            board_changed = true;
        }
    }
    if (board_changed) {
        if (!overrides_.count("arch")) {
            arch::ArchId a = ConfigLoader::arch_for_bsp(config.bsp_name);
            if (a != arch::ArchId::INVALID) {
                config.arch = a;
                config.arch_name = ConfigLoader::arch_to_string(a);
            }
        }
        ConfigLoader::apply_bsp_defaults(config);
    }

    for (const auto& [key, value] : overrides_) {
        if (key == "arch" || key == "bsp") continue;
        // Accepts every config-file key, including kernel_config.<name> and bsp_config.<name>
        if (!ConfigLoader::apply_setting(key, value, config)) exit_code_ = 1;
    }
}

void CLI::print_usage(const char* program_name) {
    std::cout << "RTOS Simulator - Cycle-accurate multi-architecture RTOS simulation\n\n";
    std::cout << "Usage: " << program_name << " <config.json> [options]\n\n";
    std::cout << "Options:\n";
    std::cout << "  --arch=<aarch64|ppc32|ppc64|x86_64>   Target architecture\n";
    std::cout << "  --cpu_model=<model>                    CPU model (cortex-a72, neoverse-n1, etc.)\n";
    std::cout << "  --bsp=<name>                           Board support package\n";
    std::cout << "  --cores=<n>                            Number of cores\n";
    std::cout << "  --freq=<hz>                            CPU frequency in Hz\n";
    std::cout << "  --memory=<bytes>                       Memory size\n";
    std::cout << "  --kernel=<path>                        Kernel image\n";
    std::cout << "  --dtb=<path>                           Device tree blob\n";
    std::cout << "  --initrd=<path>                        Initrd image\n";
    std::cout << "  --max_cycles=<n>                       Maximum cycles to simulate\n";
    std::cout << "  --max_instructions=<n>                 Maximum instructions to simulate\n";
    std::cout << "  --trace=<true|false>                   Enable tracing\n";
    std::cout << "  --trace_format=<text|csv|json|binary>  Trace output format\n";
    std::cout << "  --trace_output=<path>                  Trace output file\n";
    std::cout << "  --gdb=<true|false>                     Enable GDB server\n";
    std::cout << "  --gdb_port=<port>                      GDB server port\n";
    std::cout << "  --verbose=<level>                      Verbosity level\n";
    std::cout << "  --cycle_accurate=<true|false>          Cycle-accurate mode\n";
    std::cout << "  --qemu_cosim=<true|false>              QEMU co-simulation\n";
    std::cout << "  --real_time=<true|false>               Throttle to the real device's speed\n";
    std::cout << "  --kernel_config.<key>=<value>          RTOS kernel option (e.g. tick_rate_hz)\n";
    std::cout << "  --bsp_config.<key>=<value>             BSP-specific option\n";
    std::cout << "  --help, -h                             Show this help\n";
    std::cout << "\nAny config-file key is accepted as --key=value. Numbers may be decimal or 0x-hex;\n";
    std::cout << "K/M/G suffixes are powers of 1000, except for memory sizes (powers of 1024).\n";
    std::cout << "Boards: qemu-virt, imx95verdin, qemu-raspi3 (aarch64), qemu-ppc, qemu-ppc64,\n";
    std::cout << "        qemu-x86, desktopintel, xeonhpm3u (x86_64), t2080rdb (ppc64),\n";
    std::cout << "        generic-aarch64, generic-ppc32, generic-ppc64, generic-x86_64\n";
    std::cout << "  --version, -v                          Show version\n";
}

void CLI::print_version() {
    std::cout << "RTOS Simulator v1.0.0\n";
    std::cout << "Cycle-accurate multi-architecture RTOS simulation framework\n";
    std::cout << "Supports: AArch64, PowerPC32, PowerPC64, x86_64\n";
}

} // namespace rtos_sim::sim
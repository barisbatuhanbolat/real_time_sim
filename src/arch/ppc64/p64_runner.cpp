// Maps the generic simulator configuration onto the T2080 board model and runs it.

#include "arch/ppc64/p64_runner.hpp"
#include "arch/ppc64/p64_machine.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <csignal>
#include <cstdio>
#include <exception>
#include <string>

namespace rtos_sim::p64 {

namespace {

std::atomic<Machine*> g_machine{nullptr};

extern "C" void p64_signal_handler(int) {
    if (Machine* m = g_machine.load()) m->request_stop();
}

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return s;
}

const std::string* find(const sim::Config& c, const char* key) {
    auto it = c.bsp_config.find(key);
    return it == c.bsp_config.end() ? nullptr : &it->second;
}

uint64_t to_u64(const std::string& s) { return std::stoull(s, nullptr, 0); }

bool to_bool(const std::string& s) {
    const std::string v = lower(s);
    return v == "1" || v == "true" || v == "yes" || v == "on";
}

// "\n", "\r", "\t" and "\\" escapes in strings given on the command line
std::string unescape(const std::string& s) {
    std::string out;
    for (size_t k = 0; k < s.size(); ++k) {
        if (s[k] == '\\' && k + 1 < s.size()) {
            const char n = s[++k];
            if (n == 'n') out.push_back('\n');
            else if (n == 'r') out.push_back('\r');
            else if (n == 't') out.push_back('\t');
            else out.push_back(n);
        } else {
            out.push_back(s[k]);
        }
    }
    return out;
}

} // namespace

int run_system(const sim::Config& config) {
    BoardConfig bc;
    bc.num_cores = config.num_cores;
    bc.ram_size = config.memory_size;
    bc.cpu_hz = config.cpu_freq_hz;
    bc.real_time = config.real_time;
    bc.verbose = config.verbose;
    // network: one backend behind an FMan MAC (default MAC3, the first RGMII port: /dev/fm0dpaa3)
    std::string net_spec = "user", net_pcap;
    unsigned net_port = 3;
    if (const auto* v = find(config, "net")) net_spec = *v;
    if (const auto* v = find(config, "net_pcap")) net_pcap = *v;
    if (find(config, "mac") || find(config, "nic"))
        std::fprintf(stderr, "p64: bsp_config.mac / nic are ignored on the t2080rdb board: the FMan driver sets its own address\n");
    try {
        if (const auto* v = find(config, "net_port")) net_port = static_cast<unsigned>(to_u64(*v));
        if (const auto* v = find(config, "trace_net")) bc.trace_net = to_bool(*v);
        if (const auto* v = find(config, "quantum")) bc.quantum = to_u64(*v);
        if (const auto* v = find(config, "timebase_hz")) bc.tb_hz = to_u64(*v);
        if (const auto* v = find(config, "spin_yield")) bc.spin_yield = to_bool(*v);
        if (const auto* v = find(config, "stdin")) bc.serial_stdin = to_bool(*v);
        if (const auto* v = find(config, "trace_unknown_io")) bc.trace_unknown_io = to_bool(*v);
        if (const auto* v = find(config, "trace")) bc.trace = to_bool(*v);
    } catch (const std::exception&) {
        std::fprintf(stderr, "p64: invalid numeric bsp_config value\n");
        return 1;
    }
    if (const auto* v = find(config, "serial_log")) bc.serial_log = *v;
    if (const auto* v = find(config, "nand_image")) bc.nand_image = *v;
    if (const auto* v = find(config, "serial_input")) bc.serial_input = unescape(*v);
    if (const auto* v = find(config, "serial_wait_for")) bc.serial_wait_for = unescape(*v);

    if (config.kernel_image.empty()) {
        std::fprintf(stderr, "p64: no image given (pass --kernel=<file.pack|file.elf>)\n");
        return 1;
    }

    Machine machine(bc);
    std::string error;
    if (!machine.load_image(config.kernel_image, error)) {
        std::fprintf(stderr, "p64: %s\n", error.c_str());
        return 1;
    }
    if (!machine.load_nand(error)) {
        std::fprintf(stderr, "p64: %s\n", error.c_str());
        return 1;
    }
    if (lower(net_spec) != "none" && !machine.attach_network(net_spec, net_port, net_pcap, error)) {
        std::fprintf(stderr, "p64: network: %s\n", error.c_str());
        return 1;
    }
    machine.boot();

    const BoardConfig& used = machine.config();
    std::fprintf(stderr, "[p64] %s board, %u x %s, %llu MiB RAM, %.2f GHz, timebase %.3f MHz, %s; image %s (entry 0x%llx)\n",
                 machine.board_name(), used.num_cores, machine.cpu_name(), static_cast<unsigned long long>(used.ram_size >> 20),
                 static_cast<double>(used.cpu_hz) / 1e9, static_cast<double>(used.tb_hz) / 1e6,
                 used.real_time ? "real-time" : "as fast as possible", config.kernel_image.c_str(),
                 static_cast<unsigned long long>(machine.entry_point()));

    g_machine = &machine;
    auto old_int = std::signal(SIGINT, p64_signal_handler);
    auto old_term = std::signal(SIGTERM, p64_signal_handler);
    const RunResult r = machine.run(config.max_cycles, config.max_instructions, config.max_wall_time_ms);
    std::signal(SIGINT, old_int);
    std::signal(SIGTERM, old_term);
    g_machine = nullptr;
    if (!machine.save_nand(error)) std::fprintf(stderr, "p64: NAND image: %s\n", error.c_str());

    const double sim_s = static_cast<double>(machine.cycles_to_ns(r.cycles)) / 1e9;
    std::fprintf(stderr, "\n[p64] stopped: %s\n", r.stop_reason.c_str());
    std::fprintf(stderr, "[p64] %.3f s simulated in %.3f s wall, %llu instructions (%.1f MIPS)\n", sim_s, r.wall_ms / 1000.0,
                 static_cast<unsigned long long>(r.instructions),
                 r.wall_ms > 0 ? static_cast<double>(r.instructions) / (r.wall_ms * 1000.0) : 0.0);
    if (config.print_stats) machine.print_statistics(stderr);
    return r.exit_code;
}

} // namespace rtos_sim::p64

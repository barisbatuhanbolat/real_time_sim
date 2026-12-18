// Maps the generic simulator configuration onto the x86 PC model and runs it.

#include "arch/x86_64/x86_runner.hpp"
#include "arch/x86_64/x86_machine.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <csignal>
#include <cstdio>
#include <exception>
#include <string>

namespace rtos_sim::x86 {

namespace {

std::atomic<Machine*> g_machine{nullptr};

extern "C" void x86_signal_handler(int) {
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

bool is_desktop_board(const std::string& bsp_name) {
    const std::string b = lower(bsp_name);
    return b.find("desktop") != std::string::npos || b.find("xeon") != std::string::npos ||
           b == "generic-x86_64" || b == "intel";
}

int run_system(const sim::Config& config) {
    BoardConfig bc;
    bc.profile = is_desktop_board(config.bsp_name) ? "desktop" : "qemu";
    if (const auto* v = find(config, "profile")) bc.profile = lower(*v);
    if (bc.profile != "qemu" && bc.profile != "desktop") {
        std::fprintf(stderr, "x86: unknown board profile '%s' (use qemu or desktop)\n", bc.profile.c_str());
        return 1;
    }
    const bool desktop = bc.profile == "desktop";
    bc.num_cores = config.num_cores;
    bc.ram_size = config.memory_size;
    bc.tsc_hz = config.cpu_freq_hz;
    if (desktop) {
        // MSR_PLATFORM_INFO reports the TSC as a multiple of the 100 MHz bus clock
        bc.tsc_hz = std::max<uint64_t>(100000000ull, (bc.tsc_hz + 50000000ull) / 100000000ull * 100000000ull);
    }
    bc.lapic_timer_hz = desktop ? 100000000ull : 1000000000ull;
    bc.hpet = desktop;
    bc.cdrom = !desktop;
    bc.real_time = config.real_time;
    bc.verbose = config.verbose;
    bool disk_readonly = false;
    int disk_port = 0;
    std::string net_spec = "user", mac, net_pcap;
    if (const auto* v = find(config, "nic")) bc.nic = lower(*v);
    if (const auto* v = find(config, "net")) net_spec = *v;
    if (const auto* v = find(config, "mac")) mac = *v;
    if (const auto* v = find(config, "net_pcap")) net_pcap = *v;
    if (net_spec == "none") bc.nic = "none";   // like QEMU -net none: no controller at all
    if (bc.nic != "auto" && bc.nic != "e1000" && bc.nic != "igb" && bc.nic != "none") {
        std::fprintf(stderr, "x86: unknown network controller '%s' (use auto, e1000, igb or none)\n", bc.nic.c_str());
        return 1;
    }
    try {
        if (const auto* v = find(config, "cdrom")) bc.cdrom = to_bool(*v);
        if (const auto* v = find(config, "disk_readonly")) disk_readonly = to_bool(*v);
        if (const auto* v = find(config, "disk_port")) disk_port = static_cast<int>(to_u64(*v));
        if (const auto* v = find(config, "lapic_hz")) bc.lapic_timer_hz = to_u64(*v);
        if (const auto* v = find(config, "quantum")) bc.quantum = to_u64(*v);
        if (const auto* v = find(config, "hpet")) bc.hpet = to_bool(*v);
        if (const auto* v = find(config, "spin_yield")) bc.spin_yield = to_bool(*v);
        if (const auto* v = find(config, "stdin")) bc.serial_stdin = to_bool(*v);
        if (const auto* v = find(config, "trace_unknown_io")) bc.trace_unknown_io = to_bool(*v);
    } catch (const std::exception&) {
        std::fprintf(stderr, "x86: invalid numeric bsp_config value\n");
        return 1;
    }
    if (const auto* v = find(config, "serial_log")) bc.serial_log = *v;
    if (const auto* v = find(config, "serial_input")) bc.serial_input = unescape(*v);
    if (const auto* v = find(config, "serial_wait_for")) bc.serial_wait_for = unescape(*v);

    if (config.kernel_image.empty()) {
        std::fprintf(stderr, "x86: no image given (pass --kernel=<file.pack|file.elf>)\n");
        return 1;
    }

    Machine machine(bc);
    std::string error;
    if (!machine.load_image(config.kernel_image, error)) {
        std::fprintf(stderr, "x86: %s\n", error.c_str());
        return 1;
    }
    if (const auto* v = find(config, "disk"); v && !v->empty()) {
        if (!machine.attach_disk(disk_port, *v, disk_readonly, error)) {
            std::fprintf(stderr, "x86: %s\n", error.c_str());
            return 1;
        }
    }
    if (bc.nic != "none") {
        if (!machine.attach_network(net_spec, mac, net_pcap, error)) {
            std::fprintf(stderr, "x86: network: %s\n", error.c_str());
            return 1;
        }
    }
    machine.uefi_handoff(machine.entry_point(), 0, 0);

    std::fprintf(stderr, "[x86] %s board, %u cores, %llu MiB RAM, TSC %.2f GHz, %s; image %s (entry 0x%llx)\n",
                 bc.profile.c_str(), bc.num_cores, static_cast<unsigned long long>(bc.ram_size >> 20),
                 static_cast<double>(bc.tsc_hz) / 1e9, bc.real_time ? "real-time" : "as fast as possible",
                 config.kernel_image.c_str(), static_cast<unsigned long long>(machine.entry_point()));

    g_machine = &machine;
    auto old_int = std::signal(SIGINT, x86_signal_handler);
    auto old_term = std::signal(SIGTERM, x86_signal_handler);
    const RunResult r = machine.run(config.max_cycles, config.max_instructions, config.max_wall_time_ms);
    std::signal(SIGINT, old_int);
    std::signal(SIGTERM, old_term);
    g_machine = nullptr;

    const double sim_s = static_cast<double>(machine.cycles_to_ns(r.cycles)) / 1e9;
    std::fprintf(stderr, "\n[x86] stopped: %s\n", r.stop_reason.c_str());
    std::fprintf(stderr, "[x86] %.3f s simulated in %.3f s wall, %llu instructions (%.1f MIPS)\n", sim_s, r.wall_ms / 1000.0,
                 static_cast<unsigned long long>(r.instructions),
                 r.wall_ms > 0 ? static_cast<double>(r.instructions) / (r.wall_ms * 1000.0) : 0.0);
    if (config.print_stats) machine.print_statistics(stderr);
    return r.exit_code;
}

} // namespace rtos_sim::x86

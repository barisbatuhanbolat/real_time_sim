// Maps the generic simulator configuration onto the AArch64 virt board model and runs it.

#include "arch/aarch64/a64_runner.hpp"
#include "arch/aarch64/a64_machine.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <csignal>
#include <cstdio>
#include <exception>
#include <string>

namespace rtos_sim::a64 {

namespace {

std::atomic<Machine*> g_machine{nullptr};

extern "C" void a64_signal_handler(int) {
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

// The board from bsp_config.board, else from the BSP name (imx95verdin / imx95: i.MX95; others: virt)
bool select_board(const sim::Config& config, Board& board) {
    std::string name = lower(config.bsp_name);
    if (const auto* v = find(config, "board")) name = lower(*v);
    if (name == "imx95verdin" || name == "imx95" || name == "imx95-verdin" || name == "verdin-imx95") {
        board = Board::Imx95;
        return true;
    }
    if (find(config, "board") && name != "virt" && name != "qemu-virt") {
        std::fprintf(stderr, "a64: unknown board '%s' (use virt or imx95)\n", name.c_str());
        return false;
    }
    board = Board::Virt;
    return true;
}

int run_system(const sim::Config& config) {
    BoardConfig bc;
    if (!select_board(config, bc.board)) return 1;
    bc.num_cores = config.num_cores;
    bc.ram_size = config.memory_size;
    bc.cpu_hz = config.cpu_freq_hz;
    bc.real_time = config.real_time;
    bc.verbose = config.verbose;
    std::string net_spec = "user", mac, net_pcap;
    if (const auto* v = find(config, "nic")) bc.nic = lower(*v);
    if (const auto* v = find(config, "net")) net_spec = *v;
    if (const auto* v = find(config, "mac")) mac = *v;
    if (const auto* v = find(config, "net_pcap")) net_pcap = *v;
    if (net_spec == "none") bc.nic = "none";
    if (bc.board == Board::Imx95) {
        // The i.MX95's network ports sit in NETC: the network goes behind the ENETC model, there is no PCI controller.
        // Default network: the user-mode NAT on the subnet the BSP's ENETC driver defaults to (192.168.1.100, gateway
        // 192.168.1.1 = the host's loopback)
        if (find(config, "nic") && bc.nic != "auto" && bc.nic != "none" && bc.nic != "enetc")
            std::fprintf(stderr, "a64: the imx95 board's network controller is its ENETC; bsp_config.nic=%s is ignored\n",
                         bc.nic.c_str());
        if (bc.nic != "none") bc.nic = "enetc";
        if (!find(config, "net")) net_spec = "user,net=192.168.1.0/24,host=192.168.1.1,dhcpstart=192.168.1.100";
    } else if (bc.nic != "auto" && bc.nic != "e1000" && bc.nic != "igb" && bc.nic != "none") {
        std::fprintf(stderr, "a64: unknown network controller '%s' (use e1000, igb or none)\n", bc.nic.c_str());
        return 1;
    }
    try {
        if (const auto* v = find(config, "quantum")) bc.quantum = to_u64(*v);
        if (const auto* v = find(config, "counter_hz")) bc.counter_hz = to_u64(*v);
        if (const auto* v = find(config, "spin_yield")) bc.spin_yield = to_bool(*v);
        if (const auto* v = find(config, "stdin")) bc.serial_stdin = to_bool(*v);
        if (const auto* v = find(config, "trace_unknown_io")) bc.trace_unknown_io = to_bool(*v);
        if (const auto* v = find(config, "trace_netc")) bc.trace_netc = to_bool(*v);
    } catch (const std::exception&) {
        std::fprintf(stderr, "a64: invalid numeric bsp_config value\n");
        return 1;
    }
    if (const auto* v = find(config, "serial_log")) bc.serial_log = *v;
    if (const auto* v = find(config, "serial_input")) bc.serial_input = unescape(*v);
    if (const auto* v = find(config, "serial_wait_for")) bc.serial_wait_for = unescape(*v);

    if (config.kernel_image.empty()) {
        std::fprintf(stderr, "a64: no image given (pass --kernel=<file.pack|file.elf>)\n");
        return 1;
    }

    Machine machine(bc);
    std::string error;
    if (!machine.load_image(config.kernel_image, error)) {
        std::fprintf(stderr, "a64: %s\n", error.c_str());
        return 1;
    }
    if (bc.nic != "none") {
        if (!machine.attach_network(net_spec, mac, net_pcap, error)) {
            std::fprintf(stderr, "a64: network: %s\n", error.c_str());
            return 1;
        }
    }
    machine.boot();

    const BoardConfig& used = machine.config();
    std::fprintf(stderr, "[a64] %s board, %u x %s, %llu MiB RAM at 0x%llx, %.2f GHz, %s; image %s (entry 0x%llx)\n",
                 machine.board_name(), used.num_cores, machine.cpu_name(), static_cast<unsigned long long>(used.ram_size >> 20),
                 static_cast<unsigned long long>(machine.ram_base()), static_cast<double>(used.cpu_hz) / 1e9,
                 used.real_time ? "real-time" : "as fast as possible", config.kernel_image.c_str(),
                 static_cast<unsigned long long>(machine.entry_point()));

    g_machine = &machine;
    auto old_int = std::signal(SIGINT, a64_signal_handler);
    auto old_term = std::signal(SIGTERM, a64_signal_handler);
    const RunResult r = machine.run(config.max_cycles, config.max_instructions, config.max_wall_time_ms);
    std::signal(SIGINT, old_int);
    std::signal(SIGTERM, old_term);
    g_machine = nullptr;

    const double sim_s = static_cast<double>(machine.cycles_to_ns(r.cycles)) / 1e9;
    std::fprintf(stderr, "\n[a64] stopped: %s\n", r.stop_reason.c_str());
    std::fprintf(stderr, "[a64] %.3f s simulated in %.3f s wall, %llu instructions (%.1f MIPS)\n", sim_s, r.wall_ms / 1000.0,
                 static_cast<unsigned long long>(r.instructions),
                 r.wall_ms > 0 ? static_cast<double>(r.instructions) / (r.wall_ms * 1000.0) : 0.0);
    if (config.print_stats) machine.print_statistics(stderr);
    return r.exit_code;
}

} // namespace rtos_sim::a64

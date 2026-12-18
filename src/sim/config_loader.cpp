#include "sim/config_loader.hpp"
#include "sim/config.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace rtos_sim::sim {

namespace {

using KeyValues = std::vector<std::pair<std::string, std::string>>;

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
    return s;
}

std::string trim(const std::string& s) {
    size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

std::string unquote(const std::string& s) {
    if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) {
        return s.substr(1, s.size() - 2);
    }
    return s;
}

// Unsigned integer: decimal, 0x-hex, 0-octal, JSON exponent form (1e9) and
// K/M/G suffixes: powers of 1024 for sizes ("512M" of RAM), powers of 1000
// for counts and frequencies ("50M" cycles, "1.2G" Hz is written 1.2e9).
uint64_t parse_u64(const std::string& text, bool binary_suffix = false) {
    std::string v = trim(text);
    if (v.empty()) throw std::invalid_argument("empty number");
    if (v[0] == '-') throw std::invalid_argument("negative number");

    uint64_t mult = 1;
    char last = static_cast<char>(std::toupper(static_cast<unsigned char>(v.back())));
    bool hex = v.size() > 2 && v[0] == '0' && (v[1] == 'x' || v[1] == 'X');
    if (!hex && (last == 'K' || last == 'M' || last == 'G')) {
        if (binary_suffix) mult = last == 'K' ? 1ULL << 10 : last == 'M' ? 1ULL << 20 : 1ULL << 30;
        else mult = last == 'K' ? 1000ULL : last == 'M' ? 1000000ULL : 1000000000ULL;
        v.pop_back();
    }

    size_t pos = 0;
    if (!hex && v.find_first_of(".eE") != std::string::npos) {
        double d = std::stod(v, &pos);
        if (pos != v.size() || d < 0 || d != std::floor(d) || d > 1.8e19) throw std::invalid_argument("not an integer");
        return static_cast<uint64_t>(d) * mult;
    }
    uint64_t n = std::stoull(v, &pos, 0);
    if (pos != v.size()) throw std::invalid_argument("trailing characters");
    return n * mult;
}

uint64_t parse_size(const std::string& v) {
    return parse_u64(v, true);
}

uint32_t parse_u32(const std::string& v, bool binary_suffix = false) {
    uint64_t n = parse_u64(v, binary_suffix);
    if (n > UINT32_MAX) throw std::out_of_range("value does not fit in 32 bits");
    return static_cast<uint32_t>(n);
}

bool parse_bool(const std::string& text) {
    std::string v = lower(trim(text));
    if (v == "true" || v == "1" || v == "yes" || v == "on") return true;
    if (v == "false" || v == "0" || v == "no" || v == "off") return false;
    throw std::invalid_argument("expected true/false");
}

core::TraceFormat parse_trace_format(const std::string& text) {
    std::string v = lower(trim(text));
    if (v == "text" || v == "0") return core::TraceFormat::TEXT;
    if (v == "csv" || v == "1") return core::TraceFormat::CSV;
    if (v == "json" || v == "2") return core::TraceFormat::JSON;
    if (v == "binary" || v == "3") return core::TraceFormat::BINARY;
    if (v == "ctf" || v == "4") return core::TraceFormat::CTF;
    if (v == "perfetto" || v == "5") return core::TraceFormat::PERFETTO;
    if (v == "chrome" || v == "chrome_trace" || v == "6") return core::TraceFormat::CHROME_TRACE;
    throw std::invalid_argument("unknown trace format");
}

const char* trace_format_name(core::TraceFormat f) {
    switch (f) {
    case core::TraceFormat::TEXT: return "text";
    case core::TraceFormat::CSV: return "csv";
    case core::TraceFormat::JSON: return "json";
    case core::TraceFormat::BINARY: return "binary";
    case core::TraceFormat::CTF: return "ctf";
    case core::TraceFormat::PERFETTO: return "perfetto";
    case core::TraceFormat::CHROME_TRACE: return "chrome_trace";
    }
    return "text";
}

core::CPUModel parse_cpu_model(const std::string& text) {
    static const std::pair<const char*, core::CPUModel> table[] = {
        {"generic", core::CPUModel::GENERIC},         {"cortex-a53", core::CPUModel::CORTEX_A53},
        {"cortex-a55", core::CPUModel::CORTEX_A55},   {"cortex-a57", core::CPUModel::CORTEX_A57},
        {"cortex-a72", core::CPUModel::CORTEX_A72},   {"cortex-a73", core::CPUModel::CORTEX_A73},
        {"cortex-a75", core::CPUModel::CORTEX_A75},   {"cortex-a76", core::CPUModel::CORTEX_A76},
        {"cortex-a77", core::CPUModel::CORTEX_A77},   {"cortex-a78", core::CPUModel::CORTEX_A78},
        {"cortex-x1", core::CPUModel::CORTEX_X1},     {"cortex-x2", core::CPUModel::CORTEX_X2},
        {"neoverse-n1", core::CPUModel::NEOVERSE_N1}, {"neoverse-n2", core::CPUModel::NEOVERSE_N2},
        {"neoverse-v1", core::CPUModel::NEOVERSE_V1}, {"neoverse-v2", core::CPUModel::NEOVERSE_V2},
        {"ppc440", core::CPUModel::PPC_440},          {"ppc970", core::CPUModel::PPC_970},
        {"power8", core::CPUModel::POWER8},           {"power9", core::CPUModel::POWER9},
        {"skylake", core::CPUModel::SKYLAKE},         {"zen3", core::CPUModel::ZEN3},
    };
    std::string v = lower(trim(text));
    for (const auto& [name, model] : table) {
        if (v == name) return model;
    }
    throw std::invalid_argument("unknown CPU timing model");
}

// ---------------------------------------------------------------------------
// Minimal JSON reader: flattens the document into (dotted.key, value) pairs.
// Array elements repeat their key; null values are dropped.
// ---------------------------------------------------------------------------
class JsonFlattener {
public:
    JsonFlattener(const std::string& text, KeyValues& out) : s_(text), out_(out) {}

    bool parse() {
        skip_ws();
        if (!peek('{')) return fail("top-level value must be an object");
        if (!parse_value("")) return false;
        skip_ws();
        if (i_ != s_.size()) return fail("unexpected trailing characters");
        return true;
    }
    const std::string& error() const { return err_; }

private:
    const std::string& s_;
    KeyValues& out_;
    size_t i_ = 0;
    std::string err_;

    bool fail(const std::string& msg) {
        size_t line = 1 + static_cast<size_t>(std::count(s_.begin(), s_.begin() + std::min(i_, s_.size()), '\n'));
        err_ = "line " + std::to_string(line) + ": " + msg;
        return false;
    }
    void skip_ws() {
        while (i_ < s_.size()) {
            char c = s_[i_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') { ++i_; continue; }
            // Tolerate // and /* */ comments, common in hand-written configs
            if (c == '/' && i_ + 1 < s_.size() && s_[i_ + 1] == '/') {
                while (i_ < s_.size() && s_[i_] != '\n') ++i_;
                continue;
            }
            if (c == '/' && i_ + 1 < s_.size() && s_[i_ + 1] == '*') {
                size_t end = s_.find("*/", i_ + 2);
                i_ = end == std::string::npos ? s_.size() : end + 2;
                continue;
            }
            break;
        }
    }
    bool peek(char c) const { return i_ < s_.size() && s_[i_] == c; }

    bool parse_value(const std::string& path) {
        skip_ws();
        if (i_ >= s_.size()) return fail("unexpected end of input");
        char c = s_[i_];
        if (c == '{') return parse_object(path);
        if (c == '[') return parse_array(path);
        if (c == '"') {
            std::string v;
            if (!parse_string(v)) return false;
            emit(path, v);
            return true;
        }
        if (s_.compare(i_, 4, "true") == 0) { i_ += 4; emit(path, "true"); return true; }
        if (s_.compare(i_, 5, "false") == 0) { i_ += 5; emit(path, "false"); return true; }
        if (s_.compare(i_, 4, "null") == 0) { i_ += 4; return true; }
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
            size_t start = i_;
            while (i_ < s_.size() && (std::isalnum(static_cast<unsigned char>(s_[i_])) ||
                                      s_[i_] == '.' || s_[i_] == '-' || s_[i_] == '+')) ++i_;
            emit(path, s_.substr(start, i_ - start));
            return true;
        }
        return fail(std::string("unexpected character '") + c + "'");
    }

    bool parse_object(const std::string& path) {
        ++i_; // {
        skip_ws();
        if (peek('}')) { ++i_; return true; }
        for (;;) {
            skip_ws();
            std::string key;
            if (!peek('"') || !parse_string(key)) return fail("expected a quoted key");
            skip_ws();
            if (!peek(':')) return fail("expected ':' after key \"" + key + "\"");
            ++i_;
            if (!parse_value(path.empty() ? key : path + "." + key)) return false;
            skip_ws();
            if (peek(',')) { ++i_; continue; }
            if (peek('}')) { ++i_; return true; }
            return fail("expected ',' or '}'");
        }
    }

    bool parse_array(const std::string& path) {
        ++i_; // [
        skip_ws();
        if (peek(']')) { ++i_; return true; }
        for (;;) {
            if (!parse_value(path)) return false;
            skip_ws();
            if (peek(',')) { ++i_; continue; }
            if (peek(']')) { ++i_; return true; }
            return fail("expected ',' or ']'");
        }
    }

    bool parse_string(std::string& out) {
        ++i_; // opening quote
        while (i_ < s_.size()) {
            char c = s_[i_++];
            if (c == '"') return true;
            if (c != '\\') { out.push_back(c); continue; }
            if (i_ >= s_.size()) break;
            char e = s_[i_++];
            switch (e) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
                if (i_ + 4 > s_.size()) return fail("truncated \\u escape");
                unsigned cp = static_cast<unsigned>(std::stoul(s_.substr(i_, 4), nullptr, 16));
                i_ += 4;
                if (cp < 0x80) {
                    out.push_back(static_cast<char>(cp));
                } else if (cp < 0x800) {
                    out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
                    out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                } else {
                    out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
                    out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
                    out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                }
                break;
            }
            default: return fail(std::string("invalid escape \\") + e);
            }
        }
        return fail("unterminated string");
    }

    void emit(const std::string& path, const std::string& value) { out_.emplace_back(path, value); }
};

std::string read_file(const std::string& path, bool& ok) {
    std::ifstream file(path, std::ios::binary);
    ok = static_cast<bool>(file);
    if (!ok) {
        std::cerr << "Failed to open config file: " << path << std::endl;
        return {};
    }
    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

enum class SetResult { OK, UNKNOWN_KEY, INVALID_VALUE };

SetResult set_kernel_option(const std::string& key, const std::string& v, rtos::KernelConfig& k) {
    if (key == "max_tasks") k.max_tasks = parse_u32(v);
    else if (key == "max_semaphores") k.max_semaphores = parse_u32(v);
    else if (key == "max_mutexes") k.max_mutexes = parse_u32(v);
    else if (key == "max_queues") k.max_queues = parse_u32(v);
    else if (key == "max_timers") k.max_timers = parse_u32(v);
    else if (key == "max_isrs") k.max_isrs = parse_u32(v);
    else if (key == "max_message_pools") k.max_message_pools = parse_u32(v);
    else if (key == "max_memory_pools") k.max_memory_pools = parse_u32(v);
    else if (key == "tick_rate_hz") k.tick_rate_hz = parse_u32(v);
    else if (key == "idle_task_stack_size") k.idle_task_stack_size = parse_u32(v, true);
    else if (key == "interrupt_stack_size") k.interrupt_stack_size = parse_u32(v, true);
    else if (key == "enable_smp") k.enable_smp = parse_bool(v);
    else if (key == "enable_preemption") k.enable_preemption = parse_bool(v);
    else if (key == "enable_time_slice") k.enable_time_slice = parse_bool(v);
    else if (key == "time_slice_ticks") k.time_slice_ticks = parse_u32(v);
    else if (key == "enable_priority_inheritance") k.enable_priority_inheritance = parse_bool(v);
    else if (key == "enable_stack_checking") k.enable_stack_checking = parse_bool(v);
    else if (key == "enable_profiling") k.enable_profiling = parse_bool(v);
    else if (key == "manage_guest_context") k.manage_guest_context = parse_bool(v);
    else return SetResult::UNKNOWN_KEY;
    return SetResult::OK;
}

SetResult set_option(const std::string& raw_key, const std::string& raw_value, Config& c) {
    const std::string key = lower(trim(raw_key));
    const std::string v = trim(raw_value);

    if (key.rfind("kernel_config.", 0) == 0) return set_kernel_option(key.substr(14), v, c.kernel_config);
    if (key.rfind("bsp_config.", 0) == 0) {
        c.bsp_config[raw_key.substr(raw_key.find('.') + 1)] = v;
        return SetResult::OK;
    }

    if (key == "arch" || key == "arch_name") {
        arch::ArchId a = ConfigLoader::parse_arch(v);
        if (a == arch::ArchId::INVALID) throw std::invalid_argument("unknown architecture");
        c.arch = a;
        c.arch_name = ConfigLoader::arch_to_string(a);
    }
    else if (key == "cpu_model" || key == "cpu" || key == "cpu_type") c.cpu_model = v;
    else if (key == "bsp" || key == "bsp_name") c.bsp_name = v;
    else if (key == "cores" || key == "num_cores") c.num_cores = parse_u32(v);
    else if (key == "freq" || key == "cpu_freq" || key == "cpu_freq_hz") c.cpu_freq_hz = parse_u64(v);
    else if (key == "memory" || key == "memory_size") c.memory_size = parse_size(v);
    else if (key == "memory_base") c.memory_base = parse_u64(v);
    else if (key == "kernel" || key == "kernel_image") c.kernel_image = v;
    else if (key == "kernel_addr" || key == "kernel_load_addr") c.kernel_load_addr = parse_u64(v);
    else if (key == "dtb" || key == "dtb_file") c.dtb_file = v;
    else if (key == "dtb_addr" || key == "dtb_load_addr") c.dtb_load_addr = parse_u64(v);
    else if (key == "initrd" || key == "initrd_file") c.initrd_file = v;
    else if (key == "initrd_addr" || key == "initrd_load_addr") c.initrd_load_addr = parse_u64(v);
    else if (key == "cmdline" || key == "kernel_cmdline") c.kernel_cmdline = v;
    else if (key == "max_cycles") c.max_cycles = parse_u64(v);
    else if (key == "max_instructions") c.max_instructions = parse_u64(v);
    else if (key == "max_wall_time_ms") c.max_wall_time_ms = parse_u64(v);
    else if (key == "real_time") c.real_time = parse_bool(v);
    else if (key == "cycle_accurate") c.cycle_accurate = parse_bool(v);
    else if (key == "enable_timing_model") c.enable_timing_model = parse_bool(v);
    else if (key == "timing_model") c.timing_model = parse_cpu_model(v);
    else if (key == "enable_cache_model") c.enable_cache_model = parse_bool(v);
    else if (key == "enable_branch_pred") c.enable_branch_pred = parse_bool(v);
    else if (key == "enable_pmu") c.enable_pmu = parse_bool(v);
    else if (key == "trace" || key == "trace_enabled") c.trace_enabled = parse_bool(v);
    else if (key == "trace_format") c.trace_format = parse_trace_format(v);
    else if (key == "trace_output") c.trace_output = v;
    else if (key == "trace_sampling_rate") {
        double r = std::stod(v);
        if (r < 0.0 || r > 1.0) throw std::out_of_range("must be between 0 and 1");
        c.trace_sampling_rate = r;
    }
    else if (key == "trace_events") c.trace_events.push_back(v);
    else if (key == "gdb" || key == "gdb_server") c.gdb_server = parse_bool(v);
    else if (key == "gdb_port") {
        uint32_t p = parse_u32(v);
        if (p > 65535) throw std::out_of_range("port out of range");
        c.gdb_port = static_cast<uint16_t>(p);
    }
    else if (key == "stop_at_entry") c.stop_at_entry = parse_bool(v);
    else if (key == "breakpoints") c.breakpoints.push_back(parse_u64(v));
    else if (key == "watchpoints") {
        // "addr" or "addr:size"
        size_t colon = v.find(':');
        uint64_t addr = parse_u64(v.substr(0, colon));
        uint32_t size = colon == std::string::npos ? 4 : parse_u32(v.substr(colon + 1));
        c.watchpoints.emplace_back(addr, static_cast<uint8_t>(size));
    }
    else if (key == "qemu_cosim") c.qemu_cosim = parse_bool(v);
    else if (key == "qemu_binary") c.qemu_binary = v;
    else if (key == "qemu_args") c.qemu_args.push_back(v);
    else if (key == "qemu_gdb_port") c.qemu_gdb_port = static_cast<uint16_t>(parse_u32(v));
    else if (key == "print_stats") c.print_stats = parse_bool(v);
    else if (key == "print_instructions") c.print_instructions = parse_bool(v);
    else if (key == "stats_output") c.stats_output = v;
    else if (key == "verbose") c.verbose = static_cast<int>(parse_u32(v));
    else if (key == "plugin_dirs") c.plugin_dirs.push_back(v);
    else return SetResult::UNKNOWN_KEY;
    return SetResult::OK;
}

SetResult set_option_checked(const std::string& key, const std::string& value, Config& c) {
    try {
        SetResult r = set_option(key, value, c);
        if (r == SetResult::UNKNOWN_KEY) {
            std::cerr << "Warning: unknown config key '" << key << "' ignored" << std::endl;
        }
        return r;
    } catch (const std::out_of_range&) {
        std::cerr << "Invalid value for '" << key << "': '" << value << "' (out of range)" << std::endl;
        return SetResult::INVALID_VALUE;
    } catch (const std::exception& e) {
        // std::sto* report only their own name; say what was expected instead
        std::string why = e.what();
        if (why.rfind("sto", 0) == 0) why = "not a number";
        std::cerr << "Invalid value for '" << key << "': '" << value << "' (" << why << ")" << std::endl;
        return SetResult::INVALID_VALUE;
    }
}

void set_layout(Config& c, uint64_t base, uint64_t kernel_off, uint64_t dtb_off, uint64_t initrd_off) {
    c.memory_base = base;
    c.kernel_load_addr = base + kernel_off;
    c.dtb_load_addr = base + dtb_off;
    c.initrd_load_addr = base + initrd_off;
}

} // namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

arch::ArchId ConfigLoader::parse_arch(const std::string& name) {
    std::string v = lower(trim(name));
    if (v == "aarch64" || v == "arm64" || v == "armv8") return arch::ArchId::AARCH64;
    if (v == "ppc32" || v == "ppc" || v == "powerpc") return arch::ArchId::PPC32;
    if (v == "ppc64" || v == "powerpc64" || v == "ppc64le") return arch::ArchId::PPC64;
    if (v == "x86_64" || v == "x86-64" || v == "amd64" || v == "x64" || v == "intel") return arch::ArchId::X86_64;
    return arch::ArchId::INVALID;
}

const char* ConfigLoader::arch_to_string(arch::ArchId a) {
    switch (a) {
    case arch::ArchId::AARCH64: return "aarch64";
    case arch::ArchId::PPC32: return "ppc32";
    case arch::ArchId::PPC64: return "ppc64";
    case arch::ArchId::X86_64: return "x86_64";
    default: return "unknown";
    }
}

arch::ArchId ConfigLoader::arch_for_bsp(const std::string& bsp_name) {
    std::string b = lower(bsp_name);
    if (b == "qemu-virt" || b == "virt" || b == "qemu-raspi3" || b == "generic-aarch64") return arch::ArchId::AARCH64;
    if (b == "imx95verdin" || b == "imx95" || b == "imx95-verdin" || b == "verdin-imx95") return arch::ArchId::AARCH64;
    if (b == "qemu-ppc" || b == "generic-ppc32") return arch::ArchId::PPC32;
    if (b == "qemu-ppc64" || b == "generic-ppc64") return arch::ArchId::PPC64;
    if (b == "t2080rdb" || b == "t2080rdb_64" || b == "t2080rdb-64" || b == "t2080") return arch::ArchId::PPC64;
    if (b == "qemu-x86" || b == "qemu-x86_64" || b == "qemu_x86" || b == "generic-x86_64" ||
        b == "desktop-intel" || b == "intel-desktop" || b == "desktopintel" ||
        b == "xeonhpm3u" || b == "xeon-hpm3u" || b == "xeon_hpm3u" || b == "xeon")
        return arch::ArchId::X86_64;
    return arch::ArchId::INVALID; // "generic" and custom BSPs work with any architecture
}

bool ConfigLoader::apply_setting(const std::string& key, const std::string& value, Config& config) {
    return set_option_checked(key, value, config) == SetResult::OK;
}

bool ConfigLoader::apply_all(const KeyValues& kv, Config& config) {
    std::string arch_value, bsp_value;
    for (const auto& [k, v] : kv) {
        std::string lk = lower(k);
        if (lk == "arch" || lk == "arch_name") arch_value = v;
        else if (lk == "bsp" || lk == "bsp_name") bsp_value = v;
    }

    arch::ArchId a = config.arch;
    if (!arch_value.empty()) {
        a = parse_arch(arch_value);
        if (a == arch::ArchId::INVALID) {
            std::cerr << "Invalid value for 'arch': '" << arch_value << "'" << std::endl;
            return false;
        }
    } else if (!bsp_value.empty() && arch_for_bsp(bsp_value) != arch::ArchId::INVALID) {
        a = arch_for_bsp(bsp_value);
    }
    if (a == arch::ArchId::INVALID) a = arch::ArchId::AARCH64;

    if (!arch_value.empty() && !bsp_value.empty()) {
        arch::ArchId bsp_arch = arch_for_bsp(bsp_value);
        if (bsp_arch != arch::ArchId::INVALID && bsp_arch != a) {
            std::cerr << "Warning: BSP '" << bsp_value << "' is a " << arch_to_string(bsp_arch)
                      << " board but arch is " << arch_to_string(a) << std::endl;
        }
    }

    // Architecture and board defaults first, then the user's keys in file order
    Config result = get_default_config(a);
    if (!bsp_value.empty()) result.bsp_name = bsp_value;
    apply_bsp_defaults(result);

    bool ok = true;
    for (const auto& [k, v] : kv) {
        if (set_option_checked(k, v, result) == SetResult::INVALID_VALUE) ok = false;
    }
    if (!ok) return false;

    config = std::move(result);
    return true;
}

bool ConfigLoader::load(const std::string& path, Config& config) {
    std::string ext = lower(path.substr(path.find_last_of('.') == std::string::npos ? path.size() : path.find_last_of('.')));
    if (ext == ".yaml" || ext == ".yml") return load_yaml(path, config);
    if (ext == ".ini" || ext == ".cfg") return load_ini(path, config);
    return load_json(path, config); // .json and anything else
}

bool ConfigLoader::save(const std::string& path, const Config& config) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file) {
        std::cerr << "Failed to write config file: " << path << std::endl;
        return false;
    }
    file << to_json(config);
    return static_cast<bool>(file);
}

bool ConfigLoader::load_json(const std::string& path, Config& config) {
    bool ok = false;
    std::string text = read_file(path, ok);
    if (!ok) return false;
    if (!load_from_json(text, config)) {
        std::cerr << "  in " << path << std::endl;
        return false;
    }
    return true;
}

bool ConfigLoader::load_from_json(const std::string& json, Config& config) {
    KeyValues kv;
    JsonFlattener parser(json, kv);
    if (!parser.parse()) {
        std::cerr << "JSON parse error: " << parser.error() << std::endl;
        return false;
    }
    return apply_all(kv, config);
}

// YAML subset: nested "key: value" mappings by indentation, "- item" lists,
// quoted scalars and # comments. Anchors, flow style and multi-line scalars
// are not supported.
bool ConfigLoader::load_yaml(const std::string& path, Config& config) {
    bool ok = false;
    std::string text = read_file(path, ok);
    if (!ok) return false;

    KeyValues kv;
    std::vector<std::pair<size_t, std::string>> stack; // (indent, key path)
    std::istringstream in(text);
    std::string line;
    size_t line_no = 0;

    while (std::getline(in, line)) {
        ++line_no;
        // Strip comments that are not inside quotes
        bool in_s = false, in_d = false;
        for (size_t i = 0; i < line.size(); ++i) {
            char ch = line[i];
            if (ch == '\'' && !in_d) in_s = !in_s;
            else if (ch == '"' && !in_s) in_d = !in_d;
            else if (ch == '#' && !in_s && !in_d && (i == 0 || std::isspace(static_cast<unsigned char>(line[i - 1])))) {
                line.erase(i);
                break;
            }
        }
        if (trim(line).empty() || trim(line) == "---") continue;

        size_t indent = line.find_first_not_of(' ');
        std::string body = trim(line);
        while (!stack.empty() && stack.back().first >= indent && body[0] != '-') stack.pop_back();
        while (!stack.empty() && stack.back().first > indent) stack.pop_back();
        std::string parent = stack.empty() ? "" : stack.back().second;

        if (body[0] == '-') {
            if (parent.empty()) {
                std::cerr << path << ":" << line_no << ": list item without a key" << std::endl;
                return false;
            }
            kv.emplace_back(parent, unquote(trim(body.substr(1))));
            continue;
        }

        size_t colon = body.find(':');
        if (colon == std::string::npos) {
            std::cerr << path << ":" << line_no << ": expected 'key: value'" << std::endl;
            return false;
        }
        std::string key = unquote(trim(body.substr(0, colon)));
        std::string value = trim(body.substr(colon + 1));
        std::string full = parent.empty() ? key : parent + "." + key;

        if (value.empty()) {
            stack.emplace_back(indent, full); // nested mapping or list follows
        } else if (value.front() == '[' && value.back() == ']') {
            std::stringstream items(value.substr(1, value.size() - 2));
            std::string item;
            while (std::getline(items, item, ',')) {
                if (!trim(item).empty()) kv.emplace_back(full, unquote(trim(item)));
            }
        } else if (value != "~" && value != "null") {
            kv.emplace_back(full, unquote(value));
        }
    }
    return apply_all(kv, config);
}

bool ConfigLoader::load_ini(const std::string& path, Config& config) {
    bool ok = false;
    std::string text = read_file(path, ok);
    if (!ok) return false;

    KeyValues kv;
    std::istringstream in(text);
    std::string line;
    std::string section;

    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;

        if (line.front() == '[' && line.back() == ']') {
            section = lower(trim(line.substr(1, line.size() - 2)));
            // Sections holding top-level keys
            if (section == "general" || section == "sim" || section == "simulation" || section == "system") {
                section.clear();
            }
            continue;
        }

        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = trim(line.substr(0, eq));
        std::string value = unquote(trim(line.substr(eq + 1)));
        kv.emplace_back(section.empty() ? key : section + "." + key, value);
    }
    return apply_all(kv, config);
}

void ConfigLoader::apply_bsp_defaults(Config& config) {
    std::string b = lower(config.bsp_name);
    if (b.empty()) return;

    if (b == "qemu-virt" || b == "virt" || b == "generic-aarch64" ||
        (b == "generic" && config.arch == arch::ArchId::AARCH64)) {
        // QEMU virt: DRAM at 1GB, kernel at +512KB (arm64 boot protocol), DTB at the base
        set_layout(config, 0x40000000, 0x80000, 0x0, 0x4000000);
    } else if (b == "imx95verdin" || b == "imx95" || b == "imx95-verdin" || b == "verdin-imx95") {
        // NXP i.MX95 (GzIS imx95verdin): DDR at 2 GiB, 16 GiB as the BSP's memory table,
        // 6 Cortex-A55; the .pack runs in place from its .download area
        set_layout(config, 0x80000000, 0x10010000, 0x0, 0x4000000);
        config.num_cores = 6;
        config.memory_size = 16ull << 30;
        config.cpu_model = "cortex-a55";
        config.real_time = true;
    } else if (b == "qemu-raspi3") {
        set_layout(config, 0x0, 0x80000, 0x100, 0x2000000);
        config.memory_size = std::min<uint64_t>(config.memory_size, 0x3C000000);
        config.cpu_model = "cortex-a53";
    } else if (b == "t2080rdb" || b == "t2080rdb_64" || b == "t2080rdb-64" || b == "t2080") {
        // NXP T2080 (GzIS t2080rdb): four e6500 cores at 1.8 GHz, 2 GiB DDR from 0; the .pack
        // runs in place from its .download area
        set_layout(config, 0x0, 0x8000000, 0x0, 0x2000000);
        config.num_cores = 4;
        config.memory_size = 2048ull << 20;
        config.cpu_freq_hz = 1800000000ull;
        config.cpu_model = "e6500";
        config.real_time = true;
    } else if (b == "qemu-ppc" || b == "generic-ppc32" ||
               b == "qemu-ppc64" || b == "generic-ppc64" ||
               b == "generic") {
        // RAM from 0; image at 1MB, device tree / boot info at 64KB
        set_layout(config, 0x0, 0x100000, 0x10000, 0x2000000);
    } else if (b == "xeonhpm3u" || b == "xeon-hpm3u" || b == "xeon_hpm3u" || b == "xeon") {
        // Xeon D-1559 board (GzIS xeonHpm3u): the kernels wait for 12 cores and
        // take the 1.5 GHz TSC from MSR_PLATFORM_INFO; runs on the desktop profile.
        // 32 GiB as the board: older kernels (2604) use fixed regions up to 12 GiB.
        set_layout(config, 0x0, 0x100000, 0x10000, 0x2000000);
        config.num_cores = 12;
        config.memory_size = 32ull << 30;
        config.cpu_freq_hz = 1500000000ull;
        config.real_time = true;
    } else if (arch_for_bsp(b) == arch::ArchId::X86_64) {
        // PC platform (GzIS qemu_x86 / desktopintel): the kernels are built for
        // four cores; the image places itself, so only RAM size matters.
        set_layout(config, 0x0, 0x100000, 0x10000, 0x2000000);
        config.num_cores = 4;
        config.memory_size = 2048ull << 20;
        config.cpu_freq_hz = 2000000000ull;
        config.real_time = true;
    }
}

std::string ConfigLoader::to_json(const Config& c) {
    auto q = [](const std::string& s) {
        std::string out = "\"";
        for (char ch : s) {
            if (ch == '"' || ch == '\\') out.push_back('\\');
            out.push_back(ch);
        }
        return out + "\"";
    };
    auto b = [](bool v) { return v ? "true" : "false"; };
    const auto& k = c.kernel_config;

    std::ostringstream o;
    o << "{\n"
      << "  \"arch\": " << q(arch_to_string(c.arch)) << ",\n"
      << "  \"cpu_model\": " << q(c.cpu_model) << ",\n"
      << "  \"bsp\": " << q(c.bsp_name) << ",\n"
      << "  \"cores\": " << c.num_cores << ",\n"
      << "  \"freq\": " << c.cpu_freq_hz << ",\n"
      << "  \"memory\": " << c.memory_size << ",\n"
      << "  \"memory_base\": " << c.memory_base << ",\n"
      << "  \"kernel\": " << q(c.kernel_image) << ",\n"
      << "  \"kernel_load_addr\": " << c.kernel_load_addr << ",\n"
      << "  \"dtb\": " << q(c.dtb_file) << ",\n"
      << "  \"dtb_load_addr\": " << c.dtb_load_addr << ",\n"
      << "  \"initrd\": " << q(c.initrd_file) << ",\n"
      << "  \"initrd_load_addr\": " << c.initrd_load_addr << ",\n"
      << "  \"kernel_cmdline\": " << q(c.kernel_cmdline) << ",\n"
      << "  \"max_cycles\": " << c.max_cycles << ",\n"
      << "  \"max_instructions\": " << c.max_instructions << ",\n"
      << "  \"max_wall_time_ms\": " << c.max_wall_time_ms << ",\n"
      << "  \"trace\": " << b(c.trace_enabled) << ",\n"
      << "  \"trace_format\": " << q(trace_format_name(c.trace_format)) << ",\n"
      << "  \"trace_output\": " << q(c.trace_output) << ",\n"
      << "  \"gdb\": " << b(c.gdb_server) << ",\n"
      << "  \"gdb_port\": " << c.gdb_port << ",\n"
      << "  \"verbose\": " << c.verbose << ",\n"
      << "  \"cycle_accurate\": " << b(c.cycle_accurate) << ",\n"
      << "  \"qemu_cosim\": " << b(c.qemu_cosim) << ",\n";
    if (!c.bsp_config.empty()) {
        o << "  \"bsp_config\": {";
        bool first = true;
        for (const auto& [key, value] : c.bsp_config) {
            o << (first ? "\n" : ",\n") << "    " << q(key) << ": " << q(value);
            first = false;
        }
        o << "\n  },\n";
    }
    o << "  \"kernel_config\": {\n"
      << "    \"max_tasks\": " << k.max_tasks << ",\n"
      << "    \"max_semaphores\": " << k.max_semaphores << ",\n"
      << "    \"max_mutexes\": " << k.max_mutexes << ",\n"
      << "    \"max_queues\": " << k.max_queues << ",\n"
      << "    \"max_timers\": " << k.max_timers << ",\n"
      << "    \"tick_rate_hz\": " << k.tick_rate_hz << ",\n"
      << "    \"idle_task_stack_size\": " << k.idle_task_stack_size << ",\n"
      << "    \"interrupt_stack_size\": " << k.interrupt_stack_size << ",\n"
      << "    \"enable_smp\": " << b(k.enable_smp) << ",\n"
      << "    \"enable_preemption\": " << b(k.enable_preemption) << ",\n"
      << "    \"enable_time_slice\": " << b(k.enable_time_slice) << ",\n"
      << "    \"time_slice_ticks\": " << k.time_slice_ticks << ",\n"
      << "    \"enable_priority_inheritance\": " << b(k.enable_priority_inheritance) << ",\n"
      << "    \"enable_stack_checking\": " << b(k.enable_stack_checking) << ",\n"
      << "    \"enable_profiling\": " << b(k.enable_profiling) << "\n"
      << "  }\n"
      << "}\n";
    return o.str();
}

void ConfigLoader::merge(Config& base, const Config& override) {
    if (override.arch != arch::ArchId::INVALID) {
        base.arch = override.arch;
        base.arch_name = arch_to_string(override.arch);
    }
    if (!override.cpu_model.empty()) base.cpu_model = override.cpu_model;
    if (!override.bsp_name.empty()) base.bsp_name = override.bsp_name;
    if (override.num_cores > 0) base.num_cores = override.num_cores;
    if (override.cpu_freq_hz > 0) base.cpu_freq_hz = override.cpu_freq_hz;
    if (override.memory_size > 0) base.memory_size = override.memory_size;
    if (!override.kernel_image.empty()) base.kernel_image = override.kernel_image;
    if (!override.dtb_file.empty()) base.dtb_file = override.dtb_file;
    if (!override.initrd_file.empty()) base.initrd_file = override.initrd_file;
    if (override.max_cycles > 0) base.max_cycles = override.max_cycles;
    if (override.max_instructions > 0) base.max_instructions = override.max_instructions;
    base.trace_enabled = override.trace_enabled;
    if (override.trace_format != core::TraceFormat::TEXT) base.trace_format = override.trace_format;
    if (!override.trace_output.empty()) base.trace_output = override.trace_output;
    base.gdb_server = override.gdb_server;
    if (override.gdb_port > 0) base.gdb_port = override.gdb_port;
    base.verbose = override.verbose;
    base.cycle_accurate = override.cycle_accurate;
}

Config ConfigLoader::get_default_config(arch::ArchId arch) {
    Config config;
    config.arch = arch;
    config.arch_name = arch_to_string(arch);

    switch (arch) {
    case arch::ArchId::AARCH64:
        config.cpu_model = "cortex-a72";
        config.bsp_name = "qemu-virt";
        config.timing_model = core::CPUModel::CORTEX_A72;
        break;
    case arch::ArchId::PPC32:
        config.cpu_model = "ppc440";
        config.bsp_name = "qemu-ppc";
        config.timing_model = core::CPUModel::PPC_440;
        break;
    case arch::ArchId::PPC64:
        config.cpu_model = "power9";
        config.bsp_name = "qemu-ppc64";
        config.timing_model = core::CPUModel::POWER9;
        break;
    case arch::ArchId::X86_64:
        config.cpu_model = "skylake";
        config.bsp_name = "qemu-x86";
        config.timing_model = core::CPUModel::SKYLAKE;
        break;
    default:
        break;
    }

    config.num_cores = 1;
    config.cpu_freq_hz = 1000000000; // 1 GHz
    config.memory_size = 0x40000000; // 1 GB
    config.max_cycles = 0;
    config.max_instructions = 0;
    config.trace_enabled = false;
    config.trace_format = core::TraceFormat::TEXT;
    config.gdb_server = false;
    config.gdb_port = 1234;
    config.verbose = 0;
    config.cycle_accurate = true;
    config.kernel_config = rtos::KernelConfig{};

    apply_bsp_defaults(config);
    return config;
}

Config ConfigLoader::get_bsp_defaults(const std::string& bsp_name) {
    arch::ArchId a = arch_for_bsp(bsp_name);
    Config config = get_default_config(a == arch::ArchId::INVALID ? arch::ArchId::AARCH64 : a);
    config.bsp_name = bsp_name;
    apply_bsp_defaults(config);
    return config;
}

// ---------------------------------------------------------------------------
// Config validation
// ---------------------------------------------------------------------------

bool Config::validate() const {
    bool ok = true;
    auto err = [&ok](const std::string& msg) {
        std::cerr << "Config error: " << msg << std::endl;
        ok = false;
    };

    if (arch == arch::ArchId::INVALID) err("architecture is not set");
    if (num_cores == 0 || num_cores > 256) err("cores must be between 1 and 256");
    if (cpu_freq_hz == 0) err("freq must be non-zero");
    if (memory_size == 0) err("memory size must be non-zero");
    if (memory_base + memory_size < memory_base) err("memory range wraps around the address space");
    if (kernel_config.tick_rate_hz == 0) err("kernel_config.tick_rate_hz must be non-zero");
    else if (kernel_config.tick_rate_hz > cpu_freq_hz) err("kernel_config.tick_rate_hz exceeds the CPU frequency");
    if (trace_sampling_rate < 0.0 || trace_sampling_rate > 1.0) err("trace_sampling_rate must be within [0, 1]");
    if (bsp_name.empty()) err("bsp is not set");
    return ok;
}

} // namespace rtos_sim::sim

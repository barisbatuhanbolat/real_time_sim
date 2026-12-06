#pragma once

#include "sim/config.hpp"
#include <string>
#include <optional>
#include <utility>
#include <vector>

namespace rtos_sim::sim {

class ConfigLoader {
public:
    // Load configuration from file (JSON, YAML, or INI)
    static bool load(const std::string& path, Config& config);

    // Save configuration to file (JSON)
    static bool save(const std::string& path, const Config& config);

    // Load from JSON string
    static bool load_from_json(const std::string& json, Config& config);

    // Convert to JSON string
    static std::string to_json(const Config& config);

    // Merge configurations (later overrides earlier)
    static void merge(Config& base, const Config& override);

    // Get default configuration for architecture
    static Config get_default_config(arch::ArchId arch);

    // Get default configuration for BSP
    static Config get_bsp_defaults(const std::string& bsp_name);

    // Apply one setting. Nested keys use dots: "kernel_config.tick_rate_hz",
    // "bsp_config.<name>". Numbers accept decimal or 0x-hex. Returns false (and
    // prints why) for unknown keys or malformed values.
    static bool apply_setting(const std::string& key, const std::string& value, Config& config);

    // Re-derive the memory layout / load addresses for config.bsp_name
    static void apply_bsp_defaults(Config& config);

    // Architecture implied by a BSP name (INVALID if unknown)
    static arch::ArchId arch_for_bsp(const std::string& bsp_name);
    static arch::ArchId parse_arch(const std::string& name);
    static const char* arch_to_string(arch::ArchId arch);

private:
    using KeyValues = std::vector<std::pair<std::string, std::string>>;

    static bool load_json(const std::string& path, Config& config);
    static bool load_yaml(const std::string& path, Config& config);
    static bool load_ini(const std::string& path, Config& config);

    // Defaults for the chosen arch/BSP, then every key in file order
    static bool apply_all(const KeyValues& kv, Config& config);
};

} // namespace rtos_sim::sim

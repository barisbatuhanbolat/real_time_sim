#pragma once

#include "bsps/bsp_base.hpp"
#include "sim/config.hpp"
#include <memory>
#include <string>
#include <map>

namespace rtos_sim::sim {

class BSPLoader {
public:
    // Load a BSP by name with configuration
    static std::unique_ptr<bsps::BSPBase> load_bsp(const std::string& name, const std::map<std::string, std::string>& config);

    // List available BSPs for an architecture
    static std::vector<std::string> list_bsps(arch::ArchId arch = arch::ArchId::INVALID);

    // Get BSP information
    static std::string get_bsp_description(const std::string& name);

    // Register custom BSP
    static void register_bsp(const std::string& name, bsps::BSPFactory::CreatorFunc creator, arch::ArchId arch);

    // Create BSP from device tree
    static std::unique_ptr<bsps::BSPBase> create_from_dtb(const std::vector<uint8_t>& dtb_data);

    // QEMU-specific BSP creation
    static std::unique_ptr<bsps::BSPBase> create_qemu_bsp(const std::string& machine_type, const std::string& cpu_model, const Config& config);

private:
    static void register_builtins();
    static bsps::BoardConfig create_board_config(const std::string& bsp_name, const std::map<std::string, std::string>& config);
};

} // namespace rtos_sim::sim
#include "sim/bsp_loader.hpp"
#include "bsps/bsp_base.hpp"
#include "bsps/qemu/qemu_bsp.hpp"
#include "bsps/generic/bsp_base.hpp"
#include <iostream>
#include <memory>
#include <stdexcept>

namespace rtos_sim::sim {

std::unique_ptr<bsps::BSPBase> BSPLoader::load_bsp(const std::string& name, const std::map<std::string, std::string>& config) {
    register_builtins();
    bsps::BoardConfig board_config = create_board_config(name, config);

    if (auto bsp = bsps::BSPFactory::instance().create_bsp(name, board_config)) {
        return bsp;
    }
    if (name == "virt") {
        return std::make_unique<bsps::QEMUBSP>(board_config, "virt",
                                               board_config.cpu_type.empty() ? "cortex-a72" : board_config.cpu_type);
    }
    return nullptr;
}

std::vector<std::string> BSPLoader::list_bsps(arch::ArchId arch) {
    register_builtins();
    return bsps::BSPFactory::instance().list_bsps(arch);
}

std::string BSPLoader::get_bsp_description(const std::string& name) {
    for (const auto& bsp_name : list_bsps()) {
        if (bsp_name == name) return "BSP: " + name;
    }
    return "Unknown BSP";
}

void BSPLoader::register_bsp(const std::string& name, bsps::BSPFactory::CreatorFunc creator, arch::ArchId arch) {
    register_builtins(); // so a custom BSP can replace a built-in of the same name
    bsps::BSPFactory::instance().register_bsp(name, std::move(creator), arch);
}

std::unique_ptr<bsps::BSPBase> BSPLoader::create_from_dtb(const std::vector<uint8_t>& dtb_data) {
    bsps::BoardConfig config;
    config.name = "dtb-board";
    return std::make_unique<bsps::GenericBSP>(config);
}

std::unique_ptr<bsps::BSPBase> BSPLoader::create_qemu_bsp(const std::string& machine_type, const std::string& cpu_model, const Config& config) {
    bsps::BoardConfig board_config;
    board_config.name = "qemu-" + machine_type;
    board_config.cpu_type = cpu_model.empty() ? config.cpu_model : cpu_model;
    board_config.cpu_count = config.num_cores > 0 ? config.num_cores : 1;
    board_config.cpu_freq_hz = config.cpu_freq_hz > 0 ? config.cpu_freq_hz : 1000000000;
    board_config.memory_size = config.memory_size > 0 ? config.memory_size : 0x40000000;
    board_config.memory_base = config.memory_base;
    board_config.kernel_cmdline = config.kernel_cmdline;

    return std::make_unique<bsps::QEMUBSP>(board_config, machine_type, board_config.cpu_type);
}

bsps::BoardConfig BSPLoader::create_board_config(const std::string& bsp_name, const std::map<std::string, std::string>& config) {
    bsps::BoardConfig board_config;
    board_config.name = bsp_name;

    for (const auto& [key, value] : config) {
        try {
            // Base 0: accepts decimal and 0x-hex
            if (key == "cpu_type") board_config.cpu_type = value;
            else if (key == "cpu_count") board_config.cpu_count = static_cast<uint32_t>(std::stoul(value, nullptr, 0));
            else if (key == "cpu_freq") board_config.cpu_freq_hz = std::stoull(value, nullptr, 0);
            else if (key == "memory_size") board_config.memory_size = std::stoull(value, nullptr, 0);
            else if (key == "memory_base") board_config.memory_base = std::stoull(value, nullptr, 0);
            else if (key == "dtb_path") board_config.dtb_path = value;
            else if (key == "kernel_cmdline") board_config.kernel_cmdline = value;
            else board_config.firmware_env[key] = value;
        } catch (const std::exception&) {
            std::cerr << "Warning: invalid BSP setting " << key << "=" << value << " ignored" << std::endl;
        }
    }
    return board_config;
}

void BSPLoader::register_builtins() {
    bsps::BSPFactory::register_builtins(); // idempotent
}

} // namespace rtos_sim::sim

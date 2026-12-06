#include "sim/bsp_loader.hpp"
#include "bsps/bsp_base.hpp"
#include "bsps/qemu/qemu_bsp.hpp"
#include "bsps/generic/bsp_base.hpp"
#include <memory>

namespace rtos_sim::sim {

std::unique_ptr<bsps::BSPBase> BSPLoader::load_bsp(const std::string& name, const std::map<std::string, std::string>& config) {
    bsps::BoardConfig board_config = create_board_config(name, config);

    // Try to create from factory
    auto bsp = bsps::BSPFactory::instance().create_bsp(name, board_config);
    if (bsp) {
        return bsp;
    }

    // Fallback to built-in BSPs
    if (name == "qemu-virt" || name == "virt") {
        return create_qemu_bsp("virt", board_config.cpu_type, Config{});
    }

    if (name == "generic") {
        return std::make_unique<bsps::GenericBSP>(board_config);
    }

    return nullptr;
}

std::vector<std::string> BSPLoader::list_bsps(arch::ArchId arch) {
    return bsps::BSPFactory::instance().list_bsps(arch);
}

std::string BSPLoader::get_bsp_description(const std::string& name) {
    auto bsps = bsps::BSPFactory::instance().list_bsps();
    for (const auto& bsp_name : bsps) {
        if (bsp_name == name) {
            return "BSP: " + name;
        }
    }
    return "Unknown BSP";
}

void BSPLoader::register_bsp(const std::string& name, bsps::BSPFactory::CreatorFunc creator, arch::ArchId arch) {
    bsps::BSPFactory::instance().register_bsp(name, creator, arch);
}

std::unique_ptr<bsps::BSPBase> BSPLoader::create_from_dtb(const std::vector<uint8_t>& dtb_data) {
    // Parse DTB and create appropriate BSP
    // For now, return a generic BSP
    bsps::BoardConfig config;
    config.name = "dtb-board";
    return std::make_unique<bsps::GenericBSP>(config);
}

std::unique_ptr<bsps::BSPBase> BSPLoader::create_qemu_bsp(const std::string& machine_type, const std::string& cpu_model, const Config& config) {
    bsps::BoardConfig board_config;
    board_config.name = "qemu-" + machine_type;
    board_config.cpu_type = cpu_model.empty() ? "cortex-a72" : cpu_model;
    board_config.cpu_count = config.num_cores > 0 ? config.num_cores : 1;
    board_config.cpu_freq_hz = config.cpu_freq_hz > 0 ? config.cpu_freq_hz : 1000000000;
    board_config.memory_size = config.memory_size > 0 ? config.memory_size : 0x40000000;
    board_config.memory_base = config.memory_base;

    return std::make_unique<bsps::QEMUBSP>(board_config, machine_type, cpu_model);
}

bsps::BoardConfig BSPLoader::create_board_config(const std::string& bsp_name, const std::map<std::string, std::string>& config) {
    bsps::BoardConfig board_config;
    board_config.name = bsp_name;

    // Parse config map
    for (const auto& [key, value] : config) {
        if (key == "cpu_type") board_config.cpu_type = value;
        else if (key == "cpu_count") board_config.cpu_count = std::stoul(value);
        else if (key == "cpu_freq") board_config.cpu_freq_hz = std::stoull(value);
        else if (key == "memory_size") board_config.memory_size = std::stoull(value);
        else if (key == "memory_base") board_config.memory_base = std::stoull(value);
        else if (key == "dtb_path") board_config.dtb_path = value;
        else if (key == "kernel_cmdline") board_config.kernel_cmdline = value;
        else {
            board_config.firmware_env[key] = value;
        }
    }

    return board_config;
}

void BSPLoader::register_builtins() {
    // Register built-in BSPs
    register_bsp("generic", [](const bsps::BoardConfig& config) {
        return std::make_unique<bsps::GenericBSP>(config);
    }, arch::ArchId::AARCH64);

    register_bsp("qemu-virt", [](const bsps::BoardConfig& config) {
        return std::make_unique<bsps::QEMUBSP>(config, "virt", "cortex-a72");
    }, arch::ArchId::AARCH64);

    register_bsp("qemu-raspi3", [](const bsps::BoardConfig& config) {
        return std::make_unique<bsps::QEMUBSP>(config, "raspi3", "cortex-a53");
    }, arch::ArchId::AARCH64);

    register_bsp("qemu-ppc", [](const bsps::BoardConfig& config) {
        return std::make_unique<bsps::QEMUBSP>(config, "ppc", "ppc440");
    }, arch::ArchId::PPC32);

    register_bsp("qemu-ppc64", [](const bsps::BoardConfig& config) {
        return std::make_unique<bsps::QEMUBSP>(config, "ppc64", "power9");
    }, arch::ArchId::PPC64);

    register_bsp("qemu-x86", [](const bsps::BoardConfig& config) {
        return std::make_unique<bsps::QEMUBSP>(config, "pc", "skylake");
    }, arch::ArchId::X86_64);
}

} // namespace rtos_sim::sim
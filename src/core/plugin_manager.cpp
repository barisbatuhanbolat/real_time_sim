#include "core/plugin_manager.hpp"
#include <filesystem>
#include <dlfcn.h>

namespace rtos_sim::core {

PluginManager::~PluginManager() {
    shutdown_all();
    for (auto& [name, plugin] : plugins_) {
        if (plugin.handle) {
            dlclose(plugin.handle);
        }
    }
}

bool PluginManager::load_plugin(const std::filesystem::path& path) {
    void* handle = dlopen(path.c_str(), RTLD_LAZY);
    if (!handle) {
        // Try with .so/.dll extension
        return false;
    }

    // Get plugin info
    using GetInfoFunc = const PluginInfo* (*)();
    auto get_info = reinterpret_cast<GetInfoFunc>(dlsym(handle, "rtos_sim_plugin_get_info"));
    if (!get_info) {
        dlclose(handle);
        return false;
    }

    const PluginInfo* info = get_info();
    if (!info) {
        dlclose(handle);
        return false;
    }

    // Check API version
    using GetVersionFunc = uint32_t (*)();
    auto get_version = reinterpret_cast<GetVersionFunc>(dlsym(handle, "rtos_sim_plugin_api_version"));
    if (get_version && get_version() != RTOS_SIM_PLUGIN_API_VERSION) {
        dlclose(handle);
        return false;
    }

    // Create plugin instance
    using CreateFunc = IPlugin* (*)();
    auto create = reinterpret_cast<CreateFunc>(dlsym(handle, "rtos_sim_plugin_create"));
    if (!create) {
        dlclose(handle);
        return false;
    }

    IPlugin* plugin = create();
    if (!plugin) {
        dlclose(handle);
        return false;
    }

    // Initialize
    if (!plugin->initialize(nullptr)) {
        using DestroyFunc = void (*)(IPlugin*);
        auto destroy = reinterpret_cast<DestroyFunc>(dlsym(handle, "rtos_sim_plugin_destroy"));
        if (destroy) destroy(plugin);
        dlclose(handle);
        return false;
    }

    // Store
    LoadedPlugin loaded;
    loaded.handle = handle;
    loaded.plugin.reset(plugin);
    loaded.info = *info;
    loaded.path = path;

    plugins_[info->name] = std::move(loaded);

    // Register by type
    switch (info->type) {
        case PluginType::ARCH_BACKEND:
            arch_plugins_[static_cast<arch::ArchId>(0)] = info->name; // Would need proper mapping
            break;
        case PluginType::BSP:
            bsp_plugins_[info->name] = info->name;
            break;
        case PluginType::DEVICE_MODEL:
            device_plugins_[info->name] = info->name;
            break;
        case PluginType::RTOS_KERNEL:
            kernel_plugin_ = info->name;
            break;
        default:
            break;
    }

    return true;
}

size_t PluginManager::load_plugins_from_directory(const std::filesystem::path& dir) {
    size_t count = 0;
    if (!std::filesystem::exists(dir)) return 0;

    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        if (entry.is_regular_file()) {
            std::string ext = entry.path().extension().string();
            if (ext == ".so" || ext == ".dll" || ext == ".dylib") {
                if (load_plugin(entry.path())) {
                    count++;
                }
            }
        }
    }
    return count;
}

bool PluginManager::unload_plugin(const std::string& name) {
    auto it = plugins_.find(name);
    if (it == plugins_.end()) return false;

    it->second.plugin->shutdown();

    using DestroyFunc = void (*)(IPlugin*);
    auto destroy = reinterpret_cast<DestroyFunc>(dlsym(it->second.handle, "rtos_sim_plugin_destroy"));
    if (destroy) {
        destroy(it->second.plugin.release());
    }

    dlclose(it->second.handle);
    plugins_.erase(it);
    return true;
}

IPlugin* PluginManager::get_plugin(const std::string& name) {
    auto it = plugins_.find(name);
    return it != plugins_.end() ? it->second.plugin.get() : nullptr;
}

std::vector<IPlugin*> PluginManager::get_plugins_by_type(PluginType type) {
    std::vector<IPlugin*> result;
    for (auto& [name, loaded] : plugins_) {
        if (loaded.info.type == type) {
            result.push_back(loaded.plugin.get());
        }
    }
    return result;
}

IArchPlugin* PluginManager::get_arch_plugin(arch::ArchId arch) {
    auto it = arch_plugins_.find(arch);
    if (it != arch_plugins_.end()) {
        return dynamic_cast<IArchPlugin*>(get_plugin(it->second));
    }
    return nullptr;
}

IBSPPlugin* PluginManager::get_bsp_plugin(const std::string& board_name) {
    auto it = bsp_plugins_.find(board_name);
    if (it != bsp_plugins_.end()) {
        return dynamic_cast<IBSPPlugin*>(get_plugin(it->second));
    }
    return nullptr;
}

IDevicePlugin* PluginManager::get_device_plugin(const std::string& device_type) {
    auto it = device_plugins_.find(device_type);
    if (it != device_plugins_.end()) {
        return dynamic_cast<IDevicePlugin*>(get_plugin(it->second));
    }
    return nullptr;
}

IKernelPlugin* PluginManager::get_kernel_plugin() {
    if (!kernel_plugin_.empty()) {
        return dynamic_cast<IKernelPlugin*>(get_plugin(kernel_plugin_));
    }
    return nullptr;
}

bool PluginManager::initialize_all(void* simulator_context) {
    for (auto& [name, loaded] : plugins_) {
        if (!loaded.plugin->initialize(simulator_context)) {
            return false;
        }
    }
    return true;
}

void PluginManager::shutdown_all() {
    for (auto& [name, loaded] : plugins_) {
        loaded.plugin->shutdown();
    }
}

std::vector<PluginInfo> PluginManager::list_plugins() const {
    std::vector<PluginInfo> result;
    for (const auto& [name, loaded] : plugins_) {
        result.push_back(loaded.info);
    }
    return result;
}

} // namespace rtos_sim::core
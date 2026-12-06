#pragma once

#include "cpu_state.hpp"
#include "memory.hpp"
#include <cstdint>
#include <string>
#include <vector>
#include <memory>
#include <unordered_map>
#include <functional>
#include <filesystem>
#include <dlfcn.h>

namespace rtos_sim::core {

// Forward declarations
template<arch::ArchId> class InstructionDecoder;
class TimingModel;
class CPUContext;
class MemoryInterface;

// Plugin types
enum class PluginType : uint8_t {
    ARCH_BACKEND     = 0, // CPU architecture implementation
    BSP              = 1, // Board Support Package
    DEVICE_MODEL     = 2, // Peripheral device model
    RTOS_KERNEL      = 3, // RTOS kernel implementation
    TRACER           = 4, // Trace output plugin
    DEBUGGER         = 5, // Debugger interface (GDB, etc.)
    PROFILER         = 6, // Performance profiler
    VISUALIZER       = 7, // GUI visualization
    CUSTOM           = 0xFF,
};

// Plugin metadata
struct PluginInfo {
    std::string name;
    std::string version;
    std::string author;
    std::string description;
    PluginType type = PluginType::CUSTOM;
    std::vector<std::string> dependencies; // Other plugin names required
    uint32_t api_version = 1;
    uint32_t abi_version = 1;
};

// Plugin interface base
class IPlugin {
public:
    virtual ~IPlugin() = default;

    virtual const PluginInfo& get_info() const = 0;

    // Lifecycle
    virtual bool initialize(void* simulator_context) = 0;
    virtual void shutdown() = 0;

    // Configuration
    virtual bool configure(const std::string& json_config) = 0;
    virtual std::string get_config_schema() const = 0;
};

// Architecture backend plugin
class IArchPlugin : public IPlugin {
public:
    virtual std::unique_ptr<CPUContext> create_context(uint32_t core_id) = 0;
    virtual std::unique_ptr<InstructionDecoder<arch::ArchId::AARCH64>> create_decoder_aarch64() = 0;
    virtual std::unique_ptr<InstructionDecoder<arch::ArchId::PPC32>> create_decoder_ppc32() = 0;
    virtual std::unique_ptr<InstructionDecoder<arch::ArchId::PPC64>> create_decoder_ppc64() = 0;
    virtual std::unique_ptr<InstructionDecoder<arch::ArchId::X86_64>> create_decoder_x86_64() = 0;
    virtual std::unique_ptr<TimingModel> create_timing_model() = 0;
    virtual arch::ArchId get_arch_id() const = 0;
};

// BSP plugin
class IBSPPlugin : public IPlugin {
public:
    virtual bool probe_hardware(core::MemoryInterface* memory) = 0;
    virtual void initialize_hardware(core::MemoryInterface* memory, core::CPUContext* ctx) = 0;
    virtual void reset_hardware(core::MemoryInterface* memory, core::CPUContext* ctx) = 0;
    virtual const char* get_board_name() const = 0;
    virtual const char* get_board_revision() const = 0;
    virtual std::vector<core::MemRegion> get_memory_map() const = 0;
    virtual std::vector<core::MemRegion> get_device_regions() const = 0;
};

// Device model plugin
class IDevicePlugin : public IPlugin {
public:
    virtual std::unique_ptr<core::Device> create_device(const std::string& instance_name, const std::string& config) = 0;
    virtual const char* get_device_type() const = 0;
    virtual uint32_t get_max_instances() const = 0;
};

// RTOS kernel plugin
class IKernelPlugin : public IPlugin {
public:
    virtual bool initialize_kernel(core::CPUContext* ctx, core::MemoryInterface* memory) = 0;
    virtual void shutdown_kernel() = 0;
    virtual uint32_t create_task(const char* name, void (*entry)(void*), void* arg, uint32_t priority, size_t stack_size) = 0;
    virtual void delete_task(uint32_t task_id) = 0;
    virtual void start_scheduler() = 0;
    virtual void yield() = 0;
    virtual uint32_t get_current_task() const = 0;
};

// Plugin manager
class PluginManager {
public:
    PluginManager() = default;
    ~PluginManager();

    // Load a plugin from a shared library
    bool load_plugin(const std::filesystem::path& path);

    // Load all plugins from a directory
    size_t load_plugins_from_directory(const std::filesystem::path& dir);

    // Unload a plugin by name
    bool unload_plugin(const std::string& name);

    // Get plugin by name
    IPlugin* get_plugin(const std::string& name);

    // Get all plugins of a type
    std::vector<IPlugin*> get_plugins_by_type(PluginType type);

    // Get architecture plugin
    IArchPlugin* get_arch_plugin(arch::ArchId arch);

    // Get BSP plugin for a board
    IBSPPlugin* get_bsp_plugin(const std::string& board_name);

    // Get device plugin
    IDevicePlugin* get_device_plugin(const std::string& device_type);

    // Get kernel plugin
    IKernelPlugin* get_kernel_plugin();

    // Initialize all plugins
    bool initialize_all(void* simulator_context);

    // Shutdown all plugins
    void shutdown_all();

    // List loaded plugins
    std::vector<PluginInfo> list_plugins() const;

private:
    struct LoadedPlugin {
        void* handle = nullptr;
        std::unique_ptr<IPlugin> plugin;
        PluginInfo info;
        std::filesystem::path path;
    };

    std::unordered_map<std::string, LoadedPlugin> plugins_;
    std::unordered_map<arch::ArchId, std::string> arch_plugins_;
    std::unordered_map<std::string, std::string> bsp_plugins_;
    std::unordered_map<std::string, std::string> device_plugins_;
    std::string kernel_plugin_;

    // Plugin entry point symbols
    static constexpr const char* PLUGIN_CREATE_FUNC = "rtos_sim_plugin_create";
    static constexpr const char* PLUGIN_DESTROY_FUNC = "rtos_sim_plugin_destroy";
    static constexpr const char* PLUGIN_GET_INFO_FUNC = "rtos_sim_plugin_get_info";
    static constexpr const char* PLUGIN_API_VERSION = "RTOS_SIM_PLUGIN_API_VERSION";
};

// Plugin API version
#define RTOS_SIM_PLUGIN_API_VERSION 1

// Plugin export macros
#ifdef _WIN32
#define PLUGIN_EXPORT __declspec(dllexport)
#else
#define PLUGIN_EXPORT __attribute__((visibility("default")))
#endif

#define RTOS_SIM_PLUGIN_CREATE(PluginClass) \
    extern "C" PLUGIN_EXPORT IPlugin* rtos_sim_plugin_create() { \
        return new PluginClass(); \
    } \
    extern "C" PLUGIN_EXPORT void rtos_sim_plugin_destroy(IPlugin* plugin) { \
        delete plugin; \
    } \
    extern "C" PLUGIN_EXPORT const PluginInfo* rtos_sim_plugin_get_info() { \
        static PluginClass instance; \
        return &instance.get_info(); \
    } \
    extern "C" PLUGIN_EXPORT uint32_t rtos_sim_plugin_api_version() { \
        return RTOS_SIM_PLUGIN_API_VERSION; \
    }

} // namespace rtos_sim::core
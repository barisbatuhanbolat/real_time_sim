cmake_minimum_required(VERSION 3.20)
project(rtos_sim VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build configuration
option(BUILD_TESTS "Build unit tests" ON)
option(BUILD_QEMU_INTEGRATION "Enable QEMU co-simulation" ON)
option(ENABLE_CYCLE_ACCURATE "Enable cycle-accurate timing model" ON)
option(ENABLE_JIT "Enable JIT compilation (experimental)" OFF)
option(ARCH_AARCH64 "Build AArch64 backend" ON)
option(ARCH_PPC32 "Build PowerPC 32-bit backend" ON)
option(ARCH_PPC64 "Build PowerPC 64-bit backend" ON)
option(ARCH_X86_64 "Build x86_64 backend" ON)

# Compiler warnings
if(MSVC)
    add_compile_options(/W4 /WX /permissive-)
else()
    add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wno-unused-parameter)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Optimization for simulator core
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    if(MSVC)
        add_compile_options(/O2 /Ob2 /fp:fast)
    else()
        add_compile_options(-O3 -march=native -fomit-frame-pointer)
    endif()
    # Link-time optimization through CMake, which also selects gcc-ar/gcc-ranlib
    # for the static libraries (plain -flto with ar breaks the link)
    include(CheckIPOSupported)
    check_ipo_supported(RESULT ipo_supported OUTPUT ipo_error)
    if(ipo_supported)
        set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
    else()
        message(STATUS "LTO not available: ${ipo_error}")
    endif()
endif()

if(NOT ARCH_AARCH64)
    message(FATAL_ERROR "ARCH_AARCH64 is required: it is the only CPU backend that executes code")
endif()

# Include directories
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# Core simulator library
add_library(rtos_sim_core STATIC
    src/core/simulator.cpp
    src/core/memory.cpp
    src/core/cpu_state.cpp
    src/core/instruction_decoder.cpp
    src/core/timing_model.cpp
    src/core/event_queue.cpp
    src/core/host_waiter.cpp
    src/core/serial_console.cpp
    src/core/tracer.cpp
    src/core/plugin_manager.cpp
)

# Emulated Ethernet: NIC models and host network backends (shared by the boards)
add_library(rtos_sim_net STATIC
    src/net/net_backend.cpp
    src/net/net_user.cpp
    src/net/net_tap.cpp
    src/net/nic.cpp
    src/net/e1000.cpp
    src/net/igb.cpp
)
find_package(Threads REQUIRED)
target_link_libraries(rtos_sim_net PUBLIC Threads::Threads)
if(CYGWIN OR WIN32)
    target_link_libraries(rtos_sim_net PUBLIC iphlpapi)
endif()

# Architecture backends
if(ARCH_AARCH64)
    add_library(rtos_sim_arch_aarch64 STATIC
        src/arch/aarch64/cpu_state.cpp
        src/arch/aarch64/instruction_decoder.cpp
        src/arch/aarch64/instruction_executor.cpp
        src/arch/aarch64/registers.cpp
        src/arch/aarch64/mmu.cpp
        src/arch/aarch64/exception.cpp
        src/arch/aarch64/timing.cpp
        # virt board system model (GzIS qemu_arm images)
        src/arch/aarch64/a64_decode.cpp
        src/arch/aarch64/a64_fp.cpp
        src/arch/aarch64/a64_system.cpp
        src/arch/aarch64/a64_devices.cpp
        src/arch/aarch64/a64_machine.cpp
        src/arch/aarch64/a64_netc.cpp
        src/arch/aarch64/a64_runner.cpp
    )
    target_link_libraries(rtos_sim_arch_aarch64 PUBLIC rtos_sim_core rtos_sim_net)
endif()

if(ARCH_PPC32)
    add_library(rtos_sim_arch_ppc32 STATIC
        src/arch/ppc32/cpu_state.cpp
        src/arch/ppc32/instruction_decoder.cpp
        src/arch/ppc32/instruction_executor.cpp
        src/arch/ppc32/registers.cpp
        src/arch/ppc32/mmu.cpp
        src/arch/ppc32/exception.cpp
        src/arch/ppc32/timing.cpp
    )
    target_link_libraries(rtos_sim_arch_ppc32 PUBLIC rtos_sim_core)
endif()

if(ARCH_PPC64)
    add_library(rtos_sim_arch_ppc64 STATIC
        src/arch/ppc64/cpu_state.cpp
        src/arch/ppc64/instruction_decoder.cpp
        src/arch/ppc64/instruction_executor.cpp
        src/arch/ppc64/registers.cpp
        src/arch/ppc64/mmu.cpp
        src/arch/ppc64/exception.cpp
        src/arch/ppc64/timing.cpp
        # T2080RDB board system model (GzIS t2080rdb images)
        src/arch/ppc64/p64_decode.cpp
        src/arch/ppc64/p64_fp.cpp
        src/arch/ppc64/p64_system.cpp
        src/arch/ppc64/p64_devices.cpp
        src/arch/ppc64/p64_fman.cpp
        src/arch/ppc64/p64_machine.cpp
        src/arch/ppc64/p64_runner.cpp
    )
    target_link_libraries(rtos_sim_arch_ppc64 PUBLIC rtos_sim_core rtos_sim_net)
endif()

if(ARCH_X86_64)
    add_library(rtos_sim_arch_x86_64 STATIC
        src/arch/x86_64/cpu_state.cpp
        src/arch/x86_64/instruction_decoder.cpp
        src/arch/x86_64/instruction_executor.cpp
        src/arch/x86_64/registers.cpp
        src/arch/x86_64/mmu.cpp
        src/arch/x86_64/exception.cpp
        src/arch/x86_64/timing.cpp
        src/arch/x86_64/x86_ahci.cpp
        src/arch/x86_64/x86_decoder.cpp
        src/arch/x86_64/x86_devices.cpp
        src/arch/x86_64/x86_exec_int.cpp
        src/arch/x86_64/x86_exec_sse.cpp
        src/arch/x86_64/x86_exec_sys.cpp
        src/arch/x86_64/x86_exec_x87.cpp
        src/arch/x86_64/x86_machine.cpp
        src/arch/x86_64/x86_mmu.cpp
        src/arch/x86_64/x86_nic.cpp
        src/arch/x86_64/x86_runner.cpp
    )
    target_link_libraries(rtos_sim_arch_x86_64 PUBLIC rtos_sim_core rtos_sim_net)
endif()

# RTOS kernel
add_library(rtos_sim_rtos STATIC
    src/rtos/kernel.cpp
    src/rtos/task.cpp
    src/rtos/scheduler.cpp
    src/rtos/ipc.cpp
    src/rtos/memory_pool.cpp
    src/rtos/timer.cpp
    src/rtos/interrupt.cpp
    src/rtos/device_driver.cpp
)
target_link_libraries(rtos_sim_rtos PUBLIC rtos_sim_core)

# The simulator core drives the kernel model, the BSPs and the CPU backends
target_link_libraries(rtos_sim_core PUBLIC rtos_sim_rtos rtos_sim_bsps rtos_sim_arch_aarch64)

# BSP framework
add_library(rtos_sim_bsps STATIC
    src/bsps/generic/bsp_base.cpp
    src/bsps/generic/device_tree.cpp
    src/bsps/generic/board_config.cpp
    src/bsps/qemu/qemu_bsp.cpp
    src/bsps/qemu/qemu_machine.cpp
)
target_link_libraries(rtos_sim_bsps PUBLIC rtos_sim_core rtos_sim_rtos)

# QEMU integration
if(BUILD_QEMU_INTEGRATION)
    add_library(rtos_sim_qemu STATIC
        src/qemu/qemu_interface.cpp
        src/qemu/qemu_monitor.cpp
        src/qemu/qemu_cosim.cpp
        src/qemu/gdb_stub.cpp
    )
    target_link_libraries(rtos_sim_qemu PUBLIC rtos_sim_core rtos_sim_bsps)
endif()

# Front end: CLI, configuration and BSP loading (shared by the executable and the tests)
add_library(rtos_sim_frontend STATIC
    src/sim/cli.cpp
    src/sim/config_loader.cpp
    src/sim/bsp_loader.cpp
)
target_link_libraries(rtos_sim_frontend PUBLIC rtos_sim_core rtos_sim_rtos rtos_sim_bsps)

# Main simulator executable
add_executable(rtos_sim
    src/sim/main.cpp
)
target_link_libraries(rtos_sim
    PUBLIC rtos_sim_frontend rtos_sim_core rtos_sim_rtos rtos_sim_bsps
)

if(ARCH_AARCH64)
    target_link_libraries(rtos_sim PUBLIC rtos_sim_arch_aarch64)
endif()
if(ARCH_PPC32)
    target_link_libraries(rtos_sim PUBLIC rtos_sim_arch_ppc32)
endif()
if(ARCH_PPC64)
    target_link_libraries(rtos_sim PUBLIC rtos_sim_arch_ppc64)
endif()
if(ARCH_X86_64)
    target_link_libraries(rtos_sim PUBLIC rtos_sim_arch_x86_64)
endif()
if(BUILD_QEMU_INTEGRATION)
    target_link_libraries(rtos_sim PUBLIC rtos_sim_qemu)
endif()

# Tests
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Installation
install(TARGETS rtos_sim DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/rtos_sim FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp")
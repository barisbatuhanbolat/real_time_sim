#pragma once
// Entry point for AArch64 system simulation (GzIS qemu_arm BSP on QEMU's "virt" board).

#include "sim/config.hpp"

namespace rtos_sim::a64 {

// Boots config.kernel_image (GzIS .pack or AArch64 ELF64) on the virt board
// model and runs it until a limit, a guest power-off or Ctrl-C. Returns the exit code.
int run_system(const sim::Config& config);

} // namespace rtos_sim::a64

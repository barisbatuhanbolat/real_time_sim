#pragma once
// Entry point for PowerPC e6500 system simulation (GzIS t2080rdb BSP on the T2080RDB board).

#include "sim/config.hpp"

namespace rtos_sim::p64 {

// Boots config.kernel_image (GzIS .pack or PowerPC64 ELF64) on the T2080 model and
// runs it until a limit, a guest stop or Ctrl-C. Returns the exit code.
int run_system(const sim::Config& config);

} // namespace rtos_sim::p64

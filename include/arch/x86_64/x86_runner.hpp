#pragma once
// Entry point for x86-64 system simulation (GzIS qemu_x86 / desktopintel BSPs).

#include "sim/config.hpp"

namespace rtos_sim::x86 {

// Boots config.kernel_image (GzIS .pack or ELF64) on the PC platform model and
// runs it until a limit, a guest shutdown or Ctrl-C. Returns the exit code.
int run_system(const sim::Config& config);

// True if the board name selects the Intel desktop profile
bool is_desktop_board(const std::string& bsp_name);

} // namespace rtos_sim::x86

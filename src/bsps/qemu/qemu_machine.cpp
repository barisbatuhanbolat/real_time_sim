#include "bsps/qemu/qemu_bsp.hpp"

namespace rtos_sim::bsps {

QEMUBSPBase::QEMUBSPBase(const BoardConfig& config) : BSPBase(config) {}

QEMUBSPBase::~QEMUBSPBase() = default;

} // namespace rtos_sim::bsps

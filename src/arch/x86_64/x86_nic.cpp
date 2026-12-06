// PC glue for the network controller models.

#include "x86_nic.hpp"

#include <cstring>
#include <stdexcept>

namespace rtos_sim::x86 {

NicDevice::NicDevice(Machine& m, PciHost::Function* fn, const std::string& model, uint32_t gsi,
                     std::unique_ptr<net::Backend> backend, const uint8_t mac[6])
    : m_(m), fn_(fn), gsi_(gsi), backend_(std::move(backend)), io_(*this) {
    if (!net::nic_pci_info(model, info_)) throw std::invalid_argument("unknown network controller " + model);
    nic_ = net::create_nic(model, *this, *backend_, mac);
    const uint32_t mem_reg = 0x10 + 4u * static_cast<uint32_t>(info_.mmio_bar);
    const uint32_t io_reg = info_.io_bar >= 0 ? 0x10 + 4u * static_cast<uint32_t>(info_.io_bar) : 0;
    fn_->on_write = [this, mem_reg, io_reg](PciHost&, PciHost::Function&, uint32_t reg) {
        if (reg == 0x04 || (reg >= mem_reg && reg < mem_reg + 4) || (io_reg && reg >= io_reg && reg < io_reg + 4))
            bars_changed();
    };
    nic_->set_capture(&pcap_);
}

NicDevice::~NicDevice() = default;

void NicDevice::bars_changed() {
    const uint8_t cmd = fn_->cfg[0x04];
    uint32_t mem;
    std::memcpy(&mem, &fn_->cfg[0x10 + 4 * info_.mmio_bar], 4);
    mem &= ~0xFu;
    m_.remap_mmio(this, ((cmd & 2) && mem) ? mem : 0, info_.mmio_size);
    if (info_.io_bar >= 0) {
        uint32_t io;
        std::memcpy(&io, &fn_->cfg[0x10 + 4 * info_.io_bar], 4);
        io &= ~0x3u;
        io_base_ = ((cmd & 1) && io) ? io : 0;
        m_.remap_io(&io_, io_base_, info_.io_size);
    }
}

uint64_t NicDevice::read(Cpu*, uint64_t offset, int size) {
    const auto off = static_cast<uint32_t>(offset);
    if (size == 8) return nic_->read(off, 4) | static_cast<uint64_t>(nic_->read(off + 4, 4)) << 32;
    return nic_->read(off, size);
}

void NicDevice::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const auto off = static_cast<uint32_t>(offset);
    if (size == 8) {
        nic_->write(off, 4, static_cast<uint32_t>(value));
        nic_->write(off + 4, 4, static_cast<uint32_t>(value >> 32));
    } else {
        nic_->write(off, size, static_cast<uint32_t>(value));
    }
}

uint64_t NicDevice::next_event() const {
    const uint64_t ns = nic_->next_event_ns();
    return ns == UINT64_MAX ? UINT64_MAX : m_.ns_to_cycles(ns);
}

void NicDevice::advance(uint64_t now) { nic_->advance(m_.cycles_to_ns(now)); }

bool NicDevice::dma_read(uint64_t addr, void* dst, size_t n) { return m_.phys_read(addr, dst, n); }
bool NicDevice::dma_write(uint64_t addr, const void* src, size_t n) { return m_.phys_write(addr, src, n); }
void NicDevice::set_irq(bool level) { m_.set_pci_intx(gsi_, 1, level); }
uint64_t NicDevice::now_ns() const { return m_.cycles_to_ns(m_.now()); }

bool NicDevice::open_capture(const std::string& path, std::string& error) { return pcap_.open(path, error); }

} // namespace rtos_sim::x86

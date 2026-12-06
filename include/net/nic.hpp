#pragma once
// Network controller models and the interface between them and the board.
//
// A model is a PCI function: registers behind a memory BAR (and optionally an
// I/O BAR), descriptor rings in guest memory reached by DMA, one interrupt
// line, and timed work (auto-negotiation, frames arriving from the backend).
// Models are architecture neutral: the board supplies DMA, the interrupt line
// and simulated time through NicHost, and maps the BARs where the guest puts
// them.

#include "net/net_backend.hpp"

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

namespace rtos_sim::net {

// What the board provides to a NIC model
class NicHost {
public:
    virtual ~NicHost() = default;
    virtual bool dma_read(uint64_t addr, void* dst, size_t n) = 0;
    virtual bool dma_write(uint64_t addr, const void* src, size_t n) = 0;
    virtual void set_irq(bool level) = 0;
    virtual uint64_t now_ns() const = 0;
};

class Nic {
public:
    virtual ~Nic() = default;
    // memory BAR (registers)
    virtual uint32_t read(uint32_t offset, int size) = 0;
    virtual void write(uint32_t offset, int size, uint32_t value) = 0;
    // I/O BAR: IOADDR (0) / IODATA (4) window onto the registers
    virtual uint32_t io_read(uint32_t offset, int size) = 0;
    virtual void io_write(uint32_t offset, int size, uint32_t value) = 0;
    // timed work (absolute ns; 0 = now, UINT64_MAX = none)
    virtual uint64_t next_event_ns() const = 0;
    virtual void advance(uint64_t now_ns) = 0;

    virtual void set_capture(PcapWriter* p) = 0;
    virtual void print_statistics(std::FILE* out) const = 0;
};

// PCI identity and BAR layout of a model
struct NicPciInfo {
    const char* name = "";
    uint16_t vendor = 0, device = 0, subsys_vendor = 0, subsys_device = 0;
    uint32_t class_rev = 0;      // class code << 8 | revision
    int mmio_bar = 0;
    uint32_t mmio_size = 0;
    int io_bar = -1;             // -1: none
    uint32_t io_size = 0;
};

// Models: "e1000" (Intel 82540EM, QEMU's default NIC) and "igb" (Intel 82576).
bool nic_pci_info(const std::string& model, NicPciInfo& info);
std::unique_ptr<Nic> create_nic(const std::string& model, NicHost& host, Backend& backend, const uint8_t mac[6]);

} // namespace rtos_sim::net

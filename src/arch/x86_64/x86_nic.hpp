#pragma once
// Plugs a network controller model (src/net) into the PC: PCI function with
// a memory BAR and an I/O BAR, DMA to guest RAM, INTx on a shared GSI and the
// simulated clock.

#include "x86_devices.hpp"

#include "net/net_backend.hpp"
#include "net/nic.hpp"

#include <memory>

namespace rtos_sim::x86 {

class NicDevice : public Device, public TimedDevice, public net::NicHost {
public:
    NicDevice(Machine& m, PciHost::Function* fn, const std::string& model, uint32_t gsi,
              std::unique_ptr<net::Backend> backend, const uint8_t mac[6]);
    ~NicDevice() override;   // out of line: keeps the base-class thunks in one object file
    NicDevice(const NicDevice&) = delete;
    NicDevice& operator=(const NicDevice&) = delete;

    // Device: memory BAR
    const char* name() const override { return info_.name; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;

    // TimedDevice
    uint64_t next_event() const override;
    void advance(uint64_t now) override;

    // NicHost
    bool dma_read(uint64_t addr, void* dst, size_t n) override;
    bool dma_write(uint64_t addr, const void* src, size_t n) override;
    void set_irq(bool level) override;
    uint64_t now_ns() const override;

    bool open_capture(const std::string& path, std::string& error);
    void print_statistics(std::FILE* out) const { nic_->print_statistics(out); }

private:
    // I/O BAR (IOADDR / IODATA)
    class IoWindow : public Device {
    public:
        explicit IoWindow(NicDevice& n) : n_(n) {}
        const char* name() const override { return "nic-io"; }
        uint64_t read(Cpu*, uint64_t port, int size) override { return n_.nic_->io_read(static_cast<uint32_t>(port - n_.io_base_), size); }
        void write(Cpu*, uint64_t port, int size, uint64_t v) override {
            n_.nic_->io_write(static_cast<uint32_t>(port - n_.io_base_), size, static_cast<uint32_t>(v));
        }
        bool wide_io() const override { return true; }

    private:
        NicDevice& n_;
    };

    Machine& m_;
    PciHost::Function* fn_;
    net::NicPciInfo info_;
    uint32_t gsi_;
    std::unique_ptr<net::Backend> backend_;
    net::PcapWriter pcap_;
    std::unique_ptr<net::Nic> nic_;
    IoWindow io_;
    uint32_t io_base_ = 0;

    void bars_changed();
};

} // namespace rtos_sim::x86

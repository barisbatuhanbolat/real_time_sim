#pragma once
// Intel 82540EM gigabit Ethernet controller, the NIC QEMU calls "e1000" and
// the one TGO's QEMU launch configuration attaches (-device e1000).
//
// Register-level model of the parts the GzIS e1000 driver (and the U-Boot /
// Linux drivers it derives from) use: Microwire EEPROM through EECD and EERD,
// M88E1011 PHY through MDIC with 500 ms auto-negotiation, legacy and extended
// transmit descriptors with checksum and TCP segmentation offload, legacy
// receive descriptors with address / multicast filtering, statistics and
// interrupt causes. Behaviour follows QEMU's e1000 model where the datasheet
// leaves room, so drivers tested on QEMU see the same device.
//
// Architecture neutral: the board supplies DMA, an interrupt line and the
// simulated time through NicHost.

#include "net/nic.hpp"

#include <cstdint>
#include <cstdio>
#include <vector>

namespace rtos_sim::net {

class E1000 final : public Nic {
public:
    static constexpr uint16_t VENDOR_ID = 0x8086, DEVICE_ID = 0x100E;   // 82540EM
    static constexpr uint32_t MMIO_SIZE = 0x20000, IO_SIZE = 0x40;

    E1000(NicHost& host, Backend& backend, const uint8_t mac[6]);

    // BAR0 registers
    uint32_t read(uint32_t offset, int size) override;
    void write(uint32_t offset, int size, uint32_t value) override;
    // BAR1: IOADDR (0) / IODATA (4) window onto the registers
    uint32_t io_read(uint32_t offset, int size) override;
    void io_write(uint32_t offset, int size, uint32_t value) override;

    // timed work: auto-negotiation, and taking frames from the backend
    uint64_t next_event_ns() const override;
    void advance(uint64_t now_ns) override;

    void set_capture(PcapWriter* p) override { pcap_ = p; }
    void print_statistics(std::FILE* out) const override;

private:
    NicHost& host_;
    Backend& backend_;
    uint8_t mac_[6];
    std::vector<uint32_t> regs_;   // MMIO_SIZE / 4
    uint16_t phy_[32] = {};
    uint16_t eeprom_[64] = {};
    uint32_t ioaddr_ = 0;
    PcapWriter* pcap_ = nullptr;

    // EECD Microwire state (as in QEMU)
    struct {
        uint32_t old_eecd = 0, val_in = 0;
        int bitnum_in = 0, bitnum_out = 0;
        bool reading = false;
    } ee_;

    // transmit: the packet being gathered and the last context descriptor
    struct {
        std::vector<uint8_t> data;
        bool tse = false, ixsm = false, txsm = false, legacy_ic = false, vle = false;
        uint8_t cso = 0, css = 0;
        uint16_t vlan = 0;
    } tx_;
    struct {
        uint8_t ipcss = 0, ipcso = 0, tucss = 0, tucso = 0, hdr_len = 0;
        uint16_t ipcse = 0, tucse = 0, mss = 0;
        uint32_t paylen = 0;
        bool ip = false, tcp = false, tse = false;
    } ctx_;

    // receive
    Frame rx_pending_;
    bool have_rx_pending_ = false;
    uint64_t autoneg_due_ = UINT64_MAX;
    bool link_up_ = true;

    // statistics (lifetime, for the simulator's report)
    uint64_t tx_frames_ = 0, rx_frames_ = 0, tx_bytes_ = 0, rx_bytes_ = 0, rx_filtered_ = 0, rx_missed_ = 0;

    uint32_t& reg(uint32_t off) { return regs_[off >> 2]; }
    uint32_t reg(uint32_t off) const { return regs_[off >> 2]; }
    void reset();
    uint32_t read_reg(uint32_t off);
    void write_reg(uint32_t off, uint32_t v);
    uint32_t status() const;
    uint32_t eecd_read() const;
    void eecd_write(uint32_t v);
    void mdic_write(uint32_t v);
    void phy_write(uint32_t r, uint16_t v);
    void set_cause(uint32_t bits);
    void update_irq();
    void count(uint32_t lo, uint64_t add);   // 64-bit statistics register pair

    void start_tx();
    void process_tx(const uint8_t* desc);
    void finish_tx_packet();
    void transmit(std::vector<uint8_t>& frame);

    bool rx_ready() const;
    uint32_t rx_buffer_size() const;
    bool rx_buffers_for(size_t bytes) const;
    bool accept(const uint8_t* f) const;
    bool receive(Frame& f);        // false: no room yet
    void poll_rx();
};

} // namespace rtos_sim::net

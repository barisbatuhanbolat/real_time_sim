#pragma once
// Intel 82576 gigabit Ethernet controller (igb family), the NIC for BSPs whose
// network device is /dev/igbN, such as desktopIntel.
//
// Register-level model of what Intel's igb driver (and GzIS's port of it)
// uses on an 82576 with its internal copper PHY: NVM words through EERD,
// the SWSM / SW_FW_SYNC semaphores and the EECD request / grant handshake,
// MAC and PHY reset with auto-read-done and configuration-done flags, an
// IGP3-class PHY through MDIC with 500 ms auto-negotiation, 16 transmit and
// receive queues with advanced (and legacy) descriptors, checksum and TCP
// segmentation offload, VLAN insertion and stripping, address / multicast
// filtering, statistics and interrupt causes (ICR / IMS, with the extended
// EICR / EIMS set kept as registers). Queue steering (RSS, VMDq) is not
// modelled: every received frame goes to the first enabled queue.

#include "net/nic.hpp"

#include <cstdint>
#include <cstdio>
#include <unordered_map>
#include <vector>

namespace rtos_sim::net {

class Igb final : public Nic {
public:
    static constexpr uint16_t VENDOR_ID = 0x8086, DEVICE_ID = 0x10C9;   // 82576 copper
    static constexpr uint32_t MMIO_SIZE = 0x20000, IO_SIZE = 0x20;
    static constexpr int QUEUES = 16;

    Igb(NicHost& host, Backend& backend, const uint8_t mac[6]);

    uint32_t read(uint32_t offset, int size) override;
    void write(uint32_t offset, int size, uint32_t value) override;
    uint32_t io_read(uint32_t offset, int size) override;
    void io_write(uint32_t offset, int size, uint32_t value) override;
    uint64_t next_event_ns() const override;
    void advance(uint64_t now_ns) override;
    void set_capture(PcapWriter* p) override { pcap_ = p; }
    void print_statistics(std::FILE* out) const override;

private:
    NicHost& host_;
    Backend& backend_;
    uint8_t mac_[6];
    std::vector<uint32_t> regs_;   // MMIO_SIZE / 4
    std::vector<uint16_t> nvm_;
    uint32_t ioaddr_ = 0;
    PcapWriter* pcap_ = nullptr;

    // PHY: IEEE registers and IGP page 0, other IGP pages sparse
    uint16_t phy_[32] = {};
    uint16_t phy_page_ = 0;
    std::unordered_map<uint32_t, uint16_t> phy_paged_;
    bool link_up_ = true;
    uint64_t autoneg_due_ = UINT64_MAX;

    // transmit, per queue: the packet being gathered and two offload contexts
    struct TxContext {
        uint32_t vlan_macip_lens = 0, type_tucmd = 0, mss_l4len_idx = 0;
    };
    struct TxQueue {
        std::vector<uint8_t> data;
        bool tse = false, ixsm = false, txsm = false, vle = false, legacy_ic = false;
        uint8_t cso = 0, css = 0;
        uint16_t vlan = 0;
        uint32_t ctx_idx = 0;
        TxContext ctx[2];
    };
    TxQueue txq_[QUEUES];

    // receive
    Frame rx_pending_;
    bool have_rx_pending_ = false;

    // statistics (lifetime, for the simulator's report)
    uint64_t tx_frames_ = 0, rx_frames_ = 0, tx_bytes_ = 0, rx_bytes_ = 0, rx_filtered_ = 0, rx_missed_ = 0;

    uint32_t& reg(uint32_t off) { return regs_[off >> 2]; }
    uint32_t reg(uint32_t off) const { return regs_[off >> 2]; }
    void reset();
    uint32_t read_reg(uint32_t off);
    void write_reg(uint32_t off, uint32_t v);
    uint32_t status() const;
    uint32_t eecd() const;

    void mdic_write(uint32_t v);
    uint16_t phy_read(uint32_t r) const;
    void phy_write(uint32_t r, uint16_t v);
    void phy_reset(bool renegotiate);
    void start_autoneg();

    void set_cause(uint32_t bits);
    void update_irq();
    void count(uint32_t lo, uint64_t add);

    void start_tx(int q);
    void process_tx(int q, const uint8_t* desc);
    void finish_tx_packet(int q);
    void transmit(std::vector<uint8_t>& frame);

    bool rx_ready() const;
    int rx_queue() const;   // queue that receives, -1 if none is enabled
    uint32_t rx_buffer_size(int q) const;
    bool rx_buffers_for(int q, size_t bytes) const;
    bool accept(const uint8_t* f) const;
    bool receive(Frame& f);   // false: no room yet
    void poll_rx();
};

} // namespace rtos_sim::net

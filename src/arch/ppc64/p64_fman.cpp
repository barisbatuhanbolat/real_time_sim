// T2080 FMan 1 in independent mode: MURAM, IRAM, FPM / BMI / QMI / DMA registers,
// mEMACs, the external MDIO bus with RTL8211E PHYs, and the independent-mode
// transmit / receive rings.

#include "p64_devices.hpp"
#include "p64_cpu.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstring>

namespace rtos_sim::p64 {

namespace {

// register blocks (offsets from the FMan base)
constexpr uint32_t BMI = 0x80000, FPM = 0xC3000, IRAM = 0xC4000, MDIO1 = 0xFC000, MDIO2 = 0xFD000;
constexpr uint32_t FPM_RSTC = FPM + 0xCC, FPM_IP_REV_1 = FPM + 0xC4;
constexpr uint32_t RSTC_FM_RESET = 0x80000000;
constexpr uint32_t BMI_INIT = BMI + 0x0, BMI_INIT_START = 0x80000000;
// BMI port registers
constexpr uint32_t PORT_CFG = 0x000, TX_CFQID = 0x020, RX_FQID = 0x060;
constexpr uint32_t CFG_EN = 0x80000000, CFG_IM = 0x01000000;
// mEMAC
constexpr uint32_t MAC_CMD_CFG = 0x08, MAC_ADDR_0 = 0x0C, MAC_ADDR_1 = 0x10;
constexpr uint32_t CMD_TX_EN = 0x1, CMD_RX_EN = 0x2, CMD_PROMIS = 0x10, CMD_SWR = 0x1000;
// MDIO controller
constexpr uint32_t MDIO_STAT = 0x30, MDIO_CTL = 0x34, MDIO_DATA = 0x38, MDIO_ADDR = 0x3C;
constexpr uint32_t STAT_RD_ER = 0x2, STAT_ENC = 0x40, CTL_READ = 0x8000;
// IRAM
constexpr uint32_t IRAM_IADD = 0x0, IRAM_IDATA = 0x4, IRAM_IREADY = 0xC, IADD_AIE = 0x80000000;
// independent-mode parameter page and queue descriptors (MURAM)
constexpr uint32_t PRAM_MODE = 0x0, PRAM_RXQD_PTR = 0x4, PRAM_TXQD_PTR = 0x8, PRAM_MRBLR = 0xC;
constexpr uint32_t MODE_GRACEFUL_STOP = 0x00800000;
constexpr uint32_t QD_BASE_HI = 0x2, QD_BASE_LO = 0x4, QD_SIZE = 0x8, QD_OFFSET_IN = 0xA, QD_OFFSET_OUT = 0xC;
// BDs
constexpr uint32_t BD_SIZE = 16, BD_LEN = 2, BD_BUF_HI = 10, BD_BUF_LO = 12;
constexpr uint16_t BD_READY = 0x8000, BD_EMPTY = 0x8000, BD_LAST = 0x0800;

constexpr size_t MIN_FRAME = 60, MAX_FRAME = 9600;

// RTL8211E, as the board's RGMII PHYs: ID 0x001C:0xC915
constexpr uint16_t PHY_ID1 = 0x001C, PHY_ID2 = 0xC915;

uint16_t be16(const uint8_t* p) { return static_cast<uint16_t>(p[0] << 8 | p[1]); }
uint32_t be32(const uint8_t* p) { return static_cast<uint32_t>(p[0]) << 24 | p[1] << 16 | p[2] << 8 | p[3]; }

} // namespace

Fman::Fman(Machine& m) : m_(m), muram_(MURAM_SIZE, 0), iram_(IRAM_WORDS, 0) { reset(); }

void Fman::reset() {
    regs_.clear();
    regs_[FPM_IP_REV_1] = 0x00000603;   // FMan v3, IP revision 6.3
    for (auto& p : phy_) p = Phy{};
}

uint32_t Fman::reg(uint32_t off) const {
    auto it = regs_.find(off & ~3u);
    return it == regs_.end() ? 0 : it->second;
}

uint16_t Fman::muram16(uint32_t off) const { return off + 2 <= MURAM_SIZE ? be16(&muram_[off]) : 0; }
uint32_t Fman::muram32(uint32_t off) const { return off + 4 <= MURAM_SIZE ? be32(&muram_[off]) : 0; }

void Fman::set_muram16(uint32_t off, uint16_t v) {
    if (off + 2 > MURAM_SIZE) return;
    muram_[off] = static_cast<uint8_t>(v >> 8);
    muram_[off + 1] = static_cast<uint8_t>(v);
}

// FMan v3 port IDs: 1G MACs 1-8 -> Rx 0x08.., Tx 0x28..; 10G MACs 9 / 10 -> Rx 0x10 / 0x11, Tx 0x30 / 0x31
uint32_t Fman::rx_port(unsigned mac) { return BMI + (mac <= 8 ? 0x08 + mac - 1 : 0x10 + mac - 9) * 0x1000; }
uint32_t Fman::tx_port(unsigned mac) { return BMI + (mac <= 8 ? 0x28 + mac - 1 : 0x30 + mac - 9) * 0x1000; }

bool Fman::port_on(uint32_t port) const { return (reg(port + PORT_CFG) & (CFG_EN | CFG_IM)) == (CFG_EN | CFG_IM); }

uint64_t Fman::read(Cpu*, uint64_t offset, int size) {
    const uint32_t off = static_cast<uint32_t>(offset);
    if (off < MURAM_SIZE) {
        uint64_t v = 0;
        for (int k = 0; k < size && off + static_cast<uint32_t>(k) < MURAM_SIZE; ++k) v = (v << 8) | muram_[off + k];
        return v;
    }
    uint32_t w;
    if (off >= MDIO1 && off < MDIO2 + 0x1000) {
        w = static_cast<uint32_t>(mdio_read(off));
    } else if ((off & ~0xFFFu) == IRAM) {
        switch (off & 0xFFC) {
        case IRAM_IADD: w = iadd_; break;
        case IRAM_IDATA: {
            const uint32_t a = (iadd_ & 0x7FFFFFFF) >> 2;
            w = a < IRAM_WORDS ? iram_[a] : 0;
            if (iadd_ & IADD_AIE) iadd_ += 4;
            break;
        }
        default: w = reg(off); break;
        }
    } else {
        w = reg(off);
    }
    if (size >= 4) return w;
    const unsigned shift = 8 * (4 - (off & 3) - static_cast<unsigned>(size));
    return (w >> shift) & ((1u << (8 * size)) - 1);
}

void Fman::write(Cpu*, uint64_t offset, int size, uint64_t value) {
    const uint32_t off = static_cast<uint32_t>(offset);
    if (off < MURAM_SIZE) {
        for (int k = 0; k < size && off + static_cast<uint32_t>(k) < MURAM_SIZE; ++k)
            muram_[off + k] = static_cast<uint8_t>(value >> (8 * (size - 1 - k)));
        muram_written(off, size);
        return;
    }
    uint32_t v = static_cast<uint32_t>(value);
    if (size < 4) {   // merge a byte / halfword into its word
        const unsigned shift = 8 * (4 - (off & 3) - static_cast<unsigned>(size));
        const uint32_t mask = ((1u << (8 * size)) - 1) << shift;
        v = (reg(off) & ~mask) | ((v << shift) & mask);
    }
    const uint32_t r = off & ~3u;
    if (off >= MDIO1 && off < MDIO2 + 0x1000) {
        mdio_write(r, v);
        return;
    }
    if ((r & ~0xFFFu) == IRAM) {
        switch (r & 0xFFF) {
        case IRAM_IADD: iadd_ = v; return;
        case IRAM_IDATA: {
            const uint32_t a = (iadd_ & 0x7FFFFFFF) >> 2;
            if (a < IRAM_WORDS) iram_[a] = v;
            if (iadd_ & IADD_AIE) iadd_ += 4;
            return;
        }
        default: break;
        }
    }
    if (r == FPM_RSTC) {
        if (v & RSTC_FM_RESET) {
            reset();   // the whole FMan; done at once
            return;
        }
    } else if (r == BMI_INIT) {
        v &= ~BMI_INIT_START;
    } else if (r >= mac_base(1) && r < mac_base(NUM_MACS) + 0x2000 && (r & 0x1FFF) == MAC_CMD_CFG) {
        v &= ~CMD_SWR;   // soft reset done at once
    }
    regs_[r] = v;
    // a transmit port enabled or let go of a graceful stop: send what is waiting
    if (r >= BMI && r < BMI + 0x40000 && (r & 0xFFF) == PORT_CFG)
        for (unsigned mac = 1; mac <= NUM_MACS; ++mac)
            if (r == tx_port(mac)) transmit_ring(mac);
}

// ---------------------------------------------------------------------------
// MDIO and the PHYs

uint64_t Fman::mdio_read(uint32_t off) {
    if (off >= MDIO2) return (off & 0xFFC) == MDIO_STAT ? STAT_RD_ER : 0;   // the 10G bus: nothing answers
    switch (off & 0xFFC) {
    case MDIO_STAT: return mdio_stat_;   // never busy
    case MDIO_CTL: return mdio_ctl_;
    case MDIO_DATA: return mdio_data_;
    case MDIO_ADDR: return mdio_addr_;
    default: return reg(off);
    }
}

void Fman::mdio_write(uint32_t off, uint32_t v) {
    if (off >= MDIO2) return;
    switch (off & 0xFFC) {
    case MDIO_STAT:
        mdio_stat_ = (v & ~STAT_RD_ER & 0x7FFFFFFF) | (mdio_stat_ & STAT_RD_ER);
        break;
    case MDIO_CTL: {
        mdio_ctl_ = v & 0x7FFF;
        if (!(v & CTL_READ)) break;
        const unsigned addr = (v >> 5) & 0x1F, r = v & 0x1F;
        if (mdio_stat_ & STAT_ENC) {   // clause 45: no such PHYs
            mdio_data_ = 0xFFFF;
            mdio_stat_ |= STAT_RD_ER;
        } else {
            mdio_data_ = phy_read(addr, r);
            mdio_stat_ &= ~STAT_RD_ER;
        }
        if (trace_)
            std::fprintf(stderr, "[fman] mdio read phy %u reg %u -> 0x%04x\n", addr, r, mdio_data_);
        break;
    }
    case MDIO_DATA: {
        mdio_data_ = v & 0xFFFF;
        if (mdio_stat_ & STAT_ENC) break;
        const unsigned addr = (mdio_ctl_ >> 5) & 0x1F, r = mdio_ctl_ & 0x1F;
        phy_write(addr, r, static_cast<uint16_t>(v));
        if (trace_) std::fprintf(stderr, "[fman] mdio write phy %u reg %u <- 0x%04x\n", addr, r, v & 0xFFFF);
        break;
    }
    case MDIO_ADDR: mdio_addr_ = v & 0xFFFF; break;
    default: regs_[off] = v; break;
    }
}

uint16_t Fman::phy_read(unsigned addr, unsigned r) const {
    const Phy& p = phy_[addr & 31];
    if (p.page != 0 && r >= 16 && r != 31) return p.other[r];
    switch (r) {
    case 0: return p.bmcr;
    case 1: return 0x796D;   // 100/10 full / half capable, extended status, auto-negotiation complete, link up
    case 2: return PHY_ID1;
    case 3: return PHY_ID2;
    case 4: return p.anar;
    case 5: return 0xC5E1;   // link partner: acknowledge, 100/10 full / half
    case 6: return 0x000F;
    case 9: return p.gbcr;
    case 10: return 0x3C00;  // link partner 1000 full / half, local and remote receivers fine
    case 15: return 0x3000;  // 1000BASE-T full / half capable
    case 17: return 0xAC00;  // PHYSR: 1000 Mb/s, full duplex, speed / duplex resolved, link up
    case 31: return p.page;
    default: return p.other[r];
    }
}

void Fman::phy_write(unsigned addr, unsigned r, uint16_t v) {
    Phy& p = phy_[addr & 31];
    if (r == 31) {
        p.page = v;
        return;
    }
    if (p.page != 0 && r >= 16) {
        p.other[r] = v;
        return;
    }
    switch (r) {
    case 0:
        if (v & 0x8000) {   // reset: defaults, done at once
            p = Phy{};
            return;
        }
        p.bmcr = v & ~0x0200;   // a restarted auto-negotiation completes at once
        break;
    case 4: p.anar = v; break;
    case 9: p.gbcr = v; break;
    default: p.other[r] = v; break;
    }
}

// ---------------------------------------------------------------------------
// Independent-mode rings

// Software moved a transmit queue's offset_in: send what it handed over
void Fman::muram_written(uint32_t off, int size) {
    for (unsigned mac = 1; mac <= NUM_MACS; ++mac) {
        const uint32_t port = tx_port(mac);
        if (!port_on(port)) continue;
        const uint32_t pram = reg(port + TX_CFQID);
        const uint32_t qd = muram32(pram + PRAM_TXQD_PTR);
        const uint32_t at = qd + QD_OFFSET_IN;
        if (off < at + 2 && at < off + static_cast<uint32_t>(size)) transmit_ring(mac);
    }
}

void Fman::transmit_ring(unsigned mac) {
    const uint32_t port = tx_port(mac);
    if (!port_on(port)) return;
    const uint32_t pram = reg(port + TX_CFQID);
    if (pram + 0x100 > MURAM_SIZE || (muram32(pram + PRAM_MODE) & MODE_GRACEFUL_STOP)) return;
    const uint32_t qd = muram32(pram + PRAM_TXQD_PTR);
    if (qd + 0x10 > MURAM_SIZE) return;
    const uint64_t base = static_cast<uint64_t>(muram16(qd + QD_BASE_HI)) << 32 | muram32(qd + QD_BASE_LO);
    const uint32_t ring = muram16(qd + QD_SIZE);
    if (ring < BD_SIZE) return;
    const uint32_t in = muram16(qd + QD_OFFSET_IN);
    uint32_t out = muram16(qd + QD_OFFSET_OUT);
    net::Frame frame;
    for (uint32_t n = 0; out != in && n < ring / BD_SIZE; ++n) {
        uint8_t bd[BD_SIZE];
        const uint64_t bd_at = base + out;
        if (!m_.phys_read(bd_at, bd, sizeof bd)) break;
        const uint16_t status = be16(bd);
        if (!(status & BD_READY)) break;
        const uint16_t len = be16(bd + BD_LEN);
        const uint64_t buf = static_cast<uint64_t>(be16(bd + BD_BUF_HI)) << 32 | be32(bd + BD_BUF_LO);
        if (frame.size() + len <= MAX_FRAME) {
            const size_t at = frame.size();
            frame.resize(at + len);
            if (!m_.phys_read(buf, frame.data() + at, len)) frame.resize(at);
        }
        if (status & BD_LAST) {
            transmit(mac, frame);
            frame.clear();
        }
        const uint8_t done[2] = {static_cast<uint8_t>((status & ~BD_READY) >> 8), static_cast<uint8_t>(status & ~BD_READY)};
        m_.phys_write(bd_at, done, 2);
        out += BD_SIZE;
        if (out >= ring) out = 0;
    }
    set_muram16(qd + QD_OFFSET_OUT, static_cast<uint16_t>(out));
}

void Fman::transmit(unsigned mac, net::Frame& f) {
    if (f.size() < 14) return;
    if (!(reg(mac_base(mac) + MAC_CMD_CFG) & CMD_TX_EN) || mac != net_mac_ || !backend_) {
        ++tx_other_;
        return;
    }
    if (f.size() < MIN_FRAME) f.resize(MIN_FRAME, 0);   // the MAC pads short frames
    ++tx_frames_;
    tx_bytes_ += f.size();
    if (trace_)
        std::fprintf(stderr, "[fman] MAC%u tx %zu bytes to %02x:%02x:%02x:%02x:%02x:%02x type 0x%02x%02x\n", mac, f.size(), f[0],
                     f[1], f[2], f[3], f[4], f[5], f[12], f[13]);
    if (pcap_.is_open()) pcap_.write(m_.cycles_to_ns(m_.now()), f.data(), f.size());
    backend_->send(f.data(), f.size());
}

bool Fman::rx_slot(uint32_t& qd) const {
    const uint32_t port = rx_port(net_mac_);
    if (!port_on(port) || !(reg(mac_base(net_mac_) + MAC_CMD_CFG) & CMD_RX_EN)) return false;
    const uint32_t pram = reg(port + RX_FQID);
    if (pram + 0x100 > MURAM_SIZE) return false;
    qd = muram32(pram + PRAM_RXQD_PTR);
    return qd + 0x10 <= MURAM_SIZE && muram16(qd + QD_SIZE) >= BD_SIZE;
}

bool Fman::receive(const net::Frame& f) {
    uint32_t qd = 0;
    if (!rx_slot(qd)) return false;
    const uint32_t pram = reg(rx_port(net_mac_) + RX_FQID);
    const uint32_t mrblr_log2 = muram16(pram + PRAM_MRBLR);
    const size_t buf_len = mrblr_log2 >= 6 && mrblr_log2 <= 16 ? size_t{1} << mrblr_log2 : 2048;
    const uint64_t base = static_cast<uint64_t>(muram16(qd + QD_BASE_HI)) << 32 | muram32(qd + QD_BASE_LO);
    const uint32_t ring = muram16(qd + QD_SIZE);
    uint32_t in = muram16(qd + QD_OFFSET_IN);
    // every BD the frame needs must be empty
    const size_t need = (f.size() + buf_len - 1) / buf_len;
    for (size_t i = 0, at = in; i < need; ++i, at = (at + BD_SIZE) % ring) {
        uint8_t st[2];
        if (!m_.phys_read(base + at, st, 2) || !(be16(st) & BD_EMPTY)) return false;
    }
    for (size_t off = 0; off < f.size();) {
        uint8_t bd[BD_SIZE];
        const uint64_t bd_at = base + in;
        m_.phys_read(bd_at, bd, sizeof bd);
        const uint64_t buf = static_cast<uint64_t>(be16(bd + BD_BUF_HI)) << 32 | be32(bd + BD_BUF_LO);
        const size_t chunk = std::min(buf_len, f.size() - off);
        m_.phys_write(buf, f.data() + off, chunk);
        off += chunk;
        const uint16_t status = off == f.size() ? BD_LAST : 0;
        const uint8_t wb[4] = {static_cast<uint8_t>(status >> 8), static_cast<uint8_t>(status), static_cast<uint8_t>(chunk >> 8),
                               static_cast<uint8_t>(chunk)};
        m_.phys_write(bd_at + 2, wb + 2, 2);   // length first, then the status that hands the BD over
        m_.phys_write(bd_at, wb, 2);
        in += BD_SIZE;
        if (in >= ring) in = 0;
    }
    set_muram16(qd + QD_OFFSET_IN, static_cast<uint16_t>(in));
    ++rx_frames_;
    rx_bytes_ += f.size();
    if (trace_)
        std::fprintf(stderr, "[fman] MAC%u rx %zu bytes from %02x:%02x:%02x:%02x:%02x:%02x type 0x%02x%02x\n", net_mac_, f.size(),
                     f[6], f[7], f[8], f[9], f[10], f[11], f[12], f[13]);
    if (pcap_.is_open()) pcap_.write(m_.cycles_to_ns(m_.now()), f.data(), f.size());
    return true;
}

void Fman::poll_rx() {
    while (true) {
        if (!have_rx_pending_) {
            if (!backend_->receive(rx_pending_)) return;
            if (rx_pending_.size() < MIN_FRAME) rx_pending_.resize(MIN_FRAME, 0);
            have_rx_pending_ = true;
        }
        const uint8_t* d = rx_pending_.data();
        const uint32_t mb = mac_base(net_mac_);
        const uint32_t a0 = reg(mb + MAC_ADDR_0), a1 = reg(mb + MAC_ADDR_1);
        const uint8_t own[6] = {static_cast<uint8_t>(a0), static_cast<uint8_t>(a0 >> 8), static_cast<uint8_t>(a0 >> 16),
                                static_cast<uint8_t>(a0 >> 24), static_cast<uint8_t>(a1), static_cast<uint8_t>(a1 >> 8)};
        uint32_t qd = 0;
        if (rx_pending_.size() < 14 || rx_pending_.size() > MAX_FRAME || !rx_slot(qd)) {
            ++rx_missed_;   // receiver off: lost
        } else if (!(d[0] & 1) && !(reg(mb + MAC_CMD_CFG) & CMD_PROMIS) && std::memcmp(d, own, 6) != 0) {
            ++rx_filtered_;   // unicast to another station
            if (trace_)
                std::fprintf(stderr,
                             "[fman] MAC%u rx %zu bytes to %02x:%02x:%02x:%02x:%02x:%02x filtered (station address "
                             "%02x:%02x:%02x:%02x:%02x:%02x)\n",
                             net_mac_, rx_pending_.size(), d[0], d[1], d[2], d[3], d[4], d[5], own[0], own[1], own[2], own[3],
                             own[4], own[5]);
        } else if (!receive(rx_pending_)) {
            return;   // wait for software to hand receive BDs back
        }
        have_rx_pending_ = false;
    }
}

uint64_t Fman::next_event() const {
    if (!backend_) return UINT64_MAX;
    if (have_rx_pending_) {
        uint32_t qd = 0;
        if (!rx_slot(qd)) return 0;   // to be dropped
        const uint64_t base = static_cast<uint64_t>(muram16(qd + QD_BASE_HI)) << 32 | muram32(qd + QD_BASE_LO);
        uint8_t st[2] = {0, 0};
        m_.phys_read(base + muram16(qd + QD_OFFSET_IN), st, 2);
        return (be16(st) & BD_EMPTY) ? 0 : UINT64_MAX;
    }
    return backend_->rx_pending() ? 0 : UINT64_MAX;
}

void Fman::advance(uint64_t) {
    if (backend_) poll_rx();
}

bool Fman::attach(std::unique_ptr<net::Backend> backend, unsigned mac, const std::string& pcap, std::string& error) {
    if (mac < 1 || mac > NUM_MACS) {
        error = "net_port must be an FMan MAC number from 1 to 10";
        return false;
    }
    if (!pcap.empty() && !pcap_.open(pcap, error)) return false;
    backend_ = std::move(backend);
    net_mac_ = mac;
    return true;
}

void Fman::print_statistics(std::FILE* out) const {
    std::fprintf(out,
                 "  FMan network        : %s on MAC%u, tx %" PRIu64 " frames / %" PRIu64 " bytes, rx %" PRIu64 " frames / %" PRIu64
                 " bytes, %" PRIu64 " filtered, %" PRIu64 " dropped (receiver off), %" PRIu64 " sent on other MACs, %" PRIu64
                 " dropped (backend queue full)\n",
                 backend_ ? backend_->describe().c_str() : "no network", net_mac_, tx_frames_, tx_bytes_, rx_frames_, rx_bytes_,
                 rx_filtered_, rx_missed_, tx_other_, backend_ ? backend_->frames_dropped() : uint64_t{0});
}

} // namespace rtos_sim::p64

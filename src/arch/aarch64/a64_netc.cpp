// i.MX95 NETC model: enough of NETC for the GzIS ENETC driver to bring its ports up (see a64_devices.hpp).

#include "a64_devices.hpp"
#include "a64_cpu.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstring>

namespace rtos_sim::a64 {

namespace {

// Offsets inside the block (block base 0x4C800000)
constexpr uint32_t ECAM_LO = 0x200000, ECAM_HI = 0x400000;          // 0x4CA00000..0x4CBFFFFF: integrated endpoints
constexpr uint32_t PCIE_DEVCTL_HI = 0x49;                           // PCIe Device Control, high byte (FLR = bit 7)
constexpr uint32_t EMDIO = 0x4E1C00;                                 // 0x4CCE1C00
constexpr uint32_t PORT[3] = {0x415000, 0x455000, 0x495000};         // ENETC port n at 0x4CC15000 + n * 0x40000
constexpr uint32_t PORT_EXT_MDIO = 0xC00, PORT_INT_MDIO = 0x30;
constexpr uint32_t PM_COMMAND_CONFIG[2] = {0x008, 0x408}, PM_CMD_SWR = 1u << 26;   // MAC 0/1 software reset
constexpr uint32_t PM_IEVENT[2] = {0x040, 0x440}, PM_IEVENT_EMPTY = 0x60;          // RX and TX FIFOs empty
// ENETC PF registers (ENETC n at 0x4CC10000 + n * 0x40000) and station interfaces (PSI n, then two VSIs each)
constexpr uint32_t ENETC_PF[3] = {0x410000, 0x450000, 0x490000};
constexpr uint32_t ENETC_SI[9] = {0x400000, 0x440000, 0x480000, 0x520000, 0x530000, 0x540000, 0x550000, 0x560000, 0x570000};
constexpr uint32_t ECAPR1 = 0x4, ECAPR2 = 0x8, SIPCAPR1 = 0x24;
constexpr uint32_t ENETC_SIS = 3, ENETC_MSIX = 32, ENETC_RINGS = 16, SI_MSIX = 32;
// MDIO block registers
constexpr uint32_t MDIO_CFG = 0x0, MDIO_CTL = 0x4, MDIO_DATA = 0x8, MDIO_ADDR = 0xC;
constexpr uint32_t CFG_ENC45 = 1u << 6, CTL_READ = 1u << 15;
// Station interface: mode register, command BD ring, transmit / receive BD rings (ring r at +r * 0x200)
constexpr uint32_t SI_SPAN = 0x10000;
constexpr uint32_t SIMR = 0x0, SIMR_EN = 1u << 31;
constexpr uint32_t SI_CBDR = 0x800;
constexpr uint32_t SI_BDR = 0x8000, SI_RX = 0x100, BDR_STRIDE = 0x200, SI_RINGS = 16;
constexpr uint32_t BDR_MR_EN = 1u << 31, RBMR_BDS = 1u << 2;   // ring enable; 32-byte (extended) receive BDs
// Command BD ring registers, relative to the ring's mode register
constexpr uint32_t CBDR_BAR0 = 0x10, CBDR_BAR1 = 0x14, CBDR_PIR = 0x18, CBDR_CIR = 0x1C, CBDR_LENR = 0x20;
// Transmit ring registers (TBaMR = 0)
constexpr uint32_t TB_BAR0 = 0x10, TB_BAR1 = 0x14, TB_PIR = 0x18, TB_CIR = 0x1C, TB_LENR = 0x20;
// Receive ring registers (RBaMR = 0): buffer size, consumer (software), producer (hardware)
constexpr uint32_t RB_BSR = 0x8, RB_CIR = 0xC, RB_BAR0 = 0x10, RB_BAR1 = 0x14, RB_PIR = 0x18, RB_LENR = 0x20;
// Transmit BD (16 bytes): address, buffer length, frame length (first BD), flags; an extension BD follows a first
// BD with EXT. Receive BD: read format = buffer address; write-back = length at 8, status word at 12.
constexpr uint32_t TXBD_EXT = 1u << 30, TXBD_FINAL = 1u << 31;
constexpr uint32_t RXBD_READY = 1u << 30, RXBD_FINAL = 1u << 31;
constexpr size_t MAX_FRAME = 9600, MIN_FRAME = 60;

bool is_si(uint32_t off, uint32_t& si) {
    for (uint32_t s : ENETC_SI)
        if (off >= s && off < s + SI_SPAN) {
            si = s;
            return true;
        }
    return false;
}

} // namespace

// ---------------------------------------------------------------------------
// RTL8211F

void ImxNetc::Phy::reset() {
    static constexpr uint16_t init[16] = {
        0x1140,   // BMCR: autonegotiation on, full duplex, 1000 Mb/s
        0x796D,   // BMSR: 10/100 abilities, extended status, autonegotiation complete, link up
        0x001C,   // PHYID1 (Realtek)
        0xC916,   // PHYID2 (RTL8211F)
        0x01E1,   // ANAR
        0xC5E1,   // ANLPAR: partner 10/100 full and half duplex, pause
        0x000F,   // ANER
        0x2001, 0x0000,
        0x0200,   // GBCR: advertise 1000 full duplex
        0x3800,   // GBSR: partner 1000 full duplex
        0, 0, 0, 0,
        0x3000,   // GBESR: 1000BASE-T full and half duplex
    };
    std::copy(std::begin(init), std::end(init), std);
    page = 0;
    mmd_ctrl = 0;
    std::fill(std::begin(mmd_addr), std::end(mmd_addr), uint16_t{0});
    paged.clear();
    mmd.clear();
}

uint16_t ImxNetc::Phy::read(uint32_t reg) {
    reg &= 0x1F;
    if (reg == 13) return mmd_ctrl;
    if (reg == 14) {
        const uint32_t dev = mmd_ctrl & 0x1F;
        if ((mmd_ctrl >> 14) == 0) return mmd_addr[dev];
        auto it = mmd.find(dev << 16 | mmd_addr[dev]);
        return it == mmd.end() ? 0 : it->second;
    }
    if (reg < 16) return std[reg];
    if (reg == 0x1F) return page;
    if (reg == 0x1A && (page == 0 || page == 0xA43)) return 0x002C;   // PHYSR: link up, full duplex, 1000 Mb/s
    auto it = paged.find(static_cast<uint32_t>(page) << 5 | reg);
    return it == paged.end() ? 0 : it->second;
}

void ImxNetc::Phy::write(uint32_t reg, uint16_t v) {
    reg &= 0x1F;
    if (reg == 0) {
        if (v & 0x8000) reset();                          // reset clears itself
        else std[0] = static_cast<uint16_t>(v & ~0x0200);   // so does "restart autonegotiation"
    } else if (reg == 13) {
        mmd_ctrl = v;
    } else if (reg == 14) {
        const uint32_t dev = mmd_ctrl & 0x1F;
        if ((mmd_ctrl >> 14) == 0) mmd_addr[dev] = v;
        else mmd[dev << 16 | mmd_addr[dev]] = v;
    } else if (reg == 1 || reg == 2 || reg == 3 || reg == 10 || reg == 15) {
        // read only
    } else if (reg < 16) {
        std[reg] = v;
    } else if (reg == 0x1F) {
        page = v;
    } else {
        paged[static_cast<uint32_t>(page) << 5 | reg] = v;
    }
}

// ---------------------------------------------------------------------------
// NETC block

ImxNetc::ImxNetc(Machine& m, bool trace) : m_(m), trace_(trace), regs_(SIZE, 0) {
    phy_.reset();
    // Capabilities the driver sizes its rings and interrupts by (read only on the hardware)
    for (uint32_t pf : ENETC_PF) {
        w32(pf + ECAPR1, (ENETC_SIS - 1) << 24 | (ENETC_MSIX - 1) << 12);
        w32(pf + ECAPR2, ENETC_RINGS << 16 | ENETC_RINGS);
    }
    for (uint32_t si : ENETC_SI) w32(si + SIPCAPR1, (SI_MSIX - 1) << 12);
}

uint32_t ImxNetc::r32(uint32_t off) const {
    uint32_t v = 0;
    if (off + 4 <= SIZE) std::memcpy(&v, regs_.data() + off, 4);
    return v;
}

void ImxNetc::w32(uint32_t off, uint32_t v) {
    if (off + 4 <= SIZE) std::memcpy(regs_.data() + off, &v, 4);
}

int ImxNetc::mdio_block(uint32_t off, uint32_t& base) const {
    if (off >= EMDIO && off < EMDIO + 0x10) {
        base = EMDIO;
        return 1;
    }
    for (uint32_t p : PORT) {
        if (off >= p + PORT_EXT_MDIO && off < p + PORT_EXT_MDIO + 0x10) {
            base = p + PORT_EXT_MDIO;
            return 1;
        }
        if (off >= p + PORT_INT_MDIO && off < p + PORT_INT_MDIO + 0x10) {
            base = p + PORT_INT_MDIO;
            return 2;
        }
    }
    return 0;
}

uint64_t ImxNetc::read(Cpu* cpu, uint64_t offset, int size) {
    const auto n = static_cast<size_t>(std::min(size, 8));
    uint64_t v = 0;
    if (offset + n <= SIZE) std::memcpy(&v, regs_.data() + offset, n);
    for (uint32_t p : PORT)
        for (uint32_t r : PM_IEVENT)
            if (offset == p + r) v |= PM_IEVENT_EMPTY;   // nothing is ever in flight inside the MAC
    if (trace_)
        std::fprintf(stderr, "[netc] read  0x%08" PRIx64 " size %d = 0x%" PRIx64 " (pc 0x%" PRIx64 ")\n", BASE + offset, size, v,
                     cpu ? cpu->pc : 0);
    return v;
}

void ImxNetc::write(Cpu* cpu, uint64_t offset, int size, uint64_t value) {
    const auto n = static_cast<size_t>(std::min(size, 8));
    if (offset + n > SIZE) return;
    if (trace_)
        std::fprintf(stderr, "[netc] write 0x%08" PRIx64 " size %d = 0x%" PRIx64 " (pc 0x%" PRIx64 ")\n", BASE + offset, size,
                     value, cpu ? cpu->pc : 0);
    std::memcpy(regs_.data() + offset, &value, n);
    const auto off = static_cast<uint32_t>(offset);

    // Function-level reset of an integrated endpoint completes at once
    if (off >= ECAM_LO && off < ECAM_HI) regs_[(off & ~0xFFFu) + PCIE_DEVCTL_HI] &= 0x7F;
    // So does a MAC software reset
    for (uint32_t p : PORT)
        for (uint32_t r : PM_COMMAND_CONFIG)
            if (off == p + r) w32(off, r32(off) & ~PM_CMD_SWR);

    uint32_t base = 0;
    if (const int kind = mdio_block(off, base)) {
        const uint32_t reg = (off - base) & ~3u;
        if (reg == MDIO_CTL && (value & CTL_READ)) mdio_access(base, kind, MDIO_CTL);
        else if (reg == MDIO_DATA) mdio_access(base, kind, MDIO_DATA);
        return;
    }

    uint32_t si = 0;
    if (n != 4 || !is_si(off, si)) return;
    const uint32_t rel = off - si;
    if (rel == SI_CBDR && (value & BDR_MR_EN)) {
        // The command BD ring being enabled: length and base already programmed
        const uint32_t len = r32(off + CBDR_LENR);
        const uint64_t bar = r32(off + CBDR_BAR0) | static_cast<uint64_t>(r32(off + CBDR_BAR1)) << 32;
        if (len && (len & 7) == 0 && (bar & 0x7F) == 0 && m_.ram_ptr(bar) &&
            std::find(cbdr_.begin(), cbdr_.end(), off) == cbdr_.end()) {
            cbdr_.push_back(off);
            if (trace_ || m_.verbose() >= 2)
                std::fprintf(stderr, "[netc] command ring at 0x%08" PRIx64 ": %u BDs at 0x%" PRIx64 "\n", BASE + off, len, bar);
        }
    } else if (rel == SI_CBDR + CBDR_PIR) {
        if (std::find(cbdr_.begin(), cbdr_.end(), off - CBDR_PIR) != cbdr_.end()) run_cbdr(off - CBDR_PIR);
    } else if (rel >= SI_BDR && rel < SI_BDR + SI_RINGS * BDR_STRIDE) {
        // Transmit ring: frames go out when software moves the producer index or enables the ring
        const uint32_t ring = (rel - SI_BDR) / BDR_STRIDE, reg = (rel - SI_BDR) % BDR_STRIDE;
        if (reg == TB_PIR || (reg == 0 && (value & BDR_MR_EN))) run_tx(si, ring);
    }
}

// MDIO transaction: a read (CTL written with READ) fills DATA, a write (DATA written) goes to the device
void ImxNetc::mdio_access(uint32_t base, int kind, uint32_t trigger) {
    ++mdio_ops_;
    const uint32_t cfg = r32(base + MDIO_CFG), ctl = r32(base + MDIO_CTL);
    const uint32_t port = (ctl >> 5) & 0x1F, dev = ctl & 0x1F;
    const bool c45 = cfg & CFG_ENC45, is_read = trigger == MDIO_CTL;
    uint16_t data = static_cast<uint16_t>(r32(base + MDIO_DATA));
    if (kind == 1 && !c45) {
        if (is_read) data = phy_.read(dev);
        else phy_.write(dev, data);
    } else {
        auto& store = kind == 1 ? c45_ext_ : c45_int_;
        const uint32_t reg = c45 ? (r32(base + MDIO_ADDR) & 0xFFFF) : dev;
        const uint32_t key = port << 21 | (c45 ? dev << 16 : 1u << 20) | reg;
        if (is_read) {
            auto it = store.find(key);
            data = it == store.end() ? 0 : it->second;
        } else {
            store[key] = reg == 0 ? static_cast<uint16_t>(data & 0x7FFF) : data;   // control register: reset clears itself
        }
    }
    if (is_read) w32(base + MDIO_DATA, data);
    if (trace_)
        std::fprintf(stderr, "[netc] mdio %s %s port %u %s %u reg 0x%x data 0x%04x\n", kind == 1 ? "ext" : "int",
                     is_read ? "read " : "write", port, c45 ? "mmd" : "c22", c45 ? dev : 0,
                     c45 ? r32(base + MDIO_ADDR) & 0xFFFF : dev, data);
}

// Command BD ring: the hardware consumes every BD up to the producer index and reports success
void ImxNetc::run_cbdr(uint32_t mr) {
    const uint32_t len = r32(mr + CBDR_LENR);
    const uint64_t bar = r32(mr + CBDR_BAR0) | static_cast<uint64_t>(r32(mr + CBDR_BAR1)) << 32;
    const uint32_t pir = r32(mr + CBDR_PIR) % len;
    uint32_t cir = r32(mr + CBDR_CIR) % len;
    while (cir != pir) {
        uint8_t* bd = m_.ram_ptr(bar + static_cast<uint64_t>(cir) * 32);
        if (!bd) break;
        uint32_t w[8];
        std::memcpy(w, bd, sizeof(w));
        if (trace_ || m_.verbose() >= 2)
            std::fprintf(stderr, "[netc] command %08x %08x %08x %08x %08x %08x %08x %08x\n", w[0], w[1], w[2], w[3], w[4], w[5],
                         w[6], w[7]);
        if (((w[3] >> 24) & 0x3F) == 2) w[3] = 0;   // NTMP 2.0: no entries matched, error 0
        else w[7] &= ~0x3F000000u;                  // NTMP 1.0: status 0
        std::memcpy(bd, w, sizeof(w));
        ++commands_;
        cir = (cir + 1) % len;
    }
    w32(mr + CBDR_CIR, cir);
}

// ---------------------------------------------------------------------------
// Data path

bool ImxNetc::attach(std::unique_ptr<net::Backend> backend, const std::string& pcap, std::string& error) {
    if (!pcap.empty() && !pcap_.open(pcap, error)) return false;
    backend_ = std::move(backend);
    return true;
}

// Transmit ring: send every complete frame between the consumer and the producer index. A frame whose final BD is
// not posted yet stays for the next producer update. Transmit completes at once and BDs are not written back.
void ImxNetc::run_tx(uint32_t si, uint32_t ring) {
    const uint32_t mr = si + SI_BDR + ring * BDR_STRIDE;
    const uint32_t len = r32(mr + TB_LENR);
    if (!(r32(mr) & BDR_MR_EN) || len == 0) return;
    const uint64_t bar = r32(mr + TB_BAR0) | static_cast<uint64_t>(r32(mr + TB_BAR1)) << 32;
    const uint32_t pir = r32(mr + TB_PIR) % len;
    uint32_t cir = r32(mr + TB_CIR) % len;
    net::Frame frame;
    while (cir != pir) {
        frame.clear();
        uint32_t k = cir, pos = 0, frame_len = 0;
        bool ext = false, complete = false, bad = false;
        while (k != pir) {
            uint8_t bd[16];
            if (!m_.phys_read(bar + static_cast<uint64_t>(k) * 16, bd, sizeof bd)) bad = true;
            uint64_t addr;
            uint16_t buf_len, flen;
            uint32_t flags;
            std::memcpy(&addr, bd, 8);
            std::memcpy(&buf_len, bd + 8, 2);
            std::memcpy(&flen, bd + 10, 2);
            std::memcpy(&flags, bd + 12, 4);
            if (pos == 0) {
                frame_len = flen;
                ext = flags & TXBD_EXT;
            }
            if (!(pos == 1 && ext)) {   // the extension BD carries no buffer
                if (frame.size() + buf_len > MAX_FRAME) bad = true;
                else {
                    const size_t at = frame.size();
                    frame.resize(at + buf_len);
                    if (!m_.phys_read(addr, frame.data() + at, buf_len)) bad = true;
                }
            }
            ++pos;
            k = (k + 1) % len;
            if (flags & TXBD_FINAL) {
                complete = true;
                break;
            }
        }
        if (!complete) break;
        cir = k;
        if (frame_len && frame_len < frame.size()) frame.resize(frame_len);
        if (bad) ++tx_errors_;
        else transmit(frame);
    }
    w32(mr + TB_CIR, cir);
}

void ImxNetc::transmit(net::Frame& f) {
    if (f.size() < 14) {
        ++tx_errors_;
        return;
    }
    if (f.size() < MIN_FRAME) f.resize(MIN_FRAME, 0);   // the MAC pads short frames
    if (!(f[6] & 1)) {
        std::memcpy(guest_mac_, f.data() + 6, 6);
        guest_mac_known_ = true;
    }
    ++tx_frames_;
    tx_bytes_ += f.size();
    if (trace_)
        std::fprintf(stderr, "[netc] tx %zu bytes to %02x:%02x:%02x:%02x:%02x:%02x type 0x%02x%02x\n", f.size(), f[0], f[1], f[2],
                     f[3], f[4], f[5], f[12], f[13]);
    if (pcap_.is_open()) pcap_.write(m_.cycles_to_ns(m_.now()), f.data(), f.size());
    if (backend_) backend_->send(f.data(), f.size());
}

// Received frames go to the first enabled ring of the first enabled station interface (PSI 0 first)
bool ImxNetc::rx_ring(uint32_t& base) const {
    for (uint32_t si : ENETC_SI) {
        if (!(r32(si + SIMR) & SIMR_EN)) continue;
        for (uint32_t r = 0; r < SI_RINGS; ++r) {
            const uint32_t mr = si + SI_BDR + r * BDR_STRIDE + SI_RX;
            if ((r32(mr) & BDR_MR_EN) && r32(mr + RB_LENR) > 1) {
                base = mr;
                return true;
            }
        }
    }
    return false;
}

// Enough free BDs from the producer index on: the consumer index is where software reads next, one BD stays
// empty, and none of them may still hold a frame software has not taken
bool ImxNetc::rx_room(uint32_t mr, size_t bytes) const {
    const uint32_t len = r32(mr + RB_LENR), bsr = r32(mr + RB_BSR) & 0xFFFF;
    if (bsr < 64) return false;
    const uint32_t bd_size = (r32(mr) & RBMR_BDS) ? 32 : 16;
    const uint64_t bar = r32(mr + RB_BAR0) | static_cast<uint64_t>(r32(mr + RB_BAR1)) << 32;
    const uint32_t need = static_cast<uint32_t>((bytes + bsr - 1) / bsr);
    const uint32_t pir = r32(mr + RB_PIR) % len, cir = r32(mr + RB_CIR) % len;
    const uint32_t filled = (pir + len - cir) % len;
    if (filled + need > len - 1) return false;
    for (uint32_t i = 0; i < need; ++i) {
        uint32_t status = 0;
        const uint64_t at = bar + static_cast<uint64_t>((pir + i) % len) * bd_size + 12;
        if (!m_.phys_read(at, &status, 4) || (status & RXBD_READY)) return false;
    }
    return true;
}

// Frame into the receive ring: buffers from the read-format BDs, then each BD written back (length, ready, final)
bool ImxNetc::receive(const net::Frame& f) {
    uint32_t mr = 0;
    if (!rx_ring(mr) || !rx_room(mr, f.size())) return false;
    const uint32_t len = r32(mr + RB_LENR), bsr = r32(mr + RB_BSR) & 0xFFFF;
    const uint32_t bd_size = (r32(mr) & RBMR_BDS) ? 32 : 16;
    const uint64_t bar = r32(mr + RB_BAR0) | static_cast<uint64_t>(r32(mr + RB_BAR1)) << 32;
    uint32_t pir = r32(mr + RB_PIR) % len;
    for (size_t off = 0; off < f.size();) {
        const size_t chunk = std::min<size_t>(bsr, f.size() - off);
        const uint64_t bd_at = bar + static_cast<uint64_t>(pir) * bd_size;
        uint64_t addr = 0;
        m_.phys_read(bd_at, &addr, 8);
        m_.phys_write(addr, f.data() + off, chunk);
        off += chunk;
        uint8_t wb[16] = {};
        const auto blen = static_cast<uint16_t>(chunk);
        const uint32_t status = RXBD_READY | (off == f.size() ? RXBD_FINAL : 0);
        std::memcpy(wb + 8, &blen, 2);
        std::memcpy(wb + 12, &status, 4);
        m_.phys_write(bd_at, wb, sizeof wb);
        pir = (pir + 1) % len;
    }
    w32(mr + RB_PIR, pir);
    ++rx_frames_;
    rx_bytes_ += f.size();
    if (trace_)
        std::fprintf(stderr, "[netc] rx %zu bytes from %02x:%02x:%02x:%02x:%02x:%02x type 0x%02x%02x into ring 0x%08" PRIx64 "\n",
                     f.size(), f[6], f[7], f[8], f[9], f[10], f[11], f[12], f[13], BASE + mr);
    if (pcap_.is_open()) pcap_.write(m_.cycles_to_ns(m_.now()), f.data(), f.size());
    return true;
}

void ImxNetc::poll_rx() {
    while (true) {
        if (!have_rx_pending_) {
            if (!backend_->receive(rx_pending_)) return;
            if (rx_pending_.size() < MIN_FRAME) rx_pending_.resize(MIN_FRAME, 0);
            have_rx_pending_ = true;
        }
        const uint8_t* d = rx_pending_.data();
        uint32_t mr = 0;
        if (rx_pending_.size() < 14 || rx_pending_.size() > MAX_FRAME || !rx_ring(mr)) {
            ++rx_missed_;   // receiver off (or a frame no buffer set could take): lost
        } else if (!(d[0] & 1) && guest_mac_known_ && std::memcmp(d, guest_mac_, 6) != 0) {
            ++rx_filtered_;   // unicast to another station
        } else if (!receive(rx_pending_)) {
            return;   // wait for software to return receive buffers
        }
        have_rx_pending_ = false;
    }
}

uint64_t ImxNetc::next_event() const {
    if (!backend_) return UINT64_MAX;
    if (have_rx_pending_) {
        uint32_t mr = 0;
        return !rx_ring(mr) || rx_room(mr, rx_pending_.size()) ? 0 : UINT64_MAX;
    }
    return backend_->rx_pending() ? 0 : UINT64_MAX;
}

void ImxNetc::advance(uint64_t) {
    if (backend_) poll_rx();
}

void ImxNetc::print_statistics(std::FILE* out) const {
    std::fprintf(out,
                 "  ENETC network       : %s, tx %" PRIu64 " frames / %" PRIu64 " bytes, rx %" PRIu64 " frames / %" PRIu64
                 " bytes, %" PRIu64 " filtered, %" PRIu64 " dropped (no receive ring), %" PRIu64 " tx errors, %" PRIu64
                 " dropped (backend queue full)\n",
                 backend_ ? backend_->describe().c_str() : "no network", tx_frames_, tx_bytes_, rx_frames_, rx_bytes_, rx_filtered_,
                 rx_missed_, tx_errors_, backend_ ? backend_->frames_dropped() : 0);
}

} // namespace rtos_sim::a64

// Intel 82576 (igb) model. See include/net/igb.hpp.

#include "net/igb.hpp"

#include "nic_util.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>

namespace rtos_sim::net {

using namespace util;

namespace {

// registers (byte offsets)
enum : uint32_t {
    CTRL = 0x0000, STATUS = 0x0008, EECD = 0x0010, EERD = 0x0014, CTRL_EXT = 0x0018, MDIC = 0x0020, VET = 0x0038,
    ICR = 0x00C0, ICS = 0x00C8, IMS = 0x00D0, IMC = 0x00D8,
    RCTL = 0x0100, TCTL = 0x0400, LEDCTL = 0x0E00, PBA = 0x1000, EEMNGCTL = 0x1010, EEWR = 0x102C,
    EICS = 0x1520, EIMS = 0x1524, EIMC = 0x1528, EICR = 0x1580,
    RXPBS = 0x2404, TXPBS = 0x3404,
    STATS_START = 0x4000, STATS_END = 0x4130,
    GPRC = 0x4074, BPRC = 0x4078, MPRC = 0x407C, GPTC = 0x4080, GORCL = 0x4088, GORCH = 0x408C, GOTCL = 0x4090,
    GOTCH = 0x4094, TORL = 0x40C0, TORH = 0x40C4, TOTL = 0x40C8, TOTH = 0x40CC, TPR = 0x40D0, TPT = 0x40D4,
    MPTC = 0x40F0, BPTC = 0x40F4,
    RLPML = 0x5004, MTA = 0x5200, RA = 0x5400, RA_HI = 0x54E0,
    SWSM = 0x5B50, FWSM = 0x5B54,
    RXQ = 0xC000, TXQ = 0xE000, QSTRIDE = 0x40,
};
// queue registers, relative to the queue's block
enum : uint32_t {
    Q_BAL = 0x00, Q_BAH = 0x04, Q_LEN = 0x08, Q_SRRCTL = 0x0C, Q_HEAD = 0x10, Q_TAIL = 0x18, Q_DCTL = 0x28,
    Q_WBAL = 0x38, Q_WBAH = 0x3C,
};

constexpr uint32_t CTRL_GIO_MASTER_DISABLE = 1u << 2, CTRL_RST = 1u << 26, CTRL_VME = 1u << 30, CTRL_PHY_RST = 1u << 31;
constexpr uint32_t STATUS_FD = 0x1, STATUS_LU = 0x2, STATUS_SPEED_1000 = 0x80, STATUS_GIO_MASTER_ENABLE = 0x80000,
                   STATUS_PF_RST_DONE = 0x200000;
constexpr uint32_t EECD_REQ = 0x40, EECD_GNT = 0x80, EECD_PRES = 0x100, EECD_AUTO_RD = 0x200, EECD_ADDR_BITS = 0x400,
                   EECD_SIZE_EX = 4u << 11;   // 1 << (4 + 6) = 1024 words
constexpr uint32_t NVM_START = 0x1, NVM_DONE = 0x2;   // EERD / EEWR: word address in bits 15:2, data in 31:16
constexpr uint32_t MDIC_OP_WRITE = 1u << 26, MDIC_OP_READ = 1u << 27, MDIC_READY = 1u << 28, MDIC_INT_EN = 1u << 29,
                   MDIC_ERROR = 1u << 30;
constexpr uint32_t ICR_TXDW = 0x01, ICR_TXQE = 0x02, ICR_LSC = 0x04, ICR_RXDMT0 = 0x10, ICR_RXDW = 0x80, ICR_MDAC = 0x200,
                   ICR_INT_ASSERTED = 0x80000000u;
constexpr uint32_t RCTL_EN = 0x2, RCTL_LPE = 0x20, RCTL_BSEX = 0x02000000, RCTL_SECRC = 0x04000000;
constexpr uint32_t TCTL_EN = 0x2, TCTL_PSP = 0x8;
constexpr uint32_t QUEUE_ENABLE = 1u << 25;   // RXDCTL / TXDCTL
constexpr uint32_t SWSM_SMBI = 0x1, SWSM_SWESMBI = 0x2;
// transmit descriptors: command / type / length dword
constexpr uint32_t TXD_EOP = 1u << 24, TXD_IC = 1u << 26, TXD_RS = 1u << 27, TXD_DEXT = 1u << 29, TXD_VLE = 1u << 30,
                   TXD_TSE = 1u << 31;
constexpr uint32_t ADV_DTYP_CTXT = 0x2;
constexpr uint32_t ADV_POPTS_IXSM = 0x100, ADV_POPTS_TXSM = 0x200;
constexpr uint32_t ADV_TUCMD_IPV4 = 0x400, ADV_TUCMD_L4T_MASK = 0x1800, ADV_TUCMD_L4T_TCP = 0x800, ADV_TUCMD_L4T_UDP = 0x0;
// receive descriptor status
constexpr uint32_t RXD_DD = 0x01, RXD_EOP = 0x02, RXD_IXSM = 0x04, RXD_VP = 0x08;

// PHY: IEEE registers and IGP3 page 0
enum : uint32_t {
    BMCR = 0, BMSR = 1, PHYID1 = 2, PHYID2 = 3, ANAR = 4, ANLPAR = 5, ANER = 6, CTRL1000 = 9, STAT1000 = 10, EXTSTAT = 15,
    IGP_PORT_STATUS = 0x11, IGP_AGC = 0x11, IGP_PAGE = 0x1F,
};
constexpr uint16_t BMCR_RESET = 0x8000, BMCR_AUTOEN = 0x1000, BMCR_ANRESTART = 0x0200;

constexpr uint64_t AUTONEG_NS = 500000000ull;   // as QEMU
constexpr size_t TX_MAX = 0x40000;

// QEMU's 82576 NVM image (words 0-2: MAC address, 0x3F: checksum)
const uint16_t NVM_TEMPLATE[] = {
    0x0000, 0x0000, 0x0000, 0x0d34, 0xffff, 0x2010, 0xffff, 0xffff, 0x1040, 0xffff, 0x002b, 0x0000, 0x8086,
    0x10c9, 0x0000, 0x70c3, 0x0004, 0x10c9, 0x5c00, 0x0000, 0x2880, 0x0014, 0x4a40, 0x0060, 0x6cfb, 0xc7b0,
    0x0abe, 0x0403, 0x0783, 0x10a6, 0x0001, 0x0602, 0x0004, 0x0020, 0x0000, 0x004a, 0x2080, 0x00f5, 0x10ca,
    0x0000, 0x0000, 0x0000, 0x4784, 0x4602, 0x0000, 0x0000, 0x1000, 0xffff, 0x0100, 0x4000, 0x131f, 0x4013,
    0x0100, 0x4000, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0x0000, 0x0003,
};
constexpr size_t NVM_WORDS = 1024;

// queues 0-3 also appear at 0x2800 / 0x3800 + 0x100 * n (the 8254x layout)
uint32_t canonical(uint32_t off) {
    if (off >= 0x2800 && off < 0x2C00 && (off & 0xFF) < QSTRIDE) return RXQ + ((off - 0x2800) >> 8) * QSTRIDE + (off & 0x3F);
    if (off >= 0x3800 && off < 0x3C00 && (off & 0xFF) < QSTRIDE) return TXQ + ((off - 0x3800) >> 8) * QSTRIDE + (off & 0x3F);
    return off;
}
inline uint32_t rxq(int q, uint32_t r) { return RXQ + static_cast<uint32_t>(q) * QSTRIDE + r; }
inline uint32_t txq(int q, uint32_t r) { return TXQ + static_cast<uint32_t>(q) * QSTRIDE + r; }

} // namespace

Igb::Igb(NicHost& host, Backend& backend, const uint8_t mac[6])
    : host_(host), backend_(backend), regs_(MMIO_SIZE / 4, 0), nvm_(NVM_WORDS, 0xFFFF) {
    std::memcpy(mac_, mac, 6);
    std::copy(std::begin(NVM_TEMPLATE), std::end(NVM_TEMPLATE), nvm_.begin());
    for (int k = 0; k < 3; ++k) nvm_[k] = static_cast<uint16_t>(mac[2 * k] | mac[2 * k + 1] << 8);
    uint16_t sum = 0;
    for (int k = 0; k < 0x3F; ++k) sum = static_cast<uint16_t>(sum + nvm_[k]);
    nvm_[0x3F] = static_cast<uint16_t>(0xBABA - sum);
    phy_reset(false);
    link_up_ = backend_.link_up();   // the cable has been in since power-on
    reset();
}

void Igb::reset() {
    std::fill(regs_.begin(), regs_.end(), 0);
    reg(CTRL) = 0x00100241;   // full duplex, set link up, 1000 Mb/s, D3 wake-up capable
    reg(LEDCTL) = 0x07068302;
    reg(PBA) = 0x00000040;
    reg(RXPBS) = 0x40;        // 64 KB receive packet buffer
    reg(TXPBS) = 0x28;
    reg(EEMNGCTL) = 0x000C0000;   // configuration cycle done, both ports
    reg(VET) = 0x8100;
    // loaded from the NVM at reset
    reg(RA) = le32(mac_);
    reg(RA + 4) = static_cast<uint32_t>(mac_[4] | mac_[5] << 8) | 0x80000000u;   // address valid
    for (int q = 0; q < QUEUES; ++q) reg(rxq(q, Q_SRRCTL)) = 0x402;   // 2 KB buffers, legacy descriptors
    reg(rxq(0, Q_DCTL)) = QUEUE_ENABLE | (1u << 16);
    reg(txq(0, Q_DCTL)) = QUEUE_ENABLE;
    for (auto& t : txq_) t = TxQueue{};
    have_rx_pending_ = false;
    rx_pending_.clear();
    host_.set_irq(false);
}

uint32_t Igb::status() const {
    uint32_t v = STATUS_SPEED_1000 | STATUS_PF_RST_DONE;
    if (link_up_) v |= STATUS_LU | STATUS_FD;
    if (!(reg(CTRL) & CTRL_GIO_MASTER_DISABLE)) v |= STATUS_GIO_MASTER_ENABLE;
    return v;
}

uint32_t Igb::eecd() const {
    // NVM present and loaded; access requests are granted at once
    uint32_t v = (reg(EECD) & EECD_REQ) | EECD_PRES | EECD_AUTO_RD | EECD_ADDR_BITS | EECD_SIZE_EX;
    if (v & EECD_REQ) v |= EECD_GNT;
    return v;
}

// ---------------------------------------------------------------------------
// Register access

uint32_t Igb::read(uint32_t offset, int size) {
    if (offset >= MMIO_SIZE) return 0;
    const uint32_t v = read_reg(canonical(offset & ~3u));
    if (size >= 4) return v;
    const uint32_t shift = (offset & 3) * 8;
    return (v >> shift) & ((1u << (size * 8)) - 1);
}

void Igb::write(uint32_t offset, int size, uint32_t value) {
    if (offset >= MMIO_SIZE) return;
    const uint32_t off = canonical(offset & ~3u);
    if (size < 4) {
        const uint32_t shift = (offset & 3) * 8;
        const uint32_t mask = ((1u << (size * 8)) - 1) << shift;
        value = (reg(off) & ~mask) | ((value << shift) & mask);
    }
    write_reg(off, value);
}

uint32_t Igb::io_read(uint32_t offset, int size) {
    if (offset < 4) return ioaddr_;
    if (offset < 8) return read(ioaddr_ & (MMIO_SIZE - 1), size);
    return 0;
}

void Igb::io_write(uint32_t offset, int size, uint32_t value) {
    if (offset < 4) ioaddr_ = value;
    else if (offset < 8) write(ioaddr_ & (MMIO_SIZE - 1), size, value);
}

uint32_t Igb::read_reg(uint32_t off) {
    switch (off) {
    case STATUS:
        return status();
    case EECD:
        return eecd();
    case ICR: {
        uint32_t v = reg(ICR);
        if (v & reg(IMS)) v |= ICR_INT_ASSERTED;
        reg(ICR) = 0;
        update_irq();
        return v;
    }
    case ICS:
        return reg(ICR);
    case EICS:
        return reg(EICR);
    case IMC: case EIMC:
        return 0;
    case SWSM: {   // reading takes the software semaphore (SMBI) when it is free
        const uint32_t v = reg(SWSM);
        reg(SWSM) |= SWSM_SMBI;
        return v;
    }
    default:
        break;
    }
    if (off >= STATS_START && off < STATS_END) {
        // statistics clear on read; the high half of a 64-bit counter clears both halves
        const uint32_t v = reg(off);
        switch (off) {
        case GORCL: case GOTCL: case TORL: case TOTL:
            return v;
        case GORCH: case GOTCH: case TORH: case TOTH:
            reg(off) = 0;
            reg(off - 4) = 0;
            return v;
        default:
            reg(off) = 0;
            return v;
        }
    }
    return reg(off);
}

void Igb::write_reg(uint32_t off, uint32_t v) {
    switch (off) {
    case CTRL: {
        if (v & CTRL_RST) {   // MAC reset (self-clearing); the PHY keeps its state
            reset();
            return;
        }
        const bool phy_released = (reg(CTRL) & CTRL_PHY_RST) && !(v & CTRL_PHY_RST);
        reg(CTRL) = v;
        if (phy_released) phy_reset(true);
        return;
    }
    case STATUS: case FWSM:
        return;   // read only
    case EECD:
        reg(EECD) = v & EECD_REQ;
        return;
    case EERD:
        if (v & NVM_START) {
            const uint32_t a = (v >> 2) & 0x3FFF;
            const uint32_t d = a < nvm_.size() ? nvm_[a] : 0xFFFF;
            reg(EERD) = d << 16 | a << 2 | NVM_DONE;
        } else {
            reg(EERD) = v;
        }
        return;
    case EEWR:
        if (v & NVM_START) {
            const uint32_t a = (v >> 2) & 0x3FFF;
            if (a < nvm_.size()) nvm_[a] = static_cast<uint16_t>(v >> 16);
            reg(EEWR) = (v & ~NVM_START) | NVM_DONE;
        } else {
            reg(EEWR) = v;
        }
        return;
    case MDIC:
        mdic_write(v);
        return;
    case ICR:
        reg(ICR) &= ~v;
        update_irq();
        return;
    case ICS:
        set_cause(v);
        return;
    case IMS:
        reg(IMS) |= v;
        update_irq();
        return;
    case IMC:
        reg(IMS) &= ~v;
        update_irq();
        return;
    case EICR:
        reg(EICR) &= ~v;
        return;
    case EICS:
        reg(EICR) |= v;
        return;
    case EIMS:
        reg(EIMS) |= v;
        return;
    case EIMC:
        reg(EIMS) &= ~v;
        return;
    case SWSM:
        reg(SWSM) = v & (SWSM_SMBI | SWSM_SWESMBI);
        return;
    case RCTL:
        reg(RCTL) = v;
        if (v & RCTL_EN) {
            poll_rx();
        } else if (have_rx_pending_) {   // receiver switched off: the frame waiting for a buffer is lost
            have_rx_pending_ = false;
            ++rx_missed_;
        }
        return;
    case TCTL:
        reg(TCTL) = v;
        for (int q = 0; q < QUEUES; ++q) start_tx(q);
        return;
    default:
        break;
    }
    if (off >= RXQ && off < RXQ + QUEUES * QSTRIDE) {
        switch ((off - RXQ) % QSTRIDE) {
        case Q_LEN: reg(off) = v & 0xFFF80; return;
        case Q_HEAD: reg(off) = v & 0xFFFF; return;
        case Q_TAIL: reg(off) = v & 0xFFFF; poll_rx(); return;   // new buffers: deliver what is waiting
        case Q_DCTL: reg(off) = v; poll_rx(); return;
        default: reg(off) = v; return;
        }
    }
    if (off >= TXQ && off < TXQ + QUEUES * QSTRIDE) {
        const int q = static_cast<int>((off - TXQ) / QSTRIDE);
        switch ((off - TXQ) % QSTRIDE) {
        case Q_LEN: reg(off) = v & 0xFFF80; return;
        case Q_HEAD: reg(off) = v & 0xFFFF; return;
        case Q_TAIL: reg(off) = v & 0xFFFF; start_tx(q); return;
        case Q_DCTL: reg(off) = v; start_tx(q); return;
        default: reg(off) = v; return;
        }
    }
    if (off >= STATS_START && off < STATS_END) return;   // read only
    reg(off) = v;
}

// ---------------------------------------------------------------------------
// PHY (IGP3-class internal copper PHY at MDIO address 1)

void Igb::mdic_write(uint32_t v) {
    const uint32_t r = (v >> 16) & 0x1F, phy_addr = (v >> 21) & 0x1F;
    if (phy_addr != 1) v |= MDIC_ERROR;
    else if (v & MDIC_OP_READ) v = (v & ~0xFFFFu) | phy_read(r);
    else if (v & MDIC_OP_WRITE) phy_write(r, static_cast<uint16_t>(v));
    reg(MDIC) = v | MDIC_READY;
    if (v & MDIC_INT_EN) set_cause(ICR_MDAC);
}

uint16_t Igb::phy_read(uint32_t r) const {
    if (r >= 0x10 && r != IGP_PAGE && (phy_page_ >> 5)) {   // IGP registers on another page
        const auto it = phy_paged_.find((phy_page_ & ~0x1Fu) | r);
        if (it != phy_paged_.end()) return it->second;
        return r == IGP_AGC ? 10 << 9 : 0;   // AGC (cable length) registers: a short cable
    }
    switch (r) {
    case BMSR: return static_cast<uint16_t>(0x7949 | (link_up_ ? 0x0024 : 0));   // + link, auto-negotiation complete
    case PHYID1: return 0x02A8;                                                  // IGP03E1000_E_PHY_ID, revision 1
    case PHYID2: return 0x0391;
    case ANLPAR: return link_up_ ? 0x45E1 : 0;      // acknowledge, pause, 10/100 half/full
    case ANER: return link_up_ ? 0x0001 : 0;
    case STAT1000: return link_up_ ? 0x3C00 : 0;    // partner 1000 half/full, receivers OK
    case EXTSTAT: return 0x3000;                    // 1000BASE-T half/full
    case IGP_PORT_STATUS: return link_up_ ? 0xC600 : 0;   // 1000 Mb/s, link up, full duplex
    case IGP_PAGE: return phy_page_;
    default: return phy_[r];
    }
}

void Igb::phy_write(uint32_t r, uint16_t v) {
    if (r == IGP_PAGE) {
        phy_page_ = v;
        return;
    }
    if (r >= 0x10 && (phy_page_ >> 5)) {
        phy_paged_[(phy_page_ & ~0x1Fu) | r] = v;
        return;
    }
    switch (r) {
    case BMCR:
        if (v & BMCR_RESET) {
            phy_reset(true);
            return;
        }
        phy_[BMCR] = static_cast<uint16_t>(v & ~(BMCR_RESET | BMCR_ANRESTART));
        if ((v & BMCR_ANRESTART) && (v & BMCR_AUTOEN)) start_autoneg();
        return;
    case BMSR: case PHYID1: case PHYID2: case ANLPAR: case ANER: case STAT1000: case EXTSTAT: case IGP_PORT_STATUS:
        return;   // read only
    default:
        phy_[r] = v;
        return;
    }
}

void Igb::phy_reset(bool renegotiate) {
    std::fill(std::begin(phy_), std::end(phy_), 0);
    phy_[BMCR] = 0x1140;       // auto-negotiation, full duplex, 1000 Mb/s
    phy_[ANAR] = 0x0DE1;
    phy_[CTRL1000] = 0x0300;   // advertise 1000 half/full
    phy_page_ = 0;
    phy_paged_.clear();
    if (renegotiate) start_autoneg();
}

void Igb::start_autoneg() {
    // the link drops while the PHY negotiates again
    link_up_ = false;
    autoneg_due_ = host_.now_ns() + AUTONEG_NS;
}

// ---------------------------------------------------------------------------
// Interrupts and time

void Igb::set_cause(uint32_t bits) {
    reg(ICR) |= bits;
    update_irq();
}

void Igb::update_irq() { host_.set_irq((reg(ICR) & reg(IMS)) != 0); }

uint64_t Igb::next_event_ns() const {
    // a frame from the network is taken as soon as the simulation notices it,
    // unless one is already waiting for receive buffers (writing RDT retries it)
    if (!have_rx_pending_ && backend_.rx_pending()) return 0;
    return autoneg_due_;
}

void Igb::advance(uint64_t now) {
    if (now >= autoneg_due_) {
        autoneg_due_ = UINT64_MAX;
        if (backend_.link_up()) {
            link_up_ = true;
            set_cause(ICR_LSC);
        }
    }
    if (!have_rx_pending_ && backend_.rx_pending()) {
        if (rx_ready()) {
            poll_rx();
        } else {
            // receiver off, no queue enabled or link down: the frame is never seen
            Frame drop;
            while (backend_.receive(drop)) ++rx_missed_;
        }
    }
}

void Igb::count(uint32_t lo, uint64_t add) {
    const uint64_t v = (static_cast<uint64_t>(reg(lo + 4)) << 32 | reg(lo)) + add;
    reg(lo) = static_cast<uint32_t>(v);
    reg(lo + 4) = static_cast<uint32_t>(v >> 32);
}

// ---------------------------------------------------------------------------
// Transmit

void Igb::start_tx(int q) {
    if (!(reg(TCTL) & TCTL_EN) || !(reg(txq(q, Q_DCTL)) & QUEUE_ENABLE)) return;
    const uint32_t ring = reg(txq(q, Q_LEN)) / 16;
    const uint32_t tail = reg(txq(q, Q_TAIL));
    if (!ring || reg(txq(q, Q_HEAD)) == tail) return;
    const uint64_t base = static_cast<uint64_t>(reg(txq(q, Q_BAH))) << 32 | reg(txq(q, Q_BAL));
    uint32_t cause = 0;
    for (uint32_t guard = 0; reg(txq(q, Q_HEAD)) != tail && guard < ring; ++guard) {
        uint32_t& head = reg(txq(q, Q_HEAD));
        if (head >= ring) {   // bogus head: stop
            head = 0;
            break;
        }
        const uint64_t addr = base + 16ull * head;
        uint8_t d[16];
        host_.dma_read(addr, d, 16);
        process_tx(q, d);
        const uint32_t cmd = le32(d + 8);
        if (cmd & TXD_RS) {   // report status: descriptor done
            const uint32_t st = (cmd & TXD_DEXT) ? 0x1u : (le32(d + 12) | 0x1u) & ~0xEu;
            host_.dma_write(addr + 12, &st, 4);
            cause |= ICR_TXDW;
        }
        if (++head >= ring) head = 0;
    }
    const uint32_t wbal = reg(txq(q, Q_WBAL));
    if (wbal & 1) {   // head write-back
        const uint64_t wb = (static_cast<uint64_t>(reg(txq(q, Q_WBAH))) << 32 | wbal) & ~3ull;
        const uint32_t head = reg(txq(q, Q_HEAD));
        host_.dma_write(wb, &head, 4);
    }
    if (reg(txq(q, Q_HEAD)) == tail) cause |= ICR_TXQE;
    set_cause(cause);
}

void Igb::process_tx(int q, const uint8_t* d) {
    TxQueue& t = txq_[q];
    const uint64_t addr = le64(d);
    const uint32_t cmd = le32(d + 8), olinfo = le32(d + 12);
    const bool ext = cmd & TXD_DEXT;
    if (ext && ((cmd >> 20) & 0xF) == ADV_DTYP_CTXT) {   // advanced context descriptor
        TxContext& c = t.ctx[(olinfo >> 4) & 1];
        c.vlan_macip_lens = le32(d);
        c.type_tucmd = cmd;
        c.mss_l4len_idx = olinfo;
        return;
    }
    if (t.data.empty()) {   // the first descriptor of a packet carries its options
        t.vle = cmd & TXD_VLE;
        if (ext) {   // advanced data descriptor
            t.tse = cmd & TXD_TSE;
            t.ixsm = olinfo & ADV_POPTS_IXSM;
            t.txsm = olinfo & ADV_POPTS_TXSM;
            t.ctx_idx = (olinfo >> 4) & 1;
            t.vlan = static_cast<uint16_t>(t.ctx[t.ctx_idx].vlan_macip_lens >> 16);
            t.legacy_ic = false;
        } else {     // legacy descriptor
            t.tse = t.ixsm = t.txsm = false;
            t.vlan = static_cast<uint16_t>(olinfo >> 16);
            t.legacy_ic = cmd & TXD_IC;
            t.cso = static_cast<uint8_t>(cmd >> 16);
            t.css = static_cast<uint8_t>(olinfo >> 8);
        }
    }
    const uint32_t len = cmd & 0xFFFF;
    if (len && addr) {
        const size_t take = std::min<size_t>(len, TX_MAX - t.data.size());
        const size_t at = t.data.size();
        t.data.resize(at + take);
        host_.dma_read(addr, t.data.data() + at, take);
    }
    if (cmd & TXD_EOP) finish_tx_packet(q);
}

void Igb::finish_tx_packet(int q) {
    TxQueue& t = txq_[q];
    std::vector<uint8_t>& p = t.data;
    if (t.legacy_ic) put_checksum(p, t.cso, t.css, 0);
    const TxContext& x = t.ctx[t.ctx_idx];
    const uint32_t maclen = (x.vlan_macip_lens >> 9) & 0x7F, iplen = x.vlan_macip_lens & 0x1FF;
    const uint32_t l4t = x.type_tucmd & ADV_TUCMD_L4T_MASK;
    TxOffload c;
    c.ipv4 = x.type_tucmd & ADV_TUCMD_IPV4;
    c.tcp = l4t == ADV_TUCMD_L4T_TCP;
    c.ipcss = maclen;
    c.ipcso = maclen + 10;
    c.ipcse = iplen ? maclen + iplen - 1 : 0;
    c.tucss = maclen + iplen;
    c.tucso = c.tucss + (c.tcp ? 16 : 6);
    c.hdr_len = maclen + iplen + ((x.mss_l4len_idx >> 8) & 0xFF);
    c.mss = x.mss_l4len_idx >> 16;
    const bool l4sum = t.txsm && (c.tcp || l4t == ADV_TUCMD_L4T_UDP);   // SCTP's CRC is not modelled
    const bool vle = t.vle;
    const uint16_t vlan = t.vlan;
    tx_offload(p, c, t.tse, t.ixsm && c.ipv4, l4sum, [this, vle, vlan](std::vector<uint8_t>& f) {
        if (f.size() < 14) return;
        if (vle) {   // insert the 802.1Q tag
            const uint8_t tag[4] = {static_cast<uint8_t>(reg(VET) >> 8), static_cast<uint8_t>(reg(VET)),
                                    static_cast<uint8_t>(vlan >> 8), static_cast<uint8_t>(vlan)};
            f.insert(f.begin() + 12, tag, tag + 4);
        }
        transmit(f);
    });
    p.clear();
}

void Igb::transmit(std::vector<uint8_t>& f) {
    if ((reg(TCTL) & TCTL_PSP) && f.size() < 60) f.resize(60, 0);
    ++tx_frames_;
    tx_bytes_ += f.size();
    ++reg(TPT);
    ++reg(GPTC);
    count(GOTCL, f.size() + 4);
    count(TOTL, f.size() + 4);
    if (f[0] & 1) ++reg((f[0] == 0xFF && f[1] == 0xFF) ? BPTC : MPTC);
    if (pcap_) pcap_->write(host_.now_ns(), f.data(), f.size());
    if (link_up_) backend_.send(f.data(), f.size());
}

// ---------------------------------------------------------------------------
// Receive

bool Igb::rx_ready() const { return link_up_ && (reg(RCTL) & RCTL_EN) && rx_queue() >= 0; }

int Igb::rx_queue() const {
    for (int q = 0; q < QUEUES; ++q)
        if ((reg(rxq(q, Q_DCTL)) & QUEUE_ENABLE) && reg(rxq(q, Q_LEN))) return q;
    return -1;
}

uint32_t Igb::rx_buffer_size(int q) const {
    if (const uint32_t kb = reg(rxq(q, Q_SRRCTL)) & 0x7F) return kb * 1024;
    const uint32_t r = reg(RCTL), bsize = (r >> 16) & 3;
    if (r & RCTL_BSEX) {
        static const uint32_t ext[4] = {2048, 16384, 8192, 4096};
        return ext[bsize];
    }
    static const uint32_t normal[4] = {2048, 1024, 512, 256};
    return normal[bsize];
}

bool Igb::rx_buffers_for(int q, size_t bytes) const {
    const uint32_t ring = reg(rxq(q, Q_LEN)) / 16, head = reg(rxq(q, Q_HEAD)), tail = reg(rxq(q, Q_TAIL));
    if (!ring || head == tail || head >= ring) return false;
    const uint32_t free = tail > head ? tail - head : ring + tail - head;
    return bytes <= static_cast<size_t>(free) * rx_buffer_size(q);
}

bool Igb::accept(const uint8_t* f) const {
    return rx_address_filter(f, reg(RCTL), &regs_[MTA >> 2], [this](uint32_t k, uint32_t& lo, uint32_t& hi) {
        if (k >= 24) return false;
        const uint32_t at = k < 16 ? RA + 8 * k : RA_HI + 8 * (k - 16);
        lo = reg(at);
        hi = reg(at + 4);
        return true;
    });
}

// Write one frame into the receive ring. false: not enough free buffers yet.
bool Igb::receive(Frame& f) {
    if (f.size() < 14) return true;
    const int q = rx_queue();
    if (q < 0) {
        ++rx_missed_;
        return true;
    }
    const bool strip = (reg(CTRL) & CTRL_VME) && f.size() >= 18 && be16(&f[12]) == (reg(VET) & 0xFFFF);
    const size_t wire = std::max<size_t>(f.size() - (strip ? 4 : 0), 60);
    const uint32_t rlpml = reg(RLPML) & 0x3FFF;
    const size_t max_len = (reg(RCTL) & RCTL_LPE) ? (rlpml ? rlpml : 16384) : 1522;
    if (wire > max_len || !accept(f.data())) {
        ++rx_filtered_;
        return true;
    }
    const bool fcs = !(reg(RCTL) & RCTL_SECRC);
    if (!rx_buffers_for(q, wire + (fcs ? 4 : 0))) return false;

    if (pcap_) pcap_->write(host_.now_ns(), f.data(), f.size());
    uint16_t vlan = 0;
    if (strip) {
        vlan = be16(&f[14]);
        f.erase(f.begin() + 12, f.begin() + 16);
    }
    if (f.size() < 60) f.resize(60, 0);
    const size_t size = f.size();
    if (fcs) {   // the controller stores the frame check sequence unless told to strip it
        const uint32_t crc = crc32_ethernet(f.data(), size);
        for (int k = 0; k < 4; ++k) f.push_back(static_cast<uint8_t>(crc >> (8 * k)));
    }
    const size_t total = f.size();
    const uint32_t ring = reg(rxq(q, Q_LEN)) / 16, bufsize = rx_buffer_size(q);
    const uint64_t base = static_cast<uint64_t>(reg(rxq(q, Q_BAH))) << 32 | reg(rxq(q, Q_BAL));
    const bool advanced = (reg(rxq(q, Q_SRRCTL)) >> 25) & 7;
    size_t off = 0;
    while (off < total) {
        uint32_t& head = reg(rxq(q, Q_HEAD));
        const uint64_t addr = base + 16ull * head;
        uint8_t d[16];
        host_.dma_read(addr, d, 16);
        const uint64_t buf = le64(d);
        const size_t n = std::min<size_t>(total - off, bufsize);
        if (buf) host_.dma_write(buf, f.data() + off, n);
        off += n;
        const bool eop = off >= total;
        std::memset(d, 0, 16);
        if (advanced) {   // write-back: status / errors, length, VLAN tag
            const uint32_t st = RXD_DD | (eop ? RXD_EOP : 0) | (strip ? RXD_VP : 0);
            std::memcpy(d + 8, &st, 4);
            d[12] = static_cast<uint8_t>(n);
            d[13] = static_cast<uint8_t>(n >> 8);
        } else {          // legacy: length, checksum, status, errors, special
            d[8] = static_cast<uint8_t>(n);
            d[9] = static_cast<uint8_t>(n >> 8);
            d[12] = static_cast<uint8_t>(RXD_DD | (eop ? RXD_EOP | RXD_IXSM : 0) | (strip ? RXD_VP : 0));
        }
        d[14] = static_cast<uint8_t>(vlan);
        d[15] = static_cast<uint8_t>(vlan >> 8);
        host_.dma_write(addr, d, 16);
        if (++head >= ring) head = 0;
    }
    ++rx_frames_;
    rx_bytes_ += size;
    ++reg(TPR);
    ++reg(GPRC);
    count(GORCL, total);
    count(TORL, total);
    if (f[0] & 1) ++reg((f[0] == 0xFF && f[1] == 0xFF) ? BPRC : MPRC);
    uint32_t cause = ICR_RXDW;
    const uint32_t head = reg(rxq(q, Q_HEAD)), tail = reg(rxq(q, Q_TAIL));
    const uint32_t free = tail >= head ? tail - head : ring + tail - head;
    if (free <= (ring >> (((reg(RCTL) >> 8) & 3) + 1))) cause |= ICR_RXDMT0;
    set_cause(cause);
    return true;
}

void Igb::poll_rx() {
    if (!rx_ready()) return;
    while (true) {
        if (!have_rx_pending_) {
            if (!backend_.receive(rx_pending_)) return;
            have_rx_pending_ = true;
        }
        if (!receive(rx_pending_)) return;   // wait for the guest to return buffers
        have_rx_pending_ = false;
    }
}

void Igb::print_statistics(std::FILE* out) const {
    std::fprintf(out,
                 "  igb %02x:%02x:%02x:%02x:%02x:%02x: %s, tx %llu frames / %llu bytes, rx %llu frames / %llu bytes, "
                 "%llu filtered, %llu dropped (rx off), %llu dropped (backend queue full)\n",
                 mac_[0], mac_[1], mac_[2], mac_[3], mac_[4], mac_[5], backend_.describe().c_str(),
                 static_cast<unsigned long long>(tx_frames_), static_cast<unsigned long long>(tx_bytes_),
                 static_cast<unsigned long long>(rx_frames_), static_cast<unsigned long long>(rx_bytes_),
                 static_cast<unsigned long long>(rx_filtered_), static_cast<unsigned long long>(rx_missed_),
                 static_cast<unsigned long long>(backend_.frames_dropped()));
}

} // namespace rtos_sim::net

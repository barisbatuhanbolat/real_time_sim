// Intel 82540EM (e1000) model. See include/net/e1000.hpp.

#include "net/e1000.hpp"

#include "nic_util.hpp"

#include <algorithm>
#include <cstring>

namespace rtos_sim::net {

using namespace util;

namespace {

// registers (byte offsets)
enum : uint32_t {
    CTRL = 0x0000, STATUS = 0x0008, EECD = 0x0010, EERD = 0x0014, MDIC = 0x0020, VET = 0x0038,
    ICR = 0x00C0, ICS = 0x00C8, IMS = 0x00D0, IMC = 0x00D8,
    RCTL = 0x0100, TCTL = 0x0400, LEDCTL = 0x0E00, PBA = 0x1000,
    RDBAL = 0x2800, RDBAH = 0x2804, RDLEN = 0x2808, RDH = 0x2810, RDT = 0x2818,
    TDBAL = 0x3800, TDBAH = 0x3804, TDLEN = 0x3808, TDH = 0x3810, TDT = 0x3818,
    STATS_START = 0x4000, STATS_END = 0x4100,
    GPRC = 0x4074, BPRC = 0x4078, MPRC = 0x407C, GPTC = 0x4080, GORCL = 0x4088, GORCH = 0x408C,
    GOTCL = 0x4090, GOTCH = 0x4094, TORL = 0x40C0, TORH = 0x40C4, TOTL = 0x40C8, TOTH = 0x40CC, TPR = 0x40D0,
    TPT = 0x40D4, MPTC = 0x40F0, BPTC = 0x40F4,
    MTA = 0x5200, RA = 0x5400, MANC = 0x5820,
};

constexpr uint32_t CTRL_RST = 1u << 26, CTRL_VME = 1u << 30;
constexpr uint32_t STATUS_LU = 0x2;
constexpr uint32_t EECD_SK = 0x1, EECD_CS = 0x2, EECD_DI = 0x4, EECD_DO = 0x8, EECD_FWE = 0x30, EECD_REQ = 0x40,
                   EECD_GNT = 0x80, EECD_PRES = 0x100;
constexpr uint32_t EERD_START = 0x1, EERD_DONE = 0x10;
constexpr uint32_t MDIC_OP_WRITE = 1u << 26, MDIC_OP_READ = 1u << 27, MDIC_READY = 1u << 28, MDIC_INT_EN = 1u << 29,
                   MDIC_ERROR = 1u << 30;
constexpr uint32_t ICR_TXDW = 0x01, ICR_TXQE = 0x02, ICR_LSC = 0x04, ICR_RXDMT0 = 0x10, ICR_RXT0 = 0x80,
                   ICR_MDAC = 0x200;
constexpr uint32_t RCTL_EN = 0x2, RCTL_LPE = 0x20,
                   RCTL_BSEX = 0x02000000, RCTL_SECRC = 0x04000000;
constexpr uint32_t TCTL_EN = 0x2, TCTL_PSP = 0x8;
// transmit descriptor command bits (in the lower dword)
constexpr uint32_t TXD_EOP = 0x01000000, TXD_IC_TSE = 0x04000000, TXD_RS = 0x08000000, TXD_RPS = 0x10000000,
                   TXD_DEXT = 0x20000000, TXD_VLE = 0x40000000, TXD_DTYP_D = 0x00100000;
constexpr uint32_t TXD_CMD_TCP = 0x01000000, TXD_CMD_IP = 0x02000000;
constexpr uint8_t RXD_DD = 0x01, RXD_EOP = 0x02, RXD_IXSM = 0x04;

// PHY (Marvell 88E1011, MII registers)
enum : uint32_t { BMCR = 0, BMSR = 1, PHYID1 = 2, PHYID2 = 3, ANAR = 4, ANLPAR = 5, ANER = 6, CTRL1000 = 9, STAT1000 = 10,
                  M88_SPEC_CTRL = 0x10, M88_SPEC_STATUS = 0x11, M88_EXT_SPEC_CTRL = 0x14, M88_RX_ERR = 0x15 };
constexpr uint16_t BMCR_RESET = 0x8000, BMCR_AUTOEN = 0x1000, BMCR_ANRESTART = 0x0200;
constexpr uint16_t BMSR_LINK = 0x0004, BMSR_AN_COMP = 0x0020;
constexpr uint16_t ANLPAR_ACK = 0x4000;
constexpr uint8_t PHY_R = 1, PHY_W = 2;
constexpr uint8_t phy_cap(uint32_t r) {
    switch (r) {
    case BMCR: case ANAR: case CTRL1000: case M88_SPEC_CTRL: case M88_EXT_SPEC_CTRL: return PHY_R | PHY_W;
    case BMSR: case PHYID1: case PHYID2: case ANLPAR: case ANER: case STAT1000: case M88_SPEC_STATUS: case M88_RX_ERR:
        return PHY_R;
    default: return 0;
    }
}

constexpr uint64_t AUTONEG_NS = 500000000ull;   // as QEMU
constexpr size_t TX_MAX = 0x40000;

// QEMU's 82540EM EEPROM image (words 0-2: MAC address, 63: checksum)
const uint16_t EEPROM_TEMPLATE[64] = {
    0x0000, 0x0000, 0x0000, 0x0000, 0xffff, 0x0000, 0x0000, 0x0000, 0x3000, 0x1000, 0x6403, E1000::DEVICE_ID,
    0x8086, E1000::DEVICE_ID, 0x8086, 0x3040, 0x0008, 0x2000, 0x7e14, 0x0048, 0x1000, 0x00d8, 0x0000, 0x2700,
    0x6cc9, 0x3150, 0x0722, 0x040b, 0x0984, 0x0000, 0xc000, 0x0706, 0x1008, 0x0000, 0x0f04, 0x7fff,
    0x4d01, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    0x0100, 0x4000, 0x121c, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    0xffff, 0xffff, 0xffff, 0x0000,
};

} // namespace

E1000::E1000(NicHost& host, Backend& backend, const uint8_t mac[6])
    : host_(host), backend_(backend), regs_(MMIO_SIZE / 4, 0) {
    std::memcpy(mac_, mac, 6);
    std::memcpy(eeprom_, EEPROM_TEMPLATE, sizeof eeprom_);
    for (int k = 0; k < 3; ++k) eeprom_[k] = static_cast<uint16_t>(mac[2 * k] | mac[2 * k + 1] << 8);
    uint16_t sum = 0;
    for (int k = 0; k < 63; ++k) sum = static_cast<uint16_t>(sum + eeprom_[k]);
    eeprom_[63] = static_cast<uint16_t>(0xBABA - sum);
    link_up_ = backend_.link_up();
    // PHY power-on state (QEMU): link up, auto-negotiation not yet completed
    phy_[BMCR] = 0x1140;
    phy_[BMSR] = 0x794D;
    phy_[PHYID1] = 0x0141;
    phy_[PHYID2] = 0x0C20;
    phy_[ANAR] = 0x0DE1;
    phy_[ANLPAR] = 0x01E0;
    phy_[CTRL1000] = 0x0E00;
    phy_[STAT1000] = 0x3C00;
    phy_[M88_SPEC_CTRL] = 0x0360;
    phy_[M88_SPEC_STATUS] = 0xAC00;
    phy_[M88_EXT_SPEC_CTRL] = 0x0D60;
    if (!link_up_) phy_[BMSR] &= static_cast<uint16_t>(~BMSR_LINK);
    reset();
}

void E1000::reset() {
    std::fill(regs_.begin(), regs_.end(), 0);
    reg(CTRL) = 0x00140240;   // SWDPIN2 | SWDPIN0 | SPD_1000 | SLU
    reg(PBA) = 0x00100030;
    reg(LEDCTL) = 0x00000602;
    reg(MANC) = 0x0022A100;
    reg(VET) = 0x8100;
    reg(RA) = le32(mac_);
    reg(RA + 4) = static_cast<uint32_t>(mac_[4] | mac_[5] << 8) | 0x80000000u;   // address valid
    ee_ = {};
    tx_.data.clear();
    ctx_ = {};
    have_rx_pending_ = false;
    rx_pending_.clear();
    host_.set_irq(false);
}

uint32_t E1000::status() const {
    // GIO master enable, 1000 Mb/s, full duplex (QEMU's value)
    return 0x80080783u & (link_up_ ? ~0u : ~STATUS_LU);
}

// ---------------------------------------------------------------------------
// Register access

uint32_t E1000::read(uint32_t offset, int size) {
    if (offset >= MMIO_SIZE) return 0;
    const uint32_t aligned = offset & ~3u;
    const uint32_t v = read_reg(aligned);
    if (size >= 4) return v;
    const uint32_t shift = (offset & 3) * 8;
    return (v >> shift) & ((1u << (size * 8)) - 1);
}

void E1000::write(uint32_t offset, int size, uint32_t value) {
    if (offset >= MMIO_SIZE) return;
    const uint32_t aligned = offset & ~3u;
    if (size < 4) {
        const uint32_t shift = (offset & 3) * 8;
        const uint32_t mask = ((1u << (size * 8)) - 1) << shift;
        value = (reg(aligned) & ~mask) | ((value << shift) & mask);
    }
    write_reg(aligned, value);
}

uint32_t E1000::io_read(uint32_t offset, int size) {
    if (offset < 4) return ioaddr_;
    if (offset < 8) return read(ioaddr_ & (MMIO_SIZE - 1), size);
    return 0;
}

void E1000::io_write(uint32_t offset, int size, uint32_t value) {
    if (offset < 4) ioaddr_ = value;
    else if (offset < 8) write(ioaddr_ & (MMIO_SIZE - 1), size, value);
}

uint32_t E1000::read_reg(uint32_t off) {
    switch (off) {
    case STATUS:
        return status();
    case EECD:
        return eecd_read();
    case EERD: {
        const uint32_t v = reg(EERD);
        if (!(v & EERD_START)) return v;
        const uint32_t index = v >> 8;
        if (index > 63) return v | EERD_DONE;
        return static_cast<uint32_t>(eeprom_[index]) << 16 | EERD_DONE | v;
    }
    case ICR: {
        const uint32_t v = reg(ICR);
        reg(ICR) = 0;
        update_irq();
        return v;
    }
    case ICS:
        return reg(ICR);
    case IMC:
        return 0;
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

void E1000::write_reg(uint32_t off, uint32_t v) {
    switch (off) {
    case CTRL:
        if (v & CTRL_RST) {
            reset();
            return;
        }
        reg(CTRL) = v;
        return;
    case STATUS:
        return;
    case EECD:
        eecd_write(v);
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
    case RCTL:
        reg(RCTL) = v;
        if (v & RCTL_EN) {
            poll_rx();
        } else if (have_rx_pending_) {   // receiver switched off: the frame waiting for a buffer is lost
            have_rx_pending_ = false;
            ++rx_missed_;
        }
        return;
    case RDLEN: case TDLEN:
        reg(off) = v & 0xFFF80;
        return;
    case RDH: case TDH:
        reg(off) = v & 0xFFFF;
        return;
    case RDT:
        reg(RDT) = v & 0xFFFF;
        poll_rx();   // new buffers: deliver what is waiting
        return;
    case TDT:
        reg(TDT) = v & 0xFFFF;
        start_tx();
        return;
    case TCTL:
        reg(TCTL) = v;
        start_tx();
        return;
    default:
        break;
    }
    if (off >= STATS_START && off < STATS_END) return;   // read only
    reg(off) = v;
}

// ---------------------------------------------------------------------------
// EEPROM (Microwire, 64 x 16 bit) and PHY

uint32_t E1000::eecd_read() const {
    uint32_t v = EECD_PRES | EECD_GNT | ee_.old_eecd;
    if (!ee_.reading || ((eeprom_[(ee_.bitnum_out >> 4) & 0x3F] >> ((ee_.bitnum_out & 0xF) ^ 0xF)) & 1)) v |= EECD_DO;
    return v;
}

void E1000::eecd_write(uint32_t v) {
    const uint32_t old = ee_.old_eecd;
    ee_.old_eecd = v & (EECD_SK | EECD_CS | EECD_DI | EECD_FWE | EECD_REQ);
    if (!(v & EECD_CS)) return;           // chip not selected
    if ((v ^ old) & EECD_CS) {            // select: start a new command
        ee_.val_in = 0;
        ee_.bitnum_in = 0;
        ee_.bitnum_out = 0;
        ee_.reading = false;
    }
    if (!((v ^ old) & EECD_SK)) return;   // no clock edge
    if (!(v & EECD_SK)) {                 // falling edge: next output bit
        ++ee_.bitnum_out;
        return;
    }
    ee_.val_in = (ee_.val_in << 1) | ((v & EECD_DI) ? 1 : 0);
    if (++ee_.bitnum_in == 9 && !ee_.reading) {   // 3-bit opcode + 6-bit address
        ee_.bitnum_out = static_cast<int>((ee_.val_in & 0x3F) << 4) - 1;
        ee_.reading = ((ee_.val_in >> 6) & 7) == 6;   // READ
    }
}

void E1000::mdic_write(uint32_t v) {
    const uint32_t data = v & 0xFFFF;
    const uint32_t r = (v >> 16) & 0x1F;
    const uint32_t phy_addr = (v >> 21) & 0x1F;
    if (phy_addr != 1) {
        v = reg(MDIC) | MDIC_ERROR;
    } else if (v & MDIC_OP_READ) {
        if (!(phy_cap(r) & PHY_R)) v |= MDIC_ERROR;
        else v = (v ^ data) | phy_[r];
    } else if (v & MDIC_OP_WRITE) {
        if (!(phy_cap(r) & PHY_W)) v |= MDIC_ERROR;
        else phy_write(r, static_cast<uint16_t>(data));
    }
    reg(MDIC) = v | MDIC_READY;
    if (v & MDIC_INT_EN) set_cause(ICR_MDAC);
}

void E1000::phy_write(uint32_t r, uint16_t v) {
    if (r != BMCR) {
        phy_[r] = v;
        return;
    }
    // reset and restart are self-clearing; restarting auto-negotiation takes the link down for 500 ms
    phy_[BMCR] = v & static_cast<uint16_t>(~(0x3F | BMCR_RESET | BMCR_ANRESTART));
    if ((v & BMCR_ANRESTART) && (v & BMCR_AUTOEN) && link_up_) {
        phy_[BMSR] &= static_cast<uint16_t>(~(BMSR_LINK | BMSR_AN_COMP));
        phy_[ANLPAR] &= static_cast<uint16_t>(~ANLPAR_ACK);
        link_up_ = false;
        autoneg_due_ = host_.now_ns() + AUTONEG_NS;
    }
}

// ---------------------------------------------------------------------------
// Interrupts and time

void E1000::set_cause(uint32_t bits) {
    reg(ICR) |= bits;
    update_irq();
}

void E1000::update_irq() { host_.set_irq((reg(ICR) & reg(IMS)) != 0); }

uint64_t E1000::next_event_ns() const {
    // A frame from the network is taken as soon as the simulation notices it,
    // unless one is already waiting for the guest to return receive buffers
    // (writing RDT retries that one).
    if (!have_rx_pending_ && backend_.rx_pending()) return 0;
    return autoneg_due_;
}

void E1000::advance(uint64_t now) {
    if (now >= autoneg_due_) {
        autoneg_due_ = UINT64_MAX;
        if (backend_.link_up()) {
            link_up_ = true;
            phy_[BMSR] |= BMSR_LINK | BMSR_AN_COMP;
            phy_[ANLPAR] |= ANLPAR_ACK;
            set_cause(ICR_LSC);
        }
    }
    if (!have_rx_pending_ && backend_.rx_pending()) {
        if (rx_ready()) {
            poll_rx();
        } else {
            // receiver off or link down: the frame is never seen
            Frame drop;
            while (backend_.receive(drop)) ++rx_missed_;
        }
    }
}

void E1000::count(uint32_t lo, uint64_t add) {
    const uint64_t v = (static_cast<uint64_t>(reg(lo + 4)) << 32 | reg(lo)) + add;
    reg(lo) = static_cast<uint32_t>(v);
    reg(lo + 4) = static_cast<uint32_t>(v >> 32);
}

// ---------------------------------------------------------------------------
// Transmit

void E1000::start_tx() {
    if (!(reg(TCTL) & TCTL_EN)) return;
    const uint32_t ring = reg(TDLEN) / 16;
    if (!ring) return;
    const uint64_t base = static_cast<uint64_t>(reg(TDBAH)) << 32 | reg(TDBAL);
    uint32_t cause = ICR_TXQE;
    for (uint32_t guard = 0; reg(TDH) != reg(TDT) && guard < ring; ++guard) {
        if (reg(TDH) >= ring) {   // bogus head: stop like QEMU
            reg(TDH) = 0;
            break;
        }
        const uint64_t addr = base + 16ull * reg(TDH);
        uint8_t d[16];
        host_.dma_read(addr, d, 16);
        process_tx(d);
        const uint32_t lower = le32(d + 8);
        if (lower & (TXD_RS | TXD_RPS)) {
            const uint32_t upper = (le32(d + 12) | 0x1) & ~0xEu;   // DD, clear EC / LC / TU
            host_.dma_write(addr + 12, &upper, 4);
            cause |= ICR_TXDW;
        }
        if (++reg(TDH) >= ring) reg(TDH) = 0;
    }
    set_cause(cause);
}

void E1000::process_tx(const uint8_t* d) {
    const uint64_t addr = static_cast<uint64_t>(le32(d + 4)) << 32 | le32(d);
    const uint32_t lower = le32(d + 8), upper = le32(d + 12);
    if ((lower & TXD_DEXT) && !(lower & TXD_DTYP_D)) {
        // context descriptor: offload parameters for the following packets
        ctx_.ipcss = d[0];
        ctx_.ipcso = d[1];
        ctx_.ipcse = static_cast<uint16_t>(d[2] | d[3] << 8);
        ctx_.tucss = d[4];
        ctx_.tucso = d[5];
        ctx_.tucse = static_cast<uint16_t>(d[6] | d[7] << 8);
        ctx_.paylen = lower & 0xFFFFF;
        ctx_.ip = lower & TXD_CMD_IP;
        ctx_.tcp = lower & TXD_CMD_TCP;
        ctx_.tse = lower & TXD_IC_TSE;
        ctx_.hdr_len = d[13];
        ctx_.mss = static_cast<uint16_t>(d[14] | d[15] << 8);
        return;
    }
    const bool ext = lower & TXD_DEXT;
    const uint32_t len = ext ? (lower & 0xFFFFF) : (lower & 0xFFFF);
    if (tx_.data.empty()) {   // first descriptor of a packet carries its options
        tx_.vle = lower & TXD_VLE;
        tx_.vlan = static_cast<uint16_t>(upper >> 16);
        if (ext) {
            tx_.tse = lower & TXD_IC_TSE;
            tx_.ixsm = upper & 0x100;
            tx_.txsm = upper & 0x200;
            tx_.legacy_ic = false;
        } else {
            tx_.tse = tx_.ixsm = tx_.txsm = false;
            tx_.legacy_ic = lower & TXD_IC_TSE;
            tx_.cso = static_cast<uint8_t>(lower >> 16);
            tx_.css = static_cast<uint8_t>(upper >> 8);
        }
    }
    if (len && addr) {
        const size_t take = std::min<size_t>(len, TX_MAX - tx_.data.size());
        const size_t at = tx_.data.size();
        tx_.data.resize(at + take);
        host_.dma_read(addr, tx_.data.data() + at, take);
    }
    if (lower & TXD_EOP) finish_tx_packet();
}

void E1000::finish_tx_packet() {
    std::vector<uint8_t>& p = tx_.data;
    if (tx_.legacy_ic) put_checksum(p, tx_.cso, tx_.css, 0);
    TxOffload c;
    c.ipcss = ctx_.ipcss;
    c.ipcso = ctx_.ipcso;
    c.ipcse = ctx_.ipcse;
    c.tucss = ctx_.tucss;
    c.tucso = ctx_.tucso;
    c.tucse = ctx_.tucse;
    c.hdr_len = ctx_.hdr_len;
    c.mss = ctx_.mss;
    c.ipv4 = ctx_.ip;
    c.tcp = ctx_.tcp;
    tx_offload(p, c, tx_.tse && ctx_.tse, tx_.ixsm, tx_.txsm, [this](std::vector<uint8_t>& f) { transmit(f); });
    p.clear();
}

void E1000::transmit(std::vector<uint8_t>& f) {
    if (f.size() < 14) return;
    if (tx_.vle && (reg(CTRL) & CTRL_VME)) {   // insert the 802.1Q tag
        const uint8_t tag[4] = {static_cast<uint8_t>(reg(VET) >> 8), static_cast<uint8_t>(reg(VET)),
                                static_cast<uint8_t>(tx_.vlan >> 8), static_cast<uint8_t>(tx_.vlan)};
        f.insert(f.begin() + 12, tag, tag + 4);
    }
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

bool E1000::rx_ready() const { return link_up_ && (reg(RCTL) & RCTL_EN); }

uint32_t E1000::rx_buffer_size() const {
    const uint32_t r = reg(RCTL);
    const uint32_t bsize = (r >> 16) & 3;
    if (r & RCTL_BSEX) {
        static const uint32_t ext[4] = {2048, 16384, 8192, 4096};
        return ext[bsize];
    }
    static const uint32_t normal[4] = {2048, 1024, 512, 256};
    return normal[bsize];
}

bool E1000::rx_buffers_for(size_t bytes) const {
    const uint32_t ring = reg(RDLEN) / 16, head = reg(RDH), tail = reg(RDT);
    if (!ring || head == tail || head >= ring) return false;
    const uint32_t free = tail > head ? tail - head : ring + tail - head;
    return bytes <= static_cast<size_t>(free) * rx_buffer_size();
}

bool E1000::accept(const uint8_t* f) const {
    return rx_address_filter(f, reg(RCTL), &regs_[MTA >> 2], [this](uint32_t k, uint32_t& lo, uint32_t& hi) {
        if (k >= 16) return false;
        lo = reg(RA + 8 * k);
        hi = reg(RA + 8 * k + 4);
        return true;
    });
}

// Write one frame into the receive ring. false: not enough free buffers yet.
bool E1000::receive(Frame& f) {
    if (f.size() < 14) return true;
    if (f.size() < 60) f.resize(60, 0);
    if (!(reg(RCTL) & RCTL_LPE) && f.size() > 1522) {
        ++rx_filtered_;
        return true;
    }
    if (!accept(f.data())) {
        ++rx_filtered_;
        return true;
    }
    const size_t size = f.size();
    const bool fcs = !(reg(RCTL) & RCTL_SECRC);
    if (fcs) {   // the controller stores the frame check sequence unless told to strip it
        const uint32_t crc = crc32_ethernet(f.data(), size);
        for (int k = 0; k < 4; ++k) f.push_back(static_cast<uint8_t>(crc >> (8 * k)));
    }
    const size_t total = f.size();
    if (!rx_buffers_for(total)) {
        if (fcs) f.resize(size);
        return false;
    }
    const uint32_t ring = reg(RDLEN) / 16, bufsize = rx_buffer_size();
    const uint64_t base = static_cast<uint64_t>(reg(RDBAH)) << 32 | reg(RDBAL);
    size_t off = 0;
    while (off < total) {
        const uint64_t addr = base + 16ull * reg(RDH);
        uint8_t d[16];
        host_.dma_read(addr, d, 16);
        const uint64_t buf = static_cast<uint64_t>(le32(d + 4)) << 32 | le32(d);
        const size_t n = std::min<size_t>(total - off, bufsize);
        if (buf) host_.dma_write(buf, f.data() + off, n);
        off += n;
        d[8] = static_cast<uint8_t>(n);
        d[9] = static_cast<uint8_t>(n >> 8);
        d[10] = d[11] = 0;                                  // checksum
        d[12] = static_cast<uint8_t>(RXD_DD | (off >= total ? RXD_EOP | RXD_IXSM : 0));
        d[13] = 0;                                          // errors
        d[14] = d[15] = 0;                                  // special
        host_.dma_write(addr, d, 16);
        if (++reg(RDH) >= ring) reg(RDH) = 0;
    }
    ++rx_frames_;
    rx_bytes_ += size;
    ++reg(TPR);
    ++reg(GPRC);
    count(GORCL, total);
    count(TORL, total);
    if (f[0] & 1) ++reg((f[0] == 0xFF && f[1] == 0xFF) ? BPRC : MPRC);
    if (pcap_) pcap_->write(host_.now_ns(), f.data(), size);
    uint32_t cause = ICR_RXT0;
    const uint32_t head = reg(RDH), tail = reg(RDT);
    const uint32_t free = tail >= head ? tail - head : ring + tail - head;
    if (free <= (ring >> (((reg(RCTL) >> 8) & 3) + 1))) cause |= ICR_RXDMT0;
    set_cause(cause);
    return true;
}

void E1000::poll_rx() {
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

void E1000::print_statistics(std::FILE* out) const {
    std::fprintf(out,
                 "  e1000 %02x:%02x:%02x:%02x:%02x:%02x: %s, tx %llu frames / %llu bytes, rx %llu frames / %llu bytes, "
                 "%llu filtered, %llu dropped (rx off), %llu dropped (backend queue full)\n",
                 mac_[0], mac_[1], mac_[2], mac_[3], mac_[4], mac_[5], backend_.describe().c_str(),
                 static_cast<unsigned long long>(tx_frames_), static_cast<unsigned long long>(tx_bytes_),
                 static_cast<unsigned long long>(rx_frames_), static_cast<unsigned long long>(rx_bytes_),
                 static_cast<unsigned long long>(rx_filtered_), static_cast<unsigned long long>(rx_missed_),
                 static_cast<unsigned long long>(backend_.frames_dropped()));
}

} // namespace rtos_sim::net

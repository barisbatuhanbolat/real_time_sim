// ICH9 AHCI controller model (see x86_ahci.hpp).
// Cygwin is LP64: long file offsets cover any disk image size.

#include "x86_ahci.hpp"

#include <algorithm>
#include <cstring>
#include <vector>

namespace rtos_sim::x86 {

namespace {

// HBA capabilities as reported by QEMU: 64-bit, NCQ, AHCI only, Gen1, 32 slots
constexpr uint32_t HBA_CAP = (1u << 31) | (1u << 30) | (1u << 20) | (1u << 18) | (31u << 8) |
                             static_cast<uint32_t>(AhciHba::PORTS - 1);
constexpr uint32_t GHC_HR = 1, GHC_IE = 2, GHC_AE = 1u << 31;

constexpr uint32_t CMD_ST = 1, CMD_SUD = 2, CMD_CLO = 8, CMD_FRE = 0x10, CMD_FR = 1u << 14, CMD_CR = 1u << 15;
constexpr uint32_t CMD_RO = CMD_FR | CMD_CR | 0x1F00u | (1u << 13) | (1u << 16);
constexpr uint32_t CMD_ICC = 0xF0000000u;

constexpr uint32_t IS_DHRS = 1, IS_PSS = 2, IS_SDBS = 8, IS_TFES = 1u << 30;
constexpr uint32_t IE_MASK = 0x7DC0007Fu;

constexpr uint8_t ST_ERR = 0x01, ST_DRQ = 0x08, ST_DSC = 0x10, ST_DF = 0x20, ST_DRDY = 0x40, ST_BSY = 0x80;
constexpr uint8_t ERR_ABRT = 0x04, ERR_IDNF = 0x10;

constexpr uint32_t SIG_DISK = 0x00000101u, SIG_ATAPI = 0xEB140101u;

uint32_t le32(const uint8_t* p) { uint32_t v; std::memcpy(&v, p, 4); return v; }
uint64_t le64(const uint8_t* p) { uint64_t v; std::memcpy(&v, p, 8); return v; }

// ATA strings: two characters per word, the first one in the high byte
void put_string(uint16_t* w, int first, int words, const std::string& s) {
    for (int k = 0; k < words * 2; ++k) {
        const uint8_t ch = static_cast<uint8_t>(k < static_cast<int>(s.size()) ? s[static_cast<size_t>(k)] : ' ');
        uint16_t& x = w[first + k / 2];
        x = (k & 1) ? static_cast<uint16_t>((x & 0xFF00) | ch) : static_cast<uint16_t>((x & 0x00FF) | (ch << 8));
    }
}

void put_ascii(uint8_t* dst, size_t n, const char* s) {
    const size_t len = std::strlen(s);
    for (size_t k = 0; k < n; ++k) dst[k] = static_cast<uint8_t>(k < len ? s[k] : ' ');
}

} // namespace

AhciHba::AhciHba(Machine& m) : m_(m) { reset_hba(); }

AhciHba::~AhciHba() {
    for (auto& p : port_)
        if (p.drive.file) std::fclose(p.drive.file);
}

bool AhciHba::attach_disk(int port, const std::string& path, bool read_only, std::string& error) {
    if (port < 0 || port >= PORTS) { error = "AHCI port out of range"; return false; }
    Drive& d = port_[port].drive;
    std::FILE* f = std::fopen(path.c_str(), read_only ? "rb" : "r+b");
    if (!f) { error = "cannot open disk image " + path; return false; }
    if (std::fseek(f, 0, SEEK_END) != 0) { std::fclose(f); error = "cannot size disk image " + path; return false; }
    const long size = std::ftell(f);
    if (size < 512) { std::fclose(f); error = "disk image " + path + " is smaller than one sector"; return false; }
    if (d.file) std::fclose(d.file);
    d = Drive{};
    d.kind = Kind::Disk;
    d.file = f;
    d.sectors = static_cast<uint64_t>(size) / 512;
    d.read_only = read_only;
    d.serial = "QM0000" + std::to_string(port + 1);
    reset_port(port);
    return true;
}

void AhciHba::attach_cdrom(int port) {
    if (port < 0 || port >= PORTS) return;
    Drive& d = port_[port].drive;
    if (d.file) std::fclose(d.file);
    d = Drive{};
    d.kind = Kind::Cdrom;
    d.serial = "QM0000" + std::to_string(port + 1);
    d.sense_key = 6;      // unit attention after power-on
    d.asc = 0x29;
    reset_port(port);
}

// ---------------------------------------------------------------------------
// Reset

void AhciHba::reset_hba() {
    ghc_ = GHC_AE;
    for (int p = 0; p < PORTS; ++p) {
        Port& pt = port_[p];
        pt.is = 0;
        pt.ie = 0;
        pt.sctl = 0;
        pt.cmd = CMD_SUD;
        reset_port(p);
    }
    update_irq(false);
}

// COMRESET / HBA reset: the device re-establishes the link and, once FIS
// reception is enabled, sends its signature in a D2H register FIS.
// PxIS, PxIE and PxSCTL survive a COMRESET; reset_hba() clears them.
void AhciHba::reset_port(int p) {
    Port& pt = port_[p];
    pt.ssts = 0;
    pt.serr = 0;
    pt.sact = 0;
    pt.ci = 0;
    pt.tfd = 0x7F;
    pt.sig = 0xFFFFFFFFu;
    pt.busy_slot = -1;
    pt.due = UINT64_MAX;
    pt.init_d2h_sent = false;
    if (pt.drive.kind == Kind::None) {
        update_next_due();
        return;
    }
    update_ssts(p);
    const uint32_t sig = pt.drive.kind == Kind::Cdrom ? SIG_ATAPI : SIG_DISK;
    pt.ret_count = static_cast<uint16_t>(sig & 0xFF);
    pt.ret_lba = (sig >> 8) & 0xFFFFFF;   // sector, lcyl, hcyl
    pt.status = static_cast<uint8_t>(pt.drive.kind == Kind::Cdrom ? (ST_DSC | ST_DF | ST_DRDY) : (ST_DSC | ST_DF));
    pt.error = 1;
    if (pt.cmd & CMD_FRE) {
        post_d2h(p, true);
        pt.init_d2h_sent = true;
        pt.sig = sig;
    }
    update_next_due();
}

void AhciHba::update_ssts(int p) {
    Port& pt = port_[p];
    pt.ssts = (pt.drive.kind != Kind::None && (pt.sctl & 0xF) != 1) ? 0x113u : 0u;   // Gen1, active
}

// ---------------------------------------------------------------------------
// Registers

uint64_t AhciHba::read(Cpu* cpu, uint64_t offset, int size) {
    if (size == 8) return read(cpu, offset, 4) | (read(cpu, offset + 4, 4) << 32);
    uint32_t v = 0;
    if (offset < 0x100) {
        switch (offset & ~3ull) {
        case 0x00: v = HBA_CAP; break;
        case 0x04: v = ghc_; break;
        case 0x08: v = is_; break;
        case 0x0C: v = (1u << PORTS) - 1; break;   // ports implemented
        case 0x10: v = 0x00010000u; break;         // AHCI 1.0
        default: v = 0; break;
        }
    } else if (offset < 0x100 + 0x80ull * PORTS) {
        const Port& pt = port_[(offset - 0x100) / 0x80];
        switch ((offset - 0x100) % 0x80 & ~3ull) {
        case 0x00: v = pt.clb; break;
        case 0x04: v = pt.clbu; break;
        case 0x08: v = pt.fb; break;
        case 0x0C: v = pt.fbu; break;
        case 0x10: v = pt.is; break;
        case 0x14: v = pt.ie; break;
        case 0x18: v = pt.cmd; break;
        case 0x20: v = pt.tfd; break;
        case 0x24: v = pt.sig; break;
        case 0x28: v = pt.ssts; break;
        case 0x2C: v = pt.sctl; break;
        case 0x30: v = pt.serr; break;
        case 0x34: v = pt.sact; break;
        case 0x38: v = pt.ci; break;
        default: v = 0; break;
        }
    }
    return (v >> ((offset & 3) * 8)) & mask_for(size);
}

void AhciHba::write(Cpu* cpu, uint64_t offset, int size, uint64_t value) {
    if (size == 8) {   // e.g. CLB + CLBU in one store: two register writes, low first
        write(cpu, offset, 4, value & 0xFFFFFFFFu);
        write(cpu, offset + 4, 4, value >> 32);
        return;
    }
    // registers are 32-bit; merge narrower writes
    const uint32_t shift = static_cast<uint32_t>((offset & 3) * 8);
    const uint32_t wmask = static_cast<uint32_t>(mask_for(std::min(size, 4))) << shift;
    const uint32_t old = static_cast<uint32_t>(read(nullptr, offset & ~3ull, 4));
    const uint32_t v = (old & ~wmask) | ((static_cast<uint32_t>(value) << shift) & wmask);
    offset &= ~3ull;
    if (offset < 0x100) {
        switch (offset) {
        case 0x04:
            if (v & GHC_HR) {   // HBA reset completes immediately
                reset_hba();
                return;
            }
            ghc_ = GHC_AE | (v & GHC_IE);
            update_irq(true);
            break;
        case 0x08: update_irq(false); break;   // aggregate of the port status bits
        default: break;
        }
        return;
    }
    if (offset >= 0x100 + 0x80ull * PORTS) return;
    write_port(static_cast<int>((offset - 0x100) / 0x80), static_cast<uint32_t>((offset - 0x100) % 0x80), v);
}

void AhciHba::write_port(int p, uint32_t reg, uint32_t v) {
    Port& pt = port_[p];
    switch (reg) {
    case 0x00: pt.clb = v & ~0x3FFu; break;
    case 0x04: pt.clbu = v; break;
    case 0x08: pt.fb = v & ~0xFFu; break;
    case 0x0C: pt.fbu = v; break;
    case 0x10: pt.is &= ~v; update_irq(false); break;
    case 0x14: {
        const uint32_t before = pt.is & pt.ie;
        pt.ie = v & IE_MASK;
        update_irq((pt.is & pt.ie & ~before) != 0);
        break;
    }
    case 0x18: {
        const uint32_t old = pt.cmd;
        uint32_t nv = (old & CMD_RO) | (v & ~(CMD_RO | CMD_ICC));
        if (nv & CMD_CLO) {   // command list override: clear BSY / DRQ
            pt.status = static_cast<uint8_t>(pt.status & ~(ST_BSY | ST_DRQ));
            pt.tfd = (static_cast<uint32_t>(pt.error) << 8) | pt.status;
            nv &= ~CMD_CLO;
        }
        if (nv & CMD_FRE) nv |= CMD_FR;
        else nv &= ~CMD_FR;
        if (nv & CMD_ST) {
            nv |= CMD_CR;
        } else {   // stopping the list engine abandons outstanding commands
            nv &= ~(CMD_CR | 0x1F00u);
            pt.ci = 0;
            pt.sact = 0;
            pt.busy_slot = -1;
            pt.due = UINT64_MAX;
            update_next_due();
        }
        pt.cmd = nv;
        if ((nv & CMD_FRE) && !(old & CMD_FRE) && pt.drive.kind != Kind::None && !pt.init_d2h_sent) {
            post_d2h(p, true);
            pt.init_d2h_sent = true;
            pt.sig = pt.drive.kind == Kind::Cdrom ? SIG_ATAPI : SIG_DISK;
        }
        if ((nv & CMD_ST) && !(old & CMD_ST)) kick_engine(p);
        break;
    }
    case 0x2C: {
        const bool reset_release = (pt.sctl & 0xF) == 1 && (v & 0xF) == 0;
        pt.sctl = v;
        if (reset_release) reset_port(p);
        else update_ssts(p);
        break;
    }
    case 0x30: pt.serr &= ~v; break;
    case 0x34: if (pt.cmd & CMD_ST) pt.sact |= v; break;
    case 0x38:
        if (pt.cmd & CMD_ST) {
            pt.ci |= v;
            kick_engine(p);
        }
        break;
    default: break;
    }
}

// ---------------------------------------------------------------------------
// Interrupts

void AhciHba::raise(int p, uint32_t bits) {
    port_[p].is |= bits;
    update_irq(true);
}

void AhciHba::update_irq(bool new_event) {
    uint32_t agg = 0;
    for (int p = 0; p < PORTS; ++p)
        if (port_[p].is & port_[p].ie) agg |= 1u << p;
    is_ = agg;
    const bool active = (ghc_ & GHC_IE) && agg;
    const bool msi = pci_ && (pci_->cfg[0x82] & 1);
    if (msi) {
        if (irq_line_) { irq_line_ = false; m_.set_pci_intx(16, 0, false); }
        if (active && new_event) {
            uint64_t addr = 0;
            uint16_t data = 0;
            std::memcpy(&addr, &pci_->cfg[0x84], 8);
            std::memcpy(&data, &pci_->cfg[0x8C], 2);
            m_.send_msi(addr, data);
        }
        return;
    }
    const bool line = active && !(pci_ && (pci_->cfg[0x05] & 0x04));   // INTx disable
    if (line != irq_line_) {
        irq_line_ = line;
        m_.set_pci_intx(16, 0, line);   // INTA of 00:1f.2 -> PIRQA -> GSI 16 (shared)
    }
}

// ---------------------------------------------------------------------------
// FIS receive area

void AhciHba::post_d2h(int p, bool irq) {
    Port& pt = port_[p];
    pt.tfd = (static_cast<uint32_t>(pt.error) << 8) | pt.status;
    if (!(pt.cmd & CMD_FRE)) return;
    uint8_t f[20] = {};
    f[0] = 0x34;
    f[1] = irq ? 0x40 : 0;
    f[2] = pt.status;
    f[3] = pt.error;
    f[4] = static_cast<uint8_t>(pt.ret_lba);
    f[5] = static_cast<uint8_t>(pt.ret_lba >> 8);
    f[6] = static_cast<uint8_t>(pt.ret_lba >> 16);
    f[8] = static_cast<uint8_t>(pt.ret_lba >> 24);
    f[9] = static_cast<uint8_t>(pt.ret_lba >> 32);
    f[10] = static_cast<uint8_t>(pt.ret_lba >> 40);
    f[12] = static_cast<uint8_t>(pt.ret_count);
    f[13] = static_cast<uint8_t>(pt.ret_count >> 8);
    m_.phys_write(fis_base(pt) + 0x40, f, sizeof(f));
    if (irq) raise(p, IS_DHRS);
}

void AhciHba::post_pio_setup(int p, uint16_t count, bool irq) {
    Port& pt = port_[p];
    if (!(pt.cmd & CMD_FRE)) return;
    uint8_t f[20] = {};
    f[0] = 0x5F;
    f[1] = static_cast<uint8_t>(0x20 | (irq ? 0x40 : 0));   // device to host
    f[2] = static_cast<uint8_t>(ST_DRDY | ST_DSC | ST_DRQ);
    f[3] = 0;
    f[15] = pt.status;                                     // E_Status
    f[16] = static_cast<uint8_t>(count);
    f[17] = static_cast<uint8_t>(count >> 8);
    m_.phys_write(fis_base(pt) + 0x20, f, sizeof(f));
    if (irq) raise(p, IS_PSS);
}

void AhciHba::post_sdb(int p, uint32_t tags) {
    Port& pt = port_[p];
    pt.tfd = (static_cast<uint32_t>(pt.error) << 8) | pt.status;
    if (!(pt.cmd & CMD_FRE)) return;
    uint8_t f[8] = {};
    f[0] = 0xA1;
    f[1] = 0x40;
    f[2] = static_cast<uint8_t>(pt.status & 0x77);
    f[3] = pt.error;
    std::memcpy(&f[4], &tags, 4);
    m_.phys_write(fis_base(pt) + 0x58, f, sizeof(f));
}

// ---------------------------------------------------------------------------
// Command engine

void AhciHba::kick_engine(int p) {
    Port& pt = port_[p];
    if (!(pt.cmd & CMD_ST) || pt.busy_slot >= 0 || !pt.ci) return;
    for (int slot = 0; slot < 32; ++slot) {
        if (pt.ci & (1u << slot)) {
            start_command(p, slot);
            return;
        }
    }
}

void AhciHba::start_command(int p, int slot) {
    Port& pt = port_[p];
    const uint64_t clb = (static_cast<uint64_t>(pt.clbu) << 32) | pt.clb;
    uint8_t hdr[32];
    m_.phys_read(clb + static_cast<uint64_t>(slot) * 32, hdr, sizeof(hdr));
    const uint32_t dw0 = le32(hdr);
    const uint32_t prdtl = dw0 >> 16;
    const uint64_t ctba = le64(hdr + 8) & ~0x7Full;
    uint8_t cfis[64], acmd[16];
    m_.phys_read(ctba, cfis, sizeof(cfis));
    m_.phys_read(ctba + 0x40, acmd, sizeof(acmd));
    const uint64_t prdt = ctba + 0x80;

    pt.busy_slot = slot;
    pt.cmd = (pt.cmd & ~0x1F00u) | (static_cast<uint32_t>(slot) << 8);   // CCS
    pt.ncq = false;
    pt.pio = false;
    pt.bytes = 0;
    pt.ret_lba = 0;
    pt.ret_count = 0;
    bool ok = true;

    if (cfis[0] != 0x27 || pt.drive.kind == Kind::None) {
        // unsupported FIS type or no device: nothing to do
        pt.status = static_cast<uint8_t>(ST_DRDY | ST_DSC);
        pt.error = 0;
    } else if (!(cfis[1] & 0x80)) {
        // device control register update: releasing SRST resets the device
        if (!(cfis[15] & 0x04)) {
            const uint32_t sig = pt.drive.kind == Kind::Cdrom ? SIG_ATAPI : SIG_DISK;
            pt.ret_count = static_cast<uint16_t>(sig & 0xFF);
            pt.ret_lba = (sig >> 8) & 0xFFFFFF;
            pt.sig = sig;
        }
        pt.status = static_cast<uint8_t>(ST_DRDY | ST_DSC);
        pt.error = 0;
    } else {
        const uint8_t command = cfis[2];
        if (command == 0x60 || command == 0x61) {   // READ / WRITE FPDMA QUEUED
            pt.ncq = true;
            pt.tag = cfis[12] >> 3;
            pt.ci &= ~(1u << slot);   // queued: the slot is free again right away
        }
        if (pt.drive.kind == Kind::Cdrom && command == 0xA0) pt.bytes = execute_atapi(p, acmd, prdt, prdtl, ok);
        else pt.bytes = execute_ata(p, cfis, prdt, prdtl, ok);
    }

    // completion after the device latency plus the transfer time (~500 MB/s)
    const uint64_t ns = 10000 + static_cast<uint64_t>(pt.bytes) * 2;
    pt.due = m_.now() + m_.ns_to_cycles(ns);
    pt.tfd = ST_BSY;
    update_next_due();
    m_.kick();
}

void AhciHba::finish_command(int p) {
    Port& pt = port_[p];
    const int slot = pt.busy_slot;
    pt.busy_slot = -1;
    pt.due = UINT64_MAX;
    if (slot < 0) return;
    const bool failed = pt.status & ST_ERR;
    if (pt.ncq) {
        pt.sact &= ~(1u << pt.tag);
        post_sdb(p, 1u << pt.tag);
        raise(p, IS_SDBS | (failed ? IS_TFES : 0));
    } else {
        const uint64_t clb = (static_cast<uint64_t>(pt.clbu) << 32) | pt.clb;
        m_.phys_write(clb + static_cast<uint64_t>(slot) * 32 + 4, &pt.bytes, 4);   // PRDBC
        pt.ci &= ~(1u << slot);
        if (pt.pio) post_pio_setup(p, static_cast<uint16_t>(pt.bytes), true);
        post_d2h(p, true);
        if (failed) raise(p, IS_TFES);
    }
    kick_engine(p);
}

void AhciHba::advance(uint64_t now) {
    for (int p = 0; p < PORTS; ++p)
        if (port_[p].due <= now) finish_command(p);
    update_next_due();
}

void AhciHba::update_next_due() {
    uint64_t t = UINT64_MAX;
    for (const auto& pt : port_) t = std::min(t, pt.due);
    next_due_ = t;
}

// ---------------------------------------------------------------------------
// DMA through the physical region descriptor table

uint32_t AhciHba::dma_out(uint64_t prdt, uint32_t prdtl, const uint8_t* data, uint32_t len) {
    uint32_t done = 0;
    for (uint32_t k = 0; k < prdtl && done < len; ++k) {
        uint8_t e[16];
        m_.phys_read(prdt + k * 16ull, e, sizeof(e));
        const uint64_t dba = le64(e) & ~1ull;
        const uint32_t dbc = (le32(e + 12) & 0x3FFFFF) + 1;
        const uint32_t n = std::min(dbc, len - done);
        m_.phys_write(dba, data + done, n);
        done += n;
    }
    return done;
}

uint32_t AhciHba::dma_in(uint64_t prdt, uint32_t prdtl, uint8_t* data, uint32_t len) {
    uint32_t done = 0;
    for (uint32_t k = 0; k < prdtl && done < len; ++k) {
        uint8_t e[16];
        m_.phys_read(prdt + k * 16ull, e, sizeof(e));
        const uint64_t dba = le64(e) & ~1ull;
        const uint32_t dbc = (le32(e + 12) & 0x3FFFFF) + 1;
        const uint32_t n = std::min(dbc, len - done);
        m_.phys_read(dba, data + done, n);
        done += n;
    }
    return done;
}

// ---------------------------------------------------------------------------
// ATA

void AhciHba::identify_disk(const Drive& d, uint16_t* w) const {
    std::memset(w, 0, 512);
    const uint32_t heads = 16, spt = 63;
    const uint32_t cyls = static_cast<uint32_t>(std::min<uint64_t>(d.sectors / (heads * spt), 16383));
    const uint64_t lba28 = std::min<uint64_t>(d.sectors, 0x0FFFFFFF);
    const uint32_t chs = cyls * heads * spt;
    w[0] = 0x0040;
    w[1] = static_cast<uint16_t>(cyls);
    w[3] = heads;
    w[4] = static_cast<uint16_t>(512 * spt);
    w[5] = 512;
    w[6] = spt;
    put_string(w, 10, 10, d.serial);
    w[20] = 3;
    w[21] = 512;
    w[22] = 4;
    put_string(w, 23, 4, "2.5+");
    put_string(w, 27, 20, "QEMU HARDDISK");
    w[47] = 0x8000 | 16;
    w[48] = 1;
    w[49] = (1 << 11) | (1 << 9) | (1 << 8);
    w[51] = 0x200;
    w[52] = 0x200;
    w[53] = 1 | 2 | 4;
    w[54] = static_cast<uint16_t>(cyls);
    w[55] = heads;
    w[56] = spt;
    w[57] = static_cast<uint16_t>(chs);
    w[58] = static_cast<uint16_t>(chs >> 16);
    w[59] = 0x100 | 16;
    w[60] = static_cast<uint16_t>(lba28);
    w[61] = static_cast<uint16_t>(lba28 >> 16);
    w[62] = 0x07;
    w[63] = 0x07;
    w[64] = 0x03;
    w[65] = 120;
    w[66] = 120;
    w[67] = 120;
    w[68] = 120;
    w[75] = 31;          // NCQ queue depth - 1
    w[76] = 1 << 8;      // NCQ supported
    w[80] = 0xF0;
    w[81] = 0x16;
    w[82] = (1 << 14) | (1 << 5) | 1;
    w[83] = (1 << 14) | (1 << 13) | (1 << 12) | (1 << 10);
    w[84] = 1 << 14;
    w[85] = (1 << 14) | (1 << 5) | 1;
    w[86] = (1 << 13) | (1 << 12) | (1 << 10);
    w[87] = 1 << 14;
    w[88] = 0x3F | (1 << 13);
    w[93] = 1 | (1 << 14) | 0x2000;
    for (int k = 0; k < 4; ++k) w[100 + k] = static_cast<uint16_t>(d.sectors >> (16 * k));
    w[106] = 0x6000;
}

void AhciHba::identify_atapi(const Drive& d, uint16_t* w) const {
    std::memset(w, 0, 512);
    w[0] = (2 << 14) | (5 << 8) | (1 << 7) | (2 << 5);   // ATAPI, CD/DVD, removable, 50 us DRQ
    put_string(w, 10, 10, d.serial);
    w[20] = 3;
    w[21] = 512;
    w[22] = 4;
    put_string(w, 23, 4, "2.5+");
    put_string(w, 27, 20, "QEMU DVD-ROM");
    w[48] = 1;
    w[49] = (1 << 9) | (1 << 8);
    w[53] = 7;
    w[62] = 7;
    w[63] = 7;
    w[64] = 3;
    w[65] = 0xB4;
    w[66] = 0xB4;
    w[67] = 0x12C;
    w[68] = 0xB4;
    w[71] = 30;
    w[72] = 30;
    w[80] = 0x1E;
    w[88] = 0x3F | (1 << 13);
}

uint32_t AhciHba::execute_ata(int p, const uint8_t* cfis, uint64_t prdt, uint32_t prdtl, bool& ok) {
    Port& pt = port_[p];
    Drive& d = pt.drive;
    const uint8_t command = cfis[2];
    const uint64_t lba48 = static_cast<uint64_t>(cfis[4]) | (static_cast<uint64_t>(cfis[5]) << 8) |
                           (static_cast<uint64_t>(cfis[6]) << 16) | (static_cast<uint64_t>(cfis[8]) << 24) |
                           (static_cast<uint64_t>(cfis[9]) << 32) | (static_cast<uint64_t>(cfis[10]) << 40);
    const uint64_t lba28 = (lba48 & 0xFFFFFF) | (static_cast<uint64_t>(cfis[7] & 0x0F) << 24);
    const uint32_t count48 = static_cast<uint32_t>(cfis[12] | (cfis[13] << 8));
    const uint32_t count28 = cfis[12];

    auto succeed = [&] {
        pt.status = static_cast<uint8_t>(ST_DRDY | ST_DSC);
        pt.error = 0;
        ok = true;
    };
    auto abort_cmd = [&](uint8_t err) {
        pt.status = static_cast<uint8_t>(ST_DRDY | ST_DSC | ST_ERR);
        pt.error = err;
        ok = false;
    };

    if (d.kind == Kind::Cdrom) {
        switch (command) {
        case 0xA1: {   // IDENTIFY PACKET DEVICE
            uint16_t w[256];
            identify_atapi(d, w);
            pt.pio = true;
            succeed();
            return dma_out(prdt, prdtl, reinterpret_cast<const uint8_t*>(w), 512);
        }
        case 0xEC:     // IDENTIFY DEVICE: aborted, with the packet signature in the task file
            pt.ret_count = 1;
            pt.ret_lba = 0xEB1401;
            abort_cmd(ERR_ABRT);
            return 0;
        case 0x08: case 0xEF: case 0xE0: case 0xE1: case 0xE5: case 0xE7: case 0xEA:
            succeed();
            return 0;
        default:
            abort_cmd(ERR_ABRT);
            return 0;
        }
    }

    // disk
    bool is_write = false, lba_ext = false;
    uint64_t lba = 0;
    uint32_t count = 0;
    switch (command) {
    case 0xEC: {   // IDENTIFY DEVICE
        uint16_t w[256];
        identify_disk(d, w);
        pt.pio = true;
        succeed();
        return dma_out(prdt, prdtl, reinterpret_cast<const uint8_t*>(w), 512);
    }
    case 0x25: case 0x24: case 0x29:   // READ DMA EXT / READ SECTORS EXT / READ MULTIPLE EXT
        lba_ext = true; lba = lba48; count = count48 ? count48 : 65536; break;
    case 0x35: case 0x34: case 0x39:   // WRITE DMA EXT / WRITE SECTORS EXT / WRITE MULTIPLE EXT
        lba_ext = true; is_write = true; lba = lba48; count = count48 ? count48 : 65536; break;
    case 0xC8: case 0x20: case 0x21: case 0xC4:   // READ DMA / READ SECTORS / READ MULTIPLE
        lba = lba28; count = count28 ? count28 : 256; break;
    case 0xCA: case 0x30: case 0x31: case 0xC5:   // WRITE DMA / WRITE SECTORS / WRITE MULTIPLE
        is_write = true; lba = lba28; count = count28 ? count28 : 256; break;
    case 0x60: case 0x61: {                       // READ / WRITE FPDMA QUEUED
        const uint32_t n = static_cast<uint32_t>(cfis[3] | (cfis[11] << 8));
        lba_ext = true; is_write = command == 0x61; lba = lba48; count = n ? n : 65536; break;
    }
    case 0xE7: case 0xEA:   // FLUSH CACHE (EXT)
        if (d.file) std::fflush(d.file);
        succeed();
        return 0;
    case 0xF8: case 0x27:   // READ NATIVE MAX ADDRESS (EXT)
        pt.ret_lba = d.sectors - 1;
        if (command == 0xF8) pt.ret_lba = std::min<uint64_t>(pt.ret_lba, 0x0FFFFFFF);
        succeed();
        return 0;
    case 0xE5:              // CHECK POWER MODE: active
        pt.ret_count = 0xFF;
        succeed();
        return 0;
    case 0xEF: case 0xC6: case 0x91: case 0x10: case 0xE0: case 0xE1: case 0xE2: case 0xE3:
    case 0x40: case 0x41: case 0x42: case 0x08:   // features, power, verify, reset: nothing to do
        succeed();
        return 0;
    default:
        abort_cmd(ERR_ABRT);
        return 0;
    }
    (void)lba_ext;

    if (lba >= d.sectors || count > d.sectors - lba) {
        pt.ret_lba = lba;
        abort_cmd(ERR_IDNF);
        return 0;
    }
    if (is_write && d.read_only) {
        abort_cmd(ERR_ABRT);
        return 0;
    }
    const uint32_t bytes = count * 512;
    std::vector<uint8_t> buf(bytes);
    if (std::fseek(d.file, static_cast<long>(lba * 512), SEEK_SET) != 0) {
        abort_cmd(ERR_ABRT);
        return 0;
    }
    uint32_t moved;
    if (is_write) {
        moved = dma_in(prdt, prdtl, buf.data(), bytes);
        if (std::fwrite(buf.data(), 1, moved, d.file) != moved) {
            abort_cmd(ERR_ABRT);
            return 0;
        }
    } else {
        const size_t got = std::fread(buf.data(), 1, bytes, d.file);
        if (got < bytes) std::memset(buf.data() + got, 0, bytes - got);
        moved = dma_out(prdt, prdtl, buf.data(), bytes);
    }
    succeed();
    return moved;
}

// ---------------------------------------------------------------------------
// ATAPI (an empty DVD drive: every media access reports "medium not present")

void AhciHba::set_sense(int p, uint8_t key, uint8_t asc) {
    Port& pt = port_[p];
    pt.drive.sense_key = key;
    pt.drive.asc = asc;
    pt.status = static_cast<uint8_t>(ST_DRDY | ST_ERR);
    pt.error = static_cast<uint8_t>(key << 4);
}

uint32_t AhciHba::execute_atapi(int p, const uint8_t* acmd, uint64_t prdt, uint32_t prdtl, bool& ok) {
    Port& pt = port_[p];
    Drive& d = pt.drive;
    uint8_t data[64] = {};
    uint32_t len = 0;
    ok = true;
    pt.status = static_cast<uint8_t>(ST_DRDY | ST_DSC);
    pt.error = 0;
    const uint8_t op = acmd[0];

    // a pending unit attention is reported once by any command except INQUIRY / REQUEST SENSE
    if (d.sense_key == 6 && op != 0x12 && op != 0x03) {
        set_sense(p, 6, 0x29);
        d.sense_key = 0;   // reported; REQUEST SENSE would still return it below
        d.asc = 0;
        pt.error = 6 << 4;
        ok = false;
        return 0;
    }

    switch (op) {
    case 0x03: {   // REQUEST SENSE
        data[0] = 0x70;
        data[2] = d.sense_key;
        data[7] = 10;
        data[12] = d.asc;
        len = std::min<uint32_t>(acmd[4], 18);
        d.sense_key = 0;
        d.asc = 0;
        break;
    }
    case 0x12: {   // INQUIRY
        data[0] = 0x05;   // CD/DVD
        data[1] = 0x80;   // removable
        data[2] = 0x00;
        data[3] = 0x21;
        data[4] = 31;
        put_ascii(data + 8, 8, "QEMU");
        put_ascii(data + 16, 16, "QEMU DVD-ROM");
        put_ascii(data + 32, 4, "2.5+");
        len = std::min<uint32_t>(static_cast<uint32_t>((acmd[3] << 8) | acmd[4]), 36);
        break;
    }
    case 0x1B: case 0x1E: case 0xBB: case 0x2B:   // START STOP, PREVENT ALLOW, SET SPEED, SEEK
        break;
    case 0x4A: {   // GET EVENT STATUS NOTIFICATION: no media event
        data[1] = 6;
        data[2] = 0x04;
        data[3] = 0x10;
        len = std::min<uint32_t>(static_cast<uint32_t>((acmd[7] << 8) | acmd[8]), 8);
        break;
    }
    case 0x46: {   // GET CONFIGURATION: no current profile
        data[3] = 4;
        len = std::min<uint32_t>(static_cast<uint32_t>((acmd[7] << 8) | acmd[8]), 8);
        break;
    }
    case 0x5A: {   // MODE SENSE (10): empty header
        data[1] = 6;
        len = std::min<uint32_t>(static_cast<uint32_t>((acmd[7] << 8) | acmd[8]), 8);
        break;
    }
    case 0x00: case 0x25: case 0x28: case 0xA8: case 0x43: case 0x51: case 0x52: case 0xBE: case 0xAD:
        set_sense(p, 2, 0x3A);   // NOT READY, medium not present
        ok = false;
        return 0;
    default:
        set_sense(p, 5, 0x20);   // ILLEGAL REQUEST, invalid command operation code
        ok = false;
        return 0;
    }
    return len ? dma_out(prdt, prdtl, data, len) : 0;
}

} // namespace rtos_sim::x86

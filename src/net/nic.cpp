// NIC model factory and the helpers the models share.

#include "net/nic.hpp"

#include "net/e1000.hpp"
#include "net/igb.hpp"
#include "nic_util.hpp"

#include <algorithm>

namespace rtos_sim::net {

bool nic_pci_info(const std::string& model, NicPciInfo& info) {
    info = {};
    if (model == "e1000") {
        // as QEMU's e1000: subsystem 1af4:1100, BAR0 registers, BAR1 I/O window
        info.name = "e1000";
        info.vendor = E1000::VENDOR_ID;
        info.device = E1000::DEVICE_ID;
        info.subsys_vendor = 0x1AF4;
        info.subsys_device = 0x1100;
        info.class_rev = 0x02000003;
        info.mmio_bar = 0;
        info.mmio_size = E1000::MMIO_SIZE;
        info.io_bar = 1;
        info.io_size = E1000::IO_SIZE;
        return true;
    }
    if (model == "igb") {
        // 82576 copper: BAR0 registers, BAR2 I/O window (BAR1 flash and BAR3 MSI-X are not modelled)
        info.name = "igb";
        info.vendor = Igb::VENDOR_ID;
        info.device = Igb::DEVICE_ID;
        info.subsys_vendor = 0x8086;
        info.subsys_device = 0xA03C;
        info.class_rev = 0x02000001;
        info.mmio_bar = 0;
        info.mmio_size = Igb::MMIO_SIZE;
        info.io_bar = 2;
        info.io_size = Igb::IO_SIZE;
        return true;
    }
    return false;
}

std::unique_ptr<Nic> create_nic(const std::string& model, NicHost& host, Backend& backend, const uint8_t mac[6]) {
    if (model == "e1000") return std::make_unique<E1000>(host, backend, mac);
    if (model == "igb") return std::make_unique<Igb>(host, backend, mac);
    return nullptr;
}

namespace util {

void put_checksum(std::vector<uint8_t>& d, uint32_t sloc, uint32_t css, uint32_t cse) {
    size_t n = d.size();
    if (cse && cse < n) n = cse + 1;
    if (css >= n || sloc + 1 >= n) return;
    uint32_t sum = 0;
    size_t k = css;
    for (; k + 1 < n; k += 2) sum += static_cast<uint32_t>(d[k]) << 8 | d[k + 1];
    if (k < n) sum += static_cast<uint32_t>(d[k]) << 8;
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    uint16_t c = static_cast<uint16_t>(~sum);
    if (c == 0) c = 0xFFFF;
    put16(&d[sloc], c);
}

uint32_t crc32_ethernet(const uint8_t* p, size_t n) {
    static const auto table = [] {
        std::vector<uint32_t> t(256);
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[i] = c;
        }
        return t;
    }();
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i) crc = table[(crc ^ p[i]) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

bool rx_address_filter(const uint8_t* f, uint32_t rctl, const uint32_t* mta,
                       const std::function<bool(uint32_t, uint32_t&, uint32_t&)>& ra) {
    constexpr uint32_t UPE = 0x8, MPE = 0x10, BAM = 0x8000;
    if (f[0] & 1) {
        if (f[0] == 0xFF && f[1] == 0xFF && f[2] == 0xFF && f[3] == 0xFF && f[4] == 0xFF && f[5] == 0xFF)
            return (rctl & BAM) || (rctl & MPE);
        if (rctl & MPE) return true;
        static const int shift[4] = {4, 3, 2, 0};
        const uint32_t h = (static_cast<uint32_t>(f[4] | f[5] << 8) >> shift[(rctl >> 12) & 3]) & 0xFFF;
        return (mta[h >> 5] >> (h & 31)) & 1;
    }
    if (rctl & UPE) return true;
    uint32_t lo, hi;
    for (uint32_t k = 0; ra(k, lo, hi); ++k) {
        if (!(hi & 0x80000000u)) continue;   // address valid
        if (le32(f) == lo && static_cast<uint32_t>(f[4] | f[5] << 8) == (hi & 0xFFFF)) return true;
    }
    return false;
}

void tx_offload(std::vector<uint8_t>& p, const TxOffload& c, bool tse, bool ixsm, bool txsm,
                const std::function<void(std::vector<uint8_t>&)>& emit) {
    if (!tse || !c.mss || p.size() <= c.hdr_len) {
        if (txsm) put_checksum(p, c.tucso, c.tucss, c.tucse);
        if (ixsm) put_checksum(p, c.ipcso, c.ipcss, c.ipcse);
        emit(p);
        return;
    }
    // TCP segmentation: header template + mss-sized pieces of the payload
    const size_t hdr = c.hdr_len, payload = p.size() - hdr;
    uint32_t frame_no = 0;
    for (size_t off = 0; off < payload; off += c.mss, ++frame_no) {
        const size_t n = std::min<size_t>(c.mss, payload - off);
        const bool last = off + n >= payload;
        std::vector<uint8_t> s(p.begin(), p.begin() + static_cast<long>(hdr));
        s.insert(s.end(), p.begin() + static_cast<long>(hdr + off), p.begin() + static_cast<long>(hdr + off + n));
        if (c.ipv4) {   // total length, identification
            if (c.ipcss + 6u <= s.size()) {
                put16(&s[c.ipcss + 2], static_cast<uint32_t>(s.size() - c.ipcss));
                put16(&s[c.ipcss + 4], be16(&s[c.ipcss + 4]) + frame_no);
            }
        } else if (c.ipcss + 6u <= s.size()) {   // IPv6 payload length
            put16(&s[c.ipcss + 4], static_cast<uint32_t>(s.size() - c.ipcss - 40));
        }
        if (c.tcp) {
            if (c.tucss + 14u <= s.size()) {
                put32(&s[c.tucss + 4], be32(&s[c.tucss + 4]) + static_cast<uint32_t>(off));
                if (!last) s[c.tucss + 13] &= static_cast<uint8_t>(~0x09);   // FIN, PSH only on the last
            }
        } else if (c.tucss + 6u <= s.size()) {
            put16(&s[c.tucss + 4], static_cast<uint32_t>(s.size() - c.tucss));
        }
        if (txsm && c.tucso + 2u <= s.size()) {
            // the driver seeds the pseudo-header sum without the length
            uint32_t ph = be16(&s[c.tucso]) + static_cast<uint32_t>(s.size() - c.tucss);
            ph = (ph >> 16) + (ph & 0xFFFF);
            put16(&s[c.tucso], ph);
            put_checksum(s, c.tucso, c.tucss, c.tucse);
        }
        if (ixsm) put_checksum(s, c.ipcso, c.ipcss, c.ipcse);
        emit(s);
    }
}

} // namespace util
} // namespace rtos_sim::net

#pragma once
// Helpers shared by the NIC models (private to src/net).

#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>

namespace rtos_sim::net::util {

inline uint16_t be16(const uint8_t* p) { return static_cast<uint16_t>(p[0] << 8 | p[1]); }
inline uint32_t be32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) << 24 | static_cast<uint32_t>(p[1]) << 16 | static_cast<uint32_t>(p[2]) << 8 | p[3];
}
inline void put16(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 8);
    p[1] = static_cast<uint8_t>(v);
}
inline void put32(uint8_t* p, uint32_t v) {
    put16(p, v >> 16);
    put16(p + 2, v);
}
inline uint32_t le32(const uint8_t* p) {
    uint32_t v;
    std::memcpy(&v, p, 4);
    return v;
}
inline uint64_t le64(const uint8_t* p) { return static_cast<uint64_t>(le32(p + 4)) << 32 | le32(p); }

// One's complement sum of d[css .. min(cse, n-1)] stored at sloc (cse 0 = to the end), as QEMU's putsum
void put_checksum(std::vector<uint8_t>& d, uint32_t sloc, uint32_t css, uint32_t cse);

// Ethernet frame check sequence
uint32_t crc32_ethernet(const uint8_t* p, size_t n);

// Destination address filter of the Intel gigabit controllers: broadcast (BAM),
// multicast through the 4096-bit hash table (MO selects the address bits) or
// promiscuous (MPE), unicast through the receive address registers or
// promiscuous (UPE). `ra(k, lo, hi)` returns entry k (false past the last).
bool rx_address_filter(const uint8_t* frame, uint32_t rctl, const uint32_t* mta,
                       const std::function<bool(uint32_t, uint32_t&, uint32_t&)>& ra);

// Checksum insertion and TCP segmentation as the controllers do them. The
// offsets come from a context descriptor; the driver seeds the TCP/UDP
// checksum field with the pseudo-header sum (without the length when
// segmenting).
struct TxOffload {
    uint32_t ipcss = 0, ipcso = 0, ipcse = 0;   // IP header: checksum start / offset / end (0 = to the end)
    uint32_t tucss = 0, tucso = 0, tucse = 0;   // TCP/UDP: checksum start / offset / end
    uint32_t hdr_len = 0, mss = 0;              // segmentation: header length, payload per segment
    bool ipv4 = true, tcp = true;
};
// Emits one or more frames; `ixsm` / `txsm` request the IP / TCP-UDP checksum.
void tx_offload(std::vector<uint8_t>& packet, const TxOffload& c, bool tse, bool ixsm, bool txsm,
                const std::function<void(std::vector<uint8_t>&)>& emit);

} // namespace rtos_sim::net::util

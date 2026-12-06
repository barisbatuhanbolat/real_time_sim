#pragma once
// Host side of an emulated Ethernet link, shared by every NIC model.
//
// A NIC hands each frame the guest transmits to send() and pulls frames for
// the guest with receive(); both run on the simulation thread and never block.
// Backends that talk to the host do their I/O on their own thread.
//
// Backend specs (QEMU -netdev style, comma separated):
//   user[,net=10.0.2.0/24][,host=10.0.2.2][,dns=10.0.2.3][,dhcpstart=10.0.2.15]
//       [,hostfwd=tcp|udp:[hostaddr]:hostport-[guestaddr]:guestport]...
//       Built-in NAT like QEMU's slirp: DHCP server, ARP and ping for the
//       virtual gateway / DNS, TCP and UDP to the host (10.0.2.2 = host
//       loopback) and beyond, DNS through the host resolver, ping of outside
//       hosts, and host port forwards (bound to 127.0.0.1 unless an address
//       is given).
//   tap[,ifname=QemuEthernet]
//       Host TAP adapter: TAP-Windows (the adapter TGO's QEMU launch uses)
//       or /dev/net/tun on Linux.
//   udp,local=[addr]:port,remote=addr:port
//       One frame per UDP datagram, compatible with QEMU's
//       "-netdev dgram" / "-netdev socket,udp=": links two simulators or a
//       simulator and QEMU.
//   none
//       Cable unplugged: frames are dropped.

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace rtos_sim::net {

using Frame = std::vector<uint8_t>;

class Backend {
public:
    virtual ~Backend() = default;
    // guest -> network (simulation thread, must not block)
    virtual void send(const uint8_t* data, size_t len) = 0;
    virtual std::string describe() const = 0;
    // false: no link (the NIC reports the cable as unplugged)
    virtual bool link_up() const { return true; }

    // network -> guest (simulation thread)
    bool rx_pending() const { return rx_count_.load(std::memory_order_acquire) != 0; }
    bool receive(Frame& f);

    uint64_t frames_dropped() const { return dropped_.load(std::memory_order_relaxed); }

    // Called (on whichever thread delivers) when a frame lands in an empty
    // queue, so a sleeping simulation thread can wake up and take it.
    void set_rx_notify(std::function<void()> fn);

protected:
    // queue a frame for the guest (any thread)
    void deliver(Frame&& f);
    void deliver(const uint8_t* data, size_t len) { deliver(Frame(data, data + len)); }

private:
    static constexpr size_t MAX_QUEUED = 4096;
    std::mutex rx_mutex_;
    std::deque<Frame> rx_;
    std::atomic<size_t> rx_count_{0};
    std::atomic<uint64_t> dropped_{0};
    std::function<void()> notify_;   // guarded by rx_mutex_
};

// Parse a backend spec and start the backend
std::unique_ptr<Backend> create_backend(const std::string& spec, std::string& error);

// "52:54:00:12:34:56" (also '-' separated)
bool parse_mac(const std::string& s, uint8_t mac[6]);

// "a.b.c.d" -> host-order address
bool parse_ipv4(const std::string& s, uint32_t& addr);
std::string format_ipv4(uint32_t addr);

// Split "key=value,key=value" (the first item may be a bare word)
std::vector<std::pair<std::string, std::string>> split_options(const std::string& spec);

// libpcap capture file (LINKTYPE_ETHERNET)
class PcapWriter {
public:
    ~PcapWriter();
    bool open(const std::string& path, std::string& error);
    bool is_open() const { return f_ != nullptr; }
    void write(uint64_t time_ns, const uint8_t* data, size_t len);
    void flush();

private:
    std::FILE* f_ = nullptr;
};

// Internal: backend constructors (net_user.cpp, net_tap.cpp)
std::unique_ptr<Backend> create_user_backend(const std::vector<std::pair<std::string, std::string>>& opts,
                                             std::string& error);
std::unique_ptr<Backend> create_tap_backend(const std::vector<std::pair<std::string, std::string>>& opts,
                                            std::string& error);

// Internal: ICMP echo to an outside host through the host OS (net_tap.cpp).
// Blocking; returns false on timeout or if the host cannot ping.
bool host_ping(uint32_t dst, const uint8_t* data, size_t len, int timeout_ms, uint8_t& ttl);

} // namespace rtos_sim::net

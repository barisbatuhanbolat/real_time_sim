// Built-in user-mode network: a small NAT router in the style of QEMU's slirp.
//
// The guest sees a 10.0.2.0/24 network (by default) with a gateway at
// 10.0.2.2 and a DNS server at 10.0.2.3, the same addresses, MAC addresses
// (52:55:0a:00:02:xx) and DHCP lease (10.0.2.15) as QEMU "-netdev user".
// Guest TCP connections and UDP datagrams are carried by host sockets; the
// gateway address stands for the host's loopback interface.
//
// Everything below runs on one I/O thread. The simulation thread only queues
// guest frames (send) and takes frames for the guest (Backend::receive).

#ifndef _GNU_SOURCE
#define _GNU_SOURCE 1   // getaddrinfo under strict -std=c++20 on Cygwin
#endif

#include "net/net_backend.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <map>
#include <random>
#include <thread>
#include <unistd.h>

namespace rtos_sim::net {

namespace {

using Clock = std::chrono::steady_clock;
using Options = std::vector<std::pair<std::string, std::string>>;

constexpr size_t ETH = 14, IPH = 20;
constexpr uint8_t P_ICMP = 1, P_TCP = 6, P_UDP = 17;
constexpr uint8_t T_FIN = 0x01, T_SYN = 0x02, T_RST = 0x04, T_PSH = 0x08, T_ACK = 0x10;
constexpr uint32_t LOOPBACK = 0x7F000001u;

constexpr size_t TCP_IN_MAX = 65535;          // guest -> host bytes buffered (our receive window)
constexpr size_t TCP_OUT_MAX = 256 * 1024;    // host -> guest bytes not yet acknowledged
constexpr int TCP_RTO_MIN_MS = 200, TCP_RTO_MAX_MS = 5000;
constexpr int UDP_IDLE_S = 120;
constexpr int MAX_DNS_JOBS = 32, MAX_PING_JOBS = 16;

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

uint32_t sum_bytes(const uint8_t* p, size_t n, uint32_t sum) {
    for (; n > 1; p += 2, n -= 2) sum += static_cast<uint32_t>(p[0]) << 8 | p[1];
    if (n) sum += static_cast<uint32_t>(p[0]) << 8;
    return sum;
}

uint16_t fold(uint32_t sum) {
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    return static_cast<uint16_t>(~sum);
}

uint32_t pseudo_sum(uint32_t src, uint32_t dst, uint8_t proto, size_t len) {
    return (src >> 16) + (src & 0xFFFF) + (dst >> 16) + (dst & 0xFFFF) + proto + static_cast<uint32_t>(len);
}

inline bool seq_lt(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) < 0; }
inline bool seq_le(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) <= 0; }

sockaddr_in make_sa(uint32_t addr, uint16_t port) {
    sockaddr_in sa{};
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(addr);
    sa.sin_port = htons(port);
    return sa;
}

void set_nonblock(int fd) { ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK); }

int ms_until(Clock::time_point t, Clock::time_point now) {
    if (t <= now) return 0;
    return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(t - now).count()) + 1;
}

class UserNet;
using Completion = std::function<void(UserNet&)>;

// Results of blocking work (DNS lookups, pings) done on helper threads.
// Shared with those threads, so it outlives the backend if they are slow.
struct AsyncChannel {
    std::mutex m;
    std::vector<Completion> done;
    int fd = -1;              // own socket for waking the I/O thread
    sockaddr_in wake{};
    ~AsyncChannel() {
        if (fd >= 0) ::close(fd);
    }
    void post(Completion c) {
        {
            std::lock_guard<std::mutex> lock(m);
            done.push_back(std::move(c));
        }
        ::sendto(fd, "w", 1, 0, reinterpret_cast<const sockaddr*>(&wake), sizeof wake);
    }
};

class UserNet final : public Backend {
public:
    ~UserNet() override;
    bool configure(const Options& opts, std::string& error);
    bool start(std::string& error);
    void send(const uint8_t* data, size_t len) override;
    std::string describe() const override;

    void dns_done(uint32_t gip, uint16_t gport, const std::vector<uint8_t>& query, const std::vector<uint32_t>& addrs,
                  bool found);
    void ping_done(uint32_t gip, uint32_t dst, const std::vector<uint8_t>& msg, bool ok, uint8_t ttl);

private:
    // ---- configuration ----
    uint32_t net_ = 0x0A000200u, mask_ = 0xFFFFFF00u;
    uint32_t host_ = 0x0A000202u, dns_ = 0x0A000203u, dhcp_start_ = 0x0A00020Fu;
    struct Forward {
        bool udp = false;
        uint32_t host_addr = LOOPBACK;
        uint16_t host_port = 0;
        uint32_t guest_addr = 0;   // 0: the guest's address
        uint16_t guest_port = 0;
        int fd = -1;
        std::map<std::pair<uint32_t, uint16_t>, sockaddr_in> clients;   // UDP: guest-visible source -> real client
    };
    std::vector<Forward> fwds_;

    // ---- threads ----
    std::thread thread_;
    std::atomic<bool> stop_{false};
    int wake_rx_ = -1, wake_tx_ = -1;
    sockaddr_in wake_addr_{};
    std::atomic<bool> wake_pending_{false};
    std::mutex tx_mutex_;
    std::vector<Frame> tx_;
    std::shared_ptr<AsyncChannel> chan_;
    int dns_jobs_ = 0, ping_jobs_ = 0;

    // ---- guest ----
    uint32_t guest_ip_ = 0;
    std::map<uint32_t, std::array<uint8_t, 6>> macs_;
    std::map<std::array<uint8_t, 6>, uint32_t> leases_;
    struct Pending {
        uint32_t dst;
        Frame frame;
        Clock::time_point expires;
    };
    std::vector<Pending> arp_wait_;
    std::map<uint32_t, Clock::time_point> arp_asked_;
    uint16_t ip_id_ = 1;
    std::mt19937 rng_{std::random_device{}()};

    // ---- NAT state ----
    struct Udp {
        uint32_t gip;
        uint16_t gport;
        int fd;
        Clock::time_point last;
    };
    std::vector<Udp> udp_;

    struct Tcp {
        uint32_t gip = 0, rip = 0;
        uint16_t gport = 0, rport = 0;
        int fd = -1;
        enum State { CONNECTING, SYN_SENT, SYN_RCVD, ESTABLISHED, DEAD } state = CONNECTING;
        uint32_t iss = 0, snd_una = 0, snd_nxt = 0, snd_wnd = 0, rcv_nxt = 0;
        uint16_t mss = 536;
        std::string out;   // host -> guest, from snd_una
        std::string in;    // guest -> host, not yet written
        bool host_eof = false, fin_sent = false, fin_acked = false, guest_fin = false, host_shut = false;
        bool rto_armed = false;
        Clock::time_point rto_at, deadline;
        int rto_ms = TCP_RTO_MIN_MS, retries = 0;
        uint32_t adv_wnd = 0;
    };
    std::vector<std::unique_ptr<Tcp>> tcp_;

    void wake();
    void loop();
    void run_completions();
    void run_timers(Clock::time_point now);

    bool in_net(uint32_t a) const { return (a & mask_) == net_; }
    bool is_virtual(uint32_t a) const { return a == host_ || a == dns_; }
    uint32_t map_out(uint32_t a) const { return a == host_ ? LOOPBACK : a; }
    uint32_t map_in(uint32_t a) const { return (a >> 24) == 127 ? host_ : a; }
    uint32_t guest_addr() const { return guest_ip_ ? guest_ip_ : dhcp_start_; }
    void virtual_mac(uint32_t ip, uint8_t* mac) const {
        mac[0] = 0x52;
        mac[1] = 0x55;
        put32(mac + 2, ip);
    }
    void learn(uint32_t ip, const uint8_t* mac);

    // guest -> network
    void handle_frame(const uint8_t* f, size_t n);
    void handle_arp(const uint8_t* f, size_t n);
    void handle_ipv4(const uint8_t* f, size_t n);
    void handle_icmp(uint32_t src, uint32_t dst, const uint8_t* m, size_t len);
    void handle_udp(uint32_t src, uint32_t dst, const uint8_t* u, size_t len);
    void handle_dhcp(const uint8_t* b, size_t n);
    void handle_dns(uint32_t gip, uint16_t gport, const uint8_t* q, size_t n);
    void handle_tcp(uint32_t src, uint32_t dst, const uint8_t* seg, size_t len);

    // network -> guest
    void output_ip(uint32_t src, uint32_t dst, uint8_t proto, const uint8_t* payload, size_t len, uint8_t ttl = 64);
    void output_udp(uint32_t src, uint16_t sport, uint32_t dst, uint16_t dport, const uint8_t* data, size_t len);
    void to_guest(uint32_t dst, Frame&& f);
    void emit(Frame&& f);
    void arp_request(uint32_t ip);
    void dns_reply(uint32_t gip, uint16_t gport, const std::vector<uint8_t>& query, const std::vector<uint32_t>& addrs,
                   int rcode);

    // TCP
    Tcp* find_tcp(uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport);
    void tcp_open(uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport, uint32_t seq, uint16_t wnd, uint16_t mss);
    void tcp_accept(Forward& fw);
    void tcp_output(Tcp& c, uint8_t flags, uint32_t seq, const uint8_t* data, size_t len, bool mss_option = false);
    void tcp_reply_rst(uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport, uint32_t seq, uint32_t ack,
                       uint8_t flags, size_t seg_len);
    void tcp_send_pending(Tcp& c);
    void tcp_flush_in(Tcp& c);
    void tcp_host_readable(Tcp& c);
    void tcp_connected(Tcp& c);
    void tcp_abort(Tcp& c);
    void tcp_kill(Tcp& c);
    void tcp_check_done(Tcp& c);
    void tcp_arm(Tcp& c);
    uint16_t tcp_window(const Tcp& c) const { return static_cast<uint16_t>(std::min(TCP_IN_MAX, TCP_IN_MAX - c.in.size())); }

    // UDP
    void udp_readable(Udp& u);
    void fwd_udp_readable(Forward& fw);
};

// ===========================================================================
// Configuration and threads

bool parse_hostfwd(const std::string& v, bool& udp, uint32_t& haddr, uint16_t& hport, uint32_t& gaddr, uint16_t& gport) {
    // [tcp|udp]:[hostaddr]:hostport-[guestaddr]:guestport
    std::string s = v;
    udp = false;
    if (s.rfind("tcp:", 0) == 0) s = s.substr(4);
    else if (s.rfind("udp:", 0) == 0) { udp = true; s = s.substr(4); }
    const size_t dash = s.find('-');
    if (dash == std::string::npos) return false;
    auto endpoint = [](const std::string& e, uint32_t& addr, uint16_t& port, uint32_t def) {
        const size_t c = e.rfind(':');
        const std::string a = c == std::string::npos ? "" : e.substr(0, c);
        const std::string p = c == std::string::npos ? e : e.substr(c + 1);
        char* end = nullptr;
        const unsigned long n = std::strtoul(p.c_str(), &end, 10);
        if (p.empty() || *end || n == 0 || n > 65535) return false;
        port = static_cast<uint16_t>(n);
        if (a.empty()) addr = def;
        else if (!parse_ipv4(a, addr)) return false;
        return true;
    };
    return endpoint(s.substr(0, dash), haddr, hport, LOOPBACK) && endpoint(s.substr(dash + 1), gaddr, gport, 0);
}

bool UserNet::configure(const Options& opts, std::string& error) {
    bool host_set = false, dns_set = false, dhcp_set = false;
    for (size_t k = 1; k < opts.size(); ++k) {
        const auto& [key, value] = opts[k];
        if (key == "net") {
            const size_t slash = value.find('/');
            uint32_t a = 0;
            int bits = 24;
            if (!parse_ipv4(value.substr(0, slash), a) ||
                (slash != std::string::npos && (bits = std::atoi(value.c_str() + slash + 1)) < 8) || bits > 30) {
                error = "user network: bad net=" + value;
                return false;
            }
            mask_ = ~0u << (32 - bits);
            net_ = a & mask_;
        } else if (key == "host") {
            if (!parse_ipv4(value, host_)) { error = "user network: bad host=" + value; return false; }
            host_set = true;
        } else if (key == "dns") {
            if (!parse_ipv4(value, dns_)) { error = "user network: bad dns=" + value; return false; }
            dns_set = true;
        } else if (key == "dhcpstart") {
            if (!parse_ipv4(value, dhcp_start_)) { error = "user network: bad dhcpstart=" + value; return false; }
            dhcp_set = true;
        } else if (key == "hostfwd") {
            Forward f;
            if (!parse_hostfwd(value, f.udp, f.host_addr, f.host_port, f.guest_addr, f.guest_port)) {
                error = "user network: bad hostfwd=" + value + " (use tcp:[hostaddr]:hostport-[guestaddr]:guestport)";
                return false;
            }
            fwds_.push_back(f);
        } else {
            error = "user network: unknown option '" + key + "'";
            return false;
        }
    }
    if (!host_set) host_ = net_ | 2;
    if (!dns_set) dns_ = net_ | 3;
    if (!dhcp_set) dhcp_start_ = net_ | 15;
    if (!in_net(host_) || !in_net(dns_) || !in_net(dhcp_start_)) {
        error = "user network: host, dns and dhcpstart must lie inside net";
        return false;
    }
    return true;
}

int udp_socket_bound_to_loopback(sockaddr_in& addr) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    addr = make_sa(LOOPBACK, 0);
    socklen_t len = sizeof addr;
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0 ||
        ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) != 0) {
        ::close(fd);
        return -1;
    }
    set_nonblock(fd);
    return fd;
}

bool UserNet::start(std::string& error) {
    std::signal(SIGPIPE, SIG_IGN);
    wake_rx_ = udp_socket_bound_to_loopback(wake_addr_);
    wake_tx_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    chan_ = std::make_shared<AsyncChannel>();
    chan_->fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    chan_->wake = wake_addr_;
    if (wake_rx_ < 0 || wake_tx_ < 0 || chan_->fd < 0) {
        error = std::string("user network: cannot create sockets: ") + std::strerror(errno);
        return false;
    }
    set_nonblock(wake_tx_);
    set_nonblock(chan_->fd);
    for (auto& f : fwds_) {
        f.fd = ::socket(AF_INET, f.udp ? SOCK_DGRAM : SOCK_STREAM, 0);
        const int one = 1;
        ::setsockopt(f.fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        const sockaddr_in sa = make_sa(f.host_addr, f.host_port);
        if (f.fd < 0 || ::bind(f.fd, reinterpret_cast<const sockaddr*>(&sa), sizeof sa) != 0 ||
            (!f.udp && ::listen(f.fd, 16) != 0)) {
            error = "user network: cannot listen on " + format_ipv4(f.host_addr) + ":" + std::to_string(f.host_port) +
                    " (" + std::strerror(errno) + ")";
            return false;
        }
        set_nonblock(f.fd);
    }
    thread_ = std::thread([this] { loop(); });
    return true;
}

UserNet::~UserNet() {
    stop_ = true;
    if (thread_.joinable()) {
        wake();
        thread_.join();
    }
    for (auto& f : fwds_)
        if (f.fd >= 0) ::close(f.fd);
    for (auto& u : udp_) ::close(u.fd);
    for (auto& c : tcp_)
        if (c->fd >= 0) ::close(c->fd);
    if (wake_rx_ >= 0) ::close(wake_rx_);
    if (wake_tx_ >= 0) ::close(wake_tx_);
}

std::string UserNet::describe() const {
    std::string s = "user (net " + format_ipv4(net_) + "/" + std::to_string(32 - __builtin_ctz(mask_)) + ", gateway " +
                    format_ipv4(host_) + ", dns " + format_ipv4(dns_) + ", dhcp " + format_ipv4(dhcp_start_);
    for (const auto& f : fwds_)
        s += std::string(", ") + (f.udp ? "udp " : "tcp ") + format_ipv4(f.host_addr) + ":" + std::to_string(f.host_port) +
             " -> " + (f.guest_addr ? format_ipv4(f.guest_addr) : std::string("guest")) + ":" + std::to_string(f.guest_port);
    return s + ")";
}

void UserNet::wake() {
    ::sendto(wake_tx_, "x", 1, 0, reinterpret_cast<const sockaddr*>(&wake_addr_), sizeof wake_addr_);
}

void UserNet::send(const uint8_t* data, size_t len) {
    if (len < ETH || len > 65536) return;
    {
        std::lock_guard<std::mutex> lock(tx_mutex_);
        if (tx_.size() >= 4096) return;
        tx_.emplace_back(data, data + len);
    }
    if (!wake_pending_.exchange(true)) wake();
}

void UserNet::loop() {
    std::vector<pollfd> fds;
    enum Kind : uint8_t { WAKE, FWD, UDP, TCP };
    std::vector<std::pair<Kind, size_t>> who;
    std::vector<Frame> frames;
    static thread_local uint8_t buf[65536];
    while (!stop_) {
        fds.clear();
        who.clear();
        fds.push_back({wake_rx_, POLLIN, 0});
        who.emplace_back(WAKE, 0);
        for (size_t k = 0; k < fwds_.size(); ++k) {
            fds.push_back({fwds_[k].fd, POLLIN, 0});
            who.emplace_back(FWD, k);
        }
        for (size_t k = 0; k < udp_.size(); ++k) {
            fds.push_back({udp_[k].fd, POLLIN, 0});
            who.emplace_back(UDP, k);
        }
        Clock::time_point next = Clock::now() + std::chrono::seconds(1);
        for (size_t k = 0; k < tcp_.size(); ++k) {
            Tcp& c = *tcp_[k];
            if (c.rto_armed) next = std::min(next, c.rto_at);
            if (c.state == Tcp::CONNECTING) next = std::min(next, c.deadline);
            if (c.fd < 0) continue;
            short ev = 0;
            if (c.state == Tcp::CONNECTING) ev = POLLOUT;
            else if (c.state == Tcp::ESTABLISHED) {
                if (!c.host_eof && c.out.size() < TCP_OUT_MAX) ev |= POLLIN;
                if (!c.in.empty()) ev |= POLLOUT;
            }
            if (!ev) continue;
            fds.push_back({c.fd, ev, 0});
            who.emplace_back(TCP, k);
        }
        for (const auto& p : arp_wait_) next = std::min(next, p.expires);

        ::poll(fds.data(), static_cast<nfds_t>(fds.size()), ms_until(next, Clock::now()));
        if (stop_) break;

        // guest frames first: they may open connections the socket events refer to
        wake_pending_ = false;
        while (::recv(wake_rx_, buf, sizeof buf, 0) > 0) {}
        {
            std::lock_guard<std::mutex> lock(tx_mutex_);
            frames.swap(tx_);
        }
        for (const Frame& f : frames) handle_frame(f.data(), f.size());
        frames.clear();
        run_completions();

        for (size_t k = 1; k < fds.size(); ++k) {
            if (!fds[k].revents) continue;
            const auto [kind, idx] = who[k];
            if (kind == FWD) {
                if (fwds_[idx].udp) fwd_udp_readable(fwds_[idx]);
                else tcp_accept(fwds_[idx]);
            } else if (kind == UDP) {
                if (idx < udp_.size()) udp_readable(udp_[idx]);
            } else if (kind == TCP && idx < tcp_.size()) {
                Tcp& c = *tcp_[idx];
                if (c.state == Tcp::CONNECTING) tcp_connected(c);
                else if (c.state == Tcp::ESTABLISHED) {
                    if (fds[k].revents & (POLLOUT | POLLERR)) tcp_flush_in(c);
                    if (c.state == Tcp::ESTABLISHED && (fds[k].revents & (POLLIN | POLLHUP | POLLERR))) tcp_host_readable(c);
                }
            }
        }
        run_timers(Clock::now());
        tcp_.erase(std::remove_if(tcp_.begin(), tcp_.end(), [](const std::unique_ptr<Tcp>& c) { return c->state == Tcp::DEAD; }),
                   tcp_.end());
    }
}

void UserNet::run_completions() {
    std::vector<Completion> done;
    {
        std::lock_guard<std::mutex> lock(chan_->m);
        done.swap(chan_->done);
    }
    for (auto& c : done) c(*this);
}

void UserNet::run_timers(Clock::time_point now) {
    for (auto& cp : tcp_) {
        Tcp& c = *cp;
        if (c.state == Tcp::CONNECTING && now >= c.deadline) {
            tcp_reply_rst(c.gip, c.gport, c.rip, c.rport, 0, c.rcv_nxt, T_SYN, 0);
            tcp_kill(c);
            continue;
        }
        if (!c.rto_armed || now < c.rto_at || c.state == Tcp::DEAD) continue;
        c.rto_armed = false;
        if (++c.retries > (c.state == Tcp::ESTABLISHED ? 15 : 6)) {
            tcp_abort(c);
            continue;
        }
        c.rto_ms = std::min(c.rto_ms * 2, TCP_RTO_MAX_MS);
        switch (c.state) {
        case Tcp::SYN_SENT:
            tcp_output(c, T_SYN, c.iss, nullptr, 0, true);
            break;
        case Tcp::SYN_RCVD:
            tcp_output(c, T_SYN | T_ACK, c.iss, nullptr, 0, true);
            break;
        case Tcp::ESTABLISHED:
            // go back to the first unacknowledged byte
            c.snd_nxt = c.snd_una;
            if (c.fin_sent && !c.fin_acked) c.fin_sent = false;
            if (c.snd_wnd == 0 && !c.out.empty()) {   // zero-window probe
                tcp_output(c, T_ACK, c.snd_una, reinterpret_cast<const uint8_t*>(c.out.data()), 1);
                c.snd_nxt = c.snd_una + 1;
            } else {
                tcp_send_pending(c);
            }
            break;
        default:
            break;
        }
        tcp_arm(c);
    }
    // UDP flows idle for long are closed
    for (auto it = udp_.begin(); it != udp_.end();) {
        if (now - it->last > std::chrono::seconds(UDP_IDLE_S)) {
            ::close(it->fd);
            it = udp_.erase(it);
        } else {
            ++it;
        }
    }
    // frames waiting for the guest's ARP reply
    for (auto it = arp_wait_.begin(); it != arp_wait_.end();) {
        if (now >= it->expires) it = arp_wait_.erase(it);
        else ++it;
    }
}

// ===========================================================================
// Guest -> network

void UserNet::learn(uint32_t ip, const uint8_t* mac) {
    if (ip == 0 || !in_net(ip) || is_virtual(ip) || (mac[0] & 1)) return;
    guest_ip_ = ip;
    std::array<uint8_t, 6> m;
    std::memcpy(m.data(), mac, 6);
    macs_[ip] = m;
    for (auto it = arp_wait_.begin(); it != arp_wait_.end();) {
        if (it->dst == ip) {
            std::memcpy(it->frame.data(), mac, 6);
            emit(std::move(it->frame));
            it = arp_wait_.erase(it);
        } else {
            ++it;
        }
    }
}

void UserNet::handle_frame(const uint8_t* f, size_t n) {
    const uint16_t type = be16(f + 12);
    if (type == 0x0806) handle_arp(f, n);
    else if (type == 0x0800) handle_ipv4(f, n);
}

void UserNet::handle_arp(const uint8_t* f, size_t n) {
    if (n < ETH + 28) return;
    const uint8_t* a = f + ETH;
    if (be16(a) != 1 || be16(a + 2) != 0x0800 || a[4] != 6 || a[5] != 4) return;
    const uint16_t op = be16(a + 6);
    const uint8_t* sha = a + 8;
    const uint32_t spa = be32(a + 14), tpa = be32(a + 24);
    learn(spa, sha);
    if (op != 1 || !is_virtual(tpa)) return;
    Frame r(60, 0);
    std::memcpy(r.data(), sha, 6);
    virtual_mac(tpa, r.data() + 6);
    put16(r.data() + 12, 0x0806);
    uint8_t* p = r.data() + ETH;
    put16(p, 1);
    put16(p + 2, 0x0800);
    p[4] = 6;
    p[5] = 4;
    put16(p + 6, 2);
    virtual_mac(tpa, p + 8);
    put32(p + 14, tpa);
    std::memcpy(p + 18, sha, 6);
    put32(p + 24, spa);
    deliver(std::move(r));
}

void UserNet::handle_ipv4(const uint8_t* f, size_t n) {
    if (n < ETH + IPH) return;
    const uint8_t* ip = f + ETH;
    if ((ip[0] >> 4) != 4) return;
    const size_t ihl = (ip[0] & 15u) * 4u;
    const size_t total = be16(ip + 2);
    if (ihl < IPH || total < ihl || ETH + total > n) return;
    if (be16(ip + 6) & 0x3FFF) return;   // fragments are not reassembled
    const uint32_t src = be32(ip + 12), dst = be32(ip + 16);
    learn(src, f + 6);
    const uint8_t* l4 = ip + ihl;
    const size_t len = total - ihl;
    switch (ip[9]) {
    case P_ICMP: handle_icmp(src, dst, l4, len); break;
    case P_UDP: handle_udp(src, dst, l4, len); break;
    case P_TCP: handle_tcp(src, dst, l4, len); break;
    default: break;
    }
}

void UserNet::handle_icmp(uint32_t src, uint32_t dst, const uint8_t* m, size_t len) {
    if (len < 8 || m[0] != 8) return;   // echo requests only
    if (is_virtual(dst)) {
        std::vector<uint8_t> r(m, m + len);
        r[0] = 0;
        put16(&r[2], 0);
        put16(&r[2], fold(sum_bytes(r.data(), r.size(), 0)));
        output_ip(dst, src, P_ICMP, r.data(), r.size(), 255);
        return;
    }
    if (in_net(dst) || dst == 0xFFFFFFFFu || (dst >> 28) == 14 || ping_jobs_ >= MAX_PING_JOBS) return;
    ++ping_jobs_;
    std::vector<uint8_t> msg(m, m + len);
    std::thread([ch = chan_, src, dst, real = map_out(dst), msg]() {
        uint8_t ttl = 64;
        const bool ok = host_ping(real, msg.data() + 8, msg.size() - 8, 4000, ttl);
        ch->post([src, dst, msg, ok, ttl](UserNet& u) { u.ping_done(src, dst, msg, ok, ttl); });
    }).detach();
}

void UserNet::ping_done(uint32_t gip, uint32_t dst, const std::vector<uint8_t>& msg, bool ok, uint8_t ttl) {
    --ping_jobs_;
    if (!ok) return;
    std::vector<uint8_t> r(msg);
    r[0] = 0;
    put16(&r[2], 0);
    put16(&r[2], fold(sum_bytes(r.data(), r.size(), 0)));
    output_ip(dst, gip, P_ICMP, r.data(), r.size(), ttl);
}

void UserNet::handle_udp(uint32_t src, uint32_t dst, const uint8_t* u, size_t len) {
    if (len < 8) return;
    const uint16_t sport = be16(u), dport = be16(u + 2);
    const size_t ulen = be16(u + 4);
    if (ulen < 8 || ulen > len) return;
    const uint8_t* data = u + 8;
    const size_t dlen = ulen - 8;
    if (dport == 67 && sport == 68) {
        handle_dhcp(data, dlen);
        return;
    }
    if (dst == dns_) {
        if (dport == 53) handle_dns(src, sport, data, dlen);
        return;
    }
    if (dst == 0xFFFFFFFFu || dst == (net_ | ~mask_) || (dst >> 28) == 14) return;   // broadcast, multicast
    if (in_net(dst) && dst != host_) return;
    if (!in_net(src)) return;
    // reply to a client of a UDP port forward
    for (auto& fw : fwds_) {
        if (!fw.udp || sport != fw.guest_port) continue;
        auto it = fw.clients.find({dst, dport});
        if (it != fw.clients.end()) {
            ::sendto(fw.fd, data, dlen, 0, reinterpret_cast<const sockaddr*>(&it->second), sizeof it->second);
            return;
        }
    }
    Udp* flow = nullptr;
    for (auto& f : udp_)
        if (f.gip == src && f.gport == sport) flow = &f;
    if (!flow) {
        const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) return;
        const sockaddr_in any = make_sa(0, 0);
        ::bind(fd, reinterpret_cast<const sockaddr*>(&any), sizeof any);
        set_nonblock(fd);
        udp_.push_back(Udp{src, sport, fd, Clock::now()});
        flow = &udp_.back();
    }
    flow->last = Clock::now();
    const sockaddr_in to = make_sa(map_out(dst), dport);
    ::sendto(flow->fd, data, dlen, 0, reinterpret_cast<const sockaddr*>(&to), sizeof to);
}

void UserNet::udp_readable(Udp& u) {
    static thread_local uint8_t buf[65536];
    while (true) {
        sockaddr_in from{};
        socklen_t fl = sizeof from;
        const ssize_t n = ::recvfrom(u.fd, buf, sizeof buf, 0, reinterpret_cast<sockaddr*>(&from), &fl);
        if (n < 0) break;
        u.last = Clock::now();
        if (static_cast<size_t>(n) > 1472) continue;   // would need IP fragmentation
        output_udp(map_in(ntohl(from.sin_addr.s_addr)), ntohs(from.sin_port), u.gip, u.gport, buf, static_cast<size_t>(n));
    }
}

void UserNet::fwd_udp_readable(Forward& fw) {
    static thread_local uint8_t buf[65536];
    while (true) {
        sockaddr_in from{};
        socklen_t fl = sizeof from;
        const ssize_t n = ::recvfrom(fw.fd, buf, sizeof buf, 0, reinterpret_cast<sockaddr*>(&from), &fl);
        if (n < 0) break;
        if (static_cast<size_t>(n) > 1472) continue;
        const uint32_t src = map_in(ntohl(from.sin_addr.s_addr));
        const uint16_t sport = ntohs(from.sin_port);
        fw.clients[{src, sport}] = from;
        output_udp(src, sport, fw.guest_addr ? fw.guest_addr : guest_addr(), fw.guest_port, buf, static_cast<size_t>(n));
    }
}

// BOOTP/DHCP server: one lease per client MAC address, starting at dhcpstart
void UserNet::handle_dhcp(const uint8_t* b, size_t n) {
    if (n < 240 || b[0] != 1 || be32(b + 236) != 0x63825363u) return;
    int type = 0;
    uint32_t requested = 0;
    for (size_t p = 240; p < n;) {
        const uint8_t opt = b[p];
        if (opt == 255) break;
        if (opt == 0) { ++p; continue; }
        if (p + 2 > n || p + 2 + b[p + 1] > n) break;
        const uint8_t l = b[p + 1];
        if (opt == 53 && l >= 1) type = b[p + 2];
        if (opt == 50 && l == 4) requested = be32(b + p + 2);
        p += 2u + l;
    }
    std::array<uint8_t, 6> mac;
    std::memcpy(mac.data(), b + 28, 6);
    auto it = leases_.find(mac);
    if (it == leases_.end()) {
        if (leases_.size() >= 16) return;
        it = leases_.emplace(mac, dhcp_start_ + static_cast<uint32_t>(leases_.size())).first;
    }
    const uint32_t lease = it->second;
    int reply;
    if (type == 1) {
        reply = 2;   // DISCOVER -> OFFER
    } else if (type == 3) {
        const uint32_t want = requested ? requested : be32(b + 12);
        reply = (want == 0 || want == lease) ? 5 : 6;   // REQUEST -> ACK / NAK
    } else {
        return;
    }
    std::vector<uint8_t> r(300, 0);
    r[0] = 2;
    r[1] = 1;
    r[2] = 6;
    std::memcpy(&r[4], b + 4, 4);     // xid
    std::memcpy(&r[10], b + 10, 2);   // flags
    if (reply != 6) put32(&r[16], lease);
    put32(&r[20], host_);
    std::memcpy(&r[28], b + 28, 16);   // chaddr
    put32(&r[236], 0x63825363u);
    size_t p = 240;
    auto opt = [&](uint8_t code, std::initializer_list<uint32_t> words, uint8_t bytes) {
        r[p++] = code;
        r[p++] = bytes;
        if (bytes == 1) {
            r[p++] = static_cast<uint8_t>(*words.begin());
            return;
        }
        for (uint32_t w : words) {
            put32(&r[p], w);
            p += 4;
        }
    };
    opt(53, {static_cast<uint32_t>(reply)}, 1);
    opt(54, {host_}, 4);
    if (reply != 6) {
        opt(51, {86400}, 4);
        opt(1, {mask_}, 4);
        opt(3, {host_}, 4);
        opt(6, {dns_}, 4);
    }
    r[p++] = 255;
    if (reply == 5) {
        macs_[lease] = mac;
        guest_ip_ = lease;
    }
    output_udp(host_, 67, 0xFFFFFFFFu, 68, r.data(), r.size());
}

// DNS: A queries are answered through the host resolver, other types get an empty answer
void UserNet::handle_dns(uint32_t gip, uint16_t gport, const uint8_t* q, size_t n) {
    if (n < 12 || (q[2] & 0x80) || be16(q + 4) != 1) return;
    std::string name;
    size_t p = 12;
    while (p < n && q[p]) {
        const size_t l = q[p];
        if (l > 63 || p + 1 + l > n) return;
        if (!name.empty()) name += '.';
        name.append(reinterpret_cast<const char*>(q + p + 1), l);
        p += 1 + l;
    }
    if (p + 5 > n) return;
    const uint16_t qtype = be16(q + p + 1), qclass = be16(q + p + 3);
    std::vector<uint8_t> query(q, q + p + 5);   // header and question only
    if (qclass != 1 || qtype != 1 || name.empty()) {
        dns_reply(gip, gport, query, {}, 0);
        return;
    }
    if (dns_jobs_ >= MAX_DNS_JOBS) return;
    ++dns_jobs_;
    std::thread([ch = chan_, gip, gport, name, query]() {
        std::vector<uint32_t> addrs;
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo* res = nullptr;
        const bool found = ::getaddrinfo(name.c_str(), nullptr, &hints, &res) == 0;
        for (addrinfo* r = res; r && addrs.size() < 8; r = r->ai_next) {
            const uint32_t a = ntohl(reinterpret_cast<const sockaddr_in*>(r->ai_addr)->sin_addr.s_addr);
            if (std::find(addrs.begin(), addrs.end(), a) == addrs.end()) addrs.push_back(a);
        }
        if (res) ::freeaddrinfo(res);
        ch->post([gip, gport, query, addrs, found](UserNet& u) { u.dns_done(gip, gport, query, addrs, found); });
    }).detach();
}

void UserNet::dns_done(uint32_t gip, uint16_t gport, const std::vector<uint8_t>& query, const std::vector<uint32_t>& addrs,
                       bool found) {
    --dns_jobs_;
    std::vector<uint32_t> mapped;
    for (uint32_t a : addrs) mapped.push_back(map_in(a));
    dns_reply(gip, gport, query, mapped, found ? 0 : 3);
}

void UserNet::dns_reply(uint32_t gip, uint16_t gport, const std::vector<uint8_t>& query, const std::vector<uint32_t>& addrs,
                        int rcode) {
    std::vector<uint8_t> r(query);
    r[2] = static_cast<uint8_t>(0x80 | (query[2] & 0x79));   // response, opcode, RD
    r[3] = static_cast<uint8_t>(0x80 | rcode);               // RA
    put16(&r[6], static_cast<uint32_t>(addrs.size()));
    put16(&r[8], 0);
    put16(&r[10], 0);
    for (uint32_t a : addrs) {
        const uint8_t rr[16] = {0xC0, 0x0C, 0, 1, 0, 1, 0, 0, 0x01, 0x2C, 0, 4,
                                static_cast<uint8_t>(a >> 24), static_cast<uint8_t>(a >> 16), static_cast<uint8_t>(a >> 8),
                                static_cast<uint8_t>(a)};
        r.insert(r.end(), rr, rr + sizeof rr);
    }
    output_udp(dns_, 53, gip, gport, r.data(), r.size());
}

// ===========================================================================
// TCP

UserNet::Tcp* UserNet::find_tcp(uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport) {
    for (auto& c : tcp_)
        if (c->state != Tcp::DEAD && c->gip == gip && c->gport == gport && c->rip == rip && c->rport == rport) return c.get();
    return nullptr;
}

uint16_t parse_mss(const uint8_t* seg, size_t hl) {
    for (size_t p = 20; p < hl;) {
        const uint8_t kind = seg[p];
        if (kind == 0) break;
        if (kind == 1) { ++p; continue; }
        if (p + 1 >= hl || seg[p + 1] < 2) break;
        if (kind == 2 && seg[p + 1] == 4 && p + 4 <= hl) return be16(seg + p + 2);
        p += seg[p + 1];
    }
    return 536;
}

void UserNet::handle_tcp(uint32_t src, uint32_t dst, const uint8_t* seg, size_t len) {
    if (len < 20) return;
    const uint16_t sport = be16(seg), dport = be16(seg + 2);
    const uint32_t seq = be32(seg + 4), ack = be32(seg + 8);
    const size_t hl = (seg[12] >> 4) * 4u;
    if (hl < 20 || hl > len) return;
    const uint8_t fl = seg[13];
    const uint16_t wnd = be16(seg + 14);
    const uint8_t* data = seg + hl;
    const size_t dlen = len - hl;

    Tcp* c = find_tcp(src, sport, dst, dport);
    if (!c) {
        if ((fl & (T_SYN | T_ACK | T_RST)) == T_SYN) {
            if ((in_net(dst) && dst != host_) || dst == 0xFFFFFFFFu || (dst >> 28) == 14 || !in_net(src)) return;
            tcp_open(src, sport, dst, dport, seq, wnd, parse_mss(seg, hl));
        } else if (!(fl & T_RST)) {
            tcp_reply_rst(src, sport, dst, dport, seq, ack, fl, dlen);
        }
        return;
    }
    if (fl & T_RST) {
        tcp_kill(*c);
        return;
    }
    switch (c->state) {
    case Tcp::CONNECTING:
        return;   // a retransmitted SYN while the host connects
    case Tcp::SYN_SENT:
        if ((fl & (T_SYN | T_ACK)) == (T_SYN | T_ACK) && ack == c->iss + 1) {
            c->rcv_nxt = seq + 1;
            c->snd_una = c->snd_nxt = c->iss + 1;
            c->snd_wnd = wnd;
            c->mss = std::min<uint16_t>(parse_mss(seg, hl), 1460);
            c->state = Tcp::ESTABLISHED;
            c->rto_armed = false;
            c->retries = 0;
            c->rto_ms = TCP_RTO_MIN_MS;
            tcp_output(*c, T_ACK, c->snd_nxt, nullptr, 0);
            tcp_send_pending(*c);
        }
        return;
    case Tcp::SYN_RCVD:
        if (fl & T_SYN) {
            if (seq + 1 == c->rcv_nxt) tcp_output(*c, T_SYN | T_ACK, c->iss, nullptr, 0, true);
            return;
        }
        if (!(fl & T_ACK) || ack != c->iss + 1) return;
        c->state = Tcp::ESTABLISHED;
        c->snd_una = c->snd_nxt = c->iss + 1;
        c->rto_armed = false;
        c->retries = 0;
        c->rto_ms = TCP_RTO_MIN_MS;
        break;
    case Tcp::ESTABLISHED:
        if (fl & T_SYN) {
            tcp_output(*c, T_ACK, c->snd_nxt, nullptr, 0);
            return;
        }
        break;
    default:
        return;
    }

    if (fl & T_ACK) {
        if (seq_lt(c->snd_una, ack) && seq_le(ack, c->snd_nxt)) {
            uint32_t acked = ack - c->snd_una;
            if (c->fin_sent && ack == c->snd_nxt) {   // FIN takes the last sequence number
                c->fin_acked = true;
                --acked;
            }
            c->out.erase(0, std::min<size_t>(acked, c->out.size()));
            c->snd_una = ack;
            c->retries = 0;
            c->rto_ms = TCP_RTO_MIN_MS;
            c->rto_armed = false;
            if (c->snd_una != c->snd_nxt) tcp_arm(*c);
        }
        if (seq_le(c->snd_una, ack)) c->snd_wnd = wnd;
    }
    if (dlen || (fl & T_FIN)) {
        if (seq == c->rcv_nxt) {
            const size_t take = std::min(dlen, TCP_IN_MAX - c->in.size());
            c->in.append(reinterpret_cast<const char*>(data), take);
            c->rcv_nxt += static_cast<uint32_t>(take);
            if ((fl & T_FIN) && take == dlen && !c->guest_fin) {
                c->guest_fin = true;
                c->rcv_nxt += 1;
            }
            tcp_flush_in(*c);
            if (c->state == Tcp::DEAD) return;
        }
        tcp_output(*c, T_ACK, c->snd_nxt, nullptr, 0);   // also acknowledges duplicates
    }
    tcp_send_pending(*c);
    tcp_check_done(*c);
}

void UserNet::tcp_open(uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport, uint32_t seq, uint16_t wnd, uint16_t mss) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        tcp_reply_rst(gip, gport, rip, rport, seq, 0, T_SYN, 0);
        return;
    }
    set_nonblock(fd);
    const int one = 1;
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    auto c = std::make_unique<Tcp>();
    c->gip = gip;
    c->gport = gport;
    c->rip = rip;
    c->rport = rport;
    c->fd = fd;
    c->rcv_nxt = seq + 1;
    c->snd_wnd = wnd;
    c->mss = std::min<uint16_t>(mss, 1460);
    c->iss = rng_();
    c->deadline = Clock::now() + std::chrono::seconds(30);
    const sockaddr_in sa = make_sa(map_out(rip), rport);
    if (::connect(fd, reinterpret_cast<const sockaddr*>(&sa), sizeof sa) != 0 && errno != EINPROGRESS) {
        ::close(fd);
        tcp_reply_rst(gip, gport, rip, rport, seq, 0, T_SYN, 0);
        return;
    }
    c->state = Tcp::CONNECTING;
    tcp_.push_back(std::move(c));
}

void UserNet::tcp_connected(Tcp& c) {
    int err = 0;
    socklen_t len = sizeof err;
    ::getsockopt(c.fd, SOL_SOCKET, SO_ERROR, &err, &len);
    if (err != 0) {
        tcp_reply_rst(c.gip, c.gport, c.rip, c.rport, 0, c.rcv_nxt - 1, T_SYN, 0);
        tcp_kill(c);
        return;
    }
    c.state = Tcp::SYN_RCVD;
    c.snd_una = c.iss;
    c.snd_nxt = c.iss + 1;
    tcp_output(c, T_SYN | T_ACK, c.iss, nullptr, 0, true);
    tcp_arm(c);
}

void UserNet::tcp_accept(Forward& fw) {
    while (true) {
        sockaddr_in from{};
        socklen_t fl = sizeof from;
        const int fd = ::accept(fw.fd, reinterpret_cast<sockaddr*>(&from), &fl);
        if (fd < 0) return;
        set_nonblock(fd);
        const int one = 1;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        auto c = std::make_unique<Tcp>();
        c->fd = fd;
        c->gip = fw.guest_addr ? fw.guest_addr : guest_addr();
        c->gport = fw.guest_port;
        c->rip = map_in(ntohl(from.sin_addr.s_addr));
        c->rport = ntohs(from.sin_port);
        if (Tcp* old = find_tcp(c->gip, c->gport, c->rip, c->rport)) tcp_kill(*old);
        c->iss = rng_();
        c->snd_una = c->iss;
        c->snd_nxt = c->iss + 1;
        c->state = Tcp::SYN_SENT;
        tcp_output(*c, T_SYN, c->iss, nullptr, 0, true);
        tcp_arm(*c);
        tcp_.push_back(std::move(c));
    }
}

void UserNet::tcp_output(Tcp& c, uint8_t flags, uint32_t seq, const uint8_t* data, size_t len, bool mss_option) {
    const size_t hl = mss_option ? 24 : 20;
    std::vector<uint8_t> t(hl + len, 0);
    put16(&t[0], c.rport);
    put16(&t[2], c.gport);
    put32(&t[4], seq);
    put32(&t[8], (flags & T_ACK) ? c.rcv_nxt : 0);
    t[12] = static_cast<uint8_t>((hl / 4) << 4);
    t[13] = flags;
    c.adv_wnd = tcp_window(c);
    put16(&t[14], c.adv_wnd);
    if (mss_option) {
        t[20] = 2;
        t[21] = 4;
        put16(&t[22], 1460);
    }
    if (len) std::memcpy(&t[hl], data, len);
    put16(&t[16], fold(sum_bytes(t.data(), t.size(), pseudo_sum(c.rip, c.gip, P_TCP, t.size()))));
    output_ip(c.rip, c.gip, P_TCP, t.data(), t.size());
}

void UserNet::tcp_reply_rst(uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport, uint32_t seq, uint32_t ack,
                            uint8_t flags, size_t seg_len) {
    uint8_t t[20] = {};
    put16(t, rport);
    put16(t + 2, gport);
    if (flags & T_ACK) {
        put32(t + 4, ack);
        t[13] = T_RST;
    } else {
        put32(t + 8, seq + static_cast<uint32_t>(seg_len) + ((flags & T_SYN) ? 1 : 0) + ((flags & T_FIN) ? 1 : 0));
        t[13] = T_RST | T_ACK;
    }
    t[12] = 5 << 4;
    put16(t + 16, fold(sum_bytes(t, sizeof t, pseudo_sum(rip, gip, P_TCP, sizeof t))));
    output_ip(rip, gip, P_TCP, t, sizeof t);
}

void UserNet::tcp_send_pending(Tcp& c) {
    if (c.state != Tcp::ESTABLISHED || c.fin_sent) return;
    size_t off = c.snd_nxt - c.snd_una;   // bytes of out already in flight
    const size_t wnd = c.snd_wnd;
    while (off < c.out.size() && off < wnd) {
        const size_t n = std::min({static_cast<size_t>(c.mss), c.out.size() - off, wnd - off});
        const bool last = off + n == c.out.size();
        tcp_output(c, static_cast<uint8_t>(T_ACK | (last ? T_PSH : 0)), c.snd_una + static_cast<uint32_t>(off),
                   reinterpret_cast<const uint8_t*>(c.out.data()) + off, n);
        off += n;
    }
    c.snd_nxt = c.snd_una + static_cast<uint32_t>(off);
    if (c.host_eof && off == c.out.size()) {
        tcp_output(c, T_FIN | T_ACK, c.snd_nxt, nullptr, 0);
        ++c.snd_nxt;
        c.fin_sent = true;
    }
    if (!c.rto_armed && (c.snd_nxt != c.snd_una || (c.snd_wnd == 0 && !c.out.empty()))) tcp_arm(c);
}

void UserNet::tcp_flush_in(Tcp& c) {
    while (!c.in.empty() && c.fd >= 0) {
        const ssize_t w = ::send(c.fd, c.in.data(), c.in.size(), MSG_NOSIGNAL);
        if (w > 0) {
            c.in.erase(0, static_cast<size_t>(w));
            continue;
        }
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) break;
        tcp_abort(c);
        return;
    }
    if (c.in.empty() && c.guest_fin && !c.host_shut && c.fd >= 0) {
        ::shutdown(c.fd, SHUT_WR);
        c.host_shut = true;
    }
    // tell the guest when a closed window opens again
    if (c.state == Tcp::ESTABLISHED && c.adv_wnd < c.mss && tcp_window(c) >= c.mss) tcp_output(c, T_ACK, c.snd_nxt, nullptr, 0);
    tcp_check_done(c);
}

void UserNet::tcp_host_readable(Tcp& c) {
    static thread_local char buf[65536];
    while (!c.host_eof && c.out.size() < TCP_OUT_MAX) {
        const ssize_t n = ::recv(c.fd, buf, std::min(sizeof buf, TCP_OUT_MAX - c.out.size()), 0);
        if (n > 0) {
            c.out.append(buf, static_cast<size_t>(n));
            continue;
        }
        if (n == 0) {
            c.host_eof = true;
            break;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
        tcp_abort(c);
        return;
    }
    tcp_send_pending(c);
    tcp_check_done(c);
}

void UserNet::tcp_abort(Tcp& c) {
    if (c.state == Tcp::ESTABLISHED || c.state == Tcp::SYN_RCVD) {
        uint8_t t[20] = {};
        put16(t, c.rport);
        put16(t + 2, c.gport);
        put32(t + 4, c.snd_nxt);
        put32(t + 8, c.rcv_nxt);
        t[12] = 5 << 4;
        t[13] = T_RST | T_ACK;
        put16(t + 16, fold(sum_bytes(t, sizeof t, pseudo_sum(c.rip, c.gip, P_TCP, sizeof t))));
        output_ip(c.rip, c.gip, P_TCP, t, sizeof t);
    }
    tcp_kill(c);
}

void UserNet::tcp_kill(Tcp& c) {
    if (c.fd >= 0) ::close(c.fd);
    c.fd = -1;
    c.state = Tcp::DEAD;
    c.rto_armed = false;
}

void UserNet::tcp_check_done(Tcp& c) {
    if (c.state == Tcp::ESTABLISHED && c.fin_acked && c.guest_fin && c.in.empty()) tcp_kill(c);
}

void UserNet::tcp_arm(Tcp& c) {
    c.rto_armed = true;
    c.rto_at = Clock::now() + std::chrono::milliseconds(c.rto_ms);
}

// ===========================================================================
// Network -> guest

void UserNet::output_ip(uint32_t src, uint32_t dst, uint8_t proto, const uint8_t* payload, size_t len, uint8_t ttl) {
    Frame f(ETH + IPH + len);
    uint8_t* ip = f.data() + ETH;
    ip[0] = 0x45;
    ip[1] = 0;
    put16(ip + 2, static_cast<uint32_t>(IPH + len));
    put16(ip + 4, ip_id_++);
    put16(ip + 6, 0);
    ip[8] = ttl;
    ip[9] = proto;
    put16(ip + 10, 0);
    put32(ip + 12, src);
    put32(ip + 16, dst);
    put16(ip + 10, fold(sum_bytes(ip, IPH, 0)));
    std::memcpy(ip + IPH, payload, len);
    to_guest(dst, std::move(f));
}

void UserNet::output_udp(uint32_t src, uint16_t sport, uint32_t dst, uint16_t dport, const uint8_t* data, size_t len) {
    std::vector<uint8_t> u(8 + len);
    put16(&u[0], sport);
    put16(&u[2], dport);
    put16(&u[4], static_cast<uint32_t>(u.size()));
    put16(&u[6], 0);
    if (len) std::memcpy(&u[8], data, len);
    uint16_t sum = fold(sum_bytes(u.data(), u.size(), pseudo_sum(src, dst, P_UDP, u.size())));
    put16(&u[6], sum ? sum : 0xFFFF);
    output_ip(src, dst, P_UDP, u.data(), u.size());
}

void UserNet::to_guest(uint32_t dst, Frame&& f) {
    virtual_mac(host_, f.data() + 6);
    put16(f.data() + 12, 0x0800);
    if (dst == 0xFFFFFFFFu) {
        std::memset(f.data(), 0xFF, 6);
        emit(std::move(f));
        return;
    }
    auto it = macs_.find(dst);
    if (it != macs_.end()) {
        std::memcpy(f.data(), it->second.data(), 6);
        emit(std::move(f));
        return;
    }
    const auto now = Clock::now();
    if (arp_wait_.size() < 256) arp_wait_.push_back(Pending{dst, std::move(f), now + std::chrono::seconds(3)});
    auto asked = arp_asked_.find(dst);
    if (asked == arp_asked_.end() || now - asked->second > std::chrono::seconds(1)) {
        arp_asked_[dst] = now;
        arp_request(dst);
    }
}

void UserNet::arp_request(uint32_t ip) {
    Frame r(60, 0);
    std::memset(r.data(), 0xFF, 6);
    virtual_mac(host_, r.data() + 6);
    put16(r.data() + 12, 0x0806);
    uint8_t* p = r.data() + ETH;
    put16(p, 1);
    put16(p + 2, 0x0800);
    p[4] = 6;
    p[5] = 4;
    put16(p + 6, 1);
    virtual_mac(host_, p + 8);
    put32(p + 14, host_);
    put32(p + 24, ip);
    deliver(std::move(r));
}

void UserNet::emit(Frame&& f) {
    if (f.size() < 60) f.resize(60, 0);
    deliver(std::move(f));
}

} // namespace

std::unique_ptr<Backend> create_user_backend(const Options& opts, std::string& error) {
    auto b = std::make_unique<UserNet>();
    if (!b->configure(opts, error) || !b->start(error)) return nullptr;
    return b;
}

} // namespace rtos_sim::net

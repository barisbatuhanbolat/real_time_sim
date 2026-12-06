// Backend factory, frame queue, pcap writer and the UDP datagram backend.

#include "net/net_backend.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace rtos_sim::net {

// ---------------------------------------------------------------------------
// Frame queue

bool Backend::receive(Frame& f) {
    if (!rx_pending()) return false;
    std::lock_guard<std::mutex> lock(rx_mutex_);
    if (rx_.empty()) return false;
    f = std::move(rx_.front());
    rx_.pop_front();
    rx_count_.store(rx_.size(), std::memory_order_release);
    return true;
}

void Backend::deliver(Frame&& f) {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    if (rx_.size() >= MAX_QUEUED) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    rx_.push_back(std::move(f));
    rx_count_.store(rx_.size(), std::memory_order_release);
    if (rx_.size() == 1 && notify_) notify_();
}

void Backend::set_rx_notify(std::function<void()> fn) {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    notify_ = std::move(fn);
}

// ---------------------------------------------------------------------------
// Parsing helpers

bool parse_mac(const std::string& s, uint8_t mac[6]) {
    unsigned v[6];
    char sep[5];
    if (std::sscanf(s.c_str(), "%x%c%x%c%x%c%x%c%x%c%x", &v[0], &sep[0], &v[1], &sep[1], &v[2], &sep[2], &v[3], &sep[3],
                    &v[4], &sep[4], &v[5]) != 11)
        return false;
    for (int k = 0; k < 6; ++k) {
        if (v[k] > 255) return false;
        mac[k] = static_cast<uint8_t>(v[k]);
    }
    return true;
}

bool parse_ipv4(const std::string& s, uint32_t& addr) {
    unsigned a, b, c, d;
    char tail;
    if (std::sscanf(s.c_str(), "%u.%u.%u.%u%c", &a, &b, &c, &d, &tail) != 4 || a > 255 || b > 255 || c > 255 || d > 255)
        return false;
    addr = (a << 24) | (b << 16) | (c << 8) | d;
    return true;
}

std::string format_ipv4(uint32_t a) {
    char buf[20];
    std::snprintf(buf, sizeof buf, "%u.%u.%u.%u", a >> 24, (a >> 16) & 255, (a >> 8) & 255, a & 255);
    return buf;
}

std::vector<std::pair<std::string, std::string>> split_options(const std::string& spec) {
    std::vector<std::pair<std::string, std::string>> out;
    size_t pos = 0;
    while (pos <= spec.size()) {
        size_t end = spec.find(',', pos);
        if (end == std::string::npos) end = spec.size();
        const std::string item = spec.substr(pos, end - pos);
        if (!item.empty()) {
            const size_t eq = item.find('=');
            if (eq == std::string::npos) out.emplace_back(item, "");
            else out.emplace_back(item.substr(0, eq), item.substr(eq + 1));
        }
        pos = end + 1;
    }
    return out;
}

namespace {

// "addr:port" or ":port" or "port"
bool parse_endpoint(const std::string& s, sockaddr_in& sa, bool need_addr) {
    std::memset(&sa, 0, sizeof sa);
    sa.sin_family = AF_INET;
    const size_t colon = s.rfind(':');
    const std::string host = colon == std::string::npos ? "" : s.substr(0, colon);
    const std::string port = colon == std::string::npos ? s : s.substr(colon + 1);
    char* end = nullptr;
    const unsigned long p = std::strtoul(port.c_str(), &end, 10);
    if (port.empty() || *end || p > 65535) return false;
    sa.sin_port = htons(static_cast<uint16_t>(p));
    uint32_t a = 0;
    if (host.empty()) {
        if (need_addr) return false;
        a = INADDR_ANY;
    } else if (!parse_ipv4(host, a)) {
        return false;
    }
    sa.sin_addr.s_addr = htonl(a);
    return true;
}

// ---------------------------------------------------------------------------
// Unplugged cable

class NoneBackend final : public Backend {
public:
    void send(const uint8_t*, size_t) override {}
    std::string describe() const override { return "none"; }
    bool link_up() const override { return false; }
};

// ---------------------------------------------------------------------------
// One Ethernet frame per UDP datagram (QEMU -netdev dgram / socket,udp=)

class UdpBackend final : public Backend {
public:
    ~UdpBackend() override {
        stop_ = true;
        if (thread_.joinable()) thread_.join();
        if (fd_ >= 0) ::close(fd_);
    }

    bool start(const sockaddr_in& local, const sockaddr_in& remote, std::string& error) {
        remote_ = remote;
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) { error = std::string("udp backend: socket: ") + std::strerror(errno); return false; }
        const int one = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        if (::bind(fd_, reinterpret_cast<const sockaddr*>(&local), sizeof local) != 0) {
            error = std::string("udp backend: bind: ") + std::strerror(errno);
            return false;
        }
        ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL) | O_NONBLOCK);
        local_ = local;
        thread_ = std::thread([this] { loop(); });
        return true;
    }

    void send(const uint8_t* data, size_t len) override {
        ::sendto(fd_, data, len, 0, reinterpret_cast<const sockaddr*>(&remote_), sizeof remote_);
    }

    std::string describe() const override {
        return "udp local " + format_ipv4(ntohl(local_.sin_addr.s_addr)) + ":" + std::to_string(ntohs(local_.sin_port)) +
               " remote " + format_ipv4(ntohl(remote_.sin_addr.s_addr)) + ":" + std::to_string(ntohs(remote_.sin_port));
    }

private:
    int fd_ = -1;
    sockaddr_in local_{}, remote_{};
    std::atomic<bool> stop_{false};
    std::thread thread_;

    void loop() {
        uint8_t buf[65536];
        while (!stop_) {
            pollfd p{fd_, POLLIN, 0};
            if (::poll(&p, 1, 100) <= 0) continue;
            while (true) {
                const ssize_t n = ::recv(fd_, buf, sizeof buf, 0);
                if (n <= 0) break;
                if (n >= 14) deliver(buf, static_cast<size_t>(n));
            }
        }
    }
};

} // namespace

std::unique_ptr<Backend> create_backend(const std::string& spec, std::string& error) {
    const auto opts = split_options(spec);
    const std::string kind = opts.empty() ? "none" : opts[0].first;
    if (kind == "none") return std::make_unique<NoneBackend>();
    if (kind == "user") return create_user_backend(opts, error);
    if (kind == "tap") return create_tap_backend(opts, error);
    if (kind == "udp" || kind == "dgram" || kind == "socket") {
        sockaddr_in local{}, remote{};
        bool have_local = false, have_remote = false;
        for (size_t k = 1; k < opts.size(); ++k) {
            const auto& [key, value] = opts[k];
            if (key == "local" || key == "localaddr") {
                if (!parse_endpoint(value, local, false)) { error = "udp backend: bad local address '" + value + "'"; return nullptr; }
                have_local = true;
            } else if (key == "remote" || key == "udp") {
                if (!parse_endpoint(value, remote, true)) { error = "udp backend: bad remote address '" + value + "'"; return nullptr; }
                have_remote = true;
            } else {
                error = "udp backend: unknown option '" + key + "'";
                return nullptr;
            }
        }
        if (!have_local || !have_remote) {
            error = "udp backend needs local=[addr]:port and remote=addr:port";
            return nullptr;
        }
        auto b = std::make_unique<UdpBackend>();
        if (!b->start(local, remote, error)) return nullptr;
        return b;
    }
    error = "unknown network backend '" + kind + "' (use user, tap, udp or none)";
    return nullptr;
}

// ---------------------------------------------------------------------------
// pcap

PcapWriter::~PcapWriter() {
    if (f_) std::fclose(f_);
}

bool PcapWriter::open(const std::string& path, std::string& error) {
    f_ = std::fopen(path.c_str(), "wb");
    if (!f_) {
        error = "cannot create capture file " + path + ": " + std::strerror(errno);
        return false;
    }
    const uint32_t hdr[6] = {0xA1B23C4Du /* nanosecond timestamps */, 0x00040002u, 0, 0, 65535, 1};
    std::fwrite(hdr, sizeof hdr, 1, f_);
    return true;
}

void PcapWriter::write(uint64_t time_ns, const uint8_t* data, size_t len) {
    if (!f_) return;
    const uint32_t rec[4] = {static_cast<uint32_t>(time_ns / 1000000000ull), static_cast<uint32_t>(time_ns % 1000000000ull),
                             static_cast<uint32_t>(len), static_cast<uint32_t>(len)};
    std::fwrite(rec, sizeof rec, 1, f_);
    std::fwrite(data, 1, len, f_);
    std::fflush(f_);   // a capture is a debugging aid: keep it complete even if the simulator is killed
}

void PcapWriter::flush() {
    if (f_) std::fflush(f_);
}

} // namespace rtos_sim::net

// Host TAP adapter backend and host ping.
//
// Windows (Cygwin): TAP-Windows adapter (OpenVPN tap0901 driver), the adapter
// TGO's QEMU launch uses ("-netdev tap,ifname=QemuEthernet"). Pings go
// through IcmpSendEcho, which needs no administrator rights.
// Linux: /dev/net/tun and unprivileged ICMP sockets.
// Kept apart from the socket code because the Win32 and Cygwin socket
// headers do not mix.

#include "net/net_backend.hpp"

#include <cctype>
#include <cstring>
#include <thread>

#if defined(__CYGWIN__) || defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>
#include <iphlpapi.h>
#include <icmpapi.h>
#include <winioctl.h>
#define RTOS_SIM_WIN32_NET 1
#elif defined(__linux__)
#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/if.h>
#include <linux/if_tun.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#endif

namespace rtos_sim::net {

namespace {

std::string lower(std::string s) {
    for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

#if defined(RTOS_SIM_WIN32_NET)

const char* const NET_CLASS = "SYSTEM\\CurrentControlSet\\Control\\Class\\{4D36E972-E325-11CE-BFC1-08002BE10318}";
const char* const NET_CONNECTIONS = "SYSTEM\\CurrentControlSet\\Control\\Network\\{4D36E972-E325-11CE-BFC1-08002BE10318}";
constexpr DWORD TAP_IOCTL_SET_MEDIA_STATUS = CTL_CODE(FILE_DEVICE_UNKNOWN, 6, METHOD_BUFFERED, FILE_ANY_ACCESS);

std::string reg_string(HKEY root, const std::string& path, const char* value) {
    HKEY k;
    if (RegOpenKeyExA(root, path.c_str(), 0, KEY_READ, &k) != ERROR_SUCCESS) return "";
    char buf[512];
    DWORD type = 0, len = sizeof buf - 1;
    std::string out;
    if (RegQueryValueExA(k, value, nullptr, &type, reinterpret_cast<BYTE*>(buf), &len) == ERROR_SUCCESS && type == REG_SZ) {
        buf[len] = 0;
        out = buf;
    }
    RegCloseKey(k);
    return out;
}

struct TapAdapter {
    std::string guid, name;
};

std::vector<TapAdapter> list_tap_adapters() {
    std::vector<TapAdapter> out;
    HKEY cls;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, NET_CLASS, 0, KEY_READ, &cls) != ERROR_SUCCESS) return out;
    char sub[256];
    for (DWORD i = 0;; ++i) {
        DWORD len = sizeof sub;
        if (RegEnumKeyExA(cls, i, sub, &len, nullptr, nullptr, nullptr, nullptr) != ERROR_SUCCESS) break;
        const std::string key = std::string(NET_CLASS) + "\\" + sub;
        const std::string comp = lower(reg_string(HKEY_LOCAL_MACHINE, key, "ComponentId"));
        if (comp.find("tap0901") == std::string::npos && comp.find("tap0801") == std::string::npos &&
            comp.find("tap-windows") == std::string::npos)
            continue;
        TapAdapter a;
        a.guid = reg_string(HKEY_LOCAL_MACHINE, key, "NetCfgInstanceId");
        if (a.guid.empty()) continue;
        a.name = reg_string(HKEY_LOCAL_MACHINE, std::string(NET_CONNECTIONS) + "\\" + a.guid + "\\Connection", "Name");
        out.push_back(a);
    }
    RegCloseKey(cls);
    return out;
}

class TapBackend final : public Backend {
public:
    ~TapBackend() override {
        stop_ = true;
        if (reader_.joinable()) reader_.join();
        if (h_ != INVALID_HANDLE_VALUE) CloseHandle(h_);
        if (write_event_) CloseHandle(write_event_);
    }

    bool start(const std::string& ifname, std::string& error) {
        const auto adapters = list_tap_adapters();
        const TapAdapter* pick = nullptr;
        for (const auto& a : adapters)
            if (ifname.empty() || lower(a.name) == lower(ifname)) {
                pick = &a;
                break;
            }
        if (!pick) {
            error = "tap backend: no TAP-Windows adapter";
            if (!ifname.empty()) error += " named '" + ifname + "'";
            error += adapters.empty() ? " (install the TAP-Windows driver from OpenVPN and name the adapter, e.g. QemuEthernet)"
                                      : " (found:";
            if (!adapters.empty()) {
                for (const auto& a : adapters) error += " '" + a.name + "'";
                error += ")";
            }
            return false;
        }
        name_ = pick->name;
        const std::string path = "\\\\.\\Global\\" + pick->guid + ".tap";
        h_ = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
                         FILE_ATTRIBUTE_SYSTEM | FILE_FLAG_OVERLAPPED, nullptr);
        if (h_ == INVALID_HANDLE_VALUE) {
            error = "tap backend: cannot open adapter '" + name_ + "' (error " + std::to_string(GetLastError()) +
                    "; is it in use by another program?)";
            return false;
        }
        ULONG status = 1;
        DWORD len = 0;
        if (!DeviceIoControl(h_, TAP_IOCTL_SET_MEDIA_STATUS, &status, sizeof status, &status, sizeof status, &len, nullptr)) {
            error = "tap backend: cannot set the media status of '" + name_ + "'";
            return false;
        }
        write_event_ = CreateEventA(nullptr, TRUE, FALSE, nullptr);
        reader_ = std::thread([this] { loop(); });
        return true;
    }

    void send(const uint8_t* data, size_t len) override {
        OVERLAPPED ov{};
        ov.hEvent = write_event_;
        ResetEvent(write_event_);
        DWORD done = 0;
        if (!WriteFile(h_, data, static_cast<DWORD>(len), &done, &ov) && GetLastError() == ERROR_IO_PENDING) {
            if (WaitForSingleObject(write_event_, 100) != WAIT_OBJECT_0) {
                CancelIo(h_);
                return;
            }
            GetOverlappedResult(h_, &ov, &done, FALSE);
        }
    }

    std::string describe() const override { return "tap '" + name_ + "'"; }

private:
    HANDLE h_ = INVALID_HANDLE_VALUE;
    HANDLE write_event_ = nullptr;
    std::string name_;
    std::atomic<bool> stop_{false};
    std::thread reader_;

    void loop() {
        HANDLE ev = CreateEventA(nullptr, TRUE, FALSE, nullptr);
        std::vector<uint8_t> buf(65536);
        while (!stop_) {
            OVERLAPPED ov{};
            ov.hEvent = ev;
            ResetEvent(ev);
            DWORD n = 0;
            if (!ReadFile(h_, buf.data(), static_cast<DWORD>(buf.size()), &n, &ov)) {
                if (GetLastError() != ERROR_IO_PENDING) {
                    Sleep(10);
                    continue;
                }
                while (!stop_ && WaitForSingleObject(ev, 100) == WAIT_TIMEOUT) {}
                if (stop_) {
                    CancelIo(h_);
                    WaitForSingleObject(ev, 100);
                    break;
                }
                if (!GetOverlappedResult(h_, &ov, &n, FALSE)) continue;
            }
            if (n >= 14) deliver(buf.data(), n);
        }
        CloseHandle(ev);
    }
};

#elif defined(__linux__)

class TapBackend final : public Backend {
public:
    ~TapBackend() override {
        stop_ = true;
        if (reader_.joinable()) reader_.join();
        if (fd_ >= 0) ::close(fd_);
    }

    bool start(const std::string& ifname, std::string& error) {
        fd_ = ::open("/dev/net/tun", O_RDWR);
        if (fd_ < 0) {
            error = std::string("tap backend: /dev/net/tun: ") + std::strerror(errno);
            return false;
        }
        ifreq ifr{};
        ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
        std::strncpy(ifr.ifr_name, ifname.empty() ? "tap%d" : ifname.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, TUNSETIFF, &ifr) != 0) {
            error = std::string("tap backend: TUNSETIFF: ") + std::strerror(errno);
            return false;
        }
        name_ = ifr.ifr_name;
        reader_ = std::thread([this] { loop(); });
        return true;
    }

    void send(const uint8_t* data, size_t len) override { (void)!::write(fd_, data, len); }
    std::string describe() const override { return "tap '" + name_ + "'"; }

private:
    int fd_ = -1;
    std::string name_;
    std::atomic<bool> stop_{false};
    std::thread reader_;

    void loop() {
        std::vector<uint8_t> buf(65536);
        while (!stop_) {
            pollfd p{fd_, POLLIN, 0};
            if (::poll(&p, 1, 100) <= 0) continue;
            const ssize_t n = ::read(fd_, buf.data(), buf.size());
            if (n >= 14) deliver(buf.data(), static_cast<size_t>(n));
        }
    }
};

#endif

} // namespace

std::unique_ptr<Backend> create_tap_backend(const std::vector<std::pair<std::string, std::string>>& opts, std::string& error) {
    std::string ifname;
    for (size_t k = 1; k < opts.size(); ++k) {
        if (opts[k].first == "ifname") ifname = opts[k].second;
        else {
            error = "tap backend: unknown option '" + opts[k].first + "'";
            return nullptr;
        }
    }
#if defined(RTOS_SIM_WIN32_NET) || defined(__linux__)
    auto b = std::make_unique<TapBackend>();
    if (!b->start(ifname, error)) return nullptr;
    return b;
#else
    error = "tap backend is not supported on this host";
    return nullptr;
#endif
}

bool host_ping(uint32_t dst, const uint8_t* data, size_t len, int timeout_ms, uint8_t& ttl) {
#if defined(RTOS_SIM_WIN32_NET)
    HANDLE h = IcmpCreateFile();
    if (h == INVALID_HANDLE_VALUE) return false;
    std::vector<uint8_t> reply(sizeof(ICMP_ECHO_REPLY) + len + 64);
    const DWORD n = IcmpSendEcho(h, htonl(dst), const_cast<uint8_t*>(data), static_cast<WORD>(len), nullptr, reply.data(),
                                 static_cast<DWORD>(reply.size()), static_cast<DWORD>(timeout_ms));
    bool ok = false;
    if (n > 0) {
        const auto* r = reinterpret_cast<const ICMP_ECHO_REPLY*>(reply.data());
        ok = r->Status == IP_SUCCESS;
        ttl = r->Options.Ttl;
    }
    IcmpCloseHandle(h);
    return ok;
#elif defined(__linux__)
    // unprivileged ICMP socket (net.ipv4.ping_group_range); the kernel fills in the identifier
    const int fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_ICMP);
    if (fd < 0) return false;
    std::vector<uint8_t> msg(8 + len, 0);
    msg[0] = 8;
    std::memcpy(msg.data() + 8, data, len);
    sockaddr_in sa{};
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(dst);
    bool ok = false;
    if (::sendto(fd, msg.data(), msg.size(), 0, reinterpret_cast<sockaddr*>(&sa), sizeof sa) > 0) {
        pollfd p{fd, POLLIN, 0};
        uint8_t buf[2048];
        if (::poll(&p, 1, timeout_ms) > 0 && ::recv(fd, buf, sizeof buf, 0) >= 8 && buf[0] == 0) {
            ok = true;
            ttl = 64;
        }
    }
    ::close(fd);
    return ok;
#else
    (void)dst; (void)data; (void)len; (void)timeout_ms; (void)ttl;
    return false;
#endif
}

} // namespace rtos_sim::net

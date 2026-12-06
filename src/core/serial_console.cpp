#include "core/serial_console.hpp"

#include <cerrno>
#include <unistd.h>

namespace rtos_sim::core {

SerialConsole::SerialConsole(const std::string& log_path, bool use_stdin) : use_stdin_(use_stdin) {
    if (!log_path.empty()) log_ = std::fopen(log_path.c_str(), "wb");
    if (use_stdin_) {
        reader_ = std::thread([this] {
            uint8_t buf[256];
            for (;;) {
                const ssize_t n = ::read(0, buf, sizeof(buf));
                if (n <= 0) {
                    if (n < 0 && errno == EINTR) continue;
                    break;
                }
                {
                    std::lock_guard<std::mutex> lk(in_mutex_);
                    for (ssize_t k = 0; k < n; ++k) in_queue_.push_back(buf[k] == '\n' ? '\r' : buf[k]);
                    in_ready_ = true;
                }
                if (HostWaiter* w = waiter_.load(std::memory_order_acquire)) w->notify();
            }
        });
        reader_.detach();
    }
}

SerialConsole::~SerialConsole() {
    flush();
    if (log_) std::fclose(log_);
}

bool SerialConsole::emit(uint8_t ch) {
    ++bytes_out_;
    out_buf_.push_back(static_cast<char>(ch));
    if (out_buf_.size() >= 4096) flush();
    if (wait_for_.empty()) return false;
    out_tail_.push_back(static_cast<char>(ch));
    if (out_tail_.size() > wait_for_.size()) out_tail_.erase(0, out_tail_.size() - wait_for_.size());
    if (out_tail_ != wait_for_) return false;
    wait_for_.clear();   // gate opens: deliver queued input from now on
    return true;
}

void SerialConsole::flush() {
    if (out_buf_.empty()) return;
    std::fwrite(out_buf_.data(), 1, out_buf_.size(), stdout);
    std::fflush(stdout);
    if (log_) {
        std::fwrite(out_buf_.data(), 1, out_buf_.size(), log_);
        std::fflush(log_);
    }
    out_buf_.clear();
}

void SerialConsole::inject(const std::string& s) {
    std::lock_guard<std::mutex> lk(in_mutex_);
    for (char ch : s) in_queue_.push_back(static_cast<uint8_t>(ch == '\n' ? '\r' : ch));
    if (!in_queue_.empty()) in_ready_ = true;
}

void SerialConsole::hold_input_until(const std::string& text) {
    wait_for_ = text;
    out_tail_.clear();
}

bool SerialConsole::pop(uint8_t& ch) {
    if (!input_ready()) return false;
    std::lock_guard<std::mutex> lk(in_mutex_);
    if (in_queue_.empty()) {
        in_ready_ = false;
        return false;
    }
    ch = in_queue_.front();
    in_queue_.pop_front();
    if (in_queue_.empty()) in_ready_ = false;
    return true;
}

} // namespace rtos_sim::core

#pragma once
// Host side of a simulated serial port: guest output to stdout (and an optional
// log file), input from host stdin and/or bytes queued by the user, with an
// optional gate that holds input until the guest has printed some text (e.g.
// the shell prompt). Board UART models own one and move bytes in and out of
// their FIFOs; this class knows nothing about registers or interrupts.

#include "core/host_waiter.hpp"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

namespace rtos_sim::core {

class SerialConsole {
public:
    SerialConsole(const std::string& log_path, bool use_stdin);
    ~SerialConsole();
    SerialConsole(const SerialConsole&) = delete;
    SerialConsole& operator=(const SerialConsole&) = delete;

    // Guest output. Returns true when this byte opened the input gate.
    bool emit(uint8_t ch);
    void flush();

    // Host input: queue bytes (host '\n' becomes '\r', as from a terminal)
    void inject(const std::string& s);
    void hold_input_until(const std::string& text);
    // Woken when host input arrives (ends a real-time idle sleep)
    void set_waiter(HostWaiter* w) { waiter_.store(w, std::memory_order_release); }
    bool gate_open() const { return wait_for_.empty(); }
    // A byte is waiting and the gate is open
    bool input_ready() const { return in_ready_.load(std::memory_order_acquire) && wait_for_.empty(); }
    bool pop(uint8_t& ch);
    // Host input can still arrive (stdin is read, or queued input waits for the gate)
    bool input_possible() const { return use_stdin_ || in_ready_.load(std::memory_order_acquire); }

    uint64_t bytes_out() const { return bytes_out_; }
    uint64_t bytes_in() const { return bytes_in_; }
    void count_in(uint64_t n) { bytes_in_ += n; }

private:
    std::FILE* log_ = nullptr;
    uint64_t bytes_out_ = 0, bytes_in_ = 0;
    std::string out_buf_;
    std::string wait_for_;   // input gate (empty = open)
    std::string out_tail_;

    std::mutex in_mutex_;
    std::deque<uint8_t> in_queue_;
    std::atomic<bool> in_ready_{false};
    std::atomic<HostWaiter*> waiter_{nullptr};
    std::thread reader_;
    bool use_stdin_ = false;
};

} // namespace rtos_sim::core

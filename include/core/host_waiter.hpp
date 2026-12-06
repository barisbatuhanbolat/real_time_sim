#pragma once
// Lets the simulation thread sleep until a wall-clock instant while other host
// threads (network backends, console readers) can wake it early.
//
// Real-time pacing needs short, precise sleeps: on Windows (and Cygwin) an
// ordinary sleep or condition-variable wait lasts a whole 15.6 ms scheduler
// tick, so there a high-resolution waitable timer (~0.5 ms) is used instead.

#include <chrono>
#include <condition_variable>
#include <mutex>

namespace rtos_sim::core {

class HostWaiter {
public:
    using Clock = std::chrono::steady_clock;

    HostWaiter();
    ~HostWaiter();
    HostWaiter(const HostWaiter&) = delete;
    HostWaiter& operator=(const HostWaiter&) = delete;

    // Sleep until `deadline` or until notify(); true when woken by notify().
    // A notify() that arrived while nobody was waiting ends the next wait at once.
    bool wait_until(Clock::time_point deadline);

    // Any thread.
    void notify();

private:
    void* timer_ = nullptr;   // Windows: high-resolution waitable timer
    void* event_ = nullptr;   // Windows: auto-reset event
    std::mutex mutex_;
    std::condition_variable cv_;
    bool notified_ = false;
};

} // namespace rtos_sim::core

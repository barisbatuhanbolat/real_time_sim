// Wall-clock sleeps that other host threads can interrupt (see host_waiter.hpp).
// Kept in its own translation unit: the Win32 headers must not leak elsewhere.

#include "core/host_waiter.hpp"

#if defined(__CYGWIN__) || defined(_WIN32)
#define HOST_WAITER_WIN32 1
#include <windows.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

namespace rtos_sim::core {

HostWaiter::HostWaiter() {
#ifdef HOST_WAITER_WIN32
    HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    HANDLE event = timer ? CreateEventW(nullptr, FALSE, FALSE, nullptr) : nullptr;
    if (timer && event) {
        timer_ = timer;
        event_ = event;
    } else if (timer) {
        CloseHandle(timer);   // fall back to the condition variable (coarse but correct)
    }
#endif
}

HostWaiter::~HostWaiter() {
#ifdef HOST_WAITER_WIN32
    if (timer_) CloseHandle(static_cast<HANDLE>(timer_));
    if (event_) CloseHandle(static_cast<HANDLE>(event_));
#endif
}

bool HostWaiter::wait_until(Clock::time_point deadline) {
#ifdef HOST_WAITER_WIN32
    if (timer_) {
        const auto left = std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - Clock::now()).count();
        LARGE_INTEGER due;
        due.QuadPart = -static_cast<LONGLONG>(left > 0 ? (left + 99) / 100 : 0);   // relative, 100 ns units
        HANDLE handles[2] = {static_cast<HANDLE>(event_), static_cast<HANDLE>(timer_)};
        if (due.QuadPart == 0) return WaitForSingleObject(handles[0], 0) == WAIT_OBJECT_0;
        if (!SetWaitableTimer(handles[1], &due, 0, nullptr, nullptr, FALSE))
            return WaitForSingleObject(handles[0], static_cast<DWORD>(left / 1000000)) == WAIT_OBJECT_0;
        const DWORD r = WaitForMultipleObjects(2, handles, FALSE, INFINITE);
        if (r == WAIT_OBJECT_0) {
            CancelWaitableTimer(handles[1]);
            return true;
        }
        return false;
    }
#endif
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_until(lock, deadline, [this] { return notified_; });
    const bool woken = notified_;
    notified_ = false;
    return woken;
}

void HostWaiter::notify() {
#ifdef HOST_WAITER_WIN32
    if (event_) {
        SetEvent(static_cast<HANDLE>(event_));
        return;
    }
#endif
    {
        std::lock_guard<std::mutex> lock(mutex_);
        notified_ = true;
    }
    cv_.notify_one();
}

} // namespace rtos_sim::core

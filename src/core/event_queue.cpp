#include "core/event_queue.hpp"
#include <algorithm>
#include <chrono>
#include <thread>

namespace rtos_sim::core {

// ---------------------------------------------------------------------------
// EventQueue
//
// Event::scheduled_cycle is always an absolute cycle. Callbacks are invoked
// without the queue lock held, so a callback may schedule or cancel events.
// ---------------------------------------------------------------------------

void EventQueue::push_locked(Event&& event) {
    heap_.push_back(std::move(event));
    std::push_heap(heap_.begin(), heap_.end());
    stats_.events_scheduled++;
    update_max_depth();
    refresh_next_locked();
}

bool EventQueue::pop_due_locked(uint64_t target_cycle, Event& out) {
    if (heap_.empty() || heap_.front().scheduled_cycle > target_cycle) return false;
    std::pop_heap(heap_.begin(), heap_.end());
    out = std::move(heap_.back());
    heap_.pop_back();
    refresh_next_locked();
    return true;
}

void EventQueue::refresh_next_locked() {
    next_cycle_.store(heap_.empty() ? NO_EVENT : heap_.front().scheduled_cycle,
                      std::memory_order_release);
}

void EventQueue::schedule_event(Event event) {
    std::lock_guard<std::mutex> lock(mutex_);
    push_locked(std::move(event));
}

void EventQueue::schedule_after(uint64_t delay_cycles, Event event) {
    std::lock_guard<std::mutex> lock(mutex_);
    event.scheduled_cycle = current_cycle_.load(std::memory_order_relaxed) + delay_cycles;
    push_locked(std::move(event));
}

void EventQueue::schedule_periodic(uint64_t initial_delay, uint64_t period_cycles, Event event) {
    std::lock_guard<std::mutex> lock(mutex_);
    event.scheduled_cycle = current_cycle_.load(std::memory_order_relaxed) + initial_delay;
    event.periodic = true;
    event.period_cycles = period_cycles;
    push_locked(std::move(event));
}

size_t EventQueue::cancel_events(std::function<bool(const Event&)> predicate) {
    std::lock_guard<std::mutex> lock(mutex_);
    size_t before = heap_.size();
    std::erase_if(heap_, [&](const Event& e) { return predicate(e); });
    size_t count = before - heap_.size();
    if (count) {
        std::make_heap(heap_.begin(), heap_.end());
        refresh_next_locked();
    }
    stats_.events_cancelled += count;
    return count;
}

size_t EventQueue::cancel_core_events(uint32_t core_id) {
    return cancel_events([core_id](const Event& e) { return e.core_id == core_id; });
}

size_t EventQueue::cancel_type_events(EventType type) {
    return cancel_events([type](const Event& e) { return e.type == type; });
}

uint64_t EventQueue::process_events(CPUContext* ctx, uint64_t target_cycle) {
    current_cycle_.store(target_cycle, std::memory_order_relaxed);
    if (!has_due_events(target_cycle)) return 0; // fast path: no lock

    uint64_t processed = 0;
    Event evt;
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!pop_due_locked(target_cycle, evt)) break;
            stats_.events_processed++;
        }

        if (evt.callback) evt.callback(ctx, evt);
        processed++;

        if (evt.periodic && evt.period_cycles > 0) {
            evt.scheduled_cycle += evt.period_cycles;
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.events_scheduled--; // a re-arm is not a new schedule
            push_locked(std::move(evt));
        }
    }
    return processed;
}

void EventQueue::process_all_events(CPUContext* ctx) {
    // Periodic events are fired once and not re-armed, otherwise this never ends
    Event evt;
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!pop_due_locked(NO_EVENT, evt)) break;
            stats_.events_processed++;
        }
        if (evt.callback) evt.callback(ctx, evt);
    }
}

std::optional<uint64_t> EventQueue::peek_next_cycle() const {
    uint64_t next = next_cycle_.load(std::memory_order_acquire);
    if (next == NO_EVENT) return std::nullopt;
    return next;
}

size_t EventQueue::pending_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return heap_.size();
}

void EventQueue::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    heap_.clear();
    refresh_next_locked();
}

void EventQueue::update_max_depth() {
    if (heap_.size() > stats_.max_queue_depth) {
        stats_.max_queue_depth = heap_.size();
    }
}

// ---------------------------------------------------------------------------
// TimerManager
// ---------------------------------------------------------------------------

namespace {
bool is_timer_event(const Event& e, uint32_t timer_id) {
    return (e.type == EventType::TIMER_ONESHOT || e.type == EventType::TIMER_PERIODIC) &&
           e.data.u64[0] == timer_id;
}
} // namespace

uint32_t TimerManager::create_timer(uint64_t delay_cycles, std::function<void()> callback) {
    return create_periodic_timer(delay_cycles, 0, std::move(callback));
}

uint32_t TimerManager::create_periodic_timer(uint64_t initial_delay, uint64_t period_cycles, std::function<void()> callback) {
    uint32_t id;
    {
        std::lock_guard<std::mutex> lock(timers_mutex_);
        id = next_timer_id_++;
        if (id >= timers_.size()) timers_.resize(id + 1);
        Timer& timer = timers_[id];
        timer.id = id;
        timer.expiry_cycle = event_queue_.get_current_cycle() + initial_delay;
        timer.period_cycles = period_cycles;
        timer.periodic = period_cycles > 0;
        timer.callback = std::move(callback);
        timer.armed = true;
    }
    update_timer(id, initial_delay, period_cycles);
    return id;
}

bool TimerManager::cancel_timer(uint32_t timer_id) {
    {
        std::lock_guard<std::mutex> lock(timers_mutex_);
        if (timer_id == 0 || timer_id >= timers_.size()) return false;
        timers_[timer_id].armed = false;
    }
    event_queue_.cancel_events([timer_id](const Event& e) { return is_timer_event(e, timer_id); });
    return true;
}

bool TimerManager::update_timer(uint32_t timer_id, uint64_t new_delay, uint64_t new_period) {
    bool periodic;
    uint64_t period;
    {
        std::lock_guard<std::mutex> lock(timers_mutex_);
        if (timer_id == 0 || timer_id >= timers_.size()) return false;
        Timer& timer = timers_[timer_id];
        if (new_period > 0) {
            timer.period_cycles = new_period;
            timer.periodic = true;
        }
        timer.expiry_cycle = event_queue_.get_current_cycle() + new_delay;
        timer.armed = true;
        periodic = timer.periodic;
        period = timer.period_cycles;
    }

    event_queue_.cancel_events([timer_id](const Event& e) { return is_timer_event(e, timer_id); });

    Event event;
    event.type = periodic ? EventType::TIMER_PERIODIC : EventType::TIMER_ONESHOT;
    event.data.u64[0] = timer_id;
    event.callback = [this, timer_id](CPUContext*, const Event&) {
        std::function<void()> cb;
        {
            std::lock_guard<std::mutex> lock(timers_mutex_);
            if (timer_id >= timers_.size() || !timers_[timer_id].armed) return;
            Timer& t = timers_[timer_id];
            cb = t.callback;
            if (t.periodic) t.expiry_cycle += t.period_cycles;
            else t.armed = false;
        }
        if (cb) cb(); // outside the lock so the callback may (re)arm timers
    };

    if (periodic) {
        event_queue_.schedule_periodic(new_delay, period, std::move(event));
    } else {
        event_queue_.schedule_after(new_delay, std::move(event));
    }
    return true;
}

std::optional<TimerManager::Timer> TimerManager::get_timer(uint32_t timer_id) const {
    std::lock_guard<std::mutex> lock(timers_mutex_);
    if (timer_id != 0 && timer_id < timers_.size()) {
        return timers_[timer_id];
    }
    return std::nullopt;
}

void TimerManager::advance_time(uint64_t cycles) {
    // Time advances through EventQueue::process_events
}

// HostRealTimeClock implementation
HostRealTimeClock::HostRealTimeClock(uint64_t frequency_hz)
    : frequency_hz_(frequency_hz), start_time_(std::chrono::steady_clock::now()), start_cycle_(0) {}

uint64_t HostRealTimeClock::get_time_ns() const {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = now - start_time_;
    return std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count();
}

uint64_t HostRealTimeClock::get_cycles() const {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = now - start_time_;
    uint64_t ns = std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count();
    return start_cycle_ + ns_to_cycles(ns);
}

void HostRealTimeClock::set_frequency(uint64_t hz) {
    frequency_hz_ = hz;
}


void HostRealTimeClock::sleep_until_cycle(uint64_t target_cycle) {
    uint64_t current = get_cycles();
    if (target_cycle <= current) return;

    uint64_t cycles_to_wait = target_cycle - current;
    uint64_t ns_to_wait = cycles_to_ns(cycles_to_wait);

    std::this_thread::sleep_for(std::chrono::nanoseconds(ns_to_wait));
}

} // namespace rtos_sim::core
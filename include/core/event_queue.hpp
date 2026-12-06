#pragma once

#include "cpu_state.hpp"
#include <cstdint>
#include <queue>
#include <vector>
#include <functional>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <optional>
#include <atomic>
#include <limits>

namespace rtos_sim::core {

// Event types for discrete event simulation
enum class EventType : uint16_t {
    // Timer events
    TIMER_ONESHOT    = 0x0001,
    TIMER_PERIODIC   = 0x0002,
    TIMER_DEADLINE   = 0x0003,

    // Interrupt events
    IRQ_ASSERT       = 0x0100,
    IRQ_DEASSERT     = 0x0101,
    FIQ_ASSERT       = 0x0102,
    FIQ_DEASSERT     = 0x0103,
    MSI_WRITE        = 0x0110, // Message Signaled Interrupt

    // Device events
    DEVICE_READY     = 0x0200,
    DEVICE_COMPLETE  = 0x0201,
    DEVICE_ERROR     = 0x0202,
    DMA_COMPLETE     = 0x0210,
    DMA_ERROR        = 0x0211,

    // CPU events
    CPU_WAKEUP       = 0x0300,
    CPU_SLEEP        = 0x0301,
    CPU_RESET        = 0x0302,
    CPU_HALT         = 0x0303,
    CONTEXT_SWITCH   = 0x0310,

    // Memory events
    PAGE_FAULT       = 0x0400,
    TLB_MISS         = 0x0401,
    CACHE_MISS       = 0x0402,
    MEMORY_ERROR     = 0x0410,

    // RTOS events
    TASK_CREATE      = 0x1000,
    TASK_DELETE      = 0x1001,
    TASK_READY       = 0x1002,
    TASK_BLOCK       = 0x1003,
    TASK_YIELD       = 0x1004,
    SEM_POST         = 0x1010,
    SEM_WAIT         = 0x1011,
    MUTEX_LOCK       = 0x1020,
    MUTEX_UNLOCK     = 0x1021,
    MSG_SEND         = 0x1030,
    MSG_RECV         = 0x1031,
    QUEUE_POST       = 0x1040,

    // Debug/trace events
    BREAKPOINT_HIT   = 0x8000,
    WATCHPOINT_HIT   = 0x8001,
    TRACE_POINT      = 0x8010,
    PROFILE_SAMPLE   = 0x8020,

    // Custom/user events
    USER_EVENT_BASE  = 0xF000,
};

// Event priority (higher = more urgent)
enum class EventPriority : uint8_t {
    LOW        = 0,
    NORMAL     = 50,
    HIGH       = 100,
    CRITICAL   = 200,
    IMMEDIATE  = 255,
};

// Event structure
struct Event {
    EventType type = EventType::USER_EVENT_BASE;
    EventPriority priority = EventPriority::NORMAL;
    uint64_t scheduled_cycle = 0;      // Cycle when event should fire
    uint64_t deadline_cycle = 0;       // Latest cycle (for deadline timers)
    uint32_t core_id = 0;              // Target core (0 = broadcast)
    uint32_t source_id = 0;            // Event source (device, CPU, etc.)

    // Event data (type-dependent)
    union {
        uint64_t u64[4];
        int64_t i64[4];
        uint32_t u32[8];
        int32_t i32[8];
        void* ptr[4];
        struct {
            uint32_t irq_num;
            uint32_t cpu_target;
        } irq;
        struct {
            uint32_t timer_id;
            uint64_t period_cycles;
        } timer;
        struct {
            uint32_t task_id;
            uint32_t old_priority;
            uint32_t new_priority;
        } task;
        struct {
            uint64_t address;
            uint32_t size;
        } mem;
    } data{};

    // Callback for event handling
    std::function<void(CPUContext*, const Event&)> callback;

    // For periodic timers
    bool periodic = false;
    uint64_t period_cycles = 0;

    // Ordering for priority queue
    bool operator<(const Event& other) const {
        if (scheduled_cycle != other.scheduled_cycle)
            return scheduled_cycle > other.scheduled_cycle; // Min-heap by cycle
        return static_cast<uint8_t>(priority) < static_cast<uint8_t>(other.priority);
    }

    bool operator>(const Event& other) const {
        return other < *this;
    }
};

// Event queue for discrete event simulation
class EventQueue {
public:
    EventQueue() = default;
    ~EventQueue() = default;

    // Schedule an event at a specific cycle
    void schedule_event(Event event);

    // Schedule an event after a delay (in cycles)
    void schedule_after(uint64_t delay_cycles, Event event);

    // Schedule a periodic event
    void schedule_periodic(uint64_t initial_delay, uint64_t period_cycles, Event event);

    // Cancel events matching a predicate
    size_t cancel_events(std::function<bool(const Event&)> predicate);

    // Cancel all events for a specific core
    size_t cancel_core_events(uint32_t core_id);

    // Cancel all events of a specific type
    size_t cancel_type_events(EventType type);

    // Process events up to a target cycle
    uint64_t process_events(CPUContext* ctx, uint64_t target_cycle);

    // Process all pending events
    void process_all_events(CPUContext* ctx);

    // Get next event cycle (without processing)
    std::optional<uint64_t> peek_next_cycle() const;

    // Get number of pending events
    size_t pending_count() const;

    // Clear all events
    void clear();

    // Statistics
    struct Stats {
        uint64_t events_scheduled = 0;
        uint64_t events_processed = 0;
        uint64_t events_cancelled = 0;
        uint64_t max_queue_depth = 0;
    };
    const Stats& get_stats() const { return stats_; }

    // Lock-free check used by the run loop: true if an event is due at or before `cycle`
    bool has_due_events(uint64_t cycle) const {
        return cycle >= next_cycle_.load(std::memory_order_acquire);
    }

    uint64_t get_current_cycle() const { return current_cycle_.load(std::memory_order_relaxed); }

private:
    static constexpr uint64_t NO_EVENT = std::numeric_limits<uint64_t>::max();

    // Binary heap ordered by Event::operator< (earliest cycle on top); a plain
    // vector so cancellation can erase entries and re-heapify.
    std::vector<Event> heap_;
    mutable std::mutex mutex_;
    Stats stats_;
    std::atomic<uint64_t> current_cycle_{0};
    std::atomic<uint64_t> next_cycle_{NO_EVENT};

    void push_locked(Event&& event);
    bool pop_due_locked(uint64_t target_cycle, Event& out);
    void refresh_next_locked();
    void update_max_depth();
};

// Timer manager for high-resolution timers
class TimerManager {
public:
    struct Timer {
        uint32_t id = 0;
        uint64_t expiry_cycle = 0;
        uint64_t period_cycles = 0;
        bool periodic = false;
        std::function<void()> callback;
        bool armed = true;
    };

    TimerManager(EventQueue& event_queue) : event_queue_(event_queue) {}

    // Create a one-shot timer
    uint32_t create_timer(uint64_t delay_cycles, std::function<void()> callback);

    // Create a periodic timer
    uint32_t create_periodic_timer(uint64_t initial_delay, uint64_t period_cycles, std::function<void()> callback);

    // Cancel a timer
    bool cancel_timer(uint32_t timer_id);

    // Update timer (change delay/period)
    bool update_timer(uint32_t timer_id, uint64_t new_delay, uint64_t new_period = 0);

    // Get timer info
    std::optional<Timer> get_timer(uint32_t timer_id) const;

    // Advance time (call from event queue processor)
    void advance_time(uint64_t cycles);

private:
    EventQueue& event_queue_;
    std::vector<Timer> timers_;
    uint32_t next_timer_id_ = 1;
    mutable std::mutex timers_mutex_;
};

// Real-time clock interface
class RealTimeClock {
public:
    virtual ~RealTimeClock() = default;

    // Get current time in nanoseconds since epoch
    virtual uint64_t get_time_ns() const = 0;

    // Get current time in cycles (at simulator frequency)
    virtual uint64_t get_cycles() const = 0;

    // Set simulator frequency (cycles per second)
    virtual void set_frequency(uint64_t hz) = 0;
    virtual uint64_t get_frequency() const = 0;

    // Sleep until target cycle (for real-time co-simulation)
    virtual void sleep_until_cycle(uint64_t target_cycle) = 0;

    // Convert cycles to nanoseconds
    // (split into whole seconds + remainder so long runs don't overflow 64 bits)
    uint64_t cycles_to_ns(uint64_t cycles) const {
        uint64_t f = get_frequency();
        if (f == 0) return 0;
        return (cycles / f) * 1000000000ULL + ((cycles % f) * 1000000000ULL) / f;
    }

    // Convert nanoseconds to cycles
    uint64_t ns_to_cycles(uint64_t ns) const {
        uint64_t f = get_frequency();
        return (ns / 1000000000ULL) * f + ((ns % 1000000000ULL) * f) / 1000000000ULL;
    }
};

// Host-based real-time clock
class HostRealTimeClock : public RealTimeClock {
public:
    explicit HostRealTimeClock(uint64_t frequency_hz = 1000000000ULL);

    uint64_t get_time_ns() const override;
    uint64_t get_cycles() const override;
    void set_frequency(uint64_t hz) override;
    uint64_t get_frequency() const override { return frequency_hz_; }
    void sleep_until_cycle(uint64_t target_cycle) override;

private:
    uint64_t frequency_hz_;
    std::chrono::steady_clock::time_point start_time_;
    uint64_t start_cycle_ = 0;
};

} // namespace rtos_sim::core
#pragma once

#include "core/cpu_state.hpp"
#include "core/event_queue.hpp"
#include "core/memory.hpp"
#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>
#include <functional>
#include <memory>
#include <atomic>
#include <chrono>
#include <mutex>

namespace rtos_sim::rtos {

// RTOS configuration
struct KernelConfig {
    uint32_t max_tasks = 256;
    uint32_t max_semaphores = 128;
    uint32_t max_mutexes = 128;
    uint32_t max_queues = 64;
    uint32_t max_timers = 64;
    uint32_t max_isrs = 256;
    uint32_t max_message_pools = 32;
    uint32_t max_memory_pools = 32;
    uint32_t tick_rate_hz = 1000;          // System tick frequency
    uint32_t idle_task_stack_size = 4096;  // Idle task stack
    uint32_t interrupt_stack_size = 8192;  // Interrupt stack per core
    bool enable_smp = true;                // Symmetric multiprocessing
    bool enable_preemption = true;         // Preemptive scheduling
    bool enable_time_slice = true;         // Round-robin time slicing
    uint32_t time_slice_ticks = 10;        // Time slice in ticks
    bool enable_priority_inheritance = true; // Priority inheritance for mutexes
    bool enable_stack_checking = true;     // Stack overflow detection
    bool enable_profiling = false;         // Task profiling
    uint32_t num_cores = 1;                // Cores managed by the scheduler
    uint64_t cpu_freq_hz = 1000000000ULL;  // Core clock, used for tick <-> cycle conversion
    bool manage_guest_context = false;     // Write task SP into the guest CPU on context switch.
                                           // Leave off when the guest image runs its own RTOS.

    uint64_t cycles_per_tick() const {
        uint64_t c = tick_rate_hz ? cpu_freq_hz / tick_rate_hz : 0;
        return c ? c : 1;
    }
};

// Task states
enum class TaskState : uint8_t {
    DORMANT    = 0, // Created but not started
    READY      = 1, // Ready to run
    RUNNING    = 2, // Currently executing
    BLOCKED    = 3, // Waiting for resource/event
    SUSPENDED  = 4, // Explicitly suspended
    DELAYED    = 5, // Sleeping/delayed
    ZOMBIE     = 6, // Terminated, waiting for cleanup
};

// Task priority (0 = highest, 255 = lowest)
using TaskPriority = uint8_t;
constexpr TaskPriority PRIORITY_HIGHEST = 0;
constexpr TaskPriority PRIORITY_LOWEST = 255;
constexpr TaskPriority PRIORITY_IDLE = 255;
constexpr TaskPriority PRIORITY_DEFAULT = 128;

// Task entry function
using TaskEntry = void (*)(void* arg);

// Task handle
using TaskId = uint32_t;
constexpr TaskId INVALID_TASK_ID = 0xFFFFFFFF;

// Task control block
struct TaskControlBlock {
    TaskId id = INVALID_TASK_ID;
    std::string name;
    TaskState state = TaskState::DORMANT;
    TaskPriority base_priority = PRIORITY_DEFAULT;
    TaskPriority current_priority = PRIORITY_DEFAULT;

    // Stack
    void* stack_base = nullptr;
    size_t stack_size = 0;
    void* stack_pointer = nullptr; // Current SP
    uint64_t stack_guard = 0;      // Stack canary

    // Entry point
    TaskEntry entry = nullptr;
    void* arg = nullptr;

    // Scheduling
    uint64_t wake_time = 0;        // Cycle when task becomes ready
    uint32_t time_slice_remaining = 0;
    uint64_t cpu_time_cycles = 0;  // Total CPU time consumed
    uint64_t last_switch_cycle = 0;

    // Synchronization
    struct {
        TaskId waiting_for = INVALID_TASK_ID; // Task/resource we're waiting for
        uint32_t wait_reason = 0;             // Semaphore, mutex, queue, etc.
        uint64_t timeout_cycles = 0;          // Timeout for wait
    } sync;

    // Linked lists for scheduler queues
    TaskId next_ready = INVALID_TASK_ID;
    TaskId prev_ready = INVALID_TASK_ID;
    TaskId next_blocked = INVALID_TASK_ID;
    TaskId prev_blocked = INVALID_TASK_ID;

    // Debug/profiling
    uint64_t context_switches = 0;
    uint64_t preemptions = 0;
    uint64_t migrations = 0; // Cross-core migrations
    uint32_t core_affinity = 0xFFFFFFFF; // Bitmask of allowed cores
    uint32_t current_core = 0;

    // FPU/SIMD context (lazy save/restore)
    bool fpu_used = false;
    std::vector<uint8_t> fpu_context;
    bool fpu_dirty = false;

    // TLS (Thread Local Storage)
    void* tls_base = nullptr;
    size_t tls_size = 0;
};

// Semaphore
using SemId = uint32_t;
constexpr SemId INVALID_SEM_ID = 0xFFFFFFFF;

struct Semaphore {
    SemId id = INVALID_SEM_ID;
    std::string name;
    int32_t count = 0;
    int32_t max_count = 1;
    std::vector<TaskId> wait_queue;
    bool is_binary = false;
};

// Mutex
using MutexId = uint32_t;
constexpr MutexId INVALID_MUTEX_ID = 0xFFFFFFFF;

enum class MutexType : uint8_t {
    NORMAL = 0,
    RECURSIVE = 1,
    PRIORITY_INHERIT = 2,
    PRIORITY_CEILING = 3,
};

struct Mutex {
    MutexId id = INVALID_MUTEX_ID;
    std::string name;
    MutexType type = MutexType::NORMAL;
    TaskId owner = INVALID_TASK_ID;
    uint32_t recursion_count = 0;
    TaskPriority priority_ceiling = PRIORITY_LOWEST;
    TaskPriority original_owner_priority = PRIORITY_LOWEST;
    std::vector<TaskId> wait_queue;
    bool robust = false; // Owner died handling
};

// Message queue
using QueueId = uint32_t;
constexpr QueueId INVALID_QUEUE_ID = 0xFFFFFFFF;

struct Message {
    std::vector<uint8_t> payload;
    size_t size = 0;
    uint32_t priority = 0; // For priority queues
    uint64_t timestamp = 0;
};

struct MessageQueue {
    QueueId id = INVALID_QUEUE_ID;
    std::string name;
    size_t max_messages = 0;
    size_t max_message_size = 0;
    std::vector<Message> messages;
    size_t head = 0;
    size_t tail = 0;
    size_t count = 0;
    std::vector<TaskId> send_wait_queue;
    std::vector<TaskId> recv_wait_queue;
    bool priority_based = false;
};

// Timer
using TimerId = uint32_t;
constexpr TimerId INVALID_TIMER_ID = 0xFFFFFFFF;

using TimerCallback = void (*)(void* arg);

enum class TimerType : uint8_t {
    ONESHOT = 0,
    PERIODIC = 1,
};

struct Timer {
    TimerId id = INVALID_TIMER_ID;
    std::string name;
    TimerType type = TimerType::ONESHOT;
    uint64_t start_cycles = 0;
    uint64_t period_cycles = 0;
    uint64_t expiry_cycles = 0;
    uint64_t delay_cycles = 0;     // Initial delay applied when the timer is (re)started
    TimerCallback callback = nullptr;
    void* arg = nullptr;
    bool armed = false;
    bool auto_reload = false;
};

// Interrupt service routine
using ISRHandler = void (*)(void* arg);
using ISRId = uint32_t;

struct ISR {
    ISRId id = 0;
    uint32_t vector = 0;
    ISRHandler handler = nullptr;
    void* arg = nullptr;
    std::string name;
    uint32_t core_affinity = 0;
    bool edge_triggered = true;
    bool enabled = true;
    uint64_t invocation_count = 0;
    uint64_t total_latency_cycles = 0;
};

// Memory pool
using MemPoolId = uint32_t;
constexpr MemPoolId INVALID_MEMPOOL_ID = 0xFFFFFFFF;

struct MemoryPool {
    MemPoolId id = INVALID_MEMPOOL_ID;
    std::string name;
    std::unique_ptr<uint8_t[]> storage;
    void* base = nullptr;
    size_t block_size = 0;
    size_t num_blocks = 0;
    std::vector<bool> block_used;
    std::vector<TaskId> wait_queue;
    uint64_t allocations = 0;
    uint64_t deallocations = 0;
    uint64_t peak_usage = 0;
};

// Event flags
using EventFlagId = uint32_t;
constexpr EventFlagId INVALID_EVENT_FLAG_ID = 0xFFFFFFFF;

struct EventFlagGroup {
    EventFlagId id = INVALID_EVENT_FLAG_ID;
    std::string name;
    uint32_t flags = 0;
    std::vector<TaskId> wait_queue;
    uint32_t wait_mask = 0;
    bool wait_all = false; // true = wait for all bits, false = wait for any
};

// Kernel statistics
struct KernelStats {
    uint64_t task_switches = 0;
    uint64_t preemptions = 0;
    uint64_t interrupts_handled = 0;
    uint64_t syscalls = 0;
    uint64_t idle_cycles = 0;
    uint64_t total_cycles = 0;
    double cpu_utilization = 0.0;
    uint32_t current_tasks = 0;
    uint32_t peak_tasks = 0;
    uint64_t heap_used = 0;
    uint64_t heap_peak = 0;
};

// Main kernel class
class Kernel {
public:
    explicit Kernel(const KernelConfig& config);
    ~Kernel();

    // Initialization
    bool initialize(core::CPUContext* ctx, core::MemoryInterface* memory, core::EventQueue* events);
    void shutdown();

    // Task management
    TaskId create_task(const char* name, TaskEntry entry, void* arg,
                       TaskPriority priority, size_t stack_size, uint32_t core_affinity = 0xFFFFFFFF);
    bool delete_task(TaskId id);
    bool start_task(TaskId id);
    bool suspend_task(TaskId id);
    bool resume_task(TaskId id);
    TaskId get_current_task() const;
    TaskId get_idle_task(uint32_t core_id) const;
    const TaskControlBlock* get_task(TaskId id) const;
    std::vector<TaskControlBlock*> get_all_tasks() const;
    bool set_task_priority(TaskId id, TaskPriority priority);
    bool set_task_affinity(TaskId id, uint32_t core_mask);

    // Scheduler
    void start_scheduler();
    void stop_scheduler();
    void yield();
    void schedule(); // Called from timer tick or explicit yield
    // Pick the next task for a core and switch to it if it differs; returns the running task
    TaskId reschedule(uint32_t core_id);

    // Time management
    void delay(uint64_t ticks);
    void delay_until(uint64_t target_tick);
    uint64_t get_tick_count() const;
    uint64_t get_cycle_count() const;
    uint32_t get_tick_rate_hz() const { return config_.tick_rate_hz; }

    // Semaphores
    SemId create_semaphore(const char* name, int32_t initial_count, int32_t max_count, bool binary = false);
    bool delete_semaphore(SemId id);
    bool sem_wait(SemId id, uint64_t timeout_ticks = UINT64_MAX);
    bool sem_timed_wait(SemId id, uint64_t deadline_cycles);
    bool sem_post(SemId id);
    int32_t sem_get_count(SemId id) const;

    // Mutexes
    MutexId create_mutex(const char* name, MutexType type = MutexType::PRIORITY_INHERIT, TaskPriority ceiling = PRIORITY_LOWEST);
    bool delete_mutex(MutexId id);
    bool mutex_lock(MutexId id, uint64_t timeout_ticks = UINT64_MAX);
    bool mutex_timed_lock(MutexId id, uint64_t deadline_cycles);
    bool mutex_unlock(MutexId id);
    TaskId mutex_get_owner(MutexId id) const;

    // Message queues
    QueueId create_queue(const char* name, size_t max_messages, size_t max_message_size, bool priority = false);
    bool delete_queue(QueueId id);
    bool queue_send(QueueId id, const void* data, size_t size, uint32_t priority, uint64_t timeout_ticks = UINT64_MAX);
    bool queue_send_isr(QueueId id, const void* data, size_t size, uint32_t priority);
    bool queue_receive(QueueId id, void* buffer, size_t buffer_size, size_t* received_size, uint64_t timeout_ticks = UINT64_MAX);
    bool queue_receive_isr(QueueId id, void* buffer, size_t buffer_size, size_t* received_size);
    size_t queue_get_count(QueueId id) const;
    size_t queue_get_free_space(QueueId id) const;

    // Timers
    TimerId create_timer(const char* name, TimerType type, uint64_t delay_ticks, uint64_t period_ticks, TimerCallback cb, void* arg);
    bool delete_timer(TimerId id);
    bool start_timer(TimerId id);
    bool stop_timer(TimerId id);
    bool reset_timer(TimerId id, uint64_t new_delay, uint64_t new_period = 0);

    // Interrupts
    ISRId connect_isr(uint32_t vector, ISRHandler handler, void* arg, const char* name, uint32_t core_affinity = 0);
    bool disconnect_isr(ISRId id);
    bool enable_isr(ISRId id);
    bool disable_isr(ISRId id);
    void handle_interrupt(uint32_t vector, uint32_t core_id);

    // Memory pools
    MemPoolId create_memory_pool(const char* name, size_t block_size, size_t num_blocks);
    bool delete_memory_pool(MemPoolId id);
    void* mempool_alloc(MemPoolId id, uint64_t timeout_ticks = UINT64_MAX);
    bool mempool_free(MemPoolId id, void* block);
    size_t mempool_get_free_count(MemPoolId id) const;

    // Event flags
    EventFlagId create_event_flags(const char* name, uint32_t initial_flags = 0);
    bool delete_event_flags(EventFlagId id);
    uint32_t event_flags_wait(EventFlagId id, uint32_t mask, bool wait_all, uint64_t timeout_ticks = UINT64_MAX);
    uint32_t event_flags_set(EventFlagId id, uint32_t flags);
    uint32_t event_flags_clear(EventFlagId id, uint32_t flags);
    uint32_t event_flags_get(EventFlagId id) const;

    // SMP support
    uint32_t get_core_count() const;
    bool start_core(uint32_t core_id, core::CPUContext* ctx);
    void stop_core(uint32_t core_id);
    void send_ipi(uint32_t target_core, uint32_t ipi_type, void* data = nullptr);

    // Statistics and debug
    const KernelStats& get_stats() const;
    void reset_stats();
    void dump_task_list() const;
    void dump_ready_queues() const;
    void check_stack_overflows() const;

    // Configuration access
    const KernelConfig& get_config() const { return config_; }

    // Hook callbacks (called from simulator)
    void on_tick(uint32_t core_id);
    void on_context_switch(uint32_t core_id, TaskId from, TaskId to);
    void on_task_create(TaskId id);
    void on_task_delete(TaskId id);

private:
    KernelConfig config_;
    core::CPUContext* cpu_ctx_ = nullptr;
    core::MemoryInterface* memory_ = nullptr;
    core::EventQueue* event_queue_ = nullptr;

    // Kernel objects
    std::vector<std::unique_ptr<TaskControlBlock>> tasks_;
    std::vector<std::unique_ptr<Semaphore>> semaphores_;
    std::vector<std::unique_ptr<Mutex>> mutexes_;
    std::vector<std::unique_ptr<MessageQueue>> queues_;
    std::vector<std::unique_ptr<Timer>> timers_;
    std::vector<std::unique_ptr<ISR>> isrs_;
    std::vector<std::unique_ptr<MemoryPool>> mempools_;
    std::vector<std::unique_ptr<EventFlagGroup>> event_flags_;

    // Scheduler data per core
    struct CoreScheduler {
        TaskId current_task = INVALID_TASK_ID;
        TaskId idle_task = INVALID_TASK_ID;
        std::vector<TaskId> ready_queues[256]; // Per-priority ready queues
        TaskId highest_ready_priority = 255;
        uint64_t scheduler_cycles = 0;
        bool scheduler_running = false;
    };
    std::vector<CoreScheduler> core_schedulers_;

    // Object ids are indices into the tables above; slot 0 is a null placeholder so
    // that id 0 is never handed out.
    void reset_tables();
    uint32_t current_core() const;
    TaskControlBlock* task_ptr(TaskId id) const {
        return id < tasks_.size() ? tasks_[id].get() : nullptr;
    }
    TaskControlBlock* block_current(uint32_t reason, uint32_t wait_for, uint64_t abs_timeout);
    void remove_from_wait_queues(TaskControlBlock* task);
    uint64_t ticks_to_abs_deadline(uint64_t timeout_ticks) const;

    // Statistics
    mutable KernelStats stats_;
    mutable std::mutex stats_mutex_;

    // Scheduler implementation
    TaskId pick_next_task(uint32_t core_id);
    void enqueue_ready(TaskControlBlock* task, uint32_t core_id);
    void dequeue_ready(TaskControlBlock* task);
    void enqueue_blocked(TaskControlBlock* task, uint32_t wait_reason, TaskId wait_for, uint64_t timeout);
    void unblock_task(TaskControlBlock* task, bool timeout = false);
    void update_priority_inheritance(Mutex* mutex);
    void handle_timeouts(uint32_t core_id, uint64_t current_cycle);

    // Context switch
    void context_switch(uint32_t core_id, TaskId from, TaskId to);
    void save_context(TaskControlBlock* task, core::CPUContext* ctx);
    void restore_context(TaskControlBlock* task, core::CPUContext* ctx);
    void setup_initial_context(TaskControlBlock* task);

    // Idle task
    static void idle_task_entry(void* arg);
    TaskId create_idle_task(uint32_t core_id);

    // Timer management
    void process_timers(uint64_t current_cycle);
    void insert_timer(Timer* timer);
    void remove_timer(Timer* timer);
};

// Kernel singleton access
Kernel& get_kernel();
void set_kernel_instance(std::unique_ptr<Kernel> kernel);

} // namespace rtos_sim::rtos
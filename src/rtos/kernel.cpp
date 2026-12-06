#include "rtos/kernel.hpp"
#include "core/cpu_state.hpp"
#include "core/memory.hpp"
#include "core/event_queue.hpp"
#include <algorithm>
#include <cstring>
#include <iostream>

namespace rtos_sim::rtos {

namespace {
constexpr uint64_t STACK_GUARD_MAGIC = 0xDEADBEEF;

// Wait reasons stored in TaskControlBlock::sync.wait_reason
enum WaitReason : uint32_t {
    WAIT_NONE = 0,
    WAIT_SEM = 1,
    WAIT_MUTEX = 2,
    WAIT_QUEUE_SEND = 3,
    WAIT_QUEUE_RECV = 4,
    WAIT_MEMPOOL = 5,
    WAIT_EVENT_FLAGS = 6,
};

template <typename T>
T* lookup(const std::vector<std::unique_ptr<T>>& table, uint32_t id) {
    return id < table.size() ? table[id].get() : nullptr;
}

template <typename T>
uint32_t add_object(std::vector<std::unique_ptr<T>>& table, std::unique_ptr<T> obj) {
    uint32_t id = static_cast<uint32_t>(table.size());
    obj->id = id;
    table.push_back(std::move(obj));
    return id;
}

void erase_id(std::vector<TaskId>& q, TaskId id) {
    q.erase(std::remove(q.begin(), q.end(), id), q.end());
}
} // namespace

Kernel::Kernel(const KernelConfig& config) : config_(config) {
    if (config_.num_cores == 0) config_.num_cores = 1;
    if (config_.tick_rate_hz == 0) config_.tick_rate_hz = 1000;
    reset_tables();
}

Kernel::~Kernel() {
    shutdown();
}

void Kernel::reset_tables() {
    tasks_.clear();
    semaphores_.clear();
    mutexes_.clear();
    queues_.clear();
    timers_.clear();
    isrs_.clear();
    mempools_.clear();
    event_flags_.clear();

    tasks_.reserve(config_.max_tasks + 1);
    semaphores_.reserve(config_.max_semaphores + 1);
    mutexes_.reserve(config_.max_mutexes + 1);
    queues_.reserve(config_.max_queues + 1);
    timers_.reserve(config_.max_timers + 1);
    isrs_.reserve(config_.max_isrs + 1);
    mempools_.reserve(config_.max_memory_pools + 1);
    event_flags_.reserve(config_.max_message_pools + 1);

    // Slot 0 is reserved so a valid id is never 0
    tasks_.emplace_back();
    semaphores_.emplace_back();
    mutexes_.emplace_back();
    queues_.emplace_back();
    timers_.emplace_back();
    isrs_.emplace_back();
    mempools_.emplace_back();
    event_flags_.emplace_back();

    core_schedulers_.clear();
    core_schedulers_.resize(config_.num_cores);
}

bool Kernel::initialize(core::CPUContext* ctx, core::MemoryInterface* memory, core::EventQueue* events) {
    cpu_ctx_ = ctx;
    memory_ = memory;
    event_queue_ = events;

    for (uint32_t i = 0; i < core_schedulers_.size(); ++i) {
        TaskId idle = create_idle_task(i);
        if (idle == INVALID_TASK_ID) return false;
        core_schedulers_[i].idle_task = idle;
        core_schedulers_[i].current_task = idle;
    }
    return true;
}

void Kernel::shutdown() {
    for (auto& task : tasks_) {
        if (task) task->state = TaskState::ZOMBIE;
    }
    reset_tables();
    stats_.current_tasks = 0;
}

uint32_t Kernel::current_core() const {
    uint32_t id = cpu_ctx_ ? cpu_ctx_->get_core_id() : 0;
    return id < core_schedulers_.size() ? id : 0;
}

uint64_t Kernel::ticks_to_abs_deadline(uint64_t timeout_ticks) const {
    if (timeout_ticks == UINT64_MAX) return 0; // 0 = wait forever
    uint64_t cpt = config_.cycles_per_tick();
    uint64_t rel = timeout_ticks > UINT64_MAX / cpt ? UINT64_MAX - get_cycle_count() : timeout_ticks * cpt;
    uint64_t deadline = get_cycle_count() + rel;
    return deadline ? deadline : 1;
}

// ---------------------------------------------------------------------------
// Tasks
// ---------------------------------------------------------------------------

TaskId Kernel::create_task(const char* name, TaskEntry entry, void* arg,
                           TaskPriority priority, size_t stack_size, uint32_t core_affinity) {
    if (tasks_.size() > config_.max_tasks) return INVALID_TASK_ID;

    auto task = std::make_unique<TaskControlBlock>();
    task->name = name ? name : "unnamed";
    task->state = TaskState::DORMANT;
    task->base_priority = priority;
    task->current_priority = priority;
    task->entry = entry;
    task->arg = arg;
    task->stack_size = stack_size;
    task->core_affinity = core_affinity;
    task->time_slice_remaining = config_.time_slice_ticks;
    if (config_.enable_stack_checking) task->stack_guard = STACK_GUARD_MAGIC;

    // First core allowed by the affinity mask
    for (uint32_t c = 0; c < core_schedulers_.size() && c < 32; ++c) {
        if (core_affinity & (1u << c)) { task->current_core = c; break; }
    }

    TaskId id = add_object(tasks_, std::move(task));
    on_task_create(id);
    return id;
}

bool Kernel::delete_task(TaskId id) {
    TaskControlBlock* task = task_ptr(id);
    if (!task || task->state == TaskState::ZOMBIE) return false;

    dequeue_ready(task);
    remove_from_wait_queues(task);
    for (auto& sched : core_schedulers_) {
        if (sched.current_task == id) sched.current_task = INVALID_TASK_ID;
    }
    task->state = TaskState::ZOMBIE;
    on_task_delete(id);
    return true;
}

bool Kernel::start_task(TaskId id) {
    TaskControlBlock* task = task_ptr(id);
    if (!task || task->state != TaskState::DORMANT) return false;

    setup_initial_context(task);
    task->state = TaskState::READY;
    enqueue_ready(task, task->current_core);
    return true;
}

bool Kernel::suspend_task(TaskId id) {
    TaskControlBlock* task = task_ptr(id);
    if (!task) return false;
    if (task->state == TaskState::RUNNING) return false; // would need a context switch

    if (task->state == TaskState::READY) dequeue_ready(task);
    remove_from_wait_queues(task);
    task->state = TaskState::SUSPENDED;
    return true;
}

bool Kernel::resume_task(TaskId id) {
    TaskControlBlock* task = task_ptr(id);
    if (!task || task->state != TaskState::SUSPENDED) return false;

    task->state = TaskState::READY;
    enqueue_ready(task, task->current_core);
    return true;
}

TaskId Kernel::get_current_task() const {
    if (core_schedulers_.empty()) return INVALID_TASK_ID;
    return core_schedulers_[current_core()].current_task;
}

TaskId Kernel::get_idle_task(uint32_t core_id) const {
    return core_id < core_schedulers_.size() ? core_schedulers_[core_id].idle_task : INVALID_TASK_ID;
}

const TaskControlBlock* Kernel::get_task(TaskId id) const {
    return task_ptr(id);
}

std::vector<TaskControlBlock*> Kernel::get_all_tasks() const {
    std::vector<TaskControlBlock*> result;
    for (const auto& task : tasks_) {
        if (task) result.push_back(task.get());
    }
    return result;
}

bool Kernel::set_task_priority(TaskId id, TaskPriority priority) {
    TaskControlBlock* task = task_ptr(id);
    if (!task) return false;

    bool queued = task->state == TaskState::READY || task->state == TaskState::RUNNING;
    if (queued) dequeue_ready(task);
    task->base_priority = priority;
    task->current_priority = priority;
    if (queued) enqueue_ready(task, task->current_core);
    return true;
}

bool Kernel::set_task_affinity(TaskId id, uint32_t core_mask) {
    TaskControlBlock* task = task_ptr(id);
    if (!task) return false;
    task->core_affinity = core_mask;
    return true;
}

// ---------------------------------------------------------------------------
// Scheduler
// ---------------------------------------------------------------------------

void Kernel::start_scheduler() {
    for (auto& scheduler : core_schedulers_) scheduler.scheduler_running = true;
}

void Kernel::stop_scheduler() {
    for (auto& scheduler : core_schedulers_) scheduler.scheduler_running = false;
}

void Kernel::yield() {
    uint32_t core_id = current_core();
    TaskControlBlock* task = task_ptr(core_schedulers_[core_id].current_task);
    if (task && (task->state == TaskState::READY || task->state == TaskState::RUNNING)) {
        // Move to the back of its priority level so peers get a turn
        dequeue_ready(task);
        enqueue_ready(task, core_id);
    }
    schedule();
}

void Kernel::schedule() {
    reschedule(current_core());
}

TaskId Kernel::reschedule(uint32_t core_id) {
    if (core_id >= core_schedulers_.size()) return INVALID_TASK_ID;
    TaskId current = core_schedulers_[core_id].current_task;
    TaskId next = pick_next_task(core_id);
    if (next != INVALID_TASK_ID && next != current) {
        context_switch(core_id, current, next);
        stats_.task_switches++;
    }
    return core_schedulers_[core_id].current_task;
}

// ---------------------------------------------------------------------------
// Time
// ---------------------------------------------------------------------------

void Kernel::delay(uint64_t ticks) {
    delay_until(get_tick_count() + ticks);
}

void Kernel::delay_until(uint64_t target_tick) {
    TaskControlBlock* task = task_ptr(get_current_task());
    if (!task || task->id == get_idle_task(current_core())) return;

    task->state = TaskState::DELAYED;
    task->wake_time = target_tick * config_.cycles_per_tick(); // stored in cycles
    dequeue_ready(task);
    schedule();
}

uint64_t Kernel::get_tick_count() const {
    return get_cycle_count() / config_.cycles_per_tick();
}

uint64_t Kernel::get_cycle_count() const {
    return cpu_ctx_ ? cpu_ctx_->get_cycle_count() : 0;
}

// ---------------------------------------------------------------------------
// Blocking helpers
// ---------------------------------------------------------------------------

TaskControlBlock* Kernel::block_current(uint32_t reason, uint32_t wait_for, uint64_t abs_timeout) {
    TaskControlBlock* task = task_ptr(get_current_task());
    if (!task || task->id == get_idle_task(current_core())) return nullptr; // idle never blocks
    dequeue_ready(task);
    enqueue_blocked(task, reason, wait_for, abs_timeout);
    return task;
}

void Kernel::remove_from_wait_queues(TaskControlBlock* task) {
    uint32_t obj = task->sync.waiting_for;
    switch (task->sync.wait_reason) {
    case WAIT_SEM:
        if (auto* s = lookup(semaphores_, obj)) erase_id(s->wait_queue, task->id);
        break;
    case WAIT_MUTEX:
        if (auto* m = lookup(mutexes_, obj)) erase_id(m->wait_queue, task->id);
        break;
    case WAIT_QUEUE_SEND:
        if (auto* q = lookup(queues_, obj)) erase_id(q->send_wait_queue, task->id);
        break;
    case WAIT_QUEUE_RECV:
        if (auto* q = lookup(queues_, obj)) erase_id(q->recv_wait_queue, task->id);
        break;
    case WAIT_MEMPOOL:
        if (auto* p = lookup(mempools_, obj)) erase_id(p->wait_queue, task->id);
        break;
    case WAIT_EVENT_FLAGS:
        if (auto* g = lookup(event_flags_, obj)) erase_id(g->wait_queue, task->id);
        break;
    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// Semaphores
// ---------------------------------------------------------------------------

SemId Kernel::create_semaphore(const char* name, int32_t initial_count, int32_t max_count, bool binary) {
    if (semaphores_.size() > config_.max_semaphores) return INVALID_SEM_ID;
    auto sem = std::make_unique<Semaphore>();
    sem->name = name ? name : "unnamed";
    sem->max_count = binary ? 1 : std::max(max_count, 1);
    sem->count = std::clamp(initial_count, 0, sem->max_count);
    sem->is_binary = binary;
    return add_object(semaphores_, std::move(sem));
}

bool Kernel::delete_semaphore(SemId id) {
    Semaphore* sem = lookup(semaphores_, id);
    if (!sem) return false;
    for (TaskId t : std::vector<TaskId>(sem->wait_queue)) {
        if (auto* task = task_ptr(t)) unblock_task(task, true);
    }
    semaphores_[id].reset();
    return true;
}

bool Kernel::sem_wait(SemId id, uint64_t timeout_ticks) {
    Semaphore* sem = lookup(semaphores_, id);
    if (!sem) return false;

    if (sem->count > 0) {
        sem->count--;
        return true;
    }
    if (timeout_ticks == 0) return false; // poll

    if (TaskControlBlock* task = block_current(WAIT_SEM, id, ticks_to_abs_deadline(timeout_ticks))) {
        sem->wait_queue.push_back(task->id);
        schedule();
    }
    return false; // Caller resumes when sem_post hands the count over
}

bool Kernel::sem_timed_wait(SemId id, uint64_t deadline_cycles) {
    Semaphore* sem = lookup(semaphores_, id);
    if (!sem) return false;
    if (sem->count > 0) {
        sem->count--;
        return true;
    }
    if (deadline_cycles <= get_cycle_count()) return false;

    if (TaskControlBlock* task = block_current(WAIT_SEM, id, deadline_cycles)) {
        sem->wait_queue.push_back(task->id);
        schedule();
    }
    return false;
}

bool Kernel::sem_post(SemId id) {
    Semaphore* sem = lookup(semaphores_, id);
    if (!sem) return false;

    if (!sem->wait_queue.empty()) {
        // Hand the count directly to the first waiter
        TaskId task_id = sem->wait_queue.front();
        sem->wait_queue.erase(sem->wait_queue.begin());
        if (auto* task = task_ptr(task_id)) unblock_task(task);
    } else if (sem->count < sem->max_count) {
        sem->count++;
    } else {
        return false; // overflow
    }
    return true;
}

int32_t Kernel::sem_get_count(SemId id) const {
    const Semaphore* sem = lookup(semaphores_, id);
    return sem ? sem->count : -1;
}

// ---------------------------------------------------------------------------
// Mutexes
// ---------------------------------------------------------------------------

MutexId Kernel::create_mutex(const char* name, MutexType type, TaskPriority ceiling) {
    if (mutexes_.size() > config_.max_mutexes) return INVALID_MUTEX_ID;
    auto mutex = std::make_unique<Mutex>();
    mutex->name = name ? name : "unnamed";
    mutex->type = type;
    mutex->priority_ceiling = ceiling;
    return add_object(mutexes_, std::move(mutex));
}

bool Kernel::delete_mutex(MutexId id) {
    Mutex* mutex = lookup(mutexes_, id);
    if (!mutex) return false;
    for (TaskId t : std::vector<TaskId>(mutex->wait_queue)) {
        if (auto* task = task_ptr(t)) unblock_task(task, true);
    }
    mutexes_[id].reset();
    return true;
}

bool Kernel::mutex_lock(MutexId id, uint64_t timeout_ticks) {
    Mutex* mutex = lookup(mutexes_, id);
    if (!mutex) return false;

    TaskId current = get_current_task();
    TaskControlBlock* cur = task_ptr(current);
    if (!cur) return false; // no task context to own the mutex

    if (mutex->owner == INVALID_TASK_ID) {
        mutex->owner = current;
        mutex->recursion_count = 1;
        mutex->original_owner_priority = cur->current_priority;
        if (mutex->type == MutexType::PRIORITY_CEILING && mutex->priority_ceiling < cur->current_priority) {
            cur->current_priority = mutex->priority_ceiling;
        }
        return true;
    }

    if (mutex->owner == current) {
        if (mutex->type == MutexType::RECURSIVE) {
            mutex->recursion_count++;
            return true;
        }
        return false; // self-deadlock
    }

    if (timeout_ticks == 0) return false;

    if (TaskControlBlock* task = block_current(WAIT_MUTEX, id, ticks_to_abs_deadline(timeout_ticks))) {
        mutex->wait_queue.push_back(task->id);
        if (config_.enable_priority_inheritance && mutex->type == MutexType::PRIORITY_INHERIT) {
            update_priority_inheritance(mutex);
        }
        schedule();
    }
    return false; // ownership is transferred by mutex_unlock
}

bool Kernel::mutex_timed_lock(MutexId id, uint64_t deadline_cycles) {
    uint64_t now = get_cycle_count();
    if (deadline_cycles <= now) return mutex_lock(id, 0);
    uint64_t ticks = (deadline_cycles - now + config_.cycles_per_tick() - 1) / config_.cycles_per_tick();
    return mutex_lock(id, ticks);
}

bool Kernel::mutex_unlock(MutexId id) {
    Mutex* mutex = lookup(mutexes_, id);
    if (!mutex) return false;

    TaskId current = get_current_task();
    if (mutex->owner != current) return false;

    if (mutex->type == MutexType::RECURSIVE && --mutex->recursion_count > 0) return true;

    // Drop any inherited/ceiling priority
    if (TaskControlBlock* owner = task_ptr(current)) {
        if (owner->current_priority != owner->base_priority) {
            bool queued = owner->state == TaskState::READY || owner->state == TaskState::RUNNING;
            if (queued) dequeue_ready(owner);
            owner->current_priority = owner->base_priority;
            if (queued) enqueue_ready(owner, owner->current_core);
        }
    }

    mutex->owner = INVALID_TASK_ID;
    mutex->recursion_count = 0;

    // Hand ownership to the highest-priority waiter
    if (!mutex->wait_queue.empty()) {
        auto best = std::min_element(mutex->wait_queue.begin(), mutex->wait_queue.end(),
            [this](TaskId a, TaskId b) {
                auto* ta = task_ptr(a);
                auto* tb = task_ptr(b);
                return (ta ? ta->current_priority : PRIORITY_LOWEST) < (tb ? tb->current_priority : PRIORITY_LOWEST);
            });
        TaskId next = *best;
        mutex->wait_queue.erase(best);
        if (TaskControlBlock* task = task_ptr(next)) {
            mutex->owner = next;
            mutex->recursion_count = 1;
            mutex->original_owner_priority = task->current_priority;
            unblock_task(task);
        }
    }
    return true;
}

TaskId Kernel::mutex_get_owner(MutexId id) const {
    const Mutex* mutex = lookup(mutexes_, id);
    return mutex ? mutex->owner : INVALID_TASK_ID;
}

// ---------------------------------------------------------------------------
// Message queues
// ---------------------------------------------------------------------------

QueueId Kernel::create_queue(const char* name, size_t max_messages, size_t max_message_size, bool priority) {
    if (max_messages == 0 || queues_.size() > config_.max_queues) return INVALID_QUEUE_ID;
    auto queue = std::make_unique<MessageQueue>();
    queue->name = name ? name : "unnamed";
    queue->max_messages = max_messages;
    queue->max_message_size = max_message_size;
    queue->messages.resize(max_messages);
    for (auto& m : queue->messages) m.payload.reserve(max_message_size);
    queue->priority_based = priority;
    return add_object(queues_, std::move(queue));
}

bool Kernel::delete_queue(QueueId id) {
    MessageQueue* queue = lookup(queues_, id);
    if (!queue) return false;
    for (TaskId t : std::vector<TaskId>(queue->send_wait_queue)) {
        if (auto* task = task_ptr(t)) unblock_task(task, true);
    }
    for (TaskId t : std::vector<TaskId>(queue->recv_wait_queue)) {
        if (auto* task = task_ptr(t)) unblock_task(task, true);
    }
    queues_[id].reset();
    return true;
}

bool Kernel::queue_send(QueueId id, const void* data, size_t size, uint32_t priority, uint64_t timeout_ticks) {
    MessageQueue* queue = lookup(queues_, id);
    if (!queue || size > queue->max_message_size) return false;

    if (queue->count >= queue->max_messages) {
        if (timeout_ticks != 0) {
            if (TaskControlBlock* task = block_current(WAIT_QUEUE_SEND, id, ticks_to_abs_deadline(timeout_ticks))) {
                queue->send_wait_queue.push_back(task->id);
                schedule();
            }
        }
        return false; // full: the caller retries once woken
    }
    return queue_send_isr(id, data, size, priority);
}

bool Kernel::queue_send_isr(QueueId id, const void* data, size_t size, uint32_t priority) {
    MessageQueue* queue = lookup(queues_, id);
    if (!queue || size > queue->max_message_size) return false;
    if (queue->count >= queue->max_messages) return false;

    Message& msg = queue->messages[queue->tail];
    const auto* bytes = static_cast<const uint8_t*>(data);
    if (bytes) msg.payload.assign(bytes, bytes + size);
    else msg.payload.assign(size, 0);
    msg.size = size;
    msg.priority = priority;
    msg.timestamp = get_tick_count();

    queue->tail = (queue->tail + 1) % queue->max_messages;
    queue->count++;

    if (!queue->recv_wait_queue.empty()) {
        TaskId waiter = queue->recv_wait_queue.front();
        queue->recv_wait_queue.erase(queue->recv_wait_queue.begin());
        if (auto* task = task_ptr(waiter)) unblock_task(task);
    }
    return true;
}

bool Kernel::queue_receive(QueueId id, void* buffer, size_t buffer_size, size_t* received_size, uint64_t timeout_ticks) {
    MessageQueue* queue = lookup(queues_, id);
    if (!queue) return false;

    if (queue->count == 0) {
        if (timeout_ticks != 0) {
            if (TaskControlBlock* task = block_current(WAIT_QUEUE_RECV, id, ticks_to_abs_deadline(timeout_ticks))) {
                queue->recv_wait_queue.push_back(task->id);
                schedule();
            }
        }
        return false;
    }
    return queue_receive_isr(id, buffer, buffer_size, received_size);
}

bool Kernel::queue_receive_isr(QueueId id, void* buffer, size_t buffer_size, size_t* received_size) {
    MessageQueue* queue = lookup(queues_, id);
    if (!queue || queue->count == 0) return false;

    Message& msg = queue->messages[queue->head];
    size_t copy_size = std::min(msg.size, buffer_size);
    if (buffer && copy_size) std::memcpy(buffer, msg.payload.data(), copy_size);
    if (received_size) *received_size = copy_size;

    queue->head = (queue->head + 1) % queue->max_messages;
    queue->count--;

    if (!queue->send_wait_queue.empty()) {
        TaskId waiter = queue->send_wait_queue.front();
        queue->send_wait_queue.erase(queue->send_wait_queue.begin());
        if (auto* task = task_ptr(waiter)) unblock_task(task);
    }
    return true;
}

size_t Kernel::queue_get_count(QueueId id) const {
    const MessageQueue* queue = lookup(queues_, id);
    return queue ? queue->count : 0;
}

size_t Kernel::queue_get_free_space(QueueId id) const {
    const MessageQueue* queue = lookup(queues_, id);
    return queue ? queue->max_messages - queue->count : 0;
}

// ---------------------------------------------------------------------------
// Software timers
// ---------------------------------------------------------------------------

TimerId Kernel::create_timer(const char* name, TimerType type, uint64_t delay_ticks, uint64_t period_ticks, TimerCallback cb, void* arg) {
    if (timers_.size() > config_.max_timers) return INVALID_TIMER_ID;
    uint64_t cpt = config_.cycles_per_tick();
    auto timer = std::make_unique<Timer>();
    timer->name = name ? name : "unnamed";
    timer->type = type;
    timer->delay_cycles = delay_ticks * cpt;
    timer->period_cycles = period_ticks * cpt;
    timer->callback = cb;
    timer->arg = arg;
    timer->auto_reload = (type == TimerType::PERIODIC) && timer->period_cycles > 0;
    return add_object(timers_, std::move(timer));
}

bool Kernel::delete_timer(TimerId id) {
    if (!lookup(timers_, id)) return false;
    remove_timer(timers_[id].get());
    timers_[id].reset();
    return true;
}

bool Kernel::start_timer(TimerId id) {
    Timer* timer = lookup(timers_, id);
    if (!timer) return false;
    timer->start_cycles = get_cycle_count();
    timer->expiry_cycles = timer->start_cycles + timer->delay_cycles;
    timer->armed = true;
    insert_timer(timer);
    return true;
}

bool Kernel::stop_timer(TimerId id) {
    Timer* timer = lookup(timers_, id);
    if (!timer) return false;
    timer->armed = false;
    remove_timer(timer);
    return true;
}

bool Kernel::reset_timer(TimerId id, uint64_t new_delay, uint64_t new_period) {
    Timer* timer = lookup(timers_, id);
    if (!timer) return false;

    uint64_t cpt = config_.cycles_per_tick();
    timer->armed = false;
    remove_timer(timer);

    timer->delay_cycles = new_delay * cpt;
    if (new_period > 0) {
        timer->period_cycles = new_period * cpt;
        timer->type = TimerType::PERIODIC;
        timer->auto_reload = true;
    }
    return start_timer(id);
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

ISRId Kernel::connect_isr(uint32_t vector, ISRHandler handler, void* arg, const char* name, uint32_t core_affinity) {
    if (isrs_.size() > config_.max_isrs) return 0;
    auto isr = std::make_unique<ISR>();
    isr->vector = vector;
    isr->handler = handler;
    isr->arg = arg;
    isr->name = name ? name : "unnamed";
    isr->core_affinity = core_affinity;
    return add_object(isrs_, std::move(isr));
}

bool Kernel::disconnect_isr(ISRId id) {
    if (!lookup(isrs_, id)) return false;
    isrs_[id].reset();
    return true;
}

bool Kernel::enable_isr(ISRId id) {
    ISR* isr = lookup(isrs_, id);
    if (!isr) return false;
    isr->enabled = true;
    return true;
}

bool Kernel::disable_isr(ISRId id) {
    ISR* isr = lookup(isrs_, id);
    if (!isr) return false;
    isr->enabled = false;
    return true;
}

void Kernel::handle_interrupt(uint32_t vector, uint32_t core_id) {
    for (auto& isr : isrs_) {
        if (isr && isr->vector == vector && isr->enabled && isr->handler) {
            isr->invocation_count++;
            uint64_t start = get_cycle_count();
            isr->handler(isr->arg);
            isr->total_latency_cycles += get_cycle_count() - start;
            stats_.interrupts_handled++;
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// Memory pools
// ---------------------------------------------------------------------------

MemPoolId Kernel::create_memory_pool(const char* name, size_t block_size, size_t num_blocks) {
    if (block_size == 0 || num_blocks == 0 || mempools_.size() > config_.max_memory_pools) {
        return INVALID_MEMPOOL_ID;
    }
    auto pool = std::make_unique<MemoryPool>();
    pool->name = name ? name : "unnamed";
    pool->block_size = block_size;
    pool->num_blocks = num_blocks;
    pool->block_used.assign(num_blocks, false);
    pool->storage = std::make_unique<uint8_t[]>(block_size * num_blocks);
    pool->base = pool->storage.get();
    stats_.heap_used += block_size * num_blocks;
    stats_.heap_peak = std::max(stats_.heap_peak, stats_.heap_used);
    return add_object(mempools_, std::move(pool));
}

bool Kernel::delete_memory_pool(MemPoolId id) {
    MemoryPool* pool = lookup(mempools_, id);
    if (!pool) return false;
    for (TaskId t : std::vector<TaskId>(pool->wait_queue)) {
        if (auto* task = task_ptr(t)) unblock_task(task, true);
    }
    stats_.heap_used -= std::min<uint64_t>(stats_.heap_used, pool->block_size * pool->num_blocks);
    mempools_[id].reset();
    return true;
}

void* Kernel::mempool_alloc(MemPoolId id, uint64_t timeout_ticks) {
    MemoryPool* pool = lookup(mempools_, id);
    if (!pool) return nullptr;

    for (size_t i = 0; i < pool->num_blocks; ++i) {
        if (!pool->block_used[i]) {
            pool->block_used[i] = true;
            pool->allocations++;
            uint64_t in_use = pool->allocations - pool->deallocations;
            if (in_use > pool->peak_usage) pool->peak_usage = in_use;
            return static_cast<uint8_t*>(pool->base) + i * pool->block_size;
        }
    }

    if (timeout_ticks != 0) {
        if (TaskControlBlock* task = block_current(WAIT_MEMPOOL, id, ticks_to_abs_deadline(timeout_ticks))) {
            pool->wait_queue.push_back(task->id);
            schedule();
        }
    }
    return nullptr;
}

bool Kernel::mempool_free(MemPoolId id, void* block) {
    MemoryPool* pool = lookup(mempools_, id);
    if (!pool || !block) return false;

    auto* p = static_cast<uint8_t*>(block);
    auto* base = static_cast<uint8_t*>(pool->base);
    if (p < base || p >= base + pool->block_size * pool->num_blocks) return false;
    size_t offset = static_cast<size_t>(p - base);
    if (offset % pool->block_size != 0) return false;
    size_t index = offset / pool->block_size;
    if (!pool->block_used[index]) return false; // double free

    pool->block_used[index] = false;
    pool->deallocations++;

    if (!pool->wait_queue.empty()) {
        TaskId waiter = pool->wait_queue.front();
        pool->wait_queue.erase(pool->wait_queue.begin());
        if (auto* task = task_ptr(waiter)) unblock_task(task);
    }
    return true;
}

size_t Kernel::mempool_get_free_count(MemPoolId id) const {
    const MemoryPool* pool = lookup(mempools_, id);
    if (!pool) return 0;
    return static_cast<size_t>(std::count(pool->block_used.begin(), pool->block_used.end(), false));
}

// ---------------------------------------------------------------------------
// Event flags
// ---------------------------------------------------------------------------

EventFlagId Kernel::create_event_flags(const char* name, uint32_t initial_flags) {
    if (event_flags_.size() > config_.max_message_pools) return INVALID_EVENT_FLAG_ID;
    auto flags = std::make_unique<EventFlagGroup>();
    flags->name = name ? name : "unnamed";
    flags->flags = initial_flags;
    return add_object(event_flags_, std::move(flags));
}

bool Kernel::delete_event_flags(EventFlagId id) {
    EventFlagGroup* group = lookup(event_flags_, id);
    if (!group) return false;
    for (TaskId t : std::vector<TaskId>(group->wait_queue)) {
        if (auto* task = task_ptr(t)) unblock_task(task, true);
    }
    event_flags_[id].reset();
    return true;
}

uint32_t Kernel::event_flags_wait(EventFlagId id, uint32_t mask, bool wait_all, uint64_t timeout_ticks) {
    EventFlagGroup* group = lookup(event_flags_, id);
    if (!group) return 0;

    uint32_t matched = group->flags & mask;
    if ((wait_all && matched == mask) || (!wait_all && matched != 0)) return matched;
    if (timeout_ticks == 0) return 0;

    if (TaskControlBlock* task = block_current(WAIT_EVENT_FLAGS, id, ticks_to_abs_deadline(timeout_ticks))) {
        group->wait_queue.push_back(task->id);
        group->wait_mask = mask;
        group->wait_all = wait_all;
        schedule();
    }
    return 0;
}

uint32_t Kernel::event_flags_set(EventFlagId id, uint32_t flags) {
    EventFlagGroup* group = lookup(event_flags_, id);
    if (!group) return 0;

    group->flags |= flags;
    uint32_t matched = group->flags & group->wait_mask;
    bool satisfied = (group->wait_all && matched == group->wait_mask) || (!group->wait_all && matched != 0);
    if (satisfied && !group->wait_queue.empty()) {
        std::vector<TaskId> waiters;
        waiters.swap(group->wait_queue);
        for (TaskId task_id : waiters) {
            if (auto* task = task_ptr(task_id)) unblock_task(task);
        }
    }
    return group->flags;
}

uint32_t Kernel::event_flags_clear(EventFlagId id, uint32_t flags) {
    EventFlagGroup* group = lookup(event_flags_, id);
    if (!group) return 0;
    group->flags &= ~flags;
    return group->flags;
}

uint32_t Kernel::event_flags_get(EventFlagId id) const {
    const EventFlagGroup* group = lookup(event_flags_, id);
    return group ? group->flags : 0;
}

// ---------------------------------------------------------------------------
// SMP
// ---------------------------------------------------------------------------

uint32_t Kernel::get_core_count() const {
    return static_cast<uint32_t>(core_schedulers_.size());
}

bool Kernel::start_core(uint32_t core_id, core::CPUContext* ctx) {
    if (core_id >= core_schedulers_.size()) return false;
    core_schedulers_[core_id].scheduler_running = true;
    return true;
}

void Kernel::stop_core(uint32_t core_id) {
    if (core_id < core_schedulers_.size()) {
        core_schedulers_[core_id].scheduler_running = false;
    }
}

void Kernel::send_ipi(uint32_t target_core, uint32_t ipi_type, void* data) {
    // Reschedule IPI: let the target core pick up newly-ready work
    if (target_core < core_schedulers_.size()) reschedule(target_core);
}

// ---------------------------------------------------------------------------
// Stats and debug
// ---------------------------------------------------------------------------

const KernelStats& Kernel::get_stats() const {
    if (stats_.total_cycles) {
        stats_.cpu_utilization = 1.0 - static_cast<double>(stats_.idle_cycles) / stats_.total_cycles;
    }
    return stats_;
}

void Kernel::reset_stats() {
    uint32_t tasks = stats_.current_tasks;
    stats_ = KernelStats{};
    stats_.current_tasks = tasks;
    stats_.peak_tasks = tasks;
}

void Kernel::dump_task_list() const {
    std::cout << "Task List:\n";
    for (const auto& task : tasks_) {
        if (task) {
            std::cout << "  ID=" << task->id << " Name=" << task->name
                      << " State=" << static_cast<int>(task->state)
                      << " Pri=" << static_cast<int>(task->current_priority) << "\n";
        }
    }
}

void Kernel::dump_ready_queues() const {
    for (size_t i = 0; i < core_schedulers_.size(); ++i) {
        const auto& sched = core_schedulers_[i];
        std::cout << "Core " << i << ":";
        for (size_t pri = 0; pri < 256; ++pri) {
            if (sched.ready_queues[pri].empty()) continue;
            std::cout << " [" << pri << ":";
            for (TaskId t : sched.ready_queues[pri]) std::cout << " " << t;
            std::cout << "]";
        }
        std::cout << "\n";
    }
}

void Kernel::check_stack_overflows() const {
    if (!config_.enable_stack_checking) return;
    for (const auto& task : tasks_) {
        if (task && task->state != TaskState::ZOMBIE && task->stack_guard != STACK_GUARD_MAGIC) {
            std::cerr << "Stack overflow detected in task " << task->name << "\n";
        }
    }
}

// ---------------------------------------------------------------------------
// Hooks
// ---------------------------------------------------------------------------

void Kernel::on_tick(uint32_t core_id) {
    if (core_id >= core_schedulers_.size()) core_id = 0;
    uint64_t cpt = config_.cycles_per_tick();
    stats_.total_cycles += cpt;

    CoreScheduler& sched = core_schedulers_[core_id];
    if (sched.current_task == sched.idle_task) stats_.idle_cycles += cpt;

    uint64_t now = get_cycle_count();
    process_timers(now);
    handle_timeouts(core_id, now);

    bool need_resched = false;
    if (config_.enable_time_slice) {
        if (TaskControlBlock* task = task_ptr(sched.current_task)) {
            if (task->id != sched.idle_task && task->time_slice_remaining > 0 &&
                --task->time_slice_remaining == 0) {
                task->time_slice_remaining = config_.time_slice_ticks;
                auto& q = sched.ready_queues[task->current_priority];
                if (q.size() > 1 && q.front() == task->id) {
                    std::rotate(q.begin(), q.begin() + 1, q.end()); // round-robin among peers
                    need_resched = true;
                }
            }
        }
    }

    // Preempt when timeouts/timers readied something more urgent
    if (config_.enable_preemption || need_resched) reschedule(core_id);
}

void Kernel::on_context_switch(uint32_t core_id, TaskId from, TaskId to) {
    if (TaskControlBlock* prev = task_ptr(from)) {
        prev->context_switches++;
        if (prev->state == TaskState::RUNNING) prev->state = TaskState::READY;
        prev->cpu_time_cycles += get_cycle_count() - prev->last_switch_cycle;
        save_context(prev, cpu_ctx_);
    }
    if (TaskControlBlock* next = task_ptr(to)) {
        next->context_switches++;
        next->state = TaskState::RUNNING;
        next->last_switch_cycle = get_cycle_count();
        if (next->current_core != core_id) {
            next->migrations++;
            next->current_core = core_id;
        }
        restore_context(next, cpu_ctx_);
    }
    if (core_id < core_schedulers_.size()) core_schedulers_[core_id].current_task = to;
}

void Kernel::on_task_create(TaskId id) {
    stats_.current_tasks++;
    if (stats_.current_tasks > stats_.peak_tasks) stats_.peak_tasks = stats_.current_tasks;
}

void Kernel::on_task_delete(TaskId id) {
    if (stats_.current_tasks > 0) stats_.current_tasks--;
}

// ---------------------------------------------------------------------------
// Scheduler internals
// ---------------------------------------------------------------------------

TaskId Kernel::pick_next_task(uint32_t core_id) {
    CoreScheduler& sched = core_schedulers_[core_id];
    for (uint32_t pri = 0; pri < 256; ++pri) {
        if (!sched.ready_queues[pri].empty()) {
            sched.highest_ready_priority = pri;
            return sched.ready_queues[pri].front();
        }
    }
    sched.highest_ready_priority = 255;
    return sched.idle_task;
}

void Kernel::enqueue_ready(TaskControlBlock* task, uint32_t core_id) {
    if (core_id >= core_schedulers_.size()) core_id = 0;
    CoreScheduler& sched = core_schedulers_[core_id];
    uint8_t pri = task->current_priority;

    sched.ready_queues[pri].push_back(task->id);
    task->current_core = core_id;
    task->next_ready = INVALID_TASK_ID;
    task->prev_ready = INVALID_TASK_ID;
    if (pri < sched.highest_ready_priority) sched.highest_ready_priority = pri;
}

void Kernel::dequeue_ready(TaskControlBlock* task) {
    if (task->current_core < core_schedulers_.size()) {
        auto& q = core_schedulers_[task->current_core].ready_queues[task->current_priority];
        auto it = std::find(q.begin(), q.end(), task->id);
        if (it != q.end()) { q.erase(it); return; }
    }
    // Fallback: priority or core changed since it was queued
    for (auto& sched : core_schedulers_) {
        for (auto& queue : sched.ready_queues) {
            auto it = std::find(queue.begin(), queue.end(), task->id);
            if (it != queue.end()) { queue.erase(it); return; }
        }
    }
}

void Kernel::enqueue_blocked(TaskControlBlock* task, uint32_t wait_reason, TaskId wait_for, uint64_t timeout) {
    task->state = TaskState::BLOCKED;
    task->sync.wait_reason = wait_reason;
    task->sync.waiting_for = wait_for;
    task->sync.timeout_cycles = timeout; // absolute cycle, 0 = forever
}

void Kernel::unblock_task(TaskControlBlock* task, bool timeout) {
    if (timeout) remove_from_wait_queues(task);
    task->state = TaskState::READY;
    task->sync.waiting_for = INVALID_TASK_ID;
    task->sync.wait_reason = WAIT_NONE;
    task->sync.timeout_cycles = 0;
    enqueue_ready(task, task->current_core);
}

void Kernel::update_priority_inheritance(Mutex* mutex) {
    TaskControlBlock* owner = task_ptr(mutex->owner);
    if (!owner) return;

    TaskPriority highest = PRIORITY_LOWEST;
    for (TaskId waiter_id : mutex->wait_queue) {
        if (auto* w = task_ptr(waiter_id)) highest = std::min(highest, w->current_priority);
    }

    if (highest < owner->current_priority) {
        bool queued = owner->state == TaskState::READY || owner->state == TaskState::RUNNING;
        if (queued) dequeue_ready(owner);
        owner->current_priority = highest;
        if (queued) enqueue_ready(owner, owner->current_core);
    }
}

void Kernel::handle_timeouts(uint32_t core_id, uint64_t current_cycle) {
    for (auto& task_ptr_ : tasks_) {
        TaskControlBlock* task = task_ptr_.get();
        if (!task) continue;
        if (task->state == TaskState::DELAYED && current_cycle >= task->wake_time) {
            unblock_task(task, false);
        } else if (task->state == TaskState::BLOCKED && task->sync.timeout_cycles != 0 &&
                   current_cycle >= task->sync.timeout_cycles) {
            unblock_task(task, true);
        }
    }
}

void Kernel::context_switch(uint32_t core_id, TaskId from, TaskId to) {
    on_context_switch(core_id, from, to);
}

void Kernel::save_context(TaskControlBlock* task, core::CPUContext* ctx) {
    if (!config_.manage_guest_context || !ctx) return;
    task->stack_pointer = reinterpret_cast<void*>(static_cast<uintptr_t>(ctx->read_sp()));
}

void Kernel::restore_context(TaskControlBlock* task, core::CPUContext* ctx) {
    if (!config_.manage_guest_context || !ctx || !task->stack_pointer) return;
    ctx->write_sp(static_cast<uint64_t>(reinterpret_cast<uintptr_t>(task->stack_pointer)));
}

void Kernel::setup_initial_context(TaskControlBlock* task) {
    // Architecture-specific stack frame set-up is done by the guest image
}

void Kernel::idle_task_entry(void* arg) {
    // Host-side placeholder: the simulated core idles by executing WFI/WFE in
    // the guest, which the simulator models; nothing to do on the host.
}

TaskId Kernel::create_idle_task(uint32_t core_id) {
    uint32_t affinity = core_id < 32 ? (1u << core_id) : 0xFFFFFFFFu;
    TaskId id = create_task("idle", idle_task_entry, nullptr, PRIORITY_IDLE,
                            config_.idle_task_stack_size, affinity);
    if (TaskControlBlock* task = task_ptr(id)) {
        // Idle tasks are the fallback of pick_next_task and are never queued
        task->current_core = core_id;
        task->state = TaskState::RUNNING;
    }
    return id;
}

void Kernel::process_timers(uint64_t current_cycle) {
    for (auto& timer_ptr : timers_) {
        Timer* timer = timer_ptr.get();
        if (!timer || !timer->armed || current_cycle < timer->expiry_cycles) continue;

        if (timer->callback) timer->callback(timer->arg);

        if (timer->auto_reload) {
            timer->expiry_cycles += timer->period_cycles;
            if (timer->expiry_cycles <= current_cycle) {
                // Missed periods: re-align instead of firing a burst
                uint64_t missed = (current_cycle - timer->expiry_cycles) / timer->period_cycles + 1;
                timer->expiry_cycles += missed * timer->period_cycles;
            }
        } else {
            timer->armed = false;
        }
    }
}

void Kernel::insert_timer(Timer* timer) {
    // Timers are scanned linearly on each tick (max_timers is small)
}

void Kernel::remove_timer(Timer* timer) {
}

} // namespace rtos_sim::rtos

// Kernel singleton
namespace {
std::unique_ptr<rtos_sim::rtos::Kernel> g_kernel;
}

rtos_sim::rtos::Kernel& rtos_sim::rtos::get_kernel() {
    if (!g_kernel) g_kernel = std::make_unique<Kernel>(KernelConfig{});
    return *g_kernel;
}

void rtos_sim::rtos::set_kernel_instance(std::unique_ptr<rtos_sim::rtos::Kernel> kernel) {
    g_kernel = std::move(kernel);
}

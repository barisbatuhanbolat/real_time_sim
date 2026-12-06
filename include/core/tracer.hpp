#pragma once

#include "cpu_state.hpp"
#include "instruction_decoder.hpp"
#include <cstdint>
#include <string>
#include <vector>
#include <functional>
#include <memory>
#include <fstream>
#include <mutex>
#include <chrono>
#include <array>

namespace rtos_sim::core {

// Trace output formats
enum class TraceFormat : uint8_t {
    TEXT        = 0,  // Human-readable text
    CSV         = 1,  // Comma-separated values
    JSON        = 2,  // JSON lines
    BINARY      = 3,  // Compact binary
    CTF         = 4,  // Common Trace Format
    PERFETTO    = 5,  // Perfetto protobuf
    CHROME_TRACE = 6, // Chrome tracing format
};

// Trace event types
enum class TraceEventType : uint16_t {
    INSTRUCTION    = 0x001, // Instruction executed
    MEMORY_READ    = 0x002, // Memory read
    MEMORY_WRITE   = 0x003, // Memory write
    REGISTER_READ  = 0x004, // Register read
    REGISTER_WRITE = 0x005, // Register write
    BRANCH_TAKEN   = 0x006, // Branch taken
    BRANCH_NOT_TAKEN = 0x007, // Branch not taken
    EXCEPTION      = 0x010, // Exception taken
    INTERRUPT      = 0x011, // Interrupt handled
    SYSCALL        = 0x012, // System call
    CONTEXT_SWITCH = 0x020, // Task context switch
    TASK_CREATE    = 0x021, // Task created
    TASK_DELETE    = 0x022, // Task deleted
    TASK_READY     = 0x023, // Task made ready
    TASK_BLOCK     = 0x024, // Task blocked
    LOCK_ACQUIRE   = 0x030, // Mutex/spinlock acquired
    LOCK_RELEASE   = 0x031, // Lock released
    SEM_WAIT       = 0x032, // Semaphore wait
    SEM_POST       = 0x033, // Semaphore post
    CACHE_HIT      = 0x040, // Cache hit
    CACHE_MISS     = 0x041, // Cache miss
    TLB_MISS       = 0x042, // TLB miss
    PAGE_FAULT     = 0x043, // Page fault
    DEVICE_READ    = 0x050, // Device register read
    DEVICE_WRITE   = 0x051, // Device register write
    DMA_START      = 0x052, // DMA transfer start
    DMA_COMPLETE   = 0x053, // DMA transfer complete
    CUSTOM         = 0xFFFF, // Custom event
};

// Trace event
struct TraceEvent {
    TraceEventType type = TraceEventType::CUSTOM;
    uint64_t timestamp_cycles = 0;
    uint64_t timestamp_ns = 0;
    uint32_t core_id = 0;
    uint32_t thread_id = 0; // RTOS task ID

    // Event-specific data
    union {
        struct {
            uint64_t pc;
            uint32_t instr_bytes;
            uint64_t raw_instr;
            char mnemonic[64];
            char operands[128];
            uint32_t cycles;
        } instruction;

        struct {
            uint64_t vaddr;
            uint64_t paddr;
            uint32_t size;
            uint64_t value;
            bool cache_hit;
            uint8_t cache_level;
        } memory;

        struct {
            uint32_t reg_index;
            uint64_t value;
            bool is_write;
        } reg;

        struct {
            uint64_t from_pc;
            uint64_t to_pc;
            bool predicted_taken;
            bool actually_taken;
        } branch;

        struct {
            uint32_t exception_class;
            uint64_t syndrome;
            uint64_t address;
            uint32_t target_el;
        } exception;

        struct {
            uint32_t irq_number;
            uint64_t handler_pc;
        } interrupt;

        struct {
            uint32_t syscall_num;
            uint64_t args[6];
            int64_t return_value;
        } syscall;

        struct {
            uint32_t from_task;
            uint32_t to_task;
            uint32_t reason;
        } context_switch;

        struct {
            uint32_t task_id;
            uint32_t priority;
            const char* name;
        } task;

        struct {
            uint64_t lock_addr;
            uint32_t task_id;
            uint64_t wait_cycles;
        } lock;

        struct {
            uint32_t cache_level;
            uint64_t address;
            bool hit;
        } cache;

        struct {
            uint32_t device_id;
            uint64_t offset;
            uint32_t size;
            uint64_t value;
        } device;

        uint64_t raw[8];
    } data{};
};

// Trace sink interface
class TraceSink {
public:
    virtual ~TraceSink() = default;
    virtual void write(const TraceEvent& event) = 0;
    virtual void flush() = 0;
    virtual void close() = 0;
    virtual void clear() = 0;
    virtual bool is_open() const = 0;
};

// File trace sink
class FileTraceSink : public TraceSink {
public:
    explicit FileTraceSink(const std::string& path, TraceFormat format = TraceFormat::TEXT);
    ~FileTraceSink() override;

    void write(const TraceEvent& event) override;
    void flush() override;
    void close() override;
    void clear() override {}
    bool is_open() const override { return file_.is_open(); }

private:
    std::ofstream file_;
    TraceFormat format_;
    std::mutex mutex_;
    uint64_t event_count_ = 0;

    void write_text(const TraceEvent& event);
    void write_csv(const TraceEvent& event);
    void write_json(const TraceEvent& event);
    void write_binary(const TraceEvent& event);
};

// Memory buffer trace sink (for high-speed capture)
class BufferTraceSink : public TraceSink {
public:
    explicit BufferTraceSink(size_t max_events = 1000000);
    ~BufferTraceSink() override = default;

    void write(const TraceEvent& event) override;
    void flush() override {}
    void close() override {}
    bool is_open() const override { return true; }

    std::vector<TraceEvent> get_events() const;
    void clear() override;
    size_t size() const { return events_.size(); }
    size_t capacity() const { return max_events_; }

private:
    std::vector<TraceEvent> events_;
    size_t max_events_;
    mutable std::mutex mutex_;
    size_t head_ = 0;
    bool wrapped_ = false;
};

// Multi-sink (tee)
class MultiTraceSink : public TraceSink {
public:
    void add_sink(std::unique_ptr<TraceSink> sink);
    void write(const TraceEvent& event) override;
    void flush() override;
    void close() override;
    void clear() override;
    bool is_open() const override;

private:
    std::vector<std::unique_ptr<TraceSink>> sinks_;
};

// Tracer - main tracing interface
class Tracer {
public:
    Tracer();
    ~Tracer();

    // Configuration
    void set_enabled(bool enabled) { enabled_ = enabled; }
    bool is_enabled() const { return enabled_; }

    void set_format(TraceFormat format) { format_ = format; }
    void set_output_file(const std::string& path);
    void set_buffer_size(size_t events);

    // Filtering
    void enable_event_type(TraceEventType type, bool enable = true);
    void enable_core(uint32_t core_id, bool enable = true);
    void set_instruction_filter(uint64_t addr_start, uint64_t addr_end);
    void set_task_filter(uint32_t task_id);

    // Sampling
    void set_sampling_rate(double rate); // 0.0 - 1.0
    void set_sampling_interval(uint64_t cycles);

    // Trace event emission
    void trace_instruction(CPUContext* ctx, const DecodedInstr& instr, uint32_t cycles);
    void trace_memory_read(uint32_t core_id, uint64_t vaddr, uint64_t paddr, uint32_t size, uint64_t value, bool cache_hit, uint8_t cache_level);
    void trace_memory_write(uint32_t core_id, uint64_t vaddr, uint64_t paddr, uint32_t size, uint64_t value, bool cache_hit, uint8_t cache_level);
    void trace_register_access(uint32_t core_id, uint32_t reg_index, uint64_t value, bool is_write);
    void trace_branch(uint32_t core_id, uint64_t from_pc, uint64_t to_pc, bool predicted, bool actual);
    void trace_exception(uint32_t core_id, uint32_t exc_class, uint64_t syndrome, uint64_t addr, uint32_t target_el);
    void trace_interrupt(uint32_t core_id, uint32_t irq_num, uint64_t handler_pc);
    void trace_syscall(uint32_t core_id, uint32_t num, const uint64_t args[6], int64_t ret);
    void trace_context_switch(uint32_t core_id, uint32_t from_task, uint32_t to_task, uint32_t reason);
    void trace_task_event(TraceEventType type, uint32_t core_id, uint32_t task_id, uint32_t priority, const char* name);
    void trace_lock_event(TraceEventType type, uint32_t core_id, uint64_t lock_addr, uint32_t task_id, uint64_t wait_cycles);
    void trace_cache_event(uint32_t core_id, uint32_t level, uint64_t addr, bool hit);
    void trace_device_event(TraceEventType type, uint32_t core_id, uint32_t device_id, uint64_t offset, uint32_t size, uint64_t value);
    void trace_custom(uint32_t core_id, const std::string& name, const uint64_t data[8]);

    // Flush and control
    void flush();
    void close() { if (sink_) sink_->close(); }
    void reset();

    // Statistics
    struct Stats {
        uint64_t events_emitted = 0;
        uint64_t events_dropped = 0;
        uint64_t bytes_written = 0;
        double sampling_rate = 1.0;
    };
    const Stats& get_stats() const { return stats_; }

private:
    bool enabled_ = false;
    TraceFormat format_ = TraceFormat::TEXT;
    std::unique_ptr<TraceSink> sink_;
    Stats stats_;

    // Filters
    std::array<bool, 0x10000> event_filter_{};
    std::vector<bool> core_filter_;
    uint64_t instr_filter_start_ = 0;
    uint64_t instr_filter_end_ = 0;
    uint32_t task_filter_ = 0;
    bool task_filter_active_ = false;

    // Sampling
    double sampling_rate_ = 1.0;
    uint64_t sampling_interval_ = 0;
    mutable uint64_t sample_counter_ = 0;

    bool should_trace(TraceEventType type, uint32_t core_id, uint32_t task_id, uint64_t pc) const;
    void emit_event(TraceEvent&& event);
};

// Scope-based instruction tracer (RAII)
class ScopedInstructionTrace {
public:
    ScopedInstructionTrace(Tracer& tracer, CPUContext* ctx, const DecodedInstr& instr);
    ~ScopedInstructionTrace();

    void set_cycles(uint32_t cycles) { cycles_ = cycles; }
    void add_memory_access(uint64_t vaddr, uint64_t paddr, uint32_t size, uint64_t value, bool is_read, bool cache_hit, uint8_t cache_level);

private:
    Tracer& tracer_;
    CPUContext* ctx_;
    const DecodedInstr& instr_;
    uint32_t cycles_ = 0;
    struct MemAcc { uint64_t vaddr, paddr, value; uint32_t size; bool is_read, cache_hit; uint8_t cache_level; };
    std::vector<MemAcc> mem_accesses_;
};

} // namespace rtos_sim::core
#include "core/tracer.hpp"
#include "core/cpu_state.hpp"
#include "core/instruction_decoder.hpp"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <chrono>
#include <cstring>
#include <random>

namespace rtos_sim::core {

Tracer::Tracer() : enabled_(false), format_(TraceFormat::TEXT) {
    // Initialize event filter - enable all by default
    event_filter_.fill(true);
}

Tracer::~Tracer() {
    if (sink_) sink_->close();
}

void Tracer::set_output_file(const std::string& path) {
    sink_ = std::make_unique<FileTraceSink>(path, format_);
}

void Tracer::set_buffer_size(size_t events) {
    sink_ = std::make_unique<BufferTraceSink>(events);
}

void Tracer::enable_event_type(TraceEventType type, bool enable) {
    if (static_cast<uint16_t>(type) < event_filter_.size()) {
        event_filter_[static_cast<uint16_t>(type)] = enable;
    }
}

void Tracer::enable_core(uint32_t core_id, bool enable) {
    if (core_id >= core_filter_.size()) {
        core_filter_.resize(core_id + 1, true);
    }
    core_filter_[core_id] = enable;
}

void Tracer::set_instruction_filter(uint64_t addr_start, uint64_t addr_end) {
    instr_filter_start_ = addr_start;
    instr_filter_end_ = addr_end;
}

void Tracer::set_task_filter(uint32_t task_id) {
    task_filter_ = task_id;
    task_filter_active_ = true;
}

void Tracer::set_sampling_rate(double rate) {
    sampling_rate_ = std::clamp(rate, 0.0, 1.0);
}

void Tracer::set_sampling_interval(uint64_t cycles) {
    sampling_interval_ = cycles;
}

void Tracer::trace_instruction(CPUContext* ctx, const DecodedInstr& instr, uint32_t cycles) {
    if (!should_trace(TraceEventType::INSTRUCTION, 0, 0, ctx->read_pc())) return;

    TraceEvent event;
    event.type = TraceEventType::INSTRUCTION;
    event.timestamp_cycles = ctx->get_cycle_count();
    event.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    event.core_id = 0; // Would get from context
    event.thread_id = 0;

    event.data.instruction.pc = ctx->read_pc();
    event.data.instruction.instr_bytes = static_cast<uint32_t>(instr.raw_size);
    event.data.instruction.raw_instr = instr.raw_bits;
    strncpy(event.data.instruction.mnemonic, instr.mnemonic.c_str(), sizeof(event.data.instruction.mnemonic) - 1);
    strncpy(event.data.instruction.operands, instr.operands_str.c_str(), sizeof(event.data.instruction.operands) - 1);
    event.data.instruction.cycles = cycles;

    emit_event(std::move(event));
}

void Tracer::trace_memory_read(uint32_t core_id, uint64_t vaddr, uint64_t paddr, uint32_t size, uint64_t value, bool cache_hit, uint8_t cache_level) {
    if (!should_trace(TraceEventType::MEMORY_READ, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = TraceEventType::MEMORY_READ;
    event.timestamp_cycles = 0; // Would get from context
    event.core_id = core_id;

    event.data.memory.vaddr = vaddr;
    event.data.memory.paddr = paddr;
    event.data.memory.size = size;
    event.data.memory.value = value;
    event.data.memory.cache_hit = cache_hit;
    event.data.memory.cache_level = cache_level;

    emit_event(std::move(event));
}

void Tracer::trace_memory_write(uint32_t core_id, uint64_t vaddr, uint64_t paddr, uint32_t size, uint64_t value, bool cache_hit, uint8_t cache_level) {
    if (!should_trace(TraceEventType::MEMORY_WRITE, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = TraceEventType::MEMORY_WRITE;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.memory.vaddr = vaddr;
    event.data.memory.paddr = paddr;
    event.data.memory.size = size;
    event.data.memory.value = value;
    event.data.memory.cache_hit = cache_hit;
    event.data.memory.cache_level = cache_level;

    emit_event(std::move(event));
}

void Tracer::trace_register_access(uint32_t core_id, uint32_t reg_index, uint64_t value, bool is_write) {
    if (!should_trace(is_write ? TraceEventType::REGISTER_WRITE : TraceEventType::REGISTER_READ, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = is_write ? TraceEventType::REGISTER_WRITE : TraceEventType::REGISTER_READ;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.reg.reg_index = reg_index;
    event.data.reg.value = value;
    event.data.reg.is_write = is_write;

    emit_event(std::move(event));
}

void Tracer::trace_branch(uint32_t core_id, uint64_t from_pc, uint64_t to_pc, bool predicted, bool actual) {
    if (!should_trace(TraceEventType::BRANCH_TAKEN, core_id, 0, from_pc)) return;

    TraceEvent event;
    event.type = actual ? TraceEventType::BRANCH_TAKEN : TraceEventType::BRANCH_NOT_TAKEN;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.branch.from_pc = from_pc;
    event.data.branch.to_pc = to_pc;
    event.data.branch.predicted_taken = predicted;
    event.data.branch.actually_taken = actual;

    emit_event(std::move(event));
}

void Tracer::trace_exception(uint32_t core_id, uint32_t exc_class, uint64_t syndrome, uint64_t addr, uint32_t target_el) {
    if (!should_trace(TraceEventType::EXCEPTION, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = TraceEventType::EXCEPTION;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.exception.exception_class = exc_class;
    event.data.exception.syndrome = syndrome;
    event.data.exception.address = addr;
    event.data.exception.target_el = target_el;

    emit_event(std::move(event));
}

void Tracer::trace_interrupt(uint32_t core_id, uint32_t irq_num, uint64_t handler_pc) {
    if (!should_trace(TraceEventType::INTERRUPT, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = TraceEventType::INTERRUPT;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.interrupt.irq_number = irq_num;
    event.data.interrupt.handler_pc = handler_pc;

    emit_event(std::move(event));
}

void Tracer::trace_syscall(uint32_t core_id, uint32_t num, const uint64_t args[6], int64_t ret) {
    if (!should_trace(TraceEventType::SYSCALL, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = TraceEventType::SYSCALL;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.syscall.syscall_num = num;
    for (int i = 0; i < 6; ++i) {
        event.data.syscall.args[i] = args[i];
    }
    event.data.syscall.return_value = ret;

    emit_event(std::move(event));
}

void Tracer::trace_context_switch(uint32_t core_id, uint32_t from_task, uint32_t to_task, uint32_t reason) {
    if (!should_trace(TraceEventType::CONTEXT_SWITCH, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = TraceEventType::CONTEXT_SWITCH;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.context_switch.from_task = from_task;
    event.data.context_switch.to_task = to_task;
    event.data.context_switch.reason = reason;

    emit_event(std::move(event));
}

void Tracer::trace_task_event(TraceEventType type, uint32_t core_id, uint32_t task_id, uint32_t priority, const char* name) {
    if (!should_trace(type, core_id, task_id, 0)) return;

    TraceEvent event;
    event.type = type;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.task.task_id = task_id;
    event.data.task.priority = priority;
    event.data.task.name = name;

    emit_event(std::move(event));
}

void Tracer::trace_lock_event(TraceEventType type, uint32_t core_id, uint64_t lock_addr, uint32_t task_id, uint64_t wait_cycles) {
    if (!should_trace(type, core_id, task_id, 0)) return;

    TraceEvent event;
    event.type = type;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.lock.lock_addr = lock_addr;
    event.data.lock.task_id = task_id;
    event.data.lock.wait_cycles = wait_cycles;

    emit_event(std::move(event));
}

void Tracer::trace_cache_event(uint32_t core_id, uint32_t level, uint64_t addr, bool hit) {
    if (!should_trace(hit ? TraceEventType::CACHE_HIT : TraceEventType::CACHE_MISS, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = hit ? TraceEventType::CACHE_HIT : TraceEventType::CACHE_MISS;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.cache.cache_level = level;
    event.data.cache.address = addr;
    event.data.cache.hit = hit;

    emit_event(std::move(event));
}

void Tracer::trace_device_event(TraceEventType type, uint32_t core_id, uint32_t device_id, uint64_t offset, uint32_t size, uint64_t value) {
    if (!should_trace(type, core_id, 0, 0)) return;

    TraceEvent event;
    event.type = type;
    event.timestamp_cycles = 0;
    event.core_id = core_id;

    event.data.device.device_id = device_id;
    event.data.device.offset = offset;
    event.data.device.size = size;
    event.data.device.value = value;

    emit_event(std::move(event));
}

void Tracer::trace_custom(uint32_t core_id, const std::string& name, const uint64_t data[8]) {
    TraceEvent event;
    event.type = TraceEventType::CUSTOM;
    event.timestamp_cycles = 0;
    event.core_id = core_id;
    for (int i = 0; i < 8; ++i) {
        event.data.raw[i] = data[i];
    }

    emit_event(std::move(event));
}

void Tracer::flush() {
    if (sink_) sink_->flush();
}

void Tracer::reset() {
    stats_ = Stats{};
    if (sink_) sink_->clear();
}

bool Tracer::should_trace(TraceEventType type, uint32_t core_id, uint32_t task_id, uint64_t pc) const {
    if (!enabled_) return false;

    uint16_t type_idx = static_cast<uint16_t>(type);
    if (type_idx < event_filter_.size() && !event_filter_[type_idx]) return false;

    if (core_id < core_filter_.size() && !core_filter_[core_id]) return false;

    if (task_filter_active_ && task_id != task_filter_) return false;

    if (instr_filter_start_ != 0 || instr_filter_end_ != 0) {
        if (pc < instr_filter_start_ || pc > instr_filter_end_) return false;
    }

    // Sampling
    if (sampling_rate_ < 1.0) {
        static thread_local std::mt19937 rng(std::random_device{}());
        std::uniform_real_distribution<double> dist(0.0, 1.0);
        if (dist(rng) > sampling_rate_) return false;
    }

    if (sampling_interval_ > 0) {
        if (sample_counter_++ % sampling_interval_ != 0) return false;
    }

    return true;
}

void Tracer::emit_event(TraceEvent&& event) {
    stats_.events_emitted++;

    if (sink_) {
        if (sink_->is_open()) {
            sink_->write(event);
        } else {
            stats_.events_dropped++;
        }
    } else {
        stats_.events_dropped++;
    }
}

// FileTraceSink implementation
FileTraceSink::FileTraceSink(const std::string& path, TraceFormat format)
    : format_(format) {
    file_.open(path, std::ios::out | std::ios::trunc);
    if (!file_) {
        throw std::runtime_error("Failed to open trace file: " + path);
    }

    // Write header for CSV
    if (format_ == TraceFormat::CSV) {
        file_ << "timestamp_cycles,timestamp_ns,core_id,thread_id,type,pc,mnemonic,operands,cycles\n";
    }
}

FileTraceSink::~FileTraceSink() {
    close();
}

void FileTraceSink::write(const TraceEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!file_) return;

    switch (format_) {
        case TraceFormat::TEXT:
            write_text(event);
            break;
        case TraceFormat::CSV:
            write_csv(event);
            break;
        case TraceFormat::JSON:
            write_json(event);
            break;
        case TraceFormat::BINARY:
            write_binary(event);
            break;
        default:
            write_text(event);
            break;
    }

    event_count_++;
}

void FileTraceSink::flush() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (file_) file_.flush();
}

void FileTraceSink::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (file_) {
        file_.close();
    }
}

void FileTraceSink::write_text(const TraceEvent& event) {
    file_ << std::dec << event.timestamp_cycles << " ";
    file_ << "core" << event.core_id << " ";

    switch (event.type) {
        case TraceEventType::INSTRUCTION:
            file_ << "INSTR: 0x" << std::hex << event.data.instruction.pc << std::dec
                  << " " << event.data.instruction.mnemonic
                  << " " << event.data.instruction.operands
                  << " [" << event.data.instruction.cycles << " cycles]";
            break;
        case TraceEventType::MEMORY_READ:
            file_ << "MEM_RD: vaddr=0x" << std::hex << event.data.memory.vaddr
                  << " paddr=0x" << event.data.memory.paddr
                  << " size=" << std::dec << event.data.memory.size
                  << " val=0x" << std::hex << event.data.memory.value;
            break;
        case TraceEventType::MEMORY_WRITE:
            file_ << "MEM_WR: vaddr=0x" << std::hex << event.data.memory.vaddr
                  << " paddr=0x" << event.data.memory.paddr
                  << " size=" << std::dec << event.data.memory.size
                  << " val=0x" << std::hex << event.data.memory.value;
            break;
        case TraceEventType::BRANCH_TAKEN:
            file_ << "BR_TAKEN: 0x" << std::hex << event.data.branch.from_pc
                  << " -> 0x" << event.data.branch.to_pc;
            break;
        case TraceEventType::BRANCH_NOT_TAKEN:
            file_ << "BR_NTAKEN: 0x" << std::hex << event.data.branch.from_pc;
            break;
        case TraceEventType::EXCEPTION:
            file_ << "EXC: class=" << std::dec << event.data.exception.exception_class
                  << " syndrome=0x" << std::hex << event.data.exception.syndrome
                  << " addr=0x" << event.data.exception.address;
            break;
        default:
            file_ << "EVENT: type=" << std::dec << static_cast<int>(event.type);
            break;
    }
    file_ << "\n";
}

void FileTraceSink::write_csv(const TraceEvent& event) {
    file_ << event.timestamp_cycles << ","
          << event.timestamp_ns << ","
          << event.core_id << ","
          << event.thread_id << ","
          << static_cast<int>(event.type) << ",";

    switch (event.type) {
        case TraceEventType::INSTRUCTION:
            file_ << "0x" << std::hex << event.data.instruction.pc << std::dec << ","
                  << event.data.instruction.mnemonic << ","
                  << event.data.instruction.operands << ","
                  << event.data.instruction.cycles;
            break;
        default:
            file_ << ",,,";
            break;
    }
    file_ << "\n";
}

void FileTraceSink::write_json(const TraceEvent& event) {
    file_ << "{";
    file_ << "\"cycles\":" << event.timestamp_cycles << ",";
    file_ << "\"ns\":" << event.timestamp_ns << ",";
    file_ << "\"core\":" << event.core_id << ",";
    file_ << "\"type\":" << static_cast<int>(event.type) << ",";

    switch (event.type) {
        case TraceEventType::INSTRUCTION:
            file_ << "\"pc\":\"0x" << std::hex << event.data.instruction.pc << std::dec << "\",";
            file_ << "\"mnemonic\":\"" << event.data.instruction.mnemonic << "\",";
            file_ << "\"operands\":\"" << event.data.instruction.operands << "\",";
            file_ << "\"cycles\":" << event.data.instruction.cycles;
            break;
        default:
            file_ << "\"data\":{}";
            break;
    }
    file_ << "}\n";
}

void FileTraceSink::write_binary(const TraceEvent& event) {
    // Write raw binary structure
    file_.write(reinterpret_cast<const char*>(&event), sizeof(TraceEvent));
}

// BufferTraceSink implementation
BufferTraceSink::BufferTraceSink(size_t max_events) : max_events_(max_events) {
    events_.reserve(max_events);
}

void BufferTraceSink::write(const TraceEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (events_.size() < max_events_) {
        events_.push_back(event);
    } else {
        // Overwrite oldest (circular buffer)
        events_[head_] = event;
        head_ = (head_ + 1) % max_events_;
        wrapped_ = true;
    }
}

std::vector<TraceEvent> BufferTraceSink::get_events() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!wrapped_) {
        return events_;
    }

    std::vector<TraceEvent> result;
    result.reserve(events_.size());
    for (size_t i = head_; i < events_.size(); ++i) {
        result.push_back(events_[i]);
    }
    for (size_t i = 0; i < head_; ++i) {
        result.push_back(events_[i]);
    }
    return result;
}

void BufferTraceSink::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    events_.clear();
    head_ = 0;
    wrapped_ = false;
}

// MultiTraceSink implementation
void MultiTraceSink::add_sink(std::unique_ptr<TraceSink> sink) {
    sinks_.push_back(std::move(sink));
}

void MultiTraceSink::write(const TraceEvent& event) {
    for (auto& sink : sinks_) {
        if (sink->is_open()) {
            sink->write(event);
        }
    }
}

void MultiTraceSink::flush() {
    for (auto& sink : sinks_) {
        sink->flush();
    }
}

void MultiTraceSink::close() {
    for (auto& sink : sinks_) {
        sink->close();
    }
}

bool MultiTraceSink::is_open() const {
    for (const auto& sink : sinks_) {
        if (sink->is_open()) return true;
    }
    return false;
}

void MultiTraceSink::clear() {
    for (auto& sink : sinks_) {
        sink->clear();
    }
}

// ScopedInstructionTrace implementation
ScopedInstructionTrace::ScopedInstructionTrace(Tracer& tracer, CPUContext* ctx, const DecodedInstr& instr)
    : tracer_(tracer), ctx_(ctx), instr_(instr) {}

ScopedInstructionTrace::~ScopedInstructionTrace() {
    tracer_.trace_instruction(ctx_, instr_, cycles_);

    for (const auto& acc : mem_accesses_) {
        if (acc.is_read) {
            tracer_.trace_memory_read(0, acc.vaddr, acc.paddr, acc.size, acc.value, acc.cache_hit, acc.cache_level);
        } else {
            tracer_.trace_memory_write(0, acc.vaddr, acc.paddr, acc.size, acc.value, acc.cache_hit, acc.cache_level);
        }
    }
}

void ScopedInstructionTrace::add_memory_access(uint64_t vaddr, uint64_t paddr, uint32_t size, uint64_t value, bool is_read, bool cache_hit, uint8_t cache_level) {
    MemAcc acc;
    acc.vaddr = vaddr;
    acc.paddr = paddr;
    acc.size = size;
    acc.value = value;
    acc.is_read = is_read;
    acc.cache_hit = cache_hit;
    acc.cache_level = cache_level;
    mem_accesses_.push_back(acc);
}

} // namespace rtos_sim::core
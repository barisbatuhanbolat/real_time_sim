#pragma once

#include "arch/x86_64/x86_cpu.hpp"

#include <cstddef>

namespace rtos_sim::x86 {

enum class DecodeStatus {
    Ok,
    NeedMore,   // instruction continues past the supplied bytes (page boundary)
    Invalid,
};

// Decode one instruction from bytes (at most avail bytes are read).
// mode is the current code size: 16, 32 or 64.
DecodeStatus decode_insn(const uint8_t* bytes, size_t avail, uint32_t mode, Insn& in);

// Side-effect-free loops: the block branches back to its own start and each
// iteration only depends on memory and loop-invariant registers.
//   MemoryPoll  "1: mov eax,[flag]; test eax,eax; jz 1b" - waits for another agent
//   Idle        "1: nop; jmp 1b" - only an interrupt can leave it (same as HLT)
enum class SpinKind : uint8_t { None, MemoryPoll, Idle };
SpinKind classify_spin_loop(const Insn* insns, uint32_t n);

// Human-readable dump of the raw instruction bytes for diagnostics
std::string hex_bytes(const uint8_t* bytes, size_t n);

} // namespace rtos_sim::x86

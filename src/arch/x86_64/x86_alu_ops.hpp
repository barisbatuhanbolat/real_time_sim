#pragma once
// Size-specialized handlers for the most frequent integer instructions.
// Included by the decoder, which takes the address of each instantiation.

#include "x86_internal.hpp"

namespace rtos_sim::x86::ops {

template <int S, int OP> void alu_rm_r(Cpu& c, const Insn& i) {
    const uint64_t s = c.get<S>(i.reg);
    if (!i.is_mem()) {
        const uint64_t r = alu<S, OP>(c, c.get<S>(i.rm), s);
        if constexpr (OP != ALU_CMP) c.set<S>(i.rm, r);
        return;
    }
    const uint64_t a = ea(c, i);
    const uint64_t r = alu<S, OP>(c, c.rd<S>(a), s);
    if constexpr (OP != ALU_CMP) c.wr<S>(a, r);
}

template <int S, int OP> void alu_r_rm(Cpu& c, const Insn& i) {
    const uint64_t s = rd_rm<S>(c, i);
    const uint64_t r = alu<S, OP>(c, c.get<S>(i.reg), s);
    if constexpr (OP != ALU_CMP) c.set<S>(i.reg, r);
}

template <int S, int OP> void alu_rm_imm(Cpu& c, const Insn& i) {
    if (!i.is_mem()) {
        const uint64_t r = alu<S, OP>(c, c.get<S>(i.rm), i.imm);
        if constexpr (OP != ALU_CMP) c.set<S>(i.rm, r);
        return;
    }
    const uint64_t a = ea(c, i);
    const uint64_t r = alu<S, OP>(c, c.rd<S>(a), i.imm);
    if constexpr (OP != ALU_CMP) c.wr<S>(a, r);
}

template <int S> void test_rm_r(Cpu& c, const Insn& i) {
    logic_flags<S>(c, rd_rm<S>(c, i) & c.get<S>(i.reg));
}

template <int S> void test_rm_imm(Cpu& c, const Insn& i) {
    logic_flags<S>(c, rd_rm<S>(c, i) & i.imm);
}

template <int S> void mov_rm_r(Cpu& c, const Insn& i) { wr_rm<S>(c, i, c.get<S>(i.reg)); }
template <int S> void mov_r_rm(Cpu& c, const Insn& i) { c.set<S>(i.reg, rd_rm<S>(c, i)); }
template <int S> void mov_rm_imm(Cpu& c, const Insn& i) { wr_rm<S>(c, i, i.imm); }
template <int S> void mov_r_imm(Cpu& c, const Insn& i) { c.set<S>(i.rm, i.imm); }

} // namespace rtos_sim::x86::ops

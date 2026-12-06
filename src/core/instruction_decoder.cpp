#include "core/instruction_decoder.hpp"
#include "arch/aarch64/instruction_decoder.hpp"
#include <sstream>
#include <iomanip>

namespace rtos_sim::core {

std::unique_ptr<InstructionDecoder<arch::ArchId::AARCH64>> DecoderFactory::create_aarch64_decoder() {
    return std::make_unique<arch::aarch64::InstructionDecoderAArch64>();
}

std::unique_ptr<InstructionDecoder<arch::ArchId::PPC32>> DecoderFactory::create_ppc32_decoder() {
    // TODO: Implement PPC32 decoder
    return nullptr;
}

std::unique_ptr<InstructionDecoder<arch::ArchId::PPC64>> DecoderFactory::create_ppc64_decoder() {
    // TODO: Implement PPC64 decoder
    return nullptr;
}

std::unique_ptr<InstructionDecoder<arch::ArchId::X86_64>> DecoderFactory::create_x86_64_decoder() {
    // TODO: Implement x86_64 decoder
    return nullptr;
}

template<arch::ArchId ARCH>
std::unique_ptr<InstructionDecoder<ARCH>> DecoderFactory::create_decoder() {
    if constexpr (ARCH == arch::ArchId::AARCH64) {
        return create_aarch64_decoder();
    } else if constexpr (ARCH == arch::ArchId::PPC32) {
        return create_ppc32_decoder();
    } else if constexpr (ARCH == arch::ArchId::PPC64) {
        return create_ppc64_decoder();
    } else if constexpr (ARCH == arch::ArchId::X86_64) {
        return create_x86_64_decoder();
    }
    return nullptr;
}

std::string DecodedInstr::disassemble(uint64_t pc) const {
    std::ostringstream oss;
    oss << "0x" << std::hex << std::setw(16) << std::setfill('0') << pc << ": ";
    oss << std::hex << std::setw(8) << std::setfill('0') << raw_bits << "  ";
    oss << mnemonic;
    if (!operands_str.empty()) {
        oss << " " << operands_str;
    }
    return oss.str();
}

} // namespace rtos_sim::core
#include "bsps/bsp_base.hpp"
#include <algorithm>

namespace {
// Device tree properties are stored big-endian
uint32_t be32(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}
uint64_t be64(const uint8_t* p) {
    return (uint64_t(be32(p)) << 32) | be32(p + 4);
}
} // namespace

namespace rtos_sim::bsps {

// DTNode implementation
bool DTNode::has_property(const std::string& name) const {
    return properties.find(name) != properties.end();
}

std::optional<uint64_t> DTNode::get_u64(const std::string& name) const {
    auto it = properties.find(name);
    if (it != properties.end() && it->second.size() >= 8) {
        return be64(it->second.data());
    }
    return std::nullopt;
}

std::optional<uint32_t> DTNode::get_u32(const std::string& name) const {
    auto it = properties.find(name);
    if (it != properties.end() && it->second.size() >= 4) {
        return be32(it->second.data());
    }
    return std::nullopt;
}

std::optional<std::string> DTNode::get_string(const std::string& name) const {
    auto it = properties.find(name);
    if (it != properties.end() && !it->second.empty()) {
        const auto& bytes = it->second;
        auto end = std::find(bytes.begin(), bytes.end(), uint8_t{0}); // drop the NUL terminator
        return std::string(bytes.begin(), end);
    }
    return std::nullopt;
}

std::vector<uint64_t> DTNode::get_u64_array(const std::string& name) const {
    std::vector<uint64_t> result;
    auto it = properties.find(name);
    if (it != properties.end()) {
        const uint8_t* data = it->second.data();
        size_t count = it->second.size() / 8;
        for (size_t i = 0; i < count; ++i) {
            result.push_back(be64(data + i * 8));
        }
    }
    return result;
}

std::vector<uint32_t> DTNode::get_u32_array(const std::string& name) const {
    std::vector<uint32_t> result;
    auto it = properties.find(name);
    if (it != properties.end()) {
        const uint8_t* data = it->second.data();
        size_t count = it->second.size() / 4;
        for (size_t i = 0; i < count; ++i) {
            result.push_back(be32(data + i * 4));
        }
    }
    return result;
}

DTNode* DTNode::find_child(const std::string& name) {
    for (auto& child : children) {
        if (child.name == name) return &child;
    }
    return nullptr;
}

const DTNode* DTNode::find_child(const std::string& name) const {
    for (const auto& child : children) {
        if (child.name == name) return &child;
    }
    return nullptr;
}

std::vector<DTNode*> DTNode::find_compatible(const std::string& compatible) {
    std::vector<DTNode*> result;
    if (this->compatible == compatible) result.push_back(this);
    for (auto& child : children) {
        auto child_results = child.find_compatible(compatible);
        result.insert(result.end(), child_results.begin(), child_results.end());
    }
    return result;
}

} // namespace rtos_sim::bsps
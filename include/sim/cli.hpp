#pragma once

#include <string>
#include <vector>
#include <map>
#include <optional>
#include "sim/config.hpp"

namespace rtos_sim::sim {

class CLI {
public:
    CLI(int argc, char* argv[]);
    ~CLI() = default;

    bool parse();
    int get_exit_code() const { return exit_code_; }

    const std::string& get_config_file() const { return config_file_; }
    const std::map<std::string, std::string>& get_overrides() const { return overrides_; }

    void apply_overrides(Config& config) const;

    static void print_usage(const char* program_name);
    static void print_version();

private:
    int argc_;
    char** argv_;
    mutable int exit_code_ = 0; // set by apply_overrides on a bad value

    std::string config_file_;
    std::map<std::string, std::string> overrides_;

    bool parse_args();
    bool parse_config_file(const std::string& path);
    void handle_option(const std::string& opt, const std::string& arg);
    void handle_positional(const std::string& arg);
};

} // namespace rtos_sim::sim
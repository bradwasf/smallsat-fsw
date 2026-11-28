#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "sil/scenario.hpp"

namespace sil {

struct RunOptions {
    bool seed_override{false};
    std::uint64_t seed{0};
    bool profile{false};
    std::string record_path;
};

struct StatResult {
    std::string name;
    std::string signal;
    std::size_t samples{0};
    double mean{0.0};
    double rms{0.0};
    double min{0.0};
    double max{0.0};
    double p9973{0.0};
};

struct TaskTiming {
    std::string name;
    std::uint32_t runs{0};
    double mean_ns{0.0};
    std::uint32_t max_ns{0};
    std::uint32_t overruns{0};
};

struct EventLine {
    double time_s{0.0};
    std::string name;
    std::string severity;
    std::uint32_t args[4]{};
};

struct RunResult {
    std::string name;
    std::uint64_t seed{0};
    double duration_s{0.0};
    bool passed{false};
    std::vector<std::string> checks_passed;
    std::vector<std::string> failures;
    std::map<std::string, double> measures;
    std::vector<StatResult> stats;
    std::vector<EventLine> events;

    std::uint64_t frames{0};
    double wall_s{0.0};
    double speedup{0.0};

    std::uint64_t telemetry_hash{0};
    std::uint64_t truth_hash{0};
    std::uint64_t telemetry_bytes{0};
    std::uint64_t telemetry_packets{0};

    std::uint64_t init_allocations{0};
    std::uint64_t post_init_allocations{0};
    std::uint32_t watchdog_resets{0};

    bool profiled{false};
    std::vector<TaskTiming> timing;
    TaskTiming frame_timing;

    [[nodiscard]] std::string to_json() const;
};

RunResult run_scenario(const Scenario& scenario, const RunOptions& options);

}

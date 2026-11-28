#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "sil/harness.hpp"
#include "sil/scenario.hpp"

namespace {

void usage() {
    std::puts(
        "usage: sil_run <scenario.scn> [options]\n"
        "  --seed <n>        override the scenario seed\n"
        "  --out <file>      write the result as JSON\n"
        "  --record <file>   write the downlink (and SIM_TRUTH) to a telemetry log\n"
        "  --profile         measure task execution time with the host clock\n"
        "  --repeat <n>      run n times and require identical telemetry hashes\n"
        "  --quiet           print only the verdict");
}

void print_summary(const sil::RunResult& result, bool quiet) {
    std::printf("%s  %s  (seed %llu, %.0f s simulated in %.2f s, %.0fx real time)\n", result.passed ? "PASS" : "FAIL",
                result.name.c_str(), static_cast<unsigned long long>(result.seed), result.duration_s, result.wall_s,
                result.speedup);
    for (const std::string& failure : result.failures) {
        std::printf("  FAILED: %s\n", failure.c_str());
    }
    if (quiet) {
        return;
    }
    for (const std::string& check : result.checks_passed) {
        std::printf("  ok: %s\n", check.c_str());
    }
    for (const auto& [name, value] : result.measures) {
        std::printf("  measure %s = %.1f s\n", name.c_str(), value);
    }
    for (const sil::StatResult& stat : result.stats) {
        std::printf("  stat %s (%s, n=%zu): mean %.5g  rms %.5g  max %.5g  99.73%% %.5g\n", stat.name.c_str(),
                    stat.signal.c_str(), stat.samples, stat.mean, stat.rms, stat.max, stat.p9973);
    }
    std::printf("  telemetry: %llu packets, %llu bytes, hash %016llx\n",
                static_cast<unsigned long long>(result.telemetry_packets),
                static_cast<unsigned long long>(result.telemetry_bytes),
                static_cast<unsigned long long>(result.telemetry_hash));
    std::printf("  heap allocations in flight code: %llu during init, %llu after init\n",
                static_cast<unsigned long long>(result.init_allocations),
                static_cast<unsigned long long>(result.post_init_allocations));
    if (result.profiled) {
        std::printf("  %-20s %10s %12s %12s\n", "task", "runs", "mean [us]", "max [us]");
        for (const sil::TaskTiming& task : result.timing) {
            std::printf("  %-20s %10u %12.3f %12.3f\n", task.name.c_str(), task.runs, task.mean_ns / 1e3,
                        task.max_ns / 1e3);
        }
        std::printf("  %-20s %10u %12.3f %12.3f\n", "FRAME", result.frame_timing.runs,
                    result.frame_timing.mean_ns / 1e3, result.frame_timing.max_ns / 1e3);
    }
}

}

int main(int argc, char** argv) {
    std::string scenario_path;
    std::string out_path;
    sil::RunOptions options;
    int repeat = 1;
    bool quiet = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) {
                usage();
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--seed") {
            options.seed = std::strtoull(next().c_str(), nullptr, 10);
            options.seed_override = true;
        } else if (arg == "--out") {
            out_path = next();
        } else if (arg == "--record") {
            options.record_path = next();
        } else if (arg == "--profile") {
            options.profile = true;
        } else if (arg == "--repeat") {
            repeat = std::atoi(next().c_str());
        } else if (arg == "--quiet") {
            quiet = true;
        } else if (arg == "--help" || arg == "-h") {
            usage();
            return 0;
        } else if (scenario_path.empty()) {
            scenario_path = arg;
        } else {
            usage();
            return 2;
        }
    }
    if (scenario_path.empty() || repeat < 1) {
        usage();
        return 2;
    }

    try {
        const sil::Scenario scenario = sil::load_scenario(scenario_path);
        bool passed = true;
        sil::RunResult first;
        for (int run = 0; run < repeat; ++run) {
            sil::RunResult result = sil::run_scenario(scenario, options);
            print_summary(result, quiet || run > 0);
            passed = passed && result.passed;
            if (run == 0) {
                first = result;
            } else if (result.telemetry_hash != first.telemetry_hash || result.truth_hash != first.truth_hash) {
                std::printf("FAIL  run %d produced a different telemetry stream (%016llx vs %016llx)\n", run + 1,
                            static_cast<unsigned long long>(result.telemetry_hash),
                            static_cast<unsigned long long>(first.telemetry_hash));
                passed = false;
            }
        }
        if (repeat > 1 && passed) {
            std::printf("PASS  %d runs produced identical telemetry (hash %016llx)\n", repeat,
                        static_cast<unsigned long long>(first.telemetry_hash));
        }
        if (!out_path.empty()) {
            std::ofstream out{out_path};
            out << first.to_json();
        }
        return passed ? 0 : 1;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "sil_run: %s\n", error.what());
        return 2;
    }
}

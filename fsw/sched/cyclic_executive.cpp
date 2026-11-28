#include "fsw/sched/cyclic_executive.hpp"

#include "fsw/dict/events.hpp"

namespace fsw {

namespace {

constexpr std::uint32_t kOverrunReportInterval = 100;

[[nodiscard]] bool should_report(std::uint32_t overrun_count) {
    return overrun_count == 1 || overrun_count % kOverrunReportInterval == 0;
}

[[nodiscard]] std::uint32_t saturate_u32(std::uint64_t value) {
    return value > UINT32_MAX ? UINT32_MAX : static_cast<std::uint32_t>(value);
}

}

void ExecStats::record(std::uint32_t elapsed_ns) {
    ++runs;
    last_ns = elapsed_ns;
    total_ns += elapsed_ns;
    if (elapsed_ns < min_ns) {
        min_ns = elapsed_ns;
    }
    if (elapsed_ns > max_ns) {
        max_ns = elapsed_ns;
    }
}

CyclicExecutive::CyclicExecutive(const Clock& clock, EventLog& events, std::uint32_t base_period_us)
    : clock_(clock), events_(events), base_period_us_(base_period_us) {}

Result<std::uint8_t> CyclicExecutive::add_rate_group(const RateGroupConfig& config) {
    if (config.divisor == 0 || config.offset >= config.divisor) {
        return Error::kInvalidArgument;
    }
    const auto index = static_cast<std::uint8_t>(groups_.size());
    if (!groups_.push_back(config).ok()) {
        return Error::kFull;
    }
    return index;
}

Status CyclicExecutive::add_task(const TaskConfig& config) {
    if (config.function == nullptr || config.rate_group >= groups_.size()) {
        return Error::kInvalidArgument;
    }
    return tasks_.push_back(config);
}

std::uint32_t CyclicExecutive::rate_group_period_us(std::uint8_t rate_group) const {
    if (rate_group >= groups_.size()) {
        return 0;
    }
    return base_period_us_ * groups_[rate_group].divisor;
}

void CyclicExecutive::run_frame() {
    const std::uint64_t frame_start_ns = clock_.now_ns();

    for (std::size_t group = 0; group < groups_.size(); ++group) {
        const RateGroupConfig& rate = groups_[group];
        if (tick_ % rate.divisor != rate.offset) {
            continue;
        }
        for (std::size_t i = 0; i < tasks_.size(); ++i) {
            const TaskConfig& task = tasks_[i];
            if (task.rate_group != group) {
                continue;
            }
            const std::uint64_t start_ns = clock_.now_ns();
            task.function(task.context);
            const std::uint32_t elapsed_ns = saturate_u32(clock_.now_ns() - start_ns);

            ExecStats& stats = stats_[i];
            stats.record(elapsed_ns);
            if (task.budget_us != 0 && elapsed_ns / kNanosPerMicro > task.budget_us) {
                ++stats.overruns;
                if (should_report(stats.overruns)) {
                    dict::event::task_overrun(events_, task.id, static_cast<std::uint32_t>(elapsed_ns / kNanosPerMicro),
                                              task.budget_us);
                }
            }
        }
        if (observer_ != nullptr) {
            observer_->on_rate_group_complete(static_cast<std::uint8_t>(group), clock_.now_us());
        }
    }

    const std::uint64_t frame_end_ns = clock_.now_ns();
    const std::uint32_t frame_ns = saturate_u32(frame_end_ns - frame_start_ns);
    frame_stats_.record(frame_ns);
    if (frame_ns / kNanosPerMicro > base_period_us_) {
        ++frame_stats_.overruns;
        if (should_report(frame_stats_.overruns)) {
            dict::event::frame_overrun(events_, static_cast<std::uint32_t>(tick_ & 0xFFFFFFFFU),
                                       static_cast<std::uint32_t>(frame_ns / kNanosPerMicro));
        }
    }
    if (observer_ != nullptr) {
        observer_->on_frame_complete(frame_end_ns / kNanosPerMicro);
    }
    ++tick_;
}

void CyclicExecutive::skip_ticks(std::uint32_t count) {
    tick_ += count;
    ticks_skipped_ += count;
}

}

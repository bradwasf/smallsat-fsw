#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "fsw/core/clock.hpp"
#include "fsw/core/event_log.hpp"
#include "fsw/core/result.hpp"
#include "fsw/core/static_vector.hpp"

namespace fsw {

using TaskFunction = void (*)(void* context);

struct RateGroupConfig {
    std::uint16_t divisor{1};
    std::uint16_t offset{0};
};

struct TaskConfig {
    std::uint8_t id{0};
    std::uint8_t rate_group{0};
    TaskFunction function{nullptr};
    void* context{nullptr};
    std::uint32_t budget_us{0};
};

struct ExecStats {
    std::uint32_t runs{0};
    std::uint32_t last_ns{0};
    std::uint32_t min_ns{UINT32_MAX};
    std::uint32_t max_ns{0};
    std::uint64_t total_ns{0};
    std::uint32_t overruns{0};

    [[nodiscard]] std::uint32_t mean_ns() const { return runs == 0 ? 0U : static_cast<std::uint32_t>(total_ns / runs); }
    void record(std::uint32_t elapsed_ns);
};

class FrameObserver {
public:
    virtual void on_rate_group_complete(std::uint8_t rate_group, std::uint64_t now_us) = 0;
    virtual void on_frame_complete(std::uint64_t now_us) = 0;

protected:
    ~FrameObserver() = default;
};

class CyclicExecutive {
public:
    static constexpr std::size_t kMaxTasks = 16;
    static constexpr std::size_t kMaxRateGroups = 4;

    CyclicExecutive(const Clock& clock, EventLog& events, std::uint32_t base_period_us);

    [[nodiscard]] Result<std::uint8_t> add_rate_group(const RateGroupConfig& config);
    [[nodiscard]] Status add_task(const TaskConfig& config);
    void set_observer(FrameObserver* observer) { observer_ = observer; }

    void run_frame();

    void skip_ticks(std::uint32_t count);

    [[nodiscard]] std::uint32_t base_period_us() const { return base_period_us_; }
    [[nodiscard]] std::uint64_t now_us() const { return clock_.now_us(); }
    [[nodiscard]] std::uint64_t tick() const { return tick_; }
    [[nodiscard]] std::size_t task_count() const { return tasks_.size(); }
    [[nodiscard]] const TaskConfig& task(std::size_t index) const { return tasks_[index]; }
    [[nodiscard]] const ExecStats& task_stats(std::size_t index) const { return stats_[index]; }
    [[nodiscard]] const ExecStats& frame_stats() const { return frame_stats_; }
    [[nodiscard]] std::uint32_t ticks_skipped() const { return ticks_skipped_; }

    [[nodiscard]] std::uint32_t rate_group_period_us(std::uint8_t rate_group) const;
    [[nodiscard]] std::size_t rate_group_count() const { return groups_.size(); }

private:
    const Clock& clock_;
    EventLog& events_;
    std::uint32_t base_period_us_;
    FrameObserver* observer_{nullptr};
    StaticVector<RateGroupConfig, kMaxRateGroups> groups_{};
    StaticVector<TaskConfig, kMaxTasks> tasks_{};
    std::array<ExecStats, kMaxTasks> stats_{};
    ExecStats frame_stats_{};
    std::uint64_t tick_{0};
    std::uint32_t ticks_skipped_{0};
};

}

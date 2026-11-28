#pragma once

#include <array>
#include <cstdint>

#include "fsw/core/math.hpp"
#include "fsw/gnc/spacecraft.hpp"
#include "fsw/hal/devices.hpp"

namespace fsw::gnc {

struct GyroUnitStatus {
    Vec3 rate_rps{};
    std::uint32_t sample_count{0};
    std::uint32_t frozen_samples{0};
    bool fresh{false};
    bool healthy{true};
};

class GyroManager {
public:
    explicit GyroManager(const std::array<hal::Gyro*, kGyroCount>& gyros) : gyros_(gyros) {}

    void sample(double dt_s);

    [[nodiscard]] const GyroUnitStatus& unit(std::size_t index) const { return units_[index]; }
    [[nodiscard]] std::uint8_t selected() const { return selected_; }
    [[nodiscard]] bool available() const { return units_[selected_].healthy; }
    [[nodiscard]] const Vec3& rate_rps() const { return units_[selected_].rate_rps; }
    [[nodiscard]] bool fresh() const { return units_[selected_].fresh; }
    [[nodiscard]] double disagreement_rps() const { return disagreement_rps_; }
    [[nodiscard]] bool both_fresh() const { return units_[0].fresh && units_[1].fresh; }

    void select(std::uint8_t index) { selected_ = index < kGyroCount ? index : selected_; }
    void set_healthy(std::size_t index, bool healthy) { units_[index].healthy = healthy; }

private:
    static constexpr double kDisagreementTimeConstantS = 1.0;

    std::array<hal::Gyro*, kGyroCount> gyros_;
    std::array<GyroUnitStatus, kGyroCount> units_{};
    std::array<std::uint32_t, kGyroCount> last_device_counter_{};
    std::array<bool, kGyroCount> primed_{};
    std::uint8_t selected_{0};
    double disagreement_rps_{0.0};
};

}

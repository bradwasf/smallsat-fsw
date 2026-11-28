#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

#include "fsw/core/clock.hpp"
#include "fsw/hal/devices.hpp"
#include "sim/plant.hpp"
#include "sim/rng.hpp"

namespace sil {

enum class SensorFault : std::uint8_t {
    kNone,
    kStuck,
    kDropout,
    kNoiseBurst,
    kBiasJump,
};

bool parse_sensor_fault(const std::string& text, SensorFault& fault);

class SimGyro final : public fsw::hal::Gyro {
public:
    SimGyro(const sim::Plant& plant, std::size_t unit, fsw::SimClock& clock, std::uint64_t seed)
        : plant_(plant), unit_(unit), clock_(clock), rng_(seed) {}

    fsw::Result<fsw::hal::GyroSample> read() override;

    void set_fault(SensorFault fault);
    void stall_next_read_us(std::uint64_t duration_us) { stall_us_ = duration_us; }

    static constexpr double kNoiseBurstSigmaRps = 2.0 * fsw::kDegToRad;
    static constexpr double kBiasJumpRps = 0.5 * fsw::kDegToRad;

private:
    const sim::Plant& plant_;
    std::size_t unit_;
    fsw::SimClock& clock_;
    sim::Rng rng_;
    SensorFault fault_{SensorFault::kNone};
    fsw::Vec3 stuck_value_{};
    std::uint64_t stall_us_{0};
};

class SimMagnetometer final : public fsw::hal::Magnetometer {
public:
    explicit SimMagnetometer(const sim::Plant& plant) : plant_(plant) {}
    fsw::Result<fsw::Vec3> read_field_t() override;
    void set_fault(SensorFault fault);

private:
    const sim::Plant& plant_;
    SensorFault fault_{SensorFault::kNone};
    fsw::Vec3 stuck_value_{};
};

class SimSunSensor final : public fsw::hal::SunSensor {
public:
    SimSunSensor(const sim::Plant& plant, std::size_t head) : plant_(plant), head_(head) {}
    fsw::Result<double> read_intensity() override;
    void set_fault(SensorFault fault);

private:
    const sim::Plant& plant_;
    std::size_t head_;
    SensorFault fault_{SensorFault::kNone};
    double stuck_value_{0.0};
};

class SimStarTracker final : public fsw::hal::StarTracker {
public:
    explicit SimStarTracker(const sim::Plant& plant) : plant_(plant) {}
    fsw::Result<fsw::hal::StarTrackerSample> read() override;
    void set_fault(SensorFault fault) { fault_ = fault; }

private:
    const sim::Plant& plant_;
    SensorFault fault_{SensorFault::kNone};
};

class SimReactionWheel final : public fsw::hal::ReactionWheel {
public:
    SimReactionWheel(sim::Plant& plant, std::size_t wheel) : plant_(plant), wheel_(wheel) {}
    fsw::Status command_torque_nm(double torque_nm) override {
        plant_.command_wheel_torque(wheel_, torque_nm);
        return fsw::kOk;
    }
    fsw::Result<double> read_speed_rps() override { return plant_.tachometer_rps(wheel_); }

private:
    sim::Plant& plant_;
    std::size_t wheel_;
};

class SimMagnetorquer final : public fsw::hal::Magnetorquer {
public:
    SimMagnetorquer(sim::Plant& plant, std::size_t axis) : plant_(plant), axis_(axis) {}
    fsw::Status command_dipole_am2(double dipole_am2) override {
        plant_.command_dipole(axis_, dipole_am2);
        return fsw::kOk;
    }

private:
    sim::Plant& plant_;
    std::size_t axis_;
};

class SimWatchdogTimer final : public fsw::hal::WatchdogTimer {
public:
    SimWatchdogTimer(const fsw::Clock& clock, std::uint64_t timeout_us)
        : clock_(clock), timeout_us_(timeout_us), last_pet_us_(clock.now_us()) {}

    void pet() override {
        check();
        last_pet_us_ = clock_.now_us();
    }
    [[nodiscard]] bool expired() {
        check();
        return expired_;
    }
    void restart() {
        expired_ = false;
        last_pet_us_ = clock_.now_us();
    }

private:
    void check() {
        if (clock_.now_us() - last_pet_us_ > timeout_us_) {
            expired_ = true;
        }
    }

    const fsw::Clock& clock_;
    std::uint64_t timeout_us_;
    std::uint64_t last_pet_us_;
    bool expired_{false};
};

class SimNvm final : public fsw::hal::NonVolatileMemory {
public:
    SimNvm() { bytes_.fill(0xFF); }
    [[nodiscard]] std::size_t size() const override { return bytes_.size(); }
    [[nodiscard]] fsw::Status read(std::size_t offset, std::span<std::uint8_t> out) override {
        if (offset > bytes_.size() || out.size() > bytes_.size() - offset) {
            return fsw::Error::kOutOfRange;
        }
        std::memcpy(out.data(), bytes_.data() + offset, out.size());
        return fsw::kOk;
    }
    [[nodiscard]] fsw::Status write(std::size_t offset, std::span<const std::uint8_t> data) override {
        if (offset > bytes_.size() || data.size() > bytes_.size() - offset) {
            return fsw::Error::kOutOfRange;
        }
        std::memcpy(bytes_.data() + offset, data.data(), data.size());
        return fsw::kOk;
    }
    void flip_bit(std::size_t offset, unsigned bit) {
        bytes_[offset % bytes_.size()] ^= static_cast<std::uint8_t>(1U << (bit % 8U));
    }

private:
    std::array<std::uint8_t, 1024> bytes_{};
};

}

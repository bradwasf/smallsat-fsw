#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/math.hpp"
#include "fsw/core/result.hpp"

namespace fsw::hal {

struct GyroSample {
    Vec3 rate_rps{};
    std::uint32_t sample_counter{0};
};

class Gyro {
public:
    [[nodiscard]] virtual Result<GyroSample> read() = 0;

protected:
    ~Gyro() = default;
};

class Magnetometer {
public:
    [[nodiscard]] virtual Result<Vec3> read_field_t() = 0;

protected:
    ~Magnetometer() = default;
};

class SunSensor {
public:
    [[nodiscard]] virtual Result<double> read_intensity() = 0;

protected:
    ~SunSensor() = default;
};

struct StarTrackerSample {
    Quat q_body_to_inertial{};
    std::uint32_t sample_counter{0};
};

class StarTracker {
public:
    [[nodiscard]] virtual Result<StarTrackerSample> read() = 0;

protected:
    ~StarTracker() = default;
};

class ReactionWheel {
public:
    virtual Status command_torque_nm(double torque_nm) = 0;
    [[nodiscard]] virtual Result<double> read_speed_rps() = 0;

protected:
    ~ReactionWheel() = default;
};

class Magnetorquer {
public:
    virtual Status command_dipole_am2(double dipole_am2) = 0;

protected:
    ~Magnetorquer() = default;
};

class WatchdogTimer {
public:
    virtual void pet() = 0;

protected:
    ~WatchdogTimer() = default;
};

class NonVolatileMemory {
public:
    [[nodiscard]] virtual std::size_t size() const = 0;
    [[nodiscard]] virtual Status read(std::size_t offset, std::span<std::uint8_t> out) = 0;
    [[nodiscard]] virtual Status write(std::size_t offset, std::span<const std::uint8_t> data) = 0;

protected:
    ~NonVolatileMemory() = default;
};

}

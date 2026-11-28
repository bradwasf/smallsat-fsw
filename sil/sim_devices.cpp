#include "sil/sim_devices.hpp"

namespace sil {

bool parse_sensor_fault(const std::string& text, SensorFault& fault) {
    if (text == "clear") {
        fault = SensorFault::kNone;
    } else if (text == "stuck") {
        fault = SensorFault::kStuck;
    } else if (text == "dropout") {
        fault = SensorFault::kDropout;
    } else if (text == "noise") {
        fault = SensorFault::kNoiseBurst;
    } else if (text == "bias") {
        fault = SensorFault::kBiasJump;
    } else {
        return false;
    }
    return true;
}

void SimGyro::set_fault(SensorFault fault) {
    fault_ = fault;
    stuck_value_ = plant_.gyro(unit_).rate_rps;
}

fsw::Result<fsw::hal::GyroSample> SimGyro::read() {
    if (stall_us_ != 0) {
        clock_.advance_us(stall_us_);
        stall_us_ = 0;
    }
    const sim::GyroOutput& truth = plant_.gyro(unit_);
    switch (fault_) {
        case SensorFault::kDropout:
            return fsw::Error::kTimeout;
        case SensorFault::kStuck:
            return fsw::hal::GyroSample{stuck_value_, truth.counter};
        case SensorFault::kNoiseBurst:
            return fsw::hal::GyroSample{truth.rate_rps + rng_.normal3(kNoiseBurstSigmaRps), truth.counter};
        case SensorFault::kBiasJump:
            return fsw::hal::GyroSample{truth.rate_rps + fsw::Vec3{kBiasJumpRps, -kBiasJumpRps, kBiasJumpRps},
                                        truth.counter};
        case SensorFault::kNone:
            break;
    }
    return fsw::hal::GyroSample{truth.rate_rps, truth.counter};
}

void SimMagnetometer::set_fault(SensorFault fault) {
    fault_ = fault;
    stuck_value_ = plant_.magnetometer_t();
}

fsw::Result<fsw::Vec3> SimMagnetometer::read_field_t() {
    switch (fault_) {
        case SensorFault::kDropout:
            return fsw::Error::kTimeout;
        case SensorFault::kStuck:
            return stuck_value_;
        case SensorFault::kBiasJump:
            return plant_.magnetometer_t() + fsw::Vec3{5.0e-6, 5.0e-6, 5.0e-6};
        case SensorFault::kNoiseBurst:
        case SensorFault::kNone:
            break;
    }
    return plant_.magnetometer_t();
}

void SimSunSensor::set_fault(SensorFault fault) {
    fault_ = fault;
    stuck_value_ = plant_.sun_sensor(head_);
}

fsw::Result<double> SimSunSensor::read_intensity() {
    switch (fault_) {
        case SensorFault::kDropout:
            return fsw::Error::kTimeout;
        case SensorFault::kStuck:
            return stuck_value_;
        case SensorFault::kNoiseBurst:
        case SensorFault::kBiasJump:
        case SensorFault::kNone:
            break;
    }
    return plant_.sun_sensor(head_);
}

fsw::Result<fsw::hal::StarTrackerSample> SimStarTracker::read() {
    const sim::StarTrackerOutput& truth = plant_.star_tracker();
    if (fault_ == SensorFault::kDropout || !truth.valid) {
        return fsw::Error::kNotReady;
    }
    return fsw::hal::StarTrackerSample{truth.q_body_to_inertial, truth.counter};
}

}

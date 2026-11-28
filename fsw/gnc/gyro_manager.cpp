#include "fsw/gnc/gyro_manager.hpp"

namespace fsw::gnc {

void GyroManager::sample(double dt_s) {
    for (std::size_t i = 0; i < kGyroCount; ++i) {
        GyroUnitStatus& unit = units_[i];
        const Result<hal::GyroSample> reading = gyros_[i]->read();
        const bool is_new = reading.ok() && (!primed_[i] || reading.value().sample_counter != last_device_counter_[i]);
        unit.fresh = is_new;
        if (!is_new) {
            continue;
        }
        const Vec3& rate = reading.value().rate_rps;
        const bool identical =
            primed_[i] && rate.x == unit.rate_rps.x && rate.y == unit.rate_rps.y && rate.z == unit.rate_rps.z;
        unit.frozen_samples = identical ? unit.frozen_samples + 1U : 0U;
        unit.rate_rps = rate;
        ++unit.sample_count;
        last_device_counter_[i] = reading.value().sample_counter;
        primed_[i] = true;
    }
    if (both_fresh()) {
        const double difference = norm(units_[0].rate_rps - units_[1].rate_rps);
        const double alpha = dt_s / (kDisagreementTimeConstantS + dt_s);
        disagreement_rps_ += (difference - disagreement_rps_) * alpha;
    }
}

}

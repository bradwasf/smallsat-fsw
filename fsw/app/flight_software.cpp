#include "fsw/app/flight_software.hpp"

#include <cmath>
#include <limits>

#include "fsw/core/byte_io.hpp"
#include "fsw/core/crc.hpp"
#include "fsw/dict/events.hpp"
#include "fsw/dict/params.hpp"
#include "fsw/dict/telemetry.hpp"
#include "fsw/gnc/geomag.hpp"

namespace fsw::app {

namespace {

namespace param = dict::param;
using dict::AckReason;
using dict::AckStage;
using dict::FaultId;
using dict::Mode;
using dict::MonitorId;
using dict::TaskId;

constexpr std::size_t kUplinkBytesPerTick = 64;
constexpr std::size_t kCommandsPerCycle = 4;
constexpr std::size_t kAckReserve = 12;
constexpr double kFrozenSampleLimit = 20.0;
constexpr double kSunValidThreshold = 0.25;
constexpr std::uint32_t kVectorUpdateDivisor = 10;
constexpr std::uint32_t kMaxConsecutiveRejections = 30;
constexpr std::uint32_t kMaxStarTrackerRejections = 10;
constexpr double kConvergedSigmaRad = 1.0 * kDegToRad;
constexpr double kTriadSigmaRad = 10.0 * kDegToRad;
constexpr double kStarTrackerInitSigmaRad = 0.2 * kDegToRad;
constexpr double kInitialBiasSigmaRps = 0.2 * kDegToRad;
constexpr double kGyroSwitchAttitudeSigmaRad = 1.0 * kDegToRad;
constexpr double kArcsecToRad = kDegToRad / 3600.0;
constexpr std::uint64_t kPointingSettleUs = 600'000'000U;

constexpr std::uint32_t safe_fault_mask() {
    std::uint32_t mask = 0;
    for (const FaultResponseConfig& row : kResponseTable) {
        if (row.response == dict::FdirResponse::kEnterSafe) {
            mask |= fault_bit(row.fault);
        }
    }
    return mask;
}
constexpr std::uint32_t kSafeFaultMask = safe_fault_mask();

[[nodiscard]] constexpr MonitorId gyro_monitor(std::size_t unit, std::size_t offset) {
    return static_cast<MonitorId>(unit * 3U + offset);
}

[[nodiscard]] Vec3 scale_each(const Vec3& a, const Vec3& b) {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}

template <std::size_t N>
[[nodiscard]] std::array<float, N> to_f32(const std::array<double, N>& in) {
    std::array<float, N> out{};
    for (std::size_t i = 0; i < N; ++i) {
        out[i] = static_cast<float>(in[i]);
    }
    return out;
}
[[nodiscard]] std::array<float, 3> to_f32(const Vec3& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}
[[nodiscard]] std::array<float, 4> to_f32(const Quat& q) {
    return {static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
}

[[nodiscard]] std::uint16_t saturate_u16(std::uint32_t value) {
    return value > 0xFFFFU ? std::uint16_t{0xFFFF} : static_cast<std::uint16_t>(value);
}

}

gnc::OrbitState default_orbit_state() {
    const double speed = std::sqrt(gnc::kEarthMuM3S2 / kDefaultOrbitRadiusM);
    return {{kDefaultOrbitRadiusM, 0.0, 0.0},
            {0.0, speed * std::cos(kDefaultInclinationRad), speed * std::sin(kDefaultInclinationRad)}};
}

FlightSoftware::FlightSoftware(const Clock& clock, const Clock& cpu_clock, Link& link, const Devices& devices,
                               dict::ResetCause reset_cause)
    : clock_(clock),
      link_(link),
      devices_(devices),
      reset_cause_(reset_cause),
      events_(clock),
      bus_(clock),
      executive_(cpu_clock, events_, kBasePeriodUs),
      watchdog_(events_, *devices.watchdog_timer),
      mode_manager_(clock, events_, *this),
      fdir_(events_, *this),
      telemetry_(clock, link),
      gyros_(devices.gyros) {
    load_boot_record();
    load_parameters();
    orbit_.set_state(default_orbit_state(), 0.0);
    register_tasks();
    register_telemetry();
    dict::event::boot(events_, static_cast<std::uint32_t>(reset_cause_), boot_count_);
}

void FlightSoftware::register_tasks() {
    const std::uint8_t fast = executive_.add_rate_group({1, 0}).value();
    const std::uint8_t medium = executive_.add_rate_group({kMediumDivisor, kMediumOffset}).value();
    const std::uint8_t slow = executive_.add_rate_group({kSlowDivisor, kSlowOffset}).value();

    struct Entry {
        TaskId id;
        std::uint8_t group;
        TaskFunction function;
        std::uint32_t budget_us;
    };
    const std::array<Entry, dict::kTaskIdCount> entries{{
        {TaskId::kGyroAcquire, fast, &task<&FlightSoftware::task_gyro_acquire>, kFastTaskBudgetUs},
        {TaskId::kAttitudePropagate, fast, &task<&FlightSoftware::task_attitude_propagate>, kFastTaskBudgetUs},
        {TaskId::kUplinkPoll, fast, &task<&FlightSoftware::task_uplink_poll>, kFastTaskBudgetUs},
        {TaskId::kSensorAcquire, medium, &task<&FlightSoftware::task_sensor_acquire>, kMediumTaskBudgetUs},
        {TaskId::kEphemeris, medium, &task<&FlightSoftware::task_ephemeris>, kMediumTaskBudgetUs},
        {TaskId::kAttitudeUpdate, medium, &task<&FlightSoftware::task_attitude_update>, kMediumTaskBudgetUs},
        {TaskId::kFdir, medium, &task<&FlightSoftware::task_fdir>, kMediumTaskBudgetUs},
        {TaskId::kCommandExec, medium, &task<&FlightSoftware::task_command_exec>, kMediumTaskBudgetUs},
        {TaskId::kModeManager, medium, &task<&FlightSoftware::task_mode_manager>, kMediumTaskBudgetUs},
        {TaskId::kControl, medium, &task<&FlightSoftware::task_control>, kMediumTaskBudgetUs},
        {TaskId::kTelemetry, medium, &task<&FlightSoftware::task_telemetry>, kMediumTaskBudgetUs},
        {TaskId::kHousekeeping, slow, &task<&FlightSoftware::task_housekeeping>, kSlowTaskBudgetUs},
    }};
    for (const Entry& entry : entries) {
        static_cast<void>(executive_.add_task(
            {static_cast<std::uint8_t>(entry.id), entry.group, entry.function, this, entry.budget_us}));
    }

    const std::uint64_t now_us = executive_.now_us();
    watchdog_.watch(fast, kFastWatchdogUs, now_us);
    watchdog_.watch(medium, kMediumWatchdogUs, now_us);
    watchdog_.watch(slow, kSlowWatchdogUs, now_us);
    executive_.set_observer(&watchdog_);
}

void FlightSoftware::register_telemetry() {
    for (const dict::TelemetryDescriptor& descriptor : dict::kTelemetry) {
        PacketProducer fill = nullptr;
        switch (descriptor.apid) {
            case dict::tlm::HkSystem::kApid:
                fill = &producer<&FlightSoftware::fill_hk_system>;
                break;
            case dict::tlm::AdcsState::kApid:
                fill = &producer<&FlightSoftware::fill_adcs_state>;
                break;
            case dict::tlm::AdcsAct::kApid:
                fill = &producer<&FlightSoftware::fill_adcs_act>;
                break;
            case dict::tlm::SchedStats::kApid:
                fill = &producer<&FlightSoftware::fill_sched_stats>;
                break;
            default:
                break;
        }
        static_cast<void>(telemetry_.add_packet(descriptor, fill, this));
    }
}

void FlightSoftware::load_boot_record() {
    std::array<std::uint8_t, kNvmBootRecordSize> record{};
    std::uint32_t previous = 0;
    if (devices_.nvm->read(kNvmBootRecordOffset, record).ok()) {
        ByteReader reader{record};
        const std::uint32_t magic = reader.get_u32();
        const std::uint32_t count = reader.get_u32();
        const std::uint32_t crc = reader.get_u32();
        if (magic == kBootRecordMagic && crc == crc32(std::span{record}.first(8))) {
            previous = count;
        }
    }
    boot_count_ = saturate_u16(previous + 1U);

    ByteWriter writer{record};
    writer.put_u32(kBootRecordMagic);
    writer.put_u32(boot_count_);
    writer.put_u32(crc32(std::span{record}.first(8)));
    static_cast<void>(devices_.nvm->write(kNvmBootRecordOffset, record));
}

void FlightSoftware::load_parameters() {
    std::array<std::uint8_t, ParamTable::kImageSize> image{};
    Status status = devices_.nvm->read(kNvmParamImageOffset, image);
    if (status.ok()) {
        status = params_.load_image(image);
    }
    if (status.ok()) {
        dict::event::param_image_loaded(events_, params_.crc());
    } else if (status.error() != Error::kMalformed) {
        dict::event::param_image_invalid(events_, static_cast<std::uint32_t>(status.error()));
        fdir_.raise(FaultId::kParamImageInvalid, false);
    }
    param_crc_ = params_.crc();
}

void FlightSoftware::task_gyro_acquire() {
    gyros_.sample(kFastPeriodS);
    bus_.publish(GyroData{gyros_.rate_rps(), gyros_.available(), gyros_.selected()});

    const double jump_limit_dps = static_cast<double>(params_.get(param::kGyroJumpLimitDps));
    std::array<MonitorSample, 3 * gnc::kGyroCount + 1> samples{};
    std::size_t count = 0;
    for (std::size_t unit = 0; unit < gnc::kGyroCount; ++unit) {
        const gnc::GyroUnitStatus& status = gyros_.unit(unit);
        samples[count++] = {gyro_monitor(unit, 0), 0.0, 0.0, status.sample_count, true};
        samples[count++] = {gyro_monitor(unit, 1), static_cast<double>(status.frozen_samples), kFrozenSampleLimit, 0,
                            true};
        samples[count++] = {gyro_monitor(unit, 2), norm(status.rate_rps) * kRadToDeg, jump_limit_dps, 0, status.fresh};
    }
    samples[count++] = {MonitorId::kGyroDisagree, gyros_.disagreement_rps() * kRadToDeg,
                        static_cast<double>(params_.get(param::kGyroDisagreeLimitDps)), 0,
                        gyros_.both_fresh() && gyros_.unit(0).healthy && gyros_.unit(1).healthy};
    fdir_.evaluate(samples, responses_enabled());

    if (gyro_both_failed_pending_) {
        gyro_both_failed_pending_ = false;
        fdir_.raise(FaultId::kGyroBothFailed, responses_enabled());
    }
}

void FlightSoftware::task_attitude_propagate() {
    const GyroData& gyro = bus_.latest<GyroData>();
    if (!gyro.available) {
        return;
    }
    const gnc::MekfNoise noise{static_cast<double>(params_.get(param::kMekfSigmaArw)),
                               static_cast<double>(params_.get(param::kMekfSigmaRrw))};
    mekf_.propagate(gyro.rate_rps, kFastPeriodS, noise);
    rate_sum_rps_ += gyro.rate_rps;
    ++rate_samples_;
}

void FlightSoftware::task_uplink_poll() {
    std::array<std::uint8_t, kUplinkBytesPerTick> buffer{};
    const std::size_t received = link_.receive(buffer);
    for (std::size_t i = 0; i < received; ++i) {
        if (!deframer_.push(buffer[i])) {
            continue;
        }
        ValidatedCommand command{};
        CommandVerdict verdict = validate_command_packet(deframer_.frame(), mode_manager_.mode(), command);
        if (verdict.accepted() && !command_queue_.push(command).ok()) {
            verdict.reason = AckReason::kQueueFull;
        }
        command_counters_.last_opcode = verdict.opcode;
        command_counters_.last_reason = verdict.reason;
        if (verdict.accepted()) {
            ++command_counters_.accepted;
            send_ack(verdict.opcode, verdict.sequence_count, AckStage::kAccepted, AckReason::kOk);
        } else {
            ++command_counters_.rejected;
            dict::event::cmd_rejected(events_, verdict.opcode, static_cast<std::uint32_t>(verdict.reason));
            send_ack(verdict.opcode, verdict.sequence_count, AckStage::kRejected, verdict.reason);
        }
    }
}

void FlightSoftware::task_sensor_acquire() {
    MagData mag{};
    const Result<Vec3> field = devices_.magnetometer->read_field_t();
    if (field.ok()) {
        ++mag_sample_count_;
        mag.field_body_t = field.value();
        mag.valid = true;
    }
    mag.sample_count = mag_sample_count_;
    bus_.publish(mag);

    SunData sun{};
    Vec3 sum{};
    for (std::size_t i = 0; i < gnc::kSunSensorCount; ++i) {
        const Result<double> intensity = devices_.sun_sensors[i]->read_intensity();
        if (intensity.ok()) {
            sum += gnc::kSunSensorAxesBody[i] * intensity.value();
        }
    }
    if (norm(sum) > kSunValidThreshold) {
        sun.sun_body = normalized(sum);
        sun.valid = true;
    }
    bus_.publish(sun);

    StarTrackerData tracker{};
    const Result<hal::StarTrackerSample> solution = devices_.star_tracker->read();
    if (solution.ok() && (!star_tracker_primed_ || solution.value().sample_counter != star_tracker_counter_)) {
        star_tracker_counter_ = solution.value().sample_counter;
        star_tracker_primed_ = true;
        tracker.q_body_to_inertial = solution.value().q_body_to_inertial;
        tracker.fresh = true;
    }
    bus_.publish(tracker);

    WheelData wheels = bus_.latest<WheelData>();
    for (std::size_t i = 0; i < gnc::kWheelCount; ++i) {
        const Result<double> speed = devices_.wheels[i]->read_speed_rps();
        if (speed.ok()) {
            wheels.speed_rps[i] = speed.value();
        }
    }
    bus_.publish(wheels);
}

void FlightSoftware::task_ephemeris() {
    EphemerisData ephemeris{};
    const double now_s = time_s();
    ephemeris.valid = orbit_.advance_to(now_s);
    if (ephemeris.valid) {
        ephemeris.orbit = orbit_.state_at(now_s);
        const double gmst = static_cast<double>(params_.get(param::kEpochGmstRad)) + gnc::kEarthRotationRps * now_s;
        const double sun_longitude =
            static_cast<double>(params_.get(param::kEpochSunLonRad)) + gnc::kSunMeanMotionRps * now_s;
        ephemeris.sun_eci = gnc::sun_direction_eci(sun_longitude);
        ephemeris.field_eci_t =
            gnc::ecef_to_eci(gnc::geomagnetic_field_ecef(gnc::eci_to_ecef(ephemeris.orbit.r_eci_m, gmst),
                                                         params_.get(param::kIgrfDegree)),
                             gmst);
    }
    bus_.publish(ephemeris);
}

void FlightSoftware::task_attitude_update() {
    const GyroData& gyro = bus_.latest<GyroData>();
    const MagData& mag = bus_.latest<MagData>();
    const SunData& sun = bus_.latest<SunData>();
    const StarTrackerData& tracker = bus_.latest<StarTrackerData>();
    const EphemerisData& ephemeris = bus_.latest<EphemerisData>();
    const bool use_tracker = params_.get(param::kStEnable) != 0 && tracker.fresh;

    if (rate_samples_ > 0) {
        mean_rate_rps_ = rate_sum_rps_ / static_cast<double>(rate_samples_);
    }
    rate_sum_rps_ = {};
    rate_samples_ = 0;
    ++update_cycle_;

    if (!gyro.available) {
        mekf_.reset();
    } else if (!mekf_.initialized()) {
        Quat q{};
        if (use_tracker) {
            mekf_.initialize(tracker.q_body_to_inertial, kStarTrackerInitSigmaRad, kInitialBiasSigmaRps);
            mekf_.set_bias(stored_bias_rps_[gyro.selected], kInitialBiasSigmaRps);
            dict::event::estimator_initialized(events_, 1);
        } else if (mag.valid && sun.valid && ephemeris.valid &&
                   gnc::triad(mag.field_body_t, sun.sun_body, ephemeris.field_eci_t, ephemeris.sun_eci, q)) {
            mekf_.initialize(q, kTriadSigmaRad, kInitialBiasSigmaRps);
            mekf_.set_bias(stored_bias_rps_[gyro.selected], kInitialBiasSigmaRps);
            dict::event::estimator_initialized(events_, 0);
        }
    } else {
        if (use_tracker) {
            const bool accepted = mekf_.update_attitude(
                tracker.q_body_to_inertial, static_cast<double>(params_.get(param::kMekfSigmaStArcsec)) * kArcsecToRad);
            star_tracker_rejections_ = accepted ? 0U : star_tracker_rejections_ + 1U;
            if (star_tracker_rejections_ >= kMaxStarTrackerRejections) {
                star_tracker_rejections_ = 0;
                mekf_.initialize(tracker.q_body_to_inertial, kStarTrackerInitSigmaRad, kInitialBiasSigmaRps);
                mekf_.set_bias(stored_bias_rps_[gyro.selected], kInitialBiasSigmaRps);
                dict::event::estimator_reset(events_);
                dict::event::estimator_initialized(events_, 1);
            }
        }
        if (ephemeris.valid && mag.valid && update_cycle_ % kVectorUpdateDivisor == 0) {
            mekf_.update_vector(mag.field_body_t, ephemeris.field_eci_t,
                                static_cast<double>(params_.get(param::kMekfSigmaMagDeg)) * kDegToRad);
        }
        if (ephemeris.valid && sun.valid && update_cycle_ % kVectorUpdateDivisor == kVectorUpdateDivisor / 2) {
            mekf_.update_vector(sun.sun_body, ephemeris.sun_eci,
                                static_cast<double>(params_.get(param::kMekfSigmaSunDeg)) * kDegToRad);
        }
        if (mekf_.consecutive_rejections() > kMaxConsecutiveRejections) {
            stored_bias_rps_[gyro.selected] = {};
            mekf_.reset();
            dict::event::estimator_reset(events_);
        }
    }

    AttitudeData attitude{};
    attitude.initialized = mekf_.initialized();
    if (attitude.initialized) {
        attitude.q_body_to_inertial = mekf_.attitude();
        attitude.gyro_bias_rps = mekf_.bias();
        attitude.rate_rps = mean_rate_rps_ - mekf_.bias();
        attitude.sigma_rad = mekf_.attitude_sigma();
        const Vec3& sigma = attitude.sigma_rad;
        attitude.converged = std::fmax(sigma.x, std::fmax(sigma.y, sigma.z)) < kConvergedSigmaRad;
        stored_bias_rps_[gyro.selected] = mekf_.bias();
    } else {
        attitude.rate_rps = mean_rate_rps_;
    }
    bus_.publish(attitude);
}

void FlightSoftware::task_fdir() {
    const ControlData& control = bus_.latest<ControlData>();
    const WheelData& wheels = bus_.latest<WheelData>();
    const bool wheels_in_use = wheel_mode();

    std::array<MonitorSample, gnc::kWheelCount + 4> samples{};
    std::size_t count = 0;
    samples[count++] = {MonitorId::kMagStale, 0.0, 0.0, bus_.latest<MagData>().sample_count, true};
    const double residual_limit = static_cast<double>(params_.get(param::kWheelResidualLimitRps));
    double largest_momentum = 0.0;
    for (std::size_t wheel = 0; wheel < gnc::kWheelCount; ++wheel) {
        const auto id = static_cast<MonitorId>(static_cast<std::size_t>(MonitorId::kWheel0Residual) + wheel);
        samples[count++] = {id, control.wheel_residual_rps[wheel], residual_limit, 0,
                            wheels_in_use && allocator_.is_enabled(wheel)};
        largest_momentum = std::fmax(largest_momentum, std::fabs(gnc::kWheelInertiaKgM2 * wheels.speed_rps[wheel]));
    }
    const bool pointing_settled = mode_manager_.mode() == Mode::kNominalPointing &&
                                  mode_manager_.time_in_mode_us() > kPointingSettleUs && control.reference_valid;
    samples[count++] = {MonitorId::kAttitudeError, control.attitude_error_rad * kRadToDeg,
                        static_cast<double>(params_.get(param::kAttErrLimitDeg)), 0, pointing_settled};
    samples[count++] = {MonitorId::kBodyRate, norm(mean_rate_rps_) * kRadToDeg,
                        static_cast<double>(params_.get(param::kRateLimitDps)), 0, wheels_in_use && gyros_.available()};
    samples[count++] = {MonitorId::kWheelMomentum, largest_momentum,
                        static_cast<double>(params_.get(param::kWheelMomentumLimitNms)), 0, wheels_in_use};
    fdir_.evaluate(samples, responses_enabled());
}

void FlightSoftware::task_command_exec() {
    for (std::size_t i = 0; i < kCommandsPerCycle; ++i) {
        const Result<ValidatedCommand> command = command_queue_.pop();
        if (!command.ok()) {
            break;
        }
        execute(command.value().opcode, command.value().sequence_count, command.value().arg_bytes());
    }
    run_sequencer();
}

void FlightSoftware::execute(std::uint16_t opcode, std::uint16_t sequence_count, std::span<const std::uint8_t> args) {
    const AckReason reason = dict::dispatch(*this, opcode, args);
    command_counters_.last_opcode = opcode;
    command_counters_.last_reason = reason;
    if (reason == AckReason::kOk) {
        ++command_counters_.completed;
        send_ack(opcode, sequence_count, AckStage::kCompleted, reason);
    } else {
        ++command_counters_.failed;
        send_ack(opcode, sequence_count, AckStage::kFailed, reason);
    }
}

void FlightSoftware::run_sequencer() {
    for (std::size_t i = 0; i < kCommandsPerCycle; ++i) {
        const std::uint8_t index = sequencer_.next_index();
        const Result<SequenceEntry> entry = sequencer_.poll(clock_.now_us());
        if (!entry.ok()) {
            break;
        }
        const auto ack_sequence = static_cast<std::uint16_t>(CommandSequencer::kAckSequenceBase + index);
        const AckReason verdict =
            validate_stored_command(entry.value().opcode, entry.value().arg_bytes(), mode_manager_.mode());
        if (verdict != AckReason::kOk) {
            ++command_counters_.rejected;
            dict::event::cmd_rejected(events_, entry.value().opcode, static_cast<std::uint32_t>(verdict));
            send_ack(entry.value().opcode, ack_sequence, AckStage::kRejected, verdict);
            dict::event::seq_aborted(events_, sequencer_.abort());
            return;
        }
        dict::event::seq_dispatched(events_, index, entry.value().opcode);
        execute(entry.value().opcode, ack_sequence, entry.value().arg_bytes());
    }
    if (sequencer_.take_completed()) {
        dict::event::seq_complete(events_, sequencer_.count());
    }
}

void FlightSoftware::task_mode_manager() {
    const double exit_rate_rps = static_cast<double>(params_.get(param::kDetumbleExitRateDps)) * kDegToRad;
    const auto hold_us = static_cast<std::uint64_t>(static_cast<double>(params_.get(param::kDetumbleExitHoldS)) * 1e6);
    if (gyros_.available() && norm(mean_rate_rps_) < exit_rate_rps) {
        if (!rate_low_) {
            rate_low_ = true;
            rate_low_since_us_ = clock_.now_us();
        }
        detumbled_ = clock_.now_us() - rate_low_since_us_ >= hold_us;
    } else {
        rate_low_ = false;
        detumbled_ = false;
    }

    const ModeContext context = mode_context();
    for (std::size_t i = 0; i < 4; ++i) {
        const Result<ModeRequest> request = bus_.receive<ModeRequest>();
        if (!request.ok()) {
            break;
        }
        mode_manager_.request(request.value().target, request.value().reason, context);
    }
    const Mode before = mode_manager_.mode();
    if (mode_manager_.run_autonomous(context) == ModeResult::kChanged && before == Mode::kDetumble) {
        dict::event::detumble_complete(events_, static_cast<std::uint32_t>(norm(mean_rate_rps_) * kRadToDeg * 1000.0));
    }
}

void FlightSoftware::task_control() {
    const Mode mode = mode_manager_.mode();
    const GyroData& gyro = bus_.latest<GyroData>();
    const MagData& mag = bus_.latest<MagData>();
    const SunData& sun = bus_.latest<SunData>();
    const WheelData& wheels = bus_.latest<WheelData>();
    const AttitudeData& attitude = bus_.latest<AttitudeData>();
    const EphemerisData& ephemeris = bus_.latest<EphemerisData>();

    ControlData out{};
    out.q_ref = attitude.q_body_to_inertial;
    out.wheel_momentum_nms = gnc::wheel_momentum_body(wheels.speed_rps);
    const Vec3& rate = attitude.rate_rps;
    const Vec3 gyroscopic = cross(rate, scale_each(gnc::kInertiaKgM2, rate) + out.wheel_momentum_nms);

    Vec3 dipole{};
    bool use_wheels = false;
    switch (mode) {
        case Mode::kBoot:
            break;
        case Mode::kDetumble:
        case Mode::kSafe:
            if (mag.valid) {
                dipole = bdot_.update(mag.field_body_t, kControlPeriodS,
                                      static_cast<double>(params_.get(param::kBdotGain)), gnc::kMtqMaxDipoleAm2);
            } else {
                bdot_.reset();
            }
            break;
        case Mode::kSunSafe:
            if (gyro.available) {
                use_wheels = true;
                out.body_torque_nm = gnc::sun_pointing_torque(sun.sun_body, sun.valid, rate, gnc::kSunAxisBody,
                                                              gnc::kInertiaKgM2, sun_gains()) +
                                     gyroscopic;
            }
            break;
        case Mode::kNominalPointing:
            if (gyro.available) {
                use_wheels = true;
                Vec3 rate_ref{};
                if (target_inertial_) {
                    out.q_ref = inertial_target_;
                    out.reference_valid = attitude.initialized;
                } else if (ephemeris.valid) {
                    const gnc::NadirReference nadir = gnc::nadir_reference(ephemeris.orbit);
                    out.q_ref = nadir.q_ref;
                    rate_ref = nadir.rate_ref_rps;
                    out.reference_valid = nadir.valid && attitude.initialized;
                }
                if (out.reference_valid) {
                    const gnc::PointingCommand command =
                        pointing_.update(attitude.q_body_to_inertial, out.q_ref, rate, rate_ref, out.wheel_momentum_nms,
                                         gnc::kInertiaKgM2, pointing_gains(),
                                         static_cast<double>(params_.get(param::kPointIntegralGain)), kControlPeriodS);
                    out.body_torque_nm = command.torque_nm;
                    out.attitude_error_rad = command.error_rad;
                } else {
                    out.body_torque_nm =
                        gnc::sun_pointing_torque({}, false, rate, gnc::kSunAxisBody, gnc::kInertiaKgM2, sun_gains()) +
                        gyroscopic;
                }
            }
            break;
    }

    if (use_wheels) {
        const gnc::WheelAllocator::Result allocation = allocator_.allocate(
            out.body_torque_nm, wheels.speed_rps, static_cast<double>(params_.get(param::kWheelBiasRps)),
            static_cast<double>(params_.get(param::kWheelNullGain)), gnc::kWheelMaxTorqueNm);
        out.wheel_torque_nm = allocation.motor_torque_nm;
        out.torque_saturated = allocation.saturated;
        if (params_.get(param::kDumpEnable) != 0 && mag.valid) {
            dipole =
                gnc::momentum_dump_dipole(out.wheel_momentum_nms, mag.field_body_t,
                                          static_cast<double>(params_.get(param::kDumpGain)), gnc::kMtqMaxDipoleAm2);
            out.dumping = true;
        }
    }
    for (std::size_t wheel = 0; wheel < gnc::kWheelCount; ++wheel) {
        if (use_wheels && allocator_.is_enabled(wheel)) {
            out.wheel_residual_rps[wheel] =
                wheel_observers_[wheel].update(out.wheel_torque_nm[wheel], wheels.speed_rps[wheel], kControlPeriodS);
        } else {
            wheel_observers_[wheel].reset();
        }
    }
    out.dipole_am2 = dipole;
    command_actuators(out.wheel_torque_nm, dipole);
    bus_.publish(out);
}

void FlightSoftware::task_telemetry() {
    drain_events();
    telemetry_.run_cycle(params_.get(param::kTlmBudgetBps) / 8U / 10U);
}

void FlightSoftware::task_housekeeping() {
    param_crc_ = params_.crc();
}

void FlightSoftware::command_actuators(const std::array<double, gnc::kWheelCount>& wheel_torque_nm,
                                       const Vec3& dipole_am2) {
    for (std::size_t wheel = 0; wheel < gnc::kWheelCount; ++wheel) {
        static_cast<void>(devices_.wheels[wheel]->command_torque_nm(wheel_torque_nm[wheel]));
    }
    for (std::size_t axis = 0; axis < 3; ++axis) {
        static_cast<void>(devices_.magnetorquers[axis]->command_dipole_am2(dipole_am2[axis]));
    }
}

void FlightSoftware::send_ack(std::uint16_t opcode, std::uint16_t sequence_count, AckStage stage, AckReason reason) {
    dict::tlm::CmdAck ack{};
    ack.opcode = opcode;
    ack.sequence = sequence_count;
    ack.stage = static_cast<std::uint8_t>(stage);
    ack.reason = static_cast<std::uint8_t>(reason);
    std::array<std::uint8_t, dict::tlm::CmdAck::kSize> payload{};
    ByteWriter writer{payload};
    ack.encode(writer);
    static_cast<void>(telemetry_.queue_async(dict::tlm::CmdAck::kApid, payload));
}

void FlightSoftware::drain_events() {
    for (std::size_t i = 0; i < EventLog::kCapacity && telemetry_.async_free() > kAckReserve; ++i) {
        const Result<EventRecord> record = events_.pop();
        if (!record.ok()) {
            break;
        }
        dict::tlm::Event packet{};
        packet.event_id = record.value().id;
        packet.severity = static_cast<std::uint8_t>(record.value().severity);
        packet.time_us = record.value().time_us;
        packet.args = record.value().args;
        std::array<std::uint8_t, dict::tlm::Event::kSize> payload{};
        ByteWriter writer{payload};
        packet.encode(writer);
        static_cast<void>(telemetry_.queue_async(dict::tlm::Event::kApid, payload));
    }
}

ModeContext FlightSoftware::mode_context() const {
    ModeContext context{};
    context.time_in_mode_us = mode_manager_.time_in_mode_us();
    context.safe_boot_required = reset_cause_ != dict::ResetCause::kPowerOn;
    context.magnetometer_valid = bus_.latest<MagData>().valid;
    context.gyro_available = gyros_.available();
    context.detumbled = detumbled_;
    context.wheels_available = allocator_.enabled_count() >= 3;
    context.estimator_converged = bus_.latest<AttitudeData>().converged;
    context.faults_latched = (fdir_.latched() & kSafeFaultMask) != 0;
    return context;
}

bool FlightSoftware::responses_enabled() const {
    return params_.get(param::kFdirEnable) != 0;
}

bool FlightSoftware::wheel_mode() const {
    return mode_manager_.mode() == Mode::kSunSafe || mode_manager_.mode() == Mode::kNominalPointing;
}

gnc::PdGains FlightSoftware::sun_gains() const {
    return {static_cast<double>(params_.get(param::kSunBandwidthRps)),
            static_cast<double>(params_.get(param::kSunDamping)),
            static_cast<double>(params_.get(param::kSlewRateLimitDps)) * kDegToRad};
}

gnc::PdGains FlightSoftware::pointing_gains() const {
    return {static_cast<double>(params_.get(param::kPointBandwidthRps)),
            static_cast<double>(params_.get(param::kPointDamping)),
            static_cast<double>(params_.get(param::kSlewRateLimitDps)) * kDegToRad};
}

void FlightSoftware::select_gyro(std::uint8_t unit) {
    const std::uint8_t previous = gyros_.selected();
    if (unit == previous) {
        return;
    }
    gyros_.select(unit);
    dict::event::gyro_switched(events_, previous, unit);
    if (mekf_.initialized()) {
        mekf_.set_bias(stored_bias_rps_[unit], kInitialBiasSigmaRps);
        mekf_.add_attitude_uncertainty(kGyroSwitchAttitudeSigmaRad);
    }
    rate_sum_rps_ = {};
    rate_samples_ = 0;
}

void FlightSoftware::set_wheel_enabled(std::uint8_t wheel, bool enabled) {
    const std::uint32_t bit = 1U << wheel;
    const std::uint32_t mask = allocator_.enabled_mask();
    const std::uint32_t updated = enabled ? (mask | bit) : (mask & ~bit);
    if (updated == mask) {
        return;
    }
    allocator_.set_enabled_mask(static_cast<std::uint8_t>(updated));
    wheel_observers_[wheel].reset();
    if (enabled) {
        dict::event::wheel_enabled(events_, wheel);
    } else {
        dict::event::wheel_disabled(events_, wheel);
    }
}

void FlightSoftware::on_mode_exit(Mode) {}

void FlightSoftware::on_mode_entry(Mode mode) {
    bdot_.reset();
    pointing_.reset();
    for (gnc::WheelObserver& observer : wheel_observers_) {
        observer.reset();
    }
    rate_low_ = false;
    detumbled_ = false;
    if (mode == Mode::kSafe) {
        if (sequencer_.state() == dict::SeqState::kRunning) {
            dict::event::seq_aborted(events_, sequencer_.abort());
        }
        command_actuators({}, {});
    }
}

void FlightSoftware::respond(FaultId fault, dict::FdirResponse response) {
    switch (response) {
        case dict::FdirResponse::kFlagOnly:
            break;
        case dict::FdirResponse::kSwitchGyro: {
            const std::uint8_t failed = fault == FaultId::kGyroAFault ? 0 : 1;
            const auto other = static_cast<std::uint8_t>(1U - failed);
            gyros_.set_healthy(failed, false);
            if (!gyros_.unit(other).healthy) {
                gyro_both_failed_pending_ = true;
            } else if (gyros_.selected() == failed) {
                select_gyro(other);
            }
            break;
        }
        case dict::FdirResponse::kDisableWheel:
            set_wheel_enabled(static_cast<std::uint8_t>(static_cast<std::size_t>(fault) -
                                                        static_cast<std::size_t>(FaultId::kWheel0Fault)),
                              false);
            break;
        case dict::FdirResponse::kEnterSafe:
            static_cast<void>(bus_.send(ModeRequest{Mode::kSafe, dict::ModeChangeReason::kFdir}));
            break;
    }
}

AckReason FlightSoftware::on(const dict::cmd::Noop&) {
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::SetMode& command) {
    switch (mode_manager_.request(static_cast<Mode>(command.mode), dict::ModeChangeReason::kCommand, mode_context())) {
        case ModeResult::kChanged:
        case ModeResult::kAlreadyInMode:
            return AckReason::kOk;
        case ModeResult::kGuardFailed:
            return AckReason::kGuardFailed;
        case ModeResult::kNoTransition:
            break;
    }
    return AckReason::kExecFailed;
}

AckReason FlightSoftware::on(const dict::cmd::ClearFaults& command) {
    fdir_.clear(command.mask);
    for (std::size_t unit = 0; unit < gnc::kGyroCount; ++unit) {
        const FaultId fault = unit == 0 ? FaultId::kGyroAFault : FaultId::kGyroBFault;
        if ((command.mask & fault_bit(fault)) != 0) {
            gyros_.set_healthy(unit, true);
        }
    }
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::ParamSet& command) {
    if (!params_.set_from_double(command.param_id, command.value).ok()) {
        return AckReason::kArgOutOfRange;
    }
    param_crc_ = params_.crc();
    dict::event::param_changed(events_, command.param_id);
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::ParamGet& command) {
    const Result<double> value = params_.get_as_double(command.param_id);
    if (!value.ok()) {
        return AckReason::kArgOutOfRange;
    }
    dict::tlm::ParamValue reply{};
    reply.param_id = command.param_id;
    reply.value = value.value();
    std::array<std::uint8_t, dict::tlm::ParamValue::kSize> payload{};
    ByteWriter writer{payload};
    reply.encode(writer);
    return telemetry_.queue_async(dict::tlm::ParamValue::kApid, payload).ok() ? AckReason::kOk : AckReason::kExecFailed;
}

AckReason FlightSoftware::on(const dict::cmd::ParamSave&) {
    std::array<std::uint8_t, ParamTable::kImageSize> image{};
    params_.serialize_image(image);
    if (!devices_.nvm->write(kNvmParamImageOffset, image).ok()) {
        return AckReason::kExecFailed;
    }
    dict::event::param_image_saved(events_, params_.crc());
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::ParamRestore&) {
    std::array<std::uint8_t, ParamTable::kImageSize> image{};
    Status status = devices_.nvm->read(kNvmParamImageOffset, image);
    if (status.ok()) {
        status = params_.load_image(image);
    }
    if (!status.ok()) {
        dict::event::param_image_invalid(events_, static_cast<std::uint32_t>(status.error()));
        return AckReason::kExecFailed;
    }
    param_crc_ = params_.crc();
    dict::event::param_image_loaded(events_, param_crc_);
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::GyroSelect& command) {
    if (!gyros_.unit(command.unit).healthy) {
        return AckReason::kGuardFailed;
    }
    select_gyro(command.unit);
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::WheelEnable& command) {
    set_wheel_enabled(command.wheel, command.enable != 0);
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::SetTargetNadir&) {
    target_inertial_ = false;
    pointing_.reset();
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::SetTargetInertial& command) {
    const Quat q{static_cast<double>(command.q[0]), static_cast<double>(command.q[1]),
                 static_cast<double>(command.q[2]), static_cast<double>(command.q[3])};
    const double length = norm(q);
    if (length < 0.9 || length > 1.1) {
        return AckReason::kArgOutOfRange;
    }
    inertial_target_ = normalized(q);
    target_inertial_ = true;
    pointing_.reset();
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::OrbitUpdate& command) {
    const gnc::OrbitState state{{command.r_eci_m[0], command.r_eci_m[1], command.r_eci_m[2]},
                                {command.v_eci_mps[0], command.v_eci_mps[1], command.v_eci_mps[2]}};
    if (norm(state.r_eci_m) < gnc::kEarthRadiusM) {
        return AckReason::kArgOutOfRange;
    }
    orbit_.set_state(state, command.epoch_s);
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::TlmSetPeriod& command) {
    return telemetry_.set_period(command.apid, command.period_ds).ok() ? AckReason::kOk : AckReason::kArgOutOfRange;
}

AckReason FlightSoftware::on(const dict::cmd::SeqClear&) {
    sequencer_.clear();
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::SeqAppend& command) {
    const Status status = sequencer_.append(command);
    if (status.ok()) {
        return AckReason::kOk;
    }
    return status.error() == Error::kInvalidArgument ? AckReason::kArgOutOfRange : AckReason::kExecFailed;
}

AckReason FlightSoftware::on(const dict::cmd::SeqStart&) {
    if (!sequencer_.start(clock_.now_us()).ok()) {
        return AckReason::kExecFailed;
    }
    dict::event::seq_started(events_, sequencer_.count());
    return AckReason::kOk;
}

AckReason FlightSoftware::on(const dict::cmd::SeqAbort&) {
    dict::event::seq_aborted(events_, sequencer_.abort());
    return AckReason::kOk;
}

void FlightSoftware::fill_hk_system(ByteWriter& writer) const {
    dict::tlm::HkSystem hk{};
    hk.mode = static_cast<std::uint8_t>(mode_manager_.mode());
    hk.prev_mode = static_cast<std::uint8_t>(mode_manager_.previous_mode());
    hk.reset_cause = static_cast<std::uint8_t>(reset_cause_);
    hk.boot_count = boot_count_;
    hk.uptime_s = static_cast<std::uint32_t>(clock_.now_us() / kMicrosPerSecond);
    hk.dict_crc = dict::kDictionaryCrc;
    hk.cmd_accepted = command_counters_.accepted;
    hk.cmd_rejected = command_counters_.rejected;
    hk.cmd_completed = command_counters_.completed;
    hk.cmd_failed = command_counters_.failed;
    hk.last_opcode = command_counters_.last_opcode;
    hk.last_reason = static_cast<std::uint8_t>(command_counters_.last_reason);
    hk.faults_latched = fdir_.latched();
    hk.faults_active = fdir_.active();
    hk.events_raised = events_.raised_total();
    hk.events_dropped = events_.dropped_total();
    const TelemetryCounters& counters = telemetry_.counters();
    hk.tlm_packets_sent = counters.packets_sent;
    hk.tlm_packets_deferred = counters.deferred;
    hk.tlm_packets_dropped = counters.dropped;
    hk.tlm_bytes_sent = counters.bytes_sent;
    hk.uplink_frame_errors = saturate_u16(deframer_.frame_errors());
    hk.frame_overruns = executive_.frame_stats().overruns;
    hk.ticks_skipped = executive_.ticks_skipped();
    hk.frame_max_us = executive_.frame_stats().max_ns / 1000U;
    hk.seq_state = static_cast<std::uint8_t>(sequencer_.state());
    hk.seq_next = sequencer_.next_index();
    hk.seq_count = sequencer_.count();
    hk.param_crc = param_crc_;
    hk.encode(writer);
}

void FlightSoftware::fill_adcs_state(ByteWriter& writer) const {
    const AttitudeData& attitude = bus_.latest<AttitudeData>();
    const ControlData& control = bus_.latest<ControlData>();
    const SunData& sun = bus_.latest<SunData>();
    const MagData& mag = bus_.latest<MagData>();

    auto flag = [](dict::AdcsFlag bit, bool set) -> std::uint32_t {
        return set ? (1U << static_cast<std::uint8_t>(bit)) : 0U;
    };
    dict::tlm::AdcsState state{};
    state.mode = static_cast<std::uint8_t>(mode_manager_.mode());
    state.flags = static_cast<std::uint16_t>(
        flag(dict::AdcsFlag::kStarTrackerValid, bus_.latest<StarTrackerData>().fresh) |
        flag(dict::AdcsFlag::kSunValid, sun.valid) | flag(dict::AdcsFlag::kMagValid, mag.valid) |
        flag(dict::AdcsFlag::kEstimatorInitialized, attitude.initialized) |
        flag(dict::AdcsFlag::kEstimatorConverged, attitude.converged) |
        flag(dict::AdcsFlag::kGyroValid, gyros_.available()) | flag(dict::AdcsFlag::kTargetInertial, target_inertial_) |
        flag(dict::AdcsFlag::kMomentumDumpActive, control.dumping) |
        flag(dict::AdcsFlag::kWheelTorqueSaturated, control.torque_saturated));
    state.gyro_selected = gyros_.selected();
    state.wheel_enabled_mask = allocator_.enabled_mask();
    state.q_est = to_f32(attitude.q_body_to_inertial);
    state.rate_rps = to_f32(attitude.rate_rps);
    state.gyro_bias_rps = to_f32(attitude.gyro_bias_rps);
    state.q_ref = to_f32(control.q_ref);
    state.att_err_deg = static_cast<float>(control.attitude_error_rad * kRadToDeg);
    state.att_sigma_deg = to_f32(attitude.sigma_rad * kRadToDeg);
    state.sun_body = to_f32(sun.sun_body);
    state.sun_angle_deg = sun.valid ? static_cast<float>(angle_between(gnc::kSunAxisBody, sun.sun_body) * kRadToDeg)
                                    : std::numeric_limits<float>::quiet_NaN();
    state.mag_body_ut = to_f32(mag.field_body_t * 1e6);
    state.encode(writer);
}

void FlightSoftware::fill_adcs_act(ByteWriter& writer) const {
    const ControlData& control = bus_.latest<ControlData>();
    dict::tlm::AdcsAct act{};
    act.wheel_speed_rps = to_f32(bus_.latest<WheelData>().speed_rps);
    act.wheel_torque_cmd_nm = to_f32(control.wheel_torque_nm);
    act.mtq_dipole_am2 = to_f32(control.dipole_am2);
    act.wheel_momentum_nms = to_f32(control.wheel_momentum_nms);
    act.torque_cmd_nm = to_f32(control.body_torque_nm);
    act.encode(writer);
}

void FlightSoftware::fill_sched_stats(ByteWriter& writer) const {
    dict::tlm::SchedStats stats{};
    for (std::size_t i = 0; i < executive_.task_count() && i < stats.exec_mean_ns.size(); ++i) {
        const ExecStats& task_stats = executive_.task_stats(i);
        stats.exec_mean_ns[i] = task_stats.mean_ns();
        stats.exec_max_ns[i] = task_stats.max_ns;
        stats.overruns[i] = saturate_u16(task_stats.overruns);
    }
    stats.frame_mean_ns = executive_.frame_stats().mean_ns();
    stats.frame_max_ns = executive_.frame_stats().max_ns;
    stats.encode(writer);
}

}

#pragma once

#include <array>
#include <cstdint>

#include "fsw/app/messages.hpp"
#include "fsw/app/mission.hpp"
#include "fsw/comms/cobs.hpp"
#include "fsw/comms/command_sequencer.hpp"
#include "fsw/comms/command_validator.hpp"
#include "fsw/comms/link.hpp"
#include "fsw/comms/telemetry_scheduler.hpp"
#include "fsw/core/clock.hpp"
#include "fsw/core/event_log.hpp"
#include "fsw/core/ring_buffer.hpp"
#include "fsw/dict/commands.hpp"
#include "fsw/dict/enums.hpp"
#include "fsw/fdir/fdir.hpp"
#include "fsw/fdir/watchdog.hpp"
#include "fsw/gnc/control.hpp"
#include "fsw/gnc/ephemeris.hpp"
#include "fsw/gnc/gyro_manager.hpp"
#include "fsw/gnc/mekf.hpp"
#include "fsw/hal/devices.hpp"
#include "fsw/mode/mode_manager.hpp"
#include "fsw/params/param_table.hpp"
#include "fsw/sched/cyclic_executive.hpp"

namespace fsw::app {

struct Devices {
    std::array<hal::Gyro*, gnc::kGyroCount> gyros{};
    hal::Magnetometer* magnetometer{nullptr};
    std::array<hal::SunSensor*, gnc::kSunSensorCount> sun_sensors{};
    hal::StarTracker* star_tracker{nullptr};
    std::array<hal::ReactionWheel*, gnc::kWheelCount> wheels{};
    std::array<hal::Magnetorquer*, 3> magnetorquers{};
    hal::WatchdogTimer* watchdog_timer{nullptr};
    hal::NonVolatileMemory* nvm{nullptr};
};

struct CommandCounters {
    std::uint16_t accepted{0};
    std::uint16_t rejected{0};
    std::uint16_t completed{0};
    std::uint16_t failed{0};
    std::uint16_t last_opcode{0};
    dict::AckReason last_reason{dict::AckReason::kOk};
};

class FlightSoftware final : private ModeActions, private FaultResponder {
public:
    FlightSoftware(const Clock& clock, const Clock& cpu_clock, Link& link, const Devices& devices,
                   dict::ResetCause reset_cause);
    FlightSoftware(const FlightSoftware&) = delete;
    FlightSoftware& operator=(const FlightSoftware&) = delete;

    void run_frame() { executive_.run_frame(); }

    [[nodiscard]] CyclicExecutive& executive() { return executive_; }
    [[nodiscard]] const CyclicExecutive& executive() const { return executive_; }
    [[nodiscard]] dict::Mode mode() const { return mode_manager_.mode(); }
    [[nodiscard]] const Fdir& fdir() const { return fdir_; }
    [[nodiscard]] const ParamTable& params() const { return params_; }
    [[nodiscard]] const AppBus& bus() const { return bus_; }
    [[nodiscard]] const EventLog& events() const { return events_; }
    [[nodiscard]] const gnc::GyroManager& gyros() const { return gyros_; }
    [[nodiscard]] const gnc::WheelAllocator& allocator() const { return allocator_; }
    [[nodiscard]] const CommandCounters& command_counters() const { return command_counters_; }
    [[nodiscard]] const TelemetryCounters& telemetry_counters() const { return telemetry_.counters(); }
    [[nodiscard]] const CommandSequencer& sequencer() const { return sequencer_; }
    [[nodiscard]] std::uint16_t boot_count() const { return boot_count_; }

    [[nodiscard]] dict::AckReason on(const dict::cmd::Noop& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::SetMode& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::ClearFaults& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::ParamSet& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::ParamGet& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::ParamSave& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::ParamRestore& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::GyroSelect& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::WheelEnable& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::SetTargetNadir& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::SetTargetInertial& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::OrbitUpdate& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::TlmSetPeriod& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::SeqClear& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::SeqAppend& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::SeqStart& command);
    [[nodiscard]] dict::AckReason on(const dict::cmd::SeqAbort& command);

private:
    void task_gyro_acquire();
    void task_attitude_propagate();
    void task_uplink_poll();
    void task_sensor_acquire();
    void task_ephemeris();
    void task_attitude_update();
    void task_fdir();
    void task_command_exec();
    void task_mode_manager();
    void task_control();
    void task_telemetry();
    void task_housekeeping();

    template <void (FlightSoftware::*Method)()>
    static void task(void* self) {
        (static_cast<FlightSoftware*>(self)->*Method)();
    }

    void fill_hk_system(ByteWriter& writer) const;
    void fill_adcs_state(ByteWriter& writer) const;
    void fill_adcs_act(ByteWriter& writer) const;
    void fill_sched_stats(ByteWriter& writer) const;

    template <void (FlightSoftware::*Method)(ByteWriter&) const>
    static void producer(void* self, ByteWriter& writer) {
        (static_cast<const FlightSoftware*>(self)->*Method)(writer);
    }

    void on_mode_exit(dict::Mode mode) override;
    void on_mode_entry(dict::Mode mode) override;
    void respond(dict::FaultId fault, dict::FdirResponse response) override;

    void register_tasks();
    void register_telemetry();
    void load_boot_record();
    void load_parameters();
    void send_ack(std::uint16_t opcode, std::uint16_t sequence_count, dict::AckStage stage, dict::AckReason reason);
    void execute(std::uint16_t opcode, std::uint16_t sequence_count, std::span<const std::uint8_t> args);
    void run_sequencer();
    void drain_events();
    void command_actuators(const std::array<double, gnc::kWheelCount>& wheel_torque_nm, const Vec3& dipole_am2);
    void select_gyro(std::uint8_t unit);
    void set_wheel_enabled(std::uint8_t wheel, bool enabled);
    [[nodiscard]] ModeContext mode_context() const;
    [[nodiscard]] bool responses_enabled() const;
    [[nodiscard]] bool wheel_mode() const;
    [[nodiscard]] double time_s() const { return static_cast<double>(clock_.now_us()) * 1e-6; }
    [[nodiscard]] gnc::PdGains sun_gains() const;
    [[nodiscard]] gnc::PdGains pointing_gains() const;

    const Clock& clock_;
    Link& link_;
    Devices devices_;
    dict::ResetCause reset_cause_;
    EventLog events_;
    ParamTable params_{};
    AppBus bus_;
    CyclicExecutive executive_;
    SoftwareWatchdog watchdog_;
    ModeManager mode_manager_;
    Fdir fdir_;
    TelemetryScheduler telemetry_;
    CommandSequencer sequencer_{};
    CobsDeframer<kMaxCommandPacketSize> deframer_{};
    RingBuffer<ValidatedCommand, 8> command_queue_{};
    CommandCounters command_counters_{};
    std::uint16_t boot_count_{0};
    std::uint32_t param_crc_{0};

    gnc::GyroManager gyros_;
    gnc::Mekf mekf_{};
    gnc::OrbitPropagator orbit_{};
    gnc::BdotController bdot_{};
    gnc::PointingController pointing_{};
    gnc::WheelAllocator allocator_{};
    std::array<gnc::WheelObserver, gnc::kWheelCount> wheel_observers_{};
    std::array<Vec3, gnc::kGyroCount> stored_bias_rps_{};
    Vec3 rate_sum_rps_{};
    std::uint32_t rate_samples_{0};
    Vec3 mean_rate_rps_{};
    std::uint32_t star_tracker_counter_{0};
    bool star_tracker_primed_{false};
    std::uint32_t star_tracker_rejections_{0};
    std::uint32_t mag_sample_count_{0};
    std::uint32_t update_cycle_{0};
    Quat inertial_target_{};
    bool target_inertial_{false};
    std::uint64_t rate_low_since_us_{0};
    bool rate_low_{false};
    bool detumbled_{false};
    bool gyro_both_failed_pending_{false};
};

}

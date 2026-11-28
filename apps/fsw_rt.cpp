#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>

#include "fsw/app/flight_software.hpp"
#include "fsw/comms/cobs.hpp"
#include "fsw/comms/space_packet.hpp"
#include "fsw/dict/reflect.hpp"
#include "fsw/platform/posix/steady_clock.hpp"
#include "fsw/platform/posix/udp_link.hpp"
#include "sil/alloc_guard.hpp"
#include "sil/sim_devices.hpp"
#include "sim/plant.hpp"

namespace {

std::atomic<bool> g_stop{false};

void on_signal(int) {
    g_stop.store(true);
}

class ScaledClock final : public fsw::Clock {
public:
    ScaledClock(const fsw::posix::SteadyClock& host, std::uint32_t speed) : host_(host), speed_(speed) {}
    [[nodiscard]] std::uint64_t now_ns() const override { return host_.now_ns() * speed_; }

private:
    const fsw::posix::SteadyClock& host_;
    std::uint32_t speed_;
};

void usage() {
    std::puts(
        "usage: fsw_rt [options]\n"
        "  --tlm-port <n>     UDP port telemetry is sent to (default 5005)\n"
        "  --cmd-port <n>     UDP port commands are received on (default 5006)\n"
        "  --ack-port <n>     second UDP port telemetry is mirrored to (default 5007, 0 = off)\n"
        "  --duration <s>     stop after this many simulated seconds (default: run until Ctrl-C)\n"
        "  --speed <n>        simulated seconds per wall second (default 1)\n"
        "  --rate-dps <x y z> initial body rate (default 1.5 -1.0 1.2)\n"
        "  --seed <n>         simulator seed (default 1)");
}

void send_truth(fsw::Link& link, const sim::Plant& plant, const fsw::app::FlightSoftware& flight, std::uint64_t time_us,
                std::uint16_t sequence) {
    namespace dict = fsw::dict;
    auto f3 = [](const fsw::Vec3& v) {
        return std::array<float, 3>{static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
    };
    const auto& control = flight.bus().latest<fsw::app::ControlData>();
    const auto& attitude = flight.bus().latest<fsw::app::AttitudeData>();
    dict::tlm::SimTruth truth{};
    const fsw::Quat& q = plant.attitude();
    truth.q_true = {static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
    truth.rate_true_rps = f3(plant.rate_rps());
    truth.point_err_deg = static_cast<float>(fsw::angle_between(control.q_ref, q) * fsw::kRadToDeg);
    truth.est_err_deg = attitude.initialized
                            ? static_cast<float>(fsw::angle_between(attitude.q_body_to_inertial, q) * fsw::kRadToDeg)
                            : std::numeric_limits<float>::quiet_NaN();
    truth.sun_angle_deg = static_cast<float>(
        fsw::angle_between(fsw::rotate(q, fsw::gnc::kSunAxisBody), plant.sun_eci()) * fsw::kRadToDeg);
    for (std::size_t i = 0; i < sim::kWheelCount; ++i) {
        truth.wheel_speed_rps[i] = static_cast<float>(plant.wheel_speed_rps()[i]);
    }
    truth.wheel_momentum_nms = f3(plant.wheel_momentum_body());
    truth.gyro_bias_rps = f3(plant.gyro_bias_rps(flight.gyros().selected()));
    truth.disturbance_nm = f3(plant.disturbance_torque_nm());
    truth.in_eclipse = plant.in_eclipse() ? 1 : 0;
    truth.position_km = f3(plant.orbit().r_eci_m * 1e-3);

    std::array<std::uint8_t, dict::tlm::SimTruth::kSize> payload{};
    fsw::ByteWriter writer{payload};
    truth.encode(writer);
    std::array<std::uint8_t, fsw::kTelemetryOverhead + dict::tlm::SimTruth::kSize> packet{};
    const auto size = fsw::build_telemetry_packet(dict::tlm::SimTruth::kApid, sequence, time_us, payload, packet);
    std::array<std::uint8_t, fsw::cobs_max_encoded_size(sizeof(packet)) + 1> frame{};
    const auto encoded = fsw::cobs_encode(std::span{packet}.first(size.value()), frame);
    frame[encoded.value()] = fsw::kCobsDelimiter;
    static_cast<void>(link.send(std::span{frame}.first(encoded.value() + 1)));
}

}

int main(int argc, char** argv) {
    std::uint16_t tlm_port = 5005;
    std::uint16_t cmd_port = 5006;
    std::uint16_t ack_port = 5007;
    double duration_s = 0.0;
    std::uint32_t speed = 1;
    sim::PlantConfig config;
    config.rate_rps = fsw::Vec3{1.5, -1.0, 1.2} * fsw::kDegToRad;
    config.attitude = fsw::normalized(fsw::Quat{0.8, 0.2, -0.5, 0.3});

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&](int offset = 1) -> double {
            if (i + offset >= argc) {
                usage();
                std::exit(2);
            }
            return std::atof(argv[i + offset]);
        };
        if (arg == "--tlm-port") {
            tlm_port = static_cast<std::uint16_t>(value());
            ++i;
        } else if (arg == "--cmd-port") {
            cmd_port = static_cast<std::uint16_t>(value());
            ++i;
        } else if (arg == "--ack-port") {
            ack_port = static_cast<std::uint16_t>(value());
            ++i;
        } else if (arg == "--duration") {
            duration_s = value();
            ++i;
        } else if (arg == "--speed") {
            speed = static_cast<std::uint32_t>(value());
            ++i;
        } else if (arg == "--seed") {
            config.seed = static_cast<std::uint64_t>(value());
            ++i;
        } else if (arg == "--rate-dps") {
            config.rate_rps = fsw::Vec3{value(1), value(2), value(3)} * fsw::kDegToRad;
            i += 3;
        } else {
            usage();
            return arg == "--help" || arg == "-h" ? 0 : 2;
        }
    }
    if (speed == 0 || speed > 200) {
        std::fprintf(stderr, "fsw_rt: --speed must be between 1 and 200\n");
        return 2;
    }

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    const fsw::posix::SteadyClock host_clock;
    const ScaledClock mission_clock{host_clock, speed};
    fsw::SimClock unused_stall_clock;

    sim::Plant plant{config};
    sil::SimGyro gyro_a{plant, 0, unused_stall_clock, config.seed ^ 0xA1};
    sil::SimGyro gyro_b{plant, 1, unused_stall_clock, config.seed ^ 0xB2};
    sil::SimMagnetometer magnetometer{plant};
    std::array<sil::SimSunSensor, sim::kSunSensorCount> sun_sensors{
        sil::SimSunSensor{plant, 0}, sil::SimSunSensor{plant, 1}, sil::SimSunSensor{plant, 2},
        sil::SimSunSensor{plant, 3}, sil::SimSunSensor{plant, 4}, sil::SimSunSensor{plant, 5}};
    sil::SimStarTracker star_tracker{plant};
    std::array<sil::SimReactionWheel, sim::kWheelCount> wheels{
        sil::SimReactionWheel{plant, 0}, sil::SimReactionWheel{plant, 1}, sil::SimReactionWheel{plant, 2},
        sil::SimReactionWheel{plant, 3}};
    std::array<sil::SimMagnetorquer, 3> magnetorquers{sil::SimMagnetorquer{plant, 0}, sil::SimMagnetorquer{plant, 1},
                                                      sil::SimMagnetorquer{plant, 2}};
    sil::SimWatchdogTimer watchdog_timer{mission_clock, 1'000'000ULL * speed};
    sil::SimNvm nvm;

    fsw::posix::UdpLink link;
    if (!link.open(cmd_port, tlm_port, ack_port).ok()) {
        std::fprintf(stderr, "fsw_rt: cannot bind UDP port %u\n", cmd_port);
        return 1;
    }

    fsw::app::Devices devices;
    devices.gyros = {&gyro_a, &gyro_b};
    devices.magnetometer = &magnetometer;
    for (std::size_t i = 0; i < sun_sensors.size(); ++i) {
        devices.sun_sensors[i] = &sun_sensors[i];
    }
    devices.star_tracker = &star_tracker;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        devices.wheels[i] = &wheels[i];
    }
    for (std::size_t i = 0; i < magnetorquers.size(); ++i) {
        devices.magnetorquers[i] = &magnetorquers[i];
    }
    devices.watchdog_timer = &watchdog_timer;
    devices.nvm = &nvm;

    static std::optional<fsw::app::FlightSoftware> flight;
    {
        const sil::alloc_guard::FlightScope scope;
        flight.emplace(mission_clock, host_clock, link, devices, fsw::dict::ResetCause::kPowerOn);
    }
    sil::alloc_guard::set_init_complete();
    watchdog_timer.restart();

    std::printf("fsw_rt: telemetry -> udp 127.0.0.1:%u, commands <- udp 127.0.0.1:%u, speed x%u\n", tlm_port, cmd_port,
                speed);
    std::fflush(stdout);

    fsw::posix::PeriodicTimer timer{host_clock, fsw::app::kBasePeriodUs / speed};
    std::uint64_t frames = 0;
    std::uint64_t late_periods = 0;
    std::uint16_t truth_sequence = 0;
    while (!g_stop.load()) {
        const std::uint32_t missed = timer.wait_next();
        if (missed > 0) {
            late_periods += missed;
            flight->executive().skip_ticks(missed);
            for (std::uint32_t i = 0; i < missed; ++i) {
                plant.step(fsw::app::kFastPeriodS, 0);
            }
        }
        {
            const sil::alloc_guard::FlightScope scope;
            flight->run_frame();
        }
        plant.step(fsw::app::kFastPeriodS, flight->executive().tick());
        ++frames;

        if (watchdog_timer.expired()) {
            std::fprintf(stderr, "fsw_rt: watchdog expired, resetting flight software\n");
            const sil::alloc_guard::FlightScope scope;
            flight.emplace(mission_clock, host_clock, link, devices, fsw::dict::ResetCause::kWatchdog);
            watchdog_timer.restart();
        }
        if (frames % 100 == 0) {
            send_truth(link, plant, *flight, mission_clock.now_us(), truth_sequence);
            truth_sequence = static_cast<std::uint16_t>((truth_sequence + 1U) & fsw::kSequenceCountMask);
        }
        if (frames % 1000 == 0) {
            const auto mode =
                fsw::dict::reflect::name_of(fsw::dict::reflect::kModeNames, static_cast<std::uint32_t>(flight->mode()));
            std::printf("t=%8.1f s  mode=%-16.*s rate=%6.3f deg/s  late periods=%llu\n", plant.time_s(),
                        static_cast<int>(mode.size()), mode.data(), fsw::norm(plant.rate_rps()) * fsw::kRadToDeg,
                        static_cast<unsigned long long>(late_periods));
            std::fflush(stdout);
        }
        if (duration_s > 0.0 && plant.time_s() >= duration_s) {
            break;
        }
    }

    const fsw::ExecStats& frame = flight->executive().frame_stats();
    std::printf("fsw_rt: %llu frames, frame time mean %.1f us max %.1f us, %llu late periods\n",
                static_cast<unsigned long long>(frames), frame.mean_ns() / 1e3, frame.max_ns / 1e3,
                static_cast<unsigned long long>(late_periods));
    return 0;
}

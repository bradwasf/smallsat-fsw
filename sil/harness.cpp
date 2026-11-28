#include "sil/harness.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>

#include "fsw/app/flight_software.hpp"
#include "fsw/comms/cobs.hpp"
#include "fsw/comms/link.hpp"
#include "fsw/comms/space_packet.hpp"
#include "fsw/dict/reflect.hpp"
#include "fsw/platform/posix/steady_clock.hpp"
#include "sil/alloc_guard.hpp"
#include "sil/sim_devices.hpp"
#include "sim/plant.hpp"

namespace sil {

namespace {

namespace dict = fsw::dict;
namespace reflect = fsw::dict::reflect;
using fsw::kRadToDeg;
using fsw::Vec3;

constexpr std::uint64_t kHardwareWatchdogTimeoutUs = 1'000'000;
constexpr std::uint64_t kCheckDivisor = 10;
constexpr std::size_t kMaxReportedEvents = 400;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

class Fnv1a {
public:
    void add(std::span<const std::uint8_t> bytes) {
        for (const std::uint8_t byte : bytes) {
            hash_ = (hash_ ^ byte) * 0x100000001B3ULL;
        }
    }
    [[nodiscard]] std::uint64_t value() const { return hash_; }

private:
    std::uint64_t hash_{0xCBF29CE484222325ULL};
};

std::vector<std::string> split(const std::string& text, char separator) {
    std::vector<std::string> parts;
    std::stringstream stream{text};
    for (std::string part; std::getline(stream, part, separator);) {
        parts.push_back(part);
    }
    return parts;
}

double parse_value(const std::string& token) {
    const std::size_t dot = token.find('.');
    if (dot != std::string::npos && !token.empty() && std::isalpha(static_cast<unsigned char>(token[0])) != 0) {
        const std::string scope = token.substr(0, dot);
        const std::string name = token.substr(dot + 1);
        std::uint32_t value = 0;
        if (scope == "param") {
            if (reflect::value_of(reflect::kParamNames, name, value)) {
                return value;
            }
            throw std::runtime_error("unknown parameter: " + name);
        }
        for (const reflect::EnumTable& table : reflect::kEnumTables) {
            if (table.name == scope) {
                if (reflect::value_of(table.entries, name, value)) {
                    return value;
                }
                throw std::runtime_error("unknown enumerator: " + token);
            }
        }
        throw std::runtime_error("unknown enum: " + scope);
    }
    std::size_t used = 0;
    double value = 0.0;
    try {
        value =
            token.rfind("0x", 0) == 0 ? static_cast<double>(std::stoull(token, &used, 16)) : std::stod(token, &used);
    } catch (const std::logic_error&) {
        throw std::runtime_error("not a value: " + token);
    }
    if (used != token.size()) {
        throw std::runtime_error("not a value: " + token);
    }
    return value;
}

bool compare(double lhs, const std::string& op, double rhs) {
    if (op == "==") {
        return lhs == rhs;
    }
    if (op == "!=") {
        return lhs != rhs;
    }
    if (op == "<") {
        return lhs < rhs;
    }
    if (op == "<=") {
        return lhs <= rhs;
    }
    if (op == ">") {
        return lhs > rhs;
    }
    if (op == ">=") {
        return lhs >= rhs;
    }
    throw std::runtime_error("unknown comparison operator: " + op);
}

struct FieldSetter {
    std::map<std::string, std::string>& values;

    template <typename T>
    void operator()(const char* name, T& field) {
        const auto found = values.find(name);
        if (found == values.end()) {
            return;
        }
        field = static_cast<T>(parse_value(found->second));
        values.erase(found);
    }
    template <typename T, std::size_t N>
    void operator()(const char* name, std::array<T, N>& field) {
        const auto found = values.find(name);
        if (found == values.end()) {
            return;
        }
        const std::vector<std::string> parts = split(found->second, ',');
        if (parts.size() > N) {
            throw std::runtime_error(std::string{"too many elements for "} + name);
        }
        for (std::size_t i = 0; i < parts.size(); ++i) {
            field[i] = static_cast<T>(parse_value(parts[i]));
        }
        values.erase(found);
    }
};

struct EncodedCommand {
    std::uint16_t opcode{0};
    std::vector<std::uint8_t> args;
};

EncodedCommand encode_command(const std::vector<std::string>& words, std::size_t first) {
    if (first >= words.size()) {
        throw std::runtime_error("missing command name");
    }
    std::map<std::string, std::string> values;
    for (std::size_t i = first + 1; i < words.size(); ++i) {
        const std::size_t equals = words[i].find('=');
        if (equals == std::string::npos) {
            throw std::runtime_error("expected name=value, got: " + words[i]);
        }
        values[words[i].substr(0, equals)] = words[i].substr(equals + 1);
    }
    EncodedCommand encoded;
    const bool known = reflect::with_command(std::string_view{words[first]}, [&](auto& command) {
        reflect::visit(command, FieldSetter{values});
        encoded.opcode = std::remove_reference_t<decltype(command)>::kOpcode;
        encoded.args.resize(std::remove_reference_t<decltype(command)>::kSize);
        fsw::ByteWriter writer{encoded.args};
        command.encode(writer);
    });
    if (!known) {
        throw std::runtime_error("unknown command: " + words[first]);
    }
    if (!values.empty()) {
        throw std::runtime_error("unknown argument '" + values.begin()->first + "' for " + words[first]);
    }
    return encoded;
}

const char* severity_name(std::uint8_t severity) {
    static const char* const kNames[] = {"DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"};
    return severity < 5 ? kNames[severity] : "?";
}

class Harness {
public:
    Harness(const Scenario& scenario, const RunOptions& options);
    RunResult run();

private:
    using Signal = std::function<double()>;

    struct PendingCheck {
        Condition condition;
        Signal signal;
        double value{0.0};
    };
    struct Window {
        WindowExpectation spec;
        Signal signal;
        double value{0.0};
        bool violated{false};
        std::size_t samples{0};
    };
    struct MeasureState {
        Measure spec;
        Signal signal;
        double value{0.0};
        double candidate_s{kNaN};
        bool done{false};
    };
    struct StatState {
        Stat spec;
        Signal signal;
        std::vector<double> samples;
    };

    static sim::PlantConfig plant_config(const Scenario& scenario, const RunOptions& options);
    void apply_settings();
    fsw::app::Devices devices();
    void boot(dict::ResetCause cause);
    Signal resolve_signal(const std::string& name);

    void run_actions(double now_s);
    void perform(const Action& action);
    void inject_fault(const std::vector<std::string>& words);
    void send_packet(std::span<const std::uint8_t> packet);
    void send_command(const EncodedCommand& command);
    void drain_downlink();
    void handle_packet(std::span<const std::uint8_t> packet);
    void write_truth_packet();
    void evaluate(double now_s);
    void check(const Condition& condition, const Signal& signal, double value, const std::string& where);

    [[nodiscard]] double pointing_error_deg() const;
    [[nodiscard]] double estimate_error_deg() const;
    [[nodiscard]] double sun_angle_deg() const;

    const Scenario& scenario_;
    RunOptions options_;
    std::uint64_t seed_;

    fsw::SimClock clock_;
    fsw::posix::SteadyClock host_clock_;
    sim::Plant plant_;
    SimGyro gyro_a_;
    SimGyro gyro_b_;
    SimMagnetometer magnetometer_;
    std::array<SimSunSensor, sim::kSunSensorCount> sun_sensors_;
    SimStarTracker star_tracker_;
    std::array<SimReactionWheel, sim::kWheelCount> wheels_;
    std::array<SimMagnetorquer, 3> magnetorquers_;
    SimWatchdogTimer watchdog_timer_;
    SimNvm nvm_;
    fsw::LoopbackLink<32768> link_;
    std::optional<fsw::app::FlightSoftware> fsw_;

    fsw::CobsDeframer<fsw::kMaxTelemetryPacketSize> deframer_;
    Fnv1a telemetry_hash_;
    Fnv1a truth_hash_;
    std::uint64_t telemetry_bytes_{0};
    std::uint64_t telemetry_packets_{0};
    std::uint64_t decode_errors_{0};
    std::ofstream record_;
    std::uint16_t command_sequence_{0};
    std::uint16_t truth_sequence_{0};
    std::map<std::uint16_t, std::uint32_t> event_counts_;
    std::vector<EventLine> events_;
    std::uint32_t ack_count_{0};
    dict::tlm::CmdAck last_ack_{};
    dict::tlm::CmdAck last_reject_{};
    double last_param_value_{kNaN};
    dict::tlm::HkSystem last_hk_{};

    std::vector<Action> actions_;
    std::size_t next_action_{0};
    std::vector<Window> windows_;
    std::vector<MeasureState> measures_;
    std::vector<StatState> stats_;
    std::uint64_t truth_period_frames_{100};
    std::uint32_t watchdog_resets_{0};
    std::uint64_t frame_{0};
    RunResult result_;
};

sim::PlantConfig Harness::plant_config(const Scenario& scenario, const RunOptions& options) {
    sim::PlantConfig config;
    auto numbers = [](const Setting& setting, std::size_t count) {
        if (setting.values.size() != count) {
            throw std::runtime_error("set " + setting.key + ": expected " + std::to_string(count) + " values");
        }
        std::vector<double> out;
        for (const std::string& value : setting.values) {
            out.push_back(parse_value(value));
        }
        return out;
    };
    for (const Setting& setting : scenario.settings) {
        if (setting.key == "seed") {
            config.seed = static_cast<std::uint64_t>(numbers(setting, 1)[0]);
        } else if (setting.key == "rate_dps") {
            const auto v = numbers(setting, 3);
            config.rate_rps = Vec3{v[0], v[1], v[2]} * fsw::kDegToRad;
        } else if (setting.key == "attitude") {
            const auto v = numbers(setting, 4);
            config.attitude = fsw::normalized(fsw::Quat{v[0], v[1], v[2], v[3]});
        } else if (setting.key == "wheel_speed_rps") {
            const auto v = numbers(setting, 4);
            config.wheel_speed_rps = {v[0], v[1], v[2], v[3]};
        } else if (setting.key == "residual_dipole_am2") {
            const auto v = numbers(setting, 3);
            config.residual_dipole_am2 = {v[0], v[1], v[2]};
        } else if (setting.key != "truth_period_s") {
            throw std::runtime_error("unknown setting: " + setting.key);
        }
    }
    if (options.seed_override) {
        config.seed = options.seed;
    }
    return config;
}

Harness::Harness(const Scenario& scenario, const RunOptions& options)
    : scenario_(scenario),
      options_(options),
      seed_(plant_config(scenario, options).seed),
      plant_(plant_config(scenario, options)),
      gyro_a_(plant_, 0, clock_, seed_ ^ 0xA1),
      gyro_b_(plant_, 1, clock_, seed_ ^ 0xB2),
      magnetometer_(plant_),
      sun_sensors_{SimSunSensor{plant_, 0}, SimSunSensor{plant_, 1}, SimSunSensor{plant_, 2},
                   SimSunSensor{plant_, 3}, SimSunSensor{plant_, 4}, SimSunSensor{plant_, 5}},
      star_tracker_(plant_),
      wheels_{SimReactionWheel{plant_, 0}, SimReactionWheel{plant_, 1}, SimReactionWheel{plant_, 2},
              SimReactionWheel{plant_, 3}},
      magnetorquers_{SimMagnetorquer{plant_, 0}, SimMagnetorquer{plant_, 1}, SimMagnetorquer{plant_, 2}},
      watchdog_timer_(clock_, kHardwareWatchdogTimeoutUs) {
    apply_settings();

    actions_ = scenario.actions;
    std::stable_sort(actions_.begin(), actions_.end(),
                     [](const Action& a, const Action& b) { return a.time_s < b.time_s; });

    boot(dict::ResetCause::kPowerOn);

    for (const WindowExpectation& spec : scenario.windows) {
        windows_.push_back({spec, resolve_signal(spec.condition.signal), parse_value(spec.condition.value)});
        compare(0.0, spec.condition.op, 0.0);
    }
    for (const Measure& spec : scenario.measures) {
        measures_.push_back({spec, resolve_signal(spec.condition.signal), parse_value(spec.condition.value)});
        compare(0.0, spec.condition.op, 0.0);
    }
    for (const Stat& spec : scenario.stats) {
        stats_.push_back({spec, resolve_signal(spec.signal), {}});
    }
    if (!options.record_path.empty()) {
        record_.open(options.record_path, std::ios::binary | std::ios::trunc);
        if (!record_) {
            throw std::runtime_error("cannot write " + options.record_path);
        }
    }
}

void Harness::apply_settings() {
    for (const Setting& setting : scenario_.settings) {
        if (setting.key == "truth_period_s") {
            const double period_s = parse_value(setting.values.at(0));
            truth_period_frames_ =
                std::max<std::uint64_t>(1, static_cast<std::uint64_t>(std::llround(period_s * 100.0)));
        }
    }
}

fsw::app::Devices Harness::devices() {
    fsw::app::Devices d;
    d.gyros = {&gyro_a_, &gyro_b_};
    d.magnetometer = &magnetometer_;
    for (std::size_t i = 0; i < sun_sensors_.size(); ++i) {
        d.sun_sensors[i] = &sun_sensors_[i];
    }
    d.star_tracker = &star_tracker_;
    for (std::size_t i = 0; i < wheels_.size(); ++i) {
        d.wheels[i] = &wheels_[i];
    }
    for (std::size_t i = 0; i < magnetorquers_.size(); ++i) {
        d.magnetorquers[i] = &magnetorquers_[i];
    }
    d.watchdog_timer = &watchdog_timer_;
    d.nvm = &nvm_;
    return d;
}

void Harness::boot(dict::ResetCause cause) {
    {
        const alloc_guard::FlightScope scope;
        const fsw::Clock& cpu_clock = options_.profile ? static_cast<const fsw::Clock&>(host_clock_) : clock_;
        fsw_.emplace(clock_, cpu_clock, link_, devices(), cause);
    }
    alloc_guard::set_init_complete();
    watchdog_timer_.restart();
}

Harness::Signal Harness::resolve_signal(const std::string& name) {
    using fsw::app::AttitudeData;
    using fsw::app::ControlData;
    const std::map<std::string, Signal> fixed{
        {"time", [this] { return plant_.time_s(); }},
        {"mode", [this] { return static_cast<double>(fsw_->mode()); }},
        {"rate_dps", [this] { return fsw::norm(plant_.rate_rps()) * kRadToDeg; }},
        {"point_err_deg", [this] { return pointing_error_deg(); }},
        {"est_err_deg", [this] { return estimate_error_deg(); }},
        {"sun_angle_deg", [this] { return sun_angle_deg(); }},
        {"eclipse", [this] { return plant_.in_eclipse() ? 1.0 : 0.0; }},
        {"wheel_speed_max_rps",
         [this] {
             double largest = 0.0;
             for (const double speed : plant_.wheel_speed_rps()) {
                 largest = std::max(largest, std::fabs(speed));
             }
             return largest;
         }},
        {"wheel_momentum_mnms", [this] { return fsw::norm(plant_.wheel_momentum_body()) * 1e3; }},
        {"total_momentum_mnms", [this] { return fsw::norm(plant_.total_momentum_eci()) * 1e3; }},
        {"gyro_selected", [this] { return static_cast<double>(fsw_->gyros().selected()); }},
        {"wheels_enabled", [this] { return static_cast<double>(fsw_->allocator().enabled_count()); }},
        {"wheel_mask", [this] { return static_cast<double>(fsw_->allocator().enabled_mask()); }},
        {"faults_latched", [this] { return static_cast<double>(fsw_->fdir().latched()); }},
        {"est_initialized", [this] { return fsw_->bus().latest<AttitudeData>().initialized ? 1.0 : 0.0; }},
        {"est_converged", [this] { return fsw_->bus().latest<AttitudeData>().converged ? 1.0 : 0.0; }},
        {"att_err_fsw_deg", [this] { return fsw_->bus().latest<ControlData>().attitude_error_rad * kRadToDeg; }},
        {"ack_count", [this] { return static_cast<double>(ack_count_); }},
        {"ack_stage", [this] { return static_cast<double>(last_ack_.stage); }},
        {"ack_reason", [this] { return static_cast<double>(last_ack_.reason); }},
        {"ack_opcode", [this] { return static_cast<double>(last_ack_.opcode); }},
        {"reject_reason", [this] { return static_cast<double>(last_reject_.reason); }},
        {"reject_opcode", [this] { return static_cast<double>(last_reject_.opcode); }},
        {"cmd_accepted", [this] { return static_cast<double>(fsw_->command_counters().accepted); }},
        {"cmd_rejected", [this] { return static_cast<double>(fsw_->command_counters().rejected); }},
        {"cmd_completed", [this] { return static_cast<double>(fsw_->command_counters().completed); }},
        {"cmd_failed", [this] { return static_cast<double>(fsw_->command_counters().failed); }},
        {"param_reply", [this] { return last_param_value_; }},
        {"resets", [this] { return static_cast<double>(watchdog_resets_); }},
        {"boot_count", [this] { return static_cast<double>(fsw_->boot_count()); }},
        {"hk_reset_cause", [this] { return static_cast<double>(last_hk_.reset_cause); }},
        {"frame_overruns", [this] { return static_cast<double>(fsw_->executive().frame_stats().overruns); }},
        {"ticks_skipped", [this] { return static_cast<double>(fsw_->executive().ticks_skipped()); }},
        {"tlm_deferred", [this] { return static_cast<double>(fsw_->telemetry_counters().deferred); }},
        {"tlm_dropped", [this] { return static_cast<double>(fsw_->telemetry_counters().dropped); }},
        {"tlm_bytes", [this] { return static_cast<double>(telemetry_bytes_); }},
        {"decode_errors", [this] { return static_cast<double>(decode_errors_ + deframer_.frame_errors()); }},
        {"seq_state", [this] { return static_cast<double>(fsw_->sequencer().state()); }},
        {"seq_count", [this] { return static_cast<double>(fsw_->sequencer().count()); }},
        {"post_init_allocations", [] { return static_cast<double>(alloc_guard::violations()); }},
    };
    if (const auto found = fixed.find(name); found != fixed.end()) {
        return found->second;
    }

    const std::size_t dot = name.find('.');
    const std::string scope = name.substr(0, dot);
    const std::string rest = dot == std::string::npos ? "" : name.substr(dot + 1);
    std::uint32_t id = 0;
    if (scope == "fault" && reflect::value_of(reflect::kFaultIdNames, rest, id)) {
        return [this, id] { return (fsw_->fdir().latched() >> id) & 1U ? 1.0 : 0.0; };
    }
    if (scope == "active" && reflect::value_of(reflect::kFaultIdNames, rest, id)) {
        return [this, id] { return (fsw_->fdir().active() >> id) & 1U ? 1.0 : 0.0; };
    }
    if (scope == "events" && reflect::value_of(reflect::kEventNames, rest, id)) {
        return [this, id] {
            const auto found = event_counts_.find(static_cast<std::uint16_t>(id));
            return found == event_counts_.end() ? 0.0 : static_cast<double>(found->second);
        };
    }
    if (scope == "param" && reflect::value_of(reflect::kParamNames, rest, id)) {
        return [this, id] { return fsw_->params().get_as_double(static_cast<std::uint16_t>(id)).value(); };
    }
    if (scope == "wheel_speed_rps" && rest.size() == 1 && rest[0] >= '0' && rest[0] <= '3') {
        const std::size_t wheel = static_cast<std::size_t>(rest[0] - '0');
        return [this, wheel] { return plant_.wheel_speed_rps()[wheel]; };
    }
    if (scope == "measure") {
        return [this, rest] {
            const auto found = result_.measures.find(rest);
            return found == result_.measures.end() ? kNaN : found->second;
        };
    }
    if (scope == "stat") {
        const std::size_t split_at = rest.find('.');
        const std::string stat_name = rest.substr(0, split_at);
        const std::string field = split_at == std::string::npos ? "" : rest.substr(split_at + 1);
        return [this, stat_name, field] {
            for (const StatResult& stat : result_.stats) {
                if (stat.name != stat_name) {
                    continue;
                }
                if (field == "mean") {
                    return stat.mean;
                }
                if (field == "rms") {
                    return stat.rms;
                }
                if (field == "max") {
                    return stat.max;
                }
                if (field == "min") {
                    return stat.min;
                }
                if (field == "p9973") {
                    return stat.p9973;
                }
            }
            return kNaN;
        };
    }
    throw std::runtime_error("unknown signal: " + name);
}

double Harness::pointing_error_deg() const {
    const auto& control = fsw_->bus().latest<fsw::app::ControlData>();
    return fsw::angle_between(control.q_ref, plant_.attitude()) * kRadToDeg;
}

double Harness::estimate_error_deg() const {
    const auto& attitude = fsw_->bus().latest<fsw::app::AttitudeData>();
    if (!attitude.initialized) {
        return kNaN;
    }
    return fsw::angle_between(attitude.q_body_to_inertial, plant_.attitude()) * kRadToDeg;
}

double Harness::sun_angle_deg() const {
    return fsw::angle_between(fsw::rotate(plant_.attitude(), fsw::gnc::kSunAxisBody), plant_.sun_eci()) * kRadToDeg;
}

void Harness::run_actions(double now_s) {
    while (next_action_ < actions_.size() && actions_[next_action_].time_s <= now_s + 1e-9) {
        const Action& action = actions_[next_action_++];
        try {
            perform(action);
        } catch (const std::runtime_error& error) {
            throw std::runtime_error("scenario line " + std::to_string(action.line) + ": " + error.what());
        }
    }
}

void Harness::perform(const Action& action) {
    const std::vector<std::string>& words = action.words;
    const std::string& kind = words[0];
    if (kind == "cmd") {
        send_command(encode_command(words, 1));
    } else if (kind == "badcmd") {
        if (words.size() < 3) {
            throw std::runtime_error("badcmd <crc|apid|opcode|length> <NAME> ...");
        }
        EncodedCommand command = encode_command(words, 2);
        std::uint16_t apid = dict::kCommandApid;
        if (words[1] == "apid") {
            apid = 0x123;
        } else if (words[1] == "opcode") {
            command.opcode = 0x7EEE;
        } else if (words[1] == "length") {
            command.args.push_back(0x00);
        } else if (words[1] != "crc") {
            throw std::runtime_error("unknown badcmd kind: " + words[1]);
        }
        std::vector<std::uint8_t> packet(fsw::kCommandOverhead + command.args.size());
        const auto size = fsw::build_command_packet(apid, command_sequence_++, command.opcode, command.args, packet);
        if (!size.ok()) {
            throw std::runtime_error("cannot build command packet");
        }
        if (words[1] == "crc") {
            packet[fsw::kPrimaryHeaderSize] ^= 0x04;
        }
        send_packet(packet);
    } else if (kind == "seq") {
        if (words.size() < 4) {
            throw std::runtime_error("seq <REL|ABS> <ms> <NAME> ...");
        }
        const EncodedCommand stored = encode_command(words, 3);
        dict::cmd::SeqAppend append{};
        append.time_type =
            static_cast<std::uint8_t>(words[1] == "ABS" ? dict::SeqTimeType::kAbsolute : dict::SeqTimeType::kRelative);
        append.time_ms = static_cast<std::uint32_t>(parse_value(words[2]));
        append.opcode = stored.opcode;
        if (stored.args.size() > append.args.size()) {
            throw std::runtime_error("command too large for a sequence entry");
        }
        append.arg_len = static_cast<std::uint8_t>(stored.args.size());
        std::copy(stored.args.begin(), stored.args.end(), append.args.begin());
        EncodedCommand command;
        command.opcode = dict::cmd::SeqAppend::kOpcode;
        command.args.resize(dict::cmd::SeqAppend::kSize);
        fsw::ByteWriter writer{command.args};
        append.encode(writer);
        send_command(command);
    } else if (kind == "fault") {
        inject_fault(words);
    } else if (kind == "power_cycle") {
        boot(dict::ResetCause::kPowerOn);
    } else if (kind == "expect") {
        if (words.size() != 4) {
            throw std::runtime_error("expect <signal> <op> <value>");
        }
        std::string text = words[1] + " " + words[2] + " " + words[3];
        const Condition condition{words[1], words[2], words[3], text};
        std::ostringstream where;
        where << "t=" << action.time_s << " s";
        check(condition, resolve_signal(words[1]), parse_value(words[3]), where.str());
    } else {
        throw std::runtime_error("unknown action: " + kind);
    }
}

void Harness::inject_fault(const std::vector<std::string>& words) {
    if (words.size() < 3) {
        throw std::runtime_error("fault <device> <kind> ...");
    }
    const std::string& device = words[1];
    const std::string& kind = words[2];
    SensorFault fault = SensorFault::kNone;

    if (device == "gyro_a" || device == "gyro_b") {
        SimGyro& gyro = device == "gyro_a" ? gyro_a_ : gyro_b_;
        if (kind == "stall" && words.size() == 4) {
            gyro.stall_next_read_us(static_cast<std::uint64_t>(parse_value(words[3]) * 1000.0));
        } else if (parse_sensor_fault(kind, fault)) {
            gyro.set_fault(fault);
        } else {
            throw std::runtime_error("unknown gyro fault: " + kind);
        }
    } else if (device == "mag" && parse_sensor_fault(kind, fault)) {
        magnetometer_.set_fault(fault);
    } else if (device == "st" && parse_sensor_fault(kind, fault)) {
        star_tracker_.set_fault(fault);
    } else if (device.size() == 4 && device.rfind("css", 0) == 0 && device[3] >= '0' && device[3] <= '5' &&
               parse_sensor_fault(kind, fault)) {
        sun_sensors_[static_cast<std::size_t>(device[3] - '0')].set_fault(fault);
    } else if (device.size() == 6 && device.rfind("wheel", 0) == 0 && device[5] >= '0' && device[5] <= '3' &&
               kind == "seize") {
        plant_.seize_wheel(static_cast<std::size_t>(device[5] - '0'));
    } else if (device == "nvm" && kind == "flip" && words.size() == 5) {
        nvm_.flip_bit(static_cast<std::size_t>(parse_value(words[3])), static_cast<unsigned>(parse_value(words[4])));
    } else {
        throw std::runtime_error("unknown fault: " + device + " " + kind);
    }
}

void Harness::send_command(const EncodedCommand& command) {
    std::vector<std::uint8_t> packet(fsw::kCommandOverhead + command.args.size());
    const auto size =
        fsw::build_command_packet(dict::kCommandApid, command_sequence_++, command.opcode, command.args, packet);
    if (!size.ok()) {
        throw std::runtime_error("cannot build command packet");
    }
    command_sequence_ &= fsw::kSequenceCountMask;
    send_packet(packet);
}

void Harness::send_packet(std::span<const std::uint8_t> packet) {
    std::vector<std::uint8_t> frame(fsw::cobs_max_encoded_size(packet.size()) + 1);
    const auto encoded = fsw::cobs_encode(packet, frame);
    frame.resize(encoded.value() + 1);
    frame.back() = fsw::kCobsDelimiter;
    if (!link_.ground_send(frame).ok()) {
        throw std::runtime_error("uplink buffer full");
    }
}

void Harness::drain_downlink() {
    std::array<std::uint8_t, 2048> buffer{};
    for (std::size_t count = link_.ground_receive(buffer); count > 0; count = link_.ground_receive(buffer)) {
        const auto bytes = std::span<const std::uint8_t>{buffer}.first(count);
        telemetry_hash_.add(bytes);
        telemetry_bytes_ += count;
        if (record_.is_open()) {
            record_.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(count));
        }
        for (const std::uint8_t byte : bytes) {
            if (deframer_.push(byte)) {
                handle_packet(deframer_.frame());
            }
        }
    }
}

void Harness::handle_packet(std::span<const std::uint8_t> packet) {
    const auto view = fsw::parse_telemetry_packet(packet);
    if (!view.ok()) {
        ++decode_errors_;
        return;
    }
    ++telemetry_packets_;
    fsw::ByteReader reader{view.value().payload};
    switch (view.value().header.apid) {
        case dict::tlm::Event::kApid: {
            dict::tlm::Event event{};
            if (!event.decode(reader)) {
                ++decode_errors_;
                break;
            }
            ++event_counts_[event.event_id];
            if (events_.size() < kMaxReportedEvents) {
                EventLine line;
                line.time_s = static_cast<double>(event.time_us) * 1e-6;
                line.name = std::string{reflect::name_of(reflect::kEventNames, event.event_id)};
                line.severity = severity_name(event.severity);
                std::copy(event.args.begin(), event.args.end(), line.args);
                events_.push_back(line);
            }
            break;
        }
        case dict::tlm::CmdAck::kApid: {
            dict::tlm::CmdAck ack{};
            if (!ack.decode(reader)) {
                ++decode_errors_;
                break;
            }
            ++ack_count_;
            last_ack_ = ack;
            if (ack.stage == static_cast<std::uint8_t>(dict::AckStage::kRejected)) {
                last_reject_ = ack;
            }
            break;
        }
        case dict::tlm::ParamValue::kApid: {
            dict::tlm::ParamValue value{};
            if (value.decode(reader)) {
                last_param_value_ = value.value;
            }
            break;
        }
        case dict::tlm::HkSystem::kApid: {
            dict::tlm::HkSystem hk{};
            if (hk.decode(reader)) {
                last_hk_ = hk;
            }
            break;
        }
        default:
            break;
    }
}

void Harness::write_truth_packet() {
    auto f3 = [](const Vec3& v) {
        return std::array<float, 3>{static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
    };
    dict::tlm::SimTruth truth{};
    const fsw::Quat& q = plant_.attitude();
    truth.q_true = {static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
    truth.rate_true_rps = f3(plant_.rate_rps());
    truth.point_err_deg = static_cast<float>(pointing_error_deg());
    truth.est_err_deg = static_cast<float>(estimate_error_deg());
    truth.sun_angle_deg = static_cast<float>(sun_angle_deg());
    for (std::size_t i = 0; i < sim::kWheelCount; ++i) {
        truth.wheel_speed_rps[i] = static_cast<float>(plant_.wheel_speed_rps()[i]);
    }
    truth.wheel_momentum_nms = f3(plant_.wheel_momentum_body());
    truth.gyro_bias_rps = f3(plant_.gyro_bias_rps(fsw_->gyros().selected()));
    truth.disturbance_nm = f3(plant_.disturbance_torque_nm());
    truth.in_eclipse = plant_.in_eclipse() ? 1 : 0;
    truth.position_km = f3(plant_.orbit().r_eci_m * 1e-3);

    std::array<std::uint8_t, dict::tlm::SimTruth::kSize> payload{};
    fsw::ByteWriter writer{payload};
    truth.encode(writer);
    std::array<std::uint8_t, fsw::kTelemetryOverhead + dict::tlm::SimTruth::kSize> packet{};
    const auto size =
        fsw::build_telemetry_packet(dict::tlm::SimTruth::kApid, truth_sequence_, clock_.now_us(), payload, packet);
    truth_sequence_ = static_cast<std::uint16_t>((truth_sequence_ + 1U) & fsw::kSequenceCountMask);
    std::array<std::uint8_t, fsw::cobs_max_encoded_size(sizeof(packet)) + 1> frame{};
    const auto encoded = fsw::cobs_encode(std::span{packet}.first(size.value()), frame);
    frame[encoded.value()] = fsw::kCobsDelimiter;
    const auto bytes = std::span<const std::uint8_t>{frame}.first(encoded.value() + 1);
    truth_hash_.add(bytes);
    if (record_.is_open()) {
        record_.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }
}

void Harness::check(const Condition& condition, const Signal& signal, double value, const std::string& where) {
    const double actual = signal();
    std::ostringstream text;
    text << condition.text << " [" << where << "] actual " << actual;
    if (compare(actual, condition.op, value)) {
        result_.checks_passed.push_back(text.str());
    } else {
        result_.failures.push_back(text.str());
    }
}

void Harness::evaluate(double now_s) {
    for (Window& window : windows_) {
        if (window.violated || now_s < window.spec.from_s || now_s > window.spec.to_s) {
            continue;
        }
        ++window.samples;
        const double actual = window.signal();
        if (!compare(actual, window.spec.condition.op, window.value)) {
            window.violated = true;
            std::ostringstream text;
            text << window.spec.condition.text << " [" << window.spec.from_s << ".." << window.spec.to_s
                 << " s] violated at t=" << now_s << " s, actual " << actual;
            result_.failures.push_back(text.str());
        }
    }
    for (MeasureState& measure : measures_) {
        if (measure.done || now_s < measure.spec.after_s) {
            continue;
        }
        if (compare(measure.signal(), measure.spec.condition.op, measure.value)) {
            if (std::isnan(measure.candidate_s)) {
                measure.candidate_s = now_s;
            }
            if (now_s - measure.candidate_s >= measure.spec.hold_s) {
                measure.done = true;
                result_.measures[measure.spec.name] = measure.candidate_s;
            }
        } else {
            measure.candidate_s = kNaN;
        }
    }
    for (StatState& stat : stats_) {
        if (now_s >= stat.spec.from_s && now_s <= stat.spec.to_s) {
            stat.samples.push_back(stat.signal());
        }
    }
}

RunResult Harness::run() {
    result_.name = scenario_.name;
    result_.seed = seed_;
    result_.duration_s = scenario_.duration_s;
    result_.profiled = options_.profile;

    const std::uint32_t period_us = fsw::app::kBasePeriodUs;
    const auto total_frames = static_cast<std::uint64_t>(std::llround(scenario_.duration_s * 1e6 / period_us));
    const auto wall_start = std::chrono::steady_clock::now();
    std::uint64_t executed_frames = 0;

    while (frame_ < total_frames) {
        const std::uint64_t frame_start_us = frame_ * period_us;
        const double now_s = static_cast<double>(frame_start_us) * 1e-6;
        clock_.set_us(frame_start_us);
        run_actions(now_s);

        {
            const alloc_guard::FlightScope scope;
            fsw_->run_frame();
        }
        ++executed_frames;

        const std::uint64_t elapsed_us = clock_.now_us() - frame_start_us;
        const auto missed = static_cast<std::uint32_t>(elapsed_us / period_us);
        std::uint64_t next_tick = fsw_->executive().tick();
        if (watchdog_timer_.expired()) {
            ++watchdog_resets_;
            boot(dict::ResetCause::kWatchdog);
            next_tick = 0;
        } else if (missed > 0) {
            fsw_->executive().skip_ticks(missed);
            next_tick = fsw_->executive().tick();
        }
        drain_downlink();

        const std::uint64_t phase_base = next_tick + 20ULL * (missed / 20U + 1U) - missed;
        for (std::uint32_t i = 0; i <= missed; ++i) {
            plant_.step(fsw::app::kFastPeriodS, phase_base + i);
        }
        frame_ += 1U + missed;

        if (frame_ % truth_period_frames_ < 1U + missed) {
            write_truth_packet();
        }
        if (frame_ % kCheckDivisor < 1U + missed) {
            evaluate(static_cast<double>(frame_ * period_us) * 1e-6);
        }
    }
    clock_.set_us(total_frames * period_us);

    for (StatState& stat : stats_) {
        StatResult summary;
        summary.name = stat.spec.name;
        summary.signal = stat.spec.signal;
        summary.samples = stat.samples.size();
        if (!stat.samples.empty()) {
            double sum = 0.0;
            double sum_squares = 0.0;
            summary.min = stat.samples.front();
            summary.max = stat.samples.front();
            std::vector<double> magnitudes;
            magnitudes.reserve(stat.samples.size());
            for (const double sample : stat.samples) {
                sum += sample;
                sum_squares += sample * sample;
                summary.min = std::min(summary.min, sample);
                summary.max = std::max(summary.max, sample);
                magnitudes.push_back(std::fabs(sample));
            }
            const auto n = static_cast<double>(stat.samples.size());
            summary.mean = sum / n;
            summary.rms = std::sqrt(sum_squares / n);
            std::sort(magnitudes.begin(), magnitudes.end());
            const auto rank = static_cast<std::size_t>(std::ceil(0.9973 * n)) - 1;
            summary.p9973 = magnitudes[std::min(rank, magnitudes.size() - 1)];
        }
        result_.stats.push_back(summary);
    }
    run_actions(scenario_.duration_s);
    drain_downlink();

    for (const Window& window : windows_) {
        if (!window.violated) {
            std::ostringstream text;
            text << window.spec.condition.text << " [" << window.spec.from_s << ".." << window.spec.to_s
                 << " s] held for " << window.samples << " samples";
            if (window.samples == 0) {
                result_.failures.push_back(text.str() + " (window never evaluated)");
            } else {
                result_.checks_passed.push_back(text.str());
            }
        }
    }

    const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
    result_.frames = executed_frames;
    result_.wall_s = wall_s;
    result_.speedup = wall_s > 0.0 ? scenario_.duration_s / wall_s : 0.0;
    result_.telemetry_hash = telemetry_hash_.value();
    result_.truth_hash = truth_hash_.value();
    result_.telemetry_bytes = telemetry_bytes_;
    result_.telemetry_packets = telemetry_packets_;
    result_.init_allocations = alloc_guard::init_allocations();
    result_.post_init_allocations = alloc_guard::violations();
    result_.watchdog_resets = watchdog_resets_;
    result_.events = events_;
    if (decode_errors_ + deframer_.frame_errors() != 0) {
        result_.failures.push_back("ground decoder rejected " +
                                   std::to_string(decode_errors_ + deframer_.frame_errors()) + " downlink frames");
    }

    const fsw::CyclicExecutive& executive = fsw_->executive();
    auto timing = [](const std::string& name, const fsw::ExecStats& stats) {
        TaskTiming t;
        t.name = name;
        t.runs = stats.runs;
        t.mean_ns = stats.runs == 0 ? 0.0 : static_cast<double>(stats.total_ns) / stats.runs;
        t.max_ns = stats.max_ns;
        t.overruns = stats.overruns;
        return t;
    };
    for (std::size_t i = 0; i < executive.task_count(); ++i) {
        result_.timing.push_back(timing(std::string{reflect::name_of(reflect::kTaskIdNames, executive.task(i).id)},
                                        executive.task_stats(i)));
    }
    result_.frame_timing = timing("FRAME", executive.frame_stats());

    result_.passed = result_.failures.empty();
    return result_;
}

std::string json_escape(const std::string& text) {
    std::string out;
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out += '\\';
        }
        out += c;
    }
    return out;
}

std::string json_number(double value) {
    if (std::isnan(value) || std::isinf(value)) {
        return "null";
    }
    std::ostringstream out;
    out << std::setprecision(12) << value;
    return out.str();
}

std::string hex64(std::uint64_t value) {
    char buffer[20];
    std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(value));
    return buffer;
}

}

std::string RunResult::to_json() const {
    std::ostringstream out;
    auto string_list = [&](const std::vector<std::string>& items) {
        out << "[";
        for (std::size_t i = 0; i < items.size(); ++i) {
            out << (i == 0 ? "" : ",") << "\n    \"" << json_escape(items[i]) << "\"";
        }
        out << (items.empty() ? "]" : "\n  ]");
    };
    auto task = [&](const TaskTiming& t) {
        out << "{\"name\": \"" << t.name << "\", \"runs\": " << t.runs << ", \"mean_ns\": " << json_number(t.mean_ns)
            << ", \"max_ns\": " << t.max_ns << ", \"overruns\": " << t.overruns << "}";
    };

    out << "{\n";
    out << "  \"name\": \"" << json_escape(name) << "\",\n";
    out << "  \"seed\": " << seed << ",\n";
    out << "  \"duration_s\": " << json_number(duration_s) << ",\n";
    out << "  \"passed\": " << (passed ? "true" : "false") << ",\n";
    out << "  \"failures\": ";
    string_list(failures);
    out << ",\n  \"checks_passed\": ";
    string_list(checks_passed);
    out << ",\n  \"measures\": {";
    std::size_t index = 0;
    for (const auto& [key, value] : measures) {
        out << (index++ == 0 ? "" : ", ") << "\"" << key << "\": " << json_number(value);
    }
    out << "},\n  \"stats\": {";
    for (std::size_t i = 0; i < stats.size(); ++i) {
        const StatResult& s = stats[i];
        out << (i == 0 ? "" : ",") << "\n    \"" << s.name << "\": {\"signal\": \"" << s.signal
            << "\", \"samples\": " << s.samples << ", \"mean\": " << json_number(s.mean)
            << ", \"rms\": " << json_number(s.rms) << ", \"min\": " << json_number(s.min)
            << ", \"max\": " << json_number(s.max) << ", \"p9973\": " << json_number(s.p9973) << "}";
    }
    out << (stats.empty() ? "}" : "\n  }") << ",\n";
    out << "  \"frames\": " << frames << ",\n";
    out << "  \"wall_s\": " << json_number(wall_s) << ",\n";
    out << "  \"speedup\": " << json_number(speedup) << ",\n";
    out << "  \"telemetry_hash\": \"" << hex64(telemetry_hash) << "\",\n";
    out << "  \"truth_hash\": \"" << hex64(truth_hash) << "\",\n";
    out << "  \"telemetry_bytes\": " << telemetry_bytes << ",\n";
    out << "  \"telemetry_packets\": " << telemetry_packets << ",\n";
    out << "  \"init_allocations\": " << init_allocations << ",\n";
    out << "  \"post_init_allocations\": " << post_init_allocations << ",\n";
    out << "  \"watchdog_resets\": " << watchdog_resets << ",\n";
    out << "  \"profiled\": " << (profiled ? "true" : "false") << ",\n";
    out << "  \"timing\": [";
    for (std::size_t i = 0; i < timing.size(); ++i) {
        out << (i == 0 ? "" : ",") << "\n    ";
        task(timing[i]);
    }
    out << "\n  ],\n  \"frame_timing\": ";
    task(frame_timing);
    out << ",\n  \"events\": [";
    for (std::size_t i = 0; i < events.size(); ++i) {
        const EventLine& e = events[i];
        out << (i == 0 ? "" : ",") << "\n    {\"t\": " << json_number(e.time_s) << ", \"name\": \"" << e.name
            << "\", \"severity\": \"" << e.severity << "\", \"args\": [" << e.args[0] << ", " << e.args[1] << ", "
            << e.args[2] << ", " << e.args[3] << "]}";
    }
    out << (events.empty() ? "]" : "\n  ]") << "\n}\n";
    return out.str();
}

RunResult run_scenario(const Scenario& scenario, const RunOptions& options) {
    Harness harness{scenario, options};
    return harness.run();
}

}

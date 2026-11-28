#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include "fsw/dict/commands.hpp"
#include "fsw/dict/events.hpp"
#include "fsw/dict/params.hpp"
#include "fsw/dict/reflect.hpp"
#include "fsw/dict/telemetry.hpp"

using namespace fsw;

namespace {

struct Counter {
    std::uint64_t next{1};
    template <typename T>
    void operator()(const char*, T& field) {
        field = static_cast<T>(next++ * 37U);
    }
    template <typename T, std::size_t N>
    void operator()(const char*, std::array<T, N>& field) {
        for (T& element : field) {
            element = static_cast<T>(next++ * 37U);
        }
    }
};

template <typename Packet>
void expect_round_trip(Packet& packet) {
    dict::reflect::visit(packet, Counter{});
    std::vector<std::uint8_t> bytes(Packet::kSize);
    ByteWriter writer{bytes};
    packet.encode(writer);
    ASSERT_TRUE(writer.ok());
    EXPECT_EQ(writer.size(), Packet::kSize) << "kSize must equal the encoded size";

    Packet decoded{};
    ByteReader reader{bytes};
    ASSERT_TRUE(decoded.decode(reader));
    EXPECT_EQ(reader.remaining(), 0U);
    std::vector<std::uint8_t> again(Packet::kSize);
    ByteWriter rewriter{again};
    decoded.encode(rewriter);
    EXPECT_EQ(bytes, again) << "decode(encode(x)) must reproduce x";

    Packet truncated{};
    if (Packet::kSize > 0) {
        ByteReader short_reader{std::span{bytes}.first(Packet::kSize - 1)};
        EXPECT_FALSE(truncated.decode(short_reader));
    }
}

}

TEST(Dictionary, EveryTelemetryPacketRoundTrips) {
    int count = 0;
    dict::reflect::for_each_telemetry([&](std::string_view name, auto& packet) {
        SCOPED_TRACE(std::string{name});
        expect_round_trip(packet);
        ++count;
    });
    EXPECT_GE(count, 8);
}

TEST(Dictionary, EveryCommandRoundTripsAndIsInTheTable) {
    for (const auto& entry : dict::reflect::kCommandNames) {
        SCOPED_TRACE(std::string{entry.name});
        const bool known = dict::reflect::with_command(static_cast<std::uint16_t>(entry.value), [&](auto& command) {
            using Command = std::remove_reference_t<decltype(command)>;
            expect_round_trip(command);
            const dict::CommandDescriptor* descriptor = dict::find_command(Command::kOpcode);
            ASSERT_NE(descriptor, nullptr);
            EXPECT_EQ(descriptor->arg_size, Command::kSize);
            EXPECT_EQ(descriptor->allowed_modes, Command::kAllowedModes);
        });
        EXPECT_TRUE(known);
    }
    EXPECT_EQ(dict::reflect::kCommandNames.size(), dict::kCommands.size());
    EXPECT_EQ(dict::find_command(0x7FFF), nullptr);
}

TEST(Dictionary, CommandTableIsSortedAndFitsTheBuffers) {
    std::uint16_t previous = 0;
    for (const auto& descriptor : dict::kCommands) {
        EXPECT_GT(descriptor.opcode, previous);
        previous = descriptor.opcode;
        EXPECT_LE(descriptor.arg_size, dict::kMaxCommandArgSize);
        EXPECT_NE(descriptor.allowed_modes, 0) << "a command allowed in no mode is a dictionary error";
    }
}

TEST(Dictionary, TelemetryDescriptorsAreUniqueAndSized) {
    std::set<std::uint16_t> apids;
    for (const auto& descriptor : dict::kTelemetry) {
        EXPECT_TRUE(apids.insert(descriptor.apid).second);
        EXPECT_LE(descriptor.apid, 0x7FF);
        EXPECT_LE(descriptor.size, dict::kMaxTelemetrySize);
    }
    EXPECT_EQ(apids.count(dict::tlm::SimTruth::kApid), 0U) << "simulator packets are not flight telemetry";
}

TEST(Dictionary, RangeChecksFollowTheDictionary) {
    dict::cmd::SetMode set_mode{};
    set_mode.mode = 0;
    EXPECT_FALSE(set_mode.in_range());
    set_mode.mode = 1;
    EXPECT_TRUE(set_mode.in_range());
    set_mode.mode = 4;
    EXPECT_TRUE(set_mode.in_range());
    set_mode.mode = 5;
    EXPECT_FALSE(set_mode.in_range());

    dict::cmd::OrbitUpdate orbit{};
    EXPECT_TRUE(orbit.in_range());
    orbit.v_eci_mps[2] = 1.3e4;
    EXPECT_FALSE(orbit.in_range()) << "array elements are checked individually";
    orbit.v_eci_mps[2] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(orbit.in_range());
}

namespace {

struct RecordingHandler {
    int noops{0};
    std::uint8_t last_mode{0};
    dict::AckReason on(const dict::cmd::Noop&) {
        ++noops;
        return dict::AckReason::kOk;
    }
    dict::AckReason on(const dict::cmd::SetMode& command) {
        last_mode = command.mode;
        return dict::AckReason::kOk;
    }
    template <typename Command>
    dict::AckReason on(const Command&) {
        return dict::AckReason::kExecFailed;
    }
};

}

TEST(Dictionary, DispatchRoutesByOpcodeAndReportsUnknown) {
    RecordingHandler handler;
    EXPECT_EQ(dict::dispatch(handler, dict::cmd::Noop::kOpcode, {}), dict::AckReason::kOk);
    const std::array<std::uint8_t, 1> mode{3};
    EXPECT_EQ(dict::dispatch(handler, dict::cmd::SetMode::kOpcode, mode), dict::AckReason::kOk);
    EXPECT_EQ(handler.noops, 1);
    EXPECT_EQ(handler.last_mode, 3);
    EXPECT_EQ(dict::dispatch(handler, dict::cmd::SetMode::kOpcode, {}), dict::AckReason::kBadLength);
    EXPECT_EQ(dict::dispatch(handler, 0x7FFF, {}), dict::AckReason::kUnknownOpcode);
}

TEST(Dictionary, TypedEventEmittersWriteIdSeverityAndArguments) {
    SimClock clock;
    EventLog log{clock};
    dict::event::mode_change(log, 1, 2, 0);
    dict::event::monitor_tripped(log, 8, 5, 1.5F);
    auto record = log.pop().value();
    EXPECT_EQ(record.id, static_cast<std::uint16_t>(dict::EventId::kModeChange));
    EXPECT_EQ(record.severity, Severity::kInfo);
    EXPECT_EQ(record.args[1], 2U);
    record = log.pop().value();
    EXPECT_EQ(record.severity, Severity::kWarning);
    EXPECT_EQ(std::bit_cast<float>(record.args[2]), 1.5F);
}

TEST(Dictionary, ParameterDefaultsAreInsideTheirRanges) {
    for (const auto& descriptor : dict::kParams) {
        EXPECT_LE(descriptor.min, descriptor.default_value);
        EXPECT_LE(descriptor.default_value, descriptor.max);
    }
    EXPECT_EQ(dict::reflect::kParamNames.size(), dict::kParamCount);
}

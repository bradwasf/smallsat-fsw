#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

#include "fsw/comms/cobs.hpp"
#include "fsw/comms/command_sequencer.hpp"
#include "fsw/comms/command_validator.hpp"
#include "fsw/comms/link.hpp"
#include "fsw/comms/space_packet.hpp"
#include "fsw/comms/telemetry_scheduler.hpp"
#include "fsw/core/crc.hpp"

using namespace fsw;
using dict::AckReason;
using dict::Mode;

namespace {

std::vector<std::uint8_t> command_packet(std::uint16_t opcode, const std::vector<std::uint8_t>& args,
                                         std::uint16_t sequence = 5, std::uint16_t apid = dict::kCommandApid) {
    std::vector<std::uint8_t> out(kCommandOverhead + args.size());
    const auto size = build_command_packet(apid, sequence, opcode, args, out);
    EXPECT_TRUE(size.ok());
    return out;
}

void fix_crc(std::vector<std::uint8_t>& packet) {
    const std::uint16_t crc = crc16_ccitt(std::span{packet}.first(packet.size() - 2));
    packet[packet.size() - 2] = static_cast<std::uint8_t>(crc >> 8);
    packet[packet.size() - 1] = static_cast<std::uint8_t>(crc & 0xFF);
}

template <typename Command>
std::vector<std::uint8_t> encode(const Command& command) {
    std::vector<std::uint8_t> bytes(Command::kSize);
    ByteWriter writer{bytes};
    command.encode(writer);
    EXPECT_TRUE(writer.ok());
    return bytes;
}

}

TEST(SpacePacket, PrimaryHeaderBitLayout) {
    PrimaryHeader header{};
    header.type = PacketType::kTelecommand;
    header.apid = 0x0C0;
    header.sequence_count = 0x1234;
    header.data_length = 0x0007;
    std::array<std::uint8_t, 6> bytes{};
    encode_primary_header(header, bytes);
    const std::array<std::uint8_t, 6> expected{0x18, 0xC0, 0xD2, 0x34, 0x00, 0x07};
    EXPECT_EQ(bytes, expected);

    const auto decoded = decode_primary_header(bytes);
    ASSERT_TRUE(decoded.ok());
    EXPECT_EQ(decoded.value().apid, 0x0C0);
    EXPECT_EQ(decoded.value().type, PacketType::kTelecommand);
    EXPECT_EQ(decoded.value().sequence_count, 0x1234);
    EXPECT_EQ(decoded.value().packet_size(), 14U);
    EXPECT_EQ(decode_primary_header(std::span{bytes}.first(5)).error(), Error::kTruncated);
}

TEST(SpacePacket, TelemetryRoundTripWithTimestamp) {
    const std::array<std::uint8_t, 5> payload{1, 2, 3, 4, 5};
    std::array<std::uint8_t, 64> buffer{};
    const std::uint64_t time_us = 123'456'789'500ULL;
    const auto size = build_telemetry_packet(0x020, 77, time_us, payload, buffer);
    ASSERT_TRUE(size.ok());
    EXPECT_EQ(size.value(), kTelemetryOverhead + payload.size());

    const auto view = parse_telemetry_packet(std::span{buffer}.first(size.value()));
    ASSERT_TRUE(view.ok());
    EXPECT_EQ(view.value().header.apid, 0x020);
    EXPECT_EQ(view.value().header.sequence_count, 77);
    EXPECT_EQ(view.value().payload.size(), payload.size());
    EXPECT_EQ(view.value().payload[4], 5);
    EXPECT_NEAR(static_cast<double>(view.value().time_us), static_cast<double>(time_us), 16.0);
}

TEST(SpacePacket, TelemetryParseRejectsCorruption) {
    const std::array<std::uint8_t, 3> payload{9, 8, 7};
    std::array<std::uint8_t, 64> buffer{};
    const std::size_t size = build_telemetry_packet(0x010, 0, 0, payload, buffer).value();
    for (std::size_t bit = 0; bit < size * 8; ++bit) {
        auto corrupted = buffer;
        corrupted[bit / 8] ^= static_cast<std::uint8_t>(1U << (bit % 8));
        EXPECT_FALSE(parse_telemetry_packet(std::span{corrupted}.first(size)).ok()) << bit;
    }
    EXPECT_EQ(parse_telemetry_packet(std::span{buffer}.first(size - 1)).error(), Error::kCrcMismatch);
    EXPECT_EQ(parse_telemetry_packet(std::span{buffer}.first(4)).error(), Error::kTruncated);
}

TEST(SpacePacket, BuildRejectsBadArguments) {
    std::array<std::uint8_t, 16> small{};
    const std::array<std::uint8_t, 8> payload{};
    EXPECT_EQ(build_telemetry_packet(0x010, 0, 0, payload, small).error(), Error::kOutOfRange);
    std::array<std::uint8_t, 64> buffer{};
    EXPECT_EQ(build_telemetry_packet(0x800, 0, 0, payload, buffer).error(), Error::kOutOfRange);
}

TEST(Cobs, KnownVectors) {
    const std::vector<std::pair<std::vector<std::uint8_t>, std::vector<std::uint8_t>>> vectors{
        {{0x00}, {0x01, 0x01}},
        {{0x00, 0x00}, {0x01, 0x01, 0x01}},
        {{0x11, 0x22, 0x00, 0x33}, {0x03, 0x11, 0x22, 0x02, 0x33}},
        {{0x11, 0x22, 0x33, 0x44}, {0x05, 0x11, 0x22, 0x33, 0x44}},
        {{0x11, 0x00, 0x00, 0x00}, {0x02, 0x11, 0x01, 0x01, 0x01}},
        {{}, {0x01}},
    };
    for (const auto& [raw, encoded] : vectors) {
        std::array<std::uint8_t, 16> out{};
        const auto size = cobs_encode(raw, out);
        ASSERT_TRUE(size.ok());
        EXPECT_EQ(std::vector<std::uint8_t>(out.begin(), out.begin() + static_cast<long>(size.value())), encoded);
        std::array<std::uint8_t, 16> back{};
        const auto decoded = cobs_decode(encoded, back);
        ASSERT_TRUE(decoded.ok());
        EXPECT_EQ(std::vector<std::uint8_t>(back.begin(), back.begin() + static_cast<long>(decoded.value())), raw);
    }
}

TEST(Cobs, RoundTripAllLengthsIncluding254ByteBlocks) {
    std::mt19937 rng{1234};
    for (std::size_t length = 0; length <= 600; ++length) {
        for (const int zero_percent : {0, 5, 100}) {
            std::vector<std::uint8_t> raw(length);
            for (auto& byte : raw) {
                const bool zero = static_cast<int>(rng() % 100) < zero_percent;
                byte = zero ? 0 : static_cast<std::uint8_t>(1 + rng() % 255);
            }
            std::vector<std::uint8_t> encoded(cobs_max_encoded_size(length));
            const auto encoded_size = cobs_encode(raw, encoded);
            ASSERT_TRUE(encoded_size.ok());
            encoded.resize(encoded_size.value());
            for (const auto byte : encoded) {
                ASSERT_NE(byte, 0) << "encoded data must not contain the delimiter";
            }
            std::vector<std::uint8_t> decoded(length + 1);
            const auto decoded_size = cobs_decode(encoded, decoded);
            ASSERT_TRUE(decoded_size.ok());
            decoded.resize(decoded_size.value());
            ASSERT_EQ(decoded, raw) << "length " << length;
        }
    }
}

TEST(Cobs, DecodeRejectsMalformedInput) {
    std::array<std::uint8_t, 16> out{};
    EXPECT_EQ(cobs_decode(std::vector<std::uint8_t>{0x05, 0x11, 0x22}, out).error(), Error::kMalformed);
    EXPECT_EQ(cobs_decode(std::vector<std::uint8_t>{0x02, 0x00}, out).error(), Error::kMalformed);
    EXPECT_EQ(cobs_decode(std::vector<std::uint8_t>{0x00}, out).error(), Error::kMalformed);
    std::array<std::uint8_t, 2> tiny{};
    EXPECT_EQ(cobs_decode(std::vector<std::uint8_t>{0x04, 1, 2, 3}, tiny).error(), Error::kFull);
    EXPECT_EQ(cobs_encode(std::vector<std::uint8_t>{1, 2, 3}, tiny).error(), Error::kFull);
}

TEST(CobsDeframer, ReassemblesFramesSplitAcrossPushesAndResynchronises) {
    CobsDeframer<32> deframer;
    std::vector<std::vector<std::uint8_t>> frames;
    auto feed = [&](const std::vector<std::uint8_t>& bytes) {
        for (const auto byte : bytes) {
            if (deframer.push(byte)) {
                frames.emplace_back(deframer.frame().begin(), deframer.frame().end());
            }
        }
    };
    feed({0x03, 0x11});
    feed({0x22, 0x02, 0x33, 0x00});
    feed({0x00, 0x00});
    feed({0x09, 0x01, 0x00});
    feed({0x02, 0x7F, 0x00});
    std::vector<std::uint8_t> oversized(100, 0x55);
    feed(oversized);
    feed({0x00, 0x02, 0x01, 0x00});

    ASSERT_EQ(frames.size(), 3U);
    EXPECT_EQ(frames[0], (std::vector<std::uint8_t>{0x11, 0x22, 0x00, 0x33}));
    EXPECT_EQ(frames[1], (std::vector<std::uint8_t>{0x7F}));
    EXPECT_EQ(frames[2], (std::vector<std::uint8_t>{0x01}));
    EXPECT_EQ(deframer.frame_errors(), 2U);
    EXPECT_EQ(deframer.frames(), 3U);
}

TEST(CommandValidator, AcceptsValidCommandAndCopiesArguments) {
    dict::cmd::SetMode set_mode{};
    set_mode.mode = static_cast<std::uint8_t>(Mode::kSunSafe);
    const auto packet = command_packet(dict::cmd::SetMode::kOpcode, encode(set_mode), 42);
    ValidatedCommand command;
    const CommandVerdict verdict = validate_command_packet(packet, Mode::kDetumble, command);
    EXPECT_TRUE(verdict.accepted());
    EXPECT_EQ(verdict.opcode, dict::cmd::SetMode::kOpcode);
    EXPECT_EQ(verdict.sequence_count, 42);
    EXPECT_EQ(command.opcode, dict::cmd::SetMode::kOpcode);
    ASSERT_EQ(command.arg_bytes().size(), 1U);
    EXPECT_EQ(command.arg_bytes()[0], static_cast<std::uint8_t>(Mode::kSunSafe));
}

TEST(CommandValidator, EachStageRejectsWithItsOwnReason) {
    ValidatedCommand command;
    const auto noop = command_packet(dict::cmd::Noop::kOpcode, {});

    EXPECT_EQ(validate_command_packet(std::span{noop}.first(5), Mode::kSafe, command).reason, AckReason::kTruncated);
    std::vector<std::uint8_t> huge(kMaxCommandPacketSize + 1, 0x11);
    EXPECT_EQ(validate_command_packet(huge, Mode::kSafe, command).reason, AckReason::kBadLength);

    auto corrupted = noop;
    corrupted[7] ^= 0x01;
    const auto crc_verdict = validate_command_packet(corrupted, Mode::kSafe, command);
    EXPECT_EQ(crc_verdict.reason, AckReason::kCrcMismatch);
    EXPECT_EQ(crc_verdict.opcode, kUnknownOpcode) << "nothing from a corrupted packet is trusted";

    auto telemetry_type = noop;
    telemetry_type[0] &= static_cast<std::uint8_t>(~0x10U);
    fix_crc(telemetry_type);
    EXPECT_EQ(validate_command_packet(telemetry_type, Mode::kSafe, command).reason, AckReason::kBadHeader);
    auto bad_version = noop;
    bad_version[0] |= 0x20;
    fix_crc(bad_version);
    EXPECT_EQ(validate_command_packet(bad_version, Mode::kSafe, command).reason, AckReason::kBadHeader);
    const auto wrong_apid = command_packet(dict::cmd::Noop::kOpcode, {}, 0, 0x123);
    EXPECT_EQ(validate_command_packet(wrong_apid, Mode::kSafe, command).reason, AckReason::kUnknownApid);
    auto bad_length_field = noop;
    bad_length_field[5] = 0x40;
    fix_crc(bad_length_field);
    EXPECT_EQ(validate_command_packet(bad_length_field, Mode::kSafe, command).reason, AckReason::kBadLength);

    const auto unknown = command_packet(0x7777, {});
    const auto unknown_verdict = validate_command_packet(unknown, Mode::kSafe, command);
    EXPECT_EQ(unknown_verdict.reason, AckReason::kUnknownOpcode);
    EXPECT_EQ(unknown_verdict.opcode, 0x7777) << "opcode is reported once the CRC has passed";

    const auto short_args = command_packet(dict::cmd::ParamSet::kOpcode, {0, 1});
    EXPECT_EQ(validate_command_packet(short_args, Mode::kSafe, command).reason, AckReason::kBadLength);
    const auto extra_args = command_packet(dict::cmd::Noop::kOpcode, {1});
    EXPECT_EQ(validate_command_packet(extra_args, Mode::kSafe, command).reason, AckReason::kBadLength);

    dict::cmd::SetMode bad_mode{};
    bad_mode.mode = 9;
    const auto out_of_range = command_packet(dict::cmd::SetMode::kOpcode, encode(bad_mode));
    EXPECT_EQ(validate_command_packet(out_of_range, Mode::kSafe, command).reason, AckReason::kArgOutOfRange);

    const auto wrong_mode = command_packet(dict::cmd::SetTargetNadir::kOpcode, {});
    EXPECT_EQ(validate_command_packet(wrong_mode, Mode::kSafe, command).reason, AckReason::kWrongMode);
    EXPECT_TRUE(validate_command_packet(wrong_mode, Mode::kNominalPointing, command).accepted());
}

TEST(CommandValidator, NanAndInfinityArgumentsAreOutOfRange) {
    ValidatedCommand command;
    for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
        dict::cmd::SetTargetInertial target{};
        target.q = {1.0F, 0.0F, bad, 0.0F};
        const auto packet = command_packet(dict::cmd::SetTargetInertial::kOpcode, encode(target));
        EXPECT_EQ(validate_command_packet(packet, Mode::kNominalPointing, command).reason, AckReason::kArgOutOfRange);
    }
}

TEST(CommandValidator, ModeTableMatchesDictionaryForEveryCommandAndMode) {
    ValidatedCommand command;
    for (const auto& descriptor : dict::kCommands) {
        for (std::uint8_t mode = 0; mode < dict::kModeCount; ++mode) {
            const std::vector<std::uint8_t> zero_args(descriptor.arg_size, 0);
            const auto packet = command_packet(descriptor.opcode, zero_args);
            const AckReason reason = validate_command_packet(packet, static_cast<Mode>(mode), command).reason;
            const bool allowed = (descriptor.allowed_modes & (1U << mode)) != 0;
            if (!allowed) {
                EXPECT_TRUE(reason == AckReason::kWrongMode || reason == AckReason::kArgOutOfRange);
            } else {
                EXPECT_TRUE(reason == AckReason::kOk || reason == AckReason::kArgOutOfRange);
            }
        }
    }
}

TEST(CommandValidator, StoredCommandsSkipPacketStagesOnly) {
    EXPECT_EQ(validate_stored_command(dict::cmd::Noop::kOpcode, {}, Mode::kSafe), AckReason::kOk);
    EXPECT_EQ(validate_stored_command(0x7777, {}, Mode::kSafe), AckReason::kUnknownOpcode);
    const std::array<std::uint8_t, 1> bad_mode{9};
    EXPECT_EQ(validate_stored_command(dict::cmd::SetMode::kOpcode, bad_mode, Mode::kSafe), AckReason::kArgOutOfRange);
    EXPECT_EQ(validate_stored_command(dict::cmd::SetTargetNadir::kOpcode, {}, Mode::kBoot), AckReason::kWrongMode);
}

namespace {

struct TelemetryFixture {
    SimClock clock;
    LoopbackLink<8192> link;
    TelemetryScheduler scheduler{clock, link};
    CobsDeframer<kMaxTelemetryPacketSize> deframer;

    static void produce(void* context, ByteWriter& writer) {
        const auto fill = *static_cast<std::uint8_t*>(context);
        while (writer.remaining() > 0) {
            writer.put_u8(fill);
        }
    }

    std::vector<std::uint16_t> drain() {
        std::vector<std::uint16_t> apids;
        std::array<std::uint8_t, 512> buffer{};
        for (std::size_t count = link.ground_receive(buffer); count > 0; count = link.ground_receive(buffer)) {
            for (std::size_t i = 0; i < count; ++i) {
                if (deframer.push(buffer[i])) {
                    const auto view = parse_telemetry_packet(deframer.frame());
                    EXPECT_TRUE(view.ok());
                    apids.push_back(view.value().header.apid);
                    sequence_counts.push_back(view.value().header.sequence_count);
                }
            }
        }
        return apids;
    }
    std::vector<std::uint16_t> sequence_counts;
};

std::uint8_t g_fill_a = 0xA1;
std::uint8_t g_fill_b = 0xB2;

}

TEST(TelemetryScheduler, PeriodicPacketsFollowTheirPeriods) {
    TelemetryFixture f;
    ASSERT_TRUE(f.scheduler.add_packet({0x100, 10, 1, 3}, &TelemetryFixture::produce, &g_fill_a).ok());
    ASSERT_TRUE(f.scheduler.add_packet({0x101, 10, 4, 3}, &TelemetryFixture::produce, &g_fill_b).ok());
    std::vector<std::uint16_t> all;
    for (int cycle = 0; cycle < 8; ++cycle) {
        f.scheduler.run_cycle(10'000);
        const auto apids = f.drain();
        all.insert(all.end(), apids.begin(), apids.end());
    }
    EXPECT_EQ(std::count(all.begin(), all.end(), 0x100), 8);
    EXPECT_EQ(std::count(all.begin(), all.end(), 0x101), 2);
    EXPECT_EQ(f.scheduler.counters().packets_sent, 10U);
    EXPECT_EQ(f.scheduler.counters().deferred, 0U);
    EXPECT_EQ(f.sequence_counts.front(), 0);
    EXPECT_EQ(f.sequence_counts.back(), 7);
}

TEST(TelemetryScheduler, PriorityOrderAndAsyncBeforePeriodic) {
    TelemetryFixture f;
    ASSERT_TRUE(f.scheduler.add_packet({0x300, 10, 1, 5}, &TelemetryFixture::produce, &g_fill_a).ok());
    ASSERT_TRUE(f.scheduler.add_packet({0x200, 10, 1, 2}, &TelemetryFixture::produce, &g_fill_b).ok());
    ASSERT_TRUE(f.scheduler.add_packet({0x041, 6, 0, 0}).ok());
    ASSERT_TRUE(f.scheduler.add_packet({0x040, 27, 0, 2}).ok());
    const std::array<std::uint8_t, 6> ack{1, 2, 3, 4, 5, 6};
    const std::array<std::uint8_t, 27> event{};
    ASSERT_TRUE(f.scheduler.queue_async(0x040, event).ok());
    ASSERT_TRUE(f.scheduler.queue_async(0x041, ack).ok());

    f.scheduler.run_cycle(10'000);
    EXPECT_EQ(f.drain(), (std::vector<std::uint16_t>{0x041, 0x040, 0x200, 0x300}));
}

TEST(TelemetryScheduler, ByteBudgetDefersLowPriorityAndNeverExceedsRate) {
    TelemetryFixture f;
    ASSERT_TRUE(f.scheduler.add_packet({0x100, 100, 1, 1}, &TelemetryFixture::produce, &g_fill_a).ok());
    ASSERT_TRUE(f.scheduler.add_packet({0x101, 100, 1, 2}, &TelemetryFixture::produce, &g_fill_a).ok());
    ASSERT_TRUE(f.scheduler.add_packet({0x102, 100, 1, 3}, &TelemetryFixture::produce, &g_fill_a).ok());

    const std::uint32_t budget = 250;
    const int cycles = 50;
    std::vector<std::uint16_t> all;
    for (int cycle = 0; cycle < cycles; ++cycle) {
        f.scheduler.run_cycle(budget);
        const auto apids = f.drain();
        all.insert(all.end(), apids.begin(), apids.end());
    }
    const auto& counters = f.scheduler.counters();
    EXPECT_LE(counters.bytes_sent, budget * cycles) << "long-run rate must not exceed the budget";
    EXPECT_EQ(std::count(all.begin(), all.end(), 0x100), cycles) << "highest priority is never delayed";
    EXPECT_EQ(std::count(all.begin(), all.end(), 0x101), cycles);
    EXPECT_LT(std::count(all.begin(), all.end(), 0x102), cycles / 2) << "lowest priority absorbs the shortfall";
    EXPECT_GT(std::count(all.begin(), all.end(), 0x102), 0) << "but is not starved forever";
    EXPECT_GT(counters.deferred, 0U);
    EXPECT_GT(counters.dropped, 0U);
}

TEST(TelemetryScheduler, AsyncQueueIsBoundedAndPacketsSurviveDeferral) {
    TelemetryFixture f;
    ASSERT_TRUE(f.scheduler.add_packet({0x041, 6, 0, 0}).ok());
    const std::array<std::uint8_t, 6> ack{};
    std::size_t queued = 0;
    for (std::size_t i = 0; i < TelemetryScheduler::kAsyncQueueDepth + 5; ++i) {
        if (f.scheduler.queue_async(0x041, ack).ok()) {
            ++queued;
        }
    }
    EXPECT_EQ(queued, TelemetryScheduler::kAsyncQueueDepth);
    EXPECT_EQ(f.scheduler.counters().async_rejected, 5U);
    EXPECT_EQ(f.scheduler.async_free(), 0U);

    std::size_t received = 0;
    for (int cycle = 0; cycle < 200 && received < queued; ++cycle) {
        f.scheduler.run_cycle(30);
        received += f.drain().size();
    }
    EXPECT_EQ(received, queued) << "queued asynchronous packets are delayed, never lost";
    EXPECT_EQ(f.scheduler.async_free(), TelemetryScheduler::kAsyncQueueDepth);
}

TEST(TelemetryScheduler, SetPeriodAndRegistrationErrors) {
    TelemetryFixture f;
    ASSERT_TRUE(f.scheduler.add_packet({0x100, 10, 10, 3}, &TelemetryFixture::produce, &g_fill_a).ok());
    ASSERT_TRUE(f.scheduler.add_packet({0x041, 6, 0, 0}).ok());
    EXPECT_EQ(f.scheduler.add_packet({0x100, 10, 1, 3}, &TelemetryFixture::produce, &g_fill_a).error(),
              Error::kInvalidArgument);
    EXPECT_EQ(f.scheduler.add_packet({0x105, 10, 1, 3}).error(), Error::kInvalidArgument)
        << "periodic needs a producer";
    EXPECT_EQ(f.scheduler.set_period(0x999, 1).error(), Error::kNotFound);
    EXPECT_EQ(f.scheduler.set_period(0x041, 1).error(), Error::kInvalidArgument) << "async packets have no period";
    EXPECT_EQ(f.scheduler.queue_async(0x100, {}).error(), Error::kInvalidArgument);

    ASSERT_TRUE(f.scheduler.set_period(0x100, 2).ok());
    std::size_t count = 0;
    for (int cycle = 0; cycle < 10; ++cycle) {
        f.scheduler.run_cycle(10'000);
        count += f.drain().size();
    }
    EXPECT_EQ(count, 5U);
}

namespace {

dict::cmd::SeqAppend entry(dict::SeqTimeType type, std::uint32_t time_ms, std::uint16_t opcode,
                           const std::vector<std::uint8_t>& args = {}) {
    dict::cmd::SeqAppend command{};
    command.time_type = static_cast<std::uint8_t>(type);
    command.time_ms = time_ms;
    command.opcode = opcode;
    command.arg_len = static_cast<std::uint8_t>(args.size());
    std::copy(args.begin(), args.end(), command.args.begin());
    return command;
}

}

TEST(CommandSequencer, RelativeAndAbsoluteTimeTags) {
    CommandSequencer sequencer;
    using dict::SeqTimeType;
    ASSERT_TRUE(sequencer.append(entry(SeqTimeType::kRelative, 1000, dict::cmd::Noop::kOpcode)).ok());
    ASSERT_TRUE(sequencer.append(entry(SeqTimeType::kRelative, 500, dict::cmd::SetMode::kOpcode, {2})).ok());
    ASSERT_TRUE(sequencer.append(entry(SeqTimeType::kAbsolute, 20'000, dict::cmd::Noop::kOpcode)).ok());
    EXPECT_EQ(sequencer.count(), 3);

    EXPECT_EQ(sequencer.poll(0).error(), Error::kEmpty) << "not started";
    ASSERT_TRUE(sequencer.start(10'000'000).ok());
    EXPECT_EQ(sequencer.state(), dict::SeqState::kRunning);

    EXPECT_FALSE(sequencer.poll(10'999'999).ok());
    const auto first = sequencer.poll(11'000'000);
    ASSERT_TRUE(first.ok());
    EXPECT_EQ(first.value().opcode, dict::cmd::Noop::kOpcode);

    EXPECT_FALSE(sequencer.poll(11'200'000).ok());
    EXPECT_FALSE(sequencer.poll(11'499'999).ok());
    const auto second = sequencer.poll(11'500'000);
    ASSERT_TRUE(second.ok());
    EXPECT_EQ(second.value().opcode, dict::cmd::SetMode::kOpcode);
    ASSERT_EQ(second.value().arg_bytes().size(), 1U);
    EXPECT_EQ(second.value().arg_bytes()[0], 2);

    EXPECT_FALSE(sequencer.poll(19'999'999).ok());
    EXPECT_FALSE(sequencer.take_completed());
    ASSERT_TRUE(sequencer.poll(20'000'000).ok());
    EXPECT_EQ(sequencer.state(), dict::SeqState::kIdle);
    EXPECT_TRUE(sequencer.take_completed());
    EXPECT_FALSE(sequencer.take_completed()) << "reported once";
}

TEST(CommandSequencer, RejectsBadEntriesAndProtectsRunningSequence) {
    CommandSequencer sequencer;
    using dict::SeqTimeType;
    EXPECT_EQ(sequencer.start(0).error(), Error::kEmpty);
    EXPECT_EQ(sequencer.append(entry(SeqTimeType::kRelative, 0, 0x7777)).error(), Error::kInvalidArgument);
    EXPECT_EQ(sequencer.append(entry(SeqTimeType::kRelative, 0, dict::cmd::SetMode::kOpcode)).error(),
              Error::kInvalidArgument)
        << "argument size must match the dictionary";
    EXPECT_EQ(sequencer.append(entry(SeqTimeType::kRelative, 0, dict::cmd::SeqStart::kOpcode)).error(),
              Error::kInvalidArgument)
        << "a sequence may not control itself";

    ASSERT_TRUE(sequencer.append(entry(SeqTimeType::kRelative, 100, dict::cmd::Noop::kOpcode)).ok());
    ASSERT_TRUE(sequencer.append(entry(SeqTimeType::kRelative, 100, dict::cmd::Noop::kOpcode)).ok());
    ASSERT_TRUE(sequencer.start(0).ok());
    EXPECT_EQ(sequencer.start(0).error(), Error::kNotAllowed);
    EXPECT_EQ(sequencer.append(entry(SeqTimeType::kRelative, 0, dict::cmd::Noop::kOpcode)).error(), Error::kNotAllowed);

    ASSERT_TRUE(sequencer.poll(100'000).ok());
    EXPECT_EQ(sequencer.abort(), 1);
    EXPECT_FALSE(sequencer.poll(10'000'000).ok()) << "aborted sequences release nothing";
    EXPECT_EQ(sequencer.count(), 2) << "abort keeps entries loaded";
    sequencer.clear();
    EXPECT_EQ(sequencer.count(), 0);
}

TEST(CommandSequencer, CapacityIsBounded) {
    CommandSequencer sequencer;
    for (std::size_t i = 0; i < CommandSequencer::kMaxEntries; ++i) {
        ASSERT_TRUE(sequencer.append(entry(dict::SeqTimeType::kRelative, 0, dict::cmd::Noop::kOpcode)).ok());
    }
    EXPECT_EQ(sequencer.append(entry(dict::SeqTimeType::kRelative, 0, dict::cmd::Noop::kOpcode)).error(), Error::kFull);
}

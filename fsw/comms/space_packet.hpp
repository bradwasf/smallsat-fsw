#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/result.hpp"
#include "fsw/dict/commands.hpp"
#include "fsw/dict/telemetry.hpp"

namespace fsw {

enum class PacketType : std::uint8_t { kTelemetry = 0, kTelecommand = 1 };

inline constexpr std::size_t kPrimaryHeaderSize = 6;
inline constexpr std::size_t kTelemetrySecondaryHeaderSize = 6;
inline constexpr std::size_t kCommandSecondaryHeaderSize = 2;
inline constexpr std::size_t kPacketCrcSize = 2;
inline constexpr std::uint16_t kMaxApid = 0x7FFU;
inline constexpr std::uint16_t kSequenceCountMask = 0x3FFFU;
inline constexpr std::uint8_t kSequenceFlagsUnsegmented = 3;

inline constexpr std::size_t kTelemetryOverhead = kPrimaryHeaderSize + kTelemetrySecondaryHeaderSize + kPacketCrcSize;
inline constexpr std::size_t kCommandOverhead = kPrimaryHeaderSize + kCommandSecondaryHeaderSize + kPacketCrcSize;
inline constexpr std::size_t kMaxTelemetryPacketSize = kTelemetryOverhead + dict::kMaxTelemetrySize;
inline constexpr std::size_t kMaxCommandPacketSize = kCommandOverhead + dict::kMaxCommandArgSize;

struct PrimaryHeader {
    std::uint8_t version{0};
    PacketType type{PacketType::kTelemetry};
    bool has_secondary_header{true};
    std::uint16_t apid{0};
    std::uint8_t sequence_flags{kSequenceFlagsUnsegmented};
    std::uint16_t sequence_count{0};
    std::uint16_t data_length{0};

    [[nodiscard]] constexpr std::size_t packet_size() const {
        return kPrimaryHeaderSize + static_cast<std::size_t>(data_length) + 1U;
    }
};

void encode_primary_header(const PrimaryHeader& header, std::span<std::uint8_t> out);

[[nodiscard]] Result<PrimaryHeader> decode_primary_header(std::span<const std::uint8_t> bytes);

[[nodiscard]] Result<std::size_t> build_telemetry_packet(std::uint16_t apid, std::uint16_t sequence_count,
                                                         std::uint64_t time_us, std::span<const std::uint8_t> payload,
                                                         std::span<std::uint8_t> out);

[[nodiscard]] Result<std::size_t> build_command_packet(std::uint16_t apid, std::uint16_t sequence_count,
                                                       std::uint16_t opcode, std::span<const std::uint8_t> args,
                                                       std::span<std::uint8_t> out);

struct TelemetryView {
    PrimaryHeader header{};
    std::uint64_t time_us{0};
    std::span<const std::uint8_t> payload{};
};

[[nodiscard]] Result<TelemetryView> parse_telemetry_packet(std::span<const std::uint8_t> packet);

}

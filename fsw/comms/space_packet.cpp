#include "fsw/comms/space_packet.hpp"

#include "fsw/core/byte_io.hpp"
#include "fsw/core/clock.hpp"
#include "fsw/core/crc.hpp"

namespace fsw {

namespace {

constexpr std::uint64_t kFractionScale = 65536U;

void append_crc(ByteWriter& writer) {
    writer.put_u16(crc16_ccitt(writer.written()));
}

}

void encode_primary_header(const PrimaryHeader& header, std::span<std::uint8_t> out) {
    const std::uint32_t version = header.version;
    const std::uint32_t apid = header.apid;
    const std::uint32_t flags = header.sequence_flags;
    const std::uint32_t count = header.sequence_count;
    const auto word0 =
        static_cast<std::uint16_t>(((version & 0x7U) << 13U) | (static_cast<std::uint32_t>(header.type) << 12U) |
                                   ((header.has_secondary_header ? 1U : 0U) << 11U) | (apid & kMaxApid));
    const auto word1 = static_cast<std::uint16_t>(((flags & 0x3U) << 14U) | (count & kSequenceCountMask));
    ByteWriter writer{out};
    writer.put_u16(word0);
    writer.put_u16(word1);
    writer.put_u16(header.data_length);
}

Result<PrimaryHeader> decode_primary_header(std::span<const std::uint8_t> bytes) {
    if (bytes.size() < kPrimaryHeaderSize) {
        return Error::kTruncated;
    }
    ByteReader reader{bytes};
    const std::uint32_t word0 = reader.get_u16();
    const std::uint32_t word1 = reader.get_u16();
    PrimaryHeader header{};
    header.version = static_cast<std::uint8_t>(word0 >> 13U);
    header.type = ((word0 >> 12U) & 1U) != 0U ? PacketType::kTelecommand : PacketType::kTelemetry;
    header.has_secondary_header = ((word0 >> 11U) & 1U) != 0U;
    header.apid = static_cast<std::uint16_t>(word0 & kMaxApid);
    header.sequence_flags = static_cast<std::uint8_t>(word1 >> 14U);
    header.sequence_count = static_cast<std::uint16_t>(word1 & kSequenceCountMask);
    header.data_length = reader.get_u16();
    return header;
}

Result<std::size_t> build_telemetry_packet(std::uint16_t apid, std::uint16_t sequence_count, std::uint64_t time_us,
                                           std::span<const std::uint8_t> payload, std::span<std::uint8_t> out) {
    const std::size_t total = kTelemetryOverhead + payload.size();
    if (apid > kMaxApid || total > out.size() || total - kPrimaryHeaderSize - 1U > 0xFFFFU) {
        return Error::kOutOfRange;
    }
    PrimaryHeader header{};
    header.type = PacketType::kTelemetry;
    header.apid = apid;
    header.sequence_count = sequence_count;
    header.data_length = static_cast<std::uint16_t>(total - kPrimaryHeaderSize - 1U);
    encode_primary_header(header, out);

    ByteWriter writer{out.subspan(kPrimaryHeaderSize)};
    writer.put_u32(static_cast<std::uint32_t>((time_us / kMicrosPerSecond) & 0xFFFFFFFFU));
    writer.put_u16(static_cast<std::uint16_t>((time_us % kMicrosPerSecond) * kFractionScale / kMicrosPerSecond));
    writer.put_bytes(payload);

    ByteWriter trailer{out.subspan(total - kPacketCrcSize)};
    trailer.put_u16(crc16_ccitt(out.first(total - kPacketCrcSize)));
    return total;
}

Result<std::size_t> build_command_packet(std::uint16_t apid, std::uint16_t sequence_count, std::uint16_t opcode,
                                         std::span<const std::uint8_t> args, std::span<std::uint8_t> out) {
    const std::size_t total = kCommandOverhead + args.size();
    if (apid > kMaxApid || total > out.size() || total - kPrimaryHeaderSize - 1U > 0xFFFFU) {
        return Error::kOutOfRange;
    }
    PrimaryHeader header{};
    header.type = PacketType::kTelecommand;
    header.apid = apid;
    header.sequence_count = sequence_count;
    header.data_length = static_cast<std::uint16_t>(total - kPrimaryHeaderSize - 1U);

    ByteWriter writer{out};
    std::array<std::uint8_t, kPrimaryHeaderSize> header_bytes{};
    encode_primary_header(header, header_bytes);
    writer.put_bytes(header_bytes);
    writer.put_u16(opcode);
    writer.put_bytes(args);
    append_crc(writer);
    return total;
}

Result<TelemetryView> parse_telemetry_packet(std::span<const std::uint8_t> packet) {
    if (packet.size() < kTelemetryOverhead) {
        return Error::kTruncated;
    }
    const std::size_t body_size = packet.size() - kPacketCrcSize;
    ByteReader trailer{packet.subspan(body_size)};
    if (trailer.get_u16() != crc16_ccitt(packet.first(body_size))) {
        return Error::kCrcMismatch;
    }
    const Result<PrimaryHeader> header = decode_primary_header(packet);
    if (!header.ok() || header.value().version != 0 || header.value().type != PacketType::kTelemetry ||
        !header.value().has_secondary_header || header.value().packet_size() != packet.size()) {
        return Error::kMalformed;
    }
    ByteReader reader{packet.subspan(kPrimaryHeaderSize, kTelemetrySecondaryHeaderSize)};
    const std::uint64_t seconds = reader.get_u32();
    const std::uint64_t fraction = reader.get_u16();

    TelemetryView view{};
    view.header = header.value();
    view.time_us = seconds * kMicrosPerSecond + fraction * kMicrosPerSecond / kFractionScale;
    view.payload = packet.subspan(kPrimaryHeaderSize + kTelemetrySecondaryHeaderSize,
                                  body_size - kPrimaryHeaderSize - kTelemetrySecondaryHeaderSize);
    return view;
}

}

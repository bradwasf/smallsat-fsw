#include "fsw/comms/command_validator.hpp"

#include "fsw/core/byte_io.hpp"
#include "fsw/core/crc.hpp"

namespace fsw {

namespace {

using dict::AckReason;

struct Context {
    std::span<const std::uint8_t> packet{};
    dict::Mode mode{dict::Mode::kBoot};
    PrimaryHeader header{};
    std::uint16_t opcode{kUnknownOpcode};
    std::span<const std::uint8_t> args{};
    const dict::CommandDescriptor* descriptor{nullptr};
    bool integrity_verified{false};
};

using Stage = AckReason (*)(Context&);

AckReason check_frame_size(Context& ctx) {
    if (ctx.packet.size() < kCommandOverhead) {
        return AckReason::kTruncated;
    }
    if (ctx.packet.size() > kMaxCommandPacketSize) {
        return AckReason::kBadLength;
    }
    return AckReason::kOk;
}

AckReason check_crc(Context& ctx) {
    const std::size_t body_size = ctx.packet.size() - kPacketCrcSize;
    ByteReader trailer{ctx.packet.subspan(body_size)};
    if (trailer.get_u16() != crc16_ccitt(ctx.packet.first(body_size))) {
        return AckReason::kCrcMismatch;
    }
    ctx.integrity_verified = true;
    return AckReason::kOk;
}

AckReason check_header(Context& ctx) {
    ctx.header = decode_primary_header(ctx.packet).value();
    ByteReader secondary{ctx.packet.subspan(kPrimaryHeaderSize, kCommandSecondaryHeaderSize)};
    ctx.opcode = secondary.get_u16();
    ctx.args =
        ctx.packet.subspan(kPrimaryHeaderSize + kCommandSecondaryHeaderSize, ctx.packet.size() - kCommandOverhead);

    if (ctx.header.version != 0 || ctx.header.type != PacketType::kTelecommand || !ctx.header.has_secondary_header ||
        ctx.header.sequence_flags != kSequenceFlagsUnsegmented) {
        return AckReason::kBadHeader;
    }
    if (ctx.header.apid != dict::kCommandApid) {
        return AckReason::kUnknownApid;
    }
    if (ctx.header.packet_size() != ctx.packet.size()) {
        return AckReason::kBadLength;
    }
    return AckReason::kOk;
}

AckReason check_opcode(Context& ctx) {
    ctx.descriptor = dict::find_command(ctx.opcode);
    return ctx.descriptor != nullptr ? AckReason::kOk : AckReason::kUnknownOpcode;
}

AckReason check_arg_length(Context& ctx) {
    return ctx.args.size() == ctx.descriptor->arg_size ? AckReason::kOk : AckReason::kBadLength;
}

AckReason check_arg_ranges(Context& ctx) {
    return ctx.descriptor->args_in_range(ctx.args) ? AckReason::kOk : AckReason::kArgOutOfRange;
}

AckReason check_mode(Context& ctx) {
    const auto mode_bit = static_cast<std::uint8_t>(1U << static_cast<std::uint8_t>(ctx.mode));
    return (ctx.descriptor->allowed_modes & mode_bit) != 0 ? AckReason::kOk : AckReason::kWrongMode;
}

constexpr std::array<Stage, 3> kPacketStages{check_frame_size, check_crc, check_header};
constexpr std::array<Stage, 4> kCommandStages{check_opcode, check_arg_length, check_arg_ranges, check_mode};

template <std::size_t N>
[[nodiscard]] AckReason run_stages(const std::array<Stage, N>& stages, Context& ctx) {
    for (const Stage stage : stages) {
        const AckReason reason = stage(ctx);
        if (reason != AckReason::kOk) {
            return reason;
        }
    }
    return AckReason::kOk;
}

}

CommandVerdict validate_command_packet(std::span<const std::uint8_t> packet, dict::Mode mode, ValidatedCommand& out) {
    Context ctx{};
    ctx.packet = packet;
    ctx.mode = mode;

    AckReason reason = run_stages(kPacketStages, ctx);
    if (reason == AckReason::kOk) {
        reason = run_stages(kCommandStages, ctx);
    }

    CommandVerdict verdict{};
    verdict.reason = reason;
    if (ctx.integrity_verified && reason != AckReason::kBadHeader) {
        verdict.opcode = ctx.opcode;
        verdict.sequence_count = ctx.header.sequence_count;
    }
    if (reason == AckReason::kOk) {
        out.opcode = ctx.opcode;
        out.sequence_count = ctx.header.sequence_count;
        out.arg_size = static_cast<std::uint16_t>(ctx.args.size());
        for (std::size_t i = 0; i < ctx.args.size(); ++i) {
            out.args[i] = ctx.args[i];
        }
    }
    return verdict;
}

dict::AckReason validate_stored_command(std::uint16_t opcode, std::span<const std::uint8_t> args, dict::Mode mode) {
    Context ctx{};
    ctx.mode = mode;
    ctx.opcode = opcode;
    ctx.args = args;
    return run_stages(kCommandStages, ctx);
}

}

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/comms/space_packet.hpp"
#include "fsw/dict/commands.hpp"
#include "fsw/dict/enums.hpp"

namespace fsw {

inline constexpr std::uint16_t kUnknownOpcode = 0xFFFFU;

struct ValidatedCommand {
    std::uint16_t opcode{kUnknownOpcode};
    std::uint16_t sequence_count{0};
    std::uint16_t arg_size{0};
    std::array<std::uint8_t, dict::kMaxCommandArgSize> args{};

    [[nodiscard]] std::span<const std::uint8_t> arg_bytes() const { return std::span{args}.first(arg_size); }
};

struct CommandVerdict {
    dict::AckReason reason{dict::AckReason::kOk};
    std::uint16_t opcode{kUnknownOpcode};
    std::uint16_t sequence_count{0};

    [[nodiscard]] bool accepted() const { return reason == dict::AckReason::kOk; }
};

[[nodiscard]] CommandVerdict validate_command_packet(std::span<const std::uint8_t> packet, dict::Mode mode,
                                                     ValidatedCommand& out);

[[nodiscard]] dict::AckReason validate_stored_command(std::uint16_t opcode, std::span<const std::uint8_t> args,
                                                      dict::Mode mode);

}

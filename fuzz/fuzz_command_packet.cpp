#include <array>
#include <cstddef>
#include <cstdint>

#include "fsw/comms/command_validator.hpp"
#include "fsw/core/crc.hpp"
#include "fuzz/fuzz_common.hpp"

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    constexpr std::size_t kPrefix = 9;
    if (size < kPrefix) {
        return 0;
    }
    const auto mode = static_cast<fsw::dict::Mode>(data[0] % fsw::dict::kModeCount);
    const std::size_t arg_size =
        size - kPrefix < fsw::dict::kMaxCommandArgSize + 8 ? size - kPrefix : fsw::dict::kMaxCommandArgSize + 8;

    std::array<std::uint8_t, fsw::kMaxCommandPacketSize + 16> packet{};
    std::size_t length = 0;
    for (std::size_t i = 0; i < 8 + arg_size; ++i) {
        packet[length++] = data[1 + i];
    }
    if ((data[0] & 0x80U) != 0) {
        const std::size_t data_length = length + fsw::kPacketCrcSize - fsw::kPrimaryHeaderSize - 1;
        packet[4] = static_cast<std::uint8_t>(data_length >> 8U);
        packet[5] = static_cast<std::uint8_t>(data_length & 0xFFU);
    }
    const std::uint16_t crc = fsw::crc16_ccitt(std::span{packet}.first(length));
    packet[length++] = static_cast<std::uint8_t>(crc >> 8U);
    packet[length++] = static_cast<std::uint8_t>(crc & 0xFFU);
    const auto bytes = std::span<const std::uint8_t>{packet}.first(length);

    fsw::ValidatedCommand command{};
    const fsw::CommandVerdict verdict = fsw::validate_command_packet(bytes, mode, command);
    FUZZ_REQUIRE(verdict.reason != fsw::dict::AckReason::kCrcMismatch);

    fsw::ValidatedCommand again{};
    const fsw::CommandVerdict second = fsw::validate_command_packet(bytes, mode, again);
    FUZZ_REQUIRE(second.reason == verdict.reason && second.opcode == verdict.opcode);

    if (verdict.accepted()) {
        fuzz::TouchEverything handler;
        const fsw::dict::CommandDescriptor* descriptor = fsw::dict::find_command(command.opcode);
        FUZZ_REQUIRE(descriptor != nullptr && command.arg_size == descriptor->arg_size);
        FUZZ_REQUIRE(fsw::dict::dispatch(handler, command.opcode, command.arg_bytes()) == fsw::dict::AckReason::kOk);
        FUZZ_REQUIRE(fsw::validate_stored_command(command.opcode, command.arg_bytes(), mode) ==
                     fsw::dict::AckReason::kOk);
    }
    return 0;
}

#include <cstddef>
#include <cstdint>

#include "fsw/comms/cobs.hpp"
#include "fsw/comms/command_validator.hpp"
#include "fuzz/fuzz_common.hpp"

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    if (size == 0) {
        return 0;
    }
    const auto mode = static_cast<fsw::dict::Mode>(data[0] % fsw::dict::kModeCount);
    fsw::CobsDeframer<fsw::kMaxCommandPacketSize> deframer;
    fuzz::TouchEverything handler;

    for (std::size_t i = 1; i < size; ++i) {
        if (!deframer.push(data[i])) {
            continue;
        }
        const std::span<const std::uint8_t> packet = deframer.frame();
        FUZZ_REQUIRE(!packet.empty() && packet.size() <= fsw::kMaxCommandPacketSize);

        fsw::ValidatedCommand command{};
        const fsw::CommandVerdict verdict = fsw::validate_command_packet(packet, mode, command);
        if (!verdict.accepted()) {
            continue;
        }
        const fsw::dict::CommandDescriptor* descriptor = fsw::dict::find_command(command.opcode);
        FUZZ_REQUIRE(descriptor != nullptr);
        FUZZ_REQUIRE(command.arg_size == descriptor->arg_size);
        FUZZ_REQUIRE(descriptor->args_in_range(command.arg_bytes()));
        FUZZ_REQUIRE((descriptor->allowed_modes & (1U << static_cast<unsigned>(mode))) != 0);
        FUZZ_REQUIRE(fsw::dict::dispatch(handler, command.opcode, command.arg_bytes()) == fsw::dict::AckReason::kOk);
    }
    return 0;
}

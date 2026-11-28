#pragma once

#include <cstdint>
#include <vector>

#include "fsw/comms/cobs.hpp"
#include "fsw/comms/space_packet.hpp"
#include "fsw/dict/commands.hpp"

namespace fuzz {

using Bytes = std::vector<std::uint8_t>;

inline std::vector<Bytes> seed_inputs() {
    std::vector<Bytes> seeds;
    std::uint16_t sequence = 0;
    for (const fsw::dict::CommandDescriptor& descriptor : fsw::dict::kCommands) {
        const Bytes args(descriptor.arg_size, 0);
        Bytes packet(fsw::kCommandOverhead + args.size());
        static_cast<void>(
            fsw::build_command_packet(fsw::dict::kCommandApid, sequence++, descriptor.opcode, args, packet));
        Bytes frame(fsw::cobs_max_encoded_size(packet.size()) + 2);
        const auto encoded = fsw::cobs_encode(packet, std::span{frame}.subspan(1));
        frame[0] = 2;
        frame.resize(encoded.value() + 2);
        frame.back() = 0;
        seeds.push_back(frame);
        seeds.push_back(packet);
    }
    return seeds;
}

}

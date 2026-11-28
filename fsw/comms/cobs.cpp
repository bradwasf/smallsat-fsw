#include "fsw/comms/cobs.hpp"

namespace fsw {

Result<std::size_t> cobs_encode(std::span<const std::uint8_t> input, std::span<std::uint8_t> output) {
    if (output.size() < cobs_max_encoded_size(input.size())) {
        return Error::kFull;
    }
    std::size_t write = 1;
    std::size_t code_index = 0;
    std::uint8_t code = 1;

    for (const std::uint8_t byte : input) {
        if (byte != 0) {
            output[write++] = byte;
            ++code;
        }
        if (byte == 0 || code == 0xFF) {
            output[code_index] = code;
            code = 1;
            code_index = write++;
        }
    }
    output[code_index] = code;
    return write;
}

Result<std::size_t> cobs_decode(std::span<const std::uint8_t> input, std::span<std::uint8_t> output) {
    std::size_t read = 0;
    std::size_t write = 0;
    while (read < input.size()) {
        const std::uint8_t code = input[read++];
        if (code == 0) {
            return Error::kMalformed;
        }
        const std::size_t run = static_cast<std::size_t>(code) - 1U;
        if (run > input.size() - read) {
            return Error::kMalformed;
        }
        if (run > output.size() - write) {
            return Error::kFull;
        }
        for (std::size_t i = 0; i < run; ++i) {
            const std::uint8_t byte = input[read++];
            if (byte == 0) {
                return Error::kMalformed;
            }
            output[write++] = byte;
        }
        if (code != 0xFF && read < input.size()) {
            if (write >= output.size()) {
                return Error::kFull;
            }
            output[write++] = 0;
        }
    }
    return write;
}

}

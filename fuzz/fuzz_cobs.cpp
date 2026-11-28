#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "fsw/comms/cobs.hpp"
#include "fuzz/fuzz_common.hpp"

namespace {

constexpr std::size_t kMaxInput = 600;
constexpr std::uint8_t kCanary = 0xA5;

}

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    if (size > kMaxInput) {
        size = kMaxInput;
    }
    const std::span<const std::uint8_t> input{data, size};

    std::array<std::uint8_t, kMaxInput + 8> decoded{};
    decoded.fill(kCanary);
    const std::size_t capacity = size;
    const fsw::Result<std::size_t> arbitrary = fsw::cobs_decode(input, std::span{decoded}.first(capacity));
    for (std::size_t i = capacity; i < decoded.size(); ++i) {
        FUZZ_REQUIRE(decoded[i] == kCanary);
    }
    if (arbitrary.ok()) {
        FUZZ_REQUIRE(arbitrary.value() <= capacity);
    }

    std::array<std::uint8_t, fsw::cobs_max_encoded_size(kMaxInput)> encoded{};
    const fsw::Result<std::size_t> encoded_size = fsw::cobs_encode(input, encoded);
    FUZZ_REQUIRE(encoded_size.ok());
    FUZZ_REQUIRE(encoded_size.value() <= fsw::cobs_max_encoded_size(size));
    for (std::size_t i = 0; i < encoded_size.value(); ++i) {
        FUZZ_REQUIRE(encoded[i] != 0);
    }
    std::array<std::uint8_t, kMaxInput + 1> round_trip{};
    const fsw::Result<std::size_t> back = fsw::cobs_decode(std::span{encoded}.first(encoded_size.value()), round_trip);
    FUZZ_REQUIRE(back.ok() && back.value() == size);
    FUZZ_REQUIRE(size == 0 || std::memcmp(round_trip.data(), data, size) == 0);

    fsw::CobsDeframer<kMaxInput> deframer;
    for (const std::uint8_t byte : input) {
        if (deframer.push(byte)) {
            FUZZ_REQUIRE(deframer.frame().size() <= kMaxInput);
        }
    }
    static_cast<void>(deframer.push(fsw::kCobsDelimiter));
    bool delivered = false;
    for (std::size_t i = 0; i < encoded_size.value(); ++i) {
        FUZZ_REQUIRE(!deframer.push(encoded[i]));
    }
    delivered = deframer.push(fsw::kCobsDelimiter);
    if (size == 0) {
        FUZZ_REQUIRE(!delivered);
    } else {
        FUZZ_REQUIRE(delivered && deframer.frame().size() == size);
        FUZZ_REQUIRE(std::memcmp(deframer.frame().data(), data, size) == 0);
    }
    return 0;
}

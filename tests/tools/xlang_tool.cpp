#include <bit>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <type_traits>
#include <vector>

#include "fsw/comms/cobs.hpp"
#include "fsw/comms/command_validator.hpp"
#include "fsw/comms/space_packet.hpp"
#include "fsw/dict/reflect.hpp"

namespace {

using namespace fsw;

std::uint64_t pattern(std::uint64_t index) {
    std::uint64_t z = index + 0x9E3779B97F4A7C15ULL;
    z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31U);
}

struct PatternFill {
    std::uint64_t counter;

    template <typename T>
    void set(T& value) {
        const std::uint64_t bits = pattern(counter++);
        if constexpr (std::is_floating_point_v<T>) {
            const auto integer = static_cast<std::int64_t>(bits >> 40U) - (std::int64_t{1} << 23U);
            value = static_cast<T>(static_cast<double>(integer) / 8.0);
        } else {
            value = static_cast<T>(bits);
        }
    }
    template <typename T>
    void operator()(const char*, T& field) {
        set(field);
    }
    template <typename T, std::size_t N>
    void operator()(const char*, std::array<T, N>& field) {
        for (T& element : field) {
            set(element);
        }
    }
};

struct PrintFields {
    template <typename T>
    static void print(const T& value) {
        if constexpr (std::is_same_v<T, float>) {
            std::printf("f%08" PRIx32, std::bit_cast<std::uint32_t>(value));
        } else if constexpr (std::is_same_v<T, double>) {
            std::printf("d%016" PRIx64, std::bit_cast<std::uint64_t>(value));
        } else if constexpr (std::is_signed_v<T>) {
            std::printf("%" PRId64, static_cast<std::int64_t>(value));
        } else {
            std::printf("%" PRIu64, static_cast<std::uint64_t>(value));
        }
    }
    template <typename T>
    void operator()(const char* name, T& field) {
        std::printf(" %s=", name);
        print(field);
    }
    template <typename T, std::size_t N>
    void operator()(const char* name, std::array<T, N>& field) {
        std::printf(" %s=", name);
        for (std::size_t i = 0; i < N; ++i) {
            if (i != 0) {
                std::printf(",");
            }
            print(field[i]);
        }
    }
};

int write_telemetry(const std::string& path) {
    std::ofstream out{path, std::ios::binary};
    std::uint16_t sequence = 0;
    dict::reflect::for_each_telemetry([&](std::string_view, auto& packet) {
        using Packet = std::remove_reference_t<decltype(packet)>;
        dict::reflect::visit(packet, PatternFill{static_cast<std::uint64_t>(Packet::kApid) << 16U});
        std::array<std::uint8_t, dict::kMaxTelemetrySize> payload{};
        ByteWriter writer{std::span{payload}.first(Packet::kSize)};
        packet.encode(writer);
        std::array<std::uint8_t, kMaxTelemetryPacketSize> raw{};
        const std::uint64_t time_us = 1'000'000ULL * (sequence + 1U) + 250'000U;
        const auto size = build_telemetry_packet(Packet::kApid, sequence++, time_us, writer.written(), raw);
        std::array<std::uint8_t, cobs_max_encoded_size(kMaxTelemetryPacketSize) + 1> frame{};
        const auto encoded = cobs_encode(std::span{raw}.first(size.value()), frame);
        frame[encoded.value()] = kCobsDelimiter;
        out.write(reinterpret_cast<const char*>(frame.data()), static_cast<std::streamsize>(encoded.value() + 1));
    });
    return out.good() ? 0 : 1;
}

int read_commands(const std::string& path) {
    std::ifstream in{path, std::ios::binary};
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", path.c_str());
        return 1;
    }
    const std::vector<char> bytes{std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
    CobsDeframer<kMaxCommandPacketSize + 16> deframer;
    for (const char byte : bytes) {
        if (!deframer.push(static_cast<std::uint8_t>(byte))) {
            continue;
        }
        ValidatedCommand command{};
        const CommandVerdict verdict = validate_command_packet(deframer.frame(), dict::Mode::kSunSafe, command);
        std::printf("reason=%u opcode=%u seq=%u", static_cast<unsigned>(verdict.reason), verdict.opcode,
                    verdict.sequence_count);
        if (verdict.accepted()) {
            dict::reflect::with_command(command.opcode, [&](auto& decoded) {
                ByteReader reader{command.arg_bytes()};
                if (decoded.decode(reader)) {
                    dict::reflect::visit(decoded, PrintFields{});
                }
            });
        }
        std::printf("\n");
    }
    std::printf("frame_errors=%u\n", deframer.frame_errors());
    return 0;
}

}

int main(int argc, char** argv) {
    if (argc == 3 && std::string{argv[1]} == "telemetry") {
        return write_telemetry(argv[2]);
    }
    if (argc == 3 && std::string{argv[1]} == "commands") {
        return read_commands(argv[2]);
    }
    std::fprintf(stderr, "usage: xlang_tool telemetry <out.bin> | commands <in.bin>\n");
    return 2;
}

#pragma once

#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <span>

#include "fsw/dict/commands.hpp"
#include "fsw/dict/reflect.hpp"

namespace fuzz {

#define FUZZ_REQUIRE(condition)                                                                       \
    do {                                                                                              \
        if (!(condition)) {                                                                           \
            std::fprintf(stderr, "invariant violated: %s (%s:%d)\n", #condition, __FILE__, __LINE__); \
            std::abort();                                                                             \
        }                                                                                             \
    } while (false)

struct TouchEverything {
    std::uint64_t checksum{0};

    template <typename Command>
    fsw::dict::AckReason on(const Command& command) {
        Command copy = command;
        fsw::dict::reflect::visit(copy, *this);
        return fsw::dict::AckReason::kOk;
    }
    template <typename T>
    void operator()(const char*, T& field) {
        mix(field);
    }
    template <typename T, std::size_t N>
    void operator()(const char*, std::array<T, N>& field) {
        for (const T& element : field) {
            mix(element);
        }
    }

private:
    void mix(float value) { checksum = checksum * 31U + std::bit_cast<std::uint32_t>(value); }
    void mix(double value) { checksum = checksum * 31U + std::bit_cast<std::uint64_t>(value); }
    template <typename T>
    void mix(T value) {
        checksum = checksum * 31U + static_cast<std::uint64_t>(value);
    }
};

}

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/result.hpp"
#include "fsw/core/static_vector.hpp"
#include "fsw/dict/commands.hpp"
#include "fsw/dict/enums.hpp"

namespace fsw {

struct SequenceEntry {
    dict::SeqTimeType time_type{dict::SeqTimeType::kRelative};
    std::uint32_t time_ms{0};
    std::uint16_t opcode{0};
    std::uint8_t arg_size{0};
    std::array<std::uint8_t, 32> args{};

    [[nodiscard]] std::span<const std::uint8_t> arg_bytes() const { return std::span{args}.first(arg_size); }
};

class CommandSequencer {
public:
    static constexpr std::size_t kMaxEntries = 32;
    static constexpr std::uint16_t kAckSequenceBase = 0x4000U;

    [[nodiscard]] Status append(const dict::cmd::SeqAppend& command);

    void clear();

    [[nodiscard]] Status start(std::uint64_t now_us);

    std::uint8_t abort();

    [[nodiscard]] Result<SequenceEntry> poll(std::uint64_t now_us);

    [[nodiscard]] dict::SeqState state() const { return state_; }
    [[nodiscard]] std::uint8_t next_index() const { return next_; }
    [[nodiscard]] std::uint8_t count() const { return static_cast<std::uint8_t>(entries_.size()); }
    [[nodiscard]] bool take_completed();

private:
    StaticVector<SequenceEntry, kMaxEntries> entries_{};
    dict::SeqState state_{dict::SeqState::kIdle};
    std::uint8_t next_{0};
    std::uint64_t reference_us_{0};
    bool completed_{false};
};

}

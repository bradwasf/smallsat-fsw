#pragma once

#include <cstdint>
#include <utility>

namespace fsw {

enum class Error : std::uint8_t {
    kNone = 0,
    kFull,
    kEmpty,
    kOutOfRange,
    kInvalidArgument,
    kCrcMismatch,
    kTruncated,
    kMalformed,
    kNotFound,
    kNotReady,
    kTimeout,
    kIo,
    kNotAllowed,
    kSingular,
};

template <typename T>
class [[nodiscard]] Result {
public:
    constexpr Result(const T& value) : value_(value) {}  // NOLINT(google-explicit-constructor)
    constexpr Result(Error error) : error_(error) {}     // NOLINT(google-explicit-constructor)

    [[nodiscard]] constexpr bool ok() const { return error_ == Error::kNone; }
    [[nodiscard]] constexpr explicit operator bool() const { return ok(); }
    [[nodiscard]] constexpr Error error() const { return error_; }

    [[nodiscard]] constexpr const T& value() const { return value_; }
    [[nodiscard]] constexpr T value_or(const T& fallback) const { return ok() ? value_ : fallback; }

private:
    T value_{};
    Error error_{Error::kNone};
};

template <>
class [[nodiscard]] Result<void> {
public:
    constexpr Result() = default;
    constexpr Result(Error error) : error_(error) {}  // NOLINT(google-explicit-constructor)

    [[nodiscard]] constexpr bool ok() const { return error_ == Error::kNone; }
    [[nodiscard]] constexpr explicit operator bool() const { return ok(); }
    [[nodiscard]] constexpr Error error() const { return error_; }

private:
    Error error_{Error::kNone};
};

using Status = Result<void>;

inline constexpr Status kOk{};

}

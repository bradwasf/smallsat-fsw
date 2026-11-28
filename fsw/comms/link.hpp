#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/result.hpp"
#include "fsw/core/spsc_queue.hpp"

namespace fsw {

class Link {
public:
    [[nodiscard]] virtual Status send(std::span<const std::uint8_t> data) = 0;

    [[nodiscard]] virtual std::size_t receive(std::span<std::uint8_t> out) = 0;

protected:
    ~Link() = default;
};

template <std::size_t Capacity>
class LoopbackLink final : public Link {
public:
    [[nodiscard]] Status send(std::span<const std::uint8_t> data) override { return push_all(downlink_, data); }
    [[nodiscard]] std::size_t receive(std::span<std::uint8_t> out) override { return pop_some(uplink_, out); }

    [[nodiscard]] Status ground_send(std::span<const std::uint8_t> data) { return push_all(uplink_, data); }
    [[nodiscard]] std::size_t ground_receive(std::span<std::uint8_t> out) { return pop_some(downlink_, out); }

private:
    using Queue = SpscQueue<std::uint8_t, Capacity>;

    [[nodiscard]] static Status push_all(Queue& queue, std::span<const std::uint8_t> data) {
        if (data.size() > Capacity - queue.size_approx()) {
            return Error::kFull;
        }
        for (const std::uint8_t byte : data) {
            static_cast<void>(queue.push(byte));
        }
        return kOk;
    }

    [[nodiscard]] static std::size_t pop_some(Queue& queue, std::span<std::uint8_t> out) {
        std::size_t count = 0;
        while (count < out.size()) {
            const Result<std::uint8_t> byte = queue.pop();
            if (!byte.ok()) {
                break;
            }
            out[count++] = byte.value();
        }
        return count;
    }

    Queue uplink_{};
    Queue downlink_{};
};

}

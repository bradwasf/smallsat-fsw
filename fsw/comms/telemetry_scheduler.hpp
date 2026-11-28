#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/comms/cobs.hpp"
#include "fsw/comms/link.hpp"
#include "fsw/comms/space_packet.hpp"
#include "fsw/core/block_pool.hpp"
#include "fsw/core/byte_io.hpp"
#include "fsw/core/clock.hpp"
#include "fsw/core/result.hpp"
#include "fsw/core/static_vector.hpp"
#include "fsw/dict/telemetry.hpp"

namespace fsw {

using PacketProducer = void (*)(void* context, ByteWriter& payload);

struct TelemetryCounters {
    std::uint32_t packets_sent{0};
    std::uint32_t bytes_sent{0};
    std::uint32_t deferred{0};
    std::uint32_t dropped{0};
    std::uint32_t async_rejected{0};
    std::uint32_t link_errors{0};
};

class TelemetryScheduler {
public:
    static constexpr std::size_t kMaxPackets = 12;
    static constexpr std::size_t kAsyncQueueDepth = 48;
    static constexpr std::size_t kAsyncBlockSize = 32;
    static constexpr std::uint8_t kPriorityLevels = 10;
    static constexpr std::size_t kMaxFrameSize = cobs_max_encoded_size(kMaxTelemetryPacketSize) + 1U;

    TelemetryScheduler(const Clock& clock, Link& link) : clock_(clock), link_(link) {}

    [[nodiscard]] Status add_packet(const dict::TelemetryDescriptor& descriptor, PacketProducer producer = nullptr,
                                    void* context = nullptr);

    [[nodiscard]] Status set_period(std::uint16_t apid, std::uint16_t period_cycles);

    [[nodiscard]] Status queue_async(std::uint16_t apid, std::span<const std::uint8_t> payload);

    [[nodiscard]] std::size_t async_free() const { return kAsyncQueueDepth - async_.size(); }

    void run_cycle(std::uint32_t budget_bytes);

    [[nodiscard]] const TelemetryCounters& counters() const { return counters_; }

private:
    struct Packet {
        dict::TelemetryDescriptor descriptor{};
        PacketProducer producer{nullptr};
        void* context{nullptr};
        std::uint16_t period_cycles{0};
        std::uint16_t countdown{0};
        std::uint16_t sequence_count{0};
        bool pending{false};
    };

    using Pool = BlockPool<kAsyncBlockSize, kAsyncQueueDepth>;

    struct AsyncItem {
        std::uint8_t packet_index{0};
        std::uint8_t size{0};
        Pool::Handle block{Pool::kInvalid};
    };

    [[nodiscard]] Packet* find(std::uint16_t apid);
    [[nodiscard]] bool try_send(Packet& packet, std::span<const std::uint8_t> payload);
    void send_async(std::uint8_t priority, bool& budget_exhausted);
    void send_periodic(std::uint8_t priority, bool& budget_exhausted);

    const Clock& clock_;
    Link& link_;
    StaticVector<Packet, kMaxPackets> packets_{};
    StaticVector<AsyncItem, kAsyncQueueDepth> async_{};
    Pool pool_{};
    TelemetryCounters counters_{};
    std::uint32_t tokens_{0};
};

}

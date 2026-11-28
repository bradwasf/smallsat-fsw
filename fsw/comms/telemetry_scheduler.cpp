#include "fsw/comms/telemetry_scheduler.hpp"

namespace fsw {

Status TelemetryScheduler::add_packet(const dict::TelemetryDescriptor& descriptor, PacketProducer producer,
                                      void* context) {
    if (find(descriptor.apid) != nullptr || descriptor.priority >= kPriorityLevels) {
        return Error::kInvalidArgument;
    }
    if (descriptor.period_ds == 0 ? descriptor.size > kAsyncBlockSize : producer == nullptr) {
        return Error::kInvalidArgument;
    }
    Packet packet{};
    packet.descriptor = descriptor;
    packet.producer = producer;
    packet.context = context;
    packet.period_cycles = descriptor.period_ds;
    return packets_.push_back(packet);
}

Status TelemetryScheduler::set_period(std::uint16_t apid, std::uint16_t period_cycles) {
    Packet* packet = find(apid);
    if (packet == nullptr) {
        return Error::kNotFound;
    }
    if (packet->period_cycles == 0 || period_cycles == 0) {
        return Error::kInvalidArgument;
    }
    packet->period_cycles = period_cycles;
    packet->countdown = 0;
    return kOk;
}

Status TelemetryScheduler::queue_async(std::uint16_t apid, std::span<const std::uint8_t> payload) {
    Packet* packet = find(apid);
    if (packet == nullptr || packet->period_cycles != 0 || payload.size() > kAsyncBlockSize) {
        ++counters_.async_rejected;
        return Error::kInvalidArgument;
    }
    const Result<Pool::Handle> block = pool_.acquire();
    if (!block.ok() || async_.full()) {
        if (block.ok()) {
            static_cast<void>(pool_.release(block.value()));
        }
        ++counters_.async_rejected;
        return Error::kFull;
    }
    const auto storage = pool_.block(block.value());
    for (std::size_t i = 0; i < payload.size(); ++i) {
        storage[i] = payload[i];
    }
    AsyncItem item{};
    item.packet_index = static_cast<std::uint8_t>(packet - packets_.data());
    item.size = static_cast<std::uint8_t>(payload.size());
    item.block = block.value();
    return async_.push_back(item);
}

void TelemetryScheduler::run_cycle(std::uint32_t budget_bytes) {
    const std::uint32_t cap = budget_bytes + static_cast<std::uint32_t>(kMaxFrameSize);
    tokens_ = tokens_ + budget_bytes > cap ? cap : tokens_ + budget_bytes;

    for (Packet& packet : packets_) {
        if (packet.period_cycles == 0) {
            continue;
        }
        if (packet.countdown == 0) {
            if (packet.pending) {
                ++counters_.dropped;
            }
            packet.pending = true;
            packet.countdown = packet.period_cycles;
        }
        --packet.countdown;
    }

    bool budget_exhausted = false;
    for (std::uint8_t priority = 0; priority < kPriorityLevels && !budget_exhausted; ++priority) {
        send_async(priority, budget_exhausted);
        if (!budget_exhausted) {
            send_periodic(priority, budget_exhausted);
        }
    }

    counters_.deferred += static_cast<std::uint32_t>(async_.size());
    for (const Packet& packet : packets_) {
        if (packet.pending) {
            ++counters_.deferred;
        }
    }
}

void TelemetryScheduler::send_async(std::uint8_t priority, bool& budget_exhausted) {
    std::size_t index = 0;
    while (index < async_.size()) {
        const AsyncItem item = async_[index];
        Packet& packet = packets_[item.packet_index];
        if (packet.descriptor.priority != priority) {
            ++index;
            continue;
        }
        const auto payload = std::span<const std::uint8_t>{pool_.block(item.block)}.first(item.size);
        if (!try_send(packet, payload)) {
            budget_exhausted = true;
            return;
        }
        static_cast<void>(pool_.release(item.block));
        static_cast<void>(async_.erase(index));
    }
}

void TelemetryScheduler::send_periodic(std::uint8_t priority, bool& budget_exhausted) {
    for (Packet& packet : packets_) {
        if (!packet.pending || packet.descriptor.priority != priority) {
            continue;
        }
        std::array<std::uint8_t, dict::kMaxTelemetrySize> payload{};
        ByteWriter writer{std::span{payload}.first(packet.descriptor.size)};
        packet.producer(packet.context, writer);
        if (!try_send(packet, writer.written())) {
            budget_exhausted = true;
            return;
        }
        packet.pending = false;
    }
}

bool TelemetryScheduler::try_send(Packet& packet, std::span<const std::uint8_t> payload) {
    std::array<std::uint8_t, kMaxTelemetryPacketSize> raw{};
    const Result<std::size_t> packet_size =
        build_telemetry_packet(packet.descriptor.apid, packet.sequence_count, clock_.now_us(), payload, raw);
    if (!packet_size.ok()) {
        ++counters_.link_errors;
        return true;
    }
    std::array<std::uint8_t, kMaxFrameSize> frame{};
    const Result<std::size_t> encoded = cobs_encode(std::span{raw}.first(packet_size.value()), frame);
    if (!encoded.ok()) {
        ++counters_.link_errors;
        return true;
    }
    const std::size_t frame_size = encoded.value() + 1U;
    frame[encoded.value()] = kCobsDelimiter;
    if (frame_size > tokens_) {
        return false;
    }
    if (!link_.send(std::span{frame}.first(frame_size)).ok()) {
        ++counters_.link_errors;
        return false;
    }
    tokens_ -= static_cast<std::uint32_t>(frame_size);
    packet.sequence_count = static_cast<std::uint16_t>((packet.sequence_count + 1U) & kSequenceCountMask);
    ++counters_.packets_sent;
    counters_.bytes_sent += static_cast<std::uint32_t>(frame_size);
    return true;
}

TelemetryScheduler::Packet* TelemetryScheduler::find(std::uint16_t apid) {
    for (Packet& packet : packets_) {
        if (packet.descriptor.apid == apid) {
            return &packet;
        }
    }
    return nullptr;
}

}

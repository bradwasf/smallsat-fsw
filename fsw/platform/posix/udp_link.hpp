#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/comms/link.hpp"

namespace fsw::posix {

class UdpLink final : public Link {
public:
    UdpLink() = default;
    ~UdpLink();
    UdpLink(const UdpLink&) = delete;
    UdpLink& operator=(const UdpLink&) = delete;

    [[nodiscard]] Status open(std::uint16_t listen_port, std::uint16_t remote_port, std::uint16_t mirror_port = 0);

    [[nodiscard]] Status send(std::span<const std::uint8_t> data) override;
    [[nodiscard]] std::size_t receive(std::span<std::uint8_t> out) override;

private:
    int socket_{-1};
    std::uint16_t remote_port_{0};
    std::uint16_t mirror_port_{0};
};

}

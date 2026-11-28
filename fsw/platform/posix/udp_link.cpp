#include "fsw/platform/posix/udp_link.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace fsw::posix {

namespace {

[[nodiscard]] sockaddr_in loopback_address(std::uint16_t port) {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return address;
}

}

UdpLink::~UdpLink() {
    if (socket_ >= 0) {
        close(socket_);
    }
}

Status UdpLink::open(std::uint16_t listen_port, std::uint16_t remote_port, std::uint16_t mirror_port) {
    if (socket_ >= 0) {
        return Error::kNotAllowed;
    }
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return Error::kIo;
    }
    const sockaddr_in local = loopback_address(listen_port);
    const int flags = fcntl(fd, F_GETFL, 0);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
    const auto* local_generic = reinterpret_cast<const sockaddr*>(&local);
    // NOLINTNEXTLINE(bugprone-signed-bitwise)
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0 || bind(fd, local_generic, sizeof(local)) < 0) {
        close(fd);
        return Error::kIo;
    }
    socket_ = fd;
    remote_port_ = remote_port;
    mirror_port_ = mirror_port;
    return kOk;
}

Status UdpLink::send(std::span<const std::uint8_t> data) {
    if (socket_ < 0) {
        return Error::kNotReady;
    }
    bool all_sent = true;
    for (const std::uint16_t port : {remote_port_, mirror_port_}) {
        if (port == 0) {
            continue;
        }
        const sockaddr_in remote = loopback_address(port);
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
        const auto* remote_generic = reinterpret_cast<const sockaddr*>(&remote);
        const ssize_t sent = sendto(socket_, data.data(), data.size(), 0, remote_generic, sizeof(remote));
        all_sent = all_sent && sent == static_cast<ssize_t>(data.size());
    }
    return all_sent ? kOk : Status{Error::kIo};
}

std::size_t UdpLink::receive(std::span<std::uint8_t> out) {
    if (socket_ < 0 || out.empty()) {
        return 0;
    }
    const ssize_t received = recv(socket_, out.data(), out.size(), 0);
    return received > 0 ? static_cast<std::size_t>(received) : 0U;
}

}

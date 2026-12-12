// Linux xbot transport with one leased peer and source validation.
// The xbot services and scheduler handle the protocol after dispatch.
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cstring>
#include <thread>

#include <xbot-service/Io.hpp>
#include <xbot-service/Lock.hpp>
#include <xbot/datatypes/ClaimPayload.hpp>

#include "hardware.hpp"
#include "command_wire.hpp"
#include "service_ids.h"

namespace {
using xbot::datatypes::ClaimPayload;
using xbot::datatypes::MessageType;
using xbot::datatypes::XbotHeader;
using xbot::service::ServiceIo;
using namespace openmower::v1;
using namespace std::chrono_literals;

/// Registered service endpoints indexed by wire service ID.
std::array<ServiceIo*, xbot::config::max_service_count> services{};
/// Process-lifetime hardware used to withdraw commands when ownership changes.
Hardware* hardware{};
/// Shared UDP socket, or -1 until binding and multicast setup succeed.
std::atomic<int> socket_fd{-1};
/// Allowed client IPv4 address in network byte order.
uint32_t peer_ip{};
struct Sequence {
  bool claimed{};
  bool initialized{};
  uint16_t number{};
};

/// Dispatch datagrams from the lease holder after validating claims, sequence and command age.
void receive() {
  std::array<uint8_t, xbot::config::max_packet_size> data{};
  std::array<Sequence, xbot::config::max_service_count> claims{};
  uint16_t owner_port{};
  Clock::time_point owner_seen{};
  CommandWireClock command_clock(hardware->config().client_ip == hardware->config().bind_ip ||
      (hardware->config().client_ip.starts_with("127.") && hardware->config().bind_ip.starts_with("127.")));
  while (true) {
    sockaddr_in sender{};
    socklen_t address_size = sizeof(sender);
    const auto count = recvfrom(socket_fd, data.data(), data.size(), MSG_TRUNC,
        reinterpret_cast<sockaddr*>(&sender), &address_size);
    if (count < static_cast<ssize_t>(sizeof(XbotHeader)) || count > static_cast<ssize_t>(data.size()) ||
        sender.sin_addr.s_addr != peer_ip) continue;
    XbotHeader header;
    std::memcpy(&header, data.data(), sizeof(header));
    if (header.protocol_version != 1 || header.payload_size != count - sizeof(header) ||
        header.service_id >= services.size() || services[header.service_id] == nullptr) continue;
    const auto now = Clock::now();
    const auto port = ntohs(sender.sin_port);
    if (owner_port && now - owner_seen >= 3s) {
      hardware->invalidate();
      owner_port = 0;
      claims = {};
      command_clock.clear();
    }
    auto& claim = claims[header.service_id];
    if (header.message_type == MessageType::CLAIM) {
      if (header.arg1 != 0 || header.payload_size != sizeof(ClaimPayload) || (owner_port && owner_port != port)) continue;
      ClaimPayload request;
      std::memcpy(&request, data.data() + sizeof(header), sizeof(request));
      if (request.target_ip != ntohl(peer_ip) || request.target_port != port || request.heartbeat_micros == 0) continue;
      if (claim.claimed) {
        hardware->invalidate();
        command_clock.clear();
      }
      owner_port = port;
      claim = {.claimed = true};
    } else {
      if (!owner_port || owner_port != port || !claim.claimed) continue;
      if (header.message_type == MessageType::DATA || header.message_type == MessageType::TRANSACTION) {
        const auto delta = static_cast<uint16_t>(header.sequence_no - claim.number);
        if (claim.initialized && (delta == 0 || delta > INT16_MAX)) continue;
        if (header.service_id == xbot::service_ids::EMERGENCY && header.message_type == MessageType::DATA &&
            header.arg2 == 0 && header.payload_size == 2 * sizeof(uint16_t) &&
            !command_clock.heartbeat(header.timestamp, now)) continue;
        if (header.service_id == xbot::service_ids::DIFF_DRIVE || header.service_id == xbot::service_ids::MOWER) {
          const bool config_transaction = header.message_type == MessageType::TRANSACTION && header.arg1 == 1;
          if (!config_transaction) {
            const auto sent = command_clock.issued(header.timestamp, now);
            if (!sent || !hardware->accepts_command(*sent)) continue;
          }
        }
        claim.number = header.sequence_no;
        claim.initialized = true;
      }
    }
    owner_seen = now;
    auto* service = services[header.service_id];
    xbot::service::Lock lock(&service->state_mutex_);
    if (service->stopped) continue;
    auto* packet = xbot::service::packet::allocatePacket();
    xbot::service::packet::packetAppendData(packet, data.data(), static_cast<size_t>(count));
    service->ioInput(packet);
  }
}
}  // namespace

namespace openmower::v1 {
void configure_peer(Hardware& hw) {
  hardware = &hw;
  peer_ip = inet_addr(hw.config().client_ip.c_str());
}
}  // namespace openmower::v1

namespace xbot::service {
/// Reserve a service ID for incoming packets, rejecting duplicates and out-of-range IDs.
bool Io::registerServiceIo(ServiceIo* service) {
  if (service->service_id_ >= services.size() || services[service->service_id_]) return false;
  services[service->service_id_] = service;
  return true;
}

/// Send to a host-order IPv4 address, freeing the packet if startup is incomplete.
bool Io::transmitPacket(packet::PacketPtr packet, uint32_t ip, uint16_t port) {
  // Service threads can advertise just before the socket is initialized.
  int fd = socket_fd.load();
  if (fd < 0) { packet::freePacket(packet); return false; }
  return sock::transmitPacket(&fd, packet, ip, port);
}

/// Convert a dotted IPv4 destination to the numeric transport address.
bool Io::transmitPacket(packet::PacketPtr packet, const char* ip, uint16_t port) {
  return transmitPacket(packet, ntohl(inet_addr(ip)), port);
}

/// Read the local address and port once the UDP socket is available.
bool Io::getEndpoint(char* ip, size_t ip_len, uint16_t* port) {
  int fd = socket_fd.load();
  return fd >= 0 && sock::getEndpoint(&fd, ip, ip_len, port);
}

/// Bind UDP, select the multicast interface and launch the process-lifetime receive loop.
bool Io::start(const char* bind_ip) {
  int fd = -1;
  if (!sock::initialize(&fd, false, bind_ip)) return false;
  const in_addr iface{inet_addr(bind_ip)};
  if (setsockopt(fd, IPPROTO_IP, IP_MULTICAST_IF, &iface, sizeof(iface)) != 0) {
    close(fd);
    return false;
  }
  socket_fd.store(fd);
  std::thread(receive).detach();
  return true;
}
}  // namespace xbot::service

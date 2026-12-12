#include "serial.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <boost/crc.hpp>
#include <charconv>
#include <memory>
#include <stdexcept>

#include "COBS.h"

namespace openmower::v1 {
using namespace std::chrono_literals;
namespace {
/// Map supported baud rates to termios constants or throw if unsupported.
speed_t speed(unsigned baudrate) {
  switch (baudrate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 576000: return B576000;
    case 921600: return B921600;
    default: throw std::invalid_argument("unsupported serial baud rate");
  }
}

/// Compute the CCITT CRC of an unencoded payload.
uint16_t checksum(Bytes bytes) {
  boost::crc_ccitt_type crc;
  crc.process_bytes(bytes.data(), bytes.size());
  return crc.checksum();
}
}  // namespace

SerialPort::SerialPort(std::string path, unsigned baudrate, bool allow_tcp)
    : path_(std::move(path)), baudrate_(baudrate), tcp_(path_.starts_with("tcp://")) {
  if (!tcp_) { speed(baudrate_); return; }
  if (!allow_tcp) throw std::invalid_argument("TCP endpoints are supported only for GPS");
  const auto separator = path_.rfind(':');
  if (separator <= 6 || separator + 1 == path_.size()) throw std::invalid_argument("expected tcp://hostname:port");
  tcp_host_ = path_.substr(6, separator - 6);
  tcp_port_ = path_.substr(separator + 1);
  unsigned port{};
  const char* end = tcp_port_.data() + tcp_port_.size();
  const auto [parsed, error] = std::from_chars(tcp_port_.data(), end, port);
  if (error != std::errc{} || parsed != end || port == 0 || port > 65535) throw std::invalid_argument("invalid GPS TCP port");
  if (tcp_host_.starts_with('[') && tcp_host_.ends_with(']')) tcp_host_ = tcp_host_.substr(1, tcp_host_.size() - 2);
  if (tcp_host_.empty() || tcp_host_.find_first_of(" /[]?#") != std::string::npos) {
    throw std::invalid_argument("invalid GPS TCP hostname");
  }
}

SerialPort::~SerialPort() { disconnect(); }

bool SerialPort::connect(Clock::time_point now) {
  if (open()) return true;
  if (connecting_) {
    pollfd query{.fd = fd_, .events = POLLOUT, .revents = 0};
    if (::poll(&query, 1, 0) <= 0) {
      if (now >= retry_) disconnect();
      return false;
    }
    socklen_t length = sizeof(error_);
    if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error_, &length) != 0 || error_ != 0) {
      disconnect();
      return false;
    }
    connecting_ = false;
    error_ = 0;
    ++generation_;
    return true;
  }
  if (path_.empty() || now < retry_) return false;
  retry_ = now + 1s;
  if (tcp_) {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_NUMERICSERV;
    addrinfo* resolved = nullptr;
    const int lookup = ::getaddrinfo(tcp_host_.c_str(), tcp_port_.c_str(), &hints, &resolved);
    if (lookup != 0) { error_ = lookup == EAI_SYSTEM ? errno : EHOSTUNREACH; return false; }
    const std::unique_ptr<addrinfo, decltype(&freeaddrinfo)> addresses(resolved, ::freeaddrinfo);
    std::vector<const addrinfo*> candidates;
    for (auto* address = resolved; address; address = address->ai_next) candidates.push_back(address);
    for (size_t attempts = 0; attempts < candidates.size(); ++attempts) {
      const auto* address = candidates[next_address_++ % candidates.size()];
      fd_ = ::socket(address->ai_family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
      if (fd_ < 0) continue;
      if (::connect(fd_, address->ai_addr, address->ai_addrlen) == 0) break;
      if (errno == EINPROGRESS) { connecting_ = true; return false; }
      error_ = errno;
      disconnect();
    }
  } else {
    fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ >= 0) {
      termios settings{};
      if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) { error_ = errno; ::close(fd_); fd_ = -1; return false; }
      if (::tcgetattr(fd_, &settings) != 0 || ::ioctl(fd_, TIOCEXCL) != 0) {
        error_ = errno; ::close(fd_); fd_ = -1; return false;
      }
      ::cfmakeraw(&settings);
      settings.c_cflag |= CLOCAL | CREAD;
      settings.c_cflag &= ~CRTSCTS;
      settings.c_cc[VMIN] = 1;
      settings.c_cc[VTIME] = 0;
      if (::cfsetspeed(&settings, speed(baudrate_)) != 0 || ::tcsetattr(fd_, TCSANOW, &settings) != 0 ||
          ::tcflush(fd_, TCIOFLUSH) != 0) {
        error_ = errno;
        disconnect();
        return false;
      }
    }
  }
  if (fd_ < 0) { error_ = errno; return false; }
  error_ = 0;
  ++generation_;
  return true;
}

void SerialPort::disconnect() {
  if (fd_ < 0) return;
  if (!tcp_) ::ioctl(fd_, TIOCNXCL);
  ::close(fd_);
  fd_ = -1;
  connecting_ = false;
}

Bytes SerialPort::read() {
  if (!open()) return {};
  const ssize_t count = ::read(fd_, input_.data(), input_.size());
  if (count > 0) return {input_.data(), static_cast<size_t>(count)};
  if (count == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
    error_ = count == 0 ? EIO : errno;
    disconnect();
  }
  return {};
}

bool SerialPort::write(Bytes data) {
  if (!open()) return false;
  const ssize_t count = tcp_ ? ::send(fd_, data.data(), data.size(), MSG_NOSIGNAL)
                             : ::write(fd_, data.data(), data.size());
  if (count == static_cast<ssize_t>(data.size())) return true;
  // Partial frames cannot be retried after a stop has superseded the old target.
  error_ = count < 0 ? errno : EIO;
  disconnect();
  return false;
}

void CobsFrames::reset() { used_ = 0; discard_ = false; }

std::vector<std::vector<uint8_t>> CobsFrames::consume(Bytes data) {
  std::vector<std::vector<uint8_t>> frames;
  for (const auto byte : data) {
    if (byte != 0) {
      if (!discard_ && used_ < encoded_.size()) encoded_[used_++] = byte;
      else discard_ = true;
      continue;
    }
    if (discard_) ++errors_;
    else if (used_) {
      std::vector<uint8_t> frame(used_);
      frame.resize(COBS::decode(encoded_.data(), used_, frame.data()));
      const auto size = frame.size();
      if (size >= 3 && checksum({frame.data(), size - 2}) ==
          (frame[size - 2] | (static_cast<uint16_t>(frame[size - 1]) << 8))) {
        frames.push_back(std::move(frame));
      } else {
        ++errors_;
      }
    }
    reset();
  }
  return frames;
}

std::vector<uint8_t> CobsFrames::encode(Bytes payload) {
  auto raw = std::vector<uint8_t>(payload.begin(), payload.end());
  const uint16_t crc = checksum(payload);
  raw.push_back(static_cast<uint8_t>(crc));
  raw.push_back(static_cast<uint8_t>(crc >> 8));
  std::vector<uint8_t> encoded(COBS::getEncodedBufferSize(raw.size()) + 1);
  encoded.resize(COBS::encode(raw.data(), raw.size(), encoded.data()) + 1);
  encoded.back() = 0;
  return encoded;
}
}  // namespace openmower::v1

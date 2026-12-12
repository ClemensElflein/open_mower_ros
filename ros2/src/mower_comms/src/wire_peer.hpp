#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstdint>
#include <mutex>

namespace mower_comms::wire {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
struct Endpoint {
  uint32_t ip{};
  uint16_t port{};
  /// Match a UDP endpoint by both address and port.
  bool operator==(const Endpoint&) const = default;
};

// A service epoch is established only by the expected endpoint's reply to our
// outstanding claim. The device's 16-bit sequence and 32-bit uptime can wrap.
class PeerGate {
 public:
  /// Set the permitted peer and optional service whose transactions carry capture time.
  void allow(uint32_t peer, uint16_t capture_service = UINT16_MAX) {
    peer_ = peer;
    capture_service_ = capture_service;
  }

  /// Record an outgoing claim or verify the active service endpoint for ordinary traffic.
  bool send(uint16_t id, Endpoint peer, bool claim, Clock::time_point now) {
    const std::scoped_lock lock(mutex_);
    if (peer.ip != peer_ || !peer.ip || !peer.port || id >= epochs_.size()) return false;
    auto& epoch = epochs_[id];
    if (!claim) return epoch.active && peer == epoch.endpoint;
    epoch.pending = peer;
    epoch.claim_sent = now;
    epoch.active = false;
    return true;
  }

  /// Validate claim replies and ordered data. On success, optionally return local observation time.
  bool receive(uint16_t id, Endpoint peer, bool ack, uint16_t sequence, uint64_t timestamp, Clock::time_point now,
               Clock::time_point* observed = nullptr, bool data_transaction = false) {
    const std::scoped_lock lock(mutex_);
    if (peer.ip != peer_ || id >= epochs_.size()) return false;
    auto& epoch = epochs_[id];
    auto evidence = now;
    const auto ticks = static_cast<uint32_t>(timestamp);
    if (ack) {
      if (epoch.active || peer != epoch.pending || now - epoch.claim_sent >= 1100ms) return false;
      if (peer == epoch.endpoint && epoch.received != Clock::time_point{} && now - epoch.received < 3s &&
          !advances(epoch, sequence, ticks, now)) return false;
      epoch.endpoint = peer;
      epoch.pending = {};
      epoch.active = true;
      // A genuine claim reply was generated between the request and its
      // arrival. Anchor at the conservative end of that interval.
      epoch.projected = epoch.claim_sent;
      epoch.last_capture = {};
      epoch.capture_ticks = 0;
      evidence = epoch.projected;
    } else if (data_transaction && id == capture_service_) {
      if (!epoch.active || epoch.endpoint != peer || !sequence_advances(epoch.sequence, sequence)) return false;
      // V1 GPS transactions carry capture time, while claims and heartbeats
      // carry send time. Map a signed sender-clock difference against the
      // transport anchor, retaining sequence ordering independently.
      const auto elapsed = std::chrono::microseconds(std::bit_cast<int32_t>(ticks - epoch.timestamp));
      const auto capture = epoch.projected + elapsed;
      if (!timestamp || now - capture > 1s || capture - now > 20ms || capture < epoch.claim_sent ||
          ((timestamp > UINT32_MAX || epoch.capture_ticks > UINT32_MAX) && timestamp <= epoch.capture_ticks)) return false;
      evidence = std::min(now, capture);
      if (evidence <= epoch.last_capture) return false;
      epoch.sequence = sequence;
      epoch.last_capture = evidence;
      epoch.capture_ticks = timestamp;
      if (observed) *observed = evidence;
      return true;
    } else {
      if (!epoch.active || epoch.endpoint != peer || !advances(epoch, sequence, ticks, now)) return false;
      const auto elapsed = std::chrono::microseconds(static_cast<uint32_t>(ticks - epoch.timestamp));
      const auto projected = epoch.projected + elapsed;
      // Permit oscillator drift up to 1000 ppm. An in-order packet cannot
      // move the clock forward by its queueing delay or refresh old evidence.
      const auto drift = elapsed / 1000;
      if (now - projected > 250ms || projected - now > 20ms + drift) return false;
      evidence = std::min(now, projected - drift);
      epoch.projected = std::min(now, projected + drift);
    }
    epoch.sequence = sequence;
    epoch.timestamp = ticks;
    epoch.received = now;
    if (observed) *observed = evidence;
    return true;
  }

  /// Cancel an active or pending claim while retaining the last sequence and timing evidence.
  void revoke(uint16_t id) {
    const std::scoped_lock lock(mutex_);
    if (id >= epochs_.size()) return;
    epochs_[id].active = false;
    epochs_[id].pending = {};
  }

 private:
  struct Epoch {
    Endpoint endpoint{}, pending{};
    Clock::time_point claim_sent{}, received{}, projected{}, last_capture{};
    uint16_t sequence{};
    uint32_t timestamp{};
    uint64_t capture_ticks{};
    bool active{};
  };

  /// Test forward sequence progress across 16-bit rollover.
  static bool sequence_advances(uint16_t before, uint16_t after) {
    const auto packets = static_cast<uint16_t>(after - before);
    return packets != 0 && packets < 0x8000;
  }

  /// Require a new sequence and a plausible advance of the device's wrapping microsecond counter.
  static bool advances(const Epoch& epoch, uint16_t sequence, uint32_t timestamp, Clock::time_point now) {
    const auto micros = static_cast<uint32_t>(timestamp - epoch.timestamp);
    const auto max_gap = std::chrono::duration_cast<std::chrono::microseconds>(now - epoch.received + 2s).count();
    return sequence_advances(epoch.sequence, sequence) && static_cast<int64_t>(micros) <= max_gap;
  }

  std::mutex mutex_;
  std::array<Epoch, 32> epochs_{};
  uint32_t peer_{};
  uint16_t capture_service_{UINT16_MAX};
};
/// Process-wide claim and timing state shared by the xbot send and receive paths.
inline PeerGate peers;
/// Local sample time available to synchronous callbacks on the dispatching I/O thread.
inline thread_local Clock::time_point observation_time{};
}  // namespace mower_comms::wire

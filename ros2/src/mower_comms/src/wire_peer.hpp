#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>

namespace mower_comms::wire {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
struct Endpoint {
  uint32_t ip{};
  uint16_t port{};
  bool operator==(const Endpoint&) const = default;
};

// A service epoch is established only by the expected endpoint's reply to our
// outstanding claim. The device's 16-bit sequence and 32-bit uptime can wrap.
class PeerGate {
 public:
  void allow(uint32_t peer) { peer_ = peer; }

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

  bool receive(uint16_t id, Endpoint peer, bool ack, uint16_t sequence, uint32_t timestamp, Clock::time_point now,
               Clock::time_point* observed = nullptr) {
    const std::scoped_lock lock(mutex_);
    if (peer.ip != peer_ || id >= epochs_.size()) return false;
    auto& epoch = epochs_[id];
    auto evidence = now;
    if (ack) {
      if (epoch.active || peer != epoch.pending || now - epoch.claim_sent >= 1100ms) return false;
      if (peer == epoch.endpoint && epoch.received != Clock::time_point{} && now - epoch.received < 3s &&
          !advances(epoch, sequence, timestamp, now)) return false;
      epoch.endpoint = peer;
      epoch.pending = {};
      epoch.active = true;
      // A genuine claim reply was generated between the request and its
      // arrival. Anchor at the conservative end of that interval.
      epoch.projected = epoch.claim_sent;
      evidence = epoch.projected;
    } else {
      if (!epoch.active || epoch.endpoint != peer || !advances(epoch, sequence, timestamp, now)) return false;
      const auto elapsed = std::chrono::microseconds(static_cast<uint32_t>(timestamp - epoch.timestamp));
      const auto projected = epoch.projected + elapsed;
      // Permit oscillator drift up to 1000 ppm. An in-order packet cannot
      // move the clock forward by its queueing delay or refresh old evidence.
      const auto drift = elapsed / 1000;
      if (now - projected > 250ms || projected - now > 20ms + drift) return false;
      evidence = std::min(now, projected - drift);
      epoch.projected = std::min(now, projected + drift);
    }
    epoch.sequence = sequence;
    epoch.timestamp = timestamp;
    epoch.received = now;
    if (observed) *observed = evidence;
    return true;
  }

  void revoke(uint16_t id) {
    const std::scoped_lock lock(mutex_);
    if (id >= epochs_.size()) return;
    epochs_[id].active = false;
    epochs_[id].pending = {};
  }

 private:
  struct Epoch {
    Endpoint endpoint{}, pending{};
    Clock::time_point claim_sent{}, received{}, projected{};
    uint16_t sequence{};
    uint32_t timestamp{};
    bool active{};
  };

  static bool advances(const Epoch& epoch, uint16_t sequence, uint32_t timestamp, Clock::time_point now) {
    const auto packets = static_cast<uint16_t>(sequence - epoch.sequence);
    const auto micros = static_cast<uint32_t>(timestamp - epoch.timestamp);
    const auto max_gap = std::chrono::duration_cast<std::chrono::microseconds>(now - epoch.received + 2s).count();
    return packets != 0 && packets < 0x8000 && static_cast<int64_t>(micros) <= max_gap;
  }

  std::mutex mutex_;
  std::array<Epoch, 32> epochs_{};
  uint32_t peer_{};
};
inline PeerGate peers;
// The pinned dispatcher invokes each callback synchronously on the IO thread.
inline thread_local Clock::time_point observation_time{};
}  // namespace mower_comms::wire

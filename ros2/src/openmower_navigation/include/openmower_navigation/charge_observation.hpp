// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <chrono>
#include <optional>
#include <string>

namespace openmower_navigation
{
class ChargeObservation
{
public:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  using Seconds = std::chrono::duration<double>;

  ChargeObservation(Seconds timeout, Seconds settling)
  : timeout_(timeout), settling_(settling) {}

  void update(Time now, const std::string & session, bool online, bool contact, bool charging)
  {
    if (!fresh(now) || session != session_ || !online) {
      charging_since_.reset();
    }
    session_ = session;
    timestamp_ = now;
    online_ = online && !session.empty();
    contact_ = online_ && contact;
    charging_ = online_ && charging;
    if (!charging_ || !contact_) {
      charging_since_.reset();
    } else if (!charging_since_) {
      charging_since_ = now;
    }
  }

  bool fresh(Time now) const {return online_ && now - timestamp_ <= timeout_;}
  bool contact(Time now) const {return fresh(now) && contact_;}
  bool charging(Time now) const
  {
    return contact(now) && charging_since_ && now - *charging_since_ >= settling_;
  }
  bool stopped_charging(Time now) const {return fresh(now) && !charging_;}

private:
  const Seconds timeout_;
  const Seconds settling_;
  std::string session_;
  Time timestamp_{};
  bool online_{false};
  bool contact_{false};
  bool charging_{false};
  std::optional<Time> charging_since_;
};
}  // namespace openmower_navigation

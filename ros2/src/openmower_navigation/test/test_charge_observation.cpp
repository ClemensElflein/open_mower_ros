#include "openmower_navigation/charge_observation.hpp"

#include <iostream>

using namespace std::chrono_literals;
using openmower_navigation::ChargeObservation;

/// Test contact, charging settle time, stale feedback and session changes independently.
int main()
{
  const auto start = ChargeObservation::Clock::now();
  ChargeObservation observation(500ms, 400ms);
  observation.update(start, "one", true, true, false);
  if (!observation.contact(start) || observation.charging(start)) {
    std::cerr << "Contact without charging must remain distinct\n";
    return 1;
  }
  observation.update(start + 300ms, "one", true, true, true);
  observation.update(start + 600ms, "one", true, true, true);
  if (observation.charging(start + 699ms) || !observation.charging(start + 700ms)) {
    std::cerr << "Charging requires continuous settling\n";
    return 1;
  }
  if (observation.charging(start + 1101ms) || observation.stopped_charging(start + 1101ms)) {
    std::cerr << "Stale feedback cannot qualify ongoing or stopped charging\n";
    return 1;
  }
  observation.update(start + 1200ms, "two", true, true, true);
  if (observation.charging(start + 1200ms)) {
    std::cerr << "Reconnect must invalidate earlier charging qualification\n";
    return 1;
  }
  observation.update(start + 1300ms, "two", true, false, true);
  if (observation.charging(start + 1300ms) || observation.stopped_charging(start + 1300ms)) {
    std::cerr << "Unconfirmed contact must not allow energized undocking\n";
    return 1;
  }
  observation.update(start + 1400ms, "two", true, false, false);
  if (observation.contact(start + 1400ms) || !observation.stopped_charging(start + 1400ms)) {
    std::cerr << "Fresh loss of contact must clear docking evidence\n";
    return 1;
  }
}

#include "authority.hpp"

#include <unistd.h>
#include <stdexcept>

using namespace mower_comms;
void check(bool value) { if (!value) throw std::runtime_error("authority invariant failed"); }

int main() {
  const auto file = std::filesystem::temp_directory_path() / ("mower-authority-" + std::to_string(getpid()));
  std::filesystem::remove(file);
  const auto now = Clock::now();
  const Evidence ready{true, true, false, false, true, true};
  Authority disabled(file, false);
  disabled.update(ready, now);
  check(!disabled.drive_ready());
  Authority authority(file, true);
  authority.update(ready, now);
  const std::string session = authority.session();
  check(authority.command(session, 1, {.linear = 0.2, .blade = true}, now));
  check(authority.target(now + 100ms).blade);
  check(!authority.command(session, 1, {.linear = 0.2, .blade = true}, now + 200ms));
  check(authority.target(now + 251ms).linear == 0);
  authority.invalidate();
  authority.update(ready, now);
  check(!authority.command(session, 2, {.linear = 0.2}, now));
  authority.update({true, true, true, true, true, true}, now);
  check(authority.latched() && !authority.drive_ready() && !authority.acknowledge(authority.session(), now));
  check(authority.storage_request() == true);
  authority.storage_complete(true, authority.persist(true));
  Authority restarted(file, true);
  restarted.update({true, true, false, true, true, true}, now);
  check(restarted.latched() && restarted.acknowledge(restarted.session(), now));
  check(restarted.clear_requested(now + 1ms) && !restarted.drive_ready());
  restarted.update(ready, now + 10ms);
  check(restarted.storage_request() == false && restarted.latched());
  restarted.storage_complete(false, restarted.persist(false));
  check(!restarted.latched() && restarted.drive_ready() && restarted.target(now + 11ms).linear == 0);
  check(!std::filesystem::exists(file));
}

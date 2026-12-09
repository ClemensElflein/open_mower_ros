#include "openmower_mission/checkpoint.hpp"

#include <dlfcn.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <string>
#include <string_view>
#include <thread>

extern "C" int fsync(int fd) {
  using Sync = int (*)(int);
  static const auto sync = reinterpret_cast<Sync>(dlsym(RTLD_NEXT, "fsync"));
  const auto* checkpoint = std::getenv("OPENMOWER_TEST_DELAY_CHECKPOINT");
  const auto* markers = std::getenv("OPENMOWER_TEST_DELAY_MARKERS");
  if (checkpoint && markers) {
    std::array<char, 4096> path{};
    const auto link = "/proc/self/fd/" + std::to_string(fd);
    if (readlink(link.c_str(), path.data(), path.size() - 1) > 0 &&
        std::string_view(path.data()).starts_with(std::string(checkpoint) + ".")) {
      try {
        const auto value = openmower_mission::read_checkpoint(path.data());
        if (value.pending_action.starts_with("follow_path:")) {
          static std::array<std::atomic_bool, 2> delayed{};
          const bool progress = value.confirmed > 0;
          if (!delayed[progress].exchange(true)) {
            const char* stage = progress ? "progress" : "ownership";
            std::ofstream(markers, std::ios::app) << stage << " begin\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(450));
            std::ofstream(markers, std::ios::app) << stage << " end\n";
          }
        }
      } catch (const std::exception&) {
        // Leave the actual filesystem operation to the production writer.
      }
    }
  }
  return sync(fd);
}

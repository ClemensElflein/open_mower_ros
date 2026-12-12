#include "openmower_mission/checkpoint.hpp"

#include <dlfcn.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <thread>

namespace {

/// Wait up to three seconds for the test harness to release a delayed checkpoint.
void wait_for_release(const char* release) {
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!std::filesystem::exists(release) && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(5ms);
  }
}

}  // namespace

/// Interpose on checkpoint syncs to inject controlled delays or failure at specific mission stages.
extern "C" int fsync(int fd) {
  using Sync = int (*)(int);
  static const auto sync = reinterpret_cast<Sync>(dlsym(RTLD_NEXT, "fsync"));
  const auto* checkpoint = std::getenv("OPENMOWER_TEST_DELAY_CHECKPOINT");
  const auto* markers = std::getenv("OPENMOWER_TEST_DELAY_MARKERS");
  static thread_local bool await_rest_directory_sync{};
  if (await_rest_directory_sync) {
    // write_checkpoint syncs the parent directory after the temporary file
    // has been closed and renamed. Only that second sync completes the write.
    await_rest_directory_sync = false;
    const int result = sync(fd);
    if (result == 0) std::ofstream(markers, std::ios::app) << "blade rest end\n";
    return result;
  }
  if (checkpoint && markers) {
    std::array<char, 4096> path{};
    const auto link = "/proc/self/fd/" + std::to_string(fd);
    if (readlink(link.c_str(), path.data(), path.size() - 1) > 0 &&
        std::string_view(path.data()).starts_with(std::string(checkpoint) + ".")) {
      try {
        const auto value = openmower_mission::read_checkpoint(path.data());
        const auto* release_rest = std::getenv("OPENMOWER_TEST_RELEASE_BLADE_REST");
        const auto* release_start = std::getenv("OPENMOWER_TEST_RELEASE_START");
        if (release_rest) {
          static std::atomic_bool delayed_rest{};
          if (!value.job_id.empty() && !value.blade_rest_required && std::filesystem::exists(checkpoint) &&
              openmower_mission::read_checkpoint(checkpoint).blade_rest_required &&
              !delayed_rest.exchange(true)) {
            std::ofstream(markers, std::ios::app) << "blade rest begin\n";
            wait_for_release(release_rest);
            if (std::getenv("OPENMOWER_TEST_FAIL_BLADE_REST")) {
              errno = EIO;
              return -1;
            }
            const int result = sync(fd);
            await_rest_directory_sync = result == 0;
            return result;
          }
        } else if (release_start && !value.job_id.empty() && value.pending_action.empty() && value.plan_id.empty()) {
          static std::atomic_bool delayed_start{};
          if (!delayed_start.exchange(true)) {
            std::ofstream(markers, std::ios::app) << "start begin\n";
            wait_for_release(release_start);
          }
        } else if (value.pending_action.starts_with("follow_path:")) {
          static std::array<std::atomic_bool, 2> delayed{};
          const bool progress = value.confirmed > 0;
          if (!delayed[progress].exchange(true)) {
            const char* stage = progress ? "progress" : "ownership";
            std::ofstream(markers, std::ios::app) << stage << " begin\n";
            const auto* release = std::getenv("OPENMOWER_TEST_RELEASE_OWNERSHIP");
            if (!progress && release) {
              // Give the test time to observe the stop permit before releasing fsync.
              wait_for_release(release);
            } else {
              std::this_thread::sleep_for(std::chrono::milliseconds(450));
            }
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

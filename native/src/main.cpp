#include "bridge.hpp"
#include "hardware.hpp"

#include <csignal>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <string_view>
#include <thread>

namespace {
/// Signal-safe shutdown request polled by the hardware loop.
volatile std::sig_atomic_t stopping = 0;
/// Defer shutdown work to the main thread.
void stop(int) { stopping = 1; }

/// Write one JSON health record to the supervisor's standard output stream.
void health(const openmower::v1::Hardware& hw, std::string_view code) {
  const auto status = hw.snapshot();
  const auto now = openmower::v1::Clock::now();
  const bool esc_feedback = now - status.left.time < hw.config().esc_timeout &&
      now - status.right.time < hw.config().esc_timeout;
  std::cout << "{\"schema\":1,\"source\":\"openmower-v1-bridge\",\"observed_unix_sec\":" << std::time(nullptr)
            << ",\"code\":\"" << code << "\",\"board_ready\":" << status.board_ready
            << ",\"esc_feedback_ready\":" << esc_feedback
            << ",\"board_errno\":" << status.board_io_error << ",\"left_errno\":" << status.left_io_error
            << ",\"right_errno\":" << status.right_io_error << ",\"blade_errno\":" << status.blade_io_error
            << ",\"board_frames_rejected\":" << status.board_errors << ",\"esc_frames_rejected\":" << status.esc_errors
            << ",\"board_firmware\":\"unknown\",\"commissioned\":" << hw.config().commissioned
            << ",\"config_readback_length\":" << status.config_length
            << ",\"config_mismatch\":" << status.config_mismatch << "}" << std::endl;
}
}  // namespace

/// Run the configured bridge at 50 Hz and request zero duty on orderly shutdown.
int main(int argc, char** argv) {
  using namespace openmower::v1;
  if (argc != 3 || std::string_view(argv[1]) != "--config") {
    std::cerr << "usage: openmower-v1-bridge --config PATH\n";
    return 2;
  }
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  try {
    auto* hardware = new Hardware(load_config(argv[2]));
    if (!start_bridge(*hardware)) {
      health(*hardware, "XBOT_LINK_FAILED");
      std::_Exit(1);
    }
    Clock::time_point next_health{};
    std::string_view previous;
    while (!stopping) {
      const auto start = Clock::now();
      hardware->tick(start);
      const auto state = hardware->snapshot();
      std::string_view code = "READY";
      if (state.board_io_error) code = "V1_MAINBOARD_PORT";
      else if (!state.board_ready) code = "V1_MAINBOARD_STALE";
      else if (state.left_io_error || state.right_io_error || state.blade_io_error) code = "V1_ESC_PORT";
      else if (state.left.fault || state.right.fault || state.blade.fault) code = "V1_ESC_FAULT";
      else if (start - state.left.time >= hardware->config().esc_timeout ||
               start - state.right.time >= hardware->config().esc_timeout) code = "V1_ESC_STALE";
      else if (state.config_mismatch) code = "V1_CONFIG_READBACK_MISMATCH";
      else if (state.board.emergency_bitmask || state.emergency_add) code = "HARDWARE_EMERGENCY";
      else if (!hardware->config().commissioned) code = "HARDWARE_UNCOMMISSIONED";
      else if (!state.heartbeat_fresh) code = "XBOT_HEARTBEAT_STALE";
      if (code != previous || start >= next_health) {
        health(*hardware, code);
        previous = code;
        next_health = start + 5s;
      }
      std::this_thread::sleep_until(start + 20ms);
    }
    hardware->stop();
    health(*hardware, "V1_BRIDGE_STOPPED");
    std::_Exit(0);
  } catch (const std::exception& e) {
    std::cerr << "openmower-v1-bridge: " << e.what() << '\n';
    std::_Exit(1);
  }
}

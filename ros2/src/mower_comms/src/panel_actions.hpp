#pragma once

#include <string_view>

namespace mower_comms {
/// Group mission states into panel contexts, leaving unhandled states unmapped.
inline std::string_view panel_context(std::string_view state) {
  if (state == "Ready" || state == "Docked") return "idle";
  if (state == "Recording") return "area_recording";
  if (state == "Paused") return "paused";
  if (state == "Emergency") return "emergency";
  if (state == "Undocking") return "undocking";
  if (state.starts_with("Dock")) return "docking";
  if (state == "Acquire" || state == "Planning" || state == "Transit" || state == "SpinUp" ||
      state == "Cutting" || state == "Transfer" || state == "NavigationTest" ||
      state == "RecoveryBackup" || state == "RecoveryForward") return "mowing";
  return {};
}

/// Resolve context-sensitive buttons, suppress unavailable actions and pass through named commands.
inline std::string_view panel_action(std::string_view input, std::string_view context) {
  if (input == "v1/home") {
    if (context == "area_recording") return "DiscardRecording";
    return context == "mowing" || context == "paused" || context == "undocking" ? "Dock" : "";
  }
  if (input == "v1/start") {
    if (context == "idle") return "StartMowing";
    if (context == "paused") return "Resume";
    if (context == "docking") return "Pause";
    return {};
  }
  if (input == "v1/s1" || input == "S1") {
    if (context == "idle") return "StartRecording";
    if (context == "mowing") return "Pause";
    return {};
  }
  if (input == "v1/s2" || input == "S2") return context == "mowing" || context == "paused" ? "SkipArea" : "";
  if (input == "v1/delete_maps") return "DeleteMaps";
  if (input == "v1/reset_emergency") return "AcknowledgeEmergency";
  return input;
}
}  // namespace mower_comms

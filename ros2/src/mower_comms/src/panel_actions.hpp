#pragma once

#include <string_view>

namespace mower_comms {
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

inline std::string_view panel_action(std::string_view input, std::string_view context) {
  if (input == "mower_logic:idle/start_mowing") return "StartMowing";
  if (input == "mower_logic:mowing/pause" || input == "mower_logic:pause" || input == "mower_logic:stop") return "Pause";
  if (input == "mower_logic:mowing/continue" || input == "mower_logic:continue") return "Resume";
  if (input == "mower_logic:mowing/abort_mowing" || input == "mower_logic:dock" || input == "mower_logic:home") return "Dock";
  if (input == "mower_logic:mowing/skip_path") return "SkipSegment";
  if (input == "mower_logic:mowing/skip_area") return "SkipArea";
  if (input == "mower_logic/reset_emergency" || input == "mower_logic:reset_emergency") return "AcknowledgeEmergency";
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

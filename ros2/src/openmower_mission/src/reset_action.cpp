#include <iostream>

#include "openmower_mission/checkpoint.hpp"

/// Clear only an exactly matching action journal under lock after explicit stopped-server confirmation.
int main(int argc, char** argv) {
  if (argc != 4 || std::string_view(argv[1]) != "--confirm-server-stopped") {
    std::cerr << "Usage: reset_action --confirm-server-stopped CHECKPOINT EXACT_ACTION_JOURNAL\n"
              << "Follow the OpenMower stopped-server recovery procedure before clearing action ownership.\n";
    return 2;
  }
  try {
    const std::filesystem::path path(argv[2]);
    const openmower_mission::CheckpointLock lock(path);
    auto checkpoint = openmower_mission::read_checkpoint(path);
    if (checkpoint.pending_action.empty() || checkpoint.pending_action != argv[3]) {
      std::cerr << "The checkpoint has no pending action matching the supplied journal value.\n";
      return 1;
    }
    checkpoint.pending_action.clear();
    openmower_mission::write_checkpoint(path, checkpoint);
    std::cout << "Cleared action ownership. Start the stack and issue a new motion command when ready.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

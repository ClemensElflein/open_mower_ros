#pragma once

#include <filesystem>
#include <string>
#include <string_view>

namespace openmower_mission {

class CheckpointLock {
 public:
  explicit CheckpointLock(const std::filesystem::path& checkpoint);
  ~CheckpointLock();
  CheckpointLock(const CheckpointLock&) = delete;
  CheckpointLock& operator=(const CheckpointLock&) = delete;

 private:
  int fd_{-1};
};

struct Checkpoint {
  std::string job_id;
  std::string area_id;
  std::string map_revision;
  std::string provider;
  std::string provider_version;
  std::string plan_id;
  std::string digest;
  std::string segment_id;
  std::string sample_id;
  std::string pending_action;
  std::size_t segment{};
  std::size_t confirmed{};
  double angle_offset{};
  bool skipped{};
  bool emergency_latched{};
  bool blade_rest_required{};
};

std::string digest(std::string_view canonical_serialization);
Checkpoint read_checkpoint(const std::filesystem::path& path);
void write_checkpoint(const std::filesystem::path& path, const Checkpoint& value);

}  // namespace openmower_mission

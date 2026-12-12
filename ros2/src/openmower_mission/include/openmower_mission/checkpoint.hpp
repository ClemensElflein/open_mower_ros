#pragma once

#include <filesystem>
#include <string>
#include <string_view>

namespace openmower_mission {

class CheckpointLock {
 public:
  /// Acquire the checkpoint's exclusive lock without waiting for another mission process.
  explicit CheckpointLock(const std::filesystem::path& checkpoint);
  /// Release the lock by closing its descriptor.
  ~CheckpointLock();
  /// Keep checkpoint ownership unique to this lock.
  CheckpointLock(const CheckpointLock&) = delete;
  /// Prevent reassignment of the owned lock descriptor.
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

/// Return a lowercase SHA-256 digest of the canonical plan bytes.
std::string digest(std::string_view canonical_serialization);
/// Read a validated checkpoint, returning an empty one only if the file is absent.
Checkpoint read_checkpoint(const std::filesystem::path& path);
/// Replace the checkpoint atomically and sync both file data and parent directory.
void write_checkpoint(const std::filesystem::path& path, const Checkpoint& value);

}  // namespace openmower_mission

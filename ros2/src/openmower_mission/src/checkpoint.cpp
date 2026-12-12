#include "openmower_mission/checkpoint.hpp"

#include <fcntl.h>
#include <openssl/evp.h>
#include <sys/file.h>
#include <unistd.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <vector>

namespace openmower_mission {
namespace {

/// Readable checkpoint format in which blade-rest obligations must be inferred.
constexpr char kPreviousSchema[] = "openmower-mission-1";
/// Checkpoint format with an explicit persisted blade-rest requirement.
constexpr char kSchema[] = "openmower-mission-2";

/// Throw a system error carrying the failed filesystem operation's errno.
void check(bool success, const char* message) {
  if (!success) throw std::system_error(errno, std::generic_category(), message);
}

}  // namespace

CheckpointLock::CheckpointLock(const std::filesystem::path& checkpoint) {
  if (checkpoint.empty()) throw std::invalid_argument("Mission checkpoint path is empty");
  if (!checkpoint.parent_path().empty()) std::filesystem::create_directories(checkpoint.parent_path());
  const auto path = checkpoint.string() + ".lock";
  fd_ = open(path.c_str(), O_WRONLY | O_CLOEXEC | O_CREAT | O_NOFOLLOW, 0600);
  check(fd_ >= 0, "Open mission checkpoint lock");
  if (flock(fd_, LOCK_EX | LOCK_NB) < 0) {
    const auto error = errno;
    close(fd_);
    throw std::system_error(error, std::generic_category(), "Acquire exclusive mission checkpoint lock");
  }
}

CheckpointLock::~CheckpointLock() {
  close(fd_);
}

std::string digest(std::string_view data) {
  unsigned char bytes[EVP_MAX_MD_SIZE];
  unsigned int size = 0;
  if (EVP_Digest(data.data(), data.size(), bytes, &size, EVP_sha256(), nullptr) != 1) {
    throw std::runtime_error("Cannot hash canonical plan");
  }
  std::ostringstream result;
  result << std::hex << std::setfill('0');
  for (unsigned int i = 0; i < size; ++i) result << std::setw(2) << static_cast<unsigned>(bytes[i]);
  return result.str();
}

Checkpoint read_checkpoint(const std::filesystem::path& path) {
  if (!std::filesystem::exists(path)) return {};
  Checkpoint value;
  std::ifstream input(path);
  input.imbue(std::locale::classic());
  std::string version;
  if (!(input >> version >> std::quoted(value.job_id) >> std::quoted(value.area_id) >>
        std::quoted(value.map_revision) >> std::quoted(value.provider) >> std::quoted(value.provider_version) >>
        std::quoted(value.plan_id) >> std::quoted(value.digest) >> std::quoted(value.segment_id) >>
        std::quoted(value.sample_id) >> std::quoted(value.pending_action) >> value.segment >> value.confirmed >>
        value.angle_offset >> value.skipped >> value.emergency_latched) ||
      (version != kSchema && version != kPreviousSchema) || !std::isfinite(value.angle_offset)) {
    throw std::runtime_error("Cannot read mission checkpoint " + path.string());
  }
  if (version == kSchema) {
    if (!(input >> value.blade_rest_required)) {
      throw std::runtime_error("Missing blade interlock in mission checkpoint " + path.string());
    }
  } else {
    value.blade_rest_required =
        !value.job_id.empty() && (!value.digest.empty() || value.confirmed != 0 || !value.pending_action.empty());
  }
  input >> std::ws;
  if (!input.eof()) throw std::runtime_error("Unexpected checkpoint data in " + path.string());
  return value;
}

void write_checkpoint(const std::filesystem::path& path, const Checkpoint& value) {
  std::ostringstream data;
  data.imbue(std::locale::classic());
  data << kSchema << '\n'
       << std::quoted(value.job_id) << ' ' << std::quoted(value.area_id) << ' ' << std::quoted(value.map_revision)
       << ' ' << std::quoted(value.provider) << ' ' << std::quoted(value.provider_version) << ' '
       << std::quoted(value.plan_id) << ' ' << std::quoted(value.digest) << ' ' << std::quoted(value.segment_id) << ' '
       << std::quoted(value.sample_id) << ' ' << std::quoted(value.pending_action) << ' ' << value.segment << ' '
       << value.confirmed << ' ' << std::setprecision(17) << value.angle_offset << ' ' << value.skipped << ' '
       << value.emergency_latched << ' ' << value.blade_rest_required << '\n';
  const auto content = data.str();

  auto parent = path.parent_path();
  if (parent.empty()) parent = ".";
  std::filesystem::create_directories(parent);
  const auto temporary = path.string() + ".XXXXXX";
  std::vector<char> filename(temporary.begin(), temporary.end());
  filename.push_back('\0');
  int descriptor = mkstemp(filename.data());
  check(descriptor >= 0, "Create checkpoint temporary file");
  try {
    for (std::size_t offset = 0; offset < content.size();) {
      const auto count = write(descriptor, content.data() + offset, content.size() - offset);
      if (count < 0 && errno == EINTR) continue;
      check(count > 0, "Write mission checkpoint");
      offset += static_cast<std::size_t>(count);
    }
    check(fsync(descriptor) == 0, "Sync mission checkpoint");
    const auto close_result = close(descriptor);
    descriptor = -1;
    check(close_result == 0, "Close mission checkpoint");
    check(rename(filename.data(), path.c_str()) == 0, "Replace mission checkpoint");
    const int directory = open(parent.c_str(), O_RDONLY | O_DIRECTORY);
    check(directory >= 0, "Open checkpoint directory");
    const int sync_result = fsync(directory);
    const int sync_error = errno;
    close(directory);
    errno = sync_error;
    check(sync_result == 0, "Sync checkpoint directory");
  } catch (...) {
    if (descriptor >= 0) close(descriptor);
    unlink(filename.data());
    throw;
  }
}

}  // namespace openmower_mission

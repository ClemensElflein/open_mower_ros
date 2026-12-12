#include "openmower_mission/map.hpp"

#include <stdexcept>

using namespace openmower_mission;

/// Verify first-station fallback, explicit dock selection and rejection of missing dock IDs.
int main() {
  auto map = Json::parse(R"({"areas": [], "docking_stations": [
    {"id":"first","properties":{"active":false},"position":{"x":1,"y":0},"heading":0},
    {"id":"second","position":{"x":5,"y":0},"heading":0}]})");
  const auto check = [&](double x) {
    const Map loaded("revision", map.dump(), 0.5);
    if (!loaded.dock() || loaded.dock()->station.position.x != x) {
      throw std::runtime_error("Dock selection did not match the vector map");
    }
  };
  check(1.0);
  map["selected_dock_id"] = nullptr;
  check(1.0);
  map["selected_dock_id"] = "second";
  check(5.0);
  map["selected_dock_id"] = "removed";
  try {
    check(1.0);
  } catch (const std::invalid_argument&) {
    return 0;
  }
  throw std::runtime_error("A stale explicit dock selection was silently accepted");
}

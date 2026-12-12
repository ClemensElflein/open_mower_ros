#include "openmower_mission/map.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>
#include <stdexcept>

namespace openmower_mission {
namespace {

/// Extract a finite coordinate or angle from the map JSON.
double finite_number(const Json& value) {
  const auto number = value.get<double>();
  if (!std::isfinite(number)) throw std::invalid_argument("Non-finite map coordinate");
  return number;
}

/// Build a polygon with at least three vertices and reject overflow at ROS float precision.
geometry_msgs::msg::Polygon polygon(const Json& values) {
  if (!values.is_array() || values.size() < 3) throw std::invalid_argument("Area has an invalid polygon");
  geometry_msgs::msg::Polygon result;
  for (const auto& value : values) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(finite_number(value.at("x")));
    point.y = static_cast<float>(finite_number(value.at("y")));
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) throw std::invalid_argument("Map coordinate overflow");
    result.points.push_back(point);
  }
  return result;
}

/// Combine a map point and planar heading into a ROS pose.
geometry_msgs::msg::Pose pose(const Json& point, double heading) {
  geometry_msgs::msg::Pose result;
  result.position.x = finite_number(point.at("x"));
  result.position.y = finite_number(point.at("y"));
  set_yaw(result, heading);
  return result;
}

}  // namespace

double yaw(const geometry_msgs::msg::Pose& pose) {
  const auto& q = pose.orientation;
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

void set_yaw(geometry_msgs::msg::Pose& pose, double heading) {
  pose.orientation.x = 0;
  pose.orientation.y = 0;
  pose.orientation.z = std::sin(heading * 0.5);
  pose.orientation.w = std::cos(heading * 0.5);
}

Map::Map(std::string revision, const std::string& data, double approach_distance)
    : revision_(std::move(revision)), data_(Json::parse(data)) {
  if (revision_.empty() || !data_.at("areas").is_array() || !data_.at("docking_stations").is_array()) {
    throw std::invalid_argument("Missing map revision or invalid vector map");
  }
  std::set<std::string> ids;
  for (const auto& area : data_.at("areas")) {
    const auto id = area.at("id").get<std::string>();
    const auto properties = area.value("properties", Json::object());
    if (id.empty() || !ids.insert(id).second) throw std::invalid_argument("Invalid or duplicate area ID");
    if (properties.value("type", "") == "mow" && properties.value("active", true) &&
        properties.value("mowable", true)) {
      polygon(area.at("outline"));
      areas_.push_back(id);
    }
  }

  const auto& stations = data_.at("docking_stations");
  const auto selected = data_.find("selected_dock_id");
  const bool use_first = selected == data_.end() || selected->is_null();
  if (stations.empty() && use_first) return;
  const auto found = use_first ? stations.begin()
                               : std::find_if(stations.begin(), stations.end(),
                                              [&](const Json& station) { return station.at("id") == *selected; });
  if (found == stations.end()) throw std::invalid_argument("Selected dock does not exist");

  const auto heading = finite_number(found->at("heading"));
  Dock dock;
  dock.station = pose(found->at("position"), heading);
  if (found->contains("approach_position")) {
    dock.approach = pose(found->at("approach_position"), heading);
  } else {
    dock.approach = dock.station;
    dock.approach.position.x -= approach_distance * std::cos(heading);
    dock.approach.position.y -= approach_distance * std::sin(heading);
  }
  const double dx = dock.station.position.x - dock.approach.position.x;
  const double dy = dock.station.position.y - dock.approach.position.y;
  if (std::hypot(dx, dy) < 0.1 || std::abs(std::remainder(std::atan2(dy, dx) - heading, 2 * std::numbers::pi)) > 0.35) {
    throw std::invalid_argument("Dock approach must be outside and aligned with the charging pose");
  }
  dock_ = dock;
}

Coverage::Goal Map::coverage(const std::string& area_id, Coverage::Goal settings, double angle,
                             bool absolute_angle) const {
  settings.area_id = area_id;
  settings.map_revision = revision_;
  settings.header.frame_id = "map";
  for (const auto& area : data_.at("areas")) {
    const auto properties = area.value("properties", Json::object());
    if (area.at("id") == area_id) {
      settings.outline = polygon(area.at("outline"));
      const auto& points = settings.outline.points;
      double default_heading = 0;
      for (std::size_t i = 1; i < points.size(); ++i) {
        const double dx = points[i].x - points[0].x;
        const double dy = points[i].y - points[0].y;
        if (std::hypot(dx, dy) > 2.0) {
          default_heading = std::atan2(dy, dx);
          break;
        }
      }
      if (!absolute_angle) {
        settings.angle += properties.contains("angle") && !properties["angle"].is_null()
                              ? finite_number(properties["angle"])
                              : default_heading;
      }
      settings.angle = std::remainder(settings.angle + angle, 2 * std::numbers::pi);
      const auto count = properties.value("outline_count", -1);
      const auto overlap = properties.value("outline_overlap_count", -1);
      if (count < -1 || count > 255 || overlap < -1 || overlap > 255) {
        throw std::invalid_argument("Area outline settings are invalid");
      }
      if (count >= 0) settings.outline_count = static_cast<uint8_t>(count);
      if (overlap >= 0) settings.outline_overlap_count = static_cast<uint8_t>(overlap);
      if (properties.contains("outline_offset") && !properties["outline_offset"].is_null()) {
        settings.outer_offset = finite_number(properties["outline_offset"]);
      }
    } else if (properties.value("type", "") == "obstacle" && properties.value("active", true)) {
      settings.holes.push_back(polygon(area.at("outline")));
    }
  }
  if (settings.outline.points.empty()) throw std::invalid_argument("Job area no longer exists");
  return settings;
}

}  // namespace openmower_mission

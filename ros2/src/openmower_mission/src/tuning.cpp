#include "openmower_mission/node.hpp"

#include <cmath>
#include <numbers>
#include <set>
#include <string_view>

namespace openmower_mission {
namespace {

constexpr double radians_per_degree = std::numbers::pi / 180.0;

bool bounded_double(const rclcpp::Parameter& value, double minimum, double maximum) {
  if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) return false;
  const auto number = value.as_double();
  return std::isfinite(number) && number >= minimum && number <= maximum;
}

}  // namespace

void MissionNode::initialize_coverage_tuning() {
  tune_validation_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& updates) {
    rcl_interfaces::msg::SetParametersResult result;
    if ((state_ != State::Ready && state_ != State::Docked) || !checkpoint_.job_id.empty() ||
        !checkpoint_.pending_action.empty() || !recovery_action_.empty() || goal_ || recording_pending_ || test_) {
      result.reason = "Mission must be idle with no active or recoverable mowing job before applying coverage settings.";
      return result;
    }

    auto outlines = static_cast<std::int64_t>(coverage_settings_.outline_count);
    auto overlap = static_cast<std::int64_t>(coverage_settings_.outline_overlap_count);
    std::set<std::string_view> names;
    for (const auto& value : updates) {
      const auto& name = value.get_name();
      if (!names.insert(name).second) {
        result.reason = "A coverage setting was supplied twice.";
        return result;
      }
      bool valid = false;
      if (name == "outline_count" || name == "outline_overlap_count") {
        if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
          const auto count = value.as_int();
          valid = count >= 0 && count <= 32;
          (name == "outline_count" ? outlines : overlap) = count;
        }
      } else if (name == "outline_offset") {
        valid = bounded_double(value, 0.0, 100.0);
      } else if (name == "mow_angle_degrees" || name == "mow_angle_increment_degrees") {
        valid = bounded_double(value, -360.0, 360.0);
      }
      if (!valid) {
        result.reason = "A setting is outside the live coverage allowlist or its supported range.";
        return result;
      }
    }
    if (overlap > outlines) {
      result.reason = "Outline overlap count must not exceed the outline count.";
      return result;
    }
    result.successful = true;
    return result;
  });

  // rclcpp invokes this only after every validator accepts the transaction and
  // stores the parameters. Mission commands and parameter services share the
  // node's default mutually exclusive callback group.
  tune_commit_ = add_post_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& updates) {
    for (const auto& value : updates) {
      const auto& name = value.get_name();
      if (name == "outline_count") {
        coverage_settings_.outline_count = static_cast<std::uint8_t>(value.as_int());
      } else if (name == "outline_overlap_count") {
        coverage_settings_.outline_overlap_count = static_cast<std::uint8_t>(value.as_int());
      } else if (name == "outline_offset") {
        coverage_settings_.outer_offset = value.as_double();
      } else if (name == "mow_angle_degrees") {
        coverage_settings_.angle = value.as_double() * radians_per_degree;
      } else if (name == "mow_angle_increment_degrees") {
        mow_angle_increment_ = value.as_double() * radians_per_degree;
      }
    }
  });
}

}  // namespace openmower_mission

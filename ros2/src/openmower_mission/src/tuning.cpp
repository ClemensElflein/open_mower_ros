#include "openmower_mission/node.hpp"

#include <cmath>
#include <numbers>
#include <set>
#include <string_view>

namespace openmower_mission {
namespace {

/// Conversion factor for coverage angles supplied in degrees.
constexpr double radians_per_degree = std::numbers::pi / 180.0;

/// Accept only finite floating-point parameters within inclusive bounds.
bool bounded_double(const rclcpp::Parameter& value, double minimum, double maximum) {
  if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) return false;
  const auto number = value.as_double();
  return std::isfinite(number) && number >= minimum && number <= maximum;
}

}  // namespace

void MissionNode::initialize_live_tuning() {
  tune_validation_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& updates) {
    rcl_interfaces::msg::SetParametersResult result;
    const bool may_tune_coverage = (state_ == State::Ready || state_ == State::Docked) && checkpoint_.job_id.empty() &&
                                   checkpoint_.pending_action.empty() && recovery_action_.empty() && !goal_ &&
                                   !recording_pending_ && !test_;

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
      bool coverage = false;
      if (name == "outline_count" || name == "outline_overlap_count") {
        coverage = true;
        if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
          const auto count = value.as_int();
          valid = count >= 0 && count <= 255;
          (name == "outline_count" ? outlines : overlap) = count;
        }
      } else if (name == "outline_offset") {
        coverage = true;
        valid = bounded_double(value, -1.0, 100.0);
      } else if (name == "mow_angle_degrees" || name == "mow_angle_increment_degrees") {
        coverage = true;
        valid = bounded_double(value, -360.0, 360.0);
      } else if (name == "manual_pause_mowing" || name == "add_fake_obstacle" ||
                 name == "randomize_mow_motor_direction") {
        valid = value.get_type() == rclcpp::ParameterType::PARAMETER_BOOL;
      } else if (name == "gps_timeout") {
        valid = bounded_double(value, 0.0, 60.0);
      } else if (name == "max_position_accuracy") {
        valid = bounded_double(value, 0.01, 1.0);
      } else if (name == "docking_extra_time") {
        valid = bounded_double(value, 0.0, 1.0);
      } else if (name == "max_first_point_attempts") {
        valid =
            value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER && value.as_int() >= 1 && value.as_int() <= 10;
      }
      if (coverage && !may_tune_coverage) {
        result.reason = "Mission must be idle with no active or recoverable job before applying coverage settings.";
        return result;
      }
      if (!valid) {
        result.reason = "A setting is outside the live mission allowlist or its supported range.";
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
    bool safety_setting_changed = false;
    bool hold_activated = false;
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
      } else if (name == "manual_pause_mowing") {
        hold_activated = !manual_pause_mowing_ && value.as_bool();
        manual_pause_mowing_ = value.as_bool();
        safety_setting_changed = true;
      } else if (name == "gps_timeout") {
        gps_timeout_ = value.as_double();
      } else if (name == "max_position_accuracy") {
        max_position_accuracy_ = value.as_double();
        safety_setting_changed = true;
      } else if (name == "docking_extra_time") {
        docking_extra_time_ = value.as_double();
      } else if (name == "randomize_mow_motor_direction") {
        // Direction can change only when authorizing a new job or manual run.
        randomize_mow_motor_direction_ = value.as_bool();
      } else if (name == "add_fake_obstacle") {
        add_fake_obstacle_ = value.as_bool();
      } else if (name == "max_first_point_attempts") {
        max_first_point_attempts_ = static_cast<unsigned>(value.as_int());
      }
    }
    if (hold_activated && is_job_state(state_) && !test_ && !redocking_) {
      auto_return_ = conditions().has_dock;
      pause("MANUAL_MOWING_HOLD", "Mowing was held by the operator.");
    } else {
      if (safety_setting_changed) publish_outputs();
      publish_state();
    }
  });
}

}  // namespace openmower_mission

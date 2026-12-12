#ifndef INPUTSERVICEINTERFACE_H
#define INPUTSERVICEINTERFACE_H

#include <mower_msgs/HighLevelStatus.h>
#include <ros/ros.h>

#include <InputServiceInterfaceBase.hpp>
#include <vector>

using json = nlohmann::ordered_json;

class InputServiceInterface : public InputServiceInterfaceBase {
 public:
  InputServiceInterface(uint16_t service_id, const xbot::serviceif::Context& ctx, const ros::NodeHandle& param_nh,
                        ros::Publisher action_pub)
      : InputServiceInterfaceBase(service_id, ctx),
        config_file_(param_nh.param<std::string>("services/input/config_file", "")),
        lift_multiple_delay_(param_nh.param("services/input/lift_multiple_delay", -1)),
        collision_multiple_delay_(param_nh.param("services/input/collision_multiple_delay", -1)),
        action_pub_(action_pub),
        current_context_("idle") {
    param_nh.getParam("services/input/enabled_groups", enabled_groups_);
    ros::NodeHandle nh;
    high_level_status_sub_ =
        nh.subscribe("mower_logic/current_state", 1, &InputServiceInterface::highLevelStatusReceived, this);
  }

  bool OnConfigurationRequested(uint16_t service_id) override;
  void OnActiveInputsChanged(const uint64_t& new_value) override;
  void OnInputEventChanged(const uint8_t* new_value, uint32_t length) override;
  void OnAction(std::string raw_payload);

 private:
  std::string config_file_;
  int lift_multiple_delay_;
  int collision_multiple_delay_;
  std::vector<std::string> enabled_groups_;
  std::vector<json> inputs_;
  ros::Publisher action_pub_;
  ros::Subscriber high_level_status_sub_;
  std::string current_context_;

  void highLevelStatusReceived(const mower_msgs::HighLevelStatus::ConstPtr& msg);
  bool TriggerActionForContext(json& actions, std::string context);
};

#endif  // INPUTSERVICEINTERFACE_H

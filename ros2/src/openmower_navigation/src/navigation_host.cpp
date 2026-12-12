// SPDX-License-Identifier: GPL-3.0-or-later
#include <chrono>
#include <csignal>
#include <cstddef>
#include <exception>
#include <memory>
#include <pthread.h>
#include <thread>
#include <vector>

#include "nav2_behaviors/behavior_server.hpp"
#include "nav2_bt_navigator/bt_navigator.hpp"
#include "nav2_controller/controller_server.hpp"
#include "nav2_lifecycle_manager/lifecycle_manager.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "nav2_planner/planner_server.hpp"
#include "nav2_ros_common/node_thread.hpp"
#include "opennav_docking/docking_server.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcpputils/join.hpp"
#include "rcpputils/scope_exit.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{
using namespace std::chrono_literals;
using Manage = nav2_msgs::srv::ManageLifecycleNodes;

class PlannerServer : public nav2_planner::PlannerServer
{
protected:
  /// Verify all requested planner plugins before starting Nav2's costmap executor.
  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override
  {
    // Nav2 starts the costmap executor before loading planners. A failed configuration
    // can cancel that executor before it enters spin(), leaving cleanup stuck on join().
    try {
      nav2_planner::ParameterHandler parameters(shared_from_this(), get_logger());
      const auto & config = *parameters.getParams();
      for (std::size_t i = 0; i < config.planner_ids.size(); ++i) {
        const auto & type = config.planner_types[i];
        if (!gp_loader_.isClassAvailable(type)) {
          RCLCPP_FATAL(get_logger(),
            "Parameter '%s.plugin' selects unregistered global planner '%s'. Available plugins: %s.",
            config.planner_ids[i].c_str(), type.c_str(),
            rcpputils::join(gp_loader_.getDeclaredClasses(), ", ").c_str());
          return nav2::CallbackReturn::FAILURE;
        }
      }
    } catch (const std::exception & error) {
      RCLCPP_FATAL(get_logger(), "Invalid global planner parameters: %s", error.what());
      return nav2::CallbackReturn::FAILURE;
    }
    return nav2_planner::PlannerServer::on_configure(state);
  }
};

/// Release simulated costmap clocks and request bounded shutdown of active lifecycle nodes.
void stop_navigation()
{
  const auto node = std::make_shared<rclcpp::Node>("navigation_shutdown");
  if (node->get_parameter("use_sim_time").as_bool()) {
    // The simulator may stop publishing /clock before Nav2 joins the costmap threads.
    for (const auto name : {"local_costmap/local_costmap", "global_costmap/global_costmap"}) {
      const auto costmap = std::make_shared<rclcpp::AsyncParametersClient>(node, name);
      if (!costmap->wait_for_service(250ms)) {
        continue;
      }
      auto switched = costmap->set_parameters({rclcpp::Parameter("use_sim_time", false)});
      if (rclcpp::spin_until_future_complete(node, switched, 250ms) != rclcpp::FutureReturnCode::SUCCESS ||
        !switched.get().front().successful)
      {
        RCLCPP_WARN(node->get_logger(), "Could not release the simulation clock on %s.", name);
      }
    }
  }
  const auto is_active = node->create_client<std_srvs::srv::Trigger>(
    "lifecycle_manager_navigation/is_active");
  if (!is_active->wait_for_service(250ms)) {
    return;
  }
  auto active = is_active->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  if (rclcpp::spin_until_future_complete(node, active, 500ms) != rclcpp::FutureReturnCode::SUCCESS ||
    !active.get()->success)
  {
    return;
  }
  const auto manage = node->create_client<Manage>("lifecycle_manager_navigation/manage_nodes");
  if (!manage->wait_for_service(250ms)) {
    return;
  }
  auto request = std::make_shared<Manage::Request>();
  request->command = Manage::Request::SHUTDOWN;
  auto stopped = manage->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, stopped, 2500ms) != rclcpp::FutureReturnCode::SUCCESS ||
    !stopped.get()->success)
  {
    RCLCPP_WARN(node->get_logger(), "Nav2 did not confirm lifecycle shutdown.");
  }
}

/// Spin each navigation server on its own executor and wait for a termination signal.
int serve_navigation(const sigset_t & signals)
{
  const auto planner = std::make_shared<PlannerServer>();
  const auto controller = std::make_shared<nav2_controller::ControllerServer>();
  const auto behavior = std::make_shared<behavior_server::BehaviorServer>(
    rclcpp::NodeOptions().arguments({"--ros-args", "-r", "cmd_vel:=cmd_vel_recovery"}));
  const auto navigator = std::make_shared<nav2_bt_navigator::BtNavigator>();
  const auto dock = std::make_shared<opennav_docking::DockingServer>();
  const auto manager = std::make_shared<nav2_lifecycle_manager::LifecycleManager>(
    rclcpp::NodeOptions().arguments({"--ros-args", "-r", "__node:=lifecycle_manager_navigation"}));
  // Workers release their executors before this guard runs while every node is alive.
  const auto ros_context = rcpputils::make_scope_exit([] {rclcpp::shutdown();});
  std::vector<std::unique_ptr<nav2::NodeThread>> workers;
  for (const auto & node : {
      planner->get_node_base_interface(), controller->get_node_base_interface(),
      behavior->get_node_base_interface(), navigator->get_node_base_interface(),
      dock->get_node_base_interface(), manager->get_node_base_interface()})
  {
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
    workers.push_back(std::make_unique<nav2::NodeThread>(executor));
    // Avoid cancelling a worker before its executor has entered spin().
    while (!executor->is_spinning()) {
      std::this_thread::yield();
    }
  }
  int received;
  const int status = sigwait(&signals, &received);
  if (status == 0) {
    stop_navigation();
  }
  return status == 0 ? 0 : 1;
}
}  // namespace

/// Block process signals before ROS starts so the host can coordinate lifecycle shutdown.
int main(int argc, char ** argv)
{
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  if (pthread_sigmask(SIG_BLOCK, &signals, nullptr) != 0) {
    return 1;
  }
  try {
    rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
    return serve_navigation(signals);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("navigation_host"), "%s", error.what());
  }
  return 1;
}

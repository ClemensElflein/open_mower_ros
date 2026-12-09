cmake_minimum_required(VERSION 3.22)
project(openmower_navigation)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_behaviors REQUIRED)
find_package(nav2_bt_navigator REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_lifecycle_manager REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_planner REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(openmower_interfaces REQUIRED)
find_package(opennav_docking REQUIRED)
find_package(opennav_docking_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
install(PROGRAMS scripts/activate_navigation DESTINATION lib/${PROJECT_NAME})

add_executable(navigation_host src/navigation_host.cpp)
target_compile_features(navigation_host PRIVATE cxx_std_20)
target_link_libraries(navigation_host PRIVATE
  nav2_behaviors::behavior_server_core nav2_bt_navigator::bt_navigator_core
  nav2_controller::controller_server_core nav2_lifecycle_manager::nav2_lifecycle_manager_core
  nav2_msgs::nav2_msgs__rosidl_typesupport_cpp nav2_planner::planner_server_core
  nav2_ros_common::nav2_ros_common opennav_docking::opennav_docking_core
  rclcpp::rclcpp rcpputils::rcpputils std_srvs::std_srvs__rosidl_typesupport_cpp)
install(TARGETS navigation_host DESTINATION lib/${PROJECT_NAME})

add_library(openmower_charging_dock SHARED src/mower_charging_dock.cpp)
target_compile_features(openmower_charging_dock PRIVATE cxx_std_17)
target_include_directories(openmower_charging_dock PRIVATE include)
target_link_libraries(openmower_charging_dock PRIVATE
  geometry_msgs::geometry_msgs__rosidl_generator_cpp
  nav2_ros_common::nav2_ros_common
  openmower_interfaces::openmower_interfaces__rosidl_typesupport_cpp
  opennav_docking_core::opennav_docking_core
  pluginlib::pluginlib rclcpp::rclcpp tf2::tf2 tf2_geometry_msgs::tf2_geometry_msgs)
pluginlib_export_plugin_description_file(opennav_docking_core dock_plugin.xml)
add_library(openmower_outline_approach SHARED src/outline_approach_layer.cpp)
target_compile_features(openmower_outline_approach PRIVATE cxx_std_17)
target_link_libraries(openmower_outline_approach PRIVATE
  geometry_msgs::geometry_msgs nav2_costmap_2d::nav2_costmap_2d_core pluginlib::pluginlib rclcpp::rclcpp)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugin.xml)
install(TARGETS openmower_charging_dock openmower_outline_approach LIBRARY DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_charge_observation test/test_charge_observation.cpp)
  target_compile_features(test_charge_observation PRIVATE cxx_std_17)
  target_include_directories(test_charge_observation PRIVATE include)
  add_test(NAME charge_observation COMMAND test_charge_observation)
endif()
ament_package()

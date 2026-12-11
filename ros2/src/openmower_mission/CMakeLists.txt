cmake_minimum_required(VERSION 3.20)
project(openmower_mission)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(openmower_interfaces REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(yasmin 6.1.4 EXACT REQUIRED)
find_package(yasmin_viewer REQUIRED)

add_library(openmower_mission_core STATIC src/checkpoint.cpp src/mission.cpp src/progress.cpp src/undock.cpp)
set_target_properties(openmower_mission_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(openmower_mission_core PUBLIC include)
target_link_libraries(openmower_mission_core PUBLIC OpenSSL::Crypto)

add_library(openmower_mission_graph SHARED src/graph.cpp)
target_include_directories(openmower_mission_graph PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(openmower_mission_graph
  PUBLIC yasmin::yasmin
  PRIVATE openmower_mission_core tinyxml2::tinyxml2 pluginlib::pluginlib)
pluginlib_export_plugin_description_file(yasmin plugins.xml)
add_library(openmower_mission_example SHARED examples/idle_inspection.cpp)
target_link_libraries(openmower_mission_example PRIVATE openmower_mission_graph pluginlib::pluginlib)
pluginlib_export_plugin_description_file(yasmin examples/idle_plugins.xml)

add_executable(mission_node src/node.cpp src/execution.cpp src/map.cpp src/tuning.cpp)
target_link_libraries(mission_node PRIVATE
  openmower_mission_core openmower_mission_graph nlohmann_json::nlohmann_json SQLite::SQLite3
  action_msgs::action_msgs ament_index_cpp::ament_index_cpp geometry_msgs::geometry_msgs
  nav2_msgs::nav2_msgs nav_msgs::nav_msgs openmower_interfaces::openmower_interfaces
  rclcpp::rclcpp rclcpp_action::rclcpp_action std_msgs::std_msgs std_srvs::std_srvs
  tf2_geometry_msgs::tf2_geometry_msgs tf2_ros::tf2_ros yasmin::yasmin yasmin_viewer::yasmin_viewer)

add_executable(reset_action src/reset_action.cpp)
target_link_libraries(reset_action PRIVATE openmower_mission_core)

install(TARGETS openmower_mission_graph EXPORT export_openmower_mission LIBRARY DESTINATION lib)
install(TARGETS openmower_mission_example LIBRARY DESTINATION lib)
install(FILES include/openmower_mission/passive_state.hpp DESTINATION include/openmower_mission)
install(FILES examples/idle_inspection.cpp examples/extend_chart.py DESTINATION share/${PROJECT_NAME}/examples)
ament_export_targets(export_openmower_mission HAS_LIBRARY_TARGET)
ament_export_dependencies(yasmin)
install(TARGETS mission_node reset_action DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY graph DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(mission_core_test test/mission_core_test.cpp)
  target_link_libraries(mission_core_test PRIVATE openmower_mission_core)
  add_test(NAME mission_core_test COMMAND mission_core_test)
  add_executable(mission_graph_test test/mission_graph_test.cpp)
  target_link_libraries(mission_graph_test PRIVATE openmower_mission_core openmower_mission_graph yasmin::yasmin)
  add_test(NAME mission_graph_test COMMAND mission_graph_test "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  add_test(NAME mission_ros_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_ros_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  add_test(NAME mission_navigation_readiness_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_ros_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml" --navigation-readiness-only)
  set_tests_properties(mission_navigation_readiness_test PROPERTIES TIMEOUT 35 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=113")
  add_test(NAME mission_parity_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_parity_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  set_tests_properties(mission_parity_test PROPERTIES TIMEOUT 65 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=89")
  add_test(NAME mission_tracking_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_tracking_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  set_tests_properties(mission_tracking_test PROPERTIES TIMEOUT 40 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=90")
  add_library(checkpoint_delay SHARED test/checkpoint_delay.cpp)
  target_link_libraries(checkpoint_delay PRIVATE openmower_mission_core ${CMAKE_DL_LIBS})
  add_test(NAME mission_checkpoint_delay_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_tracking_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml" $<TARGET_FILE:checkpoint_delay>)
  set_tests_properties(mission_checkpoint_delay_test PROPERTIES TIMEOUT 30 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=93")
  add_test(NAME mission_start_checkpoint_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_start_checkpoint_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml" $<TARGET_FILE:checkpoint_delay>)
  set_tests_properties(mission_start_checkpoint_test PROPERTIES TIMEOUT 40 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=94")
  add_test(NAME mission_blade_rest_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_blade_rest_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  set_tests_properties(mission_blade_rest_test PROPERTIES TIMEOUT 55 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=91")
  add_test(NAME mission_rest_checkpoint_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_rest_checkpoint_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml" $<TARGET_FILE:checkpoint_delay>)
  set_tests_properties(mission_rest_checkpoint_test PROPERTIES TIMEOUT 35 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=95")
  add_test(NAME mission_rest_checkpoint_failure_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_rest_checkpoint_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml" $<TARGET_FILE:checkpoint_delay>
      --fail-write)
  set_tests_properties(mission_rest_checkpoint_failure_test PROPERTIES TIMEOUT 35 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=96")
  add_test(NAME mission_blade_direction_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_blade_direction_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  set_tests_properties(mission_blade_direction_test PROPERTIES TIMEOUT 45 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=92")
  add_test(NAME mission_editor_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_editor_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml"
      "${CMAKE_CURRENT_SOURCE_DIR}/examples/extend_chart.py")
  set_tests_properties(mission_editor_test PROPERTIES TIMEOUT 95 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=69")
  set_tests_properties(mission_ros_test PROPERTIES TIMEOUT 90 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=67")
  add_test(NAME mission_action_result_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/mission_action_result_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  set_tests_properties(mission_action_result_test PROPERTIES TIMEOUT 80 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=85")
  add_executable(mission_map_dock_test test/map_dock_test.cpp src/map.cpp)
  target_include_directories(mission_map_dock_test PRIVATE include)
  target_link_libraries(mission_map_dock_test PRIVATE geometry_msgs::geometry_msgs
    nlohmann_json::nlohmann_json openmower_interfaces::openmower_interfaces)
  add_test(NAME mission_map_dock_test COMMAND mission_map_dock_test)
  add_test(NAME mission_skip_map_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/skip_map_test.py" $<TARGET_FILE:mission_node>)
  set_tests_properties(mission_skip_map_test PROPERTIES TIMEOUT 45 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  add_test(NAME mission_active_skip_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/active_skip_test.py"
      $<TARGET_FILE:mission_node> "${CMAKE_CURRENT_SOURCE_DIR}/graph/mission_v1.xml")
  set_tests_properties(mission_active_skip_test PROPERTIES TIMEOUT 60 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=88")
endif()

ament_package()

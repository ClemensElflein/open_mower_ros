cmake_minimum_required(VERSION 3.20)
project(openmower_perimeter)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(openmower_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(perimeter_node src/node.cpp)
target_compile_features(perimeter_node PRIVATE cxx_std_20)
target_compile_options(perimeter_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(perimeter_node PRIVATE geometry_msgs::geometry_msgs nav2_msgs::nav2_msgs
  nav_msgs::nav_msgs openmower_interfaces::openmower_interfaces rclcpp::rclcpp rclcpp_action::rclcpp_action)
install(TARGETS perimeter_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME perimeter_supplier_test
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/supplier_test.py" $<TARGET_FILE:perimeter_node>)
  set_tests_properties(perimeter_supplier_test PROPERTIES TIMEOUT 65 ENVIRONMENT
    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=129")
endif()

ament_package()

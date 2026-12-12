cmake_minimum_required(VERSION 3.16)
project(openmower_localization)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(openmower_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_library(GEOGRAPHIC_LIB GeographicLib REQUIRED)
add_executable(reference_node src/reference_node.cpp src/estimator/xbot_positioning_core.cpp)
target_compile_features(reference_node PRIVATE cxx_std_17)
target_include_directories(reference_node PRIVATE src/estimator include)
target_link_libraries(reference_node PRIVATE rclcpp::rclcpp tf2_ros::tf2_ros Eigen3::Eigen
  ${GEOGRAPHIC_LIB} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS}
  ${std_srvs_TARGETS} ${std_msgs_TARGETS} ${openmower_interfaces_TARGETS})
install(TARGETS reference_node DESTINATION lib/${PROJECT_NAME})
install(FILES src/estimator/LICENSE DESTINATION share/${PROJECT_NAME} RENAME LICENSE-estimator)
install(FILES include/kalman/LICENSE DESTINATION share/${PROJECT_NAME} RENAME LICENSE-Kalman)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME localization_sensor_replay COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/sensor_replay.py $<TARGET_FILE:reference_node>)
  add_test(NAME localization_course_replay COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/course_replay.py $<TARGET_FILE:reference_node>)
  add_test(NAME localization_heading_replay COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/heading_replay.py $<TARGET_FILE:reference_node>)
  add_test(NAME localization_odometry_heading_replay COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/odometry_heading_replay.py $<TARGET_FILE:reference_node>)
  set_tests_properties(localization_sensor_replay localization_course_replay localization_heading_replay
    localization_odometry_heading_replay PROPERTIES TIMEOUT 35)
endif()
ament_package()

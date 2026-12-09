cmake_minimum_required(VERSION 3.20)
project(openmower_gateway)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RpcRequest.msg"
  "msg/RpcResponse.msg"
  "msg/SensorReading.msg"
  "srv/RegisterMethods.srv"
  DEPENDENCIES std_msgs
)
ament_python_install_package(openmower_gateway_runtime)
install(PROGRAMS scripts/mqtt_gateway DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY owner_ui DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(gateway_wire test/test_wire.py)
  ament_add_pytest_test(gateway_legacy_socket test/test_legacy_socket.py)
  ament_add_pytest_test(gateway_mosquitto test/test_mosquitto.py TIMEOUT 90)
  ament_add_pytest_test(gateway_live_settings test/test_live_settings.py TIMEOUT 90)
  ament_add_pytest_test(gateway_home_assistant test/test_ha_contract.py TIMEOUT 180)
endif()
ament_package()

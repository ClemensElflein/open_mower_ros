## Build a firmware peer with the service schemas for the requested V2 release.
function(released_wire_fixture target)
  add_executable(${target} "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/firmware.cpp")
  target_include_directories(${target} PRIVATE "${OPENMOWER_SERVICES_DIR}")
  foreach(service IN ITEMS Meta DiffDrive Mower Bms Emergency Power Imu HighLevel)
    string(REGEX REPLACE "([a-z])([A-Z])" "\\1_\\2" schema "${service}")
    string(TOLOWER "${schema}" schema)
    set(directory "${OPENMOWER_SERVICES_DIR}")
    if(service MATCHES "^(Meta|DiffDrive|Mower)$" OR (service STREQUAL "Bms" AND target STREQUAL "released_v14_firmware"))
      set(directory "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/schemas")
    endif()
    target_add_service(${target} "${service}Service" "${directory}/${schema}_service.json")
  endforeach()
endfunction()

add_subdirectory(v14)
add_subdirectory(v15)
add_test(NAME released_v2_wire COMMAND python3 "${CMAKE_CURRENT_SOURCE_DIR}/wire.py"
  --v14 $<TARGET_FILE:released_v14_firmware> --v15 $<TARGET_FILE:released_v15_firmware>
  --comms $<TARGET_FILE:mower_comms> --artifacts "${CMAKE_CURRENT_BINARY_DIR}/wire-artifacts")
set_tests_properties(released_v2_wire PROPERTIES TIMEOUT 100 ENVIRONMENT "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_DOMAIN_ID=97" RUN_SERIAL ON)

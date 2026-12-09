cmake_minimum_required(VERSION 3.22)
project(openmower_coverage)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

option(OPENMOWER_BUILD_SLIC3R "Build the default Slic3r coverage provider" ON)
if(OPENMOWER_BUILD_SLIC3R)
  add_subdirectory(slic3r)
  install(TARGETS slic3r_paths DESTINATION lib/${PROJECT_NAME})
  install(PROGRAMS scripts/slic3r_provider DESTINATION lib/${PROJECT_NAME})
  install(FILES "${OPENMOWER_SLIC3R_LICENSE}" DESTINATION share/${PROJECT_NAME} RENAME LICENSE-Slic3r)
endif()
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/coverage_server scripts/example_provider scripts/legacy_provider DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(coverage_core test/test_coverage.py APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  if(OPENMOWER_BUILD_SLIC3R)
    ament_add_pytest_test(slic3r_coverage test/test_slic3r.py
      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
      ENV OPENMOWER_SLIC3R_WORKER=$<TARGET_FILE:slic3r_paths>)
  endif()
endif()
ament_package()

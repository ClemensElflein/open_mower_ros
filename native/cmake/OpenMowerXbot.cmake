# Build bindings from the same pinned definitions on both sides of the link.
get_filename_component(_openmower_root "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(XBOT_FRAMEWORK_DIR "${_openmower_root}/third_party/xbot_framework" CACHE PATH "Pinned xbot_framework checkout")
set(OPENMOWER_SERVICES_DIR "${_openmower_root}/services" CACHE PATH "Pinned OpenMower service definitions")
if(NOT EXISTS "${XBOT_FRAMEWORK_DIR}/codegen/cmake/AddService.cmake" OR
   NOT EXISTS "${OPENMOWER_SERVICES_DIR}/service_ids.h")
  message(FATAL_ERROR "Initialize the pinned xbot_framework and services submodules or set XBOT_FRAMEWORK_DIR and OPENMOWER_SERVICES_DIR")
endif()
if(NOT TARGET xbot-service AND NOT TARGET xbot-service-interface)
  ## Limit the static library setting to the embedded xbot build.
  function(_openmower_add_xbot)
    # The parent installs the applications. Keep these private dependencies in the executable.
    set(BUILD_SHARED_LIBS OFF)
    add_subdirectory("${XBOT_FRAMEWORK_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/xbot" EXCLUDE_FROM_ALL)
  endfunction()
  _openmower_add_xbot()
endif()
get_property(_xbot_codegen_binary DIRECTORY "${XBOT_FRAMEWORK_DIR}/codegen" PROPERTY BINARY_DIR)
## Use the Python environment that contains the xbot generator dependencies.
set(Python3_EXECUTABLE "${_xbot_codegen_binary}/.venv/bin/python3")
include("${XBOT_FRAMEWORK_DIR}/codegen/cmake/AddService.cmake")
include("${XBOT_FRAMEWORK_DIR}/codegen/cmake/AddServiceInterface.cmake")

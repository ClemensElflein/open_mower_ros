cmake_minimum_required(VERSION 3.16)
project(openmower_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PlanCoverage.action"
  "msg/ActuatorCommand.msg"
  "msg/CoverageSegment.msg"
  "msg/BmsTelemetry.msg"
  "msg/ChargerTelemetry.msg"
  "msg/EscTelemetry.msg"
  "msg/GnssCourse.msg"
  "msg/GnssHeading.msg"
  "msg/HardwareStatus.msg"
  "msg/HardwareTelemetry.msg"
  "msg/LegacyCoveragePath.msg"
  "msg/LocalizationStatus.msg"
  "msg/MissionState.msg"
  "msg/Perimeter.msg"
  "srv/AcknowledgeEmergency.srv"
  "srv/GetMap.srv"
  "srv/GetMissionState.srv"
  "srv/LegacyPlanPath.srv"
  "srv/MissionCommand.srv"
  "srv/PerimeterControl.srv"
  "srv/SaveMap.srv"
  "srv/DisplaceSimulation.srv"
  "srv/SetSimulationVoltage.srv"
  DEPENDENCIES std_msgs geometry_msgs nav_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

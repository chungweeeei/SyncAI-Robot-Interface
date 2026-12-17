cmake_minimum_required(VERSION 3.8)
project(syncai_common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# MappingStatus.stamp and LocalizationStatus.stamp are builtin_interfaces/Time,
# FleetRobotState and PeerIntent carry geometry_msgs points,
# NavigateToGoal carries
# geometry_msgs/PoseStamped (goal and feedback), and the
# ComputePath* results a nav_msgs/Path (2026-11) -- the fields here of
# another package's type, so the DEPENDENCIES entry below is load-bearing
# for all of them.
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DriverFault.msg"
  "msg/DriverStatus.msg"
  "msg/FleetRobotState.msg"
  "msg/IMUState.msg"
  "msg/LocalizationStatus.msg"
  "msg/MappingStatus.msg"
  "msg/MotorState.msg"
  "msg/MotorStates.msg"
  "msg/PeerIntent.msg"
  "msg/RobotBatteryStatus.msg"
  "msg/RobotLocalizationStatus.msg"
  "msg/RobotLowLevelMode.msg"
  "msg/RobotMode.msg"
  "msg/RobotNetworkStatus.msg"
  "msg/RobotPose.msg"
  "msg/RobotState.msg"
  "msg/RobotStatus.msg"
  "msg/WifiConnection.msg"
  "msg/WifiNetwork.msg"
  "msg/WifiStatus.msg"
  "srv/ActivateWifiConnection.srv"
  "srv/ConnectWifiNetwork.srv"
  "srv/DeleteWifiConnection.srv"
  "srv/GetMode.srv"
  "srv/ListWifiConnections.srv"
  "srv/ScanWifiNetworks.srv"
  "srv/SetMotionKey.srv"
  "srv/SetPolicyMode.srv"
  "srv/SetSpeedScale.srv"
  "srv/SwitchMode.srv"
  "srv/RestartMode.srv"
  "srv/ResetLIO.srv"
  "srv/SaveMaps.srv"
  "srv/ResetMapping.srv"
  "srv/StartMapping.srv"
  "srv/ResumeMapping.srv"
  "srv/RefineMap.srv"
  "srv/SavePoses.srv"
  "srv/Relocalize.srv"
  "srv/IsValid.srv"
  "srv/AutoLocalize.srv"
  "srv/ResetOdometry.srv"
  "srv/DetectLandmark.srv"
  "srv/SetRobotState.srv"
  "srv/BeginTask.srv"
  "srv/EndTask.srv"
  "action/ExecuteTask.action"
  "action/NavigateToGoal.action"
  "action/ComputePathToPose.action"
  "action/ComputePathThroughPoses.action"
  "action/NavigateThroughGoals.action"
  "action/TrackPose.action"
  DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()

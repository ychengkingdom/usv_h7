cmake_minimum_required(VERSION 3.8)
project(usv_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# 自定义消息
set(msg_files
  # 感知
  "msg/TrackedObject.msg"
  "msg/TrackedObjectArray.msg"
  "msg/RadarScan.msg"
  "msg/RadarTarget.msg"
  "msg/AISMessage.msg"

  # 控制
  "msg/ThrusterCommand.msg"
  "msg/RudderCommand.msg"
  "msg/ControlDiagnostics.msg"

  # 导航
  "msg/USVNavigationState.msg"
  "msg/MissionWaypoint.msg"
  "msg/MissionStatus.msg"

  # 系统
  "msg/SystemHealth.msg"
  "msg/SafetyEvent.msg"
)

# 自定义服务
set(srv_files
  "srv/SetMission.srv"
  "srv/SetControlMode.srv"
  "srv/GetSystemStatus.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

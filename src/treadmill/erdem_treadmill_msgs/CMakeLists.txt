cmake_minimum_required(VERSION 3.8)
project(erdem_treadmill_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TreadmillState.msg"
  "msg/LidarPose.msg"
  "msg/TreadmillEstimate.msg"
  "msg/ControlDebug.msg"
  "srv/SetController.srv"
  "srv/SetSetpoint.srv"
  DEPENDENCIES std_msgs)

ament_package()

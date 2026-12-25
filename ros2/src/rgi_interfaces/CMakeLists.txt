cmake_minimum_required(VERSION 3.8)
project(rgi_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GripStatus.msg"
  "msg/GripCmd.msg"
  "srv/GetState.srv"
  "srv/Initialize.srv"
  "srv/Move.srv"
  "srv/Rotate.srv"
  "srv/StopRotate.srv"
  "srv/ResetRotate.srv"
  "srv/Save.srv"
  "srv/Recalibrate.srv"
  "action/Move.action"
  "action/Rotate.action"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

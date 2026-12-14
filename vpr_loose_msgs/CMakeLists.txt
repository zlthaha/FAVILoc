cmake_minimum_required(VERSION 3.8)
project(vpr_loose_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LooseVprMeasurement.msg"
  "msg/LooseVprQuery.msg"
  "msg/LooseVprRetrieval.msg"
  "msg/LooseVprFusionStatus.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs sensor_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

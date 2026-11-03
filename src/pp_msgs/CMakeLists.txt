cmake_minimum_required(VERSION 3.8)
project(pp_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Actor.msg"
  "msg/ActorArray.msg"
  "msg/ControlCmd.msg"
  "msg/Detection2D.msg"
  "msg/Detection2DArray.msg"
  "msg/DrivingMode.msg"
  "msg/EgoState.msg"
  "msg/FaultEvent.msg"
  "msg/LeadVehicle.msg"
  "msg/Object.msg"
  "msg/ObjectArray.msg"
  "msg/Obstacle.msg"
  "msg/ObstacleArray.msg"
  "msg/Occlusion.msg"
  "msg/RiskState.msg"
  "msg/SensorHealth.msg"
  "msg/SensorStatus.msg"
  "msg/SimEvent.msg"
  "msg/SpeedRequest.msg"
  "msg/TargetSpeed.msg"
  "msg/TrafficLight.msg"
  "msg/TrafficLightArray.msg"
  "msg/VisibleSegment.msg"
  "msg/VisibleSegmentArray.msg"
  "msg/Zone.msg"
  "msg/ZoneInfo.msg"
  "msg/ZoneMap.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

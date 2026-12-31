cmake_minimum_required(VERSION 3.20)
project(rover_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmState.msg"
  "msg/ArmView.msg"
  "msg/AudioChunk.msg"
  "msg/BoxSpot.msg"
  "msg/BoxSpots.msg"
  "msg/CameraHead.msg"
  "msg/EngineeringView.msg"
  "msg/ExploreShare.msg"
  "msg/FallenThing.msg"
  "msg/FallenThingArray.msg"
  "msg/InventoryItem.msg"
  "msg/InventoryItemArray.msg"
  "msg/MissionStatus.msg"
  "msg/Person.msg"
  "msg/PersonArray.msg"
  "msg/Place.msg"
  "msg/PlaceArray.msg"
  "msg/PlaceVisit.msg"
  "msg/PlaceVisitArray.msg"
  "msg/VoiceCommand.msg"
  "msg/Zone.msg"
  "msg/ZoneArray.msg"
  "msg/ZoneRequest.msg"
  "srv/SavePlace.srv"
  "action/Explore.action"
  "action/HandleBox.action"
  DEPENDENCIES builtin_interfaces geometry_msgs sensor_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

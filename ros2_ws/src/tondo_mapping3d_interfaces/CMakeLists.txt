cmake_minimum_required(VERSION 3.8)
project(tondo_mapping3d_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Map3dSweep.action"
  "srv/Map3dFile.srv"
)

ament_package()

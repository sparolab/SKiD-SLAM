cmake_minimum_required(VERSION 3.16)
project(skid_aerial_navigation)
# Messages only: the ROS 2 twin of the two messages of exploration/envs/common/ros1/aerial/skid_aerial_navigation
# (AerialStatus, PlanningScanOrigin), with the same names and fields. The only change is ROS 1's builtin `time`, which
# is builtin_interfaces/Time here. The flight backend, its services and its nodes are not ported (README.md).

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AerialStatus.msg"
  "msg/PlanningScanOrigin.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

if(BUILD_TESTING)
  # Every ROS 1 message exists here with the same field names and types (time -> builtin_interfaces/Time).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_msg_parity test/test_msg_parity.py
    ENV SKID_AERIAL_NAVIGATION_ROS1_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../../envs/common/ros1/aerial/skid_aerial_navigation/msg)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

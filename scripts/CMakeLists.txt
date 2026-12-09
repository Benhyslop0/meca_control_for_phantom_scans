cmake_minimum_required(VERSION 3.10)
project(meca_controller)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(meca_controller meca_controller.c++)
target_link_libraries(meca_controller
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_ros_planning_interface
  geometry_msgs::geometry_msgs
)

install(TARGETS meca_controller DESTINATION lib/${PROJECT_NAME})

ament_package()

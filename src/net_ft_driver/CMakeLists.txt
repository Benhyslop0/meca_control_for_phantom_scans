
cmake_minimum_required(VERSION 3.10)
project(net_ft_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# ============================================================
# Build system
# ============================================================

find_package(ament_cmake REQUIRED)


# ============================================================
# ROS 2 dependencies
# ============================================================

find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)


# ============================================================
# External dependencies
# ============================================================

# ASIO
find_package(asio_cmake_module REQUIRED)
find_package(ASIO REQUIRED)

# CURLPP
find_package(PkgConfig REQUIRED)
pkg_check_modules(CURLPP REQUIRED curlpp)

# TinyXML2
find_package(TinyXML2 REQUIRED)


# ============================================================
# Dependency information
# ============================================================

message(STATUS "ASIO includes: ${ASIO_INCLUDE_DIRS}")
message(STATUS "CURLPP includes: ${CURLPP_INCLUDE_DIRS}")
message(STATUS "CURLPP libraries: ${CURLPP_LIBRARIES}")
message(STATUS "CURLPP library dirs: ${CURLPP_LIBRARY_DIRS}")


# ============================================================
# Create shared library
# ============================================================

add_library(
  ${PROJECT_NAME}
  SHARED
  src/hardware_interface.cpp
  src/interfaces/net_ft_interface.cpp
  src/interfaces/ati_ft_interface.cpp
  src/interfaces/ati_axia_ft_interface.cpp
  src/interfaces/onrobot_ft_interface.cpp
)


# ============================================================
# Include directories
# ============================================================

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(
  ${PROJECT_NAME}
  SYSTEM PRIVATE
  ${ASIO_INCLUDE_DIRS}
  ${CURLPP_INCLUDE_DIRS}
)


# ============================================================
# Link dependencies
# ============================================================

target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  pluginlib::pluginlib
  hardware_interface::hardware_interface

  PRIVATE
  ${CURLPP_LIBRARIES}
  ${CURLPP_LDFLAGS_OTHER}
)


# CURLPP library search paths are private
target_link_directories(
  ${PROJECT_NAME}
  PRIVATE
  ${CURLPP_LIBRARY_DIRS}
)


# ============================================================
# TinyXML2 linking
# ============================================================

if(TARGET tinyxml2::tinyxml2)

  target_link_libraries(
    ${PROJECT_NAME}
    PUBLIC
    tinyxml2::tinyxml2
  )

elseif(TARGET TinyXML2::TinyXML2)

  target_link_libraries(
    ${PROJECT_NAME}
    PUBLIC
    TinyXML2::TinyXML2
  )

else()

  message(FATAL_ERROR
    "Could not find an imported TinyXML2 CMake target"
  )

endif()


# ============================================================
# Hardware interface plugin
# ============================================================

pluginlib_export_plugin_description_file(
  hardware_interface
  hardware_interface_plugin.xml
)


# ============================================================
# Installation
# ============================================================

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)


# ============================================================
# Export dependencies
# ============================================================

ament_export_targets(
  export_${PROJECT_NAME}
  HAS_LIBRARY_TARGET
)

ament_export_include_directories(include)

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  TinyXML2
)

ament_package()

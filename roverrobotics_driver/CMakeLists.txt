cmake_minimum_required(VERSION 3.8)
project(roverrobotics_driver)

# Default to C++17
add_compile_options(-std=c++17)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-g)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
#find_package(rover_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
#find_package(diagnostic_updater REQUIRED)

#include_directories(include/)
#file(GLOB_RECURSE AllHeaders ${PROJECT_SOURCE_DIR}/*.hpp)

#add_library(librover SHARED IMPORTED)
#set_target_properties(librover PROPERTIES
#  IMPORTED_LOCATION "/usr/lib/liblibrover.so"
#  INTERFACE_INCLUDE_DIRECTORIES "/usr/include/librover")




add_executable(roverrobotics_driver
  src/roverrobotics_ros2_driver.cpp
  library/librover/src/protocol_pro.cpp
  library/librover/src/comm_serial.cpp
  library/librover/src/utils.cpp
  library/librover/src/comm_can.cpp
  library/librover/src/control.cpp
  library/librover/src/vesc.cpp
  library/librover/src/utilities.cpp
  library/librover/src/protocol_zero_2.cpp
  library/librover/src/protocol_mini_2wd_serial.cpp
  library/librover/src/differential_robot.cpp)

#target_link_libraries(roverrobotics_driver librover)



target_include_directories(roverrobotics_driver
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/library/librover/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(roverrobotics_driver
  rclcpp
  std_msgs
  geometry_msgs
  #rover_msgs
  nav_msgs
  tf2_geometry_msgs
  sensor_msgs
  diagnostic_msgs
  std_srvs
  #diagnostic_updater
  )

install(DIRECTORY
  launch
  config
  maps
  DESTINATION share/${PROJECT_NAME})

install(TARGETS
  roverrobotics_driver
  DESTINATION lib/${PROJECT_NAME})

# one-screen /diagnostics summary: ros2 run roverrobotics_driver rover_pro_doctor
install(PROGRAMS
  scripts/rover_pro_doctor
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_librover
    test/test_kinematics.cpp
    test/test_pid.cpp
    test/test_motion_control.cpp
    test/test_vesc.cpp
    library/librover/src/control.cpp
    library/librover/src/vesc.cpp
    TIMEOUT 120)
  target_include_directories(test_librover PRIVATE library/librover/include)
  target_compile_definitions(test_librover PRIVATE CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")

  ament_add_pytest_test(test_configs test/test_configs.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})

  # Rover Pro reply parser, plus the protocol against a fake board on a pty
  ament_add_gtest(test_protocol_pro
    test/test_protocol_pro.cpp
    library/librover/src/protocol_pro.cpp
    library/librover/src/comm_serial.cpp
    library/librover/src/utils.cpp
    TIMEOUT 900)  # ~400 s on a CI runner: the fake-board pty tests run in real time
  target_include_directories(test_protocol_pro PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/library/librover/include)
  # Rover Pro /diagnostics: one fault-injection test per catalogue row
  ament_add_gtest(test_pro_diagnostics
    test/test_pro_diagnostics.cpp
    library/librover/src/protocol_pro.cpp
    library/librover/src/comm_serial.cpp
    library/librover/src/utils.cpp
    TIMEOUT 120)
  target_include_directories(test_pro_diagnostics PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/library/librover/include)
  set_source_files_properties(test/test_pro_diagnostics.cpp PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
  # rover_pro_doctor formatting, offline
  ament_add_pytest_test(test_rover_pro_doctor test/test_rover_pro_doctor.py TIMEOUT 60
    ENV PYTHONDONTWRITEBYTECODE=1)
endif()

ament_package()

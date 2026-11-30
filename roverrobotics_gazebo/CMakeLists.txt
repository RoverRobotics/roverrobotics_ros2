cmake_minimum_required(VERSION 3.8)
project(roverrobotics_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)

# gz-sim system: moving tread lugs on the simulated Rover Pro tracks (visual only).
# Installed to lib/, which is on LD_LIBRARY_PATH and so on the launch files' GZ_SIM_SYSTEM_PLUGIN_PATH.
add_library(rover_track_visuals SHARED src/track_visuals.cpp)
target_compile_features(rover_track_visuals PRIVATE cxx_std_17)
target_link_libraries(rover_track_visuals gz-sim::gz-sim gz-plugin::register gz-transport::core)
install(TARGETS rover_track_visuals LIBRARY DESTINATION lib)

install(
  DIRECTORY launch worlds models
  DESTINATION share/${PROJECT_NAME}
  PATTERN "generator" EXCLUDE
)

install(
  PROGRAMS scripts/pro_sim_cmd_vel.py scripts/city_traffic.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

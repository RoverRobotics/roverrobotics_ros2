cmake_minimum_required(VERSION 3.5)
project(roverrobotics_input_manager)

find_package(ament_cmake REQUIRED)


install(DIRECTORY
  scripts/modules
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/joys_manager.py
  DESTINATION lib/${PROJECT_NAME})


if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_teleop test/test_teleop.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120)
  ament_add_pytest_test(test_pad_motion test/test_pad_motion.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60)
  ament_add_pytest_test(test_pad_indicator test/test_pad_indicator.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60)
  ament_add_pytest_test(test_ps5_features test/test_ps5_features.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60)
endif()

ament_package()

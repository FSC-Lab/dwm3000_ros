cmake_minimum_required(VERSION 3.22.0)
project(dwm3000_ros LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(colosys_msgs REQUIRED)
find_package(dwm3000_msgs REQUIRED)
find_package(Threads REQUIRED)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The driver without ROS.
add_library(
  ${PROJECT_NAME}_driver STATIC src/wire.cpp src/serial_port.cpp src/device.cpp
                                src/fake_device.cpp)
target_include_directories(
  ${PROJECT_NAME}_driver
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(${PROJECT_NAME}_driver PUBLIC Threads::Threads)

add_library(${PROJECT_NAME}_node_lib STATIC src/dwm3000_node.cpp)
target_link_libraries(${PROJECT_NAME}_node_lib PUBLIC ${PROJECT_NAME}_driver)
ament_target_dependencies(${PROJECT_NAME}_node_lib PUBLIC rclcpp
                          diagnostic_updater colosys_msgs dwm3000_msgs)

add_executable(dwm3000_node src/main.cpp)
target_link_libraries(dwm3000_node ${PROJECT_NAME}_node_lib)

add_executable(fake_dwm3000 src/fake_dwm3000.cpp)
target_link_libraries(fake_dwm3000 ${PROJECT_NAME}_driver)

install(TARGETS dwm3000_node fake_dwm3000 DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/bag_to_csv.py scripts/flight_analysis.py
                 scripts/record_shadow.sh
        DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # The golden frames are in the repository root, one level above the real
  # location of this package (a workspace can hold the package as a link).
  get_filename_component(PACKAGE_REAL_DIR ${CMAKE_CURRENT_SOURCE_DIR} REALPATH)
  get_filename_component(GOLDEN_FRAMES
                         ${PACKAGE_REAL_DIR}/../protocol/golden_frames.txt
                         ABSOLUTE)
  ament_add_gtest(test_wire test/test_wire.cpp)
  target_link_libraries(test_wire ${PROJECT_NAME}_driver)
  target_compile_definitions(test_wire
                             PRIVATE GOLDEN_FRAMES="${GOLDEN_FRAMES}")

  ament_add_gtest(test_clock_offset_estimator
                  test/test_clock_offset_estimator.cpp)
  target_link_libraries(test_clock_offset_estimator ${PROJECT_NAME}_driver)

  ament_add_gtest(test_link_monitor test/test_link_monitor.cpp)
  target_link_libraries(test_link_monitor ${PROJECT_NAME}_driver)

  ament_add_gtest(test_device test/test_device.cpp)
  target_link_libraries(test_device ${PROJECT_NAME}_driver)

  ament_add_gtest(test_node test/test_node.cpp)
  target_link_libraries(test_node ${PROJECT_NAME}_node_lib)
endif()

ament_package()

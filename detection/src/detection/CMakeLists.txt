cmake_minimum_required(VERSION 3.16)
project(detection LANGUAGES CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(ayg_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
# The app's library (../../libs/detection): colcon builds it first, as a plain
# CMake package. ament_target_dependencies only understands ament packages.
find_package(detection_core REQUIRED)

# The thin node: messages and parameters only, the work in the library.
add_executable(detection_node src/detection_node.cpp)
target_compile_features(detection_node PRIVATE cxx_std_20)
target_compile_options(detection_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(
    detection_node
    rclcpp
    std_msgs
    sensor_msgs
    nav_msgs
    tf2
    tf2_ros
    tf2_msgs
    ayg_msgs)
target_link_libraries(detection_node detection_core::jpeg
                      detection_core::tracking nlohmann_json::nlohmann_json)
# The network where it was built (CUDA, TensorRT); without it the node runs the
# tracker and reports NO_ENGINE (a machine without a GPU, CI).
if(TARGET detection_core::network)
    target_link_libraries(detection_node detection_core::network)
    target_compile_definitions(detection_node PRIVATE DETECTION_NETWORK)
else()
    message(STATUS "detection: built without the network (NO_ENGINE)")
endif()

install(TARGETS detection_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_detection_node test/test_detection_node.py
                          TIMEOUT 90)
endif()

ament_package()

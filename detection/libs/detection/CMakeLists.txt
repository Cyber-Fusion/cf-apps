cmake_minimum_required(VERSION 3.16)
# NOTE the package name: `detection_core`, not `detection`: colcon builds
# this library and the ROS package `detection` (its consumer, in ../../src)
# in one workspace, and two colcon packages cannot share a name.
project(
  detection_core
  VERSION 0.1.0
  LANGUAGES CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# CTest defaults BUILD_TESTING to ON: colcon and CI expect tests to build
# without passing the flag explicitly.
include(CTest)

# ============================ Tracking (CPU) =================================

# Who the robot sees from its LiDAR and its cameras' boxes: no GPU, no CUDA, so
# it builds and tests anywhere. Explicitly STATIC: the ROS node links it into
# its executable. The SLAM status is JSON (nlohmann, header-only).
find_package(nlohmann_json 3 REQUIRED)
add_library(
  detection_tracking STATIC
  src/assignment.cpp
  src/boxes.cpp
  src/evidence.cpp
  src/inputs.cpp
  src/persons.cpp
  src/pipeline.cpp
  src/pose_source.cpp
  src/segment.cpp
  src/tracker.cpp)
add_library(detection_core::tracking ALIAS detection_tracking)
# Imported as detection_core::tracking too, as inside this build.
set_target_properties(
  detection_tracking PROPERTIES POSITION_INDEPENDENT_CODE ON EXPORT_NAME
                                                                 tracking)
target_include_directories(
  detection_tracking
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)
target_compile_features(detection_tracking PUBLIC cxx_std_20)
target_link_libraries(detection_tracking
                      PRIVATE nlohmann_json::nlohmann_json)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  target_compile_options(detection_tracking PRIVATE -Wall -Wextra
                                                        -Wpedantic)
endif()

# ============================ Network (CUDA) =================================

# The person detector on the GPU (TensorRT): needs CUDA and TensorRT's headers
# (the app's install.sh installs them on a Jetson). A machine without them (a
# laptop, CI) builds and tests the tracking target alone.
option(DETECTION_NETWORK "Build the TensorRT detector" ON)
find_package(CUDAToolkit QUIET)
# The ONNX parser's header: its package depends on gigabytes of static
# libraries nothing here links, so the app's install.sh takes the header out
# of the package into the app's data/ folder, at the runtime's version, and
# that copy is looked for first (a board's own may be another version's).
set(DETECTION_TENSORRT_INCLUDE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../data/tensorrt/include"
    CACHE PATH "Where install.sh puts NvOnnxParser.h")
find_path(NVINFER_INCLUDE NvInfer.h PATH_SUFFIXES aarch64-linux-gnu
                                                  x86_64-linux-gnu)
# Looked for at every configure: a path cached by a build made before install.sh
# ran would be the board's own header.
unset(NVONNXPARSER_INCLUDE CACHE)
find_path(
  NVONNXPARSER_INCLUDE NvOnnxParser.h
  HINTS ${DETECTION_TENSORRT_INCLUDE}
  PATH_SUFFIXES aarch64-linux-gnu x86_64-linux-gnu)
# The runtime's own files serve: the unversioned names belong to the same -dev
# packages.
find_library(NVINFER_LIB NAMES nvinfer libnvinfer.so.10)
find_library(NVONNXPARSER_LIB NAMES nvonnxparser libnvonnxparser.so.10)
set(DETECTION_TARGETS detection_tracking)
set(DETECTION_HAS_NETWORK OFF)
if(DETECTION_NETWORK
   AND CUDAToolkit_FOUND
   AND NVINFER_INCLUDE
   AND NVONNXPARSER_INCLUDE
   AND NVINFER_LIB
   AND NVONNXPARSER_LIB)
  # nvcc is seldom on PATH on a Jetson: CMake is told the one the toolkit was
  # found by.
  if(NOT CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX})
    find_program(
      DETECTION_NVCC nvcc
      HINTS ${CUDAToolkit_BIN_DIR}
      NO_DEFAULT_PATH)
    if(DETECTION_NVCC)
      set(CMAKE_CUDA_COMPILER ${DETECTION_NVCC})
    endif()
  endif()
  enable_language(CUDA)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 87) # the robot's Orin
  endif()
  add_library(
    detection_network STATIC
    src/network/detector.cpp src/network/engine.cpp src/network/preprocess.cu)
  add_library(detection_core::network ALIAS detection_network)
  set_target_properties(
    detection_network PROPERTIES POSITION_INDEPENDENT_CODE ON EXPORT_NAME
                                                                  network)
  # SYSTEM: TensorRT's headers deprecate parts of themselves, which is not this
  # build's to warn about.
  target_include_directories(
    detection_network SYSTEM PRIVATE ${NVONNXPARSER_INCLUDE} ${NVINFER_INCLUDE})
  target_link_libraries(
    detection_network PUBLIC detection_tracking ${NVINFER_LIB}
                                 ${NVONNXPARSER_LIB} CUDA::cudart)
  target_compile_options(
    detection_network PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra
                                  -Wpedantic>)
  # The engine's provisioning and check (the app's `make engine`).
  add_executable(detection_engine src/network/engine_main.cpp)
  target_link_libraries(detection_engine detection_network)
  list(APPEND DETECTION_TARGETS detection_network detection_engine)
  set(DETECTION_HAS_NETWORK ON)
  message(STATUS "detection_core: the network target is built")
else()
  message(
    STATUS "detection_core: no CUDA or TensorRT headers; tracking only")
endif()

# ============================== JPEG (CPU) ===================================

# A camera frame to RGB, scaled in the IDCT (libjpeg; libjpeg-turbo on Ubuntu):
# the network's input from the frames the robot publishes as JPEG. Its own
# target, so the tracking target needs no libjpeg.
find_package(JPEG REQUIRED)
add_library(detection_jpeg STATIC src/jpeg_decode.cpp)
add_library(detection_core::jpeg ALIAS detection_jpeg)
set_target_properties(
  detection_jpeg PROPERTIES POSITION_INDEPENDENT_CODE ON EXPORT_NAME jpeg)
target_include_directories(
  detection_jpeg
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)
target_compile_features(detection_jpeg PUBLIC cxx_std_17)
target_link_libraries(detection_jpeg PRIVATE JPEG::JPEG)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  target_compile_options(detection_jpeg PRIVATE -Wall -Wextra -Wpedantic)
endif()
list(APPEND DETECTION_TARGETS detection_jpeg)

# ============================ Install Targets ================================

install(
  TARGETS ${DETECTION_TARGETS}
  EXPORT export_detection_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

# ================================= Testing ===================================

if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  # The tests are listed when ctest runs, never at build time: a busy machine (a
  # parallel build, a copy) once timed out listing the network test, whose
  # binary loads CUDA and TensorRT before main (GoogleTestAddTests' 5 s), and
  # failed the build. CMake 3.18 has PRE_TEST; before it, at build time.
  set(DETECTION_DISCOVERY)
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18)
    set(DETECTION_DISCOVERY DISCOVERY_MODE PRE_TEST)
  endif()

  # Every tracking stage on synthetic clouds, tracks and frames built in the
  # tests: no ROS, no GPU.
  add_executable(
    test_detection_tracking
    test/test_geometry.cpp
    test/test_segment.cpp
    test/test_tracker.cpp
    test/test_evidence.cpp
    test/test_persons.cpp
    test/test_pipeline.cpp
    test/test_boxes.cpp
    test/test_inputs.cpp)
  target_link_libraries(test_detection_tracking detection_tracking
                        GTest::gtest_main)
  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(test_detection_tracking PRIVATE -Wall -Wextra)
  endif()
  gtest_discover_tests(test_detection_tracking ${DETECTION_DISCOVERY})
  # Scaled RGB decode of libjpeg-encoded synthetic frames: no hardware.
  add_executable(test_detection_jpeg test/test_jpeg_decode.cpp)
  target_link_libraries(test_detection_jpeg detection_jpeg JPEG::JPEG
                        GTest::gtest_main)
  gtest_discover_tests(test_detection_jpeg ${DETECTION_DISCOVERY})
  if(TARGET detection_network)
    # Needs a GPU and an engine (DETECTION_ENGINE); skips without them.
    add_executable(test_detection_network test/test_detector.cpp)
    target_link_libraries(test_detection_network detection_network
                          GTest::gtest_main)
    # Its listing loads CUDA and TensorRT: seconds on a loaded Jetson.
    gtest_discover_tests(test_detection_network ${DETECTION_DISCOVERY}
                         DISCOVERY_TIMEOUT 60)
  endif()
endif()

# ============================ Package Export =================================

include(CMakePackageConfigHelpers)
install(
  EXPORT export_detection_core
  FILE detection_coreTargets.cmake
  NAMESPACE detection_core::
  DESTINATION lib/cmake/detection_core)
configure_package_config_file(
  cmake/detection_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/detection_coreConfig.cmake
  INSTALL_DESTINATION lib/cmake/detection_core)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/detection_coreConfigVersion.cmake
  COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/detection_coreConfig.cmake
              ${CMAKE_CURRENT_BINARY_DIR}/detection_coreConfigVersion.cmake
        DESTINATION lib/cmake/detection_core)

cmake_minimum_required(VERSION 3.16)
project(tilt_watch)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# ================================= The rule ===================================
#
# A Rust library that knows nothing of ROS. It lives beside the app's package,
# in libs/tilt, where a second package or a tool on your laptop can use it too.
# This package is where it is built for the graph: cargo makes one static
# library, cbindgen writes its C header, and the node links both.
#
# For a library of your own, copy from the line above to the line `The node`.

# The Rust toolchain is the login user's own (~/.cargo/bin); `source
# /etc/ayg/user/ros.bash` puts it on PATH.
find_program(CARGO cargo REQUIRED HINTS "$ENV{HOME}/.cargo/bin")
find_program(CBINDGEN cbindgen REQUIRED HINTS "$ENV{HOME}/.cargo/bin")
find_package(Threads REQUIRED)

set(TILT_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/tilt"
    CACHE PATH "The tilt library")
if(NOT EXISTS "${TILT_DIR}/Cargo.toml")
  message(
    FATAL_ERROR
      "libs/tilt not found at ${TILT_DIR}: it belongs beside src/ in the app's folder, "
      "or set -DTILT_DIR=<path>")
endif()
get_filename_component(TILT_DIR "${TILT_DIR}" REALPATH)

# Everything cargo writes goes under this package's build directory, never into
# libs/.
set(CARGO_DIR ${CMAKE_CURRENT_BINARY_DIR}/cargo)
set(HEADER_DIR ${CMAKE_CURRENT_BINARY_DIR}/include)
set(TILT_LIB ${CARGO_DIR}/release/libtilt.a)
set(TILT_HEADER ${HEADER_DIR}/tilt.h)
file(MAKE_DIRECTORY ${HEADER_DIR})
# MAKEFLAGS unset: cargo would warn about a make jobserver it was never handed.
set(CARGO_ENV ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS
              CARGO_TARGET_DIR=${CARGO_DIR})

# Run at every build, and cargo decides what is fresh: it tracks the library's
# own sources and those of a crate beside it that it depends on, which a list of
# files written here would not. (A build.rs that reads another file names it
# with `cargo:rerun-if-changed`.) With nothing changed it is done in a fraction
# of a second and leaves the library and the header as they were, so the node is
# not built again.
#
# --locked: the build uses the versions Cargo.lock names and never changes that
# file. After you add a dependency to the library, run cargo once in libs/tilt,
# then build the workspace.
add_custom_target(
  tilt_rust ALL
  COMMAND ${CARGO_ENV} ${CARGO} build --quiet --release --locked --manifest-path
          ${TILT_DIR}/Cargo.toml
  COMMAND ${CARGO_ENV} ${CBINDGEN} --quiet --config ${TILT_DIR}/cbindgen.toml
          --output ${TILT_HEADER} ${TILT_DIR}
  BYPRODUCTS ${TILT_LIB} ${TILT_HEADER}
  COMMENT "cargo build + cbindgen: libs/tilt"
  VERBATIM)
add_library(tilt STATIC IMPORTED)
# What a Rust static library needs from the system.
set_target_properties(
  tilt
  PROPERTIES IMPORTED_LOCATION ${TILT_LIB}
             INTERFACE_INCLUDE_DIRECTORIES ${HEADER_DIR}
             INTERFACE_LINK_LIBRARIES
             "Threads::Threads;${CMAKE_DL_LIBS};gcc_s;util;rt;m")
add_dependencies(tilt tilt_rust)

# ================================= The node ===================================
#
# It only moves messages.
add_executable(tilt_watch src/tilt_watch.cpp)
target_link_libraries(tilt_watch tilt)
ament_target_dependencies(tilt_watch rclcpp sensor_msgs std_msgs)
install(TARGETS tilt_watch DESTINATION lib/${PROJECT_NAME})

# `colcon test` runs the library's own tests too.
if(BUILD_TESTING)
  add_test(NAME cargo_test COMMAND ${CARGO_ENV} ${CARGO} test --locked
                                   --manifest-path ${TILT_DIR}/Cargo.toml)
endif()
ament_package()

cmake_minimum_required(VERSION 3.10)
project(robot_control_ffi LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Builds the Rust `robot-control-ffi` crate into a C-linkable static library
# and installs it — together with the C header and the header-only C++ wrapper
# — into standard system locations:
#
#   librobot_control_ffi.a      -> ${CMAKE_INSTALL_PREFIX}/lib      (/usr/local/lib)
#   robot_control.h, Robot.hpp  -> ${CMAKE_INSTALL_PREFIX}/include  (/usr/local/include)
#
# Typical use when preparing the classroom image (run once, on the robot):
#
#   cmake -B build
#   cmake --build build
#   sudo cmake --install build
#
# Enable real PCA9685 I2C hardware support with:
#
#   cmake -B build -DROBOT_CONTROL_PCA9685=ON
#
# Without that option the library is built with a *simulation* motor driver, so
# it compiles and runs on a development machine that has no hardware attached.
# ---------------------------------------------------------------------------

option(ROBOT_CONTROL_PCA9685 "Build with real PCA9685 I2C hardware support" OFF)

find_program(CARGO_EXECUTABLE cargo REQUIRED)

set(RUST_TARGET_DIR "${CMAKE_CURRENT_SOURCE_DIR}/target/release")
set(STATIC_LIB "${RUST_TARGET_DIR}/librobot_control_ffi.a")

set(CARGO_ARGS build --release)
if(ROBOT_CONTROL_PCA9685)
    list(APPEND CARGO_ARGS --features pca9685)
endif()

# Rebuild the static library whenever the Rust sources or build inputs change.
file(GLOB_RECURSE RUST_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.rs")

add_custom_command(
    OUTPUT "${STATIC_LIB}"
    COMMAND ${CARGO_EXECUTABLE} ${CARGO_ARGS}
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    DEPENDS ${RUST_SOURCES}
            "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml"
            "${CMAKE_CURRENT_SOURCE_DIR}/build.rs"
            "${CMAKE_CURRENT_SOURCE_DIR}/cbindgen.toml"
    COMMENT "Building robot-control-ffi static library with cargo"
    VERBATIM)

add_custom_target(robot_control_ffi_build ALL DEPENDS "${STATIC_LIB}")

# Install the static library and both headers into standard system locations.
include(GNUInstallDirs)

install(FILES "${STATIC_LIB}"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}")

install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/include/robot_control.h"
              "${CMAKE_CURRENT_SOURCE_DIR}/include/Robot.hpp"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")

cmake_minimum_required(VERSION 3.16)
project(go2_frame_source LANGUAGES CXX)

# Kept separate from ROS 2: its LD_LIBRARY_PATH shadows the SDK's CycloneDDS ABI.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(UNITREE_SDK_ROOT "$ENV{HOME}/unitree_sdk2-main" CACHE PATH
    "Path to the Unitree SDK 2 source/install tree")
if(NOT EXISTS "${UNITREE_SDK_ROOT}/include/unitree/robot/go2/video/video_client.hpp")
    message(FATAL_ERROR
        "Unitree SDK 2 not found. Set -DUNITREE_SDK_ROOT=/path/to/unitree_sdk2.")
endif()

set(UNITREE_SDK_ARCH "${CMAKE_SYSTEM_PROCESSOR}" CACHE STRING "Unitree SDK library architecture")
find_library(UNITREE_SDK_LIBRARY unitree_sdk2
    PATHS "${UNITREE_SDK_ROOT}/lib/${UNITREE_SDK_ARCH}"
    NO_DEFAULT_PATH REQUIRED)
find_library(DDSC_LIBRARY ddsc
    PATHS "${UNITREE_SDK_ROOT}/thirdparty/lib/${UNITREE_SDK_ARCH}"
    NO_DEFAULT_PATH REQUIRED)
find_library(DDSCXX_LIBRARY ddscxx
    PATHS "${UNITREE_SDK_ROOT}/thirdparty/lib/${UNITREE_SDK_ARCH}"
    NO_DEFAULT_PATH REQUIRED)

add_executable(go2_frame_source go2_frame_source.cpp)
target_include_directories(go2_frame_source PRIVATE
    "${UNITREE_SDK_ROOT}/include"
    "${UNITREE_SDK_ROOT}/thirdparty/include"
    "${UNITREE_SDK_ROOT}/thirdparty/include/ddscxx")
# The launcher isolates LD_LIBRARY_PATH from the parent ROS CycloneDDS installation.
set_target_properties(go2_frame_source PROPERTIES
    INSTALL_RPATH "${UNITREE_SDK_ROOT}/thirdparty/lib/${UNITREE_SDK_ARCH}")
target_link_libraries(go2_frame_source PRIVATE
    "${UNITREE_SDK_LIBRARY}" "${DDSC_LIBRARY}" "${DDSCXX_LIBRARY}")

include(GNUInstallDirs)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    install(TARGETS go2_frame_source RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()

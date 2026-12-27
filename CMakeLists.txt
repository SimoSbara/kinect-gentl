# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20)
project(kinect_gentl VERSION 0.1.0 LANGUAGES CXX)

option(KINECT_BUILD_TESTS "Build the unit tests" ON)

set(is_arm64 OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
  set(is_arm64 ON)
endif()
option(KINECT_NEON "Compute depth and infrared here instead of in libfreenect2" ${is_arm64})

get_property(multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT multi_config AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(MSVC)
  add_compile_options(/W4 /WX /utf-8 /permissive- /MP)
else()
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(Threads REQUIRED)
find_package(freenect2 CONFIG REQUIRED)

# The protocol, the server and the register map come from the producer. Only
# the sources: its own CMakeLists.txt needs the EMVA header, useless here.
# To use a local checkout: -DFETCHCONTENT_SOURCE_DIR_RGBD_PRODUCER=path
set(RGBD_PRODUCER_REPOSITORY "https://github.com/SimoSbara/network-gentl-producer.git"
  CACHE STRING "Git repository of the GenTL producer")
include(FetchContent)
FetchContent_Declare(rgbd_producer
  GIT_REPOSITORY "${RGBD_PRODUCER_REPOSITORY}"
  GIT_TAG da6c198
  SOURCE_SUBDIR sources-only)  # does not exist: nothing is added to the build
FetchContent_MakeAvailable(rgbd_producer)

add_library(rgbd_server STATIC
  "${rgbd_producer_SOURCE_DIR}/src/common/RegisterMap.cpp"
  "${rgbd_producer_SOURCE_DIR}/src/net/DeviceServer.cpp"
  "${rgbd_producer_SOURCE_DIR}/src/net/Protocol.cpp"
  "${rgbd_producer_SOURCE_DIR}/src/net/Socket.cpp")
target_include_directories(rgbd_server PUBLIC "${rgbd_producer_SOURCE_DIR}/src")
target_link_libraries(rgbd_server PUBLIC Threads::Threads)
if(WIN32)
  target_compile_definitions(rgbd_server PUBLIC WIN32_LEAN_AND_MEAN NOMINMAX)
  target_link_libraries(rgbd_server PUBLIC ws2_32)
endif()

set(kinect_xml "${CMAKE_CURRENT_BINARY_DIR}/generated/KinectXml.cpp")
add_custom_command(
  OUTPUT "${kinect_xml}"
  COMMAND "${CMAKE_COMMAND}" "-DINPUT=${CMAKE_CURRENT_SOURCE_DIR}/xml/kinect.xml"
          "-DOUTPUT=${kinect_xml}" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/EmbedXml.cmake"
  DEPENDS xml/kinect.xml cmake/EmbedXml.cmake
  VERBATIM)

add_executable(kinect_server
  "${kinect_xml}"
  src/Conversion.cpp
  src/FrameClock.cpp
  src/KinectBackend.cpp
  src/KinectDevice.cpp
  src/LedMatrix.cpp
  src/UsbAddress.cpp
  src/main.cpp)
target_compile_definitions(kinect_server PRIVATE KINECT_SERVER_VERSION="${PROJECT_VERSION}")
target_include_directories(kinect_server PRIVATE src)
target_include_directories(kinect_server SYSTEM PRIVATE ${freenect2_INCLUDE_DIRS})
target_link_libraries(kinect_server PRIVATE rgbd_server ${freenect2_LIBRARIES})

if(KINECT_NEON)
  add_library(kinect_processing STATIC src/DepthNeon.cpp)
  if(NOT MSVC)
    # The order of the instructions matters on processors that cannot change it.
    target_compile_options(kinect_processing PRIVATE -mtune=cortex-a53)
  endif()
  target_link_libraries(kinect_processing PUBLIC Threads::Threads)
  target_compile_definitions(kinect_server PRIVATE KINECT_NEON)
  target_link_libraries(kinect_server PRIVATE kinect_processing)

  add_executable(bench_processing tools/bench_processing.cpp)
  target_link_libraries(bench_processing PRIVATE kinect_processing)

  add_executable(usb_check tools/usb_check.cpp src/Conversion.cpp)
  target_include_directories(usb_check SYSTEM PRIVATE ${freenect2_INCLUDE_DIRS})
  target_link_libraries(usb_check PRIVATE kinect_processing ${freenect2_LIBRARIES})
endif()

add_executable(record_raw tools/record_raw.cpp src/Conversion.cpp)
target_include_directories(record_raw SYSTEM PRIVATE ${freenect2_INCLUDE_DIRS})
target_link_libraries(record_raw PRIVATE ${freenect2_LIBRARIES} Threads::Threads)

if(KINECT_BUILD_TESTS)
  enable_testing()
  add_executable(test_units tests/test_units.cpp src/Conversion.cpp src/FrameClock.cpp
    src/UsbAddress.cpp)
  target_include_directories(test_units PRIVATE src)
  add_test(NAME units COMMAND test_units)
endif()

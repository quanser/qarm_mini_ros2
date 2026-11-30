cmake_minimum_required(VERSION 3.8)
project(qarm_mini_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# ---------------------------------------------------------------------------
# Quanser SDK / QUARC
# The Quanser SDK on Linux puts headers in /usr/include/quanser and the
# libraries in the default system library paths.
# Override QUANSER_INCLUDE_DIR / QUANSER_LIBRARY_DIR for other installs.
# ---------------------------------------------------------------------------
set(QUANSER_INCLUDE_DIR "" CACHE PATH "Directory containing quanser_persistent_stream.h or quanser/quanser_persistent_stream.h")
set(QUANSER_LIBRARY_DIR "" CACHE PATH "Directory containing the quanser_communications library")

find_path(QUANSER_PSTREAM_INCLUDE
  NAMES quanser/quanser_persistent_stream.h quanser_persistent_stream.h
  HINTS ${QUANSER_INCLUDE_DIR} $ENV{QSDK_DIR}/include $ENV{QUARC_DIR}/include
  PATHS /usr/include /usr/local/include)
find_library(QUANSER_COMMUNICATIONS_LIB
  NAMES quanser_communications
  HINTS ${QUANSER_LIBRARY_DIR} $ENV{QSDK_DIR}/lib $ENV{QUARC_DIR}/lib/win64
  PATHS /usr/lib /usr/local/lib)

if(NOT QUANSER_PSTREAM_INCLUDE OR NOT QUANSER_COMMUNICATIONS_LIB)
  message(FATAL_ERROR
    "Quanser SDK not found (quanser_persistent_stream.h / quanser_communications). "
    "Install the Quanser SDK or QUARC runtime, or set QUANSER_INCLUDE_DIR and QUANSER_LIBRARY_DIR.")
endif()
message(STATUS "Quanser include: ${QUANSER_PSTREAM_INCLUDE}")
message(STATUS "Quanser communications library: ${QUANSER_COMMUNICATIONS_LIB}")

add_executable(qarm_mini_hardware_interface
  src/hardware_node.cpp
  src/stream_interface.cpp)
target_include_directories(qarm_mini_hardware_interface PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${QUANSER_PSTREAM_INCLUDE})
target_link_libraries(qarm_mini_hardware_interface ${QUANSER_COMMUNICATIONS_LIB})
ament_target_dependencies(qarm_mini_hardware_interface
  rclcpp rclcpp_lifecycle lifecycle_msgs rcl_interfaces
  std_msgs std_srvs geometry_msgs sensor_msgs trajectory_msgs)

# ---------------------------------------------------------------------------
# Colour CSI camera node (Quanser video_capture API). Links the Quanser media
# libraries; cv_bridge and OpenCV are not needed.
# ---------------------------------------------------------------------------
find_package(image_transport REQUIRED)
find_library(QUANSER_MEDIA_LIB NAMES quanser_media
  HINTS ${QUANSER_LIBRARY_DIR} $ENV{QSDK_DIR}/lib PATHS /usr/lib /usr/local/lib)
find_library(QUANSER_RUNTIME_LIB NAMES quanser_runtime
  HINTS ${QUANSER_LIBRARY_DIR} $ENV{QSDK_DIR}/lib PATHS /usr/lib /usr/local/lib)
find_library(QUANSER_COMMON_LIB NAMES quanser_common
  HINTS ${QUANSER_LIBRARY_DIR} $ENV{QSDK_DIR}/lib PATHS /usr/lib /usr/local/lib)
if(NOT QUANSER_MEDIA_LIB OR NOT QUANSER_RUNTIME_LIB OR NOT QUANSER_COMMON_LIB)
  message(FATAL_ERROR
    "Quanser media libraries not found (quanser_media, quanser_runtime, quanser_common), "
    "needed by qarm_mini_camera. Install the Quanser SDK or set QUANSER_LIBRARY_DIR.")
endif()

add_executable(qarm_mini_camera src/camera_node.cpp)
# The Quanser headers enable platform-specific video features per platform macro;
# the QBot Platform computer (NVIDIA Jetson) uses _NVIDIA.
target_compile_definitions(qarm_mini_camera PRIVATE _NVIDIA)
target_include_directories(qarm_mini_camera PRIVATE ${QUANSER_PSTREAM_INCLUDE})
target_link_libraries(qarm_mini_camera image_transport::image_transport
  ${QUANSER_MEDIA_LIB} ${QUANSER_RUNTIME_LIB} ${QUANSER_COMMON_LIB})
ament_target_dependencies(qarm_mini_camera rclcpp rcl_interfaces sensor_msgs)

install(TARGETS qarm_mini_hardware_interface qarm_mini_camera
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY launch config rt docs
  DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Protocol pack/unpack tests: no Quanser SDK or running RT model needed.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_stream_protocol test/test_stream_protocol.cpp)
  target_include_directories(test_stream_protocol PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

ament_package()

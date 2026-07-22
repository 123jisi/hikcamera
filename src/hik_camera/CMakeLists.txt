cmake_minimum_required(VERSION 3.0.2)
project(hik_camera)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  roscpp
  rospy
  sensor_msgs
  std_msgs
)

add_message_files(FILES
  ChunkDataContent.msg
  FrameInfo.msg
)

add_service_files(FILES
  ExecuteCommand.srv
  GetBoolValue.srv
  GetEnumValue.srv
  GetFloatValue.srv
  GetIntegerValue.srv
  GetStringValue.srv
  SetBoolValue.srv
  SetEnumValue.srv
  SetFloatValue.srv
  SetIntegerValue.srv
  SetStringValue.srv
)

generate_messages(DEPENDENCIES sensor_msgs std_msgs)

catkin_package(
  CATKIN_DEPENDS message_runtime roscpp rospy sensor_msgs std_msgs
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64")
  set(MVS_ARCH 64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "i.86")
  set(MVS_ARCH 32)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(MVS_ARCH aarch64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "arm")
  set(MVS_ARCH armhf)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

set(MVS_ROOT "/opt/MVS" CACHE PATH "HIKROBOT MVS SDK installation root")
find_path(MVS_INCLUDE_DIR MvCameraControl.h
  HINTS
    "${MVS_ROOT}/include"
    "$ENV{MVCAM_COMMON_RUNENV}/../include"
)
find_library(MVS_LIBRARY MvCameraControl
  HINTS
    "${MVS_ROOT}/lib/${MVS_ARCH}"
    "$ENV{MVCAM_COMMON_RUNENV}/${MVS_ARCH}"
)

if(NOT MVS_INCLUDE_DIR OR NOT MVS_LIBRARY)
  message(FATAL_ERROR
    "HIKROBOT MVS SDK not found. Install MVS under /opt/MVS, or configure "
    "with -DMVS_ROOT=/path/to/MVS. Missing header: ${MVS_INCLUDE_DIR}; "
    "missing library: ${MVS_LIBRARY}")
endif()

include_directories(
  common
  ${catkin_INCLUDE_DIRS}
  ${MVS_INCLUDE_DIR}
)

add_executable(hik_camera_node
  src/hik_camera_node.cpp
  src/hik_camera.cpp
  src/camera_parameter_service_manager.cpp
)
add_dependencies(hik_camera_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(hik_camera_node
  ${MVS_LIBRARY}
  ${catkin_LIBRARIES}
)

install(TARGETS hik_camera_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
catkin_install_python(PROGRAMS scripts/industry_camera_preview
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

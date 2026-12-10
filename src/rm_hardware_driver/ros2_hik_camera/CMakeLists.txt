cmake_minimum_required(VERSION 3.10)
project(ros2_hik_camera)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(OpenCV REQUIRED)

# Locate the SDK library at configure time so missing files fail before compilation.
set(bundled_hik_sdk_dir "${CMAKE_CURRENT_SOURCE_DIR}/hiksdk")
set(HIK_SDK_DIR "${bundled_hik_sdk_dir}" CACHE PATH "Path to HIKVision SDK")
if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^x86_64$")
  message(FATAL_ERROR "Unsupported system architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

find_library(HIK_SDK_LIBRARY NAMES MvCameraControl
  PATHS "${HIK_SDK_DIR}/lib/64"
  NO_DEFAULT_PATH
)
if(NOT HIK_SDK_LIBRARY OR IS_DIRECTORY "${HIK_SDK_LIBRARY}" OR
   NOT EXISTS "${HIK_SDK_LIBRARY}")
  message(FATAL_ERROR
    "libMvCameraControl.so was not found. Set HIK_SDK_DIR to the MVS SDK root "
    "(with lib/64), or set HIK_SDK_LIBRARY to the full path to libMvCameraControl.so.")
endif()

###########
## Build ##
###########

# Build library
add_library(${PROJECT_NAME} SHARED
  src/ros2_hik_camera_node.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Link HIKVision SDK
# Use local SDK headers from include/ros2_hik_camera/inc
target_include_directories(${PROJECT_NAME} PUBLIC 
  ${CMAKE_CURRENT_SOURCE_DIR}/include/ros2_hik_camera/inc
)

target_link_libraries(${PROJECT_NAME}
  "${HIK_SDK_LIBRARY}"
  ${OpenCV_LIBS}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_components
  sensor_msgs
  image_transport
  camera_info_manager
)

# Register component
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ros2_hik_camera::HikCameraNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

get_filename_component(hik_sdk_library_real "${HIK_SDK_LIBRARY}" REALPATH)
get_filename_component(bundled_hik_sdk_library_real
  "${bundled_hik_sdk_dir}/lib/64/libMvCameraControl.so" REALPATH)
if(hik_sdk_library_real STREQUAL bundled_hik_sdk_library_real)
  set(hik_sdk_install_dir lib/${PROJECT_NAME}/hiksdk)
  set_target_properties(${PROJECT_NAME} PROPERTIES
    INSTALL_RPATH "$ORIGIN/${PROJECT_NAME}/hiksdk"
  )
  install(DIRECTORY "${bundled_hik_sdk_dir}/lib/64/"
    DESTINATION "${hik_sdk_install_dir}"
  )
endif()

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

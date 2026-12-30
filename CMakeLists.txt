cmake_minimum_required(VERSION 3.5)
project(tanwaylidar_view)

include("${CMAKE_CURRENT_SOURCE_DIR}/version.cmake")

add_definitions(-DDEBUG_STRING="")
add_definitions(-DDEBUG_MODE="false")
add_definitions(-DVERSION_NUMBER="${TANWAY_SDK_VERSION}")
add_definitions("-DTANWAY_ROS_VERSION=\"${TANWAY_ROS_VERSION}\"")
add_definitions("-DTANWAY_ROS_VERSION_DATE=\"${TANWAY_ROS_VERSION_DATE}\"")

if(NOT CMAKE_BUILD_TYPE)
set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE -Ofast)

set(CMAKE_CXX_FLAGS "${CMAKE_C_FLAGS} -O3  -Wall -fPIC")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3  -Wall")

# Get the current CPU architecture
set(CPU_ARCH ${CMAKE_SYSTEM_PROCESSOR})

# Algo lives next to sdk/ in this repo. Set before pulling the SDK so
# tanway_lidar packs ILidarAlgo without pointing at View2.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/algo/LidarAlgo.cpp")
  if(NOT DEFINED ENV{TANWAY_ALGO_SOURCE_DIR})
    set(TANWAY_ALGO_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/algo" CACHE PATH
        "Tanway algo sources (directory containing LidarAlgo.cpp)" FORCE)
  endif()
endif()

# SDK for this wrapper: SOURCE_EMBED (default), SHARED (.so), or PREBUILT.
# See cmake/README.md.
include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/TanwayRosSdk.cmake")


if($ENV{ROS_DISTRO} STREQUAL "humble" OR TANWAY_ROS_SDK_MODE STREQUAL "SOURCE_EMBED")
add_definitions(-std=c++17)
else()
add_definitions(-std=c++14)
endif()
# CATKIN or COLCON
set(COMPILE_METHOD CATKIN)

#========================
# Dependencies Setup
#========================

# Add option for PCL_ROS control
option(DISABLE_PCL_ROS "Disable PCL ROS integration" OFF)
# message(STATUS "DISABLE_PCL_ROS initial value: ${DISABLE_PCL_ROS}")  # 调试输出

# Add option for Lidar C2503 
option(ENABLE_C2503 "Enable compilation for C2503" OFF)
message(STATUS "ENABLE_C2503: ${ENABLE_C2503}")

#ROS#
find_package(roscpp 1.12 QUIET)

if(roscpp_FOUND AND ${COMPILE_METHOD} STREQUAL "CATKIN")

  message(=============================================================)
  message("-- ROS Found. ROS Support is turned On.")
  message(=============================================================)
  add_definitions(-DUSE_FOR_ROS)


  if(NOT DISABLE_PCL_ROS)
    message(STATUS "PCL_ROS support is ENABLED (default).")

    # POINT_TYPE only selects ConvertToPointCloud2 fields, not UserPoint in the .so.
    set(POINT_TYPE CUSTOM)
    if(${POINT_TYPE} STREQUAL "CUSTOM") 
      message(=============================================================)
      message("-- Set point type to CUSTOM (default).")
      message(=============================================================)
      add_definitions(-DPOINT_TYPE_CUSTOM) 
    elseif(${POINT_TYPE} STREQUAL "XYZIRT") 
      message(=============================================================)
      message("-- Set point type to XYZIRT. (x, y, z, intensity, ring, time)")
      message(=============================================================)
      add_definitions(-DPOINT_TYPE_XYZIRT) 
    endif()
  else()
    # Handle DISABLE_PCL_ROS and USE_FOR_ROS mutual exclusion
      message(STATUS "PCL_ROS support is EXPLICITLY DISABLED")
      add_definitions(-DDISABLE_PCL_ROS)
      # Custom Point Type (XYZIORT) #
      message(=============================================================)
      message("-- Set point type to XYZIORT. (x, y, z, intensity, offset_time, ring, tag)")
      message(=============================================================)
      add_definitions(-DPOINT_TYPE_XYZIORT) 
      
  endif()
  
  set(SOURCE_FILE ${CMAKE_CURRENT_SOURCE_DIR}/package_ros1.xml)
  set(TARGET_FILE ${CMAKE_CURRENT_SOURCE_DIR}/package.xml)
  tanway_apply_package_version(${SOURCE_FILE} ${TARGET_FILE})
  
  ## Find catkin macros and libraries
  ## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
  ## is used, also find other catkin packages
  find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
  )
  # find_package(ZLIB REQUIRED)
  # Conditionally include pcl_ros
  if(NOT DISABLE_PCL_ROS)
    find_package(catkin REQUIRED COMPONENTS
    pcl_ros
    )
  endif()

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  DiagState.msg
  DIFString.msg
  UDPPackage.msg
)

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
#generate_dynamic_reconfigure_options(
#   cfg/dynamic.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
if(NOT DISABLE_PCL_ROS)
  catkin_package(
    INCLUDE_DIRS include
    CATKIN_DEPENDS roscpp std_msgs pcl_ros
  )
else()
  catkin_package(
    INCLUDE_DIRS include
    CATKIN_DEPENDS roscpp std_msgs
  )
endif()
###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${TANWAY_LIDAR_INCLUDE_DIR}
  ${catkin_INCLUDE_DIRS}
)
#get_directory_property(include_dirs INCLUDE_DIRECTORIES)
#message(STATUS "Include directories: ${include_dirs}")

## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/TensorProView.cpp
# )
## Declare a C++ library
#add_library(TanwayLidarView
#  src/LaunchConfig.cpp
#  sdk/src/NetworkReader.cpp
#  sdk/src/PcapReader.cpp
#  sdk/src/PackageCache.cpp
#  sdk/src/TWException.cpp 
#)
## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
#add_dependencies(${PROJECT_NAME}
#  ${${PROJECT_NAME}_EXPORTED_TARGETS}
#  ${catkin_EXPORTED_TARGETS}
#)

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide

add_executable(TanwayLidar_MainNode
  src/TanwayLidar_MainNode.cpp
  src/LaunchConfig.cpp
  src/LidarObserver.cpp
  src/utils/PointCloudUtils.cpp
  sdk/demo/Demo_UseSDK_Common.cpp
  sdk/demo/DemoModels.cpp
)

add_dependencies(TanwayLidar_MainNode ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(TanwayLidar_DiagStateNode
  src/TanwayLidar_DiagStateNode.cpp
)

add_dependencies(TanwayLidar_DiagStateNode ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against

target_link_libraries(TanwayLidar_MainNode ${catkin_LIBRARIES})
tanway_ros_link_sdk(TanwayLidar_MainNode)
target_include_directories(TanwayLidar_MainNode PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/sdk/demo)
tanway_ros_stage_prebuilt_sdk()

target_link_libraries(TanwayLidar_DiagStateNode
 ${catkin_LIBRARIES}
)

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# install(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables and/or libraries for installation
# install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )
install(PROGRAMS 
  scripts/tensorpro_interfaces
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY
  resource
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

#############
## Testing ##
#############


## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_tensorpro_view.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
else(roscpp_FOUND AND ${COMPILE_METHOD} STREQUAL "CATKIN")

message(=============================================================)
message("-- ROS Not Found. ROS Support is turned Off.")
message(=============================================================)

endif(roscpp_FOUND AND ${COMPILE_METHOD} STREQUAL "CATKIN")



#ROS2#
find_package(rclcpp QUIET)
if(rclcpp_FOUND AND ${COMPILE_METHOD} STREQUAL "COLCON")

  message(=============================================================)
  message("-- ROS2 Found. ROS2 Support is turned On.")
  message(=============================================================)
  add_definitions(-DUSE_FOR_ROS2)
  # Ubuntu 22.04 / Humble PCL uses std::shared_ptr. Defining PCL_USE_BOOST
  # makes point clouds use boost::shared_ptr and aborts in free().
  if(NOT "$ENV{ROS_DISTRO}" STREQUAL "humble")
    add_definitions(-DPCL_USE_BOOST)
  endif()

  set(SOURCE_FILE ${CMAKE_CURRENT_SOURCE_DIR}/package_ros2.xml)
  set(TARGET_FILE ${CMAKE_CURRENT_SOURCE_DIR}/package.xml)
  
  option(LINK_WITH_FMT "Enable linking with fmt library (required for ROS2 Humble 22.04)" OFF)
  message("-- LINK_WITH_FMT: ${LINK_WITH_FMT}")

# Custom Point Type: only ConvertToPointCloud2 layout, not the SDK UserPoint.
  set(POINT_TYPE CUSTOM)
  if(${POINT_TYPE} STREQUAL "CUSTOM") 
    message(=============================================================)
    message("-- Set point type to CUSTOM (default).")
    message(=============================================================)
    add_definitions(-DPOINT_TYPE_CUSTOM) 
  elseif(${POINT_TYPE} STREQUAL "XYZIRT") 
    message(=============================================================)
    message("-- Set point type to XYZIRT. (x, y, z, intensity, ring, time)")
    message(=============================================================)
    add_definitions(-DPOINT_TYPE_XYZIRT) 
  endif()
  tanway_apply_package_version(${SOURCE_FILE} ${TARGET_FILE})

  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  # find_package(rospy REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  #find_package(rqt_gui REQUIRED)
  #find_package(rqt_gui_py REQUIRED)
  find_package(PCL REQUIRED)
  include_directories(${PCL_INCLUDE_DIRS})
  find_package(pcl_conversions REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/DIFString.msg"
    DEPENDENCIES std_msgs
  )
  rosidl_get_typesupport_target(tanwaylidar_view_cpp_typesupport
    ${PROJECT_NAME} "rosidl_typesupport_cpp")
  if(LINK_WITH_FMT)
    find_package(fmt REQUIRED)
  endif()
  # find_package(ZLIB REQUIRED)

  ament_export_dependencies(
    rclcpp
    std_msgs
    rqt_gui
    rqt_gui_py
    sensor_msgs
  )

  ament_export_include_directories(
    include
  )

  #ament_package(
  #)

  include_directories(
    include
    ${TANWAY_LIDAR_INCLUDE_DIR}
    ${catkin_INCLUDE_DIRS}
  )

  add_executable(TanwayLidar_MainNode 
  src/TanwayLidar_MainNode.cpp 
  src/LaunchConfig.cpp 
  src/LidarObserver.cpp
  src/utils/PointCloudUtils.cpp
  sdk/demo/Demo_UseSDK_Common.cpp
  sdk/demo/DemoModels.cpp
  )


  target_link_libraries(TanwayLidar_MainNode
    ${catkin_LIBRARIES}
    ${PCL_LIBRARIES})
  tanway_ros_link_sdk(TanwayLidar_MainNode)
  target_include_directories(TanwayLidar_MainNode PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/sdk/demo)
  if(LINK_WITH_FMT)
    target_link_libraries(TanwayLidar_MainNode fmt::fmt)
  endif()

  target_link_libraries(TanwayLidar_MainNode "${tanwaylidar_view_cpp_typesupport}")

  ament_target_dependencies(
    TanwayLidar_MainNode
    rclcpp
    std_msgs
    sensor_msgs
    pcl_conversions
  )

  # install(PROGRAMS 
  #   scripts/tensorpro_interfaces
  #   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  # )

  # install(DIRECTORY
  #   resource
  #   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  # )


  install(DIRECTORY rviz
      DESTINATION share/${PROJECT_NAME}
      FILES_MATCHING PATTERN "*.rviz"
  )


  if((TANWAY_ROS_SDK_MODE STREQUAL "SOURCE_EMBED" OR TANWAY_ROS_SDK_MODE STREQUAL "SHARED")
     AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/sdk/config")
    install(DIRECTORY sdk/config
        DESTINATION share/${PROJECT_NAME}
        FILES_MATCHING PATTERN "*.json")
  elseif(TANWAY_ROS_SDK_MODE STREQUAL "PREBUILT"
         AND EXISTS "${TANWAY_LIDAR_SDK}/config")
    install(DIRECTORY "${TANWAY_LIDAR_SDK}/config"
        DESTINATION share/${PROJECT_NAME}
        FILES_MATCHING PATTERN "*.json")
    if(EXISTS "${TANWAY_LIDAR_SDK}/lib")
      install(DIRECTORY "${TANWAY_LIDAR_SDK}/lib/"
          DESTINATION lib
          FILES_MATCHING PATTERN "libtanway_lidar.so*")
    endif()
  endif()

  install(TARGETS
    TanwayLidar_MainNode
    DESTINATION lib/${PROJECT_NAME})

  ament_package()
else(rclcpp_FOUND AND ${COMPILE_METHOD} STREQUAL "COLCON")
  message(=============================================================)
  message("-- ROS2 Not Found. ROS2 Support is turned Off.")
  message(=============================================================)
endif(rclcpp_FOUND AND ${COMPILE_METHOD} STREQUAL "COLCON")


if(ENABLE_C2503)
  add_executable(TanwayLidar_MainNode_C2503
    src/TanwayLidar_MainNode_C2503.cpp
    src/LaunchConfig.cpp
    src/LidarObserver.cpp
    src/utils/PointCloudUtils.cpp
  )

  target_link_libraries(TanwayLidar_MainNode_C2503 ${catkin_LIBRARIES})
  tanway_ros_link_sdk(TanwayLidar_MainNode_C2503)
  if(LINK_WITH_FMT)
    target_link_libraries(TanwayLidar_MainNode_C2503 fmt::fmt)
  endif()

  # ROS 2 的安装逻辑
  if(rclcpp_FOUND AND ${COMPILE_METHOD} STREQUAL "COLCON")
    target_link_libraries(TanwayLidar_MainNode_C2503 "${tanwaylidar_view_cpp_typesupport}")
    ament_target_dependencies(TanwayLidar_MainNode_C2503
      rclcpp std_msgs sensor_msgs pcl_conversions
    )
    install(TARGETS TanwayLidar_MainNode_C2503
      DESTINATION lib/${PROJECT_NAME}
    )
  endif()
endif()

# Customer ROS source tree. Combined bundle also copies prebuilt sdk/lib.
set(TANWAY_ROS_PKG_VERSION "${TANWAY_ROS_VERSION}")
set(TANWAY_SDK_PKG_VERSION "${TANWAY_SDK_VERSION}")
add_custom_target(package_tanwaylidar_view
  COMMAND ${CMAKE_COMMAND}
          -DTW_ROS_SRC=${CMAKE_CURRENT_SOURCE_DIR}
          -DTW_ROS_DST=${CMAKE_BINARY_DIR}/tanwaylidar_view_v${TANWAY_ROS_PKG_VERSION}
          -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/PackageRosWrapper.cmake
  COMMENT "Staging tanwaylidar_view_v${TANWAY_ROS_PKG_VERSION} (ROS only, no sdk/)"
  VERBATIM)

add_custom_target(package_tanwaylidar_view_source
  COMMAND ${CMAKE_COMMAND}
          -DTW_ROS_SRC=${CMAKE_CURRENT_SOURCE_DIR}
          -DTW_ROS_DST=${CMAKE_BINARY_DIR}/tanwaylidar_view_source_v${TANWAY_ROS_PKG_VERSION}
          -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/PackageRosSource.cmake
  COMMENT "Staging source-delivery tree (SDK .cpp, no algo/, prebuilt libalgo)"
  VERBATIM)

set(_tw_bundle_sdk "${CMAKE_BINARY_DIR}/tanway_lidar_sdk_v${TANWAY_SDK_PKG_VERSION}")
if(TANWAY_ROS_SDK_MODE STREQUAL "PREBUILT" AND TANWAY_LIDAR_SDK)
  set(_tw_bundle_sdk "${TANWAY_LIDAR_SDK}")
endif()
add_custom_target(package_tanwaylidar_view_bundle
  COMMAND ${CMAKE_COMMAND}
          -DTW_ROS_SRC=${CMAKE_CURRENT_SOURCE_DIR}
          -DTW_ROS_DST=${CMAKE_BINARY_DIR}/tanwaylidar_view_v${TANWAY_ROS_PKG_VERSION}
          -DTW_SDK_PREBUILT=${_tw_bundle_sdk}
          -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/PackageRosWrapper.cmake
  COMMENT "Staging tanwaylidar_view_v${TANWAY_ROS_PKG_VERSION} with bundled SDK"
  VERBATIM)
if(TARGET package_tanway_lidar_sdk)
  add_dependencies(package_tanwaylidar_view_bundle package_tanway_lidar_sdk)
endif()

# Stage the customer ROS source package (no sdk/ sources).
# Optional TW_SDK_PREBUILT: unpacked tanway_lidar_sdk_v*
# (lib/ include/ config/ example/ README.md CHANGELOG.md).
# cmake -DTW_ROS_SRC=... -DTW_ROS_DST=... [-DTW_SDK_PREBUILT=...] -P cmake/PackageRosWrapper.cmake

if(NOT TW_ROS_SRC OR NOT TW_ROS_DST)
  message(FATAL_ERROR "TW_ROS_SRC and TW_ROS_DST are required")
endif()

file(REMOVE_RECURSE "${TW_ROS_DST}")
file(MAKE_DIRECTORY "${TW_ROS_DST}")

set(_tw_copy
  CMakeLists.txt
  cmake
  include
  src
  launch
  msg
  scripts
  resource
  rviz
  setup.py
  package_ros1.xml
  package_ros2.xml
  package.xml
)
foreach(rel IN LISTS _tw_copy)
  if(EXISTS "${TW_ROS_SRC}/${rel}")
    file(COPY "${TW_ROS_SRC}/${rel}" DESTINATION "${TW_ROS_DST}")
  endif()
endforeach()

if(EXISTS "${TW_ROS_SRC}/package/ros/README.md")
  file(COPY "${TW_ROS_SRC}/package/ros/README.md"
       DESTINATION "${TW_ROS_DST}")
endif()
if(EXISTS "${TW_ROS_SRC}/version.cmake")
  file(COPY "${TW_ROS_SRC}/version.cmake" DESTINATION "${TW_ROS_DST}")
endif()

if(TW_SDK_PREBUILT)
  get_filename_component(TW_SDK_PREBUILT "${TW_SDK_PREBUILT}" ABSOLUTE)
  if(NOT EXISTS "${TW_SDK_PREBUILT}/include/ILidarDevice.h")
    message(FATAL_ERROR
      "TW_SDK_PREBUILT=${TW_SDK_PREBUILT} has no include/ILidarDevice.h")
  endif()
  file(GLOB _tw_sos "${TW_SDK_PREBUILT}/lib/libtanway_lidar.so*")
  if(NOT _tw_sos)
    message(FATAL_ERROR
      "TW_SDK_PREBUILT=${TW_SDK_PREBUILT} has no lib/libtanway_lidar.so*")
  endif()
  if(NOT EXISTS "${TW_SDK_PREBUILT}/example/CMakeLists.txt")
    message(FATAL_ERROR
      "TW_SDK_PREBUILT=${TW_SDK_PREBUILT} has no example/CMakeLists.txt")
  endif()
  if(NOT EXISTS "${TW_SDK_PREBUILT}/README.md")
    message(FATAL_ERROR
      "TW_SDK_PREBUILT=${TW_SDK_PREBUILT} has no README.md")
  endif()
  file(MAKE_DIRECTORY "${TW_ROS_DST}/sdk")
  file(COPY "${TW_SDK_PREBUILT}/lib" DESTINATION "${TW_ROS_DST}/sdk")
  file(COPY "${TW_SDK_PREBUILT}/include" DESTINATION "${TW_ROS_DST}/sdk")
  file(COPY "${TW_SDK_PREBUILT}/example" DESTINATION "${TW_ROS_DST}/sdk")
  if(EXISTS "${TW_SDK_PREBUILT}/config")
    file(COPY "${TW_SDK_PREBUILT}/config" DESTINATION "${TW_ROS_DST}/sdk")
  endif()
  file(COPY "${TW_SDK_PREBUILT}/README.md" DESTINATION "${TW_ROS_DST}/sdk")
  if(EXISTS "${TW_SDK_PREBUILT}/CHANGELOG.md")
    file(COPY "${TW_SDK_PREBUILT}/CHANGELOG.md" DESTINATION "${TW_ROS_DST}/sdk")
  endif()
endif()
if(EXISTS "${TW_ROS_SRC}/sdk/version.cmake")
  file(MAKE_DIRECTORY "${TW_ROS_DST}/sdk")
  file(COPY "${TW_ROS_SRC}/sdk/version.cmake" DESTINATION "${TW_ROS_DST}/sdk")
endif()

file(REMOVE_RECURSE "${TW_ROS_DST}/scripts/__pycache__")
if(EXISTS "${TW_ROS_DST}/cmake/README.md")
  file(REMOVE "${TW_ROS_DST}/cmake/README.md")
endif()

file(WRITE "${TW_ROS_DST}/.release_ros_package"
     "tanwaylidar_view release package. Do not add sdk/ sources.\n")

# Customer tree must not ship SDK sources or a second copy of public headers.
foreach(forbidden sdk/lidar sdk/public sdk/utils sdk/about sdk/demo)
  if(EXISTS "${TW_ROS_DST}/${forbidden}")
    message(FATAL_ERROR "Packaged ROS wrapper unexpectedly contains ${forbidden}")
  endif()
endforeach()

if(NOT TW_SDK_PREBUILT AND EXISTS "${TW_ROS_DST}/sdk")
  file(GLOB _tw_sdk_extra "${TW_ROS_DST}/sdk/*")
  foreach(_entry IN LISTS _tw_sdk_extra)
    get_filename_component(_name "${_entry}" NAME)
    if(NOT _name STREQUAL "version.cmake")
      message(FATAL_ERROR
        "Packaged ROS-only wrapper unexpectedly contains sdk/${_name}. "
        "Pass TW_SDK_PREBUILT to bundle the dynamic library.")
    endif()
  endforeach()
endif()
if(NOT EXISTS "${TW_ROS_DST}/version.cmake")
  message(FATAL_ERROR "ROS package missing version.cmake")
endif()
if(NOT EXISTS "${TW_ROS_DST}/sdk/version.cmake")
  message(FATAL_ERROR "ROS package missing sdk/version.cmake")
endif()

if(TW_SDK_PREBUILT)
  foreach(_need
      sdk/include/ILidarDevice.h
      sdk/example/CMakeLists.txt
      sdk/README.md)
    if(NOT EXISTS "${TW_ROS_DST}/${_need}")
      message(FATAL_ERROR "Bundled SDK is missing ${_need}")
    endif()
  endforeach()
  file(GLOB _tw_dst_sos "${TW_ROS_DST}/sdk/lib/libtanway_lidar.so*")
  if(NOT _tw_dst_sos)
    message(FATAL_ERROR "Bundled SDK is missing sdk/lib/libtanway_lidar.so*")
  endif()
endif()

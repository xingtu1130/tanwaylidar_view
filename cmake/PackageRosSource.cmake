# Stage the customer ROS + SDK-source package (no algo/ sources).
# Requires a prebuilt static algo lib: -DTW_ALGO_LIB=/path/to/libalgo-<arch>.a
# or sdk/lib/libalgo-<arch>.a already in TW_ROS_SRC.
#
# cmake -DTW_ROS_SRC=... -DTW_ROS_DST=... [-DTW_ALGO_LIB=...] -P cmake/PackageRosSource.cmake

if(NOT TW_ROS_SRC OR NOT TW_ROS_DST)
  message(FATAL_ERROR "TW_ROS_SRC and TW_ROS_DST are required")
endif()

if(NOT TW_CPU_ARCH)
  set(TW_CPU_ARCH "${CMAKE_HOST_SYSTEM_PROCESSOR}")
endif()
if(TW_CPU_ARCH STREQUAL "x86_64")
  set(_tw_algo_name "libalgo-x86_64.a")
elseif(TW_CPU_ARCH MATCHES "aarch64|arm64|ARM64|armv8")
  set(_tw_algo_name "libalgo-aarch64.a")
else()
  message(FATAL_ERROR "Unsupported arch for source package: ${TW_CPU_ARCH}")
endif()

set(_tw_algo_lib "")
if(TW_ALGO_LIB)
  get_filename_component(_tw_algo_lib "${TW_ALGO_LIB}" ABSOLUTE)
endif()
if(NOT _tw_algo_lib OR NOT EXISTS "${_tw_algo_lib}")
  if(EXISTS "${TW_ROS_SRC}/sdk/lib/${_tw_algo_name}")
    set(_tw_algo_lib "${TW_ROS_SRC}/sdk/lib/${_tw_algo_name}")
  endif()
endif()
if(NOT EXISTS "${_tw_algo_lib}")
  message(FATAL_ERROR
    "Source delivery needs ${_tw_algo_name}.\n"
    "  Build algo/ and pass -DTW_ALGO_LIB=/path/to/${_tw_algo_name}\n"
    "  or place it at sdk/lib/${_tw_algo_name}.")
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

if(EXISTS "${TW_ROS_SRC}/README.md")
  file(COPY "${TW_ROS_SRC}/README.md" DESTINATION "${TW_ROS_DST}")
endif()
if(EXISTS "${TW_ROS_SRC}/README(ENG).md")
  file(COPY "${TW_ROS_SRC}/README(ENG).md" DESTINATION "${TW_ROS_DST}")
endif()
if(EXISTS "${TW_ROS_SRC}/version.cmake")
  file(COPY "${TW_ROS_SRC}/version.cmake" DESTINATION "${TW_ROS_DST}")
endif()

set(_tw_sdk_dirs
  lidar
  include
  about
  utils
  log
  cmake
  config
  public
  doc
  demo
)
file(MAKE_DIRECTORY "${TW_ROS_DST}/sdk")
foreach(rel IN LISTS _tw_sdk_dirs)
  if(EXISTS "${TW_ROS_SRC}/sdk/${rel}")
    file(COPY "${TW_ROS_SRC}/sdk/${rel}" DESTINATION "${TW_ROS_DST}/sdk")
  endif()
endforeach()
if(EXISTS "${TW_ROS_SRC}/sdk/CMakeLists.txt")
  file(COPY "${TW_ROS_SRC}/sdk/CMakeLists.txt" DESTINATION "${TW_ROS_DST}/sdk")
endif()
if(EXISTS "${TW_ROS_SRC}/sdk/version.cmake")
  file(COPY "${TW_ROS_SRC}/sdk/version.cmake" DESTINATION "${TW_ROS_DST}/sdk")
endif()
foreach(_tw_sdk_readme README.md "README(ENG).md")
  if(EXISTS "${TW_ROS_SRC}/sdk/${_tw_sdk_readme}")
    file(COPY "${TW_ROS_SRC}/sdk/${_tw_sdk_readme}" DESTINATION "${TW_ROS_DST}/sdk")
  endif()
endforeach()
foreach(_tw_sdk_demo_script run.build_demo.sh run.build_demo_win.bat)
  if(EXISTS "${TW_ROS_SRC}/sdk/${_tw_sdk_demo_script}")
    file(COPY "${TW_ROS_SRC}/sdk/${_tw_sdk_demo_script}"
         DESTINATION "${TW_ROS_DST}/sdk")
  endif()
endforeach()
if(EXISTS "${TW_ROS_SRC}/sdk/thirdparty/spdlog")
  file(MAKE_DIRECTORY "${TW_ROS_DST}/sdk/thirdparty")
  file(COPY "${TW_ROS_SRC}/sdk/thirdparty/spdlog"
       DESTINATION "${TW_ROS_DST}/sdk/thirdparty")
endif()

file(MAKE_DIRECTORY "${TW_ROS_DST}/sdk/lib")
if(EXISTS "${TW_ROS_SRC}/sdk/lib")
  file(COPY "${TW_ROS_SRC}/sdk/lib/" DESTINATION "${TW_ROS_DST}/sdk/lib")
endif()
# Overlay the algo .a built on this machine (may be newer than sdk/lib).
file(COPY "${_tw_algo_lib}" DESTINATION "${TW_ROS_DST}/sdk/lib")

file(REMOVE_RECURSE "${TW_ROS_DST}/scripts/__pycache__")
file(REMOVE_RECURSE "${TW_ROS_DST}/algo")
if(EXISTS "${TW_ROS_DST}/cmake/README.md")
  file(REMOVE "${TW_ROS_DST}/cmake/README.md")
endif()
file(GLOB _tw_sos "${TW_ROS_DST}/sdk/lib/libtanway_lidar.so*")
foreach(_so IN LISTS _tw_sos)
  file(REMOVE "${_so}")
endforeach()

file(WRITE "${TW_ROS_DST}/.release_ros_source_package"
     "tanwaylidar_view source-delivery package. SDK sources included; algo/ omitted.\n")

if(EXISTS "${TW_ROS_DST}/algo")
  message(FATAL_ERROR "Source package unexpectedly contains algo/")
endif()
if(EXISTS "${TW_ROS_DST}/.release_ros_package")
  message(FATAL_ERROR "Source package must not contain .release_ros_package")
endif()
if(NOT EXISTS "${TW_ROS_DST}/version.cmake")
  message(FATAL_ERROR "Source package missing version.cmake")
endif()
if(NOT EXISTS "${TW_ROS_DST}/sdk/version.cmake")
  message(FATAL_ERROR "Source package missing sdk/version.cmake")
endif()
if(NOT EXISTS "${TW_ROS_DST}/sdk/lidar/LidarDevice.cpp")
  message(FATAL_ERROR "Source package missing sdk/lidar/LidarDevice.cpp")
endif()
if(NOT EXISTS "${TW_ROS_DST}/sdk/lib/${_tw_algo_name}")
  message(FATAL_ERROR "Source package missing sdk/lib/${_tw_algo_name}")
endif()
if(NOT EXISTS "${TW_ROS_DST}/sdk/lib/libalgo-x86_64.a"
   OR NOT EXISTS "${TW_ROS_DST}/sdk/lib/libalgo-aarch64.a")
  message(FATAL_ERROR
    "Source package needs both libalgo-x86_64.a and libalgo-aarch64.a in sdk/lib "
    "(copy the other arch's .a into sdk/lib before packaging).")
endif()

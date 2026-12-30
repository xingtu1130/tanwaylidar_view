# ROS 层版本。改 ROS 版本只改这个文件，然后重新配置工程。
# SDK 版本在 sdk/version.cmake，随 SDK 单独发版。
# TANWAY_ROS_VERSION      节点打印和打包目录名。package.xml 只用其中的 x.y.z
# TANWAY_ROS_VERSION_DATE 跟在 ROS 版本后面的日期
set(TANWAY_ROS_VERSION "4.0.7-alpha.1")
set(TANWAY_ROS_VERSION_DATE "2026-12-19")
include("${CMAKE_CURRENT_LIST_DIR}/sdk/version.cmake")

# package.xml 只接受 x.y.z，从上面的 ROS 版本里取出这一段。
string(REGEX MATCH "^[0-9]+\\.[0-9]+\\.[0-9]+" TANWAY_ROS_PACKAGE_VERSION
       "${TANWAY_ROS_VERSION}")
if(NOT TANWAY_ROS_PACKAGE_VERSION)
  message(FATAL_ERROR "TANWAY_ROS_VERSION must start with x.y.z, got ${TANWAY_ROS_VERSION}")
endif()

function(tanway_apply_package_version source dest)
  file(READ "${source}" _xml)
  string(REGEX REPLACE "<version>[^<]*</version>"
         "<version>${TANWAY_ROS_PACKAGE_VERSION}</version>" _out "${_xml}")
  if(NOT "${source}" STREQUAL "${dest}" AND NOT _out STREQUAL _xml)
    file(WRITE "${source}" "${_out}")
  endif()
  if(EXISTS "${dest}")
    file(READ "${dest}" _cur)
  else()
    set(_cur "")
  endif()
  if(NOT _cur STREQUAL _out)
    file(WRITE "${dest}" "${_out}")
  endif()
endfunction()

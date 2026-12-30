cmake_minimum_required(VERSION 3.15)
project(tanway_lidar_sdk LANGUAGES CXX)

set(TANWAY_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
  add_compile_options(/utf-8 /W3)
  add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN)
else()
  add_compile_options(-O2 -Wall -fPIC)
endif()

# Product version for ILidarDevice::VersionNumber / algo_table.json / package dir.
if(NOT DEFINED TANWAY_SDK_VERSION)
  include("${TANWAY_SDK_ROOT}/version.cmake")
endif()
set(TW_SDK_VERSION "${TANWAY_SDK_VERSION}")

add_compile_definitions(
  DEBUG_STRING=""
  DEBUG_MODE="false"
  VERSION_NUMBER="${TW_SDK_VERSION}"
  BOOST_ERROR_CODE_HEADER_ONLY
  BOOST_SYSTEM_NO_DEPRECATED
)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CPU_ARCH ${CMAKE_SYSTEM_PROCESSOR})

# ---------------------------------------------------------------------------
# Embed serial_ring_type_config.json (both targets, same builtin table)
# ---------------------------------------------------------------------------
set(TW_RING_JSON "${TANWAY_SDK_ROOT}/config/serial_ring_type_config.json")
set(TW_RING_HDR "${TANWAY_SDK_ROOT}/utils/SerialRingTypeConfigJson.h")
set(TW_EMBED_SCRIPT "${TANWAY_SDK_ROOT}/cmake/EmbedSerialRingTypeJson.cmake")

add_custom_command(
  OUTPUT "${TW_RING_HDR}"
  COMMAND ${CMAKE_COMMAND}
          -DINPUT="${TW_RING_JSON}"
          -DOUTPUT="${TW_RING_HDR}"
          -P "${TW_EMBED_SCRIPT}"
  DEPENDS "${TW_RING_JSON}" "${TW_EMBED_SCRIPT}"
  COMMENT "Embedding serial_ring_type_config.json"
)
add_custom_target(embed_serial_ring_type_json DEPENDS "${TW_RING_HDR}")

# ---------------------------------------------------------------------------
# One source list for both ABIs
# ---------------------------------------------------------------------------
set(LIDAR_SOURCES_COMMON
  LidarDevice.cpp
  LidarDeviceControl.cpp
  communicator/control/ControlProtocol.cpp
  communicator/transport/SerialTransport.cpp
  communicator/control/ControlSession.cpp
  communicator/control/S360Communicator.cpp
  communicator/control/TW360Communicator.cpp
  communicator/ota/LidarOta.cpp
  communicator/ota/OtaServer.cpp
  serial_data/SerialDataPacketAssembler.cpp
  serial_data/SerialIoContext.cpp
  serial_data/SerialMixedFrameBuffer.cpp
  ../utils/PackageList.cpp
  ../utils/SerialRingTypeConfig.cpp
  ../about/about.cpp
)

set(LIDAR_SOURCES_UNIX
  ${LIDAR_SOURCES_COMMON}
  communicator/ota/PackageArchive.cpp
  communicator/ota/TcpScopeOta.cpp
  communicator/ota/ScopePackageOta.cpp
  ../log/spdlogger_init.cpp
)

if(CMAKE_SYSTEM_NAME MATCHES "Windows")
  set(LIDAR_SOURCES ${LIDAR_SOURCES_COMMON})
else()
  set(LIDAR_SOURCES ${LIDAR_SOURCES_UNIX})
endif()

set(LIDAR_INCLUDE_DIRS
  ${TANWAY_SDK_ROOT}/include
  ${TANWAY_SDK_ROOT}/lidar
  ${TANWAY_SDK_ROOT}/about
  ${TANWAY_SDK_ROOT}/utils
  ${TANWAY_SDK_ROOT}/log
  ${TANWAY_SDK_ROOT}/thirdparty/spdlog/include
)

function(tanway_sdk_apply_common target_name)
  target_include_directories(${target_name} PRIVATE ${LIDAR_INCLUDE_DIRS})
  add_dependencies(${target_name} embed_serial_ring_type_json)
  # Pin SDK version after parent ROS -DVERSION_NUMBER=... (last -D wins).
  target_compile_options(${target_name} PRIVATE
    "-DVERSION_NUMBER=\"${TW_SDK_VERSION}\"")
  if(UNIX)
    target_link_libraries(${target_name} PRIVATE pthread)
  endif()
endfunction()

# ---------------------------------------------------------------------------
# Real algo sources packed into customer .so.
# Search order: env/cache, sdk/algo, sibling ../algo (tanwaylidar_view/algo).
set(_tw_algo_default "")
if(DEFINED ENV{TANWAY_ALGO_SOURCE_DIR}
   AND EXISTS "$ENV{TANWAY_ALGO_SOURCE_DIR}/LidarAlgo.cpp")
  set(_tw_algo_default "$ENV{TANWAY_ALGO_SOURCE_DIR}")
elseif(EXISTS "${TANWAY_SDK_ROOT}/algo/LidarAlgo.cpp")
  set(_tw_algo_default "${TANWAY_SDK_ROOT}/algo")
elseif(EXISTS "${TANWAY_SDK_ROOT}/../algo/LidarAlgo.cpp")
  get_filename_component(_tw_algo_default "${TANWAY_SDK_ROOT}/../algo" ABSOLUTE)
endif()
set(TANWAY_ALGO_SOURCE_DIR "${_tw_algo_default}" CACHE PATH
    "Tanway algo sources (directory containing LidarAlgo.cpp)")

set(TANWAY_LIDAR_ALGO_SOURCES)
if(NOT CMAKE_SYSTEM_NAME MATCHES "Windows")
  if(NOT EXISTS "${TANWAY_ALGO_SOURCE_DIR}/LidarAlgo.cpp")
    message(FATAL_ERROR
      "tanway_lidar needs the algo tree to pack ILidarAlgo into the .so.\n"
      "Set -DTANWAY_ALGO_SOURCE_DIR=/path/to/algo (LidarAlgo.cpp).")
  endif()
  include("${TANWAY_SDK_ROOT}/cmake/TanwayAlgoSources.cmake")
  set(TANWAY_LIDAR_ALGO_SOURCES ${TANWAY_ALGO_SOURCES})
  message(STATUS "Packing algo from ${TANWAY_ALGO_SOURCE_DIR}")
endif()

# ---------------------------------------------------------------------------
# tanway_lidar: customer ABI (no USE_FOR_LIDAR_VIEW / USE_FOR_ROS)
# Consumers only see public/ILidarDevice.h + public/LidarTypes.h.
# ---------------------------------------------------------------------------
if(CMAKE_SYSTEM_NAME MATCHES "Windows")
  add_library(tanway_lidar STATIC ${LIDAR_SOURCES}
              ${TANWAY_SDK_ROOT}/lidar/algo/LidarAlgoStub.cpp)
else()
  add_library(tanway_lidar SHARED ${LIDAR_SOURCES} ${TANWAY_LIDAR_ALGO_SOURCES})
  set_target_properties(tanway_lidar PROPERTIES
    VERSION 1.0.0
    SOVERSION 1
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON)
  target_compile_definitions(tanway_lidar PRIVATE TANWAY_ALGO_CREATE_IN_SDK)
  target_link_options(tanway_lidar PRIVATE -Wl,--no-undefined)
  find_package(Boost REQUIRED)
  target_include_directories(tanway_lidar PRIVATE ${Boost_INCLUDE_DIRS})
  find_path(TANWAY_EIGEN3_INCLUDE_DIR Eigen/Core
    PATHS
      /usr/include/eigen3
      "${TANWAY_ALGO_SOURCE_DIR}/../../Dependence/Eigen/eigen3"
      "${TANWAY_ALGO_SOURCE_DIR}/../../../Dependence/Eigen/eigen3")
  if(NOT TANWAY_EIGEN3_INCLUDE_DIR)
    message(FATAL_ERROR
      "Eigen3 not found. Install libeigen3-dev or set TANWAY_EIGEN3_INCLUDE_DIR.")
  endif()
  target_include_directories(tanway_lidar PRIVATE
    ${TANWAY_ALGO_SOURCE_DIR}
    ${TANWAY_ALGO_SOURCE_DIR}/rapidjson
    ${TANWAY_ALGO_SOURCE_DIR}/ground_base
    ${TANWAY_EIGEN3_INCLUDE_DIR})
endif()
tanway_sdk_apply_common(tanway_lidar)
target_include_directories(tanway_lidar INTERFACE ${TANWAY_SDK_ROOT}/public)

# ---------------------------------------------------------------------------
# tanway_lidar_pcl: host / LidarView ABI
# ---------------------------------------------------------------------------
add_library(tanway_lidar_pcl STATIC ${LIDAR_SOURCES})
tanway_sdk_apply_common(tanway_lidar_pcl)
target_include_directories(tanway_lidar_pcl PUBLIC ${LIDAR_INCLUDE_DIRS})
target_compile_definitions(tanway_lidar_pcl PUBLIC USE_FOR_LIDAR_VIEW)

find_package(PCL QUIET COMPONENTS common)
if(PCL_FOUND)
  target_include_directories(tanway_lidar_pcl PUBLIC ${PCL_INCLUDE_DIRS})
  target_compile_definitions(tanway_lidar_pcl PUBLIC ${PCL_DEFINITIONS})
  # user_define.h includes pcl/impl/point_types.hpp; host projects usually
  # include pcl/point_types.h first. Force that include so this target matches.
  if(MSVC)
    target_compile_options(tanway_lidar_pcl PRIVATE /FIpcl/point_types.h)
  else()
    target_compile_options(tanway_lidar_pcl PRIVATE -include pcl/point_types.h)
  endif()
  if(PCL_VERSION VERSION_LESS "1.11")
    target_compile_definitions(tanway_lidar_pcl PUBLIC TANWAY_PCL_BOOST_MAKE_SHARED)
  endif()
else()
  message(WARNING
    "PCL not found via find_package. tanway_lidar_pcl still defines "
    "USE_FOR_LIDAR_VIEW; set PCL_INCLUDE_DIRS if this target fails to compile.")
endif()

if(UNIX)
  find_package(OpenSSL REQUIRED)
  target_link_libraries(tanway_lidar PRIVATE OpenSSL::SSL OpenSSL::Crypto ${CMAKE_DL_LIBS})
  target_link_libraries(tanway_lidar_pcl PUBLIC OpenSSL::SSL OpenSSL::Crypto ${CMAKE_DL_LIBS})
  target_compile_definitions(tanway_lidar PRIVATE
    "TW_SDK_CONFIG_DIR=\"${TANWAY_SDK_ROOT}/config\"")
  target_compile_definitions(tanway_lidar_pcl PRIVATE
    "TW_SDK_CONFIG_DIR=\"${TANWAY_SDK_ROOT}/config\"")
endif()

# Phase 1/2: customer demo only includes public/ headers.
add_executable(tanway_lidar_version_demo ${TANWAY_SDK_ROOT}/example/demo_public.cpp)
target_link_libraries(tanway_lidar_version_demo PRIVATE tanway_lidar)
target_compile_definitions(tanway_lidar_version_demo PRIVATE
  TW_SDK_CONFIG_DIR="${TANWAY_SDK_ROOT}/config")
if(UNIX)
  set_target_properties(tanway_lidar_version_demo PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:tanway_lidar>")
endif()

install(TARGETS tanway_lidar
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(FILES
  ${TANWAY_SDK_ROOT}/public/ILidarDevice.h
  ${TANWAY_SDK_ROOT}/public/LidarTypes.h
  ${TANWAY_SDK_ROOT}/public/OtaServer.h
  DESTINATION include)
install(FILES
  ${TANWAY_SDK_ROOT}/config/algo_table.json
  ${TANWAY_SDK_ROOT}/config/lidar_config.json
  ${TANWAY_SDK_ROOT}/config/upper_private.pem
  DESTINATION config)
install(FILES
  ${TANWAY_SDK_ROOT}/example/demo_public.cpp
  DESTINATION example
  RENAME demo.cpp)
install(FILES
  ${TANWAY_SDK_ROOT}/example/CMakeLists.txt
  DESTINATION example)
install(FILES
  ${TANWAY_SDK_ROOT}/package/README.md
  ${TANWAY_SDK_ROOT}/package/CHANGELOG.md
  DESTINATION .)

if(UNIX)
  set(TW_PKG_NAME "tanway_lidar_sdk_v${TW_SDK_VERSION}")
  set(TW_PKG_DIR "${CMAKE_BINARY_DIR}/${TW_PKG_NAME}")
  add_custom_target(package_tanway_lidar_sdk
    DEPENDS tanway_lidar
    COMMAND ${CMAKE_COMMAND} -E remove_directory "${TW_PKG_DIR}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${TW_PKG_DIR}/lib"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${TW_PKG_DIR}/include"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${TW_PKG_DIR}/config"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${TW_PKG_DIR}/example"
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:tanway_lidar> "${TW_PKG_DIR}/lib/"
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_SONAME_FILE:tanway_lidar> "${TW_PKG_DIR}/lib/"
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_LINKER_FILE:tanway_lidar> "${TW_PKG_DIR}/lib/"
    COMMAND ${CMAKE_COMMAND} -E copy
            "${TANWAY_SDK_ROOT}/public/ILidarDevice.h"
            "${TANWAY_SDK_ROOT}/public/LidarTypes.h"
            "${TANWAY_SDK_ROOT}/public/OtaServer.h"
            "${TW_PKG_DIR}/include/"
    COMMAND ${CMAKE_COMMAND} -E copy
            "${TANWAY_SDK_ROOT}/config/algo_table.json"
            "${TANWAY_SDK_ROOT}/config/lidar_config.json"
            "${TANWAY_SDK_ROOT}/config/upper_private.pem"
            "${TW_PKG_DIR}/config/"
    COMMAND ${CMAKE_COMMAND} -E copy
            "${TANWAY_SDK_ROOT}/example/demo_public.cpp"
            "${TW_PKG_DIR}/example/demo.cpp"
    COMMAND ${CMAKE_COMMAND} -E copy
            "${TANWAY_SDK_ROOT}/example/CMakeLists.txt"
            "${TW_PKG_DIR}/example/"
    COMMAND ${CMAKE_COMMAND} -E copy
            "${TANWAY_SDK_ROOT}/package/README.md"
            "${TANWAY_SDK_ROOT}/package/CHANGELOG.md"
            "${TW_PKG_DIR}/"
    COMMENT "Staging ${TW_PKG_NAME}"
    VERBATIM)
endif()

# Windows SDK / Python consumers link the SDK and algo-AMD64 separately.
# Keep a real archive with the historic name and the non-PCL point types;
# including LidarAlgoStub here would hide the real algorithm implementation.
if(CMAKE_SYSTEM_NAME MATCHES "Windows")
  add_library(lidar-AMD64 STATIC ${LIDAR_SOURCES})
  tanway_sdk_apply_common(lidar-AMD64)
  target_include_directories(lidar-AMD64 PUBLIC ${LIDAR_INCLUDE_DIRS})
else()
  # Keep the historic CMake aliases for the packaged Unix SDK.
  if(CPU_ARCH STREQUAL "x86_64")
    add_library(lidar-x86_64 ALIAS tanway_lidar)
  elseif(CPU_ARCH MATCHES "aarch64")
    add_library(lidar-aarch64 ALIAS tanway_lidar)
  endif()
endif()

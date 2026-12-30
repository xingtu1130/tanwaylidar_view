cmake_minimum_required(VERSION 3.0)
#add_compile_options(-std=c++14)

add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:-utf-8>")

project(run_demo)
if(MSVC)
    set(CMAKE_CXX_STANDARD 17)
    add_compile_definitions(NOMINMAX)
    message(STATUS "MSVC detected, set to 17: ${CMAKE_CXX_STANDARD}")
else()
    # PackageArchive.cpp uses std::filesystem.
    set(CMAKE_CXX_STANDARD 17)
    message(STATUS "Not MSVC, set to 17: ${CMAKE_CXX_STANDARD}")
endif()
# 添加编译参数
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O2 -Wall")

if(NOT DEFINED TANWAY_SDK_VERSION)
  include("${CMAKE_CURRENT_SOURCE_DIR}/version.cmake")
endif()

add_definitions(-DDEBUG_STRING="")
add_definitions(-DDEBUG_MODE="false")
add_definitions(-DVERSION_NUMBER="${TANWAY_SDK_VERSION}")

# 添加 SPDLOG 日志级别宏定义
#add_definitions(-DSPDLOG_ACTIVE_LEVEL=SPDLOG_LEVEL_TRACE)

if(NOT MSVC)
  find_package(Boost REQUIRED COMPONENTS system)
  find_package(OpenSSL REQUIRED)
  include_directories(${Boost_INCLUDE_DIRS})
endif()

# 设置代码构建级别为 Release 方式
set(CMAKE_BUILD_TYPE Release)

# Get the current CPU architecture
set(CPU_ARCH ${CMAKE_SYSTEM_PROCESSOR})

# 包含目录
include_directories(${CMAKE_SOURCE_DIR}/include
                    ${CMAKE_SOURCE_DIR}/about 
                    ${CMAKE_SOURCE_DIR}/utils
                    ${CMAKE_SOURCE_DIR}/log
                    ${CMAKE_SOURCE_DIR}/lidar
                    ${CMAKE_SOURCE_DIR}/thirdparty/spdlog/include
                    )


# Source-SDK / internal demos: compile LidarDevice into the executable.
# Keep this list in sync with sdk/lidar/CMakeLists.txt (minus algo packed into .so).
set(SDK_LIDAR_CORE_SOURCES
  lidar/LidarDevice.cpp
  lidar/LidarDeviceControl.cpp
  lidar/communicator/control/ControlProtocol.cpp
  lidar/communicator/transport/SerialTransport.cpp
  lidar/communicator/control/ControlSession.cpp
  lidar/communicator/control/S360Communicator.cpp
  lidar/communicator/control/TW360Communicator.cpp
  lidar/communicator/ota/LidarOta.cpp
  lidar/serial_data/SerialDataPacketAssembler.cpp
  lidar/serial_data/SerialIoContext.cpp
  lidar/serial_data/SerialMixedFrameBuffer.cpp
  utils/PackageList.cpp
  utils/SerialRingTypeConfig.cpp
  about/about.cpp
  log/spdlogger_init.cpp
)

set(SDK_LIDAR_NET_SOURCES
  lidar/communicator/ota/PackageArchive.cpp
  lidar/communicator/ota/TcpScopeOta.cpp
  lidar/communicator/ota/ScopePackageOta.cpp
)

set(SDK_LIDAR_SOURCES ${SDK_LIDAR_CORE_SOURCES})
if(NOT MSVC)
  list(APPEND SDK_LIDAR_SOURCES ${SDK_LIDAR_NET_SOURCES})
endif()

function(link_sdk_demo_target target_name)
  if(CMAKE_SYSTEM_NAME MATCHES "Windows")
    target_link_libraries(${target_name}
      ${CMAKE_CURRENT_SOURCE_DIR}/lib/algo-AMD64.lib)
  else()
    if(CPU_ARCH STREQUAL "x86_64")
      target_link_libraries(${target_name}
        pthread
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libalgo-x86_64.a
        ${Boost_LIBRARIES}
        OpenSSL::SSL
        OpenSSL::Crypto
        ${CMAKE_DL_LIBS})
    elseif(CPU_ARCH MATCHES "aarch64")
      target_link_libraries(${target_name}
        pthread
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libalgo-aarch64.a
        ${Boost_LIBRARIES}
        OpenSSL::SSL
        OpenSSL::Crypto
        ${CMAKE_DL_LIBS})
    else()
      message(STATUS "Unsupported architecture: ${CPU_ARCH}")
    endif()
  endif()
endfunction()

# 一个 Demo：读 lidar_config.json，按 lidar_type 选择接口清单。
add_executable(run_demo
  demo/Demo_UseSDK_Common.cpp
  demo/DemoModels.cpp
  ${SDK_LIDAR_SOURCES})
target_compile_definitions(run_demo PRIVATE DEMO_COMMON_MAIN)
link_sdk_demo_target(run_demo)

# Resolve how the ROS wrapper gets the SDK. Three modes:
#
#   SOURCE_EMBED (default when sdk/lidar exists): compile SDK .cpp into the
#     node (old catkin path). Algo comes from algo/ sources if present, else
#     sdk/lib/libalgo-<arch>.a. Used for internal debug and source delivery
#     (customer tree has SDK sources, algo/ deleted, static algo lib shipped).
#   SHARED: add_subdirectory(sdk/lidar) builds libtanway_lidar.so from sources
#     and packs algo into the .so. Force with -DTANWAY_SDK_DELIVERY=SHARED.
#   PREBUILT: link an existing libtanway_lidar.so (TANWAY_LIDAR_SDK, or a
#     customer combined package with .release_ros_package).
#
# TANWAY_LIDAR_SDK always wins (even if this tree still has sdk/ sources).
#   catkin_make --cmake-args -DTANWAY_LIDAR_SDK=/path/to/tanway_lidar_sdk_v3.0.1

if(NOT TANWAY_LIDAR_SDK AND DEFINED ENV{TANWAY_LIDAR_SDK})
  set(TANWAY_LIDAR_SDK "$ENV{TANWAY_LIDAR_SDK}")
endif()

set(TANWAY_SDK_DELIVERY "AUTO" CACHE STRING
    "SDK delivery: AUTO, SOURCE (embed .cpp), SHARED (build .so)")
set_property(CACHE TANWAY_SDK_DELIVERY PROPERTY STRINGS AUTO SOURCE SHARED)

set(_tw_release_marker "${CMAKE_CURRENT_SOURCE_DIR}/.release_ros_package")
set(_tw_source_marker "${CMAKE_CURRENT_SOURCE_DIR}/.release_ros_source_package")
set(_tw_sdk_cmakelists "${CMAKE_CURRENT_SOURCE_DIR}/sdk/lidar/CMakeLists.txt")
set(_tw_bundled_sdk "${CMAKE_CURRENT_SOURCE_DIR}/sdk")
set(_tw_bundled_hdr "${_tw_bundled_sdk}/include/ILidarDevice.h")
set(_tw_sdk_root "${CMAKE_CURRENT_SOURCE_DIR}/sdk")

if(NOT CPU_ARCH)
  set(CPU_ARCH ${CMAKE_SYSTEM_PROCESSOR})
endif()

# ---------------------------------------------------------------------------
# Resolve TANWAY_ROS_SDK_MODE
# ---------------------------------------------------------------------------
# Source-delivery (sdk/lidar or .release_ros_source_package) must beat a
# leftover libtanway_lidar.so / .release_ros_package. The prebuilt .so is
# typically built on a newer glibc and will not link on Ubuntu 20.04 boards.
if(TANWAY_LIDAR_SDK)
  set(_tw_mode "PREBUILT")
elseif(TANWAY_SDK_DELIVERY STREQUAL "SHARED")
  set(_tw_mode "SHARED")
elseif(TANWAY_SDK_DELIVERY STREQUAL "SOURCE"
       OR EXISTS "${_tw_source_marker}"
       OR EXISTS "${_tw_sdk_cmakelists}")
  set(_tw_mode "SOURCE_EMBED")
elseif(EXISTS "${_tw_release_marker}")
  set(_tw_mode "PREBUILT")
else()
  file(GLOB _tw_bundled_sos "${_tw_bundled_sdk}/lib/libtanway_lidar.so*")
  if(EXISTS "${_tw_bundled_hdr}" AND _tw_bundled_sos)
    set(TANWAY_LIDAR_SDK "${_tw_bundled_sdk}")
    set(_tw_mode "PREBUILT")
  else()
    message(FATAL_ERROR
      "No SDK found. Internal: keep sdk/lidar. "
      "Source delivery: keep sdk/ sources and sdk/lib/libalgo-*.a. "
      "Shared-lib customer: combined package (sdk/lib/*.so) or TANWAY_LIDAR_SDK.")
  endif()
endif()

if(_tw_mode STREQUAL "PREBUILT")
  if(EXISTS "${_tw_release_marker}" AND EXISTS "${_tw_sdk_cmakelists}")
    message(FATAL_ERROR
      "Shared-lib ROS package must not contain sdk/lidar sources. "
      "Delete sdk/lidar and keep sdk/lib + sdk/include, "
      "or use the source-delivery package (no .release_ros_package).")
  endif()
  if(NOT TANWAY_LIDAR_SDK)
    file(GLOB _tw_bundled_sos "${_tw_bundled_sdk}/lib/libtanway_lidar.so*")
    if(EXISTS "${_tw_bundled_hdr}" AND _tw_bundled_sos)
      set(TANWAY_LIDAR_SDK "${_tw_bundled_sdk}")
      message(STATUS "Using bundled SDK at ${TANWAY_LIDAR_SDK}")
    endif()
  endif()
  if(NOT TANWAY_LIDAR_SDK)
    message(FATAL_ERROR
      "Shared-lib ROS package requires a prebuilt SDK.\n"
      "  Combined package: keep sdk/lib/libtanway_lidar.so* and sdk/include/.\n"
      "  Or: cmake ... -DTANWAY_LIDAR_SDK=/path/to/tanway_lidar_sdk_v3.0.1")
  endif()
endif()

# ---------------------------------------------------------------------------
# PREBUILT: import libtanway_lidar.so
# ---------------------------------------------------------------------------
if(_tw_mode STREQUAL "PREBUILT")
  get_filename_component(TANWAY_LIDAR_SDK "${TANWAY_LIDAR_SDK}" ABSOLUTE)
  set(_tw_hdr "${TANWAY_LIDAR_SDK}/include/ILidarDevice.h")
  if(NOT EXISTS "${_tw_hdr}")
    message(FATAL_ERROR
      "TANWAY_LIDAR_SDK=${TANWAY_LIDAR_SDK} has no include/ILidarDevice.h")
  endif()
  find_library(TANWAY_LIDAR_LIBRARY tanway_lidar
    PATHS "${TANWAY_LIDAR_SDK}/lib"
    NO_DEFAULT_PATH)
  if(NOT TANWAY_LIDAR_LIBRARY)
    message(FATAL_ERROR
      "libtanway_lidar not found under ${TANWAY_LIDAR_SDK}/lib")
  endif()
  if(NOT TARGET tanway_lidar)
    add_library(tanway_lidar SHARED IMPORTED GLOBAL)
    set_target_properties(tanway_lidar PROPERTIES
      IMPORTED_LOCATION "${TANWAY_LIDAR_LIBRARY}"
      INTERFACE_INCLUDE_DIRECTORIES "${TANWAY_LIDAR_SDK}/include")
  endif()
  set(TANWAY_ROS_SDK_MODE "PREBUILT")
  set(TANWAY_LIDAR_INCLUDE_DIR "${TANWAY_LIDAR_SDK}/include")
  message(STATUS "ROS wrapper SDK mode: PREBUILT (${TANWAY_LIDAR_LIBRARY})")
  # Fail early: a .so from Ubuntu 22.04+ needs GLIBC 2.32–2.35; Noetic/20.04 is 2.31.
  execute_process(
    COMMAND readelf -s "${TANWAY_LIDAR_LIBRARY}"
    OUTPUT_VARIABLE _tw_so_syms
    ERROR_QUIET
    RESULT_VARIABLE _tw_readelf_rc)
  if(_tw_readelf_rc EQUAL 0 AND _tw_so_syms MATCHES "GLIBC_2\\.3[2-9]|GLIBC_2\\.[4-9]")
    message(FATAL_ERROR
      "${TANWAY_LIDAR_LIBRARY} requires glibc >= 2.32 (built on Ubuntu 22.04 or newer).\n"
      "This machine cannot link that .so (typical: Ubuntu 20.04 / glibc 2.31).\n"
      "Use the source-delivery package: keep sdk/lidar and sdk/lib/libalgo-<arch>.a,\n"
      "delete libtanway_lidar.so* and .release_ros_package, then catkin_make again.")
  endif()

# ---------------------------------------------------------------------------
# SHARED: build libtanway_lidar.so from sdk/ + algo/
# ---------------------------------------------------------------------------
elseif(_tw_mode STREQUAL "SHARED")
  if(NOT EXISTS "${_tw_sdk_cmakelists}")
    message(FATAL_ERROR
      "TANWAY_SDK_DELIVERY=SHARED requires sdk/lidar/CMakeLists.txt")
  endif()
  add_subdirectory(sdk/lidar ${CMAKE_CURRENT_BINARY_DIR}/tanway_sdk EXCLUDE_FROM_ALL)
  set(TANWAY_ROS_SDK_MODE "SHARED")
  set(TANWAY_LIDAR_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/sdk/public")
  message(STATUS
    "ROS wrapper SDK mode: SHARED (libtanway_lidar.so from sources)")

# ---------------------------------------------------------------------------
# SOURCE_EMBED: compile SDK .cpp into the node; algo from sources or .a
# ---------------------------------------------------------------------------
else()
  if(NOT EXISTS "${_tw_sdk_cmakelists}")
    message(FATAL_ERROR
      "SOURCE delivery requires sdk/lidar sources")
  endif()

  # Keep in sync with sdk/lidar/CMakeLists.txt LIDAR_SOURCES_UNIX
  # (algo sources are appended separately below).
  set(TANWAY_SDK_EMBED_SOURCES
    ${_tw_sdk_root}/lidar/LidarDevice.cpp
    ${_tw_sdk_root}/lidar/LidarDeviceControl.cpp
    ${_tw_sdk_root}/lidar/communicator/control/ControlProtocol.cpp
    ${_tw_sdk_root}/lidar/communicator/transport/SerialTransport.cpp
    ${_tw_sdk_root}/lidar/communicator/control/ControlSession.cpp
    ${_tw_sdk_root}/lidar/communicator/control/S360Communicator.cpp
    ${_tw_sdk_root}/lidar/communicator/control/TW360Communicator.cpp
    ${_tw_sdk_root}/lidar/communicator/ota/LidarOta.cpp
    ${_tw_sdk_root}/lidar/communicator/ota/OtaServer.cpp
    ${_tw_sdk_root}/lidar/serial_data/SerialDataPacketAssembler.cpp
    ${_tw_sdk_root}/lidar/serial_data/SerialIoContext.cpp
    ${_tw_sdk_root}/lidar/serial_data/SerialMixedFrameBuffer.cpp
    ${_tw_sdk_root}/lidar/communicator/ota/PackageArchive.cpp
    ${_tw_sdk_root}/lidar/communicator/ota/TcpScopeOta.cpp
    ${_tw_sdk_root}/lidar/communicator/ota/ScopePackageOta.cpp
    ${_tw_sdk_root}/utils/PackageList.cpp
    ${_tw_sdk_root}/utils/SerialRingTypeConfig.cpp
    ${_tw_sdk_root}/about/about.cpp
    ${_tw_sdk_root}/log/spdlogger_init.cpp
  )

  set(TANWAY_SDK_EMBED_INCLUDE_DIRS
    ${_tw_sdk_root}/include
    ${_tw_sdk_root}/lidar
    ${_tw_sdk_root}/about
    ${_tw_sdk_root}/utils
    ${_tw_sdk_root}/log
    ${_tw_sdk_root}/thirdparty/spdlog/include
  )

  set(_tw_algo_cpp "${CMAKE_CURRENT_SOURCE_DIR}/algo/LidarAlgo.cpp")
  if(CPU_ARCH STREQUAL "x86_64")
    set(_tw_algo_lib_name "libalgo-x86_64.a")
  elseif(CPU_ARCH MATCHES "aarch64|arm64|ARM64|armv8")
    set(_tw_algo_lib_name "libalgo-aarch64.a")
  else()
    set(_tw_algo_lib_name "")
  endif()
  if(_tw_algo_lib_name)
    set(_tw_algo_lib "${_tw_sdk_root}/lib/${_tw_algo_lib_name}")
  else()
    set(_tw_algo_lib "")
  endif()

  set(TANWAY_SDK_EMBED_ALGO_LIB "")
  set(TANWAY_SDK_EMBED_ALGO_FROM_SOURCE OFF)
  if(EXISTS "${_tw_algo_cpp}")
    if(NOT TANWAY_ALGO_SOURCE_DIR)
      set(TANWAY_ALGO_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/algo")
    endif()
    include("${_tw_sdk_root}/cmake/TanwayAlgoSources.cmake")
    list(APPEND TANWAY_SDK_EMBED_SOURCES ${TANWAY_ALGO_SOURCES})
    # TanwayAlgoSources.cmake compiles both LidarAlgo.cpp and LidarAlgoCreate.cpp.
    # Same as libtanway_lidar.so: keep Create only in LidarAlgoCreate.cpp.
    set(TANWAY_SDK_EMBED_ALGO_FROM_SOURCE ON)
    find_path(TANWAY_EIGEN3_INCLUDE_DIR Eigen/Core
      PATHS
        /usr/include/eigen3
        "${TANWAY_ALGO_SOURCE_DIR}/../../Dependence/Eigen/eigen3"
        "${TANWAY_ALGO_SOURCE_DIR}/../../../Dependence/Eigen/eigen3")
    if(NOT TANWAY_EIGEN3_INCLUDE_DIR)
      message(FATAL_ERROR
        "Eigen3 not found. Install libeigen3-dev or set TANWAY_EIGEN3_INCLUDE_DIR.")
    endif()
    list(APPEND TANWAY_SDK_EMBED_INCLUDE_DIRS
      ${TANWAY_ALGO_SOURCE_DIR}
      ${TANWAY_ALGO_SOURCE_DIR}/rapidjson
      ${TANWAY_ALGO_SOURCE_DIR}/ground_base
      ${TANWAY_EIGEN3_INCLUDE_DIR})
    message(STATUS "SOURCE_EMBED: compiling algo from ${TANWAY_ALGO_SOURCE_DIR}")
  elseif(EXISTS "${_tw_algo_lib}")
    set(TANWAY_SDK_EMBED_ALGO_LIB "${_tw_algo_lib}")
    message(STATUS "SOURCE_EMBED: linking prebuilt algo ${_tw_algo_lib}")
  else()
    message(FATAL_ERROR
      "SOURCE delivery needs algo implementation:\n"
      "  Internal debug: keep algo/LidarAlgo.cpp\n"
      "  Customer source package: ship sdk/lib/${_tw_algo_lib_name} and delete algo/")
  endif()

  set(TW_RING_JSON "${_tw_sdk_root}/config/serial_ring_type_config.json")
  set(TW_RING_HDR "${_tw_sdk_root}/utils/SerialRingTypeConfigJson.h")
  set(TW_EMBED_SCRIPT "${_tw_sdk_root}/cmake/EmbedSerialRingTypeJson.cmake")
  if(EXISTS "${TW_RING_JSON}" AND EXISTS "${TW_EMBED_SCRIPT}")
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
  endif()

  find_package(Boost REQUIRED COMPONENTS system)
  find_package(Threads REQUIRED)
  find_package(OpenSSL REQUIRED)

  set(TANWAY_ROS_SDK_MODE "SOURCE_EMBED")
  # Internal headers only. Do not add sdk/public — it duplicates LidarType /
  # UserPoint / Exception from include/common.h and include/ILidarDevice.h.
  set(TANWAY_LIDAR_INCLUDE_DIR "${_tw_sdk_root}/include")
  message(STATUS
    "ROS wrapper SDK mode: SOURCE_EMBED (SDK .cpp compiled into the node)")
endif()

# ---------------------------------------------------------------------------
# Link helpers
# ---------------------------------------------------------------------------
function(tanway_ros_link_sdk target_name)
  target_include_directories(${target_name} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${TANWAY_LIDAR_INCLUDE_DIR})

  if(TANWAY_ROS_SDK_MODE STREQUAL "SOURCE_EMBED")
    # Humble rclcpp is built against system spdlog 1.9 + libfmt 8.
    # sdk/thirdparty/spdlog 1.15 ships its own fmt and must not shadow
    # /usr/include/spdlog, or the first log call aborts with
    # "free(): invalid pointer".
    set(_tw_embed_includes ${TANWAY_SDK_EMBED_INCLUDE_DIRS})
    if("$ENV{ROS_DISTRO}" STREQUAL "humble")
      list(REMOVE_ITEM _tw_embed_includes "${_tw_sdk_root}/thirdparty/spdlog/include")
      target_compile_definitions(${target_name} PRIVATE SPDLOG_FMT_EXTERNAL)
      find_package(fmt REQUIRED)
      target_link_libraries(${target_name} fmt::fmt)
      message(STATUS
        "Humble: ${target_name} uses system spdlog + libfmt (SPDLOG_FMT_EXTERNAL)")
    endif()
    target_sources(${target_name} PRIVATE ${TANWAY_SDK_EMBED_SOURCES})
    target_include_directories(${target_name} PRIVATE
      ${_tw_embed_includes}
      ${Boost_INCLUDE_DIRS})
    target_compile_definitions(${target_name} PRIVATE
      BOOST_ERROR_CODE_HEADER_ONLY
      BOOST_SYSTEM_NO_DEPRECATED
      TANWAY_SDK_SOURCE_EMBED
      "TW_SDK_CONFIG_DIR=\"${_tw_sdk_root}/config\"")
    if(TANWAY_SDK_EMBED_ALGO_FROM_SOURCE)
      target_compile_definitions(${target_name} PRIVATE TANWAY_ALGO_CREATE_IN_SDK)
    endif()
    set_property(TARGET ${target_name} PROPERTY CXX_STANDARD 17)
    set_property(TARGET ${target_name} PROPERTY CXX_STANDARD_REQUIRED ON)
    if(TARGET embed_serial_ring_type_json)
      add_dependencies(${target_name} embed_serial_ring_type_json)
    endif()
    target_link_libraries(${target_name}
      Threads::Threads
      ${Boost_LIBRARIES}
      OpenSSL::SSL
      OpenSSL::Crypto
      ${CMAKE_DL_LIBS})
    if(TANWAY_SDK_EMBED_ALGO_LIB)
      target_link_libraries(${target_name} ${TANWAY_SDK_EMBED_ALGO_LIB})
    endif()
    return()
  endif()

  target_link_libraries(${target_name} tanway_lidar)
  if(TANWAY_ROS_SDK_MODE STREQUAL "PREBUILT")
    set_property(TARGET ${target_name} APPEND PROPERTY
      BUILD_RPATH "${TANWAY_LIDAR_SDK}/lib")
    set_property(TARGET ${target_name} APPEND PROPERTY
      INSTALL_RPATH "${TANWAY_LIDAR_SDK}/lib")
    if(CATKIN_DEVEL_PREFIX)
      set_property(TARGET ${target_name} APPEND PROPERTY
        BUILD_RPATH "${CATKIN_DEVEL_PREFIX}/lib")
    endif()
  endif()
endfunction()

function(tanway_ros_stage_prebuilt_sdk)
  if(NOT TANWAY_ROS_SDK_MODE STREQUAL "PREBUILT")
    return()
  endif()
  file(GLOB _tw_sos "${TANWAY_LIDAR_SDK}/lib/libtanway_lidar.so*")
  if(NOT _tw_sos)
    return()
  endif()
  if(CATKIN_DEVEL_PREFIX)
    file(COPY ${_tw_sos} DESTINATION "${CATKIN_DEVEL_PREFIX}/lib")
    message(STATUS "Staged libtanway_lidar into ${CATKIN_DEVEL_PREFIX}/lib")
  endif()
  if(DEFINED CATKIN_PACKAGE_LIB_DESTINATION)
    install(FILES ${_tw_sos}
      DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
  endif()
endfunction()

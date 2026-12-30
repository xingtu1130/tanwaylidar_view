/************************************************
 *  Copyright (C) 2020 Tanway Technology Co., Ltd
 *  License:　BSD 3-Clause License
 *
 *  Created on: 16-01-2021
 *  Edited on: 15-03-2022
 *  Author: LN

 *  Node for Tanway 3D LIDARs
**************************************************/

#include "LidarObserver.h"
#include "PointCloudUtils.h"
#ifdef TANWAY_SDK_SOURCE_EMBED
#include "ILidarAlgo.h"
#include "../sdk/public/OtaServer.h"
#endif
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace tanway;

// 嵌入 SDK Demo。可以同时打开多个，按下面的顺序执行。
// 独立程序只有 run_demo，按 lidar_config.json 里的 lidar_type 选择同一套入口。
// #define LIDAR_API_DEMO_COMMON
// #define LIDAR_API_DEMO_S24
// #define LIDAR_API_DEMO_S360
// #define LIDAR_API_DEMO_TW360
// #define LIDAR_API_DEMO_SCOPE128
// #define LIDAR_API_DEMO_SCOPEX
// #define SCOPE_LIDAR_OTA_SERVER

#if defined(LIDAR_API_DEMO) && !defined(LIDAR_API_DEMO_COMMON)
#define LIDAR_API_DEMO_COMMON
#endif
#if defined(LIDAR_SCOPE_OTA_DEMO) && !defined(LIDAR_API_DEMO_SCOPE128)
#define LIDAR_API_DEMO_SCOPE128
#endif

#if defined(LIDAR_API_DEMO_COMMON) || defined(LIDAR_API_DEMO_S24) || \
  defined(LIDAR_API_DEMO_S360) || defined(LIDAR_API_DEMO_TW360) || \
  defined(LIDAR_API_DEMO_SCOPE128) || defined(LIDAR_API_DEMO_SCOPEX)
#include "Demo_UseSDK_Common.h"
#endif

#ifndef TANWAY_ROS_VERSION
#define TANWAY_ROS_VERSION "unknown"
#endif
#ifndef TANWAY_ROS_VERSION_DATE
#define TANWAY_ROS_VERSION_DATE ""
#endif

int main(int argc, char **argv) {
  LaunchConfig launchConfig;
  std::string rosSDKVervion =
      std::string("Version ") + TANWAY_ROS_VERSION + ", " + TANWAY_ROS_VERSION_DATE + ".";

#if USE_FOR_ROS
  ros::init(argc, argv, "tanwaylidarview");
  ros::NodeHandle nh;
  // ros::Rate r(20);

  ros::NodeHandle nh_private("~");
  launchConfig.ReadLaunchParams(nh_private);
  launchConfig.m_rosSDKVervion = rosSDKVervion;
  ROS_INFO("Tanway LiDAR viewer for ROS1");
  ROS_INFO_STREAM(rosSDKVervion);
  ROS_INFO_STREAM("SDK Version " << ILidarDevice::VersionNumber());
  ROS_INFO("View in rviz");

  LidarObserver lidarObserver(&nh, launchConfig);
  if (launchConfig.m_startLog) {
    const std::string log_file = launchConfig.m_logFileName.empty() ? "tw_log.log" : launchConfig.m_logFileName;
    ILidarDevice::InitLog(launchConfig.m_logLevel, log_file,
                          launchConfig.m_logSize, launchConfig.m_logNumber);
    ROS_INFO("SDK log file: %s", log_file.c_str());
  } else {
    ROS_INFO("SDK file log not started (StartLog=false)");
  }
#elif USE_FOR_ROS2
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("tanwaylidarview2");
  // 读取Launch配置文件

  launchConfig.ReadLaunchParams(node);

  RCLCPP_INFO(node->get_logger(), "Tanway LiDAR viewer for ROS2.\n");
  RCLCPP_INFO_STREAM(node->get_logger(), rosSDKVervion);
  RCLCPP_INFO_STREAM(node->get_logger(), "SDK Version " << ILidarDevice::VersionNumber());
  RCLCPP_INFO(node->get_logger(), "View in rviz2.\n");

  LidarObserver lidarObserver(&node, launchConfig);
  if (launchConfig.m_startLog) {
    const std::string log_file = launchConfig.m_logFileName.empty() ? "tw_log.log" : launchConfig.m_logFileName;
    ILidarDevice::InitLog(launchConfig.m_logLevel, log_file,
                          launchConfig.m_logSize, launchConfig.m_logNumber);
    RCLCPP_INFO(node->get_logger(), "SDK log file: %s", log_file.c_str());
  }
#endif

  std::unique_ptr<ILidarDevice> lidar;

  // 记录参数信息
  std::vector<std::string> param_names;
#if USE_FOR_ROS
  LogAllParameters(nh_private);
#elif USE_FOR_ROS2
  LogAllParameters(node);
#endif

  if (!launchConfig.m_configDirectory.empty() && !ILidarDevice::SetConfigDirectory(launchConfig.m_configDirectory)) {
#if USE_FOR_ROS
    ROS_ERROR("SetConfigDirectory failed: %s",
              launchConfig.m_configDirectory.c_str());
#elif USE_FOR_ROS2
    RCLCPP_ERROR(node->get_logger(), "SetConfigDirectory failed: %s",
                 launchConfig.m_configDirectory.c_str());
#endif
    return 1;
  }

  // on-line
  if ("on-line" == launchConfig.m_connectType) {
    lidar = ILidarDevice::Create(launchConfig.m_lidarHost, launchConfig.m_localHost, launchConfig.m_localPointCloudPort, launchConfig.m_localDIFPort, &lidarObserver, (LidarType)(launchConfig.m_lidarType), false, 0, launchConfig.m_localIMUPort);
  }
  // off-line
  else {
    lidar = ILidarDevice::Create(launchConfig.m_filePath, launchConfig.m_lidarHost, launchConfig.m_localPointCloudPort, launchConfig.m_localDIFPort, &lidarObserver, (LidarType)(launchConfig.m_lidarType), true, 0, launchConfig.m_localIMUPort);
  }

  auto algo = ILidarAlgo::Create((LidarType)launchConfig.m_lidarType,
                                 AlgoTablePathFromConfigDirectory(launchConfig.m_configDirectory));

  ConfigureLidar(lidar, launchConfig, algo);
  if (!SetupSerialPortConfig(lidar, launchConfig)) {
#if USE_FOR_ROS
    ROS_ERROR("SetupSerialPortConfig failed, exit.");
#elif USE_FOR_ROS2
    RCLCPP_ERROR(node->get_logger(), "SetupSerialPortConfig failed, exit.");
#endif
    return 1;
  }
  if (!lidar->Start()) {
#if USE_FOR_ROS
    ROS_ERROR("Lidar Start failed, exit.");
#elif USE_FOR_ROS2
    RCLCPP_ERROR(node->get_logger(), "Lidar Start failed, exit.");
#endif
    return 1;
  }

#if defined(TANWAY_SDK_SOURCE_EMBED) && defined(SCOPE_LIDAR_OTA_SERVER)
  std::unique_ptr<OtaServer> ota = std::make_unique<OtaServer>(*lidar);
  if (!ota->Start()) {
#if USE_FOR_ROS
    ROS_ERROR("OtaServer start failed");
#elif USE_FOR_ROS2
    RCLCPP_ERROR(node->get_logger(), "OtaServer start failed");
#endif
  } else {
#if USE_FOR_ROS
    ROS_INFO("OtaServer listening on 127.0.0.1:5300");
#elif USE_FOR_ROS2
    RCLCPP_INFO(node->get_logger(), "OtaServer listening on 127.0.0.1:5300");
#endif
  }
#endif

#if defined(LIDAR_API_DEMO_COMMON)
  RunCommonDemo(*lidar);
#endif
#if defined(LIDAR_API_DEMO_S24)
  RunS24Demo(*lidar);
#endif
#if defined(LIDAR_API_DEMO_S360)
  RunS360Demo(*lidar);
#endif
#if defined(LIDAR_API_DEMO_TW360)
  RunTW360Demo(*lidar);
#endif
#if defined(LIDAR_API_DEMO_SCOPE128)
  RunScope128Demo(*lidar);
#endif
#if defined(LIDAR_API_DEMO_SCOPEX)
  RunScopeXDemo(*lidar);
#endif


#if USE_FOR_ROS
  while (ros::ok())
#elif USE_FOR_ROS2
  while (rclcpp::ok())
#endif
  {
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }

#if defined(TANWAY_SDK_SOURCE_EMBED) && defined(SCOPE_LIDAR_OTA_SERVER)
  ota.reset();
#endif
  lidar->Stop();
  return 0;
}

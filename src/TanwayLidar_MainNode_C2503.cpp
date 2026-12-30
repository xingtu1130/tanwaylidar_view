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
#endif

#include <thread>
#include <string>
#include <iomanip>

#ifndef DISABLE_PCL_ROS
#include "PointCloudMerger.h"
#endif

using namespace tanway;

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
  ROS_INFO("Tanway LiDAR viewer for ROS1");
  ROS_INFO_STREAM(rosSDKVervion);
  ROS_INFO("View in rviz");

  PointCloudMerger lidarObserver(&nh, launchConfig);
  if (launchConfig.m_startLog) {
    const std::string log_file = launchConfig.m_logFileName.empty() ? "tw_log.log" : launchConfig.m_logFileName;
    ILidarDevice::InitLog(launchConfig.m_logLevel, log_file,
                          launchConfig.m_logSize, launchConfig.m_logNumber);
    ROS_INFO("SDK log file: %s", log_file.c_str());
  }
#elif USE_FOR_ROS2
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("tanwaylidarview2");
  // 读取Launch配置文件

  launchConfig.ReadLaunchParams(node);

  RCLCPP_INFO(node->get_logger(), "Tanway LiDAR viewer for ROS2.\n");
  RCLCPP_INFO_STREAM(node->get_logger(), rosSDKVervion);
  RCLCPP_INFO(node->get_logger(), "View in rviz2.\n");

  PointCloudMerger lidarObserver(&node, launchConfig);
  if (launchConfig.m_startLog) {
    const std::string log_file = launchConfig.m_logFileName.empty() ? "tw_log.log" : launchConfig.m_logFileName;
    ILidarDevice::InitLog(launchConfig.m_logLevel, log_file,
                          launchConfig.m_logSize, launchConfig.m_logNumber);
    RCLCPP_INFO(node->get_logger(), "SDK log file: %s", log_file.c_str());
  }
#endif

  // LidarObserver lidarObserver_2;
  std::unique_ptr<ILidarDevice> lidar;
  std::unique_ptr<ILidarDevice> lidar_2;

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
    lidar_2 = ILidarDevice::Create(launchConfig.m_lidarHost, launchConfig.m_localHost, launchConfig.m_localPointCloudPort_2, launchConfig.m_localDIFPort_2, &lidarObserver, (LidarType)(launchConfig.m_lidarType), false, 1, launchConfig.m_localIMUPort);

  }
  // off-line
  else {
    lidar = ILidarDevice::Create(launchConfig.m_filePath, launchConfig.m_lidarHost, launchConfig.m_localPointCloudPort, launchConfig.m_localDIFPort, &lidarObserver, (LidarType)(launchConfig.m_lidarType), true, 0, launchConfig.m_localIMUPort);
    lidar_2 = ILidarDevice::Create(launchConfig.m_filePath, launchConfig.m_lidarHost, launchConfig.m_localPointCloudPort_2, launchConfig.m_localDIFPort_2, &lidarObserver, (LidarType)(launchConfig.m_lidarType), true, 1, launchConfig.m_localIMUPort);
  }

  const std::string algoTable =
      AlgoTablePathFromConfigDirectory(launchConfig.m_configDirectory);
  auto algo = ILidarAlgo::Create((LidarType)launchConfig.m_lidarType, algoTable);
  auto algo_2 = ILidarAlgo::Create((LidarType)launchConfig.m_lidarType, algoTable);

  ConfigureLidar(lidar, launchConfig, algo);
  ConfigureLidar(lidar_2, launchConfig, algo_2);
  if (!SetupSerialPortConfig(lidar, launchConfig) || !SetupSerialPortConfig(lidar_2, launchConfig)) {
#if USE_FOR_ROS
    ROS_ERROR("SetupSerialPortConfig failed, exit.");
#elif USE_FOR_ROS2
    RCLCPP_ERROR(node->get_logger(), "SetupSerialPortConfig failed, exit.");
#endif
    return 1;
  }
  if (!lidar->Start() || !lidar_2->Start()) {
#if USE_FOR_ROS
    ROS_ERROR("Lidar Start failed, exit.");
#elif USE_FOR_ROS2
    RCLCPP_ERROR(node->get_logger(), "Lidar Start failed, exit.");
#endif
    return 1;
  }

  // 查询当前生效的算法
  auto algorithms = algo->GetCurrentAlgorithms();
  for (const auto &item : algorithms) {
#if USE_FOR_ROS
    ROS_INFO("algorithms ID: %d , name: %s", item.first, item.second.c_str());
#elif USE_FOR_ROS2
    RCLCPP_INFO(rclcpp::get_logger("tanwaylidar_view"),
                "algorithms ID: %d , name: %s", item.first,
                item.second.c_str());
#endif
  }

#if USE_FOR_ROS
  while (ros::ok())
#elif USE_FOR_ROS2
  while (rclcpp::ok())
#endif
  {
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }

  return 0;
}

#ifndef POINTCLOUD_UTILS_H
#define POINTCLOUD_UTILS_H
#ifdef USE_FOR_ROS
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <sensor_msgs/PointCloud2.h>
#elif defined(USE_FOR_ROS2)
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#endif
#include "ILidarDevice.h"
#include "LaunchConfig.h"
namespace tanway {

#ifdef USE_FOR_ROS
void ConvertToPointCloud2(const UserPointCloud &cloud,
                          sensor_msgs::PointCloud2 &ros_cloud,
                          int lidarType = 21, bool is_rawPointTimeSec = false);
#elif defined(USE_FOR_ROS2)
void ConvertToPointCloud2(const UserPointCloud &cloud,
                          sensor_msgs::msg::PointCloud2 &ros_cloud,
                          int lidarType = 21, bool is_rawPointTimeSec = false);
#endif

void ConfigureLidar(const std::unique_ptr<ILidarDevice> &lidar,
                    const LaunchConfig &launchConfig,
                    const std::unique_ptr<ILidarAlgo> &algo);

// ConfigDirectory is a directory; libalgo.a Create still needs the json file path.
std::string AlgoTablePathFromConfigDirectory(const std::string &dir);

bool SetupSerialPortConfig(const std::unique_ptr<ILidarDevice> &lidar,
                           const LaunchConfig &launchConfig);

void LogAllParameters(
#ifdef USE_FOR_ROS
  ros::NodeHandle &nh_private
#elif USE_FOR_ROS2
  rclcpp::Node::SharedPtr node
#endif
);

} // namespace tanway
#endif // POINTCLOUD_UTILS_H

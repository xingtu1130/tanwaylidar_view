#include "LidarObserver.h"
#include "DiagnosticMap.h"
#include "PointCloudUtils.h"
#include <cstring>
namespace tanway {
LidarObserver::LidarObserver(void *node, LaunchConfig &config) :
  m_launchConfig(config) {
#ifdef USE_FOR_ROS
  auto nh = static_cast<ros::NodeHandle *>(node);
  m_rosPublisher = nh->advertise<sensor_msgs::PointCloud2>(m_launchConfig.m_topic, 100);
  m_rosIMUPublisher = nh->advertise<sensor_msgs::Imu>(m_launchConfig.m_imuTopic, 100);
  m_rosDIFPublisher = nh->advertise<tanwaylidar_view::DIFString>(m_launchConfig.m_difTopic, 100);
  m_rosUDPPublisher = nh->advertise<tanwaylidar_view::UDPPackage>(m_launchConfig.m_udpTopic, 100);
#elif USE_FOR_ROS2
  auto node_ = *static_cast<rclcpp::Node::SharedPtr *>(node);
  m_rosPublisher = node_->create_publisher<sensor_msgs::msg::PointCloud2>(m_launchConfig.m_topic, 1);
  m_rosIMUPublisher = node_->create_publisher<sensor_msgs::msg::Imu>(m_launchConfig.m_imuTopic, 1);
  m_rosDIFPublisher = node_->create_publisher<tanwaylidar_view::msg::DIFString>(m_launchConfig.m_difTopic, 10);
#endif
}

void LidarObserver::OnPointCloud(const LidarInfo &lidarInfo, const UserPointCloud &pointCloud) {
#ifdef USE_FOR_ROS
  sensor_msgs::PointCloud2 rosPointCloud;
  ConvertToPointCloud2(pointCloud, rosPointCloud, lidarInfo.lidarType, m_launchConfig.m_usePointTimeSec);
  m_rosPublisher.publish(rosPointCloud);

#elif USE_FOR_ROS2
  sensor_msgs::msg::PointCloud2 rosPointCloud;
  ConvertToPointCloud2(pointCloud, rosPointCloud, lidarInfo.lidarType, m_launchConfig.m_usePointTimeSec);
  m_rosPublisher->publish(rosPointCloud);
#endif
}
void LidarObserver::OnIMU(const LidarInfo &lidarInfo, const IMUData &imu) {
/*
 *Avoid directly operating the UI in the callback function.
 */
#if USE_FOR_ROS
  sensor_msgs::Imu imu_data;
#elif USE_FOR_ROS2
  sensor_msgs::msg::Imu imu_data;
#endif

  uint64_t sec = imu.stamp / 1000000;
  uint64_t nsec = (imu.stamp % 1000000) * 1000;
  imu_data.header.frame_id = imu.frame_id;

  imu_data.linear_acceleration.x = imu.linear_acceleration[0];
  imu_data.linear_acceleration.y = imu.linear_acceleration[1];
  imu_data.linear_acceleration.z = imu.linear_acceleration[2];

  imu_data.angular_velocity.x = imu.angular_velocity[0];
  imu_data.angular_velocity.y = imu.angular_velocity[1];
  imu_data.angular_velocity.z = imu.angular_velocity[2];

  // std::cout << "IMU data callback:" << std::endl
  // 	<< "  Angular velocity [rad/s]: "
  // 	<< "X: " << std::fixed << std::setprecision(6)
  // 	<< imu.angular_velocity[0] << ", Y: " << std::fixed
  // 	<< std::setprecision(6) << imu.angular_velocity[1]
  // 	<< ", Z: " << std::fixed << std::setprecision(6)
  // 	<< imu.angular_velocity[2] << std::endl
  // 	<< "  Linear acceleration [g]: "
  // 	<< "X: " << std::fixed << std::setprecision(6)
  // 	<< imu.linear_acceleration[0] << ", Y: " << std::fixed
  // 	<< std::setprecision(6) << imu.linear_acceleration[1]
  // 	<< ", Z: " << std::fixed << std::setprecision(6)
  // 	<< imu.linear_acceleration[2] << std::endl;

#if USE_FOR_ROS
  imu_data.header.stamp = ros::Time(sec, nsec);
  m_rosIMUPublisher.publish(imu_data); // Publish IMU
#elif USE_FOR_ROS2
  imu_data.header.stamp.sec = sec;
  imu_data.header.stamp.nanosec = nsec;
  m_rosIMUPublisher->publish(imu_data); // Publish IMU
#endif
}
void LidarObserver::OnException(const LidarInfo &lidarInfo, const Exception &e) {
  /*
   *This callback function is called when the SDK sends a tip or raises an exception problem.
   *Use another thread to respond to the exception to avoid time-consuming operations.
   */
  if (e.GetErrorCode() > 0) {
#if USE_FOR_ROS
    ROS_ERROR("[Error Code]: %d -> %s", static_cast<int>(e.GetErrorCode()),
              e.ToString().c_str());
#elif USE_FOR_ROS2
    RCLCPP_ERROR(rclcpp::get_logger("tanwaylidar_view"),
                 "[Error Code]: %d -> %s",
                 static_cast<int>(e.GetErrorCode()), e.ToString().c_str());
#endif
  }
  if (e.GetTipsCode() > 0) {
#if USE_FOR_ROS
    ROS_INFO("[Tips Code]: %d -> %s", static_cast<int>(e.GetTipsCode()),
             e.ToString().c_str());
#elif USE_FOR_ROS2
    RCLCPP_INFO(rclcpp::get_logger("tanwaylidar_view"),
                "[Tips Code]: %d -> %s",
                static_cast<int>(e.GetTipsCode()), e.ToString().c_str());
#endif
  }
}
void LidarObserver::OnDeviceInfoFrame(const LidarInfo &lidarInfo, const DeviceInfoFrame &deviceInfoFrame) {
/*
 *Avoid directly operating the UI in the callback function.
 */
#if USE_FOR_ROS || USE_FOR_ROS2
  const size_t difLen =
    DiagnosticMaps::IsS360SerialLidarType(static_cast<int>(lidarInfo.lidarType)) ? 106 : 1024;
  std::string dif_value((char *)deviceInfoFrame.privateData, difLen);

#if USE_FOR_ROS
  tanwaylidar_view::DIFString dif_msg;
#elif USE_FOR_ROS2
  tanwaylidar_view::msg::DIFString dif_msg;
#endif
  dif_msg.dif_packet = dif_value;
  dif_msg.diag_profile = DiagnosticMaps::DiagProfileFromLidarType(
    static_cast<int>(lidarInfo.lidarType));
  const int diagCount =
    DiagnosticMaps::DiagCountFromProfile(dif_msg.diag_profile);
  dif_msg.diag_count = static_cast<uint8_t>(diagCount);
  dif_msg.diag_status.resize(diagCount);
  dif_msg.diag_values.resize(diagCount);
  for (int i = 0; i < diagCount; ++i) {
    dif_msg.diag_status[i] = deviceInfoFrame.diagStatus[i];
    dif_msg.diag_values[i] = deviceInfoFrame.diagValue[i];
  }
  dif_msg.header.frame_id = m_launchConfig.m_frameID;
#if USE_FOR_ROS
  dif_msg.header.stamp = ros::Time::now();
  m_rosDIFPublisher.publish(dif_msg);
#elif USE_FOR_ROS2
  dif_msg.header.stamp = rclcpp::Clock().now();
  m_rosDIFPublisher->publish(dif_msg);
#endif
  /*
      [NOTE] Obtain the index and value of the diagnostic data.
      deviceInfoFrame.diagStatus[i] > 0 indicates that the diagnostic code is in an error state
  */
  // for (int i = 63; i >= 0; i--) {

  // 	if (deviceInfoFrame.diagStatus[i] > 0)
  // 		SPDLOG_INFO("Diagnostic message index: {:02d}, Value: {:.2f}", i, deviceInfoFrame.diagValue[i]);
  // }
#endif
}
#ifdef __linux__
void LidarObserver::OnRawPacket(const UDPPackage::Ptr &udp) {
/*
 *Avoid directly operating the UI in the callback function.
 */
#if USE_FOR_ROS
  tanwaylidar_view::UDPPackage msg;
  msg.m_length = udp->m_length;
  msg.m_szData.resize(udp->m_length);
  memcpy(msg.m_szData.data(), udp->m_szData, udp->m_length);
  msg.framed = udp->framed;
  msg.frameIndex = udp->frameIndex;
  msg.t_sec = udp->t_sec;
  msg.t_usec = udp->t_usec;

  m_rosUDPPublisher.publish(msg);
#endif
}
#endif
} // namespace tanway
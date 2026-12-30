#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>

#include "LidarObserver.h"
#include "PointCloudUtils.h"

namespace tanway {
class PointCloudMerger : public LidarObserver {
private:
  std::mutex m_dataMutex;
  UserPointCloud m_mergedCloud;
  std::atomic<uint64_t> m_stampPrevious{0};
  const uint64_t m_timeDiffMs = 95;

  void AddPointCloud(const UserPointCloud &cloud) {
    m_stampPrevious = cloud.header.stamp;
    m_mergedCloud.header = cloud.header;
    m_mergedCloud.points.insert(m_mergedCloud.points.end(),
                                cloud.points.begin(), cloud.points.end());
  }
  void PublishPointCloud() {
#ifdef USE_FOR_ROS
    sensor_msgs::PointCloud2 rosPointCloud;
    ConvertToPointCloud2(m_mergedCloud, rosPointCloud);
    rosPointCloud.header.stamp = ros::Time::now();
    rosPointCloud.header.frame_id = m_launchConfig.m_frameID;
    m_rosPublisher.publish(rosPointCloud);

#elif USE_FOR_ROS2
    sensor_msgs::msg::PointCloud2 rosPointCloud;
    ConvertToPointCloud2(m_mergedCloud, rosPointCloud);
    rosPointCloud.header.stamp = rclcpp::Time();
    rosPointCloud.header.frame_id = m_launchConfig.m_frameID;
    m_rosPublisher->publish(rosPointCloud);

#endif
    m_mergedCloud.clear();
  }

public:
  using LidarObserver::LidarObserver;

  void OnPointCloud(const LidarInfo &lidarInfo,
                    const UserPointCloud &cloud) override {
    (void)lidarInfo;
    std::lock_guard<std::mutex> data_lock(m_dataMutex);
    if (m_mergedCloud.points.empty()) {
      AddPointCloud(cloud);
      return;
    }

    uint64_t stamp_now = cloud.header.stamp;
    uint64_t time_diff = static_cast<uint64_t>(std::llabs(static_cast<long long>(stamp_now - m_stampPrevious.load())) / 1000);

    if (time_diff < m_timeDiffMs) {
      m_mergedCloud.points.insert(m_mergedCloud.points.end(),
                                  cloud.points.begin(), cloud.points.end());
      PublishPointCloud();
    } else {
      PublishPointCloud();
      AddPointCloud(cloud);
    }
  }
};
} // namespace tanway

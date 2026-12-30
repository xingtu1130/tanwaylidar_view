#include "PointCloudUtils.h"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>
#ifdef USE_FOR_ROS2
#include <pcl_conversions/pcl_conversions.h>
#endif
namespace tanway {

#ifdef USE_FOR_ROS
#define TW_WRAP_ERROR(...) ROS_ERROR(__VA_ARGS__)
#define TW_WRAP_INFO(...) ROS_INFO(__VA_ARGS__)
#elif defined(USE_FOR_ROS2)
#define TW_WRAP_ERROR(...) \
  RCLCPP_ERROR(rclcpp::get_logger("tanwaylidar_view"), __VA_ARGS__)
#define TW_WRAP_INFO(...) \
  RCLCPP_INFO(rclcpp::get_logger("tanwaylidar_view"), __VA_ARGS__)
#endif

#ifdef USE_FOR_ROS
using RosPointCloud2 = sensor_msgs::PointCloud2;
#elif defined(USE_FOR_ROS2)
using RosPointCloud2 = sensor_msgs::msg::PointCloud2;
#endif 

#ifdef USE_FOR_ROS2
void ConvertToPointCloud2(const UserPointCloud &cloud,
                          RosPointCloud2 &ros_cloud,
                          int lidarType,
                          bool is_rawPointTimeSec) {
  (void)lidarType;
  (void)is_rawPointTimeSec;
  // 字段和内存布局跟库里注册的 UserPoint 走，不在这里另排一套。
  pcl::toROSMsg(cloud, ros_cloud);
}
#elif defined(USE_FOR_ROS)
void ConvertToPointCloud2(const UserPointCloud &cloud,
                          RosPointCloud2 &ros_cloud,
                          int lidarType,
                          bool is_rawPointTimeSec) {
  (void)lidarType;
  ros_cloud.header.stamp =
    ros::Time(cloud.header.stamp / 1000000, cloud.header.stamp % 1000000 * 1000);
  ros_cloud.header.frame_id = cloud.header.frame_id;
  ros_cloud.height = 1;
  ros_cloud.width = static_cast<uint32_t>(cloud.size());
  ros_cloud.is_bigendian = false;
  ros_cloud.is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(ros_cloud);
  std::vector<sensor_msgs::PointField> fields;
  auto addField = [&fields](const std::string &name, uint8_t datatype, uint32_t offset) {
    sensor_msgs::PointField field;
    field.name = name;
    field.datatype = datatype;
    field.offset = offset;
    field.count = 1;
    fields.push_back(field);
  };

  addField("x", sensor_msgs::PointField::FLOAT32, 0);
  addField("y", sensor_msgs::PointField::FLOAT32, 4);
  addField("z", sensor_msgs::PointField::FLOAT32, 8);

#ifdef POINT_TYPE_XYZIRT
  addField("intensity", sensor_msgs::PointField::FLOAT32, 12);
  addField("ring", sensor_msgs::PointField::UINT16, 16);
  addField("time", sensor_msgs::PointField::FLOAT32, 20);
  ros_cloud.fields = fields;
  ros_cloud.point_step = 24;
#elif defined(POINT_TYPE_XYZIORT)
  addField("intensity", sensor_msgs::PointField::UINT16, 12);
  addField("offset_time", sensor_msgs::PointField::UINT32, 16);
  addField("ring", sensor_msgs::PointField::UINT8, 20);
  addField("tag", sensor_msgs::PointField::UINT8, 21);
  ros_cloud.fields = fields;
  ros_cloud.point_step = 22;
#else
  addField("intensity", sensor_msgs::PointField::FLOAT32, 12);
  addField("channel", sensor_msgs::PointField::INT32, 16);
  addField("angle", sensor_msgs::PointField::FLOAT32, 20);
  addField("echo", sensor_msgs::PointField::INT32, 24);
  addField("block", sensor_msgs::PointField::INT32, 28);
  addField("t_sec", sensor_msgs::PointField::UINT32, 32);
  addField("t_usec", sensor_msgs::PointField::UINT32, 36);
  addField("time", sensor_msgs::PointField::FLOAT32, 40);
  ros_cloud.fields = fields;
  ros_cloud.point_step = 44;
#endif

  ros_cloud.row_step = ros_cloud.width * ros_cloud.point_step;
  modifier.resize(cloud.size());

  uint8_t *dst_data = ros_cloud.data.data();

  for (size_t i = 0; i < static_cast<size_t>(cloud.size()); ++i) {
    const auto &src = cloud.points[i];
    uint8_t *dst_ptr = dst_data + i * ros_cloud.point_step;

    float x = static_cast<float>(src.x);
    float y = static_cast<float>(src.y);
    float z = static_cast<float>(src.z);
    memcpy(dst_ptr + 0, &x, sizeof(float));
    memcpy(dst_ptr + 4, &y, sizeof(float));
    memcpy(dst_ptr + 8, &z, sizeof(float));

#ifdef POINT_TYPE_XYZIRT
    float intensity = static_cast<float>(src.intensity);
    uint16_t ring = static_cast<uint16_t>(src.channel);
    float time = static_cast<float>(src.time);
    memcpy(dst_ptr + 12, &intensity, sizeof(float));
    memcpy(dst_ptr + 16, &ring, sizeof(uint16_t));
    memcpy(dst_ptr + 20, &time, sizeof(float));
#elif defined(POINT_TYPE_XYZIORT)
    uint16_t intensity = static_cast<uint16_t>(src.intensity);
    uint32_t offset_time = static_cast<uint32_t>((is_rawPointTimeSec) ? src.time * 1000000000 : src.time * 1000);
    uint8_t ring = static_cast<uint8_t>(src.channel);
    uint8_t tag = static_cast<uint8_t>(src.confidence);
    memcpy(dst_ptr + 12, &intensity, sizeof(uint16_t));
    memcpy(dst_ptr + 16, &offset_time, sizeof(uint32_t));
    memcpy(dst_ptr + 20, &ring, sizeof(uint8_t));
    memcpy(dst_ptr + 21, &tag, sizeof(uint8_t));
#else
    (void)is_rawPointTimeSec;
    float intensity = static_cast<float>(src.intensity);
    int32_t channel = src.channel;
    float angle = static_cast<float>(src.angle);
    int32_t echo = src.echo;
    int32_t block = src.block;
    uint32_t t_sec = src.t_sec;
    uint32_t t_usec = src.t_usec;
    float time = src.time;
    memcpy(dst_ptr + 12, &intensity, sizeof(float));
    memcpy(dst_ptr + 16, &channel, sizeof(int32_t));
    memcpy(dst_ptr + 20, &angle, sizeof(float));
    memcpy(dst_ptr + 24, &echo, sizeof(int32_t));
    memcpy(dst_ptr + 28, &block, sizeof(int32_t));
    memcpy(dst_ptr + 32, &t_sec, sizeof(uint32_t));
    memcpy(dst_ptr + 36, &t_usec, sizeof(uint32_t));
    memcpy(dst_ptr + 40, &time, sizeof(float));
#endif
  }
}
#endif

std::string AlgoTablePathFromConfigDirectory(const std::string &dir) {
  if (dir.empty()) {
    return "";
  }
  const char last = dir.back();
  if (last == '/' || last == '\\') {
    return dir + "algo_table.json";
  }
  return dir + "/algo_table.json";
}

void ConfigureLidar(const std::unique_ptr<ILidarDevice> &lidar,
                    const LaunchConfig &launchConfig,
                    const std::unique_ptr<ILidarAlgo> &algo) {
  lidar->SetLidarAlgo(algo.get());

  lidar->SetFrameID(launchConfig.m_frameID);

  lidar->SetCoreHorAngleOffset(launchConfig.m_coreHorAngleOffsetL, launchConfig.m_coreHorAngleOffsetR);
  lidar->SetCoreVerAngleOffset(launchConfig.m_coreVerAngleOffsetL, launchConfig.m_coreVerAngleOffsetR);

  lidar->SetMirrorHorAngleOffset(launchConfig.m_mirrorHorAngleOffsetA, launchConfig.m_mirrorHorAngleOffsetB, launchConfig.m_mirrorHorAngleOffsetC);
  lidar->SetMirrorVerAngleOffset(launchConfig.m_mirrorVerAngleOffsetA, launchConfig.m_mirrorVerAngleOffsetB, launchConfig.m_mirrorVerAngleOffsetC);

  // 把时间戳类型写到成员变量
  lidar->SetTimeStampType(launchConfig.m_timeStamp);
  lidar->SetLidarTime(launchConfig.m_useLidarTime);

  // 把时间戳单位选项写到成员变量
  lidar->SetPointTimeSec(launchConfig.m_usePointTimeSec);

  lidar->SetUdpROSmsg(launchConfig.m_useUdpROSmsg);

  lidar->SetVerticalSampleInterval(launchConfig.m_verticalSampleInterval);

  lidar->SetGToMs2(launchConfig.m_calGToMs2);

  lidar->SetFrameSplit(launchConfig.m_cycleCountFrameSplit);
  lidar->SetTimeWindowMode(launchConfig.m_useTimeWindow);
  lidar->SetDistanceRange(launchConfig.m_distanceMin, launchConfig.m_distanceMax);

  lidar->SetRosSDKVersion(launchConfig.m_rosSDKVervion);
  lidar->SetLogLevel(launchConfig.m_logLevel);
}

namespace {

std::string DefaultSerialControlPort() {
#ifdef _WIN32
  return "COM7";
#else
  return "/dev/ttyUSB1";
#endif
}

} // namespace

bool SetupSerialPortConfig(const std::unique_ptr<ILidarDevice> &lidar,
                           const LaunchConfig &launchConfig) {
  if (!IsSerialLidarType(static_cast<LidarType>(launchConfig.m_lidarType))) {
    return true;
  }

  if (launchConfig.m_serialPort.empty()) {
    TW_WRAP_ERROR("SerialPort is required for serial lidar");
    return false;
  }

  int dataBaud = launchConfig.m_serialBaudRate;
  if (dataBaud <= 0) {
    TW_WRAP_ERROR("SerialBaudRate must be > 0 (explicit baud required)");
    return false;
  }

  // 离线回放：线束由 PCAP 中 DIF 自动锁定；仅配置数据口
  if ("on-line" != launchConfig.m_connectType) {
    if (!lidar->SetSerialDataPort(launchConfig.m_serialPort, dataBaud)) {
      TW_WRAP_ERROR("SetSerialDataPort failed for offline serial playback");
      return false;
    }
    return true;
  }

  // 拓扑由 launch IsDualPort 显式声明，不再用波特率启发式
  lidar->SetSerialDualPortFlag(launchConfig.m_isDualPort);

  if (launchConfig.m_isDualPort) {
    std::string controlPort = launchConfig.m_serialControlPort;
    if (controlPort.empty()) {
      controlPort = DefaultSerialControlPort();
    }
    int controlBaud = launchConfig.m_serialControlBaudRate;
    if (controlBaud <= 0) {
      TW_WRAP_ERROR("SerialControlBaudRate must be > 0 in dual-port mode");
      return false;
    }
    lidar->SetSerialMixedPortConfig(launchConfig.m_serialPort, controlPort,
                                    dataBaud, controlBaud);
  } else {
    if (!lidar->SetSerialDataPort(launchConfig.m_serialPort, dataBaud)) {
      TW_WRAP_ERROR("SetSerialDataPort failed");
      return false;
    }
    // 单路控制口可选；launch 若给了则转发
    if (!launchConfig.m_serialControlPort.empty() && launchConfig.m_serialControlBaudRate > 0) {
      lidar->SetSerialControlPort(launchConfig.m_serialControlPort,
                                    launchConfig.m_serialControlBaudRate);
    }
  }
  return true;
}

void LogAllParameters(
#ifdef USE_FOR_ROS
  ros::NodeHandle &nh_private
#elif USE_FOR_ROS2
  rclcpp::Node::SharedPtr node
#endif
) {
  // 获取当前节点
  std::string current_ns;
#ifdef USE_FOR_ROS
  current_ns = nh_private.getNamespace();
#elif USE_FOR_ROS2
  current_ns = node->get_effective_namespace();
#endif
  if (!current_ns.empty() && current_ns.back() != '/') {
    current_ns += "/";
  }
  // 记录参数信息
  std::vector<std::string> param_names;

#ifdef USE_FOR_ROS
  nh_private.getParamNames(param_names);
#elif USE_FOR_ROS2
  auto parameter_descriptors = node->list_parameters({}, 0); // 获取所有参数的描述符
  for (const auto &descriptor : parameter_descriptors.names) {
    param_names.push_back(descriptor);
  }
#endif

  for (const auto &param_name : param_names) {
    std::string param_value;
    // 过滤不属于当前节点的参数
    if (!current_ns.empty() && param_name.find(current_ns) != 0) {
      continue;
    }
#ifdef USE_FOR_ROS
    if (nh_private.hasParam(param_name)) {
      XmlRpc::XmlRpcValue value;
      nh_private.getParam(param_name, value);
      if (value.getType() == XmlRpc::XmlRpcValue::TypeString) {
        param_value = std::string(value); // 直接赋值
      } else if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        param_value = std::to_string(static_cast<int>(value));
      } else if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        param_value = std::to_string(static_cast<double>(value));
      } else if (value.getType() == XmlRpc::XmlRpcValue::TypeBoolean) {
        param_value = value ? "true" : "false";
      } else {
        param_value = "<unknown type>";
      }
    } else {
      param_value = "<not set>";
    }
#elif USE_FOR_ROS2
    if (node->has_parameter(param_name)) {
      auto param_type = node->get_parameter(param_name).get_type();
      switch (param_type) {
      case rclcpp::ParameterType::PARAMETER_STRING:
        param_value = node->get_parameter(param_name).as_string();
        break;
      case rclcpp::ParameterType::PARAMETER_INTEGER:
        param_value = std::to_string(node->get_parameter(param_name).as_int());
        break;
      case rclcpp::ParameterType::PARAMETER_DOUBLE:
        param_value = std::to_string(node->get_parameter(param_name).as_double());
        break;
      case rclcpp::ParameterType::PARAMETER_BOOL:
        param_value = node->get_parameter(param_name).as_bool() ? "true" : "false";
        break;
      default:
        param_value = "<unknown type>";
        break;
      }
    } else {
      param_value = "<not set>";
    }
#endif
    // 过滤掉系统参数
    if (param_name.find("/roslaunch/uris/") != std::string::npos) {
      continue; // 跳过系统自动生成的 URI 参数
    }
    // 清理换行符和回车符
    param_value.erase(std::remove(param_value.begin(), param_value.end(), '\n'), param_value.end());
    param_value.erase(std::remove(param_value.begin(), param_value.end(), '\r'), param_value.end());
    TW_WRAP_INFO("Parameter:%s , %s", param_name.c_str(), param_value.c_str());
  }
}
} // namespace tanway
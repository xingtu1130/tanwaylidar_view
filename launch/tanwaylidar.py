from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_name = 'tanwaylidar_view'
    pkg_share = get_package_share_directory(pkg_name)
    log_dir = os.path.join(pkg_share, 'log')
    try:
        os.makedirs(log_dir, exist_ok=True)
    except OSError:
        log_dir = os.path.join(os.path.expanduser('~'), '.ros', 'log', 'tanwaylidar_view')
        os.makedirs(log_dir, exist_ok=True)
    log_file = os.path.join(log_dir, 'tw_log.log')
    return LaunchDescription([
        Node(
            package='tanwaylidar_view',
            namespace='tanwaylidar_view',
            executable='TanwayLidar_MainNode',
            name='TanwayLidar_MainNode',
            
            # LidarType 网口雷达型号
            #   LT_Tensor16            :0
            #   LT_Tensor32            :1
            #   LT_Scope192            :2
            #   LT_Duetto              :3
            #   LT_TempoA1             :4
            #   LT_TempoA2             :5
            #   LT_ScopeMini           :6
            #   LT_TempoA3             :7
            #   LT_TempoA4             :8
            #   LT_Tensor48            :9
            #   LT_Tensor48_Depth      :10
            #   LT_Scope256            :11
            #   LT_Scope256_Depth      :12
            #   LT_FocusB1             :13
            #   LT_Scope256_SmallBlind :14
            #   LT_FocusB2_B3_MP,      :15
            #   LT_Scope128H,          :16
            #   LT_Scope128,           :17
            #   LT_Scope128F,          :18
            #   LT_FocusB2_64,         :19
            #   LT_FocusT,             :20
            #   LT_TW360,              :21
            #   LT_Scope128S,          :22
            #   LT_C2503,              :23
            #   LT_Scope_G,            :25
            #   LT_ScopeX,             :27
            #   LT_TW360S_24_ETH,      :32
            
            # LidarType 串口雷达型号
            #   LT_TW360S_16_serialPort_A2,      :30
            #   LT_TW360S_24_serialPort_B,       :31
            parameters=[{
                'LidarType': 32, # 雷达型号
                'ConnectType': 'on-line', # 连接模式:仅支持"on-line"、"off-line"两种模式配置
                'PcapFilePath': '/home/tanway/lidar_data/tanway.pcap', # 回放模式下配置: PCAP文件绝对路径
                'topic': "/tanwaylidar_pointcloud",
                'imu_topic': "/tanwaylidar_imu",
                'LocalHost': "192.168.111.204",
                'LocalPointloudPort': 5600,
                'LocalDIFPort': 5700,
                'LocalIMUPort': 5900,
                'LocalPointloudPort_2': 6602,
                'LocalDIFPort_2': 6702,
                'LidarHost': "192.168.111.51",
                'ConfigDirectory': os.path.join(pkg_share, 'config'),

                # 仅串口雷达型号生效（双口示例）
                'SerialPort': "/dev/ttyUSB0",
                'SerialControlPort': "/dev/ttyUSB1",
                'SerialControlBaudRate': 3000000,
                'SerialBaudRate': 3000000,
                # Set the lidar core horizontal angle offset(Only support Scope series and Duetto). 
                'CoreHorAngleOffsetL': 0.0,
                'CoreHorAngleOffsetR': 0.0,

                # Set the lidar core vertical angle offset(Only support Scope series and Duetto).
                'CoreVerAngleOffsetL': 0.0,
                'CoreVerAngleOffsetR': 0.0,
                
                # Set the lidar mirror abc vertical angle offset.
                'MirrorVerAngleOffsetA': 0.0,
                'MirrorVerAngleOffsetB': 0.0,
                'MirrorVerAngleOffsetC': 0.0,

                # 设置日志系统
                'LogFileName': log_file,  # 日志文件路径
                'LogLevel': "INFO",     # 日志等级 仅支持INFO/WARNING/DEBUG
                'LogSize': 10485760,    # 日志大小
                'LogNumber': 5,         # 日志文件个数
                'StartLog': True,       # 日志开启开关

                'MirrorHorAngleOffsetA': 0.0,
                'MirrorHorAngleOffsetB': 0.0,
                'MirrorHorAngleOffsetC': 0.0,

                # 帧时间戳
                'FrameTimeStampType': "first_point",
                'UseLidarClock': True,
                'CycleCountFrameSplit': False,

                # 时间分帧模式True、扫描分帧模式False
                'UseTimeWindow': False,

                # udp ros msg发布
	            'UseUdpROSmsg': False,

                # 以秒为时间戳单位发布点云
	            'UsePointTimeSec': True,
	            
                # 点云下采样倍数设置
	            'VerticalSampleInterval': 1,
                
                # IMU线性加速度输出单位设置 true = m/s²，false = g
                'ImuAccelToMs2': False,

		        'DistanceMin' : 0.1, # S24 默认 [0.1, 200)
    	        'DistanceMax' : 200.0
                
                }],
            output='screen'
        ),
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', [os.path.join(get_package_share_directory(pkg_name), 'rviz', "show.rviz")]]
        ),
    ])

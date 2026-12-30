# TanwayLidarSDK2[v3.0.7]

## 1 介绍

TanwayLidarSDK2是探维科技针对所售雷达产品开发的SDK开发包，主要实现激光雷达原始UDP数据的解析和计算，以获取三维点云坐标信息、强度信息等属性的功能，支持客户进行定制化的功能开发和集成，帮助用户在多种操作系统中快速构建基于激光雷达点云的应用程序。

## 2 SDK的下载

git下载链接如下：

```bash
git clone https://github.com/TanwayLab/TanwayLidarSDK.git
```

说明，TanwayLab/TanwayLidarSDK仓库更新频率相对较低，可通过技术支持人员获取下载最新版本，下载压缩包再解压到指定目录。

## 3 编译支持

从 SDK 根目录执行以下命令。使用支持 C++17 的编译器，以及 CMake 3.13 及以上版本（建议 3.30）。Windows 示例使用 VS2019 x64。Ubuntu x86_64 和 aarch64 还需要 Boost.System、OpenSSL 和对应架构的算法库。集成时参考 [CMakeLists.txt](CMakeLists.txt) 中的源文件列表和链接配置。

**连接设备前请先检查配置。** `run_demo` 根据型号自动执行[接口清单](demo/DemoModels.cpp)。网口 S24 和 TW360 可能写回外参、设置工作模式。网口 S24 和 S360 还可能写入线束并触发复位，TW360 会尝试写回网络配置和写寄存器。关闭 OTA 仍会执行这些步骤。仅需接收点云时，请先在对应清单中禁用写入操作并重新编译。

仓库随附的 [lidar_config.json](config/lidar_config.json) 选择串口 S24。首次运行前请先按第 5 节选择设备、端口或回放文件。

### Windows

```powershell
cmake -S . -B build -G "Visual Studio 16 2019" -A x64
cmake --build build --config Release --target run_demo
cd build
.\Release\run_demo.exe ../config/lidar_config.json
```

**使用 Visual Studio 2019 调试**

1. 执行上面的 CMake 生成命令，打开 `build/run_demo.sln`。
2. 选择 `Release` 和 `x64`，在解决方案资源管理器中右键 `run_demo`，选择“设为启动项目”。
3. 打开“属性 → 配置属性 → 调试”，将工作目录设为 `$(SolutionDir)`，命令参数填 `../config/lidar_config.json`。
4. 生成项目，按 F5 启动。更换配置文件时只需修改命令参数。

### Ubuntu

```bash
sudo apt install build-essential cmake libboost-system-dev libssl-dev
cmake -S . -B build
cmake --build build --target run_demo
cd build
./run_demo ../config/lidar_config.json
```

也可在 SDK 根目录使用 `run.build_demo_win.bat` 或 `bash run.build_demo.sh`。两个脚本都会删除已有的 `build` 目录，Windows 脚本还会在构建成功后自动启动 Demo。

### Demo 程序与接口清单

| lidar_type | 接口清单 | 升级步骤 |
| --- | --- | --- |
| `LT_TW360S_24_ETH` | S24 Ethernet | StartUpdateLidar |
| `LT_TW360S_24_serialPort_B` | S24 serial | — |
| `LT_TW360S_16_serialPort_A2` | S360 | StartUpdateLidar |
| `LT_TW360` | TW360 | StartUpdateLidar |
| `LT_Scope128`, `LT_Scope128S` | Scope128 / Scope128S | StartUpdateLidarPackage (仅 Linux) |
| `LT_ScopeX` | ScopeX2 | StartUpdateLidarPackage (仅 Linux) |
| 其他已识别型号，包括 `LT_TW360_96` | 仅输出点云 | — |

清单结束后程序继续接收点云，按 Ctrl+C 退出。各型号的查询、写入顺序和 DIF 等待条件见 [Demo 说明](demo/README.md)。升级步骤还受第 5.1.5 节配置控制。

## 4 文件结构

```text
SDK/
├── CMakeLists.txt
├── version.cmake
├── config/
│   ├── lidar_config.json
│   ├── algo_table.json
│   └── serial_ring_type_config.json
├── demo/
│   ├── Demo_UseSDK_Common.cpp
│   ├── DemoModels.cpp
│   └── README.md
├── doc/
│   └── pics/
├── include/
├── lidar/
└── lib/
```

主要目录和文件说明如下。

1. `about/` — 型号名称与辅助函数。SDK 版本由 [version.cmake](version.cmake) 定义。
2. config：algo_table.json文件用于配置点云处理算法，如需更改算法参数请联系技术支持；lidar_config.json文件用于配置雷达参数；
3. demo：示例程序 `run_demo`。用法见 [demo/README.md](demo/README.md)；
4. doc：包含一系列说明文档：

   [参数详解](doc/参数详解.md)：详细介绍了include文件夹下 `common.h`和 `user_define.h`中定义的各参数含义；

   [接口说明](doc/接口说明.md) ：介绍了 `ILidarDevice.h` 中定义的纯虚函数接口类，解释接口的功能和用途；

   [状态码详解](doc/状态码详解.md)：提供了一系列表示错误码和提示代码的列表；

   [点云解算流程介绍](doc/点云解算流程介绍.md)：以 Tensor48 型号雷达为例，详细介绍 SDK 如何解析和发布雷达扫描数据。
5. include：定义点云类型结构、错误码信息等；
6. lib：算法链接库；
7. lidar：`LidarDevice`类继承于 `ILidarDevice`接口类，并实现了该接口所要求的方法。`LidarDevice`类主要用于管理激光雷达设备的操作，如启动、停止、设置参数、解析点云数据等；

8. `doc/pics/` — README 与说明文档的插图。
9. `utils/` — 数据缓存、时间和格式转换等工具。
10. `log/`、`thirdparty/` — 日志初始化与第三方依赖，默认使用 spdlog。
11. `public/`、`example/` — 发布版头文件和 [调用示例](example/demo_public.cpp)。
12. `cmake/`、`package/` — 构建辅助文件与发布说明。

## 5 使用示例

### 5.1 lidar_config.json文件介绍

Tanway雷达SDK支持通过JSON配置文件灵活设置雷达工作模式、网络参数、离线数据处理以及算法功能。JSON配置文件位于SDK/config文件夹下，命名为lidar_config.json。

配置文件主要包含以下几个部分：

* 雷达工作模式
* 雷达类型
* 在线模式配置
* 离线模式配置
* 串口配置
* 固件升级配置
* 算法功能配置

以下默认值来自 [DemoConfig](demo/Demo_UseSDK_Common.h)，仅在字段缺省时使用。随附 JSON 会覆盖这些值。除当前模式的连接对象外，加载器允许省略下列字段。设备地址、串口和文件路径仍需与实际环境匹配。请使用标准 JSON，布尔值和数字不要加引号。

#### 5.1.1 基础配置

| 字段 | 类型 | 省略时的值 | 使用说明 |
| --- | --- | --- | --- |
| `lidar_mode` | `string` | `on-line` | 实时接收用 `on-line`，回放用 `off-line`。 |
| `lidar_type` | `string` | `LT_Duetto` | 选择数据解析协议和接口清单。 |

`lidar_type` 区分大小写，完整列表见 [kLidarTypeMap](demo/Demo_UseSDK_Common.cpp)。例如 `LT_FocusB2_B3_MP`、`LT_FocusB2_64` 和 `LT_TW360_96`（Halo96）。未识别的型号（如 `LT_FocusB2`）会打印警告并回退到 `LT_Duetto`。请核对启动时打印的 `model` 和 `checklist`。

#### 5.1.2 在线模式配置

在线模式必须提供 `on-line_config` 对象。网口配置示例见第 5.2 节。

| 字段 | 类型 | 省略时的值 | 使用说明 |
| --- | --- | --- | --- |
| `lidar_ip` | `string` | `192.168.111.51` | 雷达 IP 地址。 |
| `host_ip` | `string` | `192.168.111.204` | 本机接收数据的网卡 IP 地址。 |
| `data_port` | `integer` | `5600` | 点云数据端口。 |
| `dif_port` | `integer` | `5700` | 设备信息帧端口。 |
| `imu_port` | `integer` | `5900` | IMU 端口。 |
| `lidar_id` | `integer` | `0` | 用于区分雷达实例的 ID。 |

#### 5.1.3 离线模式配置

离线模式必须提供 `off-line_config` 对象。此处的 IP 和端口用于筛选抓包数据。随附配置将离线 `imu_port` 设为 `5700`，省略时则使用 `5900`。

| 字段 | 类型 | 省略时的值 | 使用说明 |
| --- | --- | --- | --- |
| `pcap_file_path` | `string` | `test.pcap` | 可读取的 PCAP 文件路径。 |
| `lidar_ip` | `string` | `192.168.111.51` | 雷达 IP 地址。 |
| `data_port` | `integer` | `5600` | 点云数据端口。 |
| `dif_port` | `integer` | `5700` | 设备信息帧端口。 |
| `imu_port` | `integer` | `5900` | IMU 端口。 |
| `lidar_id` | `integer` | `0` | 用于区分雷达实例的 ID。 |
| `need_replay` | `boolean` | `true` | 是否在文件结束后从头播放。 |

#### 5.1.4 串口配置

串口 S24 使用 `LT_TW360S_24_serialPort_B`，S360 使用 `LT_TW360S_16_serialPort_A2`。在线模式必须保留 `on-line_config` 对象，填 `{}` 可使用默认连接参数。请按实际设备修改串口名和波特率。网口 S24 使用 `LT_TW360S_24_ETH` 和第 5.2 节的网络配置。

| 字段 | 类型 | 省略时的值 | 使用说明 |
| --- | --- | --- | --- |
| `data_port` | `string` | `/dev/ttyUSB0` | 数据口设备名。 |
| `data_baudrate` | `integer` | `6000000` | 数据口波特率。 |
| `control_port` | `string` | `/dev/ttyUSB1` | 双物理口模式的配置口。 |
| `control_baudrate` | `integer` | `2000000` | 配置口波特率。 |
| `serial_dual_port` | `boolean` | `false` | 是否使用两个物理串口。 |
| `pcf_dual_port` | `boolean` | `false` | 双物理口时是否分两路接收点云。 |

- `serial_dual_port=false` — 数据口兼做配置口，忽略 `pcf_dual_port`。
- `serial_dual_port=true`、`pcf_dual_port=false` — 配置口和数据口各自独立，无 8 秒等待。
- 两者均为 `true` — 先使用配置口下发命令，再从两个口接收点云。

单口和双路点云模式需尽快在设备上电后启动。Demo 从进入配置流程开始计时，若命令执行不足 8 秒则补足等待，再调用 `Start()`。程序无法检测实际的上电时刻。

#### 5.1.5 固件升级配置

`ota_config.enabled` 默认关闭。只有清单执行到升级步骤且开关开启时才会使用 `firmware_path`，文件不存在时该步骤失败。Scope 系列升级包可通过环境变量 `TANWAY_OTA_PRIVATE_KEY` 和 `TANWAY_OTA_EXTRACT_DIR` 指定密钥路径和解压目录。

| 字段 | 类型 | 省略时的值 | 使用说明 |
| --- | --- | --- | --- |
| `enabled` | `boolean` | `false` | 启用清单中的升级步骤。 |
| `firmware_path` | `string` | `/path/to/your/firmware.bin` | 启用时请替换为匹配型号的升级文件路径。 |

#### 5.1.6 算法配置

| 字段 | 类型 | 省略时的值 | 使用说明 |
| --- | --- | --- | --- |
| `enabled` | `boolean` | `true` | 是否创建算法实例。 |
| `algo_table_path` | `string` | `../config/algo_table.json` | 算法参数表路径。 |

将以下两个对象作为顶层字段加入配置。`algo_config.enabled` 默认开启。仅需原始解析时设为 `false`，保留 CMake 中的算法库链接，因为 Demo 仍引用 `ILidarAlgo::Create`。

```json
{
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    },
    "ota_config": {
        "firmware_path": "/path/to/your/firmware.bin",
        "enabled": false
    }
}
```

#### 5.1.7 配置文件使用方法

`run_demo` 接收一个 JSON 文件路径，省略时读取 `../config/lidar_config.json`。配置文件、PCAP、固件和算法表的相对路径均以进程工作目录为基准。第 3 节命令使用 `sdk/build` 作为工作目录。Windows JSON 字符串中可使用 `C:/data/test.pcap` 或 `C:\\data\\test.pcap`。

在 `build` 目录运行，以下两行分别使用默认路径和指定路径。路径含空格时请加引号。

```bash
./run_demo
./run_demo "../config/lidar_config.json"
```

```powershell
.\Release\run_demo.exe
.\Release\run_demo.exe "../config/lidar_config.json"
```

### 5.2 连接实时的雷达设备

将 `lidar_ip` 和 `host_ip` 分别改为设备和本机网卡地址，按设备配置填写点云、DIF 和 IMU 接收端口。

```json
{
    "lidar_mode": "on-line",
    "lidar_type": "LT_Duetto",
    "on-line_config": {
        "lidar_ip": "192.168.111.51",
        "host_ip": "192.168.111.204",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5900,
        "lidar_id": 0
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}
```

启动时检查 `mode`、`model` 和 `link`。若没有第 5.5 节的点云输出，请检查本机网卡地址、设备发送目标和接收端口。

### 5.3 回放.pcap文件

按抓包中的设备 IP 和端口填写过滤条件。`need_replay` 为 `true` 时循环播放。单次播放结束后，Demo 主循环仍在运行，按 Ctrl+C 退出。

```json
{
    "lidar_mode": "off-line",
    "lidar_type": "LT_FocusT",
    "off-line_config": {
        "pcap_file_path": "C:/data/capture.pcap",
        "lidar_ip": "192.168.111.51",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 0,
        "need_replay": true
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}
```

回放 Halo96 时将 `lidar_type` 设为 `LT_TW360_96`，再替换路径、设备 IP 和端口。例如在 Linux 下使用以下单次回放配置。

```json
{
    "lidar_mode": "off-line",
    "lidar_type": "LT_TW360_96",
    "off-line_config": {
        "pcap_file_path": "/data/halo96.pcap",
        "lidar_ip": "192.168.111.51",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 0,
        "need_replay": false
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}
```

### 5.3.1 连接串口雷达

串口字段中，`data_port` 和 `control_port` 分别为数据口与配置口，`data_baudrate` 和 `control_baudrate` 指定各自的波特率。单口模式只使用数据口的名称和波特率。第一个示例与仓库中的串口配置一致。

**单物理口，配置和点云共用数据口**

```json
{
    "lidar_mode": "on-line",
    "lidar_type": "LT_TW360S_24_serialPort_B",
    "on-line_config": {},
    "serial_config": {
        "data_port": "/dev/ttyUSB0",
        "data_baudrate": 3000000,
        "control_port": "/dev/ttyUSB1",
        "control_baudrate": 3000000,
        "pcf_dual_port": false,
        "serial_dual_port": false
    }
}
```

**双物理口，配置口和点云数据口独立**

```json
{
    "lidar_mode": "on-line",
    "lidar_type": "LT_TW360S_24_serialPort_B",
    "on-line_config": {},
    "serial_config": {
        "data_port": "/dev/ttyUSB0",
        "data_baudrate": 3000000,
        "control_port": "/dev/ttyUSB1",
        "control_baudrate": 3000000,
        "pcf_dual_port": false,
        "serial_dual_port": true
    }
}
```

**双物理口，配置结束后两路接收点云**

```json
{
    "lidar_mode": "on-line",
    "lidar_type": "LT_TW360S_24_serialPort_B",
    "on-line_config": {},
    "serial_config": {
        "data_port": "/dev/ttyUSB0",
        "data_baudrate": 4000000,
        "control_port": "/dev/ttyUSB1",
        "control_baudrate": 4000000,
        "pcf_dual_port": true,
        "serial_dual_port": true
    }
}
```

以上三个示例均以 S24 为例。请根据设备实际输出模式选择配置，波特率必须与硬件匹配。Windows 下将串口名换成设备管理器中对应的名称，例如 `COM3` 和 `COM4`。

### 5.4 **算法的使用**

1. 在 `lidar_config.json` 中将 `algo_config.enabled` 设为 `true`，并确认工作目录下能解析 `algo_table_path`。
2. Demo 调用 `ILidarAlgo::Create`，成功后通过 `SetLidarAlgo` 绑定到当前设备。若返回空指针，Demo 打印错误并继续启动。
3. 检查 [algo_table.json](config/algo_table.json) 的版本、总开关和 `algo_list` 中各算法的 `enabled` 与 `lidar_type`。例如随附表中 `Sunlight Noise` 的型号列表包含 `Scope256`。算法表使用自己的型号名称，请沿用表内格式。
4. 只需解析点云时，设 `algo_config.enabled` 为 `false` 并重新启动。无需修改 CMake。若要调整具体算法参数，请联系技术支持。

### 5.5 **回调函数输出打印信息**

[DemoObserver](demo/Demo_UseSDK_Common.cpp) 打印每帧的宽度、高度和点数。高度为 1，首帧可能不完整。若需跨线程处理，请在回调返回前复制所需数据。

对于旋转扫描雷达，接收数据时可能已处于一圈扫描的中途，所以首帧点数可能少于后续完整帧。以下为默认回调的打印逻辑。

```cpp
  void OnPointCloud(const LidarInfo &, const UserPointCloud &pointCloud) override {
    std::cout << "width:" << pointCloud.width
              << " height:" << pointCloud.height
              << " point cloud size: " << pointCloud.points.size() << std::endl;
  }
```

**正常运行后的输出示例**

![单雷达点云输出](./doc/pics/正确运行demo的结果.jpg)

图中 `[algo]` 行表示该次运行添加的算法。实际输出取决于算法库、型号和配置。仅看到 `Algorithm configuration loaded` 表示创建了算法实例，不能据此判断某个滤波器已生效。

### 5.6 **连接多台雷达**

为每台设备各准备一份配置，将对应模式下的 `lidar_id` 分别设为 `0`、`1` 等。在线时按设备修改 IP 和端口，避免本机端口冲突。回放时分别填写 PCAP 路径。在 `build` 下打开两个终端，分别执行一条命令。Windows 将 `./run_demo` 换成 `.\Release\run_demo.exe`。

**1. 准备两个配置文件**

以下示例同时回放两份 PCAP。将两个配置文件保存在 `config/` 下，按实际抓包替换文件路径和过滤条件。

`lidar_config.json`

```json
{
    "lidar_mode": "off-line",
    "lidar_type": "LT_Duetto",
    "off-line_config": {
        "pcap_file_path": "../data/test.pcap",
        "lidar_ip": "192.168.111.51",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 0,
        "need_replay": true
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}
```

`lidar_config_copy.json`

```json
{
    "lidar_mode": "off-line",
    "lidar_type": "LT_FocusB1",
    "off-line_config": {
        "pcap_file_path": "../data/test_B1.pcap",
        "lidar_ip": "192.168.111.51",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 1,
        "need_replay": true
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}
```

两台在线设备可分别复制第 5.2 节示例。第一台使用 `lidar_id=0` 和端口 `5600/5700/5900`，第二台使用 `lidar_id=1` 和端口 `5601/5701/5901`，同时修改第二台的 `lidar_ip` 及设备端的发送目标。

**2. 在回调中区分雷达**

如需打印设备 ID，将第 5.5 节回调替换为以下实现并重新编译。

```cpp
void OnPointCloud(const LidarInfo &info, const UserPointCloud &cloud) override {
    std::cout << "lidar_id: " << info.lidarID
              << " width: " << cloud.width
              << " height: " << cloud.height
              << " point cloud size: " << cloud.points.size() << std::endl;
}
```

整帧 ID 见上例的 `info.lidarID`。若需逐点读取，请检查 [user_define.h](include/user_define.h) 中当前构建使用的 `UserPoint`，仅在缺少时添加 `int lidar_id = 0;` 并重新编译。`USE_FOR_LIDAR_VIEW` 已包含该字段。[common.h](include/common.h) 和 [LidarDevice.cpp](lidar/LidarDevice.cpp) 已实现字段检测与赋值，无需重复添加。

**3. 多进程启动**

Linux 下在两个终端中分别执行以下命令。

```bash
./run_demo ../config/lidar_config.json
./run_demo ../config/lidar_config_copy.json
```

Windows 下在两个 PowerShell 窗口中分别执行以下命令。

```powershell
.\Release\run_demo.exe ../config/lidar_config.json
.\Release\run_demo.exe ../config/lidar_config_copy.json
```

需要同时调试时，可先启动两个进程，再在 Visual Studio 中通过“调试 → 附加到进程”选择对应的 `run_demo.exe`。两个进程可以使用同一份可执行文件。

**4. 双 PCAP 回放输出示例**

图中的 `lidar_id` 来自自定义回调，默认 Demo 只打印宽度、高度和点数。

![双雷达回放输出](./doc/pics/两台雷达pcap包运行结果.jpg)

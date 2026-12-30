# TanwayLidarSDK2[v3.0.7]

## 1 Introduction

TanwayLidarSDK2 is a software development kit (SDK) developed by Tanway Technology for its LiDAR products. It is primarily designed to parse and process raw LiDAR data transmitted via UDP, enabling the extraction of 3D point cloud coordinates, intensity information, and other attributes. The SDK supports customized feature development and integration, helping users quickly build LiDAR-based applications across various operating systems.

## 2 SDK Download

The Git download link is as follows:

```
git clone https://github.com/TanwayLab/TanwayLidarSDK.git
```

**Note:** The update frequency of the TanwayLab/TanwayLidarSDK repository is relatively low. To obtain the latest version, please contact our technical support team. The latest version is provided as a compressed package, which should be downloaded and extracted to the specified directory.

## 3 Build Support

Run these commands from the SDK root. Use a C++17 compiler and CMake 3.13 or later. (3.30 recommended). The Windows example uses VS2019 x64. Ubuntu x86_64 and aarch64 builds also require Boost.System, OpenSSL and the matching algorithm library. See [CMakeLists.txt](CMakeLists.txt) for source files and link dependencies.

**Check the configuration before connecting a device.** `run_demo` automatically runs the [model checklist](demo/DemoModels.cpp). S24 Ethernet and TW360 can write extrinsics and set the work mode. S24 Ethernet and S360 can also write the ring count and reset the device. TW360 attempts network and register writes. These steps remain active with OTA disabled. For capture only, disable the write steps in the relevant checklist and rebuild.

The supplied [lidar_config.json](config/lidar_config.json) selects serial S24. Choose your device, ports or capture file in section 5 before running the demo.

### Windows

```powershell
cmake -S . -B build -G "Visual Studio 16 2019" -A x64
cmake --build build --config Release --target run_demo
cd build
.\Release\run_demo.exe ../config/lidar_config.json
```

**Debugging in Visual Studio 2019**

1. Run the CMake generation command above and open `build/run_demo.sln`.
2. Select `Release` and `x64`. In Solution Explorer, right-click `run_demo` and select **Set as Startup Project**.
3. Under **Properties → Configuration Properties → Debugging**, set **Working Directory** to `$(SolutionDir)` and **Command Arguments** to `../config/lidar_config.json`.
4. Build and press F5. Change the command arguments to use another configuration file.

### Ubuntu

```bash
sudo apt install build-essential cmake libboost-system-dev libssl-dev
cmake -S . -B build
cmake --build build --target run_demo
cd build
./run_demo ../config/lidar_config.json
```

Alternatively, use `run.build_demo_win.bat` or `bash run.build_demo.sh` from the SDK root. Both scripts delete the existing `build` directory. The Windows script also starts the demo after a successful build.

### Demo and model checklists

| lidar_type | Checklist | OTA step |
| --- | --- | --- |
| `LT_TW360S_24_ETH` | S24 Ethernet | StartUpdateLidar |
| `LT_TW360S_24_serialPort_B` | S24 serial | — |
| `LT_TW360S_16_serialPort_A2` | S360 | StartUpdateLidar |
| `LT_TW360` | TW360 | StartUpdateLidar |
| `LT_Scope128`, `LT_Scope128S` | Scope128 / Scope128S | StartUpdateLidarPackage (Linux only) |
| `LT_ScopeX` | ScopeX2 | StartUpdateLidarPackage (Linux only) |
| Other recognized models, including `LT_TW360_96` | Point clouds only | — |

After the checklist, the demo continues receiving point clouds until Ctrl+C. See the [demo guide](demo/README.md) for queries, writes and DIF wait conditions. Section 5.1.5 controls the OTA step.

## 4 SDK layout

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

Key directories and files are listed below.

1. `about/` — Model names and helpers. [version.cmake](version.cmake) defines the SDK version.
2. config: the algo_table.json file is used to configure point cloud processing algorithms; to modify algorithm parameters, please contact technical support; the lidar_config.json file is used to configure LiDAR parameters;
3. demo: sample code, supports both live and playback modes;
4. doc: contains a series of instruction documents:

   [Parameter Details](./doc/ParameterDescription.md): provides detailed descriptions of the parameters defined in the `common.h` and `user_define.h` files under the include directory;

   [Interface Description](./doc/InterfaceDescription.md): introduces the pure virtual interface class defined in `ILidarDevice.h`, explaining the functions and purposes of each interface;

   [Status Code Description](./doc/StatusCodeDescription.md): provides a list of error codes and notification codes;

   [Introductionto Point Cloud Calculation Process](./doc/IntroductiontoPointCloudCalculationProcess.md): takes the Tensor48 model LiDAR as an example to explain in detail how the SDK parses and publishes LiDAR scan data.
5. include: defines point cloud data structures, error code information, etc.;
6. lib: algorithm static/dynamic libraries;
7. lidar: the `LidarDevice` class inherits from the `ILidarDevice` interface class and implements the required methods defined by the interface. The `LidarDevice` class is mainly used to manage LiDAR device operations, such as starting, stopping, parameter setting, and point cloud data parsing;

8. `doc/pics/` — illustrations for the README and guides.
9. `utils/` — buffering, time and format conversions.
10. `log/` and `thirdparty/` — logging setup and dependencies, including spdlog by default.
11. `public/` and `example/` — public headers and [sample code](example/demo_public.cpp).
12. `cmake/` and `package/` — build helpers and release documentation.

## 5 Usage Examples

### 5.1 Introduction to the lidar_config.json File

Tanway LiDAR SDK supports flexible configuration of LiDAR operating modes, network parameters, offline data processing, and algorithm features via a JSON configuration file. The JSON configuration file is located in the SDK/config folder and is named lidar_config.json.

The configuration file mainly includes the following sections:

* LiDAR operating mode
* LiDAR type
* Online mode configuration
* Offline mode configuration
* Serial port configuration
* Firmware update configuration
* Algorithm feature configuration

The defaults below come from [DemoConfig](demo/Demo_UseSDK_Common.h). The supplied JSON overrides them. The loader requires the connection object for the selected mode. Individual fields can be omitted, but addresses, ports and paths must match your setup. Use valid JSON with unquoted numbers and booleans.

#### 5.1.1 Basic configuration

| Field | Type | Default | Usage |
| --- | --- | --- | --- |
| `lidar_mode` | `string` | `on-line` | Use `on-line` for live input or `off-line` for playback. |
| `lidar_type` | `string` | `LT_Duetto` | Selects the decoder and checklist. |

`lidar_type` is case-sensitive. See [kLidarTypeMap](demo/Demo_UseSDK_Common.cpp) for accepted names, including `LT_FocusB2_B3_MP`, `LT_FocusB2_64` and `LT_TW360_96` (Halo96). Unknown values such as `LT_FocusB2` trigger a warning and fall back to `LT_Duetto`. Check `model` and `checklist` at startup.

#### 5.1.2 Online mode configuration

Online mode requires an `on-line_config` object. See section 5.2 for Ethernet settings.

| Field | Type | Default | Usage |
| --- | --- | --- | --- |
| `lidar_ip` | `string` | `192.168.111.51` | Device IP address. |
| `host_ip` | `string` | `192.168.111.204` | IP address of the receiving network adapter. |
| `data_port` | `integer` | `5600` | Point cloud port. |
| `dif_port` | `integer` | `5700` | Device information frame port. |
| `imu_port` | `integer` | `5900` | IMU port. |
| `lidar_id` | `integer` | `0` | Application ID for this device. |

#### 5.1.3 Offline mode configuration

Offline mode requires an `off-line_config` object. The IP and ports filter captured traffic. The supplied file sets the offline `imu_port` to `5700`. Omitting it selects `5900`.

| Field | Type | Default | Usage |
| --- | --- | --- | --- |
| `pcap_file_path` | `string` | `test.pcap` | Path to a readable PCAP file. |
| `lidar_ip` | `string` | `192.168.111.51` | Device IP address. |
| `data_port` | `integer` | `5600` | Point cloud port. |
| `dif_port` | `integer` | `5700` | Device information frame port. |
| `imu_port` | `integer` | `5900` | IMU port. |
| `lidar_id` | `integer` | `0` | Application ID for this device. |
| `need_replay` | `boolean` | `true` | Restart playback at the end of the file. |

#### 5.1.4 Serial port configuration

Use `LT_TW360S_24_serialPort_B` for serial S24 and `LT_TW360S_16_serialPort_A2` for S360. Online mode requires an `on-line_config` object. Use `{}` for default connection parameters. Adjust port names and baud rates to match the hardware. For S24 Ethernet, use `LT_TW360S_24_ETH` with the network settings in section 5.2.

| Field | Type | Default | Usage |
| --- | --- | --- | --- |
| `data_port` | `string` | `/dev/ttyUSB0` | Data port name. |
| `data_baudrate` | `integer` | `6000000` | Data port baud rate. |
| `control_port` | `string` | `/dev/ttyUSB1` | Control port for two physical ports. |
| `control_baudrate` | `integer` | `2000000` | Control port baud rate. |
| `serial_dual_port` | `boolean` | `false` | Use two physical ports. |
| `pcf_dual_port` | `boolean` | `false` | Receive point clouds on both physical ports. |

- `serial_dual_port=false` — the data port also handles configuration. The demo ignores `pcf_dual_port`.
- `serial_dual_port=true`, `pcf_dual_port=false` — separate control and data ports with no 8-second wait.
- Both `true` — send commands on the control port first, then receive point clouds on both ports.

For single-port or dual-stream operation, launch promptly after power-on. The demo measures elapsed time from the start of its configuration phase and waits out any remainder of 8 seconds before `Start()`. It cannot detect the actual power-on time.

#### 5.1.5 Firmware update configuration

`ota_config.enabled` defaults to `false`. The demo uses `firmware_path` only when the checklist reaches an enabled OTA step. A missing file fails that step. For Scope packages, use `TANWAY_OTA_PRIVATE_KEY` and `TANWAY_OTA_EXTRACT_DIR` to specify the key path and extraction directory.

| Field | Type | Default | Usage |
| --- | --- | --- | --- |
| `enabled` | `boolean` | `false` | Enable the checklist OTA step. |
| `firmware_path` | `string` | `/path/to/your/firmware.bin` | When enabled, supply a compatible firmware file. |

#### 5.1.6 Algorithm configuration

| Field | Type | Default | Usage |
| --- | --- | --- | --- |
| `enabled` | `boolean` | `true` | Create an algorithm instance. |
| `algo_table_path` | `string` | `../config/algo_table.json` | Algorithm table path. |

Add these two objects at the top level of the configuration. `algo_config.enabled` defaults to `true`. Set it to `false` for raw decoding. Keep the algorithm library linked because the demo still references `ILidarAlgo::Create`.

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

#### 5.1.7 Using configuration files

Pass one JSON file path to `run_demo`. The default is `../config/lidar_config.json`. Relative paths for the configuration, PCAP, firmware and algorithm table start at the process working directory, which is `sdk/build` in section 3. Windows JSON strings accept `C:/data/test.pcap` or `C:\\data\\test.pcap`.

From `build`, the first command uses the default path and the second specifies a file. Quote paths containing spaces.

```bash
./run_demo
./run_demo "../config/lidar_config.json"
```

```powershell
.\Release\run_demo.exe
.\Release\run_demo.exe "../config/lidar_config.json"
```

### 5.2 Connecting to a Real-Time LiDAR Device

Set `lidar_ip` to the device address and `host_ip` to the local adapter address. Match the point cloud, DIF and IMU receive ports to the device settings.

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

Check `mode`, `model` and `link` at startup. If the output in section 5.5 is missing, verify the adapter IP, device destination and receive ports.

### 5.3 Playback of .pcap Files

Use the device IP and ports from the capture as filters. Set `need_replay` to `true` to loop. The main loop stays active after a single playback. Press Ctrl+C to exit.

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

For Halo96, use `LT_TW360_96` and adjust the path, IP and ports to the capture. This Linux example plays once.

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

### 5.3.1 Connecting a serial device

In `serial_config`, `data_port` and `control_port` name the data and control ports. Their baud rates are `data_baudrate` and `control_baudrate`. Single-port mode uses only the data port name and baud rate. The first example matches the supplied serial settings.

**One port for commands and point clouds**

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

**Separate control and data ports**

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

**Two point cloud streams after configuration**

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

These examples use S24. Match the mode and baud rates to the device. On Windows use the names shown in Device Manager, such as `COM3` and `COM4`.

### 5.4 Using the Algorithm

1. Set `algo_config.enabled` to `true` in `lidar_config.json` and verify that `algo_table_path` resolves from the working directory.
2. The demo calls `ILidarAlgo::Create` and attaches the instance with `SetLidarAlgo`. If creation returns a null pointer, the demo reports the failure and continues startup.
3. In [algo_table.json](config/algo_table.json), check the version, master switch, and each entry’s `enabled` and `lidar_type` under `algo_list`. For example, the supplied `Sunlight Noise` list includes `Scope256`. Follow the naming format used in the table.
4. For decoding alone, set `algo_config.enabled` to `false` and restart. Keep the CMake link settings. Contact support for algorithm parameter changes.

### 5.5 Callback Function Output and Log Information

[DemoObserver](demo/Demo_UseSDK_Common.cpp) prints the width, height and point count of each frame. Height is 1 and the first frame may be partial. Copy any data needed by another thread before the callback returns.

For rotating scanners, reception can start partway through a revolution, so the first frame may contain fewer points than later frames. The default callback prints the following fields.

```cpp
  void OnPointCloud(const LidarInfo &, const UserPointCloud &pointCloud) override {
    std::cout << "width:" << pointCloud.width
              << " height:" << pointCloud.height
              << " point cloud size: " << pointCloud.points.size() << std::endl;
  }
```

**Sample output**

![Single-device output](./doc/pics/正确运行demo的结果.jpg)

The `[algo]` lines show algorithms added in this run. Output varies with the library, model and configuration. `Algorithm configuration loaded` confirms instance creation only. Check the model and table entries to identify active filters.

### 5.6 Connecting Multiple LiDAR Devices

Prepare a separate file per device and assign distinct `lidar_id` values such as `0` and `1` in the active connection section. For live input, adjust IP addresses and avoid local port conflicts. For playback, set each PCAP path. Run one command per terminal from `build`. On Windows replace `./run_demo` with `.\Release\run_demo.exe`.

**1. Prepare two configuration files**

This example replays two captures simultaneously. Save both files in `config/` and adjust paths and filters to match the captures.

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

For two live devices, copy section 5.2 twice. For example, use `lidar_id=0` with ports `5600/5700/5900` and `lidar_id=1` with ports `5601/5701/5901`. Adjust the second `lidar_ip` and match the destination settings on each device.

**2. Identify the device in the callback**

To print the device ID, replace the callback in section 5.5 with this version and rebuild.

```cpp
void OnPointCloud(const LidarInfo &info, const UserPointCloud &cloud) override {
    std::cout << "lidar_id: " << info.lidarID
              << " width: " << cloud.width
              << " height: " << cloud.height
              << " point cloud size: " << cloud.points.size() << std::endl;
}
```

Use `info.lidarID` in the example above for the frame ID. For per-point access, check the active `UserPoint` definition in [user_define.h](include/user_define.h). Add `int lidar_id = 0;` only if absent and rebuild. `USE_FOR_LIDAR_VIEW` already includes it. [common.h](include/common.h) and [LidarDevice.cpp](lidar/LidarDevice.cpp) already handle field detection and assignment.

**3. Start two processes**

On Linux, run one command in each terminal.

```bash
./run_demo ../config/lidar_config.json
./run_demo ../config/lidar_config_copy.json
```

On Windows, run one command in each PowerShell window.

```powershell
.\Release\run_demo.exe ../config/lidar_config.json
.\Release\run_demo.exe ../config/lidar_config_copy.json
```

To debug both instances in Visual Studio, launch them first and use **Debug → Attach to Process** to select the corresponding `run_demo.exe` processes. Both instances can use the same executable.

**4. Example output for two captures**

The `lidar_id` in this screenshot comes from a custom callback. The default demo prints width, height and point count.

![Two capture streams](./doc/pics/两台雷达pcap包运行结果.jpg)

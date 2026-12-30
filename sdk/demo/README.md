# run_demo

`run_demo` 读取 `config/lidar_config.json`，按 `lidar_type` 跑对应型号的接口清单，然后持续打印点云。按 Ctrl+C 退出。

接口清单的源码在 `DemoModels.cpp`。某一行被注释掉时，这次运行不会执行该步骤。

## 编译和运行

运行前请检查型号和配置。网口 S24、S360 和 TW360 会尝试写入设备参数，关闭 OTA 也不会禁用这些操作。请先阅读下方各型号的接口清单。

在 SDK 根目录执行以下命令。构建脚本会删除已有的 build 目录。

```bash
bash run.build_demo.sh
cd build
./run_demo ../config/lidar_config.json
```

不带参数时，从进程工作目录的相对路径 `../config/lidar_config.json` 读取。在 `build` 目录里运行时，这个路径就是 `sdk/config/lidar_config.json`。

Windows 使用 `run.build_demo_win.bat`，脚本会删除原 build 目录，生成 VS2019 x64 工程，编译并自动启动 `run_demo`。在项目属性的调试命令参数里填写配置文件路径，例如 `../config/lidar_config.json`。JSON 字符串中的反斜杠要写成 `\\`，或直接使用 `/`。

启动后先打印本次要做的事：模式、型号、网口或串口、OTA、算法。清单每一项打印 `true` 或 `false`，结束时汇总为 `DEMO RESULT`。设备启动后，点云回调可能与清单输出交错。

## 配置

`lidar_mode` 为 `on-line` 时使用 `on-line_config`，为 `off-line` 时使用 `off-line_config` 回放 pcap。`need_replay` 为 true 时播完循环。

`ota_config.enabled` 为 false 时跳过升级。为 true 且型号清单执行到升级步骤时使用 `firmware_path`，文件不存在则该项失败。

`algo_config.enabled` 为 true 时加载 `algo_table_path`。若 `ILidarAlgo::Create` 返回空指针，Demo 会打印错误并继续启动。关闭算法时仍需保留算法库链接。

在线模式必须提供 `on-line_config` 对象，串口型号可填 `{}`。只有串口型号会使用 `serial_config`。`serial_dual_port` 为 false 时忽略 `pcf_dual_port`。

| 开关 | 口的用法 |
| --- | --- |
| `serial_dual_port` 为 false | 只用数据口。这个口同时做配置和点云，上电后 8 秒做配置，之后改作点云接收。 |
| `serial_dual_port` 为 true，`pcf_dual_port` 为 false | 数据口一直出点云，配置口一直用于配置。没有 8 秒窗口。 |
| 两个都是 true | 两个物理口。上电后 8 秒只用配置口下发命令，之后点云从数据口和配置口分路输出。 |

双路 PCF 4M 使用串口 S24，示例：

```json
{
    "lidar_mode": "on-line",
    "lidar_type": "LT_TW360S_24_serialPort_B",
    "on-line_config": {},
    "serial_config": {
        "data_port": "/dev/ttyCH343USB0",
        "data_baudrate": 4000000,
        "control_port": "/dev/ttyCH343USB1",
        "control_baudrate": 4000000,
        "pcf_dual_port": true,
        "serial_dual_port": true
    }
}
```

设备的配置窗口从上电开始。Demo 无法检测上电时刻，从进入配置流程开始计时，若配置耗时不到 8 秒则等待剩余时间。程序应在上电后尽快运行，把配置命令放在 `Start()` 之前发完。窗口结束后配置口改作点云，再发配置命令时 ACK 会被点云线程读走，控制会话按每次 2 秒、最多 4 次重试后失败。

网口 S24 把 `lidar_type` 设为 `LT_TW360S_24_ETH`，不使用 `serial_config`。

## 型号和接口清单

| `lidar_type` | 清单 |
| --- | --- |
| `LT_TW360S_24_ETH` | S24 网口 |
| `LT_TW360S_24_serialPort_B` | S24 串口 |
| `LT_TW360S_16_serialPort_A2` | S360 |
| `LT_TW360` | TW360 |
| `LT_Scope128`、`LT_Scope128S` | Scope128 / Scope128S |
| `LT_ScopeX` | ScopeX2 |
| 其他已识别型号（含 Halo96 `LT_TW360_96`） | 只输出点云，不跑清单 |

S24 网口先等 DIF，再查询版本、SN、工作模式、温度、诊断、网络、协议、外参和线束，然后写回外参、写回线束、设置工作模式、按配置做 OTA。

S24 串口分两段。配置窗口内目前只查询 SN。窗口结束并 `Start()` 之后，再查询 DIF、版本、工作模式、温度、诊断、协议、线束和硬件版本。写外参、设置工作模式、OTA 和设置线束在 `DemoModels.cpp` 里是注释，当前不会执行。

S360 和 TW360 先检查 DIF 并查询设备信息，再写回外参、设置工作模式。S360 还会写回线束。TW360 还会设置网络和寄存器。两者都包含按配置执行的 OTA 步骤。

Scope128 / Scope128S 查询外部版本和协议类型，然后按配置做 OTA。Scope 系列的升级包接口仅支持 Linux。ScopeX2 另外查询 SN、工作模式和网络。设置工作模式和设置网络在源码里是注释。

常规流程等待 DIF 最多 30 秒，超时后跳过剩余步骤，继续等点云。配置窗口内，S24 只查询 SN，S360 最多等 DIF 500 ms，超时后继续执行控制命令。

## 设置线束

`SetLidarRingType` 只写入线束并让雷达复位，不等待恢复，也不回读。

回读在 demo 的 `DemoSetRing` 里，并且只在已经查到有效线束、`wait_dif` 为 true 时进行：

1. 调用 `SetLidarRingType`。
2. 等待 11 秒。
3. 调用 `QueryLidarRingType`，超时 3000 ms。线数来自新的一帧 DIF 第 5 字节。
4. 回读值必须等于刚写入的线数，否则打印 `ring type mismatch`，这一项为 false。

S24 网口和 S360 会走这条回读。S24 串口当前没有调用 `DemoSetRing`。

写回使用的是查询到的当前线数，不会改成另一种线束。

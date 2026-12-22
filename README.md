# ESP32-S3 micro-ROS 机器人控制器

![MCU](https://img.shields.io/badge/MCU-ESP32--S3-2F6F9F?style=flat-square)
![Framework](https://img.shields.io/badge/Framework-Arduino-00979D?style=flat-square&logo=arduino&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?style=flat-square&logo=ros&logoColor=white)
![Firmware](https://img.shields.io/badge/Firmware-v1.0.0-2E7D32?style=flat-square)

基于 **ESP32-S3** 的四轮麦克纳姆底盘控制器固件：通过 micro-ROS（WiFi / UDP）接入 **ROS 2 Humble**，一路 UART 控制四路电机驱动板，一路 UART 采集 **YDLIDAR X2** 激光雷达，对上层提供标准的 `/cmd_vel`、`/odom`、`/scan` 等 ROS 2 话题接口。

固件是标准 Arduino IDE 工程，全部源码位于 [`firmware/ESP32S3_Robot/`](firmware/ESP32S3_Robot)，配置集中在 `config.h`。

> **这台机器会动。** 首次上电前请先阅读[完整使用文档](docs/manual.md)的接线与安全章节，并将车轮架空。

## 功能亮点

| 模块 | 说明 |
|---|---|
| 四路电机控制 | UART1 接入串口四路电机驱动板（ASCII 协议 `$cmd:param#`，板载速度闭环 PID），支持 `/cmd_vel` 运动学控制、直通速度与开环 PWM 测试 |
| 麦克纳姆运动学 | 将 `linear.x / linear.y / angular.z` 分解为四轮转速；默认参数对应直径 60 mm 麦克纳姆轮，运动学矩阵可配置为四轮差速 |
| 里程计与遥测 | 由编码器计数积分计算机器人位姿与速度，发布 `/odom`、`/encoder_data`、`/battery_voltage` |
| YDLIDAR X2 驱动 | 纯协议实现，不依赖 YDLidar-SDK；支持帧校验与重同步、角度分箱（720 格 / 0.5°）、分圈双缓冲，发布 `/scan` 与 `/lidar_points` |
| micro-ROS 接入 | WiFi / UDP 连接 ROS 2 Agent，4 个订阅 + 5 个发布，带连接状态机、时间同步、掉线检测与自动重连 |
| 实时性与安全 | 电机控制固定在 Core1（20 ms 周期），通信与雷达运行在 Core0；带指令看门狗、遥测看门狗、限速、加速度限幅与故障停车 |

## 系统架构

```mermaid
flowchart LR
    subgraph PC["上位机 · ROS 2 Humble"]
        AGENT["micro-ROS Agent<br/>RViz2 / SLAM / Nav2<br/>UDP :8888"]
    end

    subgraph FW["ESP32-S3 固件"]
        ROS["micro_ros_handler<br/>通信层"]
        MRB["motor_ros_bridge<br/>速度策略 / 看门狗"]
        MP["motor_protocol<br/>运动学 / 里程计"]
        LRB["lidar_ros_bridge<br/>LaserScan / PointCloud2"]
        YDX["ydlidar_x2<br/>X2 协议解析"]
        ROS <--> MRB
        MRB <--> MP
        ROS <--> LRB
        LRB <--> YDX
    end

    subgraph HW["底盘硬件"]
        DRV["四路电机驱动板<br/>JGB37-520 ×4"]
        LID["YDLIDAR X2"]
    end

    AGENT <-->|"WiFi / UDP"| ROS
    MP -->|"UART1"| DRV
    DRV -->|"编码器 / 电池电压"| MP
    YDX <-->|"UART2"| LID
```

固件分为应用层（`ESP32S3_Robot.ino`）、通信层（`micro_ros_handler`）、语义层（`motor_ros_bridge`、`lidar_ros_bridge`）与驱动 / 算法层（`motor_protocol`、`ydlidar_x2`）。只有 `rosTask` 调用 rcl / rclc API，电机控制任务与雷达任务通过共享数据与通信层解耦。

## 硬件清单

| 部件 | 规格 |
|---|---|
| 主控 | ESP32-S3（如 ESP32-S3-DevKitC-1，N8R2 / N8R8 均可） |
| 电机 | JGB37-520 直流减速电机 ×4，12V，减速比 1:13，霍尔编码器 11 PPR |
| 电机驱动 | 串口四路电机驱动板，板载速度闭环 PID、编码器采集与电池电压采集 |
| 激光雷达 | YDLIDAR X2，三角测距，5V 供电，TTL 3.3V 串口 115200 |
| 轮子 | 麦克纳姆轮 ×4，直径 60 mm |
| 电池 | 12V（3S 锂电等） |

默认参数：编码器 11 PPR × 减速比 13:1 × 4 倍频 = 572 计数/转，轮周长约 188.50 mm，轮距 200 mm。换硬件或实际标定后请修改 `config.h`。详细引脚表、供电共地与雷达接口见[使用文档 §2](docs/manual.md)。

## ROS 2 接口

### 订阅（PC → ESP32-S3）

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 正常控制入口：`linear.x` 前后 m/s，`linear.y` 横移 m/s，`angular.z` 自转 rad/s |
| `/motor_speeds` | `std_msgs/Int32MultiArray` | 直通四轮闭环速度 ±1000，顺序 `[FL, FR, RL, RR]`，用于标定与排障 |
| `/motor_pwm` | `std_msgs/Int32MultiArray` | 开环 PWM ±3600，绕过驱动板速度闭环，**仅限台架测试** |
| `/motor_config` | `std_msgs/Float32MultiArray` | 运行期修改限速、加速度限幅、超时、几何参数与 PID，详见使用文档 §7.3 |

### 发布（ESP32-S3 → PC）

| 话题 | 类型 | 频率 | 说明 |
|---|---|---|---|
| `/encoder_data` | `std_msgs/Int32MultiArray` | 20 Hz | 四轮累计编码器计数，顺序 `[FL, FR, RL, RR]` |
| `/battery_voltage` | `std_msgs/Float32` | 1 Hz | 电池电压（V） |
| `/odom` | `nav_msgs/Odometry` | 20 Hz | 里程计位姿与机体速度 |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz | 720 格，0.5°/格，量程 0.1–8 m |
| `/lidar_points` | `sensor_msgs/PointCloud2` | 10 Hz | x / y / z float32 二维平面点云 |

> `/cmd_vel` 与直通模式互斥，最后到达的有效指令生效；任意模式下超过 `CMD_TIMEOUT_MS`（默认 500 ms）没有新指令会自动停车。固件只发布 `/odom` 数据，**不发布 TF**，PC 端需补充 `odom → base_footprint → laser_frame`。

## 快速开始

### 1. 获取代码

```bash
git clone https://github.com/resheep/microros_mecanum_base.git
```

### 2. 准备软件环境

| 组件 | 版本要求 | 说明 |
|---|---|---|
| Arduino IDE | 2.x | 打开 `firmware/ESP32S3_Robot/ESP32S3_Robot.ino` |
| esp32 core | **2.0.x**（实测 2.0.11） | micro_ros_arduino 2.0.8-humble 的预编译库基于 2.0.x，不要使用 3.x |
| micro_ros_arduino | **2.0.8-humble** | 需包含 `src/esp32s3/libmicroros.a` |
| ROS 2 | **Humble** | 与 micro-ROS Agent、客户端版本保持一致 |

安装步骤与自检项见[使用文档 §3](docs/manual.md)。

### 3. 修改配置

最少修改 `firmware/ESP32S3_Robot/config.h` 中的三个参数：

```c
#define WIFI_SSID       "你的WiFi名"      // ESP32-S3 仅支持 2.4GHz
#define WIFI_PASSWORD   "你的WiFi密码"
#define AGENT_IP        "192.168.1.100"  // 运行 Agent 的 PC 局域网 IP，不是 127.0.0.1
```

首次上车建议先按[使用文档 §4.2](docs/manual.md) 收紧限速：`MAX_LINEAR_SPEED_MPS 0.30`、`MAX_LATERAL_SPEED_MPS 0.20`、`MAX_ANGULAR_SPEED_RPS 1.00`。

### 4. 启动 PC 端 micro-ROS Agent

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6
```

确保 PC 防火墙放行 UDP 8888，且 ESP32-S3 与 PC 处于同一局域网。

### 5. 编译并烧录

在 Arduino IDE 中选择开发板 **ESP32S3 Dev Module**，按实际模组设置 Flash Size 与 PSRAM（N8R8 选 OPI PSRAM，N8R2 选 QSPI），编译并上传。串口监视器波特率 **115200**；启动后板载 WS2812 状态灯变绿表示正常运行，具体日志与灯语见[使用文档 §5](docs/manual.md)。

### 6. 标定后再发速度指令

**全程架空车轮。** 按[使用文档 §6](docs/manual.md) 完成六步标定：编码器倍频 → 轮径 → 速度满量程 → 轮序与方向 → 运动学矩阵 → 原地转 360° 验证。标定完成并落地后，再发送速度：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

## 目录结构

```text
microros_mecanum_base/
├── README.md                      项目首页：架构、接口与快速开始
├── docs/
│   └── manual.md                  完整使用文档（接线、标定、排障、安全须知）
└── firmware/
    └── ESP32S3_Robot/             Arduino 草图目录（可直接打开编译）
        ├── ESP32S3_Robot.ino      主程序：系统状态机、任务创建、状态 LED、自恢复
        ├── config.h               全局配置：WiFi、引脚、机械参数、限速、PID、安全阈值
        ├── micro_ros_handler.h    通信层：micro-ROS 实体、订阅回调、发布调度
        ├── micro_ros_handler.cpp
        ├── motor_protocol.h       驱动层：电机板串口协议、运动学、里程计
        ├── motor_protocol.cpp
        ├── motor_ros_bridge.h     语义层：速度策略、模式仲裁、看门狗
        ├── motor_ros_bridge.cpp
        ├── ydlidar_x2.h           雷达驱动：X2 协议解析、分圈分箱、双缓冲
        ├── ydlidar_x2.cpp
        ├── lidar_ros_bridge.h     语义层：LaserScan / PointCloud2 构造
        └── lidar_ros_bridge.cpp
```

固件源码已从原始归档解压为上述标准 Arduino 草图目录，目录名与主 `.ino` 文件名一致，可以直接用 Arduino IDE 打开。

## 文档

- [完整使用文档](docs/manual.md)：硬件清单、接线与供电、环境准备、`config.h` 配置、烧录与上电自检、六步标定、ROS 2 接口与 `/motor_config` 下标表、RViz2 / TF / Nav2 接入、故障排查、安全须知与命令速查

## 已知限制

- **不发布 TF**：固件只发布 `/odom`，需要 PC 端提供 `odom → base_footprint`（`robot_localization` 或简单转发节点）和 `base_footprint → laser_frame` 静态 TF。
- **驱动板上传帧格式未完全公开**：固件支持多别名与容错解析并带嗅探日志；首次上电可查看串口是否有 `未知帧 #n` 告警，把实际指令名加入别名表。
- **雷达点无强度信息**：X2 协议不提供每点强度，`LaserScan.intensities` 为常数；距离相关角度校正系数采用 YDLidar-SDK 的通用值，需要更高精度可关闭后自行标定。
- **单 Agent**：未验证多机命名空间隔离；`ROS_NAMESPACE` 可修改，但未做多实例测试。

## 安全须知

1. **上电前架空车轮**，首次运行先收紧限速，跑通后再逐步放开；不要佩戴松散衣物或让手靠近旋转的电机与雷达。
2. **不要调大 `CMD_TIMEOUT_MS`**（默认 500 ms）：这是失联时自动停车的主要保护。遥测故障（4 秒收不到编码器数据）也会强制进入故障态停车。
3. `/motor_pwm` 为开环输出、没有速度反馈，仅用于台架测试；写入 PID 参数会使驱动板重启约 0.6 秒并停转，请勿在车运行时操作。
4. 接线或电源改动后重新上电检查，不要带电插拔电机线；异常情况下直接断开电池。完整条款见[使用文档 §9](docs/manual.md)。

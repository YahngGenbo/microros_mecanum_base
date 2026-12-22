#ifndef MICRO_ROS_HANDLER_H
#define MICRO_ROS_HANDLER_H

/**
 * ============================================================================
 *  micro_ros_handler.h  —  micro-ROS(WiFi/UDP) 通信层：实体创建、订阅、发布
 * ============================================================================
 *
 *  【在整体架构中的位置】
 *
 *      ┌──────────────── micro_ros_handler ────────────────┐
 *      │  唯一的 rcl/rclc 持有者：                          │
 *      │   · rclc_support / node / executor / timer          │
 *      │   · 4 个订阅（cmd_vel / motor_speeds / motor_pwm   │
 *      │     / motor_config）                                │
 *      │   · 5 个发布（encoder_data / battery_voltage /      │
 *      │     odom / scan / lidar_points）                    │
 *      │   · 按频率调度：调用各 bridge 的 Fill 函数再 publish │
 *      └───────────┬───────────────────────┬────────────────┘
 *                  │ 回调下沉               │ 数据上浮
 *      ┌───────────▼──────────┐  ┌─────────▼──────────────┐
 *      │  motor_ros_bridge    │  │  lidar_ros_bridge      │
 *      │  （语义：速度/里程计）│  │  （语义：扫描/点云）    │
 *      └───────────┬──────────┘  └─────────┬──────────────┘
 *                  │                       │
 *      ┌───────────▼──────────┐  ┌─────────▼──────────────┐
 *      │  motor_protocol      │  │  ydlidar_x2            │
 *      │  （硬件+算法，无 ROS）│  │  （硬件协议，无 ROS）   │
 *      └──────────────────────┘  └────────────────────────┘
 *
 *  【为什么把 rcl 调用全部关在一个任务里】
 *    rcl/rclc（以及底层 XRCE-DDS 客户端）都不是线程安全的：多个任务同时
 *    rcl_publish 会破坏内部的会话/流状态，表现为随机的「发布成功但收不到」
 *    甚至直接死机。所以本层只允许被 rosTask 调用；电机任务和雷达任务只读写
 *    普通结构体，由本层的 timer 回调完成「取数据 → 发布」。
 *
 *  【为什么用 rclc timer 而不是自己算时间发布】
 *    timer 回调由 executor 在 spin 时统一调度，天然满足「只在 rosTask 上下文
 *    执行」的约束，而且频率由 rcl 层保证，不会因为 loop 抖动而漂移。
 *
 *  【为什么发布用「静态分配的消息 + 静态序列缓冲」】
 *    micro-ROS 的消息序列(Sequence)不会自动分配内存，必须由使用者提供缓冲区
 *    并设置 size/capacity。用静态数组的好处：无堆碎片、启动即可用、内存占用
 *    在编译期就确定 —— 这三点在嵌入式里都很重要（WiFi + micro-ROS 本身已经
 *    吃掉不少堆了）。
 * ============================================================================
 */

#include <Arduino.h>
#include "config.h"

/* micro-ROS 与 ROS2 消息头文件。
 * micro_ros_arduino 的 include 根就是它的 src/ 目录，因此路径形如
 *   <rclc/rclc.h>、<std_msgs/msg/int32_multi_array.h>。*/
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/float32.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <sensor_msgs/msg/point_cloud2.h>

/* ---------------------------------------------------------------------------
 *  micro-ROS 会话状态
 *
 *  与 ESP32S3_Robot.ino 的系统状态机分工：
 *    系统状态机负责「什么时候调用」，本状态机负责「连接走到哪一步了」。
 *    这样 WiFi 断开、Agent 未启动、实体已销毁三种故障各自有明确状态，
 *    主程序不需要去猜。
 * ------------------------------------------------------------------------ */
enum MicroRosState : uint8_t {
    MROS_IDLE = 0,      /* 未初始化 */
    MROS_WIFI_WAIT,     /* 正在等 WiFi 连上 */
    MROS_AGENT_WAIT,    /* WiFi 通了，正在 ping Agent */
    MROS_READY,         /* 实体已创建，可以收发 */
    MROS_ERROR          /* 出错，需要销毁重建 */
};

class MicroRosHandler {
public:
    /* ===================== 连接生命周期 ===================== */

    /** 第 1 步：连接 WiFi（带超时，不会卡死）。
     *  【为什么不让 set_microros_wifi_transports() 代劳】
     *  它内部是 `WiFi.begin(); while (WiFi.status() != WL_CONNECTED) delay(500);`
     *  —— 一个无出口的死循环。密码写错或路由器不在时，整机会永远卡在这里，
     *  连状态机、看门狗、串口日志都跑不起来，非常难排查。
     *  所以本工程先自己连（有超时），连上后再调用它，它就会立刻返回。*/
    static bool wifiConnect();

    /** 第 2 步：建立 micro-ROS 传输 + ping Agent + 创建全部 ROS 实体。
     *  只有在 WiFi 已连接的前提下调用。*/
    static bool rosInit();

    /** 销毁全部 ROS 实体。重连前必须调用：rcl 的实体在创建时会向堆申请
     *  内存，不销毁就重复 init 会内存泄漏直至分配失败。*/
    static void rosFini();

    /** 每周期调用：spin executor 一次 + 周期性 ping Agent。
     *  【只能由 rosTask 调用】*/
    static void spin();

    /* ===================== 状态查询 ===================== */

    static MicroRosState state();
    static const char*    stateName();
    static bool           isReady();
    static uint32_t       pingCount();      /* 成功 ping 次数 */
    static uint32_t       lostCount();      /* 检测到 Agent 丢失的次数 */
    static int64_t        epochNanos();     /* 时间同步后的 ROS 时间(ns)，未同步=0 */

private:
    /* ---- rcl 实体 ---- */
    static rcl_allocator_t      allocator_;
    static rclc_support_t       support_;
    static rcl_node_t           node_;
    static rclc_executor_t      executor_;
    static rcl_timer_t          timer_;

    static rcl_subscription_t   sub_cmd_vel_;
    static rcl_subscription_t   sub_motor_speeds_;
    static rcl_subscription_t   sub_motor_pwm_;
    static rcl_subscription_t   sub_motor_config_;

    static rcl_publisher_t      pub_encoder_;
    static rcl_publisher_t      pub_battery_;
    static rcl_publisher_t      pub_odom_;
    static rcl_publisher_t      pub_scan_;
    static rcl_publisher_t      pub_cloud_;

    /* ---- 消息对象 + 静态序列缓冲 ---- */
    static geometry_msgs__msg__Twist          msg_cmd_vel_;
    static std_msgs__msg__Int32MultiArray     msg_motor_speeds_;
    static std_msgs__msg__Int32MultiArray     msg_motor_pwm_;
    static std_msgs__msg__Float32MultiArray   msg_motor_config_;
    static int32_t  buf_motor_speeds_[WHEEL_COUNT];
    static int32_t  buf_motor_pwm_[WHEEL_COUNT];
    static float    buf_motor_config_[MOTOR_CONFIG_MAX_ITEMS];

    static std_msgs__msg__Int32MultiArray     msg_encoder_;
    static std_msgs__msg__Float32             msg_battery_;
    static nav_msgs__msg__Odometry            msg_odom_;
    static sensor_msgs__msg__LaserScan        msg_scan_;
    static sensor_msgs__msg__PointCloud2      msg_cloud_;
    static int32_t  buf_encoder_[WHEEL_COUNT];
    static char     str_base_frame_[24];
    static char     str_laser_frame_[24];
    static char     str_odom_frame_[24];

    static MicroRosState state_;
    static bool     entitiesCreated_;
    static bool     supportInited_;   /* rclc 没有「support 是否已初始化」的查询 API，
                                       * 自己记一个标志，避免重复 fini */
    static bool     timeSynced_;
    static uint32_t lastPingMs_;
    static uint32_t pingCount_;
    static uint32_t lostCount_;
    static uint32_t pubCounter_;

    static bool createEntities();
    static void destroyEntities();
    static void initStaticMessages();
    static void tick(rcl_timer_t* timer, int64_t lastCallTime);
};

#endif /* MICRO_ROS_HANDLER_H */

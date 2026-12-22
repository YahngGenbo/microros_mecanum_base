#ifndef MOTOR_ROS_BRIDGE_H
#define MOTOR_ROS_BRIDGE_H

/**
 * ============================================================================
 *  motor_ros_bridge.h  —  ROS 速度指令 ↔ 底盘运动 的语义桥接层
 * ============================================================================
 *
 *  【这一层到底解决什么问题】
 *    motor_protocol 只会做「数学」：给它 (vx,vy,wz) 它算出 4 个轮速，给它
 *    编码器计数它积分出位姿。但还有一堆「策略问题」不属于数学，也不属于硬件：
 *
 *      · 4 个话题都能控制电机（cmd_vel / motor_speeds / motor_pwm / motor_config），
 *        谁说了算？          → 模式仲裁（最后到达的指令生效）
 *      · WiFi 断了再也收不到停止指令怎么办？ → 指令超时看门狗
 *      · 上位机发 5m/s 这种疯狂指令怎么办？   → 限幅 + 加速度斜坡
 *      · 驱动板突然不上报编码器了怎么办？     → 遥测看门狗 + 故障停车
 *      · 运行期想改轮径/限速怎么落地？        → motor_config 解析 + 分发
 *
 *    这些策略集中放在本层。好处是：算法层保持纯粹可测试，硬件层保持简单，
 *    而「机器人行为规则」只有这一处需要读、需要改。
 *
 *  【数据流与线程边界】★ 这是本文件最需要注意的地方 ★
 *
 *     ROS 任务(executor)               电机任务(50Hz)
 *    ┌──────────────────┐            ┌───────────────────────┐
 *    │ onCmdVel()       │            │ update()              │
 *    │ onMotorSpeeds()  │──写──┐ ┌──读│  · 超时判定           │
 *    │ onMotorPwm()     │      │ │    │  · 斜坡限幅           │
 *    │ onMotorConfig()  │      ▼ ▼    │  · 逆运动学           │
 *    └──────────────────┘   ┌────────┐│  · 下发 $spd          │
 *                           │共享结构││  · 里程计积分         │
 *                           │ portMUX││  · 轮询电压           │
 *                           └────────┘└───────────────────────┘
 *
 *    两个任务通过一个用 portMUX 临界区保护的共享结构通信。
 *    【为什么用 portMUX 而不是互斥锁】临界区里只做几十字节的结构体拷贝
 *    （约 1µs），用自旋锁比 FreeRTOS 互斥量省得多，也不会引起任务切换。
 * ============================================================================
 */

#include <Arduino.h>
#include "config.h"

/* 【这一行必须放在 geometry_msgs / std_msgs 等子头文件之前】
 * 它们是 micro_ros_arduino 库 src/ 下的子路径，只有先让 Arduino 的依赖
 * 扫描器认出 micro_ros_arduino 这个库，这些 include 才解析得了。
 * 原理与踩坑经过详见 ESP32S3_Robot.ino 顶部注释。*/
#include <micro_ros_arduino.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <nav_msgs/msg/odometry.h>

/** 电机控制模式。任一时刻只有一种生效，由「最后收到的指令」决定。*/
enum MotorControlMode : uint8_t {
    MODE_IDLE = 0,      /* 无指令：输出零速（上电初始状态、超时后回到这里）*/
    MODE_CMD_VEL,       /* /cmd_vel：走完整运动学分解（正常导航用这个）*/
    MODE_DIRECT_SPEED,  /* /motor_speeds：直接给定 4 轮 ±1000（标定/排障用）*/
    MODE_OPENLOOP_PWM,  /* /motor_pwm：直接给定 4 轮 ±3600 开环（标定/排障用）*/
    MODE_FAULT          /* 故障：强制零速，直到收到新的有效指令 */
};

class MotorRosBridge {
public:
    /** 初始化：配置 /odom 消息的 frame_id 与协方差。
     *  odomFrame 与 baseFrame 指向常驻静态缓冲（由 micro_ros_handler 提供）。*/
    static void init(nav_msgs__msg__Odometry* odom,
                     char* odomFrame, char* baseFrame);

    /* ---------------- 订阅回调（由 micro_ros_handler 注册到 executor） ----------------
     * 签名必须是 void(const void*)：这是 rclc 的回调约定，参数实际类型
     * 由注册时绑定的消息决定，内部需要强转回真实类型。*/
    static void onCmdVel(const void* msgin);
    static void onMotorSpeeds(const void* msgin);
    static void onMotorPwm(const void* msgin);
    static void onMotorConfig(const void* msgin);

    /* ---------------- 周期更新（电机任务，50Hz） ---------------- */
    static void update();

    /* ---------------- 发布数据填充（ROS 任务调用） ---------------- */
    static bool fillEncoder(std_msgs__msg__Int32MultiArray* m);
    static bool fillBattery(std_msgs__msg__Float32* m);
    static bool fillOdom(nav_msgs__msg__Odometry* m);

    /* ---------------- 安全与状态 ---------------- */
    static void stopAll();                    /* 立即停车并清空指令（任何上下文中调用都安全）*/
    static MotorControlMode mode();
    static const char* modeName();
    static uint32_t cmdVelCount();            /* 收到的 cmd_vel 帧数（诊断用）*/
    static uint32_t timeoutCount();           /* 触发指令超时的次数 */
    static uint32_t faultCount();             /* 进入故障的次数 */
    static void clearFault();                 /* 手动清除故障 */
};

#endif /* MOTOR_ROS_BRIDGE_H */

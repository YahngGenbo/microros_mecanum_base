#ifndef LIDAR_ROS_BRIDGE_H
#define LIDAR_ROS_BRIDGE_H

/**
 * ============================================================================
 *  lidar_ros_bridge.h  —  雷达原始数据 → ROS LaserScan / PointCloud2 的转换层
 * ============================================================================
 *
 *  【这一层做什么】
 *    上游 ydlidar_x2 给出的是「传感器视角」的东西：
 *      · 一圈按角度分箱的距离数组（无效格 = +inf）
 *      · 一圈的原始极坐标点列表（角度 + 距离）
 *    下游 ROS 需要的是「规范消息」：
 *      · sensor_msgs/LaserScan：等角度间隔的 ranges[] + 元信息（角度范围、
 *        增量、扫描周期、量程），无效数据用 +inf
 *      · sensor_msgs/PointCloud2：二进制点云（x/y/z float32），带 PointField
 *        描述字段布局
 *
 *    本层负责这两者的映射，以及三个容易做错、做错了又很难查的地方：
 *
 *    ① 角度方向（左右镜像）
 *       X2 协议解出来的角度在包内是递增的。ROS 规定激光角度绕 +Z 逆时针为正
 *       （x 前，y 左）。本层统一按「索引 i → 角度 = angle_min + i×increment」
 *       填充，即把递增方向当作逆时针。如果装车后发现 RViz 里的地图是**左右
 *       镜像**的，把 config.h 里的 LIDAR_REVERSE_DIRECTION 改成 1 即可 ——
 *       这一个开关同时作用于 scan 与点云，保证两者永远一致。
 *
 *    ② 无效数据用 +inf 而不是 0
 *       LaserScan 的约定是「超出量程或没有回波 → +inf」。如果填 0，
 *       Nav2 会认为机器人正前方 0 米处全是障碍物，立刻判定为致命障碍并原地
 *       卡死 —— 这是新手最常踩的坑，而且现象（车不动、代价地图全红）非常
 *       具有迷惑性。
 *
 *    ③ 点云字段描述（PointField）
 *       PointCloud2 是「二进制 blob + 字段描述」，很多实现只填了 data 忘了
 *       填 fields，结果 RViz 报 "PointCloud2: no fields" 什么都显示不出来。
 *       本层显式构造 3 个 PointField(x,y,z / FLOAT32 / offset 0,4,8)，
 *       point_step=12，row_step=12×点数，is_bigendian=false，is_dense=true。
 *
 *  【内存策略】
 *    所有缓冲区都是静态数组，不用 malloc：micro-ROS 与 WiFi 已经在用堆，
 *    静态分配能让内存占用在编译期就确定，也避免长期运行后的碎片问题。
 * ============================================================================
 */

#include <Arduino.h>
#include "config.h"

/* 【这一行必须放在 sensor_msgs 子头文件之前】
 * 同 motor_ros_bridge.h 的说明：让依赖扫描器先认出 micro_ros_arduino 库。*/
#include <micro_ros_arduino.h>

#include <sensor_msgs/msg/laser_scan.h>
#include <sensor_msgs/msg/point_cloud2.h>

#include "ydlidar_x2.h"

class LidarRosBridge {
public:
    /** 初始化消息的固定部分：frame_id、序列缓冲、点云字段描述。
     *  scan/cloud 由 micro_ros_handler 持有（它负责生命周期），
     *  laserFrame 指向常驻静态缓冲。*/
    static void init(sensor_msgs__msg__LaserScan* scan,
                     sensor_msgs__msg__PointCloud2* cloud,
                     char* laserFrame);

    /** 填充 LaserScan。返回 true 表示「有新的完整一圈」可以发布；
     *  返回 false 表示没有新数据（调用方应跳过发布，不要重复发同一圈）。*/
    static bool fillScan(sensor_msgs__msg__LaserScan* scan);

    /** 填充 PointCloud2。语义同上（与 fillScan 共用同一圈的判定，
     *  所以两者发布的永远是同一帧数据，不会错位）。*/
    static bool fillCloud(sensor_msgs__msg__PointCloud2* cloud);

    /** 已发布的圈数（诊断用）*/
    static uint32_t publishedScans();

private:
    /* ---- 消息的固定字段（init 时设置一次）---- */
    static sensor_msgs__msg__LaserScan*      s_scan;
    static sensor_msgs__msg__PointCloud2*    s_cloud;

    /* ---- 序列缓冲（PointCloud2 的 data 与 fields 必须有常驻内存）---- */
    static float s_ranges[LIDAR_SCAN_BINS];
    static float s_intensities[LIDAR_SCAN_BINS];
    static uint8_t s_cloudData[LIDAR_CLOUD_MAX_POINTS * 12];  /* 12B/点 = 3×float32 */
    static sensor_msgs__msg__PointField s_fields[3];
    static char s_fieldNameX[2];
    static char s_fieldNameY[2];
    static char s_fieldNameZ[2];

    /* ---- 一圈快照的本地副本（由 YDLidarX2::copyScan 填充）---- */
    static LidarScanSnapshot s_snapshot;
    static uint32_t s_lastPublishedStamp;
    static uint32_t s_publishedScans;
    static bool     s_hasData;

    /** 取一圈新数据（fillScan / fillCloud 的公共前置）。
     *  返回 false 表示「没有新的一圈」，调用方应跳过本次发布。
     *  【为何做成成员函数】它要访问上表中的私有静态成员；
     *  做成自由函数会被 private 挡住，加 friend 又不够直观。*/
    static bool fetchNewScan();
};

#endif /* LIDAR_ROS_BRIDGE_H */

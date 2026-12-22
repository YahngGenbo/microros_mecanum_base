#include "lidar_ros_bridge.h"

#include <string.h>
#include <math.h>

#include "micro_ros_handler.h"      /* epochNanos() 用于时间戳 */

/**
 * ============================================================================
 *  lidar_ros_bridge.cpp  —  实现说明
 * ============================================================================
 *
 *  一、LaserScan 的元信息怎么算（这些数字错了 Nav2 就用不了）
 *
 *      angle_min        = 0            索引 0 对应车头正前方（本工程的约定）
 *      angle_increment  = 2π / BINS    720 格 → 0.5°
 *      angle_max        = angle_min + (BINS-1) × increment
 *      scan_time        = 1 / 实测扫描频率（从 X2 的 CT 字节解码得到，
 *                         拿不到时用 LIDAR_DEFAULT_SCAN_FREQ_HZ 兜底）
 *      time_increment   = scan_time / BINS
 *      range_min/max    = config.h 中的量程设置
 *
 *      【为什么 angle_max 不是 2π】最后一格的中心角是 (BINS-1)×increment，
 *      如果写成 2π，消费者按 angle_min + i×increment 反推角度时，
 *      最后一格会算出 2π = 0°，与第一格重合。差一个 increment 在 720 格时
 *      只有 0.5°，但在 360 格（1°）时会让建图出现可见的重影。
 *
 *  二、为什么必须「有新圈才发」
 *      X2 的扫描频率约 8Hz，而 ROS_PUB_TICK_MS 是 50ms（20Hz）。
 *      如果不判断新圈，同一圈数据会被发 2~3 次。危害有两个：
 *        · 浪费 WiFi 带宽（LaserScan 720 点约 3KB，重复发很可观）；
 *        · 更严重的是 Nav2 会把「同一时刻的同一份数据」当成多次独立观测，
 *          在运动中对同一障碍物做多次射线投射，导致代价地图出现
 *          「鬼影」障碍物。所以这里用「圈时间戳是否变化」作为唯一判据。
 *
 *  三、宏 LIDAR_QUALITY_DEFAULT 的用途
 *      X2 的数据包里**没有**每个点的信号质量字段（这一点和 X4 的部分固件
 *      不同，SDK 里是直接给一个常数 NODE_DEFAULT_QUALITY=10）。
 *      所以 intensities 只能填常数。这不是偷懒，而是协议本身不提供 ——
 *      如果你的应用需要强度信息，只能换雷达型号（例如 X4 Pro）。
 * ============================================================================
 */

/* ======================= 静态成员定义 ======================= */

sensor_msgs__msg__LaserScan*   LidarRosBridge::s_scan  = nullptr;
sensor_msgs__msg__PointCloud2* LidarRosBridge::s_cloud = nullptr;

float   LidarRosBridge::s_ranges[LIDAR_SCAN_BINS];
float   LidarRosBridge::s_intensities[LIDAR_SCAN_BINS];
uint8_t LidarRosBridge::s_cloudData[LIDAR_CLOUD_MAX_POINTS * 12];
sensor_msgs__msg__PointField LidarRosBridge::s_fields[3];
char    LidarRosBridge::s_fieldNameX[2];
char    LidarRosBridge::s_fieldNameY[2];
char    LidarRosBridge::s_fieldNameZ[2];

LidarScanSnapshot LidarRosBridge::s_snapshot;
uint32_t LidarRosBridge::s_lastPublishedStamp = 0;
uint32_t LidarRosBridge::s_publishedScans = 0;
bool     LidarRosBridge::s_hasData = false;

/** 配置一个 PointField 的名字（PointField.name 是 String，需要常驻缓冲）*/
static void setFieldName(sensor_msgs__msg__PointField& f, char* buf, char c) {
    buf[0] = c;
    buf[1] = '\0';
    f.name.data     = buf;
    f.name.size     = 1;
    f.name.capacity = 2;
}

uint32_t LidarRosBridge::publishedScans() { return s_publishedScans; }

/* ============================================================================
 *  初始化（由 micro_ros_handler::initStaticMessages 调用一次）
 * ==========================================================================*/
void LidarRosBridge::init(sensor_msgs__msg__LaserScan* scan,
                          sensor_msgs__msg__PointCloud2* cloud,
                          char* laserFrame) {
    s_scan  = scan;
    s_cloud = cloud;
    s_lastPublishedStamp = 0;
    s_publishedScans = 0;
    s_hasData = false;

    for (uint16_t i = 0; i < LIDAR_SCAN_BINS; i++) {
        s_ranges[i]      = INFINITY;     /* 初值就是「无效」，符合 LaserScan 约定 */
        s_intensities[i] = (float)LIDAR_QUALITY_DEFAULT;
    }
    memset(s_cloudData, 0, sizeof(s_cloudData));
    memset(s_snapshot.rangeM, 0, sizeof(s_snapshot.rangeM));

    /* ---------------- LaserScan 固定字段 ---------------- */
    if (s_scan) {
        if (laserFrame) {
            const size_t n = strlen(laserFrame);
            s_scan->header.frame_id.data     = laserFrame;
            s_scan->header.frame_id.size     = n;
            s_scan->header.frame_id.capacity = n + 1;
        }
        s_scan->angle_min       = 0.0f;
        s_scan->angle_increment = (2.0f * (float)PI) / (float)LIDAR_SCAN_BINS;
        /* 最后一格的中心角，不是 2π —— 见文件头 §一 的说明 */
        s_scan->angle_max       = s_scan->angle_min +
                                  (float)(LIDAR_SCAN_BINS - 1) * s_scan->angle_increment;
        s_scan->scan_time       = 1.0f / LIDAR_DEFAULT_SCAN_FREQ_HZ;   /* 每次发布时用实测值刷新 */
        s_scan->time_increment  = s_scan->scan_time / (float)LIDAR_SCAN_BINS;
        s_scan->range_min       = LIDAR_RANGE_MIN_M;
        s_scan->range_max       = LIDAR_RANGE_MAX_M;

        s_scan->ranges.data      = s_ranges;
        s_scan->ranges.size      = LIDAR_SCAN_BINS;
        s_scan->ranges.capacity  = LIDAR_SCAN_BINS;
        s_scan->intensities.data     = s_intensities;
        s_scan->intensities.size     = LIDAR_SCAN_BINS;
        s_scan->intensities.capacity = LIDAR_SCAN_BINS;
    }

    /* ---------------- PointCloud2 固定字段 ---------------- */
    if (s_cloud) {
        if (laserFrame) {
            const size_t n = strlen(laserFrame);
            s_cloud->header.frame_id.data     = laserFrame;
            s_cloud->header.frame_id.size     = n;
            s_cloud->header.frame_id.capacity = n + 1;
        }

        /* 3 个字段：x/y/z，都是 FLOAT32，偏移 0/4/8。
         * datatype 的取值来自 sensor_msgs/PointField.msg 的定义：
         *   INT8=1 UINT8=2 INT16=3 UINT16=4 INT32=5 UINT32=6
         *   FLOAT32=7 FLOAT64=8
         * micro-ROS 生成的 C 头文件里没有把这些常量定义成宏，
         * 所以这里用字面量 7 并在此处标注来源。*/
        const uint8_t DT_FLOAT32 = 7;

        setFieldName(s_fields[0], s_fieldNameX, 'x');
        s_fields[0].offset   = 0;
        s_fields[0].datatype = DT_FLOAT32;
        s_fields[0].count    = 1;

        setFieldName(s_fields[1], s_fieldNameY, 'y');
        s_fields[1].offset   = 4;
        s_fields[1].datatype = DT_FLOAT32;
        s_fields[1].count    = 1;

        setFieldName(s_fields[2], s_fieldNameZ, 'z');
        s_fields[2].offset   = 8;
        s_fields[2].datatype = DT_FLOAT32;
        s_fields[2].count    = 1;

        s_cloud->fields.data     = s_fields;
        s_cloud->fields.size     = 3;
        s_cloud->fields.capacity = 3;

        s_cloud->height       = 1;                    /* 无序点云约定：height=1 */
        s_cloud->width        = 0;                    /* 每次填充时更新为点数 */
        s_cloud->is_bigendian = false;                /* x86/ARM/ESP32 都是小端 */
        s_cloud->point_step   = 12;                   /* 3 × float32 */
        s_cloud->row_step     = 0;                    /* 每次填充时更新 */
        s_cloud->is_dense     = true;                 /* 我们只放有效点 */
        s_cloud->data.data     = s_cloudData;
        s_cloud->data.size     = 0;
        s_cloud->data.capacity = sizeof(s_cloudData);
    }

    LOG_I("雷达ROS桥接就绪: %d 格(%.2f°/格) 量程 %.2f~%.2fm",
          LIDAR_SCAN_BINS, 360.0f / (float)LIDAR_SCAN_BINS,
          LIDAR_RANGE_MIN_M, LIDAR_RANGE_MAX_M);
}

/* ============================================================================
 *  时间戳工具：优先用与 Agent 同步后的 ROS 时间
 * ==========================================================================*/
static void stampNow(std_msgs__msg__Header& h) {
    const int64_t ns = MicroRosHandler::epochNanos();
    if (ns > 0) {
        h.stamp.sec     = (int32_t)(ns / 1000000000LL);
        h.stamp.nanosec = (uint32_t)(ns % 1000000000LL);
    } else {
        /* 未同步：退化成本地上电时间。语义不同但单调递增，
         * 至少不会出现「时间戳比 TF 新很多」导致的 extrapolation 错误。*/
        const uint32_t ms = millis();
        h.stamp.sec     = (int32_t)(ms / 1000u);
        h.stamp.nanosec = (uint32_t)((ms % 1000u) * 1000000u);
    }
}

/** 取一圈新数据。返回 false 表示「没有新圈」。
 *  这个函数是 fillScan/fillCloud 的公共前置：两者共用同一个判据，
 *  保证 scan 与点云永远是同一帧数据（否则 RViz 里会看到两者错位）。*/
bool LidarRosBridge::fetchNewScan() {
    if (!YDLidarX2::copyScan(s_snapshot)) return false;   /* 一圈都没凑齐 */
    if (!s_snapshot.valid) return false;

    const uint32_t stamp = s_snapshot.stampMs;
    if (s_hasData && stamp == s_lastPublishedStamp) {
        return false;                       /* 还是上次那圈，不重复发 */
    }
    s_lastPublishedStamp = stamp;
    s_hasData = true;
    return true;
}

/* ============================================================================
 *  填充 LaserScan
 * ==========================================================================*/
bool LidarRosBridge::fillScan(sensor_msgs__msg__LaserScan* scan) {
    if (!scan || !s_scan) return false;
    if (scan != s_scan) {
        /* 防御性检查：调用方传进来的消息必须就是 init 时配置好的那一个，
         * 否则序列指针会对不上（表现为发布出去全是 0）。*/
        LOG_E("fillScan: 消息对象与 init 时不一致");
        return false;
    }
    if (!fetchNewScan()) return false;

    /* ---- 分箱数据直接拷进 ranges ----
     * 驱动内部已经做完了：角度归一化、方向处理、量程过滤、"保留最近点"。
     * 无效格保持 INFINITY（初值就是），这正是 LaserScan 要求的表示法。*/
    memcpy(s_ranges, s_snapshot.rangeM, sizeof(s_ranges));
    /* intensities 是常数：X2 协议不提供每点强度（见文件头 §三）*/
    for (uint16_t i = 0; i < LIDAR_SCAN_BINS; i++) {
        s_intensities[i] = (float)LIDAR_QUALITY_DEFAULT;
    }

    /* ---- 用实测扫描频率刷新时间元信息 ----
     * scan_freq 来自 X2 的 CT 字节（硬件给的，比用 millis 估算准）。
     * 拿不到时驱动已经用 LIDAR_DEFAULT_SCAN_FREQ_HZ 兜底了。*/
    const float f = (s_snapshot.scanFreqHz > 1.0f) ? s_snapshot.scanFreqHz
                                                   : LIDAR_DEFAULT_SCAN_FREQ_HZ;
    scan->scan_time      = 1.0f / f;
    scan->time_increment = scan->scan_time / (float)LIDAR_SCAN_BINS;

    stampNow(scan->header);
    s_publishedScans++;
    return true;
}

/* ============================================================================
 *  填充 PointCloud2
 * ==========================================================================*/
bool LidarRosBridge::fillCloud(sensor_msgs__msg__PointCloud2* cloud) {
    if (!cloud || !s_cloud) return false;
    if (cloud != s_cloud) {
        LOG_E("fillCloud: 消息对象与 init 时不一致");
        return false;
    }
    if (!fetchNewScan()) return false;

    /* ---- 极坐标 → 笛卡尔坐标 ----
     * 角度约定与 LaserScan 完全一致（索引 i ↔ 角度 i×increment），
     * 所以：x = d·cos(a)，y = d·sin(a)，z = 0（2D 雷达，位于激光平面内）。
     *
     * 【为什么这里不再做一次方向翻转】因为驱动在分箱时已经把方向处理好了，
     * 快照里的 angleDeg 就是最终角度。两处各翻一次等于没翻，
     * 而且会让 scan 与 cloud 不一致 —— 这是必须避免的。*/
    const uint16_t n = (s_snapshot.cloudCount < LIDAR_CLOUD_MAX_POINTS)
                     ? s_snapshot.cloudCount : (uint16_t)LIDAR_CLOUD_MAX_POINTS;
    float* out = (float*)s_cloudData;

    for (uint16_t i = 0; i < n; i++) {
        const float aRad = s_snapshot.cloud[i].angleDeg * (float)DEG_TO_RAD;
        const float d    = s_snapshot.cloud[i].distM;
        out[i * 3 + 0] = d * cosf(aRad);
        out[i * 3 + 1] = d * sinf(aRad);
        out[i * 3 + 2] = 0.0f;
    }

    cloud->width    = n;
    cloud->height   = 1;
    cloud->row_step = n * cloud->point_step;
    cloud->data.size = (size_t)n * 12;      /* 12 字节/点 */
    cloud->is_dense = true;                 /* 缓存里只有通过量程过滤的点 */

    stampNow(cloud->header);
    return true;
}

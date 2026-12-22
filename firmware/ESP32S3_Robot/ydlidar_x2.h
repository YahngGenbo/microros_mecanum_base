#ifndef YDLIDAR_X2_H
#define YDLIDAR_X2_H

/**
 * ============================================================================
 *  ydlidar_x2.h  —  YDLIDAR X2 三角测距激光雷达驱动（纯协议实现，无第三方依赖）
 * ============================================================================
 *
 *  【为什么自己实现而不用现成库】
 *    X2 的上传协议非常简单（固定 10 字节包头 + N×2 字节距离），自己实现的好处是：
 *      · 不引入 YDLidar-SDK（几十 MB，面向 Linux/CMake，塞不进 Arduino）；
 *      · RPLIDAR 风格的「必须先发 0xA5 启动命令」驱动对 X2 不适用 ——
 *        X2 上电即自动连续扫描，发那种命令没有任何意义；
 *      · 能把「丢包重同步 / 校验失败 / 角度跨零点 / 距离相关角度误差」这些
 *        现场问题在自己手里处理干净。
 *
 *  【X2 数据包格式】（依据 YDLidar-SDK 的 X2/X4 实现与 kaiaai/LDS 库）
 *
 *    字节偏移   含义
 *    --------   ----------------------------------------------------------
 *      0       帧头 1 = 0xAA   ┐ 注意：SDK 里宏是 PH=0x55AA，而它作为 16bit
 *      1       帧头 2 = 0x55   ┘ 小端写入串口时先发的是低字节 0xAA。
 *                               网上很多资料写「帧头 0x55 0xAA」，那是把宏
 *                               当大端念了。本驱动默认两种顺序都接受
 *                               （见 config.h 的 LIDAR_HEADER_ORDER），
 *                               所以这个坑不会影响你。
 *      2       CT  包类型：bit0=1 表示本包是新一圈的第一个包；
 *                        bit[7:1] = 扫描频率 × 10（例：CT=0x50 → 8.0Hz）
 *      3       LEN 本包采样点个数（每点 2 字节）
 *      4..5    起始角 FSA（16bit 小端，见下方「角度编码」）
 *      6..7    结束角 LSA
 *      8..9    校验和（16bit 小端，XOR）
 *      10..    LEN × 2 字节的采样点，每点 16bit 小端 = 距离
 *
 *  【角度编码】16bit 字段的 bit0 恒为 1（相当于一个校验位），
 *    真正的角度 q6 = (字段值 >> 1)，单位是 1/64 度。
 *      · 分辨率 1/64° = 0.015625°，整圈 = 360×64 = 23040 个 q6 单位
 *      · 所以「跨 0 点」的判据是 FSA>17280(=270°) 且 LSA<5760(=90°)
 *    这个 bit0 校验位非常有用：若收到的第 5/7 字节 bit0 是 0，说明帧头是
 *    数据里的巧合（撞上来的），立刻丢弃重同步，避免解出荒谬的角度。
 *
 *  【距离编码】16bit 小端，单位 1/4 mm。即 距离(米) = 原始值 / 4000。
 *    量程 0.1m~8m 对应原始值 400~32000，正好塞进 16bit。
 *
 *  【校验和算法】（必须与 SDK 完全一致，否则一个包都收不到）
 *    cs  = 0x55AA
 *    cs ^= (CT | (LEN << 8))        ← 两个字节拼成一个 16bit 再异或
 *    cs ^= FSA 原始值                ← 注意用「未右移」的原始 16bit
 *    cs ^= LSA 原始值
 *    cs ^= 每个采样点的 16bit 距离值
 *    最后与包内第 8..9 字节（小端）比较
 *
 *  【距离相关角度校正】三角测距的固有几何误差：同一个真实方向上的目标，
 *    距离不同时解算出的角度会偏移。X2 的基线 21.8mm、焦距 155.3mm：
 *      校正量(弧度) = atan( (21.8 × (155.3 - d) / 155.3) / d )，d 为距离(mm)
 *    再乘 3666.93 换算成 q6 度（= 64 × 180/π = 3666.93）。
 *    不做这个校正，近距离物体的角度会差好几度，直接导致建图错位。
 * ============================================================================
 */

#include <Arduino.h>
#include "config.h"

/** 一个原始激光点（极坐标）。用于 PointCloud2 发布。*/
struct LidarPoint {
    float angleDeg;     /* 角度，度。0 = 车头正前方，顺时针增加 */
    float distM;        /* 距离，米 */
};

/** 一圈完整扫描的快照（角度分箱后的规整栅格 + 原始点缓存）
 *
 *  【为什么用「分箱」而不是直接存原始点列表】
 *    sensor_msgs/LaserScan 要求角度是**等间隔**的（angle_min + i×angle_increment），
 *    而 X2 的原始点角度严格来说是插值出来的，跨包/丢包时会出现角度缺口。
 *    分箱后每个角度格要么有值要么是 +inf，正好符合 LaserScan 的定义，
 *    也让 Nav2 的射线投射算法省心。
 *
 *  【内存占用】rangeM 720×4B = 2880B，cloud 512×8B = 4096B，共约 7KB。
 *    驱动内部有两份（双缓冲）+ 一份工作缓冲，合计约 21KB 静态 RAM。
 *    若 RAM 紧张，减小 LIDAR_CLOUD_MAX_POINTS 或 LIDAR_SCAN_BINS 即可。 */
struct LidarScanSnapshot {
    float      rangeM[LIDAR_SCAN_BINS];       /* 每格距离(m)，无有效点 = INFINITY */
    LidarPoint cloud[LIDAR_CLOUD_MAX_POINTS]; /* 本圈原始点（点云发布用）*/
    uint16_t   cloudCount;                    /* 原始点个数 */
    uint32_t   validPoints;                   /* 有值的角度格数 */
    uint32_t   rawPoints;                     /* 本圈收到的原始点总数（含被过滤掉的）*/
    uint32_t   stampMs;                       /* 本圈结束时刻（millis）*/
    float      scanFreqHz;                    /* 本圈扫描频率（由 CT 字节解码）*/
    bool       valid;                         /* 有效点数是否达到门限 */
};

/** 驱动运行统计（诊断用，判断雷达是否健康、丢包是否严重）*/
struct LidarStats {
    uint32_t bytes;          /* 累计接收字节 */
    uint32_t packetsOk;      /* 校验通过的包数 */
    uint32_t packetsBad;     /* 校验失败的包数（正常应极少）*/
    uint32_t syncLost;       /* 帧头失步/重同步次数 */
    uint32_t points;         /* 累计有效点 */
    uint32_t scans;          /* 累计完成圈数 */
    float    scanFreqHz;     /* 最近一次解码的扫描频率 */
    uint32_t lastDataMs;     /* 最近一次收到数据的时刻 */
    uint8_t  headerOrderUsed;/* 实际生效的帧头顺序：1=AA55  2=55AA  0=尚未同步 */
};

class YDLidarX2 {
public:
    /** 初始化串口。X2 上电即自动扫描，本函数不发送任何启动命令。*/
    static bool begin();

    /** 从 UART 抽干数据并解析，返回本次处理的字节数。
     *  【必须由专用任务高频调用】X2 每秒约 3000 点 ≈ 6.5KB/s，
     *  调用间隔过长会丢数据（UART 接收缓冲默认仅 256 字节）。*/
    static uint16_t update();

    /** 雷达是否正在出数据 */
    static bool isStreaming();

    /** 拷贝一份最新的完整扫描。用引用传参，避免 7KB 结构体在栈上按值拷贝。*/
    static bool copyScan(LidarScanSnapshot& out);

    static const LidarStats& stats();

    /** X2L 电机控制：该脚「悬空(输入高阻)=转，拉高=停」，与常规使能脚相反。
     *  未配置 LIDAR_MOTOR_PIN 时为空操作（标准 X2 为 4pin，没有这个脚）。*/
    static void enableMotor(bool on);

    /* ---- 设备信息/健康查询（可选；X2 正常工作用不到，默认不调用）----
     * 命令帧：0xA5 <cmd>；响应帧头：0xA5 0x5A <4B:长度(30bit)+子类型(2bit)> <type> <payload> */
    static void requestDeviceInfo();     /* 发 0xA5 0x90 */
    static void requestHealth();         /* 发 0xA5 0x92 */

private:
    /* ---- 解析状态机状态 ---- */
    enum RxState : uint8_t {
        ST_H1 = 0, ST_H2, ST_CT, ST_LEN,
        ST_FSA_L, ST_FSA_H, ST_LSA_L, ST_LSA_H,
        ST_CS_L, ST_CS_H, ST_SMP_L, ST_SMP_H
    };

    static void parserReset();
    static void rxByte(uint8_t b, uint32_t nowMs);
    static void finishPacket(uint32_t nowMs);
    static void addPoint(float angleDeg, float distM);
    static void commitScan(uint32_t nowMs);
};

#endif /* YDLIDAR_X2_H */

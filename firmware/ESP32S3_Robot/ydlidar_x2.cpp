#include "ydlidar_x2.h"

#include <string.h>
#include <math.h>

/**
 * ============================================================================
 *  ydlidar_x2.cpp  —  X2 协议解析实现
 * ============================================================================
 *
 *  【实现结构】
 *    update()        —— 从 UART 抽字节（限定单次上限，避免长时间独占 CPU）
 *      └ rxByte()    —— 12 状态逐字节状态机，一个包解析完立即校验
 *          └ finishPacket() —— 校验 + 角度插值 + 距离校正 + 逐点入箱
 *              ├ addPoint()   —— 距离过滤 + 角度分箱 + 点云缓存
 *              └ commitScan() —— 一圈结束：双缓冲交换，供 ROS 任务安全读取
 *
 *  【双缓冲的意义】
 *    ROS 任务随时可能来取一整圈数据，而雷达任务正在往下一圈里写。
 *    如果共用一个缓冲，取到的数据会是「半圈旧 + 半圈新」的撕裂数据，
 *    在 RViz 里表现为诡异的扇形错位（很难查）。
 *    做法：准备 A/B 两块缓冲；写的时候永远写「不是当前 ready 的那块」，
 *    写完整圈后再把 ready 指针切过去 —— 读者永远拿到完整的一圈。
 *    这是单生产者单消费者场景下最省事且零锁开销的方案。
 *
 *  【为什么用「每圈提交」而不是「每包提交」】
 *    LaserScan 语义是「一圈的数据」。X2 一圈约 375 个点、被拆成十几个包，
 *    必须凑齐一圈才算一帧。跨圈判据就是 CT 字节的 bit0（SDK 里叫
 *    CT_RING_START），它是硬件给出的、最可靠的圈边界。
 * ============================================================================
 */

/* ======================= 内部静态状态 ======================= */

static LidarStats s_stats;

/* --- 解析状态机 --- */
static uint8_t  s_state;
static uint16_t s_csCal;            /* 正在累加的校验和 */
static uint16_t s_sampleNumAndCt;   /* CT | (LEN<<8)，参与校验 */
static uint16_t s_fsaRaw;           /* 起始角（右移后的 q6 值）*/
static uint16_t s_lsaRaw;           /* 结束角（右移后的 q6 值）*/
static uint16_t s_lsaCal;           /* 结束角原始值，参与校验 */
static uint16_t s_checkSum;         /* 包内携带的校验和 */
static uint8_t  s_ct;               /* CT 字节 */
static uint8_t  s_sampleNum;        /* 本包采样点数 */
static uint16_t s_samples[LIDAR_MAX_SAMPLES_PER_PACKET];
static uint16_t s_sampleIdx;
static uint8_t  s_sampleLo;         /* 采样点低字节暂存 */
static uint8_t  s_h1Byte;           /* 收到的第一个帧头字节（用于判定实际顺序）*/
static float    s_lastIntervalQ6;   /* 上一个有效包的角度间隔（q6），用于异常包兜底 */
static bool     s_headerLocked;     /* 是否已确认帧头顺序（确认后用于日志/统计）*/
static uint32_t s_idleBytes;        /* 连续未同步上的字节数（用于诊断提示）*/

/* --- 扫描缓冲（双缓冲 + 工作缓冲）--- */
static LidarScanSnapshot s_bufA;
static LidarScanSnapshot s_bufB;
static volatile uint8_t  s_readyIdx;     /* 0=还没有完整圈  1=A 就绪  2=B 就绪 */
static float             s_work[LIDAR_SCAN_BINS];
static LidarPoint        s_workCloud[LIDAR_CLOUD_MAX_POINTS];
static uint16_t          s_workCloudCount;
static uint32_t          s_workValidPoints;
static uint32_t          s_workRawPoints;

/* ======================= 初始化 ======================= */

void YDLidarX2::parserReset() {
    s_state       = ST_H1;
    s_sampleIdx   = 0;
    s_sampleNum   = 0;
    s_csCal       = 0x55AA;
    s_fsaRaw      = 0;
    s_lsaRaw      = 0;
    s_lsaCal      = 0;
    s_checkSum    = 0;
    s_sampleNumAndCt = 0;
}

bool YDLidarX2::begin() {
    memset(&s_stats, 0, sizeof(s_stats));
    parserReset();
    s_readyIdx        = 0;
    s_headerLocked    = false;
    s_idleBytes       = 0;
    s_lastIntervalQ6  = 0.0f;
    s_workCloudCount  = 0;
    s_workValidPoints = 0;
    s_workRawPoints   = 0;
    for (uint16_t i = 0; i < LIDAR_SCAN_BINS; i++) s_work[i] = INFINITY;

    /* 接收缓冲放大到 1KB。
     * 【为什么必须做】ESP32 Arduino 的 HardwareSerial 默认 RX 缓冲只有 256 字节，
     * 而 X2 每秒吐 6.5KB。如果解析任务被 WiFi 协议栈抢占 40ms，256 字节的
     * 缓冲就会溢出丢数据，表现为随机的角度缺口。1KB 能扛住约 150ms 的阻塞。*/
    LIDAR_SERIAL.setRxBufferSize(1024);
    LIDAR_SERIAL.begin(LIDAR_BAUDRATE, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
    LIDAR_SERIAL.setTimeout(0);
    delay(50);
    while (LIDAR_SERIAL.available() > 0) LIDAR_SERIAL.read();   /* 清掉上电噪声 */

    /* X2L 的电机使能脚：悬空(输入)=转。标准 X2(4pin) 没有这个脚，此时为空操作。*/
    enableMotor(true);

    LOG_I("雷达串口就绪: UART RX=GPIO%d TX=GPIO%d @%d（X2 上电自动扫描，无需启动命令）",
          LIDAR_RX_PIN, LIDAR_TX_PIN, LIDAR_BAUDRATE);
    LOG_I("雷达角度分箱 %d 格（%.2f°/格），量程 %.2f~%.2fm",
          LIDAR_SCAN_BINS, 360.0f / (float)LIDAR_SCAN_BINS,
          LIDAR_RANGE_MIN_M, LIDAR_RANGE_MAX_M);
    return true;
}

/* ======================= 数据抽取 ======================= */

uint16_t YDLidarX2::update() {
    uint16_t processed = 0;
    const uint32_t now = millis();

    /* 单次最多处理 1024 字节后返回：
     * 一包最大 64 点 ≈ 138 字节，1024 字节约 7 个包，处理耗时 < 1ms，
     * 不会让雷达任务长时间不让出 CPU。*/
    while (processed < 1024) {
        int b = LIDAR_SERIAL.read();
        if (b < 0) break;
        rxByte((uint8_t)b, now);
        processed++;
    }
    if (processed > 0) s_stats.bytes += processed;
    return processed;
}

/* ======================= 逐字节状态机 ======================= */

void YDLidarX2::rxByte(uint8_t b, uint32_t nowMs) {
    switch (s_state) {

    /* ---- 帧头第一个字节 ----
     * 分三种配置（见 config.h 的 LIDAR_HEADER_ORDER）：
     *   0=自动  接受 0xAA 或 0x55 作为首字节（默认，最省心）
     *   1=固定  只接受 0xAA（SDK 的 0x55AA 小端落地顺序）
     *   2=固定  只接受 0x55（部分资料/固件的顺序）                        */
    case ST_H1:
        if ((LIDAR_HEADER_ORDER == 0 || LIDAR_HEADER_ORDER == 1) && b == 0xAA) {
            s_h1Byte = 0xAA;
            s_csCal  = 0x55AA;          /* 校验种子恒为宏值 0x55AA，与字节序无关 */
            s_state  = ST_H2;
            return;
        }
        if ((LIDAR_HEADER_ORDER == 0 || LIDAR_HEADER_ORDER == 2) && b == 0x55) {
            s_h1Byte = 0x55;
            s_csCal  = 0x55AA;
            s_state  = ST_H2;
            return;
        }
        /* 不是帧头字节：记为噪声。连续收了很多噪声还没同步上，
         * 通常意味着帧头顺序配置不对或接线有问题，这里给一次提示。*/
        if (++s_idleBytes == LIDAR_HEADER_SWAP_BYTES) {
            LOG_W("已连续收到 %lu 字节仍未同步到任何有效数据包，请检查："
                  "① 雷达 TX 是否接到 ESP32 GPIO%d ② 波特率是否 115200 "
                  "③ LIDAR_HEADER_ORDER 是否需改为 %d",
                  (unsigned long)s_idleBytes, LIDAR_RX_PIN,
                  (LIDAR_HEADER_ORDER == 1) ? 2 : 1);
        }
        return;

    /* ---- 帧头第二个字节 ---- */
    case ST_H2: {
        const uint8_t expect = (s_h1Byte == 0xAA) ? 0x55 : 0xAA;
        if (b == expect) {
            s_state = ST_CT;
            return;
        }
        /* 不匹配：当前字节有可能是「新的首字节」，用同一套规则重新判断，
         * 避免丢掉一个真实帧头（例如数据里出现 0xAA 0xAA 0x55 的情况）。*/
        s_state = ST_H1;
        if (b == 0xAA && (LIDAR_HEADER_ORDER == 0 || LIDAR_HEADER_ORDER == 1)) {
            s_h1Byte = 0xAA; s_state = ST_H2;
        } else if (b == 0x55 && (LIDAR_HEADER_ORDER == 0 || LIDAR_HEADER_ORDER == 2)) {
            s_h1Byte = 0x55; s_state = ST_H2;
        }
        return;
    }

    /* ---- CT 包类型 ---- */
    case ST_CT:
        s_ct = b;
        s_sampleNumAndCt = b;              /* 低字节 */
        s_state = ST_LEN;
        return;

    /* ---- LEN 采样点数 ---- */
    case ST_LEN:
        s_sampleNum = b;
        s_sampleNumAndCt += (uint16_t)((uint16_t)b << 8);   /* 高字节，参与校验 */
        /* 点数合法性检查：0 或者超过缓冲 → 说明这个帧头是巧合撞上的，重同步。
         * 这一步能挡掉绝大多数误同步，比只靠校验和更早发现问题。*/
        if (s_sampleNum == 0 || s_sampleNum > LIDAR_MAX_SAMPLES_PER_PACKET) {
            s_stats.syncLost++;
            parserReset();
            return;
        }
        s_sampleIdx = 0;
        s_state = ST_FSA_L;
        return;

    /* ---- 起始角低字节（bit0 必须是 1，这是硬件给的校验位）---- */
    case ST_FSA_L:
        if ((b & 0x01) == 0) { s_stats.syncLost++; parserReset(); return; }
        s_fsaRaw = b;
        s_state  = ST_FSA_H;
        return;
    case ST_FSA_H:
        s_fsaRaw += (uint16_t)((uint16_t)b << 8);
        s_csCal  ^= s_fsaRaw;              /* 用「未右移」的原始值参与校验 */
        s_fsaRaw >>= 1;                    /* 去掉校验位，得到 q6 角度 */
        s_state   = ST_LSA_L;
        return;

    /* ---- 结束角 ---- */
    case ST_LSA_L:
        if ((b & 0x01) == 0) { s_stats.syncLost++; parserReset(); return; }
        s_lsaRaw = b;
        s_state  = ST_LSA_H;
        return;
    case ST_LSA_H:
        s_lsaRaw += (uint16_t)((uint16_t)b << 8);
        s_lsaCal  = s_lsaRaw;
        s_lsaRaw >>= 1;
        s_state   = ST_CS_L;
        return;

    /* ---- 校验和（包内携带）---- */
    case ST_CS_L:
        s_checkSum = b;
        s_state    = ST_CS_H;
        return;
    case ST_CS_H:
        s_checkSum += (uint16_t)((uint16_t)b << 8);
        s_state     = ST_SMP_L;
        return;

    /* ---- 采样点（每点 2 字节小端）---- */
    case ST_SMP_L:
        s_sampleLo = b;
        s_state    = ST_SMP_H;
        return;
    case ST_SMP_H: {
        const uint16_t word = (uint16_t)(s_sampleLo | ((uint16_t)b << 8));
        s_csCal ^= word;
        s_samples[s_sampleIdx++] = word;
        if (s_sampleIdx >= s_sampleNum) {
            s_state = ST_H1;               /* 先把状态复位再处理，避免状态残留 */
            finishPacket(nowMs);
        } else {
            s_state = ST_SMP_L;
        }
        return;
    }

    default:
        parserReset();
        return;
    }
}

/* ======================= 包处理 ======================= */

void YDLidarX2::finishPacket(uint32_t nowMs) {
    /* ---- 1) 校验和 ---- */
    uint16_t cs = s_csCal;
    cs ^= s_sampleNumAndCt;     /* CT | (LEN<<8) */
    cs ^= s_lsaCal;             /* 结束角原始值 */
    if (cs != s_checkSum) {
        s_stats.packetsBad++;
        s_stats.syncLost++;
        return;                 /* 校验失败：整包丢弃，一个点都不用 */
    }

    s_stats.packetsOk++;
    s_stats.lastDataMs = nowMs;
    s_idleBytes = 0;
    if (!s_headerLocked) {
        s_headerLocked = true;
        s_stats.headerOrderUsed = (s_h1Byte == 0xAA) ? 1 : 2;
        LOG_I("雷达帧头顺序已确认: %s（之后一直沿用）",
              (s_stats.headerOrderUsed == 1) ? "0xAA 0x55" : "0x55 0xAA");
    }

    /* ---- 2) 判断是否新一圈的开始 ---- */
    const bool ringStart = (s_ct & 0x01) != 0;
    if (ringStart) {
        /* CT 的高 7 位编码扫描频率（单位 0.1Hz）。
         * 有些固件在普通包上把这两位写成 0，此时要保留上一次的有效值，
         * 否则会出现「扫描频率 0Hz」→ scan_time = 无穷大 的荒谬结果。*/
        const float f = (float)(s_ct >> 1) * 0.1f;
        if (f >= 1.0f && f <= 60.0f) s_stats.scanFreqHz = f;

        /* 圈边界到了：把上一圈提交出去（发到 ROS 的那一份）*/
        commitScan(nowMs);
    }

    /* ---- 3) 角度插值（全部在 q6 单位下运算，与 SDK 完全一致）----
     * 包头给的是「起始角」和「结束角」，包内各点角度按线性插值。
     * 三种情况：
     *   a) LSA >= FSA        ：正常递增，间隔 = (LSA-FSA)/(N-1)
     *   b) FSA>270° 且 LSA<90°：跨越 0 点，间隔 = (360 + LSA - FSA)/(N-1)
     *   c) 其它（LSA<FSA 但不满足 b）：多半是丢包导致的角度异常，
     *      此时沿用上一包算出的间隔 —— 比直接用负间隔算出一堆乱角度要好。*/
    const float n = (float)s_sampleNum;
    const float fsaQ6 = (float)s_fsaRaw;
    const float lsaQ6 = (float)s_lsaRaw;
    float intervalQ6;

    if (s_sampleNum <= 1) {
        intervalQ6 = 0.0f;
    } else if (lsaQ6 >= fsaQ6) {
        intervalQ6 = (lsaQ6 - fsaQ6) / (n - 1.0f);
        s_lastIntervalQ6 = intervalQ6;
    } else if (fsaQ6 > 17280.0f && lsaQ6 < 5760.0f) {   /* 17280=270°×64, 5760=90°×64 */
        intervalQ6 = (23040.0f + lsaQ6 - fsaQ6) / (n - 1.0f);
        s_lastIntervalQ6 = intervalQ6;
    } else {
        intervalQ6 = s_lastIntervalQ6;
    }

    /* ---- 4) 逐点解算 ---- */
    for (uint16_t i = 0; i < s_sampleNum; i++) {
        const uint16_t raw = s_samples[i];
        const float dMM = (float)raw * 0.25f;     /* 原始值单位 1/4 mm */

        /* 距离相关角度校正（三角测距几何误差）*/
        float corrQ6 = 0.0f;
#if LIDAR_DIST_CORRECTION
        if (raw >= 4) {                            /* raw<4 即 <1mm，属于无效/自反射 */
            corrQ6 = atanf((21.8f * (155.3f - dMM) / 155.3f) / dMM) * 3666.93f;
        }
#endif
        float angQ6 = fsaQ6 + intervalQ6 * (float)i + corrQ6;

        /* 归一化到 [0, 23040) 即 [0°, 360°) */
        while (angQ6 < 0.0f)      angQ6 += 23040.0f;
        while (angQ6 >= 23040.0f) angQ6 -= 23040.0f;

        addPoint(angQ6 * 0.015625f, dMM * 0.001f);  /* 0.015625 = 1/64 */
        s_workRawPoints++;
    }
}

/* ======================= 点入箱 ======================= */

void YDLidarX2::addPoint(float angleDeg, float distM) {
    /* 安装零位偏角补偿（一般填 0，把安装偏角交给 TF 更规范）*/
    float ang = angleDeg + LIDAR_ANGLE_OFFSET_DEG;

#if LIDAR_REVERSE_DIRECTION
    /* 左右镜像修正：翻转角度方向。
     * 【为什么把翻转放在这里而不是发布时】因为分箱索引、点云坐标、
     * LaserScan 的 angle_increment 三者必须基于同一个角度定义。
     * 在这里一次性定死，下游就不可能各翻一次或漏翻一次。*/
    ang = 360.0f - ang;
#endif

    while (ang >= 360.0f) ang -= 360.0f;
    while (ang <  0.0f)   ang += 360.0f;

    /* 量程过滤：太近是盲区/自反射，太远是噪声。
     * 注意 X2 在强光/黑色物体上会返回很小的值（伪点），靠距离下限挡掉一部分。*/
    if (distM < LIDAR_RANGE_MIN_M || distM > LIDAR_RANGE_MAX_M) return;

    int bin = (int)(ang * (float)LIDAR_SCAN_BINS / 360.0f);
    if (bin < 0) bin = 0;
    if (bin >= LIDAR_SCAN_BINS) bin = LIDAR_SCAN_BINS - 1;

#if LIDAR_SCAN_BIN_KEEP_NEAREST
    /* 保留最近的返回：同一角度格里有多个点(通常是打到边缘/玻璃)时，
     * 取最近的那个对避障更保守、更安全。*/
    if (distM < s_work[bin]) {
        if (isinf(s_work[bin])) s_workValidPoints++;   /* 该格第一次被填上 */
        s_work[bin] = distM;
    }
#else
    /* 保留最新的返回：动态场景下响应更快，但玻璃/边缘会出现跳变 */
    if (isinf(s_work[bin])) s_workValidPoints++;
    s_work[bin] = distM;
#endif

    s_stats.points++;

    /* 原始点缓存（点云发布用）。注意这里存的是「极坐标」，
     * 转笛卡尔坐标放在 ROS 桥里做，因为那里才知道 frame 和单位约定。*/
    if (s_workCloudCount < LIDAR_CLOUD_MAX_POINTS) {
        s_workCloud[s_workCloudCount].angleDeg = ang;
        s_workCloud[s_workCloudCount].distM    = distM;
        s_workCloudCount++;
    }
}

/* ======================= 一圈提交（双缓冲切换） ======================= */

void YDLidarX2::commitScan(uint32_t nowMs) {
    /* 选一个「当前不是 ready」的缓冲作为写入目标 */
    const uint8_t dst = (s_readyIdx == 1) ? 2 : 1;
    LidarScanSnapshot& out = (dst == 1) ? s_bufA : s_bufB;

    memcpy(out.rangeM, s_work, sizeof(s_work));
    memcpy(out.cloud, s_workCloud, (size_t)s_workCloudCount * sizeof(LidarPoint));
    out.cloudCount  = s_workCloudCount;
    out.validPoints = s_workValidPoints;
    out.rawPoints   = s_workRawPoints;
    out.stampMs     = nowMs;
    out.scanFreqHz  = (s_stats.scanFreqHz > 0.0f) ? s_stats.scanFreqHz : LIDAR_DEFAULT_SCAN_FREQ_HZ;
    out.valid       = (s_workValidPoints >= LIDAR_MIN_VALID_POINTS);

    if (out.valid) {
        s_stats.scans++;
        /* 【关键】最后一步才切 ready 指针。
         * 读者看到指针变了，说明数据已经完整写好 —— 无需加锁。*/
        s_readyIdx = dst;
    }
    /* 有效点太少（例如刚上电第一圈、或雷达被挡住）就不切换，
     * 让 ROS 侧继续用上一圈的好数据，避免 RViz 里闪出空扇形。*/

    /* ---- 重置工作缓冲，准备下一圈 ---- */
    for (uint16_t i = 0; i < LIDAR_SCAN_BINS; i++) s_work[i] = INFINITY;
    s_workCloudCount  = 0;
    s_workValidPoints = 0;
    s_workRawPoints   = 0;
}

/* ======================= 对外接口 ======================= */

bool YDLidarX2::copyScan(LidarScanSnapshot& out) {
    const uint8_t idx = s_readyIdx;
    if (idx == 0) return false;                  /* 还没有凑齐过一整圈 */
    const LidarScanSnapshot& src = (idx == 1) ? s_bufA : s_bufB;
    memcpy(&out, &src, sizeof(LidarScanSnapshot));
    return true;
}

bool YDLidarX2::isStreaming() {
    if (s_stats.packetsOk == 0) return false;
    return (uint32_t)(millis() - s_stats.lastDataMs) <= LIDAR_STREAM_TIMEOUT_MS;
}

const LidarStats& YDLidarX2::stats() { return s_stats; }

void YDLidarX2::enableMotor(bool on) {
#if LIDAR_MOTOR_PIN >= 0
    if (on) {
        /* X2L 的电机脚是「高阻=转」：设为输入即悬空 */
        pinMode(LIDAR_MOTOR_PIN, INPUT);
    } else {
        /* 拉高才停转（与常见的「高电平使能」相反，这是 X2L 的特性）*/
        pinMode(LIDAR_MOTOR_PIN, OUTPUT);
        digitalWrite(LIDAR_MOTOR_PIN, HIGH);
    }
#else
    (void)on;   /* 标准 X2 是 4pin，没有电机控制脚，上电即转 */
#endif
}

/* 命令帧格式：0xA5 + cmd（与 YDLidar-SDK 的 sendCommand 一致）。
 * X2 正常工作完全不需要这些命令，仅在需要读型号/固件/健康状态时使用。*/
static void x2SendCmd(uint8_t cmd) {
    uint8_t pkt[2] = { 0xA5, cmd };
    LIDAR_SERIAL.write(pkt, 2);
}

void YDLidarX2::requestDeviceInfo() { x2SendCmd(0x90); }
void YDLidarX2::requestHealth()     { x2SendCmd(0x92); }

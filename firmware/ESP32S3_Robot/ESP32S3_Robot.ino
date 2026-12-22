/**
 * ============================================================================
 *  ESP32S3_Robot.ino  —  主程序：系统状态机 + 双核任务划分
 * ============================================================================
 *
 *  【整体架构】
 *
 *    ┌─────────────────────────── 12 个文件的分层 ───────────────────────────┐
 *    │  应用/系统层   ESP32S3_Robot.ino   状态机、任务创建、状态指示、自恢复   │
 *    │  ─────────────────────────────────────────────────────────────────    │
 *    │  通信层        micro_ros_handler   唯一的 rcl/rclc 持有者，收发与调度   │
 *    │  ─────────────────────────────────────────────────────────────────    │
 *    │  语义层        motor_ros_bridge    速度策略、看门狗、里程计发布          │
 *    │                lidar_ros_bridge    扫描/点云消息构造                    │
 *    │  ─────────────────────────────────────────────────────────────────    │
 *    │  驱动/算法层   motor_protocol      串口协议、物理量换算、运动学、里程计  │
 *    │                ydlidar_x2          X2 协议解析、分箱、双缓冲             │
 *    │  ─────────────────────────────────────────────────────────────────    │
 *    │  配置层        config.h            全部可调参数集中在这一个文件          │
 *    └───────────────────────────────────────────────────────────────────────┘
 *
 *  【双核任务划分 —— 决定这套代码稳不稳的关键】
 *
 *    Core 1 ── motorTask  优先级 5  周期 20ms
 *              读电机串口 → 解析遥控/编码器 → 运动学分解 → 下发 $spd → 里程计积分
 *              为什么放 Core1：WiFi 协议栈主要跑在 Core0，把它和实时控制分开，
 *              可以避免 WiFi 突发流量导致的控制周期抖动（抖动会直接变成
 *              速度波动和里程计误差）。
 *
 *    Core 0 ── rosTask    优先级 3  自旋 + 连接状态机
 *              唯一调用 rcl/rclc 的地方（非线程安全）。
 *
 *    Core 0 ── lidarTask  优先级 4  连续读
 *              只要 UART 有数据就解析。X2 每秒 6.5KB，必须及时抽干，
 *              优先级给得比 rosTask 高，保证雷达数据不被 ROS 发布饿死。
 *              但它不调用任何 ROS API —— 只往双缓冲里写。
 *
 *    loop()  ── 主状态机  优先级 1（Arduino 默认 loopTask）
 *              只做「慢活」：状态迁移、LED 指示、状态打印、心跳检查。
 *              不参与任何实时路径，所以即使它被阻塞也不会影响控制。
 *
 *  【为什么电机控制不能被 ROS 直接调用】
 *    cmd_vel 回调运行在 rosTask 里。如果回调直接发串口、直接算运动学，
 *    那么 WiFi 一抖动，控制周期就跟着抖动。所以回调只写一个「期望值」，
 *    真正的控制由 motorTask 按固定周期执行 —— 这就是典型的
 *    「生产者/消费者 + 定周期执行器」结构。
 *
 *  【安全设计（这台机器会动，别跳过这段）】
 *    ① 指令看门狗：500ms 没有新指令 → 停车（WiFi 断了也不会失控冲出去）
 *    ② 遥测看门狗：4s 没有编码器数据 → 判故障停车
 *    ③ 上电顺序：先初始化电机（会让驱动板处于安全的零速闭环），再开雷达
 *    ④ ROS 掉线时主动停车，而不是等超时
 *    ⑤ 电机任务心跳检测：实时任务卡死超过 3s 直接重启（可选）
 * ============================================================================
 */

/* ============================================================================
 *  ★★★ 这个 include 必须保留，而且必须排在所有头文件之前 ★★★
 *
 *  【为什么】Arduino 的「库依赖探测」是按源码顺序做一遍预处理扫描的：
 *    扫描器一旦遇到**无法解析**的 include 就当场中断，排在它后面的 include
 *    再也不会被扫描到。
 *
 *    而 geometry_msgs/msg/twist.h、sensor_msgs/msg/laser_scan.h 这类头文件
 *    本身并不是独立的库 —— 它们是 micro_ros_arduino 库 src/ 目录下的子路径，
 *    只有先把 micro_ros_arduino 库识别出来、把它的 src 加进包含路径，
 *    这些 include 才可能被解析。
 *
 *    于是就形成死锁：
 *      motor_ros_bridge.h 里的 <geometry_msgs/msg/twist.h> 解析不了
 *        → 扫描中断
 *        → 后面的 <micro_ros_arduino.h> 没被看到
 *        → 库没被加入包含路径
 *        → 真正编译时在同一个头文件上报 "No such file or directory"
 *    报错信息指向的 (geometry_msgs) 完全不是真正的原因，极难排查。
 *
 *  【解决】把库的顶层头文件放在最前面，让扫描器第一眼就认出这个库。
 *    （motor_ros_bridge.h / lidar_ros_bridge.h 里也各自加了同样的 include，
 *      所以即使将来有人调整下面的顺序，也不会再踩这个坑。）
 * ==========================================================================*/
#include <micro_ros_arduino.h>

#include "config.h"

#include "micro_ros_handler.h"   /* 通信层：订阅/发布、连接状态机 */
#include "motor_protocol.h"      /* 驱动层：串口协议、运动学、里程计 */
#include "motor_ros_bridge.h"    /* 语义层：速度策略、看门狗 */
#include "ydlidar_x2.h"          /* 雷达驱动：X2 协议解析 */
#include "lidar_ros_bridge.h"    /* 语义层：LaserScan/PointCloud2 */

/* ============================================================================
 *  系统状态机
 *
 *  【为什么状态机放在主循环而不是放在 ROS 任务里】
 *    连接状态机（WiFi/Agent/实体）必须放在 rosTask 里，因为它要和
 *    executor 自旋互斥（销毁实体的同时不能自旋）。
 *    而系统状态机关注的是「整机现在处于什么工况」，它只读不写 ROS 状态，
 *    放在主循环里可以让它自由地做打印、延时、重试等慢操作。
 *    两者是「观察者」关系，不会有竞争。
 * ==========================================================================*/
enum SystemState : uint8_t {
    SYS_BOOT = 0,     /* 上电初始化外设 */
    SYS_WAIT_ROS,     /* 外设就绪，等待 micro-ROS 连上 Agent */
    SYS_RUN,          /* 正常运行：ROS 在线，接受控制指令 */
    SYS_DEGRADED,     /* ROS 掉线：电机已停，后台自动重连 */
    SYS_FAULT         /* 故障：需要恢复流程 */
};

static SystemState s_state = SYS_BOOT;
static uint32_t    s_stateEnterMs = 0;
static uint32_t    s_faultCount = 0;
static uint32_t    s_degradedCount = 0;
static uint32_t    s_lastPrintMs = 0;

/* 电机任务心跳（用于卡死检测）*/
static volatile uint32_t s_motorHeartbeat = 0;

/* 任务句柄（保留以便将来做栈水位诊断）*/
static TaskHandle_t s_taskMotor = nullptr;
static TaskHandle_t s_taskLidar = nullptr;
static TaskHandle_t s_taskRos   = nullptr;

/* ============================================================================
 *  函数前置声明
 *  （Arduino 会自动生成原型，但显式声明能让本文件单独编译也不出错，
 *    也方便阅读时先掌握全貌）
 * ==========================================================================*/
static void setState(SystemState s);
static const char* stateName(SystemState s);
static void ledSet(uint8_t r, uint8_t g, uint8_t b);
static void ledUpdate();
static void printBanner();
static void printStatus();
static void checkStall();
static void motorTask(void* arg);
static void lidarTask(void* arg);
static void rosTask(void* arg);

/* ============================================================================
 *  setup()
 * ==========================================================================*/
void setup() {
    /* ---- 串口：既用于调试输出，也是排查问题的唯一窗口 ----
     * ESP32-S3 有两种情况：
     *   · USB-CDC 模式（ARDUINO_USB_CDC_ON_BOOT=1）：Serial 走原生 USB
     *   · 默认模式：Serial 走 UART0（GPIO43/44），需要 USB 转串口芯片
     * 这里最多等 2 秒，避免没插串口时卡死在 while(!Serial)。*/
    Serial.begin(115200);
    const uint32_t t0 = millis();
    while (!Serial && (uint32_t)(millis() - t0) < 2000) delay(10);
    delay(200);

    printBanner();

    /* ---- 状态指示 LED ---- */
#if STATUS_LED_IS_WS2812
    /* 板载 WS2812 不需要 pinMode；neopixelWrite 内部用 RMT 驱动。
     * 注意：GPIO48 上如果是普通 LED，请把 STATUS_LED_IS_WS2812 改成 0。*/
#else
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);
#endif
    ledSet(32, 32, 32);   /* 白色 = 启动中 */

    /* ---- 1) 电机驱动板：最先初始化 ----
     * 【为什么先电机后雷达】电机是「会动」的部分，先让它进入确定的零速闭环
     * 状态，再去初始化雷达，可以最大限度缩短「上电后电机状态未知」的时间窗。
     * begin() 内部会下发 $mtype/$mline/$wdiameter/$deadzone/$upload，
     * 并读回 flash 与电池电压，全部打印到串口供核对。*/
    LOG_I("[1/4] 初始化电机驱动板 ...");
    MotorProtocol::begin();
    MotorRosBridge::init(nullptr, nullptr, nullptr);   /* ROS 消息稍后由通信层注入 */

    /* ---- 2) 激光雷达 ---- */
    LOG_I("[2/4] 初始化 YDLIDAR X2 ...");
    YDLidarX2::begin();      /* X2 上电自动扫描，这里只开串口 */

    /* ---- 3) 创建实时任务 ----
     * 栈深度参数在 ESP32 上单位是「字节」。给 motorTask 4KB：
     * 它要跑运动学、串口解析、printf 日志，2KB 会紧张。*/
    LOG_I("[3/4] 创建任务 (motor@core%d, lidar@core%d, ros@core%d) ...",
          TASK_MOTOR_CORE, TASK_LIDAR_CORE, TASK_ROS_CORE);

    xTaskCreatePinnedToCore(motorTask, "motorTask", 4096, nullptr,
                            MOTOR_TASK_PRIO, &s_taskMotor, TASK_MOTOR_CORE);
    xTaskCreatePinnedToCore(lidarTask, "lidarTask", 4096, nullptr,
                            LIDAR_TASK_PRIO, &s_taskLidar, TASK_LIDAR_CORE);
    xTaskCreatePinnedToCore(rosTask,   "rosTask",   8192, nullptr,
                            ROS_TASK_PRIO,   &s_taskRos,   TASK_ROS_CORE);

    /* ---- 4) 进入等待 ROS 状态 ---- */
    LOG_I("[4/4] 外设就绪，等待 micro-ROS 连接 ...");
    setState(SYS_WAIT_ROS);

    LOG_I("提示：ROS 接入前电机保持停止；收到 /%s 或 /%s 即可开始控制。",
          TOPIC_CMD_VEL, TOPIC_MOTOR_SPEEDS);
    LOG_I("安全提醒：首次运行请把车架空，先验证轮子转向与轮序（见 config.h §3.5/§3.6）");
}

/* ============================================================================
 *  loop()  ——  系统状态机（慢活）
 * ==========================================================================*/
void loop() {
    const bool rosReady = MicroRosHandler::isReady();

    switch (s_state) {

    case SYS_BOOT:
        /* setup 里已经走完，正常不会停留在这里 */
        setState(SYS_WAIT_ROS);
        break;

    case SYS_WAIT_ROS:
        if (rosReady) {
            LOG_I("micro-ROS 已连接，进入运行状态");
            setState(SYS_RUN);
        }
        break;

    case SYS_RUN:
        if (!rosReady) {
            /* ROS 掉线：主动停车。
             * 【为什么要主动停】虽然 500ms 的指令看门狗最终也会让它停下，
             * 但主动停更快、更明确，而且能立刻在日志里体现出来。*/
            LOG_W("micro-ROS 连接丢失，主动停车并进入降级状态");
            MotorRosBridge::stopAll();
            s_degradedCount++;
            setState(SYS_DEGRADED);
        }
        /* 电机遥测长时间故障 → 升级为系统故障 */
        else if (MotorRosBridge::mode() == MODE_FAULT &&
                 (uint32_t)(millis() - s_stateEnterMs) > 5000) {
            LOG_E("电机遥测持续故障，进入系统故障状态");
            s_faultCount++;
            setState(SYS_FAULT);
        }
        break;

    case SYS_DEGRADED:
        /* rosTask 在后台自动重连，这里只等它成功。
         * 注意：降级状态下电机是停的，看门狗也在起作用，所以是安全的。*/
        if (rosReady) {
            LOG_I("micro-ROS 已重连，恢复运行");
            setState(SYS_RUN);
        }
        break;

    case SYS_FAULT:
        /* 故障自恢复：每 30 秒尝试一次。
         * 恢复动作 = 清故障标志 + 检查遥测。若遥测仍无数据，会立刻再次
         * 进入故障 —— 这正确反映了「硬件确实有问题」的事实。*/
        if ((uint32_t)(millis() - s_stateEnterMs) > 30000) {
            if (MotorProtocol::encoderFresh(MOTOR_TELEMETRY_WARN_MS)) {
                LOG_I("遥测已恢复，清除故障并回到运行状态");
                MotorRosBridge::clearFault();
                setState(rosReady ? SYS_RUN : SYS_DEGRADED);
            } else {
                LOG_W("故障恢复失败：仍收不到编码器数据，请检查驱动板供电与串口接线");
                s_stateEnterMs = millis();   /* 再等 30 秒 */
            }
        }
        break;
    }

    /* ---- 周期状态打印与 LED ---- */
    const uint32_t now = millis();
    if ((uint32_t)(now - s_lastPrintMs) >= STATUS_PRINT_PERIOD_MS) {
        s_lastPrintMs = now;
        printStatus();
    }
    ledUpdate();
    checkStall();

    delay(20);   /* 主循环 50Hz 足够；实时性由三个任务保证 */
}

/* ============================================================================
 *  电机任务（Core1，20ms 定周期）
 *
 *  【执行顺序有讲究】
 *    1. MotorProtocol::update()   先把驱动板上报的数据收干净，
 *                                 这样本周期用的是最新鲜的遥测；
 *    2. MotorRosBridge::update()  再决定并下发指令 + 积分里程计；
 *    顺序反过来的话，里程计会用上一周期的数据，引入 20ms 的滞后。
 * ==========================================================================*/
static void motorTask(void* arg) {
    (void)arg;
    TickType_t lastWake = xTaskGetTickCount();

    for (;;) {
        MotorProtocol::update();       /* 收：解析 $...# 帧，刷新遥测 */
        MotorRosBridge::update();      /* 算 + 发：模式仲裁/运动学/下发/里程计 */

        s_motorHeartbeat++;            /* 喂心跳，供主循环做卡死检测 */

        /* 定周期延时。用 vTaskDelayUntil 而不是 delay：
         * delay 是「相对延时」，会把本次执行耗时累加进周期里，
         * 长期运行会造成周期漂移（20ms 变成 21.5ms 之类）。*/
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS));
    }
}

/* ============================================================================
 *  雷达任务（Core0，连续读）
 *
 *  X2 每秒约 3000 个点 = 6.5KB/s，UART 接收缓冲 1KB，所以必须及时抽干。
 *  有数据就立刻再读（taskYIELD 让出同优先级任务），没数据才睡 1ms。
 *  本任务绝不调用任何 ROS API，只往驱动的双缓冲里写。
 * ==========================================================================*/
static void lidarTask(void* arg) {
    (void)arg;
    for (;;) {
        const uint16_t n = YDLidarX2::update();
        if (n == 0) {
            delay(LIDAR_TASK_YIELD_MS);   /* 空闲时才让出 CPU */
        } else {
            taskYIELD();                  /* 还有数据，尽快继续读 */
        }
    }
}

/* ============================================================================
 *  ROS 任务（Core0）——  连接状态机 + executor 自旋
 *
 *  【为什么连接逻辑必须在这里】
 *    rosFini() 会销毁 rcl 实体，而 rclc_executor_spin_some() 正在使用它们。
 *    如果让主循环去销毁、让本任务去自旋，就会踩踏。
 *    把「连接 + 自旋」放进同一个任务，天然串行，彻底消除竞争。
 * ==========================================================================*/
static void rosTask(void* arg) {
    (void)arg;
    uint32_t lastTryMs = 0;
    bool needCleanup = false;

    for (;;) {
        const MicroRosState st = MicroRosHandler::state();

        if (st == MROS_READY) {
            /* 就绪：只需自旋。spin() 内部会按频率发布，并周期性 ping Agent。
             * 单次自旋带 2ms 超时，所以这个循环不会忙等吃满 CPU。*/
            MicroRosHandler::spin();
            continue;
        }

        /* ---- 非就绪：先清理残留实体，再按间隔重试 ----
         * 清理是必要的：rosInit 可能「建了一半」就失败（例如第 3 个实体
         * 创建失败），残留的实体会占着堆内存，反复重试最终必然耗尽内存。*/
        if (needCleanup || st == MROS_ERROR) {
            MicroRosHandler::rosFini();
            needCleanup = false;
        }

        if ((uint32_t)(millis() - lastTryMs) >= WIFI_RETRY_INTERVAL_MS) {
            lastTryMs = millis();
            LOG_I("尝试建立 micro-ROS 连接 (Agent=%s:%d) ...", AGENT_IP, AGENT_PORT);

            if (!MicroRosHandler::wifiConnect()) {
                needCleanup = true;          /* WiFi 半连接状态，下次先清理 */
            } else if (!MicroRosHandler::rosInit()) {
                needCleanup = true;          /* 实体可能建了一半 */
            }
            /* 成功时 state_ 会变成 MROS_READY，下轮循环进入自旋分支 */
        }

        delay(200);
    }
}

/* ============================================================================
 *  状态机辅助
 * ==========================================================================*/
static void setState(SystemState s) {
    if (s_state == s) return;
    LOG_I("系统状态: %s → %s", stateName(s_state), stateName(s));
    s_state = s;
    s_stateEnterMs = millis();
}

static const char* stateName(SystemState s) {
    switch (s) {
        case SYS_BOOT:     return "启动";
        case SYS_WAIT_ROS: return "等待ROS";
        case SYS_RUN:      return "运行";
        case SYS_DEGRADED: return "降级(ROS离线)";
        case SYS_FAULT:    return "故障";
        default:           return "未知";
    }
}

/* ============================================================================
 *  状态 LED
 *  用颜色 + 闪烁节奏表达状态，现场调试时不用开串口监视器也能判断大概：
 *    白色常亮 = 启动     蓝色慢闪 = 等 ROS    绿色常亮 = 运行
 *    黄色快闪 = ROS 掉线  红色急促闪 = 故障
 * ==========================================================================*/
static void ledSet(uint8_t r, uint8_t g, uint8_t b) {
#if STATUS_LED_IS_WS2812
    neopixelWrite(STATUS_LED_PIN, r, g, b);
#else
    /* 普通单色 LED：只按亮度阈值决定亮灭 */
    digitalWrite(STATUS_LED_PIN, ((uint16_t)r + g + b) > 96 ? HIGH : LOW);
#endif
}

static void ledUpdate() {
    const uint32_t now = millis();
    switch (s_state) {
    case SYS_BOOT:
        ledSet(32, 32, 32);
        break;
    case SYS_WAIT_ROS:
        /* 蓝色 1Hz 慢闪 */
        if ((now / 500) & 1) ledSet(0, 0, 40); else ledSet(0, 0, 0);
        break;
    case SYS_RUN:
        ledSet(0, 40, 0);                       /* 绿色常亮 = 一切正常 */
        break;
    case SYS_DEGRADED:
        /* 黄色 5Hz 快闪 */
        if ((now / 100) & 1) ledSet(40, 30, 0); else ledSet(0, 0, 0);
        break;
    case SYS_FAULT:
        /* 红色 10Hz 急促闪 */
        if ((now / 50) & 1) ledSet(60, 0, 0); else ledSet(0, 0, 0);
        break;
    }
}

/* ============================================================================
 *  卡死自恢复
 *
 *  原理：motorTask 每个周期把 s_motorHeartbeat 加一。主循环发现心跳在
 *  SYS_STALL_TIMEOUT_MS 内没有变化，说明实时控制任务已经失效（被死锁、
 *  长时间关中断、或栈溢出卡住）。对于一台会动的机器，此时最安全的动作
 *  是重启 —— 重启后电机驱动板会因为失去串口指令而保持/回到零速。
 * ==========================================================================*/
static void checkStall() {
#if SYS_ENABLE_STALL_REBOOT
    static uint32_t lastBeat = 0;
    static uint32_t lastChangeMs = 0;

    const uint32_t now = millis();
    const uint32_t beat = s_motorHeartbeat;

    if (beat != lastBeat) {
        lastBeat = beat;
        lastChangeMs = now;
        return;
    }
    if ((uint32_t)(now - lastChangeMs) > SYS_STALL_TIMEOUT_MS) {
        LOG_E("电机任务已 %lums 无心跳（实时控制失效），执行紧急重启",
              (unsigned long)SYS_STALL_TIMEOUT_MS);
        Serial.flush();
        delay(50);
        ESP.restart();
    }
#endif
}

/* ============================================================================
 *  启动横幅与状态打印
 * ==========================================================================*/
static void printBanner() {
    Serial.println();
    Serial.println("==================================================================");
    Serial.printf ("  ESP32-S3 机器人控制器  v%s\n", FW_VERSION);
    Serial.println("  四路串口电机 + YDLIDAR X2 + micro-ROS(WiFi)");
    Serial.println("==================================================================");
    Serial.println("  【参数传递链】");
    Serial.printf ("   编码器 %.0fPPR × 减速比 %.0f:1 × %.0f倍频 = %.0f 计数/圈\n",
                   ENCODER_PPR, MOTOR_GEAR_RATIO, ENCODER_EDGES_PER_PPR,
                   ENCODER_COUNTS_PER_REV);
    Serial.printf ("   轮径 %.1fmm → 周长 %.2fmm → 每计数 %.4fmm\n",
                   WHEEL_DIAMETER_MM, WHEEL_CIRCUMFERENCE_MM, METERS_PER_COUNT * 1000.0f);
    Serial.printf ("   额定 %.0fRPM → 轮子满量程 %.3f m/s（=速度指令±1000）\n",
                   MOTOR_RATED_RPM, WHEEL_MAX_LINEAR_MPS);
    Serial.printf ("   底盘: 轴距 %.0fmm 轮距 %.0fmm 旋转臂 K=%.0fmm\n",
                   WHEEL_BASE_MM, WHEEL_TRACK_MM, KINEMATICS_WZ_SCALE_MM);
    Serial.println("------------------------------------------------------------------");
    Serial.printf ("   电机串口 UART RX=GPIO%d TX=GPIO%d @%d\n",
                   MOTOR_RX_PIN, MOTOR_TX_PIN, MOTOR_BAUDRATE);
    Serial.printf ("   雷达串口 UART RX=GPIO%d TX=GPIO%d @%d\n",
                   LIDAR_RX_PIN, LIDAR_TX_PIN, LIDAR_BAUDRATE);
    Serial.printf ("   Agent %s:%d   节点名 %s\n", AGENT_IP, AGENT_PORT, ROS_NODE_NAME);
    Serial.println("==================================================================");
    Serial.println();
}

static void printStatus() {
    const MotorFeedback& fb = MotorProtocol::feedback();
    const RobotOdometry& od = MotorProtocol::odometry();
    const LidarStats&    ls = YDLidarX2::stats();

    Serial.println();
    Serial.println("--------------------- 运行状态 ---------------------");
    Serial.printf(" 系统: %-16s ROS: %-8s (ping %lu / 丢失 %lu)\n",
                  stateName(s_state), MicroRosHandler::stateName(),
                  (unsigned long)MicroRosHandler::pingCount(),
                  (unsigned long)MicroRosHandler::lostCount());
    Serial.printf(" 电机: 模式=%-8s 指令 %lu 超时 %lu 故障 %lu\n",
                  MotorRosBridge::modeName(),
                  (unsigned long)MotorRosBridge::cmdVelCount(),
                  (unsigned long)MotorRosBridge::timeoutCount(),
                  (unsigned long)MotorRosBridge::faultCount());

    if (fb.encoderValid) {
        Serial.printf(" 编码器: %ld %ld %ld %ld  (%lums 前)\n",
                      (long)fb.encoder[0], (long)fb.encoder[1],
                      (long)fb.encoder[2], (long)fb.encoder[3],
                      (unsigned long)((uint32_t)(millis() - fb.lastEncoderMs)));
        Serial.printf(" 轮速: %.3f %.3f %.3f %.3f m/s\n",
                      od.wheelMps[0], od.wheelMps[1], od.wheelMps[2], od.wheelMps[3]);
        Serial.printf(" 里程计: x=%.3fm y=%.3fm θ=%.1f°  v=%.3f/%.3f m/s ω=%.3f rad/s\n",
                      od.x, od.y, od.theta * 180.0f / (float)PI, od.vx, od.vy, od.wz);
    } else {
        Serial.println(" 编码器: 尚未收到驱动板上报数据（检查串口接线与 $upload 设置）");
    }

    Serial.printf(" 电池: %s%.2f V\n", fb.voltageValid ? "" : "(无数据) ", fb.voltage);

    Serial.printf(" 雷达: %s  包 %lu/%lu(坏) 失步 %lu  点 %lu  圈 %lu  %.2fHz  帧头 %s\n",
                  YDLidarX2::isStreaming() ? "在线" : "离线",
                  (unsigned long)ls.packetsOk, (unsigned long)ls.packetsBad,
                  (unsigned long)ls.syncLost, (unsigned long)ls.points,
                  (unsigned long)ls.scans, ls.scanFreqHz,
                  ls.headerOrderUsed == 1 ? "AA55" :
                  ls.headerOrderUsed == 2 ? "55AA" : "未同步");
    Serial.printf(" 已发布: 扫描 %lu 帧   累计接收 %lu 字节\n",
                  (unsigned long)LidarRosBridge::publishedScans(),
                  (unsigned long)ls.bytes);
    Serial.println("----------------------------------------------------");
}

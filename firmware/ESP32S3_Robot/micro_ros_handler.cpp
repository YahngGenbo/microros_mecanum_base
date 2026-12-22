#include "micro_ros_handler.h"

#include <WiFi.h>
#include <string.h>

#include "motor_protocol.h"
#include "motor_ros_bridge.h"
#include "lidar_ros_bridge.h"

/**
 * ============================================================================
 *  micro_ros_handler.cpp  —  实现说明
 * ============================================================================
 *
 *  一、连接顺序（顺序错了就连不上，这是 micro-ROS 的硬性要求）
 *      ① WiFi.begin + 等待连接（自己带超时，见 wifiConnect 注释）
 *      ② set_microros_wifi_transports()：把 UDP 收发函数注册成 rmw 的自定义传输
 *         【必须在 rclc_support_init 之前】因为 support_init 内部会做 rmw_init，
 *         而 rmw_init 会打开传输。传输没装好，rmw_init 就会失败。
 *      ③ rmw_uros_ping_agent()：确认 PC 上的 agent 真的在听。
 *         不做这一步直接建实体，会出现「节点建好了但话题列表里什么都没有」，
 *         而且没有任何报错，非常难查。
 *      ④ rclc_support_init → rmw_uros_sync_session → rclc_node_init_default
 *      ⑤ 创建 pub/sub → 创建 executor → 加订阅与 timer
 *
 *  二、时间同步（rmw_uros_sync_session）
 *      不做时间同步的话，header.stamp 填的是 ESP32 上电后的毫秒数（比如 12.3 秒），
 *      ROS 侧会认为这是 1970 年的时间戳，导致：
 *        · RViz2 显示 "message filter dropping message: timestamp too old"
 *        · TF 变换大面积报 extrapolation 错误
 *        · Nav2 的传感器超时判断直接失效
 *      所以只要 Agent 可用，就必须做一次时间同步，之后用 rmw_uros_epoch_nanos()
 *      取真实的 ROS 时间。同步失败时退化为本地时间并在日志里明确告警。
 *
 *  三、发布调度
 *      只用一个 50ms 的 rclc timer，内部按各话题的频率做分频。这样做的原因：
 *        · executor 的句柄数是有限资源（每个订阅/定时器占一个），少一个定时器
 *          就少一份内存与调度开销；
 *        · 所有发布都在同一个回调里串行发生，天然满足「rcl 非线程安全」的要求。
 *
 *  四、断线处理
 *      Agent 掉线（PC 关机、WiFi 抖动、agent 崩溃）时 ping 会失败。这里采用
 *      「渐进式」策略：连续失败 3 次以内只告警（UDP 抖动很常见），超过才把
 *      状态切到 MROS_ERROR，交给主状态机做「销毁 + 重建」。这样可以避免因为
 *      一次丢包就把整个 ROS 连接推倒重来。
 * ============================================================================
 */

/* ======================= 静态成员定义 ======================= */

rcl_allocator_t     MicroRosHandler::allocator_;
rclc_support_t      MicroRosHandler::support_;
rcl_node_t          MicroRosHandler::node_;
rclc_executor_t     MicroRosHandler::executor_;
rcl_timer_t         MicroRosHandler::timer_;

rcl_subscription_t  MicroRosHandler::sub_cmd_vel_;
rcl_subscription_t  MicroRosHandler::sub_motor_speeds_;
rcl_subscription_t  MicroRosHandler::sub_motor_pwm_;
rcl_subscription_t  MicroRosHandler::sub_motor_config_;

rcl_publisher_t     MicroRosHandler::pub_encoder_;
rcl_publisher_t     MicroRosHandler::pub_battery_;
rcl_publisher_t     MicroRosHandler::pub_odom_;
rcl_publisher_t     MicroRosHandler::pub_scan_;
rcl_publisher_t     MicroRosHandler::pub_cloud_;

geometry_msgs__msg__Twist          MicroRosHandler::msg_cmd_vel_;
std_msgs__msg__Int32MultiArray     MicroRosHandler::msg_motor_speeds_;
std_msgs__msg__Int32MultiArray     MicroRosHandler::msg_motor_pwm_;
std_msgs__msg__Float32MultiArray   MicroRosHandler::msg_motor_config_;
int32_t  MicroRosHandler::buf_motor_speeds_[WHEEL_COUNT];
int32_t  MicroRosHandler::buf_motor_pwm_[WHEEL_COUNT];
float    MicroRosHandler::buf_motor_config_[MOTOR_CONFIG_MAX_ITEMS];

std_msgs__msg__Int32MultiArray     MicroRosHandler::msg_encoder_;
std_msgs__msg__Float32             MicroRosHandler::msg_battery_;
nav_msgs__msg__Odometry            MicroRosHandler::msg_odom_;
sensor_msgs__msg__LaserScan        MicroRosHandler::msg_scan_;
sensor_msgs__msg__PointCloud2      MicroRosHandler::msg_cloud_;
int32_t  MicroRosHandler::buf_encoder_[WHEEL_COUNT];
char     MicroRosHandler::str_base_frame_[24];
char     MicroRosHandler::str_laser_frame_[24];
char     MicroRosHandler::str_odom_frame_[24];

MicroRosState MicroRosHandler::state_ = MROS_IDLE;
bool     MicroRosHandler::entitiesCreated_ = false;
bool     MicroRosHandler::supportInited_ = false;
bool     MicroRosHandler::timeSynced_ = false;
uint32_t MicroRosHandler::lastPingMs_ = 0;
uint32_t MicroRosHandler::pingCount_ = 0;
uint32_t MicroRosHandler::lostCount_ = 0;
uint32_t MicroRosHandler::pubCounter_ = 0;

/* 连续 ping 失败计数（成功即清零），用于区分「偶发丢包」与「真掉线」*/
static uint32_t s_pingFailStreak = 0;

/* ============================================================================
 *  第 1 步：WiFi
 * ==========================================================================*/
bool MicroRosHandler::wifiConnect() {
    state_ = MROS_WIFI_WAIT;

    LOG_I("连接 WiFi: %s ...", WIFI_SSID);
    WiFi.persistent(false);     /* 不要把凭据写进 flash：延长 flash 寿命 */
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);       /* 【重要】关闭 WiFi 省电模式。
                                 * 省电模式下射频会周期性休眠，UDP 包延迟从
                                 * 几毫秒涨到几百毫秒并伴随丢包，micro-ROS 的
                                 * 心跳会因此超时掉线。机器人上必须关掉。*/
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    const uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if ((uint32_t)(millis() - t0) > WIFI_CONNECT_TIMEOUT_MS) {
            LOG_E("WiFi 连接超时（%d ms）。检查 SSID/密码，以及路由器是否为 2.4GHz"
                  "（ESP32 不支持 5GHz）", WIFI_CONNECT_TIMEOUT_MS);
            state_ = MROS_ERROR;
            return false;
        }
        delay(200);
    }

    LOG_I("WiFi 已连接  IP=%s  RSSI=%d dBm  信道=%d",
          WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), WiFi.channel());
    return true;
}

/* ============================================================================
 *  第 2 步：建立传输 + Agent 握手 + 创建实体
 * ==========================================================================*/
bool MicroRosHandler::rosInit() {
    if (WiFi.status() != WL_CONNECTED) {
        LOG_E("WiFi 未连接，无法初始化 micro-ROS");
        state_ = MROS_ERROR;
        return false;
    }

    state_ = MROS_AGENT_WAIT;

    /* ---- 注册 UDP 自定义传输 ----
     * 参数说明：ssid/pass 传进去只是因为该函数签名要求，它内部还会再调用一次
     * WiFi.begin（此时已连上，会立即通过），真正起作用的是 agent_ip/port：
     * ESP32 会把 XRCE-DDS 报文通过 UDP 发到这个地址。*/
    set_microros_wifi_transports((char*)WIFI_SSID, (char*)WIFI_PASSWORD,
                                 (char*)AGENT_IP, (uint32_t)AGENT_PORT);

    /* ---- ping Agent ---- */
    LOG_I("ping micro-ROS Agent @ %s:%d ...", AGENT_IP, AGENT_PORT);
    if (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, AGENT_PING_ATTEMPTS) != RMW_RET_OK) {
        LOG_E("Agent 无响应。请确认：① PC 上已运行 "
              "\"ros2 run micro_ros_agent micro_ros_agent udp4 --port %d -v6\" "
              "② AGENT_IP 填的是 PC 的局域网 IP（不是 127.0.0.1）"
              "③ PC 防火墙放行 UDP %d", AGENT_PORT, AGENT_PORT);
        state_ = MROS_ERROR;
        return false;
    }
    pingCount_++;
    s_pingFailStreak = 0;
    LOG_I("Agent 已响应（第 %lu 次握手）", (unsigned long)pingCount_);

    /* ---- rcl 初始化 ---- */
    allocator_ = rcl_get_default_allocator();

    if (rclc_support_init(&support_, 0, NULL, &allocator_) != RCL_RET_OK) {
        LOG_E("rclc_support_init 失败（通常是传输未正确注册）");
        state_ = MROS_ERROR;
        return false;
    }
    supportInited_ = true;

    /* ---- 时间同步 ---- */
    if (rmw_uros_sync_session(1000) == RMW_RET_OK) {
        timeSynced_ = true;
        LOG_I("ROS 时间同步成功，epoch=%lld ms", (long long)(rmw_uros_epoch_millis()));
    } else {
        timeSynced_ = false;
        LOG_W("ROS 时间同步失败：header.stamp 将退化为本地上电时间，"
              "RViz2/Nav2 可能报时间戳过旧，建议检查网络质量");
    }

    /* ---- 节点 ---- */
    if (rclc_node_init_default(&node_, ROS_NODE_NAME, ROS_NAMESPACE, &support_) != RCL_RET_OK) {
        LOG_E("创建节点失败");
        state_ = MROS_ERROR;
        return false;
    }
    LOG_I("ROS2 节点已创建: %s%s", ROS_NAMESPACE, ROS_NODE_NAME);

    /* ---- 实体 ---- */
    if (!createEntities()) {
        state_ = MROS_ERROR;
        return false;
    }

    state_ = MROS_READY;
    return true;
}

/* ============================================================================
 *  实体创建 / 销毁
 * ==========================================================================*/

/** 静态序列的初始化。
 *  micro-ROS 不会替你 malloc 序列缓冲区，必须手工把 data/size/capacity 指到
 *  一块常驻内存上。这里全部指向静态数组，好处是内存占用编译期确定、无碎片。*/
void MicroRosHandler::initStaticMessages() {
    /* 先整体清零：静态变量本来就会被清零，但 rosFini → rosInit 重建时必须
     * 重新清一次，否则上一次留下的指针/长度会造成难以复现的问题。*/
    memset(&msg_cmd_vel_,         0, sizeof(msg_cmd_vel_));
    memset(&msg_motor_speeds_,    0, sizeof(msg_motor_speeds_));
    memset(&msg_motor_pwm_,       0, sizeof(msg_motor_pwm_));
    memset(&msg_motor_config_,    0, sizeof(msg_motor_config_));
    memset(&msg_encoder_,         0, sizeof(msg_encoder_));
    memset(&msg_battery_,         0, sizeof(msg_battery_));
    memset(&msg_odom_,            0, sizeof(msg_odom_));
    memset(&msg_scan_,            0, sizeof(msg_scan_));
    memset(&msg_cloud_,           0, sizeof(msg_cloud_));

    /* --- 订阅消息的接收缓冲 --- */
    msg_motor_speeds_.data.data     = buf_motor_speeds_;
    msg_motor_speeds_.data.size     = 0;                 /* 由 micro-ROS 填入实际长度 */
    msg_motor_speeds_.data.capacity = WHEEL_COUNT;

    msg_motor_pwm_.data.data     = buf_motor_pwm_;
    msg_motor_pwm_.data.size     = 0;
    msg_motor_pwm_.data.capacity = WHEEL_COUNT;

    msg_motor_config_.data.data     = buf_motor_config_;
    msg_motor_config_.data.size     = 0;
    msg_motor_config_.data.capacity = MOTOR_CONFIG_MAX_ITEMS;

    /* Twist 内部没有序列字段，无需额外分配 */

    /* --- 发布消息的发送缓冲 --- */
    msg_encoder_.data.data     = buf_encoder_;
    msg_encoder_.data.size     = WHEEL_COUNT;
    msg_encoder_.data.capacity = WHEEL_COUNT;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) buf_encoder_[i] = 0;

    /* --- frame_id 字符串：指向常驻静态缓冲，绝不指向临时字符串 --- */
    const char* ids[3] = { FRAME_ID_BASE, FRAME_ID_LASER, FRAME_ID_ODOM };
    char* bufs[3]      = { str_base_frame_, str_laser_frame_, str_odom_frame_ };
    for (uint8_t i = 0; i < 3; i++) {
        size_t n = strlen(ids[i]);
        if (n > 23) n = 23;
        memcpy(bufs[i], ids[i], n);
        bufs[i][n] = '\0';
    }

    /* 让两个 bridge 把各自消息的序列与 frame_id 配好。
     * 分工：本层持有消息对象（生命周期管理），bridge 负责消息的语义与布局
     * （哪些字段指向哪块缓冲、PointField 怎么描述）。*/
    MotorRosBridge::init(&msg_odom_, str_odom_frame_, str_base_frame_);
    LidarRosBridge::init(&msg_scan_, &msg_cloud_, str_laser_frame_);
}

bool MicroRosHandler::createEntities() {
    initStaticMessages();

#define MROS_CHK(expr, what)                                                    \
    do {                                                                        \
        if ((expr) != RCL_RET_OK) {                                             \
            LOG_E("创建 %s 失败", what);                                        \
            destroyEntities();                                                  \
            return false;                                                       \
        }                                                                       \
    } while (0)

    /* ---------------- 订阅 ---------------- */
    MROS_CHK(rclc_subscription_init_default(
                 &sub_cmd_vel_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                 TOPIC_CMD_VEL), "订阅 cmd_vel");

    MROS_CHK(rclc_subscription_init_default(
                 &sub_motor_speeds_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                 TOPIC_MOTOR_SPEEDS), "订阅 motor_speeds");

    MROS_CHK(rclc_subscription_init_default(
                 &sub_motor_pwm_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                 TOPIC_MOTOR_PWM), "订阅 motor_pwm");

    MROS_CHK(rclc_subscription_init_default(
                 &sub_motor_config_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
                 TOPIC_MOTOR_CONFIG), "订阅 motor_config");

    /* ---------------- 发布 ---------------- */
    MROS_CHK(rclc_publisher_init_default(
                 &pub_encoder_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                 TOPIC_ENCODER), "发布 encoder_data");

    MROS_CHK(rclc_publisher_init_default(
                 &pub_battery_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
                 TOPIC_BATTERY), "发布 battery_voltage");

#if ENABLE_ODOM_PUBLISH
    MROS_CHK(rclc_publisher_init_default(
                 &pub_odom_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                 TOPIC_ODOM), "发布 odom");
#endif

    MROS_CHK(rclc_publisher_init_default(
                 &pub_scan_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
                 TOPIC_SCAN), "发布 scan");

#if ENABLE_POINTCLOUD_PUBLISH
    MROS_CHK(rclc_publisher_init_default(
                 &pub_cloud_, &node_,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, PointCloud2),
                 TOPIC_LIDAR_POINTS), "发布 lidar_points");
#endif

    /* ---------------- executor ----------------
     * 句柄数 = 订阅数(4) + 定时器数(1) + 余量。给少了 executor_init 会报错，
     * 给多了浪费内存（每个句柄几十字节），这里给 8。*/
    MROS_CHK(rclc_executor_init(&executor_, &support_.context, 8, &allocator_),
             "executor");

    /* ---------------- 订阅挂到 executor ----------------
     * 回调函数都在 motor_ros_bridge 里实现：本层只负责「接线」，
     * 语义处理（限幅、看门狗、运动学分解）全部下沉到 bridge，
     * 这样通信层不需要知道任何机器人业务规则。*/
    MROS_CHK(rclc_executor_add_subscription(&executor_, &sub_cmd_vel_,
                 &msg_cmd_vel_, &MotorRosBridge::onCmdVel, ON_NEW_DATA),
             "注册 cmd_vel 回调");

    MROS_CHK(rclc_executor_add_subscription(&executor_, &sub_motor_speeds_,
                 &msg_motor_speeds_, &MotorRosBridge::onMotorSpeeds, ON_NEW_DATA),
             "注册 motor_speeds 回调");

    MROS_CHK(rclc_executor_add_subscription(&executor_, &sub_motor_pwm_,
                 &msg_motor_pwm_, &MotorRosBridge::onMotorPwm, ON_NEW_DATA),
             "注册 motor_pwm 回调");

    MROS_CHK(rclc_executor_add_subscription(&executor_, &sub_motor_config_,
                 &msg_motor_config_, &MotorRosBridge::onMotorConfig, ON_NEW_DATA),
             "注册 motor_config 回调");

    /* ---------------- 发布定时器 ---------------- */
    MROS_CHK(rclc_timer_init_default(&timer_, &support_,
                 RCL_MS_TO_NS(ROS_PUB_TICK_MS), &MicroRosHandler::tick),
             "发布定时器");
    MROS_CHK(rclc_executor_add_timer(&executor_, &timer_), "注册发布定时器");

#undef MROS_CHK

    entitiesCreated_ = true;
    LOG_I("ROS 接口就绪");
    LOG_I("  订阅: /%s /%s /%s /%s",
          TOPIC_CMD_VEL, TOPIC_MOTOR_SPEEDS, TOPIC_MOTOR_PWM, TOPIC_MOTOR_CONFIG);
    LOG_I("  发布: /%s /%s /%s",
          TOPIC_ENCODER, TOPIC_BATTERY, TOPIC_SCAN);
#if ENABLE_ODOM_PUBLISH
    LOG_I("        /%s（里程计）", TOPIC_ODOM);
#endif
#if ENABLE_POINTCLOUD_PUBLISH
    LOG_I("        /%s（点云）", TOPIC_LIDAR_POINTS);
#endif
    return true;
}

void MicroRosHandler::destroyEntities() {
    /* 销毁顺序与创建顺序相反：先拆 executor（它引用订阅/定时器），
     * 再拆个体，最后拆节点和 support。顺序错了 rcl 会报错或断言失败。*/
    if (entitiesCreated_) {
        rclc_executor_fini(&executor_);
        entitiesCreated_ = false;
    }

#if ENABLE_POINTCLOUD_PUBLISH
    if (rcl_publisher_is_valid(&pub_cloud_))   rcl_publisher_fini(&pub_cloud_, &node_);
#endif
    if (rcl_publisher_is_valid(&pub_scan_))    rcl_publisher_fini(&pub_scan_, &node_);
#if ENABLE_ODOM_PUBLISH
    if (rcl_publisher_is_valid(&pub_odom_))    rcl_publisher_fini(&pub_odom_, &node_);
#endif
    if (rcl_publisher_is_valid(&pub_battery_)) rcl_publisher_fini(&pub_battery_, &node_);
    if (rcl_publisher_is_valid(&pub_encoder_)) rcl_publisher_fini(&pub_encoder_, &node_);

    if (rcl_subscription_is_valid(&sub_motor_config_)) rcl_subscription_fini(&sub_motor_config_, &node_);
    if (rcl_subscription_is_valid(&sub_motor_pwm_))    rcl_subscription_fini(&sub_motor_pwm_, &node_);
    if (rcl_subscription_is_valid(&sub_motor_speeds_)) rcl_subscription_fini(&sub_motor_speeds_, &node_);
    if (rcl_subscription_is_valid(&sub_cmd_vel_))      rcl_subscription_fini(&sub_cmd_vel_, &node_);

    if (rcl_node_is_valid(&node_))    rcl_node_fini(&node_);
    /* support 内部持有 rmw context，最后销毁。
     * 【为什么用自己记的标志位而不是查 API】rclc 没有提供
     * 「support 是否已初始化」的查询函数，而重复 fini 会出问题，
     * 所以用 supportInited_ 明确记录状态。*/
    if (supportInited_) {
        rclc_support_fini(&support_);
        supportInited_ = false;
    }
}

void MicroRosHandler::rosFini() {
    if (state_ == MROS_READY) {
        /* 先把电机停掉再拆通信：万一是因为通信异常走到这里，
         * 不能让车带着最后的速度继续跑。*/
        MotorRosBridge::stopAll();
    }
    destroyEntities();
    state_ = MROS_IDLE;
    timeSynced_ = false;
    LOG_W("micro-ROS 实体已销毁（等待重建）");
}

/* ============================================================================
 *  周期任务：spin + 心跳
 * ==========================================================================*/
void MicroRosHandler::spin() {
    if (state_ != MROS_READY || !entitiesCreated_) return;

    /* ---- executor 自旋：处理订阅回调 + 触发发布定时器 ---- */
    rclc_executor_spin_some(&executor_, RCL_MS_TO_NS(ROS_SPIN_TIMEOUT_MS));

    /* ---- 周期性 ping Agent，检测掉线 ----
     * rmw_uros_ping_agent 是同步阻塞的，超时参数不要设大，否则会拖慢整个
     * rosTask（连带影响发布定时器的准点率）。*/
    const uint32_t now = millis();
    if ((uint32_t)(now - lastPingMs_) >= AGENT_PING_INTERVAL_MS) {
        lastPingMs_ = now;
        if (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, 1) == RMW_RET_OK) {
            pingCount_++;
            s_pingFailStreak = 0;
        } else {
            s_pingFailStreak++;
            lostCount_++;
            LOG_W("Agent ping 失败（连续 %lu 次）", (unsigned long)s_pingFailStreak);
            if (s_pingFailStreak >= 3) {
                LOG_E("Agent 连续 3 次无响应，判定为掉线，交由主状态机重建连接");
                state_ = MROS_ERROR;
            }
        }
    }
}

/* ============================================================================
 *  发布定时器回调  ——  唯一的「数据上浮」出口
 *
 *  频率分频说明：tick 由 ROS_PUB_TICK_MS(50ms) 触发，
 *    编码器 20Hz → 每 1 tick
 *    里程计 20Hz → 每 1 tick
 *    电池    1Hz → 每 20 tick
 *    雷达   10Hz → 每 2 tick（且必须等新的一圈数据就绪才发）
 *  雷达这种「有新数据才发」的策略很重要：宁可少发一帧，也不要重复发同一圈
 *  数据 —— 后者会让 Nav2 以为机器人静止时环境也在刷新，浪费算力。
 * ==========================================================================*/
void MicroRosHandler::tick(rcl_timer_t* timer, int64_t lastCallTime) {
    (void)timer;
    (void)lastCallTime;
    if (!entitiesCreated_ || state_ != MROS_READY) return;

    pubCounter_++;
    const uint32_t now = millis();

    /* ---------------- 编码器数据 ---------------- */
    {
        static uint32_t lastMs = 0;
        const uint32_t period = 1000u / (ENCODER_PUB_FREQ > 0 ? ENCODER_PUB_FREQ : 1);
        if ((uint32_t)(now - lastMs) >= period) {
            lastMs = now;
            if (MotorRosBridge::fillEncoder(&msg_encoder_)) {
                (void)rcl_publish(&pub_encoder_, &msg_encoder_, NULL);
            }
        }
    }

    /* ---------------- 里程计 ---------------- */
#if ENABLE_ODOM_PUBLISH
    {
        static uint32_t lastMs = 0;
        const uint32_t period = 1000u / (ODOM_PUB_FREQ > 0 ? ODOM_PUB_FREQ : 1);
        if ((uint32_t)(now - lastMs) >= period) {
            lastMs = now;
            if (MotorRosBridge::fillOdom(&msg_odom_)) {
                (void)rcl_publish(&pub_odom_, &msg_odom_, NULL);
            }
        }
    }
#endif

    /* ---------------- 电池电压 ---------------- */
    {
        static uint32_t lastMs = 0;
        const uint32_t period = 1000u / (BATTERY_PUB_FREQ > 0 ? BATTERY_PUB_FREQ : 1);
        if ((uint32_t)(now - lastMs) >= period) {
            lastMs = now;
            if (MotorRosBridge::fillBattery(&msg_battery_)) {
                (void)rcl_publish(&pub_battery_, &msg_battery_, NULL);
            }
        }
    }

    /* ---------------- 激光扫描 ---------------- */
    {
        static uint32_t lastMs = 0;
        const uint32_t period = 1000u / (LIDAR_PUB_FREQ > 0 ? LIDAR_PUB_FREQ : 1);
        if ((uint32_t)(now - lastMs) >= period) {
            lastMs = now;
            if (LidarRosBridge::fillScan(&msg_scan_)) {
                (void)rcl_publish(&pub_scan_, &msg_scan_, NULL);
            }
        }
    }

    /* ---------------- 点云（可选） ---------------- */
#if ENABLE_POINTCLOUD_PUBLISH
    {
        static uint32_t lastMs = 0;
        const uint32_t period = 1000u / (LIDAR_PUB_FREQ > 0 ? LIDAR_PUB_FREQ : 1);
        if ((uint32_t)(now - lastMs) >= period) {
            lastMs = now;
            if (LidarRosBridge::fillCloud(&msg_cloud_)) {
                (void)rcl_publish(&pub_cloud_, &msg_cloud_, NULL);
            }
        }
    }
#endif
}

/* ============================================================================
 *  状态查询
 * ==========================================================================*/
MicroRosState MicroRosHandler::state()        { return state_; }
bool          MicroRosHandler::isReady()      { return state_ == MROS_READY; }
uint32_t      MicroRosHandler::pingCount()    { return pingCount_; }
uint32_t      MicroRosHandler::lostCount()    { return lostCount_; }

const char* MicroRosHandler::stateName() {
    switch (state_) {
        case MROS_IDLE:       return "空闲";
        case MROS_WIFI_WAIT:  return "等WiFi";
        case MROS_AGENT_WAIT: return "等Agent";
        case MROS_READY:      return "就绪";
        case MROS_ERROR:      return "错误";
        default:              return "未知";
    }
}

int64_t MicroRosHandler::epochNanos() {
    if (!timeSynced_) return 0;
    return rmw_uros_epoch_nanos();
}

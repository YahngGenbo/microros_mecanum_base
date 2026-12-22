#include "motor_ros_bridge.h"

#include <string.h>
#include <math.h>

#include "motor_protocol.h"
#include "micro_ros_handler.h"      /* 只为了取 epochNanos() 做时间戳 */

/**
 * ============================================================================
 *  motor_ros_bridge.cpp  —  实现说明
 * ============================================================================
 *
 *  一、模式仲裁策略（为什么这样设计）
 *      4 个订阅话题都能控制电机，必须定规则，否则会出现「Nav2 正在发速度，
 *      而你手发的标定指令被下一帧 cmd_vel 覆盖掉」这种扯皮。
 *      本工程的规则：
 *        · 谁最后到，谁生效（last-command-wins）；
 *        · /cmd_vel 走完整运动学 + 限幅 + 加速度斜坡；
 *        · /motor_speeds 与 /motor_pwm 是「直通」模式，不经运动学也不限速
 *          （它们的用途就是标定与排障，限速反而妨碍调试），但**仍然受指令
 *          超时看门狗保护** —— 防止调试时手一抖让车一直冲出去；
 *        · 任何模式下超过 CMD_TIMEOUT_MS 没有新指令 → 回 MODE_IDLE 并停车。
 *
 *  二、为什么 /motor_speeds 用 ±1000 原始单位而不是 m/s
 *      标定的目的就是「找出指令与实际速度的对应关系」。如果这里再插一层
 *      m/s 换算，标定结果就被两层换算污染，出问题时不容易定位。
 *      所以：调车用 ±1000 原始单位，跑导航用 cmd_vel(m/s)，职责清晰。
 *
 *  三、故障处理的三级判据
 *      ① 指令超时（500ms 没有新指令）    → 停车回 IDLE，不判故障
 *      ② 遥测告警（1.5s 没有编码器数据） → 打印告警，继续跑（可能只是丢帧）
 *      ③ 遥测故障（4s 没有编码器数据）   → 进 MODE_FAULT，强制停车
 *        理由：没有编码器反馈 = 里程计失效 = 导航必然失控，硬停比乱跑安全。
 *
 *  四、参数在线修改的落地方式
 *      /motor_config 里有两类参数，落地路径完全不同：
 *        · 纯 ESP32 侧参数（限速、加速度、超时）→ 直接改本文件的运行期变量；
 *        · 驱动板侧参数（轮径、减速比、死区、PID）→ 需要通过 UART 写驱动板。
 *      后者**不能在 ROS 回调里直接发串口**！因为串口收发统一归电机任务管，
 *      两个任务同时写 UART 会让帧交错（各写一半），驱动板收到半截帧就解析
 *      失败，表现为「参数偶尔写不进去」这种极难排查的问题。
 *      做法：回调里只置「待写入」标志，由电机任务在下个周期执行，
 *      见下面第 2 步 applyPendingBoardConfig。
 * ============================================================================
 */

/* ======================= 共享状态（跨任务） ======================= */

/** 订阅回调写入、电机任务读取的指令结构。
 *  【为什么打包成一个结构整体拷贝】这样临界区里只有一次 memcpy，
 *  不会出现「读到一半的指令」（比如模式已更新但速度还是上一帧的）。*/
struct MotorSetpoint {
    uint8_t  mode;              /* MotorControlMode */
    uint32_t stampMs;           /* 最后一次收到指令的时刻（超时判据）*/
    float    vx, vy, wz;        /* MODE_CMD_VEL 用，单位 m/s, m/s, rad/s */
    int16_t  spd[WHEEL_COUNT];  /* MODE_DIRECT_SPEED 用，±1000 */
    int16_t  pwm[WHEEL_COUNT];  /* MODE_OPENLOOP_PWM 用，±3600 */
};

/** 运行期可调参数（由 /motor_config 修改）*/
struct MotorRuntimeCfg {
    float    maxLinear;         /* m/s */
    float    maxAngular;        /* rad/s */
    float    maxLateral;        /* m/s */
    float    accel;             /* m/s² */
    float    angAccel;          /* rad/s² */
    uint32_t cmdTimeoutMs;
};

static MotorSetpoint   s_sp;
static MotorRuntimeCfg s_cfg;
static portMUX_TYPE    s_mux = portMUX_INITIALIZER_UNLOCKED;

/* 待写入驱动板的配置（ROS 回调置位，电机任务执行）*/
enum PendingBoardCfg : uint8_t {
    PEND_WHEEL_DIA = 0x01,
    PEND_GEAR      = 0x02,
    PEND_DEADZONE  = 0x04,
    PEND_PID       = 0x08
};
static uint8_t s_pendingBoardCfg;
static float   s_pendWheelDia;
static float   s_pendGear;
static float   s_pendDeadzone;
static float   s_pendPid[3];

/* ======================= 本层内部状态 ======================= */

static nav_msgs__msg__Odometry* s_odomMsg;      /* init() 记下，fillOdom 用 */
static MotorControlMode s_mode = MODE_IDLE;
static uint32_t s_cmdVelCount, s_timeoutCount, s_faultCount;
static uint32_t s_lastVoltQueryMs;
static uint32_t s_lastUpdateMs;

/* 斜坡限幅的当前值（cmd_vel 模式下逐步逼近目标）*/
static float s_rampVx, s_rampVy, s_rampWz;

/* ======================= 工具 ======================= */

static inline float clampf(float v, float lo, float hi) {
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/** 向目标值逼近，每次最多变化 step。
 *  这就是「加速度限幅」的本质：把速度阶跃变成斜坡，既保护减速箱齿轮，
 *  也显著减少轮子打滑 —— 打滑是轮式里程计最大的误差来源。*/
static inline void rampToward(float& cur, float target, float step) {
    if (target > cur + step)      cur += step;
    else if (target < cur - step) cur -= step;
    else                          cur  = target;
}

const char* MotorRosBridge::modeName() {
    switch (s_mode) {
        case MODE_IDLE:         return "空闲";
        case MODE_CMD_VEL:      return "cmd_vel";
        case MODE_DIRECT_SPEED: return "直接速度";
        case MODE_OPENLOOP_PWM: return "开环PWM";
        case MODE_FAULT:        return "故障";
        default:                return "未知";
    }
}

MotorControlMode MotorRosBridge::mode() { return s_mode; }
uint32_t MotorRosBridge::cmdVelCount()  { return s_cmdVelCount; }
uint32_t MotorRosBridge::timeoutCount() { return s_timeoutCount; }
uint32_t MotorRosBridge::faultCount()   { return s_faultCount; }

/* ============================================================================
 *  初始化
 * ==========================================================================*/
void MotorRosBridge::init(nav_msgs__msg__Odometry* odom,
                          char* odomFrame, char* baseFrame) {
    s_odomMsg = odom;

    /* ---- 共享结构初值 ----
     * 【务必加临界区】本函数会被调用两次：
     *   ① setup() 里（电机任务已经跑起来了，但 ROS 还没连）
     *   ② micro_ros_handler 建好消息对象后再调一次（注入 /odom 的 frame_id）
     * 而电机任务正在并发地读 s_sp/s_cfg。不加锁的话，第 ② 次调用期间电机任务
     * 可能读到「一半新一半旧」的参数组合。虽然这里写入的都是安全默认值，
     * 但「看起来没事」不等于「正确」—— 共享数据一律加锁，规则要一致。
     * 注意：临界区里只做结构体赋值，不能在锁内打日志（printf 太慢）。*/
    MotorSetpoint   spZero;
    MotorRuntimeCfg cfgDefault;
    memset(&spZero, 0, sizeof(spZero));
    spZero.mode        = MODE_IDLE;
    cfgDefault.maxLinear    = MAX_LINEAR_SPEED_MPS;
    cfgDefault.maxAngular   = MAX_ANGULAR_SPEED_RPS;
    cfgDefault.maxLateral   = MAX_LATERAL_SPEED_MPS;
    cfgDefault.accel        = ACCEL_LIMIT_MPS2;
    cfgDefault.angAccel     = ANG_ACCEL_LIMIT_RPS2;
    cfgDefault.cmdTimeoutMs = CMD_TIMEOUT_MS;

    portENTER_CRITICAL(&s_mux);
    s_sp  = spZero;
    s_cfg = cfgDefault;
    s_pendingBoardCfg = 0;
    portEXIT_CRITICAL(&s_mux);

    s_pendWheelDia = s_pendGear = s_pendDeadzone = 0.0f;
    s_pendPid[0] = s_pendPid[1] = s_pendPid[2] = 0.0f;

    s_mode = MODE_IDLE;
    s_cmdVelCount = s_timeoutCount = s_faultCount = 0;
    s_lastVoltQueryMs = 0;
    s_lastUpdateMs = millis();
    s_rampVx = s_rampVy = s_rampWz = 0.0f;

    /* ---- 配置 /odom 消息的固定字段 ----
     * frame_id / child_frame_id 指向 micro_ros_handler 提供的常驻静态缓冲，
     * 一生只设置一次（它们不随时间变化），所以放在 init 里做。*/
    if (s_odomMsg) {
        if (odomFrame) {
            const size_t n = strlen(odomFrame);
            s_odomMsg->header.frame_id.data     = odomFrame;
            s_odomMsg->header.frame_id.size     = n;
            s_odomMsg->header.frame_id.capacity = n + 1;
        }
        if (baseFrame) {
            const size_t n = strlen(baseFrame);
            s_odomMsg->child_frame_id.data     = baseFrame;
            s_odomMsg->child_frame_id.size     = n;
            s_odomMsg->child_frame_id.capacity = n + 1;
        }

        /* 协方差给的是「经验值」，不是精确标定结果：
         *  · x/y 位置给 0.02 m²，偏航给 0.05 rad²，是轮式里程计在光滑地面上
         *    的典型漂移量级；
         *  · 麦克纳姆轮靠辊子横移，效率低、易打滑，所以 y 的方差给得比 x 大
         *    （0.05 vs 0.02）—— 这个相对关系比绝对值更重要；
         *  · 非对角线保持 0（不做相关性建模）。
         * 如果直接把 /odom 喂给 Nav2，这些数决定它对里程计的信任程度；
         * 如果走 robot_localization(EKF)，则由 EKF 的参数覆盖。*/
        memset(s_odomMsg->pose.covariance,  0, sizeof(s_odomMsg->pose.covariance));
        memset(s_odomMsg->twist.covariance, 0, sizeof(s_odomMsg->twist.covariance));
        s_odomMsg->pose.covariance[0]   = 0.02;   /* x   */
        s_odomMsg->pose.covariance[7]   = 0.05;   /* y   */
        s_odomMsg->pose.covariance[35]  = 0.05;   /* yaw */
        s_odomMsg->twist.covariance[0]  = 0.02;
        s_odomMsg->twist.covariance[7]  = 0.05;
        s_odomMsg->twist.covariance[35] = 0.05;
    }

    LOG_I("电机ROS桥接就绪: 限速 %.2fm/s  角速度 %.2frad/s  横移 %.2fm/s  超时 %lums",
          s_cfg.maxLinear, s_cfg.maxAngular, s_cfg.maxLateral,
          (unsigned long)s_cfg.cmdTimeoutMs);
}

/* ============================================================================
 *  订阅回调
 *
 *  【注意】这些函数运行在 rosTask 上下文，必须「短平快」：只做解析 + 写共享
 *  结构，绝不碰串口、绝不 delay。否则会拖慢 executor，导致其他订阅堆积、
 *  发布定时器不准点（表现为雷达/编码器话题频率抖动）。
 * ==========================================================================*/

void MotorRosBridge::onCmdVel(const void* msgin) {
    const geometry_msgs__msg__Twist* t = (const geometry_msgs__msg__Twist*)msgin;
    if (!t) return;

    MotorSetpoint sp;
    portENTER_CRITICAL(&s_mux);
    sp = s_sp;                       /* 先取旧值，保留其他模式的字段 */
    sp.mode    = MODE_CMD_VEL;
    sp.stampMs = millis();
    sp.vx = (float)t->linear.x;
    sp.vy = (float)t->linear.y;      /* 麦克纳姆才有横向分量；差速底盘请忽略 */
    sp.wz = (float)t->angular.z;
    s_sp = sp;
    portEXIT_CRITICAL(&s_mux);

    s_cmdVelCount++;
    /* 从故障态收到新指令时自动恢复 —— 否则一旦触发一次看门狗就得重启才能
     * 继续用，体验很差。注意：遥测故障（没有编码器）不在这里自动恢复，
     * 因为那说明硬件真的有问题，必须人工确认。*/
    if (s_mode == MODE_FAULT && MotorProtocol::encoderFresh(MOTOR_TELEMETRY_WARN_MS)) {
        s_mode = MODE_IDLE;
        LOG_W("收到 cmd_vel 且遥测已恢复，自动退出故障态");
    }
    LOG_D("cmd_vel: vx=%.3f vy=%.3f wz=%.3f", sp.vx, sp.vy, sp.wz);
}

void MotorRosBridge::onMotorSpeeds(const void* msgin) {
    const std_msgs__msg__Int32MultiArray* m = (const std_msgs__msg__Int32MultiArray*)msgin;
    if (!m || m->data.size < WHEEL_COUNT) {
        LOG_W("motor_speeds 需要 4 个元素，收到 %u 个，已忽略",
              (unsigned)(m ? m->data.size : 0));
        return;
    }

    MotorSetpoint sp;
    portENTER_CRITICAL(&s_mux);
    sp = s_sp;
    sp.mode    = MODE_DIRECT_SPEED;
    sp.stampMs = millis();
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
        /* 顺序约定：data[0..3] = 左前, 右前, 左后, 右后（逻辑轮序）*/
        sp.spd[i] = (int16_t)clampf((float)m->data.data[i],
                                    (float)MOTOR_SPEED_CMD_MIN,
                                    (float)MOTOR_SPEED_CMD_MAX);
    }
    s_sp = sp;
    portEXIT_CRITICAL(&s_mux);

    if (s_mode == MODE_FAULT && MotorProtocol::encoderFresh(MOTOR_TELEMETRY_WARN_MS)) {
        s_mode = MODE_IDLE;
    }
    LOG_I("直通速度指令: %d %d %d %d", sp.spd[0], sp.spd[1], sp.spd[2], sp.spd[3]);
}

void MotorRosBridge::onMotorPwm(const void* msgin) {
    const std_msgs__msg__Int32MultiArray* m = (const std_msgs__msg__Int32MultiArray*)msgin;
    if (!m || m->data.size < WHEEL_COUNT) {
        LOG_W("motor_pwm 需要 4 个元素，收到 %u 个，已忽略",
              (unsigned)(m ? m->data.size : 0));
        return;
    }

    MotorSetpoint sp;
    portENTER_CRITICAL(&s_mux);
    sp = s_sp;
    sp.mode    = MODE_OPENLOOP_PWM;
    sp.stampMs = millis();
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
        sp.pwm[i] = (int16_t)clampf((float)m->data.data[i],
                                    (float)MOTOR_PWM_CMD_MIN,
                                    (float)MOTOR_PWM_CMD_MAX);
    }
    s_sp = sp;
    portEXIT_CRITICAL(&s_mux);

    if (s_mode == MODE_FAULT && MotorProtocol::encoderFresh(MOTOR_TELEMETRY_WARN_MS)) {
        s_mode = MODE_IDLE;
    }
    LOG_W("开环PWM指令: %d %d %d %d（无速度闭环，导航中请勿使用）",
          sp.pwm[0], sp.pwm[1], sp.pwm[2], sp.pwm[3]);
}

void MotorRosBridge::onMotorConfig(const void* msgin) {
    const std_msgs__msg__Float32MultiArray* m = (const std_msgs__msg__Float32MultiArray*)msgin;
    if (!m || m->data.size == 0) return;

    const size_t n = m->data.size;
    for (size_t i = 0; i < n; i++) {
        const float v = m->data.data[i];

        switch (i) {
        /* ---- 纯 ESP32 侧参数：值为 0 表示「本次不改」 ---- */
        case CFG_IDX_MAX_LINEAR:
            if (v > 0.0f) { s_cfg.maxLinear = clampf(v, 0.01f, 5.0f);
                            LOG_I("配置: 最大线速度 = %.2f m/s", s_cfg.maxLinear); }
            break;
        case CFG_IDX_MAX_ANGULAR:
            if (v > 0.0f) { s_cfg.maxAngular = clampf(v, 0.05f, 15.0f);
                            LOG_I("配置: 最大角速度 = %.2f rad/s", s_cfg.maxAngular); }
            break;
        case CFG_IDX_MAX_LATERAL:
            if (v > 0.0f) { s_cfg.maxLateral = clampf(v, 0.01f, 5.0f);
                            LOG_I("配置: 最大横移速度 = %.2f m/s", s_cfg.maxLateral); }
            break;
        case CFG_IDX_ACCEL:
            if (v > 0.0f) { s_cfg.accel = clampf(v, 0.05f, 20.0f);
                            LOG_I("配置: 线加速度 = %.2f m/s²", s_cfg.accel); }
            break;
        case CFG_IDX_ANG_ACCEL:
            if (v > 0.0f) { s_cfg.angAccel = clampf(v, 0.1f, 60.0f);
                            LOG_I("配置: 角加速度 = %.2f rad/s²", s_cfg.angAccel); }
            break;
        case CFG_IDX_CMD_TIMEOUT_MS:
            if (v > 0.0f) { s_cfg.cmdTimeoutMs = (uint32_t)clampf(v, 50.0f, 10000.0f);
                            LOG_I("配置: 指令超时 = %lums", (unsigned long)s_cfg.cmdTimeoutMs); }
            break;

        /* ---- 驱动板侧参数：先记录，由电机任务通过串口写入 ---- */
        case CFG_IDX_WHEEL_DIAMETER:
            if (v > 0.0f) { s_pendWheelDia = v; s_pendingBoardCfg |= PEND_WHEEL_DIA;
                            LOG_I("配置(待写驱动板): 轮径 = %.1f mm", v); }
            break;
        case CFG_IDX_GEAR_RATIO:
            if (v > 0.0f) { s_pendGear = v; s_pendingBoardCfg |= PEND_GEAR;
                            LOG_I("配置(待写驱动板): 减速比 = %.2f", v); }
            break;
        case CFG_IDX_DEADZONE:
            if (v > 0.0f) { s_pendDeadzone = v; s_pendingBoardCfg |= PEND_DEADZONE;
                            LOG_I("配置(待写驱动板): 死区 = %.0f", v); }
            break;
        case CFG_IDX_PID_P:
        case CFG_IDX_PID_I:
        case CFG_IDX_PID_D:
            /* PID 用 -1 表示「不改」（因为 PID 本身允许为 0）*/
            if (v >= 0.0f) {
                s_pendPid[i - CFG_IDX_PID_P] = v;
                s_pendingBoardCfg |= PEND_PID;
                LOG_W("配置(待写驱动板): PID %c = %.3f —— 驱动板将重启并停车约 0.6s",
                      (char)('P' + (int)(i - CFG_IDX_PID_P)), v);
            }
            break;

        default:
            LOG_W("motor_config 下标 %u 未定义，已忽略（索引表见 config.h §9）", (unsigned)i);
            break;
        }
    }
}

/* ============================================================================
 *  周期更新（电机任务上下文，50Hz）
 * ==========================================================================*/
void MotorRosBridge::update() {
    const uint32_t now = millis();

    /* 用实测周期做加速度斜坡，而不是常量 MOTOR_TASK_PERIOD_MS：
     * WiFi 协议栈偶尔会抢占本任务几个毫秒，用固定值会让斜坡产生累积误差，
     * 表现为「实际加速度和配置的对不上」。*/
    float dt = (float)(uint32_t)(now - s_lastUpdateMs) / 1000.0f;
    s_lastUpdateMs = now;
    if (dt <= 0.0f || dt > 0.5f) dt = (float)MOTOR_TASK_PERIOD_MS / 1000.0f;

    /* ---- 1) 取共享状态快照（一次临界区拿到全部）---- */
    MotorSetpoint   sp;
    MotorRuntimeCfg cfg;
    uint8_t pendCfg;
    float   pendDia, pendGear, pendDead, pendPid[3];

    portENTER_CRITICAL(&s_mux);
    sp        = s_sp;
    cfg       = s_cfg;
    pendCfg   = s_pendingBoardCfg;   s_pendingBoardCfg = 0;
    pendDia   = s_pendWheelDia;
    pendGear  = s_pendGear;
    pendDead  = s_pendDeadzone;
    pendPid[0] = s_pendPid[0]; pendPid[1] = s_pendPid[1]; pendPid[2] = s_pendPid[2];
    portEXIT_CRITICAL(&s_mux);

    /* ---- 2) 执行待写入驱动板的配置（会占用串口，放最前面避免与下发指令交错）---- */
    if (pendCfg & PEND_GEAR)      MotorProtocol::sendRawBoardConfig('m', (int32_t)(pendGear + 0.5f));
    if (pendCfg & PEND_WHEEL_DIA) MotorProtocol::sendRawBoardConfig('w', (int32_t)(pendDia + 0.5f));
    if (pendCfg & PEND_DEADZONE)  MotorProtocol::sendRawBoardConfig('d', (int32_t)(pendDead + 0.5f));
    if (pendCfg & PEND_PID) {
        /* 写 PID 会让驱动板重启约 600ms，期间速度指令全部失效。
         * 所以写完强制回 IDLE，要求操作者重新下一次指令 —— 避免带着
         * 旧目标速度在板子重启后突然窜出去。*/
        MotorProtocol::applyPid(pendPid[0], pendPid[1], pendPid[2]);
        portENTER_CRITICAL(&s_mux);
        s_sp.mode = MODE_IDLE;
        portEXIT_CRITICAL(&s_mux);
        sp.mode = MODE_IDLE;
    }

    /* ---- 3) 指令超时看门狗 ----
     * 【为什么必须有】WiFi 一断，ROS 侧再也发不出停止指令。没有这个超时，
     * 机器人会带着最后一次的速度一直冲出去 —— 这是最容易出事故的地方。*/
    bool timedOut = false;
    if (sp.mode != MODE_IDLE && sp.mode != MODE_FAULT) {
        if ((uint32_t)(now - sp.stampMs) > cfg.cmdTimeoutMs) timedOut = true;
    }

    /* ---- 4) 遥测故障判定 ---- */
    const MotorFeedback& fb = MotorProtocol::feedback();
    bool telemetryFault = false;
    if (fb.encoderValid && !MotorProtocol::encoderFresh(MOTOR_TELEMETRY_FAULT_MS)) {
        telemetryFault = true;   /* 只有在收到过数据之后才判故障，避免上电误报 */
    }

    /* ---- 5) 更新故障/超时状态 ---- */
    if (telemetryFault && s_mode != MODE_FAULT) {
        s_mode = MODE_FAULT;
        s_faultCount++;
        LOG_E("遥测故障：超过 %lums 未收到编码器数据 → 强制停车（检查驱动板串口/供电）",
              (unsigned long)MOTOR_TELEMETRY_FAULT_MS);
    }
    if (timedOut) {
        s_timeoutCount++;
        /* 只在前几次和之后每隔 20 次打印，避免刷屏 */
        if (s_timeoutCount <= 5 || (s_timeoutCount % 20) == 0) {
            LOG_W("指令超时 %lums 未收到控制指令 → 停车（累计 %lu 次）",
                  (unsigned long)cfg.cmdTimeoutMs, (unsigned long)s_timeoutCount);
        }
        s_mode = MODE_IDLE;
    }

    const MotorControlMode active =
        (s_mode == MODE_FAULT) ? MODE_FAULT :
        (timedOut             ) ? MODE_IDLE  :
        (MotorControlMode)sp.mode;

    /* ---- 6) 按模式执行 ---- */
    switch (active) {

    case MODE_CMD_VEL: {
        /* 6.1 目标值限幅：把上位机的「疯狂指令」压回安全范围。
         *     麦克纳姆横移靠辊子侧向摩擦，效率低于纵向，所以 vy 用更小限值。*/
        const float tvx = clampf(sp.vx, -cfg.maxLinear,  cfg.maxLinear);
        const float tvy = clampf(sp.vy, -cfg.maxLateral, cfg.maxLateral);
        const float twz = clampf(sp.wz, -cfg.maxAngular, cfg.maxAngular);

        /* 6.2 加速度斜坡 */
#if ACCEL_ENABLE
        rampToward(s_rampVx, tvx, cfg.accel    * dt);
        rampToward(s_rampVy, tvy, cfg.accel    * dt);
        rampToward(s_rampWz, twz, cfg.angAccel * dt);
#else
        s_rampVx = tvx; s_rampVy = tvy; s_rampWz = twz;
#endif

        /* 6.3 底盘逆运动学：底盘速度 → 4 个轮子的线速度
         *     ★ 这就是需求里说的「Twist 分解」。本工程用统一的 M 矩阵实现，
         *     麦克纳姆轮与差速底盘只是矩阵取值不同（见 config.h §4），
         *     所以同一份代码既能跑麦轮也能跑差速。*/
        float wheelMps[WHEEL_COUNT];
        MotorProtocol::chassisInverse(s_rampVx, s_rampVy, s_rampWz, wheelMps);

        /* 6.4 物理量转换：轮子线速度(m/s) → 驱动板速度指令(±1000) */
        int16_t spd[WHEEL_COUNT];
        for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
            spd[i] = (int16_t)MotorProtocol::wheelSpeedToCmd(wheelMps[i]);
        }

        /* 6.5 下发。setSpeed 内部会做接线映射、方向符号与限幅，
         *     所以这里不需要再关心哪个轮子接在哪个口上。*/
        MotorProtocol::setSpeed(spd);

        LOG_D("vx=%.2f vy=%.2f wz=%.2f → 轮速 %.2f/%.2f/%.2f/%.2f m/s → 指令 %d/%d/%d/%d",
              s_rampVx, s_rampVy, s_rampWz,
              wheelMps[0], wheelMps[1], wheelMps[2], wheelMps[3],
              spd[0], spd[1], spd[2], spd[3]);
        break;
    }

    case MODE_DIRECT_SPEED:
        /* 直通模式：不加斜坡也不做运动学，把用户的数值原样下发。
         * 用途是「单轮标定」和「标定运动学矩阵」—— 这时需要的是绝对可控，
         * 任何自动处理都会干扰观察。*/
        MotorProtocol::setSpeed(sp.spd);
        break;

    case MODE_OPENLOOP_PWM:
        /* 开环模式：绕过驱动板的速度闭环，直接给 PWM。
         * 用途是测死区、测电机极性、做阶跃响应实验。
         * 【警告】开环下没有速度反馈，坡道上会溜车，别在实车导航中使用。*/
        MotorProtocol::setPwm(sp.pwm);
        break;

    case MODE_FAULT:
    case MODE_IDLE:
    default:
        /* 停机用 setSpeed(0) 而不是 brake()：闭环零速会把轮子锁住，
         * 比断电溜车安全，而且驱动板保持闭环状态，随时可以再加速。*/
        {
            int16_t zero[WHEEL_COUNT] = { 0, 0, 0, 0 };
            MotorProtocol::setSpeed(zero);
        }
        s_rampVx = s_rampVy = s_rampWz = 0.0f;   /* 复位斜坡，避免下次起步突跳 */
        break;
    }

    /* ---- 7) 里程计积分（用本周期刚收到的编码器数据）---- */
    MotorProtocol::updateOdometry();

    /* ---- 8) 周期查询电池电压（1Hz）----
     * 由本任务（而不是 ROS 任务）发串口，保证 UART 只有一个使用者。*/
    if ((uint32_t)(now - s_lastVoltQueryMs) >= 1000) {
        s_lastVoltQueryMs = now;
        MotorProtocol::requestVoltage();
    }

    /* ---- 9) 遥测告警（只告警不停车）---- */
    if (fb.encoderValid && !telemetryFault &&
        !MotorProtocol::encoderFresh(MOTOR_TELEMETRY_WARN_MS)) {
        static uint32_t lastWarnMs = 0;
        if ((uint32_t)(now - lastWarnMs) > 3000) {
            lastWarnMs = now;
            LOG_W("编码器数据中断 %lums（尚未达故障门限 %lums）",
                  (unsigned long)((uint32_t)(now - fb.lastEncoderMs)),
                  (unsigned long)MOTOR_TELEMETRY_FAULT_MS);
        }
    }
}

/* ============================================================================
 *  安全停车
 * ==========================================================================*/
void MotorRosBridge::stopAll() {
    portENTER_CRITICAL(&s_mux);
    s_sp.mode    = MODE_IDLE;
    s_sp.stampMs = millis();
    memset(s_sp.spd, 0, sizeof(s_sp.spd));
    memset(s_sp.pwm, 0, sizeof(s_sp.pwm));
    s_sp.vx = s_sp.vy = s_sp.wz = 0.0f;
    portEXIT_CRITICAL(&s_mux);

    s_mode = MODE_IDLE;
    s_rampVx = s_rampVy = s_rampWz = 0.0f;

    /* 【跨任务写串口的安全性说明】
     * 本函数可能被 ROS 任务调用（例如 Agent 掉线时），而串口平时归电机任务用。
     * 之所以仍然直接下发，有两个原因：
     *   ① ESP32 的 HardwareSerial::write() 内部带互斥锁，且 sendf() 把一整帧
     *      放在**一次** write() 调用里发出 —— 所以两帧最多是先后顺序问题，
     *      绝不会出现「半帧 A + 半帧 B」的交错（那才会让驱动板解析失败）。
     *   ② 上面已经把模式置为 IDLE，电机任务在下一个 20ms 周期必定会再发一次
     *      零速。即使这次的停车帧被后发的速度帧覆盖，20ms 后也一定是停的。
     * 结论：安全，且比「等电机任务来停」更快（立即生效）。*/
    MotorProtocol::stop();
    LOG_W("已强制停车");
}

void MotorRosBridge::clearFault() {
    if (s_mode == MODE_FAULT) {
        s_mode = MODE_IDLE;
        LOG_I("故障标志已清除");
    }
}

/* ============================================================================
 *  发布数据填充（ROS 任务上下文）
 * ==========================================================================*/

bool MotorRosBridge::fillEncoder(std_msgs__msg__Int32MultiArray* m) {
    if (!m) return false;
    const MotorFeedback& fb = MotorProtocol::feedback();
    /* 还没收到过驱动板上报就不发布。
     * 【为什么要判断】否则上电瞬间会先发 4 个 0，上位机的里程计/标定脚本
     * 会把这个 0 当成有效值，产生一次假跳变。*/
    if (!fb.encoderValid) return false;

    for (uint8_t i = 0; i < WHEEL_COUNT; i++) m->data.data[i] = fb.encoder[i];
    m->data.size = WHEEL_COUNT;
    return true;
}

bool MotorRosBridge::fillBattery(std_msgs__msg__Float32* m) {
    if (!m) return false;
    const MotorFeedback& fb = MotorProtocol::feedback();
    if (!fb.voltageValid) return false;

    if ((uint32_t)(millis() - fb.lastVoltageMs) > 5000) {
        static uint32_t lastWarn = 0;
        if ((uint32_t)(millis() - lastWarn) > 5000) {
            lastWarn = millis();
            LOG_W("电池电压数据已过期（最后更新于 %lums 前），检查 $read_vol# 是否被响应",
                  (unsigned long)((uint32_t)(millis() - fb.lastVoltageMs)));
        }
    }
    m->data = fb.voltage;
    return true;
}

bool MotorRosBridge::fillOdom(nav_msgs__msg__Odometry* m) {
    if (!m) return false;
    if (MotorProtocol::feedback().lastEncoderMs == 0) return false;  /* 尚无数据 */
    const RobotOdometry& od = MotorProtocol::odometry();

    /* ---- 时间戳 ----
     * 优先用与 Agent 同步过的 ROS 时间；未同步则退化为本地上电时间。
     * 两者语义不同，但都单调递增，至少不会让 Nav2 收到「时间倒流」的戳。*/
    const int64_t ns = MicroRosHandler::epochNanos();
    if (ns > 0) {
        m->header.stamp.sec     = (int32_t)(ns / 1000000000LL);
        m->header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);
    } else {
        const uint32_t ms = millis();
        m->header.stamp.sec     = (int32_t)(ms / 1000u);
        m->header.stamp.nanosec = (uint32_t)((ms % 1000u) * 1000000u);
    }

    /* ---- 位姿：位置用米，姿态用四元数。只绕 Z 轴旋转，所以 x=y=0，
     *      偏航角 θ 对应 q.w = cos(θ/2)，q.z = sin(θ/2)。---- */
    m->pose.pose.position.x = (double)od.x;
    m->pose.pose.position.y = (double)od.y;
    m->pose.pose.position.z = 0.0;
    const float halfYaw = od.theta * 0.5f;
    m->pose.pose.orientation.x = 0.0;
    m->pose.pose.orientation.y = 0.0;
    m->pose.pose.orientation.z = (double)sinf(halfYaw);
    m->pose.pose.orientation.w = (double)cosf(halfYaw);

    /* ---- 速度：twist 表达在 child_frame_id（base_footprint）坐标系下 ---- */
    m->twist.twist.linear.x  = (double)od.vx;
    m->twist.twist.linear.y  = (double)od.vy;
    m->twist.twist.linear.z  = 0.0;
    m->twist.twist.angular.x = 0.0;
    m->twist.twist.angular.y = 0.0;
    m->twist.twist.angular.z = (double)od.wz;

    return true;
}

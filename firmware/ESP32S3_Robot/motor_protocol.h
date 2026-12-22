#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H

/**
 * ============================================================================
 *  motor_protocol.h  —  电机驱动板串口协议 + 物理量转换 + 底盘运动学 + 里程计
 * ============================================================================
 *
 *  【本模块的职责边界（很重要，决定了整个工程的层次）】
 *    本文件「不认识 ROS」。它只做三件事：
 *      A. 硬件层：通过 UART 与串口电机驱动板收发 $cmd:param# 帧；
 *      B. 数学层：编码器计数 ←→ 距离 ←→ 角度，线速度 ←→ 电机指令的换算；
 *      C. 状态层：把 4 个轮子的编码器读数积分成机器人位姿（里程计）。
 *    它对外只暴露「取数据」和「下指令」两类接口，因此可以在 PC 上用
 *    假串口做单元测试（见工程根目录的验证说明），也可以被任何上层复用。
 *
 *  【为什么用「全静态成员」的类而不是 namespace】
 *    Arduino 的 .ino 多标签页机制要求符号有明确归属，类的静态成员可读性更好，
 *    且私有函数（sendf / 解析器）能被自然封装，不污染全局命名空间。
 *
 *  【数据流】
 *    ┌──────────── 上位机 ROS ────────────┐
 *    │  cmd_vel → motor_ros_bridge        │
 *    └──────────────┬─────────────────────┘
 *                   │ chassisInverse()  ← 底盘逆运动学（本文件）
 *                   ↓ wheelMps[4] (m/s)
 *                   │ wheelSpeedToCmd() ← 物理量转换（本文件）
 *                   ↓ spd[4] (±1000)
 *                   │ setSpeed()        ← 组帧发送（本文件）
 *                   ↓ "$spd:a,b,c,d#"  → 电机驱动板 → 4 路 PWM + 闭环 PID
 *
 *                   读回 "$enc:...", "$vol:..."  → update() 解析 → feedback()
 *                   ↓ 计数差分
 *                   │ chassisForward() ← 底盘正运动学（本文件）
 *                   ↓ vx,vy,wz + 位姿积分
 *                   └── updateOdometry() → odometry() → /odom
 * ============================================================================
 */

#include <Arduino.h>
#include "config.h"

/* ---------------------------------------------------------------------------
 *  驱动板上传的遥测数据快照
 *  所有字段都由 update() 在解析到对应帧时刷新，带独立的「最后更新时间」，
 *  上层据此判断数据是否新鲜（超时判据见 config.h §6）。
 * ------------------------------------------------------------------------ */
struct MotorFeedback {
    int32_t  encoder[WHEEL_COUNT];   /* 轮子累计编码器计数（逻辑轮序 FL,FR,RL,RR）*/
    int32_t  delta[WHEEL_COUNT];     /* 10ms 增量计数（若驱动板开启该上传项）*/
    float    speed[WHEEL_COUNT];     /* 驱动板自己算出来的轮速（单位由板子固件决定，
                                      * 未标定时仅作参考，不要直接用于里程计）*/
    float    voltage;                /* 电池电压 V（由 $read_vol# 的回复或 ADC 得到）*/

    uint32_t lastEncoderMs;          /* 最近一次收到编码器数据的时刻 */
    uint32_t lastVoltageMs;          /* 最近一次收到电压数据的时刻 */

    uint32_t framesOk;               /* 成功识别的帧数 */
    uint32_t framesUnknown;          /* 未识别帧数（配合 sniff 打印可发现真实格式）*/
    uint32_t framesError;            /* 帧超长/溢出等错误数 */

    bool     encoderValid;           /* 是否曾经收到过有效编码器数据 */
    bool     voltageValid;

    /* $read_flash# 的回读结果：用于核对驱动板里的参数是否与本工程一致。
     * 字段含义按驱动板文档顺序（型号,死区,减速比,轮径,P,I,D），
     * 若你的板子顺序不同，看串口打印的原文自行对应。*/
    float    flashValues[8];
    uint8_t  flashCount;
    uint32_t flashMs;
};

/* ---------------------------------------------------------------------------
 *  里程计状态（机器人位姿 + 机体速度）
 *  坐标系遵循 ROS REP-103：x 向前，y 向左，theta 逆时针为正。
 * ------------------------------------------------------------------------ */
struct RobotOdometry {
    float    x;         /* m   世界坐标 X */
    float    y;         /* m   世界坐标 Y */
    float    theta;     /* rad 航向角，范围 (-π, π] */
    float    vx;        /* m/s 机体前向速度 */
    float    vy;        /* m/s 机体左向速度（麦克纳姆才有意义）*/
    float    wz;        /* rad/s 机体自转角速度 */
    float    wheelMps[WHEEL_COUNT]; /* m/s 各轮线速度（正=驱动机器人前进）*/
    uint32_t stampMs;   /* 最近一次里程计更新的 millis() */
    uint32_t cycles;    /* 累计积分次数，可用于诊断数据是否在流动 */
};

class MotorProtocol {
public:
    /* ===================== 生命周期与周期性调用 ===================== */

    /** 初始化串口并（可选）配置驱动板参数。返回 false 仅表示串口没起来。*/
    static bool begin();

    /** 必须由电机任务高频调用（建议 50Hz）：
     *  抽干 UART 接收缓冲 → 解析帧 → 刷新遥测 → 检查超时。*/
    static void update();

    /* ===================== 下行指令 ===================== */

    /** 下发 4 轮闭环速度，参数按逻辑轮序 [FL,FR,RL,RR]，单位 ±1000。
     *  内部会自动做「接线映射 + 方向符号 + 限幅」。*/
    static void setSpeed(const int16_t spd[WHEEL_COUNT]);

    /** 下发 4 轮开环 PWM，参数按逻辑轮序，单位 ±3600。用于标定/排障。*/
    static void setPwm(const int16_t pwm[WHEEL_COUNT]);

    /** 闭环停车：目标速度清零（电机仍在闭环控制下保持不动，最安全）*/
    static void stop();

    /** 开环刹车：PWM 清零（失去闭环保持力，坡道上会溜车，仅排障用）*/
    static void brake();

    /** 把 config.h 里的电机型号/减速比/轮径/死区/上传开关写入驱动板 flash。
     *  【注意】写 flash 有寿命，别放在循环里调用。*/
    static void configureBoard();

    /** 写入速度环 PID。★驱动板文档明确说明：写 PID 会导致板子重启、电机停转★
     *  所以这个函数不能在上电流程里无脑调用，必须由用户显式触发。*/
    static void applyPid(float p, float i, float d);

    /** 配置编码器上传内容（a=累计计数 b=10ms增量 c=速度）*/
    static void setUpload(bool total, bool delta, bool speed);

    /** 运行期单独改写驱动板的一项参数（供 /motor_config 使用）：
     *    'm' → $mline:xx#      减速比
     *    'w' → $wdiameter:xx#  轮径 mm
     *    'd' → $deadzone:xxxx# PWM 死区
     *  【注意】必须在电机任务里调用（串口只有一个使用者）。*/
    static void sendRawBoardConfig(char which, int32_t value);

    static void requestVoltage();    /* 发送 $read_vol#   */
    static void requestFlash();      /* 发送 $read_flash# */
    static void factoryReset();      /* 发送 $flash_reset#（慎用，参数会丢）*/

    /* ===================== 上行数据读取 ===================== */

    static const MotorFeedback& feedback();

    /** 判断遥测是否新鲜（供上层做健康检查/故障判定）*/
    static bool encoderFresh(uint32_t timeoutMs);
    static bool telemetryAlive();

    /* ===================== 物理量转换（纯函数，可单测） =====================
     * 这一组函数是本文件的核心价值：把「编码器计数 / 米 / 米每秒 / 角度」
     * 之间的换算全部集中在一处，避免同样的公式在多个文件里各写一遍。
     * ------------------------------------------------------------------- */

    /** 编码器计数 → 行驶距离（米）
     *  距离 = 计数 × 每计数行驶距离 = 计数 × (π·D) / (PPR×减速比×倍频)*/
    static float countsToDistanceM(float counts);

    /** 行驶距离（米）→ 编码器计数（countsToDistanceM 的逆运算）*/
    static float distanceMToCounts(float meters);

    /** 编码器计数增量 → 距离增量（米）。语义与 countsToDistanceM 相同，
     *  单独提供是为了让「增量」这个语义在调用处更明确。*/
    static float encoderDeltaToDistanceM(int32_t counts);

    /** 左右轮编码器增量 → 机器人转过角度（弧度）
     *  这是「编码器→距离→角度」链路的差速形式：
     *     θ = (d_right - d_left) / 轮距
     *  左轮多走 → 右转（θ 为负，因为逆时针为正）。
     *  麦克纳姆底盘原地旋转时 4 轮都参与，用 odometry() 里的 wz 更准，
     *  这个函数主要用于「只有左右两组编码器」或快速自查的场合。*/
    static float encoderDeltaToAngleRad(int32_t leftCounts, int32_t rightCounts);

    /** 轮子线速度 (m/s) → 驱动板速度指令 (±1000)
     *  指令 = 轮速 / 满量程轮速 × 1000，满量程由 MOTOR_RATED_RPM 决定。*/
    static float wheelSpeedToCmd(float wheelMps);

    /** 驱动板速度指令 (±1000) → 轮子线速度 (m/s)（逆运算）*/
    static float cmdToWheelSpeed(int16_t cmd);

    /** 机器人线速度 (m/s) → 驱动板速度指令 (±1000)。
     *  仅用于「只驱动一个轮子」的排障场景；正式控制请走 chassisInverse。*/
    static float linearSpeedToCmd(float mps);

    /* ===================== 底盘运动学 ===================== */

    /** 逆运动学：底盘速度 → 4 个轮子的线速度（m/s，逻辑轮序）
     *  v_wheel[i] = M[i][0]*vx + M[i][1]*vy + M[i][2]*(Lx+Ly)*wz
     *  差速底盘只需把 §4 的矩阵与旋转臂改掉，本函数代码不用动。*/
    static void chassisInverse(float vx, float vy, float wz, float wheelMps[WHEEL_COUNT]);

    /** 正运动学：4 个轮子线速度 → 底盘速度（chassisInverse 的逆）
     *  vx = ( v1+v2+v3+v4)/4
     *  vy = (-v1+v2+v3-v4)/4
     *  wz = (-v1+v2-v3+v4)/(4*(Lx+Ly))   ← 推导见 .cpp 内注释 */
    static void chassisForward(const float wheelMps[WHEEL_COUNT],
                               float& vx, float& vy, float& wz);

    /* ===================== 里程计 ===================== */

    /** 里程计积分。每周期调用即可，内部只在「收到新编码器数据」时才真正积分，
     *  并使用两次编码器数据之间的真实时间差 —— 这是避免「积分时刻错位」
     *  导致里程计漂移的关键，详见 .cpp 注释。*/
    static void updateOdometry();

    static void resetOdometry();                 /* 位姿清零（复位/重新定位）*/
    static void setOdometry(float x, float y, float theta); /* 手动设定位姿 */
    static const RobotOdometry& odometry();

    /** 取出当前 4 轮线速度（m/s），供上层做打滑检测或调试 */
    static void getWheelSpeedsMps(float out[WHEEL_COUNT]);

private:
    /* ---- 串口收发内部实现 ---- */
    static void sendf(const char* fmt, ...);            /* 按 $...# 组帧发送 */
    static void rxByte(uint8_t b, uint32_t nowMs);      /* 接收状态机（逐字节）*/
    static void handleFrame(char* body, uint32_t nowMs);/* 处理一条完整帧内容 */
    static void handleBareCsv(char* line, uint32_t nowMs); /* 处理裸 CSV 行 */

    /* ---- 轻量解析工具（不依赖 sscanf/strtod，避免浮点格式化的额外代码体积）---- */
    static uint8_t parseIntList(const char* s, int32_t* out, uint8_t maxOut);
    static uint8_t parseFloatList(const char* s, float* out, uint8_t maxOut);
    static bool cmdMatch(const char* cmd, const char* alias);
    static int16_t clampI16(int32_t v, int16_t lo, int16_t hi);
    static int16_t roundI16(float v);
};

#endif /* MOTOR_PROTOCOL_H */

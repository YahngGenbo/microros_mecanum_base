#include "motor_protocol.h"

#include <stdarg.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

/**
 * ============================================================================
 *  motor_protocol.cpp  —  实现说明
 * ============================================================================
 *
 *  一、串口协议的「现实问题」
 *      《串口通信协议.xlsx》给出了 ESP32 → 驱动板 的全部指令，但没有给出
 *      驱动板 → ESP32 的**上传帧格式**。这是一个必须正面处理的未知量，
 *      本实现用三个手段把它变成「可现场自愈」的问题，而不是假设一个格式：
 *        1) 别名匹配：每条语义（编码器/电压/速度）接受多种可能的指令名；
 *        2) 智能兜底：未知指令名但恰好 4 个整数 → 按编码器数据处理
 *           （MOTOR_AUTO_DETECT_ENCODER，因为编码器上传是本工程最需要的上行数据）；
 *        3) 嗅探日志：未识别的帧原样打印（MOTOR_PROTOCOL_SNIFF），
 *           你只要打开串口监视器，看机器人静止/转动时板子到底吐了什么，
 *           再把那个指令名加到下面的别名表里即可，10 秒搞定。
 *
 *  二、轮序与符号的一致性（最容易出隐蔽 bug 的地方）
 *      本文件内部一律使用「逻辑轮序」[FL, FR, RL, RR]。
 *        · 发送时：wire[WIRE_i] = spd[i] × SIGN_i     （s_wire / s_dirSign 表）
 *        · 接收时：enc[i]      = raw[WIRE_i]          （同一张表反查）
 *      因为「给正指令 → 该电机编码器计数增加」这个关系是硬件固有的，
 *      所以加在指令上的符号必须同样加在计数上，否则里程计会出现
 *      「指令向前、里程计向后」的诡异现象。这一点在代码里通过同一个
 *      s_dirSign[] 表保证，不会两边写不一致。
 *
 *  三、里程计的积分时刻（第二容易出 bug 的地方）
 *      驱动板以固定节奏（例如 20ms）上传累计计数，而本函数被电机任务
 *      以 50Hz 调用。如果每 20ms 的控制周期都拿「当前计数 - 上次计数」
 *      去积分，就会把「没有新数据的周期」也算成 0 位移，时间轴被拉长，
 *      结果就是**里程计系统性偏小**（走得越远偏得越多）。
 *      正确做法：只在「收到新编码器帧」时积分，并且用两帧之间的真实
 *      时间差 dt。本实现的 fb.lastEncoderMs 就是这个时间戳。
 *
 *  四、数值与线程安全
 *      · s_fb（遥测）由电机任务写、由 ROS 任务读。32 位对齐的读写本身
 *        是原子的，配合「先写数据后写时间戳」的顺序，ROS 侧最坏情况是
 *        读到上一帧的数据（差一帧），不会读到撕裂的脏数据。里程计同理。
 *        这是嵌入式里常用的「无锁单生产者单消费者」模式，比加互斥锁
 *        省下每次 20ms 的锁开销。
 *      · 所有 UART 收发只在电机任务里发生，不与 ROS 任务竞争串口。
 * ============================================================================
 */

/* ======================= 内部静态状态 ======================= */

static MotorFeedback  s_fb;                 /* 遥测快照 */
static RobotOdometry  s_odom;               /* 里程计 */

/* 逻辑轮序 → 驱动板 M 口 / 物理转向符号 */
static const uint8_t s_wire[WHEEL_COUNT] = {
    (uint8_t)MOTOR_WIRE_FL, (uint8_t)MOTOR_WIRE_FR,
    (uint8_t)MOTOR_WIRE_RL, (uint8_t)MOTOR_WIRE_RR
};
static const float s_dirSign[WHEEL_COUNT] = {
    MOTOR_DIR_SIGN_FL, MOTOR_DIR_SIGN_FR, MOTOR_DIR_SIGN_RL, MOTOR_DIR_SIGN_RR
};

/* 接收帧状态机 */
static char     s_rxBuf[MOTOR_RX_FRAME_MAX];
static uint8_t  s_rxLen;
static bool     s_inFrame;

/* 裸 CSV 行缓冲（不带 $...# 包裹的板子） */
static char     s_lineBuf[MOTOR_RX_FRAME_MAX];
static uint8_t  s_lineLen;

/* 发送侧的「变化检测 + 心跳」状态 */
static int16_t  s_lastWire[WHEEL_COUNT];
static bool     s_hasLastCmd;
static uint32_t s_lastSendMs;

/* 里程计积分基准 */
static int32_t  s_odomLastEnc[WHEEL_COUNT];
static uint32_t s_odomEncStamp;             /* 上一次积分所用编码器帧的时间戳 */

/* ======================= 小工具 ======================= */

static inline float wrapPi(float a) {
    while (a >  (float)PI) a -= 2.0f * (float)PI;
    while (a < -(float)PI) a += 2.0f * (float)PI;
    return a;
}

static void trimInPlace(char* s) {
    if (!s) return;
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t' || s[n - 1] == '\r' || s[n - 1] == '\n')) {
        s[--n] = '\0';
    }
    size_t lead = 0;
    while (s[lead] == ' ' || s[lead] == '\t') lead++;
    if (lead > 0) memmove(s, s + lead, strlen(s + lead) + 1);
}

/* ============================================================================
 *  初始化
 * ==========================================================================*/
bool MotorProtocol::begin() {
    memset(&s_fb,   0, sizeof(s_fb));
    memset(&s_odom, 0, sizeof(s_odom));
    s_rxLen = 0; s_inFrame = false; s_lineLen = 0;
    s_hasLastCmd = false; s_lastSendMs = 0;
    s_odomEncStamp = 0;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
        s_odomLastEnc[i] = 0;
        s_lastWire[i]    = 0;
    }

    MOTOR_SERIAL.begin(MOTOR_BAUDRATE, SERIAL_8N1, MOTOR_RX_PIN, MOTOR_TX_PIN);
    MOTOR_SERIAL.setTimeout(0);      /* 只用 available()/read()，不做阻塞读 */
    delay(50);
    while (MOTOR_SERIAL.available() > 0) MOTOR_SERIAL.read();   /* 丢掉上电噪声 */

#if BATTERY_ADC_ENABLE
    /* 11dB 衰减 → 量程约 0~3.1V。分压电阻必须算好，否则会打坏 ADC 引脚。*/
    analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
    pinMode(BATTERY_ADC_PIN, INPUT);
#endif

    LOG_I("电机串口就绪: UART RX=GPIO%d TX=GPIO%d @%d", MOTOR_RX_PIN, MOTOR_TX_PIN, MOTOR_BAUDRATE);

    /* ---- 打印一份「参数传递链」的最终数值，方便和实测结果对照 ---- */
    LOG_I("---- 底盘参数自检 ----");
    LOG_I("减速比 %.0f:1  编码器 %.0fPPR  ×%.0f倍频 = %.0f 计数/圈",
          MOTOR_GEAR_RATIO, ENCODER_PPR, ENCODER_EDGES_PER_PPR, ENCODER_COUNTS_PER_REV);
    LOG_I("轮径 %.1fmm  周长 %.2fmm  每计数 %.4fmm",
          WHEEL_DIAMETER_MM, WHEEL_CIRCUMFERENCE_MM, METERS_PER_COUNT * 1000.0f);
    LOG_I("额定转速 %.0fRPM → 轮子满量程 %.3f m/s（速度指令 ±1000 对应）",
          MOTOR_RATED_RPM, WHEEL_MAX_LINEAR_MPS);
    LOG_I("轴距 %.0fmm 轮距 %.0fmm 旋转臂 K=%.1fmm",
          WHEEL_BASE_MM, WHEEL_TRACK_MM, KINEMATICS_WZ_SCALE_MM);
    LOG_I("----------------------");

#if MOTOR_WRITE_CONFIG_ON_BOOT
    configureBoard();
#else
    requestFlash();                 /* 只回读，供人工核对 */
    requestVoltage();
#endif
    return true;
}

/* ============================================================================
 *  下行：指令组帧
 *
 *  统一在这里做限幅与符号映射，调用者（ROS 桥）不需要关心。
 * ==========================================================================*/

/** 按 "$...+#' 组帧发送。用 vsnprintf 而不是多个 print()，
 *  保证一帧在串口上连续发出，不会被别的任务插进来打断（重要！）。*/
void MotorProtocol::sendf(const char* fmt, ...) {
    char buf[96];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    size_t len = (n < (int)sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1);
    MOTOR_SERIAL.write((const uint8_t*)buf, len);
    LOG_D("TX %s", buf);
}

int16_t MotorProtocol::clampI16(int32_t v, int16_t lo, int16_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int16_t)v;
}

int16_t MotorProtocol::roundI16(float v) {
    return (int16_t)(v >= 0.0f ? (v + 0.5f) : (v - 0.5f));
}

void MotorProtocol::setSpeed(const int16_t spd[WHEEL_COUNT]) {
    int16_t wire[WHEEL_COUNT] = {0, 0, 0, 0};
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
        /* 逻辑轮位 i → 驱动板 M 口 s_wire[i]，同时施加该轮的物理方向符号 */
        int32_t v = roundI16((float)spd[i] * s_dirSign[i]);
        wire[s_wire[i]] = clampI16(v, MOTOR_SPEED_CMD_MIN, MOTOR_SPEED_CMD_MAX);
    }

    uint32_t now = millis();
    bool changed = !s_hasLastCmd || (memcmp(wire, s_lastWire, sizeof(wire)) != 0);
    /* 指令没变时不必每周期重发，但也不能完全不发：
     * 有些板子带通信看门狗，静默超时会自己停车。MOTOR_KEEPALIVE_MS 兼顾两者。*/
    if (!changed && (uint32_t)(now - s_lastSendMs) < MOTOR_KEEPALIVE_MS) return;

    sendf("$spd:%d,%d,%d,%d#", wire[0], wire[1], wire[2], wire[3]);
    memcpy(s_lastWire, wire, sizeof(wire));
    s_lastSendMs = now;
    s_hasLastCmd  = true;
}

void MotorProtocol::setPwm(const int16_t pwm[WHEEL_COUNT]) {
    int16_t wire[WHEEL_COUNT] = {0, 0, 0, 0};
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
        int32_t v = roundI16((float)pwm[i] * s_dirSign[i]);
        wire[s_wire[i]] = clampI16(v, MOTOR_PWM_CMD_MIN, MOTOR_PWM_CMD_MAX);
    }
    sendf("$pwm:%d,%d,%d,%d#", wire[0], wire[1], wire[2], wire[3]);
    /* 开环模式下把速度指令基准清掉，避免下次 setSpeed 的「变化检测」误判 */
    s_hasLastCmd = false;
}

void MotorProtocol::stop() {
    /* 用闭环零速停车：驱动板会把轮子锁住，是最安全的停止方式 */
    sendf("$spd:0,0,0,0#");
    memset(s_lastWire, 0, sizeof(s_lastWire));
    s_hasLastCmd = true;
    s_lastSendMs = millis();
}

void MotorProtocol::brake() {
    /* 开环 PWM 清零：电机断电，坡道上会溜车，仅用于排障 */
    sendf("$pwm:0,0,0,0#");
    s_hasLastCmd = false;
}

void MotorProtocol::setUpload(bool total, bool delta, bool speed) {
    sendf("$upload:%d,%d,%d#", total ? 1 : 0, delta ? 1 : 0, speed ? 1 : 0);
}

void MotorProtocol::applyPid(float p, float i, float d) {
    /* ★ 驱动板文档：每写一次 PID，芯片会重启并把正在运动的电机停掉，属正常现象。
     *   因此调用后必须留出重启时间，且不要在运动中调用。*/
    LOG_W("写入 PID P=%.2f I=%.2f D=%.2f —— 驱动板将重启并停车", p, i, d);
    sendf("$MPID:%.2f,%.2f,%.2f#", p, i, d);
    delay(600);                     /* 等板子重启完成 */
    s_hasLastCmd = false;           /* 重启后必须重新下发速度 */
}

void MotorProtocol::sendRawBoardConfig(char which, int32_t value) {
    switch (which) {
    case 'm': sendf("$mline:%ld#",     (long)value); break;
    case 'w': sendf("$wdiameter:%ld#", (long)value); break;
    case 'd': sendf("$deadzone:%ld#",  (long)value); break;
    default:
        LOG_W("sendRawBoardConfig: 未知参数类型 '%c'", which);
        return;
    }
    LOG_I("已写入驱动板参数: %c = %ld", which, (long)value);
}

void MotorProtocol::requestVoltage() { sendf("$read_vol#"); }
void MotorProtocol::requestFlash()   { sendf("$read_flash#"); }
void MotorProtocol::factoryReset()   { sendf("$flash_reset#"); }

void MotorProtocol::configureBoard() {
    LOG_I("配置驱动板参数（写 flash）...");
    /* 顺序有讲究：先写「型号」，因为型号决定了板子内部其他的默认标定；
     * 再写减速比、轮径（决定它怎么把编码器算成速度）；最后写死区和上传项。*/
    sendf("$mtype:%d#", MOTOR_TYPE_CODE);                 delay(MOTOR_CONFIG_GAP_MS);
    sendf("$mline:%d#", (int)MOTOR_GEAR_RATIO);            delay(MOTOR_CONFIG_GAP_MS);
    sendf("$wdiameter:%d#", (int)(WHEEL_DIAMETER_MM + 0.5f)); delay(MOTOR_CONFIG_GAP_MS);
    sendf("$deadzone:%d#", MOTOR_DEADZONE);                delay(MOTOR_CONFIG_GAP_MS);
    setUpload(MOTOR_UPLOAD_TOTAL, MOTOR_UPLOAD_DELTA, MOTOR_UPLOAD_SPEED);
    delay(MOTOR_CONFIG_GAP_MS);

#if MOTOR_WRITE_PID_ON_BOOT
    applyPid(MOTOR_PID_P, MOTOR_PID_I, MOTOR_PID_D);
#else
    LOG_I("(跳过 PID 写入：MOTOR_WRITE_PID_ON_BOOT=0，需要时手动调用 applyPid)");
#endif

    requestFlash();     /* 回读，日志里核对参数是否真的写进去了 */
    requestVoltage();
}

/* ============================================================================
 *  上行：接收解析
 * ==========================================================================*/

void MotorProtocol::update() {
    uint32_t now = millis();

    /* 一次把 UART 缓冲抽干。X2 雷达那条串口数据量大，这条只有几十字节/帧，
     * while 循环不会造成长时间占用。*/
    while (MOTOR_SERIAL.available() > 0) {
        int b = MOTOR_SERIAL.read();
        if (b < 0) break;
        rxByte((uint8_t)b, now);
    }

#if BATTERY_ADC_ENABLE
    /* 板载 ADC 采样（若启用）。500ms 一次，16 次平均抑制噪声。
     * 注意这里用了 ~3ms 的忙等，占 20ms 周期的 15%，仅作为「驱动板不报电压」
     * 时的备选方案，所以默认关闭。*/
    static uint32_t s_lastAdcMs = 0;
    if ((uint32_t)(now - s_lastAdcMs) >= 500) {
        s_lastAdcMs = now;
        uint32_t acc = 0;
        for (uint8_t i = 0; i < BATTERY_ADC_SAMPLES; i++) {
            acc += analogReadMilliVolts(BATTERY_ADC_PIN);
            delayMicroseconds(200);
        }
        float mv = (float)acc / (float)BATTERY_ADC_SAMPLES;
        s_fb.voltage        = mv * BATTERY_DIVIDER_RATIO / 1000.0f;
        s_fb.lastVoltageMs  = now;
        s_fb.voltageValid   = true;
    }
#endif
}

/** 逐字节接收状态机。
 *  帧格式：'$' ... '#'（中间不含 '$'）。这种「首尾定界」的协议不需要转义，
 *  解析简单、对丢字节的容忍度也比固定长度帧好：
 *  丢一个字节最坏只会毁掉当前这一帧，下一个 '$' 就能重新同步。*/
void MotorProtocol::rxByte(uint8_t b, uint32_t nowMs) {
    if (b == '$') {                     /* 无论在哪，'$' 都表示一帧开始（重同步）*/
        s_inFrame = true;
        s_rxLen = 0;
        return;
    }

    if (s_inFrame) {
        if (b == '#') {                 /* 帧结束 */
            s_inFrame = false;
            s_rxBuf[s_rxLen] = '\0';
            if (s_rxLen > 0) handleFrame(s_rxBuf, nowMs);
            s_rxLen = 0;
            return;
        }
        if (s_rxLen < (MOTOR_RX_FRAME_MAX - 1)) {
            s_rxBuf[s_rxLen++] = (char)b;
        } else {                        /* 超长 → 判定为噪声/失步，丢弃整帧 */
            s_inFrame = false;
            s_rxLen   = 0;
            s_fb.framesError++;
        }
        return;
    }

#if MOTOR_PARSE_BARE_CSV
    /* 不在 $...# 帧内：尝试按「裸 CSV 行」处理（有些板子直接打印 4 个数字 + 换行）*/
    if (b == '\n' || b == '\r') {
        if (s_lineLen > 0) {
            s_lineBuf[s_lineLen] = '\0';
            handleBareCsv(s_lineBuf, nowMs);
            s_lineLen = 0;
        }
        return;
    }
    if (b >= 0x20 && b < 0x7F) {        /* 只收可打印字符，丢弃二进制噪声 */
        if (s_lineLen < (MOTOR_RX_FRAME_MAX - 1)) s_lineBuf[s_lineLen++] = (char)b;
        else s_lineLen = 0;             /* 行太长 → 丢弃 */
    }
#else
    (void)b;
#endif
}

/** 大小写不敏感地比较指令名（驱动板可能发 "ENC" 也可能发 "enc"）*/
bool MotorProtocol::cmdMatch(const char* cmd, const char* alias) {
    if (!cmd || !alias) return false;
    while (*cmd && *alias) {
        char a = *cmd++;
        char b = *alias++;
        if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
        if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
        if (a != b) return false;
    }
    return (*cmd == '\0' && *alias == '\0');
}

uint8_t MotorProtocol::parseIntList(const char* s, int32_t* out, uint8_t maxOut) {
    uint8_t n = 0;
    const char* p = s;
    while (*p && n < maxOut) {
        while (*p == ' ' || *p == '\t' || *p == ',') p++;
        if (!*p) break;

        bool neg = false;
        if (*p == '+' || *p == '-') { neg = (*p == '-'); p++; }
        if (!isdigit((unsigned char)*p)) break;     /* 遇到非数字 → 结束解析 */

        long v = 0;
        while (isdigit((unsigned char)*p)) {
            /* 用 long 累加而不是 double：编码器累计计数可能达到百万级，
             * float 只有 24 位尾数，超过 16777216 就会丢精度。*/
            v = v * 10 + (*p - '0');
            p++;
        }
        if (*p == '.') { p++; while (isdigit((unsigned char)*p)) p++; }  /* 容错丢小数 */
        out[n++] = (int32_t)(neg ? -v : v);

        while (*p && *p != ',') p++;                /* 跳到下一个分隔符 */
    }
    return n;
}

uint8_t MotorProtocol::parseFloatList(const char* s, float* out, uint8_t maxOut) {
    uint8_t n = 0;
    const char* p = s;
    while (*p && n < maxOut) {
        while (*p == ' ' || *p == '\t' || *p == ',') p++;
        if (!*p) break;

        bool neg = false;
        if (*p == '+' || *p == '-') { neg = (*p == '-'); p++; }
        if (!isdigit((unsigned char)*p) && *p != '.') break;

        double v = 0.0;
        while (isdigit((unsigned char)*p)) {
            v = v * 10.0 + (*p - '0');
            p++;
        }
        if (*p == '.') {
            p++;
            double f = 0.1;
            while (isdigit((unsigned char)*p)) {
                v += (*p - '0') * f;
                f *= 0.1;
                p++;
            }
        }
        out[n++] = (float)(neg ? -v : v);

        while (*p && *p != ',') p++;
    }
    return n;
}

/** 处理一条完整帧（已去掉 '$' 与 '#'）。
 *  可能的形态： "enc:123,456,789,1011" / "vol:12.35" / "spd:0,0,0,0" 等。*/
void MotorProtocol::handleFrame(char* body, uint32_t nowMs) {
    char* s = body;
    trimInPlace(s);
    if (*s == '\0') return;

    char* colon  = strchr(s, ':');
    char* cmd    = s;
    char* params = (char*)"";
    if (colon) {
        *colon = '\0';
        params = colon + 1;
        trimInPlace(cmd);
        trimInPlace(params);
    }

    int32_t ivals[8];
    float   fvals[8];
    bool    handled = false;

    /* ---------- 1) 编码器计数（累计总量）---------- */
    if (cmdMatch(cmd, "enc") || cmdMatch(cmd, "encoder") || cmdMatch(cmd, "e") ||
        cmdMatch(cmd, "cnt") || cmdMatch(cmd, "count") || cmdMatch(cmd, "total") ||
        cmdMatch(cmd, "odom")) {
        uint8_t n = parseIntList(params, ivals, 8);
        if (n >= WHEEL_COUNT) {
            /* 驱动板上传的是 M1..M4 的原始顺序，这里映射回逻辑轮序 */
            int32_t raw[WHEEL_COUNT] = { ivals[0], ivals[1], ivals[2], ivals[3] };
            for (uint8_t i = 0; i < WHEEL_COUNT; i++) s_fb.encoder[i] = raw[s_wire[i]];
            /* 【顺序很重要】先写数据，最后写时间戳。
             * ROS 侧以时间戳变化作为「有新数据」的判据，这样保证读到的
             * 数据一定是完整的。*/
            s_fb.lastEncoderMs = nowMs;
            s_fb.encoderValid  = true;
            s_fb.framesOk++;
            handled = true;
        }
    }
    /* ---------- 2) 10ms 增量计数 ---------- */
    else if (cmdMatch(cmd, "dlt") || cmdMatch(cmd, "delta") || cmdMatch(cmd, "inc") ||
             cmdMatch(cmd, "diff")) {
        uint8_t n = parseIntList(params, ivals, 8);
        if (n >= WHEEL_COUNT) {
            int32_t raw[WHEEL_COUNT] = { ivals[0], ivals[1], ivals[2], ivals[3] };
            for (uint8_t i = 0; i < WHEEL_COUNT; i++) s_fb.delta[i] = raw[s_wire[i]];
            s_fb.framesOk++;
            handled = true;
        }
    }
    /* ---------- 3) 轮速 ---------- */
    else if (cmdMatch(cmd, "spd") || cmdMatch(cmd, "speed") || cmdMatch(cmd, "rpm")) {
        uint8_t n = parseFloatList(params, fvals, 8);
        if (n >= WHEEL_COUNT) {
            float raw[WHEEL_COUNT] = { fvals[0], fvals[1], fvals[2], fvals[3] };
            for (uint8_t i = 0; i < WHEEL_COUNT; i++) s_fb.speed[i] = raw[s_wire[i]];
            s_fb.framesOk++;
            handled = true;
        }
    }
    /* ---------- 4) 电池电压 ---------- */
    else if (cmdMatch(cmd, "vol") || cmdMatch(cmd, "voltage") || cmdMatch(cmd, "bat") ||
             cmdMatch(cmd, "batt") || cmdMatch(cmd, "v")) {
        uint8_t n = parseFloatList(params, fvals, 8);
        if (n >= 1) {
            float v = fvals[0];
#if MOTOR_VOLT_MV_HEURISTIC
            /* 单位启发式：文档里 $read_vol# 没说单位。12V 电池若上报 12000 就是 mV；
             * 60V 以上按 mV 处理，60 以下按 V 处理 —— 覆盖 1S~14S 锂电全范围。*/
            if (v > 60.0f) v /= 1000.0f;
#endif
            s_fb.voltage       = v;
            s_fb.lastVoltageMs = nowMs;
            s_fb.voltageValid  = true;
            s_fb.framesOk++;
            handled = true;
        }
    }
    /* ---------- 5) flash 回读 ---------- */
    else if (cmdMatch(cmd, "flash") || cmdMatch(cmd, "read_flash") || cmdMatch(cmd, "cfg")) {
        uint8_t n = parseFloatList(params, fvals, 8);
        s_fb.flashCount = n;
        for (uint8_t i = 0; i < n && i < 8; i++) s_fb.flashValues[i] = fvals[i];
        s_fb.flashMs = nowMs;
        s_fb.framesOk++;
        handled = true;
        LOG_I("驱动板 flash 回读: %s", params);
        if (n >= 7) {
            /* 按文档顺序猜测字段（型号,死区,减速比,轮径,P,I,D）。
             * 这里只做「打印提示」，不自动改本机配置 —— 免得猜错了把参数带偏。*/
            LOG_I("  → 若顺序为[型号,死区,减速比,轮径,P,I,D] 则为: "
                  "type=%.0f dz=%.0f ratio=%.0f D=%.0f PID=%.2f/%.2f/%.2f",
                  fvals[0], fvals[1], fvals[2], fvals[3], fvals[4], fvals[5], fvals[6]);
        }
    }
    /* ---------- 6) 各种回显（$spd / $upload / $mtype ... 被回显时静默记账）---------- */
    else if (cmdMatch(cmd, "upload") || cmdMatch(cmd, "mtype") || cmdMatch(cmd, "mline") ||
             cmdMatch(cmd, "wdiameter") || cmdMatch(cmd, "deadzone") || cmdMatch(cmd, "mpid") ||
             cmdMatch(cmd, "ok") || cmdMatch(cmd, "ack")) {
        s_fb.framesOk++;
        handled = true;
        LOG_D("驱动板回显: %s:%s", cmd, params);
    }

    /* ---------- 7) 未知帧：先尝试「4 个整数 = 编码器」的兜底 ---------- */
    if (!handled) {
#if MOTOR_AUTO_DETECT_ENCODER
        uint8_t n = parseIntList(params, ivals, 8);
        if (n == WHEEL_COUNT) {
            int32_t raw[WHEEL_COUNT] = { ivals[0], ivals[1], ivals[2], ivals[3] };
            for (uint8_t i = 0; i < WHEEL_COUNT; i++) s_fb.encoder[i] = raw[s_wire[i]];
            s_fb.lastEncoderMs = nowMs;
            s_fb.encoderValid  = true;
            s_fb.framesOk++;
            s_fb.framesUnknown++;
            /* 只在开头提示几次，避免刷屏 */
            if (s_fb.framesUnknown <= 3) {
                LOG_W("未知帧 \"%s:%s\" 但恰好 4 个整数 → 已按编码器数据处理。"
                      "若不对请把指令名加入别名表并关闭 MOTOR_AUTO_DETECT_ENCODER", cmd, params);
            }
            return;
        }
#endif
        s_fb.framesUnknown++;
#if MOTOR_PROTOCOL_SNIFF
        if (s_fb.framesUnknown <= 20 || (s_fb.framesUnknown % 100) == 0) {
            LOG_W("未知帧 #%lu: \"%s:%s\"（原文已打印，用于确认真实上传格式）",
                  (unsigned long)s_fb.framesUnknown, cmd, params);
        }
#endif
    }
}

/** 裸 CSV 兜底：整行只有数字、逗号、空格、正负号时才处理 */
void MotorProtocol::handleBareCsv(char* line, uint32_t nowMs) {
    trimInPlace(line);
    if (*line == '\0') return;                  /* 空行（例如 \r\n 的 \n）*/
    for (const char* p = line; *p; p++) {
        if (!isdigit((unsigned char)*p) && *p != ',' && *p != ' ' &&
            *p != '-' && *p != '+' && *p != '.' && *p != '\t') {
            return;                             /* 含其它字符 → 不是数据行 */
        }
    }
    /* 先按整数解析：4 个大整数就是编码器 */
    int32_t ivals[8];
    uint8_t n = parseIntList(line, ivals, 8);
    if (n == WHEEL_COUNT) {
        int32_t raw[WHEEL_COUNT] = { ivals[0], ivals[1], ivals[2], ivals[3] };
        for (uint8_t i = 0; i < WHEEL_COUNT; i++) s_fb.encoder[i] = raw[s_wire[i]];
        s_fb.lastEncoderMs = nowMs;
        s_fb.encoderValid  = true;
        s_fb.framesOk++;
        LOG_D("裸CSV→编码器: %s", line);
        return;
    }
    /* 单个小数 → 可能是电压 */
    float fvals[8];
    n = parseFloatList(line, fvals, 8);
    if (n == 1 && fvals[0] > 1.0f) {
        float v = fvals[0];
#if MOTOR_VOLT_MV_HEURISTIC
        if (v > 60.0f) v /= 1000.0f;
#endif
        s_fb.voltage       = v;
        s_fb.lastVoltageMs = nowMs;
        s_fb.voltageValid  = true;
        s_fb.framesOk++;
        LOG_D("裸CSV→电压: %s", line);
    }
}

/* ============================================================================
 *  遥测状态查询
 * ==========================================================================*/
const MotorFeedback& MotorProtocol::feedback() { return s_fb; }

bool MotorProtocol::encoderFresh(uint32_t timeoutMs) {
    if (!s_fb.encoderValid) return false;
    return (uint32_t)(millis() - s_fb.lastEncoderMs) <= timeoutMs;
}

bool MotorProtocol::telemetryAlive() {
    return encoderFresh(MOTOR_TELEMETRY_WARN_MS);
}

/* ============================================================================
 *  物理量转换
 *
 *  【核心公式链】以 60mm 轮径 / 13:1 / 11PPR / 4 倍频 为例：
 *     每圈计数 = 11 × 13 × 4              = 572 counts/圈
 *     轮周长   = π × 60mm                 = 188.50 mm
 *     每计数   = 188.50mm / 572           = 0.3296 mm/count
 *     满量程   = 366rpm/60 × 0.18850m     = 1.1491 m/s
 *     1 m/s    = 1 / 1.1491 × 1000        ≈ 870 个指令单位
 * ==========================================================================*/

float MotorProtocol::countsToDistanceM(float counts) {
    return counts * METERS_PER_COUNT;
}

float MotorProtocol::distanceMToCounts(float meters) {
    if (METERS_PER_COUNT <= 0.0f) return 0.0f;
    return meters / METERS_PER_COUNT;
}

float MotorProtocol::encoderDeltaToDistanceM(int32_t counts) {
    return (float)counts * METERS_PER_COUNT;
}

float MotorProtocol::encoderDeltaToAngleRad(int32_t leftCounts, int32_t rightCounts) {
    if (WHEEL_TRACK_MM <= 0.0f) return 0.0f;
    float dLeft  = encoderDeltaToDistanceM(leftCounts);
    float dRight = encoderDeltaToDistanceM(rightCounts);
    /* 差速转向几何：左右轮走过的弧长差 = 轮距 × 转角。
     *   左轮多走 → 车向右转 → 按 ROS（逆时针为正）是负角。
     * 麦克纳姆原地旋转时这个公式也能用（此时左右轮速度相反）。*/
    return (dRight - dLeft) / (WHEEL_TRACK_MM / 1000.0f);
}

float MotorProtocol::wheelSpeedToCmd(float wheelMps) {
    if (WHEEL_MAX_LINEAR_MPS <= 0.0f) return 0.0f;
    float cmd = wheelMps / WHEEL_MAX_LINEAR_MPS * 1000.0f;
    if (cmd >  (float)MOTOR_SPEED_CMD_MAX) cmd = (float)MOTOR_SPEED_CMD_MAX;
    if (cmd <  (float)MOTOR_SPEED_CMD_MIN) cmd = (float)MOTOR_SPEED_CMD_MIN;
    return cmd;
}

float MotorProtocol::cmdToWheelSpeed(int16_t cmd) {
    return ((float)cmd / 1000.0f) * WHEEL_MAX_LINEAR_MPS;
}

float MotorProtocol::linearSpeedToCmd(float mps) {
    return wheelSpeedToCmd(mps);
}

/* ============================================================================
 *  底盘运动学
 *
 *  【逆运动学推导（以标准 X 型麦克纳姆为例）】
 *    辊子与轮轴成 45°，所以每个轮子对「前后」和「左右」的贡献都是 1/√2 的
 *    分量。把 4 个轮的 1/√2 约掉后得到简洁的整数系数矩阵：
 *        v_FL = vx - vy - K·wz
 *        v_FR = vx + vy + K·wz
 *        v_RL = vx + vy - K·wz
 *        v_RR = vx - vy + K·wz     其中 K = Lx + Ly = (轴距+轮距)/2
 *    直觉解释：
 *      · 每个轮子都参与前后运动 → vx 的系数对 4 个轮都是 +1；
 *      · 左移(vy>0)时，左前/右后轮“顺”着辊子、右前/左后轮“逆”着辊子，
 *        所以 vy 的符号是 -1/+1/+1/-1；
 *      · 逆时针自转(wz>0)时，右前/右后要往前推、左前/左后往后推，
 *        所以 wz 的符号是 -1/+1/-1/+1，乘上等效力臂 K。
 *
 *  【正运动学（从上式解出，不是另外凑的）】
 *    (1)+(2)+(3)+(4)       → 4·vx            → vx = Σvi / 4
 *    -(1)+(2)+(3)-(4)      → 4·vy            → vy = (-v1+v2+v3-v4)/4
 *    -(1)+(2)-(3)+(4)      → 4·K·wz          → wz = (-v1+v2-v3+v4)/(4K)
 *    这三条正是下面 chassisForward() 的实现。之所以能这样“加加减减”解出来，
 *    是因为 4 个方程对 3 个未知量是超定的，而系数矩阵的这几种行组合恰好
 *    把 vx/vy/wz 单独消出来。
 * ==========================================================================*/

void MotorProtocol::chassisInverse(float vx, float vy, float wz, float wheelMps[WHEEL_COUNT]) {
    static const int8_t M[WHEEL_COUNT][3] = KINEMATICS_MATRIX;
    /* 旋转臂从 mm 换成 m：这样 vz(rad/s) × K(m) 直接得到 m/s */
    const float K = KINEMATICS_WZ_SCALE_MM / 1000.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
        wheelMps[i] = (float)M[i][0] * vx
                    + (float)M[i][1] * vy
                    + (float)M[i][2] * K * wz;
    }
}

void MotorProtocol::chassisForward(const float w[WHEEL_COUNT], float& vx, float& vy, float& wz) {
    const float K = KINEMATICS_WZ_SCALE_MM / 1000.0f;
    vx = ( w[WHEEL_FL] + w[WHEEL_FR] + w[WHEEL_RL] + w[WHEEL_RR]) * 0.25f;
    vy = (-w[WHEEL_FL] + w[WHEEL_FR] + w[WHEEL_RL] - w[WHEEL_RR]) * 0.25f;
    wz = (K > 0.0f)
       ? ((-w[WHEEL_FL] + w[WHEEL_FR] - w[WHEEL_RL] + w[WHEEL_RR]) / (4.0f * K))
       : 0.0f;      /* 防御性判断：K 配错成 0 时不要产生除零(inf)*/
}

/* ============================================================================
 *  里程计
 * ==========================================================================*/

void MotorProtocol::updateOdometry() {
    if (!s_fb.encoderValid) return;
    /* 没有新的编码器帧 → 不积分（关键！见文件头 §三 的说明）*/
    if (s_fb.lastEncoderMs == s_odomEncStamp) return;

    uint32_t now = s_fb.lastEncoderMs;
    uint32_t dtMs = (uint32_t)(now - s_odomEncStamp);

    /* 第一帧：只建立基准，不产生位移 */
    if (s_odomEncStamp == 0 || dtMs == 0 || dtMs > 1000) {
        for (uint8_t i = 0; i < WHEEL_COUNT; i++) s_odomLastEnc[i] = s_fb.encoder[i];
        s_odomEncStamp = now;
        if (dtMs > 1000) LOG_W("编码器数据间隔 %lums 过大，已重新建立里程计基准", (unsigned long)dtMs);
        return;
    }

    const float dt = (float)dtMs / 1000.0f;
    float wheelMps[WHEEL_COUNT];

    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
        int32_t d = s_fb.encoder[i] - s_odomLastEnc[i];
        s_odomLastEnc[i] = s_fb.encoder[i];
        /* 先按「计数→米」换算，再乘方向符号。
         * 符号必须在这里补上：如果某个轮子 MOTOR_DIR_SIGN 是 -1，
         * 那么机器人前进时它的计数是减少的，不补符号里程计会反向。*/
        float dm = encoderDeltaToDistanceM(d) * s_dirSign[i];
        wheelMps[i] = dm / dt;
        s_odom.wheelMps[i] = wheelMps[i];
    }

    float vx, vy, wz;
    chassisForward(wheelMps, vx, vy, wz);

    /* 中点法积分：用半个步长后的航向角去投影本步位移。
     * 比「先用旧航向积分再更新航向」精度高一阶，转弯时的轨迹更接近圆弧，
     * 这是航迹推算里的标准做法。*/
    const float thetaMid = s_odom.theta + wz * dt * 0.5f;
    s_odom.x += (vx * cosf(thetaMid) - vy * sinf(thetaMid)) * dt;
    s_odom.y += (vx * sinf(thetaMid) + vy * cosf(thetaMid)) * dt;
    s_odom.theta = wrapPi(s_odom.theta + wz * dt);

    s_odom.vx = vx;
    s_odom.vy = vy;
    s_odom.wz = wz;
    s_odom.stampMs = now;
    s_odom.cycles++;
    s_odomEncStamp = now;
}

void MotorProtocol::resetOdometry() {
    s_odom.x = 0.0f; s_odom.y = 0.0f; s_odom.theta = 0.0f;
    s_odom.vx = 0.0f; s_odom.vy = 0.0f; s_odom.wz = 0.0f;
    s_odom.cycles = 0;
    s_odom.stampMs = millis();
    s_odomEncStamp = 0;             /* 让下一帧重新建立基准，避免把旧差值算进去 */
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) s_odom.wheelMps[i] = 0.0f;
}

void MotorProtocol::setOdometry(float x, float y, float theta) {
    s_odom.x = x; s_odom.y = y; s_odom.theta = wrapPi(theta);
}

const RobotOdometry& MotorProtocol::odometry() { return s_odom; }

void MotorProtocol::getWheelSpeedsMps(float out[WHEEL_COUNT]) {
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) out[i] = s_odom.wheelMps[i];
}

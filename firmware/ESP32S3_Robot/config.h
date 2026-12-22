#ifndef CONFIG_H
#define CONFIG_H

/**
 * ============================================================================
 *  config.h  —  ESP32-S3 机器人控制器「全局配置中心」
 * ============================================================================
 *
 *  【本文件的设计意图】
 *  整个工程只有这一个文件需要按你的硬件去改。其它 11 个文件都是「算法 + 逻辑」，
 *  不含任何硬编码的魔法数字。这样做的原因很实际：
 *    1) 换电机/换轮径/换底盘形式时，只动一处，不会漏改；
 *    2) 调参（PID、限速、超时）不需要碰业务代码，降低改坏逻辑的风险；
 *    3) 所有物理量都带「单位后缀」（_MM / _MPS / _MS / _RPM），避免单位混用错误
 *       ——这是机器人代码最经典的 bug 来源（mm 和 m 混用、RPM 和 rad/s 混用）。
 *
 *  【硬件清单（本配置对应的目标硬件）】
 *    - 主控：ESP32-S3（如 ESP32-S3-DevKitC-1，N8R2/N8R8 均可）
 *    - 电机：JGB37-520 直流减速电机 ×4，12V 供电
 *             减速比 1:13，编码器 11 PPR（霍尔编码器，A/B 两相）
 *    - 驱动：串口四路电机驱动板（ASCII 指令 $cmd:param#，见 motor_protocol.cpp）
 *            该板自带速度闭环 PID + 编码器采集 + 电池电压采集
 *    - 雷达：YDLIDAR X2（三角测距，5V 供电约 400mA，TTL 3.3V 串口 115200）
 *    - 底盘：麦克纳姆轮 ×4（也支持差速/四轮滑移，见 §4）
 *
 *  【重要】本文件不依赖 Arduino.h，只用 C 预处理器，因此可以被 PC 上的
 *          单元测试直接 include（见 test_host.cpp），用于验证运动学与协议解析。
 * ============================================================================
 */

/* 固件版本（打印到串口，也在 ROS 参数中可见） */
#define FW_VERSION              "1.0.0"

/* 项目 PI：不依赖 Arduino 的 PI / math.h 的 M_PI，保证本文件可独立编译 */
#define CFG_PI                  3.14159265358979323846f

/* ---------------------------------------------------------------------------
 * §0  调试输出开关
 *     DEBUG_LEVEL: 0=全静默  1=只报错  2=常规信息  3=详细(含每帧收发)
 *     量产时建议设为 1，调试协议时设为 3。
 *
 *  【关于 #ifndef 保护】下面这几个宏外加了 #ifndef 判断，于是也可以在编译
 *  命令行上用 -D 覆盖，例如：-DDEBUG_LEVEL=0 -DLIDAR_DIST_CORRECTION=0
 *  这样做是为了让宿主机单元测试（tools/run_host_tests.ps1）能在不改动本文件
 *  的前提下，对「开/关距离校正」「静默日志」等变体做验证。
 *  你自己工程里如果想临时压掉某个开关，也可以用同样的办法。
 * ------------------------------------------------------------------------ */
#ifndef DEBUG_LEVEL
#define DEBUG_LEVEL             2
#endif
#ifndef LOG_ENABLE
#define LOG_ENABLE              1
#endif

/* ---------------------------------------------------------------------------
 * §1  WiFi 与 micro-ROS Agent
 *
 *  micro-ROS 的通信模型：ESP32 上跑一个「客户端」，PC 上跑 micro_ros_agent，
 *  两者通过 UDP(XRCE-DDS) 通信。所以这里填的是 PC 的 IP，不是 ESP32 的 IP。
 *
 *  PC 端启动 Agent 的命令（注意 IP 要写 PC 在局域网中的地址）：
 *    ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6
 *  查看 PC IP：Windows 用 ipconfig，Linux 用 ip addr。
 *  防火墙必须放行 UDP 8888（Windows 首次运行会弹窗询问，要选「允许」）。
 * ------------------------------------------------------------------------ */
#define WIFI_SSID               "你的WiFi名"
#define WIFI_PASSWORD           "你的WiFi密码"
#define AGENT_IP                "192.168.1.100"
#define AGENT_PORT              8888

#define WIFI_CONNECT_TIMEOUT_MS 20000   /* 首次连 WiFi 的超时；超时进 FAULT 重试 */
#define WIFI_RETRY_INTERVAL_MS  5000    /* 掉线后重连的最小间隔 */
#define AGENT_PING_TIMEOUT_MS   500     /* 单次 ping Agent 的超时 */
#define AGENT_PING_ATTEMPTS     3       /* 单次 ping 的重试次数 */
#define AGENT_PING_INTERVAL_MS  1000    /* 运行期间周期性 ping 的间隔（掉线检测）*/
#define AGENT_LOST_REINIT       1       /* 1=Agent 丢失时销毁并重建 ROS 实体(慢但稳)
                                         * 0=只标记错误、等 ping 恢复(快，但偶发
                                         *   实体失效时需手动重启)  */

/* ---------------------------------------------------------------------------
 * §2  引脚定义（ESP32-S3）
 *
 *  【选脚注意事项 — ESP32-S3 的坑】
 *    - GPIO0 / GPIO3 / GPIO45 / GPIO46 是 strapping 脚，上电电平决定启动模式，
 *      不要拿来做输出（尤其 GPIO0 拉低会进下载模式）。
 *    - GPIO19 / GPIO20 是原生 USB D-/D+，用 USB-CDC 调试时不能占用。
 *    - GPIO26~GPIO32 接内部 SPI Flash；若模组带 Octal PSRAM（N8R8 等）
 *      则 GPIO33~GPIO37 也被占用，绝对不能使用。
 *    - 下列引脚是安全的：1,2,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,21,38~42,47,48
 *
 *  UART 分配：
 *    UART0 = USB 串口（用于 debug 打印，由 Serial 使用）
 *    UART1 = 电机驱动板（Serial1）
 *    UART2 = YDLIDAR X2（Serial2）
 * ------------------------------------------------------------------------ */
#define MOTOR_SERIAL            Serial1
#define MOTOR_RX_PIN            4       /* ESP32 RX  <- 驱动板 TX */
#define MOTOR_TX_PIN            5       /* ESP32 TX  -> 驱动板 RX */
#define MOTOR_BAUDRATE          115200

#define LIDAR_SERIAL            Serial2
#define LIDAR_RX_PIN            6       /* ESP32 RX  <- 雷达 TX */
#define LIDAR_TX_PIN            7       /* ESP32 TX  -> 雷达 RX（X2 只用于查询/预留）*/
#define LIDAR_BAUDRATE          115200  /* X2 固定 115200，8N1，不可改 */

/* X2L 的电机使能脚：X2L 该脚「悬空=转，拉高=停」；标准 X2 为 4pin 无此脚。
 * 填 -1 表示不控制（推荐，标准 X2 上电即自转）。 */
#define LIDAR_MOTOR_PIN         (-1)

#define STATUS_LED_PIN          48      /* DevKitC-1 板载 WS2812 为 GPIO48 */
#define STATUS_LED_IS_WS2812    1       /* 1=板载 RGB(WS2812,用 RMT 驱动)
                                         * 0=普通 LED(用 digitalWrite) */

/* 电池 ADC 采样（可选）。默认关闭，因为驱动板本身会上报电池电压。
 * 若要自己分压采样：电池 -> 分压电阻 -> GPIO，注意 ADC 满量程约 3.1V(11dB 衰减)。*/
#define BATTERY_ADC_ENABLE      0
#define BATTERY_ADC_PIN         1       /* ESP32-S3 的 ADC1 通道为 GPIO1~GPIO10 */
#define BATTERY_DIVIDER_RATIO   5.0f    /* 分压比 = (R上+R下)/R下。例：100k/24k ≈ 5.17
                                         * 【必须先算清楚再上电，否则烧 ADC 引脚】*/
#define BATTERY_ADC_SAMPLES     16      /* 多次采样取平均，抑制 ADC 噪声 */
#define BATTERY_EMPTY_V         9.6f    /* 3S 锂电 3.2V/cell 截止 */
#define BATTERY_FULL_V          12.6f   /* 3S 锂电 4.2V/cell 满电 */

/* ===========================================================================
 * §3  电机与机械参数  ★★★ 整个工程最关键的参数区 ★★★
 *
 *  【参数传递链 — 一定要理解这条链，否则调不出正确的速度】
 *
 *    ROS 层 cmd_vel(vx,vy,wz)  [m/s, rad/s]
 *          ↓ 底盘逆运动学 (§4)
 *    每个轮子的线速度 v_wheel  [m/s]      ← 轮子与地面的相对线速度
 *          ↓ v_wheel / 轮周长 = 轮子转速 n_wheel [rps]
 *    轮子转速 n_wheel          [rps]
 *          ↓ 除以满量程 n_max (由 MOTOR_RATED_RPM 决定) × 1000
 *    电机板速度指令 $spd:±1000#           ← 驱动板内部再做闭环 PID
 *
 *  【为什么电机端不用管减速比？】
 *    因为「减速比」和「轮径」都已经通过 $mline / $wdiameter 写进驱动板，
 *    驱动板自己知道「轮子转一圈 = 多少编码器计数」。
 *    而轮径/减速比在 ESP32 侧同样需要 —— 用来把 m/s 换成轮子 rps。
 *    两边必须填写一致，否则会出现「ROS 说走了 1m，实际走了 0.8m」的系统性误差。
 * =========================================================================== */

/* --- 3.1 电机本体 --- */
#define MOTOR_TYPE_CODE         1       /* 驱动板 $mtype 参数：
                                         * 1=520电机(本工程) 2=310电机
                                         * 3=TT电机(带编码器) 4=TT电机(不带编码器) */
#define MOTOR_GEAR_RATIO        13.0f   /* 减速比 13:1（写入驱动板 $mline:13#）*/
#define ENCODER_PPR             11.0f   /* 编码器线数 11 PPR（电机轴侧，每转 11 个脉冲）*/

/* 编码器倍频方式 —— 决定「轮子转一圈算多少计数」，是里程计精度的根本。
 *   4 = 四倍频（A/B 两相上升+下降沿都计数）：11 × 13 × 4 = 572 counts/圈
 *   2 = 二倍频                                     ：11 × 13 × 2 = 286
 *   1 = 单相单沿计数                               ：11 × 13   = 143
 * 【如何确认你板子用的是哪种】见文件末尾 §12「编码器标定」，
 *  实测法：让轮子手动转 10 圈，看 $upload 上报的总计数除以 10 等于多少。 */
#define ENCODER_EDGES_PER_PPR   4.0f
#define ENCODER_COUNTS_PER_REV  (ENCODER_PPR * MOTOR_GEAR_RATIO * ENCODER_EDGES_PER_PPR)

/* --- 3.2 轮子 --- */
#define WHEEL_DIAMETER_MM       60.0f   /* 轮径 60mm（实测值优先；标称 60 常有 ±1mm 误差，
                                         * 而轮径直接线性影响里程计，建议实测外径）*/
#define WHEEL_CIRCUMFERENCE_MM  (CFG_PI * WHEEL_DIAMETER_MM)          /* ≈188.50 mm */
#define METERS_PER_COUNT        (WHEEL_CIRCUMFERENCE_MM / 1000.0f / ENCODER_COUNTS_PER_REV)
/* ↑ 每个编码器计数对应的行驶距离 ≈ 0.1885/572 = 0.0003296 m = 0.3296 mm */

/* --- 3.3 电机额定转速（决定「速度指令 ±1000」对应多快）---
 * JGB37-520 12V / 13:1 的输出轴空载转速。它决定了速度环的满量程：
 *   轮子最大线速度 = 366rpm / 60 × 0.1885m ≈ 1.15 m/s
 * 【注意】驱动板内部把 ±1000 映射到多大的实际转速，属于板子固件的约定。
 *  如果实测「发 1000 只跑到 0.6m/s」，改这个值即可（见 §12 速度标定）。*/
#define MOTOR_RATED_RPM         366.0f
#define WHEEL_MAX_LINEAR_MPS    (MOTOR_RATED_RPM / 60.0f * WHEEL_CIRCUMFERENCE_MM / 1000.0f)

/* --- 3.4 底盘几何 --- */
#define WHEEL_BASE_MM           200.0f  /* 轴距：前轮中心到后轮中心的距离 */
#define WHEEL_TRACK_MM          200.0f  /* 轮距：左轮中心到右轮中心的距离
                                         * 【必须实测】一般与轴距不等，量一下左右轮
                                         * 接地点的中心距，对旋转精度影响很大 */
#define ROBOT_RADIUS_MM         150.0f  /* 机器人外接圆半径（仅用于 ROS 代价地图参考）*/

/* --- 3.5 轮序约定与接线映射（非常重要，接错线就会原地打转）---
 * 本工程内部所有数组一律按「从车顶往下看、车头朝前」的固定逻辑顺序排列：
 *
 *   数组下标 0   下标 1          0 = FL = Front-Left  左前
 *   数组下标 2   下标 3          1 = FR = Front-Right 右前
 *                               2 = RL = Rear-Left   左后
 *        前 (X+)                3 = RR = Rear-Right  右后
 *
 * 而驱动板丝印是 M1/M2/M3/M4（对应 $spd 的 4 个参数位置）。
 * 下面这张表说明「逻辑轮位 → 驱动板 M 口（0 基）」：
 *   MOTOR_WIRE_FL = 0 表示 左前轮 接在驱动板 M1 上
 * 如果你把 M2 接成了右后轮，就把 MOTOR_WIRE_RR 改成 1。
 * 【这样做的价值】接线顺序变了不用改任何算法代码，改 4 个数字即可。 */
#define MOTOR_WIRE_FL           0       /* 左前轮 → 驱动板 M1 */
#define MOTOR_WIRE_FR           1       /* 右前轮 → 驱动板 M2 */
#define MOTOR_WIRE_RL           2       /* 左后轮 → 驱动板 M3 */
#define MOTOR_WIRE_RR           3       /* 右后轮 → 驱动板 M4 */

/* 逻辑轮位（数组下标）的语义化别名 */
#define WHEEL_FL                0
#define WHEEL_FR                1
#define WHEEL_RL                2
#define WHEEL_RR                3
#define WHEEL_COUNT             4

/* --- 3.6 每个轮子的方向符号（修正「镜像安装」与「接线反相」）---
 * 含义：该逻辑轮位收到「+1 的向前线速度」时，实际应该给驱动板什么符号的指令。
 *   +1.0f = 驱动板正指令让该轮驱动机器人前进
 *   -1.0f = 反相（把正指令变成负指令）
 * 【默认全 +1，首次上车必须按下面步骤校准】：
 *   1) 把车架空（轮子离地），确保安全；
 *   2) ros2 topic pub --once /motor_speeds std_msgs/msg/Int32MultiArray "{data: [100,0,0,0]}"
 *      观察这个轮子的转向：朝车头方向转 = 该符号应为 +1；
 *   3) 依次测 [0,100,0,0] / [0,0,100,0] / [0,0,0,100]；
 *   4) 记下每个逻辑轮位对应哪个物理轮子（填到 §3.5 的 WIRE 表），
 *      以及它正转时是向前还是向后（填到下面这张表）。
 * 物理上最常见的情况：左右电机镜像安装，同一符号会让一侧正转一侧反转，
 * 这时把对应位置改成 -1.0f 即可。 */
#define MOTOR_DIR_SIGN_FL       (+1.0f)
#define MOTOR_DIR_SIGN_FR       (+1.0f)
#define MOTOR_DIR_SIGN_RL       (+1.0f)
#define MOTOR_DIR_SIGN_RR       (+1.0f)

/* ===========================================================================
 * §4  底盘运动学模型
 *
 *  【需求里同时提到「麦克纳姆轮模型」和「差速分解」，本工程用同一套矩阵统一：
 *    麦克纳姆 ←→ 差速 只是矩阵取值不同，改矩阵即可，算法代码完全不用动。】
 *
 *  设：vx=前后速度(m/s，前为正)，vy=左右速度(m/s，左为正)，
 *      wz=自转角速度(rad/s，逆时针为正)，
 *      Lx=轴距/2，Ly=轮距/2，K=Lx+Ly（麦克纳姆的等效旋转臂）
 *
 *  逆运动学（底盘→4 个轮子的线速度）：
 *      v_wheel[i] = M[i][0]*vx + M[i][1]*vy + M[i][2]*K*wz
 *
 *  正运动学（4 个轮子→底盘速度）：
 *      vx = ( v1 + v2 + v3 + v4) / 4
 *      vy = (-v1 + v2 + v3 - v4) / 4
 *      wz = (-v1 + v2 - v3 + v4) / (4*K)
 *  （正运动学是从上面 4 个方程解出来的，不是凑的 —— 见 motor_protocol.cpp 注释推导）
 *
 *  【麦克纳姆轮 M 矩阵】辊子呈「O 型/X 型」时符号不同，标准 X 型（最常见）：
 *           vx   vy   K*wz
 *    FL:  [  1,  -1,   -1 ]
 *    FR:  [  1,  +1,   +1 ]
 *    RL:  [  1,  +1,   -1 ]
 *    RR:  [  1,  -1,   +1 ]
 *
 *  【四轮差速/滑移（skid-steer）M 矩阵，用轮距一半作为旋转臂】：
 *    FL:  [ 1, 0, -1 ]   FR: [ 1, 0, +1 ]
 *    RL:  [ 1, 0, -1 ]   RR: [ 1, 0, +1 ]
 *   并且把 KINEMATICS_WZ_SCALE_MM 改成 (WHEEL_TRACK_MM/2)
 *
 *  【如果上车后发现「发 vx 车却斜着走」或「发 wz 车却平移」】：
 *   说明辊子朝向与上表不符，按下面几种组合逐个试即可（不用改代码）：
 *        [ 1, +1, -1 ] / [ 1, -1, +1 ] / [ 1, +1, +1 ] / [ 1, -1, -1 ] ...
 *   判据：单独发 vx=0.2 时车必须严格直行；单独发 wy=0.2 时必须严格左移。
 * =========================================================================== */

#define KINEMATICS_MATRIX       { { 1, -1, -1 },   \
                                  { 1,  1,  1 },   \
                                  { 1,  1, -1 },   \
                                  { 1, -1,  1 } }

/* 旋转臂系数：麦克纳姆用 Lx+Ly；差速底盘请改成 (WHEEL_TRACK_MM / 2.0f) */
#define KINEMATICS_WZ_SCALE_MM  ((WHEEL_BASE_MM + WHEEL_TRACK_MM) / 2.0f)

/* ===========================================================================
 * §5  串口电机驱动板协议参数
 *
 *  协议格式：$指令:参数#    （ASCII，'$' 开头，'#' 结尾，可带多个逗号分隔参数）
 *  本工程用到的指令（依据你提供的《串口通信协议.xlsx》）：
 *    $mtype:1#              电机型号（1=520）
 *    $deadzone:1650#        PWM 死区脉冲（0~3600，消除最小抖动）
 *    $mline:13#             减速比（文档称"相位线"，实际就是减速比）
 *    $wdiameter:60#         轮径 mm
 *    $MPID:1.5,0.03,0.1#    速度环 PID ★改这个板子会重启并把电机停掉★
 *    $spd:m1,m2,m3,m4#      闭环速度 -1000~1000（超出范围无效）
 *    $pwm:m1,m2,m3,m4#      开环 PWM  -3600~3600（超出范围无效）
 *    $upload:a,b,c#         编码器上传开关：a=累计计数 b=10ms增量 c=速度
 *    $read_vol#             查询电池电压
 *    $read_flash#           查询 flash 中的配置
 *    $flash_reset#          恢复出厂
 * =========================================================================== */

#define MOTOR_SPEED_CMD_MIN     (-1000)
#define MOTOR_SPEED_CMD_MAX     (+1000)
#define MOTOR_PWM_CMD_MIN       (-3600)
#define MOTOR_PWM_CMD_MAX       (+3600)

#define MOTOR_DEADZONE          1650    /* 需实测：从小到大加，直到电机刚能稳定起转 */

/* 是否在开机时把配置写进驱动板 flash。
 * =1：方便，插上就能用（但每次上电都写一次 flash，长期有磨损）
 * =0：只在需要时手动调用 MotorProtocol::configureBoard()
 * 【建议】第一次调试用 1 把参数烧进去，确认无误后改成 0。*/
#define MOTOR_WRITE_CONFIG_ON_BOOT  1

/* 是否在开机时写 PID。★驱动板文档明确说明：写 PID 会导致板子重启、电机停转★
 * 因此默认 0。需要调 PID 时改成 1，烧一次，再改回 0。*/
#define MOTOR_WRITE_PID_ON_BOOT     0
#define MOTOR_PID_P             1.50f
#define MOTOR_PID_I             0.03f
#define MOTOR_PID_D             0.10f

/* $upload 三位开关：1=累计总计数 2=10ms增量 3=速度。
 * 默认只开「累计总计数」——里程计用它做累加最准（不会丢帧累积误差）。
 * 若你的板子只支持速度回传，把 MOTOR_UPLOAD_TOTAL 改成 0、SPEED 改成 1。*/
#define MOTOR_UPLOAD_TOTAL      1
#define MOTOR_UPLOAD_DELTA      0
#define MOTOR_UPLOAD_SPEED      0

/* 配置写入后等待板子处理/重启的时间（写 flash 需要时间，太快会丢）*/
#define MOTOR_CONFIG_GAP_MS     120

/* --- 5.1 接收帧解析 --- */
#define MOTOR_RX_FRAME_MAX      96      /* 单帧最大长度（'$'到'#'之间，含）*/
#ifndef MOTOR_AUTO_DETECT_ENCODER
#define MOTOR_AUTO_DETECT_ENCODER   1   /* 未知指令名但恰好 4 个整数 → 当成编码器数据。
                                         * 因为驱动板上传格式未在文档中给出，打开
                                         * 这个开关能让它「开箱即用」；若出现误判，
                                         * 看串口打印的「未知帧」日志再关掉。*/
#endif
#ifndef MOTOR_PROTOCOL_SNIFF
#define MOTOR_PROTOCOL_SNIFF    1       /* 打印未识别的帧原文，用于发现真实上传格式 */
#endif
#ifndef MOTOR_PARSE_BARE_CSV
#define MOTOR_PARSE_BARE_CSV    1       /* 允许解析不带 $# 包裹的裸 CSV 行（有些板子
                                         * 直接打印 "1234,5678,9012,3456\n"）*/
#endif
#ifndef MOTOR_VOLT_MV_HEURISTIC
#define MOTOR_VOLT_MV_HEURISTIC 1       /* 电压值 >60 时按 mV 处理（12000 → 12.0V）*/
#endif
#define MOTOR_KEEPALIVE_MS      200     /* 指令无变化时的心跳重发周期（防板子超时停车）*/

/* ===========================================================================
 * §6  安全限制与看门狗  ★安全第一，别跳过一个字★
 * =========================================================================== */

/* 速度限幅：ROS 层不管发多大，都会被限制在这里。第一次跑建议先设 0.3 / 1.0 */
#define MAX_LINEAR_SPEED_MPS    0.80f
#define MAX_ANGULAR_SPEED_RPS   2.00f
#define MAX_LATERAL_SPEED_MPS   0.60f   /* 麦克纳姆横移限速（横移效率低于纵向）*/

/* 加速度限制：把阶跃指令变成斜坡，保护减速箱齿轮，也让里程计不打滑 */
#define ACCEL_LIMIT_MPS2        2.00f
#define ANG_ACCEL_LIMIT_RPS2    6.00f
#define ACCEL_ENABLE            1

/* 指令看门狗：超过这么久没收到新 cmd_vel 就停车。
 * 【为什么必须有】WiFi 一断，ROS 就再也发不出「停止」指令了，
 * 如果没有这个超时，机器人会带着最后一次的速度一直冲出去。*/
#define CMD_TIMEOUT_MS          500

/* 遥测看门狗：这么久没收到编码器数据 → 告警；再久 → 判故障停车 */
#define MOTOR_TELEMETRY_WARN_MS     1500
#define MOTOR_TELEMETRY_FAULT_MS    4000
#define MOTOR_FAULT_STOP_MOTORS     1   /* 判故障时是否强制停车 */

/* 雷达数据超时（超过则判雷达离线，但不停车）*/
#define LIDAR_STREAM_TIMEOUT_MS     2000

/* ===========================================================================
 * §7  YDLIDAR X2 雷达参数
 *
 *  【X2 协议要点（来自 YDLidar-SDK / kaiaai-LDS 的 X2/X4 实现）】
 *    波特率 115200，8N1，上电即自动连续扫描（X2 不需要发启动命令！）
 *    数据包结构（注意帧头字节序陷阱，见 LIDAR_HEADER_ORDER）：
 *      [0]=0xAA [1]=0x55 [2]=CT [3]=LEN [4..5]=起始角 [6..7]=结束角
 *      [8..9]=校验和 [10..]=LEN 个采样点，每点 2 字节（小端）
 *    · CT  : bit0=1 表示这是新一圈的第一个包；bit[7:1] = 扫描频率×10
 *    · 角度: 16bit，bit0 是固定的 1(校验位)，实际角度 = (值>>1)/64 度
 *            → 角度分辨率 1/64° = 0.015625°
 *    · 距离: 16bit 小端，单位 1/4 mm → 米 = raw/4000
 *    · 校验: XOR，参与运算的有 帧头0x55AA、CT|(LEN<<8)、起始角raw、结束角raw、每个距离字
 * =========================================================================== */

#define LIDAR_SCAN_BINS         720     /* LaserScan 的角度分箱数：720 → 0.5°/格。
                                         * X2 实测约 3000 点/秒、8Hz → 375 点/圈，
                                         * 即约 0.96°/点；用 720 格不会丢有效角度信息，
                                         * 同时给 Nav2 一个规整的栅格。 */
#define LIDAR_MAX_SAMPLES_PER_PACKET 64 /* 单包最大采样点数（SDK 中 X4 为 40，留余量）*/
#define LIDAR_HEADER_ORDER      0       /* 帧头字节序：
                                         *   0 = 自动（推荐）：0xAA/0x55 与 0x55/0xAA
                                         *       两种顺序都接受。因为后续还有 LEN 范围、
                                         *       角度校验位、XOR 校验和三重把关，误同步
                                         *       概率极低，所以「都接受」反而最省心。
                                         *   1 = 只接受 0xAA 0x55（YDLidar-SDK 的
                                         *       0x55AA 小端落地顺序，X2/X4 实测如此）
                                         *   2 = 只接受 0x55 0xAA（部分资料的写法）
                                         * 【为什么会纠结这个】文档写「帧头 0x55AA」，
                                         * 而 0x55AA 作为 16bit 小端写串口时先发 0xAA。
                                         * 万一你的模块真是另一种，改成 1 或 2 即可。*/
#define LIDAR_HEADER_SWAP_BYTES 4096    /* 连续收到这么多字节仍未同步上任何包时，
                                         * 打印一次排查提示（接线/波特率/帧头顺序）*/
#define LIDAR_DEFAULT_SCAN_FREQ_HZ  8.0f /* 扫描频率兜底值：某些包的 CT 字节里没有
                                         * 编码频率信息时用它算 scan_time */

#define LIDAR_RANGE_MIN_M       0.10f   /* X2 盲区，官方标称 0.1m 起 */
#define LIDAR_RANGE_MAX_M       8.00f   /* 官方标称量程上限（按你模块实测调整）*/
#ifndef LIDAR_ANGLE_OFFSET_DEG
#define LIDAR_ANGLE_OFFSET_DEG  0.0f    /* 雷达零度与车头方向的机械偏角补偿。
                                         * 一般填 0，把安装偏角交给 TF(laser_frame)。*/
#endif
#ifndef LIDAR_REVERSE_DIRECTION
#define LIDAR_REVERSE_DIRECTION 0       /* 角度方向翻转（左右镜像修正）：
                                         *   0 = 协议解出的递增角度视为逆时针（ROS 约定，
                                         *       与标准 YDLIDAR 驱动行为一致）
                                         *   1 = 翻转（等价于顺时针）
                                         * 【什么时候需要改成 1】装车后把车放在房间里，
                                         * 在 RViz 里看 /scan：如果机器人左手边的墙出现在
                                         * 右手边（整体左右镜像），就把它改成 1。
                                         * 注意这个开关同时作用于 /scan 和 /lidar_points，
                                         * 保证两者永远一致。*/
#endif
#define LIDAR_SCAN_BIN_KEEP_NEAREST 1   /* 1=同一角度格内保留「最近」的点(避障更保守)
                                         * 0=保留「最新」的点 */
#define LIDAR_MIN_VALID_POINTS  40      /* 一圈有效点少于此值 → 视为无效圈，不发布 */
#ifndef LIDAR_DIST_CORRECTION
#define LIDAR_DIST_CORRECTION   1       /* 1=启用 X2 的距离相关角度校正（三角测距几何
                                         * 误差，基线 21.8mm / 焦距 155.3mm）。
                                         * 关掉会让近距离点角度偏移，建议保持 1。*/
#endif
#define LIDAR_QUALITY_DEFAULT   10      /* X2 数据包不含质量字段，SDK 统一给常数 10。
                                         * LaserScan.intensities 用它填充。*/

/* 点云发布（可选）：把最近一圈的原始点按 x/y/z 发成 PointCloud2 */
#define ENABLE_POINTCLOUD_PUBLISH   1
#define LIDAR_CLOUD_MAX_POINTS      512  /* 一圈最多缓存的原始点数（×8B=4KB 内存）*/

/* ===========================================================================
 * §8  ROS2 接口定义
 *
 *  【话题总览】
 *    订阅（PC → ESP32）
 *      /cmd_vel         geometry_msgs/Twist           速度指令（走运动学分解）
 *      /motor_speeds    std_msgs/Int32MultiArray      4 个轮子原始速度 ±1000
 *      /motor_pwm       std_msgs/Int32MultiArray      4 个轮子开环 PWM ±3600
 *      /motor_config    std_msgs/Float32MultiArray     运行期改参数（见 §9）
 *    发布（ESP32 → PC）
 *      /encoder_data    std_msgs/Int32MultiArray      4 个轮子累计编码器计数
 *      /battery_voltage std_msgs/Float32              电池电压 V
 *      /odom            nav_msgs/Odometry             里程计（可选）
 *      /scan            sensor_msgs/LaserScan         雷达扫描
 *      /lidar_points    sensor_msgs/PointCloud2       雷达点云（可选）
 *
 *  【为什么只用标准消息类型】micro-ROS 的预编译库(libmicroros.a)里
 *  只包含 built_packages 列出的消息。自定义 .msg 需要重新编译整个
 *  micro-ROS 静态库，非常麻烦。上面这些类型已确认存在于本机安装的
 *  micro_ros_arduino 2.0.8-humble 预编译库中。
 * =========================================================================== */
#define ROS_NODE_NAME           "esp32s3_robot"
#define ROS_NAMESPACE           ""      /* 非空则话题变成 /ns/cmd_vel 等 */

#define TOPIC_CMD_VEL           "cmd_vel"
#define TOPIC_MOTOR_SPEEDS      "motor_speeds"
#define TOPIC_MOTOR_PWM         "motor_pwm"
#define TOPIC_MOTOR_CONFIG      "motor_config"
#define TOPIC_ENCODER           "encoder_data"
#define TOPIC_BATTERY           "battery_voltage"
#define TOPIC_ODOM              "odom"
#define TOPIC_SCAN              "scan"
#define TOPIC_LIDAR_POINTS      "lidar_points"

/* TF 坐标系名。ESP32 只发布 scan/odom 的数据，TF 树建议由 PC 端的
 * robot_state_publisher + URDF 或 static_transform_publisher 提供：
 *   ros2 run tf2_ros static_transform_publisher 0 0 0.1 0 0 0 base_footprint laser_frame
 * 注意 laser_frame 的高度要填雷达实际离地高度，Nav2 才能正确避障。*/
#define FRAME_ID_ODOM           "odom"
#define FRAME_ID_BASE           "base_footprint"
#define FRAME_ID_LASER          "laser_frame"

/* 发布频率（Hz）。WiFi UDP + 微控制器的带宽有限，别设太高：
 * LaserScan 720 点 ≈ 3KB/帧，10Hz 就是 30KB/s，已经接近 ESP32 WiFi 的舒适区。*/
#define ENCODER_PUB_FREQ        20
#define BATTERY_PUB_FREQ        1
#define ODOM_PUB_FREQ           20
#define LIDAR_PUB_FREQ          10
#define ENABLE_ODOM_PUBLISH     1
/* 发布调度的基准节拍。所有发布频率都是它的整数分频：
 * 50ms(20Hz) 是 ENCODER_PUB_FREQ / ODOM_PUB_FREQ 的公约数，正好整除。
 * 这样只需要一个 rclc timer，省内存也省 executor 的处理槽。*/
#define ROS_PUB_TICK_MS         50

/* ===========================================================================
 * §9  /motor_config 话题的数组下标约定
 *
 *  发 Float32MultiArray 时按下面下标填，长度不足的部分保持不变。
 *  约定：值为 0 表示「本次不修改」（PID 除外，PID 用 -1 表示不改）。
 *  例：只改限速为 0.3m/s、并把最大角速度设为 1.0 → data: [0.3, 1.0]
 *  例：什么都不改 → data: []
 * =========================================================================== */
#define MOTOR_CONFIG_MAX_ITEMS  12
enum MotorConfigIndex {
    CFG_IDX_MAX_LINEAR = 0,     /* m/s  最大线速度 */
    CFG_IDX_MAX_ANGULAR,        /* rad/s 最大角速度 */
    CFG_IDX_MAX_LATERAL,        /* m/s  最大横移速度 */
    CFG_IDX_ACCEL,              /* m/s² 线加速度限幅 */
    CFG_IDX_ANG_ACCEL,          /* rad/s² 角加速度限幅 */
    CFG_IDX_CMD_TIMEOUT_MS,     /* ms   指令超时 */
    CFG_IDX_WHEEL_DIAMETER,     /* mm   轮径（写驱动板 $wdiameter）*/
    CFG_IDX_GEAR_RATIO,         /* -    减速比（写驱动板 $mline）*/
    CFG_IDX_DEADZONE,           /* -    PWM 死区（写驱动板 $deadzone）*/
    CFG_IDX_PID_P,              /* -    PID-P ★写 $MPID 会让驱动板重启★ */
    CFG_IDX_PID_I,              /* -    PID-I */
    CFG_IDX_PID_D               /* -    PID-D */
};

/* ===========================================================================
 * §10  实时任务与周期
 *
 *  ESP32-S3 是双核（Core0 / Core1）。分工：
 *    Core1: motorTask  20ms 周期 —— 实时性最关键（串口协议 + 里程计积分）
 *    Core0: lidarTask  连续读 —— 只要 UART 有数据就解析（X2 3000点/秒≈6KB/s）
 *    Core0: rosTask    2ms 自旋 —— micro-ROS executor 必须在固定上下文里跑
 *    loop(): 状态机 + 状态打印 + 喂看门狗（优先级最低，做慢活）
 *
 *  【为什么 micro-ROS 只能在一个任务里调用】
 *    rcl/rclc 不是线程安全的。所有 rcl_publish / executor spin 都集中在
 *    rosTask 里执行；motorTask 和 lidarTask 只往共享结构体里写数据（加锁）。
 * =========================================================================== */
#define TASK_MOTOR_CORE         1
#define TASK_LIDAR_CORE         0
#define TASK_ROS_CORE           0
#define MOTOR_TASK_PERIOD_MS    20      /* 50Hz，与驱动板上传节奏匹配 */
#define MOTOR_TASK_PRIO         5
#define LIDAR_TASK_PRIO         4
#define ROS_TASK_PRIO           3
#define LIDAR_TASK_YIELD_MS     1
#define ROS_SPIN_TIMEOUT_MS     2
#define STATUS_PRINT_PERIOD_MS  5000    /* 串口状态摘要打印周期 */

/* 卡死自恢复：电机任务每周期喂一个心跳，主循环检测心跳。
 * 若电机任务超过 SYS_STALL_TIMEOUT_MS 没有执行（被死锁/异常阻塞），
 * 说明实时控制已经失效 —— 对于一台会动的机器，重启比继续跑安全。
 * =1 开启（推荐）；调不出问题时可以临时设 0，避免重启掩盖问题。*/
#define SYS_ENABLE_STALL_REBOOT 1
#define SYS_STALL_TIMEOUT_MS    3000

/* ===========================================================================
 * §11  日志宏
 *  用法：LOG_I("速度 %.2f m/s", v);    自动带换行与等级前缀
 *  DEBUG_LEVEL: 0 静默 / 1 只错误 / 2 +常规 / 3 +详细
 * =========================================================================== */
#if LOG_ENABLE
  #define LOG_E(fmt, ...)  do { if (DEBUG_LEVEL >= 1) Serial.printf("[E] " fmt "\n", ##__VA_ARGS__); } while (0)
  #define LOG_W(fmt, ...)  do { if (DEBUG_LEVEL >= 1) Serial.printf("[W] " fmt "\n", ##__VA_ARGS__); } while (0)
  #define LOG_I(fmt, ...)  do { if (DEBUG_LEVEL >= 2) Serial.printf("[I] " fmt "\n", ##__VA_ARGS__); } while (0)
  #define LOG_D(fmt, ...)  do { if (DEBUG_LEVEL >= 3) Serial.printf("[D] " fmt "\n", ##__VA_ARGS__); } while (0)
#else
  #define LOG_E(fmt, ...)  do {} while (0)
  #define LOG_W(fmt, ...)  do {} while (0)
  #define LOG_I(fmt, ...)  do {} while (0)
  #define LOG_D(fmt, ...)  do {} while (0)
#endif

/* ===========================================================================
 * §12  标定流程（照着做，20 分钟搞定）
 *
 *  ① 编码器倍频确认
 *     架空车轮 → 在轮子上贴个标记 → 手动缓慢转 10 圈 →
 *     看串口打印的「累计计数」增量 Δ。ENCODER_EDGES_PER_PPR = Δ / (11×10)。
 *     若 Δ=5720 → 4 倍频 (572/圈) ✓；Δ=1430 → 1 倍频，改成 1.0f。
 *
 *  ② 轮径实测
 *     让车直线走 2m（地上画线），记录 /encoder_data 总计数 Δc。
 *     实际轮周长 = 2000mm / (Δc / COUNTS_PER_REV) → 反算轮径。
 *     把反算值填回 WHEEL_DIAMETER_MM。
 *
 *  ③ 速度满量程标定
 *     发 /motor_speeds = [500,500,500,500]，实测车速 v。
 *     理论值 = 0.5 × WHEEL_MAX_LINEAR_MPS。若实测偏小，按比例
 *     调小 MOTOR_RATED_RPM（等效于放大每单位指令对应的速度）。
 *
 *  ④ 轮序与方向
 *     见 §3.5 / §3.6 的四步测试法，填 MOTOR_WIRE_* 与 MOTOR_DIR_SIGN_*。
 *
 *  ⑤ 运动学矩阵校验
 *     只发 vx → 必须直行；只发 vy → 必须纯横移；只发 wz → 必须原地转。
 *     哪个不对就改 §4 的 KINEMATICS_MATRIX 对应行。
 * =========================================================================== */

#endif /* CONFIG_H */

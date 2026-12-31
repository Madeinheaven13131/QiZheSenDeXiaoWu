#ifndef OMNI_CONFIG_H
#define OMNI_CONFIG_H

/*
 * GimbalV2 使用菜单与集中参数表
 *
 * 修改流程：找到带有[常用]、[标定]或[调参]标签的参数，修改后重新编译下载。
 * [高级]参数通常保持默认值；[派生]参数由其他配置计算得到，不直接修改。
 * [双板同步]参数需要与ChassisV2的config.h保持一致。
 *
 * 快速索引：
 * [10] 常用设置       比赛/测试模式、整车速度、云台手感和发射速度
 * [20] 硬件标定       电机ID、中心、方向、Pitch端点和遥控器
 * [30] 云台控制整定   Yaw/Pitch串级PID、输出限制和重力补偿
 * [40] 通信与视觉     板间通信、视觉协议和默认机器人状态
 * [50] 发射机构整定   摩擦轮、分度供弹、电流堵转和反拨
 * [60] 裁判发射保护   热量、弹量和发射许可
 * [80] BMI088高级设置 温控、零偏、坐标映射和姿态修正
 * [90] 内部派生量     控制周期、编码器换算和兼容名称
 */

/* 通用开关选项。所有ENABLE参数均使用这两个值。 */
#define CONFIG_DISABLED  (0U)
#define CONFIG_ENABLED   (1U)

/* 整车操作输入来源；比赛图传接入后只需修改GIMBAL_INPUT_SOURCE。 */
#define GIMBAL_INPUT_SOURCE_ET07   (0U)
#define GIMBAL_INPUT_SOURCE_VIDEO  (1U)

/*
 * [常用/调试] USART1 PA9通过DMA向VOFA+发送JustFloat波形。
 * TEST_MODE启用时发送正弦/余弦测试波；关闭后发送发射机构实际数据。
 * RATE_HZ决定发送频率；CHANNEL_COUNT决定实际模式发送的通道数量。
 */
#define VOFA_ENABLE                         CONFIG_ENABLED
#define VOFA_TEST_MODE                      CONFIG_ENABLED
#define VOFA_TX_RATE_HZ                     (100U)
#define VOFA_CHANNEL_COUNT                  (8U)
#define VOFA_TX_PERIOD_MS                   (1000U / VOFA_TX_RATE_HZ)

/* 裁判规则模式选项。 */
#define REFEREE_MODE_TEST   (0U) /* 台架：接收数据，不执行裁判控制约束 */
#define REFEREE_MODE_MATCH  (1U) /* 比赛：执行发射热量、弹量和许可约束 */

/* ==================== [10] 常用设置 ==================== */

/*
 * [常用][双板同步]
 * TEST：板间裁判数据和Debug保持工作，发射机构采用测试规则。
 * MATCH：启用热量、弹量和Ammo-Booster输出许可门控。
 */
#define REFEREE_MODE                       REFEREE_MODE_TEST

/*
 * [常用] 当前操作入口。默认保留ET07，比赛图传测试通过后改为VIDEO。
 * 图传键位：C使能，W/S/A/D移动，Z/X切换小陀螺/跟随，F切换摩擦轮，
 * R切换单发/连发，鼠标左键执行发射或反拨，右键按住进入视觉，Shift请求超电。
 */
#define GIMBAL_INPUT_SOURCE                GIMBAL_INPUT_SOURCE_ET07

/* [常用] CH1/CH2满行程对应的Yaw和Pitch目标变化速度，单位rad/s。 */
#define GIMBAL_REMOTE_YAW_RATE_RAD_S       (6.0f)
#define GIMBAL_REMOTE_PITCH_RATE_RAD_S     (8.0f)

/* [常用] 图传鼠标每个原始计数对应的云台目标角速度，单位rad/s。 */
#define GIMBAL_VIDEO_MOUSE_YAW_SCALE        (0.005236f)
#define GIMBAL_VIDEO_MOUSE_PITCH_SCALE      (0.005236f)

/*
 * [常用][双板同步] 云台发送给底盘的满杆平移速度与小陀螺角速度。
 */
#define VEHICLE_MAX_VX_MPS                 (5.430f)
#define VEHICLE_MAX_VY_MPS                 (5.430f)
#define VEHICLE_SPIN_WZ_RAD_S               (6.28f)
#define VEHICLE_STICK_EXPO                  (0.30f)
#define VEHICLE_ARM_NEUTRAL_RATIO           (0.05f)

/* [常用] 串级控制允许的最大目标角速度和单轴命令电流。 */
#define GIMBAL_YAW_RATE_MAX_RAD_S           (12.0f)
#define GIMBAL_PITCH_RATE_MAX_RAD_S         (12.0f)
#define GIMBAL_CURRENT_MAX_A                (2.75f)

/*
 * [常用] 摩擦轮比赛目标转速、正向连发频率和连续退弹频率。
 * 两个频率单位均为格/s；控制周期会使实际追加时刻产生毫秒级量化。
 */
#define SHOOTER_FRICTION_SPEED_RPM          (6200.0f)
#define SHOOTER_CONTINUOUS_RATE_HZ          (20U)
#define SHOOTER_REVERSE_RATE_HZ             (10U)

/* ==================== [20] 硬件标定 ==================== */

/* [标定] DJI拨码ID：Yaw 4=0x208，Pitch 2=0x206，二者位于CAN1。 */
#define GIMBAL_YAW_MOTOR_ID                 (4U)
#define GIMBAL_PITCH_MOTOR_ID               (2U)

/* [高级] Yaw/Pitch连续50 ms没有反馈时标记离线。 */
#define GIMBAL_MOTOR_TIMEOUT_MS             (50U)

/*
 * [标定][双板同步] Yaw中心和方向与底盘Vehicle Target保持一致。
 * [标定] Pitch中心取水平位置；正机械角定义为抬头。
 */
#define GIMBAL_YAW_CENTER_ECD               (5190U)
#define GIMBAL_YAW_ECD_DIR                  (-1.0f)
#define GIMBAL_PITCH_CENTER_ECD             (3641U)
#define GIMBAL_PITCH_ECD_DIR                (1.0f)

/*
 * [标定] Pitch机械端点直接填写实车编码器值，使用十六进制便于从Watch抄录。
 * 当前中心0x0E39，最大抬头0x0FAC，最大低头0x0C20。
 */
#define GIMBAL_PITCH_MECH_MAX_ECD           (0x10A7U)
#define GIMBAL_PITCH_MECH_MIN_ECD           (0x0C76U)

/*
 * [常用][rad] 三个参数直接填写弧度。
 * LIMIT_MARGIN：目标软限位距离机械端点的余量，当前约2 deg。
 * PROTECT_MARGIN：输出保护距离机械端点的余量，当前约0.5 deg。
 * PROTECT_HYST：退出输出保护所需回差，增大可减少端点反复通断，当前约0.5 deg。
 */
#define GIMBAL_PITCH_LIMIT_MARGIN_RAD       (0.03490658504f)
#define GIMBAL_PITCH_PROTECT_MARGIN_RAD     (0.00872664626f)
#define GIMBAL_PITCH_PROTECT_HYST_RAD       (0.00872664626f)

/* [标定] 中心、方向和机械端点完成实车确认后启用。 */
#define GIMBAL_MECHANICAL_CALIBRATED        CONFIG_ENABLED

/* [标定] 电流正方向定义为使对应姿态角增大。 */
#define GIMBAL_YAW_CURRENT_DIR              (-1.0f)
#define GIMBAL_PITCH_CURRENT_DIR            (1.0f)

/* [标定] ET07原始11位通道端点、中位、死区和失联超时。 */
#define RC_MIN                              (240U)
#define RC_CENTER                           (1024U)
#define RC_MAX                              (1807U)
#define RC_DEADBAND                         (15U)
#define RC_TIMEOUT_MS                       (100U)

/*
 * [安全] ET07连续多少个有效格式帧报告frame_lost后才要求重新上档。
 * 单个丢帧帧只临时清零输出；当前3帧通常对应约20～30 ms。
 * failsafe和RC_TIMEOUT_MS超时不经过该确认，仍立即锁存失能。
 */
#define GIMBAL_REMOTE_FRAME_LOST_CONFIRM_FRAMES (3U)

/* [高级/恢复] ET07失联或UART错误后的DMA重启间隔，避免故障期间高频重启。 */
#define ET07_RX_RESTART_PERIOD_MS            (200U)

/*
 * [高级/恢复] VT03每14 ms输出一帧。连续100 ms没有通过CRC的完整帧时标记离线，
 * USART6接收错误或超时后每200 ms尝试一次DMA恢复。
 */
#define VT03_TIMEOUT_MS                      (100U)
#define VT03_RX_RESTART_PERIOD_MS            (200U)

/* [标定] 左右摩擦轮位于CAN2，拨弹M2006位于CAN1；数值为拨码ID。 */
#define SHOOTER_FRICTION_LEFT_ID            (1U)
#define SHOOTER_FRICTION_RIGHT_ID           (2U)
#define SHOOTER_FEEDER_ID                   (3U)
#define SHOOTER_MOTOR_TIMEOUT_MS            (50U)

/* [标定] 左右轮向内夹持时方向相反；拨弹正方向沿用实车正计数方向。 */
#define SHOOTER_FRICTION_LEFT_DIR            (-1.0f)
#define SHOOTER_FRICTION_RIGHT_DIR           (1.0f)
#define SHOOTER_FEEDER_DIRECTION             (1.0f)

/* [标定] 一发对应73728个转子侧编码器计数，即9个转子圈。 */
#define SHOOTER_FEEDER_ECD_PER_SHOT          (73728.0f)

/* ==================== [30] 云台控制整定 ==================== */

/*
 * [调参] 角速度内环临时调参模式。启用后对应遥控通道直接给目标角速度，
 * 暂停该轴角度外环；反馈故障、CAN清零和Pitch限位仍然有效。
 */
#define GIMBAL_YAW_RATE_TUNE_ENABLE          CONFIG_DISABLED
#define GIMBAL_YAW_RATE_TUNE_MAX_RAD_S       (6.0f)
#define GIMBAL_PITCH_RATE_TUNE_ENABLE        CONFIG_DISABLED
#define GIMBAL_PITCH_RATE_TUNE_MAX_RAD_S     (2.0f)

/* Yaw角度外环：输入rad，输出目标角速度rad/s。 */
#define GIMBAL_YAW_ANGLE_KP                  (20.1887f)
#define GIMBAL_YAW_ANGLE_KI                  (0.0f)
#define GIMBAL_YAW_ANGLE_KD                  (0.0f)
#define GIMBAL_YAW_ANGLE_I_MAX_RAD_S         (0.50f)

/* Yaw角速度内环：输入rad/s，输出电流A。 */
#define GIMBAL_YAW_RATE_KP                   (1.2817f)
#define GIMBAL_YAW_RATE_KI                   (0.0f)
#define GIMBAL_YAW_RATE_KD                   (0.0f)
#define GIMBAL_YAW_RATE_I_MAX_A              (0.30f)

/* Pitch角度外环：输入rad，输出目标角速度rad/s。 */
#define GIMBAL_PITCH_ANGLE_KP                (30.0f)
#define GIMBAL_PITCH_ANGLE_KI                (4.0f)
#define GIMBAL_PITCH_ANGLE_KD                (0.0f)
#define GIMBAL_PITCH_ANGLE_I_MAX_RAD_S       (0.50f)

/* Pitch角速度内环：输入rad/s，输出电流A。 */
#define GIMBAL_PITCH_RATE_KP                 1.4//(2.2f)
#define GIMBAL_PITCH_RATE_KI                 0.4//(0.4f)
#define GIMBAL_PITCH_RATE_KD                 (0.0f)
#define GIMBAL_PITCH_RATE_I_MAX_A            (0.60f)

/* [高级] 微分低通权重；当前各环Kd为0。 */
#define GIMBAL_PID_D_ALPHA                   (0.20f)

/*
 * [调参] Pitch余弦重力补偿幅值，单位A。正值在水平位置提供抬头电流。
 */
#define GIMBAL_PITCH_GRAVITY_A               (0.40f)

/* ==================== [40] 通信与视觉 ==================== */

/*
 * 遥控映射：CH5开启时进入正常发射，关闭时进入反拨退弹；CH6执行动作；
 * CH8上档连续动作、其余档单次动作。CH7控制整车使能与底盘模式，CH9
 * 控制视觉瞄准，CH10控制超电请求。改变CH5或CH8后需先松开CH6再执行。
 */

/* [高级][双板同步] 0x420超过该时间未更新时，底盘状态标记离线。 */
#define MCU_CONNECT_TIMEOUT_MS               (50U)

/*
 * [高级] 视觉协议通过USB CDC收发。下行超时单位ms，MCU上行周期10 ms=100 Hz。
 * USART6专用于2026 VT03遥控协议：921600、8N1、21字节定长帧。
 */
#define VISION_TIMEOUT_MS                    (100U)
#define VISION_TX_PERIOD_MS                  (10U)

/* [常用] 裁判数据不可用时发送给视觉端的默认我方颜色和弹速。 */
#define VISION_DEFAULT_COLOR                 ('B')
#define VISION_DEFAULT_SHOOT_SPEED_MPS       (0.0f)

/* ==================== [50] 旧版分度发射控制移植 ==================== */

/*
 * [调参] 摩擦轮目标转速变化斜率，单位rpm/s。数值越大，启动和停机越快；
 * 数值越小，电源冲击和机构冲击越小。
 */
#define SHOOTER_FRICTION_RAMP_RPM_S          (20000.0f)

/*
 * [调参] 摩擦轮速度环：输入rpm，输出电流A。
 * KP决定主要跟随力度，KI消除稳态转速误差，KD用于抑制快速变化。
 * CURRENT_MAX_A是单个摩擦轮的命令电流上限；READY_ERROR_RPM只用于Debug，
 * 当前旧版发射逻辑不会等待ready后才拨弹。
 */
#define SHOOTER_FRICTION_SPEED_KP            (0.0244140625f)
#define SHOOTER_FRICTION_SPEED_KI            (0.0f)
#define SHOOTER_FRICTION_SPEED_KD            (0.00009765625f)
#define SHOOTER_FRICTION_SPEED_I_MAX_A       (0.0f)
#define SHOOTER_FRICTION_CURRENT_MAX_A       (16.0f)
#define SHOOTER_FRICTION_PID_D_ALPHA         (1.0f)
#define SHOOTER_FRICTION_READY_ERROR_RPM     (250.0f)

/*
 * [调参] 拨弹M2006串级PID。位置环输入转子连续角度rad，输出目标转速rpm；
 * 速度环输入rpm，输出C610命令电流A。POSITION_KP决定追位置的积极程度，
 * SPEED_KP决定带载力度。SPEED_MAX_RPM限制位置环输出，CURRENT_MAX_A限制
 * 最终电流；C610的物理命令范围对应最大10 A。
 */
#define SHOOTER_FEEDER_POSITION_KP           (400.1392f)
#define SHOOTER_FEEDER_POSITION_KI           (0.0f)
#define SHOOTER_FEEDER_POSITION_KD           (0.0f)
#define SHOOTER_FEEDER_SPEED_MAX_RPM         (20000.0f)
#define SHOOTER_FEEDER_SPEED_KP              (0.0100f)
#define SHOOTER_FEEDER_SPEED_KI              (0.0f)
#define SHOOTER_FEEDER_SPEED_KD              (0.0f)
#define SHOOTER_FEEDER_SPEED_I_MAX_A         (0.0f)
#define SHOOTER_FEEDER_CURRENT_MAX_A         (10.0f)
#define SHOOTER_FEEDER_PID_D_ALPHA           (1.0f)

/* [派生] 反拨沿用拨弹串级PID的速度与电流上限，无需单独调整。 */
#define SHOOTER_REVERSE_SPEED_MAX_RPM        (SHOOTER_FEEDER_SPEED_MAX_RPM)
#define SHOOTER_REVERSE_CURRENT_MAX_A        (SHOOTER_FEEDER_CURRENT_MAX_A)

/*
 * [调参] 连发目标最多领先实际拨盘多少“发”。1.5表示目标误差最多约1.5格；
 * 达到上限后暂停追加目标，电机追近后自动继续。增大可提高短时吞吐并增加
 * 积压，减小可降低积压并使实际射频更多地受拨盘能力限制。建议1.0~1.5。
 */
#define SHOOTER_LEGACY_MAX_LEAD_SHOTS        (1.250f)

/*
 * [调参] 卡弹检测参数。拨弹开始后先等待GRACE_MS；随后电流连续高于
 * JAM_CURRENT_A达到JAM_CONFIRM_MS才进入反转解卡。UNJAM_MS是每次反转时长，
 * MAX_RETRIES是连续解卡失败后锁存故障的次数上限。CLASSIFY_SPEED_RPM只给
 * Debug归因使用：触发时顺向转速不高于它记为低速堵转，高于它记为仍在运动；
 * 该值当前不参与是否反拨的控制判断。
 */
#define SHOOTER_LEGACY_JAM_GRACE_MS          (50U)//等待时间
#define SHOOTER_LEGACY_JAM_CURRENT_A         (9.0f)
#define SHOOTER_LEGACY_JAM_CONFIRM_MS        (200U)//确认时间
#define SHOOTER_LEGACY_JAM_CLASSIFY_SPEED_RPM (1000.0f)
#define SHOOTER_LEGACY_UNJAM_MS              (100U)//反转时长
#define SHOOTER_LEGACY_JAM_MAX_RETRIES       (1000U)

/*
 * [调参] 解卡后的恢复确认。重新正向拨动至少CONFIRM_MS，并沿当前命令方向
 * 实际前进PROGRESS_SHOTS发后，retry_count清零。增大两个值会让恢复确认更
 * 严格；减小会更快恢复重试额度。默认0.5发/80 ms用于确认拨盘已持续运动。
 */
#define SHOOTER_LEGACY_RECOVERY_PROGRESS_SHOTS (0.50f)
#define SHOOTER_LEGACY_RECOVERY_CONFIRM_MS     (80U)

/* [高级] 单发位置误差小于该值时认为到位，单位为转子侧rad。 */
#define SHOOTER_LEGACY_DONE_RAD              (0.50f)

/* ==================== [60] 裁判发射保护 ==================== */

/*
 * [常用] 发射门控子开关。REFEREE_MODE为MATCH且本开关启用时，新的发射目标
 * 必须满足裁判链路、发射口供电、剩余弹量和热量余量条件。
 */
#define SHOOTER_REFEREE_GUARD_ENABLE         CONFIG_ENABLED

/* [高级] 17 mm单发热量和预留热量。 */
#define SHOOTER_REFEREE_HEAT_PER_SHOT        (10U)
#define SHOOTER_REFEREE_HEAT_RESERVE         (30U)

/* ==================== [80] BMI088高级设置 ==================== */

/* [高级] PF6/TIM10_CH1的ARR为999，温控以100 Hz更新。 */
#define IMU_TEMP_TARGET                      (40.0f)
#define IMU_TEMP_BAND                        (1.0f)
#define IMU_TEMP_STABLE_MS                   (2000U)
#define IMU_TEMP_MAX                         (55.0f)
#define IMU_TEMP_MS                          (10U)
#define IMU_HEAT_KP                          (90.0f)
#define IMU_HEAT_KI                          (200.0f)
#define IMU_HEAT_I_MAX                       (2.0f)
#define IMU_HEAT_PWM_MAX                     (999U)

/*
 * [标定] 2026-10-16在39.875℃、静止1000组条件下取得的热机零偏，单位rad/s。
 */
#define IMU_BIAS_VALID                       CONFIG_ENABLED
#define IMU_BIAS_X                           (0.000771251624f)
#define IMU_BIAS_Y                           (0.000093743336f)
#define IMU_BIAS_Z                           (0.004480494650f)
#define IMU_BIAS_TEMP                        (39.875f)

/* [高级] 零偏采样数量和静止判定阈值。 */
#define IMU_QUICK_SAMPLES                    (250U)
#define IMU_VERIFY_SAMPLES                   (1000U)
#define IMU_STILL_GYRO                       (0.05f)
#define IMU_STILL_ACC_MIN                    (8.3f)
#define IMU_STILL_ACC_MAX                    (11.3f)

/* [标定] 云台坐标为X前、Y左、Z上。AXIS取0/1/2，DIR取±1。 */
#define IMU_AXIS_X                           (0U)
#define IMU_AXIS_Y                           (1U)
#define IMU_AXIS_Z                           (2U)
#define IMU_DIR_X                            (1.0f)
#define IMU_DIR_Y                            (1.0f)
#define IMU_DIR_Z                            (1.0f)
#define IMU_WZ_ALPHA                         (0.20f)

/*
 * [高级] 加速度重力方向以CORRECTION_KP修正Roll/Pitch。高速旋转或加速度
 * 模长超出范围时暂停修正，避免向心加速度污染姿态。
 */
#define IMU_AHRS_CORRECTION_KP                0.5f//(2.5f)
#define IMU_AHRS_ACCEL_MIN                   (8.8f)
#define IMU_AHRS_ACCEL_MAX                   (10.8f)
#define IMU_AHRS_GYRO_MAX                    (1.0f)

/* ==================== [90] 内部派生量 ==================== */

/* [高级] 固定500 Hz控制周期。DT由毫秒周期换算为秒。 */
#define GIMBAL_CONTROL_MS                    (2U)
#define GIMBAL_CONTROL_DT                    \
    ((float)GIMBAL_CONTROL_MS * 0.001f)

/* [高级] GM6020单圈编码器范围与半圈跨零阈值。 */
#define GIMBAL_ECD_RANGE                     (8192)
#define GIMBAL_ECD_HALF_RANGE                (4096)

/* [派生] 裁判数据是否参与实际控制。用户只修改REFEREE_MODE。 */
#define REFEREE_ENFORCEMENT_ENABLE           \
    ((REFEREE_MODE == REFEREE_MODE_MATCH) ? CONFIG_ENABLED : CONFIG_DISABLED)

/* [派生] 连发频率换算为整数毫秒间隔，四舍五入后27发/s对应37 ms。 */
#if (SHOOTER_CONTINUOUS_RATE_HZ == 0U)
#error "SHOOTER_CONTINUOUS_RATE_HZ must be greater than zero"
#endif
#define SHOOTER_CONTINUOUS_INTERVAL_MS       \
    ((1000U + (SHOOTER_CONTINUOUS_RATE_HZ / 2U)) \
     / SHOOTER_CONTINUOUS_RATE_HZ)

/* [派生] 连续反拨频率换算为整数毫秒间隔。 */
#if (SHOOTER_REVERSE_RATE_HZ == 0U)
#error "SHOOTER_REVERSE_RATE_HZ must be greater than zero"
#endif
#define SHOOTER_REVERSE_INTERVAL_MS          \
    ((1000U + (SHOOTER_REVERSE_RATE_HZ / 2U)) \
     / SHOOTER_REVERSE_RATE_HZ)

/* [派生] 旧版每发73728转子编码器计数，换算成连续转子弧度。 */
#define SHOOTER_FEEDER_ECD_TO_RAD            (6.28318530718f / 8192.0f)
#define SHOOTER_FEEDER_STEP_RAD              (SHOOTER_FEEDER_ECD_PER_SHOT * SHOOTER_FEEDER_ECD_TO_RAD)

/* [派生] 现有命令模块使用的兼容名称。用户只修改上方VEHICLE参数。 */
#define GIMBAL_VEHICLE_MAX_VX_MPS            VEHICLE_MAX_VX_MPS
#define GIMBAL_VEHICLE_MAX_VY_MPS            VEHICLE_MAX_VY_MPS
#define GIMBAL_VEHICLE_SPIN_WZ_RAD_S          VEHICLE_SPIN_WZ_RAD_S
#define GIMBAL_VEHICLE_STICK_EXPO            VEHICLE_STICK_EXPO
#define GIMBAL_VEHICLE_ARM_NEUTRAL           VEHICLE_ARM_NEUTRAL_RATIO

#endif

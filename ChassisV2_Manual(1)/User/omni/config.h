#ifndef OMNI_CONFIG_H
#define OMNI_CONFIG_H

/*
 * ChassisV2 使用菜单与集中参数表
 *
 * 修改流程：找到带有[常用]、[标定]或[调参]标签的参数，修改后重新编译下载。
 * [高级]参数通常保持默认值；[派生]参数由其他配置计算得到，不直接修改。
 * [双板同步]参数需要与GimbalV2的config.h保持一致。
 *
 * 快速索引：
 * [10] 常用设置       比赛/测试模式、车速、手感和功率开关
 * [20] 硬件标定       轮序、方向、机械尺寸、遥控器和大Yaw
 * [30] 控制整定       轮速、角速度和航向PID
 * [40] 功率分配       缓冲策略、功率模型和分配算法
 * [50] 通信与安全     裁判、板间通信、超时和解锁条件
 * [80] BMI088高级设置 温控、零偏、静止判定和坐标映射
 * [90] 内部派生量     控制周期换算及旧名称兼容层
 */

/* 通用开关选项。所有ENABLE参数均使用这两个值。 */
#define CONFIG_DISABLED  (0U)
#define CONFIG_ENABLED   (1U)

/* 裁判规则模式选项。 */
#define REFEREE_MODE_TEST   (0U) /* 台架：解析数据，控制采用测试规则 */
#define REFEREE_MODE_MATCH  (1U) /* 比赛：执行裁判功率与发射约束 */

/* ==================== [10] 常用设置 ==================== */

/*
 * [常用][双板同步]
 * TEST：裁判串口和Debug保持工作，底盘使用备用功率。
 * MATCH：0x0201有效时采用裁判功率上限，低缓冲能量会继续收紧预算。
 */
#define REFEREE_MODE                       REFEREE_MODE_TEST

/* [常用] 功率分配总开关；关闭后四轮直接采用速度PID电流。 */
#define CHASSIS_POWER_LIMIT_ENABLE         CONFIG_ENABLED

/* [常用] 超电硬件接入开关；关闭后不启动USART1，也不增加功率预算。 */
#define SUPERCAP_ENABLE                    CONFIG_ENABLED

/*
 * [常用][双板同步] 遥控满杆速度和小陀螺角速度。
 * 增大后整车响应更快，同时需要足够的轮速、电流和功率余量。
 */
#define VEHICLE_MAX_VX_MPS                 (5.430f)
#define VEHICLE_MAX_VY_MPS                 (5.430f)
#define VEHICLE_SPIN_WZ_RAD_S               (6.28f)

/* [常用] 启用后小陀螺摇杆方向固定在地面坐标；关闭后跟随车头。 */
#define VEHICLE_SPIN_FIELD_CONTROL_ENABLE   CONFIG_ENABLED

/* [常用][双板同步] 摇杆指数范围0~1。增大后中位更细腻，满行程不变。 */
#define VEHICLE_STICK_EXPO                  (0.30f)

/*
 * [常用] 底盘速度斜坡总开关。当前ET07手动控制开启斜坡；以后切换到
 * 图传键鼠控制时改为CONFIG_ENABLED并重新编译烧录。
 */
#define CHASSIS_RAMP_ENABLE                 CONFIG_ENABLED

/* [常用] 普通云台跟随时优先保留平移轮速，轮速余量不足时削减旋转。 */
#define CHASSIS_TRANSLATION_PRIORITY_ENABLE CONFIG_ENABLED

/*
 * [常用] 平移斜坡单位m/s^2，旋转斜坡单位rad/s^2。
 * ACCEL决定建立速度的快慢，DECEL决定松杆和换向回零的快慢。
 */
#define VEHICLE_XY_ACCEL_MPS2               (3.1f)
#define VEHICLE_XY_DECEL_MPS2               (20.0f)
#define VEHICLE_WZ_ACCEL_RAD_S2              (12.0f)
#define VEHICLE_WZ_DECEL_RAD_S2              (18.0f)

/* [常用] TEST模式或裁判数据不可用时采用的底盘功率预算，单位W。 */
#define CHASSIS_POWER_FALLBACK_W             (60.0f)

/* ==================== [20] 硬件标定 ==================== */

/*
 * [标定] C620拨码ID。控制器固定轮序为FL、RL、RR、FR。
 *
 *             车头
 *       FL(m1)       FR(m4)
 *          \         /
 *             底盘
 *       RL(m2)       RR(m3)
 */
#define MOTOR_ID_FL                          (1U)
#define MOTOR_ID_RL                          (2U)
#define MOTOR_ID_RR                          (3U)
#define MOTOR_ID_FR                          (4U)

/* [标定] 单轮目标方向相反时，仅将对应值改为-1.0f。 */
#define MOTOR_DIR_FL                         (1.0f)
#define MOTOR_DIR_FR                         (1.0f)
#define MOTOR_DIR_RL                         (1.0f)
#define MOTOR_DIR_RR                         (1.0f)

/* [标定] M3508减速比、电机转子转速上限和C620电流命令上限。 */
#define CHASSIS_DRIVE_GEAR_RATIO             (3591.0f / 187.0f)
#define CHASSIS_MOTOR_SPEED_MAX_RPM          (9256.0f)
#define CHASSIS_MOTOR_CURRENT_MAX_RAW        (16384)

/* [标定] 车轮有效半径和旋转等效半径，单位m。 */
#define CHASSIS_WHEEL_RADIUS_M               (0.076f)
#define CHASSIS_ROTATION_RADIUS_M            (0.180f)

/* [标定] 三个运动分量的最终方向修正。方向相反时改为-1.0f。 */
#define DRIVE_DIR_VX                         (1.0f)
#define DRIVE_DIR_VY                         (1.0f)
#define DRIVE_DIR_WZ                         (-1.0f)

/* [标定] ET07原始11位通道端点、中位和死区。 */
#define RC_MIN                               (240U)
#define RC_CENTER                            (1024U)
#define RC_MAX                               (1807U)
#define RC_DEADBAND                          (5U)

/*
 * [标定][双板同步] 大Yaw拨码ID、正中编码器和机械方向。
 * DJI拨码ID 4对应反馈0x208；方向定义与云台世界Yaw保持一致。
 */
#define GIMBAL_YAW_MOTOR_ID                  (4U)
#define GIMBAL_YAW_CENTER_ECD                (5190U)
#define GIMBAL_YAW_ECD_DIR                   (-1.0f)

/* ==================== [30] 控制整定 ==================== */

/* [调参] 四轮速度环：输入转子rpm，输出C620电流命令raw。 */
#define CHASSIS_WHEEL_SPEED_KP               (6.0f)
#define CHASSIS_WHEEL_SPEED_KI               (0.1f)
#define CHASSIS_WHEEL_SPEED_KD               (0.0f)
#define CHASSIS_WHEEL_SPEED_I_MAX            (1.0f)
#define CHASSIS_WHEEL_SPEED_D_ALPHA          (0.2f)

/* [调参] 底盘角速度环：输入和输出均采用rad/s。 */
#define CHASSIS_WZ_KP                        (0.5f)
#define CHASSIS_WZ_KI                        (0.2f)
#define CHASSIS_WZ_KD                        (0.0f)
#define CHASSIS_WZ_I_MAX                     (2.0f)
#define CHASSIS_WZ_D_ALPHA                   (0.2f)
#define CHASSIS_WZ_OUT_MAX_RAD_S             (8.0f)

/* [调参] 普通模式航向保持外环，输出目标角速度rad/s。 */
#define CHASSIS_YAW_KP                       (8.0f)
#define CHASSIS_YAW_KI                       (0.0f)
#define CHASSIS_YAW_KD                       (0.0f)
#define CHASSIS_YAW_I_MAX                    (1.0f)
#define CHASSIS_YAW_D_ALPHA                  (0.2f)
#define CHASSIS_YAW_OUT_MAX_RAD_S            (10.0f)

/* [调参] 普通云台跟随的独立旋转上限；实际值还受平移后的轮速余量限制。 */
#define CHASSIS_FOLLOW_WZ_MAX_RAD_S          (8.0f)

/* ==================== [40] 功率分配 ==================== */

/*
 * [高级] 缓冲能量低于WARN后线性收紧预算，在CRITICAL处达到MIN_SCALE。
 * 最终预算保持不低于MIN_W。这些值依据实车缓冲能量变化整定。
 */
#define CHASSIS_POWER_BUFFER_WARN_J          (50.0f)
#define CHASSIS_POWER_BUFFER_CRITICAL_J      (5.0f)
#define CHASSIS_POWER_BUFFER_MIN_SCALE       (0.25f)
#define CHASSIS_POWER_MIN_W                  (20.0f)

/*
 * [高级] M3508经验功率模型：P=A*I^2+B*I*n+C*n^2+P0。
 * I为C620电流命令raw，n为转子转速rpm，P为估算功率W。
 */
#define CHASSIS_POWER_MODEL_CURRENT_SQ       (1.23e-7f)
#define CHASSIS_POWER_MODEL_TORQUE           (1.99688994e-6f)
#define CHASSIS_POWER_MODEL_SPEED_SQ         (1.453e-7f)
#define CHASSIS_POWER_MODEL_IDLE_W           (4.081f)

/* [高级] 功率分配权重过渡阈值和二分求解次数。 */
#define CHASSIS_POWER_ERROR_PROP_RPM         (1500.0f)
#define CHASSIS_POWER_ERROR_FULL_RPM         (2000.0f)
#define CHASSIS_POWER_SOLVE_ITERATIONS       (12U)

/* [高级] 超电上报功率的可信上限，沿用旧步兵控制器的50 W限制。 */
#define SUPERCAP_MAX_EXTRA_POWER_W            (50.0f)

/* ==================== [50] 通信与安全 ==================== */

/* [高级] 四轮或大Yaw反馈离线超时，单位ms。 */
#define MOTOR_TIMEOUT_MS                     (50U)
#define GIMBAL_YAW_TIMEOUT_MS                (50U)

/* [高级] ET07有效帧超时，单位ms。 */
#define RC_TIMEOUT_MS                        (100U)

/* [常用] 解锁中位允许范围和连续保持时间。 */
#define VEHICLE_ARM_NEUTRAL_RATIO            (0.05f)
#define VEHICLE_ARM_HOLD_MS                  (200U)

/* [高级][双板同步] 板间通信超时和底盘状态回传周期，单位ms。 */
#define MCU_CONNECT_TIMEOUT_MS               (50U)
#define MCU_CONNECT_STATUS_MS                (10U)

/* [高级] 裁判系统合法完整帧超时，单位ms。 */
#define REF_TIMEOUT_MS                       (500U)

/* [高级] 图传键鼠0x0304超时，约允许连续丢失3帧，单位ms。 */
#define REF_VIDEO_TIMEOUT_MS                 (100U)

/*
 * [高级] 旧版超电串口协议调度。底盘每10 ms发送一次供电状态和功率上限，
 * 超过100 ms未收到F0 F0状态帧后停止使用超电附加功率。
 */
#define SUPERCAP_TX_PERIOD_MS                 (10U)
#define SUPERCAP_TIMEOUT_MS                   (100U)
#define SUPERCAP_FALLBACK_POWER_LIMIT_W       (50U)
#define SUPERCAP_FALLBACK_CHASSIS_OUTPUT      (1U)

/* ==================== [80] BMI088高级设置 ==================== */

/* [高级] 温度单位℃，时间单位ms；加热PWM范围为0~999。 */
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
 * [标定] 保存的陀螺仪零偏，单位rad/s，顺序为BMI088的X/Y/Z轴。
 * 将debug.imu_ctrl->gyro_bias[0..2]抄入后，再把VALID改为CONFIG_ENABLED。
 */
#define IMU_BIAS_VALID                       CONFIG_DISABLED
#define IMU_BIAS_X                           (0.0f)
#define IMU_BIAS_Y                           (0.0f)
#define IMU_BIAS_Z                           (0.0f)
#define IMU_BIAS_TEMP                        (40.0f)

/* [高级] 零偏快速采样、热机校验和静止判定阈值。 */
#define IMU_QUICK_SAMPLES                    (250U)
#define IMU_VERIFY_SAMPLES                   (1000U)
#define IMU_STILL_GYRO                       (0.05f)
#define IMU_STILL_ACC_MIN                    (8.3f)
#define IMU_STILL_ACC_MAX                    (11.3f)

/* [标定] 车体坐标为X前、Y左、Z上。AXIS取0/1/2，DIR取±1。 */
#define IMU_AXIS_X                           (0U)
#define IMU_AXIS_Y                           (1U)
#define IMU_AXIS_Z                           (2U)
#define IMU_DIR_X                            (1.0f)
#define IMU_DIR_Y                            (1.0f)
#define IMU_DIR_Z                            (1.0f)

/* [高级] Z轴角速度低通权重。增大后响应更快，1.0表示不滤波。 */
#define IMU_WZ_ALPHA                         (0.20f)

/* ==================== [90] 内部派生量 ==================== */

/* [高级] 固定500 Hz控制周期。DT由毫秒周期换算为秒。 */
#define CHASSIS_CONTROL_PERIOD_MS            (2U)
#define CHASSIS_CONTROL_DT_S                 \
    ((float)CHASSIS_CONTROL_PERIOD_MS * 0.001f)

/* [派生] 裁判数据是否参与实际控制。用户只修改REFEREE_MODE。 */
#define REFEREE_ENFORCEMENT_ENABLE           \
    ((REFEREE_MODE == REFEREE_MODE_MATCH) ? CONFIG_ENABLED : CONFIG_DISABLED)

/*
 * [派生] 现有控制源码使用的兼容名称。以下宏只映射到上方菜单参数，
 * 保持本轮整理不改变数学公式和控制行为。
 */
#define GEAR_RATIO                           CHASSIS_DRIVE_GEAR_RATIO
#define WHEEL_R                              CHASSIS_WHEEL_RADIUS_M
#define ROT_R                                CHASSIS_ROTATION_RADIUS_M
#define CTRL_MS                              CHASSIS_CONTROL_PERIOD_MS
#define CTRL_DT                              CHASSIS_CONTROL_DT_S
#define RPM_MAX                              CHASSIS_MOTOR_SPEED_MAX_RPM
#define CURRENT_MAX                          CHASSIS_MOTOR_CURRENT_MAX_RAW

#define PID_KP                               CHASSIS_WHEEL_SPEED_KP
#define PID_KI                               CHASSIS_WHEEL_SPEED_KI
#define PID_KD                               CHASSIS_WHEEL_SPEED_KD
#define PID_I_MAX                            CHASSIS_WHEEL_SPEED_I_MAX
#define PID_D_ALPHA                          CHASSIS_WHEEL_SPEED_D_ALPHA

#define WZ_KP                                CHASSIS_WZ_KP
#define WZ_KI                                CHASSIS_WZ_KI
#define WZ_KD                                CHASSIS_WZ_KD
#define WZ_I_MAX                             CHASSIS_WZ_I_MAX
#define WZ_D_ALPHA                           CHASSIS_WZ_D_ALPHA
#define WZ_OUT_MAX                           CHASSIS_WZ_OUT_MAX_RAD_S
#define TRANSLATION_PRIORITY_ENABLE          CHASSIS_TRANSLATION_PRIORITY_ENABLE
#define FOLLOW_WZ_MAX                        CHASSIS_FOLLOW_WZ_MAX_RAD_S

#define YAW_KP                               CHASSIS_YAW_KP
#define YAW_KI                               CHASSIS_YAW_KI
#define YAW_KD                               CHASSIS_YAW_KD
#define YAW_I_MAX                            CHASSIS_YAW_I_MAX
#define YAW_D_ALPHA                          CHASSIS_YAW_D_ALPHA
#define YAW_OUT_MAX                          CHASSIS_YAW_OUT_MAX_RAD_S

#define SPIN_FIELD_CTRL                      VEHICLE_SPIN_FIELD_CONTROL_ENABLE
#define MAX_VX                               VEHICLE_MAX_VX_MPS
#define MAX_VY                               VEHICLE_MAX_VY_MPS
#define SPIN_WZ                              VEHICLE_SPIN_WZ_RAD_S
#define STICK_EXPO                           VEHICLE_STICK_EXPO
#define XY_ACCEL                             VEHICLE_XY_ACCEL_MPS2
#define XY_DECEL                             VEHICLE_XY_DECEL_MPS2
#define WZ_ACCEL                             VEHICLE_WZ_ACCEL_RAD_S2
#define WZ_DECEL                             VEHICLE_WZ_DECEL_RAD_S2
#define ARM_NEUTRAL                          VEHICLE_ARM_NEUTRAL_RATIO
#define ARM_TIME_MS                          VEHICLE_ARM_HOLD_MS

#define YAW_MOTOR_ID                         GIMBAL_YAW_MOTOR_ID
#define YAW_CENTER_ECD                       GIMBAL_YAW_CENTER_ECD
#define YAW_DIR                              GIMBAL_YAW_ECD_DIR
#define YAW_TIMEOUT_MS                       GIMBAL_YAW_TIMEOUT_MS

/* ==================== [99] 底盘速度换算说明 ==================== */

/*
 * 以下推导保留轮速参数整理前的速度换算依据，便于修改轮径、减速比、
 * 电机转速上限和整车速度时直接核对。
 *
 * 1. 电机转子转速换算为车轮转速
 *
 *    n_wheel = n_motor / GEAR_RATIO
 *
 *    当前M3508空载转子上限约为9256 rpm，减速比约为19.2，因此车轮
 *    转速约为9256 / 19.2 = 482 rpm。
 *
 * 2. 车轮转速换算为轮缘线速度
 *
 *    v_wheel = n_wheel * 2*pi*WHEEL_R / 60
 *
 *    当前WHEEL_R=0.076 m时，482 rpm对应约3.83 m/s的轮缘线速度。
 *
 * 3. 底盘线速度换算为电机转子转速
 *
 *    K = 60*GEAR_RATIO / (2*pi*WHEEL_R)
 *      = 约2412.86 rpm/(m/s)
 *
 *    因此，1 m/s轮缘线速度约对应2412.86 rpm电机转子转速。经过
 *    底盘解算后的各轮目标线速度乘以K，即得到各电机目标转子转速。
 *
 * 4. 平移和旋转同时存在时的最大轮速需求
 *
 *    required_rpm >= K *
 *        ((|vx| + |vy|)/sqrt(2) + ROT_R*|wz|)
 *
 *    其中ROT_R是底盘旋转等效半径，当前为0.180 m；wz是底盘目标
 *    角速度，单位rad/s。平移与小陀螺同时工作时，两部分会在部分车轮
 *    上同向叠加。
 *
 * 5. 当前参数下的理论单项上限
 *
 *    纯前后或纯左右平移：
 *        v_max = sqrt(2)*9256/2412.86 = 约5.43 m/s
 *
 *    纯原地旋转：
 *        wz_max = 9256/(2412.86*0.180) = 约21.31 rad/s
 *               = 约1220 deg/s
 *
 *    原说明中的“前后左右合起来也是5.43 m/s”表示二维平移指令按
 *    合速度限制，vx与vy不会各取5.43 m/s后直接叠加。进入轮速解算后，
 *    四轮转速保持统一比例，电机目标方向和底盘运动方向也随之保持。
 *
 *    实际控制还会受到二维摇杆限幅、四轮统一轮速缩放、电流上限、
 *    功率预算和负载影响。斜向平移或平移与旋转叠加时，以
 *    debug.ctrl->wheel_scale和四轮target_rpm为最终判断依据。
 */

#endif

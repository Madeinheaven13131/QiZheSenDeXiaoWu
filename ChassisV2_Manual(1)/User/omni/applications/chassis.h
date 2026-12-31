#ifndef OMNI_APPLICATIONS_CHASSIS_H
#define OMNI_APPLICATIONS_CHASSIS_H

#include "omni/algorithms/pid.h"
#include "omni/drivers/motor_dji6020.h"
#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#define CHASSIS_WHEEL_NUM  (4U)

/** 底盘工作模式。所有输入源共用该定义。 */
typedef enum
{
    CHASSIS_DISABLED = 0,       /* 停止输出 */
    CHASSIS_MANUAL,             /* 平移并保持当前航向 */
    CHASSIS_SPIN,               /* 小陀螺旋转并叠加平移 */
    CHASSIS_FOLLOW_GIMBAL,      /* 底盘正方向跟随云台 */
    CHASSIS_HEADING_HOLD,       /* 保持指定航向 */
    CHASSIS_FIELD_ORIENTED      /* 地面坐标平移 */
} ChassisMode;

/** 平移命令所采用的参考坐标系。 */
typedef enum
{
    CHASSIS_FRAME_BODY = 0,     /* 车头方向 */
    CHASSIS_FRAME_GIMBAL,       /* 云台当前指向 */
    CHASSIS_FRAME_FIELD         /* 上电后建立的地面方向 */
} ChassisFrame;

/** Vehicle姿态降级原因；大Yaw和四轮失联属于安全停机，不计入降级。 */
typedef enum
{
    CHASSIS_DEGRADE_NONE = 0,
    CHASSIS_DEGRADE_POSE_TIMEOUT,    /* 50 ms内没有收到新的0x401 */
    CHASSIS_DEGRADE_IMU_INVALID      /* 0x401在线，但云台报告BMI088无效 */
} ChassisDegradeReason;

/** 安全门最近一次从READY退回LOCKED的原因。 */
typedef enum
{
    CHASSIS_TRIP_NONE = 0,
    CHASSIS_TRIP_COMMAND_TIMEOUT,       /* Vehicle版的0x400接收超时 */
    CHASSIS_TRIP_YAW_OFFLINE,           /* Vehicle版大Yaw 0x208反馈离线 */
    CHASSIS_TRIP_MOTOR_OFFLINE,         /* 一个或多个底盘M3508反馈离线 */
    CHASSIS_TRIP_POSE_TIMEOUT,          /* 需要姿态时0x401接收超时 */
    CHASSIS_TRIP_POSE_IMU_INVALID,      /* 需要姿态时云台报告IMU无效 */
    CHASSIS_TRIP_REMOTE_TIMEOUT,        /* 手动版遥控有效帧超时 */
    CHASSIS_TRIP_REMOTE_FRAME_LOST,     /* 手动版接收机报告丢帧 */
    CHASSIS_TRIP_REMOTE_FAILSAFE,       /* 手动版接收机进入失控保护 */
    CHASSIS_TRIP_SOURCE_INVALID,        /* 以上条件之外的输入源异常 */
    CHASSIS_TRIP_REASON_COUNT
} ChassisTripReason;

/**
 * 输入层、安全逻辑和底盘控制共用的运动命令。
 *
 * 坐标约定：X向前、Y向左、Z向上，绕Z轴逆时针为正。frame明确说明
 * vx和vy来自车体、云台还是地面坐标，控制器随后统一转换到车体坐标。
 */
typedef struct
{
    ChassisMode mode;
    ChassisFrame frame;
    bool enable;
    float vx_mps;               /* 前后速度，m/s */
    float vy_mps;               /* 左右速度，m/s */
    float wz_radps;             /* 旋转角速度，rad/s */
    uint32_t timestamp_ms;      /* 命令最近更新时间 */
    uint16_t sequence;          /* 命令序号，到达上限后自然回绕 */
} ChassisCommand;

/** 底盘安全门状态。 */
typedef enum
{
    CHASSIS_SAFETY_LOCKED = 0, /* 等待安全解锁条件 */
    CHASSIS_SAFETY_ARMING,     /* 安全条件正在连续确认 */
    CHASSIS_SAFETY_READY       /* 已解锁，允许健康命令进入控制器 */
} ChassisSafetyState;

/** 四轮在控制器和Debug中的统一顺序。 */
typedef enum
{
    CHASSIS_WHEEL_FL = 0,
    CHASSIS_WHEEL_FR,
    CHASSIS_WHEEL_RL,
    CHASSIS_WHEEL_RR
} ChassisWheel;

/** 四轮控制状态，可直接加入Keil Watch观察。 */
typedef struct
{
    /* 经过加减速斜坡后的命令速度，其中ramp_wz是角速度环的目标值。 */
    float ramp_vx;
    float ramp_vy;
    float ramp_wz;

    float body_vx;              /* 坐标转换后交给运动学的前后速度，m/s */
    float body_vy;              /* 坐标转换后交给运动学的左右速度，m/s */

    float target_yaw;           /* 航向保持锁定的目标Yaw，rad */
    float feedback_yaw;         /* 当前航向或跟随相对角，rad */
    float yaw_error;            /* 跨界处理后的最短Yaw误差，rad */
    float wz_limit;             /* 当前运动分配允许的旋转上限，rad/s */
    float target_wz_raw;        /* 平移优先限幅前的旋转目标，rad/s */
    float target_wz;            /* 限幅后交给角速度内环的目标，rad/s */
    float feedback_wz;          /* 当前底盘实测角速度，rad/s */
    float ctrl_wz_raw;          /* 最终运动分配前的角速度环输出，rad/s */
    float ctrl_wz;              /* 限幅后交给运动学的旋转速度，rad/s */

    /* Vehicle Target由云台BMI088与大Yaw编码器共同得到以下状态。 */
    float gimbal_yaw;
    float gimbal_wz;
    float relative_yaw;
    float relative_wz;
    float chassis_yaw;
    float chassis_wz;
    int16_t yaw_ecd_delta;

    float target_rpm[CHASSIS_WHEEL_NUM];
    float feedback_rpm[CHASSIS_WHEEL_NUM];
    int16_t current_raw[CHASSIS_WHEEL_NUM];
    uint8_t motor_online[CHASSIS_WHEEL_NUM];

    float wheel_scale;
    uint32_t update_count;
    uint32_t send_ok_count;
    uint32_t send_busy_count;
    uint32_t send_error_count;
    HAL_StatusTypeDef last_send_status;

    uint8_t enabled;
    uint8_t all_online;
    uint8_t output_active;
    uint8_t initialized;
    uint8_t ramp_enabled;       /* config.h斜坡总开关启用时为1 */
    uint8_t ramp_active;        /* 斜坡输出尚未到达命令值时为1 */
    uint8_t wz_loop_active;     /* IMU角速度闭环正在工作时为1 */
    uint8_t yaw_hold_active;    /* 航向保持正在工作时为1 */
    uint8_t field_active;       /* 地面坐标转换正在工作时为1 */
    uint8_t gimbal_active;      /* 云台坐标转换正在工作时为1 */
    uint8_t pose_ready;         /* 云台BMI088姿态在线且有效 */
    uint8_t yaw_online;         /* 大Yaw 0x208反馈在线 */
    uint8_t degraded;           /* 姿态失联后正在使用基础控制 */
    ChassisFrame command_frame;
    ChassisDegradeReason degrade_reason;

    ChassisTripReason last_trip_reason; /**< 最近一次安全锁定的原因。 */
    uint8_t last_trip_motor_mask;       /**< bit0~3依次表示FL/FR/RL/RR离线。 */
    uint32_t last_trip_ms;              /**< 最近一次安全锁定时刻，ms。 */
    uint32_t trip_count;                /**< READY到LOCKED的累计次数。 */
    uint32_t trip_reason_count[CHASSIS_TRIP_REASON_COUNT];
} ChassisCtrlState_t;

/** 初始化底盘电机以及当前Target所需的输入、姿态和安全控制链。 */
HAL_StatusTypeDef Chassis_Init(CAN_HandleTypeDef *motor_hcan,
                               CAN_HandleTypeDef *vehicle_hcan,
                               UART_HandleTypeDef *remote_huart,
                               UART_HandleTypeDef *referee_huart,
                               UART_HandleTypeDef *supercap_huart,
                               SPI_HandleTypeDef *hspi,
                               TIM_HandleTypeDef *htim,
                               uint32_t now_ms);

/** 主循环入口，内部保持原有500 Hz底盘控制调度。 */
void Chassis_RunOnce(uint32_t now_ms);

/** 根据UART句柄将空闲接收事件交给ET07、裁判系统或超电驱动。 */
void Chassis_RxEvent(UART_HandleTypeDef *huart,
                     uint16_t size);

/** 以下接口为Debug和后续应用提供只读运行状态。 */
const ChassisCommand *Chassis_GetCommand(void);
const ChassisCommand *Chassis_GetInputCommand(void);
ChassisSafetyState Chassis_GetSafetyState(void);
const ChassisCtrlState_t *Chassis_GetState(void);
const Pid_t *Chassis_GetSpeedPid(void);
const Pid_t *Chassis_GetWzPid(void);
const Pid_t *Chassis_GetYawPid(void);
const DJI6020_t *Chassis_GetYawMotor(void);
bool Chassis_SourceOk(void);
bool Chassis_SticksCentered(void);

#endif

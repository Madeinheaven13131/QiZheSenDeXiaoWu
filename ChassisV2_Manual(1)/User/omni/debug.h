#ifndef OMNI_DEBUG_H
#define OMNI_DEBUG_H

#include "omni/algorithms/pid.h"
#include "omni/applications/chassis.h"
#include "omni/applications/chassis_imu.h"
#include "omni/applications/chassis_power.h"
#include "omni/drivers/bmi088.h"
#include "omni/drivers/et07.h"
#include "omni/drivers/motor_m3508.h"
#include "omni/drivers/referee.h"
#include "omni/drivers/mcu_connect.h"
#include "omni/drivers/supercap.h"

#include <stdint.h>

/** 单个车轮的精简观察项，避免在Watch中展开完整的电机和CAN结构体。 */
typedef struct
{
    uint8_t id;             /* C620拨码ID，范围1～8 */
    uint8_t online;         /* 最近一次在线检查结果 */
    uint16_t ecd;           /* 当前编码器值，范围0～8191 */
    float speed_rpm;        /* 电机转子反馈转速，单位rpm */
    uint32_t can_id;        /* 电机反馈报文ID，例如ID1对应0x201 */
    uint32_t rx_count;      /* 该反馈报文的累计接收次数 */
} DebugMotor_t;

/** 四轮按车体位置命名，展开debug.wheel即可直接观察。 */
typedef struct
{
    DebugMotor_t fl;        /* 左前轮 */
    DebugMotor_t fr;        /* 右前轮 */
    DebugMotor_t rl;        /* 左后轮 */
    DebugMotor_t rr;        /* 右后轮 */
} DebugWheel_t;

/** 大Yaw与底盘姿态重建的常用观察项。 */
typedef struct
{
    uint8_t id;                 /* DJI拨码ID，当前为4 */
    uint8_t online;             /* 0x208反馈是否在50 ms内更新 */
    uint16_t ecd;               /* 原始编码器0～8191 */
    int16_t ecd_delta;          /* 相对YAW_CENTER_ECD的最短差值 */
    float speed_rpm;            /* 大Yaw反馈转速 */
    uint32_t can_id;            /* 当前应为0x208 */
    uint32_t rx_count;
    float relative_yaw;         /* 云台相对底盘角，rad */
    float relative_wz;          /* 云台相对底盘角速度，rad/s */
    float gimbal_yaw;           /* 云台BMI088世界Yaw，rad */
    float gimbal_wz;            /* 云台BMI088世界角速度，rad/s */
    float chassis_yaw;          /* 重建的底盘世界Yaw，rad */
    float chassis_wz;           /* 重建的底盘角速度，rad/s */
} DebugYaw_t;

/** 编译进当前底盘固件的常用配置快照，仅供Watch核对。 */
typedef struct
{
    uint8_t referee_mode;                  /* 0=TEST，1=MATCH */
    uint8_t referee_enforcement_enabled;   /* 裁判数据是否参与实际控制 */
    uint8_t power_limit_enabled;           /* 底盘功率分配总开关 */
    uint8_t supercap_enabled;              /* USART1超电模块接入开关 */
    uint8_t spin_field_control_enabled;     /* 小陀螺是否采用地面坐标摇杆 */
    uint8_t ramp_enabled;                   /* 底盘速度斜坡总开关 */
    uint8_t translation_priority_enabled;   /* 普通跟随是否采用平移优先分配 */
    float vehicle_max_vx_mps;              /* 前后满杆速度，m/s */
    float vehicle_max_vy_mps;              /* 左右满杆速度，m/s */
    float vehicle_spin_wz_rad_s;           /* 小陀螺目标角速度，rad/s */
    float vehicle_stick_expo;              /* 摇杆指数，范围0~1 */
    float xy_accel_mps2;                   /* 平移加速度，m/s^2 */
    float xy_decel_mps2;                   /* 平移减速度，m/s^2 */
    float wz_accel_rad_s2;                 /* 旋转加速度，rad/s^2 */
    float wz_decel_rad_s2;                 /* 旋转减速度，rad/s^2 */
    float follow_wz_max_rad_s;              /* 普通跟随独立旋转上限，rad/s */
    float fallback_power_w;                /* 测试/离线备用功率，W */
    float supercap_max_extra_power_w;      /* 超电额外功率限幅，W */
    uint32_t supercap_timeout_ms;          /* 超电接收超时，ms */
    uint32_t supercap_tx_period_ms;        /* 超电状态下发周期，ms */
    float wheel_radius_m;                  /* 车轮有效半径，m */
    float rotation_radius_m;               /* 底盘旋转等效半径，m */
    uint8_t yaw_motor_id;                  /* 大Yaw拨码ID */
    uint16_t yaw_center_ecd;                /* 大Yaw正中编码器值 */
    float yaw_ecd_dir;                     /* 大Yaw编码器方向 */
} DebugConfig_t;

/*
 * Watch调试总览
 *
 * 在Watch1中添加debug即可。带指针的成员直接指向各模块的真实状态；wheel只提取
 * 本次轮序检查常用的少量电机数据，便于直接按车轮位置展开观察。
 * motor、pid、ctrl和wheel内的四轮顺序统一为FL、FR、RL、RR。
 */
typedef struct
{
    const ET07_Data_t *rc;                 /* 遥控原始通道与接收状态 */
    const BMI088_Data_t *imu;              /* IMU六轴、温控和通信状态 */
    const ChassisImuState_t *imu_ctrl;     /* IMU静止判定、零偏和校准状态 */
    const Imu_t *att;                      /* 车体三轴数据、实际wz和相对Yaw */
    const ChassisCommand *input;           /* 遥控转换后的请求命令 */
    const ChassisCommand *cmd;             /* 经过安全门的最终命令 */
    const ChassisCtrlState_t *ctrl;        /* 斜坡、四轮目标、反馈、电流和发送状态 */
    const ChassisPowerState_t *power;      /* 功率预算、四轮估算功率和限制前后电流 */
    const SupercapState_t *supercap;       /* 超电功率、容量、故障和串口诊断 */
    const Pid_t *pid;                      /* 四个轮速PID */
    const Pid_t *wz_pid;                   /* IMU角速度PID */
    const Pid_t *yaw_pid;                  /* 普通移动航向保持PID */
    const M3508_t *motor;                  /* 四个M3508原始反馈对象 */
    const M3508_Bus_t *bus;                /* CAN电流缓存与发送对象 */
    const DJI6020_t *yaw_motor;             /* Vehicle版大Yaw原始反馈 */
    const MCUConnectState_t *connect;       /* 板间运动、裁判、键鼠、底盘状态及协议诊断 */
    const DebugConfig_t *config;            /* 当前固件的常用配置快照 */

    DebugWheel_t wheel;                    /* 四轮ID、编码器和转速精简视图 */
    DebugYaw_t yaw;                        /* 大Yaw与底盘姿态精简视图 */
    RefereeData_t ref;                     /* 裁判数据与CRC、帧计数精简视图 */

    ChassisSafetyState safety;             /* 0锁定，1解锁确认，2已就绪 */
    uint8_t source_ok;                     /* 当前输入源及必要电机均健康 */
    uint8_t remote_ok;                     /* 兼容旧Watch，值与source_ok一致 */
    uint8_t sticks_center;                 /* 当前输入源报告摇杆位于中位 */
    uint8_t vehicle_build;                 /* Vehicle Target中为1 */
    uint8_t pose_loop_active;              /* 当前角速度或Yaw姿态闭环正在工作 */
    ChassisFrame control_frame;            /* 当前平移命令采用的坐标系 */
    ChassisDegradeReason degrade_reason;   /* Vehicle姿态降级的具体原因 */

    uint32_t now_ms;                       /* 最近一次调试状态刷新时间 */
    uint32_t loop_count;                   /* 主循环累计次数 */
    uint32_t control_count;                /* 500 Hz控制累计次数 */
} Debug_t;

extern Debug_t debug;

/** 绑定各模块的真实状态对象。 */
void Debug_Init(const M3508_Bus_t *bus,
                const M3508_t motor[CHASSIS_WHEEL_NUM]);

/** 每个控制周期刷新安全状态和调度计数。 */
void Debug_Update(uint32_t now_ms,
                  uint32_t loop_count,
                  uint32_t control_count);

#endif

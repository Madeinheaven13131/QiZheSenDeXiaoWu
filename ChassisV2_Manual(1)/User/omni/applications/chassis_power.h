#ifndef OMNI_APPLICATIONS_CHASSIS_POWER_H
#define OMNI_APPLICATIONS_CHASSIS_POWER_H

#include "omni/drivers/referee.h"
#include "omni/drivers/supercap.h"

#include <stdint.h>

#define CHASSIS_POWER_WHEEL_NUM  (4U)

/** 当前功率预算采用的数据来源。 */
typedef enum
{
    CHASSIS_POWER_SOURCE_FALLBACK = 0, /* 裁判数据不可用，采用config.h备用功率 */
    CHASSIS_POWER_SOURCE_REFEREE       /* 采用裁判系统0x0201功率上限 */
} ChassisPowerSource_t;

/**
 * 底盘功率分配状态。
 *
 * 功率值是依据旧步兵M3508经验模型得到的估算值，用于四轮电流分配和Debug观察，
 * 不等同于裁判系统或功率计的实测输入功率。
 */
typedef struct
{
    float base_limit_w;       /* 裁判功率上限或离线备用功率，W */
    float allowed_power_w;    /* 低缓冲修正并加入超电后的本周期预算，W */
    float buffer_scale;       /* 缓冲能量修正比例，范围0~1 */
    float supercap_extra_power_w; /* 本周期实际加入预算的超电功率，W */
    float estimated_before_w; /* 限制前四轮总估算功率，W */
    float estimated_after_w;  /* 限制后四轮总估算功率，W */
    float current_scale;      /* 四轮绝对电流和的限制后/限制前比例 */

    float wheel_power_before_w[CHASSIS_POWER_WHEEL_NUM];
    float wheel_power_after_w[CHASSIS_POWER_WHEEL_NUM];
    int16_t current_before[CHASSIS_POWER_WHEEL_NUM];
    int16_t current_after[CHASSIS_POWER_WHEEL_NUM];

    uint16_t buffer_j;        /* 最近一次有效的裁判系统缓冲能量，J */
    ChassisPowerSource_t source;
    uint8_t enabled;          /* config.h中的功率分配总开关 */
    uint8_t referee_enforcement_enabled; /* 是否允许裁判数据改变功率预算 */
    uint8_t active;           /* 本周期至少一个驱动电流受到限制 */
    uint8_t over_budget;      /* 限制前估算功率超过本周期预算 */
    uint8_t referee_online;
    uint8_t referee_status_valid;
    uint8_t referee_buffer_valid;
    uint8_t supercap_requested; /* 云台通过0x400给出的超电请求 */
    uint8_t supercap_available; /* 超电在线且控制器错误码为0 */
    uint8_t supercap_applied;   /* 请求有效且额外功率已经加入预算 */

    uint32_t update_count;
    uint32_t limit_count;
} ChassisPowerState_t;

/** 初始化功率预算和诊断状态。 */
void ChassisPower_Init(void);

/**
 * 根据最新裁判数据、超电状态和操作手请求更新本周期允许功率。
 * 超电失联或报告故障时，预算自动回到裁判/备用基础功率。
 */
void ChassisPower_UpdateBudget(const RefereeData_t *referee,
                               const SupercapState_t *supercap,
                               uint8_t supercap_requested);

/** 清除本周期输出诊断；累计更新次数和限制次数继续保留。 */
void ChassisPower_Stop(void);

/**
 * 在四个速度PID完成后统一分配允许功率，并原地修改current_raw。
 * 数组顺序固定为FL、FR、RL、RR，与底盘控制器保持一致。
 */
void ChassisPower_Apply(const float target_rpm[CHASSIS_POWER_WHEEL_NUM],
                        const float feedback_rpm[CHASSIS_POWER_WHEEL_NUM],
                        int16_t current_raw[CHASSIS_POWER_WHEEL_NUM]);

/** 返回模块内部只读状态，供Debug长期观察。 */
const ChassisPowerState_t *ChassisPower_GetState(void);

#endif

#ifndef OMNI_DRIVERS_REFEREE_H
#define OMNI_DRIVERS_REFEREE_H

#include "stm32f4xx_hal.h"

#include <stdint.h>

/**
 * 裁判系统中与当前底盘有关的数据和接收诊断信息。
 *
 * 协议字段依据RoboMaster 2026高校系列赛通信协议V1.3.0。
 * 0x0202中的电压、电流和实时功率位置在当前协议中为保留位，因此这里
 * 只保存仍有明确含义的缓冲能量和枪口热量，不把保留位作为有效功率使用。
 */
typedef struct
{
    uint8_t online;               /* 最近REF_TIMEOUT_MS内收到过合法完整帧 */
    uint8_t game_valid;           /* 已收到过合法的0x0001比赛状态 */
    uint8_t status_valid;         /* 已收到过合法的0x0201机器人状态 */
    uint8_t buffer_valid;         /* 已收到过合法的0x0202缓冲能量 */
    uint8_t heat_valid;           /* 已收到过合法的0x0202枪口热量 */
    uint8_t energy_valid;         /* 已收到过合法的0x0204剩余底盘能量档位 */
    uint8_t shot_valid;           /* 已收到过合法的0x0207实时射击数据 */
    uint8_t allowance_valid;      /* 已收到过合法的0x0208允许发弹量 */
    uint8_t video_valid;          /* 已收到过合法的0x0304图传键鼠数据 */
    uint8_t video_online;         /* 0x0304最近仍在持续更新 */

    uint8_t game_type;            /* 0x0001 bit0..3比赛类型 */
    uint8_t game_progress;        /* 0x0001 bit4..7当前比赛阶段 */
    uint16_t stage_remaining_s;   /* 当前阶段剩余时间，单位s */

    uint8_t robot_id;             /* 本机器人裁判系统ID */
    uint8_t robot_level;          /* 当前机器人等级 */
    uint16_t hp;                  /* 当前血量 */
    uint16_t hp_max;              /* 血量上限 */
    uint16_t cooling;             /* 发射机构每秒冷却值 */
    uint16_t heat_limit;          /* 发射机构热量上限 */
    uint16_t power_limit_w;       /* 裁判系统给出的底盘功率上限，W */
    uint16_t buffer_j;            /* 当前底盘缓冲能量，J */
    uint16_t shooter_heat;        /* 17 mm发射机构当前射击热量 */
    uint16_t projectile_allowance_17mm; /* 机器人自身17 mm允许发弹量 */

    uint8_t shot_projectile_type; /* 0x0207弹丸类型原始值 */
    uint8_t shot_shooter_id;      /* 0x0207发射机构ID */
    uint8_t shot_frequency_hz;    /* 最近一次实测射频，Hz */
    float shot_speed_mps;         /* 最近一次实测弹丸初速度，m/s */

    uint8_t gimbal_output;        /* 电源管理模块Gimbal口是否输出24 V */
    uint8_t chassis_output;       /* 电源管理模块Chassis口是否输出24 V */
    uint8_t shooter_output;       /* 电源管理模块Shooter口是否输出24 V */
    uint8_t energy_bits;          /* 0x0204给出的剩余底盘能量档位原始位图 */

    int16_t mouse_x;              /* 图传鼠标X轴，正值表示向右移动 */
    int16_t mouse_y;              /* 图传鼠标Y轴，正值表示向上移动 */
    int16_t mouse_z;              /* 图传鼠标滚轮，正值表示向前滚动 */
    uint8_t mouse_left;           /* 鼠标左键按下时为1 */
    uint8_t mouse_right;          /* 鼠标右键按下时为1 */
    uint16_t keyboard;            /* bit0~15依次对应W、S、A、D、Shift...B */
    uint16_t video_reserved;      /* 0x0304末尾保留字段，仅用于协议核对 */
    uint32_t video_last_update_ms;/* 最近一帧合法0x0304的接收时间 */

    uint8_t last_seq;             /* 最近合法帧的包序号 */
    uint16_t last_cmd_id;         /* 最近合法帧的命令码 */
    uint32_t last_update_ms;      /* 最近合法完整帧的接收时间 */

    volatile uint32_t rx_event_count; /* USART6空闲/满缓冲接收事件次数 */
    volatile uint32_t rx_byte_count;  /* DMA交给驱动的累计原始字节数 */
    uint32_t valid_frame_count;   /* CRC8和CRC16均通过的完整帧数 */
    uint32_t game_count;          /* 成功解析的0x0001帧数 */
    uint32_t status_count;        /* 成功解析的0x0201帧数 */
    uint32_t buffer_count;        /* 成功解析的0x0202帧数 */
    uint32_t energy_count;        /* 成功解析的0x0204帧数 */
    uint32_t shot_count;          /* 成功解析的0x0207帧数 */
    uint32_t allowance_count;     /* 成功解析的0x0208帧数 */
    uint32_t video_count;         /* 成功解析的0x0304帧数 */
    uint32_t crc8_error_count;    /* 帧头CRC8失败次数 */
    uint32_t crc16_error_count;   /* 整帧CRC16失败次数 */
    uint32_t length_error_count;  /* 帧长或已知命令数据长度错误次数 */
    uint32_t ignored_frame_count; /* 合法但当前阶段未使用的其他命令帧数 */
    uint32_t uart_overflow_count; /* BSP环形缓冲区满时丢失的字节数 */
    uint32_t uart_restart_error_count; /* DMA接收重启失败次数 */
} RefereeData_t;

/** 初始化裁判系统驱动并启动USART6空闲DMA接收。 */
HAL_StatusTypeDef Referee_Init(UART_HandleTypeDef *huart);

/** 将USART6的一次ReceiveToIdle事件交给底层UART缓冲区。 */
void Referee_RxEventHandler(uint16_t size);

/** 在主循环中组帧、校验、解析数据并更新在线状态。 */
void Referee_RunOnce(uint32_t now_ms);

/** 获取驱动内部只读状态，调用者不负责释放。 */
const RefereeData_t *Referee_GetData(void);

#endif

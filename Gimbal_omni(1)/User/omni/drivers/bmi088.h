#ifndef OMNI_DRIVERS_BMI088_H
#define OMNI_DRIVERS_BMI088_H

#include "omni/algorithms/pid.h"
#include "stm32f4xx_hal.h"

#include <stdint.h>

/**
 * @brief BMI088驱动状态
 *
 * 初始化阶段会区分芯片ID和寄存器配置错误，运行阶段主要报告SPI通信错误。
 * 该值会同步保存在BMI088_Data_t::error中，便于直接在Watch窗口查看。
 */
typedef enum
{
    BMI088_ERROR_NONE = 0,
    BMI088_ERROR_SPI,
    BMI088_ERROR_ACCEL_ID,
    BMI088_ERROR_ACCEL_CONFIG,
    BMI088_ERROR_GYRO_ID,
    BMI088_ERROR_GYRO_CONFIG,
    BMI088_ERROR_PWM,
    BMI088_ERROR_OVERTEMP
} BMI088_Error_t;

/**
 * @brief BMI088原始数据、物理量和通信诊断信息
 *
 * accel和gyro均保持传感器自身的X、Y、Z轴顺序。本驱动只负责读取和单位换算，
 * 车体坐标映射、零偏校准、滤波及姿态解算由后续算法层完成。
 */
typedef struct
{
    int16_t accel_raw[3];         /* 加速度计原始值，单位LSB */
    int16_t gyro_raw[3];          /* 陀螺仪原始值，单位LSB */
    int16_t temp_raw;             /* 温度传感器11位有符号原始值 */

    float accel[3];               /* 加速度，单位m/s^2 */
    float gyro[3];                /* 角速度，单位rad/s */
    float temperature;            /* 芯片温度，单位摄氏度 */

    Pid_t heat_pid;               /* 加热片温控PI，可直接在Watch中观察 */
    float target_temp;            /* 温控目标，单位摄氏度 */
    float temp_error;             /* target_temp - temperature */
    uint16_t heater_duty;         /* TIM10_CH1比较值，范围0～999 */
    uint8_t temp_ready;           /* 温度连续稳定达到规定时间后为1 */
    uint8_t in_stable_band;       /* 当前温度位于允许范围时为1 */
    uint32_t stable_since_ms;     /* 本次进入稳定温度范围的起始时间 */
    uint32_t heat_last_ms;        /* 最近一次温控计算时间 */
    uint32_t heat_update_count;   /* 温控累计更新次数 */

    uint8_t accel_id;             /* 正常值为0x1E */
    uint8_t gyro_id;              /* 正常值为0x0F */
    uint8_t initialized;          /* 两颗芯片均完成配置后为1 */
    uint8_t online;               /* 最近一次完整读取成功时为1 */

    BMI088_Error_t error;         /* 最近一次驱动错误 */
    HAL_StatusTypeDef hal_status; /* 最近一次HAL SPI返回值 */
    uint32_t update_count;        /* 完整读取成功次数 */
    uint32_t error_count;         /* 初始化或运行读取失败次数 */
    uint32_t last_update_ms;      /* 最近一次完整读取成功的时间 */
    uint32_t read_us;             /* 最近一次完整读取耗时，单位us */
    uint32_t max_read_us;         /* 上电以来的最大完整读取耗时 */
} BMI088_Data_t;

/**
 * @brief 初始化BMI088、加热PWM和温控PI，并读取第一组数据
 * @param hspi BMI088连接的SPI句柄
 * @param htim BMI088加热片连接的PWM定时器句柄
 * @param now_ms 当前系统毫秒时间
 * @return 初始化结果；详细状态同时保存在BMI088_Data_t中
 */
BMI088_Error_t BMI088_Init(SPI_HandleTypeDef *hspi,
                           TIM_HandleTypeDef *htim,
                           uint32_t now_ms);

/**
 * @brief 读取加速度、角速度和温度，并按设定周期更新温控
 * @param now_ms 当前系统毫秒时间
 * @return 本次读取结果
 */
BMI088_Error_t BMI088_Update(uint32_t now_ms);

/**
 * @brief 获取驱动内部的只读数据对象
 * @return BMI088实时数据指针
 */
const BMI088_Data_t *BMI088_GetData(void);

#endif


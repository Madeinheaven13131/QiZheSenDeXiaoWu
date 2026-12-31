#include "omni/drivers/bmi088.h"

#include "main.h"
#include "omni/config.h"
#include "omni/utils/dwt.h"

#include <string.h>

/* BMI088加速度计寄存器。 */
#define ACC_CHIP_ID_REG       (0x00U)
#define ACC_X_LSB_REG         (0x12U)
#define ACC_TEMP_MSB_REG      (0x22U)
#define ACC_CONF_REG          (0x40U)
#define ACC_RANGE_REG         (0x41U)
#define ACC_PWR_CONF_REG      (0x7CU)
#define ACC_PWR_CTRL_REG      (0x7DU)
#define ACC_SOFTRESET_REG     (0x7EU)

/* BMI088陀螺仪寄存器。 */
#define GYRO_CHIP_ID_REG      (0x00U)
#define GYRO_X_LSB_REG        (0x02U)
#define GYRO_RANGE_REG        (0x0FU)
#define GYRO_BANDWIDTH_REG    (0x10U)
#define GYRO_LPM1_REG         (0x11U)
#define GYRO_SOFTRESET_REG    (0x14U)

/* 芯片固定值和当前量程配置。 */
#define ACC_CHIP_ID           (0x1EU)
#define GYRO_CHIP_ID          (0x0FU)
#define SOFTRESET_VALUE       (0xB6U)
#define ACC_CONF_800HZ        (0xABU) /* 800 Hz输出，正常带宽模式 */
#define ACC_RANGE_6G          (0x01U) /* 正负6 g */
#define ACC_PWR_ACTIVE        (0x00U)
#define ACC_PWR_ON            (0x04U)
#define GYRO_RANGE_2000DPS    (0x00U) /* 正负2000 deg/s */
#define GYRO_BW_2000HZ        (0x81U) /* 2000 Hz输出，230 Hz带宽 */
#define GYRO_NORMAL_MODE      (0x00U)

#define BMI088_SPI_TIMEOUT_MS (10U)
#define BMI088_RESET_WAIT_MS  (80U)
#define BMI088_READ_BIT       (0x80U)
#define BMI088_DUMMY_BYTE     (0x55U)

/* 原始量到国际单位的换算系数，与上面的正负6 g和正负2000 deg/s量程对应。 */
#define ACC_SCALE             (0.00179443359375f)
#define GYRO_SCALE            (0.00106526443603f)
#define TEMP_SCALE            (0.125f)
#define TEMP_OFFSET           (23.0f)

static SPI_HandleTypeDef *bmi_spi;
static TIM_HandleTypeDef *heater_tim;
static BMI088_Data_t bmi_data;

/*BMI088 的片选信号是低电平有效：
- CS 输出低电平：选择该设备
- CS 输出高电平：释放该设备
  BMI088的spi通信通道是加速度计与陀螺仪共享的数据发送通道，由CS来决定由谁来发送数据。

  一个完整的SPI通信过程如下：
CS拉低，设备开始解析时钟脉冲和数据位
  ↓
发送寄存器地址
  ↓
发送或接收数据
  ↓
CS拉高，停止解析时钟脉冲和数据位，设备确认本次事务结束，并为下一次通信重新准备 SPI 接口
  */
static void Accel_Select(void)
{
    HAL_GPIO_WritePin(BMI088_accel_cs_GPIO_Port,
                      BMI088_accel_cs_Pin,
                      GPIO_PIN_RESET);//PA4
}

static void Accel_Release(void)
{
    HAL_GPIO_WritePin(BMI088_accel_cs_GPIO_Port,
                      BMI088_accel_cs_Pin,
                      GPIO_PIN_SET);
}

static void Gyro_Select(void)
{
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port,
                      BMI088_GYRO_CS_Pin,
                      GPIO_PIN_RESET);//PB0
}

static void Gyro_Release(void)
{
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port,
                      BMI088_GYRO_CS_Pin,
                      GPIO_PIN_SET);
}

/**
 * 加速度计在读取地址后会先返回一个无效字节，因此接收有效数据前需要多发送
 * 一个dummy byte。一次完整的片选低电平覆盖地址、dummy和全部有效数据。
 */
static HAL_StatusTypeDef Accel_Read(uint8_t reg,
                                    uint8_t *data,
                                    uint8_t len)
{
    uint8_t tx[10] = {0U};//最大长度 = 地址1字节 + 额外dummy 1字节 + 数据8字节= 10字节
    uint8_t rx[10] = {0U};//这里的8字节的长度其实是我们自己定的，可长可短，只要能装下之后你一次性要读的最长数据就行
    HAL_StatusTypeDef status;
    uint8_t i;

    if ((bmi_spi == NULL) || (data == NULL) || (len == 0U) || (len > 8U))
    {
        return HAL_ERROR;
    }

    tx[0] = reg | BMI088_READ_BIT;//把最高位置为1（读），其余地址位保持不变。BMI088的寄存器地址是7位，最高位是读写标志位，1表示读，0表示写。
    for (i = 1U; i <= (uint8_t)(len + 1U); i++)//读取地址 + 一个用来跳过接收无效字节的额外dummy周期 + len个有效数据，故为len + 2个，下标为len + 1
    {
        tx[i] = BMI088_DUMMY_BYTE;
    }

    Accel_Select();
    status = HAL_SPI_TransmitReceive(bmi_spi,
                                     tx,
                                     rx,
                                     (uint16_t)(len + 2U),
                                     BMI088_SPI_TIMEOUT_MS);
    Accel_Release();

    if (status == HAL_OK)
    {
        for (i = 0U; i < len; i++)
        {
            data[i] = rx[i + 2U];
        }
    }
    return status;
}

static HAL_StatusTypeDef Accel_Write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg, value};
    HAL_StatusTypeDef status;

    Accel_Select();
    status = HAL_SPI_Transmit(bmi_spi,
                             tx,
                             2U,
                             BMI088_SPI_TIMEOUT_MS);
    Accel_Release();
    return status;
}

static HAL_StatusTypeDef Gyro_Read(uint8_t reg,
                                   uint8_t *data,
                                   uint8_t len)
{
    uint8_t tx[9] = {0U};//地址1字节 + 数据8字节 = 9字节，与Accel_Read不同的是，陀螺仪在读取地址后不会返回无效字节，因此不需要额外的dummy周期。
    uint8_t rx[9] = {0U};
    HAL_StatusTypeDef status;
    uint8_t i;

    if ((bmi_spi == NULL) || (data == NULL) || (len == 0U) || (len > 8U))
    {
        return HAL_ERROR;
    }

    tx[0] = reg | BMI088_READ_BIT;
    for (i = 1U; i < (uint8_t)(len + 1U); i++)//无那一个额外的dummy周期
    {
        tx[i] = BMI088_DUMMY_BYTE;
    }

    Gyro_Select();
    status = HAL_SPI_TransmitReceive(bmi_spi,
                                     tx,
                                     rx,
                                     (uint16_t)(len + 1U),
                                     BMI088_SPI_TIMEOUT_MS);
    Gyro_Release();

    if (status == HAL_OK)
    {
        for (i = 0U; i < len; i++)
        {
            data[i] = rx[i + 1U];
        }
    }
    return status;
}

static HAL_StatusTypeDef Gyro_Write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg, value};
    HAL_StatusTypeDef status;

    Gyro_Select();
    status = HAL_SPI_Transmit(bmi_spi,
                             tx,
                             2U,
                             BMI088_SPI_TIMEOUT_MS);
    Gyro_Release();
    return status;
}

/* 写入后读回检查，使初始化错误可以直接定位到加速度计或陀螺仪配置。 */
static HAL_StatusTypeDef Accel_WriteCheck(uint8_t reg, uint8_t value)//用于初始化时的写入寄存器后读回检查，一个函数实现写入与检查功能，确保写入成功
{
    uint8_t readback;

    if (Accel_Write(reg, value) != HAL_OK)
    {
        return HAL_ERROR;
    }
    HAL_Delay(1U);
    if ((Accel_Read(reg, &readback, 1U) != HAL_OK) || (readback != value))//这里的1U是指读取一个字节，BMI088 的普通配置寄存器宽度为8位，也就是一个字节
    {
        return HAL_ERROR;
    }
    return HAL_OK;
}

static HAL_StatusTypeDef Gyro_WriteCheck(uint8_t reg, uint8_t value)
{
    uint8_t readback;

    if (Gyro_Write(reg, value) != HAL_OK)
    {
        return HAL_ERROR;
    }
    HAL_Delay(1U);
    if ((Gyro_Read(reg, &readback, 1U) != HAL_OK) || (readback != value))
    {
        return HAL_ERROR;
    }
    return HAL_OK;
}

/** TIM10的ARR为999，CCR1在0～999之间直接表示0～约100%的加热占空比。 */
static void SetHeater(uint16_t duty)
{
    if (duty > IMU_HEAT_PWM_MAX)
    {
        duty = IMU_HEAT_PWM_MAX;
    }

    bmi_data.heater_duty = duty;
    if (heater_tim != NULL)
    {
        __HAL_TIM_SET_COMPARE(heater_tim, TIM_CHANNEL_1, duty);
    }
}

static BMI088_Error_t SetError(BMI088_Error_t error)
{
    SetHeater(0U);
    Pid_Reset(&bmi_data.heat_pid);
    bmi_data.error = error;
    bmi_data.online = 0U;
    bmi_data.temp_ready = 0U;
    bmi_data.in_stable_band = 0U;
    bmi_data.error_count++;
    return error;
}

/** 读取新温度后按100 Hz更新一次加热PWM，并判断温度是否已经连续稳定。 */
static void UpdateTemperature(uint32_t now_ms)
{
    uint32_t elapsed_ms;
    float output;
    float dt_s;

    elapsed_ms = now_ms - bmi_data.heat_last_ms;
    if (elapsed_ms < IMU_TEMP_MS)
    {
        return;
    }

    bmi_data.heat_last_ms = now_ms;
    dt_s = (float)elapsed_ms * 0.001f;
    output = Pid_Calculate(&bmi_data.heat_pid,
                           bmi_data.target_temp,
                           bmi_data.temperature,
                           dt_s);
    SetHeater((uint16_t)(output + 0.5f));
    bmi_data.heat_update_count++;

    if ((bmi_data.temp_error >= -IMU_TEMP_BAND)
        && (bmi_data.temp_error <= IMU_TEMP_BAND))
    {
        if (bmi_data.in_stable_band == 0U)
        {
            bmi_data.in_stable_band = 1U;
            bmi_data.stable_since_ms = now_ms;
        }
        else if ((now_ms - bmi_data.stable_since_ms)
                 >= IMU_TEMP_STABLE_MS)
        {
            bmi_data.temp_ready = 1U;
        }
    }
    else
    {
        bmi_data.in_stable_band = 0U;
        bmi_data.temp_ready = 0U;
    }
}
/*初始化流程
第一次读取
让加速度计进入SPI通信模式
        ↓
等待1 ms
        ↓
写入软复位命令0xB6
让传感器回到确定的初始状态
        ↓
等待80 ms
让传感器完成复位
        ↓
再次读取两次
重新进入SPI模式，并确认芯片ID
        ↓
写入电源、频率、带宽和量程配置
        ↓
开始正常采样*/
BMI088_Error_t BMI088_Init(SPI_HandleTypeDef *hspi,
                           TIM_HandleTypeDef *htim,
                           uint32_t now_ms)
{
    PidParam_t heat_param;
    uint8_t id;

    memset(&bmi_data, 0, sizeof(bmi_data));
    bmi_spi = hspi;
    heater_tim = htim;
    bmi_data.hal_status = HAL_OK;
    bmi_data.target_temp = IMU_TEMP_TARGET;
    bmi_data.heat_last_ms = now_ms;

    memset(&heat_param, 0, sizeof(heat_param));
    heat_param.mode = PID_MODE_NORMAL;
    heat_param.kp = IMU_HEAT_KP;
    heat_param.ki = IMU_HEAT_KI;
    heat_param.alpha = 1.0f;
    heat_param.integral_limit = IMU_HEAT_I_MAX;
    heat_param.output_min = 0.0f;
    heat_param.output_max = (float)IMU_HEAT_PWM_MAX;
    Pid_Init(&bmi_data.heat_pid, &heat_param);

    if (heater_tim == NULL)
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_PWM);
    }

    SetHeater(0U);
    if (HAL_TIM_PWM_Start(heater_tim, TIM_CHANNEL_1) != HAL_OK)
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_PWM);
    }

    Accel_Release();
    Gyro_Release();

    if (bmi_spi == NULL)
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }

    /* 首次读取产生一次CS上升沿，使加速度计从默认I2C接口进入SPI模式。 */
    if (Accel_Read(ACC_CHIP_ID_REG, &id, 1U) != HAL_OK)
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }
    HAL_Delay(1U);
    if (Accel_Write(ACC_SOFTRESET_REG, SOFTRESET_VALUE) != HAL_OK)//主动执行 BMI088 软复位，使驱动可以确定所有配置都从默认状态开始，就不会出现各种初始状态不一致所导致的奇怪问题了
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }
    HAL_Delay(BMI088_RESET_WAIT_MS);

    /* 复位后接口恢复默认状态，再读取两次完成SPI切换并取得有效芯片ID。 */
    if ((Accel_Read(ACC_CHIP_ID_REG, &id, 1U) != HAL_OK)//第一次读取相当于假动作，其实是为了产生一个CS上升沿，使加速度计从默认I2C接口进入SPI模式，第二次读取才是获取有效的芯片ID
        || (Accel_Read(ACC_CHIP_ID_REG, &id, 1U) != HAL_OK))
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }
    bmi_data.accel_id = id;
    if (id != ACC_CHIP_ID)
    {
        return SetError(BMI088_ERROR_ACCEL_ID);
    }

    if ((Accel_WriteCheck(ACC_PWR_CTRL_REG, ACC_PWR_ON) != HAL_OK)
        || (Accel_WriteCheck(ACC_PWR_CONF_REG, ACC_PWR_ACTIVE) != HAL_OK)
        || (Accel_WriteCheck(ACC_CONF_REG, ACC_CONF_800HZ) != HAL_OK)
        || (Accel_WriteCheck(ACC_RANGE_REG, ACC_RANGE_6G) != HAL_OK))
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_ACCEL_CONFIG);
    }

    if (Gyro_Write(GYRO_SOFTRESET_REG, SOFTRESET_VALUE) != HAL_OK)
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }
    HAL_Delay(BMI088_RESET_WAIT_MS);
    // 与加速度计类似，陀螺仪也需要通过两次读取来完成SPI模式切换并获取有效芯片ID。
    if ((Gyro_Read(GYRO_CHIP_ID_REG, &id, 1U) != HAL_OK)
        || (Gyro_Read(GYRO_CHIP_ID_REG, &id, 1U) != HAL_OK))
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }
    bmi_data.gyro_id = id;
    if (id != GYRO_CHIP_ID)
    {
        return SetError(BMI088_ERROR_GYRO_ID);
    }

    if ((Gyro_WriteCheck(GYRO_RANGE_REG, GYRO_RANGE_2000DPS) != HAL_OK)
        || (Gyro_WriteCheck(GYRO_BANDWIDTH_REG, GYRO_BW_2000HZ) != HAL_OK)
        || (Gyro_WriteCheck(GYRO_LPM1_REG, GYRO_NORMAL_MODE) != HAL_OK))
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_GYRO_CONFIG);
    }

    bmi_data.initialized = 1U;
    bmi_data.error = BMI088_ERROR_NONE;
    return BMI088_Update(now_ms);
}

BMI088_Error_t BMI088_Update(uint32_t now_ms)
{
    uint8_t accel_buf[6];
    uint8_t gyro_buf[6];
    uint8_t temp_buf[2];
    uint32_t start_cycles;

    if (bmi_spi == NULL)
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }
    if (bmi_data.initialized == 0U)
    {
        return bmi_data.error;
    }

    start_cycles = Dwt_GetCycles();
    if ((Accel_Read(ACC_X_LSB_REG, accel_buf, 6U) != HAL_OK)
        || (Gyro_Read(GYRO_X_LSB_REG, gyro_buf, 6U) != HAL_OK)
        || (Accel_Read(ACC_TEMP_MSB_REG, temp_buf, 2U) != HAL_OK))
    {
        bmi_data.hal_status = HAL_ERROR;
        return SetError(BMI088_ERROR_SPI);
    }

    bmi_data.accel_raw[0] = (int16_t)(((uint16_t)accel_buf[1] << 8) | accel_buf[0]);
    bmi_data.accel_raw[1] = (int16_t)(((uint16_t)accel_buf[3] << 8) | accel_buf[2]);
    bmi_data.accel_raw[2] = (int16_t)(((uint16_t)accel_buf[5] << 8) | accel_buf[4]);
    bmi_data.gyro_raw[0] = (int16_t)(((uint16_t)gyro_buf[1] << 8) | gyro_buf[0]);
    bmi_data.gyro_raw[1] = (int16_t)(((uint16_t)gyro_buf[3] << 8) | gyro_buf[2]);
    bmi_data.gyro_raw[2] = (int16_t)(((uint16_t)gyro_buf[5] << 8) | gyro_buf[4]);

    /* 温度为11位二进制补码：TEMP_MSB提供高8位，TEMP_LSB[7:5]提供低3位。 */
    bmi_data.temp_raw = (int16_t)(((uint16_t)temp_buf[0] << 3)
                                  | ((uint16_t)temp_buf[1] >> 5));
    if (bmi_data.temp_raw > 1023)
    {
        bmi_data.temp_raw -= 2048;
    }

    bmi_data.accel[0] = (float)bmi_data.accel_raw[0] * ACC_SCALE;
    bmi_data.accel[1] = (float)bmi_data.accel_raw[1] * ACC_SCALE;
    bmi_data.accel[2] = (float)bmi_data.accel_raw[2] * ACC_SCALE;
    bmi_data.gyro[0] = (float)bmi_data.gyro_raw[0] * GYRO_SCALE;
    bmi_data.gyro[1] = (float)bmi_data.gyro_raw[1] * GYRO_SCALE;
    bmi_data.gyro[2] = (float)bmi_data.gyro_raw[2] * GYRO_SCALE;
    bmi_data.temperature = (float)bmi_data.temp_raw * TEMP_SCALE + TEMP_OFFSET;
    bmi_data.temp_error = bmi_data.target_temp - bmi_data.temperature;

    if (bmi_data.temperature >= IMU_TEMP_MAX)
    {
        return SetError(BMI088_ERROR_OVERTEMP);
    }

    UpdateTemperature(now_ms);

    bmi_data.read_us = Dwt_GetElapsedUs(start_cycles);
    if (bmi_data.read_us > bmi_data.max_read_us)
    {
        bmi_data.max_read_us = bmi_data.read_us;
    }
    bmi_data.last_update_ms = now_ms;
    bmi_data.update_count++;
    bmi_data.online = 1U;
    bmi_data.error = BMI088_ERROR_NONE;
    bmi_data.hal_status = HAL_OK;
    return BMI088_ERROR_NONE;
}

const BMI088_Data_t *BMI088_GetData(void)
{
    return &bmi_data;
}


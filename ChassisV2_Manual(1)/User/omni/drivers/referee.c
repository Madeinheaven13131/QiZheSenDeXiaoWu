#include "omni/drivers/referee.h"

#include "omni/algorithms/crc.h"
#include "omni/config.h"
#include "omni/utils/bsp_uart.h"

#include <stddef.h>
#include <string.h>

/* RoboMaster裁判系统通用帧格式。 */
#define REF_SOF             (0xA5U)
#define REF_HEADER_LEN      (5U)
#define REF_CMD_LEN         (2U)
#define REF_CRC16_LEN       (2U)
#define REF_FRAME_FIXED_LEN (REF_HEADER_LEN + REF_CMD_LEN + REF_CRC16_LEN)

/* 当前协议最大数据段为127字节，因此完整帧最大为136字节。 */
#define REF_DATA_MAX_LEN    (127U)
#define REF_FRAME_MAX_LEN   (REF_DATA_MAX_LEN + REF_FRAME_FIXED_LEN)

/* 当前底盘和云台发射机构需要解析的常规链路命令。 */
#define REF_CMD_GAME        (0x0001U)
#define REF_CMD_STATUS      (0x0201U)
#define REF_CMD_BUFFER      (0x0202U)
#define REF_CMD_BUFF        (0x0204U)
#define REF_CMD_SHOT        (0x0207U)
#define REF_CMD_ALLOWANCE   (0x0208U)
#define REF_CMD_VIDEO       (0x0304U)

typedef enum
{
    REF_WAIT_SOF = 0,
    REF_READ_HEADER,
    REF_READ_FRAME
} RefereeParseStep_t;

static BSP_UART_t ref_uart;
static RefereeData_t ref_data;

static uint8_t frame[REF_FRAME_MAX_LEN];
static uint16_t frame_index;
static uint16_t frame_len;
static RefereeParseStep_t parse_step;

/** 按裁判协议的小端顺序读取一个16位无符号数。 */
static uint16_t ReadU16(const uint8_t *data)
{
    return (uint16_t)data[0]
           | ((uint16_t)data[1] << 8U);
}

/** 裁判协议与STM32均使用IEEE-754小端float，使用memcpy避免未对齐访问。 */
static float ReadFloat(const uint8_t *data)
{
    float value;

    memcpy(&value, data, sizeof(value));
    return value;
}

static void ResetParser(void)
{
    frame_index = 0U;
    frame_len = 0U;
    parse_step = REF_WAIT_SOF;
}

/** 解析0x0001比赛类型、比赛阶段和当前阶段剩余时间。 */
static uint8_t DecodeGame(const uint8_t *data,
                          uint16_t len)
{
    if (len < 3U)
    {
        return 0U;
    }

    ref_data.game_type = data[0] & 0x0FU;
    ref_data.game_progress = (data[0] >> 4U) & 0x0FU;
    ref_data.stage_remaining_s = ReadU16(&data[1]);
    ref_data.game_valid = 1U;
    ref_data.game_count++;
    return 1U;
}

/** 解析0x0201机器人状态，取得底盘功率上限和电源输出状态。 */
static uint8_t DecodeStatus(const uint8_t *data,
                            uint16_t len)
{
    uint8_t power_output;

    if (len < 13U)
    {
        return 0U;
    }

    ref_data.robot_id = data[0];
    ref_data.robot_level = data[1];
    ref_data.hp = ReadU16(&data[2]);
    ref_data.hp_max = ReadU16(&data[4]);
    ref_data.cooling = ReadU16(&data[6]);
    ref_data.heat_limit = ReadU16(&data[8]);
    ref_data.power_limit_w = ReadU16(&data[10]);

    power_output = data[12];
    ref_data.gimbal_output = (power_output & (1U << 0U)) ? 1U : 0U;
    ref_data.chassis_output = (power_output & (1U << 1U)) ? 1U : 0U;
    ref_data.shooter_output = (power_output & (1U << 2U)) ? 1U : 0U;

    ref_data.status_valid = 1U;
    ref_data.status_count++;
    return 1U;
}

/**
 * 解析0x0202缓冲能量和17 mm枪口热量。
 * 当前2026协议数据段长14字节；缓冲能量位于固定偏移8，因此这里按最小
 * 长度14检查，偏移10和12分别是17 mm与42 mm热量。步兵只保存17 mm值。
 */
static uint8_t DecodeBuffer(const uint8_t *data,
                            uint16_t len)
{
    if (len < 14U)
    {
        return 0U;
    }

    ref_data.buffer_j = ReadU16(&data[8]);
    ref_data.shooter_heat = ReadU16(&data[10]);
    ref_data.buffer_valid = 1U;
    ref_data.heat_valid = 1U;
    ref_data.buffer_count++;
    return 1U;
}

/** 解析0x0204最后1字节的剩余底盘能量档位位图。 */
static uint8_t DecodeBuff(const uint8_t *data,
                          uint16_t len)
{
    if (len < 8U)
    {
        return 0U;
    }

    ref_data.energy_bits = data[7];
    ref_data.energy_valid = 1U;
    ref_data.energy_count++;
    return 1U;
}

/** 解析0x0207最近一次真实弹丸的类型、发射机构、射频和初速度。 */
static uint8_t DecodeShot(const uint8_t *data,
                          uint16_t len)
{
    if (len < 7U)
    {
        return 0U;
    }

    ref_data.shot_projectile_type = data[0];
    ref_data.shot_shooter_id = data[1];
    ref_data.shot_frequency_hz = data[2];
    ref_data.shot_speed_mps = ReadFloat(&data[3]);
    ref_data.shot_valid = 1U;
    ref_data.shot_count++;
    return 1U;
}

/** 解析0x0208首字段；后续金币和堡垒储备字段不参与步兵发射控制。 */
static uint8_t DecodeAllowance(const uint8_t *data,
                               uint16_t len)
{
    if (len < 2U)
    {
        return 0U;
    }

    ref_data.projectile_allowance_17mm = ReadU16(&data[0]);
    ref_data.allowance_valid = 1U;
    ref_data.allowance_count++;
    return 1U;
}

/** 解析0x0304图传键鼠数据；字段按裁判协议的小端顺序逐项读取。 */
static uint8_t DecodeVideo(const uint8_t *data,
                           uint16_t len,
                           uint32_t now_ms)
{
    if (len != 12U)
    {
        return 0U;
    }

    ref_data.mouse_x = (int16_t)ReadU16(&data[0]);
    ref_data.mouse_y = (int16_t)ReadU16(&data[2]);
    ref_data.mouse_z = (int16_t)ReadU16(&data[4]);
    ref_data.mouse_left = (data[6] != 0U) ? 1U : 0U;
    ref_data.mouse_right = (data[7] != 0U) ? 1U : 0U;
    ref_data.keyboard = ReadU16(&data[8]);
    ref_data.video_reserved = ReadU16(&data[10]);
    ref_data.video_last_update_ms = now_ms;
    ref_data.video_valid = 1U;
    ref_data.video_online = 1U;
    ref_data.video_count++;
    return 1U;
}

/** 解释一帧已经通过CRC16检查的完整裁判数据。 */
static void DecodeFrame(uint32_t now_ms)
{
    const uint8_t *data;
    uint16_t data_len;
    uint16_t cmd_id;
    uint8_t decoded = 1U;

    data_len = ReadU16(&frame[1]);
    cmd_id = ReadU16(&frame[REF_HEADER_LEN]);
    data = &frame[REF_HEADER_LEN + REF_CMD_LEN];

    ref_data.last_seq = frame[3];
    ref_data.last_cmd_id = cmd_id;
    ref_data.last_update_ms = now_ms;
    ref_data.valid_frame_count++;
    ref_data.online = 1U;

    switch (cmd_id)
    {
        case REF_CMD_GAME:
            decoded = DecodeGame(data, data_len);
            break;

        case REF_CMD_STATUS:
            decoded = DecodeStatus(data, data_len);
            break;

        case REF_CMD_BUFFER:
            decoded = DecodeBuffer(data, data_len);
            break;

        case REF_CMD_BUFF:
            decoded = DecodeBuff(data, data_len);
            break;

        case REF_CMD_SHOT:
            decoded = DecodeShot(data, data_len);
            break;

        case REF_CMD_ALLOWANCE:
            decoded = DecodeAllowance(data, data_len);
            break;

        case REF_CMD_VIDEO:
            decoded = DecodeVideo(data, data_len, now_ms);
            break;

        default:
            ref_data.ignored_frame_count++;
            break;
    }

    if (decoded == 0U)
    {
        ref_data.length_error_count++;
    }
}

/** 将一个连续字节送入裁判帧状态机。 */
static void ParseByte(uint8_t byte,
                      uint32_t now_ms)
{
    uint16_t data_len;

    switch (parse_step)
    {
        case REF_WAIT_SOF:
            if (byte == REF_SOF)
            {
                frame[0] = byte;
                frame_index = 1U;
                parse_step = REF_READ_HEADER;
            }
            break;

        case REF_READ_HEADER:
            frame[frame_index] = byte;
            frame_index++;

            if (frame_index < REF_HEADER_LEN)
            {
                break;
            }

            if (Crc8_Verify(frame, REF_HEADER_LEN) == 0U)
            {
                ref_data.crc8_error_count++;
                ResetParser();
                break;
            }

            data_len = ReadU16(&frame[1]);
            if (data_len > REF_DATA_MAX_LEN)
            {
                ref_data.length_error_count++;
                ResetParser();
                break;
            }

            frame_len = data_len + REF_FRAME_FIXED_LEN;
            parse_step = REF_READ_FRAME;
            break;

        case REF_READ_FRAME:
            frame[frame_index] = byte;
            frame_index++;

            if (frame_index < frame_len)
            {
                break;
            }

            if (Crc16_Verify(frame, frame_len) != 0U)
            {
                DecodeFrame(now_ms);
            }
            else
            {
                ref_data.crc16_error_count++;
            }
            ResetParser();
            break;

        default:
            ResetParser();
            break;
    }
}

static void UpdateOnline(uint32_t now_ms)
{
    if (ref_data.valid_frame_count == 0U)
    {
        ref_data.online = 0U;
        return;
    }

    ref_data.online =
        ((uint32_t)(now_ms - ref_data.last_update_ms) <= REF_TIMEOUT_MS)
        ? 1U : 0U;

    ref_data.video_online =
        ((ref_data.video_valid != 0U)
         && ((uint32_t)(now_ms - ref_data.video_last_update_ms)
             <= REF_VIDEO_TIMEOUT_MS)) ? 1U : 0U;
}

HAL_StatusTypeDef Referee_Init(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status;

    if (huart == NULL)
    {
        return HAL_ERROR;
    }

    memset(&ref_data, 0, sizeof(ref_data));
    ResetParser();

    status = BSP_UART_Init(&ref_uart, huart);
    if (status != HAL_OK)
    {
        return status;
    }

    return BSP_UART_StartReceiveToIdle_DMA(&ref_uart);
}

void Referee_RxEventHandler(uint16_t size)
{
    if ((size > 0U) && (size <= BSP_UART_RX_DMA_BUF_SIZE))
    {
        ref_data.rx_event_count++;
        ref_data.rx_byte_count += size;
    }

    BSP_UART_RxEventHandler(&ref_uart, size);
}

void Referee_RunOnce(uint32_t now_ms)
{
    uint8_t byte;

    while (BSP_UART_ReadByte(&ref_uart, &byte) != 0U)
    {
        ParseByte(byte, now_ms);
    }

    ref_data.uart_overflow_count = ref_uart.rx_overflow_count;
    ref_data.uart_restart_error_count = ref_uart.rx_restart_error_count;
    UpdateOnline(now_ms);
}

const RefereeData_t *Referee_GetData(void)
{
    return &ref_data;
}

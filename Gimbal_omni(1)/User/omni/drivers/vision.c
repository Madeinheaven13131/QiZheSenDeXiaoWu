#include "omni/drivers/vision.h"

#include "omni/algorithms/crc.h"
#include "omni/config.h"
#include "omni/utils/ring_buffer.h"
#include "usbd_cdc_if.h"

#include <string.h>

#define VISION_PI      (3.14159265359f)
#define VISION_TWO_PI  (6.28318530718f)
#define VISION_USB_RX_RING_SIZE (256U)

#define VISION_RX_STATE_OFFSET       (3U)
#define VISION_RX_YAW_OFFSET         (4U)
#define VISION_RX_PITCH_OFFSET       (8U)
#define VISION_RX_YAW_RATE_OFFSET    (12U)
#define VISION_RX_PITCH_RATE_OFFSET  (16U)
#define VISION_RX_YAW_LEFT_OFFSET    (20U)
#define VISION_RX_YAW_RIGHT_OFFSET   (24U)
#define VISION_RX_PITCH_UP_OFFSET    (28U)
#define VISION_RX_PITCH_DOWN_OFFSET  (32U)

#define VISION_TX_QUATERNION_OFFSET  (3U)
#define VISION_TX_GYRO_OFFSET        (19U)
#define VISION_TX_ACCEL_OFFSET       (31U)
#define VISION_TX_COLOR_OFFSET       (43U)
#define VISION_TX_BULLET_OFFSET      (44U)

static VisionState_t state;
static RingBuffer_t usb_rx_ring;
static uint8_t usb_rx_storage[VISION_USB_RX_RING_SIZE];
static uint8_t rx_frame[VISION_RX_FRAME_LENGTH];
static uint8_t tx_frame[2][VISION_TX_FRAME_LENGTH];
static uint8_t tx_active_index;
static uint8_t rx_index;
static uint32_t next_tx_ms;

static float ReadFloat(const uint8_t *data)
{
    float value;

    memcpy(&value, data, sizeof(value));
    return value;
}

static void WriteFloat(uint8_t *data, float value)
{
    memcpy(data, &value, sizeof(value));
}

/* 直接检查IEEE-754指数位，兼容ArmCC 5且同时排除NaN和正负无穷。 */
static uint8_t FloatIsFinite(float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    return (uint8_t)((bits & 0x7F800000UL) != 0x7F800000UL);
}

static float WrapRad(float angle_rad)
{
    while (angle_rad >= VISION_PI)
    {
        angle_rad -= VISION_TWO_PI;
    }
    while (angle_rad < -VISION_PI)
    {
        angle_rad += VISION_TWO_PI;
    }
    return angle_rad;
}

static uint8_t ControlValuesValid(const VisionRxData_t *rx)
{
    if ((FloatIsFinite(rx->yaw_target_rad) == 0U)
        || (FloatIsFinite(rx->pitch_target_rad) == 0U)
        || (FloatIsFinite(rx->yaw_rate_target_rad_s) == 0U)
        || (FloatIsFinite(rx->pitch_rate_target_rad_s) == 0U)
        || (FloatIsFinite(rx->yaw_left_offset_rad) == 0U)
        || (FloatIsFinite(rx->yaw_right_offset_rad) == 0U)
        || (FloatIsFinite(rx->pitch_up_offset_rad) == 0U)
        || (FloatIsFinite(rx->pitch_down_offset_rad) == 0U))
    {
        return 0U;
    }

    return (uint8_t)((rx->yaw_left_offset_rad >= 0.0f)
                     && (rx->yaw_right_offset_rad >= 0.0f)
                     && (rx->pitch_up_offset_rad >= 0.0f)
                     && (rx->pitch_down_offset_rad >= 0.0f));
}

static uint8_t DecodeControlFrame(uint32_t now_ms)
{
    VisionRxData_t decoded;

    if ((rx_frame[0] != VISION_FRAME_HEADER_0)
        || (rx_frame[1] != VISION_FRAME_HEADER_1)
        || (rx_frame[2] != VISION_CMD_GIMBAL_CONTROL))
    {
        return 0U;
    }
    if (Crc16_Verify(rx_frame, VISION_RX_FRAME_LENGTH) == 0U)
    {
        state.crc_error_count++;
        return 0U;
    }

    memset(&decoded, 0, sizeof(decoded));
    decoded.state_raw = rx_frame[VISION_RX_STATE_OFFSET];
    decoded.auto_aim_enabled =
        (uint8_t)((decoded.state_raw & VISION_STATE_WORKING) != 0U);
    decoded.trajectory_valid =
        (uint8_t)((decoded.state_raw
                   & VISION_STATE_TRAJECTORY_VALID) != 0U);
    decoded.yaw_target_rad = ReadFloat(&rx_frame[VISION_RX_YAW_OFFSET]);
    decoded.pitch_target_rad =
        ReadFloat(&rx_frame[VISION_RX_PITCH_OFFSET]);
    decoded.yaw_rate_target_rad_s =
        ReadFloat(&rx_frame[VISION_RX_YAW_RATE_OFFSET]);
    decoded.pitch_rate_target_rad_s =
        ReadFloat(&rx_frame[VISION_RX_PITCH_RATE_OFFSET]);
    decoded.yaw_left_offset_rad =
        ReadFloat(&rx_frame[VISION_RX_YAW_LEFT_OFFSET]);
    decoded.yaw_right_offset_rad =
        ReadFloat(&rx_frame[VISION_RX_YAW_RIGHT_OFFSET]);
    decoded.pitch_up_offset_rad =
        ReadFloat(&rx_frame[VISION_RX_PITCH_UP_OFFSET]);
    decoded.pitch_down_offset_rad =
        ReadFloat(&rx_frame[VISION_RX_PITCH_DOWN_OFFSET]);

    if (ControlValuesValid(&decoded) == 0U)
    {
        state.value_error_count++;
        return 0U;
    }

    state.rx = decoded;
    state.last_rx_ms = now_ms;
    state.valid_frame_count++;
    return 1U;
}

/*
 * CRC或CMD失败后，在已经收下的字节中寻找下一组AA 55。若末尾只有AA，
 * 保留它等待下一个字节，从而处理帧头恰好跨DMA或错误帧边界的情况。
 */
static void ResyncFrame(void)
{
    uint8_t index;
    uint8_t remaining;

    for (index = 1U; (uint8_t)(index + 1U) < rx_index; index++)
    {
        if ((rx_frame[index] == VISION_FRAME_HEADER_0)
            && (rx_frame[index + 1U] == VISION_FRAME_HEADER_1))
        {
            remaining = (uint8_t)(rx_index - index);
            memmove(rx_frame, &rx_frame[index], remaining);
            rx_index = remaining;
            state.resync_count++;
            return;
        }
    }

    if ((rx_index != 0U)
        && (rx_frame[rx_index - 1U] == VISION_FRAME_HEADER_0))
    {
        rx_frame[0] = VISION_FRAME_HEADER_0;
        rx_index = 1U;
    }
    else
    {
        rx_index = 0U;
    }
    state.resync_count++;
}

static void ProcessRx(uint32_t now_ms)
{
    uint8_t byte;

    while (RingBuffer_Read(&usb_rx_ring, &byte) != 0U)
    {
        if (rx_index == 0U)
        {
            if (byte == VISION_FRAME_HEADER_0)
            {
                rx_frame[0] = byte;
                rx_index = 1U;
            }
            continue;
        }

        if (rx_index == 1U)
        {
            if (byte == VISION_FRAME_HEADER_1)
            {
                rx_frame[1] = byte;
                rx_index = 2U;
            }
            else if (byte != VISION_FRAME_HEADER_0)
            {
                rx_index = 0U;
            }
            continue;
        }

        rx_frame[rx_index++] = byte;
        if ((rx_index == 3U)
            && (rx_frame[2] != VISION_CMD_GIMBAL_CONTROL))
        {
            state.command_error_count++;
            state.invalid_frame_count++;
            ResyncFrame();
            continue;
        }
        if (rx_index < VISION_RX_FRAME_LENGTH)
        {
            continue;
        }

        if (DecodeControlFrame(now_ms) != 0U)
        {
            rx_index = 0U;
        }
        else
        {
            state.invalid_frame_count++;
            ResyncFrame();
        }
    }

}

static void UpdateHitStatus(float yaw_rad, float pitch_rad)
{
    state.rx.yaw_error_rad =
        WrapRad(state.rx.yaw_target_rad - yaw_rad);
    state.rx.pitch_error_rad = state.rx.pitch_target_rad - pitch_rad;

    state.rx.hit_valid =
        (uint8_t)((state.online != 0U)
                  && (state.rx.auto_aim_enabled != 0U)
                  && (state.rx.trajectory_valid != 0U)
                  && (state.rx.yaw_error_rad
                      <= state.rx.yaw_left_offset_rad)
                  && (state.rx.yaw_error_rad
                      >= -state.rx.yaw_right_offset_rad)
                  && (state.rx.pitch_error_rad
                      <= state.rx.pitch_up_offset_rad)
                  && (state.rx.pitch_error_rad
                      >= -state.rx.pitch_down_offset_rad));
    state.rx.fire_requested = state.rx.hit_valid;
}

static uint8_t ImuValuesValid(const float quaternion[4],
                              const float gyro[3],
                              const float accel[3])
{
    float quaternion_norm_squared;
    uint8_t index;

    quaternion_norm_squared = 0.0f;
    for (index = 0U; index < 4U; index++)
    {
        if (FloatIsFinite(quaternion[index]) == 0U)
        {
            return 0U;
        }
        quaternion_norm_squared += quaternion[index] * quaternion[index];
    }
    for (index = 0U; index < 3U; index++)
    {
        if ((FloatIsFinite(gyro[index]) == 0U)
            || (FloatIsFinite(accel[index]) == 0U))
        {
            return 0U;
        }
    }
    return (uint8_t)(quaternion_norm_squared > 0.000001f);
}

static void UpdateTxImu(uint8_t imu_ready,
                        const float quaternion[4],
                        const float gyro[3],
                        const float accel[3])
{
    if ((imu_ready != 0U)
        && (quaternion != NULL)
        && (gyro != NULL)
        && (accel != NULL)
        && (ImuValuesValid(quaternion, gyro, accel) != 0U))
    {
        memcpy(state.tx.quaternion,
               quaternion,
               sizeof(state.tx.quaternion));
        memcpy(state.tx.gyro, gyro, sizeof(state.tx.gyro));
        memcpy(state.tx.accel, accel, sizeof(state.tx.accel));
        return;
    }

    memset(state.tx.quaternion, 0, sizeof(state.tx.quaternion));
    memset(state.tx.gyro, 0, sizeof(state.tx.gyro));
    memset(state.tx.accel, 0, sizeof(state.tx.accel));
    state.tx.quaternion[0] = 1.0f;
}

static HAL_StatusTypeDef SendFrame(uint32_t now_ms)
{
    uint8_t *frame;
    uint8_t next_index;
    uint8_t usb_status;
    HAL_StatusTypeDef status;
    uint8_t index;

    /*
     * USB发送完成前必须保持缓存内容不变。双缓冲只改写当前未被USB使用的一侧，
     * 若CDC返回BUSY则下一周期继续改写同一块空闲缓存，不会破坏在途数据。
     */
    next_index = tx_active_index ^ 1U;
    frame = tx_frame[next_index];
    memset(frame, 0, VISION_TX_FRAME_LENGTH);
    frame[0] = VISION_FRAME_HEADER_0;
    frame[1] = VISION_FRAME_HEADER_1;
    frame[2] = VISION_CMD_GIMBAL_INPUT;
    for (index = 0U; index < 4U; index++)
    {
        WriteFloat(&frame[VISION_TX_QUATERNION_OFFSET + 4U * index],
                   state.tx.quaternion[index]);
    }
    for (index = 0U; index < 3U; index++)
    {
        WriteFloat(&frame[VISION_TX_GYRO_OFFSET + 4U * index],
                   state.tx.gyro[index]);
        WriteFloat(&frame[VISION_TX_ACCEL_OFFSET + 4U * index],
                   state.tx.accel[index]);
    }
    frame[VISION_TX_COLOR_OFFSET] = state.tx.color;
    WriteFloat(&frame[VISION_TX_BULLET_OFFSET],
               state.tx.bullet_speed_mps);
    Crc16_Append(frame, VISION_TX_FRAME_LENGTH);

    usb_status = CDC_Transmit_FS(frame, VISION_TX_FRAME_LENGTH);
    if (usb_status == USBD_OK)
    {
        status = HAL_OK;
        tx_active_index = next_index;
    }
    else if (usb_status == USBD_BUSY)
    {
        status = HAL_BUSY;
    }
    else
    {
        status = HAL_ERROR;
    }
    state.last_tx_status = status;
    if (status == HAL_OK)
    {
        state.last_tx_ms = now_ms;
        state.tx_count++;
    }
    else if (status == HAL_BUSY)
    {
        state.tx_busy_count++;
    }
    else
    {
        state.tx_error_count++;
    }
    return status;
}

HAL_StatusTypeDef Vision_Init(void)
{
    memset(&state, 0, sizeof(state));
    memset(rx_frame, 0, sizeof(rx_frame));
    memset(tx_frame, 0, sizeof(tx_frame));
    RingBuffer_Init(&usb_rx_ring,
                    usb_rx_storage,
                    VISION_USB_RX_RING_SIZE);
    rx_index = 0U;
    tx_active_index = 0U;
    state.last_tx_status = HAL_OK;
    state.tx.color = (uint8_t)VISION_DEFAULT_COLOR;
    state.tx.bullet_speed_mps = VISION_DEFAULT_SHOOT_SPEED_MPS;
    state.tx.quaternion[0] = 1.0f;

    state.initialized = 1U;
    next_tx_ms = HAL_GetTick() + VISION_TX_PERIOD_MS;
    return HAL_OK;
}

void Vision_UsbRxEventHandler(const uint8_t *data, uint16_t size)
{
    uint16_t index;

    if ((state.initialized == 0U) || (data == NULL) || (size == 0U))
    {
        return;
    }

    state.usb_rx_packet_count++;
    state.usb_rx_byte_count += size;
    for (index = 0U; index < size; index++)
    {
        if (RingBuffer_Write(&usb_rx_ring, data[index]) == 0U)
        {
            state.rx_overflow_count++;
        }
    }
}

void Vision_Update(uint32_t now_ms,
                   uint8_t imu_ready,
                   const float quaternion[4],
                   const float gyro[3],
                   const float accel[3],
                   float yaw_rad,
                   float pitch_rad)
{
    if (state.initialized == 0U)
    {
        return;
    }

    ProcessRx(now_ms);
    state.online =
        (uint8_t)((state.valid_frame_count != 0U)
                  && ((uint32_t)(now_ms - state.last_rx_ms)
                      <= VISION_TIMEOUT_MS));
    UpdateHitStatus(yaw_rad, pitch_rad);
    UpdateTxImu(imu_ready, quaternion, gyro, accel);

    if ((int32_t)(now_ms - next_tx_ms) >= 0)
    {
        next_tx_ms += VISION_TX_PERIOD_MS;
        if ((int32_t)(now_ms - next_tx_ms) >= 0)
        {
            next_tx_ms = now_ms + VISION_TX_PERIOD_MS;
        }
        (void)SendFrame(now_ms);
    }
}

void Vision_SetRobotState(VisionColor_t color,
                          float bullet_speed_mps)
{
    if ((color == VISION_COLOR_RED) || (color == VISION_COLOR_BLUE))
    {
        state.tx.color = (uint8_t)color;
    }
    if ((FloatIsFinite(bullet_speed_mps) != 0U)
        && (bullet_speed_mps >= 0.0f)
        && (bullet_speed_mps <= 30.0f))
    {
        state.tx.bullet_speed_mps = bullet_speed_mps;
    }
}

const VisionState_t *Vision_GetState(void)
{
    return &state;
}

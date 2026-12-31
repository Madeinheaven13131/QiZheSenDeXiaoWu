#include "omni/applications/chassis_cmd.h"

#include "omni/config.h"
#include "omni/drivers/et07.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* SC三档之间的分界点取相邻两个标准位置的中点。 */
#define SC_UP_MID    ((RC_MIN + RC_CENTER) / 2U)
#define SC_MID_DOWN  ((RC_CENTER + RC_MAX) / 2U)

static ChassisCommand cmd;
static uint32_t last_frame_count;
static bool remote_ok;
static bool sticks_centered;

/** 对归一化摇杆值应用指数曲线，降低中位附近的输出斜率。 */
static float ApplyCurve(float input)
{
    return ((1.0f - STICK_EXPO) * input)
           + (STICK_EXPO * input * input * input);
}

/** 将二维摇杆限制在单位圆内，同时保持原有指向。 */
static void LimitVector(float *x,
                        float *y)
{
    float magnitude2;
    float scale;

    magnitude2 = (*x * *x) + (*y * *y);
    if (magnitude2 > 1.0f)
    {
        scale = 1.0f / sqrtf(magnitude2);
        *x *= scale;
        *y *= scale;
    }
}

/** 把ET07原始通道值转换为去除中位死区后的-1.0～1.0。 */
static float Normalize(uint16_t raw)
{
    int32_t offset;
    int32_t deadband;
    int32_t positive_range;
    int32_t negative_range;

    offset = (int32_t)raw - (int32_t)RC_CENTER;
    deadband = (int32_t)RC_DEADBAND;

    if ((offset >= -deadband) && (offset <= deadband))
    {
        return 0.0f;
    }

    if (offset > deadband)
    {
        positive_range =
            (int32_t)RC_MAX
            - (int32_t)RC_CENTER
            - deadband;

        offset -= deadband;
        if (offset > positive_range)
        {
            offset = positive_range;
        }

        return (float)offset / (float)positive_range;
    }

    negative_range =
        (int32_t)RC_CENTER
        - (int32_t)RC_MIN
        - deadband;

    offset += deadband;
    if (offset < -negative_range)
    {
        offset = -negative_range;
    }

    return (float)offset / (float)negative_range;
}

/** SC上档为失能，中档为手动，下档为小陀螺。 */
static ChassisMode DecodeMode(uint16_t sc)
{
    if (sc < SC_UP_MID)
    {
        return CHASSIS_DISABLED;
    }
    if (sc < SC_MID_DOWN)
    {
        return CHASSIS_MANUAL;
    }
    return CHASSIS_SPIN;
}

/** 生成失能命令，并保留调用者指定的命令时间。 */
static void Disable(uint32_t now_ms)
{
    cmd.mode = CHASSIS_DISABLED;
    cmd.frame = CHASSIS_FRAME_BODY;
    cmd.enable = false;
    cmd.vx_mps = 0.0f;
    cmd.vy_mps = 0.0f;
    cmd.wz_radps = 0.0f;
    cmd.timestamp_ms = now_ms;
}

void ChassisCmd_Init(uint32_t now_ms)
{
    Disable(now_ms);
    cmd.sequence = 0U;
    last_frame_count = 0U;
    remote_ok = false;
    sticks_centered = false;
}

void ChassisCmd_Update(uint32_t now_ms)
{
    const ET07_Data_t *rc;
    ChassisMode mode;
    float vx;
    float vy;

    rc = ET07_GetData();

    /* 三项同时健康时，当前遥控数据才可以生成运动命令。 */
    remote_ok =
        (rc->online != 0U)
        && (rc->frame_lost == 0U)
        && (rc->failsafe == 0U);

    if (!remote_ok)
    {
        /* 只在状态发生变化时生成新失能命令，避免序号在空循环中快速增长。 */
        if (cmd.enable || (cmd.mode != CHASSIS_DISABLED))
        {
            Disable(now_ms);
            cmd.sequence++;
        }

        last_frame_count = rc->valid_frame_count;
        return;
    }

    /* 没有新遥控帧时保留上一条命令。 */
    if (rc->valid_frame_count == last_frame_count)
    {
        return;
    }
    last_frame_count = rc->valid_frame_count;

    mode = DecodeMode(rc->channel[ET07_CHANNEL_7]);
    vx = Normalize(rc->channel[ET07_CHANNEL_3]);
    /* ET07的CH4向左时数值减小，取反后统一为Y向左为正。 */
    vy = -Normalize(rc->channel[ET07_CHANNEL_4]);

    /* 解锁判断使用曲线处理前的真实摇杆行程。 */
    sticks_centered =
        (vx >= -ARM_NEUTRAL)
        && (vx <= ARM_NEUTRAL)
        && (vy >= -ARM_NEUTRAL)
        && (vy <= ARM_NEUTRAL);

    vx = ApplyCurve(vx);
    vy = ApplyCurve(vy);
    LimitVector(&vx, &vy);

    cmd.mode = mode;
    cmd.frame = ((mode == CHASSIS_SPIN) && (SPIN_FIELD_CTRL != 0U))
                ? CHASSIS_FRAME_FIELD
                : CHASSIS_FRAME_BODY;
    cmd.timestamp_ms = rc->last_update_ms;
    cmd.sequence++;

    if (mode == CHASSIS_DISABLED)
    {
        cmd.enable = false;
        cmd.vx_mps = 0.0f;
        cmd.vy_mps = 0.0f;
        cmd.wz_radps = 0.0f;
        return;
    }

    cmd.enable = true;
    cmd.vx_mps = vx * MAX_VX;
    cmd.vy_mps = vy * MAX_VY;
    cmd.wz_radps = (mode == CHASSIS_SPIN) ? SPIN_WZ : 0.0f;
}

const ChassisCommand *ChassisCmd_Get(void)
{
    return &cmd;
}

bool ChassisCmd_RemoteOk(void)
{
    return remote_ok;
}

bool ChassisCmd_SticksCentered(void)
{
    return sticks_centered;
}

#include "omni/algorithms/omni.h"

#include "omni/config.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define MPS_TO_RPM      \
    (GEAR_RATIO * 60.0f / (2.0f * 3.1415926f * WHEEL_R))
#define INV_SQRT2       (0.7071068f)

typedef enum
{
    OMNI_WHEEL_FL = 0,
    OMNI_WHEEL_FR,
    OMNI_WHEEL_RL,
    OMNI_WHEEL_RR
} OmniWheel;

void Omni_FieldToBody(float field_vx,
                      float field_vy,
                      float yaw,
                      float *body_vx,
                      float *body_vy)
{
    float sin_yaw;
    float cos_yaw;

    if ((body_vx == NULL) || (body_vy == NULL))
    {
        return;
    }

    sin_yaw = sinf(yaw);
    cos_yaw = cosf(yaw);

    /*
     * 地面速度乘以旋转矩阵R(-yaw)，得到当前车体坐标系下的速度。
     * 例如车头逆时针转过90度后，地面前方对应车体右方，即body_vy为负。
     */
    *body_vx = cos_yaw * field_vx + sin_yaw * field_vy;
    *body_vy = -sin_yaw * field_vx + cos_yaw * field_vy;
}

float Omni_GetWzLimit(float vx_mps,
                      float vy_mps)
{
    float max_rim_speed;
    float translation_rim_speed;
    float remaining_rim_speed;

    if ((MPS_TO_RPM <= 0.0f) || (ROT_R <= 0.0f))
    {
        return 0.0f;
    }

    max_rim_speed = RPM_MAX / MPS_TO_RPM;
    translation_rim_speed =
        (fabsf(vx_mps) + fabsf(vy_mps)) * INV_SQRT2;
    remaining_rim_speed = max_rim_speed - translation_rim_speed;

    if (remaining_rim_speed <= 0.0f)
    {
        return 0.0f;
    }
    return remaining_rim_speed / ROT_R;
}

/*
 * 按真实车头定义X向前、Y向左，四轮基础关系为：
 * FL=(+vx-vy)/sqrt(2)+wR，FR=(-vx-vy)/sqrt(2)+wR
 * RL=(+vx+vy)/sqrt(2)+wR，RR=(-vx+vy)/sqrt(2)+wR
 * 四轮旋转项同号，与旧比赛工程的1/2/3/4号轮解算一致。
 *
 * 平移符号已经直接写入解算公式，DRIVE_DIR_VX/VY/WZ用于实车最终调向。
 */
float Omni_Calc(float vx_mps,
                float vy_mps,
                float wz_radps,
                float rpm[OMNI_WHEEL_NUM])
{
    float vx;
    float vy;
    float wz;
    float max_rpm;
    float value;
    float scale;
    uint8_t i;

    vx = vx_mps * DRIVE_DIR_VX * INV_SQRT2;
    vy = vy_mps * DRIVE_DIR_VY * INV_SQRT2;
    wz = wz_radps * DRIVE_DIR_WZ * ROT_R;

    rpm[OMNI_WHEEL_FL] = ( vx - vy + wz) * MPS_TO_RPM;
    rpm[OMNI_WHEEL_FR] = (-vx - vy + wz) * MPS_TO_RPM;
    rpm[OMNI_WHEEL_RL] = ( vx + vy + wz) * MPS_TO_RPM;
    rpm[OMNI_WHEEL_RR] = (-vx + vy + wz) * MPS_TO_RPM;

    max_rpm = 0.0f;
    for (i = 0U; i < OMNI_WHEEL_NUM; i++)
    {
        value = (rpm[i] >= 0.0f) ? rpm[i] : -rpm[i];
        if (value > max_rpm)
        {
            max_rpm = value;
        }
    }

    scale = 1.0f;
    if (max_rpm > RPM_MAX)
    {
        scale = RPM_MAX / max_rpm;
        for (i = 0U; i < OMNI_WHEEL_NUM; i++)
        {
            rpm[i] *= scale;
        }
    }

    return scale;
}

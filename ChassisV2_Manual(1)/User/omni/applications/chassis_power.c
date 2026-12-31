#include "omni/applications/chassis_power.h"

#include "omni/config.h"

#include <stddef.h>
#include <string.h>

#define POWER_EPSILON  (0.0001f)

static ChassisPowerState_t power_state;

static float AbsFloat(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float Clamp01(float value)
{
    if (value < 0.0f)
    {
        return 0.0f;
    }
    if (value > 1.0f)
    {
        return 1.0f;
    }
    return value;
}

/**
 * 旧步兵功率分配使用的M3508经验模型。
 * current_raw是C620电流命令原始值，speed_rpm是电机转子转速；负功率按回馈处理，
 * 在四轮总输入功率中记为0。
 */
static float EstimatePower(float current_raw,
                           float speed_rpm)
{
    float power;

    power = CHASSIS_POWER_MODEL_CURRENT_SQ * current_raw * current_raw
            + CHASSIS_POWER_MODEL_TORQUE * current_raw * speed_rpm
            + CHASSIS_POWER_MODEL_SPEED_SQ * speed_rpm * speed_rpm
            + CHASSIS_POWER_MODEL_IDLE_W;

    return (power > 0.0f) ? power : 0.0f;
}

/**
 * 对同向驱动电流求0~原命令之间的解。
 * 同向驱动时功率随电流比例单调增加，因此固定次数二分能够避开旧实现中的负判别式、
 * 除零和错误根选择问题。固定循环次数也使500 Hz控制周期的运行时间保持确定。
 */
static int16_t SolveCurrent(int16_t requested_current,
                            float speed_rpm,
                            float target_power_w)
{
    float low = 0.0f;
    float high = 1.0f;
    float middle;
    float zero_power;
    float requested_power;
    float solved_current;
    uint8_t i;

    zero_power = EstimatePower(0.0f, speed_rpm);
    requested_power = EstimatePower((float)requested_current, speed_rpm);

    if (target_power_w >= requested_power)
    {
        return requested_current;
    }
    if (target_power_w <= zero_power)
    {
        return 0;
    }

    for (i = 0U; i < CHASSIS_POWER_SOLVE_ITERATIONS; i++)
    {
        middle = (low + high) * 0.5f;
        if (EstimatePower((float)requested_current * middle,
                          speed_rpm) <= target_power_w)
        {
            low = middle;
        }
        else
        {
            high = middle;
        }
    }

    solved_current = (float)requested_current * low;
    return (int16_t)solved_current;
}

void ChassisPower_Init(void)
{
    memset(&power_state, 0, sizeof(power_state));
    power_state.enabled = CHASSIS_POWER_LIMIT_ENABLE;
    power_state.referee_enforcement_enabled =
        (REFEREE_ENFORCEMENT_ENABLE != 0U) ? 1U : 0U;
    power_state.source = CHASSIS_POWER_SOURCE_FALLBACK;
    power_state.base_limit_w = CHASSIS_POWER_FALLBACK_W;
    power_state.allowed_power_w = CHASSIS_POWER_FALLBACK_W;
    power_state.buffer_scale = 1.0f;
    power_state.current_scale = 1.0f;
}

void ChassisPower_UpdateBudget(const RefereeData_t *referee,
                               const SupercapState_t *supercap,
                               uint8_t supercap_requested)
{
    float buffer_ratio;

    power_state.enabled = CHASSIS_POWER_LIMIT_ENABLE;
    power_state.referee_enforcement_enabled =
        (REFEREE_ENFORCEMENT_ENABLE != 0U) ? 1U : 0U;
    power_state.supercap_requested =
        (supercap_requested != 0U) ? 1U : 0U;

    power_state.supercap_available = 0U;
    power_state.supercap_applied = 0U;
    power_state.supercap_extra_power_w = 0.0f;
    power_state.referee_online = 0U;
    power_state.referee_status_valid = 0U;
    power_state.referee_buffer_valid = 0U;
    power_state.buffer_j = 0U;
    power_state.buffer_scale = 1.0f;
    power_state.source = CHASSIS_POWER_SOURCE_FALLBACK;
    power_state.base_limit_w = CHASSIS_POWER_FALLBACK_W;

    if (referee != NULL)
    {
        power_state.referee_online = referee->online;
        power_state.referee_status_valid =
            (uint8_t)((referee->online != 0U)
                      && (referee->status_valid != 0U));
        power_state.referee_buffer_valid =
            (uint8_t)((referee->online != 0U)
                      && (referee->buffer_valid != 0U));

        if ((power_state.referee_enforcement_enabled != 0U)
            && (power_state.referee_status_valid != 0U)
            && (referee->power_limit_w > 0U))
        {
            power_state.source = CHASSIS_POWER_SOURCE_REFEREE;
            power_state.base_limit_w = (float)referee->power_limit_w;
        }

        if (power_state.referee_buffer_valid != 0U)
        {
            power_state.buffer_j = referee->buffer_j;
        }
    }

    if ((SUPERCAP_ENABLE != 0U)
        && (supercap != NULL)
        && (supercap->available != 0U))
    {
        power_state.supercap_available = 1U;
        if ((power_state.supercap_requested != 0U)
            && (supercap->available_power_w > 0.0f))
        {
            power_state.supercap_applied = 1U;
            power_state.supercap_extra_power_w =
                supercap->available_power_w;
        }
    }

    /*
     * 缓冲能量充足时直接采用基础功率预算。低于警戒值后线性收紧，在临界值处达到
     * 最小比例。最低功率下限保证模型中的四轮静态损耗不会让预算成为无意义的负余量。
     */
    if ((power_state.source == CHASSIS_POWER_SOURCE_REFEREE)
        && (power_state.referee_buffer_valid != 0U)
        && ((float)power_state.buffer_j < CHASSIS_POWER_BUFFER_WARN_J))
    {
        if ((float)power_state.buffer_j <= CHASSIS_POWER_BUFFER_CRITICAL_J)
        {
            power_state.buffer_scale = CHASSIS_POWER_BUFFER_MIN_SCALE;
        }
        else
        {
            buffer_ratio =
                ((float)power_state.buffer_j
                 - CHASSIS_POWER_BUFFER_CRITICAL_J)
                / (CHASSIS_POWER_BUFFER_WARN_J
                   - CHASSIS_POWER_BUFFER_CRITICAL_J);
            power_state.buffer_scale =
                CHASSIS_POWER_BUFFER_MIN_SCALE
                + (1.0f - CHASSIS_POWER_BUFFER_MIN_SCALE)
                  * Clamp01(buffer_ratio);
        }
    }

    power_state.allowed_power_w =
        power_state.base_limit_w * power_state.buffer_scale;
    if ((power_state.allowed_power_w < CHASSIS_POWER_MIN_W)
        && (power_state.base_limit_w >= CHASSIS_POWER_MIN_W))
    {
        power_state.allowed_power_w = CHASSIS_POWER_MIN_W;
    }

    /* 操作手请求有效时，把控制器当前上报的可用功率加入基础预算。 */
    power_state.allowed_power_w += power_state.supercap_extra_power_w;
}

void ChassisPower_Stop(void)
{
    uint8_t i;

    power_state.active = 0U;
    power_state.over_budget = 0U;
    power_state.estimated_before_w = 0.0f;
    power_state.estimated_after_w = 0.0f;
    power_state.current_scale = 1.0f;

    for (i = 0U; i < CHASSIS_POWER_WHEEL_NUM; i++)
    {
        power_state.wheel_power_before_w[i] = 0.0f;
        power_state.wheel_power_after_w[i] = 0.0f;
        power_state.current_before[i] = 0;
        power_state.current_after[i] = 0;
    }
}

void ChassisPower_Apply(const float target_rpm[CHASSIS_POWER_WHEEL_NUM],
                        const float feedback_rpm[CHASSIS_POWER_WHEEL_NUM],
                        int16_t current_raw[CHASSIS_POWER_WHEEL_NUM])
{
    float minimum_power[CHASSIS_POWER_WHEEL_NUM];
    float variable_power[CHASSIS_POWER_WHEEL_NUM];
    float speed_error[CHASSIS_POWER_WHEEL_NUM];
    uint8_t distributable[CHASSIS_POWER_WHEEL_NUM];
    float minimum_total = 0.0f;
    float variable_total = 0.0f;
    float error_total = 0.0f;
    float available_variable;
    float error_confidence;
    float proportional_weight;
    float error_weight;
    float weight;
    float target_power;
    float current_before_sum = 0.0f;
    float current_after_sum = 0.0f;
    uint8_t i;

    if ((target_rpm == NULL)
        || (feedback_rpm == NULL)
        || (current_raw == NULL))
    {
        ChassisPower_Stop();
        return;
    }

    power_state.update_count++;
    power_state.active = 0U;
    power_state.estimated_before_w = 0.0f;

    for (i = 0U; i < CHASSIS_POWER_WHEEL_NUM; i++)
    {
        power_state.current_before[i] = current_raw[i];
        power_state.current_after[i] = current_raw[i];
        power_state.wheel_power_before_w[i] =
            EstimatePower((float)current_raw[i], feedback_rpm[i]);
        power_state.estimated_before_w +=
            power_state.wheel_power_before_w[i];
        current_before_sum += AbsFloat((float)current_raw[i]);

        minimum_power[i] = power_state.wheel_power_before_w[i];
        variable_power[i] = 0.0f;
        speed_error[i] = AbsFloat(target_rpm[i] - feedback_rpm[i]);
        distributable[i] = 0U;

        /*
         * 电流与转速同向表示驱动功率。反向电流承担制动，保持原命令能够维持松杆减速、
         * 换向和安全停车能力；其正功率估算值作为不可分配部分先占用预算。
         */
        if ((current_raw[i] != 0)
            && ((float)current_raw[i] * feedback_rpm[i] >= 0.0f))
        {
            distributable[i] = 1U;
            minimum_power[i] = EstimatePower(0.0f, feedback_rpm[i]);
            variable_power[i] =
                power_state.wheel_power_before_w[i] - minimum_power[i];
            if (variable_power[i] < 0.0f)
            {
                variable_power[i] = 0.0f;
            }

            minimum_total += minimum_power[i];
            variable_total += variable_power[i];
            error_total += speed_error[i];
        }
        else
        {
            minimum_total += power_state.wheel_power_before_w[i];
        }
    }

    power_state.over_budget =
        (power_state.estimated_before_w
         > power_state.allowed_power_w + POWER_EPSILON) ? 1U : 0U;

    if ((power_state.enabled != 0U)
        && (power_state.over_budget != 0U)
        && (variable_total > POWER_EPSILON))
    {
        available_variable = power_state.allowed_power_w - minimum_total;
        if (available_variable < 0.0f)
        {
            available_variable = 0.0f;
        }

        if (error_total >= CHASSIS_POWER_ERROR_FULL_RPM)
        {
            error_confidence = 1.0f;
        }
        else if (error_total > CHASSIS_POWER_ERROR_PROP_RPM)
        {
            error_confidence =
                (error_total - CHASSIS_POWER_ERROR_PROP_RPM)
                / (CHASSIS_POWER_ERROR_FULL_RPM
                   - CHASSIS_POWER_ERROR_PROP_RPM);
        }
        else
        {
            error_confidence = 0.0f;
        }

        for (i = 0U; i < CHASSIS_POWER_WHEEL_NUM; i++)
        {
            if (distributable[i] == 0U)
            {
                continue;
            }

            proportional_weight = variable_power[i] / variable_total;
            error_weight = (error_total > POWER_EPSILON)
                           ? speed_error[i] / error_total
                           : proportional_weight;
            weight = error_confidence * error_weight
                     + (1.0f - error_confidence) * proportional_weight;
            target_power = minimum_power[i] + available_variable * weight;

            current_raw[i] = SolveCurrent(power_state.current_before[i],
                                          feedback_rpm[i],
                                          target_power);
            power_state.current_after[i] = current_raw[i];
            if (current_raw[i] != power_state.current_before[i])
            {
                power_state.active = 1U;
            }
        }
    }

    power_state.estimated_after_w = 0.0f;
    for (i = 0U; i < CHASSIS_POWER_WHEEL_NUM; i++)
    {
        power_state.current_after[i] = current_raw[i];
        power_state.wheel_power_after_w[i] =
            EstimatePower((float)current_raw[i], feedback_rpm[i]);
        power_state.estimated_after_w +=
            power_state.wheel_power_after_w[i];
        current_after_sum += AbsFloat((float)current_raw[i]);
    }

    power_state.current_scale =
        (current_before_sum > POWER_EPSILON)
        ? Clamp01(current_after_sum / current_before_sum)
        : 1.0f;

    if (power_state.active != 0U)
    {
        power_state.limit_count++;
    }
}

const ChassisPowerState_t *ChassisPower_GetState(void)
{
    return &power_state;
}

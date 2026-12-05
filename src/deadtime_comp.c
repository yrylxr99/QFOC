#include "deadtime_comp.h"
#include <stdint.h>
#include <stddef.h>

/* ============================================================
 * 死区补偿配置
 * ============================================================ */

/* PWM实际开关频率 */
#define DT_PWM_FREQ           20000.0f

/* IR2104典型死区时间，作为初始标定参考 */
#define DT_EFFECTIVE          520.0e-9f

/* 初始补偿强度 */
#define DT_INITIAL_STRENGTH   0.80f

/* 零电流附近线性软切换范围 */
#define DT_CURRENT_THRESHOLD  0.090f

/* 补偿方向，根据实际电流和PWM极性确认 */
#define DT_COMP_POLARITY      (1.0f)

/* ============================================================
 * 内部状态
 * ============================================================ */

static uint8_t dt_enable = 0U;

static float dt_strength = DT_INITIAL_STRENGTH;

/* ============================================================
 * 辅助函数
 * ============================================================ */

static float ClampDuty(float duty)
{
    if (duty > 1.0f)
        return 1.0f;

    if (duty < 0.0f)
        return 0.0f;

    return duty;
}

/**
 * @brief 获取电流方向补偿系数
 *
 * I >=  threshold : +1
 * I <= -threshold : -1
 *
 * 零点附近线性过渡，避免补偿突变
 */
static float GetCompFactor(float current)
{
    if (current >= DT_CURRENT_THRESHOLD)
    {
        return 1.0f;
    }

    if (current <= -DT_CURRENT_THRESHOLD)
    {
        return -1.0f;
    }

    return current / DT_CURRENT_THRESHOLD;
}

/* ============================================================
 * 初始化
 * ============================================================ */

void DeadtimeComp_Init(void)
{
    dt_enable = 0U;

    dt_strength = DT_INITIAL_STRENGTH;
}

/* ============================================================
 * 使能控制
 * ============================================================ */

void DeadtimeComp_Enable(uint8_t enable)
{
    dt_enable = enable ? 1U : 0U;
}

/* ============================================================
 * 补偿强度设置
 * ============================================================ */

void DeadtimeComp_SetStrength(float strength)
{
    if (strength < 0.0f)
        strength = 0.0f;

    if (strength > 1.0f)
        strength = 1.0f;

    dt_strength = strength;
}

/* ============================================================
 * 三相死区补偿
 * ============================================================ */

void DeadtimeComp_Update(
    float iu,
    float iv,
    float iw,
    float *duty_u,
    float *duty_v,
    float *duty_w)
{
    float deadtime_duty;

    float comp_u;
    float comp_v;
    float comp_w;

    if (!dt_enable)
        return;

    if (duty_u == NULL ||
        duty_v == NULL ||
        duty_w == NULL)
    {
        return;
    }

    /* 基础补偿占空比 */
    deadtime_duty =
        DT_EFFECTIVE *
        DT_PWM_FREQ *
        dt_strength *
        DT_COMP_POLARITY;

    /* 根据电流方向计算补偿量 */
    comp_u = GetCompFactor(iu) * deadtime_duty;
    comp_v = GetCompFactor(iv) * deadtime_duty;
    comp_w = GetCompFactor(iw) * deadtime_duty;

    /* 应用补偿 */
    *duty_u = ClampDuty(*duty_u + comp_u);
    *duty_v = ClampDuty(*duty_v + comp_v);
    *duty_w = ClampDuty(*duty_w + comp_w);
}



/*
 * ============================================================
 * File        : speed_controller.c
 * Description : FOC Speed Controller
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * Version     : 3.0.0
 *
 * 功能：
 * 1. 1kHz速度闭环
 * 2. 多段PI参数线性插值
 * 3. 相邻角度增量累计测速
 * 4. 自适应测速窗口
 * 5. 快速扰动响应
 * 6. PI参数平滑过渡
 * 7. 独立积分限幅
 * 8. 条件积分抗饱和
 * 9. 分段Iq输出限幅
 *
 * ============================================================
 */

#include "speed_controller.h"
#include "motor.h"
#include "foc_controller.h"
#include "foc_math.h"

#include <stdint.h>
#include <math.h>


/* ============================================================
 * 1. 基本配置
 * ============================================================ */

/* 速度环频率：1kHz */
#define SPEED_LOOP_DT               0.001f

/* 保持已经验证正确的速度方向 */
#define SPEED_DIRECTION             (-1.0f)

/* 数学常量 */
#define SPEED_PI                    3.14159265359f
#define SPEED_TWO_PI                6.28318530718f


/* ============================================================
 * 2. 测速配置
 * ============================================================ */

/* 最大测速窗口：60ms */
#define SPEED_MAX_WINDOW            60U

/* 每个元素保存1ms角度增量 */
#define SPEED_HISTORY_SIZE          SPEED_MAX_WINDOW


/* ============================================================
 * 3. PI参数平滑配置
 *
 * 1kHz更新
 * alpha = 0.02
 *
 * 等效时间常数约50ms
 * ============================================================ */

#define SPEED_GAIN_ALPHA            0.02f


/* ============================================================
 * 4. 快速扰动检测
 *
 * 电机受到外部强行转动时：
 * 自动缩短测速窗口，提高响应速度。
 * ============================================================ */

/* 快速测速窗口：10ms */
#define SPEED_FAST_WINDOW           10U

/* 进入快速模式的速度误差 */
#define SPEED_FAST_ENTER_ERROR      0.50f

/* 退出快速模式的速度误差 */
#define SPEED_FAST_EXIT_ERROR       0.20f

/*
 * 连续满足退出条件60ms，
 * 再恢复正常测速窗口。
 *
 * 避免过早恢复长窗口，
 * 重新引入之前的扰动数据。
 */
#define SPEED_FAST_EXIT_COUNT       60U


/* ============================================================
 * 5. 一阶低通滤波参数
 *
 * 正常模式：tau = 10ms
 * 快速模式：tau = 5ms
 * ============================================================ */

#define SPEED_FILTER_ALPHA_NORMAL   0.0951626f

#define SPEED_FILTER_ALPHA_FAST     0.1812692f


/* ============================================================
 * 6. 分段PI参数结构体
 * ============================================================ */

typedef struct
{
    /* 目标机械速度 rad/s */
    float speed;

    /* PI参数 */
    float kp;
    float ki;

    /* Iq输出限幅 A */
    float iq_limit;

    /* 积分限幅 A */
    float integral_limit;

    /* 测速窗口 ms */
    float window_ms;

} SpeedParam_t;


/* ============================================================
 * 7. 速度参数表
 *
 * 这是整个速度环最重要的调参区域。
 *
 * 参数说明：
 *
 * speed          目标速度 rad/s
 * kp             比例系数
 * ki             积分系数
 * iq_limit       最大Iq参考值 A
 * integral_limit 最大积分值 A
 * window_ms      测速窗口 ms
 *
 * 注意：
 * 必须按照speed从小到大排列。
 *
 * ============================================================ */

static const SpeedParam_t speed_param_table[] =
{
    /* speed     Kp       Ki       Iq限幅   积分限幅   窗口 */

    { 0.05f,   0.020f,  0.600f,  0.20f,   0.20f,   50.0f },

    { 0.10f,   0.015f,  0.100f,  0.20f,   0.20f,    50.0f },

    { 0.15f,   0.010f,  0.060f,  0.20f,   0.20f,    40.0f },

    { 0.30f,   0.010f,  0.050f,  0.25f,   0.25f,    30.0f },

    { 0.80f,   0.010f,  0.050f,  0.50f,   0.50f,    15.0f },

    { 3.00f,   0.008f,  0.080f,  1.00f,   1.00f,     5.0f }
};


#define SPEED_PARAM_COUNT \
    (sizeof(speed_param_table) / sizeof(speed_param_table[0]))


/* ============================================================
 * 8. 速度环内部状态
 * ============================================================ */

/* 当前目标参数 */
static SpeedParam_t speed_target_param;

/* 当前平滑后的实际参数 */
static SpeedParam_t speed_active_param;

/* PI控制器 */
static PI_Controller_t speed_pi;


/* ============================================================
 * 9. 速度反馈状态
 * ============================================================ */

/* 目标速度 */
static volatile float target_speed_rad_s = 0.0f;

/* 原始窗口测速 */
static volatile float speed_raw_rad_s = 0.0f;

/* 快速测速 */
static volatile float speed_fast_rad_s = 0.0f;

/* 滤波后的速度 */
static volatile float actual_speed_rad_s = 0.0f;

/* 速度误差 */
static volatile float speed_error_rad_s = 0.0f;

/* Iq参考输出 */
static volatile float iq_ref_output = 0.0f;

/* 滤波器初始化标志 */
static uint8_t speed_filter_initialized = 0U;


/* ============================================================
 * 10. 角度增量历史缓存
 * ============================================================ */

/*
 * 保存相邻1ms之间的机械角度变化量。
 *
 * 不直接保存单圈角度，
 * 也不无限累计浮点角度。
 */
static float delta_history[SPEED_HISTORY_SIZE];

/* 下一个写入位置 */
static uint16_t delta_history_index = 0U;

/* 当前有效数据数量 */
static uint16_t delta_history_count = 0U;

/* 上一次机械角度 */
static float last_mechanical_angle = 0.0f;

/* 角度初始化标志 */
static uint8_t angle_initialized = 0U;

/* 当前测速窗口 */
static uint8_t speed_window_count = SPEED_MAX_WINDOW;


/* ============================================================
 * 11. 快速扰动模式
 * ============================================================ */

static uint8_t speed_fast_mode = 0U;

static uint16_t speed_fast_exit_count = 0U;


/* ============================================================
 * 12. 基础限幅
 * ============================================================ */

static float Speed_Clamp(float value,
                         float min_value,
                         float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }

    if (value < min_value)
    {
        return min_value;
    }

    return value;
}


/* ============================================================
 * 13. 线性插值
 *
 * result = a + (b - a) * ratio
 * ============================================================ */

static float Speed_Lerp(float a,
                        float b,
                        float ratio)
{
    return a + (b - a) * ratio;
}


/* ============================================================
 * 14. 角度跨越处理
 *
 * 相邻角度差限制到 -PI ~ PI。
 *
 * 例如：
 *
 * 359° -> 1°
 *
 * 原始差值：-358°
 * 修正差值：+2°
 *
 * ============================================================ */

static float Speed_WrapError(float error)
{
    if (error > SPEED_PI)
    {
        error -= SPEED_TWO_PI;
    }
    else if (error < -SPEED_PI)
    {
        error += SPEED_TWO_PI;
    }

    return error;
}


/* ============================================================
 * 15. 根据目标速度计算PI参数
 *
 * 使用相邻两个参数节点进行线性插值。
 *
 * 不直接根据实际速度切换PI，
 * 防止外部扰动造成参数反复变化。
 *
 * ============================================================ */

static void Speed_CalcTargetParam(
    float target_speed,
    SpeedParam_t *result)
{
    uint16_t i;

    float speed;
    float ratio;

    const SpeedParam_t *left;
    const SpeedParam_t *right;

    /* 正反转共用同一套PI参数 */
    speed = fabsf(target_speed);

    /* 小于最低速度节点 */
    if (speed <= speed_param_table[0].speed)
    {
        *result = speed_param_table[0];
        result->speed = speed;

        return;
    }

    /* 大于最高速度节点 */
    if (speed >=
        speed_param_table[SPEED_PARAM_COUNT - 1U].speed)
    {
        *result =
            speed_param_table[SPEED_PARAM_COUNT - 1U];

        result->speed = speed;

        return;
    }

    /* 查找目标速度所在的两个参数节点 */
    for (i = 0U; i < SPEED_PARAM_COUNT - 1U; i++)
    {
        left = &speed_param_table[i];

        right = &speed_param_table[i + 1U];

        if (speed >= left->speed &&
            speed <= right->speed)
        {
            ratio =
                (speed - left->speed) /
                (right->speed - left->speed);

            result->speed = speed;

            /* Kp插值 */
            result->kp = Speed_Lerp(
                left->kp,
                right->kp,
                ratio
            );

            /* Ki插值 */
            result->ki = Speed_Lerp(
                left->ki,
                right->ki,
                ratio
            );

            /* Iq限幅插值 */
            result->iq_limit = Speed_Lerp(
                left->iq_limit,
                right->iq_limit,
                ratio
            );

            /* 积分限幅插值 */
            result->integral_limit = Speed_Lerp(
                left->integral_limit,
                right->integral_limit,
                ratio
            );

            /* 测速窗口插值 */
            result->window_ms = Speed_Lerp(
                left->window_ms,
                right->window_ms,
                ratio
            );

            return;
        }
    }

    /* 默认保护 */
    *result = speed_param_table[0];
}


/* ============================================================
 * 16. 更新当前实际PI参数
 *
 * Kp/Ki平滑过渡；
 * 限幅减小时立即生效；
 * 限幅增大时平滑过渡。
 *
 * ============================================================ */

static void Speed_UpdatePIParam(float target_speed)
{
    /* 计算目标参数 */
    Speed_CalcTargetParam(
        target_speed,
        &speed_target_param
    );

    /* Kp平滑过渡 */
    speed_active_param.kp +=
        SPEED_GAIN_ALPHA *
        (speed_target_param.kp -
         speed_active_param.kp);

    /* Ki平滑过渡 */
    speed_active_param.ki +=
        SPEED_GAIN_ALPHA *
        (speed_target_param.ki -
         speed_active_param.ki);

    /* ========================================================
     * Iq限幅管理
     * ======================================================== */

    if (speed_target_param.iq_limit <
        speed_active_param.iq_limit)
    {
        speed_active_param.iq_limit =
            speed_target_param.iq_limit;
    }
    else
    {
        speed_active_param.iq_limit +=
            SPEED_GAIN_ALPHA *
            (speed_target_param.iq_limit -
             speed_active_param.iq_limit);
    }

    /* ========================================================
     * 积分限幅管理
     * ======================================================== */

    if (speed_target_param.integral_limit <
        speed_active_param.integral_limit)
    {
        speed_active_param.integral_limit =
            speed_target_param.integral_limit;
    }
    else
    {
        speed_active_param.integral_limit +=
            SPEED_GAIN_ALPHA *
            (speed_target_param.integral_limit -
             speed_active_param.integral_limit);
    }

    /* 测速窗口平滑过渡 */
    speed_active_param.window_ms +=
        SPEED_GAIN_ALPHA *
        (speed_target_param.window_ms -
         speed_active_param.window_ms);

    /* 更新当前速度节点 */
    speed_active_param.speed =
        speed_target_param.speed;

    /* 同步PI结构体 */
    speed_pi.kp =
        speed_active_param.kp;

    speed_pi.ki =
        speed_active_param.ki;

    speed_pi.output_max =
        speed_active_param.iq_limit;

    speed_pi.output_min =
        -speed_active_param.iq_limit;

    /* 防止历史积分超过新的积分限幅 */
    speed_pi.integral = Speed_Clamp(
        speed_pi.integral,
        -speed_active_param.integral_limit,
         speed_active_param.integral_limit
    );
}


/* ============================================================
 * 17. 保存机械角度增量
 *
 * 每1ms调用一次。
 *
 * ============================================================ */

static uint8_t Speed_PushAngle(float mechanical_angle)
{
    float delta_angle;

    /* 首次读取机械角度 */
    if (!angle_initialized)
    {
        last_mechanical_angle =
            mechanical_angle;

        angle_initialized = 1U;

        return 0U;
    }

    /* 相邻机械角度差 */
    delta_angle =
        mechanical_angle -
        last_mechanical_angle;

    /* 处理0/2PI跨越 */
    delta_angle =
        Speed_WrapError(delta_angle);

    /* 统一速度方向 */
    delta_angle *= SPEED_DIRECTION;

    /* 更新上一次角度 */
    last_mechanical_angle =
        mechanical_angle;

    /* 保存角度增量 */
    delta_history[delta_history_index] =
        delta_angle;

    /* 更新有效数量 */
    if (delta_history_count <
        SPEED_HISTORY_SIZE)
    {
        delta_history_count++;
    }

    /* 更新环形缓存索引 */
    delta_history_index++;

    if (delta_history_index >=
        SPEED_HISTORY_SIZE)
    {
        delta_history_index = 0U;
    }

    return 1U;
}


/* ============================================================
 * 18. 计算指定窗口内的平均速度
 *
 * 累计最近N次角度变化量：
 *
 * omega = sum(delta_angle) / (N * dt)
 *
 * 避免整个窗口跨越半圈造成方向误判。
 *
 * ============================================================ */

static float Speed_CalcWindowSpeed(uint16_t window)
{
    uint16_t i;
    uint16_t index;

    float delta_sum = 0.0f;
    float window_dt;

    if (window == 0U ||
        window > SPEED_HISTORY_SIZE)
    {
        return 0.0f;
    }

    if (delta_history_count < window)
    {
        return 0.0f;
    }

    /* 从最近一次写入位置开始 */
    index = delta_history_index;

    for (i = 0U; i < window; i++)
    {
        if (index == 0U)
        {
            index = SPEED_HISTORY_SIZE;
        }

        index--;

        delta_sum += delta_history[index];
    }

    /* 窗口实际时间 */
    window_dt =
        (float)window * SPEED_LOOP_DT;

    return delta_sum / window_dt;
}


/* ============================================================
 * 19. 快速扰动模式更新
 *
 * 只改变测速窗口及滤波参数。
 *
 * 不改变由目标速度决定的PI参数。
 *
 * ============================================================ */

static void Speed_UpdateFastMode(float target_speed)
{
    float fast_error;

    if (delta_history_count <
        SPEED_FAST_WINDOW)
    {
        return;
    }

    /* 计算10ms快速测速 */
    speed_fast_rad_s =
        Speed_CalcWindowSpeed(
            SPEED_FAST_WINDOW
        );

    /* 与目标速度比较 */
    fast_error = fabsf(
        target_speed -
        speed_fast_rad_s
    );

    /* 尚未进入快速模式 */
    if (!speed_fast_mode)
    {
        if (fast_error >
            SPEED_FAST_ENTER_ERROR)
        {
            speed_fast_mode = 1U;

            speed_fast_exit_count = 0U;
        }
    }
    else
    {
        /* 已经进入快速模式 */
        if (fast_error <
            SPEED_FAST_EXIT_ERROR)
        {
            if (speed_fast_exit_count <
                SPEED_FAST_EXIT_COUNT)
            {
                speed_fast_exit_count++;
            }

            /* 连续稳定60ms后退出 */
            if (speed_fast_exit_count >=
                SPEED_FAST_EXIT_COUNT)
            {
                speed_fast_mode = 0U;

                speed_fast_exit_count = 0U;
            }
        }
        else
        {
            speed_fast_exit_count = 0U;
        }
    }
}


/* ============================================================
 * 20. 速度环专用PI
 *
 * 1. 比例计算
 * 2. 候选积分
 * 3. 独立积分限幅
 * 4. 条件积分抗饱和
 * 5. Iq输出限幅
 *
 * 不修改通用PI_Update，
 * 不影响FOC电流环。
 *
 * ============================================================ */

static float Speed_PI_Update(float error)
{
    float proportional;

    float integral_new;

    float integral_delta;

    float output_old;
    float output_new;

    float integral_limit;
    float iq_limit;

    integral_limit =
        speed_active_param.integral_limit;

    iq_limit =
        speed_active_param.iq_limit;

    /* ========================================================
     * 1. 比例项
     * ======================================================== */

    proportional =
        speed_pi.kp * error;

    /* ========================================================
     * 2. 当前未限幅输出
     * ======================================================== */

    output_old =
        proportional +
        speed_pi.integral;

    /* ========================================================
     * 3. 候选积分
     * ======================================================== */

    integral_new =
        speed_pi.integral +
        speed_pi.ki *
        error *
        SPEED_LOOP_DT;

    /* ========================================================
     * 4. 独立积分限幅
     * ======================================================== */

    integral_new = Speed_Clamp(
        integral_new,
        -integral_limit,
         integral_limit
    );

    /* 本次积分的实际变化量 */
    integral_delta =
        integral_new -
        speed_pi.integral;

    /* 候选输出 */
    output_new =
        proportional +
        integral_new;

    /* ========================================================
     * 5. 条件积分抗饱和
     *
     * 如果当前已经饱和：
     * 只允许积分向解除饱和的方向变化。
     *
     * 如果尚未饱和：
     * 允许积分增长到输出边界。
     * ======================================================== */

    if (output_old >= iq_limit)
    {
        /* 正向饱和，只允许减小积分 */
        if (integral_delta < 0.0f)
        {
            speed_pi.integral =
                integral_new;
        }
    }
    else if (output_old <= -iq_limit)
    {
        /* 负向饱和，只允许增大积分 */
        if (integral_delta > 0.0f)
        {
            speed_pi.integral =
                integral_new;
        }
    }
    else
    {
        /* 当前未饱和 */

        if (output_new > iq_limit)
        {
            integral_new =
                iq_limit - proportional;
        }
        else if (output_new < -iq_limit)
        {
            integral_new =
                -iq_limit - proportional;
        }

        speed_pi.integral = Speed_Clamp(
            integral_new,
            -integral_limit,
             integral_limit
        );
    }

    /* ========================================================
     * 6. 最终输出
     * ======================================================== */

    output_new =
        proportional +
        speed_pi.integral;

    return Speed_Clamp(
        output_new,
        -iq_limit,
         iq_limit
    );
}


/* ============================================================
 * 21. 清空速度控制器内部状态
 *
 * 不清除目标速度。
 *
 * ============================================================ */

static void SpeedController_ClearState(void)
{
    speed_raw_rad_s = 0.0f;

    speed_fast_rad_s = 0.0f;

    actual_speed_rad_s = 0.0f;

    speed_error_rad_s = 0.0f;

    iq_ref_output = 0.0f;

    /* 清空历史角度增量状态 */
    delta_history_index = 0U;

    delta_history_count = 0U;

    /* 清空角度状态 */
    last_mechanical_angle = 0.0f;

    angle_initialized = 0U;

    /* 清空滤波状态 */
    speed_filter_initialized = 0U;

    /* 清空快速模式 */
    speed_fast_mode = 0U;

    speed_fast_exit_count = 0U;

    /* 恢复默认参数 */
    speed_target_param =
        speed_param_table[0];

    speed_active_param =
        speed_param_table[0];

    speed_window_count =
        (uint8_t)speed_active_param.window_ms;

    /* 初始化PI并清空积分 */
    PI_Init(
        &speed_pi,
        speed_active_param.kp,
        speed_active_param.ki,
        -speed_active_param.iq_limit,
         speed_active_param.iq_limit
    );
}


/* ============================================================
 * 22. 初始化
 * ============================================================ */

void SpeedController_Init(void)
{
    target_speed_rad_s = 0.0f;

    SpeedController_ClearState();

    FOC_SetCurrentRef(
        0.0f,
        0.0f
    );
}


/* ============================================================
 * 23. 复位
 *
 * 建议在电机停止状态下调用。
 *
 * ============================================================ */

void SpeedController_Reset(void)
{
    target_speed_rad_s = 0.0f;

    SpeedController_ClearState();

    FOC_SetCurrentRef(
        0.0f,
        0.0f
    );
}


/* ============================================================
 * 24. 设置目标机械速度
 *
 * 单位：rad/s
 *
 * ============================================================ */

void SpeedController_SetTargetRadS(float speed_rad_s)
{
    /* 防止NaN或Inf */
    if (!isfinite(speed_rad_s))
    {
        speed_rad_s = 0.0f;
    }

    target_speed_rad_s =
        speed_rad_s;
}


/* ============================================================
 * 25. 速度环更新
 *
 * 调用频率：1kHz
 *
 * ============================================================ */

void SpeedController_Update(void)
{
    float mechanical_angle;

    float target_speed;

    float filter_alpha;

    float window_float;

    uint8_t normal_window;

    /* ========================================================
     * 1. 检查电机状态
     * ======================================================== */

    if (!Motor_IsRunning())
    {
        SpeedController_ClearState();

        FOC_SetCurrentRef(
            0.0f,
            0.0f
        );

        return;
    }

    /* ========================================================
     * 2. 获取本次目标速度
     * ======================================================== */

    target_speed =
        target_speed_rad_s;

    /* ========================================================
     * 3. 获取Motor保存的机械角度
     * ======================================================== */

    mechanical_angle =
        Motor_GetMechanicalAngle();

    /* ========================================================
     * 4. 角度合法性检查
     * ======================================================== */

    if (!isfinite(mechanical_angle) ||
        mechanical_angle < 0.0f ||
        mechanical_angle >= SPEED_TWO_PI)
    {
        SpeedController_ClearState();

        FOC_SetCurrentRef(
            0.0f,
            0.0f
        );

        return;
    }

    /* ========================================================
     * 5. 保存相邻机械角度增量
     * ======================================================== */

    if (!Speed_PushAngle(
            mechanical_angle))
    {
        FOC_SetCurrentRef(
            0.0f,
            0.0f
        );

        return;
    }

    /* ========================================================
     * 6. 更新分段PI参数
     *
     * 目标速度确定参数节点；
     * 线性插值计算目标参数；
     * 平滑过渡更新实际参数。
     * ======================================================== */

    Speed_UpdatePIParam(
        target_speed
    );

    /* ========================================================
     * 7. 计算正常测速窗口
     * ======================================================== */

    window_float = Speed_Clamp(
        speed_active_param.window_ms,
        1.0f,
        (float)SPEED_MAX_WINDOW
    );

    /* 四舍五入 */
    normal_window =
        (uint8_t)(window_float + 0.5f);

    /* ========================================================
     * 8. 更新快速扰动模式
     * ======================================================== */

    Speed_UpdateFastMode(
        target_speed
    );

    /* ========================================================
     * 9. 确定实际测速窗口
     * ======================================================== */

    speed_window_count =
        normal_window;

    if (speed_fast_mode)
    {
        if (speed_window_count >
            SPEED_FAST_WINDOW)
        {
            speed_window_count =
                SPEED_FAST_WINDOW;
        }
    }

    /* ========================================================
     * 10. 等待有效角度增量数据
     *
     * 启动时可能还没有完整窗口。
     * ======================================================== */

    if (delta_history_count <
        speed_window_count)
    {
        speed_raw_rad_s = 0.0f;

        actual_speed_rad_s = 0.0f;

        speed_error_rad_s = 0.0f;

        iq_ref_output = 0.0f;

        speed_filter_initialized = 0U;

        PI_Reset(&speed_pi);

        FOC_SetCurrentRef(
            0.0f,
            0.0f
        );

        return;
    }

    /* ========================================================
     * 11. 计算原始机械速度
     *
     * SPEED_DIRECTION已经在角度增量中处理。
     * 此处不能重复乘方向系数。
     * ======================================================== */

    speed_raw_rad_s =
        Speed_CalcWindowSpeed(
            speed_window_count
        );

    /* ========================================================
     * 12. 选择滤波参数
     * ======================================================== */

    if (speed_fast_mode)
    {
        filter_alpha =
            SPEED_FILTER_ALPHA_FAST;
    }
    else
    {
        filter_alpha =
            SPEED_FILTER_ALPHA_NORMAL;
    }

    /* ========================================================
     * 13. 一阶低通滤波
     * ======================================================== */

    if (!speed_filter_initialized)
    {
        actual_speed_rad_s =
            speed_raw_rad_s;

        speed_filter_initialized = 1U;
    }
    else
    {
        actual_speed_rad_s +=
            filter_alpha *
            (speed_raw_rad_s -
             actual_speed_rad_s);
    }

    /* ========================================================
     * 14. 计算速度误差
     * ======================================================== */

    speed_error_rad_s =
        target_speed -
        actual_speed_rad_s;

    /* ========================================================
     * 15. 执行速度PI
     * ======================================================== */

    iq_ref_output =
        Speed_PI_Update(
            speed_error_rad_s
        );

    /* ========================================================
     * 16. 更新FOC电流环参考
     *
     * Id_ref = 0
     * Iq_ref = 速度PI输出
     * ======================================================== */

    FOC_SetCurrentRef(
        0.0f,
        iq_ref_output
				
    );
}


/* ============================================================
 * 26. 获取滤波后的实际机械速度
 * ============================================================ */

float SpeedController_GetSpeedRadS(void)
{
    return actual_speed_rad_s;
}


/* ============================================================
 * 27. 获取原始窗口测速
 * ============================================================ */

float SpeedController_GetRawSpeedRadS(void)
{
    return speed_raw_rad_s;
}


/* ============================================================
 * 28. 获取快速测速
 * ============================================================ */

float SpeedController_GetFastSpeedRadS(void)
{
    return speed_fast_rad_s;
}


/* ============================================================
 * 29. 获取目标速度
 * ============================================================ */

float SpeedController_GetTargetRadS(void)
{
    return target_speed_rad_s;
}


/* ============================================================
 * 30. 获取Iq参考输出
 * ============================================================ */

float SpeedController_GetIqRef(void)
{
    return iq_ref_output;
}


/* ============================================================
 * 31. 获取速度误差
 * ============================================================ */

float SpeedController_GetError(void)
{
    return speed_error_rad_s;
}


/* ============================================================
 * 32. 获取PI积分
 * ============================================================ */

float SpeedController_GetIntegral(void)
{
    return speed_pi.integral;
}


/* ============================================================
 * 33. 获取当前测速窗口
 * ============================================================ */

uint8_t SpeedController_GetWindowMs(void)
{
    return speed_window_count;
}


/* ============================================================
 * 34. 获取快速扰动模式
 * ============================================================ */

uint8_t SpeedController_GetFastMode(void)
{
    return speed_fast_mode;
}


/* ============================================================
 * 35. 获取实际Kp
 * ============================================================ */

float SpeedController_GetKp(void)
{
    return speed_active_param.kp;
}


/* ============================================================
 * 36. 获取实际Ki
 * ============================================================ */

float SpeedController_GetKi(void)
{
    return speed_active_param.ki;
}


/* ============================================================
 * 37. 获取当前Iq限幅
 * ============================================================ */

float SpeedController_GetIqLimit(void)
{
    return speed_active_param.iq_limit;
}

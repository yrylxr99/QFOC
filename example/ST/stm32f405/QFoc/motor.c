
/*
 * ============================================================
 * File        : motor.c
 * Description : Motor control implementation
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.1.0
 *
 *
 * ============================================================
 */

#include "motor.h"
#include "motor_port.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_controller.h"
#include "speed_controller.h"
#include "qdebug.h"
#include <stdint.h>
#include <math.h>



/* ============================================================
 * 开环SVPWM测试配置
 *
 * PWM更新频率：20kHz
 * ============================================================ */

#define MOTOR_OPENLOOP_MODULATION       0.08f

#define MOTOR_OPENLOOP_RAMP_STEP        0.00020f

#define MOTOR_OPENLOOP_MAX_ELEC_FREQ    200.0f

#define MOTOR_OPENLOOP_PWM_FREQ         20000.0f

/* 开环启动预定位300ms */
#define MOTOR_OPENLOOP_ALIGN_TICKS      6000U


/* ============================================================
 * 编码器配置
 * ============================================================ */

/* 等待新编码器数据的最大时间 */
#define MOTOR_ENCODER_READY_TIMEOUT_MS  20U


/* ============================================================
 * 电机内部状态
 * ============================================================ */

/* 电机运行状态 */
static volatile uint8_t motor_running = 0;

/* PWM硬件启动状态 */
static uint8_t motor_pwm_started = 0;

/* 编码器对齐状态 */
static volatile uint8_t motor_aligned = 0;

/* 是否至少收到过一帧新的角度反馈 */
static volatile uint8_t feedback_valid = 0;


/* ============================================================
 * 角度状态
 * ============================================================ */

/* 机械角度 rad：编码器原生角度坐标 */
static volatile float mechanical_angle = 0.0f;

/* 电角度 rad：完成零点校准后的角度 */
static volatile float electrical_angle = 0.0f;

/* 对齐时记录的机械角度零点 */
static volatile float electrical_zero = 0.0f;


/* ============================================================
 * 开环SVPWM内部状态
 * ============================================================ */

static uint32_t phase_accumulator = 0;

static uint32_t phase_step = 0;

static uint32_t motor_align_count = 0;

static float electrical_frequency = 0.0f;


/* ============================================================
 * 内部函数：角度限制到0~2PI
 * ============================================================ */

static float Motor_WrapAngle(float angle)
{
    while (angle >= MOTOR_TWO_PI)
    {
        angle -= MOTOR_TWO_PI;
    }

    while (angle < 0.0f)
    {
        angle += MOTOR_TWO_PI;
    }

    return angle;
}


/* ============================================================
 * 内部函数：复位开环状态
 * ============================================================ */

static void Motor_ResetOpenLoop(void)
{
    phase_accumulator = 0U;

    phase_step = 0U;

    electrical_frequency = 0.0f;

    motor_align_count = 0U;
}

/**
 * @brief 等待有效机械角度反馈
 *
 * @param timeout_ms 超时时间，单位ms
 *
 * @return 1：获取到有效反馈
 *         0：等待超时
 */
static uint8_t Motor_WaitForFeedback(uint32_t timeout_ms)
{
    uint32_t elapsed_ms = 0U;

    while (!feedback_valid)
    {
        if (elapsed_ms >= timeout_ms)
        {
            return 0U;
        }

        MotorPort_DelayMs(1U);

        elapsed_ms++;
    }

    return 1U;
}



/* ============================================================
 * 初始化
 * ============================================================ */

void Motor_Init(void)
{
    motor_running = 0U;

    motor_pwm_started = 0U;

    motor_aligned = 0U;

    feedback_valid = 0U;

    mechanical_angle = 0.0f;

    electrical_angle = 0.0f;

    electrical_zero = 0.0f;

    /* 初始化FOC */
    FOC_Init();

    FOC_SetCurrentRef(0.0f, 0.0f);

    /* PWM初始中性状态 */
    MotorPort_SetPWM(
        0.5f,
        0.5f,
        0.5f
    );

    /* 复位开环状态 */
    Motor_ResetOpenLoop();
}


/* ============================================================
 * 启动电机
 * ============================================================ */

void Motor_Start(void)
{
    motor_running = 0U;

    /* 已经启动，不重复启动硬件 */
    if (motor_pwm_started)
    {
        motor_running = 1U;
        return;
    }

    /* 复位电流环 */
    FOC_Reset();

    FOC_SetCurrentRef(0.0f, 0.0f);

    /* 启动底层硬件 */
    if (!MotorPort_Start())
    {
        motor_running = 0U;
        return;
    }

    motor_pwm_started = 1U;

    motor_running = 1U;

    /* 复位开环状态 */
    Motor_ResetOpenLoop();
}


/* ============================================================
 * 停止电机
 * ============================================================ */

void Motor_Stop(void)
{
    motor_running = 0U;

    /* 停止后必须重新对齐 */
    motor_aligned = 0U;

    feedback_valid = 0U;

    FOC_SetCurrentRef(0.0f, 0.0f);

    FOC_Reset();

    if (motor_pwm_started)
    {
        MotorPort_Stop();

        motor_pwm_started = 0U;
    }

    Motor_ResetOpenLoop();
}


/* ============================================================
 * 转子电角度零点对齐
 *
 * 调用条件：
 * Motor_Start()成功后调用
 *
 * 执行流程：
 * 1. 固定Alpha轴磁场
 * 2. 等待转子定位
 * 3. 获取最新机械角度
 * 4. 记录机械角度零点
 * 5. 建立电角度坐标
 *
 * 返回：
 * 1：对齐成功
 * 0：对齐失败
 *
 * 注意：
 * 必须在普通任务中调用，不能在中断中调用。
 * ============================================================ */

uint8_t Motor_Align(void)
{
    float duty_u;
    float duty_v;
    float duty_w;

    /* PWM必须已经启动 */
    if (!motor_pwm_started)
    {
        return 0U;
    }

    motor_running = 0U;

    motor_aligned = 0U;

    feedback_valid = 0U;

    FOC_Reset();

    FOC_SetCurrentRef(0.0f, 0.0f);

    /* ========================================================
     * 1. 固定Alpha轴磁场
     * ======================================================== */

    SVPWM_Calc(
        MOTOR_ALIGN_VOLTAGE,
        0.0f,
        &duty_u,
        &duty_v,
        &duty_w
    );

    MotorPort_SetPWM(
        duty_u,
        duty_v,
        duty_w
    );

    /* ========================================================
     * 2. 等待转子完成定位
     * ======================================================== */

    MotorPort_DelayMs(MOTOR_ALIGN_TIME_MS);

    /* ========================================================
     * 3. 等待一帧新的编码器反馈
     *
     * TIM5继续调用Motor_UpdateFeedback()
     * ======================================================== */

    feedback_valid = 0U;

    if (!Motor_WaitForFeedback(
            MOTOR_ENCODER_READY_TIMEOUT_MS))
    {
        MotorPort_SetPWM(
            0.5f,
            0.5f,
            0.5f
        );

        motor_aligned = 0U;

        motor_running = 0U;

        return 0U;
    }

    /* ========================================================
     * 4. 记录机械角度零点
     *
     * 注意：
     * 直接使用编码器标准机械角度
     * ======================================================== */

    electrical_zero = mechanical_angle;

    /* ========================================================
     * 5. 建立电角度零点
     * ======================================================== */

    electrical_angle = 0.0f;

    motor_aligned = 1U;

    /* ========================================================
     * 6. 释放定位电压
     * ======================================================== */

    MotorPort_SetPWM(
        0.5f,
        0.5f,
        0.5f
    );

    MotorPort_DelayMs(100U);

    motor_running = 1U;

    return 1U;
}


/* ============================================================
 * 机械角度反馈更新
 *
 * 调用位置：
 * TIM5反馈中断
 *
 * 调用频率：
 * 根据编码器反馈任务配置
 *
 * 功能：
 * 1. 获取Port最新机械角度
 * 2. 保存机械角度
 * 3. 根据机械零点计算电角度
 *
 * 返回：
 * 1：成功更新
 * 0：没有新数据
 *
 * ============================================================ */

uint8_t Motor_UpdateFeedback(void)
{
    float new_mechanical_angle;

    /* ========================================================
     * 1. 获取最新机械角度
     * ======================================================== */

    if (!MotorPort_GetMechanicalAngleIfUpdated(
            &new_mechanical_angle))
    {
        return 0U;
    }

    /* ========================================================
     * 2. 保存机械角度
     *
     * 直接采用Port返回值
     * 范围：0~2PI
     * 单位：rad
     * ======================================================== */

    mechanical_angle = Motor_WrapAngle(
        new_mechanical_angle
    );

    feedback_valid = 1U;

    /* ========================================================
     * 3. 计算校准后的电角度
     *
     * theta_e = (theta_m - theta_zero) * pole_pairs
     *
     * MOTOR_PHASE_DIRECTION用于匹配电机相序
     * ======================================================== */

    if (motor_aligned)
    {
        electrical_angle = Motor_WrapAngle(
            MOTOR_PHASE_DIRECTION *
            (mechanical_angle - electrical_zero) *
            (float)MOTOR_POLE_PAIRS
        );
    }

    return 1U;
}


/* ============================================================
 * 20kHz FOC闭环电流控制
 *
 * 调用位置：
 * 原来的20kHz控制中断
 *
 * 控制流程：
 * 电流采样
 *    ↓
 * Clarke / Park
 *    ↓
 * D/Q电流PI
 *    ↓
 * 反Park
 *    ↓
 * SVPWM
 *    ↓
 * PWM输出
 *
 * ============================================================ */

void Motor_Update(void)
{
    float iu;
    float iv;
    float iw;

    float duty_u;
    float duty_v;
    float duty_w;

    const FOC_State_t *foc;

    /* 电机未运行或未完成对齐 */
    if (!motor_running || !motor_aligned)
    {
        return;
    }

    /* 获取三相电流 */
    MotorPort_GetCurrents(
        &iu,
        &iv,
        &iw
    );

    /* 执行FOC电流环 */
    FOC_Run(
        iu,
        iv,
        iw,
        electrical_angle
    );

    /* 获取FOC状态 */
    foc = FOC_GetState();

    /* SVPWM */
    SVPWM_Calc(
        foc->v_ab.alpha,
        foc->v_ab.beta,
        &duty_u,
        &duty_v,
        &duty_w
    );

    /* 输出三相PWM */
    MotorPort_SetPWM(
        duty_u,
        duty_v,
        duty_w
    );

    /* 保存6通道调试数据 */
    qdebug_update1(
        iu,
        iv,
        iw,
        duty_u,
        duty_v,
        duty_w
    );
		
			qdebug_update2(
        SpeedController_GetTargetRadS(),
        SpeedController_GetRawSpeedRadS(),
				foc->id_ref,	
				foc->iq_ref,
				foc->i_dq.d,
				foc->i_dq.q,
        Motor_GetMechanicalAngle(),
        foc->v_dq.q);
		
		
		
}


/* ============================================================
 * 开环SVPWM测试
 *
 * 更新频率：20kHz
 *
 * 1. 固定磁场预定位300ms
 * 2. 电角频率缓慢上升
 * 3. 生成旋转电压矢量
 * 4. SVPWM输出
 *
 * 注意：
 * 与Motor_Update()二选一调用
 * ============================================================ */


/* 计算相位步进 */
static void Motor_UpdatePhaseStep(void)
{
    phase_step = (uint32_t)(
        (electrical_frequency * 4294967296.0f) /
        MOTOR_OPENLOOP_PWM_FREQ
    );
}


void Motor_UpdateOpenLoopSVPWM(void)
{
    float theta;

    float Valpha;
    float Vbeta;

    float duty_u;
    float duty_v;
    float duty_w;

    float target_frequency;

    float target_speed_rad_s;

    float iu;
    float iv;
    float iw;

    if (!motor_running)
    {
        return;
    }

    /* ========================================================
     * 1. 获取目标机械速度rad/s
     * ======================================================== */

    target_speed_rad_s =
        SpeedController_GetTargetRadS();

    /* ========================================================
     * 2. 机械角速度转换为电角频率Hz
     *
     * fe = wm * pole_pairs / 2PI
     * ======================================================== */

    target_frequency =
        target_speed_rad_s *
        (float)MOTOR_POLE_PAIRS /
        MOTOR_TWO_PI;

    /* 当前开环测试仅支持正转 */
    if (!(target_frequency > 0.0f))
    {
        target_frequency = 0.0f;
    }

    /* 最高电角频率限制 */
    if (target_frequency > MOTOR_OPENLOOP_MAX_ELEC_FREQ)
    {
        target_frequency = MOTOR_OPENLOOP_MAX_ELEC_FREQ;
    }

    /* ========================================================
     * 3. 固定磁场预定位300ms
     * ======================================================== */

    if (motor_align_count < MOTOR_OPENLOOP_ALIGN_TICKS)
    {
        motor_align_count++;

        electrical_frequency = 0.0f;

        phase_step = 0U;

        phase_accumulator = 0U;

        theta = 0.0f;
    }
    else
    {
        /* ====================================================
         * 4. 电角频率缓慢上升或下降
         * ==================================================== */

        if (electrical_frequency < target_frequency)
        {
            electrical_frequency += MOTOR_OPENLOOP_RAMP_STEP;

            if (electrical_frequency > target_frequency)
            {
                electrical_frequency = target_frequency;
            }
        }
        else if (electrical_frequency > target_frequency)
        {
            electrical_frequency -= MOTOR_OPENLOOP_RAMP_STEP;

            if (electrical_frequency < target_frequency)
            {
                electrical_frequency = target_frequency;
            }
        }

        /* 更新相位步进 */
        Motor_UpdatePhaseStep();

        /* 32bit相位累加 */
        phase_accumulator += phase_step;

        /* 转换为电角度 */
        theta =
            ((float)phase_accumulator / 4294967296.0f) *
            MOTOR_TWO_PI;
    }

    /* ========================================================
     * 5. 生成旋转电压矢量
     * ======================================================== */

    Valpha = MOTOR_OPENLOOP_MODULATION * cosf(theta);

    Vbeta = MOTOR_OPENLOOP_MODULATION * sinf(theta);

    /* ========================================================
     * 6. SVPWM
     * ======================================================== */

    SVPWM_Calc(
        Valpha,
        Vbeta,
        &duty_u,
        &duty_v,
        &duty_w
    );

    /* 输出三相PWM */
    MotorPort_SetPWM(
        duty_u,
        duty_v,
        duty_w
    );

    /* ========================================================
     * 7. 电流波形调试
     * ======================================================== */

    MotorPort_GetCurrents(
        &iu,
        &iv,
        &iw
    );

    qdebug_update1(
        iu,
        iv,
        iw,
        duty_u,
        duty_v,
        duty_w
    );
}


/* ============================================================
 * 获取机械角度
 *
 * 返回：
 * 0~2PI rad
 *
 * 说明：
 * 直接返回编码器测量坐标
 * 不进行方向修正
 * ============================================================ */

float Motor_GetMechanicalAngle(void)
{
    return mechanical_angle;
}


/* ============================================================
 * 获取电角度
 *
 * 返回：
 * 0~2PI rad
 *
 * 说明：
 * 已经完成机械零点校准
 * 已经乘以电机极对数
 * 已经处理电角度方向
 * ============================================================ */

float Motor_GetElectricalAngle(void)
{
    return electrical_angle;
}


/* ============================================================
 * 获取电机运行状态
 * ============================================================ */

uint8_t Motor_IsRunning(void)
{
    return motor_running;
}


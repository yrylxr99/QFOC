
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
#include "deadtime_comp.h"

/* ============================================================
 * V/F 开环控制参数
 * ============================================================ */

/* 最大调制幅值 */
#define MOTOR_OPENLOOP_MODULATION 0.25f

/* V/F 基础斜率 */
#define MOTOR_VF_GAIN 0.008f

/* 原始基础电压补偿 */
#define MOTOR_VF_BOOST 0.030f

/* 低速最大电压补偿 */
#define MOTOR_VF_LOW_BOOST 0.100f

/* 额外补偿退出频率：电频率 Hz */
#define MOTOR_VF_BOOST_END_FREQ 10.0f

/* 最小调制幅值 */
#define MOTOR_VF_MIN 0.005f

/* 开环预定位电压，保持原来的幅值 */
#define MOTOR_VF_ALIGN_VOLTAGE 0.030f

/* 电角频率斜坡步进 */
#define MOTOR_OPENLOOP_RAMP_STEP 0.00020f

/* 最大电角频率 */
#define MOTOR_OPENLOOP_MAX_ELEC_FREQ 200.0f

/* PWM控制频率 */
#define MOTOR_OPENLOOP_PWM_FREQ 20000.0f

/* 预定位300ms */
#define MOTOR_OPENLOOP_ALIGN_TICKS 6000U

/* ============================================================
 * 编码器配置
 * ============================================================ */

/* 等待新编码器数据的最大时间 */
#define MOTOR_ENCODER_READY_TIMEOUT_MS 20U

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
 * 原始机械速度配置
 * ============================================================ */
#define MOTOR_FEEDBACK_FREQ 10000.0f
#define MOTOR_FEEDBACK_DT 0.0001f

/* 原始机械速度 rad/s */
static volatile float mechanical_speed_raw = 0.0f;

/* 上一次机械角度 */
static float mechanical_angle_last = 0.0f;

/* 测速初始化标志 */
static uint8_t mechanical_speed_valid = 0U;

/* 反馈周期计数 */
static uint32_t feedback_ticks = 0U;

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

    mechanical_speed_raw = 0.0f;
    mechanical_angle_last = 0.0f;
    mechanical_speed_valid = 0U;
    feedback_ticks = 0U;

    /* 初始化FOC */
    FOC_Init();

    FOC_SetCurrentRef(0.0f, 0.0f);

    /* PWM初始中性状态 */
    MotorPort_SetPWM(
        0.5f,
        0.5f,
        0.5f);

    /* 复位开环状态 */
    Motor_ResetOpenLoop();

    DeadtimeComp_Init();

		DeadtimeComp_Enable(1);
		DeadtimeComp_SetStrength(0.55f);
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
        &duty_w);

    MotorPort_SetPWM(
        duty_u,
        duty_v,
        duty_w);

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
            0.5f);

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
        0.5f);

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

/* ============================================================
 * 机械角度、电角度、原始机械速度更新
 *
 * 调用频率：10kHz
 * ============================================================ */

uint8_t Motor_UpdateFeedback(void)
{
    float new_mechanical_angle;
    float delta_angle;

    feedback_ticks++;

    /* 获取最新机械角度 */
    if (!MotorPort_GetMechanicalAngleIfUpdated(
            &new_mechanical_angle))
    {
        return 0U;
    }

    /* 更新机械角度 */
    mechanical_angle = Motor_WrapAngle(
        new_mechanical_angle);

    /* ========================================================
     * 原始机械速度计算
     * ======================================================== */

    if (mechanical_speed_valid)
    {
        delta_angle = mechanical_angle -
                      mechanical_angle_last;

        /* 跨圈处理 */
        if (delta_angle > MOTOR_TWO_PI * 0.5f)
        {
            delta_angle -= MOTOR_TWO_PI;
        }
        else if (delta_angle < -MOTOR_TWO_PI * 0.5f)
        {
            delta_angle += MOTOR_TWO_PI;
        }

        /* 原始机械速度 rad/s */
        mechanical_speed_raw =
            delta_angle * MOTOR_FEEDBACK_FREQ /
            (float)feedback_ticks;
    }
    else
    {
        mechanical_speed_raw = 0.0f;

        mechanical_speed_valid = 1U;
    }

    mechanical_angle_last = mechanical_angle;

    feedback_ticks = 0U;

    /* ========================================================
     * 电角度计算
     * ======================================================== */

    if (motor_aligned)
    {
        electrical_angle = Motor_WrapAngle(
            MOTOR_PHASE_DIRECTION *
            (mechanical_angle - electrical_zero) *
            (float)MOTOR_POLE_PAIRS);
    }

    feedback_valid = 1U;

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

    float i_alpha;
    float i_beta;
    float i_mag;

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
        &iw);

    /* 执行FOC电流环 */
    FOC_Run(
        iu,
        iv,
        iw,
        electrical_angle);

    /* 获取FOC状态 */
    foc = FOC_GetState();

    /* SVPWM */
    SVPWM_Calc(
        foc->v_ab.alpha,
        foc->v_ab.beta,
        &duty_u,
        &duty_v,
        &duty_w);

    //		/* 死区补偿 */
    //		DeadtimeComp_Update(
    //				iu,
    //				iv,
    //				iw,
    //				&duty_u,
    //				&duty_v,
    //				&duty_w
    //		);

    /* 输出三相PWM */
    MotorPort_SetPWM(
        duty_u,
        duty_v,
        duty_w);

    /* ========================================================
     * 电流矢量调试
     * ======================================================== */

    i_alpha = foc->i_ab.alpha;
    i_beta = foc->i_ab.beta;

    i_mag = sqrtf(
        i_alpha * i_alpha +
        i_beta * i_beta);

    //    qdebug_update1(
    //        iu,
    //        iv,
    //        iw,
    //        i_alpha,
    //        i_beta,
    //        i_mag
    //    );

    //		    qdebug_update1(
    //        SpeedController_GetRawSpeedRadS(),
    //        SpeedController_GetSpeedRadS(),
    //        iw,
    //        i_alpha,
    //        i_beta,
    //        i_mag
    //    );

    //    qdebug_update1(
    //        SpeedController_GetRawSpeedRadS(),
    //        SpeedController_GetSpeedRadS(),
    //        iw,
    //        Motor_GetRawMechanicalSpeed(),
    //				Motor_GetMechanicalAngle(),
    //				Motor_GetElectricalAngle()
    //    );
    //

    qdebug_update1(
        iu,
        iv,
        iw,
        duty_u,
        duty_v,
        duty_w);

    qdebug_update2(
        SpeedController_GetTargetRadS(),
        SpeedController_GetSpeedRadS(),
        foc->id_ref,
        foc->iq_ref,
        foc->i_dq.d,
        foc->i_dq.q,
        Motor_GetMechanicalAngle(),
        SpeedController_GetDisplaySpeedRadS());

    //			qdebug_update1(
    //			foc->id_ref,
    //			foc->i_dq.d,
    //			foc->iq_ref,
    //			foc->i_dq.q,
    //			i_mag,
    //			Motor_GetMechanicalAngle()
    //			);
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
    phase_step = (uint32_t)((electrical_frequency * 4294967296.0f) /
                            MOTOR_OPENLOOP_PWM_FREQ);
}

/**
 * @brief 计算V/F调制幅值，包含低频电压补偿
 *
 * @param frequency 电角频率 Hz
 * @return SVPWM调制幅值
 */
static float Motor_CalcVFVoltage(float frequency)
{
    float voltage;
    float boost;
    float ratio;

    frequency = fabsf(frequency);

    /* 低频电压补偿 */
    if (frequency < MOTOR_VF_BOOST_END_FREQ)
    {
        ratio = 1.0f -
                frequency / MOTOR_VF_BOOST_END_FREQ;

        boost = MOTOR_VF_BOOST +
                (MOTOR_VF_LOW_BOOST -
                 MOTOR_VF_BOOST) *
                    ratio;
    }
    else
    {
        boost = MOTOR_VF_BOOST;
    }

    /* 基础V/F + 低频电压补偿 */
    voltage = MOTOR_VF_GAIN * frequency + boost;

    /* 最小限幅 */
    if (voltage < MOTOR_VF_MIN)
    {
        voltage = MOTOR_VF_MIN;
    }

    /* 最大限幅 */
    if (voltage > MOTOR_OPENLOOP_MODULATION)
    {
        voltage = MOTOR_OPENLOOP_MODULATION;
    }

    return voltage;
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

    float vf_voltage;
    float modulation_amplitude;

    const FOC_State_t *foc;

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
     * 5. V/F低频电压补偿
     * ======================================================== */

    if (motor_align_count < MOTOR_OPENLOOP_ALIGN_TICKS)
    {
        modulation_amplitude = MOTOR_VF_ALIGN_VOLTAGE;
    }
    else
    {
        modulation_amplitude =
            Motor_CalcVFVoltage(electrical_frequency);
    }



    /* ========================================================
     * 6. 生成旋转电压矢量
     * ======================================================== */

    Valpha = modulation_amplitude * cosf(theta);

    Vbeta = modulation_amplitude * sinf(theta);

    /* ========================================================
     * 7. SVPWM
     * ======================================================== */

    SVPWM_Calc(
        Valpha,
        Vbeta,
        &duty_u,
        &duty_v,
        &duty_w);

    /* ========================================================
     *  电流波形调试
     * ======================================================== */

    /* 获取三相电流（既用于死区补偿，也用于调试） */
    MotorPort_GetCurrents(
        &iu,
        &iv,
        &iw);

    /* ========================================================
     * 插入：死区补偿
     * ======================================================== */
//    DeadtimeComp_Update(
//        iu,
//        iv,
//        iw,
//        &duty_u,
//        &duty_v,
//        &duty_w);

    /* 输出三相PWM */
    MotorPort_SetPWM(
        duty_u,
        duty_v,
        duty_w);

    qdebug_update1(
        iu,
        iv,
        iw,
        duty_u,
        duty_v,
        duty_w);

    /* 获取FOC状态 */
    foc = FOC_GetState();

    qdebug_update2(
        SpeedController_GetTargetRadS(),
        SpeedController_GetSpeedRadS(),
        SpeedController_GetDisplaySpeedRadS(),
				
				
        iu,
        iv,
        iw,

        Motor_GetMechanicalAngle(),
        Motor_GetElectricalAngle());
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

/**
 * @brief 获取原始机械速度
 * @return rad/s
 */
float Motor_GetRawMechanicalSpeed(void)
{
    return mechanical_speed_raw;
}








#include <math.h>
#include "motor_port.h"

/* ============================================================
 * 最简开环 SPWM 测试
 * ============================================================ */

/* 实际控制频率：20kHz */
#define SPWM_UPDATE_FREQ     20000.0f

/* 固定目标电频率 Hz */
#define SPWM_TARGET_FREQ     44.56338f

/* 正弦占空比幅值 */
#define SPWM_AMPLITUDE       0.25f

/* 电频率加速步进 */
#define SPWM_RAMP_STEP       0.0005f

#define SPWM_TWO_PI          6.28318530718f
#define SPWM_PHASE_120       2.09439510239f

/* ============================================================
 * 内部变量
 * ============================================================ */

static float spwm_angle = 0.0f;
static float spwm_frequency = 0.0f;

/* ============================================================
 * 开环 SPWM
 *
 * 调用频率：20kHz
 * 调用位置：ADC DMA完成中断
 * ============================================================ */

void Motor_Update1(void)
{
    float duty_u;
    float duty_v;
    float duty_w;

    /* 电频率缓慢提升，避免直接启动失步 */
    if (spwm_frequency < SPWM_TARGET_FREQ)
    {
        spwm_frequency += SPWM_RAMP_STEP;

        if (spwm_frequency > SPWM_TARGET_FREQ)
        {
            spwm_frequency = SPWM_TARGET_FREQ;
        }
    }

    /* 电角度累加 */
    spwm_angle += SPWM_TWO_PI *
                  spwm_frequency /
                  SPWM_UPDATE_FREQ;

    /* 角度限制在0~2PI */
    if (spwm_angle >= SPWM_TWO_PI)
    {
        spwm_angle -= SPWM_TWO_PI;
    }

    /* 生成三相正弦PWM */
    duty_u = 0.5f + SPWM_AMPLITUDE *
                    sinf(spwm_angle);

    duty_v = 0.5f + SPWM_AMPLITUDE *
                    sinf(spwm_angle - SPWM_PHASE_120);

    duty_w = 0.5f + SPWM_AMPLITUDE *
                    sinf(spwm_angle + SPWM_PHASE_120);

    /* 直接输出PWM */
    MotorPort_SetPWM(
        duty_u,
        duty_v,
        duty_w
    );
}
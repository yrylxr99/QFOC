
/*
 * ============================================================
 * File        : motor.h
 * Description : Motor control interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.0.0
 * ============================================================
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* ==================== 基本控制 ==================== */

    void Motor_Init(void);

    void Motor_Start(void);

    void Motor_Stop(void);

    /* ==================== 编码器及零点校准 ==================== */

    /* 转子电角度零点对齐 */
    uint8_t Motor_Align(void);

    /* 读取并更新机械角度、电角度 */
    uint8_t Motor_UpdateFeedback(void);

    /* ==================== 电机控制 ==================== */

    /* 20kHz FOC闭环 */
    void Motor_Update(void);

    /* 20kHz开环SVPWM测试 */
    void Motor_UpdateOpenLoopSVPWM(void);

    /* ==================== 状态读取 ==================== */

    /* 获取机械角度，单位rad，范围0~2PI */
    float Motor_GetMechanicalAngle(void);

    /* 获取校准后的电角度，单位rad，范围0~2PI */
    float Motor_GetElectricalAngle(void);

    /* 获取电机运行状态 */
    uint8_t Motor_IsRunning(void);

#ifdef __cplusplus
}
#endif

#endif

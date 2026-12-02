
/*
 * ============================================================
 * File        : speed_controller.h
 * Description : FOC Speed Controller Interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * Version     : 1.0.0
 * ============================================================
 */

#ifndef SPEED_CONTROLLER_H
#define SPEED_CONTROLLER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* ============================================================
     * 基础控制接口
     * ============================================================ */

    /* 初始化速度控制器 */
    void SpeedController_Init(void);

    /* 复位速度控制器 */
    void SpeedController_Reset(void);

    /* 设置目标机械速度，单位rad/s */
    void SpeedController_SetTargetRadS(float speed_rad_s);

    /* 1kHz速度环更新 */
    void SpeedController_Update(void);

    /* ============================================================
     * 速度状态接口
     * ============================================================ */

    /* 获取滤波后的实际速度 */
    float SpeedController_GetSpeedRadS(void);

    /* 获取原始测速结果 */
    float SpeedController_GetRawSpeedRadS(void);

    /* 获取快速测速结果 */
    float SpeedController_GetFastSpeedRadS(void);

    /* 获取目标速度 */
    float SpeedController_GetTargetRadS(void);

    /* 获取Iq参考值 */
    float SpeedController_GetIqRef(void);

    /* 获取速度误差 */
    float SpeedController_GetError(void);

    /* ============================================================
     * 调试接口
     * ============================================================ */

    /* 获取PI积分状态 */
    float SpeedController_GetIntegral(void);

    /* 获取当前测速窗口，单位ms */
    uint8_t SpeedController_GetWindowMs(void);

    /* 获取快速扰动模式 */
    uint8_t SpeedController_GetFastMode(void);

    /* 获取当前实际Kp */
    float SpeedController_GetKp(void);

    /* 获取当前实际Ki */
    float SpeedController_GetKi(void);

    /* 获取当前Iq限幅 */
    float SpeedController_GetIqLimit(void);

#ifdef __cplusplus
}
#endif

#endif


#ifndef __DEADTIME_COMP_H
#define __DEADTIME_COMP_H

#include <stdint.h>

/* 死区补偿初始化 */
void DeadtimeComp_Init(void);

/* 开启或关闭死区补偿 */
void DeadtimeComp_Enable(uint8_t enable);

/* 设置补偿比例，0.0 ~ 1.0 */
void DeadtimeComp_SetStrength(float strength);

/* 执行三相死区补偿 */
void DeadtimeComp_Update(
    float iu,
    float iv,
    float iw,
    float *duty_u,
    float *duty_v,
    float *duty_w
);

#endif

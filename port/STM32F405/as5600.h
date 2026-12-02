#ifndef __AS5600_H__
#define __AS5600_H__

#include "stm32f4xx_hal.h"

// AS5600 I2C 默认地址
#define AS5600_I2C_ADDR       0x36
// 核心寄存器地址
#define AS5600_REG_ANGLE_H    0x0E  // 
#define AS5600_REG_ANGLE_L    0x0F  // 

/* AS5600 原始角度寄存器 */
#define AS5600_REG_RAW_ANGLE_H  0x0C
#define AS5600_REG_RAW_ANGLE_L  0x0D


// 对外提供的常用接口
uint8_t AS5600_ReadAngle(uint16_t *angle);             // 阻塞式读取
uint8_t AS5600_StartReadAngleDMA(void);                // 非阻塞 DMA 启动

// 获取最新数据的接口
uint16_t AS5600_GetLatestRawAngle(void);
float AS5600_GetLatestDegree(void);


HAL_StatusTypeDef AS5600_ConfigFilterDebug(void);

#endif



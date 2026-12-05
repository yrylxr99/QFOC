
#ifndef __MT6701_H__
#define __MT6701_H__

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* ================= SPI3引脚 ================= */

/* PC10 = SPI3_SCK */
/* PC11 = SPI3_MISO */
/* PC12 = SPI3_MOSI，不连接MT6701 */
/* PA15 = 软件控制CSN */

#define MT6701_CS_PORT         GPIOA
#define MT6701_CS_PIN          GPIO_PIN_15

#define MT6701_CS_LOW() \
    HAL_GPIO_WritePin(MT6701_CS_PORT, MT6701_CS_PIN, GPIO_PIN_RESET)

#define MT6701_CS_HIGH() \
    HAL_GPIO_WritePin(MT6701_CS_PORT, MT6701_CS_PIN, GPIO_PIN_SET)

/* 14bit */
#define MT6701_RESOLUTION      16384U

/* 24bit SSI数据帧 */
#define MT6701_FRAME_SIZE      3U

/* TIM5调用频率为1000Hz */
#define MT6701_TIMEOUT_TICKS   3U

/* ================= 接口 ================= */

void MT6701_Init(void);

/* TIM5 1kHz调用 */
void MT6701_TimerIRQ(void);

/* 角度获取 */
uint16_t MT6701_GetLatestRawAngle(void);
float MT6701_GetLatestDegree(void);
float MT6701_GetLatestRad(void);

/* 有效性 */
uint8_t MT6701_HasValidAngle(void);
uint8_t MT6701_IsFresh(uint32_t max_age_ms);
uint8_t MT6701_IsBusy(void);

/* 状态 */
uint8_t MT6701_GetStatus(void);
uint8_t MT6701_GetLastCRC(void);
uint8_t MT6701_GetCalcCRC(void);
void MT6701_GetLastFrame(uint8_t frame[3]);

/* 统计 */
uint32_t MT6701_GetSuccessCount(void);
uint32_t MT6701_GetBusyCount(void);
uint32_t MT6701_GetCRCErrorCount(void);
uint32_t MT6701_GetMagErrorCount(void);
uint32_t MT6701_GetSPIErrorCount(void);
uint32_t MT6701_GetTimeoutCount(void);
uint32_t MT6701_GetRecoveryCount(void);
uint32_t MT6701_GetCompleteCount(void);
uint32_t MT6701_GetStartCount(void);
uint32_t MT6701_GetLastSPIError(void);
uint8_t MT6701_GetDriverState(void);

/* 调试 */
void MT6701_PrintDebug(void);

#endif



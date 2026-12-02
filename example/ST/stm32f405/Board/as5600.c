#include "as5600.h"
#include "motor_port.h"
#include <stdio.h>


// 外部 I2C 句柄
extern I2C_HandleTypeDef hi2c1;

/* ================== 内部变量 ================== */
static uint8_t  as5600_dma_buffer[2];     // DMA 接收缓冲区
static volatile uint8_t as5600_dma_busy = 0; // 忙标志，防止高频重复触发
static volatile uint16_t g_latest_angle = 0; // 存放最新的原始角度值

/* ================== 基础底层函数 ================== */

uint8_t AS5600_WriteReg(uint8_t reg, uint8_t *pData, uint16_t size)
{
    return HAL_I2C_Mem_Write(&hi2c1, AS5600_I2C_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT,
                             pData, size, HAL_MAX_DELAY);
}

uint8_t AS5600_ReadReg(uint8_t reg, uint8_t *pData, uint16_t size)
{
    return HAL_I2C_Mem_Read(&hi2c1, AS5600_I2C_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT,
                            pData, size, HAL_MAX_DELAY);
}

// 阻塞式读取
uint8_t AS5600_ReadAngle(uint16_t *angle)
{
    uint8_t data[2];

    if (angle == NULL)
    {
        return HAL_ERROR;
    }

    if (AS5600_ReadReg(
            AS5600_REG_RAW_ANGLE_H,
            data,
            2) != HAL_OK)
    {
        return HAL_ERROR;
    }

    *angle =
        (((uint16_t)data[0] << 8) |
          (uint16_t)data[1]) & 0x0FFF;

    return HAL_OK;
}

/* ================== 高频 DMA 非阻塞函数 ================== */

/**
 * @brief 启动一次 DMA 非阻塞读取
 * @retval HAL_OK 启动成功；HAL_BUSY 上一次还没读完
 */
uint8_t AS5600_StartReadAngleDMA(void)
{
    HAL_StatusTypeDef status;

    /* 上一次DMA未完成 */
    if (as5600_dma_busy)
    {
        return HAL_BUSY;
    }

    as5600_dma_busy = 1;

    /* 改为读取 RAW_ANGLE，而不是 ANGLE */
    status = HAL_I2C_Mem_Read_DMA(
        &hi2c1,
        AS5600_I2C_ADDR << 1,
        AS5600_REG_RAW_ANGLE_H,
        I2C_MEMADD_SIZE_8BIT,
        as5600_dma_buffer,
        2
    );

    /* 如果启动失败，必须恢复忙标志 */
    if (status != HAL_OK)
    {
        as5600_dma_busy = 0;
    }

    return (uint8_t)status;
}



/**
 * @brief 获取最新的原始角度（0~4095）
 */
uint16_t AS5600_GetLatestRawAngle(void)
{
    return g_latest_angle;
}

/**
 * @brief 获取最新的角度（浮点数 0~360）
 */
float AS5600_GetLatestDegree(void)
{
    return (float)g_latest_angle * 360.0f / 4096.0f;
}

/* ================== HAL 库回调函数重写 ================== */




void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance != I2C1)
    {
        return;
    }
		
			static uint32_t iiccount  = 0;
			iiccount ++;
			if(iiccount>=5000)
			{
				//printf("iic 1s.\r\n");
				iiccount = 0;
			}
			
			

    uint16_t raw_angle =
        ((uint16_t)as5600_dma_buffer[0] << 8) |
         (uint16_t)as5600_dma_buffer[1];

    /* AS5600只有12bit */
    raw_angle &= 0x0FFF;

    /* 发布最新角度 */
    g_latest_angle = raw_angle;

    /* DMA已完成 */
    as5600_dma_busy = 0;

    /* 通知Motor有新角度 */
    MotorPort_NotifyEncoderUpdated();// 要改
}

/**
 * @brief I2C 错误回调
 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1) 
    {
        as5600_dma_busy = 0; // 清除标志
        
        // 软件复位 I2C 外设，恢复总线
        HAL_I2C_DeInit(&hi2c1);
        HAL_I2C_Init(&hi2c1);
    }
}




#include <stdio.h>
#include <stdint.h>

/**
 * @brief 读取AS5600配置，修改滤波器，并打印修改前后状态
 * @note  必须在启动5kHz角度DMA采样之前调用
 */
HAL_StatusTypeDef AS5600_ConfigFilterDebug(void)
{
    const uint16_t addr = (0x36U << 1);
    uint8_t conf[2];
    uint8_t new_conf[2];
    uint8_t status;
    uint8_t agc;
    uint8_t mag[2];
    uint16_t magnitude;

    for (uint8_t i = 0; i < 2; i++)
    {
        /* 第二次循环：先修改配置 */
        if (i == 1)
        {
            /* SF=2(4x), FTH=0, WD=0 */
            new_conf[0] = (conf[0] & 0xC0U) | 0x02U;

            /* HYST=0, PM=0，保留PWMF/OUTS */
            new_conf[1] = conf[1] & 0xF0U;

            if (HAL_I2C_Mem_Write(
                    &hi2c1, addr, 0x07,
                    I2C_MEMADD_SIZE_8BIT,
                    new_conf, 2, 100) != HAL_OK)
            {
                printf("AS5600 CONF write failed!\r\n");
                return HAL_ERROR;
            }

            HAL_Delay(2);
        }

        /* 读取CONF */
        if (HAL_I2C_Mem_Read(
                &hi2c1, addr, 0x07,
                I2C_MEMADD_SIZE_8BIT,
                conf, 2, 100) != HAL_OK)
        {
            printf("AS5600 CONF read failed!\r\n");
            return HAL_ERROR;
        }

        /* 读取磁铁状态 */
        if (HAL_I2C_Mem_Read(
                &hi2c1, addr, 0x0B,
                I2C_MEMADD_SIZE_8BIT,
                &status, 1, 100) != HAL_OK)
            return HAL_ERROR;

        /* 读取自动增益 */
        if (HAL_I2C_Mem_Read(
                &hi2c1, addr, 0x1A,
                I2C_MEMADD_SIZE_8BIT,
                &agc, 1, 100) != HAL_OK)
            return HAL_ERROR;

        /* 读取磁场幅值 */
        if (HAL_I2C_Mem_Read(
                &hi2c1, addr, 0x1B,
                I2C_MEMADD_SIZE_8BIT,
                mag, 2, 100) != HAL_OK)
            return HAL_ERROR;

        magnitude = (((uint16_t)mag[0] << 8) | mag[1]) & 0x0FFFU;

        printf("\r\n========== AS5600 %s ==========\r\n",
               i == 0 ? "BEFORE" : "AFTER");

        printf("CONF = 0x%02X%02X\r\n",
               conf[0], conf[1]);

        printf("SF   = %u (%ux)\r\n",
               conf[0] & 0x03U,
               16U >> (conf[0] & 0x03U));

        printf("FTH  = %u\r\n",
               (conf[0] >> 2) & 0x07U);

        printf("WD   = %u\r\n",
               (conf[0] >> 5) & 0x01U);

        printf("HYST = %u\r\n",
               (conf[1] >> 2) & 0x03U);

        printf("PM   = %u\r\n",
               conf[1] & 0x03U);

        printf("MD=%u ML=%u MH=%u\r\n",
               (status >> 5) & 1U,
               (status >> 4) & 1U,
               (status >> 3) & 1U);

        printf("AGC  = %u\r\n", agc);
        printf("MAG  = %u\r\n", magnitude);

        if (i == 1)
        {
            if (conf[0] != new_conf[0] ||
                conf[1] != new_conf[1])
            {
                printf("AS5600 config verify failed!\r\n");
                return HAL_ERROR;
            }

            printf("AS5600 config OK!\r\n");
        }
    }

    return HAL_OK;
}






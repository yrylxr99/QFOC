
#include "mt6701.h"
#include "spi.h"
#include "motor_port.h"

#include <stdio.h>
#include <stdint.h>

/* ============================================================
 * MT6701 SSI驱动
 *
 * MCU: STM32F405
 * SPI: SPI3
 * Mode: SPI Mode 1
 * Frame: 24bit
 * DMA: TX + RX
 * 
 *
 * 角度14bit + 状态4bit + CRC6
 *
 * ============================================================ */

#define MT_TWO_PI       6.2831853071795864769f

/* ================= DMA缓冲区 ================= */

/* TX只用来产生24个SPI时钟 */
static uint8_t mt_tx[3] = {0x00, 0x00, 0x00};

/* RX实际接收SSI数据 */
static uint8_t mt_rx[3] = {0x00, 0x00, 0x00};

/* 最后收到的数据帧 */
static volatile uint8_t mt_frame[3] = {0, 0, 0};

/* ================= 驱动状态 ================= */

typedef enum
{
    MT_DRV_IDLE = 0,
    MT_DRV_TRANSFER,
    MT_DRV_FAULT

} MT_DriverState_t;

static volatile MT_DriverState_t mt_state = MT_DRV_IDLE;

/* ================= 角度数据 ================= */

static volatile uint16_t mt_raw = 0;

static volatile uint8_t mt_status = 0;
static volatile uint8_t mt_crc_rx = 0;
static volatile uint8_t mt_crc_calc = 0;

static volatile uint8_t mt_valid = 0;

/* ================= 时间 ================= */

static volatile uint32_t mt_tick = 0;
static volatile uint32_t mt_start_tick = 0;
static volatile uint32_t mt_valid_tick = 0;

/* ================= 统计 ================= */

static volatile uint32_t mt_start_count = 0;
static volatile uint32_t mt_complete_count = 0;

static volatile uint32_t mt_ok_count = 0;
static volatile uint32_t mt_busy_count = 0;

static volatile uint32_t mt_crc_error_count = 0;
static volatile uint32_t mt_mag_error_count = 0;

static volatile uint32_t mt_spi_error_count = 0;
static volatile uint32_t mt_timeout_count = 0;
static volatile uint32_t mt_recovery_count = 0;

static volatile uint32_t mt_last_spi_error = 0;
static volatile uint32_t mt_last_start_ret = 0;

/* ============================================================
 * CRC6计算
 *
 * CRC6 polynomial: x^6 + x + 1
 * 多项式低6位：0x03
 *
 * 输入：
 * 14bit角度 + 4bit状态，共18bit
 * MSB first
 * ============================================================ */

static uint8_t MT_CRC6(uint32_t data18)
{
    uint8_t crc;
    uint8_t input;
    uint8_t feedback;
    int8_t i;

    crc = 0;

    data18 &= 0x3FFFFUL;

    for (i = 17; i >= 0; i--)
    {
        input = (uint8_t)((data18 >> i) & 1UL);

        feedback = (uint8_t)(
            ((crc >> 5) & 1U) ^ input
        );

        crc = (uint8_t)((crc << 1) & 0x3FU);

        if (feedback)
        {
            crc ^= 0x03U;
        }
    }

    return (uint8_t)(crc & 0x3FU);
}

/* ============================================================
 * 检查磁场状态
 *
 * Mg[1:0]:
 * 0 = Normal
 * 1 = Too Strong
 * 2 = Too Weak
 * 3 = Reserved
 *
 * Mg[3] = Loss of Track
 *
 * Mg[2] 是Push Button，不作为磁场故障
 * ============================================================ */

static uint8_t MT_MagneticValid(uint8_t status)
{
    uint8_t magnetic;

    magnetic = (uint8_t)(status & 0x03U);

    if (magnetic != 0U)
    {
        return 0;
    }

    if ((status & 0x08U) != 0U)
    {
        return 0;
    }

    return 1;
}

/* ============================================================
 * 判断SPI及DMA是否全部就绪
 * ============================================================ */

static uint8_t MT_HardwareReady(void)
{
    if (HAL_SPI_GetState(&hspi3) != HAL_SPI_STATE_READY)
    {
        return 0;
    }

    if (hspi3.hdmarx == NULL ||
        hspi3.hdmatx == NULL)
    {
        return 0;
    }

    if (HAL_DMA_GetState(hspi3.hdmarx) !=
        HAL_DMA_STATE_READY)
    {
        return 0;
    }

    if (HAL_DMA_GetState(hspi3.hdmatx) !=
        HAL_DMA_STATE_READY)
    {
        return 0;
    }

    return 1;
}

/* ============================================================
 * 解码一帧24bit数据
 *
 * bit23~10：角度14bit
 * bit9~6：状态4bit
 * bit5~0：CRC6
 * ============================================================ */

static void MT_DecodeFrame(void)
{
    uint32_t frame;
    uint32_t data18;

    uint16_t raw;
    uint8_t status;
    uint8_t crc_rx;
    uint8_t crc_calc;

    /* 保存原始帧 */
    mt_frame[0] = mt_rx[0];
    mt_frame[1] = mt_rx[1];
    mt_frame[2] = mt_rx[2];

    frame =
        ((uint32_t)mt_rx[0] << 16) |
        ((uint32_t)mt_rx[1] << 8) |
        ((uint32_t)mt_rx[2]);

    raw = (uint16_t)((frame >> 10) & 0x3FFFU);

    status = (uint8_t)((frame >> 6) & 0x0FU);

    crc_rx = (uint8_t)(frame & 0x3FU);

    data18 = (frame >> 6) & 0x3FFFFUL;

    crc_calc = MT_CRC6(data18);

    mt_status = status;
    mt_crc_rx = crc_rx;
    mt_crc_calc = crc_calc;

    /* CRC错误：不更新角度 */
    if (crc_rx != crc_calc)
    {
        mt_crc_error_count++;
        return;
    }

    /* 磁场异常：不更新角度 */
    if (!MT_MagneticValid(status))
    {
        mt_mag_error_count++;
        return;
    }

    /* 收到有效角度 */
    mt_raw = raw;

    mt_valid_tick = mt_tick;
    mt_valid = 1;

    mt_ok_count++;

    /* 通知Motor模块 */
    MotorPort_NotifyEncoderUpdated();
}

/* ============================================================
 * 初始化
 *
 * 必须在MX_SPI3_Init()之后调用
 * ============================================================ */

void MT6701_Init(void)
{
    MT6701_CS_HIGH();

    mt_tx[0] = 0;
    mt_tx[1] = 0;
    mt_tx[2] = 0;

    mt_rx[0] = 0;
    mt_rx[1] = 0;
    mt_rx[2] = 0;

    mt_frame[0] = 0;
    mt_frame[1] = 0;
    mt_frame[2] = 0;

    mt_raw = 0;
    mt_status = 0;
    mt_crc_rx = 0;
    mt_crc_calc = 0;

    mt_valid = 0;

    mt_tick = 0;
    mt_start_tick = 0;
    mt_valid_tick = 0;

    mt_start_count = 0;
    mt_complete_count = 0;

    mt_ok_count = 0;
    mt_busy_count = 0;

    mt_crc_error_count = 0;
    mt_mag_error_count = 0;

    mt_spi_error_count = 0;
    mt_timeout_count = 0;
    mt_recovery_count = 0;

    mt_last_spi_error = 0;
    mt_last_start_ret = 0;

    mt_state = MT_DRV_IDLE;
}

/* ============================================================
 * 启动一次SPI DMA
 *
 * 只在硬件就绪且驱动空闲时执行
 * ============================================================ */

static void MT_StartDMA(void)
{
    HAL_StatusTypeDef ret;

    if (mt_state != MT_DRV_IDLE)
    {
        mt_busy_count++;
        return;
    }

    if (!MT_HardwareReady())
    {
        mt_busy_count++;
        return;
    }

    mt_state = MT_DRV_TRANSFER;

    mt_start_tick = mt_tick;

    /* 清除接收缓冲区，方便排查 */
    mt_rx[0] = 0;
    mt_rx[1] = 0;
    mt_rx[2] = 0;

    MT6701_CS_LOW();

    ret = HAL_SPI_TransmitReceive_DMA(
        &hspi3,
        mt_tx,
        mt_rx,
        MT6701_FRAME_SIZE
    );

    mt_last_start_ret = (uint32_t)ret;

    if (ret == HAL_OK)
    {
        mt_start_count++;
        return;
    }

    /* 启动失败 */
    MT6701_CS_HIGH();

    mt_state = MT_DRV_IDLE;

    if (ret == HAL_BUSY)
    {
        mt_busy_count++;
    }
    else
    {
        mt_spi_error_count++;
        mt_last_spi_error = HAL_SPI_GetError(&hspi3);
    }
}

/* ============================================================
 * 
 *
 * 不阻塞等待SPI
 * ============================================================ */

void MT6701_TimerIRQ(void)
{
    mt_tick++;

    /* 进入硬件故障后，不再覆盖DMA内存 */
    if (mt_state == MT_DRV_FAULT)
    {
        return;
    }

    /* DMA正在传输 */
    if (mt_state == MT_DRV_TRANSFER)
    {
        if ((uint32_t)(mt_tick - mt_start_tick) <
            MT6701_TIMEOUT_TICKS)
        {
            return;
        }

        /* DMA超过3ms仍未进入应用完成回调 */
        mt_timeout_count++;

        /*
         * 如果HAL和两个DMA都已经READY，
         * 说明底层不再传输，可安全清理本驱动状态。
         *
         * 对于你的最新日志：
         * SPI_STATE=READY
         * RX_DMA=READY
         * TX_DMA=READY
         * NDTR=0
         *
         * 这条恢复分支尤其重要。
         */
        if (MT_HardwareReady())
        {
            MT6701_CS_HIGH();

            mt_recovery_count++;

            mt_state = MT_DRV_IDLE;

            /* 本次不立即重启，下一次TIM5再启动 */
            return;
        }

        /*
         * 真正的底层超时：
         * HAL或DMA尚未恢复READY。
         *
         * 不在TIM5中断里调用阻塞式HAL_SPI_Abort，
         * 也不强制关闭正在工作的DMA。
         */
        MT6701_CS_HIGH();

        mt_last_spi_error = HAL_SPI_GetError(&hspi3);

        mt_state = MT_DRV_FAULT;

        return;
    }

    /* 正常启动下一帧 */
    MT_StartDMA();
}

/* ============================================================
 * HAL SPI DMA完成回调
 *
 * 由DMA中断 -> HAL内部处理 -> 此函数
 * ============================================================ */

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != SPI3)
    {
        return;
    }

    mt_complete_count++;

    /* DMA完成后释放片选 */
    MT6701_CS_HIGH();

    if (mt_state != MT_DRV_TRANSFER)
    {
        return;
    }

    mt_state = MT_DRV_IDLE;

    /* 解析并发布角度 */
    MT_DecodeFrame();
}

/* ============================================================
 * HAL SPI错误回调
 * ============================================================ */

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != SPI3)
    {
        return;
    }

    mt_spi_error_count++;

    mt_last_spi_error = HAL_SPI_GetError(hspi);

    MT6701_CS_HIGH();

    /*
     * 只有HAL与DMA均READY时才允许下次启动，
     * 否则保持故障，避免覆盖仍在使用的DMA缓冲区。
     */
    if (MT_HardwareReady())
    {
        mt_state = MT_DRV_IDLE;
    }
    else
    {
        mt_state = MT_DRV_FAULT;
    }
}

/* ============================================================
 * HAL SPI Abort完成回调
 *
 * 本驱动不主动在TIM5中断中Abort，
 * 保留此回调用于其他安全恢复流程。
 * ============================================================ */

void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != SPI3)
    {
        return;
    }

    MT6701_CS_HIGH();

    if (MT_HardwareReady())
    {
        mt_recovery_count++;
        mt_state = MT_DRV_IDLE;
    }
    else
    {
        mt_state = MT_DRV_FAULT;
    }
}

/* ============================================================
 * 角度获取
 * ============================================================ */

uint16_t MT6701_GetLatestRawAngle(void)
{
    return mt_raw;
}

float MT6701_GetLatestDegree(void)
{
    return ((float)mt_raw) *
           (360.0f / 16384.0f);
}

float MT6701_GetLatestRad(void)
{
    return ((float)mt_raw) *
           (MT_TWO_PI / 16384.0f);
}

/* ============================================================
 * 有效性
 * ============================================================ */

uint8_t MT6701_HasValidAngle(void)
{
    return mt_valid;
}

uint8_t MT6701_IsFresh(uint32_t max_age_ms)
{
    if (!mt_valid)
    {
        return 0;
    }

    return ((uint32_t)(mt_tick - mt_valid_tick)
            <= max_age_ms);
}

uint8_t MT6701_IsBusy(void)
{
    return (mt_state == MT_DRV_TRANSFER);
}

/* ============================================================
 * 状态及数据
 * ============================================================ */

uint8_t MT6701_GetStatus(void)
{
    return mt_status;
}

uint8_t MT6701_GetLastCRC(void)
{
    return mt_crc_rx;
}

uint8_t MT6701_GetCalcCRC(void)
{
    return mt_crc_calc;
}

void MT6701_GetLastFrame(uint8_t frame[3])
{
    if (frame == 0)
    {
        return;
    }

    frame[0] = mt_frame[0];
    frame[1] = mt_frame[1];
    frame[2] = mt_frame[2];
}

/* ============================================================
 * 统计接口
 * ============================================================ */

uint32_t MT6701_GetStartCount(void)
{
    return mt_start_count;
}

uint32_t MT6701_GetCompleteCount(void)
{
    return mt_complete_count;
}

uint32_t MT6701_GetSuccessCount(void)
{
    return mt_ok_count;
}

uint32_t MT6701_GetBusyCount(void)
{
    return mt_busy_count;
}

uint32_t MT6701_GetCRCErrorCount(void)
{
    return mt_crc_error_count;
}

uint32_t MT6701_GetMagErrorCount(void)
{
    return mt_mag_error_count;
}

uint32_t MT6701_GetSPIErrorCount(void)
{
    return mt_spi_error_count;
}

uint32_t MT6701_GetTimeoutCount(void)
{
    return mt_timeout_count;
}

uint32_t MT6701_GetRecoveryCount(void)
{
    return mt_recovery_count;
}

uint32_t MT6701_GetLastSPIError(void)
{
    return mt_last_spi_error;
}

uint8_t MT6701_GetDriverState(void)
{
    return (uint8_t)mt_state;
}

/* ============================================================
 * 串口调试
 *
 * 只允许在普通任务或主循环调用
 * 不要在TIM5或SPI DMA中断中printf
 * ============================================================ */

void MT6701_PrintDebug(void)
{
    uint8_t rx[3];

    MT6701_GetLastFrame(rx);

    printf(
        "\r\nMT6701 RAW=%u DEG=%.2f STATUS=0x%02X\r\n",
        MT6701_GetLatestRawAngle(),
        MT6701_GetLatestDegree(),
        MT6701_GetStatus()
    );

    printf(
        "RX=%02X %02X %02X CRC=%02X/%02X\r\n",
        rx[0],
        rx[1],
        rx[2],
        MT6701_GetLastCRC(),
        MT6701_GetCalcCRC()
    );

    printf(
        "START=%lu COMPLETE=%lu OK=%lu BUSY=%lu\r\n",
        (unsigned long)MT6701_GetStartCount(),
        (unsigned long)MT6701_GetCompleteCount(),
        (unsigned long)MT6701_GetSuccessCount(),
        (unsigned long)MT6701_GetBusyCount()
    );

    printf(
        "CRC_ERR=%lu MAG_ERR=%lu SPI_ERR=%lu "
        "TIMEOUT=%lu REC=%lu STATE=%u\r\n",
        (unsigned long)MT6701_GetCRCErrorCount(),
        (unsigned long)MT6701_GetMagErrorCount(),
        (unsigned long)MT6701_GetSPIErrorCount(),
        (unsigned long)MT6701_GetTimeoutCount(),
        (unsigned long)MT6701_GetRecoveryCount(),
        MT6701_GetDriverState()
    );

    printf(
        "SPI_STATE=%lu SPI_ERROR=0x%08lX "
        "LAST_START=%lu LAST_SPI_ERR=0x%08lX\r\n",
        (unsigned long)HAL_SPI_GetState(&hspi3),
        (unsigned long)HAL_SPI_GetError(&hspi3),
        (unsigned long)mt_last_start_ret,
        (unsigned long)MT6701_GetLastSPIError()
    );
}

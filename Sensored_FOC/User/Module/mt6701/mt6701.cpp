
#include "spi.h"
#include "config.h"
#include "user_math.h"
#include "mt6701.hpp"

// MT6701 的 18 位角度/状态字段 CRC6，多项式 x^6 + x + 1，与原版一致。
static uint8_t MT6701_CalculateCRC(uint32_t data)
{
    uint8_t crc = 0;
    for (int bit_index = 17; bit_index >= 0; --bit_index)
    {
        const uint8_t bit = (data >> bit_index) & 1U;
        crc <<= 1;
        if ((crc >> 6) ^ bit)
        {
            crc ^= 0x43U;
        }
        crc &= 0x3FU;
    }
    return crc;
}

static bool MT6701_StartRead(MT6701_c *encoder)
{
    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_RESET);
    if (HAL_SPI_TransmitReceive_DMA(&hspi1, encoder->mt6701_rx_data,
                                   encoder->mt6701_rx_data, 3) != HAL_OK)
    {
        encoder->dma_start_error_count = encoder->dma_start_error_count + 1U;
        HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_SET);
        return false;
    }
    return true;
}

/* 回调函数---------------------------------------------------------------------------------------------------------*/
/**
 * @brief SPI传输完成回调函数
 * @param hspi SPI句柄
 * @note 该函数在SPI传输完成后被调用，用于处理接收到的数据并启动下一次传输。
 */

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi->Instance == SPI1)
  {
    MT6701_c* mt6701 = MT6701_c::GetInstance();

    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_SET);    //关闭片选
    const uint32_t frame = (static_cast<uint32_t>(mt6701->mt6701_rx_data[0]) << 16)
                         | (static_cast<uint32_t>(mt6701->mt6701_rx_data[1]) << 8)
                         | mt6701->mt6701_rx_data[2];
    if (MT6701_CalculateCRC(frame >> 6) == (frame & 0x3FU))
    {
        const uint32_t angle_raw = frame >> 10;
        mt6701->encoder_angle = (2.0f * PI / 16384.0f) * angle_raw;
        mt6701->last_valid_tick_ms = HAL_GetTick();
        mt6701->valid_frame_count = mt6701->valid_frame_count + 1U;
        mt6701->angle_valid = true;
    }
    else
    {
        mt6701->crc_error_count = mt6701->crc_error_count + 1U;
    }

    MT6701_StartRead(mt6701); // 错帧不更新角度，继续接收下一帧
    return;
  }
}

/**
 * @brief SPI错误回调函数
 * @param hspi SPI句柄
 * @note 该函数在SPI传输发生错误时被调用，用于处理错误状态并尝试重新启动传输。
 */

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi->Instance == SPI1)
  {
    MT6701_c* mt6701 = MT6701_c::GetInstance();
    uint32_t error_code = hspi->ErrorCode;

    mt6701->mt6701_spi_error_status.none = (error_code == HAL_SPI_ERROR_NONE) ? 1U : 0U;
    mt6701->mt6701_spi_error_status.modf = (error_code & HAL_SPI_ERROR_MODF) ? 1U : 0U;
    mt6701->mt6701_spi_error_status.crc = (error_code & HAL_SPI_ERROR_CRC) ? 1U : 0U;
    mt6701->mt6701_spi_error_status.ovr = (error_code & HAL_SPI_ERROR_OVR) ? 1U : 0U;
#ifdef HAL_SPI_ERROR_FRE
    mt6701->mt6701_spi_error_status.fre = (error_code & HAL_SPI_ERROR_FRE) ? 1U : 0U;
#else
    mt6701->mt6701_spi_error_status.fre = 0U;
#endif
    mt6701->mt6701_spi_error_status.dma = (error_code & HAL_SPI_ERROR_DMA) ? 1U : 0U;

    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_SET);
    MT6701_StartRead(mt6701);
  }
  return;
}

/*--------------------------------------------------------------------------------------------------------- 回调函数*/

/**
     * @brief 获取底盘控制类的唯一实例
     * @return 底盘控制类指针
     * @note 单例在cpp里写会在此处创建，如果写在类里会在第一调用的地方出现，如果第一次调用时在中断或者回调里会出现问题，导致程序卡死
     */
    MT6701_c* MT6701_c::GetInstance()     //单例模式，返回类的唯一实例
    {
        static MT6701_c instance;
        return &instance;
    }
/* 函数定义    ---------------------------------------------------------------------------------------------------------*/
/***********************************************************************************************************************
 * @brief 底盘类构造函数
 *
 * @note 无
 **********************************************************************************************************************/
    MT6701_c::MT6701_c()
    {

    }

    /***********************************************************************************************************************
     * @brief 底盘类析构函数
     *
     * @note 写着玩的
     **********************************************************************************************************************/

    MT6701_c::~MT6701_c()
    {

    }




    
    bool MT6701_c::HasFreshAngle(uint32_t max_age_ms) const
    {
        const uint32_t sample_tick = last_valid_tick_ms;
        return angle_valid && HAL_GetTick() - sample_tick <= max_age_ms;
    }

    bool MT6701_c::MT6701_Init(void)
    {
        angle_valid = false;
        if (!MT6701_StartRead(this))
        {
            return false;
        }
        const uint32_t start_tick = HAL_GetTick();
        while (!angle_valid)
        {
            if (HAL_GetTick() - start_tick >= encoder_init_timeout_ms)
            {
                return false;
            }
            HAL_Delay(1);
        }
        return true;
    }


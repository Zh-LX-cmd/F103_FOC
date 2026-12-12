
#include "spi.h"
#include "config.h"
#include "user_math.h"
#include "mt6701.hpp"

// MT6701 的 18 位角度/状态字段 CRC6，多项式 x^6 + x + 1，与原版一致。
static uint8_t MT6701_CalculateCRC(uint32_t data)
{
    // 每次处理 6 位，64 字节常量表替代原来的 18 次逐位循环。
    static const uint8_t crc6_table[64] = {
        0x00U, 0x03U, 0x06U, 0x05U, 0x0CU, 0x0FU, 0x0AU, 0x09U,
        0x18U, 0x1BU, 0x1EU, 0x1DU, 0x14U, 0x17U, 0x12U, 0x11U,
        0x30U, 0x33U, 0x36U, 0x35U, 0x3CU, 0x3FU, 0x3AU, 0x39U,
        0x28U, 0x2BU, 0x2EU, 0x2DU, 0x24U, 0x27U, 0x22U, 0x21U,
        0x23U, 0x20U, 0x25U, 0x26U, 0x2FU, 0x2CU, 0x29U, 0x2AU,
        0x3BU, 0x38U, 0x3DU, 0x3EU, 0x37U, 0x34U, 0x31U, 0x32U,
        0x13U, 0x10U, 0x15U, 0x16U, 0x1FU, 0x1CU, 0x19U, 0x1AU,
        0x0BU, 0x08U, 0x0DU, 0x0EU, 0x07U, 0x04U, 0x01U, 0x02U
    };
    uint8_t crc = crc6_table[(data >> 12) & 0x3FU];
    crc = crc6_table[crc ^ ((data >> 6) & 0x3FU)];
    return crc6_table[crc ^ (data & 0x3FU)];
}

void MT6701_c::StartRead()
{
    // 上一帧未结束时跳过本次触发，不能重新操作正在传输的片选和缓冲区。
    if (hspi1.State != HAL_SPI_STATE_READY) return;
    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_RESET);
    if (HAL_SPI_TransmitReceive_DMA(&hspi1, mt6701_rx_data, mt6701_rx_data, 3) != HAL_OK)
        HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_SET);
}

/* 回调函数---------------------------------------------------------------------------------------------------------*/
/**
 * @brief SPI传输完成回调函数
 * @param hspi SPI句柄
 * @note 只解析本帧，下一次读取由 TIM3 定时启动。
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

  }
}

/**
 * @brief SPI错误回调函数
 * @param hspi SPI句柄
 * @note 记录错误并释放片选，等待下一次 TIM3 触发，不立即续传。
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
  }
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




    
    

    

    

    bool MT6701_c::MT6701_Init(void)
    {
        angle_valid = false;
        // TIM3 已在 Motor_Init 中启动，初始化和对齐期间也会定时读取。
        const uint32_t start_tick = HAL_GetTick();
        while (!angle_valid)
        {
            if (HAL_GetTick() - start_tick >= encoder_init_timeout_ms) return false;
            HAL_Delay(1);
        }
        return true;
    }


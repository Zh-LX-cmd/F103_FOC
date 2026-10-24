
#include "spi.h"
#include "arm_math.h"
#include "mt6701.hpp"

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
    int angle_raw = (mt6701->mt6701_rx_data[1] >> 2) | (mt6701->mt6701_rx_data[0] << 6);
    mt6701->encoder_angle = 2 * 3.1415926 * angle_raw / ((1 << 14) - 1);
    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_RESET);     //开启片选

    HAL_SPI_TransmitReceive_DMA(&hspi1, mt6701->mt6701_rx_data, mt6701->mt6701_rx_data, 3);  //读取下一次角度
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
    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_DMA(&hspi1, mt6701->mt6701_rx_data, mt6701->mt6701_rx_data, 3);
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


/* ===================== C 接口封装 (extern "C") ===================== */
/* 让 main.c 这类纯 C 文件能调用，内部转发到 C++ 单例 */
extern "C" {

    float MT6701_GetAngle(void)
    {
        return MT6701_c::GetInstance()->encoder_angle;
    }

    uint8_t *MT6701_GetRxBuffer(void)
    {
        return MT6701_c::GetInstance()->mt6701_rx_data;
    }

    void MT6701_StartRead(void)
    {
        HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, MT6701_CSN_Pin, GPIO_PIN_RESET);
        uint8_t *rx = MT6701_c::GetInstance()->mt6701_rx_data;
        HAL_SPI_TransmitReceive_DMA(&hspi1, rx, rx, 3);
        HAL_Delay(10);//延时一会，让角度变量被赋值，不然角度会是0
    }

}


/* USER CODE END 1 */

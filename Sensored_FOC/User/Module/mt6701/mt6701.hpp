#ifndef MT6701_HPP
#define MT6701_HPP

#include <stdint.h>

typedef struct
{
    uint8_t none;
    uint8_t modf;
    uint8_t crc;
    uint8_t ovr;
    uint8_t fre;
    uint8_t dma;
} MT6701_SPI_ErrorStatus_t;


class MT6701_c
{
    public:
        uint8_t mt6701_rx_data[3] = {};
        volatile float encoder_angle = 0.0f; // 机械角度，rad，范围 [0, 2π)
        volatile bool angle_valid = false;
        volatile uint32_t valid_frame_count = 0;
        volatile uint32_t crc_error_count = 0;
        volatile uint32_t last_valid_tick_ms = 0;
        volatile uint32_t dma_start_error_count = 0;
        volatile MT6701_SPI_ErrorStatus_t mt6701_spi_error_status;
        static MT6701_c* GetInstance(); 
        bool MT6701_Init(); // 等待首个 CRC 正确的数据帧，超时返回 false
        bool HasFreshAngle(uint32_t max_age_ms) const;
    private:
        MT6701_c();                 //私有化构造函数
        ~MT6701_c();

        // 禁用拷贝构造和赋值运算符
        MT6701_c(const MT6701_c&) = delete;
        MT6701_c& operator=(const MT6701_c&) = delete;
};

#endif

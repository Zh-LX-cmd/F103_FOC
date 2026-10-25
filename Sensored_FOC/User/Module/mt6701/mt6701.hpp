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
        uint8_t mt6701_rx_data[3];
        volatile float encoder_angle;
        volatile MT6701_SPI_ErrorStatus_t mt6701_spi_error_status;
        static MT6701_c* GetInstance(); 
        void MT6701_Init();
    private:
        MT6701_c();                 //私有化构造函数
        ~MT6701_c();

        // 禁用拷贝构造和赋值运算符
        MT6701_c(const MT6701_c&) = delete;
        MT6701_c& operator=(const MT6701_c&) = delete;
};

#endif

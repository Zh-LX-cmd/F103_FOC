#ifndef MT6701_H
#define MT6701_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* C 接口封装：供 main.c 等 C 文件调用，内部转发到 C++ 单例 MT6701_c */

/* 获取当前编码器角度（弧度，范围 0 ~ 2π） */
float MT6701_GetAngle(void);

/* 获取 SPI 接收缓冲区指针（3 字节，用于 HAL_SPI_TransmitReceive_DMA） */
uint8_t *MT6701_GetRxBuffer(void);

/* 启动一次 DMA 读取（main 初始化时调用一次，之后由回调自动续读） */
void MT6701_StartRead(void);

#ifdef __cplusplus
}
#endif

#endif /* MT6701_H */

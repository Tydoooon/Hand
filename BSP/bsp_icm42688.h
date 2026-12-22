#ifndef BSP_ICM42688_H
#define BSP_ICM42688_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 在 MX_GPIO_Init() 和 MX_SPI2_Init() 之后调用，释放低有效片选。 */
void BSP_ICM42688_Init(void);

/* 一次阻塞式全双工传输对应一个完整的片选周期，长度单位为字节。 */
bool BSP_ICM42688_Transfer(const uint8_t *tx, uint8_t *rx, uint16_t length);
void BSP_ICM42688_DelayMs(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif

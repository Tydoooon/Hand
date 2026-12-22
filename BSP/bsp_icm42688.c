#include "bsp_icm42688.h"
#include "main.h"
#include "spi.h"

#include <stddef.h>

#define SPI_TIMEOUT_MS  10U

void BSP_ICM42688_Init(void)
{
    //保证上电CS为高，但可以通过初始化解决
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_SET);
}

bool BSP_ICM42688_Transfer(const uint8_t *tx, uint8_t *rx, uint16_t length)
{
    if (tx == NULL || rx == NULL || length == 0U)
    {
        return false;
    }

    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, length, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_SET);

    return status == HAL_OK;
}

void BSP_ICM42688_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}

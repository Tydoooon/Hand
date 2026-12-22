#include "bsp_usart.h"
#include "main.h"
#include "usart.h"
#include "dev_icm42688.h"

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 100);
    return len;
}

#include "app_usart.h"
#include "dev_icm42688.h"
#include "bsp_usart.h"

ICM42688_Data imu;

void APP_ICMDate_Send(void)
{
    if (ICM42688_Init() == ICM42688_OK)
    {
        while (1)
        {
            if (ICM42688_Read(&imu) == ICM42688_OK)
            {
                // imu.accel_g[0~2]   三轴加速度，g
                // imu.gyro_dps[0~2]  三轴角速度，°/s
                // imu.temp_c         温度，℃
                printf("accel_g:%.2f,%.2f,%.2f | gyro_dps:%.2f,%.2f,%.2f | temp:%.2f\r\n",
                imu.accel_g[0],imu.accel_g[1],imu.accel_g[2],
                imu.gyro_dps[0],imu.gyro_dps[1],imu.gyro_dps[2],
                imu.temp_c);
            }

            HAL_Delay(150);
        }
    }
}

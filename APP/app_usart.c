#include "app_usart.h"
#include "dev_icm42688.h"
#include "bsp_usart.h"
#include "app_icm42688.h"
#include "main.h"

ICM42688_Data imu;
APP_ICM42688_Angles angles = {0};

void APP_ICMDate_Send(void)
{
    if (ICM42688_Init() == ICM42688_OK)
    {
        
        while (1)
        {
            if (ICM42688_Read(&imu) == ICM42688_OK)
            {
                APP_ICM42688_UpdateAngles(&imu,HAL_GetTick(),&angles);
                // printf("accel_g:%.2f,%.2f,%.2f | gyro_dps:%.2f,%.2f,%.2f | temp:%.2f\r\n",
                // imu.accel_g[0],imu.accel_g[1],imu.accel_g[2],
                // imu.gyro_dps[0],imu.gyro_dps[1],imu.gyro_dps[2],
                // imu.temp_c);

                printf("%.2f,%.2f,%.2f\n",
                    angles.roll_deg,
                    angles.pitch_deg,
                    angles.yaw_deg);
            }
        }
    }
}

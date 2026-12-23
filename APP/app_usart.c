#include "app_usart.h"
#include "dev_icm42688.h"
#include "bsp_usart.h"
#include "app_icm42688.h"
#include "main.h"

void APP_ICMDate_Send(void)
{ 
    static float roll = 0, pitch = 0, yaw = 0;
    roll = return_roll();
    pitch = return_pitch();
    yaw = return_yaw();

    // roll = return_ax();
    // pitch = return_ay();
    // yaw = return_az();

    printf("%.2f,%.2f,%.2f\n",
            roll,
            pitch,
            yaw);
}

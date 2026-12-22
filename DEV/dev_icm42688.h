#ifndef DEV_ICM42688_H
#define DEV_ICM42688_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    ICM42688_OK = 0,
    ICM42688_NO_DATA,          /* 暂无新样本，可在下次轮询时重试 */
    ICM42688_ERR_ARGUMENT,
    ICM42688_ERR_NOT_INITIALIZED,
    ICM42688_ERR_SPI,
    ICM42688_ERR_ID,
    ICM42688_ERR_RESET,
    ICM42688_ERR_CONFIG
} ICM42688_Status;

/* 所有三轴数组均按传感器自身的 X、Y、Z 排列。 */
typedef struct
{
    int16_t temp_raw;
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    float temp_c;          /* 芯片温度，摄氏度 */
    float accel_g[3];      /* 加速度，g */
    float gyro_dps[3];     /* 角速度，度/秒 */
} ICM42688_Data;

/* 在 MX_GPIO_Init()、MX_SPI2_Init() 后调用，阻塞等待传感器启动。
 * ICM-42688-P，低噪声模式，1 kHz，量程为 ±16 g 和 ±2000 度/秒。 */
ICM42688_Status ICM42688_Init(void);

/* 轮询并读取最新一组数据，不等待下一个采样周期。仅成功时更新 data。 */
ICM42688_Status ICM42688_Read(ICM42688_Data *data);

#ifdef __cplusplus
}
#endif

#endif

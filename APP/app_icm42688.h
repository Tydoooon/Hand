#ifndef APP_ICM42688_H
#define APP_ICM42688_H

#include "dev_icm42688.h"

#include <stdbool.h>
#include <stdint.h>

#define APP_ICM42688_CALIBRATION_MAX_SAMPLES 256U

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float roll_deg;     /* 横滚角，±180° */
    float pitch_deg;    /* 俯仰角，±90° */
    float yaw_deg;      /* 相对初始方向的偏航角 */
    uint32_t last_tick_ms;
    bool initialized;
} APP_ICM42688_Angles;

/* 零漂校准结果。校准时传感器应保持静止，且 Z 轴朝上。 */
typedef struct
{
    float accel_bias_g[3];
    float gyro_bias_dps[3];
    bool valid;
} APP_ICM42688_Calibration;

/* 首次使用时将 angles 清零，之后每次读取成功都传入同一对象和当前毫秒时间戳。
 * 以水平时 Z 轴朝上为准，适用于静止或缓慢转动。 */
bool APP_ICM42688_UpdateAngles(const ICM42688_Data *imu, uint32_t tick_ms,
                               APP_ICM42688_Angles *angles);

/* 检测imu返回数据是否正常 */
void APP_ICMStart_updateangles(uint32_t tick_ms);

/* 测得角度返回接口 */
float return_roll(void);
float return_pitch(void);
float return_yaw(void);

/* 返回 n 个样本的平均值。参数无效时返回 NAN。 */
float mean(const float *x, uint16_t n);

/* 根据一组静止样本计算加速度计和陀螺仪零偏。
 * accel_bias_g 为测量平均值与 [0, 0, 1 g] 的差值，gyro_bias_dps 为陀螺仪平均值。
 */
bool app_zerocali(const ICM42688_Data *samples, uint16_t sample_count,
                  APP_ICM42688_Calibration *calibration);

/* 从当前测量值中扣除校准得到的零偏。 */
void APP_ICM42688_ApplyCalibration(ICM42688_Data *imu,
                                   const APP_ICM42688_Calibration *calibration);

/* 判断当前陀螺仪值扣除零偏后是否仍处于零漂阈值内。 */
bool APP_ICM42688_IsZeroDrift(const ICM42688_Data *imu,
                              const APP_ICM42688_Calibration *calibration,
                              float threshold_dps);

/* 返回最近一帧数据的零漂判断结果。 */
bool APP_ICM42688_GetZeroDriftStatus(void);
/* 采集校准样本。返回 true 表示本次上电的校准已经完成，后续无需再次调用。 */
bool APP_ICM_Celi_Task(void);

#ifdef __cplusplus
}
#endif

#endif

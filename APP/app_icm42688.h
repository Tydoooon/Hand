#ifndef APP_ICM42688_H
#define APP_ICM42688_H

#include "dev_icm42688.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float roll_deg;     /* 横滚角，±180° */
    float pitch_deg;    /* 俯仰角，±90° */
    float yaw_deg;      /* 相对初始方向的偏航角，±180° */
    uint32_t last_tick_ms;
    bool initialized;
} APP_ICM42688_Angles;

/* 首次使用时将 angles 清零，之后每次读取成功都传入同一个对象和当前毫秒时间戳。
 * 以水平时 Z 轴朝上为准，适用于静止或缓慢转动。偏航角从 0° 开始，会累积漂移。
 * 俯仰角绝对值超过约 84° 时仅更新俯仰角。参数无效或加速度为零时返回 false。 */
bool APP_ICM42688_UpdateAngles(const ICM42688_Data *imu, uint32_t tick_ms,
                               APP_ICM42688_Angles *angles);

#ifdef __cplusplus
}
#endif

#endif

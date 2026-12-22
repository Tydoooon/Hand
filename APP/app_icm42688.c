#include "app_icm42688.h"

#include <math.h>
#include <stddef.h>

#define RAD_TO_DEG 57.2957795f

bool APP_ICM42688_UpdateAngles(const ICM42688_Data *imu, uint32_t tick_ms,
                               APP_ICM42688_Angles *angles)
{
    if (imu == NULL || angles == NULL)
    {
        return false;
    }

    const float ax = imu->accel_g[0];
    const float ay = imu->accel_g[1];
    const float az = imu->accel_g[2];
    const float gy = imu->gyro_dps[1];
    const float gz = imu->gyro_dps[2];
    const float yz_sq = ay * ay + az * az;
    const float norm_sq = ax * ax + yz_sq;

    if (norm_sq == 0.0f || !isfinite(norm_sq) || !isfinite(gy) || !isfinite(gz))
    {
        return false;
    }

    angles->pitch_deg = atan2f(-ax, sqrtf(yz_sq)) * RAD_TO_DEG;

    /* yz_sq / norm_sq = cos²(pitch)。接近竖直时保留横滚和偏航，避免除以接近零的数。 */
    if (yz_sq > 0.01f * norm_sq)
    {
        angles->roll_deg = atan2f(ay, az) * RAD_TO_DEG;

        if (angles->initialized)
        {
            /* 无符号时间差允许毫秒计数器回绕。 */
            const float dt_s = (tick_ms - angles->last_tick_ms) * 0.001f;
            /* ZYX 偏航角速度 = (gy*sin(roll) + gz*cos(roll)) / cos(pitch)。 */
            const float yaw_dps = (gy * ay + gz * az) * sqrtf(norm_sq) / yz_sq;
            angles->yaw_deg = remainderf(angles->yaw_deg + yaw_dps * dt_s, 360.0f);
        }
    }

    angles->last_tick_ms = tick_ms;
    angles->initialized = true;
    return true;
}

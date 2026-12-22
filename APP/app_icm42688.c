#include "app_icm42688.h"
#include "dev_icm42688.h"

#include <math.h>
#include <stddef.h>

#define RAD_TO_DEG 57.2957795f
/* 逐轴复用，避免在校准函数中申请较大的栈数组。 */
static float calibration_axis_samples[APP_ICM42688_CALIBRATION_MAX_SAMPLES];
//存放imu读取的数据以及陀螺仪计算出来的角度
ICM42688_Data imu;
APP_ICM42688_Angles angles = {0};
static APP_ICM42688_Calibration calibration;
static bool zero_drift;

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

    /* 接近竖直时保留横滚和偏航，避免除以接近零的数。 */
    if (yz_sq > 0.01f * norm_sq)
    {
        angles->roll_deg = atan2f(ay, az) * RAD_TO_DEG;

        if (angles->initialized)
        {
            /* 无符号时间差允许毫秒计数器回绕。 */
            const float dt_s = (tick_ms - angles->last_tick_ms) * 0.001f;
            /* ZYX 偏航角速度。 */
            const float yaw_dps = (gy * ay + gz * az) * sqrtf(norm_sq) / yz_sq;
            angles->yaw_deg = remainderf(angles->yaw_deg + yaw_dps * dt_s, 360.0f);
        }
    }

    angles->last_tick_ms = tick_ms;
    angles->initialized = true;
    return true;
}

void APP_ICMStart_updateangles(uint32_t tick_ms)
{
    if (ICM42688_Read(&imu) == ICM42688_OK)
    {
        if (calibration.valid)
        {
            zero_drift = APP_ICM42688_IsZeroDrift(&imu, &calibration, 0.5f);
            APP_ICM42688_ApplyCalibration(&imu, &calibration);
        }
        APP_ICM42688_UpdateAngles(&imu,tick_ms,&angles);
    }
}

float return_roll(void)
{
    return angles.roll_deg;
}
float return_pitch(void)
{
    return angles.pitch_deg;
}
float return_yaw(void)
{
    return angles.yaw_deg;
}

float mean(const float *x, uint16_t n)
{
    if (x == NULL || n == 0U)
    {
        return NAN;
    }

    float sum = 0.0f;
    for (uint16_t i = 0U; i < n; ++i)
    {
        if (!isfinite(x[i]))
        {
            return NAN;
        }
        sum += x[i];
    }

    return sum / (float)n;
}

bool app_zerocali(const ICM42688_Data *samples, uint16_t sample_count,
                  APP_ICM42688_Calibration *calibration)
{
    if (samples == NULL || calibration == NULL || sample_count == 0U ||
        sample_count > APP_ICM42688_CALIBRATION_MAX_SAMPLES)
    {
        return false;
    }

    APP_ICM42688_Calibration result = {0};

    for (uint8_t axis = 0U; axis < 3U; ++axis)
    {
        for (uint16_t i = 0U; i < sample_count; ++i)
        {
            calibration_axis_samples[i] = samples[i].gyro_dps[axis];
        }
        result.gyro_bias_dps[axis] = mean(calibration_axis_samples, sample_count);

        for (uint16_t i = 0U; i < sample_count; ++i)
        {
            calibration_axis_samples[i] = samples[i].accel_g[axis];
        }
        const float accel_mean = mean(calibration_axis_samples, sample_count);
        result.accel_bias_g[axis] = accel_mean - ((axis == 2U) ? 1.0f : 0.0f);

        if (!isfinite(result.gyro_bias_dps[axis]) ||
            !isfinite(result.accel_bias_g[axis]))
        {
            return false;
        }
    }

    result.valid = true;
    *calibration = result;
    return true;
}

void APP_ICM42688_ApplyCalibration(ICM42688_Data *imu,
                                   const APP_ICM42688_Calibration *calibration)
{
    if (imu == NULL || calibration == NULL || !calibration->valid)
    {
        return;
    }

    for (uint8_t axis = 0U; axis < 3U; ++axis)
    {
        imu->accel_g[axis] -= calibration->accel_bias_g[axis];
        imu->gyro_dps[axis] -= calibration->gyro_bias_dps[axis];
    }
}

bool APP_ICM42688_IsZeroDrift(const ICM42688_Data *imu,
                              const APP_ICM42688_Calibration *calibration,
                              float threshold_dps)
{
    if (imu == NULL || calibration == NULL || !calibration->valid ||
        !isfinite(threshold_dps) || threshold_dps < 0.0f)
    {
        return false;
    }

    for (uint8_t axis = 0U; axis < 3U; ++axis)
    {
        const float corrected_rate = imu->gyro_dps[axis] - calibration->gyro_bias_dps[axis];
        if (!isfinite(corrected_rate) || fabsf(corrected_rate) > threshold_dps)
        {
            return false;
        }
    }

    return true;
}

bool APP_ICM42688_GetZeroDriftStatus(void)
{
    return zero_drift;
}


/* Task 部分。每次任务调用采集一帧，校准成功后返回 true。 */
#define CALI_COUNT 128U

//存放检测到的样品值
static ICM42688_Data cali_samples[CALI_COUNT];
//存放陀螺仪校准计算值
static uint16_t cali_sample_count;

bool APP_ICM_Celi_Task(void)
{
    /* 中断只置位 icm_flag，SPI 读取和计算放在主循环中执行。 */
    if (ICM42688_Read(&imu) != ICM42688_OK)
    {
        return false;
    }

    if (calibration.valid)
    {
        return true;
    }

    cali_samples[cali_sample_count] = imu;
    ++cali_sample_count;

    if (cali_sample_count < CALI_COUNT)
    {
        return false;
    }

    if (!app_zerocali(cali_samples, CALI_COUNT, &calibration))
    {
        /* 本轮数据无效，重新收集 128 帧。 */
        cali_sample_count = 0U;
        return false;
    }

    return true;
}

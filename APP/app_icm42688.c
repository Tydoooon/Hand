#include "app_icm42688.h"
#include "dev_icm42688.h"

#include <math.h>
#include <stddef.h>

#define RAD_TO_DEG 57.2957795f
/* 初始调参值。重力方向为单位向量，偏航角单位为度。 */
#define GRAVITY_PROCESS_VARIANCE_PER_S  0.0004f
#define GRAVITY_MEASUREMENT_VARIANCE    0.0004f
#define ACCEL_TOLERANCE_G               0.15f
#define YAW_PROCESS_VARIANCE_PER_S      25.0f
#define YAW_MEASUREMENT_VARIANCE        1.0f
/* 逐轴复用，避免在校准函数中申请较大的栈数组。 */
static float calibration_axis_samples[APP_ICM42688_CALIBRATION_MAX_SAMPLES];
//存放imu读取的数据以及陀螺仪计算出来的角度
ICM42688_Data imu;
APP_ICM42688_Angles angles = {0};
static APP_ICM42688_Calibration calibration;
static bool zero_drift;

static void apply_mount_orientation(ICM42688_Data *data)
{
#if APP_ICM42688_MOUNT_ORIENTATION == APP_ICM42688_MOUNT_DEFAULT
    (void)data;
#elif APP_ICM42688_MOUNT_ORIENTATION == APP_ICM42688_MOUNT_FLIP_X
    data->accel_g[1] = -data->accel_g[1];
    data->accel_g[2] = -data->accel_g[2];
    data->gyro_dps[1] = -data->gyro_dps[1];
    data->gyro_dps[2] = -data->gyro_dps[2];
#elif APP_ICM42688_MOUNT_ORIENTATION == APP_ICM42688_MOUNT_FLIP_Y
    data->accel_g[0] = -data->accel_g[0];
    data->accel_g[2] = -data->accel_g[2];
    data->gyro_dps[0] = -data->gyro_dps[0];
    data->gyro_dps[2] = -data->gyro_dps[2];
#else
#error "Unsupported APP_ICM42688_MOUNT_ORIENTATION"
#endif
}

/* 用陀螺仪将上一帧的单位重力向量转到本帧机体系，再按卡尔曼增益修正。 */
static void update_gravity(const ICM42688_Data *imu, float dt_s, float norm_g,
                           APP_ICM42688_Angles *angles)
{
    float *g = angles->gravity;
    const float wx = imu->gyro_dps[0] / RAD_TO_DEG;
    const float wy = imu->gyro_dps[1] / RAD_TO_DEG;
    const float wz = imu->gyro_dps[2] / RAD_TO_DEG;
    const float speed = sqrtf(wx * wx + wy * wy + wz * wz);
    if (speed > 0.0f)
    {
        /* Rodrigues 旋转公式，机体系中的重力沿角速度反方向转动。 */
        const float x = wx / speed, y = wy / speed, z = wz / speed;
        const float c = cosf(speed * dt_s), s = sinf(speed * dt_s);
        const float along = (1.0f - c) * (x * g[0] + y * g[1] + z * g[2]);
        const float gx = c * g[0] + along * x - s * (y * g[2] - z * g[1]);
        const float gy = c * g[1] + along * y - s * (z * g[0] - x * g[2]);
        g[2] = c * g[2] + along * z - s * (x * g[1] - y * g[0]);
        g[0] = gx;
        g[1] = gy;
    }

    /* 三个分量采用相同的噪声方差。加速度幅值偏离 1 g 时只作预测。 */
    angles->gravity_variance += GRAVITY_PROCESS_VARIANCE_PER_S * dt_s;
    if (fabsf(norm_g - 1.0f) <= ACCEL_TOLERANCE_G)
    {
        const float gain = angles->gravity_variance /
                           (angles->gravity_variance + GRAVITY_MEASUREMENT_VARIANCE);
        for (uint8_t i = 0U; i < 3U; ++i)
        {
            g[i] += gain * (imu->accel_g[i] / norm_g - g[i]);
        }
        angles->gravity_variance = gain * GRAVITY_MEASUREMENT_VARIANCE;
    }

    const float length = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    if (length > 0.0f)
    {
        for (uint8_t i = 0U; i < 3U; ++i)
        {
            g[i] /= length;
        }
    }
}

bool APP_ICM42688_UpdateAngles(const ICM42688_Data *imu, uint32_t tick_ms,
                               APP_ICM42688_Angles *angles)
{
    if (imu == NULL || angles == NULL)
    {
        return false;
    }

    const float ax = imu->accel_g[0], ay = imu->accel_g[1], az = imu->accel_g[2];
    const float norm_g = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(norm_g) || !isfinite(imu->gyro_dps[0]) ||
        !isfinite(imu->gyro_dps[1]) || !isfinite(imu->gyro_dps[2]))
    {
        return false;
    }

    /* 无符号减法允许毫秒计数器回绕。第一帧只确定初始姿态。 */
    float dt_s = 0.0f;
    if (!angles->initialized)
    {
        if (fabsf(norm_g - 1.0f) > ACCEL_TOLERANCE_G)
        {
            return false;
        }
        for (uint8_t i = 0U; i < 3U; ++i)
        {
            angles->gravity[i] = imu->accel_g[i] / norm_g;
        }
        angles->gravity_variance = GRAVITY_MEASUREMENT_VARIANCE;
        angles->integrated_yaw_deg = angles->yaw_deg;
        angles->yaw_variance = YAW_MEASUREMENT_VARIANCE;
    }
    else
    {
        dt_s = (tick_ms - angles->last_tick_ms) * 0.001f;
        if (dt_s == 0.0f)
        {
            return true;
        }
        update_gravity(imu, dt_s, norm_g, angles);
    }

    const float *g = angles->gravity;
    const float yz_sq = g[1] * g[1] + g[2] * g[2];
    angles->pitch_deg = atan2f(-g[0], sqrtf(yz_sq)) * RAD_TO_DEG;
    /* 接近竖直时 ZYX 横滚和偏航不能独立确定，保留上次输出。 */
    if (yz_sq > 0.01f)
    {
        angles->roll_deg = atan2f(g[1], g[2]) * RAD_TO_DEG;
        const float yaw_dps = (imu->gyro_dps[1] * g[1] + imu->gyro_dps[2] * g[2]) / yz_sq;
        angles->integrated_yaw_deg = remainderf(angles->integrated_yaw_deg + yaw_dps * dt_s, 360.0f);
        /* 对相对偏航角做标量卡尔曼平滑，跨 ±180° 时取最短角差。 */
        if (dt_s > 0.0f)
        {
            const float variance = angles->yaw_variance + YAW_PROCESS_VARIANCE_PER_S * dt_s;
            const float gain = variance / (variance + YAW_MEASUREMENT_VARIANCE);
            const float error = remainderf(angles->integrated_yaw_deg - angles->yaw_deg, 360.0f);
            angles->yaw_deg = remainderf(angles->yaw_deg + gain * error, 360.0f);
            angles->yaw_variance = gain * YAW_MEASUREMENT_VARIANCE;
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
        apply_mount_orientation(&imu);
        if (calibration.valid)
        {
            zero_drift = APP_ICM42688_IsZeroDrift(&imu, &calibration, 0.5f);
            APP_ICM42688_ApplyCalibration(&imu, &calibration);
        }
        APP_ICM42688_UpdateAngles(&imu, tick_ms, &angles);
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
float return_ax(void)
{
    return imu.accel_g[0];
}
float return_ay(void)
{
    return imu.accel_g[1];
}
float return_az(void)
{
    return imu.accel_g[2];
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

    apply_mount_orientation(&imu);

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

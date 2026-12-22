#include "dev_icm42688.h"
#include "bsp_icm42688.h"
#include "main.h"

#include <string.h>

/* ICM-42688-P，DS-000347，User Bank 0。 */
#define REG_DEVICE_CONFIG     0x11U
#define REG_TEMP_DATA1        0x1DU
#define REG_INT_STATUS        0x2DU
#define REG_PWR_MGMT0         0x4EU
#define REG_GYRO_CONFIG0      0x4FU
#define REG_ACCEL_CONFIG0     0x50U
#define REG_WHO_AM_I          0x75U
#define REG_BANK_SEL          0x76U

#define SPI_READ_BIT          0x80U
#define WHO_AM_I_VALUE        0x47U
#define SOFT_RESET            0x01U
#define INT_RESET_DONE        0x10U
#define INT_DATA_READY        0x08U
#define PWR_ACCEL_GYRO_LN     0x0FU
#define GYRO_2000DPS_1KHZ     0x06U
#define ACCEL_16G_1KHZ        0x06U
#define GYRO_LSB_PER_DPS      16.4f
#define ACCEL_LSB_PER_G       2048.0f
#define SAMPLE_BYTES          14U

static bool initialized;

static bool write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t tx[2] = {reg, value};
    uint8_t rx[2];
    return BSP_ICM42688_Transfer(tx, rx, sizeof(tx));
}

static bool read_regs(uint8_t reg, uint8_t *data, uint16_t length)
{
    const uint8_t tx[1U + SAMPLE_BYTES] = {reg | SPI_READ_BIT};
    uint8_t rx[sizeof(tx)];

    if (length > SAMPLE_BYTES || !BSP_ICM42688_Transfer(tx, rx, length + 1U))
    {
        return false;
    }

    /* 发送地址时收到的首字节无效。 */
    memcpy(data, &rx[1], length);
    return true;
}

static int16_t read_be16(const uint8_t *bytes)
{
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

ICM42688_Status ICM42688_Init(void)
{
    uint8_t id;
    uint8_t status;
    uint8_t config[3];

    initialized = false;
    BSP_ICM42688_Init();
    BSP_ICM42688_DelayMs(2U);  /* 上电后至少等待 1 ms 才能访问寄存器。 */

    if (!write_reg(REG_BANK_SEL, 0U) || !read_regs(REG_WHO_AM_I, &id, 1U))
    {
        return ICM42688_ERR_SPI;
    }
    if (id != WHO_AM_I_VALUE)
    {
        return ICM42688_ERR_ID;
    }

    if (!write_reg(REG_DEVICE_CONFIG, SOFT_RESET))
    {
        return ICM42688_ERR_SPI;
    }
    BSP_ICM42688_DelayMs(2U);
    if (!read_regs(REG_INT_STATUS, &status, 1U))
    {
        return ICM42688_ERR_SPI;
    }
    if ((status & INT_RESET_DONE) == 0U)
    {
        return ICM42688_ERR_RESET;
    }

    if (!write_reg(REG_GYRO_CONFIG0, GYRO_2000DPS_1KHZ) ||
        !write_reg(REG_ACCEL_CONFIG0, ACCEL_16G_1KHZ) ||
        !write_reg(REG_PWR_MGMT0, PWR_ACCEL_GYRO_LN))
    {
        return ICM42688_ERR_SPI;
    }

    /* 开启后 200 us 内禁止写寄存器，陀螺仪至少保持开启 45 ms。 */
    BSP_ICM42688_DelayMs(50U);
    if (!read_regs(REG_PWR_MGMT0, config, sizeof(config)))
    {
        return ICM42688_ERR_SPI;
    }
    /* 0x4E 至 0x50 连续存放电源、陀螺仪和加速度计配置。 */
    if (config[0] != PWR_ACCEL_GYRO_LN || config[1] != GYRO_2000DPS_1KHZ ||
        config[2] != ACCEL_16G_1KHZ)
    {
        return ICM42688_ERR_CONFIG;
    }

    initialized = true;
    return ICM42688_OK;
}

ICM42688_Status ICM42688_Read(ICM42688_Data *data)
{
    uint8_t status;
    uint8_t raw[SAMPLE_BYTES];

    if (data == NULL)
    {
        return ICM42688_ERR_ARGUMENT;
    }
    if (!initialized)
    {
        return ICM42688_ERR_NOT_INITIALIZED;
    }
    if (!read_regs(REG_INT_STATUS, &status, 1U))
    {
        return ICM42688_ERR_SPI;
    }
    if ((status & INT_RESET_DONE) != 0U)
    {
        initialized = false;
        return ICM42688_ERR_RESET;
    }
    if ((status & INT_DATA_READY) == 0U)
    {
        return ICM42688_NO_DATA;
    }

    /* 一次连读 0x1D 至 0x2A，依次为温度、加速度 XYZ、角速度 XYZ。 */
    if (!read_regs(REG_TEMP_DATA1, raw, sizeof(raw)))
    {
        return ICM42688_ERR_SPI;
    }

    data->temp_raw = read_be16(&raw[0]);
    data->temp_c = (float)data->temp_raw / 132.48f + 25.0f;
    for (unsigned int i = 0; i < 3U; ++i)
    {
        data->accel_raw[i] = read_be16(&raw[2U + 2U * i]);
        data->gyro_raw[i] = read_be16(&raw[8U + 2U * i]);
        data->accel_g[i] = (float)data->accel_raw[i] / ACCEL_LSB_PER_G;
        data->gyro_dps[i] = (float)data->gyro_raw[i] / GYRO_LSB_PER_DPS;
    }

    return ICM42688_OK;
}

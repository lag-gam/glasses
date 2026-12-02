#include "mpu6050.h"
#include "board.h"
#include "config.h"

#define MPU_ADDR        (0x68u << 1)    /* AD0 low */
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_INT_PIN_CFG 0x37
#define REG_INT_ENABLE  0x38
#define REG_ACCEL_XOUT  0x3B
#define REG_PWR_MGMT_1  0x6B
#define REG_WHO_AM_I    0x75

#define I2C_TIMEOUT_MS  5

static int wr(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

int mpu_init(void)
{
    uint8_t who = 0;
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &who, 1, I2C_TIMEOUT_MS) != HAL_OK)
        return -1;

    if (wr(REG_PWR_MGMT_1, 0x80))          /* device reset */
        return -1;
    HAL_Delay(100);
    int err = 0;
    err |= wr(REG_PWR_MGMT_1, 0x01);       /* wake, clock from X gyro PLL */
    HAL_Delay(10);
    err |= wr(REG_CONFIG, 0x03);           /* DLPF 44 Hz -> gyro output 1 kHz */
    err |= wr(REG_SMPLRT_DIV, (uint8_t)(1000 / IMU_RATE_HZ - 1));
    err |= wr(REG_GYRO_CFG, 0x08);         /* +-500 dps */
    err |= wr(REG_ACCEL_CFG, 0x00);        /* +-2 g */
    err |= wr(REG_INT_PIN_CFG, 0x10);      /* active high, push-pull, 50 us pulse, clear on read */
    err |= wr(REG_INT_ENABLE, 0x01);       /* data ready */
    return err ? -1 : who;
}

int mpu_read(mpu_raw_t *r)
{
    uint8_t b[14];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_ACCEL_XOUT, I2C_MEMADD_SIZE_8BIT, b, sizeof b, I2C_TIMEOUT_MS) != HAL_OK)
        return -1;
    int16_t *v = &r->ax;
    for (int i = 0; i < 7; i++)
        v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    return 0;
}

void mpu_to_sample(const mpu_raw_t *r, imu_sample_t *s)
{
    s->acc[0] = (float)r->ax / MPU_ACCEL_LSB_PER_G;
    s->acc[1] = (float)r->ay / MPU_ACCEL_LSB_PER_G;
    s->acc[2] = (float)r->az / MPU_ACCEL_LSB_PER_G;
    s->gyr[0] = (float)r->gx / MPU_GYRO_LSB_PER_DPS;
    s->gyr[1] = (float)r->gy / MPU_GYRO_LSB_PER_DPS;
    s->gyr[2] = (float)r->gz / MPU_GYRO_LSB_PER_DPS;
}

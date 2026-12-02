#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "head.h"

typedef struct {
    int16_t ax, ay, az, temp, gx, gy, gz;
} mpu_raw_t;

/* Configures 100 Hz output, +-2 g, +-500 dps, 44 Hz DLPF, data-ready INT.
 * Returns the WHO_AM_I value read (0x68 for a genuine part), or -1 on I2C error. */
int  mpu_init(void);

/* Burst-reads the 14 data bytes. Returns 0 on success. */
int  mpu_read(mpu_raw_t *r);

void mpu_to_sample(const mpu_raw_t *r, imu_sample_t *s);

#endif

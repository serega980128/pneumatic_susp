#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} mpu6050_data_t;

uint8_t mpu6050_init(void);
uint8_t mpu6050_read(mpu6050_data_t *out);

#endif

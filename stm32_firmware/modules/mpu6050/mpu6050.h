#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} mpu6050_data_t;

typedef struct {
    int16_t roll_x10;  /* deg * 10 (complementary filter) */
    int16_t pitch_x10; /* deg * 10 */
    uint16_t acc_mg;   /* |a| in milli-g (1000 = 1 g) */
    uint8_t online;    /* sensor answered on I2C */
    uint8_t valid;     /* gyro bias calibrated + filter running */
    uint16_t irq_count; /* EXTI8 data-ready interrupts seen */
} mpu6050_result_t;

uint8_t mpu6050_init(void);
uint8_t mpu6050_read(mpu6050_data_t *out);
/* Periodic processing (call ~every main loop); samples at 50 Hz, calibrates
 * gyro zero for the first 40 samples (~0.8 s while stationary). */
void mpu6050_poll(uint32_t now_ms);
void mpu6050_get(mpu6050_result_t *out);
void mpu6050_calib_restart(void);

#endif

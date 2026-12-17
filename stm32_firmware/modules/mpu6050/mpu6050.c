#include "mpu6050.h"
#include "i2c3.h"

#define MPU_ADDR     0x68u
#define REG_WHO_AM_I 0x75u
#define REG_PWR_MGMT_1 0x6Bu
#define REG_ACCEL_CFG  0x1Cu
#define REG_GYRO_CFG   0x1Bu
#define REG_ACCEL_XOUT 0x3Bu

uint8_t mpu6050_init(void)
{
    uint8_t who = 0;
    if (!i2c3_read_regs(MPU_ADDR, REG_WHO_AM_I, &who, 1) || who != 0x68u) {
        return 0;
    }
    uint8_t ok = 1;
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x00u)); /* wake, clock=gyro X */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_ACCEL_CFG, 0x10u));  /* +/-8g */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_GYRO_CFG, 0x08u));   /* +/-500 dps */
    return ok;
}

uint8_t mpu6050_read(mpu6050_data_t *out)
{
    uint8_t buf[14];
    if (!i2c3_read_regs(MPU_ADDR, REG_ACCEL_XOUT, buf, 14)) {
        return 0;
    }
    out->ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    out->ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    out->az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    out->gx = (int16_t)(((uint16_t)buf[8] << 8) | buf[9]);
    out->gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    out->gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);
    return 1;
}

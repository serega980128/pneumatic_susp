#include "mpu6050.h"
#include "i2c3.h"
#include <math.h>
#include <string.h>

#define MPU_ADDR     0x68u
#define REG_SMPLRT_DIV 0x19u
#define REG_CONFIG     0x1Au
#define REG_GYRO_CFG   0x1Bu
#define REG_ACCEL_CFG  0x1Cu
#define REG_INT_PIN_CFG 0x37u
#define REG_INT_ENABLE 0x38u
#define REG_ACCEL_XOUT 0x3Bu
#define REG_PWR_MGMT_1 0x6Bu
#define REG_WHO_AM_I   0x75u

/* Range set in init: +/-8 g (4096 LSB/g), +/-500 dps (65.5 LSB/(deg/s)). */
#define MPU_ACC_LSB_PER_G   4096.0f
#define MPU_GYRO_LSB_PER_DPS 65.5f
#define MPU_PERIOD_MS       20u
#define MPU_CALIB_N         40u
#define MPU_RAD_TO_DEG      57.29578f

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_BASE     0x40021000u
#define RCC_AHB2ENR  (RCC_BASE + 0x4Cu)
#define RCC_APB2ENR  (RCC_BASE + 0x60u)
#define GPIOA_BASE   0x48000000u
#define GPIOA_MODER  (GPIOA_BASE + 0x00u)
#define GPIOA_PUPDR  (GPIOA_BASE + 0x0Cu)
#define SYSCFG_BASE  0x40010000u
#define SYSCFG_EXTICR3 (SYSCFG_BASE + 0x10u)
#define EXTI_BASE    0x40010400u
#define EXTI_IMR1    (EXTI_BASE + 0x00u)
#define EXTI_RTSR1   (EXTI_BASE + 0x08u)
#define EXTI_FTSR1   (EXTI_BASE + 0x0Cu)
#define EXTI_PR1     (EXTI_BASE + 0x14u)
#define NVIC_ISER0   (0xE000E100u)
#define NVIC_IPR     (0xE000E400u)
#define MPU_INT_LINE (1u << 8)   /* PA8 / EXTI8 */
#define EXTI8_IRQn   23u         /* EXTI5_9 vector */

static uint8_t s_online;
static uint8_t s_cal_done;
static uint32_t s_last_ms;
static uint32_t s_retry_ms;
static int32_t s_sum_gx, s_sum_gy, s_sum_gz;
static int32_t s_sum_ax, s_sum_ay, s_sum_az;
static uint16_t s_cal_n;
static float s_bgx, s_bgy, s_bgz;
static float s_acc_scale = 1.0f;
static float s_roll_deg;
static float s_pitch_deg;
static uint16_t s_acc_mg;
static volatile uint16_t s_irq_count;
static volatile uint8_t s_drdy;

static void exti_init(void)
{
    REG32(RCC_AHB2ENR) |= (1u << 0);   /* GPIOAEN */
    REG32(RCC_APB2ENR) |= (1u << 0);   /* SYSCFGEN */
    uint32_t m = REG32(GPIOA_MODER);
    m &= ~(3u << 16);                  /* PA8 input */
    REG32(GPIOA_MODER) = m;
    uint32_t p = REG32(GPIOA_PUPDR);
    p = (p & ~(3u << 16)) | (2u << 16); /* pull-down (MPU INT active high) */
    REG32(GPIOA_PUPDR) = p;
    uint32_t ex = REG32(SYSCFG_EXTICR3);
    ex &= ~0xFu;                       /* EXTI8 = PA */
    REG32(SYSCFG_EXTICR3) = ex;
    REG32(EXTI_FTSR1) &= ~MPU_INT_LINE;
    REG32(EXTI_RTSR1) |= MPU_INT_LINE;
    REG32(EXTI_PR1) = MPU_INT_LINE;
    REG32(EXTI_IMR1) |= MPU_INT_LINE;
    REG32(NVIC_IPR + EXTI8_IRQn) = 0x80u;
    REG32(NVIC_ISER0) = (1u << EXTI8_IRQn);
}

void EXTI5_9_IRQHandler(void)
{
    uint32_t pr = REG32(EXTI_PR1);
    if ((pr & MPU_INT_LINE) != 0u) {
        REG32(EXTI_PR1) = MPU_INT_LINE;
        s_irq_count++;
        s_drdy = 1;
    }
}

uint8_t mpu6050_init(void)
{
    uint8_t who = 0;
    if (!i2c3_read_regs(MPU_ADDR, REG_WHO_AM_I, &who, 1) || who != 0x68u) {
        s_online = 0;
        return 0;
    }
    uint8_t ok = 1;
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x00u)); /* wake, clock=gyro X */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_SMPLRT_DIV, 19u));     /* 1 kHz/(1+19) = 50 Hz */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_CONFIG, 0x03u));       /* DLPF ~44 Hz */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_ACCEL_CFG, 0x10u));    /* +/-8g */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_GYRO_CFG, 0x08u));     /* +/-500 dps */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_INT_PIN_CFG, 0x00u));  /* active high push-pull pulse */
    ok = (uint8_t)(ok & i2c3_write_reg(MPU_ADDR, REG_INT_ENABLE, 0x01u));   /* Data Ready interrupt */
    s_online = ok;
    if (ok) {
        exti_init();
        s_irq_count = 0;
        mpu6050_calib_restart();
    }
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

void mpu6050_calib_restart(void)
{
    s_cal_done = 0;
    s_cal_n = 0;
    s_sum_gx = s_sum_gy = s_sum_gz = 0;
    s_sum_ax = s_sum_ay = s_sum_az = 0;
    s_acc_scale = 1.0f;
    s_roll_deg = 0.0f;
    s_pitch_deg = 0.0f;
    s_acc_mg = 0;
    s_last_ms = 0;
}

void mpu6050_poll(uint32_t now_ms)
{
    if (!s_online) {
        if ((int32_t)(now_ms - s_retry_ms) >= 0) {
            s_retry_ms = now_ms + 2000u;
            (void)mpu6050_init();
        }
        return;
    }
    if (s_drdy) {
        s_drdy = 0; /* data-ready IRQ: process immediately */
    } else if (s_last_ms != 0u && (uint32_t)(now_ms - s_last_ms) < 30u) {
        return; /* fallback timer if EXTI not firing */
    }
    float dt = (s_last_ms != 0u) ? (float)(now_ms - s_last_ms) / 1000.0f : 0.02f;
    s_last_ms = now_ms;
    if (dt < 0.002f) dt = 0.002f;
    if (dt > 0.2f) dt = 0.2f;

    mpu6050_data_t d;
    if (!mpu6050_read(&d)) {
        return;
    }
    if (!s_cal_done) {
        /* Average ~40 samples (0.8 s) while stationary: gyro zero + accel
         * scale normalised to 1 g (gravity magnitude is 1 g in any pose). */
        s_sum_gx += d.gx;
        s_sum_gy += d.gy;
        s_sum_gz += d.gz;
        s_sum_ax += d.ax;
        s_sum_ay += d.ay;
        s_sum_az += d.az;
        s_cal_n++;
        if (s_cal_n >= MPU_CALIB_N) {
            float n = (float)s_cal_n;
            s_bgx = (float)s_sum_gx / n;
            s_bgy = (float)s_sum_gy / n;
            s_bgz = (float)s_sum_gz / n;
            float axg = (float)s_sum_ax / n / MPU_ACC_LSB_PER_G;
            float ayg = (float)s_sum_ay / n / MPU_ACC_LSB_PER_G;
            float azg = (float)s_sum_az / n / MPU_ACC_LSB_PER_G;
            float norm = sqrtf(axg * axg + ayg * ayg + azg * azg);
            s_acc_scale = (norm > 0.5f && norm < 1.5f) ? (1.0f / norm) : 1.0f;
            axg *= s_acc_scale; ayg *= s_acc_scale; azg *= s_acc_scale;
            s_roll_deg = atan2f(ayg, azg) * MPU_RAD_TO_DEG;
            s_pitch_deg = atan2f(-axg, sqrtf(ayg * ayg + azg * azg)) * MPU_RAD_TO_DEG;
            s_cal_done = 1;
        }
        return;
    }

    float axg = (float)d.ax / MPU_ACC_LSB_PER_G * s_acc_scale;
    float ayg = (float)d.ay / MPU_ACC_LSB_PER_G * s_acc_scale;
    float azg = (float)d.az / MPU_ACC_LSB_PER_G * s_acc_scale;
    float acc = sqrtf(axg * axg + ayg * ayg + azg * azg);
    s_acc_mg = (uint16_t)(acc * 1000.0f + 0.5f);

    float gx = ((float)d.gx - s_bgx) / MPU_GYRO_LSB_PER_DPS;
    float gy = ((float)d.gy - s_bgy) / MPU_GYRO_LSB_PER_DPS;
    float roll_acc = atan2f(ayg, azg) * MPU_RAD_TO_DEG;
    float pitch_acc = atan2f(-axg, sqrtf(ayg * ayg + azg * azg)) * MPU_RAD_TO_DEG;
    s_roll_deg = 0.98f * (s_roll_deg + gx * dt) + 0.02f * roll_acc;
    s_pitch_deg = 0.98f * (s_pitch_deg + gy * dt) + 0.02f * pitch_acc;
}

void mpu6050_get(mpu6050_result_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->online = s_online;
    out->valid = (uint8_t)(s_online && s_cal_done);
    out->irq_count = s_irq_count;
    if (s_cal_done) {
        out->roll_x10 = (int16_t)(s_roll_deg * 10.0f);
        out->pitch_x10 = (int16_t)(s_pitch_deg * 10.0f);
        out->acc_mg = s_acc_mg;
    }
}

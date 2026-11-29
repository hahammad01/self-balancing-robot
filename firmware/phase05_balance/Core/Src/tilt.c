#include "tilt.h"
#include "mpu6500.h"
#include <math.h>

#define RAD_TO_DEG  57.29578f    /* 180 / pi */

HAL_StatusTypeDef Tilt_Calibrate(Tilt *t, I2C_HandleTypeDef *hi2c)
{
    MPU_Raw  r;
    double   sum = 0.0, sum_sq = 0.0;   /* double is margin, not required: a float32
                                           check at the logged biases agreed within
                                           0.005 deg/s (see docs/phase-05-record.md) */
    uint32_t valid = 0;
    float    acc_first = 0.0f, acc_last = 0.0f;

    t->angle        = 0.0f;
    t->rate         = 0.0f;
    t->gyro_bias    = 0.0f;
    t->cal_sd_dps   = 0.0f;
    t->cal_tilt_deg = 0.0f;
    t->read_errors  = 0;

    /* The robot must not move during this (about 2-4 s). */
    for (uint32_t i = 0; i < TILT_CAL_SAMPLES; i++) {
        if (MPU_ReadRaw(hi2c, &r) == HAL_OK) {
            double g = (double)r.gx;
            float acc = atan2f((float)r.ay, (float)r.az) * RAD_TO_DEG;
            if (valid == 0) acc_first = acc;
            acc_last = acc;
            sum    += g;
            sum_sq += g * g;
            valid++;
        } else {
            t->read_errors++;
        }
        HAL_Delay(1);
    }
    t->cal_valid = valid;
    if (valid < TILT_CAL_MIN_VALID)
        return HAL_ERROR;

    /* Stillness check. Measured gyro X spread: 0.05 deg/s at rest (control/phase05-loop-rate.csv),
       2.3 deg/s hand-held at the balance point (control/p4-setpoint.csv). Averaging moving data would bake the
       motion into gyro_bias and shift the filtered angle by bias_error x tau for the
       whole run (seen 28-29 Nov: bias -650 and +238 LSB instead of about -300). */
    double mean = sum / (double)valid;
    double var  = sum_sq / (double)valid - mean * mean;
    if (var < 0.0) var = 0.0;
    t->cal_sd_dps   = (float)sqrt(var) / GYRO_LSB_PER_DPS;
    t->cal_tilt_deg = fabsf(acc_last - acc_first);
    if (t->cal_sd_dps > TILT_CAL_MAX_SD_DPS || t->cal_tilt_deg > TILT_CAL_MAX_TILT_DEG)
        return HAL_BUSY;

    t->gyro_bias = (float)mean;

    /* Start from the accelerometer angle instead of 0 deg. */
    if (MPU_ReadRaw(hi2c, &r) != HAL_OK) {
        t->read_errors++;
        return HAL_ERROR;
    }
    t->angle = atan2f((float)r.ay, (float)r.az) * RAD_TO_DEG;
    return HAL_OK;
}

HAL_StatusTypeDef Tilt_Update(Tilt *t, I2C_HandleTypeDef *hi2c, float dt)
{
    MPU_Raw r;

    if (MPU_ReadRaw(hi2c, &r) != HAL_OK) {
        t->read_errors++;
        return HAL_ERROR;        /* angle and rate keep their last values */
    }

    float acc_angle = atan2f((float)r.ay, (float)r.az) * RAD_TO_DEG;

    /* Gyro sign: not negated. In the Phase 3 logs (control/) the gyro-only angle and the
       accelerometer angle move in the same direction with this sign; the run logged with
       the rate negated ("(-ve gyrorate)tilt_log.csv") shows them moving opposite ways.
       Axis on the chassis (28 Nov 2026, p4-tilt-axes.csv + video): a Y-axis build
       (atan2(-ax, az), +gy) read about 0 deg for a forward/back tip about the axle and
       -35 deg for a sideways tip, so the axle-pitch axis is sensor X. This X mapping is
       the correct one for the as-built mount. */
    t->rate = ((float)r.gx - t->gyro_bias) / GYRO_LSB_PER_DPS;

    float alpha = expf(-dt / TILT_TAU_S);
    t->angle = alpha * (t->angle + t->rate * dt) + (1.0f - alpha) * acc_angle;

    return HAL_OK;
}

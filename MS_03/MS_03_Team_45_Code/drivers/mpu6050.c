#include "mpu6050.h"

#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"

#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B

#define GYRO_LSB_PER_DPS 131.0f    // +-250 deg/s range
#define FILTER_ALPHA     0.98f     // how much to trust the gyro vs. accelerometer
#define RAD_TO_DEG       57.29578f

static i2c_inst_t *mpu_i2c;
static uint8_t mpu_addr;

static float gyro_bias[3];
static float yaw, pitch, roll;
static float pitch_zero, roll_zero;
static absolute_time_t last_time;

static bool write_reg(uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    return i2c_write_blocking(mpu_i2c, mpu_addr, buf, 2, false) == 2;
}

static bool read_raw(int16_t accel[3], int16_t gyro[3]) {
    uint8_t reg = REG_ACCEL_XOUT_H;
    uint8_t buf[14];
    if (i2c_write_blocking(mpu_i2c, mpu_addr, &reg, 1, true) != 1) return false;
    if (i2c_read_blocking(mpu_i2c, mpu_addr, buf, 14, false) != 14) return false;
    for (int i = 0; i < 3; i++) {
        accel[i] = (int16_t)((buf[i * 2] << 8) | buf[i * 2 + 1]);
        gyro[i]  = (int16_t)((buf[8 + i * 2] << 8) | buf[8 + i * 2 + 1]);  // skip temp
    }
    return true;
}

static void accel_angles(const int16_t a[3], float *p, float *r) {
    float ax = a[0], ay = a[1], az = a[2];
    *r = atan2f(ay, az) * RAD_TO_DEG;
    *p = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}

static bool probe(uint8_t addr) {
    uint8_t dummy;
    mpu_addr = addr;
    uint8_t reg = REG_PWR_MGMT_1;
    if (i2c_write_blocking(mpu_i2c, addr, &reg, 1, true) != 1) return false;
    return i2c_read_blocking(mpu_i2c, addr, &dummy, 1, false) == 1;
}

bool mpu6050_init(i2c_inst_t *i2c, uint sda_pin, uint scl_pin) {
    mpu_i2c = i2c;
    i2c_init(mpu_i2c, 100 * 1000);   // 100 kHz: bus is shared with the LCD backpack (PCF8574 max)
    gpio_set_function(sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(sda_pin);
    gpio_pull_up(scl_pin);

    // Retry: the first transfer right after switching the pins to I2C can glitch
    bool found = false;
    for (int attempt = 0; attempt < 5 && !found; attempt++) {
        found = probe(0x68) || probe(0x69);
        if (!found) sleep_ms(20);
    }
    if (!found) return false;

    write_reg(REG_PWR_MGMT_1, 0x01);    // wake up, clock = gyro X PLL
    sleep_ms(100);
    write_reg(REG_SMPLRT_DIV, 0x00);
    write_reg(REG_CONFIG, 0x03);        // digital low-pass ~44 Hz (less servo jitter)
    write_reg(REG_GYRO_CONFIG, 0x00);   // +-250 deg/s
    write_reg(REG_ACCEL_CONFIG, 0x00);  // +-2 g
    sleep_ms(50);
    return true;
}

bool mpu6050_calibrate(void) {
    const int samples = 300;                 // 1.5 s
    float sum[3] = {0}, sq[3] = {0}, p_sum = 0, r_sum = 0;
    float p_first = 0, r_first = 0, p_last = 0, r_last = 0;
    int16_t a[3], g[3];
    int n = 0;
    for (int i = 0; i < samples; i++) {
        if (read_raw(a, g)) {
            float p, r;
            accel_angles(a, &p, &r);
            if (n == 0) { p_first = p; r_first = r; }
            p_last = p; r_last = r;
            for (int k = 0; k < 3; k++) { sum[k] += g[k]; sq[k] += (float)g[k] * g[k]; }
            p_sum += p;
            r_sum += r;
            n++;
        }
        sleep_ms(5);
    }
    if (n < samples / 2) {
        printf("MPU calib FAIL: only %d/%d I2C reads succeeded\n", n, samples);
        return false;
    }

    // Reject the calibration if the sensor moved: gyro readings must be steady
    // (std-dev < ~1.5 deg/s) and the tilt must not have changed (< 3 deg).
    const float max_std = 1.5f * GYRO_LSB_PER_DPS;
    for (int k = 0; k < 3; k++) {
        float mean = sum[k] / n;
        float var = sq[k] / n - mean * mean;
        if (var > max_std * max_std) {
            printf("MPU calib FAIL: gyro axis %d std=%.2f dps (max 1.5), mean=%.1f raw\n",
                   k, sqrtf(var) / GYRO_LSB_PER_DPS, mean);
            return false;
        }
    }
    if (fabsf(p_last - p_first) > 3.0f || fabsf(r_last - r_first) > 3.0f) {
        printf("MPU calib FAIL: tilt changed pitch %.1f -> %.1f, roll %.1f -> %.1f (max 3 deg)\n",
               p_first, p_last, r_first, r_last);
        return false;
    }

    for (int k = 0; k < 3; k++) gyro_bias[k] = sum[k] / n;
    pitch_zero = p_sum / n;
    roll_zero  = r_sum / n;
    pitch = pitch_zero;
    roll  = roll_zero;
    yaw   = 0;
    last_time = get_absolute_time();
    return true;
}

bool mpu6050_update(mpu6050_angles_t *out) {
    int16_t a[3], g[3];
    if (!read_raw(a, g)) return false;

    absolute_time_t now = get_absolute_time();
    float dt = absolute_time_diff_us(last_time, now) / 1e6f;
    last_time = now;
    if (dt <= 0 || dt > 0.5f) dt = 0.01f;   // first call / long pause

    float gx = (g[0] - gyro_bias[0]) / GYRO_LSB_PER_DPS;   // roll rate
    float gy = (g[1] - gyro_bias[1]) / GYRO_LSB_PER_DPS;   // pitch rate
    float gz = (g[2] - gyro_bias[2]) / GYRO_LSB_PER_DPS;   // yaw rate

    float acc_pitch, acc_roll;
    accel_angles(a, &acc_pitch, &acc_roll);

    roll  = FILTER_ALPHA * (roll  + gx * dt) + (1 - FILTER_ALPHA) * acc_roll;
    pitch = FILTER_ALPHA * (pitch + gy * dt) + (1 - FILTER_ALPHA) * acc_pitch;

    // Yaw = rotation about the vertical (gravity) axis, not the sensor's own Z axis.
    // Euler-rate formula: when the hand is rolled/pitched, part of the turn shows
    // up on the gyro's Y axis, and tilting must not be counted as yaw.
    float r = roll * (1.0f / RAD_TO_DEG), p = pitch * (1.0f / RAD_TO_DEG);
    float cp = cosf(p);
    if (fabsf(cp) < 0.17f) cp = (cp < 0 ? -0.17f : 0.17f);   // avoid blow-up near +-90 deg pitch
    float yaw_rate = (sinf(r) * gy + cosf(r) * gz) / cp;
    if (fabsf(yaw_rate) > 0.3f) yaw += yaw_rate * dt;   // small dead-band reduces drift
    if (yaw > 180.0f)  yaw -= 360.0f;                   // keep in -180..180
    if (yaw < -180.0f) yaw += 360.0f;

    out->yaw   = yaw;
    out->pitch = pitch - pitch_zero;
    out->roll  = roll  - roll_zero;
    return true;
}

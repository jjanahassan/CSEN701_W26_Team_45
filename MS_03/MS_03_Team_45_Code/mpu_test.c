// MPU-6050 only test: calibrates at boot, prints why it fails, then streams angles.
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "mpu6050.h"

int main(void) {
    stdio_init_all();
    sleep_ms(2500);
    printf("\n=== MPU test ===\n");

    // Raw bus check with timeouts, so a stuck bus is reported instead of hanging
    i2c_init(i2c0, 100 * 1000);
    gpio_set_function(16, GPIO_FUNC_I2C);
    gpio_set_function(17, GPIO_FUNC_I2C);
    gpio_pull_up(16);
    gpio_pull_up(17);
    printf("GP16(SDA)=%d GP17(SCL)=%d (both should be 1 when idle)\n", gpio_get(16), gpio_get(17));
    printf("I2C scan:");
    for (uint8_t addr = 8; addr < 120; addr++) {
        uint8_t d;
        if (i2c_read_timeout_us(i2c0, addr, &d, 1, false, 5000) >= 0) printf(" 0x%02X", addr);
    }
    printf("\n");

    printf("init...\n");
    bool ok = mpu6050_init(i2c0, 16, 17);
    printf("MPU-6050 %s\n", ok ? "found" : "NOT found");
    if (!ok) while (true) sleep_ms(1000);

    for (int attempt = 1; attempt <= 5; attempt++) {
        printf("calibration attempt %d - keep still\n", attempt);
        if (mpu6050_calibrate()) { printf("Calibration OK\n"); break; }
    }
    while (true) {
        mpu6050_angles_t a;
        if (mpu6050_update(&a)) printf("yaw %.1f pitch %.1f roll %.1f\n", a.yaw, a.pitch, a.roll);
        else printf("read error\n");
        sleep_ms(200);
    }
}

#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include "hardware/i2c.h"

// MPU-6050 accelerometer/gyroscope (GY-521 module) over I2C.
// Gives yaw/pitch/roll in degrees using a complementary filter:
//  - pitch & roll: gyro fused with the accelerometer (no drift)
//  - yaw: gyro only (the MPU-6050 has no compass, so yaw slowly drifts;
//    call mpu6050_calibrate() to re-zero it)

typedef struct {
    float yaw, pitch, roll;   // degrees, 0 = position at calibration
} mpu6050_angles_t;

// Returns false if no MPU-6050 answers at 0x68 (AD0 -> GND) or 0x69 (AD0 -> 3V3).
bool mpu6050_init(i2c_inst_t *i2c, uint sda_pin, uint scl_pin);

// Keep the sensor completely still while this runs (~1.5 s).
// Measures gyro offsets and makes the current orientation the zero point.
// Returns false (and changes nothing) if the sensor moved - call it again.
bool mpu6050_calibrate(void);

// Call regularly (e.g. every 10-20 ms). Returns false on an I2C error.
bool mpu6050_update(mpu6050_angles_t *out);

#endif

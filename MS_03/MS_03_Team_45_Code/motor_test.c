// Motor-only test. Builds as MS_02_motor_test.uf2 (separate from the main program).
// Loops forever: DC motor CW full, stop, CCW full, stop, then each servo sweeps.
// Open the USB serial monitor to see which step is running.
#include <stdio.h>
#include "pico/stdlib.h"
#include "dc_motor.h"
#include "servo.h"

#define MOTOR_EN_PIN  12   // L298N ENA
#define MOTOR_IN1_PIN 13   // L298N IN1
#define MOTOR_IN2_PIN 14   // L298N IN2

#define SERVO_YAW_PIN   18
#define SERVO_PITCH_PIN 19
#define SERVO_ROLL_PIN  26

static void sweep(const char *name, uint pin) {
    printf("servo %s (GP%u): 90 -> 45 -> 135 -> 90\n", name, pin);
    servo_write(pin, 90);  sleep_ms(600);
    servo_write(pin, 45);  sleep_ms(700);
    servo_write(pin, 135); sleep_ms(700);
    servo_write(pin, 90);  sleep_ms(600);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // time to open the serial monitor
    printf("\n=== motor test ===\n");

    dc_motor_init(MOTOR_EN_PIN, MOTOR_IN1_PIN, MOTOR_IN2_PIN);
    servo_init(SERVO_YAW_PIN);
    servo_init(SERVO_PITCH_PIN);
    servo_init(SERVO_ROLL_PIN);

    while (true) {
        printf("DC motor: CW full (2 s)\n");
        dc_motor_set(255);  sleep_ms(2000);
        printf("DC motor: stop (1 s)\n");
        dc_motor_stop();    sleep_ms(1000);
        printf("DC motor: CCW full (2 s)\n");
        dc_motor_set(-255); sleep_ms(2000);
        printf("DC motor: stop (1 s)\n");
        dc_motor_stop();    sleep_ms(1000);

        sweep("yaw", SERVO_YAW_PIN);
        sweep("pitch", SERVO_PITCH_PIN);
        sweep("roll", SERVO_ROLL_PIN);
    }
}

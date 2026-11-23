#include <stdio.h>
#include "pico/stdlib.h"
#include "touch_pad.h"
#include "buzzer.h"
#include "lcd.h"
#include "status_led.h"
#include "mpu6050.h"
#include "servo.h"
#include "dc_motor.h"
#include "solenoid.h"

// ---------------- Pins ----------------
// Touch keys: GP2..GP5, each key has its own buzzer on GP6..GP9
static const uint8_t TOUCH_PINS[4]  = {2, 3, 4, 5};
static const uint8_t BUZZER_PINS[4] = {6, 7, 8, 9};

// 16x2 LCD with HW-61 I2C backpack - shares I2C0 (GP16/GP17) with the MPU-6050
#define LCD_I2C     i2c0
#define LCD_SDA_PIN 16
#define LCD_SCL_PIN 17

// Status LEDs: separate red LED on GP21, green LED on GP20 (no blue)
#define LED_R_PIN 21
#define LED_G_PIN 20
#define LED_B_PIN STATUS_LED_NO_PIN
#define LED_COMMON_ANODE false   // LED + leg to GPIO via resistor, - leg to GND

// MPU-6050 (gauntlet) on I2C0: SDA = GP16, SCL = GP17
#define MPU_I2C     i2c0
#define MPU_SDA_PIN 16
#define MPU_SCL_PIN 17

// Gimbal servos (signal wires). Not on GP22: it shares a PWM slice with the buzzers.
#define SERVO_YAW_PIN   18
#define SERVO_PITCH_PIN 19
#define SERVO_ROLL_PIN  26

// 0 = servos bypassed: no servo signals at all (the MPU angles, pose check,
//     LCD, motor and solenoid all still work). 1 = servos follow the gauntlet.
#define USE_SERVOS 1

static inline void servo_out(uint pin, float angle) {
    if (USE_SERVOS) servo_write(pin, angle);
}

// DC motor (safe key, GA25-370 12 V) on the L298N's channel A (OUT1/OUT2)
#define MOTOR_EN_PIN  12   // ENA (PWM speed) - ENA cap removed, GP12 (pin 16)
#define MOTOR_IN1_PIN 13   // IN1 (direction) - GP13 (pin 17)
#define MOTOR_IN2_PIN 14   // IN2 (direction) - GP14 (pin 19)

// GA25-370 geared motor. The sequence uses PWM 255 / 128 from the description;
// they are scaled to MOTOR_MAX_PWM so a 6 V motor isn't overdriven by a 12 V supply.
//   12 V motor on 12 V supply -> 255
//    6 V motor on 12 V supply -> 150  (L298N drops ~2 V, so ~10 V out * 150/255 = ~6 V)
//    6 V motor on 6-7.5 V     -> 255
#define MOTOR_MAX_PWM 255
#define MOTOR_PWM(x)  ((x) * MOTOR_MAX_PWM / 255)

// 12 V solenoid lock on the L298N's channel B (OUT3/OUT4), switched fully on/off:
//   ENB -> GP0 (pin 1) or its cap, IN3 -> GP15 (pin 20), IN4 -> GP1 (pin 2) or GND
//   open  = ENB high, IN3 high, IN4 low  -> OUT3/OUT4 at full supply voltage
//   close = all low
// (Driving GP0/GP1 is harmless if ENB still has its cap / IN4 is on GND.)
#define SOL_ENA_PIN 0     // ENB
#define SOL_IN1_PIN 15    // IN3
#define SOL_IN2_PIN 1     // IN4

static void sol_init(void) {
    const uint pins[3] = {SOL_ENA_PIN, SOL_IN1_PIN, SOL_IN2_PIN};
    for (int i = 0; i < 3; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
        gpio_put(pins[i], 0);           // closed at power-up
    }
}

static void sol_open(void) {
    gpio_put(SOL_IN2_PIN, 0);
    gpio_put(SOL_IN1_PIN, 1);
    gpio_put(SOL_ENA_PIN, 1);
}

static void sol_close(void) {
    gpio_put(SOL_ENA_PIN, 0);
    gpio_put(SOL_IN1_PIN, 0);
    gpio_put(SOL_IN2_PIN, 0);
}

#define SOLENOID_OPEN_MS     5000   // keep it open this long, then release (solenoids overheat if left on)

// Reset button: GP22 -> button -> GND (internal pull-up, pressed = LOW)
#define RESET_BTN_PIN 22

// Target pose (servo angles, 90 = the calibrated starting position of the hand).
// Must differ from 90/90/90, otherwise the pose is "correct" the moment the phase starts.
#define TARGET_YAW   90
#define TARGET_PITCH 90
#define TARGET_ROLL  120
#define POSE_TOLERANCE_DEG 5     // each axis must be within +-5 deg
#define POSE_HOLD_MS       2000  // ...for 2 consecutive seconds

#define CONTROL_PERIOD_MS 20     // read MPU + move servos at 50 Hz
#define LCD_PERIOD_MS     200    // refresh live angles 5x per second

// ---------------- Melody ----------------
#define NUM_KEYS 4
static const uint32_t NOTES[NUM_KEYS]          = {262, 392, 440, 349};
static const char    *NOTE_NAMES[NUM_KEYS]     = {"C4", "G4", "A4", "F4"};

// The secret melody, as key indexes (0 = C4, 1 = G4, 2 = A4, 3 = F4).
// Edit this to change the sequence on the Guardian's card.
static const uint8_t MELODY[] = {0, 1, 2, 3, 1, 0};   // C4 G4 A4 F4 G4 C4
enum { MELODY_LEN = sizeof(MELODY) / sizeof(MELODY[0]) };

#define MAX_GAP_MS     2000   // >= 2 s between two presses -> restart
#define DEBOUNCE_MS    30
#define ERROR_FREQ_HZ  150    // harsh low buzz for a wrong key
#define ERROR_BUZZ_MS  600

typedef enum { STATE_LISTENING, STATE_CONTROL, STATE_DONE } state_t;

static state_t  state = STATE_LISTENING;
static uint8_t  progress = 0;          // how many correct notes so far
static uint32_t last_press_ms = 0;

static bool mpu_ok = false;

// Pose-check timers (file scope so reset can clear them)
static uint32_t hold_start = 0;      // 0 = not currently in the target pose
static uint32_t error_until = 0;     // show "Align Cube:Error" until this time

static void show_progress(void);

// ---------------- Camera (vision check from the PC) ----------------
// vision/aruco_check.py on the PC sends "V1\n" (marker in target pose) or
// "V0\n" (not) over the same USB cable, ~20 times per second.
// If no camera message arrived in the last second, the MPU angles are used instead.
#define VISION_TIMEOUT_MS 1000

static bool     vision_pose_ok = false;
static uint32_t vision_last_ms = 0;     // 0 = never heard from the camera

static uint32_t now_ms(void);

static void vision_poll(void) {
    static bool got_v = false;
    int c;
    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (got_v && (c == '0' || c == '1')) {
            vision_pose_ok = (c == '1');
            vision_last_ms = now_ms();
            if (vision_last_ms == 0) vision_last_ms = 1;
        }
        got_v = (c == 'V');
    }
}

// 0 = ArUco/camera check bypassed: the pose is always checked with the MPU
//     angles (TARGET_YAW/PITCH/ROLL). 1 = the camera decides when the PC script runs.
#define USE_CAMERA 1

static bool camera_active(void) {
    if (!USE_CAMERA) return false;
    return vision_last_ms != 0 && (now_ms() - vision_last_ms) < VISION_TIMEOUT_MS;
}

// The reset button is latched by an interrupt on the falling edge, so a press is
// never missed, even while the code is busy in a blocking step (calibration, LCD
// message delays, ...). reset_pressed() reports it once.
static volatile bool     reset_latched = false;
static volatile uint32_t reset_irq_last_ms = 0;

static void reset_irq(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    uint32_t t = to_ms_since_boot(get_absolute_time());
    if (t - reset_irq_last_ms > 50) reset_latched = true;   // ignore contact bounce
    reset_irq_last_ms = t;
}

// Returns true once per press of the reset button
static bool reset_pressed(void) {
    if (reset_latched) {
        reset_latched = false;
        return true;
    }
    return false;
}

// Reset: close the lock, stop the motor, centre the gimbal, LEDs red,
// clear the melody progress and return to the dormant (melody) state
static void reset_game(void) {
    dc_motor_stop();
    sol_close();
    buzzer_stop_all();
    servo_out(SERVO_YAW_PIN, 90);
    servo_out(SERVO_PITCH_PIN, 90);
    servo_out(SERVO_ROLL_PIN, 90);
    status_led_set(LED_RED);

    state = STATE_LISTENING;
    progress = 0;
    last_press_ms = 0;
    hold_start = 0;
    error_until = 0;

    printf("RESET\n");
    lcd_init(LCD_I2C, LCD_SDA_PIN, LCD_SCL_PIN, 0);   // re-sync the LCD (fixes garbled text)
    lcd_print_line(0, "System reset");
    lcd_print_line(1, "");
    sleep_ms(1000);
    reset_latched = false;   // a press during the message above must not reset twice
    show_progress();
}

// sleep_ms() that gives up early if the reset button is pressed.
// Returns false if it was interrupted by a reset press.
static bool delay_or_reset(uint32_t ms) {
    uint32_t end = to_ms_since_boot(get_absolute_time()) + ms;
    while ((int32_t)(end - to_ms_since_boot(get_absolute_time())) > 0) {
        if (reset_pressed()) return false;
        sleep_ms(5);
    }
    return !reset_pressed();
}

static uint32_t now_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

static void show_progress(void) {
    char line[LCD_COLS + 1];
    snprintf(line, sizeof line, "Notes: %u/%u", progress, (unsigned)MELODY_LEN);
    lcd_print_line(0, "Play the melody");
    lcd_print_line(1, line);
}

static void restart_sequence(const char *reason) {
    progress = 0;
    buzzer_stop_all();
    lcd_print_line(0, reason);
    lcd_print_line(1, "Start again");
    printf("Sequence reset: %s\n", reason);
    sleep_ms(1000);
    show_progress();
}

static void wrong_key(uint8_t key) {
    // Buzz the buzzer belonging to the key that was wrongly pressed
    buzzer_stop_all();
    buzzer_play_tone(key, ERROR_FREQ_HZ);
    status_led_flash(LED_RED, 3, ERROR_BUZZ_MS / 6, ERROR_BUZZ_MS / 6);
    buzzer_stop(key);
    status_led_set(LED_RED);
    restart_sequence("Wrong note!");
}

static float to_servo_angle(float hand_deg) {
    // Hand in its calibrated position (0 deg) -> servo centre (90 deg)
    float a = 90.0f + hand_deg;
    if (a < 0) a = 0;
    if (a > 180) a = 180;
    return a;
}

// Calibrate the gauntlet; repeat until it was held still (moving hands
// during calibration would make the yaw reading drift afterwards).
// Returns false if the reset button was pressed meanwhile.
static bool calibrate_until_still(void) {
    lcd_print_line(0, "Calibrating...");
    lcd_print_line(1, "Hold hand still");
    for (int attempt = 1; ; attempt++) {
        bool ok = mpu6050_calibrate();
        if (reset_pressed()) return false;
        if (ok) break;
        printf("Calibration attempt %d: moved - retrying\n", attempt);
        lcd_print_line(0, "Moved! Again:");
        lcd_print_line(1, "Keep still...");
        if (!delay_or_reset(800)) return false;
    }
    printf("Calibration OK\n");
    return true;
}

// 0 = MPU / gauntlet phase bypassed: after the melody the key sequence
//     (motor + solenoid) starts straight away. 1 = align the cube first.
#define USE_MPU 1

static void key_sequence(void);

static void unlock(void) {
    buzzer_stop_all();
    status_led_set(LED_GREEN);
    printf("Melody correct - lock active\n");

    lcd_print_line(0, "Celestial Lock");
    lcd_print_line(1, "Active!");
    if (!delay_or_reset(1500)) { reset_game(); return; }

    if (!USE_MPU) {
        state = STATE_DONE;
        key_sequence();      // motor sequence, then the solenoid opens
        return;
    }

    char line[LCD_COLS + 1];
    snprintf(line, sizeof line, "Y:%d P:%d R:%d", TARGET_YAW, TARGET_PITCH, TARGET_ROLL);
    lcd_print_line(0, "Align Cube.");
    lcd_print_line(1, line);
    if (!delay_or_reset(2500)) { reset_game(); return; }

    state = STATE_CONTROL;

    if (!mpu_ok) {
        // Try again: the MPU may have been (re)connected after power-up
        mpu_ok = mpu6050_init(MPU_I2C, MPU_SDA_PIN, MPU_SCL_PIN);
        printf("MPU-6050 retry: %s\n", mpu_ok ? "found" : "NOT found");
    }

    if (!mpu_ok) {
        lcd_print_line(0, "MPU6050 missing");
        lcd_print_line(1, "Check GP16/GP17");
        printf("MPU-6050 not found on I2C0 (GP16/GP17)\n");
        return;   // servos hold centre
    }

    // The gauntlet's current position becomes "0" (= servo 90)
    if (!calibrate_until_still()) { reset_game(); return; }
}

// Waits `ms` while flashing the green LED rapidly ("status LEDs flash rapidly";
// we have no blue LED, so green is used)
// Returns false if the reset button was pressed while waiting.
static bool wait_flashing(uint32_t ms) {
    uint32_t end = now_ms() + ms;
    uint32_t next_toggle = 0;
    bool on = false;
    while ((int32_t)(end - now_ms()) > 0) {
        if (reset_pressed()) return false;
        vision_poll();   // keep the USB receive buffer drained
        if ((int32_t)(now_ms() - next_toggle) >= 0) {
            on = !on;
            status_led_set(on ? LED_GREEN : LED_OFF);
            next_toggle = now_ms() + 100;
        }
        sleep_ms(5);
    }
    return true;
}

// Reward: timed safe-key sequence on the DC motor, then the solenoid opens
static void key_sequence(void) {
    printf("Target locked - key sequence\n");
    lcd_print_line(0, "Target Locked:");
    lcd_print_line(1, "Key Sequence...");

    lcd_print_line(1, "CW  fast  1.5s");
    dc_motor_set(MOTOR_PWM(255));    // CW, PWM 255, 1.5 s
    if (!wait_flashing(1500)) { reset_game(); return; }

    lcd_print_line(1, "Pause     0.5s");
    dc_motor_stop();             // pause 0.5 s
    if (!wait_flashing(500)) { reset_game(); return; }

    lcd_print_line(1, "CCW half  2.5s");
    dc_motor_set(-MOTOR_PWM(128));   // CCW, PWM 128, 2.5 s
    if (!wait_flashing(2500)) { reset_game(); return; }

    dc_motor_stop();             // stop

    sol_open();             // release the lock
    status_led_set(LED_GREEN);
    lcd_print_line(0, "Lock released!");
    lcd_print_line(1, "Take the reward");
    printf("Solenoid open\n");
    uint32_t open_end = now_ms() + SOLENOID_OPEN_MS;
    while ((int32_t)(open_end - now_ms()) > 0) {
        if (reset_pressed()) { reset_game(); return; }
        vision_poll();
        sleep_ms(10);
    }
    sol_close();            // don't leave the solenoid powered (it heats up)
    printf("Solenoid released\n");

    lcd_print_line(0, "Chronos opens.");
    lcd_print_line(1, "Room solved!");
}

static bool axis_ok(float now, int target) {
    float d = now - target;
    return d >= -POSE_TOLERANCE_DEG && d <= POSE_TOLERANCE_DEG;
}

// Control phase: MPU-6050 -> 3 servos, live angles on the LCD,
// pose held within tolerance for 2 s -> key sequence
static void control_update(void) {
    static uint32_t last_ctrl = 0, last_lcd = 0;
    uint32_t t = now_ms();

    if (!mpu_ok || (t - last_ctrl) < CONTROL_PERIOD_MS) return;
    last_ctrl = t;

    mpu6050_angles_t a;
    if (!mpu6050_update(&a)) {
        lcd_print_line(0, "MPU read error");
        return;
    }

    float yaw   = to_servo_angle(a.yaw);
    float pitch = to_servo_angle(a.pitch);
    float roll  = to_servo_angle(a.roll);
    servo_out(SERVO_YAW_PIN,   yaw);
    servo_out(SERVO_PITCH_PIN, pitch);
    servo_out(SERVO_ROLL_PIN,  roll);

    // Pose check: the camera decides when the PC script is running,
    // otherwise fall back to the MPU/servo angles
    bool use_camera = camera_active();
    bool in_pose = use_camera
        ? vision_pose_ok
        : (axis_ok(yaw, TARGET_YAW) && axis_ok(pitch, TARGET_PITCH) && axis_ok(roll, TARGET_ROLL));
    if (in_pose) {
        if (hold_start == 0) hold_start = t;
        if (t - hold_start >= POSE_HOLD_MS) {
            hold_start = 0;
            state = STATE_DONE;
            key_sequence();
            return;
        }
    } else if (hold_start != 0) {
        hold_start = 0;                  // pose lost before 2 s
        error_until = t + 1000;
        printf("Align Cube: Error\n");
    }

    if ((t - last_lcd) >= LCD_PERIOD_MS) {
        last_lcd = t;
        int y = (int)(yaw + 0.5f), p = (int)(pitch + 0.5f), r = (int)(roll + 0.5f);
        char line[LCD_COLS + 1];
        if (hold_start != 0) {
            snprintf(line, sizeof line, "Hold it! %lu.%lus", (unsigned long)((t - hold_start) / 1000),
                     (unsigned long)((t - hold_start) / 100 % 10));
        } else if ((int32_t)(error_until - t) > 0) {
            snprintf(line, sizeof line, "Align Cube:Error");
        } else {
            // 'T' = target checked by the MPU, 'C' = target checked by the camera
            snprintf(line, sizeof line, "%c Y%3d P%3d R%3d", use_camera ? 'C' : 'T',
                     TARGET_YAW, TARGET_PITCH, TARGET_ROLL);
        }
        lcd_print_line(0, line);
        snprintf(line, sizeof line, "N Y%3d P%3d R%3d", y, p, r);
        lcd_print_line(1, line);
        printf("Yaw: %d Pitch: %d Roll: %d  check=%s pose=%s\n", y, p, r,
               use_camera ? "camera" : "mpu", in_pose ? "OK" : "no");
    }
}

// Called once on each new press (rising edge) of a key
static void on_key_pressed(uint8_t key) {
    uint32_t t = now_ms();

    if (progress > 0 && (t - last_press_ms) >= MAX_GAP_MS) {
        restart_sequence("Too slow!");
        // Fall through: this press is treated as a fresh first note
    }
    last_press_ms = t;

    if (key != MELODY[progress]) {
        wrong_key(key);
        return;
    }

    progress++;
    printf("Correct: %s (%u/%u)\n", NOTE_NAMES[key], progress, (unsigned)MELODY_LEN);
    show_progress();

    if (progress == MELODY_LEN) {
        sleep_ms(300);   // let the last note ring briefly
        unlock();
    }
}

// ---------------- Test modes ----------------
// 0 = normal game
// 1 = touch + buzzer test: each buzzer beeps in turn, then the LCD shows the
//     live state of each pad (0/1) and touching a pad sounds its buzzer
// 2 = motion test: each servo sweeps on its own, then the servos follow the
//     MPU-6050 (pose check + key sequence included, melody skipped)
// 5 = solenoid test, 6 = motor test (see solenoid_test / motor_test)
// 3 = key sequence test: runs the DC motor sequence and opens the solenoid
//     right after power-up (melody and pose skipped)
#define TEST_MODE 0

// 4 = pin finder: every GPIO becomes an input with pull-DOWN. Pins that still
//     read HIGH are being pulled up by something external (e.g. the LCD
//     backpack's SDA/SCL pull-ups), which shows where those wires really are.
static void pin_finder(void) {
    for (uint pin = 0; pin <= 28; pin++) {
        if (pin >= 23 && pin <= 25) continue;   // internal on the Pico board
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_down(pin);
    }
    sleep_ms(100);

    // Rail test: drive each pin low and read it back. With a normal pull-up
    // resistor it reads 0; if the wire goes straight to a 3V3/5V rail it reads 1.
    for (uint pin = 16; pin <= 17; pin++) {
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
        sleep_us(50);
        int v = gpio_get(pin);
        gpio_set_dir(pin, GPIO_IN);
        printf("GP%u driven low reads %d (%s)\n", pin, v,
               v ? "WIRED DIRECTLY TO A POWER RAIL!" : "OK, normal pull-up");
    }

    // Short test: pull GP16 low and see whether GP17 follows (and vice versa)
    for (int i = 0; i < 2; i++) {
        uint drive = i ? 17 : 16, sense = i ? 16 : 17;
        gpio_pull_up(sense);
        gpio_set_dir(drive, GPIO_OUT);
        gpio_put(drive, 0);
        sleep_ms(5);
        printf("GP%u low -> GP%u reads %d (%s)\n", drive, sense, gpio_get(sense),
               gpio_get(sense) ? "OK, not shorted" : "SHORTED together!");
        gpio_set_dir(drive, GPIO_IN);
        gpio_pull_down(sense);
    }

    // Bit-banged I2C scan with both pin orders, to detect swapped SDA/SCL
    for (int order = 0; order < 2; order++) {
        uint sda = order ? 17 : 16, scl = order ? 16 : 17;
        gpio_pull_up(sda);
        gpio_pull_up(scl);
        #define REL(p)  gpio_set_dir((p), GPIO_IN)               // released = pulled high
        #define LOW(p)  do { gpio_put((p), 0); gpio_set_dir((p), GPIO_OUT); } while (0)
        printf("Scan with SDA=GP%u SCL=GP%u:", sda, scl);
        int found = 0;
        for (uint8_t addr = 0x08; addr < 0x78; addr++) {
            REL(sda); REL(scl); sleep_us(20);
            LOW(sda); sleep_us(10); LOW(scl); sleep_us(10);       // START
            uint8_t byte = addr << 1;                             // write
            for (int b = 7; b >= 0; b--) {
                if (byte & (1 << b)) REL(sda); else LOW(sda);
                sleep_us(10); REL(scl); sleep_us(10); LOW(scl);
            }
            REL(sda); sleep_us(10); REL(scl); sleep_us(10);
            bool ack = !gpio_get(sda);                            // ACK = device pulls SDA low
            LOW(scl); sleep_us(10);
            LOW(sda); sleep_us(10); REL(scl); sleep_us(10); REL(sda);  // STOP
            if (ack) { printf(" 0x%02X", addr); found++; }
        }
        printf(found ? "\n" : " (nothing)\n");
        #undef REL
        #undef LOW
    }

    gpio_pull_down(16);
    gpio_pull_down(17);
    while (true) {
        printf("HIGH pins:");
        for (uint pin = 0; pin <= 28; pin++) {
            if (pin >= 23 && pin <= 25) continue;
            if (gpio_get(pin)) printf(" GP%u", pin);
        }
        printf("\n");
        sleep_ms(1000);
    }
}

// 5 = solenoid test: on 2 s / off 2 s, repeating (LCD + serial say which)
static void solenoid_test(void) {
    while (true) {
        sol_open();
        lcd_print_line(0, "Solenoid test");
        lcd_print_line(1, "ON  (channel A)");
        printf("Solenoid ON  - channel A (IN1 high, ENA 100%%)\n");
        sleep_ms(2000);
        sol_close();
        lcd_print_line(0, "Solenoid test");
        lcd_print_line(1, "OFF (channel A)");
        printf("Solenoid OFF - channel A off\n");
        sleep_ms(2000);
    }
}

// 6 = motor test: CW full 2 s, stop 1 s, CCW half 2 s, stop 1 s, repeating
static void motor_test(void) {
    while (true) {
        lcd_print_line(0, "Motor test");
        lcd_print_line(1, "CW  fast (255)");
        printf("Motor CW  PWM 255\n");
        dc_motor_set(MOTOR_PWM(255));
        sleep_ms(2000);

        lcd_print_line(1, "Stop");
        printf("Motor stop\n");
        dc_motor_stop();
        sleep_ms(1000);

        lcd_print_line(1, "CCW half (128)");
        printf("Motor CCW PWM 128\n");
        dc_motor_set(-MOTOR_PWM(128));
        sleep_ms(2000);

        lcd_print_line(1, "Stop");
        printf("Motor stop\n");
        dc_motor_stop();
        sleep_ms(1000);
    }
}

// 7 = channel test: which L298N output drives what?
//   "MOTOR ON"    -> the motor output is switched on (full speed)
//   "SOLENOID ON" -> the solenoid output is switched on
static void channel_test(void) {
    while (true) {
        lcd_print_line(0, "Channel test");
        lcd_print_line(1, "MOTOR ON");
        printf("MOTOR ON    (channel A: OUT1/OUT2)\n");
        dc_motor_set(255);
        sleep_ms(3000);
        dc_motor_stop();
        lcd_print_line(1, "all OFF");
        sleep_ms(1500);

        lcd_print_line(1, "SOLENOID ON");
        printf("SOLENOID ON (channel B: OUT3/OUT4)\n");
        sol_open();
        sleep_ms(3000);
        sol_close();
        lcd_print_line(1, "all OFF");
        printf("all OFF\n");
        sleep_ms(1500);
    }
}

static void key_sequence_test(void) {
    lcd_print_line(0, "Key seq. test");
    lcd_print_line(1, "Starting in 3s");
    sleep_ms(3000);
    key_sequence();
    while (true) sleep_ms(1000);
}

static void motion_test(void) {
    const uint pins[3] = {SERVO_YAW_PIN, SERVO_PITCH_PIN, SERVO_ROLL_PIN};
    const char *names[3] = {"Yaw   (GP18)", "Pitch (GP19)", "Roll  (GP26)"};
    const float sweep[] = {90, 0, 180, 90};

    lcd_print_line(0, "Servo test");
    for (int s = 0; s < 3; s++) {
        lcd_print_line(1, names[s]);
        printf("Servo test: %s\n", names[s]);
        for (int i = 0; i < 4; i++) {
            servo_out(pins[s], sweep[i]);
            sleep_ms(800);
        }
    }

    if (!mpu_ok) {
        lcd_print_line(0, "MPU6050 missing");
        lcd_print_line(1, "Check GP16/GP17");
        while (true) {
            printf("MPU-6050 NOT found - check wiring\n");
            sleep_ms(1000);
        }
    }

    lcd_print_line(0, "MPU6050 found");
    lcd_print_line(1, "Hold hand still");
    printf("MPU-6050 found, calibrating\n");
    sleep_ms(1000);
    calibrate_until_still();

    state = STATE_CONTROL;
    while (state == STATE_CONTROL) {
        control_update();
        sleep_ms(2);
    }
    while (true) sleep_ms(1000);
}

static void hardware_test(void) {
    for (uint8_t k = 0; k < NUM_KEYS; k++) {
        char line[LCD_COLS + 1];
        snprintf(line, sizeof line, "Buzzer %u (GP%u)", k + 1, BUZZER_PINS[k]);
        lcd_print_line(0, "Buzzer test");
        lcd_print_line(1, line);
        buzzer_play_tone(k, NOTES[k]);
        sleep_ms(500);
        buzzer_stop(k);
        sleep_ms(300);
    }

    lcd_print_line(0, "Touch test");
    bool last[NUM_KEYS] = {false};
    while (true) {
        char line[LCD_COLS + 1];
        bool p[NUM_KEYS];
        for (uint8_t k = 0; k < NUM_KEYS; k++) {
            p[k] = touch_pad_is_pressed(k);
            if (p[k] != last[k]) {
                if (p[k]) buzzer_play_tone(k, NOTES[k]); else buzzer_stop(k);
                printf("Pad %u (GP%u) = %d\n", k + 1, TOUCH_PINS[k], p[k]);
                last[k] = p[k];
            }
        }
        snprintf(line, sizeof line, "%d   %d   %d   %d", p[0], p[1], p[2], p[3]);
        lcd_print_line(1, line);
        sleep_ms(20);
    }
}

int main() {
    stdio_init_all();
#if TEST_MODE == 4
    sleep_ms(1500);
    pin_finder();          // never returns
#endif

    // Actuators first, so the motor is off and the lock closed from the start
    dc_motor_init(MOTOR_EN_PIN, MOTOR_IN1_PIN, MOTOR_IN2_PIN);
    sol_init();

    gpio_init(RESET_BTN_PIN);
    gpio_set_dir(RESET_BTN_PIN, GPIO_IN);
    gpio_pull_up(RESET_BTN_PIN);
    gpio_set_irq_enabled_with_callback(RESET_BTN_PIN, GPIO_IRQ_EDGE_FALL, true, &reset_irq);

    touch_pad_init(TOUCH_PINS, NUM_KEYS);
    buzzer_init(BUZZER_PINS, NUM_KEYS);
    sleep_ms(1500);   // give the USB serial time to connect so the messages below are seen
    mpu_ok = mpu6050_init(MPU_I2C, MPU_SDA_PIN, MPU_SCL_PIN);
    bool lcd_ok = lcd_init(LCD_I2C, LCD_SDA_PIN, LCD_SCL_PIN, 0);

    // List every device on the I2C bus (expect 0x27 or 0x3F = LCD, 0x68 = MPU-6050)
    printf("I2C scan:");
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        uint8_t reg = 0x00;
        if (i2c_write_blocking(i2c0, addr, &reg, 1, false) >= 0) printf(" 0x%02X", addr);
    }
    printf("\nLCD %s\n", lcd_ok ? "found" : "NOT found");
    printf("MPU-6050 %s\n", mpu_ok ? "found" : "NOT found");
    status_led_init(LED_R_PIN, LED_G_PIN, LED_B_PIN, LED_COMMON_ANODE);

    if (USE_SERVOS) servo_init(SERVO_YAW_PIN);     // all servos start centred (90 deg)
    if (USE_SERVOS) servo_init(SERVO_PITCH_PIN);
    if (USE_SERVOS) servo_init(SERVO_ROLL_PIN);

    status_led_set(LED_RED);   // dormant: locked

#if TEST_MODE == 1
    hardware_test();       // never returns
#elif TEST_MODE == 2
    motion_test();         // never returns
#elif TEST_MODE == 3
    key_sequence_test();   // never returns
#elif TEST_MODE == 5
    solenoid_test();       // never returns
#elif TEST_MODE == 6
    motor_test();          // never returns
#elif TEST_MODE == 7
    channel_test();        // never returns
#endif

    show_progress();

    bool was_pressed[NUM_KEYS] = {false};
    uint32_t last_change_ms[NUM_KEYS] = {0};

    while (true) {
        vision_poll();   // always read camera messages so the USB buffer never fills

        if (reset_pressed()) {
            reset_game();
            for (uint8_t k = 0; k < NUM_KEYS; k++) was_pressed[k] = touch_pad_is_pressed(k);
            continue;
        }

        uint32_t t = now_ms();

        if (state == STATE_CONTROL) {
            control_update();
            sleep_ms(2);
            continue;
        }

        // Timeout while waiting for the next note (no key pressed at all)
        if (state == STATE_LISTENING && progress > 0 &&
            (t - last_press_ms) >= MAX_GAP_MS) {
            restart_sequence("Too slow!");
        }

        for (uint8_t k = 0; k < NUM_KEYS; k++) {
            bool pressed = touch_pad_is_pressed(k);

            // Debounce: ignore changes that happen too quickly
            if (pressed == was_pressed[k] || (t - last_change_ms[k]) < DEBOUNCE_MS) {
                continue;
            }
            was_pressed[k] = pressed;
            last_change_ms[k] = t;

            if (state != STATE_LISTENING) continue;

            if (pressed) {
                buzzer_play_tone(k, NOTES[k]);   // play the key's note while held
                on_key_pressed(k);
            } else {
                buzzer_stop(k);
            }
        }

        sleep_ms(5);
    }
}

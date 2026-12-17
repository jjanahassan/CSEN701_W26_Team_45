// Celestial Lock - restored from the Nov 23 firmware build.
//
// Flow:
//   0  melody      play the notes on the touch keys
//   1  alignment   MPU-6050 drives the three gimbal servos live; the pose must
//                  be held for 2 s (camera verdict if the PC script is sending
//                  V1/V0, otherwise the MPU angles against the target pose)
//   2  done        DC motor "safe key" sequence, then the solenoid opens
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "touch_pad.h"
#include "buzzer.h"
#include "lcd.h"
#include "status_led.h"
#include "dc_motor.h"
#include "solenoid.h"
#include "mpu6050.h"
#include "servo.h"
#include "reset_button.h"

// ---------------- Pins ----------------
// Touch keys: GP2..GP5, each key has its own buzzer on GP6..GP9
static const uint8_t TOUCH_PINS[4]  = {2, 3, 4, 5};
static const uint8_t BUZZER_PINS[4] = {6, 7, 8, 9};

// 16x2 LCD with HW-61 I2C backpack and the MPU-6050 share I2C0 (GP16/GP17)
#define LCD_I2C     i2c0
#define LCD_SDA_PIN 16
#define LCD_SCL_PIN 17

// Status LEDs: separate red LED on GP21, green LED on GP20 (no blue)
#define LED_R_PIN 21
#define LED_G_PIN 20
#define LED_B_PIN STATUS_LED_NO_PIN
#define LED_COMMON_ANODE false   // LED + leg to GPIO via resistor, - leg to GND

// DC motor (safe key) on the L298N's channel B (OUT3/OUT4)
#define MOTOR_EN_PIN  0    // ENB (PWM speed)
#define MOTOR_IN1_PIN 15   // IN3 (direction)
#define MOTOR_IN2_PIN 1    // IN4 (direction)

// PWM 255 / 128 from the description, scaled to MOTOR_MAX_PWM if the motor is
// weaker than the supply (6 V motor on 12 V supply -> 150)
#define MOTOR_MAX_PWM 255
#define MOTOR_PWM(x)  ((x) * MOTOR_MAX_PWM / 255)

// Solenoid on L298N channel A (OUT1/OUT2): ENA -> GP12, IN1 -> GP13, IN2 -> GP14
#define SOL_EN_PIN  12
#define SOL_IN1_PIN 13
#define SOL_IN2_PIN 14

// Three-axis gimbal servos
#define SERVO_YAW_PIN   18
#define SERVO_PITCH_PIN 19
#define SERVO_ROLL_PIN  26

#define SOLENOID_OPEN_MS 5000   // keep it open this long, then release (solenoids overheat if left on)

// Reset button: GP22 -> button -> GND (internal pull-up, pressed = LOW)
#define RESET_BTN_PIN 22
#define RESET_MIN_PRESS_MS 30   // a press must stay LOW this long (ignores bounce and servo/motor noise)

// ---------------- Melody ----------------
#define NUM_KEYS 4
static const uint32_t NOTES[NUM_KEYS]      = {262, 392, 440, 349};
static const char    *NOTE_NAMES[NUM_KEYS] = {"C4", "G4", "A4", "F4"};

// Key index that is ignored completely (broken touch sensor); 255 = all four keys work.
// Key 2 = GP4 (A4) is out for now, so the melody is C4, G4, F4 on the other three keys.
#define DISABLED_KEY 255

// Required melody: C4, G4, A4, F4 with all four keys; C4, G4, F4 while key 2 is disabled.
#if DISABLED_KEY == 2
static const uint8_t MELODY[] = {0, 1, 3};
#else
static const uint8_t MELODY[] = {0, 1, 2, 3};
#endif
enum { MELODY_LEN = sizeof(MELODY) / sizeof(MELODY[0]) };

#define MAX_GAP_MS     2000   // >= 2 s between two presses -> restart
#define DEBOUNCE_MS    30
#define ERROR_FREQ_HZ  150    // harsh low buzz for a wrong key
#define ERROR_BUZZ_MS  600

// ---------------- Alignment ----------------
// Target pose shown on the LCD and used when the camera is not available.
// Angles are in servo degrees (90 = centre).
#define TARGET_YAW    40
#define TARGET_PITCH  100
#define TARGET_ROLL   100
#define POSE_TOL_DEG  15.0f     // allowed error per axis: target +/- 15 degrees
#define SERVO_SMOOTH  0.10f     // 0..1: how far the servos move toward the hand pose every
                                // 20 ms update. Lower = slower and steadier (1.0 = no smoothing)
#define HOLD_MS       2000      // pose must be held this long
#define ALIGN_GRACE_MS 400      // ...but it may leave the range for up to this long without restarting the hold
#define ERROR_MSG_MS  1000      // "Align Cube:Error" stays this long after losing the pose
#define MPU_UPDATE_MS 20
#define LCD_UPDATE_MS 200
#define CAMERA_FRESH_MS 1000    // a V0/V1 message newer than this decides the pose

// 1 = bypass the touch-key melody and start at the alignment stage (touch sensors faulty)
#define SKIP_MELODY 0

enum { STATE_MELODY = 0, STATE_ALIGN = 1, STATE_DONE = 2 };

static uint8_t  state = STATE_MELODY;
static uint8_t  progress = 0;          // how many correct notes so far
static uint32_t last_press_ms = 0;
static bool     mpu_ready = false;

static uint32_t hold_start_ms = 0;     // 0 = pose not currently held
static uint32_t error_until_ms = 0;

// Smoothed servo angles (the pose is checked and the servos are driven from these)
static bool     sm_ready = false;      // false = take the first MPU reading as the start
static float    sm_yaw, sm_pitch, sm_roll;

// Camera verdict from the PC vision script: "V1" = pose matches, "V0" = it doesn't
static bool     camera_ok = false;
static uint32_t camera_last_ms = 0;    // 0 = no message received yet
static bool     camera_v_seen = false;

static void show_progress(void);

static uint32_t now_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

// Reads the vision script's "V0" / "V1" messages from USB serial.
static void poll_camera(void) {
    int ch;
    while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (camera_v_seen && (ch == '0' || ch == '1')) {
            camera_ok = (ch == '1');
            uint32_t t = now_ms();
            camera_last_ms = t ? t : 1;
        }
        camera_v_seen = (ch == 'V');
    }
}

// Reset: close the lock, stop the motor, centre the servos, LEDs red,
// clear the melody progress and return to the dormant (melody) state
static void reset_game(void) {
    dc_motor_stop();
    solenoid_close();
    buzzer_stop_all();
    servo_write(SERVO_YAW_PIN, 90);
    servo_write(SERVO_PITCH_PIN, 90);
    servo_write(SERVO_ROLL_PIN, 90);
    status_led_set(LED_RED);

    state = STATE_MELODY;
    progress = 0;
    last_press_ms = 0;
    hold_start_ms = 0;
    error_until_ms = 0;

    printf("RESET\n");
    lcd_init(LCD_I2C, LCD_SDA_PIN, LCD_SCL_PIN, 0);   // re-sync the LCD (fixes garbled text)
    lcd_print_line(0, "System reset");
    lcd_print_line(1, "");
    sleep_ms(1000);
    reset_button_clear();   // a press during the message above must not reset twice
    show_progress();
}

// Waits `ms` while flashing the green LED rapidly ("status LEDs flash rapidly";
// there is no blue LED, so green is used).
// Returns false if the reset button was pressed while waiting.
static bool wait_flashing(uint32_t ms) {
    uint32_t end = now_ms() + ms;
    uint32_t next_toggle = 0;
    bool on = false;
    while ((int32_t)(end - now_ms()) > 0) {
        if (reset_button_pressed()) return false;
        poll_camera();
        if ((int32_t)(now_ms() - next_toggle) >= 0) {
            on = !on;
            status_led_set(on ? LED_GREEN : LED_OFF);
            next_toggle = now_ms() + 100;
        }
        sleep_ms(5);
    }
    return true;
}

// sleep_ms() that gives up early if the reset button is pressed.
// Returns false if it was interrupted by a reset press.
static bool delay_or_reset(uint32_t ms) {
    uint32_t end = now_ms() + ms;
    while ((int32_t)(end - now_ms()) > 0) {
        if (reset_button_pressed()) return false;
        sleep_ms(5);
    }
    return true;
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

// Reward: timed safe-key sequence on the DC motor, then the solenoid opens.
// Returns false if the reset button interrupted it (the game has been reset).
static bool key_sequence(void) {
    state = STATE_DONE;
    hold_start_ms = 0;
    printf("Target locked - key sequence\n");
    lcd_print_line(0, "Target Locked:");
    lcd_print_line(1, "Key Sequence...");

    lcd_print_line(1, "CW  fast  1.5s");
    dc_motor_set(MOTOR_PWM(255));    // CW, PWM 255, 1.5 s
    if (!wait_flashing(1500)) { reset_game(); return false; }

    lcd_print_line(1, "Pause     0.5s");
    dc_motor_stop();                 // pause 0.5 s
    if (!wait_flashing(500)) { reset_game(); return false; }

    lcd_print_line(1, "CCW half  2.5s");
    dc_motor_set(-MOTOR_PWM(128));   // CCW, PWM 128, 2.5 s
    if (!wait_flashing(2500)) { reset_game(); return false; }

    dc_motor_stop();

    solenoid_open();                 // release the lock
    status_led_set(LED_GREEN);
    lcd_print_line(0, "Lock released!");
    lcd_print_line(1, "Take the reward");
    printf("Solenoid open\n");
    uint32_t open_end = now_ms() + SOLENOID_OPEN_MS;
    while ((int32_t)(open_end - now_ms()) > 0) {
        if (reset_button_pressed()) { reset_game(); return false; }
        poll_camera();
        sleep_ms(10);
    }
    solenoid_close();                // don't leave the solenoid powered (it heats up)
    printf("Solenoid released\n");

    lcd_print_line(0, "Chronos opens.");
    lcd_print_line(1, "Room solved!");
    return true;
}

// Melody finished: "Celestial Lock / Active!", then calibrate the MPU-6050 and
// start the alignment stage. Returns false if reset was pressed meanwhile.
static bool begin_alignment(void) {
    sleep_ms(300);   // let the last note ring briefly
    buzzer_stop_all();
    status_led_set(LED_GREEN);
    printf("Melody correct - lock active\n");
    lcd_print_line(0, "Celestial Lock");
    lcd_print_line(1, "Active!");
    if (!delay_or_reset(1500)) { reset_game(); return false; }

    char line[LCD_COLS + 1];
    snprintf(line, sizeof line, "Y:%d P:%d R:%d", TARGET_YAW, TARGET_PITCH, TARGET_ROLL);
    lcd_print_line(0, "Align Cube.");
    lcd_print_line(1, line);
    if (!delay_or_reset(2500)) { reset_game(); return false; }

    state = STATE_ALIGN;
    sm_ready = false;
    hold_start_ms = 0;
    error_until_ms = 0;

    if (!mpu_ready) {
        mpu_ready = mpu6050_init(LCD_I2C, LCD_SDA_PIN, LCD_SCL_PIN);
        printf("MPU-6050 %s\n", mpu_ready ? "found" : "NOT found");
        if (!mpu_ready) {
            lcd_print_line(0, "MPU6050 missing");
            lcd_print_line(1, "Check GP16/GP17");
            printf("MPU-6050 not found on I2C0 (GP16/GP17)\n");
            return true;
        }
    }

    // Keep the hand still while the gyro offsets and the zero pose are measured
    lcd_print_line(0, "Calibrating...");
    lcd_print_line(1, "Hold hand still");
    int attempt = 1;
    while (!mpu6050_calibrate()) {
        if (reset_button_pressed()) { reset_game(); return false; }
        printf("Calibration attempt %d: moved - retrying\n", attempt);
        lcd_print_line(0, "Moved! Again:");
        lcd_print_line(1, "Keep still...");
        if (!delay_or_reset(800)) { reset_game(); return false; }
        attempt++;
    }
    if (reset_button_pressed()) { reset_game(); return false; }
    printf("Calibration OK\n");
    return true;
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

    if (progress == MELODY_LEN) begin_alignment();
}

// Stay away from the servos' end stops: pushing a servo against its stop (0 or
// 180 deg) makes it stall, draw a large current and drag the shared supply down.
#define SERVO_SAFE_MIN 15.0f
#define SERVO_SAFE_MAX 165.0f

static float clampf_servo(float angle) {
    if (angle < SERVO_SAFE_MIN) return SERVO_SAFE_MIN;
    if (angle > SERVO_SAFE_MAX) return SERVO_SAFE_MAX;
    return angle;
}

static bool within(float value, float target) {
    float d = value - target;
    return d >= -POSE_TOL_DEG && d <= POSE_TOL_DEG;
}

// Alignment stage, called every main-loop pass while state == STATE_ALIGN:
// the MPU-6050 angles drive the three servos, the pose is checked, and the LCD
// shows the target pose and the current angles.
static void update_alignment(void) {
    static uint32_t last_mpu_ms = 0;
    static uint32_t last_lcd_ms = 0;

    uint32_t now = now_ms();
    if (!mpu_ready || now - last_mpu_ms < MPU_UPDATE_MS) {
        sleep_ms(2);
        return;
    }
    last_mpu_ms = now;

    mpu6050_angles_t a;
    if (!mpu6050_update(&a)) {
        lcd_print_line(0, "MPU read error");
        sleep_ms(2);
        return;
    }

    // The MPU is calibrated with the hand at neutral, so 0 degrees maps to
    // the servos' 90-degree centre position.
    float raw_yaw   = clampf_servo(a.yaw   + 90.0f);
    float raw_pitch = clampf_servo(a.pitch + 90.0f);
    float raw_roll  = clampf_servo(a.roll  + 90.0f);

    // Low-pass filter: the servos glide toward the hand pose instead of following
    // every twitch, which makes the pose much easier to settle into.
    if (!sm_ready) {
        sm_yaw = raw_yaw; sm_pitch = raw_pitch; sm_roll = raw_roll;
        sm_ready = true;
    } else {
        sm_yaw   += SERVO_SMOOTH * (raw_yaw   - sm_yaw);
        sm_pitch += SERVO_SMOOTH * (raw_pitch - sm_pitch);
        sm_roll  += SERVO_SMOOTH * (raw_roll  - sm_roll);
    }
    float yaw = sm_yaw, pitch = sm_pitch, roll = sm_roll;
    servo_write(SERVO_YAW_PIN, yaw);
    servo_write(SERVO_PITCH_PIN, pitch);
    servo_write(SERVO_ROLL_PIN, roll);

    // Pose check: the camera decides while its messages are fresh, otherwise
    // fall back to comparing the MPU angles with the target pose.
    bool use_camera = camera_last_ms != 0 && (now_ms() - camera_last_ms) < CAMERA_FRESH_MS;
    bool aligned;
    if (use_camera) {
        aligned = camera_ok;
    } else {
        aligned = within(yaw, TARGET_YAW) && within(pitch, TARGET_PITCH) && within(roll, TARGET_ROLL);
    }

    // Short dropouts (one noisy sensor/camera frame outside the range) must not restart
    // the 2 s hold: the pose only counts as lost after ALIGN_GRACE_MS continuously outside.
    static uint32_t miss_start_ms = 0;
    if (aligned) {
        miss_start_ms = 0;
        if (hold_start_ms == 0) {
            hold_start_ms = now;
        } else if (now - hold_start_ms >= HOLD_MS) {
            printf("Pose held for 2 seconds\n");
            key_sequence();   // if reset was pressed meanwhile, the game has been reset already
            return;
        }
    } else if (hold_start_ms != 0) {
        if (miss_start_ms == 0) miss_start_ms = now;
        if (now - miss_start_ms >= ALIGN_GRACE_MS) {
            hold_start_ms = 0;
            miss_start_ms = 0;
            error_until_ms = now + ERROR_MSG_MS;
            printf("Align Cube: Error\n");
        }
    }

    if (now - last_lcd_ms < LCD_UPDATE_MS) return;
    last_lcd_ms = now;

    int yaw_i = (int)(yaw + 0.5f), pitch_i = (int)(pitch + 0.5f), roll_i = (int)(roll + 0.5f);
    char line[LCD_COLS + 1];

    // Both rows always show angles (yaw, pitch, roll in servo degrees):
    //   row 0 = TARGET  "T Y 90 P 90 R120"   (first char "C" when the camera is judging)
    //   row 1 = CURRENT "N Y 87 P 91 R118"
    // The first char of row 1 carries the pose status instead of a message:
    //   N = not aligned, 0..9 = pose held (tenths of the 2 s hold), ! = pose just lost
    char status = 'N';
    if (hold_start_ms != 0) {
        uint32_t step = (now - hold_start_ms) * 10 / HOLD_MS;
        status = (char)('0' + (step > 9 ? 9 : step));
    } else if ((int32_t)(error_until_ms - now) > 0) {
        status = '!';
    }

    snprintf(line, sizeof line, "%c Y%3d P%3d R%3d", use_camera ? 'C' : 'T',
             TARGET_YAW, TARGET_PITCH, TARGET_ROLL);
    lcd_print_line(0, line);

    snprintf(line, sizeof line, "%c Y%3d P%3d R%3d", status, yaw_i, pitch_i, roll_i);
    lcd_print_line(1, line);

    printf("Yaw: %d Pitch: %d Roll: %d  check=%s pose=%s\n", yaw_i, pitch_i, roll_i,
           use_camera ? "camera" : "mpu", aligned ? "OK" : "no");
}

// Temporary diagnostic: plays the servo pulse (60 <-> 120 deg) on each GPIO in
// turn and shows the pin number on the LCD. The GP number that makes a servo
// move is where that servo is really wired. Never returns.
#define SERVO_PIN_HUNT 0
#if SERVO_PIN_HUNT
static void servo_pin_hunt(void) {
    static const uint8_t pins[] = {18, 19, 26, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
                                   12, 13, 14, 15, 20, 21, 27, 28};   // not 16/17 (I2C) or 22 (reset)
    while (true) {
        for (unsigned i = 0; i < sizeof pins; i++) {
            uint pin = pins[i];
            char line[LCD_COLS + 1];
            snprintf(line, sizeof line, "GP%u", pin);
            lcd_print_line(0, "Servo pin hunt");
            lcd_print_line(1, line);
            printf("Servo pin hunt: GP%u\n", pin);
            servo_init(pin);
            for (int r = 0; r < 3; r++) {
                servo_write(pin, 60);  sleep_ms(500);
                servo_write(pin, 120); sleep_ms(500);
            }
            gpio_init(pin);   // release the pin again (plain input)
        }
    }
}
#endif

// Temporary diagnostic: reads each servo pin back and measures the pulse duty
// cycle. 90 deg should read 75 (7.5 %), 120 deg should read 92 (9.2 %), in
// permille. Near 0 means the line is held low (short to GND, or a servo input
// pulling it down); a correct value means the Pico drives the pin fine.
// The result goes to the LCD and the USB serial port. Never returns.
#define SERVO_SIGNAL_CHECK 0
#if SERVO_SIGNAL_CHECK
static unsigned sample_duty_permille(uint pin) {
    uint32_t hi = 0, n = 0;
    absolute_time_t end = make_timeout_time_ms(100);   // 5 servo periods
    while (!time_reached(end)) { hi += gpio_get(pin); n++; }
    return n ? (unsigned)((uint64_t)hi * 1000 / n) : 0;
}

static void servo_signal_check(void) {
    static const uint8_t pins[3] = {SERVO_YAW_PIN, SERVO_PITCH_PIN, SERVO_ROLL_PIN};
    unsigned d90[3], d120[3];
    while (true) {
        for (int i = 0; i < 3; i++) {
            servo_write(pins[i], 90);  sleep_ms(60); d90[i]  = sample_duty_permille(pins[i]);
            servo_write(pins[i], 120); sleep_ms(60); d120[i] = sample_duty_permille(pins[i]);
            servo_write(pins[i], 90);
            printf("GP%u: 90deg=%u  120deg=%u  (expect 75 / 92 permille)\n", pins[i], d90[i], d120[i]);
        }
        char line[LCD_COLS + 1];
        snprintf(line, sizeof line, "18:%3u 19:%3u", d90[0], d90[1]);
        lcd_print_line(0, line);
        snprintf(line, sizeof line, "26:%3u  (want 75)", d90[2]);
        lcd_print_line(1, line);
        printf("---\n");
        sleep_ms(1000);
    }
}
#endif

// Temporary buzzer check: plays each buzzer alone for 1.5 s (LCD shows which one and
// its GP pin), then GP9 as a steady DC level (for an active buzzer). Never returns.
// Set to 0 for the normal game.
#define BUZZER_TEST 0
#if BUZZER_TEST
static void buzzer_test(void) {
    while (true) {
        for (uint8_t k = 0; k < NUM_KEYS; k++) {
            char l1[LCD_COLS + 1];
            snprintf(l1, sizeof l1, "Buzzer %u = GP%u", k + 1, BUZZER_PINS[k]);
            lcd_print_line(0, "BUZZER TEST");
            lcd_print_line(1, l1);
            printf("Buzzer %u on GP%u: %s %u Hz\n", k + 1, BUZZER_PINS[k], NOTE_NAMES[k], (unsigned)NOTES[k]);
            buzzer_play_tone(k, NOTES[k]);
            sleep_ms(1500);
            buzzer_stop(k);
            sleep_ms(500);
        }
        // GP9 as a plain DC level: an active buzzer beeps on this, a passive one only clicks
        lcd_print_line(1, "GP9 steady HIGH");
        printf("GP9 steady HIGH\n");
        gpio_set_function(BUZZER_PINS[3], GPIO_FUNC_SIO);
        gpio_set_dir(BUZZER_PINS[3], GPIO_OUT);
        gpio_put(BUZZER_PINS[3], 1);
        sleep_ms(1500);
        gpio_put(BUZZER_PINS[3], 0);
        gpio_set_function(BUZZER_PINS[3], GPIO_FUNC_PWM);
        sleep_ms(1000);
    }
}
#endif

// Temporary touch monitor: LCD row 0 = live level of GP2..GP5 (1 = touched),
// row 1 = how many times each went HIGH (last digit). Touch a sensor and see which
// pin reacts. Never returns. Set to 0 for the normal game.
#define TOUCH_TEST 0
#if TOUCH_TEST
static void touch_test(void) {
    uint8_t cnt[4] = {0, 0, 0, 0};
    bool last[4] = {false, false, false, false};
    char prev0[LCD_COLS + 1] = "", prev1[LCD_COLS + 1] = "";
    lcd_print_line(0, "Touch monitor");
    lcd_print_line(1, "touch each key");
    sleep_ms(1500);
    while (true) {
        bool v[4];
        for (int k = 0; k < 4; k++) {
            v[k] = touch_pad_is_pressed(k);
            if (v[k] && !last[k]) {
                cnt[k] = (cnt[k] + 1) % 10;
                printf("GP%u went HIGH\n", TOUCH_PINS[k]);
            }
            if (!v[k] && last[k]) printf("GP%u went LOW\n", TOUCH_PINS[k]);
            last[k] = v[k];
        }
        char l0[LCD_COLS + 1], l1[LCD_COLS + 1];
        snprintf(l0, sizeof l0, "2:%d 3:%d 4:%d 5:%d", v[0], v[1], v[2], v[3]);
        snprintf(l1, sizeof l1, "count %u %u %u %u", cnt[0], cnt[1], cnt[2], cnt[3]);
        if (strcmp(l0, prev0)) { lcd_print_line(0, l0); strcpy(prev0, l0); }
        if (strcmp(l1, prev1)) { lcd_print_line(1, l1); strcpy(prev1, l1); }
        sleep_ms(20);
    }
}
#endif

// Temporary RGB check: cycles OFF -> "red" -> "green", 3 s each, with the LCD saying
// what the code is asking for. Never returns. Set to 0 for the normal game.
#define LED_COLOR_TEST 0
#if LED_COLOR_TEST
static void led_color_test(void) {
    while (true) {
        status_led_set(LED_OFF);
        lcd_print_line(0, "LED test");
        lcd_print_line(1, "code: OFF");
        printf("LED test: code asks OFF\n");
        sleep_ms(3000);
        status_led_set(LED_RED);
        lcd_print_line(1, "code: RED");
        printf("LED test: code asks RED (GP21 high)\n");
        sleep_ms(3000);
        status_led_set(LED_GREEN);
        lcd_print_line(1, "code: GREEN");
        printf("LED test: code asks GREEN (GP20 high)\n");
        sleep_ms(3000);
    }
}
#endif

// Temporary test mode: skips the melody and the MPU/camera alignment and runs the
// DC motor sequence + solenoid release straight away, then repeats it 5 s later
// (automatically, forever). Set to 0 for the normal game. Never returns.
#define ACTUATOR_TEST 0   // 1 = timed sequence, 2 = steady levels + wiring check for debugging; 0 = normal game
#if ACTUATOR_TEST == 2
// Plain GPIO levels, no PWM, all six L298N control pins held for 10 s per step.
// With a multimeter (black probe on L298N GND) every pin marked HIGH must read
// ~3.3 V on the L298N header, every LOW pin ~0 V. Never returns.
// Pin self-check: finds wires that are shorted together / shared between two Pico
// pins, and control pins that something holds LOW. Results go to serial + LCD.
static void wiring_check(void) {
    static const uint8_t drv[8] = {MOTOR_EN_PIN, MOTOR_IN1_PIN, MOTOR_IN2_PIN,
                                   SOL_EN_PIN, SOL_IN1_PIN, SOL_IN2_PIN, LED_G_PIN, LED_R_PIN};
    // every free pin except I2C (16/17) and the reset button (22)
    static const uint8_t lis[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
                                  18, 19, 20, 21, 26, 27, 28};
    int problems = 0;
    char first[LCD_COLS + 1] = "";
    printf("--- wiring check ---\n");

    for (unsigned i = 0; i < sizeof lis; i++) {
        gpio_set_function(lis[i], GPIO_FUNC_SIO);
        gpio_set_dir(lis[i], GPIO_IN);
        gpio_disable_pulls(lis[i]);
    }

    // 1) pull-up test: a control pin that reads LOW with a pull-up is held down
    for (int i = 0; i < 8; i++) {
        gpio_pull_up(drv[i]); sleep_ms(3);
        bool v = gpio_get(drv[i]);
        gpio_disable_pulls(drv[i]);
        if (!v) {
            problems++;
            printf("GP%u is held LOW (short to GND, or a low-resistance load)\n", drv[i]);
            if (!first[0]) snprintf(first, sizeof first, "GP%u held LOW", drv[i]);
        }
    }

    // 2) crosstalk: drive one control pin HIGH, every other pin should stay LOW
    for (unsigned i = 0; i < sizeof lis; i++) gpio_pull_down(lis[i]);
    sleep_ms(5);
    bool base[sizeof lis];
    printf("Pins reading HIGH with the Pico's pull-down on (something external drives them HIGH):");
    for (unsigned j = 0; j < sizeof lis; j++) {
        base[j] = gpio_get(lis[j]);
        if (base[j]) printf(" GP%u", lis[j]);
    }
    printf("\n");
    for (int i = 0; i < 8; i++) {
        gpio_disable_pulls(drv[i]);
        gpio_set_dir(drv[i], GPIO_OUT);
        gpio_put(drv[i], 1);
        sleep_ms(3);
        for (unsigned j = 0; j < sizeof lis; j++) {
            if (lis[j] == drv[i]) continue;
            if (!base[j] && gpio_get(lis[j])) {
                problems++;
                printf("GP%u HIGH also makes GP%u HIGH -> the two pins are wired together\n", drv[i], lis[j]);
                if (!first[0]) snprintf(first, sizeof first, "GP%u->GP%u joined", drv[i], lis[j]);
            }
        }
        gpio_put(drv[i], 0);
        gpio_set_dir(drv[i], GPIO_IN);
        gpio_pull_down(drv[i]);
    }
    for (unsigned i = 0; i < sizeof lis; i++) gpio_disable_pulls(lis[i]);

    if (problems) {
        printf("WIRING PROBLEMS FOUND: %d\n", problems);
        lcd_print_line(0, "Wiring problem!");
        lcd_print_line(1, first);
    } else {
        printf("wiring check: no shorts between pins, no pin held low\n");
        lcd_print_line(0, "Wiring check:");
        lcd_print_line(1, "no shorts found");
    }
    sleep_ms(4000);
}

static void actuator_test(void) {
    static const uint8_t pins[6] = {MOTOR_EN_PIN, MOTOR_IN1_PIN, MOTOR_IN2_PIN,
                                    SOL_EN_PIN, SOL_IN1_PIN, SOL_IN2_PIN};
    while (true) {
        wiring_check();
        for (int i = 0; i < 6; i++) {
            gpio_set_function(pins[i], GPIO_FUNC_SIO);   // drop PWM on GP12 -> plain output
            gpio_set_dir(pins[i], GPIO_OUT);
            gpio_put(pins[i], 0);
        }
        // Step 1: motor CW (ENA, IN1 high) + solenoid on (ENB, IN3 high)
        gpio_put(MOTOR_EN_PIN, 1); gpio_put(MOTOR_IN1_PIN, 1); gpio_put(MOTOR_IN2_PIN, 0);
        gpio_put(SOL_EN_PIN, 1);   gpio_put(SOL_IN1_PIN, 1);   gpio_put(SOL_IN2_PIN, 0);
        lcd_print_line(0, "1:EA I1 EB I3 ON");
        lcd_print_line(1, "HIGH 10s");
        printf("Step 1: GP12 GP13 GP0 GP15 HIGH, GP14 GP1 LOW (10 s)\n");
        sleep_ms(10000);

        // Step 2: motor CCW (ENA, IN2 high), solenoid still on
        gpio_put(MOTOR_IN1_PIN, 0); gpio_put(MOTOR_IN2_PIN, 1);
        lcd_print_line(0, "2:EA I2 EB I3 ON");
        lcd_print_line(1, "HIGH 10s");
        printf("Step 2: GP12 GP14 GP0 GP15 HIGH, GP13 GP1 LOW (10 s)\n");
        sleep_ms(10000);

        // Step 3: everything off
        for (int i = 0; i < 6; i++) gpio_put(pins[i], 0);
        lcd_print_line(0, "3: ALL LOW");
        lcd_print_line(1, "5s");
        printf("Step 3: all LOW (5 s)\n");
        sleep_ms(5000);
    }
}
#elif ACTUATOR_TEST == 3
// Solenoid only: energised 3 s, released 7 s, forever (the pause lets the coil cool).
static void actuator_test(void) {
    while (true) {
        lcd_print_line(0, "SOLENOID TEST");
        lcd_print_line(1, "Opening in 3s");
        printf("Solenoid test: opening in 3 s\n");
        sleep_ms(3000);
        solenoid_open();
        lcd_print_line(1, "OPEN  (3s)");
        printf("Solenoid open\n");
        sleep_ms(3000);
        solenoid_close();
        lcd_print_line(1, "CLOSED (7s)");
        printf("Solenoid closed\n");
        sleep_ms(7000);
    }
}
#elif ACTUATOR_TEST
static void actuator_test(void) {
    while (true) {
        lcd_print_line(0, "ACTUATOR TEST");
        lcd_print_line(1, "Starting in 3s");
        printf("Actuator test: starting in 3 s\n");
        sleep_ms(3000);
        reset_button_clear();

        if (!key_sequence()) continue;   // reset pressed mid-sequence: run it again

        // Repeats by itself after 5 s so the test can be watched without the button
        lcd_print_line(0, "Test done");
        lcd_print_line(1, "Repeat in 5s");
        printf("Actuator test done - repeating in 5 s\n");
        sleep_ms(5000);
    }
}
#endif

int main() {
    stdio_init_all();

    // Put every actuator in its safe startup position before reading inputs.
    dc_motor_init(MOTOR_EN_PIN, MOTOR_IN1_PIN, MOTOR_IN2_PIN);
    solenoid_init_hbridge(SOL_EN_PIN, SOL_IN1_PIN, SOL_IN2_PIN);

    reset_button_init(RESET_BTN_PIN, RESET_MIN_PRESS_MS);

    touch_pad_init(TOUCH_PINS, NUM_KEYS);
    buzzer_init(BUZZER_PINS, NUM_KEYS);
    sleep_ms(1500);   // give the USB serial time to connect so the messages below are seen

    // LCD first: probing a missing/flaky MPU-6050 first can leave the shared I2C
    // bus disturbed so that the LCD is not found. Retry a few times so a bad
    // first transfer doesn't leave the screen blank (white blocks).
    bool lcd_ok = false;
    for (int attempt = 0; attempt < 10 && !lcd_ok; attempt++) {
        lcd_ok = lcd_init(LCD_I2C, LCD_SDA_PIN, LCD_SCL_PIN, 0);
        if (!lcd_ok) sleep_ms(100);
    }
    mpu_ready = mpu6050_init(LCD_I2C, LCD_SDA_PIN, LCD_SCL_PIN);

    // I2C scan, so the serial monitor shows what is really on the bus
    // (read probe: harmless for both the LCD backpack and the MPU-6050)
    printf("I2C scan:");
    for (uint8_t addr = 8; addr < 120; addr++) {
        uint8_t dummy;
        if (i2c_read_blocking(LCD_I2C, addr, &dummy, 1, false) >= 0) printf(" 0x%02X", addr);
    }
    printf("\nLCD %s\n", lcd_ok ? "found" : "NOT found");
    printf("MPU-6050 %s\n", mpu_ready ? "found" : "NOT found");

    status_led_init(LED_R_PIN, LED_G_PIN, LED_B_PIN, LED_COMMON_ANODE);
    servo_init(SERVO_YAW_PIN);
    servo_init(SERVO_PITCH_PIN);
    servo_init(SERVO_ROLL_PIN);
    status_led_set(LED_RED);
#if SERVO_SIGNAL_CHECK
    servo_signal_check();  // never returns
#endif
#if SERVO_PIN_HUNT
    servo_pin_hunt();      // never returns
#endif

#if BUZZER_TEST
    buzzer_test();         // never returns
#endif
#if TOUCH_TEST
    touch_test();          // never returns
#endif
#if LED_COLOR_TEST
    led_color_test();      // never returns
#endif
#if ACTUATOR_TEST
    actuator_test();       // never returns
#endif

    show_progress();   // "Play the melody / Notes: 0/4"

    // Start from the keys' real state: a key that already reads "pressed" at boot
    // (faulty or unpowered touch module stuck HIGH) is not a new press, so it can't
    // play notes or complete the melody by itself. It only counts after it has
    // been seen released and then pressed again.
    bool     was_pressed[NUM_KEYS];
    uint32_t last_change_ms[NUM_KEYS] = {0};
    for (uint8_t k = 0; k < NUM_KEYS; k++) {
        was_pressed[k] = touch_pad_is_pressed(k);
        if (was_pressed[k]) printf("Touch key %u (GP%u) reads pressed at boot - ignored until released\n", k, TOUCH_PINS[k]);
    }

    // Reset button diagnostic: report GP22's level at boot and on every change
    // (HIGH = button open, LOW = pressed). A pin that is LOW from the start means the
    // two button legs used are the same pair; a pin that never changes means no contact.
    bool btn_down = reset_button_is_down();
    printf("Reset button GP22 at boot: %s\n", btn_down ? "LOW (stuck low or pressed)" : "HIGH (open - normal)");

    while (true) {
        poll_camera();

        bool btn_now = reset_button_is_down();
        if (btn_now != btn_down) {
            btn_down = btn_now;
            printf("Reset button GP22 = %s\n", btn_now ? "LOW (pressed)" : "HIGH (released)");
        }

        if (reset_button_pressed()) {
            reset_game();
            for (uint8_t k = 0; k < NUM_KEYS; k++) was_pressed[k] = touch_pad_is_pressed(k);
            continue;
        }

        // Touch keys not working: skip the melody and go straight to alignment
        // (also after every reset). Set SKIP_MELODY to 0 to play the melody again.
        if (SKIP_MELODY && state == STATE_MELODY) {
            begin_alignment();
            continue;
        }

        uint32_t t = now_ms();

        if (state == STATE_ALIGN) {
            update_alignment();
            continue;
        }

        // Timeout while waiting for the next note (no key pressed at all)
        if (state == STATE_MELODY && progress > 0 && (t - last_press_ms) >= MAX_GAP_MS) {
            restart_sequence("Too slow!");
        }

        for (uint8_t k = 0; k < NUM_KEYS; k++) {
            if (k == DISABLED_KEY) continue;   // broken sensor: never plays, never counts as a wrong note
            bool pressed = touch_pad_is_pressed(k);

            // Debounce: ignore changes that happen too quickly
            if (pressed == was_pressed[k] || (t - last_change_ms[k]) < DEBOUNCE_MS) {
                continue;
            }
            was_pressed[k] = pressed;
            last_change_ms[k] = t;
            printf("Touch key %u (GP%u) %s\n", k + 1, TOUCH_PINS[k], pressed ? "pressed" : "released");

            if (state != STATE_MELODY) continue;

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

#ifndef HUSKYLENS_H
#define HUSKYLENS_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"

// HuskyLens smart camera over I2C (address 0x32, protocol set to I2C in its menu).
// It sits on its own bus (I2C1, GP10 = SDA, GP11 = SCL), separate from the LCD/MPU bus.
//
// The HuskyLens cannot decode ArUco markers, so it is used in "Object Classification"
// mode: each marker (cube face) is LEARNED on the camera and gets an ID (1, 2, 3, ...).
// This driver reports which learned IDs are currently seen.
// Every call has a timeout, so a missing camera can never freeze the program.

#define HUSKY_ADDR        0x32
#define HUSKY_MAX_BLOCKS  8

typedef enum {
    HUSKY_ALGO_FACE_RECOGNITION = 0,
    HUSKY_ALGO_OBJECT_TRACKING = 1,
    HUSKY_ALGO_OBJECT_RECOGNITION = 2,
    HUSKY_ALGO_LINE_TRACKING = 3,
    HUSKY_ALGO_COLOR_RECOGNITION = 4,
    HUSKY_ALGO_TAG_RECOGNITION = 5,
    HUSKY_ALGO_OBJECT_CLASSIFICATION = 6,
} husky_algo_t;

typedef struct {
    uint16_t x, y, w, h;   // centre and size in camera pixels (320 x 240)
    uint16_t id;           // learned ID, 0 = seen but not learned
} husky_block_t;

// Sets up the I2C bus and checks that the camera answers. Returns false if it doesn't.
bool huskylens_init(i2c_inst_t *i2c, uint sda_pin, uint scl_pin);

// Is the camera answering? (knock command)
bool huskylens_alive(void);

bool huskylens_set_algorithm(husky_algo_t algo);

// Reads all blocks the camera currently sees. Returns the number of blocks (0..max),
// or -1 on a communication error.
int huskylens_read_blocks(husky_block_t *out, int max);

#endif

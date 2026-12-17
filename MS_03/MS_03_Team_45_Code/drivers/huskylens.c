#include "huskylens.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"

// Frame: 55 AA 11 <len> <cmd> <data...> <checksum = sum of all previous bytes & 0xFF>
#define CMD_REQUEST         0x20
#define CMD_KNOCK           0x2C
#define CMD_ALGORITHM       0x2D
#define RET_INFO            0x29
#define RET_BLOCK           0x2A
#define RET_OK              0x2E

#define FRAME_OVERHEAD      6      // header(3) + len + cmd + checksum
#define TIMEOUT_US          30000

static i2c_inst_t *hl_i2c;

static bool send_frame(uint8_t cmd, const uint8_t *data, uint8_t len) {
    uint8_t buf[16];
    if (len > 10) return false;
    buf[0] = 0x55; buf[1] = 0xAA; buf[2] = 0x11; buf[3] = len; buf[4] = cmd;
    for (uint8_t i = 0; i < len; i++) buf[5 + i] = data[i];
    uint8_t sum = 0;
    for (uint8_t i = 0; i < 5 + len; i++) sum += buf[i];
    buf[5 + len] = sum;
    int n = 6 + len;
    return i2c_write_timeout_us(hl_i2c, HUSKY_ADDR, buf, n, false, TIMEOUT_US) == n;
}

// Reads one frame; returns its command (or -1 on error). `data` gets up to 16 bytes.
static int read_frame(uint8_t *data, uint8_t *len_out) {
    uint8_t head[5];
    if (i2c_read_timeout_us(hl_i2c, HUSKY_ADDR, head, 5, false, TIMEOUT_US) != 5) return -1;
    if (head[0] != 0x55 || head[1] != 0xAA || head[2] != 0x11) return -1;
    uint8_t len = head[3];
    if (len > 16) return -1;
    uint8_t rest[17];
    if (i2c_read_timeout_us(hl_i2c, HUSKY_ADDR, rest, len + 1, false, TIMEOUT_US) != len + 1) return -1;

    uint8_t sum = 0;
    for (int i = 0; i < 5; i++) sum += head[i];
    for (int i = 0; i < len; i++) sum += rest[i];
    if (sum != rest[len]) return -1;

    for (int i = 0; i < len; i++) data[i] = rest[i];
    *len_out = len;
    return head[4];
}

bool huskylens_init(i2c_inst_t *i2c, uint sda_pin, uint scl_pin) {
    hl_i2c = i2c;
    i2c_init(hl_i2c, 100 * 1000);
    gpio_set_function(sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(sda_pin);
    gpio_pull_up(scl_pin);
    for (int attempt = 0; attempt < 5; attempt++) {
        if (huskylens_alive()) return true;
        sleep_ms(50);
    }
    return false;
}

bool huskylens_alive(void) {
    uint8_t d[16], len;
    if (!send_frame(CMD_KNOCK, NULL, 0)) return false;
    sleep_ms(5);
    return read_frame(d, &len) == RET_OK;
}

bool huskylens_set_algorithm(husky_algo_t algo) {
    uint8_t data[2] = {(uint8_t)algo, 0};
    uint8_t d[16], len;
    if (!send_frame(CMD_ALGORITHM, data, 2)) return false;
    sleep_ms(500);   // the camera needs a moment to switch algorithm
    return read_frame(d, &len) == RET_OK;
}

int huskylens_read_blocks(husky_block_t *out, int max) {
    uint8_t d[16], len;
    if (!send_frame(CMD_REQUEST, NULL, 0)) return -1;
    sleep_ms(2);
    if (read_frame(d, &len) != RET_INFO || len < 2) return -1;
    int count = d[0] | (d[1] << 8);
    int stored = 0;
    for (int i = 0; i < count; i++) {
        if (read_frame(d, &len) != RET_BLOCK || len < 10) return -1;
        if (stored < max) {
            out[stored].x  = d[0] | (d[1] << 8);
            out[stored].y  = d[2] | (d[3] << 8);
            out[stored].w  = d[4] | (d[5] << 8);
            out[stored].h  = d[6] | (d[7] << 8);
            out[stored].id = d[8] | (d[9] << 8);
            stored++;
        }
    }
    return stored;
}

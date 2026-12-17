#include "lcd.h"

#include <stdarg.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"

// PCF8574 pin mapping used by HW-61 and almost all backpacks:
// P0=RS  P1=RW  P2=EN  P3=Backlight  P4..P7=D4..D7
#define PIN_RS 0x01
#define PIN_EN 0x04
#define PIN_BL 0x08

// HD44780 commands
#define CMD_CLEAR        0x01
#define CMD_HOME         0x02
#define CMD_ENTRY_MODE   0x04
#define CMD_DISPLAY_CTRL 0x08
#define CMD_FUNCTION_SET 0x20
#define CMD_SET_CGRAM    0x40
#define CMD_SET_DDRAM    0x80

#define ENTRY_LEFT       0x02
#define DISPLAY_ON       0x04
#define CURSOR_ON        0x02
#define BLINK_ON         0x01
#define FUNC_2LINE       0x08   // 4-bit mode, 2 lines, 5x8 font

static i2c_inst_t *lcd_i2c;
static uint8_t lcd_addr;
static uint8_t backlight = PIN_BL;
static uint8_t display_ctrl = DISPLAY_ON;

static void expander_write(uint8_t data) {
    if (lcd_addr == 0) return;   // LCD not found yet: don't write to address 0 (general call)
    data |= backlight;
    i2c_write_blocking(lcd_i2c, lcd_addr, &data, 1, false);
}

static void pulse_enable(uint8_t data) {
    expander_write(data | PIN_EN);
    sleep_us(1);
    expander_write(data & ~PIN_EN);
    sleep_us(50);
}

static void write_nibble(uint8_t nibble_high, uint8_t mode) {
    uint8_t data = (nibble_high & 0xF0) | mode;
    expander_write(data);
    pulse_enable(data);
}

static void send(uint8_t value, uint8_t mode) {
    write_nibble(value & 0xF0, mode);
    write_nibble((uint8_t)(value << 4), mode);
}

static void command(uint8_t cmd) {
    send(cmd, 0);
}

static bool device_present(uint8_t addr) {
    uint8_t dummy;
    return i2c_read_blocking(lcd_i2c, addr, &dummy, 1, false) >= 0;
}

bool lcd_init(i2c_inst_t *i2c, uint sda_pin, uint scl_pin, uint8_t addr) {
    lcd_i2c = i2c;

    i2c_init(lcd_i2c, 100 * 1000);
    gpio_set_function(sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(sda_pin);
    gpio_pull_up(scl_pin);

    // Retry: the first transfer right after switching the pins to I2C can glitch
    uint8_t found = 0;
    for (int attempt = 0; attempt < 5 && !found; attempt++) {
        if (addr != 0)                 { if (device_present(addr)) found = addr; }
        else if (device_present(0x27)) found = 0x27;
        else if (device_present(0x3F)) found = 0x3F;
        if (!found) sleep_ms(20);
    }
    if (!found) return false;
    addr = found;
    lcd_addr = addr;

    // HD44780 power-on init sequence for 4-bit mode
    sleep_ms(50);
    expander_write(0);
    sleep_ms(10);
    write_nibble(0x30, 0); sleep_ms(5);
    write_nibble(0x30, 0); sleep_ms(5);
    write_nibble(0x30, 0); sleep_us(150);
    write_nibble(0x20, 0);

    command(CMD_FUNCTION_SET | FUNC_2LINE);
    display_ctrl = DISPLAY_ON;
    command(CMD_DISPLAY_CTRL | display_ctrl);
    lcd_clear();
    command(CMD_ENTRY_MODE | ENTRY_LEFT);
    return true;
}

void lcd_clear(void) {
    command(CMD_CLEAR);
    sleep_ms(2);
}

void lcd_home(void) {
    command(CMD_HOME);
    sleep_ms(2);
}

void lcd_set_cursor(uint8_t row, uint8_t col) {
    static const uint8_t row_offsets[] = {0x00, 0x40, 0x14, 0x54};
    if (row >= LCD_ROWS) row = LCD_ROWS - 1;
    if (col >= LCD_COLS) col = LCD_COLS - 1;
    command(CMD_SET_DDRAM | (row_offsets[row] + col));
}

void lcd_putc(char c) {
    send((uint8_t)c, PIN_RS);
}

void lcd_print(const char *str) {
    while (*str) lcd_putc(*str++);
}

// Re-run the HD44780 4-bit init sequence. If electrical noise (servos, motor)
// made the LCD miss half a byte, every following character is garbage until
// the display is re-synchronised like this.
static void lcd_resync(void) {
    write_nibble(0x30, 0); sleep_ms(5);
    write_nibble(0x30, 0); sleep_us(150);
    write_nibble(0x30, 0); sleep_us(150);
    write_nibble(0x20, 0);
    command(CMD_FUNCTION_SET | FUNC_2LINE);
    command(CMD_DISPLAY_CTRL | display_ctrl);
    command(CMD_ENTRY_MODE | ENTRY_LEFT);
}

#define LCD_RESYNC_MS 2000

void lcd_print_line(uint8_t row, const char *str) {
    // Writing line 0 starts a new screen: re-sync at most every 2 s, so
    // garbled text caused by noise fixes itself without a visible flicker
    static uint32_t last_sync = 0;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (row == 0 && now - last_sync >= LCD_RESYNC_MS) {
        lcd_resync();
        last_sync = now;
    }
    lcd_set_cursor(row, 0);
    uint8_t i = 0;
    for (; i < LCD_COLS && str[i]; i++) lcd_putc(str[i]);
    for (; i < LCD_COLS; i++) lcd_putc(' ');
}

void lcd_printf(const char *fmt, ...) {
    char buf[LCD_COLS * LCD_ROWS + 1];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof buf, fmt, args);
    va_end(args);
    lcd_print(buf);
}

void lcd_backlight(bool on) {
    backlight = on ? PIN_BL : 0;
    expander_write(0);
}

void lcd_display(bool on) {
    if (on) display_ctrl |= DISPLAY_ON; else display_ctrl &= ~DISPLAY_ON;
    command(CMD_DISPLAY_CTRL | display_ctrl);
}

void lcd_cursor(bool show, bool blink) {
    display_ctrl = (display_ctrl & DISPLAY_ON)
                 | (show ? CURSOR_ON : 0)
                 | (blink ? BLINK_ON : 0);
    command(CMD_DISPLAY_CTRL | display_ctrl);
}

void lcd_create_char(uint8_t slot, const uint8_t pattern[8]) {
    command(CMD_SET_CGRAM | ((slot & 0x07) << 3));
    for (uint8_t i = 0; i < 8; i++) send(pattern[i], PIN_RS);
    command(CMD_SET_DDRAM);
}

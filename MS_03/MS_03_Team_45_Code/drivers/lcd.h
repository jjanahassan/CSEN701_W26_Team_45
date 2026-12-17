#ifndef LCD_H
#define LCD_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"

// Driver for a 16x2 HD44780 character LCD behind a PCF8574 I2C backpack (HW-61).
// The I2C bus is shared with the MPU-6050 (address 0x68).

#define LCD_COLS 16
#define LCD_ROWS 2

// Backpack address: 0x27 (PCF8574T) or 0x3F (PCF8574AT). Pass 0 to auto-detect.
// Initialises the I2C bus at 100 kHz (the PCF8574's maximum).
// Returns false if no LCD answered.
bool lcd_init(i2c_inst_t *i2c, uint sda_pin, uint scl_pin, uint8_t addr);

void lcd_clear(void);
void lcd_home(void);
void lcd_set_cursor(uint8_t row, uint8_t col);
void lcd_putc(char c);
void lcd_print(const char *str);

// Writes str on the given row and pads the rest of the row with spaces,
// so old text is overwritten without needing lcd_clear() (no flicker).
void lcd_print_line(uint8_t row, const char *str);

// printf-style output at the current cursor position.
void lcd_printf(const char *fmt, ...);

void lcd_backlight(bool on);
void lcd_display(bool on);
void lcd_cursor(bool show, bool blink);

// Define a custom character (slot 0-7, 8 rows of 5-bit patterns).
// Print it afterwards with lcd_putc(slot).
void lcd_create_char(uint8_t slot, const uint8_t pattern[8]);

#endif

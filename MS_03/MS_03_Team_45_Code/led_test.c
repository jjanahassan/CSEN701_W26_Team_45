// RGB / status LED test on GP21 (red) and GP20 (green).
// Phase A "HIGH = on" (common cathode / long leg to GND): red, green, both, off.
// Phase B "LOW = on"  (common anode / long leg to 3V3):    red, green, both, off.
// Whichever phase lights the colours correctly tells you the LED type.
#include <stdio.h>
#include "pico/stdlib.h"

#define R_PIN 21
#define G_PIN 20

static void show(const char *label, bool r_hi, bool g_hi) {
    printf("%s\n", label);
    gpio_put(R_PIN, r_hi);
    gpio_put(G_PIN, g_hi);
    sleep_ms(1500);
}

int main(void) {
    stdio_init_all();
    gpio_init(R_PIN); gpio_set_dir(R_PIN, GPIO_OUT);
    gpio_init(G_PIN); gpio_set_dir(G_PIN, GPIO_OUT);
    sleep_ms(2000);
    printf("\n=== LED test (GP21 red, GP20 green) ===\n");

    while (true) {
        printf("--- Phase A: HIGH = on (common cathode) ---\n");
        show("A: RED   (GP21 high)", 1, 0);
        show("A: GREEN (GP20 high)", 0, 1);
        show("A: BOTH  high",        1, 1);
        show("A: all low",           0, 0);

        printf("--- Phase B: LOW = on (common anode) ---\n");
        show("B: RED   (GP21 low, GP20 high)", 0, 1);
        show("B: GREEN (GP20 low, GP21 high)", 1, 0);
        show("B: BOTH  low",                   0, 0);
        show("B: all high",                    1, 1);
    }
}

// Touch pad test: prints the raw level of GP2..GP5 whenever one changes (1 = touched).
#include <stdio.h>
#include "pico/stdlib.h"

int main(void) {
    stdio_init_all();
    static const uint8_t pins[4] = {2, 3, 4, 5};
    for (int i = 0; i < 4; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_pull_down(pins[i]);
    }
    sleep_ms(2500);
    printf("\n=== touch test (GP2..GP5, 1 = touched) ===\n");

    int last[4] = {-1, -1, -1, -1};
    uint32_t last_print = 0;
    while (true) {
        bool changed = false;
        int now[4];
        for (int i = 0; i < 4; i++) {
            now[i] = gpio_get(pins[i]);
            if (now[i] != last[i]) { changed = true; last[i] = now[i]; }
        }
        uint32_t t = to_ms_since_boot(get_absolute_time());
        if (changed || t - last_print > 3000) {
            printf("GP2=%d GP3=%d GP4=%d GP5=%d\n", now[0], now[1], now[2], now[3]);
            last_print = t;
        }
        sleep_ms(10);
    }
}

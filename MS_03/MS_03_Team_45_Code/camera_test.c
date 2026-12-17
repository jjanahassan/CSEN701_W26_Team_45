// HuskyLens test: Object Classification mode, prints the learned IDs it sees.
// Wiring: SDA GP10, SCL GP11 (I2C1). Camera protocol must be set to I2C.
#include <stdio.h>
#include "pico/stdlib.h"
#include "huskylens.h"

#define CAM_SDA 10
#define CAM_SCL 11

int main(void) {
    stdio_init_all();
    sleep_ms(2500);
    printf("\n=== HuskyLens test (I2C1: SDA GP%d, SCL GP%d) ===\n", CAM_SDA, CAM_SCL);

    bool ok = huskylens_init(i2c1, CAM_SDA, CAM_SCL);
    printf("HuskyLens %s\n", ok ? "found" : "NOT found");
    while (!ok) { sleep_ms(1000); ok = huskylens_init(i2c1, CAM_SDA, CAM_SCL); printf("retry: %s\n", ok ? "found" : "not found"); }

    printf("set Object Classification: %s\n",
           huskylens_set_algorithm(HUSKY_ALGO_OBJECT_CLASSIFICATION) ? "ok" : "FAILED");

    while (true) {
        husky_block_t b[HUSKY_MAX_BLOCKS];
        int n = huskylens_read_blocks(b, HUSKY_MAX_BLOCKS);
        if (n < 0) printf("read error\n");
        else if (n == 0) printf("nothing seen\n");
        else for (int i = 0; i < n; i++)
            printf("seen ID %u  at x=%u y=%u  size %ux%u\n", b[i].id, b[i].x, b[i].y, b[i].w, b[i].h);
        sleep_ms(300);
    }
}

#include "pico/stdlib.h"
#include "hardware/uart.h"

#define ROT_SW 12

int main() {
    gpio_init(ROT_SW);
    gpio_set_dir(ROT_SW, GPIO_IN);
    gpio_pull_up(ROT_SW);

    if (gpio_get(ROT_SW)==0) {
        calibration();
    }
}

void calibration(void) {

}
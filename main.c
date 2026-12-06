#include "pico/stdlib.h"
#include "hardware/adc.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define ROT_SW 12
#define SW0 9
#define LED_D1 21
#define GP28 28
#define FULL_SPIN 4096
#define PILL_TRIGGER 350

#define GP2 2
#define GP3 3
#define GP6 6
#define GP13 13
#define GP27 27
#define GP28 28

const int stepping[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1}
};

const int pins[4] = {GP2,GP3,GP6,GP13};

uint32_t last_time = 0;
bool led_state = false;
int full_spin=0;

void motor_move(int steps, int direction);

bool calibration(void);

void dispence(void);

int main() {
    stdio_init_all();

    printf("PROGRAM STARTED\n");

    printf("USB connected!\n");
    gpio_init(LED_D1);
    gpio_set_dir(LED_D1, GPIO_OUT);

    gpio_init(SW0);
    gpio_set_dir(SW0, GPIO_IN);
    gpio_pull_up(SW0);

    gpio_init(ROT_SW);
    gpio_set_dir(ROT_SW, GPIO_IN);
    gpio_pull_up(ROT_SW);

    adc_init();
    adc_gpio_init(GP27);
    adc_select_input(1);

    for (int i = 0; i < 4; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
    }

    gpio_init(GP28);
    gpio_set_dir(GP28, GPIO_IN);
    gpio_pull_up(GP28);

    printf("BUTTON STATE: %d\n", gpio_get(ROT_SW));

    while (true) {
        if (time_us_32() - last_time >= 500000) {
            last_time = time_us_32();
            led_state = !led_state;
            gpio_put(LED_D1, led_state);
        }
        if (gpio_get(ROT_SW) == 0) {
            gpio_put(LED_D1, false);
            if (calibration()) {
                gpio_put(LED_D1, true);
                while (gpio_get(SW0) != 0) {
                    sleep_ms(10);
                }
                printf("DISPENCE STARTED.\n");
                for (int f = 0; f < 7; f++) {
                    dispence();
                }
            }
        }
    }
    printf("Dispense was completed\n");
    printf("restart\n");
}

void set_step(int step_value) {
    for (int f = 0; f < 4; f++) {
        gpio_put(pins[f], stepping[step_value][f]);
    }
}

void motor_move(int steps, int direction) {
    static int turn = 0;
    for (int i = 0; i < steps; i++) {
        if (turn > 7) {
            turn = 0;
        }
        if (turn < 0) {
            turn = 7;
        }
        set_step(turn);
        sleep_ms(5);
        if (direction > 0) {
            turn++;
        } else {
            turn--;
        }
    }
}


bool calibration(void) {
    int previous_state = gpio_get(GP28);
    int current_state;
    int open_gate = 0, close_gate = 0, middle_of_gate = 0, steps = 0, opening_width = 0;
    int calibration_step = 1;
    bool calibration = true;
    int start_point=0;
    int finish_point=0;
    printf("CALIBRATION STARTED. STEP %d: GATE FOUND\n", calibration_step);
    while (calibration) {
        motor_move(1, 1);
        steps++;
        if (calibration_step == 1) {
            current_state = gpio_get(GP28);

            if (previous_state == 1 && current_state == 0) {
                if (start_point==0) {
                    start_point=steps;
                    open_gate=steps;
                    printf("OPEN GATE IS %d.\n", open_gate);
                }else {
                    finish_point=steps;
                    full_spin=finish_point-start_point;

                    printf("Amount of steps: %d. Width is %d. Middle is %d\n", full_spin, opening_width, middle_of_gate);
                    steps=0;
                }

            }
            if (previous_state == 0 && current_state == 1) {
                close_gate = steps;
                printf("CLOSE GATE IS %d.\n", close_gate);
                opening_width=close_gate-open_gate;
                middle_of_gate=opening_width/2;
            }
            previous_state=current_state;
            if (open_gate > 0 && close_gate > 0) {
                if (close_gate < open_gate) {
                    printf("YES HOLE.\n");
                    opening_width = (FULL_SPIN - open_gate) + close_gate;
                    if (open_gate + opening_width / 2 > FULL_SPIN) {
                        printf("AFTER 0 CENTER IS.\n");
                        middle_of_gate = (opening_width / 2 + open_gate) - FULL_SPIN;
                    } else {
                        printf("BEFORE 0 CENTER IS.\n");
                        middle_of_gate = opening_width / 2 + open_gate;
                    }
                } else {
                    printf("NO HOLE.\n");
                    opening_width = close_gate - open_gate;
                    middle_of_gate = open_gate + opening_width / 2;
                }
                printf("MIDDLE GATE IS %d. WIDTH IS %d.\n", middle_of_gate, opening_width);
                calibration_step = 2;
                printf("CALIBRATION. STEP %d: FINNISH THE SPIN.\n", calibration_step);
                /*continue;*/
            }
            previous_state = current_state;
        }
        if (calibration_step == 2) {
            if (steps == FULL_SPIN) {
                calibration_step = 3;
                printf("CALIBRATION. STEP %d: FOCUS TO GATE.\n", calibration_step);
                steps = 0;
                /*continue;*/
            }
        }
        if (calibration_step == 3) {
            if (steps == middle_of_gate) {
                calibration = false;
                printf("CALIBRATION COMPLETE.\n");
                return true;
            }
        }
    }
    return false;
}

void dispence(void) {
    bool led_state = false;
    bool pill_drop = false;
    for (int s = 0; s <= FULL_SPIN / 8; s++) {
        motor_move(1, 1);

        uint16_t value = adc_read();

        if (value < PILL_TRIGGER) {
            printf("PILL WAS DISPENCED\n");
            pill_drop = true;
            sleep_ms(250);
        }

    }
    if (!pill_drop) {
        printf("PILL WAS NOT DISPENCED\n");
        for (int i = 0; i < 10; i++) {
            led_state = !led_state;
            gpio_put(LED_D1, led_state);
            sleep_ms(300);
        }
    }
    sleep_ms(5000);
}

#include "pico/stdlib.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define ROT_SW 12
#define GP28 28
#define FULL_SPIN 4096

#define GP2 2
#define GP3 3
#define GP6 6
#define GP13 13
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

void motor_move(int steps, int direction);
void calibration(void);

int main() {
    stdio_init_all();

    printf("PROGRAM STARTED\n");

    printf("USB connected!\n");

    gpio_init(ROT_SW);
    gpio_set_dir(ROT_SW, GPIO_IN);
    gpio_pull_up(ROT_SW);

    for (int i = 0; i < 4; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
    }

    gpio_init(GP28);
    gpio_set_dir(GP28, GPIO_IN);
    gpio_pull_up(GP28);

    printf("BUTTON STATE: %d\n", gpio_get(ROT_SW));

    while (true) {
        if (gpio_get(ROT_SW) == 0) {
            calibration();

            sleep_ms(500);
        }
    }
}

void set_step(int step_value) {
    for (int f = 0; f < 4; f++) {
        gpio_put(pins[f], stepping[step_value][f]);
    }
}

void motor_move(int steps, int direction) {
    static int turn=0;
    for (int i=0;i<steps;i++) {
        if (turn>7) {
            turn=0;
        }
        if (turn<0) {
            turn=7;
        }
        set_step(turn);
        sleep_ms(5);
        if (direction>0) {
            turn++;
        } else {
            turn--;
        }
    }
}

void calibration(void) {
    int previous_state=gpio_get(GP28);
    int current_state;
    int open_gate = 0,close_gate = 0,middle_of_gate = 0,steps = 0;
    int calibration_step=1;
    bool calibration=true;

    while (calibration) {
        motor_move(1,1);
        steps++;
        if (calibration_step==1) {
            current_state=gpio_get(GP28);
            if (previous_state==1&&current_state==0) {
                open_gate=steps;
            }
            if (previous_state==0&&current_state==1) {
                close_gate=steps;
            }
            if (open_gate>0&&close_gate>0) {
                int opening_width=close_gate-open_gate;
                middle_of_gate=open_gate+opening_width/2;
                calibration_step=2;
                /*continue;*/
            }
            previous_state=current_state;
        }
        if (calibration_step==2) {
            if (steps==FULL_SPIN) {
                calibration_step=3;
                steps=0;
                /*continue;*/
            }
        }
        if (calibration_step==3) {
            if (steps==middle_of_gate) {
                calibration=false;
            }
        }
    }
}


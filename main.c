#include "pico/stdlib.h"
#include "hardware/adc.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define ROT_SW 12
#define SW0 9
#define LED_D1 21

#define PILL_TRIGGER 350
#define STEPS_LIMIT 10000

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
int full_spin = 0;

void motor_move(int steps, int direction);

bool calibration(void);

void dispence(void);

int main()
{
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

    for (int i = 0; i < 4; i++)
    {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
    }

    gpio_init(GP28);
    gpio_set_dir(GP28, GPIO_IN);
    gpio_pull_up(GP28);

    printf("BUTTON STATE: %d\n", gpio_get(ROT_SW));

    while (true)
    {
        if (time_us_32() - last_time >= 500000)
        {
            last_time = time_us_32();
            led_state = !led_state;
            gpio_put(LED_D1, led_state);
        }
        if (gpio_get(ROT_SW) == 0)
        {
            gpio_put(LED_D1, false);
            if (calibration())
            {
                gpio_put(LED_D1, true);
                while (gpio_get(SW0) != 0)
                {
                    sleep_ms(10);
                }
                printf("DISPENCE STARTED.\n");
                for (int f = 0; f < 7; f++)
                {
                    dispence();
                }
                printf("Dispense was completed\n");
                printf("restart\n");
            }
            else
            {
                printf("CALIBRATION FAILED.\n");
                printf("restart\n");
            }
        }
    }
}

void set_step(int step_value)
{
    for (int f = 0; f < 4; f++)
    {
        gpio_put(pins[f], stepping[step_value][f]);
    }
}

void motor_move(int steps, int direction)
{
    static int turn = 0;
    for (int i = 0; i < steps; i++)
    {
        if (turn > 7)
        {
            turn = 0;
        }
        if (turn < 0)
        {
            turn = 7;
        }
        set_step(turn);
        sleep_ms(5);
        if (direction > 0)
        {
            turn++;
        }
        else
        {
            turn--;
        }
    }
}


bool calibration(void)
{
    int previous_state = gpio_get(GP28);
    int current_state;
    int open_gate = 0, close_gate = 0, middle_of_gate = 0, steps = 0, opening_width = 0;
    int calibration_step = 1;
    bool calibration = true;
    int start_point = 0;
    int finish_point = 0;
    printf("CALIBRATION STARTED. STEP %d: GATE FOUND & SPIN FINISH.\n", calibration_step);
    while (calibration)
    {
        motor_move(1, 1);
        steps++;
        if (calibration_step == 1)
        {
            current_state = gpio_get(GP28);
            /*This part happens only when sensor notices change from dark to light (Summ. happens only twice per calibration)*/
            if (previous_state == 1 && current_state == 0)
            {
                /*This part happens only when sensor notices change is found for first time*/
                if (start_point == 0)
                {
                    start_point = steps;
                    open_gate = steps;
                    printf("OPEN GATE IS %d.\n", open_gate);
                }
                /*This part happens only when sensor notices change is found for second time.
                 *It's always the end of first calibration step*/
                else
                {
                    finish_point = steps;
                    full_spin = finish_point - start_point; /*How much steps in 1 full spin*/

                    printf("Amount of steps: %d.\n", full_spin);
                    steps = 0;

                    printf("CALIBRATION. STEP %d WAS COMPLETE.\n", calibration_step);
                    calibration_step = 2;

                    printf("CALIBRATION. STEP %d: FOCUS TO GATE.\n", calibration_step);
                }
            }
            /*This part happens only when sensor notices change from light to dark for 1 time*/
            if (previous_state == 0 && current_state == 1 && close_gate == 0)
            {
                close_gate = steps;
                printf("CLOSE GATE IS %d.\n", close_gate);
            }

            /*This part happens only when open_gate and close_gate were found,
             *but before middle_gate will be found
             Only 1 time*/
            if (open_gate > 0 && close_gate > 0 && middle_of_gate == 0 && full_spin != 0)
            {
                /*This part happens only if calibration started from light*/
                if (close_gate < open_gate)
                {
                    printf("YES HOLE.\n");
                    opening_width = (full_spin - open_gate) + close_gate;
                    if (open_gate + opening_width / 2 > full_spin)
                    {
                        printf("AFTER 0 CENTER IS.\n");
                        middle_of_gate = (opening_width / 2 + open_gate) - full_spin;
                    }
                    else
                    {
                        printf("BEFORE 0 CENTER IS.\n");
                        middle_of_gate = opening_width / 2 + open_gate;
                    }
                }
                else
                /*This part happens only if calibration started from dark*/
                {
                    printf("NO HOLE.\n");
                    opening_width = close_gate - open_gate;
                    middle_of_gate = open_gate + opening_width / 2;
                }
                printf("MIDDLE GATE IS %d. WIDTH IS %d.\n", middle_of_gate, opening_width);
                /*continue;*/
            }
            previous_state = current_state;
            if (steps >= STEPS_LIMIT) {
                printf("STEPS LIMIT:%d EXCEEDED.\n", steps);
                return false;
            }
        }
        /*It always starts from opening edge*/
        if (calibration_step == 2)
        {
            /*steps is 0, so motor should be moved to half of gate*/
            if (steps == opening_width / 2)
            {
                printf("CALIBRATION. STEP %d WAS COMPLETE.\n", calibration_step);
                printf("CALIBRATION IS COMPLETE.\n");
                return true;
            }
        }
    }
    return false;
}

void dispence(void)
{
    bool led_state = false;
    bool pill_drop = false;
    for (int s = 0; s <= full_spin / 8; s++)
    {
        motor_move(1, 1);

        uint16_t value = adc_read();

        if (value < PILL_TRIGGER)
        {
            printf("PILL WAS DISPENCED\n");
            pill_drop = true;
            sleep_ms(250);
        }
    }
    if (!pill_drop)
    {
        printf("PILL WAS NOT DISPENCED\n");
        for (int i = 0; i < 10; i++)
        {
            led_state = !led_state;
            gpio_put(LED_D1, led_state);
            sleep_ms(300);
        }
    }
    sleep_ms(5000);
}

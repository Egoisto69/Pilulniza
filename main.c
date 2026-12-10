#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/i2c.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#define ROT_SW 12
#define SW0 9
#define LED_D1 21

#define I2C_PORT i2c0
#define SDA_PIN 16
#define SCL_PIN 17
#define EEPROM_AD 0x50
#define I2C_BAUDRATE 100000
#define DEVICE_STATE_AD 0x0000
#define EEPROM_SAVED_DATA 0xABCD

#define PILL_TRIGGER 40
#define STEPS_LIMIT 10000
#define DISPENSE_INTERVAL 5000

#define GP2 2
#define GP3 3
#define GP6 6
#define GP13 13
#define GP27 27
#define GP28 28

/*PIEZO-globals*/
#define TIME_FOR_DROP 200

/*LoRa-globals*/
#define UART_ID uart1
#define UART_TX 4
#define UART_RX 5
#define BAUD_RATE 9600
#define BUFFER_SIZE 100
#define TIMEOUT 500000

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
uint32_t last_dispense_time=0;
bool led_state=false;

/*PIEZO*/
volatile bool pill_detected = false;

/*LoRa-variables*/
char response[BUFFER_SIZE];

typedef enum {
    WAIT_TO_CALIB,
    CALIB,
    BACK_CALIB,
    WAIT_TO_DISPENCE,
    DISPENCE,
    ERROR,
    PILLS_ENDED
} State;

typedef enum {
    PILL_DROP,
    NO_DROP,
    DISPENCE_STOPPED
} DispenceResult;

typedef enum {
    LOAD_OK,
    LOAD_EMPTY,
    LOAD_FAILED
} LoadResult;

typedef struct {
    State current_state;
    int current_step;
    bool is_calibrated;
    int dispensed_count;
    int pills_remaining;
    bool motor_was_moving;
    int slots;
    DispenceResult last_status_of_dispence;
    int full_spin;
    int middle_of_gate;
    int opening_width;
    int dispense_stop;
    int motor_step;
} Data;

Data device_data;

void motor_move(int steps, int direction);
bool calibration(void);
bool back_calibration(void);
DispenceResult dispence(void);
void set_step(int step_value);
bool eeprom_write(uint16_t addr, const uint8_t *data, int length);
bool eeprom_read(uint16_t addr, uint8_t *data, int length);
bool save_state(void);
LoadResult read_state(void);
bool clear_eeprom(void);
void recalibrate(void);
static void move_to_slot(void);
void set_all_to_start(void);
/*PIEZO*/
bool wait_for_pill_drop(uint32_t timeout_ms);
void piezo_callback(uint gpio, uint32_t events);
/*LoRa-functions*/
bool send_command(char *command);
bool try_to_connect_LoRa(void);

int main() {
    stdio_init_all();

    sleep_ms(10000);

    printf("PROGRAM STARTED\n");
    printf("USB connected!\n\n");

    gpio_init(LED_D1);
    gpio_set_dir(LED_D1, GPIO_OUT);

    gpio_init(SW0);
    gpio_set_dir(SW0, GPIO_IN);
    gpio_pull_up(SW0);
    bool last_button_state = true;

    gpio_init(ROT_SW);
    gpio_set_dir(ROT_SW, GPIO_IN);
    gpio_pull_up(ROT_SW);

    adc_init();
    adc_gpio_init(GP27);
    adc_select_input(1);

    i2c_init(I2C_PORT, I2C_BAUDRATE );

    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);

    /* CLEAR DATA FROM EEPROM
clear_eeprom();

    */
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    for (int i = 0; i < 4; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
    }

    gpio_init(GP28);
    gpio_set_dir(GP28, GPIO_IN);
    gpio_pull_up(GP28);

    LoadResult load_result=read_state();
    /*checking whether any data was saved.
     *restoring in case it was saved.*/
    if (load_result==LOAD_FAILED) {
        printf("Failed to read data.\n\n");
        device_data.current_state = ERROR;
    }
    else if (load_result==LOAD_EMPTY) {
        printf("No saved data was found.\n\n");
    }
    else {

        printf("Saved data was found.\n\n");
    }

    /*check whether power was lost during motor movement*/
    if (load_result==LOAD_OK&&device_data.motor_was_moving&&device_data.current_state==CALIB) {
        printf("ERROR: The motor was stopped during calibration.\n\n");
    }
    else if (load_result==LOAD_OK&&device_data.current_state==WAIT_TO_DISPENCE)
    {
        printf("ERROR: The motor was stopped during waiting for dispensing. You don't need to recalibrate the device. \n");
        printf("Please insert pills into slots and press SW_9. \n\n");
    }
    else if (load_result==LOAD_OK&&device_data.current_state==DISPENCE) {
        printf("ERROR: The motor was stopped during dispensing. The device will return position after last calibration.\n\n");
        device_data.current_state=BACK_CALIB;
        device_data.motor_was_moving=false;
        save_state();
    }
    else if (load_result==LOAD_OK&&device_data.current_state==BACK_CALIB)
    {
        printf("ERROR: The motor was stopped during back calibration. The back calibration will continue.\n\n");
    }

    DispenceResult result_of_dispence;

    if (load_result==LOAD_EMPTY) {printf("Device can be calibrated. Press ROT_SW.\n\n");}

    while (true) {

        if (device_data.current_state==WAIT_TO_CALIB) {
            if (time_us_32() - last_time >= 500000) {
                last_time = time_us_32();
                led_state = !led_state;
                gpio_put(LED_D1, led_state);
            }
        }
        switch (device_data.current_state) {
            case WAIT_TO_CALIB:

                if (gpio_get(ROT_SW) == 0) {
                    gpio_put(LED_D1,false);
                    device_data.current_state = CALIB;
                    save_state();
                }
                break;

            case CALIB:

                device_data.motor_was_moving=true;
                save_state();

                if (calibration()) {

                    printf("Calibration successed.\n\n");

                    gpio_put(LED_D1,true);

                    device_data.motor_was_moving=false;
                    device_data.is_calibrated=true;
                    device_data.current_state = WAIT_TO_DISPENCE;
                    save_state();

                    printf("Please insert pills into slots and press SW_9\n\n");
                }
                else {

                    printf("Calibration failed.\n");

                    device_data.motor_was_moving=false;
                    device_data.is_calibrated=false;
                    device_data.current_state = ERROR;
                    save_state();
                }
                break;

            case BACK_CALIB:

                device_data.motor_was_moving=true;
                save_state();

                printf("Device returned slots to positions after last calibration. Please insert pills if needed and press SW_9.\n\n");
                if (back_calibration())
                {
                    device_data.motor_was_moving=false;
                    device_data.current_state = WAIT_TO_DISPENCE;
                    save_state();
                }
                else {

                    printf("Back calibration failed.\n");

                    device_data.motor_was_moving=false;
                    device_data.is_calibrated=false;
                    device_data.current_state = ERROR;
                    save_state();
                }
                break;

            case WAIT_TO_DISPENCE:

                gpio_put(LED_D1,true);
                bool button_state = gpio_get(SW0);

                if (last_button_state == true && button_state == false)
                {
                    printf("Dispense started.\n");
                    device_data.current_state = DISPENCE;
                    save_state();
                    sleep_ms(50);
                }
                last_button_state = button_state;
                break;

            case DISPENCE:

                if (device_data.slots>=7) {
                    device_data.current_state = PILLS_ENDED;
                    device_data.motor_was_moving=false;
                    save_state();
                    break;
                }

                result_of_dispence=dispence();
                device_data.last_status_of_dispence=result_of_dispence;

                if (result_of_dispence==PILL_DROP) {
                    device_data.dispensed_count++;
                    device_data.pills_remaining--;
                    save_state();
                }

                if (result_of_dispence==NO_DROP)
                {
                    device_data.pills_remaining--;
                    save_state();

                }

                if (result_of_dispence==DISPENCE_STOPPED) {
                    device_data.current_state=ERROR;
                    device_data.motor_was_moving=false;
                    save_state();
                    break;
                }
                device_data.slots++;
                device_data.motor_was_moving=false;
                if (device_data.slots>=7) {
                    device_data.current_state = PILLS_ENDED;
                    save_state();
                }
                if (device_data.current_state==DISPENCE) {
                    sleep_ms(DISPENSE_INTERVAL);
                }
                break;

            case PILLS_ENDED:
                printf("Dispense finished.\n\n");
                printf("Dropped pills : %d\n", device_data.dispensed_count);
                printf("No dropped pills : %d\n\n", 7 - device_data.dispensed_count);
                device_data.current_state = WAIT_TO_CALIB;
                set_all_to_start();
                save_state();
                printf("Device can be calibrated. Press ROT_SW.\n\n");
                break;


            case ERROR:

                printf("ERROR.\n");
                gpio_put(LED_D1,false);
                while (true) {
                    gpio_put(LED_D1,true);
                    sleep_ms(5000);
                    gpio_put(LED_D1,false);
                    sleep_ms(500);
                }
        }
    }
}

void set_step(int step_value) {
    for (int f = 0; f < 4; f++) {
        gpio_put(pins[f], stepping[step_value][f]);
    }
}

void motor_move(int steps, int direction) {
    for (int i = 0; i < steps; i++) {
        if (device_data.motor_step > 7) {
            device_data.motor_step = 0;
        }
        if (device_data.motor_step < 0) {
            device_data.motor_step = 7;
        }
        if (device_data.current_state==DISPENCE) {
            device_data.dispense_stop++;
        }
        set_step(device_data.motor_step);
        sleep_ms(5);
        if (direction > 0) {
            device_data.motor_step++;
        } else {
            device_data.motor_step--;
        }
    }
}


bool calibration(void) {
    int previous_state = gpio_get(GP28);
    int current_state, is_hole;
    int open_gate = 0, close_gate = 0, middle_of_gate = 0, steps = 0, opening_width = 0;
    int calibration_step = 1;
    bool calibration = true;
    int start_point = 0, finish_point = 0;;

    printf("Calibration (%d/2). GATE FOUND & SPIN FINISH.\n", calibration_step);

    while (calibration) {
        motor_move(1, 1);
        steps++;

        if (calibration_step == 1) {
            current_state = gpio_get(GP28);
            /*This part happens only when sensor notices change from dark to light (Summ. happens only twice per calibration)*/
            if (previous_state == 1 && current_state == 0) {
                /*This part happens only when sensor notices change is found for first time*/
                if (start_point == 0) {
                    start_point = steps;
                    open_gate = steps;
                }
                /*This part happens only when sensor notices change is found for second time.
                 *It's always the end of first calibration step*/
                else {
                    finish_point = steps;
                    device_data.full_spin = finish_point - start_point; /*How much steps in 1 full spin*/

                    if (device_data.full_spin <= 0) {
                        return false;
                    }
                    steps = 0;

                    printf("Calibration (%d/2). COMPLETED.\n", calibration_step);
                    calibration_step = 2;

                    printf("Calibration (%d/2). FOCUS TO GATE.\n", calibration_step);
                }
            }
            /*This part happens only when sensor notices change from light to dark for 1 time*/
            if (previous_state == 0 && current_state == 1 && close_gate == 0) {
                close_gate = steps;
            }

            /*This part happens only when open_gate and close_gate were found,
             *but before middle_gate will be found
             Only 1 time*/
            if (open_gate > 0 && close_gate > 0 && middle_of_gate == 0 && device_data.full_spin != 0) {
                /*This part happens only if calibration started from light*/
                if (close_gate < open_gate) {
                    is_hole = 1;
                    opening_width = (device_data.full_spin - open_gate) + close_gate;
                    if (open_gate + opening_width / 2 > device_data.full_spin) {
                        /*AFTER 0 CENTER IS*/
                        middle_of_gate = (opening_width / 2 + open_gate) - device_data.full_spin;
                    } else {
                        /*BEFORE 0 CENTER IS*/
                        middle_of_gate = opening_width / 2 + open_gate;
                    }
                } else
                /*This part happens only if calibration started from dark*/
                {
                    is_hole = 0;
                    opening_width = close_gate - open_gate;
                    middle_of_gate = open_gate + opening_width / 2;
                }
            }
            previous_state = current_state;
            if (steps >= STEPS_LIMIT) {
                printf("STEPS LIMIT:%d EXCEEDED.\n", steps);
                return false;
            }
        }
        /*It always starts from opening edge*/
        if (calibration_step == 2) {
            /*steps is 0, so motor should be moved to half of gate*/
            device_data.opening_width = opening_width;
            device_data.middle_of_gate = middle_of_gate;

            if (steps == opening_width / 2) {
                printf("CALIBRATION (%d/2). COMPLETED.\n", calibration_step);
                printf("------------------------------------------------------\n");
                printf("|LOGS: ST %d|OG %d|CG %d|MG %d| WD %d| HL %d|\n", device_data.full_spin, open_gate, close_gate, middle_of_gate, opening_width, is_hole);
                printf("------------------------------------------------------\n\n");
                device_data.is_calibrated = true;
                return true;
            }
        }
    }
    return false;
}
static void move_to_slot(void) {
    int target=(device_data.slots*device_data.full_spin)/8;
    motor_move(target,1);
}

bool back_calibration(void)
{
    if (device_data.current_step > 0)
    {
        for (int i = device_data.current_step; i > 0; i--)
        {
            motor_move(1, -1);
            if (i%10==0) {save_state();}
        }
        device_data.current_step = 0;
        device_data.dispensed_count=0;
        device_data.pills_remaining=7;
        device_data.slots=0;
        device_data.dispense_stop=0;
        save_state();
        return true;
    }
    return false;
}

bool restore_position(void) {

    if (device_data.full_spin <= 0||device_data.opening_width <= 0||device_data.middle_of_gate < 0||device_data.middle_of_gate >= device_data.full_spin) {
        printf("Saved calibration data is invalid.\n");
        return false;
    }
    printf("Restore position.\n");

    int previous_state = gpio_get(GP28);
    int current_state;

    int steps=0;
    int opening_edge=-1;

    while (steps < device_data.full_spin) {
        motor_move(1, 1);
        steps++;
        current_state = gpio_get(GP28);

        if (previous_state == 1 && current_state == 0) {
            opening_edge = steps;
            printf("Opening edge found at step %d.\n",opening_edge);
            break;
        }
        previous_state = current_state;
    }
    if (opening_edge ==-1) {
        printf("Opening edge was not found.\n");
        return false;
    }
    int steps_to_middle=device_data.opening_width/2;
    motor_move(steps_to_middle,1);
    printf("Position restored successfully.\n");
    return true;
}


DispenceResult dispence(void) {
    bool pill_drop = false;
    device_data.motor_was_moving=true;
    device_data.dispense_stop=0;
    save_state();

    for (int s = 0; s < device_data.full_spin / 8; s++) {

        motor_move(1, 1);
        device_data.current_step++;
        if (s%10==0) {save_state();}

        if (device_data.current_step >= device_data.full_spin)
        {
            device_data.current_step = 0;
            save_state();
        }

        uint16_t value = adc_read();
        printf("ADC: %u\n", value);
        if (value > PILL_TRIGGER)
        {
            pill_drop = true;
        }
    }

    device_data.motor_was_moving=false;
    save_state();

    if (pill_drop)
    {
        printf("Pill %d/7 was dispensed.\n", 1 + (7 - device_data.pills_remaining));
        return PILL_DROP;
    }

    printf("Pill %d/7 was not dispensed.\n", 1 + (7 - device_data.pills_remaining));
    for (int i = 0; i < 10; i++) {
        led_state = !led_state;
        gpio_put(LED_D1, led_state);
        sleep_ms(300);
    }
    gpio_put(LED_D1, 1);

    return NO_DROP;
}

/*saving current state*/

bool eeprom_write(uint16_t addr, const uint8_t *data, int length) {
    uint8_t state_buf[66];
    state_buf[0]=addr>>8;
    state_buf[1]=addr&0xFF;
    for (int i=0; i<length;i++) {
        state_buf[i+2]=data[i];
    }
    int result=i2c_write_blocking(I2C_PORT, EEPROM_AD, state_buf, length+2, false);
    sleep_ms(10);
    return result==length+2;
}


bool eeprom_read(uint16_t addr, uint8_t *data, int length) {
    uint8_t state_buf[2];
    state_buf[0]=addr>>8;
    state_buf[1]=addr&0xFF;
    int address_result=i2c_write_blocking(I2C_PORT, EEPROM_AD, state_buf, 2, true);
    if (address_result!=2) {
        return false;
    }
    int read_result=i2c_read_blocking(I2C_PORT, EEPROM_AD, data, length, false);
    return read_result==length;
}

/*saving all the data*/
bool save_state(void) {
    uint16_t data_isnt_saved=0;
    uint16_t data_is_saved=EEPROM_SAVED_DATA;
    if (!eeprom_write(DEVICE_STATE_AD, (const uint8_t *)&data_isnt_saved, sizeof(data_isnt_saved))) {
        return false;
    }
    if (!eeprom_write(DEVICE_STATE_AD+sizeof(data_is_saved), (const uint8_t *)&device_data, sizeof(device_data))) {
        return false;
    }
    if (!eeprom_write(DEVICE_STATE_AD, (const uint8_t *)&data_is_saved, sizeof(data_is_saved))) {
        return false;
    }
    return true;
}
/*reading whether any data about states was saved*/

LoadResult read_state(void) {
    uint16_t was_data_saved;
    /*beggining address is provided.
     *eeprom receives a request to read data starting from this address.
     *eeprom sends bytes to PIco. Pico stores these bytes
     *in the was_data_saved variable*/
    if (!eeprom_read(DEVICE_STATE_AD, (uint8_t*)&was_data_saved, sizeof(was_data_saved))) {
        return LOAD_FAILED;
    }
    /*if the received data=0xABCD, means data was previously saved.*/
    if (was_data_saved==EEPROM_SAVED_DATA) {
        /*read the saved devise_data from eeprom.
         *the reading starts the two bytes.
         *pico receives the bytes and restores the device_data.*/
        if (!eeprom_read(DEVICE_STATE_AD+sizeof(was_data_saved),(uint8_t*)&device_data, sizeof(device_data))) {
            return LOAD_FAILED;
        }
        return LOAD_OK;
    }

        /*no saved data was found*/
    device_data.current_state=WAIT_TO_CALIB;
    device_data.current_step = 0;
    device_data.is_calibrated=false;
    device_data.dispensed_count=0;
    device_data.pills_remaining=7;
    device_data.motor_was_moving=false;
    device_data.last_status_of_dispence=DISPENCE_STOPPED;
    device_data.slots=0;
    device_data.full_spin=0;
    device_data.middle_of_gate=0;
    device_data.opening_width=0;
    device_data.dispense_stop=0;
    device_data.motor_step=0;

    return LOAD_EMPTY;
}
void set_all_to_start(void)
{
    device_data.current_state=WAIT_TO_CALIB;
    device_data.current_step = 0;
    device_data.is_calibrated=false;
    device_data.dispensed_count=0;
    device_data.pills_remaining=7;
    device_data.motor_was_moving=false;
    device_data.last_status_of_dispence=DISPENCE_STOPPED;
    device_data.slots=0;
    device_data.full_spin=0;
    device_data.middle_of_gate=0;
    device_data.opening_width=0;
    device_data.dispense_stop=0;
    device_data.motor_step=0;
}
bool wait_for_pill_drop(uint32_t timeout_ms) {
    pill_detected = false;

    absolute_time_t start = get_absolute_time();

    while (absolute_time_diff_us(start, get_absolute_time())
           < timeout_ms * 1000) {

        if (pill_detected) {
            return true;
        }

        sleep_ms(1);
           }

    return false;
}

void piezo_callback(uint gpio, uint32_t events) {
    if (gpio == GP27 && (events & GPIO_IRQ_EDGE_FALL)) {
        pill_detected = true;
    }
}

bool clear_eeprom(void) {
    uint16_t empty = 0;
    return eeprom_write(DEVICE_STATE_AD, (const uint8_t *)&empty, sizeof(empty));
}

void recalibrate(void) {
    printf("Recalibrating...\n");

    device_data.motor_was_moving=true;
    device_data.is_calibrated=false;
    device_data.current_state=CALIB;
    save_state();

    bool result;

    if (device_data.full_spin>0&&device_data.opening_width>0) {
        result=restore_position();
    }
    else {
        result=calibration();
    }
    if (result) {
        printf("Recalibrated successfully.\n");

        device_data.motor_was_moving=false;
        device_data.is_calibrated=true;
        device_data.current_state=WAIT_TO_DISPENCE;

        save_state();
    }
    else {
        printf("Recalibrated failure.\n");

        device_data.motor_was_moving=false;
        device_data.is_calibrated=false;
        device_data.current_state=ERROR;
        save_state();
    }
}

bool try_to_connect_LoRa(void)
{
    for (int i = 0; i < 5; i++)
    {
        printf("CHECKING CONNECTION. Attempt:%d\n", i + 1);

        if (send_command("AT") && strstr(response, "+AT: OK") != NULL)
        {
            return true;
        }
    }
    return false;
}


/*bool send_command(char *command)
{
    memset(response, 0, BUFFER_SIZE);

    uart_puts(UART_ID, command);
    uart_puts(UART_ID, "\r\n");

    return uart_read_string(response);
}*/

// BUSADC.c -- see BUSADC.h
#include "BUSADC.h"

#include <stdint.h>
#include "hardware/adc.h"

uint16_t read_rail_raw(int rail) {
    // select pin to read from
    adc_select_input(rail-40);

    // read rail. 12 actual bits of percision
    // 9.0 ENOB in general reality. this board? idk
    uint16_t val = adc_read();

    return val;
}

float read_rail_voltage(int rail) {
    // get raw
    float raw = read_rail_raw(rail);
    // Conversion:
    // raw 12bit / 1 = 0-1 range
    // reading / 3 by resister div -> 0-1 range * 3
    // ref voltage = 3.3, result 0-3.3 range -> 0-3 range * 3.3
    float voltage = raw * 9.9 / 4096;

    return voltage;
}

bool rail_usb_is_connected() {
    float val = read_rail_voltage(SYS_RAIL);
    return val > 4.2;
}

void rail_adc_init() {
    // init hardware block
    adc_init();

    // init specific pins
    adc_gpio_init(BAT_RAIL);
    adc_gpio_init(SYS_RAIL);

    // done ig
}
// BUSADC.h -- see rail_voltages_checker.py
// does this really need a seperate driver file for reading two adc busses?
// no. could it be combined with the ina? yes

#pragma once

#include <stdint.h>

#define BAT_RAIL 45 // battery voltage
#define SYS_RAIL 46 // system voltage immediately before buck-boost

uint16_t read_rail_raw(int rail); // raw reads only one 3rd the true voltage

float read_rail_voltage(int rail);

void rail_adc_init();
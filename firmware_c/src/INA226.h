// INA226.h -- C port of micropython_easychecks/ina_check.py's INA226 class
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Call once at startup, before any other ina226_* function.
void ina226_init(void);

// Starting simple with just returning the values, no i2c failure safeties
float ina226_bus_voltage(void);
float ina226_shunt_voltage(void);

// Writes the configuration register (averaging, conversion times, mode).
// Power-on default 0x4127: 1 sample, 1.1 ms bus + 1.1 ms shunt, continuous.
// INA226_CFG_AVG64: 64 samples of 588 us bus + 588 us shunt, continuous --
// each reading is the mean over the last ~75 ms (smooths out 30 Hz frames).
#define INA226_CFG_DEFAULT 0x4127u
#define INA226_CFG_AVG64   0x46DFu
bool ina226_set_config(uint16_t cfg);

// System power in mW (40 mOhm shunt).
float ina226_power_mw(void);

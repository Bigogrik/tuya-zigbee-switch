#ifndef _HAL_BL0942_H_
#define _HAL_BL0942_H_

#include "hal/gpio.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t voltage_dv;    // Voltage in 0.1 V (e.g., 2305 = 230.5 V)
    uint16_t current_ma;    // Current in 1 mA (e.g., 1250 = 1.250 A)
    int16_t  power_w;       // Active power in 1 W
    uint32_t energy_wh;     // Accumulated energy in 1 Wh
    bool     valid;
} bl0942_data_t;

void hal_bl0942_init(hal_gpio_pin_t rx_pin);
bool hal_bl0942_read(bl0942_data_t *out);

#endif // _HAL_BL0942_H_

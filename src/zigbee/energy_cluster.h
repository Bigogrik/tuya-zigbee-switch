#ifndef _ENERGY_CLUSTER_H_
#define _ENERGY_CLUSTER_H_

#include "hal/gpio.h"
#include "hal/tasks.h"
#include "hal/zigbee.h"

typedef struct {
    uint16_t             rms_voltage;    // 0x0505 (in 0.1 V)
    uint16_t             rms_current;    // 0x0508 (in 1 mA)
    int16_t              active_power;   // 0x050B (in 1 W)
    uint8_t              energy_wh_48[6];// 0x0000 Metering CurrentSummationDelivered (48-bit, 1 Wh)
    uint8_t              endpoint;
    hal_task_t           refresh_task;
    hal_zigbee_attribute elec_attrs[7];
    hal_zigbee_attribute meter_attrs[5];
} zigbee_energy_cluster;

void energy_cluster_init(zigbee_energy_cluster *cluster, hal_gpio_pin_t rx_pin);
void energy_cluster_add_to_endpoint(zigbee_energy_cluster *cluster,
                                    hal_zigbee_endpoint *endpoint);
void energy_cluster_update(zigbee_energy_cluster *cluster);

#endif // _ENERGY_CLUSTER_H_

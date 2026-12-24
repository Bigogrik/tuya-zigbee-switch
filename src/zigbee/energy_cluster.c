#include "energy_cluster.h"
#include "cluster_common.h"
#include "consts.h"
#include "hal/bl0942.h"
#include <string.h>

#define ZCL_CLUSTER_METERING               0x0702
#define ZCL_CLUSTER_ELECTRICAL_MEASUREMENT 0x0B04

#define ENERGY_REFRESH_INTERVAL_MS         5000

static const uint16_t energy_cluster_revision = 0x0001;
static const uint16_t ac_v_multiplier         = 1;
static const uint16_t ac_v_divisor            = 10;
static const uint16_t ac_i_multiplier         = 1;
static const uint16_t ac_i_divisor            = 1000;
static const uint32_t meter_multiplier        = 1;
static const uint32_t meter_divisor           = 1000;
static const uint8_t  meter_unit_kwh          = 0x00; // kWh
static const uint8_t  meter_formatting        = 0x2B; // 3 digits after decimal

void energy_cluster_init(zigbee_energy_cluster *cluster, hal_gpio_pin_t rx_pin) {
    memset(cluster, 0, sizeof(*cluster));
    hal_bl0942_init(rx_pin);
}

void energy_cluster_add_to_endpoint(zigbee_energy_cluster *cluster,
                                    hal_zigbee_endpoint *endpoint) {
    cluster->endpoint = endpoint->endpoint;

    // Electrical Measurement (0x0B04)
    SETUP_ATTR_FOR_TABLE(cluster->elec_attrs, 0, 0x0505, ZCL_DATA_TYPE_UINT16,
                         ATTR_READONLY, cluster->rms_voltage);
    SETUP_ATTR_FOR_TABLE(cluster->elec_attrs, 1, 0x0508, ZCL_DATA_TYPE_UINT16,
                         ATTR_READONLY, cluster->rms_current);
    SETUP_ATTR_FOR_TABLE(cluster->elec_attrs, 2, 0x050B, ZCL_DATA_TYPE_INT16,
                         ATTR_READONLY, cluster->active_power);
    SETUP_ATTR_FOR_TABLE(cluster->elec_attrs, 3, 0x0600, ZCL_DATA_TYPE_UINT16,
                         ATTR_READONLY, ac_v_multiplier);
    SETUP_ATTR_FOR_TABLE(cluster->elec_attrs, 4, 0x0601, ZCL_DATA_TYPE_UINT16,
                         ATTR_READONLY, ac_v_divisor);
    SETUP_ATTR_FOR_TABLE(cluster->elec_attrs, 5, 0x0602, ZCL_DATA_TYPE_UINT16,
                         ATTR_READONLY, ac_i_multiplier);
    SETUP_ATTR_FOR_TABLE(cluster->elec_attrs, 6, 0x0603, ZCL_DATA_TYPE_UINT16,
                         ATTR_READONLY, ac_i_divisor);

    endpoint->clusters[endpoint->cluster_count].cluster_id      = ZCL_CLUSTER_ELECTRICAL_MEASUREMENT;
    endpoint->clusters[endpoint->cluster_count].attribute_count = 7;
    endpoint->clusters[endpoint->cluster_count].attributes      = cluster->elec_attrs;
    endpoint->clusters[endpoint->cluster_count].is_server       = 1;
    endpoint->clusters[endpoint->cluster_count].cmd_callback    = NULL;
    endpoint->cluster_count++;

    // Simple Metering (0x0702)
    SETUP_ATTR_FOR_TABLE(cluster->meter_attrs, 0, 0x0000, ZCL_DATA_TYPE_UINT48,
                         ATTR_READONLY, cluster->energy_wh_48);
    SETUP_ATTR_FOR_TABLE(cluster->meter_attrs, 1, 0x0300, ZCL_DATA_TYPE_ENUM8,
                         ATTR_READONLY, meter_unit_kwh);
    SETUP_ATTR_FOR_TABLE(cluster->meter_attrs, 2, 0x0301, ZCL_DATA_TYPE_UINT24,
                         ATTR_READONLY, meter_multiplier);
    SETUP_ATTR_FOR_TABLE(cluster->meter_attrs, 3, 0x0302, ZCL_DATA_TYPE_UINT24,
                         ATTR_READONLY, meter_divisor);
    SETUP_ATTR_FOR_TABLE(cluster->meter_attrs, 4, 0x0303, ZCL_DATA_TYPE_BITMAP8,
                         ATTR_READONLY, meter_formatting);

    endpoint->clusters[endpoint->cluster_count].cluster_id      = ZCL_CLUSTER_METERING;
    endpoint->clusters[endpoint->cluster_count].attribute_count = 5;
    endpoint->clusters[endpoint->cluster_count].attributes      = cluster->meter_attrs;
    endpoint->clusters[endpoint->cluster_count].is_server       = 1;
    endpoint->clusters[endpoint->cluster_count].cmd_callback    = NULL;
    endpoint->cluster_count++;

    cluster->refresh_task.handler = (task_handler_t)energy_cluster_update;
    cluster->refresh_task.arg     = cluster;
    hal_tasks_init(&cluster->refresh_task);
    hal_tasks_schedule(&cluster->refresh_task, 2000);
}

void energy_cluster_update(zigbee_energy_cluster *cluster) {
    bl0942_data_t data;
    if (hal_bl0942_read(&data)) {
        cluster->rms_voltage  = data.voltage_dv;
        cluster->rms_current  = data.current_ma;
        cluster->active_power = data.power_w;
        memcpy(cluster->energy_wh_48, &data.energy_wh, 4);
        cluster->energy_wh_48[4] = 0;
        cluster->energy_wh_48[5] = 0;

        hal_zigbee_notify_attribute_changed(cluster->endpoint, ZCL_CLUSTER_ELECTRICAL_MEASUREMENT, 0x0505);
        hal_zigbee_notify_attribute_changed(cluster->endpoint, ZCL_CLUSTER_ELECTRICAL_MEASUREMENT, 0x0508);
        hal_zigbee_notify_attribute_changed(cluster->endpoint, ZCL_CLUSTER_ELECTRICAL_MEASUREMENT, 0x050B);
        hal_zigbee_notify_attribute_changed(cluster->endpoint, ZCL_CLUSTER_METERING, 0x0000);
    }
    hal_tasks_schedule(&cluster->refresh_task, ENERGY_REFRESH_INTERVAL_MS);
}

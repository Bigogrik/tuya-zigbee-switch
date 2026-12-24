#include "app_cfg.h"
#include "zcl_include.h"
#include "hal/zigbee.h"
#include "tl_common.h"
#include <stddef.h>

#define MAX_ENDPOINTS   8
#define MAX_CLUSTERS    32
#define MAX_ATTRS       64

typedef status_t (*cluster_register_fn_t)(u8 endpoint, u16 manuCode, u8 arrtNum, const zclAttrInfo_t *pAttrTbl, cluster_forAppCb_t cb);

static af_simple_descriptor_t endpoints_desc[MAX_ENDPOINTS];
static uint8_t                endpoints_count = 0;

static u16 in_clusters_pool[MAX_CLUSTERS];
static u16 out_clusters_pool[MAX_CLUSTERS];
static u16 in_clusters_used  = 0;
static u16 out_clusters_used = 0;

static zclAttrInfo_t attrs_pool[MAX_ATTRS];
static u16           attrs_used = 0;

static hal_zigbee_cluster *active_clusters[MAX_CLUSTERS];
static u16                 active_clusters_count = 0;

static status_t zcl_cluster_callback(zclIncomingAddrInfo_t *pAddrInfo, u8 cmdId, void *cmdPayload) {
    for (u16 i = 0; i < active_clusters_count; i++) {
        if (active_clusters[i]->cluster_id == pAddrInfo->clusterId &&
            active_clusters[i]->cmd_callback != NULL) {
            hal_zigbee_cmd_result_t res = active_clusters[i]->cmd_callback(
                pAddrInfo->dstEp, cmdId, cmdPayload);
            return (res == HAL_ZIGBEE_CMD_PROCESSED) ? ZCL_STA_SUCCESS : ZCL_STA_UNSUP_CLUSTER_COMMAND;
        }
    }
    return ZCL_STA_UNSUP_CLUSTER_COMMAND;
}

static cluster_register_fn_t get_register_func_by_cluster_id(u16 cluster_id) {
    switch (cluster_id) {
    case ZCL_CLUSTER_GEN_BASIC:
        return zcl_basic_register;
    case ZCL_CLUSTER_GEN_IDENTIFY:
        return zcl_identify_register;
    case ZCL_CLUSTER_GEN_GROUPS:
        return zcl_group_register;
    case ZCL_CLUSTER_GEN_SCENES:
        return zcl_scene_register;
    case ZCL_CLUSTER_GEN_ON_OFF:
        return zcl_onOff_register;
    case ZCL_CLUSTER_GEN_LEVEL_CONTROL:
        return zcl_level_register;
    case ZCL_CLUSTER_GEN_POWER_CFG:
        return zcl_powerCfg_register;
    case ZCL_CLUSTER_GEN_ON_OFF_SWITCH_CONFIG:
        return zcl_onOffSwitchCfg_register;
    case ZCL_CLUSTER_CLOSURES_WINDOW_COVERING:
        return zcl_windowCovering_register;
    case 0x0B04:
        return zcl_electricalMeasurement_register;
    case 0x0702:
        return zcl_metering_register;
    default:
        return NULL;
    }
}

void hal_zigbee_init(hal_zigbee_endpoint *endpoints, uint8_t endpoints_cnt) {
    endpoints_count       = endpoints_cnt;
    in_clusters_used      = 0;
    out_clusters_used     = 0;
    attrs_used            = 0;
    active_clusters_count = 0;

    for (uint8_t i = 0; i < endpoints_cnt; i++) {
        hal_zigbee_endpoint    *ep   = &endpoints[i];
        af_simple_descriptor_t *desc = &endpoints_desc[i];

        desc->endpoint              = ep->endpoint;
        desc->app_profile_id        = ep->profile_id;
        desc->app_dev_id            = ep->device_id;
        desc->app_dev_ver           = ep->device_version;
        desc->app_in_cluster_count  = 0;
        desc->app_out_cluster_count = 0;
        desc->app_in_cluster_lst    = &in_clusters_pool[in_clusters_used];
        desc->app_out_cluster_lst   = &out_clusters_pool[out_clusters_used];

        for (uint8_t c = 0; c < ep->cluster_count; c++) {
            hal_zigbee_cluster *cl = &ep->clusters[c];
            if (cl->is_server) {
                in_clusters_pool[in_clusters_used++] = cl->cluster_id;
                desc->app_in_cluster_count++;
            } else {
                out_clusters_pool[out_clusters_used++] = cl->cluster_id;
                desc->app_out_cluster_count++;
            }
        }

        af_endpointRegister(ep->endpoint, desc, zcl_rx_handler, NULL);
    }

    zcl_init(zcl_rx_handler);

    for (uint8_t i = 0; i < endpoints_cnt; i++) {
        hal_zigbee_endpoint *ep = &endpoints[i];
        for (uint8_t c = 0; c < ep->cluster_count; c++) {
            hal_zigbee_cluster    *cl  = &ep->clusters[c];
            cluster_register_fn_t  reg = get_register_func_by_cluster_id(cl->cluster_id);
            if (reg == NULL) {
                continue;
            }

            zclAttrInfo_t *ep_attrs = &attrs_pool[attrs_used];
            for (uint8_t a = 0; a < cl->attribute_count; a++) {
                ep_attrs[a].id     = cl->attributes[a].attribute_id;
                ep_attrs[a].type   = cl->attributes[a].data_type_id;
                ep_attrs[a].access = cl->attributes[a].access;
                ep_attrs[a].data   = cl->attributes[a].value;
            }
            attrs_used += cl->attribute_count;

            if (cl->cmd_callback != NULL) {
                active_clusters[active_clusters_count++] = cl;
            }

            reg(ep->endpoint, MANUFACTURER_CODE_NONE, cl->attribute_count, ep_attrs, zcl_cluster_callback);
        }
    }
}

void hal_zigbee_notify_attribute_changed(uint8_t endpoint, uint16_t cluster_id, uint16_t attribute_id) {
    zcl_reportingTab_t *pEntry = zcl_reportingEntryGet(endpoint, cluster_id, attribute_id);
    if (pEntry) {
        zcl_report(endpoint, cluster_id, attribute_id);
    }
}

hal_zigbee_status_t hal_zigbee_send_cmd_to_bindings(const hal_zigbee_cmd *cmd) {
    epInfo_t dstEpInfo;
    TL_SETSTRUCTCONTENT(dstEpInfo, 0);
    dstEpInfo.dstAddrMode = APS_DSTADDR_EP_NOTPRESETNT;
    dstEpInfo.profileId   = HA_PROFILE_ID;

    u8 seqNum = ZCL_SEQ_NUM;
    zcl_sendCmd(cmd->endpoint, &dstEpInfo, cmd->cluster_id, cmd->command_id,
                TRUE, cmd->direction, cmd->disable_default_rsp,
                cmd->manufacturer_code, seqNum, cmd->payload_len, cmd->payload);
    return HAL_ZIGBEE_OK;
}

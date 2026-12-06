/*
 * Logic dung chung cho End Device N1, N2, N4: gia nhap mang Zigbee, doc cam bien, dong goi wsn_pkt_t,
 * canh bao nguong co hysteresis, gui custom cluster toi dich (N3 hoac GW).
 * Moi project node chi truyen cau hinh (node_id, dich, nguong, ham doc cam bien).
 */
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_zigbee_core.h"
#include "wsn_protocol.h"
#include "wsn_end_device.h"

#ifndef WSN_FLAG_ALARM
#define WSN_FLAG_ALARM          (1 << 2)
#endif
#ifndef WSN_SENSOR_ERR_SHIFT
#define WSN_SENSOR_ERR_SHIFT    3
#endif

static const char *TAG = "WSN_ED";
static wsn_end_device_cfg_t g_cfg;
static volatile bool is_joined = false;
static uint16_t packet_seq = 0;

static bool network_is_valid(void)
{
    uint16_t sa = esp_zb_get_short_address();
    uint16_t pan = esp_zb_get_pan_id();
    return (sa != 0xFFFF && sa != 0xFFFE && sa != WSN_COORDINATOR_SHORT_ADDR && pan != 0xFFFF);
}

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_ERROR_CHECK(esp_zb_bdb_start_top_level_commissioning(mode_mask));
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Khoi tao Zigbee End Device stack thanh cong");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            if (esp_zb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Thiet bi moi, tim mang tren kenh %d...", WSN_ZIGBEE_CHANNEL);
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else if (network_is_valid()) {
                is_joined = true;
                ESP_LOGI(TAG, "Khoi dong lai, da co mang. PAN ID: 0x%04hx, Short Addr: 0x%04hx",
                         esp_zb_get_pan_id(), esp_zb_get_short_address());
            } else {
                is_joined = false;
                ESP_LOGE(TAG, "Du lieu mang luu khong hop le: xoa va quet lai");
                esp_zb_factory_reset();
            }
        } else {
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        }
        break;

    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            is_joined = true;
            ESP_LOGI(TAG, "N%u da gia nhap mang. PAN ID: 0x%04hx, Short Addr: 0x%04hx",
                     g_cfg.node_id, esp_zb_get_pan_id(), esp_zb_get_short_address());
        } else {
            is_joined = false;
            ESP_LOGW(TAG, "Chua thay mang, quet lai sau 2 s...");
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_STEERING, 2000);
        }
        break;

    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        is_joined = false;
        ESP_LOGW(TAG, "Roi mang, quet lai...");
        esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                               ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        break;

    default:
        break;
    }
}

static uint8_t send_pkt(const wsn_pkt_t *pkt)
{
    esp_zb_zcl_custom_cluster_cmd_req_t req = {
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = g_cfg.dest_short_addr,
            .dst_endpoint = WSN_ENDPOINT_ID,
            .src_endpoint = WSN_ENDPOINT_ID,
        },
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .cluster_id = WSN_CUSTOM_CLUSTER_ID,
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .custom_cmd_id = 0x00,
        .data = {
            .type = ESP_ZB_ZCL_ATTR_TYPE_SET,
            .size = sizeof(wsn_pkt_t),
            .value = (void *)pkt,
        },
    };
    esp_zb_lock_acquire(portMAX_DELAY);
    uint8_t tsn = esp_zb_zcl_custom_cluster_cmd_req(&req);
    esp_zb_lock_release();
    return tsn;
}

static void send_task(void *pv)
{
    bool alarm_active = false;
    vTaskDelay(pdMS_TO_TICKS(6000));        // cho cam bien on dinh va stack vao mang

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(g_cfg.period_s * 1000));
        if (!is_joined) {
            continue;
        }

        esp_zb_lock_acquire(portMAX_DELAY);
        bool net_ok = network_is_valid();
        uint16_t my_short = esp_zb_get_short_address();
        esp_zb_lock_release();
        if (!net_ok) {
            ESP_LOGW(TAG, "Short addr 0x%04hx khong hop le, bo qua chu ky nay", my_short);
            continue;
        }

        float temp_c = 0.0f;
        uint8_t err = 0;
        int rc = g_cfg.read(&temp_c, &err);

        wsn_pkt_t pkt;
        pkt.node_id = g_cfg.node_id;
        pkt.seq = packet_seq++;
        pkt.ts = (uint32_t)(esp_timer_get_time() / 1000ULL);
        pkt.vbat_mv = g_cfg.vbat_mv;

        if (rc != 0) {
            pkt.temp_c_x100 = 0;            // GW khong duoc coi 0 la nhiet do that khi co SENSOR_ERR
            pkt.flags = WSN_FLAG_SENSOR_ERR | ((uint8_t)(err & 0x07) << WSN_SENSOR_ERR_SHIFT);
            if (alarm_active) {
                pkt.flags |= WSN_FLAG_ALARM;
            }
        } else {
            pkt.temp_c_x100 = (int16_t)(temp_c * 100.0f);
            pkt.flags = 0x00;
            if (!alarm_active) {
                if (temp_c < g_cfg.temp_low_c || temp_c > g_cfg.temp_high_c) {
                    alarm_active = true;
                }
            } else if (temp_c >= g_cfg.temp_low_c + g_cfg.hyst_c &&
                       temp_c <= g_cfg.temp_high_c - g_cfg.hyst_c) {
                alarm_active = false;
            }
            if (alarm_active) {
                pkt.flags |= WSN_FLAG_ALARM;
            }
        }

        uint8_t tsn = send_pkt(&pkt);
        ESP_LOGI(TAG, "SEND N%u -> 0x%04hx | seq=%u, tsn=%u, short=0x%04hx, temp=%.1f C, flags=0x%02X, sensor_rc=%d",
                 pkt.node_id, g_cfg.dest_short_addr, pkt.seq, tsn, my_short, temp_c, pkt.flags, rc);
    }
}

static void esp_zb_task(void *pv)
{
    esp_zb_cfg_t zb_nwk_cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,
        .install_code_policy = false,
        .nwk_cfg.zed_cfg = {
            .ed_timeout = ESP_ZB_ED_AGING_TIMEOUT_64MIN,
            .keep_alive = 3000,
        },
    };
    esp_zb_init(&zb_nwk_cfg);

    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();
    esp_zb_attribute_list_t *basic_cluster = esp_zb_basic_cluster_create(NULL);
    esp_zb_cluster_list_add_basic_cluster(cluster_list, basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_attribute_list_t *custom_cluster = esp_zb_zcl_attr_list_create(WSN_CUSTOM_CLUSTER_ID);
    esp_zb_cluster_list_add_custom_cluster(cluster_list, custom_cluster, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);

    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint = WSN_ENDPOINT_ID,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_TEMPERATURE_SENSOR_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(ep_list, cluster_list, ep_cfg);
    esp_zb_device_register(ep_list);
    esp_zb_set_primary_network_channel_set(1 << WSN_ZIGBEE_CHANNEL);

    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

esp_err_t wsn_end_device_start(const wsn_end_device_cfg_t *cfg)
{
    if (cfg == NULL || cfg->read == NULL || cfg->period_s == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (cfg->dest_short_addr == 0xFFFF || cfg->dest_short_addr == 0xFFFE) {
        ESP_LOGE(TAG, "Chua dien dia chi short cua dich (0x%04hx): xem log N3 va sua main.c", cfg->dest_short_addr);
        return ESP_ERR_INVALID_ARG;
    }
    g_cfg = *cfg;

    esp_zb_platform_config_t config = {
        .radio_config = { .radio_mode = ZB_RADIO_MODE_NATIVE },
        .host_config = { .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE },
    };
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
    xTaskCreate(send_task, "WSN_send", 4096, NULL, 4, NULL);
    return ESP_OK;
}
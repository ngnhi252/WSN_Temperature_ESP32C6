#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_zigbee_core.h"
#include "wsn_protocol.h"

static const char *TAG = "GW_COORD";

// Bo nho dem luu SEQ gan nhat cua 4 nut (N1..N4) de loc trung lap
static int32_t last_seq[5] = {-1, -1, -1, -1, -1};

// Hien tai dang test N1 va N3; them N2/N4 vao danh sach khi cac node do san sang.
#define NODE_OFFLINE_TIMEOUT_MS  15000
#define NODE_STARTUP_GRACE_MS    60000
#define NODE_MONITOR_PERIOD_MS   1000

static const uint8_t expected_node_ids[] = {
    NODE_ID_N1_COLD_STORAGE,
    NODE_ID_N3_RELAY_LAB,
};

typedef enum {
    NODE_STATE_UNKNOWN = 0,
    NODE_STATE_ONLINE,
    NODE_STATE_OFFLINE,
} node_state_t;

static node_state_t node_states[5];
static TickType_t node_last_seen_ticks[5];
static TickType_t gateway_start_ticks;
static portMUX_TYPE node_state_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t output_mutex;

static void emit_node_status(uint8_t node_id, node_state_t state,
                             const char *reason, uint32_t age_ms)
{
    const char *status = (state == NODE_STATE_ONLINE) ? "online" : "offline";

    if (state == NODE_STATE_ONLINE) {
        ESP_LOGI(TAG, "NODE_ONLINE | N%u | da nhan lai packet", node_id);
    } else if (strcmp(reason, "startup_no_data") == 0) {
        ESP_LOGE(TAG, "NODE_OFFLINE | N%u | chua nhan telemetry sau %u giay khoi dong Gateway",
                 node_id, NODE_STARTUP_GRACE_MS / 1000);
    } else {
        ESP_LOGE(TAG, "NODE_OFFLINE | N%u | qua han khong nhan telemetry (%lu ms)",
                 node_id, (unsigned long)age_ms);
    }

    if (output_mutex != NULL) {
        xSemaphoreTake(output_mutex, portMAX_DELAY);
    }
    if (strcmp(reason, "startup_no_data") == 0) {
        printf("{\"type\":\"node_status\",\"node_id\":%u,\"status\":\"%s\",\"reason\":\"%s\",\"last_seen_age_ms\":null}\n",
               node_id, status, reason);
    } else {
        printf("{\"type\":\"node_status\",\"node_id\":%u,\"status\":\"%s\",\"reason\":\"%s\",\"last_seen_age_ms\":%lu}\n",
               node_id, status, reason, (unsigned long)age_ms);
    }
    fflush(stdout);
    if (output_mutex != NULL) {
        xSemaphoreGive(output_mutex);
    }
}

static bool node_is_expected(uint8_t node_id)
{
    for (size_t i = 0; i < sizeof(expected_node_ids) / sizeof(expected_node_ids[0]); i++) {
        if (expected_node_ids[i] == node_id) {
            return true;
        }
    }
    return false;
}

static void node_watchdog_task(void *pvParameters)
{
    (void)pvParameters;
    const TickType_t startup_grace = pdMS_TO_TICKS(NODE_STARTUP_GRACE_MS);
    const TickType_t offline_timeout = pdMS_TO_TICKS(NODE_OFFLINE_TIMEOUT_MS);

    while (1) {
        TickType_t now = xTaskGetTickCount();
        for (size_t i = 0; i < sizeof(expected_node_ids) / sizeof(expected_node_ids[0]); i++) {
            uint8_t node_id = expected_node_ids[i];
            node_state_t new_state = NODE_STATE_UNKNOWN;
            uint32_t age_ms = 0;
            const char *reason = NULL;

            portENTER_CRITICAL(&node_state_mux);
            node_state_t current_state = node_states[node_id];
            TickType_t last_seen = node_last_seen_ticks[node_id];
            if (current_state == NODE_STATE_ONLINE && (TickType_t)(now - last_seen) >= offline_timeout) {
                node_states[node_id] = NODE_STATE_OFFLINE;
                new_state = NODE_STATE_OFFLINE;
                age_ms = (uint32_t)pdTICKS_TO_MS((TickType_t)(now - last_seen));
                reason = "data_timeout";
            } else if (current_state == NODE_STATE_UNKNOWN &&
                       (TickType_t)(now - gateway_start_ticks) >= startup_grace) {
                node_states[node_id] = NODE_STATE_OFFLINE;
                new_state = NODE_STATE_OFFLINE;
                reason = "startup_no_data";
            }
            portEXIT_CRITICAL(&node_state_mux);

            if (new_state == NODE_STATE_OFFLINE) {
                emit_node_status(node_id, new_state, reason, age_ms);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(NODE_MONITOR_PERIOD_MS));
    }
}

static const char *sensor_error_name(uint8_t err_code)
{
    switch (err_code) {
    case WSN_SENSOR_ERR_NO_RESPONSE:
        return "NO_RESPONSE";
    case WSN_SENSOR_ERR_BUS_LOW:
        return "BUS_LOW";
    case WSN_SENSOR_ERR_TIMING:
        return "TIMING";
    case WSN_SENSOR_ERR_CHECKSUM:
        return "CHECKSUM";
    default:
        return "UNKNOWN";
    }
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
        ESP_LOGI(TAG, "Khoi tao Zigbee stack thanh cong");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Khoi dong Gateway Coordinator (Kenh %d)...", WSN_ZIGBEE_CHANNEL);
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
        } else {
            ESP_LOGW(TAG, "Khoi dong that bai (%s), thu lai...", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Da tao mang thanh cong! PAN ID: 0x%04hx, Kenh: %d",
                     esp_zb_get_pan_id(), esp_zb_get_current_channel());
            esp_zb_bdb_open_network(180);
        } else {
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_FORMATION, 1000);
        }
        break;
    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        esp_zb_zdo_signal_device_annce_params_t *dev_annce =
            (esp_zb_zdo_signal_device_annce_params_t *)esp_zb_app_signal_get_params(p_sg_p);
        ESP_LOGI(TAG, "Co thiet bi moi gia nhap mang! Short Addr: 0x%04hx", dev_annce->device_short_addr);
        esp_zb_bdb_open_network(180);
        break;
    }
    default:
        break;
    }
}

static esp_err_t zb_custom_cluster_cmd_handler(const esp_zb_zcl_custom_cluster_command_message_t *message)
{
    if (!message || message->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "Bo qua custom-cluster packet: message NULL hoac status khong thanh cong");
        return ESP_FAIL;
    }

    if (message->info.cluster == WSN_CUSTOM_CLUSTER_ID && message->data.size == sizeof(wsn_pkt_t) &&
        message->data.value != NULL) {
        wsn_pkt_t pkt;
        memcpy(&pkt, message->data.value, sizeof(wsn_pkt_t));

        if (pkt.node_id >= 1 && pkt.node_id <= 4) {
            bool is_dup = (last_seq[pkt.node_id] == (int32_t)pkt.seq);
            last_seq[pkt.node_id] = pkt.seq;

            bool became_online = false;
            TickType_t now = xTaskGetTickCount();
            portENTER_CRITICAL(&node_state_mux);
            if (node_is_expected(pkt.node_id)) {
                became_online = (node_states[pkt.node_id] != NODE_STATE_ONLINE);
                node_states[pkt.node_id] = NODE_STATE_ONLINE;
                node_last_seen_ticks[pkt.node_id] = now;
            }
            portEXIT_CRITICAL(&node_state_mux);
            if (became_online) {
                emit_node_status(pkt.node_id, NODE_STATE_ONLINE, "packet_received", 0);
            }

            float temp_c = pkt.temp_c_x100 / 100.0f;
            uint16_t src_addr = message->info.src_address.u.short_addr;
            bool sensor_error = (pkt.flags & WSN_FLAG_SENSOR_ERR) != 0;
            uint8_t sensor_err_code = sensor_error ? WSN_GET_SENSOR_ERR(pkt.flags) : WSN_SENSOR_ERR_NONE;

            if (sensor_error) {
                ESP_LOGE(TAG, "SENSOR_ERROR | N%u khong doc duoc cam bien | code=%u (%s), seq=%u",
                         pkt.node_id, sensor_err_code, sensor_error_name(sensor_err_code), pkt.seq);
            }

            xSemaphoreTake(output_mutex, portMAX_DELAY);
            if (sensor_error) {
                printf("{\"type\":\"telemetry\",\"node_id\":%u,\"seq\":%u,\"ts\":%lu,\"temp\":null,\"sensor_ok\":false,\"sensor_error_code\":%u,\"sensor_error\":\"%s\",\"vbat\":%u,\"flags\":%u,\"src_addr\":\"0x%04X\",\"dup\":%d}\n",
                       pkt.node_id,
                       pkt.seq,
                       (unsigned long)pkt.ts,
                       sensor_err_code,
                       sensor_error_name(sensor_err_code),
                       pkt.vbat_mv,
                       pkt.flags,
                       src_addr,
                       is_dup ? 1 : 0);
            } else {
                printf("{\"type\":\"telemetry\",\"node_id\":%u,\"seq\":%u,\"ts\":%lu,\"temp\":%.2f,\"sensor_ok\":true,\"sensor_error_code\":0,\"sensor_error\":null,\"vbat\":%u,\"flags\":%u,\"src_addr\":\"0x%04X\",\"dup\":%d}\n",
                       pkt.node_id,
                       pkt.seq,
                       (unsigned long)pkt.ts,
                       temp_c,
                       pkt.vbat_mv,
                       pkt.flags,
                       src_addr,
                       is_dup ? 1 : 0);
            }
            fflush(stdout);
            xSemaphoreGive(output_mutex);
        } else {
            ESP_LOGW(TAG, "Bo qua packet co node_id khong hop le: %u", pkt.node_id);
        }
    } else if (message->info.cluster == WSN_CUSTOM_CLUSTER_ID) {
        ESP_LOGW(TAG, "Bo qua packet WSN sai payload (size=%u, can=%u)",
                 (unsigned)message->data.size, (unsigned)sizeof(wsn_pkt_t));
    }
    return ESP_OK;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    if (callback_id == ESP_ZB_CORE_CMD_CUSTOM_CLUSTER_REQ_CB_ID) {
        return zb_custom_cluster_cmd_handler((const esp_zb_zcl_custom_cluster_command_message_t *)message);
    }
    return ESP_OK;
}

static void esp_zb_task(void *pvParameters)
{
    esp_zb_cfg_t zb_nwk_cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_COORDINATOR,
        .install_code_policy = false,
        .nwk_cfg.zczr_cfg = {
            .max_children = 10,
        },
    };
    esp_zb_init(&zb_nwk_cfg);

    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();
    esp_zb_attribute_list_t *basic_cluster = esp_zb_basic_cluster_create(NULL);
    esp_zb_cluster_list_add_basic_cluster(cluster_list, basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    esp_zb_attribute_list_t *custom_cluster = esp_zb_zcl_attr_list_create(WSN_CUSTOM_CLUSTER_ID);
    esp_zb_cluster_list_add_custom_cluster(cluster_list, custom_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint = WSN_ENDPOINT_ID,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_COMBINED_INTERFACE_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(ep_list, cluster_list, ep_cfg);

    esp_zb_device_register(ep_list);
    esp_zb_core_action_handler_register(zb_action_handler);
    esp_zb_set_primary_network_channel_set(1 << WSN_ZIGBEE_CHANNEL);

    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = {
            .radio_mode = ZB_RADIO_MODE_NATIVE,
        },
        .host_config = {
            .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE,
        },
    };
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));

    output_mutex = xSemaphoreCreateMutex();
    if (output_mutex == NULL) {
        ESP_LOGE(TAG, "Khong tao duoc mutex cho output JSON");
        abort();
    }
    gateway_start_ticks = xTaskGetTickCount();
    xTaskCreate(node_watchdog_task, "Node_watchdog", 3072, NULL, 3, NULL);
    xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
}

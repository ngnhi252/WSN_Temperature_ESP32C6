/*
 * N3 - Zigbee Router kiem cam bien (DHT11) + RELAY - Phong thi nghiem chinh
 * Vai tro: Router; do nhiet do cua chinh N3 va gui ve Coordinator (0x0000);
 *          [RELAY] nhan packet wsn_pkt_t tu N1 (ID 1) va N2 (ID 2) (N1/N2 gui unicast toi N3),
 *          loai packet trung theo (node_id, seq), giu nguyen packet roi chuyen tiep len Gateway.
 *
 * Chuc nang: doc DHT11 co chan doan loi (ma loi trong flags bit 3-5), canh bao nguong co hysteresis,
 *            kiem tra mang hop le truoc khi gui, mo lai cua so permit-join de N1, N2 gia nhap qua N3.
 * Chu ky gui chon bang WSN_PERIOD_S (5 s khi do thu, 30 hoac 120 s khi van hanh).
 */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "esp_zigbee_core.h"
#include "wsn_protocol.h"

#ifndef WSN_FLAG_ALARM
#define WSN_FLAG_ALARM          (1 << 2)    // Bit 2: vuot nguong (them vao wsn_protocol.h va bang 3.3)
#endif

#ifndef WSN_SENSOR_ERR_SHIFT
#define WSN_SENSOR_ERR_SHIFT    3            // flags bit 3-5: ma loi cam bien (xem wsn_protocol.h)
#define WSN_SENSOR_ERR_MASK     (0x07 << WSN_SENSOR_ERR_SHIFT)
#endif

static const char *TAG = "NODE_N3_ROUTER";

/* ---------------- Cau hinh ---------------- */
#define DHT_GPIO_PIN            GPIO_NUM_4   // Kiem tra datasheet: GPIO4 la chan strapping tren ESP32-C6; doi chan neu boot loi
#define WSN_PERIOD_S            5            // 5 s khi do thu T2-T5; 30 hoac 120 khi van hanh/do nang luong
#define SEND_INTERVAL_MS        (WSN_PERIOD_S * 1000)
#define DHT_MIN_PERIOD_MS       1100         // DHT11: toi thieu ~1 s giua hai lan doc
#define DHT_MAX_TRIES           3

#define WSN_N3_TEMP_LOW_C       18.0f        // Nguong canh bao N3 (bang 3.7)
#define WSN_N3_TEMP_HIGH_C      30.0f

#define WSN_ALARM_HYST_C        1.0f         // Hysteresis canh bao: DHT11 co phan giai 1 C
#define PERMIT_JOIN_KEEP_OPEN   1            // 1: N3 luon mo lai cua so join; dat 0 sau khi N1, N2 da vao mang
#define PERMIT_JOIN_PERIOD_S    180
#define PERMIT_JOIN_REOPEN_MS   150000

/* [RELAY] Cau hinh relay */
#define RELAY_CHILD_ID_N1       1            // Chi nhan packet co node_id 1 hoac 2 (doi sang macro trong wsn_protocol.h neu co)
#define RELAY_CHILD_ID_N2       2
#define RELAY_QUEUE_LEN         8            // So packet toi da cho chuyen tiep; day thi bo packet moi va ghi log
#define DEDUP_DEPTH             16           // So (seq) nho cho moi node nguon
#define DEDUP_WINDOW_MS         60000        // Chi coi la trung neu cung seq da thay trong 60 s gan day (cho phep node reset seq ve 0)

static volatile bool is_joined = false;
static uint16_t packet_seq = 0;

/* Mang hop le: Router khong the co dia chi 0x0000 (Coordinator) hay 0xFFFF; PAN ID phai hop le.
 * Goi trong ngu canh stack (signal handler) hoac trong esp_zb_lock. */
static bool network_is_valid(void)
{
    uint16_t sa = esp_zb_get_short_address();
    uint16_t pan = esp_zb_get_pan_id();
    return (sa != 0xFFFF && sa != 0xFFFE && sa != WSN_COORDINATOR_SHORT_ADDR && pan != 0xFFFF);
}

/* ---------------- DHT11 ---------------- */
/* Gia tri trung voi ma loi gui trong flags (bit 3-5) va voi wsn_protocol.h */
typedef enum {
    DHT_OK              = 0,
    DHT_ERR_NO_RESPONSE = 1,   // Khong thay DHT keo DATA xuong sau tin hieu start: mat nguon, sai chan, dut day DATA, cam bien hong
    DHT_ERR_BUS_LOW     = 2,   // DATA bi giu muc thap truoc khi bat dau: chap GND, module hong
    DHT_ERR_TIMING      = 3,   // Co phan hoi nhung mat dong bo giua chung: day dai, nhieu, loi thoi gian
    DHT_ERR_CHECKSUM    = 4,   // Du 40 bit nhung sai checksum: nhieu hoac nguon yeu
} dht_status_t;

static bool sensor_detected = false;       // true neu doc duoc it nhat 1 lan gan day
static uint8_t consecutive_fail = 0;
#define SENSOR_LOST_AFTER_FAILS  3

/* Tra ve thoi gian (us) duong day o lai muc 'level'; -1 neu qua timeout_us. */
static int wait_while_level(gpio_num_t pin, int level, int timeout_us)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(pin) == level) {
        if ((esp_timer_get_time() - t0) > timeout_us) {
            return -1;
        }
    }
    return (int)(esp_timer_get_time() - t0);
}

static void dht_gpio_init(gpio_num_t pin)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,   // open-drain: ghi 1 la nha duong day, doc duoc muc thuc
        .pull_up_en = GPIO_PULLUP_ENABLE,    // nen co them dien tro keo len 4,7-10 kOhm ngoai
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(pin, 1);
}

static dht_status_t dht11_read_once(gpio_num_t pin, float *temperature, float *humidity)
{
    uint8_t data[5] = {0};

    /* Kiem tra muc nghi: co keo len thi DATA phai o muc 1 */
    gpio_set_level(pin, 1);
    esp_rom_delay_us(200);
    if (gpio_get_level(pin) == 0) {
        return DHT_ERR_BUS_LOW;
    }

    /* Tin hieu bat dau: keo thap >= 18 ms roi nha */
    gpio_set_level(pin, 0);
    esp_rom_delay_us(20000);
    gpio_set_level(pin, 1);

    /* DHT keo thap khoang 20-40 us sau khi nha, sau do 80 us thap, 80 us cao */
    if (wait_while_level(pin, 1, 100) < 0) return DHT_ERR_NO_RESPONSE;   // khong co phan hoi nao
    if (wait_while_level(pin, 0, 120) < 0) return DHT_ERR_TIMING;
    if (wait_while_level(pin, 1, 120) < 0) return DHT_ERR_TIMING;

    for (int i = 0; i < 40; i++) {
        if (wait_while_level(pin, 0, 100) < 0) return DHT_ERR_TIMING;    // ~50 us thap
        int high_us = wait_while_level(pin, 1, 120);                      // 26-28 us = bit 0, ~70 us = bit 1
        if (high_us < 0) return DHT_ERR_TIMING;
        data[i / 8] <<= 1;
        if (high_us > 48) {
            data[i / 8] |= 1;
        }
    }

    if ((uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4]) {
        return DHT_ERR_CHECKSUM;
    }
    *humidity = data[0] + data[1] * 0.1f;
    *temperature = data[2] + data[3] * 0.1f;   // DHT11: do phan giai 1 C, sai so +-2 C
    return DHT_OK;
}

static dht_status_t dht11_read(gpio_num_t pin, float *temperature, float *humidity)
{
    dht_status_t res = DHT_ERR_NO_RESPONSE;
    for (int k = 0; k < DHT_MAX_TRIES; k++) {
        res = dht11_read_once(pin, temperature, humidity);
        if (res == DHT_OK) {
            return DHT_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(DHT_MIN_PERIOD_MS));
    }
    return res;
}

static void log_sensor_error(dht_status_t st)
{
    switch (st) {
    case DHT_ERR_NO_RESPONSE:
        ESP_LOGE(TAG, "DHT11 KHONG PHAN HOI: kiem tra nguon 3.3V/GND, day DATA dung chan GPIO %d, dut day, hoac cam bien hong", DHT_GPIO_PIN);
        break;
    case DHT_ERR_BUS_LOW:
        ESP_LOGE(TAG, "DATA bi keo xuong 0 truoc khi doc: nghi chap DATA-GND hoac module hong");
        break;
    case DHT_ERR_TIMING:
        ESP_LOGE(TAG, "DHT11 co phan hoi nhung doc loi giua chung: day dai/nhieu hoac loi thoi gian");
        break;
    case DHT_ERR_CHECKSUM:
        ESP_LOGE(TAG, "Sai checksum: nhieu tren DATA hoac nguon yeu");
        break;
    default:
        break;
    }
}

/* Cap nhat trang thai phat hien cam bien va ghi log khi trang thai doi */
static void update_sensor_state(dht_status_t st)
{
    bool was = sensor_detected;
    if (st == DHT_OK) {
        consecutive_fail = 0;
        sensor_detected = true;
    } else if (consecutive_fail < 255) {
        consecutive_fail++;
        if (consecutive_fail >= SENSOR_LOST_AFTER_FAILS) {
            sensor_detected = false;
        }
    }
    if (sensor_detected != was) {
        ESP_LOGW(TAG, "[SENSOR] Trang thai DHT11: %s", sensor_detected ? "DA PHAT HIEN" : "MAT / KHONG PHAT HIEN");
    }
}

/* Thu cam bien luc khoi dong va bao ket qua */
static void sensor_boot_probe(void)
{
    float t, h;
    ESP_LOGI(TAG, "DATA idle level = %d (mong doi 1 khi co keo len)", gpio_get_level(DHT_GPIO_PIN));
    dht_status_t st = dht11_read(DHT_GPIO_PIN, &t, &h);
    update_sensor_state(st);
    if (st == DHT_OK) {
        ESP_LOGI(TAG, "[SENSOR] Phat hien DHT11 tai GPIO %d: T=%.1f C, RH=%.1f%%", DHT_GPIO_PIN, t, h);
    } else {
        ESP_LOGE(TAG, "[SENSOR] KHONG phat hien DHT11 tai GPIO %d (ma loi %d)", DHT_GPIO_PIN, (int)st);
        log_sensor_error(st);
    }
}

/* ---------------- [RELAY] Gui packet len Gateway (dung chung cho telemetry N3 va chuyen tiep) ---------------- */
/* Tu lay esp_zb_lock nen goi duoc tu moi task (khong goi trong callback cua stack). Tra ve TSN. */
static uint8_t send_pkt_to_gw(const wsn_pkt_t *pkt)
{
    esp_zb_zcl_custom_cluster_cmd_req_t req = {
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = WSN_COORDINATOR_SHORT_ADDR,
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
    uint8_t tsn = esp_zb_zcl_custom_cluster_cmd_req(&req);   // tra ve TSN, khong phai ma trang thai gui
    esp_zb_lock_release();
    return tsn;
}

/* ---------------- [RELAY] Nhan packet N1/N2, loai trung, chuyen tiep ---------------- */
typedef struct {
    wsn_pkt_t pkt;          // packet goc, giu nguyen node_id, seq, ts, nhiet do, flags
    uint16_t  src_short;    // dia chi Zigbee cua nut gui truc tiep toi N3 (chi de log)
} relay_item_t;

typedef struct {
    uint16_t seq[DEDUP_DEPTH];
    int64_t  t_us[DEDUP_DEPTH];   // 0 = o trong
    uint8_t  head;
} dedup_t;

static QueueHandle_t relay_queue;
static dedup_t dedup_n1, dedup_n2;
static uint32_t relay_rx_cnt, relay_fwd_cnt, relay_dup_cnt, relay_rej_cnt, relay_drop_cnt;

/* Chi duoc goi trong ngu canh callback cua stack (mot task duy nhat) nen khong can mutex. */
static bool dedup_is_duplicate(uint8_t node_id, uint16_t seq)
{
    dedup_t *d = (node_id == RELAY_CHILD_ID_N1) ? &dedup_n1 : &dedup_n2;
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < DEDUP_DEPTH; i++) {
        if (d->t_us[i] != 0 && d->seq[i] == seq && (now - d->t_us[i]) < (int64_t)DEDUP_WINDOW_MS * 1000) {
            return true;
        }
    }
    d->seq[d->head] = seq;
    d->t_us[d->head] = now;
    d->head = (d->head + 1) % DEDUP_DEPTH;
    return false;
}

/* Callback khi N3 nhan custom-cluster command (N1/N2 gui toi N3). Chi kiem tra nhanh va dua vao hang doi. */
static esp_err_t relay_rx_handler(const esp_zb_zcl_custom_cluster_command_message_t *msg)
{
    if (msg == NULL || msg->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        return ESP_ERR_INVALID_ARG;
    }
    if (msg->info.dst_endpoint != WSN_ENDPOINT_ID || msg->info.cluster != WSN_CUSTOM_CLUSTER_ID) {
        return ESP_OK;      // khong phai cluster cua WSN
    }
    /* LUU Y: cach lay payload phai giong handler cua Gateway (gateway main.c dong 64). */
    if (msg->data.value == NULL || msg->data.size < sizeof(wsn_pkt_t)) {
        relay_rej_cnt++;
        ESP_LOGW(TAG, "REJECT | payload sai kich thuoc (%u byte, can %u)", (unsigned)msg->data.size, (unsigned)sizeof(wsn_pkt_t));
        return ESP_ERR_INVALID_SIZE;
    }

    relay_item_t item;
    memcpy(&item.pkt, msg->data.value, sizeof(wsn_pkt_t));
    item.src_short = msg->info.src_address.u.short_addr;

    uint8_t id = item.pkt.node_id;
    if (id != RELAY_CHILD_ID_N1 && id != RELAY_CHILD_ID_N2) {
        relay_rej_cnt++;
        ESP_LOGW(TAG, "REJECT | node_id=%u khong phai N1/N2 (src_short=0x%04hx)", id, item.src_short);
        return ESP_OK;
    }

    relay_rx_cnt++;
    ESP_LOGI(TAG, "RX N%u | seq=%u, src_short=0x%04hx, temp_x100=%d, flags=0x%02X",
             id, item.pkt.seq, item.src_short, item.pkt.temp_c_x100, item.pkt.flags);

    if (dedup_is_duplicate(id, item.pkt.seq)) {
        relay_dup_cnt++;
        ESP_LOGW(TAG, "DUP N%u | seq=%u da chuyen tiep, bo qua", id, item.pkt.seq);
        return ESP_OK;
    }

    if (xQueueSend(relay_queue, &item, 0) != pdTRUE) {
        relay_drop_cnt++;
        ESP_LOGE(TAG, "DROP N%u | seq=%u, hang doi chuyen tiep day", id, item.pkt.seq);
    }
    return ESP_OK;
}

/* Task chuyen tiep: lay packet tu hang doi va gui nguyen ban toi Gateway (0x0000). */
static void relay_forward_task(void *pvParameters)
{
    relay_item_t item;
    while (1) {
        if (xQueueReceive(relay_queue, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (!is_joined) {
            relay_drop_cnt++;
            ESP_LOGW(TAG, "DROP N%u | seq=%u, N3 chua o trong mang", item.pkt.node_id, item.pkt.seq);
            continue;
        }
        uint8_t tsn = send_pkt_to_gw(&item.pkt);
        relay_fwd_cnt++;
        ESP_LOGI(TAG, "FORWARD GW | node=N%u, seq=%u, tsn=%u (rx=%" PRIu32 " fwd=%" PRIu32 " dup=%" PRIu32
                 " rej=%" PRIu32 " drop=%" PRIu32 ")",
                 item.pkt.node_id, item.pkt.seq, tsn,
                 relay_rx_cnt, relay_fwd_cnt, relay_dup_cnt, relay_rej_cnt, relay_drop_cnt);
    }
}

/* Cau noi giua stack Zigbee va ung dung: stack goi ham nay khi co lenh custom cluster toi N3. */
static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    switch (callback_id) {
    case ESP_ZB_CORE_CMD_CUSTOM_CLUSTER_REQ_CB_ID:
        return relay_rx_handler((const esp_zb_zcl_custom_cluster_command_message_t *)message);
    default:
        return ESP_OK;
    }
}

/* ---------------- Zigbee ---------------- */
static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_ERROR_CHECK(esp_zb_bdb_start_top_level_commissioning(mode_mask));
}

/* Mo cua so permit-join tren N3 (chi N3 va GW co the nhan nut con) */
static void open_join_window_cb(uint8_t unused)
{
    (void)unused;
    esp_zb_bdb_open_network(PERMIT_JOIN_PERIOD_S);
#if PERMIT_JOIN_KEEP_OPEN
    esp_zb_scheduler_alarm((esp_zb_callback_t)open_join_window_cb, 0, PERMIT_JOIN_REOPEN_MS);
#endif
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Khoi tao Zigbee Router stack thanh cong");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            if (esp_zb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Thiet bi moi, tim mang Zigbee tren kenh %d...", WSN_ZIGBEE_CHANNEL);
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else if (network_is_valid()) {
                is_joined = true;
                ESP_LOGI(TAG, "Khoi dong lai, da co mang. PAN ID: 0x%04hx, Short Addr: 0x%04hx",
                         esp_zb_get_pan_id(), esp_zb_get_short_address());
                open_join_window_cb(0);
            } else {
                /* Du lieu mang trong NVS khong hop le (vi du short addr = 0x0000 cua Coordinator cu) */
                is_joined = false;
                ESP_LOGE(TAG, "Du lieu mang luu khong hop le (short=0x%04hx, PAN=0x%04hx): xoa va quet lai",
                         esp_zb_get_short_address(), esp_zb_get_pan_id());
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
            ESP_LOGI(TAG, "N3 da gia nhap mang. PAN ID: 0x%04hx, Short Addr: 0x%04hx",
                     esp_zb_get_pan_id(), esp_zb_get_short_address());
            open_join_window_cb(0);
        } else {
            is_joined = false;
            ESP_LOGW(TAG, "Chua thay mang, quet lai sau 2 s...");
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_STEERING, 2000);
        }
        break;

    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        is_joined = false;
        ESP_LOGW(TAG, "N3 roi mang, quet lai...");
        esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                               ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        break;

    default:
        break;
    }
}

/* ---------------- Gui du lieu cua chinh N3 ---------------- */
static void send_telemetry_task(void *pvParameters)
{
    bool alarm_active = false;     // trang thai canh bao co hysteresis

    dht_gpio_init(DHT_GPIO_PIN);
    vTaskDelay(pdMS_TO_TICKS(6000));    // DHT11 on dinh + cho stack Zigbee khoi phuc mang xong (doc som de bi gian doan)
    sensor_boot_probe();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(SEND_INTERVAL_MS));

        if (!is_joined) {
            continue;
        }

        /* Chi gui khi mang thuc su hop le (khong chi dua vao is_joined) */
        esp_zb_lock_acquire(portMAX_DELAY);
        bool net_ok = network_is_valid();
        uint16_t my_short = esp_zb_get_short_address();
        esp_zb_lock_release();
        if (!net_ok) {
            ESP_LOGW(TAG, "Short addr 0x%04hx khong hop le, bo qua chu ky nay", my_short);
            continue;
        }

        float temp_c = 0.0f;
        float hum = 0.0f;
        dht_status_t st = dht11_read(DHT_GPIO_PIN, &temp_c, &hum);
        update_sensor_state(st);

        wsn_pkt_t pkt;
        pkt.node_id = NODE_ID_N3_RELAY_LAB;
        pkt.seq = packet_seq++;
        pkt.ts = (uint32_t)(esp_timer_get_time() / 1000ULL);
        pkt.vbat_mv = 3300;             // N3 cap nguon 5 V qua adapter, khong do pin

        if (st != DHT_OK) {
            log_sensor_error(st);
            pkt.temp_c_x100 = 0;   // GW/dashboard KHONG duoc coi 0 la nhiet do that khi co WSN_FLAG_SENSOR_ERR
            pkt.flags = WSN_FLAG_SENSOR_ERR | ((uint8_t)st << WSN_SENSOR_ERR_SHIFT);
            /* Giu trang thai canh bao truoc do; khi co SENSOR_ERR, GW coi nhiet do/canh bao la khong xac dinh */
            if (alarm_active) {
                pkt.flags |= WSN_FLAG_ALARM;
            }
        } else {
            pkt.temp_c_x100 = (int16_t)(temp_c * 100.0f);
            pkt.flags = 0x00;
            /* Canh bao co hysteresis: bat khi vuot nguong, chi tat khi vao lai vung an toan tru HYST */
            if (!alarm_active) {
                if (temp_c < WSN_N3_TEMP_LOW_C || temp_c > WSN_N3_TEMP_HIGH_C) {
                    alarm_active = true;
                }
            } else if (temp_c >= WSN_N3_TEMP_LOW_C + WSN_ALARM_HYST_C &&
                       temp_c <= WSN_N3_TEMP_HIGH_C - WSN_ALARM_HYST_C) {
                alarm_active = false;
            }
            if (alarm_active) {
                pkt.flags |= WSN_FLAG_ALARM;
            }
        }

        uint8_t tsn = send_pkt_to_gw(&pkt);

        /* Xac nhan GW da nhan that su dua tren seq nhan duoc o GW (PDR), khong dua tren dong log nay */
        ESP_LOGI(TAG, "Dua vao hang doi gui N3 -> GW | seq=%u, tsn=%u, short=0x%04hx, temp=%.1f C, hum=%.1f%%, flags=0x%02X",
                 pkt.seq, tsn, my_short, temp_c, hum, pkt.flags);
    }
}

static void esp_zb_task(void *pvParameters)
{
    esp_zb_cfg_t zb_nwk_cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ROUTER,
        .install_code_policy = false,
        .nwk_cfg.zczr_cfg = {
            .max_children = 10,
        },
    };
    esp_zb_init(&zb_nwk_cfg);

    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();
    esp_zb_attribute_list_t *basic_cluster = esp_zb_basic_cluster_create(NULL);
    esp_zb_cluster_list_add_basic_cluster(cluster_list, basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* CLIENT: de N3 gui telemetry va packet chuyen tiep toi GW.
     * [RELAY] SERVER: de N3 nhan lenh custom cluster tu N1/N2 (neu khong co server role, stack bo qua goi toi N3). */
    esp_zb_attribute_list_t *custom_cluster_client = esp_zb_zcl_attr_list_create(WSN_CUSTOM_CLUSTER_ID);
    esp_zb_cluster_list_add_custom_cluster(cluster_list, custom_cluster_client, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    esp_zb_attribute_list_t *custom_cluster_server = esp_zb_zcl_attr_list_create(WSN_CUSTOM_CLUSTER_ID);
    esp_zb_cluster_list_add_custom_cluster(cluster_list, custom_cluster_server, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint = WSN_ENDPOINT_ID,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_RANGE_EXTENDER_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(ep_list, cluster_list, ep_cfg);

    esp_zb_device_register(ep_list);
    esp_zb_core_action_handler_register(zb_action_handler);   // [RELAY] dang ky callback nhan custom-cluster request
    esp_zb_set_primary_network_channel_set(1 << WSN_ZIGBEE_CHANNEL);

    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    ESP_LOGI(TAG, "N3_BUILD_CHECK_1333");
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

    /* [RELAY] Hang doi phai co truoc khi stack chay, vi callback co the chay ngay khi N1/N2 gui */
    relay_queue = xQueueCreate(RELAY_QUEUE_LEN, sizeof(relay_item_t));
    if (relay_queue == NULL) {
        ESP_LOGE(TAG, "Khong tao duoc hang doi relay");
        abort();
    }

    xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
    xTaskCreate(send_telemetry_task, "Telemetry_N3", 4096, NULL, 4, NULL);
    xTaskCreate(relay_forward_task, "Relay_fwd_N3", 4096, NULL, 4, NULL);   // [RELAY]
}
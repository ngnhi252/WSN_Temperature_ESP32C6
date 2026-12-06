#pragma once
#include <stdint.h>
#include "esp_err.h"

/* Ham doc cam bien do project node cung cap. Tra ve 0 neu OK; khac 0 la ma loi (1..7, di vao flags bit 3-5). */
typedef int (*wsn_sensor_read_fn)(float *temp_c, uint8_t *err_code);

typedef struct {
    uint8_t  node_id;           // 1 = N1, 2 = N2, 4 = N4
    uint16_t dest_short_addr;   // dich: N3 (cho N1, N2) hoac 0x0000 (GW, cho N4)
    uint32_t period_s;          // chu ky gui (5 s khi do thu)
    float    temp_low_c;        // nguong canh bao duoi
    float    temp_high_c;       // nguong canh bao tren
    float    hyst_c;            // hysteresis khi tat canh bao
    uint16_t vbat_mv;           // tam thoi co dinh, chua do pin
    wsn_sensor_read_fn read;    // ham doc cam bien
} wsn_end_device_cfg_t;

/* Khoi tao NVS, Zigbee End Device va task gui du lieu. Goi mot lan tu app_main. */
esp_err_t wsn_end_device_start(const wsn_end_device_cfg_t *cfg);
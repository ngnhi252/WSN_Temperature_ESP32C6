#ifndef WSN_PROTOCOL_H
#define WSN_PROTOCOL_H

#include <stdint.h>

// Thong so mang Zigbee theo bao cao (Muc 3.1 - 3.3)
#define WSN_ZIGBEE_CHANNEL          25          // Kenh 25 (2475 MHz)
#define WSN_CUSTOM_CLUSTER_ID       0xFC01      // Cluster tuy bien truyen du lieu WSN
#define WSN_ENDPOINT_ID             1           // Endpoint 1
#define WSN_COORDINATOR_SHORT_ADDR  0x0000      // Dia chi mac dinh cua Gateway

// Dinh danh cac nut cam bien
#define NODE_ID_N1_COLD_STORAGE     1           // Tu mat kho hoa chat (2-hop qua N3)
#define NODE_ID_N2_CHEM_ROOM        2           // Kho nhiet do phong (2-hop qua N3)
#define NODE_ID_N3_RELAY_LAB        3           // Phong thi nghiem chinh (Router 1-hop)
#define NODE_ID_N4_EQUIP_ROOM       4           // Phong thiet bi (End Device 1-hop)

// Co trang thai (FLAGS - Byte 11)
#define WSN_FLAG_SENSOR_ERR         (1 << 0)    // Bit 0: Loi cam bien (khong doc duoc)
#define WSN_FLAG_LOW_BAT            (1 << 1)    // Bit 1: Pin yeu (< 3300 mV)
#define WSN_FLAG_ALARM              (1 << 2)    // Bit 2: Nhiet do vuot nguong cua nut
                                                // Bit 3-5: ma loi cam bien (xem ben duoi)
                                                // Bit 6-7: du phong

// Ma loi cam bien (FLAGS bit 3-5), chi co y nghia khi WSN_FLAG_SENSOR_ERR = 1
#define WSN_SENSOR_ERR_SHIFT        3
#define WSN_SENSOR_ERR_MASK         (0x07 << WSN_SENSOR_ERR_SHIFT)
#define WSN_SENSOR_ERR_NONE         0           // Khong loi
#define WSN_SENSOR_ERR_NO_RESPONSE  1           // Cam bien khong phan hoi (mat nguon, sai chan, dut day DATA, hong)
#define WSN_SENSOR_ERR_BUS_LOW      2           // DATA bi giu muc thap (chap GND, module hong)
#define WSN_SENSOR_ERR_TIMING       3           // Co phan hoi nhung mat dong bo giua chung
#define WSN_SENSOR_ERR_CHECKSUM     4           // Sai checksum (nhieu, nguon yeu)

// Lay ma loi cam bien tu FLAGS
#define WSN_GET_SENSOR_ERR(flags)   (((flags) & WSN_SENSOR_ERR_MASK) >> WSN_SENSOR_ERR_SHIFT)

// Khung ban tin ung dung chuan 12 Bytes (khong padding)
typedef struct __attribute__((packed)) {
    uint8_t  node_id;      // Byte 0: 1..4 (N1..N4)
    uint16_t seq;          // Byte 1..2: So thu tu goi tin (0..65535)
    uint32_t ts;           // Byte 3..6: Thoi gian hoat dong uptime (ms)
    int16_t  temp_c_x100;  // Byte 7..8: Nhiet do * 100 (do phan giai 0.01 C)
                           //            Khi WSN_FLAG_SENSOR_ERR = 1 thi truong nay = 0 va KHONG phai nhiet do that
    uint16_t vbat_mv;      // Byte 9..10: Dien ap pin (mV)
    uint8_t  flags;        // Byte 11: Thanh ghi co trang thai
} wsn_pkt_t;

// Kiem tra ngay luc bien dich: neu khac 12 bytes thi bao loi
_Static_assert(sizeof(wsn_pkt_t) == 12, "Kich thuoc wsn_pkt_t bat buoc phai bang 12 bytes!");

#endif // WSN_PROTOCOL_H
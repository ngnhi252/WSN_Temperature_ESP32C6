idf_component_register(
    SRCS "wsn_end_device.c"
    INCLUDE_DIRS "include" "../../common"
    REQUIRES freertos esp_timer nvs_flash espressif__esp-zigbee-lib
)
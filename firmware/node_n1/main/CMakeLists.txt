idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "." "../../common"
    REQUIRES esp_driver_gpio esp_timer nvs_flash espressif__esp-zigbee-lib
)
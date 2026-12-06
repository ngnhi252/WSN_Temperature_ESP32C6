idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "." "../../common"
    REQUIRES nvs_flash espressif__esp-zigbee-lib
)
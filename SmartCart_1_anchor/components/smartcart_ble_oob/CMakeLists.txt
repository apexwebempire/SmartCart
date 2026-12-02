idf_component_register(
    SRCS "smartcart_ble_oob.c"
    INCLUDE_DIRS "include"
    REQUIRES bt nvs_flash json
)

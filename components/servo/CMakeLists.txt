idf_component_register(
    SRC_DIRS "."
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_ledc
    PRIV_REQUIRES
        esp_timer
        soc
)
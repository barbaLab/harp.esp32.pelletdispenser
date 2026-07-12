set(status_led_sources
    "status_led.cpp"
)

if(CONFIG_STATUS_LED_MONO)
    list(APPEND status_led_sources "driver_mono.cpp")
endif()

if(CONFIG_STATUS_LED_NEOPIXEL)
    list(APPEND status_led_sources "driver_neopixel.cpp")
endif()

idf_component_register(
    SRCS ${status_led_sources}
    INCLUDE_DIRS "include"
)

# Conditionally add optional dependencies
if(CONFIG_STATUS_LED_MONO)
    idf_component_optional_requires(PRIVATE esp_driver_gpio)
endif()

if(CONFIG_STATUS_LED_NEOPIXEL)
    idf_component_optional_requires(PRIVATE led_strip)
endif()
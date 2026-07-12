FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/main/*.*)

idf_component_register(
    SRCS "main.cpp"
    PRIV_REQUIRES
        harp_core_esp32
        app
)

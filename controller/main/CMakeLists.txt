file(GLOB SOURCES "*.c" "src/*.c")

idf_component_register(SRCS ${SOURCES}
                    INCLUDE_DIRS "." "include"
                    PRIV_REQUIRES nvs_flash bt esp_event driver)
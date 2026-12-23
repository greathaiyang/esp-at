
file(GLOB_RECURSE srcs *.c)

set(includes "include")

# Add more required components you need here, separated by spaces
set(require_components at freertos nvs_flash esp_eth esp_event esp_netif driver lwip esp_hw_support esp_wifi)

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS ${includes}
    REQUIRES ${require_components})

idf_component_set_property(${COMPONENT_NAME} WHOLE_ARCHIVE TRUE)

target_link_libraries(${COMPONENT_LIB} INTERFACE "-u at_spi_eth_cmd_register")

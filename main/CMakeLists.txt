set(COMPONENT_SRCS
    main.c timer.c tcp_server.c usbip_server.c DAP_handle.c
    uart_bridge.c wifi_handle.c web_telemetry.c)

if(CONFIG_USE_WEBSOCKET_DAP)
    list(APPEND COMPONENT_SRCS "websocket_server.c")
endif()

set(COMPONENT_ADD_INCLUDEDIRS "${PROJECT_PATH}" ".")
set(COMPONENT_EMBED_TXTFILES "web/index.html")

if(IDF_TARGET STREQUAL "esp32")
    set(TELEMETRY_TX 23)
    set(TELEMETRY_RX 22)
elseif(IDF_TARGET STREQUAL "esp32c3")
    # Keep USB D- and D+ (GPIO18/19) available.
    set(TELEMETRY_TX 0)
    set(TELEMETRY_RX 1)
elseif(IDF_TARGET STREQUAL "esp32s3")
    # XIAO D6 and D7
    set(TELEMETRY_TX 43)
    set(TELEMETRY_RX 44)
endif()

if(DEFINED TELEMETRY_TX)
    set(TELEMETRY_DIR "${CMAKE_CURRENT_LIST_DIR}/../telemetry")

    list(APPEND COMPONENT_SRCS
        "${TELEMETRY_DIR}/telemetry.c"
        "${TELEMETRY_DIR}/telemetry_esp.c")
    list(APPEND COMPONENT_PRIV_INCLUDEDIRS "${TELEMETRY_DIR}")

    # Declaring a dependency disables ESP-IDF's implicit requirements for main.
    set(COMPONENT_PRIV_REQUIRES
        DAP USBIP corsacOTA elaphureLink
        app_update esp_driver_gpio esp_driver_uart esp_event esp_http_server esp_netif
        esp_partition esp_ringbuf esp_timer esp_wifi lwip mbedtls nvs_flash)
endif()

register_component()

if(DEFINED TELEMETRY_TX)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HAVE_UART_TELEMETRY=1)
    set_source_files_properties("${TELEMETRY_DIR}/telemetry_esp.c" PROPERTIES
        COMPILE_DEFINITIONS "TELEMETRY_ESP_UART_TX_PIN=${TELEMETRY_TX};TELEMETRY_ESP_UART_RX_PIN=${TELEMETRY_RX}")
endif()

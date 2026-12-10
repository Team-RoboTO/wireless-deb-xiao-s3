set(COMPONENT_SRCS
    main.c timer.c tcp_server.c usbip_server.c DAP_handle.c
    uart_bridge.c wifi_handle.c)

if(CONFIG_USE_WEBSOCKET_DAP)
    list(APPEND COMPONENT_SRCS "websocket_server.c")
endif()

set(COMPONENT_ADD_INCLUDEDIRS "${PROJECT_PATH}" ".")
if(IDF_TARGET MATCHES "^(esp32|esp32c3|esp32s3)$")
    list(APPEND COMPONENT_SRCS web_telemetry.c)
    set(COMPONENT_EMBED_TXTFILES "web/index.html")
endif()

if(IDF_TARGET STREQUAL "esp32s3")
    set(TELEMETRY_DIR "${CMAKE_CURRENT_LIST_DIR}/../telemetry")

    list(APPEND COMPONENT_SRCS
        "${TELEMETRY_DIR}/telemetry.c"
        "${TELEMETRY_DIR}/telemetry_esp.c")
    list(APPEND COMPONENT_PRIV_INCLUDEDIRS "${TELEMETRY_DIR}")

    # Declaring a dependency disables ESP-IDF's implicit requirements for main.
    set(COMPONENT_PRIV_REQUIRES
        DAP USBIP corsacOTA elaphureLink
        app_update esp_driver_uart esp_event esp_http_server esp_netif
        esp_partition esp_ringbuf esp_timer esp_wifi lwip mbedtls nvs_flash)
endif()

register_component()

if(IDF_TARGET STREQUAL "esp32s3")
    # XIAO D6 is TX and D7 is RX.
    set_source_files_properties("${TELEMETRY_DIR}/telemetry_esp.c" PROPERTIES
        COMPILE_DEFINITIONS "TELEMETRY_ESP_UART_TX_PIN=43;TELEMETRY_ESP_UART_RX_PIN=44")
endif()

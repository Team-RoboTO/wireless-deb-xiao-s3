set(COMPONENT_SRCS
    main.c timer.c tcp_server.c usbip_server.c DAP_handle.c
    uart_bridge.c wifi_handle.c web_telemetry.c)

if(CONFIG_USE_WEBSOCKET_DAP)
    list(APPEND COMPONENT_SRCS "websocket_server.c")
endif()

set(COMPONENT_ADD_INCLUDEDIRS "${PROJECT_PATH}" ".")
set(COMPONENT_EMBED_TXTFILES "web/index.html")

register_component()
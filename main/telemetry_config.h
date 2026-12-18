#pragma once
#include "sdkconfig.h"

// The board supplies wiring. UART1 and 115200 baud are library defaults.
#if defined(CONFIG_IDF_TARGET_ESP32)
#define TELEMETRY_ESP32_UART_TX_PIN 23
#define TELEMETRY_ESP32_UART_RX_PIN 22
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
// Keep GPIO18/19 free for USB.
#define TELEMETRY_ESP32_UART_TX_PIN 0
#define TELEMETRY_ESP32_UART_RX_PIN 1
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
// XIAO D6 and D7
#define TELEMETRY_ESP32_UART_TX_PIN 43
#define TELEMETRY_ESP32_UART_RX_PIN 44
#endif
